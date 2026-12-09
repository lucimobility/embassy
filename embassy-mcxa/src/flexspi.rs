//! FlexSPI NOR flash driver for MCXA5xx.
//!
//! This module provides blocking, interrupt-driven async, and DMA-backed
//! async access to `FLEXSPI0` on MCXA5xx devices.
//!
//! The driver is configured with a user-provided [`FlashConfig`] that
//! describes the flash geometry and LUT command sequences, allowing the
//! transport layer to be reused across compatible NOR flash devices.
//!
//! Current scope:
//! - MCXA5xx only
//! - `FLEXSPI0` only
//! - NOR flash style IP-command workflows, as used by the MCXA577 examples,
//!   and any other command through [`NorFlash::blocking_command`] and
//!   [`NorFlash::command_async`]

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;

use embassy_futures::yield_now;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::{Div4, FlexspiClockSel, FlexspiConfig as FlexspiClockConfig};
#[cfg(feature = "_mcxn")]
use crate::clocks::periph_helpers::{Div8, FlexspiClockSel};
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::{ClockError, PoweredClock, WakeGuard, enable_and_reset};
#[cfg(feature = "_mcxn")]
use crate::clocks::{ClockError, WakeGuard};
use crate::dma::{Channel, DmaChannel, TransferOptions};
use crate::gpio::{DriveStrength, GpioPin, Pull, SlewRate};
use crate::interrupt::typelevel::{Handler, Interrupt};
pub use crate::pac::flexspi::Flexspi as Regs;
use crate::pac::flexspi::{
    Ahbcr, Ahbrxbuf0cr0, Dllcr, Flshcr0, Flshcr1, Flshcr2, Flshcr4, Intr, Ipcmd, Ipcr0, Ipcr1, Iprxfcr, Iptxfcr, Lut,
    Lutcr, Lutkey, Mcr0, Tfdr,
};
use crate::{interrupt, pac};

const MAX_PAGE_SIZE: usize = 256;
const MAX_PAGE_WORDS: usize = MAX_PAGE_SIZE / 4;
const LUT_KEY_VALUE: u32 = 0x5AF0_5AF0;
const LUT_WORD_COUNT: usize = 64;
const DMA_FIFO_WINDOW_BYTES: usize = 8;
/// Page program alignment. With `FLSHCR4[WMOPT1]` clear, FlexSPI treats DQS
/// as a write mask and aligns each write: it rewrites the bytes before a
/// non-aligned start and pads a short write to a whole word. MCXN sets
/// `WMOPT1`, so writes go out exactly as given.
#[cfg(not(feature = "_mcxn"))]
const WRITE_GRANULARITY: usize = DMA_FIFO_WINDOW_BYTES;
#[cfg(feature = "_mcxn")]
const WRITE_GRANULARITY: usize = 1;
const TEMP_SEQUENCE_INDEX: u8 = 15;
const LUT_SEQUENCE_COUNT: usize = 16;
/// Largest write data phase of a generic command.
const COMMAND_WRITE_MAX: usize = MAX_PAGE_SIZE;
const IP_FIFO_DEPTH_WORDS: usize = 32;
const IP_FIFO_CAPACITY_BYTES: usize = IP_FIFO_DEPTH_WORDS * 4;
const DMA_TRANSFER_OPTIONS: TransferOptions = TransferOptions::COMPLETE_INTERRUPT;
const IRQ_EVENT_COMMAND_DONE: u32 = 1 << 0;
const IRQ_EVENT_COMMAND_GRANT: u32 = 1 << 1;
const IRQ_EVENT_COMMAND_ERROR: u32 = 1 << 2;
const IRQ_EVENT_TX_WATERMARK: u32 = 1 << 3;
/// `STS1[IPCMDERRCODE]`, latched by the interrupt handler with
/// [`IRQ_EVENT_COMMAND_ERROR`]: clearing `INTR[IPCMDERR]` also clears it.
const IRQ_EVENT_ERROR_CODE_SHIFT: u32 = 8;
const IRQ_EVENT_ERROR_CODE_MASK: u32 = 0xf << IRQ_EVENT_ERROR_CODE_SHIFT;

pub mod lookup {
    const INSTRUCTIONS_PER_SEQUENCE: usize = 8;
    const SEQUENCE_COUNT: usize = 16;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[repr(u8)]
    pub enum Command {
        Read = 0,
        ReadStatus = 1,
        WriteEnable = 3,
        WriteStatus = 4,
        EraseSector = 5,
        ReadId = 8,
        PageProgram = 9,
        ChipErase = 11,
        ReadSfdp = 13,
        RestoreNocmd = 14,
        Dummy = 15,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Opcode(pub u8);

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[repr(u8)]
    pub enum Pads {
        One = 0x00,
        Two = 0x01,
        Four = 0x02,
        Eight = 0x03,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[repr(transparent)]
    pub struct Instr(u16);

    impl Instr {
        pub const fn new(opcode: Opcode, pads: Pads, operand: u8) -> Self {
            Self((operand as u16) | ((((opcode.0 << 2) | pads as u8) as u16) << 8))
        }

        pub const fn stop() -> Self {
            Self::new(opcodes::STOP, Pads::One, 0)
        }

        pub const fn jump_on_cs() -> Self {
            Self::new(opcodes::JUMP_ON_CS, Pads::One, 0)
        }

        const fn raw(self) -> u16 {
            self.0
        }
    }

    pub const STOP: Instr = Instr::stop();
    pub const JUMP_ON_CS: Instr = Instr::jump_on_cs();

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[repr(transparent)]
    pub struct Sequence([Instr; INSTRUCTIONS_PER_SEQUENCE]);

    impl Sequence {
        pub const fn stopped() -> Self {
            Self([Instr::stop(); INSTRUCTIONS_PER_SEQUENCE])
        }

        pub const fn into_words(self) -> [u32; 4] {
            let raw = self.0;
            [
                (raw[0].raw() as u32) | ((raw[1].raw() as u32) << 16),
                (raw[2].raw() as u32) | ((raw[3].raw() as u32) << 16),
                (raw[4].raw() as u32) | ((raw[5].raw() as u32) << 16),
                (raw[6].raw() as u32) | ((raw[7].raw() as u32) << 16),
            ]
        }
    }

    pub struct SequenceBuilder {
        sequence: Sequence,
        offset: usize,
    }

    impl Default for SequenceBuilder {
        fn default() -> Self {
            Self::new()
        }
    }

    impl SequenceBuilder {
        pub const fn new() -> Self {
            Self {
                sequence: Sequence::stopped(),
                offset: 0,
            }
        }

        pub const fn instr(self, instr: Instr) -> Self {
            let mut raw = self.sequence.0;
            raw[self.offset] = instr;
            Self {
                sequence: Sequence(raw),
                offset: self.offset + 1,
            }
        }

        pub const fn build(self) -> Sequence {
            self.sequence
        }
    }

    #[derive(Clone, Copy, Debug)]
    #[repr(transparent)]
    pub struct LookupTable([Sequence; SEQUENCE_COUNT]);

    impl Default for LookupTable {
        fn default() -> Self {
            Self::new()
        }
    }

    impl LookupTable {
        pub const fn new() -> Self {
            Self([Sequence::stopped(); SEQUENCE_COUNT])
        }

        pub const fn command(mut self, cmd: Command, sequence: Sequence) -> Self {
            self.0[cmd as usize] = sequence;
            self
        }

        pub const fn sequence(self, cmd: Command) -> Sequence {
            self.0[cmd as usize]
        }

        pub const fn custom_command(mut self, index: u8, sequence: Sequence) -> Self {
            self.0[index as usize] = sequence;
            self
        }

        pub const fn custom_sequence(self, index: u8) -> Sequence {
            self.0[index as usize]
        }
    }

    pub mod opcodes {
        use super::Opcode;

        pub const STOP: Opcode = Opcode(0x00);
        pub const JUMP_ON_CS: Opcode = Opcode(0x1F);

        pub mod sdr {
            use super::Opcode;

            pub const CMD: Opcode = Opcode(0x01);
            pub const RADDR: Opcode = Opcode(0x02);
            pub const CADDR: Opcode = Opcode(0x03);
            pub const MODE1: Opcode = Opcode(0x04);
            pub const MODE2: Opcode = Opcode(0x05);
            pub const MODE4: Opcode = Opcode(0x06);
            pub const MODE8: Opcode = Opcode(0x07);
            pub const WRITE: Opcode = Opcode(0x08);
            pub const READ: Opcode = Opcode(0x09);
            pub const LEARN: Opcode = Opcode(0x0A);
            pub const DATASZ: Opcode = Opcode(0x0B);
            pub const DUMMY: Opcode = Opcode(0x0C);
            pub const DUMMY_RWDS: Opcode = Opcode(0x0D);
        }

        pub mod ddr {
            use super::{Opcode, sdr};

            const fn to_ddr(opcode: Opcode) -> Opcode {
                Opcode(opcode.0 + 0x20)
            }

            pub const CMD: Opcode = to_ddr(sdr::CMD);
            pub const RADDR: Opcode = to_ddr(sdr::RADDR);
            pub const CADDR: Opcode = to_ddr(sdr::CADDR);
            pub const MODE1: Opcode = to_ddr(sdr::MODE1);
            pub const MODE2: Opcode = to_ddr(sdr::MODE2);
            pub const MODE4: Opcode = to_ddr(sdr::MODE4);
            pub const MODE8: Opcode = to_ddr(sdr::MODE8);
            pub const WRITE: Opcode = to_ddr(sdr::WRITE);
            pub const READ: Opcode = to_ddr(sdr::READ);
            pub const LEARN: Opcode = to_ddr(sdr::LEARN);
            pub const DATASZ: Opcode = to_ddr(sdr::DATASZ);
            pub const DUMMY: Opcode = to_ddr(sdr::DUMMY);
            pub const DUMMY_RWDS: Opcode = to_ddr(sdr::DUMMY_RWDS);
        }
    }
}

pub struct Info {
    pub regs: Regs,
    pub pending_events: AtomicU32,
    pub waker: AtomicWaker,
}

unsafe impl Sync for Info {}

impl Info {
    #[inline(always)]
    fn regs(&self) -> Regs {
        self.regs
    }

    #[inline(always)]
    fn pending_events(&self) -> &AtomicU32 {
        &self.pending_events
    }

    #[inline(always)]
    fn waker(&self) -> &AtomicWaker {
        &self.waker
    }
}

pub mod sealed {
    pub trait Sealed<P> {}

    #[cfg(not(feature = "_mcxn"))]
    pub trait InstanceGate:
        crate::clocks::Gate<MrccPeriphConfig = crate::clocks::periph_helpers::FlexspiConfig>
    {
    }
    #[cfg(not(feature = "_mcxn"))]
    impl<T: crate::clocks::Gate<MrccPeriphConfig = crate::clocks::periph_helpers::FlexspiConfig>> InstanceGate for T {}
    #[cfg(feature = "_mcxn")]
    #[allow(private_bounds)]
    pub trait InstanceGate: crate::clocks::Gate {}
    #[cfg(feature = "_mcxn")]
    impl<T: crate::clocks::Gate> InstanceGate for T {}

    pub trait Instance: InstanceGate {
        fn info() -> &'static super::Info;
        #[cfg(not(feature = "_mcxn"))]
        const CLOCK_INSTANCE: crate::clocks::periph_helpers::FlexspiInstance;
        const TX_DMA_REQUEST: crate::dma::DmaRequest;
        const RX_DMA_REQUEST: crate::dma::DmaRequest;
    }
}

#[allow(private_bounds)]
pub trait Instance: sealed::Instance + PeripheralType + 'static + Send {
    type Interrupt: interrupt::typelevel::Interrupt;
}

pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let regs = T::info().regs();
        let status = regs.intr().read();
        let inten = regs.inten().read();

        let mut pending_events = 0;
        let mut clear_command_flags = false;

        if status.ipcmddone() && inten.ipcmddoneen() {
            pending_events |= IRQ_EVENT_COMMAND_DONE;
            clear_command_flags = true;
        }
        if status.ipcmdge() && inten.ipcmdgeen() {
            pending_events |= IRQ_EVENT_COMMAND_GRANT;
            clear_command_flags = true;
        }
        if status.ipcmderr() && inten.ipcmderren() {
            let code = regs.sts1().read().ipcmderrcode().to_bits() as u32;
            pending_events |= IRQ_EVENT_COMMAND_ERROR | (code << IRQ_EVENT_ERROR_CODE_SHIFT);
            clear_command_flags = true;
        }
        if status.iptxwe() && inten.iptxween() {
            pending_events |= IRQ_EVENT_TX_WATERMARK;
        }

        if pending_events != 0 {
            T::info().pending_events().fetch_or(pending_events, Ordering::Release);
            T::info().waker().wake();
        }

        regs.inten().write(|_| {});

        if clear_command_flags {
            regs.intr().write(|w| {
                w.set_ipcmddone(status.ipcmddone());
                w.set_ipcmdge(status.ipcmdge());
                w.set_ipcmderr(status.ipcmderr());
            });
        }
    }
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_flexspi_instance {
    ($n:expr) => {
        pastey::paste! {
            impl $crate::flexspi::sealed::Instance for $crate::peripherals::[<FLEXSPI $n>] {
                fn info() -> &'static $crate::flexspi::Info {
                    static INFO: $crate::flexspi::Info = $crate::flexspi::Info {
                        regs: $crate::pac::[<FLEXSPI $n>],
                        pending_events: core::sync::atomic::AtomicU32::new(0),
                        waker: embassy_sync::waitqueue::AtomicWaker::new(),
                    };
                    &INFO
                }

                #[cfg(not(feature = "_mcxn"))]
                const CLOCK_INSTANCE: $crate::clocks::periph_helpers::FlexspiInstance =
                    $crate::clocks::periph_helpers::FlexspiInstance::[<Flexspi $n>];
                const TX_DMA_REQUEST: $crate::dma::DmaRequest =
                    $crate::dma::DmaRequest::[<Flexspi $n Tx>];
                const RX_DMA_REQUEST: $crate::dma::DmaRequest =
                    $crate::dma::DmaRequest::[<Flexspi $n Rx>];
            }

            impl $crate::flexspi::Instance for $crate::peripherals::[<FLEXSPI $n>] {
                type Interrupt = $crate::interrupt::typelevel::[<FLEXSPI $n>];
            }
        }
    };
}

/// Flexspi port A
pub struct A;
/// Flexspi port B
pub struct B;

pub(crate) trait SealedPort {}
impl SealedPort for A {}
impl SealedPort for B {}
/// Marker trait indicating a type is a port
#[allow(private_bounds)]
pub trait Port: SealedPort {}
impl Port for A {}
impl Port for B {}

pub trait Pin<T: Instance, P: Port>: GpioPin + sealed::Sealed<P> + PeripheralType {
    /// The pad's FlexSPI function (ALT9 on MCXA, ALT8 on MCXN).
    const MUX: crate::gpio::Mux;

    fn mux(&self, pull: Pull) {
        self.set_pull(pull);
        #[cfg(not(feature = "_mcxn"))]
        {
            self.set_slew_rate(SlewRate::Fast.into());
            self.set_drive_strength(DriveStrength::Double.into());
        }
        #[cfg(feature = "_mcxn")]
        {
            self.set_slew_rate(SlewRate::Fast);
            self.set_drive_strength(DriveStrength::Double);
        }
        self.set_function(Self::MUX);
        self.set_enable_input_buffer(true);
    }
}

pub trait Data0Pin<T: Instance, P: Port>: Pin<T, P> {}
pub trait Data1Pin<T: Instance, P: Port>: Pin<T, P> {}
pub trait Data2Pin<T: Instance, P: Port>: Pin<T, P> {}
pub trait Data3Pin<T: Instance, P: Port>: Pin<T, P> {}
/// Data line 4 of an octal port (MCXN). The driver uses at most four lines.
pub trait Data4Pin<T: Instance, P: Port>: Pin<T, P> {}
/// Data line 5 of an octal port (MCXN).
pub trait Data5Pin<T: Instance, P: Port>: Pin<T, P> {}
/// Data line 6 of an octal port (MCXN).
pub trait Data6Pin<T: Instance, P: Port>: Pin<T, P> {}
/// Data line 7 of an octal port (MCXN).
pub trait Data7Pin<T: Instance, P: Port>: Pin<T, P> {}
pub trait DqsPin<T: Instance, P: Port>: Pin<T, P> {}
pub trait SclkPin<T: Instance, P: Port>: Pin<T, P> {}
pub trait Ss0Pin<T: Instance, P: Port>: Pin<T, P> {}
pub trait Ss1Pin<T: Instance, P: Port>: Pin<T, P> {}
pub trait SsPin<T: Instance, P: Port>: Pin<T, P> {
    const CHIP_INDEX: u8;
    fn chip_index(&self) -> u8 {
        Self::CHIP_INDEX
    }
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_flexspi_pin {
    ($pin:ident, $peri:ident, $port:ident, $signal: ident, $mux:ident) => {
        pastey::paste! {
            impl $crate::flexspi::sealed::Sealed<$crate::flexspi::$port> for $crate::peripherals::$pin {}
            impl $crate::flexspi::Pin<$crate::peripherals::$peri, $crate::flexspi::$port> for $crate::peripherals::$pin {
                const MUX: $crate::gpio::Mux = $crate::gpio::Mux::$mux;
            }
            impl $crate::flexspi::[<$signal Pin>]<$crate::peripherals::$peri, $crate::flexspi::$port> for $crate::peripherals::$pin {}
            $crate::impl_flexspi_cs_pin!($pin, $peri, $signal, $port);
        }
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_flexspi_cs_pin {
    ($pin:ident, $peri:ident, Ss0, A) => {
        impl $crate::flexspi::SsPin<$crate::peripherals::$peri, $crate::flexspi::A> for $crate::peripherals::$pin {
            const CHIP_INDEX: u8 = 0;
        }
    };
    ($pin:ident, $peri:ident, Ss0, B) => {
        impl $crate::flexspi::SsPin<$crate::peripherals::$peri, $crate::flexspi::B> for $crate::peripherals::$pin {
            const CHIP_INDEX: u8 = 2;
        }
    };
    ($pin:ident, $peri:ident, Ss1, A) => {
        impl $crate::flexspi::SsPin<$crate::peripherals::$peri, $crate::flexspi::A> for $crate::peripherals::$pin {
            const CHIP_INDEX: u8 = 1;
        }
    };
    ($pin:ident, $peri:ident, Ss1, B) => {
        impl $crate::flexspi::SsPin<$crate::peripherals::$peri, $crate::flexspi::B> for $crate::peripherals::$pin {
            const CHIP_INDEX: u8 = 3;
        }
    };
    ($pin:ident, $peri:ident, $signal:ident, $port:ident) => {};
}

#[derive(Clone, Copy)]
pub struct ClockConfig {
    #[cfg(not(feature = "_mcxn"))]
    pub power: PoweredClock,
    pub source: FlexspiClockSel,
    #[cfg(not(feature = "_mcxn"))]
    pub div: Div4,
    /// `FLEXSPICLKDIV`, 1 to 8.
    #[cfg(feature = "_mcxn")]
    pub div: Div8,
}

impl Default for ClockConfig {
    fn default() -> Self {
        Self {
            #[cfg(not(feature = "_mcxn"))]
            power: PoweredClock::NormalEnabledDeepSleepDisabled,
            source: FlexspiClockSel::FroHf,
            #[cfg(not(feature = "_mcxn"))]
            div: Div4::from_divisor(4).unwrap(),
            #[cfg(feature = "_mcxn")]
            div: Div8::from_divisor(4).unwrap(),
        }
    }
}

#[derive(Clone, Copy)]
pub struct DeviceCommand {
    pub seq: u8,
    pub payload: [u8; 4],
    pub len: usize,
    pub requires_write_enable: bool,
}

impl DeviceCommand {
    pub const fn new(seq: u8, payload: [u8; 4], len: usize, requires_write_enable: bool) -> Self {
        Self {
            seq,
            payload,
            len,
            requires_write_enable,
        }
    }
}

/// Pull resistors on the FlexSPI pads.
///
/// In single-line transfers FlexSPI leaves data lines 2 and 3 undriven; on a
/// quad flash they are usually `~WP` and `~HOLD`, so a board without external
/// pull-ups on them needs [`Pull::Up`] here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PadPulls {
    pub ss: Pull,
    pub sclk: Pull,
    pub dqs: Pull,
    /// Data lines 0 to 3.
    pub data: [Pull; 4],
}

impl PadPulls {
    /// No pull resistors.
    pub const NONE: Self = Self {
        ss: Pull::Disabled,
        sclk: Pull::Disabled,
        dqs: Pull::Disabled,
        data: [Pull::Disabled; 4],
    };

    /// Pull-ups on data lines 2 and 3 (`~WP` and `~HOLD` of a quad flash in
    /// single-line mode).
    pub const WP_HOLD_UP: Self = Self {
        data: [Pull::Disabled, Pull::Disabled, Pull::Up, Pull::Up],
        ..Self::NONE
    };
}

impl Default for PadPulls {
    fn default() -> Self {
        Self::NONE
    }
}

#[derive(Clone, Copy)]
pub struct FlashConfig {
    pub flash_size_kbytes: u32,
    pub page_size: usize,
    pub busy_status_polarity: bool,
    pub busy_status_offset: u8,
    pub lookup_table: lookup::LookupTable,
    pub read_seq: u8,
    pub read_status_seq: u8,
    pub write_enable_seq: u8,
    pub read_id_seq: u8,
    pub erase_sector_seq: u8,
    pub page_program_seq: u8,
    pub reset_sequence: Option<lookup::Sequence>,
    pub device_mode_command: Option<DeviceCommand>,
    /// Pull resistors on the pads, set before the controller starts.
    pub pad_pulls: PadPulls,
}

/// The data phase of a command run with [`NorFlash::blocking_command`] or
/// [`NorFlash::command_async`].
pub enum CommandData<'a> {
    /// No data: the sequence has no `READ` or `WRITE` instruction.
    None,
    /// Data for the sequence's `READ` instruction, 1 to 128 bytes (the IP
    /// RX FIFO).
    Read(&'a mut [u8]),
    /// Data for the sequence's `WRITE` instruction, 1 to 256 bytes. On MCXN
    /// exactly these bytes are sent, as a status register write needs.
    Write(&'a [u8]),
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SetupError {
    InvalidPageSize,
    ClockSetup(ClockError),
    IoError(IoError),
}

impl From<IoError> for SetupError {
    fn from(v: IoError) -> Self {
        Self::IoError(v)
    }
}

/// IP command error code, from `STS1[IPCMDERRCODE]`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum CommandErrorCode {
    /// Data size is not a multiple of two bytes while parallel mode is enabled.
    ParallelModeOddSize,
    /// The sequence uses a `JMP_ON_CS` instruction.
    JmpOnCs,
    /// Unknown instruction opcode in the sequence.
    UnknownOpcode,
    /// `DUMMY_SDR` or `DUMMY_RWDS_SDR` instruction in a DDR sequence.
    SdrDummyInDdrSequence,
    /// `DUMMY_DDR` or `DUMMY_RWDS_DDR` instruction in an SDR sequence.
    DdrDummyInSdrSequence,
    /// Start address exceeds the flash address range.
    AddressOutOfRange,
    /// Sequence execution timeout.
    Timeout,
    /// Flash boundary crossed.
    BoundaryCrossed,
    /// Reserved error code.
    Reserved(u8),
}

impl From<pac::flexspi::Ipcmderrcode> for CommandErrorCode {
    fn from(code: pac::flexspi::Ipcmderrcode) -> Self {
        use pac::flexspi::Ipcmderrcode as C;
        match code {
            C::Val1 => Self::ParallelModeOddSize,
            C::Val2 => Self::JmpOnCs,
            C::Val3 => Self::UnknownOpcode,
            C::Val4 => Self::SdrDummyInDdrSequence,
            C::Val5 => Self::DdrDummyInSdrSequence,
            C::Val6 => Self::AddressOutOfRange,
            C::Val7 => Self::Timeout,
            C::Val8 => Self::BoundaryCrossed,
            other => Self::Reserved(other as u8),
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum IoError {
    Command {
        error_code: CommandErrorCode,
    },
    CommandGrantTimeout,
    Dma(crate::dma::TransferErrors),
    InterruptWait,
    InvalidDmaParameters,
    InvalidTransferLength,
    /// A `page_program` would cross a page boundary, which wraps the column
    /// address within that page. On MCXA, also a `page_program` address or
    /// length that is not 8-byte aligned: with the controller's write mask
    /// option it uses there, a non-aligned start corrupts the byte before it.
    Misaligned,
    /// The requested access extends past the configured flash size.
    OutOfBounds,
    /// A LUT sequence index above 15.
    InvalidSequence,
}

impl From<crate::dma::InvalidParameters> for IoError {
    fn from(_: crate::dma::InvalidParameters) -> Self {
        IoError::InvalidDmaParameters
    }
}

impl From<crate::dma::TransferErrors> for IoError {
    fn from(err: crate::dma::TransferErrors) -> Self {
        IoError::Dma(err)
    }
}

struct DmaState<'d> {
    tx_dma: DmaChannel<'d>,
    rx_dma: DmaChannel<'d>,
}

pub struct Blocking;
pub struct Async;
pub trait Mode {
    const INTERRUPTS_ENABLED: bool;
}
impl Mode for Blocking {
    const INTERRUPTS_ENABLED: bool = false;
}
impl Mode for Async {
    const INTERRUPTS_ENABLED: bool = true;
}

/// Validate a generic command's sequence index and data length.
fn check_command(seq: u8, data: &CommandData<'_>) -> Result<(), IoError> {
    if seq as usize >= LUT_SEQUENCE_COUNT {
        return Err(IoError::InvalidSequence);
    }
    let valid = match data {
        CommandData::None => true,
        CommandData::Read(buffer) => (1..=IP_FIFO_CAPACITY_BYTES).contains(&buffer.len()),
        CommandData::Write(bytes) => (1..=COMMAND_WRITE_MAX).contains(&bytes.len()),
    };
    if valid {
        Ok(())
    } else {
        Err(IoError::InvalidTransferLength)
    }
}

struct InnerFlexSpi<'d, M: Mode> {
    info: &'static Info,
    dma: Option<DmaState<'d>>,
    /// The index of the chip we're set up to use. The current impl only supports 1 chip at a time
    chip_index: u8,
    flash: FlashConfig,
    _wg: Option<WakeGuard>,
    _phantom: PhantomData<M>,
}

impl<'d, M: Mode> InnerFlexSpi<'d, M> {
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        dma: Option<DmaState<'d>>,
        clock: ClockConfig,
        chip_index: u8,
        flash: FlashConfig,
    ) -> Result<Self, SetupError> {
        if flash.page_size == 0 || flash.page_size > MAX_PAGE_SIZE {
            return Err(SetupError::InvalidPageSize);
        }

        #[cfg(not(feature = "_mcxn"))]
        let parts = {
            let clock_cfg = FlexspiClockConfig {
                power: clock.power,
                source: clock.source,
                div: clock.div,
                instance: T::CLOCK_INSTANCE,
            };
            unsafe { enable_and_reset::<T>(&clock_cfg).map_err(SetupError::ClockSetup)? }
        };
        // SAFETY: the `Peri<T>` token gives exclusive ownership.
        #[cfg(feature = "_mcxn")]
        let parts = unsafe {
            crate::clocks::periph_helpers::enable_flexspi::<T>(clock.source, clock.div)
                .map_err(SetupError::ClockSetup)?
        };

        if chip_index != 0 {
            #[cfg(feature = "defmt")]
            defmt::warn!(
                "Using flexspi with chip index {} is untested and might not work",
                chip_index
            );
        }

        let mut flash_driver = Self {
            info: T::info(),
            dma,
            chip_index,
            flash,
            _wg: parts.wake_guard,
            _phantom: PhantomData,
        };

        flash_driver.initialize()?;

        if M::INTERRUPTS_ENABLED {
            T::Interrupt::unpend();
            unsafe { T::Interrupt::enable() };
        }

        Ok(flash_driver)
    }

    pub fn page_size(&self) -> usize {
        self.flash.page_size
    }

    fn extract_vendor_id(&self) -> Result<u8, IoError> {
        for index in 0..3 {
            let word = self.info.regs.rfdr(index).read().rxdata();
            for byte in word.to_le_bytes() {
                if byte != 0x7f {
                    return Ok(byte);
                }
            }
        }

        Ok(0)
    }

    fn initialize(&mut self) -> Result<(), SetupError> {
        self.configure_controller();
        self.flash_reset()?;
        self.apply_device_mode()?;
        Ok(())
    }

    fn configure_controller(&mut self) {
        self.info.regs.mcr0().write(|r: &mut Mcr0| {
            r.set_mdis(false);
            r.set_rxclksrc(pac::flexspi::Rxclksrc::Val1);
            // Match the SDK's arbitration / low-power defaults. IPGRANTWAIT and
            // AHBGRANTWAIT bound how many (1024-serial-clock) cycles an IP- or
            // AHB-triggered command waits for the sequence-engine grant before a
            // grant-timeout error; the reset value 0 is the shortest window.
            // DOZEEN lets the controller halt when the SoC asserts doze (deep
            // low power). A bare `write` would otherwise leave all three at 0.
            r.set_ipgrantwait(0xff);
            r.set_ahbgrantwait(0xff);
            r.set_dozeen(true);
        });
        self.info.regs.ahbcr().write(|r: &mut Ahbcr| {
            r.set_aparen(false);
            r.set_clrahbrxbuf(false);
            r.set_clrahbtxbuf(false);
            r.set_cachableen(true);
            r.set_bufferableen(true);
            r.set_prefetchen(true);
            r.set_readaddropt(false);
            r.set_resumedisable(false);
            r.set_readszalign(false);
            // AFLASHBASE (AHBCR[31:28], 256 MB-granular) must stay 0 on MCXA577.
            // The SoC bus matrix strips the AHB window base (secure 0x9000_0000 /
            // non-secure 0x8000_0000) and presents the controller a window-relative
            // offset, so there is no base to subtract here. Any non-zero value folds
            // high bits into the internal flash address that then exceed
            // FLSHCR0.FLSHSZ, making every memory-mapped (AHB/XIP) access bus-fault.
            // The NXP SDK likewise never programs this field on this part.
            r.set_aflashbase(0);
        });
        self.info.regs.ahbrxbuf0cr0().write(|r: &mut Ahbrxbuf0cr0| {
            r.set_bufsz(0xff);
            r.set_mstrid(0);
            r.set_priority(0);
            r.set_prefetchen(true);
        });
        // With MCR2[SAMEDEVICEEN] (set at reset) every device takes FLSHA1CRx,
        // so a device other than A1 would be sized and timed from A1's
        // registers. Each device uses its own.
        self.info.regs.mcr2().modify(|r| r.set_samedeviceen(false));
        // The four devices (A1, A2, B1, B2: FLSHCR0[0..4]) share one serial
        // address space, allocated in that order by FLSHCR0[FLSHSZ], which
        // resets to 64 MB for each. Give the other devices no space, so this
        // device starts at serial address 0.
        for index in 0..4 {
            let size = if index == self.chip_index as usize {
                self.flash.flash_size_kbytes
            } else {
                0
            };
            self.info
                .regs
                .flshcr0(index)
                .write(|r: &mut Flshcr0| r.set_flshsz(size));
        }
        self.info
            .regs
            .flshcr1(self.chip_index as usize)
            .write(|r: &mut Flshcr1| {
                r.set_tcss(3);
                r.set_tcsh(3);
                r.set_wa(false);
                r.set_cas(0);
                r.set_csintervalunit(false);
                r.set_csinterval(2);
            });
        self.info
            .regs
            .flshcr2(self.chip_index as usize)
            .write(|r: &mut Flshcr2| {
                r.set_ardseqid(self.flash.read_seq);
                // ARDSEQNUM/AWRSEQNUM are encoded as (sequence count - 1): the
                // controller runs `field + 1` LUT sequences for an AHB-triggered
                // read/write. We define a single sequence per operation, so the
                // field must be 0. The SDK writes `ARDSeqNumber - 1` with
                // ARDSeqNumber == 1, i.e. 0; writing 1 requested two sequences.
                r.set_ardseqnum(0);
                r.set_awrseqid(self.flash.page_program_seq);
                r.set_awrseqnum(0);
                r.set_awrwait(0);
                r.set_awrwaitunit(pac::flexspi::Awrwaitunit::Val0);
                r.set_clrinstrptr(false);
            });
        self.info.regs.flshcr4().write(|r: &mut Flshcr4| {
            // Not a write mask: the bytes of each write are sent exactly,
            // without DQS masking, which NOR flash does not support.
            #[cfg(feature = "_mcxn")]
            r.set_wmopt1(true);
            #[cfg(not(feature = "_mcxn"))]
            r.set_wmopt1(false);
            #[cfg(not(feature = "_mcxn"))]
            r.set_wmopt2b(false);
            r.set_wmena(false);
            r.set_wmenb(false);
        });
        self.info.regs.iptxfcr().modify(|r: &mut Iptxfcr| r.set_txwmrk(0));
        self.info.regs.iprxfcr().modify(|r: &mut Iprxfcr| r.set_rxwmrk(0));

        // Read-strobe (sample clock) delay line. For the loopback RXCLKSRC modes
        // this driver uses (RXCLKSRC = loopback-from-DQS-pad), the SDK programs
        // DLLCR to FLEXSPI_DLLCR_DEFAULT == OVRDEN=1, OVRDVAL=0 -- a fixed,
        // minimal delay -- regardless of the serial clock; only the
        // external-DQS path uses the frequency-dependent DLL. The reset value 0
        // leaves the override path disabled. DLLCR is per port (A = 0, B = 1).
        self.info
            .regs
            .dllcr((self.chip_index >> 1) as usize)
            .write(|r: &mut Dllcr| r.set_ovrden(true));

        self.load_lut(self.flash.lookup_table);
        self.software_reset();
    }

    fn load_lut(&mut self, table: lookup::LookupTable) {
        self.blocking_wait_bus_idle();
        self.set_lut_lock(false);

        for index in 0..LUT_WORD_COUNT {
            self.info.regs.lut(index).write_value(Lut(0));
        }

        for seq_index in 0..16 {
            let words = table.custom_sequence(seq_index as u8).into_words();
            for (word_index, word) in words.iter().enumerate() {
                self.info.regs.lut(4 * seq_index + word_index).write_value(Lut(*word));
            }
        }

        self.set_lut_lock(true);
    }

    fn flash_reset(&mut self) -> Result<(), IoError> {
        let Some(sequence) = self.flash.reset_sequence else {
            return Ok(());
        };

        let table = lookup::LookupTable::new().custom_command(TEMP_SEQUENCE_INDEX, sequence);
        self.load_lut(table);
        self.issue_ip_command(0, TEMP_SEQUENCE_INDEX as usize, 0, None)?;
        self.load_lut(self.flash.lookup_table);
        self.software_reset();
        Ok(())
    }

    fn apply_device_mode(&mut self) -> Result<(), IoError> {
        let Some(command) = self.flash.device_mode_command else {
            return Ok(());
        };

        if command.requires_write_enable {
            self.write_enable()?;
        }

        self.issue_ip_write_command(0, command.seq as usize, &command.payload[..command.len])?;
        self.wait_bus_busy()?;
        self.software_reset();
        Ok(())
    }

    pub fn read_vendor_id(&mut self) -> Result<u8, IoError> {
        self.issue_ip_command(0, self.flash.read_id_seq as usize, 10, None)?;

        self.extract_vendor_id()
    }

    pub fn erase_sector(&mut self, address: u32) -> Result<(), IoError> {
        self.check_in_bounds(address, 1)?;
        self.write_enable()?;
        self.issue_ip_command(address, self.flash.erase_sector_seq as usize, 0, None)?;
        self.wait_bus_busy()?;
        Ok(())
    }

    pub fn read(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), IoError> {
        self.check_in_bounds(address, buffer.len())?;
        let mut offset = 0;

        while offset < buffer.len() {
            let remaining = buffer.len() - offset;
            let chunk = remaining.min(IP_FIFO_CAPACITY_BYTES);

            self.issue_ip_read_command(
                address + offset as u32,
                self.flash.read_seq as usize,
                &mut buffer[offset..offset + chunk],
            )?;

            offset += chunk;
        }

        Ok(())
    }

    pub fn page_program(&mut self, address: u32, data: &[u8]) -> Result<(), IoError> {
        self.check_program(address, data.len())?;

        self.write_enable()?;

        self.issue_ip_write_command(address, self.flash.page_program_seq as usize, data)?;

        self.wait_bus_busy()?;
        Ok(())
    }

    /// Run LUT sequence `seq` with `address` and `data`.
    pub fn command(&mut self, seq: u8, address: u32, data: CommandData<'_>) -> Result<(), IoError> {
        check_command(seq, &data)?;
        match data {
            CommandData::None => self.issue_ip_command(address, seq as usize, 0, None),
            CommandData::Read(buffer) => self.issue_ip_read_command(address, seq as usize, buffer),
            CommandData::Write(bytes) => self.issue_ip_write_command(address, seq as usize, bytes),
        }
    }

    /// Replace LUT sequence `index`, for IP commands and memory-mapped reads
    /// alike.
    pub fn set_sequence(&mut self, index: u8, sequence: lookup::Sequence) -> Result<(), IoError> {
        if index as usize >= LUT_SEQUENCE_COUNT {
            return Err(IoError::InvalidSequence);
        }
        self.flash.lookup_table = self.flash.lookup_table.custom_command(index, sequence);
        self.blocking_wait_bus_idle();
        self.set_lut_lock(false);
        for (word_index, word) in sequence.into_words().iter().enumerate() {
            self.info
                .regs
                .lut(4 * index as usize + word_index)
                .write_value(Lut(*word));
        }
        self.set_lut_lock(true);
        // Prefetched memory-mapped data was read with the old sequence.
        self.info.regs.ahbcr().modify(|r| r.set_clrahbrxbuf(true));
        Ok(())
    }

    /// Total addressable flash size in bytes.
    fn flash_size_bytes(&self) -> u64 {
        self.flash.flash_size_kbytes as u64 * 1024
    }

    /// Reject a read/erase access that runs past the end of the device.
    fn check_in_bounds(&self, address: u32, len: usize) -> Result<(), IoError> {
        if address as u64 + len as u64 > self.flash_size_bytes() {
            return Err(IoError::OutOfBounds);
        }
        Ok(())
    }

    /// Validate a page-program request: non-empty and no larger than a page,
    /// aligned to [`WRITE_GRANULARITY`], not crossing a page boundary, and
    /// within the device.
    fn check_program(&self, address: u32, len: usize) -> Result<(), IoError> {
        if len == 0 || len > self.flash.page_size {
            return Err(IoError::InvalidTransferLength);
        }
        if !(address as usize).is_multiple_of(WRITE_GRANULARITY) || !len.is_multiple_of(WRITE_GRANULARITY) {
            return Err(IoError::Misaligned);
        }
        if (address as usize % self.flash.page_size) + len > self.flash.page_size {
            return Err(IoError::Misaligned);
        }
        self.check_in_bounds(address, len)
    }

    fn write_enable(&mut self) -> Result<(), IoError> {
        self.issue_ip_command(0, self.flash.write_enable_seq as usize, 0, None)
    }

    fn read_status(&mut self) -> Result<u8, IoError> {
        self.issue_ip_command(0, self.flash.read_status_seq as usize, 1, None)?;
        Ok((self.info.regs.rfdr(0).read().rxdata() & 0xff) as u8)
    }

    fn wait_bus_busy(&mut self) -> Result<(), IoError> {
        loop {
            let read_value = self.read_status()?;
            let is_busy = if self.flash.busy_status_polarity {
                (read_value & (1 << self.flash.busy_status_offset)) != 0
            } else {
                (read_value & (1 << self.flash.busy_status_offset)) == 0
            };

            if !is_busy {
                return Ok(());
            }
        }
    }

    fn software_reset(&mut self) {
        self.info.regs.mcr0().modify(|r: &mut Mcr0| r.set_swreset(true));
        while self.info.regs.mcr0().read().swreset() {}
    }

    fn set_lut_lock(&mut self, lock: bool) {
        self.info.regs.lutkey().write_value(Lutkey(LUT_KEY_VALUE));
        self.info
            .regs
            .lutcr()
            .write_value(Lutcr(if lock { 0x01 } else { 0x02 }));
    }

    fn blocking_wait_bus_idle(&self) {
        self.wait_idle();
    }

    fn wait_idle(&self) {
        while !self.info.regs.sts0().read().seqidle() {}
    }

    fn prepare_ip_transfer(&mut self) {
        // Recover from a previous async operation that was cancelled (its future
        // dropped) mid-command -- e.g. the caller wrapped it in `with_timeout`
        // and it elapsed. That can leave the sequence engine non-idle (CS
        // asserted, TX-FIFO underrun), after which a plain `wait_idle()` would
        // spin forever. A software reset forces idle, de-asserts CS, resets the
        // instruction pointer, and flushes the FIFOs; the LUT and controller
        // config survive it (the init path relies on exactly this). A single
        // SEQIDLE sample is authoritative: SEQIDLE only deasserts on a fresh
        // IPCMD trigger and none is pending here, so a still-draining command
        // holds it low rather than reading idle mid-sequence.
        //
        // This is cancel-safety (correctness), not a timeout: *how long* to wait
        // for an operation, and whether to give up, is policy left to the caller
        // (wrap the async op in `with_timeout` with an application-specific
        // budget). The driver only guarantees that a cancelled op does not wedge
        // the next one.
        if !self.info.regs.sts0().read().seqidle() {
            self.software_reset();
        }
        self.wait_idle();
        self.info.pending_events().store(0, Ordering::Release);

        self.info.regs.inten().write(|_| {});
        self.info
            .regs
            .flshcr2(self.chip_index as usize)
            .modify(|r: &mut Flshcr2| r.set_clrinstrptr(true));
        self.info.regs.intr().write(|r: &mut Intr| {
            r.set_ahbcmderr(true);
            r.set_ipcmderr(true);
            r.set_ahbcmdge(true);
            r.set_ipcmdge(true);
            r.set_ipcmddone(true);
        });
        self.info.regs.iptxfcr().modify(|r: &mut Iptxfcr| r.set_clriptxf(true));
        self.info.regs.iprxfcr().modify(|r: &mut Iprxfcr| r.set_clriprxf(true));
    }

    fn wait_ip_command_done(&self) {
        while !self.info.regs.intr().read().ipcmddone() {}
    }

    fn wait_no_ip_error(&self) -> Result<(), IoError> {
        let status = self.info.regs.sts1().read();
        if status.ipcmderrcode() == pac::flexspi::Ipcmderrcode::Val0 {
            Ok(())
        } else {
            Err(IoError::Command {
                error_code: status.ipcmderrcode().into(),
            })
        }
    }

    fn issue_ip_command(
        &mut self,
        address: u32,
        seq_index: usize,
        data_size: u16,
        data: Option<u32>,
    ) -> Result<(), IoError> {
        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(data_size);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        if let Some(word) = data {
            self.info.regs.tfdr(0).write_value(Tfdr(word));
        }

        self.info.regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));
        self.wait_ip_command_done();
        self.wait_idle();
        self.wait_no_ip_error()
    }

    fn issue_ip_write_command(&mut self, address: u32, seq_index: usize, data: &[u8]) -> Result<(), IoError> {
        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(data.len() as u16);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        self.info.regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));

        let tx_watermark = self.info.regs.iptxfcr().read().txwmrk() as usize + 1;
        let mut offset = 0;

        while offset < data.len() {
            while !self.info.regs.intr().read().iptxwe() {}

            let chunk_len = (8 * tx_watermark).min(data.len() - offset);
            for (index, chunk) in data[offset..offset + chunk_len].chunks(4).enumerate() {
                // Pad the trailing partial word with 0xFF.
                let mut word = [0xFFu8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                self.info.regs.tfdr(index).write_value(Tfdr(u32::from_le_bytes(word)));
            }

            offset += chunk_len;
            self.info.regs.intr().write(|r: &mut Intr| r.set_iptxwe(true));
        }

        self.wait_ip_command_done();
        self.wait_idle();
        self.wait_no_ip_error()
    }

    fn issue_ip_read_command(&mut self, address: u32, seq_index: usize, buffer: &mut [u8]) -> Result<(), IoError> {
        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(buffer.len() as u16);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        self.info.regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));
        self.wait_ip_command_done();
        self.wait_idle();
        self.wait_no_ip_error()?;

        for (index, chunk) in buffer.chunks_mut(4).enumerate() {
            let word = self.info.regs.rfdr(index).read().rxdata().to_le_bytes();
            chunk.copy_from_slice(&word[..chunk.len()]);
        }

        Ok(())
    }

    fn bytes_to_words(&self, data: &[u8], words: &mut [u32]) {
        for word in words.iter_mut() {
            *word = 0;
        }

        for (index, chunk) in data.chunks(4).enumerate() {
            let mut raw = [0u8; 4];
            raw[..chunk.len()].copy_from_slice(chunk);
            words[index] = u32::from_le_bytes(raw);
        }
    }

    fn words_to_bytes(&self, words: &[u32], buffer: &mut [u8]) {
        for (chunk, word) in buffer.chunks_mut(4).zip(words.iter()) {
            chunk.copy_from_slice(&word.to_le_bytes()[..chunk.len()]);
        }
    }
}

impl<'d> InnerFlexSpi<'d, Async> {
    pub async fn read_vendor_id_async(&mut self) -> Result<u8, IoError> {
        let _busy = crate::clocks::busy_guard();
        self.issue_ip_command_async(0, self.flash.read_id_seq as usize, 10, None)
            .await?;

        self.extract_vendor_id()
    }

    pub async fn erase_sector_async(&mut self, address: u32) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        self.check_in_bounds(address, 1)?;
        self.write_enable_async().await?;
        self.issue_ip_command_async(address, self.flash.erase_sector_seq as usize, 0, None)
            .await?;
        self.wait_bus_busy_async().await?;

        Ok(())
    }

    pub async fn read_async(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        self.check_in_bounds(address, buffer.len())?;
        let mut offset = 0;

        while offset < buffer.len() {
            let remaining = buffer.len() - offset;
            let dma_chunk = remaining.min(IP_FIFO_CAPACITY_BYTES);

            if self.dma.is_some() && dma_chunk >= 4 {
                let mut words = [0u32; MAX_PAGE_WORDS];
                let word_len = dma_chunk.div_ceil(4);
                self.issue_ip_read_dma(
                    address + offset as u32,
                    self.flash.read_seq as usize,
                    &mut words[..word_len],
                    dma_chunk,
                )
                .await?;
                self.words_to_bytes(&words[..word_len], &mut buffer[offset..offset + dma_chunk]);
                offset += dma_chunk;
                continue;
            }

            let chunk = remaining.min(IP_FIFO_CAPACITY_BYTES);
            self.issue_ip_read_command_async(
                address + offset as u32,
                self.flash.read_seq as usize,
                &mut buffer[offset..offset + chunk],
            )
            .await?;
            offset += chunk;
        }

        Ok(())
    }

    pub async fn page_program_async(&mut self, address: u32, data: &[u8]) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        self.check_program(address, data.len())?;

        self.write_enable_async().await?;

        if self.dma.is_some() && data.len() >= DMA_FIFO_WINDOW_BYTES && data.len().is_multiple_of(DMA_FIFO_WINDOW_BYTES)
        {
            let mut words = [0u32; MAX_PAGE_WORDS];
            let word_len = data.len().div_ceil(4);
            self.bytes_to_words(data, &mut words[..word_len]);
            self.issue_ip_write_dma(
                address,
                self.flash.page_program_seq as usize,
                &words[..word_len],
                data.len(),
            )
            .await?;
        } else {
            self.issue_ip_write_command_async(address, self.flash.page_program_seq as usize, data)
                .await?;
        }

        self.wait_bus_busy_async().await?;
        Ok(())
    }

    pub async fn command_async(&mut self, seq: u8, address: u32, data: CommandData<'_>) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        check_command(seq, &data)?;
        match data {
            CommandData::None => self.issue_ip_command_async(address, seq as usize, 0, None).await,
            CommandData::Read(buffer) => self.issue_ip_read_command_async(address, seq as usize, buffer).await,
            CommandData::Write(bytes) => self.issue_ip_write_command_async(address, seq as usize, bytes).await,
        }
    }

    async fn write_enable_async(&mut self) -> Result<(), IoError> {
        self.issue_ip_command_async(0, self.flash.write_enable_seq as usize, 0, None)
            .await
    }

    async fn read_status_async(&mut self) -> Result<u8, IoError> {
        self.issue_ip_command_async(0, self.flash.read_status_seq as usize, 1, None)
            .await?;
        Ok((self.info.regs.rfdr(0).read().rxdata() & 0xff) as u8)
    }

    async fn wait_bus_busy_async(&mut self) -> Result<(), IoError> {
        loop {
            let read_value = self.read_status_async().await?;
            let is_busy = if self.flash.busy_status_polarity {
                (read_value & (1 << self.flash.busy_status_offset)) != 0
            } else {
                (read_value & (1 << self.flash.busy_status_offset)) == 0
            };

            if !is_busy {
                return Ok(());
            }

            yield_now().await;
        }
    }

    async fn wait_idle_async(&self) {
        while !self.info.regs.sts0().read().seqidle() {
            yield_now().await;
        }
    }

    async fn issue_ip_command_async(
        &mut self,
        address: u32,
        seq_index: usize,
        data_size: u16,
        data: Option<u32>,
    ) -> Result<(), IoError> {
        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(data_size);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        if let Some(word) = data {
            self.info.regs.tfdr(0).write_value(Tfdr(word));
        }

        self.info.regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));
        self.wait_for_command_completion_async().await
    }

    async fn issue_ip_write_command_async(
        &mut self,
        address: u32,
        seq_index: usize,
        data: &[u8],
    ) -> Result<(), IoError> {
        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(data.len() as u16);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        self.info.regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));

        let tx_watermark = self.info.regs.iptxfcr().read().txwmrk() as usize + 1;
        let mut offset = 0;

        while offset < data.len() {
            self.wait_for_tx_watermark_async().await?;

            let chunk_len = (8 * tx_watermark).min(data.len() - offset);
            for (index, chunk) in data[offset..offset + chunk_len].chunks(4).enumerate() {
                // Pad the trailing partial word with 0xFF (see the blocking
                // sibling above for why).
                let mut word = [0xFFu8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                self.info.regs.tfdr(index).write_value(Tfdr(u32::from_le_bytes(word)));
            }

            offset += chunk_len;
            self.info.regs.intr().write(|r: &mut Intr| r.set_iptxwe(true));
        }

        self.wait_for_command_completion_async().await
    }

    async fn issue_ip_read_command_async(
        &mut self,
        address: u32,
        seq_index: usize,
        buffer: &mut [u8],
    ) -> Result<(), IoError> {
        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(buffer.len() as u16);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        self.info.regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));
        self.wait_for_command_completion_async().await?;

        for (index, chunk) in buffer.chunks_mut(4).enumerate() {
            let word = self.info.regs.rfdr(index).read().rxdata().to_le_bytes();
            chunk.copy_from_slice(&word[..chunk.len()]);
        }

        Ok(())
    }

    async fn issue_ip_write_dma(
        &mut self,
        address: u32,
        seq_index: usize,
        data: &[u32],
        data_len: usize,
    ) -> Result<(), IoError> {
        if !data_len.is_multiple_of(DMA_FIFO_WINDOW_BYTES) {
            return Err(IoError::InvalidTransferLength);
        }

        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(data_len as u16);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        let regs = self.info.regs;
        regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));

        let tx_words_per_watermark = 2 * (regs.iptxfcr().read().txwmrk() as usize + 1);
        let mut offset = 0;

        while offset < data.len() {
            self.wait_for_tx_watermark_async().await?;

            let chunk_words = tx_words_per_watermark.min(data.len() - offset);
            let fifo_window =
                unsafe { core::slice::from_raw_parts_mut(regs.tfdr(0).as_ptr() as *mut u32, chunk_words) };
            {
                let dma = self.dma.as_mut().ok_or(IoError::InvalidTransferLength)?;
                // SAFETY: data is borrowed across await;
                // aligned TFDR window is exclusively owned by this controller
                // and chunk_words is bounded by the configured FIFO watermark.
                // Transfer Drop drains pending START and ACTIVE before the data
                // borrow is released; this software-started copy needs no
                // peripheral request-source shutdown.
                let transfer = unsafe {
                    dma.tx_dma
                        .mem_to_mem(&data[offset..offset + chunk_words], fifo_window, DMA_TRANSFER_OPTIONS)
                }?;
                transfer.await?;
            }

            offset += chunk_words;
            regs.intr().write(|r: &mut Intr| r.set_iptxwe(true));
        }

        self.wait_for_command_completion_async().await
    }

    async fn issue_ip_read_dma(
        &mut self,
        address: u32,
        seq_index: usize,
        buffer: &mut [u32],
        data_len: usize,
    ) -> Result<(), IoError> {
        if data_len == 0 || data_len > IP_FIFO_CAPACITY_BYTES {
            return Err(IoError::InvalidTransferLength);
        }

        self.prepare_ip_transfer();

        self.info.regs.ipcr0().write(|r: &mut Ipcr0| r.set_sfar(address));
        self.info.regs.ipcr1().write(|r: &mut Ipcr1| {
            r.set_idatsz(data_len as u16);
            r.set_iseqid(seq_index as u8);
            r.set_iseqnum(0);
            r.set_iparen(false);
        });

        let regs = self.info.regs;
        regs.ipcmd().write(|r: &mut Ipcmd| r.set_trg(true));

        self.wait_for_command_completion_async().await?;

        let fifo_words = data_len.div_ceil(4);
        let fifo_window = unsafe { core::slice::from_raw_parts(regs.rfdr(0).as_ptr() as *const u32, fifo_words) };
        {
            let dma = self.dma.as_mut().ok_or(IoError::InvalidTransferLength)?;
            // SAFETY: command complete, RFDR is readable
            // FIFO window owned by this controller. buffer is held exclusively
            // across the await, and fifo_words is bounded by the FIFO capacity.
            // Transfer Drop drains pending START and ACTIVE before releasing
            // buffer; the software-started copy has no peripheral request owner.
            let transfer = unsafe {
                dma.rx_dma
                    .mem_to_mem(fifo_window, &mut buffer[..fifo_words], DMA_TRANSFER_OPTIONS)
            }?;
            transfer.await?;
        }

        Ok(())
    }

    async fn wait_for_command_completion_async(&mut self) -> Result<(), IoError> {
        let outcome = poll_fn(|cx| {
            self.info.waker().register(cx.waker());

            self.info.regs.inten().write(|w| {
                w.set_ipcmddoneen(true);
                w.set_ipcmdgeen(true);
                w.set_ipcmderren(true);
            });

            let pending_events = self.info.pending_events().load(Ordering::Acquire);
            let status = self.info.regs.intr().read();

            if (pending_events & IRQ_EVENT_COMMAND_GRANT) != 0 || status.ipcmdge() {
                self.info
                    .pending_events()
                    .fetch_and(!IRQ_EVENT_COMMAND_GRANT, Ordering::AcqRel);
                return Poll::Ready(Err(IoError::CommandGrantTimeout));
            }

            if (pending_events & IRQ_EVENT_COMMAND_ERROR) != 0 || status.ipcmderr() {
                return Poll::Ready(self.take_command_error(status.ipcmderr()));
            }

            if (pending_events & IRQ_EVENT_COMMAND_DONE) != 0 || status.ipcmddone() {
                self.info
                    .pending_events()
                    .fetch_and(!IRQ_EVENT_COMMAND_DONE, Ordering::AcqRel);
                return Poll::Ready(Ok(()));
            }

            Poll::Pending
        })
        .await;

        self.info.regs.inten().write(|_| {});
        self.wait_idle_async().await;
        outcome
    }

    /// Consume a pending IP command error: the code the interrupt handler
    /// latched, or, if `INTR[IPCMDERR]` is still set (`in_hardware`), the
    /// code in `STS1`.
    fn take_command_error(&self, in_hardware: bool) -> Result<(), IoError> {
        let latched = self.info.pending_events().fetch_and(
            !(IRQ_EVENT_COMMAND_DONE | IRQ_EVENT_COMMAND_ERROR | IRQ_EVENT_ERROR_CODE_MASK),
            Ordering::AcqRel,
        );
        let code = if in_hardware {
            let code = self.info.regs.sts1().read().ipcmderrcode();
            self.info.regs.intr().write(|w| w.set_ipcmderr(true));
            code
        } else {
            pac::flexspi::Ipcmderrcode::from_bits(
                ((latched & IRQ_EVENT_ERROR_CODE_MASK) >> IRQ_EVENT_ERROR_CODE_SHIFT) as u8,
            )
        };
        Err(IoError::Command {
            error_code: code.into(),
        })
    }

    fn wait_for_tx_watermark_async(&mut self) -> impl Future<Output = Result<(), IoError>> {
        poll_fn(|cx| {
            self.info.waker().register(cx.waker());

            self.info.regs.inten().write(|w| {
                w.set_iptxween(true);
                w.set_ipcmdgeen(true);
                w.set_ipcmderren(true);
            });

            let pending_events = self.info.pending_events().load(Ordering::Acquire);
            let status = self.info.regs.intr().read();

            if (pending_events & IRQ_EVENT_COMMAND_GRANT) != 0 || status.ipcmdge() {
                self.info
                    .pending_events()
                    .fetch_and(!IRQ_EVENT_COMMAND_GRANT, Ordering::AcqRel);
                if status.ipcmdge() {
                    self.info.regs.intr().write(|w| w.set_ipcmdge(true));
                }
                return Poll::Ready(Err(IoError::CommandGrantTimeout));
            }

            if (pending_events & IRQ_EVENT_COMMAND_ERROR) != 0 || status.ipcmderr() {
                return Poll::Ready(self.take_command_error(status.ipcmderr()));
            }

            if (pending_events & IRQ_EVENT_TX_WATERMARK) != 0 || status.iptxwe() {
                self.info
                    .pending_events()
                    .fetch_and(!IRQ_EVENT_TX_WATERMARK, Ordering::AcqRel);
                return Poll::Ready(Ok(()));
            }

            Poll::Pending
        })
    }
}

/// Flexspi driver.
///
/// Use it with [`NorFlash`] to get a normal erase/read/write API.
/// Currently only a single flash chip using all 4 data pins is supported.
///
/// *Note: The driver does allow you to use flash chips on SS pins that are not `A_SS0_B`, but that's untested. It might not work.*
pub struct Flexspi<'d, M: Mode> {
    inner: InnerFlexSpi<'d, M>,
}

impl<'d> Flexspi<'d, Blocking> {
    pub fn new_blocking<T: Instance, P: Port>(
        peri: Peri<'d, T>,
        ss: Peri<'d, impl SsPin<T, P> + 'd>,
        sclk: Peri<'d, impl SclkPin<T, P> + 'd>,
        dqs: Peri<'d, impl DqsPin<T, P> + 'd>,
        data0: Peri<'d, impl Data0Pin<T, P> + 'd>,
        data1: Peri<'d, impl Data1Pin<T, P> + 'd>,
        data2: Peri<'d, impl Data2Pin<T, P> + 'd>,
        data3: Peri<'d, impl Data3Pin<T, P> + 'd>,
        clock: ClockConfig,
        flash: FlashConfig,
    ) -> Result<Self, SetupError> {
        let pulls = flash.pad_pulls;
        ss.mux(pulls.ss);
        sclk.mux(pulls.sclk);
        dqs.mux(pulls.dqs);
        data0.mux(pulls.data[0]);
        data1.mux(pulls.data[1]);
        data2.mux(pulls.data[2]);
        data3.mux(pulls.data[3]);

        Ok(Self {
            inner: InnerFlexSpi::new_inner(peri, None, clock, ss.chip_index(), flash)?,
        })
    }
}

impl<'d> Flexspi<'d, Async> {
    pub fn new_async<T: Instance, P: Port>(
        peri: Peri<'d, T>,
        ss: Peri<'d, impl SsPin<T, P> + 'd>,
        sclk: Peri<'d, impl SclkPin<T, P> + 'd>,
        dqs: Peri<'d, impl DqsPin<T, P> + 'd>,
        data0: Peri<'d, impl Data0Pin<T, P> + 'd>,
        data1: Peri<'d, impl Data1Pin<T, P> + 'd>,
        data2: Peri<'d, impl Data2Pin<T, P> + 'd>,
        data3: Peri<'d, impl Data3Pin<T, P> + 'd>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        clock: ClockConfig,
        flash: FlashConfig,
    ) -> Result<Self, SetupError> {
        let pulls = flash.pad_pulls;
        ss.mux(pulls.ss);
        sclk.mux(pulls.sclk);
        dqs.mux(pulls.dqs);
        data0.mux(pulls.data[0]);
        data1.mux(pulls.data[1]);
        data2.mux(pulls.data[2]);
        data3.mux(pulls.data[3]);

        Ok(Self {
            inner: InnerFlexSpi::new_inner(peri, None, clock, ss.chip_index(), flash)?,
        })
    }

    pub fn new_with_dma<T: Instance, P: Port>(
        peri: Peri<'d, T>,
        ss: Peri<'d, impl SsPin<T, P> + 'd>,
        sclk: Peri<'d, impl SclkPin<T, P> + 'd>,
        dqs: Peri<'d, impl DqsPin<T, P> + 'd>,
        data0: Peri<'d, impl Data0Pin<T, P> + 'd>,
        data1: Peri<'d, impl Data1Pin<T, P> + 'd>,
        data2: Peri<'d, impl Data2Pin<T, P> + 'd>,
        data3: Peri<'d, impl Data3Pin<T, P> + 'd>,
        tx_dma: Peri<'d, impl Channel>,
        rx_dma: Peri<'d, impl Channel>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        clock: ClockConfig,
        flash: FlashConfig,
    ) -> Result<Self, SetupError> {
        let pulls = flash.pad_pulls;
        ss.mux(pulls.ss);
        sclk.mux(pulls.sclk);
        dqs.mux(pulls.dqs);
        data0.mux(pulls.data[0]);
        data1.mux(pulls.data[1]);
        data2.mux(pulls.data[2]);
        data3.mux(pulls.data[3]);

        Ok(Self {
            inner: InnerFlexSpi::new_inner(
                peri,
                Some(DmaState {
                    tx_dma: DmaChannel::new(tx_dma),
                    rx_dma: DmaChannel::new(rx_dma),
                }),
                clock,
                ss.chip_index(),
                flash,
            )?,
        })
    }
}

pub struct NorFlash<'d, M: Mode> {
    flexspi: Flexspi<'d, M>,
}

impl<'d, M: Mode> NorFlash<'d, M> {
    pub fn new(flexspi: Flexspi<'d, M>) -> Self {
        Self { flexspi }
    }

    pub fn page_size(&self) -> usize {
        self.flexspi.inner.page_size()
    }

    pub fn blocking_vendor_id(&mut self) -> Result<u8, IoError> {
        self.flexspi.inner.read_vendor_id()
    }

    pub fn blocking_erase_sector(&mut self, address: u32) -> Result<(), IoError> {
        self.flexspi.inner.erase_sector(address)
    }

    pub fn blocking_read(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), IoError> {
        self.flexspi.inner.read(address, buffer)
    }

    pub fn blocking_page_program(&mut self, address: u32, data: &[u8]) -> Result<(), IoError> {
        self.flexspi.inner.page_program(address, data)
    }

    /// Run any command: LUT sequence `seq` of the configured lookup table,
    /// or one installed with [`set_sequence`](Self::set_sequence), with
    /// `address` for its `RADDR` or `CADDR` instruction and `data` for its
    /// `READ` or `WRITE` instruction.
    ///
    /// The command runs on its own: a command that programs, erases or
    /// writes a register needs [`blocking_write_enable`](Self::blocking_write_enable)
    /// first and [`blocking_wait_ready`](Self::blocking_wait_ready) after.
    /// The address is not checked against the flash size; the controller
    /// rejects one beyond `flash_size_kbytes` with
    /// [`CommandErrorCode::AddressOutOfRange`].
    ///
    /// # Errors
    ///
    /// [`IoError::InvalidSequence`] for `seq` above 15,
    /// [`IoError::InvalidTransferLength`] for data outside the lengths
    /// [`CommandData`] allows, and [`IoError::Command`] when the controller
    /// reports an error.
    pub fn blocking_command(&mut self, seq: u8, address: u32, data: CommandData<'_>) -> Result<(), IoError> {
        self.flexspi.inner.command(seq, address, data)
    }

    /// Run the configured write enable sequence.
    pub fn blocking_write_enable(&mut self) -> Result<(), IoError> {
        self.flexspi.inner.write_enable()
    }

    /// Poll the configured status sequence until the busy bit clears.
    pub fn blocking_wait_ready(&mut self) -> Result<(), IoError> {
        self.flexspi.inner.wait_bus_busy()
    }

    /// Replace LUT sequence `index` (0 to 15). This changes the sequence
    /// that the driver's own operations run at that index: replacing the
    /// `read_seq` sequence, for example, switches [`blocking_read`](Self::blocking_read),
    /// [`read_async`](NorFlash::read_async) and memory-mapped reads to the
    /// new read command, and replacing the read, program and erase
    /// sequences with ones whose `RADDR` takes 32 bits moves them to 4-byte
    /// addresses.
    pub fn set_sequence(&mut self, index: u8, sequence: lookup::Sequence) -> Result<(), IoError> {
        self.flexspi.inner.set_sequence(index, sequence)
    }
}

impl<'d> NorFlash<'d, Async> {
    pub async fn read_vendor_id_async(&mut self) -> Result<u8, IoError> {
        self.flexspi.inner.read_vendor_id_async().await
    }

    pub async fn erase_sector_async(&mut self, address: u32) -> Result<(), IoError> {
        self.flexspi.inner.erase_sector_async(address).await
    }

    pub async fn read_async(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), IoError> {
        self.flexspi.inner.read_async(address, buffer).await
    }

    pub async fn page_program_async(&mut self, address: u32, data: &[u8]) -> Result<(), IoError> {
        self.flexspi.inner.page_program_async(address, data).await
    }

    /// Run any command; see [`blocking_command`](Self::blocking_command).
    pub async fn command_async(&mut self, seq: u8, address: u32, data: CommandData<'_>) -> Result<(), IoError> {
        self.flexspi.inner.command_async(seq, address, data).await
    }

    /// Run the configured write enable sequence.
    pub async fn write_enable_async(&mut self) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        self.flexspi.inner.write_enable_async().await
    }

    /// Poll the configured status sequence until the busy bit clears.
    pub async fn wait_ready_async(&mut self) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        self.flexspi.inner.wait_bus_busy_async().await
    }
}
