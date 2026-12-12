use core::cmp::Reverse;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use embassy_hal_internal::atomic_ring_buffer::RingBuffer;
use embassy_hal_internal::{Peri, PeripheralType};
use maitake_sync::WaitCell;

use crate::clocks::PoweredClock;
#[cfg(feature = "_mcxn")]
use crate::clocks::periph_helpers::Div8;
use crate::clocks::periph_helpers::LpuartClockSel;
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::{Div4, LpuartConfig};
use crate::clocks::{ClockError, Gate, WakeGuard};
use crate::dma::DmaRequest;
use crate::gpio::{AnyPin, SealedPin};
use crate::interrupt;
use crate::pac::lpuart::Idlecfg as IdleConfig;

#[cfg(not(feature = "_mcxn"))]
pub(crate) mod bbq;
mod blocking;
mod buffered;
mod dma;
#[cfg(feature = "_mcxn")]
mod edge_wake;

#[cfg(not(feature = "_mcxn"))]
pub use bbq::{
    BbqConfig, BbqError, BbqHalfParts, BbqInterruptHandler, BbqParts, BbqRxMode, LpuartBbq, LpuartBbqRx, LpuartBbqTx,
};
pub use blocking::Blocking;
pub use buffered::{Buffered, BufferedInterruptHandler};
pub use dma::{Dma, Packet, PacketDmaLpuartRx, RingBufferedLpuartRx};

mod sealed {
    pub trait Sealed {}
}

pub(crate) struct State {
    tx_waker: WaitCell,
    tx_buf: RingBuffer,
    rx_waker: WaitCell,
    rx_buf: RingBuffer,
    tx_rx_refmask: TxRxRefMask,
    /// Functional clock rate in hertz, recorded at construction for baud
    /// changes.
    clock_hz: AtomicU32,
    /// Single-wire half-duplex: TXD carries both directions and `CTRL[TXDIR]`
    /// turns it around.
    single_wire: AtomicBool,
    #[cfg(feature = "_mcxn")]
    edge_wake: edge_wake::EdgeWake,
    /// `STAT` error flags seen by the buffered interrupt handler and not yet
    /// returned by a read.
    rx_error: AtomicU32,
    /// Overrun, framing, parity and noise errors seen by the buffered
    /// interrupt handler.
    rx_error_counts: [AtomicU32; 4],
}

/// Value corresponding to either the Tx or the Rx part of the Uart being active.
#[derive(Clone, Copy)]
#[repr(u8)]
enum TxRxRef {
    Rx = 0b01,
    Tx = 0b10,
}

/// Mask that stores whether a Tx and/or Rx part of the Uart is active.
///
/// Used in constructors and Drop to manage the peripheral lifetime.
struct TxRxRefMask(AtomicU8);

impl TxRxRefMask {
    pub const fn new() -> Self {
        Self(AtomicU8::new(0))
    }

    /// Atomically signal that either the Tx or Rx has been dropped.
    ///
    /// Returns `true` if after this call all parts are inactive.
    pub fn set_inactive_fetch_last(&self, value: TxRxRef) -> bool {
        let value = value as u8;
        self.0.fetch_and(!value, Ordering::AcqRel) & !value == 0
    }

    /// Atomically signal that either the Tx or Rx has been created.
    pub fn set_active(&self, value: TxRxRef) {
        let value = value as u8;
        self.0.fetch_or(value, Ordering::AcqRel);
    }

    /// Atomically determine if either channels have been created, but not dropped. Clears the state.
    ///
    /// Should only be relevant when any of the parts have been leaked using [core::mem::forget].
    pub fn fetch_any_alive_reset(&self) -> bool {
        self.0.swap(0, Ordering::AcqRel) != 0
    }
}

impl Default for State {
    fn default() -> Self {
        Self::new()
    }
}

impl State {
    /// Create a new state instance
    pub const fn new() -> Self {
        Self {
            tx_waker: WaitCell::new(),
            tx_buf: RingBuffer::new(),
            rx_waker: WaitCell::new(),
            rx_buf: RingBuffer::new(),
            tx_rx_refmask: TxRxRefMask::new(),
            clock_hz: AtomicU32::new(0),
            single_wire: AtomicBool::new(false),
            #[cfg(feature = "_mcxn")]
            edge_wake: edge_wake::EdgeWake::new(),
            rx_error: AtomicU32::new(0),
            rx_error_counts: [const { AtomicU32::new(0) }; 4],
        }
    }

    /// Record the `STAT` error flags in `flags`, to be returned by the next
    /// buffered read and counted.
    fn record_rx_errors(&self, flags: u32) {
        self.rx_error.fetch_or(flags, Ordering::Relaxed);
        for (i, flag) in [STAT_OR, STAT_FE, STAT_PF, STAT_NF].into_iter().enumerate() {
            if flags & flag != 0 {
                self.rx_error_counts[i].fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    fn reset_rx_errors(&self) {
        self.rx_error.store(0, Ordering::Relaxed);
        for count in &self.rx_error_counts {
            count.store(0, Ordering::Relaxed);
        }
    }

    /// The most serious error recorded since the last call, clearing them all.
    fn take_rx_error(&self) -> Option<Error> {
        error_from_stat(self.rx_error.swap(0, Ordering::Relaxed))
    }

    fn rx_error_counts(&self) -> RxErrorCounts {
        let [overrun, framing, parity, noise] = self.rx_error_counts.each_ref().map(|c| c.load(Ordering::Relaxed));
        RxErrorCounts {
            overrun,
            framing,
            parity,
            noise,
        }
    }
}

/// Receive errors counted by the buffered driver since it was created. Each
/// count wraps.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxErrorCounts {
    /// Bytes arrived with the receive FIFO full (`STAT[OR]`) and were lost,
    /// along with every byte after them until the flag was cleared.
    pub overrun: u32,
    /// Stop bit read as 0 (`STAT[FE]`).
    pub framing: u32,
    /// Parity mismatch (`STAT[PF]`).
    pub parity: u32,
    /// Noise detected in a received byte (`STAT[NF]`).
    pub noise: u32,
}

/// `STAT` read-write fields (`MSBF`, `RXINV`, `RWUID`, `BRK13`, `LBKDE`),
/// preserved when writing 1 to clear flags.
const STAT_RW: u32 = 0x3e00_0000;
const STAT_IDLE: u32 = 1 << 20;
const STAT_OR: u32 = 1 << 19;
const STAT_NF: u32 = 1 << 18;
const STAT_FE: u32 = 1 << 17;
const STAT_PF: u32 = 1 << 16;
/// The receive error flags of `STAT`.
const STAT_RX_ERRORS: u32 = STAT_OR | STAT_NF | STAT_FE | STAT_PF;

/// Clear the write-1-to-clear `STAT` flags in `flags`, keeping the
/// read-write fields as they are.
fn clear_stat_flags(regs: crate::pac::lpuart::Lpuart, flags: u32) {
    let stat = regs.stat().read().0;
    regs.stat().write(|w| w.0 = (stat & STAT_RW) | flags);
}

/// The most serious receive error in the `STAT` flags `flags`.
fn error_from_stat(flags: u32) -> Option<Error> {
    if flags & STAT_OR != 0 {
        Some(Error::Overrun)
    } else if flags & STAT_PF != 0 {
        Some(Error::Parity)
    } else if flags & STAT_FE != 0 {
        Some(Error::Framing)
    } else if flags & STAT_NF != 0 {
        Some(Error::Noise)
    } else {
        None
    }
}

pub(crate) struct Info {
    pub(crate) regs: crate::pac::lpuart::Lpuart,
    pub(crate) int_disable: fn(),
    pub(crate) int_pend: fn(),
    pub(crate) clock_disable: unsafe fn(),
    /// `n` of the hosting `LP_FLEXCOMMn`, whose ownership is released with the peripheral.
    #[cfg(feature = "_mcxn")]
    pub(crate) flexcomm_index: usize,
}

unsafe impl Sync for Info {}

impl Info {
    #[inline(always)]
    fn regs(&self) -> crate::pac::lpuart::Lpuart {
        self.regs
    }
}

/// The family clock gate of an LPUART instance.
#[cfg(not(feature = "_mcxn"))]
pub(crate) trait InstanceGate: Gate<MrccPeriphConfig = LpuartConfig> {}
#[cfg(not(feature = "_mcxn"))]
impl<T: Gate<MrccPeriphConfig = LpuartConfig>> InstanceGate for T {}
/// The family clock gate of an LPUART instance.
#[cfg(feature = "_mcxn")]
pub(crate) trait InstanceGate: Gate {}
#[cfg(feature = "_mcxn")]
impl<T: Gate> InstanceGate for T {}

pub(crate) trait SealedInstance: InstanceGate {
    fn info() -> &'static Info;
    fn state() -> &'static State;

    #[cfg(not(feature = "_mcxn"))]
    const CLOCK_INSTANCE: crate::clocks::periph_helpers::LpuartInstance;
    const TX_DMA_REQUEST: DmaRequest;
    const RX_DMA_REQUEST: DmaRequest;
    /// `n` of the `LP_FLEXCOMMn` that hosts this LPUART.
    #[cfg(feature = "_mcxn")]
    const FLEXCOMM_INDEX: usize;
    /// The hosting `LP_FLEXCOMMn`, for `PSELID`.
    #[cfg(feature = "_mcxn")]
    const FLEXCOMM: crate::pac::lp_flexcomm::LpFlexcomm;
    const PERF_INT_INCR: fn();
    const PERF_INT_WAKE_INCR: fn();
}

/// Trait for LPUART peripheral instances
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static + Send {
    type Interrupt: interrupt::typelevel::Interrupt;
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_lpuart_instance {
    ($n:expr) => {
        pastey::paste! {
            #[cfg(not(feature = "_mcxn"))]
            $crate::impl_lpuart_instance!($n, [<LPUART $n>]);
            #[cfg(feature = "_mcxn")]
            $crate::impl_lpuart_instance!($n, [<LP_FLEXCOMM $n>]);
        }
    };
    ($n:expr, $irq:ident) => {
        pastey::paste! {
            impl $crate::lpuart::SealedInstance for $crate::peripherals::[<LPUART $n>] {
                fn info() -> &'static $crate::lpuart::Info {
                    use $crate::interrupt::typelevel::Interrupt;

                    static INFO: $crate::lpuart::Info = $crate::lpuart::Info {
                        regs: $crate::pac::[<LPUART $n>],
                        int_pend: $crate::interrupt::typelevel::$irq::pend,
                        int_disable: $crate::interrupt::typelevel::$irq::disable,
                        clock_disable: $crate::clocks::disable::<$crate::peripherals::[<LPUART $n>]>,
                        #[cfg(feature = "_mcxn")]
                        flexcomm_index: $n,
                    };
                    &INFO
                }

                fn state() -> &'static $crate::lpuart::State {
                    static STATE: $crate::lpuart::State = $crate::lpuart::State::new();
                    &STATE
                }

                #[cfg(not(feature = "_mcxn"))]
                const CLOCK_INSTANCE: $crate::clocks::periph_helpers::LpuartInstance
                    = $crate::clocks::periph_helpers::LpuartInstance::[<Lpuart $n>];
                const TX_DMA_REQUEST: $crate::dma::DmaRequest = $crate::dma::DmaRequest::[<Lpuart $n Tx>];
                const RX_DMA_REQUEST: $crate::dma::DmaRequest = $crate::dma::DmaRequest::[<Lpuart $n Rx>];
                #[cfg(feature = "_mcxn")]
                const FLEXCOMM_INDEX: usize = $n;
                #[cfg(feature = "_mcxn")]
                const FLEXCOMM: $crate::pac::lp_flexcomm::LpFlexcomm = $crate::pac::[<LP_FLEXCOMM $n>];
                const PERF_INT_INCR: fn() = $crate::perf_counters::[<incr_interrupt_lpuart $n>];
                const PERF_INT_WAKE_INCR: fn() = $crate::perf_counters::[<incr_interrupt_lpuart $n _wake>];
            }

            impl $crate::lpuart::Instance for $crate::peripherals::[<LPUART $n>] {
                type Interrupt = $crate::interrupt::typelevel::$irq;
            }

            #[cfg(not(feature = "_mcxn"))]
            $crate::impl_lpuart_bbq_instance!($n);
        }
    };
}

/// Perform software reset on the LPUART peripheral
fn perform_software_reset(info: &'static Info) {
    // Software reset - set and clear RST bit (Global register)
    info.regs().global().write(|w| w.set_rst(true));
    info.regs().global().write(|w| w.set_rst(false));
}

/// Disable both transmitter and receiver
fn disable_transceiver(info: &'static Info) {
    info.regs().ctrl().modify(|w| {
        w.set_te(false);
        w.set_re(false);
    });
}

/// Calculate and configure baudrate settings
fn configure_baudrate(info: &'static Info, baudrate_bps: u32, clock_freq: u32) -> Result<(), Error> {
    let (osr, sbr) = calculate_baudrate(baudrate_bps, clock_freq)?;

    // Configure BAUD register
    info.regs().baud().modify(|w| {
        // Clear and set OSR
        w.set_osr((osr - 1).into());
        // Clear and set SBR
        w.set_sbr(sbr);
        // Set BOTHEDGE if OSR is between 4 and 7
        w.set_bothedge(osr > 3 && osr < 8);
    });

    Ok(())
}

/// See [`Lpuart::set_baudrate`].
fn set_baudrate(info: &'static Info, state: &'static State, baudrate_bps: u32) -> Result<(), Error> {
    let (osr, sbr) = calculate_baudrate(baudrate_bps, state.clock_hz.load(Ordering::Relaxed))?;
    with_transceiver_disabled(info, || {
        info.regs().baud().modify(|w| {
            w.set_osr((osr - 1).into());
            w.set_sbr(sbr);
            w.set_bothedge(osr > 3 && osr < 8);
        })
    });
    Ok(())
}

/// See [`Lpuart::set_parity`].
fn set_parity(info: &'static Info, parity_mode: Option<bool>) -> Result<(), Error> {
    let ctrl = info.regs().ctrl().read();
    let nine_data_bits = ctrl.m() && !ctrl.pe();
    if nine_data_bits && parity_mode.is_some() {
        return Err(Error::InvalidArgument);
    }
    with_transceiver_disabled(info, || {
        info.regs().ctrl().modify(|w| {
            // With parity, M adds the parity bit to the eight data bits.
            w.set_m(nine_data_bits || parity_mode.is_some());
            w.set_pe(parity_mode.is_some());
            w.set_pt(parity_mode.unwrap_or(false));
        })
    });
    Ok(())
}

/// Run `f` with the transmitter and receiver disabled, as BAUD and the CTRL
/// frame-format bits require, after the last queued character has been sent.
/// Characters already in the RX FIFO are kept.
fn with_transceiver_disabled<R>(info: &'static Info, f: impl FnOnce() -> R) -> R {
    wait_for_tx_complete(info);
    let ctrl = info.regs().ctrl().read();
    let (te, re) = (ctrl.te(), ctrl.re());
    disable_transceiver(info);
    while {
        let ctrl = info.regs().ctrl().read();
        ctrl.te() || ctrl.re()
    } {}
    let result = f();
    enable_transceiver(info, te, re);
    result
}

/// Configure frame format (stop bits, data bits)
fn configure_frame_format(info: &'static Info, config: &Config) {
    // Configure stop bits
    info.regs().baud().modify(|w| w.set_sbns(config.stop_bits_count));

    // Clear M10 for now (10-bit mode)
    info.regs().baud().modify(|w| w.set_m10(false));
}

/// Configure control settings (parity, data bits, idle config, pin swap)
fn configure_control_settings(info: &'static Info, config: &Config) {
    info.regs().ctrl().modify(|w| {
        // Parity configuration
        if let Some(parity) = config.parity_mode {
            w.set_pe(true);
            w.set_pt(parity);
        } else {
            w.set_pe(false);
        };

        // Allow the lpuart to wake from deep sleep if configured to
        // work in deep sleep mode.
        //
        // NOTE: this is the default state, and setting DOZEEN to true
        // seems to actively *stop* the uart, regardless of whether automatic clock
        // gating is used, or if the device never goes to deep sleep at all (e.g.
        // in WfeUngated configuration). For now, let's not touch this unless we
        // actually need to, e.g. *forcing* the lpuart to sleep!
        #[cfg(not(feature = "_mcxn"))]
        w.set_dozeen(false);

        // Data bits configuration
        match config.data_bits_count {
            false => {
                if config.parity_mode.is_some() {
                    w.set_m(true); // 8 data + 1 parity = 9 bits
                } else {
                    w.set_m(false); // 8 data bits only
                }
            }
            true => w.set_m(true),
        };

        // Idle configuration
        w.set_idlecfg(config.rx_idle_config);
        w.set_ilt(config.rx_idle_type);

        // Swap TXD/RXD if configured
        #[cfg(not(feature = "_mcxn"))]
        if config.swap_txd_rxd {
            w.set_swap(true);
        } else {
            w.set_swap(false);
        }
    });
}

/// Configure FIFO settings and watermarks
fn configure_fifo(info: &'static Info, config: &Config) {
    // Configure WATER register for FIFO watermarks
    info.regs().water().write(|w| {
        w.set_rxwater(config.rx_fifo_watermark);
        w.set_txwater(config.tx_fifo_watermark);
    });

    // Enable TX/RX FIFOs
    info.regs().fifo().modify(|w| {
        w.set_txfe(true);
        w.set_rxfe(true);
    });

    // Flush FIFOs
    info.regs().fifo().modify(|w| {
        w.set_txflush(true);
        w.set_rxflush(true);
    });
}

/// Clear all status flags
fn clear_all_status_flags(info: &'static Info) {
    info.regs().stat().modify(|_w| {
        // Write back all values, clearing the W1C fields implicitly.
    });
}

/// Configure hardware flow control if enabled
fn configure_flow_control(info: &'static Info, enable_tx_cts: bool, enable_rx_rts: bool, config: &Config) {
    if enable_rx_rts || enable_tx_cts {
        info.regs().modir().modify(|w| {
            w.set_txctsc(config.tx_cts_config);
            w.set_txctssrc(config.tx_cts_source);
            w.set_rxrtse(enable_rx_rts);
            w.set_txctse(enable_tx_cts);
        });
    }
}

/// Configure bit order (MSB first or LSB first)
fn configure_bit_order(info: &'static Info, msb_first: bool) {
    info.regs().stat().modify(|w| w.set_msbf(msb_first));
}

/// Enable transmitter and/or receiver based on configuration
fn enable_transceiver(info: &'static Info, enable_tx: bool, enable_rx: bool) {
    info.regs().ctrl().modify(|w| {
        if enable_tx {
            w.set_te(true);
        }
        if enable_rx {
            w.set_re(true);
        }
    });
}

// Calculate the best OSR and SBR values for the desired baud rate and
// source clock frequency. The calculation is biased towards lowest
// possible diff and highest possible OSR value. A larger OSR favors
// better noise tolerance, so in case of a tie, we break the tie by
// largest OSR.
//
// Note that we compute and return OSR+1, the
// caller is responsible for subtracting 1 when writing to the
// register, as the hardware expects OSR-1.
fn calculate_baudrate(baudrate: u32, src_clock_hz: u32) -> Result<(u8, u16), Error> {
    (4..=32)
        .flat_map(|osr| {
            // Ideal SBR
            let ideal_sbr = (src_clock_hz / (baudrate * osr)) as i32;

            // Search through a small window around the ideal SBR to
            // find the best match.
            (-2..=2i32).filter_map(move |delta| {
                let sbr = ideal_sbr + delta;

                if (1..=0x1fff).contains(&sbr) {
                    let sbr = sbr as u32;
                    let calculated_baud = src_clock_hz / (osr * sbr);
                    let diff = calculated_baud.abs_diff(baudrate);
                    (diff <= (baudrate / 100) * 3).then_some((diff, osr, sbr))
                } else {
                    None
                }
            })
        })
        .min_by_key(|&(diff, osr, _)| (diff, Reverse(osr)))
        .map(|(_, osr, sbr)| (osr as u8, sbr as u16))
        .ok_or(Error::UnsupportedBaudrate)
}

/// In single-wire mode, drive TXD before transmitting.
fn single_wire_drive(info: &'static Info, state: &'static State) {
    if state.single_wire.load(Ordering::Relaxed) {
        info.regs().ctrl().modify(|w| w.set_txdir(true));
    }
}

/// In single-wire mode, release TXD to the receiver. Call once the last
/// character has shifted out (`STAT[TC]`).
fn single_wire_release(info: &'static Info, state: &'static State) {
    if state.single_wire.load(Ordering::Relaxed) {
        info.regs().ctrl().modify(|w| w.set_txdir(false));
    }
}

/// Wait for all transmit operations to complete
fn wait_for_tx_complete(info: &'static Info) {
    while !tx_complete(info) {}
}

/// Whether the transmitter has nothing left to send: the TX FIFO is empty and
/// the last character has shifted out (`STAT[TC]`).
///
/// In single-wire mode TXD is released (`CTRL[TXDIR]` = 0) only once that is
/// so, and TC can then stay clear: enabling TE queues an idle preamble, which
/// waits for TXD to be driven again.
fn tx_complete(info: &'static Info) -> bool {
    let regs = info.regs();
    let ctrl = regs.ctrl().read();
    if ctrl.loops() && ctrl.rsrc() && !ctrl.txdir() {
        return true;
    }
    regs.water().read().txcount() == 0 && regs.stat().read().tc()
}

fn check_and_clear_rx_errors(info: &'static Info) -> Result<(), Error> {
    let stat = info.regs().stat().read().0;
    let errors = stat & STAT_RX_ERRORS;
    if errors != 0 {
        info.regs().stat().write(|w| w.0 = (stat & STAT_RW) | errors);
    }
    // Overrun first: it keeps the other flags from setting.
    error_from_stat(errors).map_or(Ok(()), Err)
}

fn has_rx_data_pending(info: &'static Info) -> bool {
    if info.regs().param().read().rxfifo() > 0 {
        // FIFO is available - check RXCOUNT in WATER register
        info.regs().water().read().rxcount() > 0
    } else {
        // No FIFO - check RDRF flag in STAT register
        info.regs().stat().read().rdrf()
    }
}

impl<T: SealedPin> sealed::Sealed for T {}

pub trait TxPin<T: Instance>: Into<AnyPin> + sealed::Sealed + PeripheralType {
    const MUX: crate::gpio::Mux;
    /// convert the pin to appropriate function for Lpuart Tx  usage
    fn as_tx(&self);
}

pub trait RxPin<T: Instance>: Into<AnyPin> + sealed::Sealed + PeripheralType {
    const MUX: crate::gpio::Mux;
    /// convert the pin to appropriate function for Lpuart Rx  usage
    fn as_rx(&self);
}

pub trait CtsPin<T: Instance>: Into<AnyPin> + sealed::Sealed + PeripheralType {
    const MUX: crate::gpio::Mux;
    /// convert the pin to appropriate function for Lpuart Cts usage
    fn as_cts(&self);
}

pub trait RtsPin<T: Instance>: Into<AnyPin> + sealed::Sealed + PeripheralType {
    const MUX: crate::gpio::Mux;
    /// convert the pin to appropriate function for Lpuart Rts usage
    fn as_rts(&self);
}

/// TXD on FC_P2, for LPUARTn sharing `LP_FLEXCOMMn` with LPI2Cn.
///
/// See [`Lpuart::new_blocking_shared`].
#[cfg(feature = "_mcxn")]
pub trait SharedTxPin<T: Instance>: Into<AnyPin> + sealed::Sealed + PeripheralType {
    /// convert the pin to appropriate function for shared Lpuart Tx usage
    fn as_shared_tx(&self);
}

/// RXD on FC_P3, for LPUARTn sharing `LP_FLEXCOMMn` with LPI2Cn.
///
/// See [`Lpuart::new_blocking_shared`].
#[cfg(feature = "_mcxn")]
pub trait SharedRxPin<T: Instance>: Into<AnyPin> + sealed::Sealed + PeripheralType {
    /// convert the pin to appropriate function for shared Lpuart Rx usage
    fn as_shared_rx(&self);
}

/// The `LP_FLEXCOMMn` function an LPUART driver claims.
#[cfg(feature = "_mcxn")]
type FlexcommFunction = crate::clocks::periph_helpers::FlexcommFunction;
#[cfg(not(feature = "_mcxn"))]
type FlexcommFunction = ();

/// LPUARTn alone on its `LP_FLEXCOMMn`, with TXD/RXD on FC_P1/FC_P0.
#[cfg(feature = "_mcxn")]
const UART_ALONE: FlexcommFunction = FlexcommFunction::Uart;
#[cfg(not(feature = "_mcxn"))]
const UART_ALONE: FlexcommFunction = ();

#[doc(hidden)]
#[macro_export]
macro_rules! impl_lpuart_pin {
    // In the UART and I2C personality, FC_P2 (RTS_B alone) carries TXD and
    // FC_P3 (CTS_B alone) carries RXD, on the same pad mux.
    ($inst:ident, $pin:ident, $alt:ident, SHARED_TXD) => {
        impl $crate::lpuart::SharedTxPin<$crate::peripherals::$inst> for $crate::peripherals::$pin {
            fn as_shared_tx(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_slew_rate($crate::gpio::SlewRate::Fast.into());
                self.set_drive_strength($crate::gpio::DriveStrength::Normal.into());
                self.set_function($crate::gpio::Mux::$alt);
                self.set_enable_input_buffer(false);
            }
        }
    };
    ($inst:ident, $pin:ident, $alt:ident, SHARED_RXD) => {
        impl $crate::lpuart::SharedRxPin<$crate::peripherals::$inst> for $crate::peripherals::$pin {
            fn as_shared_rx(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_function($crate::gpio::Mux::$alt);
                self.set_enable_input_buffer(true);
            }
        }
    };
    ($inst:ident, $pin:ident, $alt:ident, TXD) => {
        impl $crate::lpuart::TxPin<$crate::peripherals::$inst> for $crate::peripherals::$pin {
            const MUX: $crate::gpio::Mux = $crate::gpio::Mux::$alt;
            fn as_tx(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_slew_rate($crate::gpio::SlewRate::Fast.into());
                self.set_drive_strength($crate::gpio::DriveStrength::Normal.into());
                self.set_function(<Self as $crate::lpuart::TxPin<$crate::peripherals::$inst>>::MUX);
                self.set_enable_input_buffer(false);
            }
        }
    };
    ($inst:ident, $pin:ident, $alt:ident, RXD) => {
        impl $crate::lpuart::RxPin<$crate::peripherals::$inst> for $crate::peripherals::$pin {
            const MUX: $crate::gpio::Mux = $crate::gpio::Mux::$alt;
            fn as_rx(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_function(<Self as $crate::lpuart::RxPin<$crate::peripherals::$inst>>::MUX);
                self.set_enable_input_buffer(true);
            }
        }
    };
    ($inst:ident, $pin:ident, $alt:ident, CTS_B) => {
        impl $crate::lpuart::CtsPin<$crate::peripherals::$inst> for $crate::peripherals::$pin {
            const MUX: $crate::gpio::Mux = $crate::gpio::Mux::$alt;
            fn as_cts(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_function(<Self as $crate::lpuart::CtsPin<$crate::peripherals::$inst>>::MUX);
                self.set_enable_input_buffer(true);
            }
        }
    };
    ($inst:ident, $pin:ident, $alt:ident, RTS_B) => {
        impl $crate::lpuart::RtsPin<$crate::peripherals::$inst> for $crate::peripherals::$pin {
            const MUX: $crate::gpio::Mux = $crate::gpio::Mux::$alt;
            fn as_rts(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_slew_rate($crate::gpio::SlewRate::Fast.into());
                self.set_drive_strength($crate::gpio::DriveStrength::Normal.into());
                self.set_function(<Self as $crate::lpuart::RtsPin<$crate::peripherals::$inst>>::MUX);
                self.set_enable_input_buffer(false);
            }
        }
    };
}

/// LPUART error types
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// DMA transfer failed.
    Dma(crate::dma::TransferErrors),
    /// Read error
    Read,
    /// Buffer overflow
    Overrun,
    /// Noise error
    Noise,
    /// Framing error
    Framing,
    /// Parity error
    Parity,
    /// Failure
    Fail,
    /// Invalid argument
    InvalidArgument,
    /// Lpuart baud rate cannot be supported with the given clock
    UnsupportedBaudrate,
    /// RX FIFO Empty
    RxFifoEmpty,
    /// TX FIFO Full
    TxFifoFull,
    /// TX Busy
    TxBusy,
    /// Clock Error
    ClockSetup(ClockError),
    /// Other internal errors or unexpected state.
    Other,
}

impl From<crate::dma::InvalidParameters> for Error {
    fn from(_value: crate::dma::InvalidParameters) -> Self {
        Error::Other
    }
}

impl From<maitake_sync::Closed> for Error {
    fn from(_value: maitake_sync::Closed) -> Self {
        Error::Other
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Dma(e) => write!(f, "DMA transfer failed: {:?}", e),
            Error::Read => write!(f, "Read error"),
            Error::Overrun => write!(f, "Buffer overflow"),
            Error::Noise => write!(f, "Noise error"),
            Error::Framing => write!(f, "Framing error"),
            Error::Parity => write!(f, "Parity error"),
            Error::Fail => write!(f, "Failure"),
            Error::InvalidArgument => write!(f, "Invalid argument"),
            Error::UnsupportedBaudrate => write!(f, "Unsupported baud rate"),
            Error::RxFifoEmpty => write!(f, "RX FIFO empty"),
            Error::TxFifoFull => write!(f, "TX FIFO full"),
            Error::TxBusy => write!(f, "TX busy"),
            Error::ClockSetup(e) => write!(f, "Clock setup error: {:?}", e),
            Error::Other => write!(f, "Other error"),
        }
    }
}

impl core::error::Error for Error {}

/// Lpuart config
#[derive(Clone, Copy)]
pub struct Config {
    /// Power state required for this peripheral. On MCXN,
    /// [`PoweredClock::AlwaysEnabled`] keeps the source running in Deep
    /// Sleep instead of holding a wake guard, so a receiver can wait for its
    /// first byte with the chip in Deep Sleep, and that byte wakes it.
    pub power: PoweredClock,
    /// Clock source
    pub source: LpuartClockSel,
    /// Clock divisor
    #[cfg(not(feature = "_mcxn"))]
    pub div: Div4,
    /// Clock divisor
    #[cfg(feature = "_mcxn")]
    pub div: Div8,
    /// Baud rate in bits per second
    pub baudrate_bps: u32,
    /// Parity: `None` disables it, `Some(false)` selects even parity, and
    /// `Some(true)` selects odd parity.
    pub parity_mode: Option<bool>,
    /// Data-bit mode: `false` selects eight bits and `true` selects nine bits.
    pub data_bits_count: bool,
    /// Bit order: `false` sends LSB first and `true` sends MSB first.
    pub msb_first: bool,
    /// Stop bits: `false` selects one stop bit and `true` selects two.
    pub stop_bits_count: bool,
    /// TX FIFO watermark
    pub tx_fifo_watermark: u8,
    /// RX FIFO watermark
    pub rx_fifo_watermark: u8,
    /// CTS source: `false` uses the CTS_B pin and `true` uses the internal
    /// receiver address-match result.
    pub tx_cts_source: bool,
    /// CTS sampling: `false` samples at the start of each character and `true`
    /// samples when the transmitter is idle.
    pub tx_cts_config: bool,
    /// Idle detection: `false` counts after the start bit and `true` counts
    /// after the stop bit.
    pub rx_idle_type: bool,
    /// RX IDLE configuration
    pub rx_idle_config: IdleConfig,
    /// Swap TXD and RXD pins. MCXN's LPUART has no pin swap.
    #[cfg(not(feature = "_mcxn"))]
    pub swap_txd_rxd: bool,
    /// Wake from Deep Sleep on receive activity, losing the first data
    /// (buffered mode only, with `power` left at
    /// [`PoweredClock::NormalEnabledDeepSleepDisabled`]).
    ///
    /// The driver then holds no wake guard while idle: the transmitter keeps
    /// the chip awake only while it sends, and the receiver from an edge on
    /// RXD until the line has been idle for this many bit times (1 to
    /// 16383). The functional clock stops in Deep Sleep, so when an edge
    /// wakes the chip from Deep Sleep, everything received until the line
    /// is first idle for two character times is discarded, and counted by
    /// `wake_drops`. A sender can wake the chip with a first message and
    /// follow it, after that gap and within the idle time, with data that
    /// arrives intact.
    #[cfg(feature = "_mcxn")]
    pub wake_on_rx_edge: Option<u16>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            baudrate_bps: 115_200u32,
            parity_mode: None,
            data_bits_count: false,
            msb_first: false,
            stop_bits_count: false,
            tx_fifo_watermark: 0,
            rx_fifo_watermark: 1,
            tx_cts_source: false,
            tx_cts_config: false,
            rx_idle_type: false,
            rx_idle_config: IdleConfig::Idle1,
            #[cfg(not(feature = "_mcxn"))]
            swap_txd_rxd: false,
            power: PoweredClock::NormalEnabledDeepSleepDisabled,
            #[cfg(not(feature = "_mcxn"))]
            source: LpuartClockSel::FroLfDiv,
            #[cfg(not(feature = "_mcxn"))]
            div: Div4::no_div(),
            #[cfg(feature = "_mcxn")]
            source: LpuartClockSel::Fro12m,
            #[cfg(feature = "_mcxn")]
            div: Div8::no_div(),
            #[cfg(feature = "_mcxn")]
            wake_on_rx_edge: None,
        }
    }
}

/// Driver mode.
#[allow(private_bounds)]
pub trait Mode: sealed::Sealed {}

/// Lpuart driver.
pub struct Lpuart<'a, M: Mode> {
    tx: LpuartTx<'a, M>,
    rx: LpuartRx<'a, M>,
}

struct TxPins<'a> {
    tx_pin: Peri<'a, AnyPin>,
    cts_pin: Option<Peri<'a, AnyPin>>,
}

impl<'a> TxPins<'a> {
    #[cfg(not(feature = "_mcxn"))]
    fn take(self) -> (Peri<'a, AnyPin>, Option<Peri<'a, AnyPin>>) {
        unsafe {
            let tx_pin = self.tx_pin.clone_unchecked();
            let cts_pin = self.cts_pin.as_ref().map(|p| p.clone_unchecked());
            core::mem::forget(self);
            (tx_pin, cts_pin)
        }
    }
}

struct RxPins<'a> {
    /// `None` in single-wire mode, where the receiver listens on TXD.
    rx_pin: Option<Peri<'a, AnyPin>>,
    rts_pin: Option<Peri<'a, AnyPin>>,
}

impl<'a> RxPins<'a> {
    /// Hand back the pins without disabling them. Only BBQ receivers call
    /// this, and they always own an RX pin.
    #[cfg(not(feature = "_mcxn"))]
    fn take(self) -> (Peri<'a, AnyPin>, Option<Peri<'a, AnyPin>>) {
        unsafe {
            let rx_pin = self
                .rx_pin
                .as_ref()
                .expect("BBQ receivers own an RX pin")
                .clone_unchecked();
            let rts_pin = self.rts_pin.as_ref().map(|p| p.clone_unchecked());
            core::mem::forget(self);
            (rx_pin, rts_pin)
        }
    }
}

impl Drop for TxPins<'_> {
    fn drop(&mut self) {
        self.tx_pin.set_as_disabled();
        if let Some(cts_pin) = &self.cts_pin {
            cts_pin.set_as_disabled();
        }
    }
}

impl Drop for RxPins<'_> {
    fn drop(&mut self) {
        if let Some(rx_pin) = &self.rx_pin {
            rx_pin.set_as_disabled();
        }
        if let Some(rts_pin) = &self.rts_pin {
            rts_pin.set_as_disabled();
        }
    }
}

/// Lpuart TX driver.
pub struct LpuartTx<'a, M: Mode> {
    info: &'static Info,
    state: &'static State,
    // Holds the DMA channels in DMA modes, which MCXN does not have yet.
    #[cfg_attr(feature = "_mcxn", allow(dead_code))]
    mode: M,
    _tx_pins: TxPins<'a>,
    _wg: Option<WakeGuard>,
    _phantom: PhantomData<&'a mut ()>,
}

/// Lpuart Rx driver.
pub struct LpuartRx<'a, M: Mode> {
    info: &'static Info,
    state: &'static State,
    // Holds the DMA channels in DMA modes, which MCXN does not have yet.
    #[cfg_attr(feature = "_mcxn", allow(dead_code))]
    mode: M,
    _rx_pins: RxPins<'a>,
    _wg: Option<WakeGuard>,
    _phantom: PhantomData<&'a mut ()>,
}

#[cfg(not(feature = "_mcxn"))]
fn disable_peripheral(info: &'static Info) {
    // Clear all status flags
    clear_all_status_flags(info);

    // Disable interrupts at the NVIC level
    (info.int_disable)();

    // Disable the module - clear all CTRL register bits
    info.regs().ctrl().write(|w| w.0 = 0);

    // Gate the peripheral clock
    unsafe {
        (info.clock_disable)();
    }
}

#[cfg(feature = "_mcxn")]
fn disable_peripheral(info: &'static Info) {
    clear_all_status_flags(info);
    info.regs().ctrl().write(|w| w.0 = 0);

    // The interrupt line and the bus clock belong to the whole LP_FLEXCOMMn,
    // which LPI2Cn may still be using.
    // A new owner must not claim the block before the last owner gates it.
    critical_section::with(|_| {
        if crate::clocks::periph_helpers::release_flexcomm(info.flexcomm_index, FlexcommFunction::Uart) {
            (info.int_disable)();
            unsafe {
                (info.clock_disable)();
            }
        }
    });
}

impl<M: Mode> Drop for LpuartTx<'_, M> {
    fn drop(&mut self) {
        // Wait for TX operations to complete. We cannot load more items
        // into the fifo as we have exclusive access to the LpuartTx
        wait_for_tx_complete(self.info);

        // Disable transmit interrupts to prevent usage of the buffer space
        cortex_m::interrupt::free(|_| {
            self.info.regs().ctrl().modify(|w| w.set_tie(false));
        });

        // De-init the tx buffer, as once '_ ends we no longer can guarantee
        // our usage of the buffer is sound.
        unsafe {
            self.state.tx_buf.deinit();
        }

        #[cfg(feature = "_mcxn")]
        self.state.edge_wake.stop_tx();

        if self.state.tx_rx_refmask.set_inactive_fetch_last(TxRxRef::Tx) {
            disable_peripheral(self.info);
        }
    }
}

impl<M: Mode> Drop for LpuartRx<'_, M> {
    fn drop(&mut self) {
        // Disable receive interrupts to prevent future usage of the buffer space
        cortex_m::interrupt::free(|_| {
            self.info.regs().ctrl().modify(|w| {
                w.set_rie(false); // RX interrupt
                w.set_ilie(false); // Idle line interrupt
                w.set_orie(false); // Overrun interrupt
                w.set_peie(false); // Parity error interrupt
                w.set_feie(false); // Framing error interrupt
                w.set_neie(false); // Noise error interrupt
            });
        });

        // De-init the rx buffer, as once '_ ends we no longer can guarantee
        // our usage of the buffer is sound.
        unsafe {
            self.state.rx_buf.deinit();
        }

        #[cfg(feature = "_mcxn")]
        self.state.edge_wake.stop_rx(self.info.regs());

        if self.state.tx_rx_refmask.set_inactive_fetch_last(TxRxRef::Rx) {
            disable_peripheral(self.info);
        }
    }
}

impl<'a, M: Mode> Lpuart<'a, M> {
    fn init<T: Instance>(
        enable_tx: bool,
        enable_rx: bool,
        enable_tx_cts: bool,
        enable_rx_rts: bool,
        config: Config,
    ) -> Result<Option<WakeGuard>, Error> {
        Self::init_for::<T>(UART_ALONE, enable_tx, enable_rx, enable_tx_cts, enable_rx_rts, config)
    }

    #[cfg_attr(not(feature = "_mcxn"), allow(unused_variables))]
    fn init_for<T: Instance>(
        function: FlexcommFunction,
        enable_tx: bool,
        enable_rx: bool,
        enable_tx_cts: bool,
        enable_rx_rts: bool,
        config: Config,
    ) -> Result<Option<WakeGuard>, Error> {
        // Check if the peripheral was leaked using [core::mem::forget], and clean up the peripheral.
        if T::state().tx_rx_refmask.fetch_any_alive_reset() {
            disable_peripheral(T::info());
        }
        #[cfg(feature = "_mcxn")]
        T::state().edge_wake.forget();
        // Buffered constructors take this option out before calling here.
        #[cfg(feature = "_mcxn")]
        if config.wake_on_rx_edge.is_some() {
            return Err(Error::InvalidArgument);
        }

        // Enable clocks
        #[cfg(not(feature = "_mcxn"))]
        let parts = {
            let conf = LpuartConfig {
                power: config.power,
                source: config.source,
                div: config.div,
                instance: T::CLOCK_INSTANCE,
            };
            unsafe { crate::clocks::enable_and_reset::<T>(&conf).map_err(Error::ClockSetup)? }
        };
        // The LPUART registers are unreachable until the hosting LP_FLEXCOMM
        // selects its UART personality.
        #[cfg(feature = "_mcxn")]
        let (parts, owner) = unsafe {
            crate::clocks::periph_helpers::enable_flexcomm::<T>(
                T::FLEXCOMM_INDEX,
                T::FLEXCOMM,
                function,
                config.source,
                config.div,
                Some(config.power),
            )
            .map_err(Error::ClockSetup)?
        };

        // Perform initialization sequence
        perform_software_reset(T::info());
        disable_transceiver(T::info());
        configure_baudrate(T::info(), config.baudrate_bps, parts.freq)?;
        T::state().clock_hz.store(parts.freq, Ordering::Relaxed);
        configure_frame_format(T::info(), &config);
        configure_control_settings(T::info(), &config);
        configure_fifo(T::info(), &config);
        clear_all_status_flags(T::info());
        configure_flow_control(T::info(), enable_tx_cts, enable_rx_rts, &config);
        configure_bit_order(T::info(), config.msb_first);
        enable_transceiver(T::info(), enable_tx, enable_rx);

        // Held until `disable_peripheral` runs for the last dropped half.
        #[cfg(feature = "_mcxn")]
        owner.forget();
        T::state().single_wire.store(false, Ordering::Relaxed);

        Ok(parts.wake_guard)
    }

    /// Switch an LPUART initialized with its receiver disabled to single-wire
    /// half-duplex (RM 66.5.2.6.4), then enable the receiver.
    ///
    /// The receiver listens on TXD, and TXD starts as an input. Anything the
    /// receiver latched from its RXD input before the switch is discarded.
    fn enter_single_wire<T: Instance>() {
        let info = T::info();
        with_transceiver_disabled(info, || {
            info.regs().ctrl().modify(|w| {
                w.set_loops(true);
                w.set_rsrc(true);
                w.set_txdir(false);
            });
            info.regs().fifo().modify(|w| w.set_rxflush(true));
            clear_all_status_flags(info);
        });
        T::state().single_wire.store(true, Ordering::Relaxed);
        enable_transceiver(info, false, true);
    }

    /// Change the baud rate, keeping the functional clock chosen at
    /// construction.
    ///
    /// Waits for the characters already in the TX FIFO to be sent, then
    /// briefly disables the transmitter and receiver. In buffered mode, bytes
    /// still queued in software go out at the new rate; flush first to send
    /// them at the old one. Fails with [`Error::UnsupportedBaudrate`], leaving
    /// the rate unchanged, if the functional clock cannot produce `baudrate_bps`
    /// within 3%.
    pub fn set_baudrate(&mut self, baudrate_bps: u32) -> Result<(), Error> {
        set_baudrate(self.tx.info, self.tx.state, baudrate_bps)
    }

    /// Change the parity: `None` disables it, `Some(false)` selects even
    /// parity and `Some(true)` odd, keeping the data-bit count.
    ///
    /// Waits for the TX FIFO to drain as [`Self::set_baudrate`] does. Fails
    /// with [`Error::InvalidArgument`], leaving the frame unchanged, when the
    /// frame has nine data bits, since parity would need a tenth bit.
    pub fn set_parity(&mut self, parity_mode: Option<bool>) -> Result<(), Error> {
        set_parity(self.tx.info, parity_mode)
    }

    /// Rejoin a transmitter and receiver split from the same LPUART.
    ///
    /// Returns the halves unchanged if they belong to different LPUARTs.
    pub fn join(tx: LpuartTx<'a, M>, rx: LpuartRx<'a, M>) -> Result<Self, (LpuartTx<'a, M>, LpuartRx<'a, M>)> {
        if core::ptr::eq(tx.info, rx.info) {
            Ok(Self { tx, rx })
        } else {
            Err((tx, rx))
        }
    }

    /// Split the Lpuart into a transmitter and receiver
    pub fn split(self) -> (LpuartTx<'a, M>, LpuartRx<'a, M>) {
        (self.tx, self.rx)
    }

    /// Split the Lpuart into a transmitter and receiver by mutable reference
    pub fn split_ref(&mut self) -> (&mut LpuartTx<'a, M>, &mut LpuartRx<'a, M>) {
        (&mut self.tx, &mut self.rx)
    }
}

impl<'a, M: Mode> LpuartTx<'a, M> {
    /// Change the baud rate of the whole LPUART, as [`Lpuart::set_baudrate`]
    /// does: the transmitter and receiver share it, so this changes the
    /// other half's rate too.
    pub fn set_baudrate(&mut self, baudrate_bps: u32) -> Result<(), Error> {
        set_baudrate(self.info, self.state, baudrate_bps)
    }

    /// Change the parity of the whole LPUART, as [`Lpuart::set_parity`]
    /// does: the transmitter and receiver share it, so this changes the
    /// other half's frame too.
    pub fn set_parity(&mut self, parity_mode: Option<bool>) -> Result<(), Error> {
        set_parity(self.info, parity_mode)
    }
    fn new_inner<T: Instance>(
        tx_pin: Peri<'a, AnyPin>,
        cts_pin: Option<Peri<'a, AnyPin>>,
        mode: M,
        wg: Option<WakeGuard>,
    ) -> Self {
        T::state().tx_rx_refmask.set_active(TxRxRef::Tx);

        Self {
            info: T::info(),
            state: T::state(),
            mode,
            _tx_pins: TxPins { tx_pin, cts_pin },
            _wg: wg,
            _phantom: PhantomData,
        }
    }
}

impl<'a, M: Mode> LpuartRx<'a, M> {
    /// How many times receive activity woke the chip from Deep Sleep and
    /// the data up to the next idle line was discarded, with
    /// [`Config::wake_on_rx_edge`]. Wraps.
    #[cfg(feature = "_mcxn")]
    pub fn wake_drops(&self) -> u32 {
        self.state.edge_wake.drops()
    }

    /// Receive errors the buffered driver's interrupt handler has seen on
    /// this LPUART. Other modes leave the counts at zero.
    pub fn rx_error_counts(&self) -> RxErrorCounts {
        self.state.rx_error_counts()
    }

    /// Change the baud rate of the whole LPUART, as [`Lpuart::set_baudrate`]
    /// does: the transmitter and receiver share it, so this changes the
    /// other half's rate too.
    pub fn set_baudrate(&mut self, baudrate_bps: u32) -> Result<(), Error> {
        set_baudrate(self.info, self.state, baudrate_bps)
    }

    /// Change the parity of the whole LPUART, as [`Lpuart::set_parity`]
    /// does: the transmitter and receiver share it, so this changes the
    /// other half's frame too.
    pub fn set_parity(&mut self, parity_mode: Option<bool>) -> Result<(), Error> {
        set_parity(self.info, parity_mode)
    }
    /// A receiver without its own pin, listening on TXD in single-wire mode.
    fn new_inner_single_wire<T: Instance>(mode: M, _wg: Option<WakeGuard>) -> Self {
        T::state().tx_rx_refmask.set_active(TxRxRef::Rx);

        Self {
            info: T::info(),
            state: T::state(),
            mode,
            _rx_pins: RxPins {
                rx_pin: None,
                rts_pin: None,
            },
            _wg,
            _phantom: PhantomData,
        }
    }

    fn new_inner<T: Instance>(
        rx_pin: Peri<'a, AnyPin>,
        rts_pin: Option<Peri<'a, AnyPin>>,
        mode: M,
        _wg: Option<WakeGuard>,
    ) -> Self {
        T::state().tx_rx_refmask.set_active(TxRxRef::Rx);

        Self {
            info: T::info(),
            state: T::state(),
            mode,
            _rx_pins: RxPins {
                rx_pin: Some(rx_pin),
                rts_pin,
            },
            _wg,
            _phantom: PhantomData,
        }
    }
}

impl embedded_hal_nb::serial::Error for Error {
    fn kind(&self) -> embedded_hal_nb::serial::ErrorKind {
        match *self {
            Self::Framing => embedded_hal_nb::serial::ErrorKind::FrameFormat,
            Self::Overrun => embedded_hal_nb::serial::ErrorKind::Overrun,
            Self::Parity => embedded_hal_nb::serial::ErrorKind::Parity,
            Self::Noise => embedded_hal_nb::serial::ErrorKind::Noise,
            _ => embedded_hal_nb::serial::ErrorKind::Other,
        }
    }
}

impl<M: Mode> embedded_hal_nb::serial::ErrorType for LpuartRx<'_, M> {
    type Error = Error;
}

impl<M: Mode> embedded_hal_nb::serial::ErrorType for LpuartTx<'_, M> {
    type Error = Error;
}

impl<M: Mode> embedded_hal_nb::serial::ErrorType for Lpuart<'_, M> {
    type Error = Error;
}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

impl<M: Mode> embedded_io::ErrorType for LpuartRx<'_, M> {
    type Error = Error;
}

impl<M: Mode> embedded_io::ErrorType for LpuartTx<'_, M> {
    type Error = Error;
}

impl<M: Mode> embedded_io::ErrorType for Lpuart<'_, M> {
    type Error = Error;
}
