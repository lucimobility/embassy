//! LPSPI Controller Driver.

use core::marker::PhantomData;
use core::mem::DropGuard;
use core::sync::atomic::{Ordering, fence};

use embassy_embedded_hal::SetConfig;
use embassy_hal_internal::Peri;
pub use embedded_hal_1::spi::{MODE_0, MODE_1, MODE_2, MODE_3, Mode, Phase, Polarity};
#[cfg(feature = "_mcxn")]
use nxp_pac::lpspi::NTcr as Tcr;
#[cfg(not(feature = "_mcxn"))]
use nxp_pac::lpspi::Tcr;
use nxp_pac::lpspi::{Pcspol, Pincfg, Prescale};

use super::Dma;
use super::{Async, AsyncMode, Blocking, Info, Instance, Mode as IoMode, SckPin, SdiPin, SdoPin};
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::PoweredClock;
#[cfg(feature = "_mcxn")]
use crate::clocks::periph_helpers::Div8;
use crate::clocks::periph_helpers::LpspiClockSel;
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::{Div4, LpspiConfig};
use crate::clocks::{ClockError, WakeGuard};
use crate::dma::{Channel, DMA_MAX_TRANSFER_SIZE, DmaChannel, TransferOptions};
use crate::gpio::{AnyPin, SealedPin};
use crate::interrupt;
use crate::interrupt::typelevel::Interrupt;

// LPSPI has a 4-word FIFO.
const LPSPI_FIFO_SIZE: u8 = 4;

/// Errors exclusive to HW initialization
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SetupError {
    /// Clock configuration error.
    ClockSetup(ClockError),
    /// Other internal errors or unexpected state.
    Other,
}

/// I/O Errors
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum IoError {
    /// Receive error.
    ///
    /// Indicates FIFO overflow condition has happened.
    ReceiveError,
    /// Transmit error.
    ///
    /// Indicated FIFO underrun condition has happened.
    TransmitError,
    /// Other internal errors or unexpected state.
    Other,
}

impl From<crate::dma::InvalidParameters> for IoError {
    fn from(_value: crate::dma::InvalidParameters) -> Self {
        IoError::Other
    }
}

/// SPI interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        T::PERF_INT_INCR();
        #[cfg(feature = "_mcxn")]
        if !crate::clocks::periph_helpers::flexcomm_hosts(
            T::FLEXCOMM,
            crate::clocks::periph_helpers::FlexcommFunction::Spi,
        ) {
            return;
        }
        let r = T::info().regs().ier().read().0;
        if r != 0 {
            T::info().regs().ier().write(|w| w.0 = 0);
            T::PERF_INT_WAKE_INCR();
            T::info().wait_cell().wake();
        }
    }
}

/// SPI target clock configuration
#[derive(Clone)]
#[non_exhaustive]
pub struct ClockConfig {
    /// Powered clock configuration
    #[cfg(not(feature = "_mcxn"))]
    pub power: PoweredClock,
    /// LPSPI clock source
    pub source: LpspiClockSel,
    /// LPSPI pre-divider
    #[cfg(not(feature = "_mcxn"))]
    pub div: Div4,
    /// `FLEXCOMMCLKDIVn` divider
    #[cfg(feature = "_mcxn")]
    pub div: Div8,
}

impl Default for ClockConfig {
    fn default() -> Self {
        Self {
            #[cfg(not(feature = "_mcxn"))]
            power: PoweredClock::NormalEnabledDeepSleepDisabled,
            #[cfg(not(feature = "_mcxn"))]
            source: LpspiClockSel::FroLfDiv,
            #[cfg(not(feature = "_mcxn"))]
            div: const { Div4::no_div() },
            #[cfg(feature = "_mcxn")]
            source: LpspiClockSel::Fro12m,
            #[cfg(feature = "_mcxn")]
            div: Div8::no_div(),
        }
    }
}

/// SPI bit order
#[derive(Default)]
pub enum BitOrder {
    /// Most-significant bit first
    #[default]
    MsbFirst,
    /// Least-significant bit first
    LsbFirst,
}

/// SPI controller configuration
#[non_exhaustive]
pub struct Config {
    /// Frequency in Hertz.
    pub frequency: u32,
    /// SPI operating mode.
    pub mode: Mode,
    /// Bit order
    pub bit_order: BitOrder,
    /// Clock configuration
    pub clock_config: ClockConfig,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: 1_000_000,
            mode: MODE_0,
            bit_order: Default::default(),
            clock_config: Default::default(),
        }
    }
}

/// Spi driver.
pub struct Spi<'d, M: IoMode> {
    info: &'static Info,
    _sck: Peri<'d, AnyPin>,
    _miso: Option<Peri<'d, AnyPin>>,
    _mosi: Option<Peri<'d, AnyPin>>,
    _freq: u32,
    // Holds the DMA channels in DMA mode.
    mode: M,
    _wg: Option<WakeGuard>,
    #[cfg(feature = "_mcxn")]
    _flexcomm: crate::clocks::periph_helpers::FlexcommOwner,
    /// The hardware chip select: its `PCSn` index and pad.
    pcs: Option<(u8, Peri<'d, AnyPin>)>,
    /// A transfer holding the hardware chip select is in progress.
    pcs_active: bool,
    /// Keep the chip select asserted across operations ([`SpiDevice`]
    /// transactions).
    ///
    /// [`SpiDevice`]: embedded_hal_1::spi::SpiDevice
    pcs_hold: bool,
    _phantom: PhantomData<&'d mut M>,
}

impl<'d, M: IoMode> Spi<'d, M> {
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        _sck: Peri<'d, AnyPin>,
        _mosi: Option<Peri<'d, AnyPin>>,
        _miso: Option<Peri<'d, AnyPin>>,
        config: Config,
        mode: M,
    ) -> Result<Self, SetupError> {
        // Enable clocks
        #[cfg(not(feature = "_mcxn"))]
        let enabled = {
            let ClockConfig { power, source, div } = config.clock_config;
            let conf = LpspiConfig {
                power,
                source,
                div,
                instance: T::CLOCK_INSTANCE,
            };
            unsafe { crate::clocks::enable_and_reset::<T>(&conf) }
        };
        // The LPSPI registers are unreachable until the hosting
        // LP_FLEXCOMM selects this personality.
        #[cfg(feature = "_mcxn")]
        let enabled = {
            let ClockConfig { source, div } = config.clock_config;
            super::enable_flexcomm::<T>(source, div)
        };
        // The constructors mux the pins before this point; release them if
        // the peripheral cannot be brought up.
        let enabled = enabled.map_err(|e| {
            _sck.set_as_disabled();
            for pin in [&_mosi, &_miso].into_iter().flatten() {
                pin.set_as_disabled();
            }
            SetupError::ClockSetup(e)
        })?;
        #[cfg(not(feature = "_mcxn"))]
        let parts = enabled;
        #[cfg(feature = "_mcxn")]
        let (parts, flexcomm) = enabled;

        let mut inst = Self {
            info: T::info(),
            _sck,
            _mosi,
            _miso,
            mode,
            _freq: parts.freq,
            _wg: parts.wake_guard,
            #[cfg(feature = "_mcxn")]
            _flexcomm: flexcomm,
            pcs: None,
            pcs_active: false,
            pcs_hold: false,
            _phantom: PhantomData,
        };

        inst.set_configuration(&config)?;

        Ok(inst)
    }

    fn set_configuration(&mut self, config: &Config) -> Result<(), SetupError> {
        let (prescaler, div) = compute_baud_params(self._freq, config.frequency);

        self.info.regs().cr().write(|w| {
            w.set_men(false);
            w.set_rst(true);
            w.set_rtf(true);
            w.set_rrf(true);
        });

        self.info.regs().cr().modify(|w| w.set_rst(false));

        self.info.regs().cfgr1().write(|w| {
            w.set_master(true);
            w.set_pincfg(Pincfg::SinInSoutOut);
            w.set_pcspol(Pcspol::Discarded);
        });

        self.info.regs().ccr().write(|w| {
            w.set_sckdiv(div);
            w.set_dbt(div);
            w.set_pcssck(div);
            w.set_sckpcs(div);
        });

        self.info.regs().fcr().write(|w| {
            w.set_txwater(0);
            w.set_rxwater(0);
        });

        self.info.regs().tcr().write(|w| {
            // Assuming byte transfers
            w.set_framesz(7);

            w.set_cpol(match config.mode.polarity {
                Polarity::IdleLow => false,
                Polarity::IdleHigh => true,
            });

            w.set_cpha(match config.mode.phase {
                Phase::CaptureOnFirstTransition => false,
                Phase::CaptureOnSecondTransition => true,
            });

            w.set_lsbf(match config.bit_order {
                BitOrder::MsbFirst => false,
                BitOrder::LsbFirst => true,
            });

            w.set_prescale(prescaler);
        });

        self.info.regs().cr().modify(|w| w.set_men(true));

        Ok(())
    }
}

impl<'d, M: IoMode> Spi<'d, M> {
    /// Drive `pin`, the instance's `PCSn`, as a hardware chip select: it is
    /// asserted (low) for each read, write or transfer, and across all the
    /// operations of an [`SpiDevice`] transaction.
    ///
    /// Panics if `pin` belongs to another LPSPI.
    ///
    /// [`SpiDevice`]: embedded_hal_1::spi::SpiDevice
    fn attach_pcs<T: Instance>(&mut self, index: u8, pin: Peri<'d, AnyPin>) {
        assert!(
            core::ptr::eq(T::info(), self.info),
            "the chip-select pin belongs to another LPSPI"
        );
        self.pcs = Some((index, pin));
    }

    /// Use `pin` (`PCS0`) as a hardware chip select; see
    /// [`Spi::with_pcs1`] for the behaviour.
    pub fn with_pcs0<T: Instance>(mut self, pin: Peri<'d, impl super::Pcs0Pin<T> + 'd>) -> Self {
        pin.mux();
        self.attach_pcs::<T>(0, pin.into());
        self
    }

    /// Use `pin` (`PCS1`) as a hardware chip select. It is asserted (low)
    /// from the first frame of each read, write or transfer until the last
    /// has shifted out, and across all the operations of an [`SpiDevice`]
    /// transaction.
    ///
    /// Panics if `pin` belongs to another LPSPI.
    ///
    /// [`SpiDevice`]: embedded_hal_1::spi::SpiDevice
    pub fn with_pcs1<T: Instance>(mut self, pin: Peri<'d, impl super::Pcs1Pin<T> + 'd>) -> Self {
        pin.mux();
        self.attach_pcs::<T>(1, pin.into());
        self
    }

    /// Use `pin` (`PCS2`) as a hardware chip select; see [`Spi::with_pcs1`].
    pub fn with_pcs2<T: Instance>(mut self, pin: Peri<'d, impl super::Pcs2Pin<T> + 'd>) -> Self {
        pin.mux();
        self.attach_pcs::<T>(2, pin.into());
        self
    }

    /// Use `pin` (`PCS3`) as a hardware chip select; see [`Spi::with_pcs1`].
    pub fn with_pcs3<T: Instance>(mut self, pin: Peri<'d, impl super::Pcs3Pin<T> + 'd>) -> Self {
        pin.mux();
        self.attach_pcs::<T>(3, pin.into());
        self
    }

    /// Queue a TCR command. With a hardware chip select, the first command of
    /// a transfer asserts it (`CONT`) and later ones continue it (`CONTC`),
    /// so it stays asserted between frames. Reading TCR returns the command
    /// in effect, not the last one queued, so every command spells out
    /// `PCS`, `CONT` and `CONTC` rather than carrying them over.
    fn modify_tcr(&mut self, f: impl FnOnce(&mut Tcr)) {
        let pcs = self.pcs.as_ref().map(|(index, _)| *index);
        let continuing = self.pcs_active;
        self.info.regs().tcr().modify(|w| {
            f(w);
            if let Some(index) = pcs {
                w.set_pcs(nxp_pac::lpspi::Pcs::from_bits(index));
                w.set_cont(true);
                w.set_contc(continuing);
            }
        });
        self.pcs_active = pcs.is_some();
    }

    /// Queue the command that releases the hardware chip select once the
    /// frames ahead of it have shifted out, unless a transaction holds it.
    fn pcs_end(&mut self) {
        if let Some((index, _)) = &self.pcs
            && self.pcs_active
            && !self.pcs_hold
        {
            let index = *index;
            // TCF sets again once the chip select releases, which is what a
            // flush then waits for.
            self.info.regs().sr().write(|w| w.set_tcf(true));
            self.info.regs().tcr().modify(|w| {
                w.set_pcs(nxp_pac::lpspi::Pcs::from_bits(index));
                w.set_cont(false);
                w.set_contc(false);
            });
            self.pcs_active = false;
        }
    }

    fn check_status(&mut self) -> Result<(), IoError> {
        let status = self.info.regs().sr().read();

        if status.ref_() {
            // Empty the RX FIFO.
            self.info.regs().cr().modify(|w| w.set_rrf(true));
            self.info.regs().sr().write(|w| w.set_ref_(true));
            Err(IoError::ReceiveError)
        } else if status.tef() {
            self.info.regs().sr().write(|w| w.set_tef(true));
            Err(IoError::TransmitError)
        } else {
            Ok(())
        }
    }

    /// Read data from Spi blocking execution until done.
    pub fn blocking_read(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        // Queue zero-valued transmit frames through TDR to generate the receive clocks.
        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for word in data {
            while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
            self.check_status()?;
            self.info.regs().tdr().write(|w| w.set_data(0));

            // Wait until we have data in the RxFIFO.
            while self.info.regs().fsr().read().rxcount() == 0 {}
            self.check_status()?;
            *word = self.info.regs().rdr().read().data() as u8;
        }

        self.blocking_flush()
    }

    /// Write data to Spi blocking execution until done.
    pub fn blocking_write(&mut self, data: &[u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(true);
        });

        for word in data {
            // Wait until we have at least one byte space in the TxFIFO.
            while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
            self.check_status()?;
            self.info.regs().tdr().write(|w| w.set_data(*word as u32));
        }

        self.blocking_flush()
    }

    /// Transfer data to SPI blocking execution until done.
    pub fn blocking_transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), IoError> {
        if read.is_empty() && write.is_empty() {
            return Ok(());
        }

        let common = read.len().min(write.len());
        let (read_common, read_tail) = read.split_at_mut(common);
        let (write_common, write_tail) = write.split_at(common);

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for (rb, wb) in read_common.iter_mut().zip(write_common.iter()) {
            // Wait until we have at least one byte space in the TxFIFO.
            while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
            self.check_status()?;
            self.info.regs().tdr().write(|w| w.set_data(*wb as u32));

            // Wait until we have data in the RxFIFO.
            while self.info.regs().fsr().read().rxcount() == 0 {}
            self.check_status()?;
            *rb = self.info.regs().rdr().read().data() as u8;
        }

        if !read_tail.is_empty() {
            for rb in read_tail {
                while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
                self.check_status()?;
                self.info.regs().tdr().write(|w| w.set_data(0));

                while self.info.regs().fsr().read().rxcount() == 0 {}
                self.check_status()?;
                *rb = self.info.regs().rdr().read().data() as u8;
            }
        }

        if !write_tail.is_empty() {
            while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
            self.check_status()?;
            self.modify_tcr(|w| w.set_rxmsk(true));

            for wb in write_tail {
                while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
                self.check_status()?;
                self.info.regs().tdr().write(|w| w.set_data(*wb as u32));
            }
        }

        self.blocking_flush()
    }

    /// Transfer data in place to SPI blocking execution until done.
    pub fn blocking_transfer_in_place(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for word in data {
            // Wait until we have at least one byte space in the TxFIFO.
            while self.info.regs().fsr().read().txcount() >= LPSPI_FIFO_SIZE {}
            self.check_status()?;
            self.info.regs().tdr().write(|w| w.set_data(*word as u32));

            // Wait until we have data in the RxFIFO.
            while self.info.regs().fsr().read().rxcount() == 0 {}
            self.check_status()?;
            *word = self.info.regs().rdr().read().data() as u8;
        }

        self.blocking_flush()
    }

    /// Block execution until Spi is done.
    pub fn blocking_flush(&mut self) -> Result<(), IoError> {
        self.pcs_end();
        while self.info.regs().sr().read().mbf() {}
        self.check_status()
    }
}

impl<'d> Spi<'d, Blocking> {
    /// Create a SPI driver in blocking mode.
    pub fn new_blocking<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        mosi: Peri<'d, impl SdiPin<T> + 'd>,
        miso: Peri<'d, impl SdoPin<T> + 'd>,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        mosi.mux();
        miso.mux();

        let sck = sck.into();
        let mosi = mosi.into();
        let miso = miso.into();

        Self::new_inner(_peri, sck, Some(mosi), Some(miso), config, Blocking)
    }

    /// Create a TX-only SPI driver in blocking mode.
    pub fn new_blocking_txonly<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        mosi: Peri<'d, impl SdiPin<T> + 'd>,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        mosi.mux();

        let sck = sck.into();
        let mosi = mosi.into();

        Self::new_inner(_peri, sck, Some(mosi), None, config, Blocking)
    }

    /// Create an RX-only SPI driver in blocking mode.
    pub fn new_blocking_rxonly<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        miso: Peri<'d, impl SdoPin<T> + 'd>,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        miso.mux();

        let sck = sck.into();
        let miso = miso.into();

        Self::new_inner(_peri, sck, None, Some(miso), config, Blocking)
    }
}

impl<'d> Spi<'d, Async> {
    /// Create a SPI driver in async mode.
    pub fn new_async<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        mosi: Peri<'d, impl SdiPin<T> + 'd>,
        miso: Peri<'d, impl SdoPin<T> + 'd>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        mosi.mux();
        miso.mux();

        let sck = sck.into();
        let mosi = mosi.into();
        let miso = miso.into();

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        Self::new_inner(_peri, sck, Some(mosi), Some(miso), config, Async)
    }

    /// Create a TX-only SPI driver in async mode.
    pub fn new_async_txonly<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        mosi: Peri<'d, impl SdiPin<T> + 'd>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        mosi.mux();

        let sck = sck.into();
        let mosi = mosi.into();

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        Self::new_inner(_peri, sck, Some(mosi), None, config, Async)
    }

    /// Create an RX-only SPI driver in async mode.
    pub fn new_async_rxonly<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        miso: Peri<'d, impl SdoPin<T> + 'd>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        miso.mux();

        let sck = sck.into();
        let miso = miso.into();

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        Self::new_inner(_peri, sck, None, Some(miso), config, Async)
    }
}

impl<'d> Spi<'d, Dma<'d>> {
    /// Create a SPI driver in async mode.
    pub fn new_async_with_dma<T: Instance>(
        _peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T> + 'd>,
        mosi: Peri<'d, impl SdiPin<T> + 'd>,
        miso: Peri<'d, impl SdoPin<T> + 'd>,
        tx_dma: Peri<'d, impl Channel>,
        rx_dma: Peri<'d, impl Channel>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, SetupError> {
        sck.mux();
        mosi.mux();
        miso.mux();

        let sck = sck.into();
        let mosi = mosi.into();
        let miso = miso.into();

        let tx_dma = DmaChannel::new(tx_dma);
        let rx_dma = DmaChannel::new(rx_dma);

        // enable this channel's interrupt
        tx_dma.enable_interrupt();
        rx_dma.enable_interrupt();

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        Self::new_inner(
            _peri,
            sck,
            Some(mosi),
            Some(miso),
            config,
            Dma {
                tx_dma,
                rx_dma,
                tx_request: T::TX_DMA_REQUEST,
                rx_request: T::RX_DMA_REQUEST,
            },
        )
    }

    async fn read_dma_chunk(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        let rx_peri_addr = self.info.regs().rdr().as_ptr() as *mut u8;
        let tx_peri_addr = self.info.regs().tdr().as_ptr() as *mut u8;
        let _on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| {
                w.set_rdde(false);
                w.set_tdde(false);
            });
            let _ = self.info.regs().der().read();
            self.mode.rx_dma.stop();
            self.mode.tx_dma.stop();
        });

        unsafe {
            // Clean up channel state
            self.mode.rx_dma.disable_request();
            self.mode.rx_dma.clear_done();
            self.mode.rx_dma.clear_interrupt();

            self.mode.tx_dma.disable_request();
            self.mode.tx_dma.clear_done();
            self.mode.tx_dma.clear_interrupt();

            // Set DMA request source from instance type
            self.mode.rx_dma.set_request_source(self.mode.rx_request);
            self.mode.tx_dma.set_request_source(self.mode.tx_request);

            self.mode.tx_dma.setup_write_zeros_to_peripheral(
                data.len(),
                tx_peri_addr,
                TransferOptions::NO_INTERRUPTS,
            )?;

            self.mode.rx_dma.setup_read_from_peripheral(
                rx_peri_addr,
                data,
                false,
                TransferOptions::COMPLETE_INTERRUPT,
            )?;

            // Enable SPI DMA request
            self.info.regs().der().modify(|w| {
                w.set_rdde(true);
                w.set_tdde(true);
            });

            // Enable DMA channel request
            self.mode.rx_dma.enable_request();
            self.mode.tx_dma.enable_request();
        }

        // Wait for completion asynchronously
        self.wait_dma_pair().await?;

        // Cleanup
        self.info.regs().der().modify(|w| {
            w.set_rdde(false);
            w.set_tdde(false);
        });
        let _ = self.info.regs().der().read();
        self.mode.rx_dma.stop();
        self.mode.tx_dma.stop();

        // Ensure all writes by DMA are visible to the CPU
        // TODO: ensure this is done internal to the DMA methods so individual drivers
        // don't need to handle this?
        fence(Ordering::Acquire);

        Ok(())
    }

    async fn write_dma_chunk(&mut self, data: &[u8]) -> Result<(), IoError> {
        let peri_addr = self.info.regs().tdr().as_ptr() as *mut u8;
        let _on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| w.set_tdde(false));
            let _ = self.info.regs().der().read();
            self.mode.tx_dma.stop();
        });

        unsafe {
            // Clean up channel state
            self.mode.tx_dma.disable_request();
            self.mode.tx_dma.clear_done();
            self.mode.tx_dma.clear_interrupt();

            // Set DMA request source from instance type (type-safe)
            self.mode.tx_dma.set_request_source(self.mode.tx_request);

            // Configure TCD for memory-to-peripheral transfer
            self.mode
                .tx_dma
                .setup_write_to_peripheral(data, peri_addr, false, TransferOptions::COMPLETE_INTERRUPT)?;

            // Ensure all writes by CPU are visible to the DMA
            // TODO: ensure this is done internal to the DMA methods so individual drivers
            // don't need to handle this?
            fence(Ordering::Release);

            // Enable SPI TX DMA request
            self.info.regs().der().modify(|w| w.set_tdde(true));

            // Enable DMA channel request
            self.mode.tx_dma.enable_request();
        }

        // Wait for completion asynchronously
        core::future::poll_fn(|cx| self.mode.tx_dma.poll_complete(cx))
            .await
            .map_err(|_| IoError::Other)?;

        // Cleanup
        self.info.regs().der().modify(|w| w.set_tdde(false));
        let _ = self.info.regs().der().read();
        self.mode.tx_dma.stop();

        Ok(())
    }

    async fn transfer_dma_chunk(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), IoError> {
        let rx_peri_addr = self.info.regs().rdr().as_ptr() as *mut u8;
        let tx_peri_addr = self.info.regs().tdr().as_ptr() as *mut u8;
        let _on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| {
                w.set_rdde(false);
                w.set_tdde(false);
            });
            let _ = self.info.regs().der().read();
            self.mode.rx_dma.stop();
            self.mode.tx_dma.stop();
        });

        unsafe {
            // Clean up channel state
            self.mode.rx_dma.disable_request();
            self.mode.rx_dma.clear_done();
            self.mode.rx_dma.clear_interrupt();

            self.mode.tx_dma.disable_request();
            self.mode.tx_dma.clear_done();
            self.mode.tx_dma.clear_interrupt();

            // Set DMA request source from instance type
            self.mode.rx_dma.set_request_source(self.mode.rx_request);
            self.mode.tx_dma.set_request_source(self.mode.tx_request);

            self.mode.tx_dma.setup_write_to_peripheral(
                write,
                tx_peri_addr,
                false,
                TransferOptions::COMPLETE_INTERRUPT,
            )?;

            self.mode.rx_dma.setup_read_from_peripheral(
                rx_peri_addr,
                read,
                false,
                TransferOptions::COMPLETE_INTERRUPT,
            )?;

            // Ensure all writes by CPU are visible to the DMA
            // TODO: ensure this is done internal to the DMA methods so individual drivers
            // don't need to handle this?
            fence(Ordering::Release);

            // Enable SPI DMA request
            self.info.regs().der().modify(|w| {
                w.set_rdde(true);
                w.set_tdde(true);
            });

            // Enable DMA channel request
            self.mode.rx_dma.enable_request();
            self.mode.tx_dma.enable_request();
        }

        // Wait for completion asynchronously
        self.wait_dma_pair().await?;

        // Cleanup
        self.info.regs().der().modify(|w| {
            w.set_rdde(false);
            w.set_tdde(false);
        });
        let _ = self.info.regs().der().read();
        self.mode.rx_dma.stop();
        self.mode.tx_dma.stop();

        // Ensure all writes by DMA are visible to the CPU
        // TODO: ensure this is done internal to the DMA methods so individual drivers
        // don't need to handle this?
        fence(Ordering::Acquire);

        Ok(())
    }

    async fn transfer_in_place_dma_chunk(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        let rx_peri_addr = self.info.regs().rdr().as_ptr() as *mut u8;
        let tx_peri_addr = self.info.regs().tdr().as_ptr() as *mut u8;
        let _on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| {
                w.set_rdde(false);
                w.set_tdde(false);
            });
            let _ = self.info.regs().der().read();
            self.mode.rx_dma.stop();
            self.mode.tx_dma.stop();
        });

        unsafe {
            // Clean up channel state
            self.mode.rx_dma.disable_request();
            self.mode.rx_dma.clear_done();
            self.mode.rx_dma.clear_interrupt();

            self.mode.tx_dma.disable_request();
            self.mode.tx_dma.clear_done();
            self.mode.tx_dma.clear_interrupt();

            // Set DMA request source from instance type
            self.mode.rx_dma.set_request_source(self.mode.rx_request);
            self.mode.tx_dma.set_request_source(self.mode.tx_request);

            self.mode.tx_dma.setup_write_to_peripheral(
                data,
                tx_peri_addr,
                false,
                TransferOptions::COMPLETE_INTERRUPT,
            )?;
            self.mode.rx_dma.setup_read_from_peripheral(
                rx_peri_addr,
                data,
                false,
                TransferOptions::COMPLETE_INTERRUPT,
            )?;

            // Ensure all writes by CPU are visible to the DMA
            // TODO: ensure this is done internal to the DMA methods so individual drivers
            // don't need to handle this?
            fence(Ordering::Release);

            // Enable SPI DMA request
            self.info.regs().der().modify(|w| {
                w.set_rdde(true);
                w.set_tdde(true);
            });

            // Enable DMA channel request
            self.mode.rx_dma.enable_request();
            self.mode.tx_dma.enable_request();
        }

        // Wait for completion asynchronously
        self.wait_dma_pair().await?;

        // Cleanup
        self.info.regs().der().modify(|w| {
            w.set_rdde(false);
            w.set_tdde(false);
        });
        let _ = self.info.regs().der().read();
        self.mode.rx_dma.stop();
        self.mode.tx_dma.stop();

        // Ensure all writes by DMA are visible to the CPU
        // TODO: ensure this is done internal to the DMA methods so individual drivers
        // don't need to handle this?
        fence(Ordering::Acquire);

        Ok(())
    }

    async fn wait_dma_pair(&self) -> Result<(), IoError> {
        use core::task::Poll;
        core::future::poll_fn(|cx| {
            // Either error is terminal even if the companion cannot complete.
            // Poll both channels so an error-only IRQ on the noninterrupting
            // dummy TX channel also has a registered waiter.
            let tx = self.mode.tx_dma.poll_complete(cx);
            let rx = self.mode.rx_dma.poll_complete(cx);
            match (tx, rx) {
                (Poll::Ready(Err(_)), _) | (_, Poll::Ready(Err(_))) => Poll::Ready(Err(IoError::Other)),
                (Poll::Ready(Ok(())), Poll::Ready(Ok(()))) => Poll::Ready(Ok(())),
                _ => Poll::Pending,
            }
        })
        .await
    }
}

trait AsyncEngine {
    async fn async_read_internal(&mut self, data: &mut [u8]) -> Result<(), IoError>;
    async fn async_write_internal(&mut self, data: &[u8]) -> Result<(), IoError>;
    async fn async_transfer_internal(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), IoError>;
    async fn async_transfer_in_place_internal(&mut self, data: &mut [u8]) -> Result<(), IoError>;
}

#[allow(private_bounds)]
impl<'d, M: AsyncMode> Spi<'d, M>
where
    Self: AsyncEngine,
{
    /// Read data from Spi async execution until done.
    pub async fn async_read(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        <Self as AsyncEngine>::async_read_internal(self, data).await
    }

    /// Write data to Spi async execution until done.
    pub async fn async_write(&mut self, data: &[u8]) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        <Self as AsyncEngine>::async_write_internal(self, data).await
    }

    /// Transfer data to SPI async execution until done.
    pub async fn async_transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        <Self as AsyncEngine>::async_transfer_internal(self, read, write).await
    }

    /// Transfer data in place to SPI async execution until done.
    pub async fn async_transfer_in_place(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        <Self as AsyncEngine>::async_transfer_in_place_internal(self, data).await
    }

    /// Async flush.
    pub async fn async_flush(&mut self) -> Result<(), IoError> {
        let _busy = crate::clocks::busy_guard();
        self.pcs_end();
        self.info
            .wait_cell()
            .wait_for(|| {
                self.info.regs().ier().write(|w| w.set_tcie(true));
                self.info.regs().sr().read().tcf()
            })
            .await
            .map_err(|_| IoError::Other)
    }
}

impl<'d> AsyncEngine for Spi<'d, Async> {
    async fn async_read_internal(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        // Queue zero-valued transmit frames through TDR to generate the receive clocks.
        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for word in data {
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_tdie(true);
                        w.set_teie(true);
                    });
                    self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                })
                .await
                .map_err(|_| IoError::Other)?;
            self.check_status()?;
            self.info.regs().tdr().write(|w| w.set_data(0));

            // Wait until we have data in the RxFIFO.
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_rdie(true);
                        w.set_reie(true);
                    });
                    self.info.regs().fsr().read().rxcount() > 0 || self.info.regs().sr().read().ref_()
                })
                .await
                .map_err(|_| IoError::Other)?;

            self.check_status()?;
            *word = self.info.regs().rdr().read().data() as u8;
        }

        self.async_flush().await
    }

    async fn async_write_internal(&mut self, data: &[u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(true);
        });

        for word in data {
            // Wait until we have at least one byte space in the TxFIFO.
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_tdie(true);
                        w.set_teie(true);
                    });
                    self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                })
                .await
                .map_err(|_| IoError::Other)?;

            self.check_status()?;

            self.info.regs().tdr().write(|w| w.set_data(*word as u32));
        }

        self.async_flush().await
    }

    async fn async_transfer_internal(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), IoError> {
        if read.is_empty() && write.is_empty() {
            return Ok(());
        }

        let common = read.len().min(write.len());
        let (read_common, read_tail) = read.split_at_mut(common);
        let (write_common, write_tail) = write.split_at(common);

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for (rb, wb) in read_common.iter_mut().zip(write_common.iter()) {
            // Wait until we have at least one byte space in the TxFIFO.
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_tdie(true);
                        w.set_teie(true);
                    });
                    self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                })
                .await
                .map_err(|_| IoError::Other)?;
            self.check_status()?;
            self.info.regs().tdr().write(|w| w.set_data(*wb as u32));

            // Wait until we have data in the RxFIFO.
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_rdie(true);
                        w.set_reie(true);
                    });
                    self.info.regs().fsr().read().rxcount() > 0 || self.info.regs().sr().read().ref_()
                })
                .await
                .map_err(|_| IoError::Other)?;
            self.check_status()?;
            *rb = self.info.regs().rdr().read().data() as u8;
        }

        if !read_tail.is_empty() {
            for rb in read_tail {
                self.info
                    .wait_cell()
                    .wait_for(|| {
                        self.info.regs().ier().modify(|w| {
                            w.set_tdie(true);
                            w.set_teie(true);
                        });
                        self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                    })
                    .await
                    .map_err(|_| IoError::Other)?;
                self.check_status()?;
                self.info.regs().tdr().write(|w| w.set_data(0));

                self.info
                    .wait_cell()
                    .wait_for(|| {
                        self.info.regs().ier().modify(|w| {
                            w.set_rdie(true);
                            w.set_reie(true);
                        });
                        self.info.regs().fsr().read().rxcount() > 0 || self.info.regs().sr().read().ref_()
                    })
                    .await
                    .map_err(|_| IoError::Other)?;
                self.check_status()?;
                *rb = self.info.regs().rdr().read().data() as u8;
            }
        }

        if !write_tail.is_empty() {
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_tdie(true);
                        w.set_teie(true);
                    });
                    self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                })
                .await
                .map_err(|_| IoError::Other)?;
            self.check_status()?;
            self.modify_tcr(|w| w.set_rxmsk(true));

            for wb in write_tail {
                self.info
                    .wait_cell()
                    .wait_for(|| {
                        self.info.regs().ier().modify(|w| {
                            w.set_tdie(true);
                            w.set_teie(true);
                        });
                        self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                    })
                    .await
                    .map_err(|_| IoError::Other)?;
                self.check_status()?;
                self.info.regs().tdr().write(|w| w.set_data(*wb as u32));
            }
        }

        self.async_flush().await
    }

    async fn async_transfer_in_place_internal(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for word in data {
            // Wait until we have at least one byte space in the TxFIFO.
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| w.set_tdie(true));
                    self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE
                })
                .await
                .map_err(|_| IoError::Other)?;
            self.info.regs().tdr().write(|w| w.set_data(*word as u32));

            // Wait until we have data in the RxFIFO.
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| w.set_rdie(true));
                    self.info.regs().fsr().read().rxcount() > 0
                })
                .await
                .map_err(|_| IoError::Other)?;
            *word = self.info.regs().rdr().read().data() as u8;
        }

        self.async_flush().await
    }
}

impl<'d> AsyncEngine for Spi<'d, Dma<'d>> {
    async fn async_read_internal(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        self.info.regs().cfgr1().modify(|w| w.set_outcfg(true));

        let _on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| w.set_rdde(false));
            self.info.regs().cfgr1().modify(|w| w.set_outcfg(true));
        });

        for chunk in data.chunks_mut(DMA_MAX_TRANSFER_SIZE) {
            self.read_dma_chunk(chunk).await?;
        }

        self.async_flush().await
    }

    async fn async_write_internal(&mut self, data: &[u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(true);
        });

        let on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| w.set_tdde(false));
        });

        for chunk in data.chunks(DMA_MAX_TRANSFER_SIZE) {
            self.write_dma_chunk(chunk).await?;
        }

        DropGuard::dismiss(on_drop);

        self.async_flush().await
    }

    async fn async_transfer_internal(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), IoError> {
        if read.is_empty() && write.is_empty() {
            return Ok(());
        }

        let common = read.len().min(write.len());
        let (read_common, read_tail) = read.split_at_mut(common);
        let (write_common, write_tail) = write.split_at(common);

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        let on_drop = DropGuard::new((), |()| {
            self.info.regs().der().modify(|w| w.set_tdde(false));
        });

        for (read_chunk, write_chunk) in read_common
            .chunks_mut(DMA_MAX_TRANSFER_SIZE)
            .zip(write_common.chunks(DMA_MAX_TRANSFER_SIZE))
        {
            self.transfer_dma_chunk(read_chunk, write_chunk).await?;
        }

        if !read_tail.is_empty() {
            for read_chunk in read_tail.chunks_mut(DMA_MAX_TRANSFER_SIZE) {
                self.read_dma_chunk(read_chunk).await?;
            }
        }

        if !write_tail.is_empty() {
            self.info
                .wait_cell()
                .wait_for(|| {
                    self.info.regs().ier().modify(|w| {
                        w.set_tdie(true);
                        w.set_teie(true);
                    });
                    self.info.regs().fsr().read().txcount() < LPSPI_FIFO_SIZE || self.info.regs().sr().read().tef()
                })
                .await
                .map_err(|_| IoError::Other)?;
            self.check_status()?;
            self.modify_tcr(|w| w.set_rxmsk(true));

            for write_chunk in write_tail.chunks(DMA_MAX_TRANSFER_SIZE) {
                self.write_dma_chunk(write_chunk).await?;
            }
        }

        DropGuard::dismiss(on_drop);

        self.async_flush().await
    }

    async fn async_transfer_in_place_internal(&mut self, data: &mut [u8]) -> Result<(), IoError> {
        if data.is_empty() {
            return Ok(());
        }

        self.modify_tcr(|w| {
            w.set_txmsk(false);
            w.set_rxmsk(false);
        });

        for chunk in data.chunks_mut(DMA_MAX_TRANSFER_SIZE) {
            self.transfer_in_place_dma_chunk(chunk).await?;
        }

        self.async_flush().await
    }
}

/// Compute prescaler and SCKDIV for the desired baud rate.
/// Returns (prescaler, sckdiv) where:
/// - prescaler is a Prescaler enum value
/// - sckdiv is 0-255
///
/// Baud = src_hz / (prescaler.divisor() * (SCKDIV + 2))
pub(super) fn compute_baud_params(src_hz: u32, baud_hz: u32) -> (Prescale, u8) {
    if baud_hz == 0 {
        return (Prescale::DivideBy1, 0);
    }

    let prescalers = [
        Prescale::DivideBy1,
        Prescale::DivideBy2,
        Prescale::DivideBy4,
        Prescale::DivideBy8,
        Prescale::DivideBy16,
        Prescale::DivideBy32,
        Prescale::DivideBy64,
        Prescale::DivideBy128,
    ];

    let (prescaler, div, _) = prescalers.iter().fold(
        (Prescale::DivideBy1, 0u8, u32::MAX),
        |(best_pre, best_div, best_err), &prescaler| {
            let divisor: u32 = 1 << (prescaler as u8);
            let denom = divisor.saturating_mul(baud_hz);
            let sckdiv_calc = (src_hz + denom / 2) / denom;
            if sckdiv_calc < 2 {
                return (best_pre, best_div, best_err);
            }
            let sckdiv = (sckdiv_calc - 2).min(255) as u8;
            let actual_baud = src_hz / (divisor * (sckdiv as u32 + 2));
            let error = actual_baud.abs_diff(baud_hz);
            if error < best_err {
                (prescaler, sckdiv, error)
            } else {
                (best_pre, best_div, best_err)
            }
        },
    );

    (prescaler, div)
}

impl<'d, M: IoMode> embedded_hal_02::blocking::spi::Transfer<u8> for Spi<'d, M> {
    type Error = IoError;

    fn transfer<'w>(&mut self, words: &'w mut [u8]) -> Result<&'w [u8], Self::Error> {
        self.blocking_transfer_in_place(words)?;
        Ok(words)
    }
}

impl<'d, M: IoMode> embedded_hal_02::blocking::spi::Write<u8> for Spi<'d, M> {
    type Error = IoError;

    fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        self.blocking_write(words)
    }
}

impl embedded_hal_1::spi::Error for IoError {
    fn kind(&self) -> embedded_hal_1::spi::ErrorKind {
        match *self {
            IoError::Other => embedded_hal_1::spi::ErrorKind::Other,
            IoError::ReceiveError => embedded_hal_1::spi::ErrorKind::Overrun,
            IoError::TransmitError => embedded_hal_1::spi::ErrorKind::Other,
        }
    }
}

impl<'d, M: IoMode> embedded_hal_1::spi::ErrorType for Spi<'d, M> {
    type Error = IoError;
}

impl<'d, M: IoMode> embedded_hal_1::spi::SpiBus<u8> for Spi<'d, M> {
    fn flush(&mut self) -> Result<(), Self::Error> {
        self.blocking_flush()
    }

    fn read(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        self.blocking_read(words)
    }

    fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        self.blocking_write(words)
    }

    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
        self.blocking_transfer(read, write)
    }

    fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        self.blocking_transfer_in_place(words)
    }
}

impl<'d, M: AsyncMode> embedded_hal_async::spi::SpiBus<u8> for Spi<'d, M>
where
    Spi<'d, M>: AsyncEngine,
{
    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.async_flush().await
    }

    async fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        self.async_write(words).await
    }

    async fn read(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        self.async_read(words).await
    }

    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
        self.async_transfer(read, write).await
    }

    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        self.async_transfer_in_place(words).await
    }
}

/// With a hardware chip select ([`Spi::with_pcs1`] and the like), a
/// transaction holds it asserted across its operations. Without one, the
/// operations run on the bus with no chip select. `DelayNs` operations wait
/// with the chip select asserted.
impl<'d, M: IoMode> embedded_hal_1::spi::SpiDevice<u8> for Spi<'d, M> {
    fn transaction(&mut self, operations: &mut [embedded_hal_1::spi::Operation<'_, u8>]) -> Result<(), Self::Error> {
        use embedded_hal_1::spi::Operation;
        self.pcs_hold = true;
        let mut result = Ok(());
        for op in operations {
            result = match op {
                Operation::Read(buf) => self.blocking_read(buf),
                Operation::Write(buf) => self.blocking_write(buf),
                Operation::Transfer(read, write) => self.blocking_transfer(read, write),
                Operation::TransferInPlace(buf) => self.blocking_transfer_in_place(buf),
                Operation::DelayNs(ns) => {
                    embassy_time::block_for(embassy_time::Duration::from_nanos(*ns as u64));
                    Ok(())
                }
            };
            if result.is_err() {
                break;
            }
        }
        self.pcs_hold = false;
        let flushed = self.blocking_flush();
        result.and(flushed)
    }
}

impl<'d, M: AsyncMode> embedded_hal_async::spi::SpiDevice<u8> for Spi<'d, M>
where
    Spi<'d, M>: AsyncEngine,
{
    async fn transaction(
        &mut self,
        operations: &mut [embedded_hal_1::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        use embedded_hal_1::spi::Operation;
        // The chip select stays asserted through the delays too.
        let _busy = crate::clocks::busy_guard();
        // On cancellation the inner operation drops first, retiring DMA.
        // Release PCS before allowing the peripheral clock to stop.
        let mut bus = DropGuard::new(self, |spi| {
            spi.pcs_hold = false;
            spi.info.regs().ier().write(|_| {});
            let _ = spi.blocking_flush();
        });
        bus.pcs_hold = true;
        let mut result = Ok(());
        for op in operations {
            result = match op {
                Operation::Read(buf) => bus.async_read(buf).await,
                Operation::Write(buf) => bus.async_write(buf).await,
                Operation::Transfer(read, write) => bus.async_transfer(read, write).await,
                Operation::TransferInPlace(buf) => bus.async_transfer_in_place(buf).await,
                Operation::DelayNs(ns) => {
                    embassy_time::Timer::after_nanos(*ns as u64).await;
                    Ok(())
                }
            };
            if result.is_err() {
                break;
            }
        }
        bus.pcs_hold = false;
        let flushed = bus.async_flush().await;
        DropGuard::dismiss(bus);
        result.and(flushed)
    }
}

impl<'d, M: IoMode> SetConfig for Spi<'d, M> {
    type Config = Config;
    type ConfigError = SetupError;

    fn set_config(&mut self, config: &Self::Config) -> Result<(), Self::ConfigError> {
        self.set_configuration(config)
    }
}
