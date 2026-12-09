//! One-shot and continuous frequency measurements of internal clock signals.
//!
//! Configure both input clocks through [`crate::init`] before constructing the
//! driver. This driver only routes already-enabled clocks; it does not change
//! the clock tree. Pulse-width measurement and external pins are not
//! supported. The configured power requirement controls the clock wake guard.
//!
//! Blocking measurements require running input clocks and have no timeout.
//! Async measurements may be wrapped in [`embassy_time::with_timeout`]; dropping
//! the future stops the measurement and masks/clears its interrupt source.
//!
//! On MCXN the inputs are routed through INPUTMUX `FREQMEAS_REF` and
//! `FREQMEAS_TAR`. Measured on an MCXN947 against its 24 MHz crystal, RESULT
//! reads one or two counts below the target cycles in the window, whether the
//! target is slower or faster than the reference (PLL0 at exactly 6.25 times
//! the crystal reads 6 553 598 or 6 553 599 over 2^20 crystal cycles, varying
//! between resets), and two below when the target is the reference clock
//! itself. Frequencies on MCXN therefore add one count, which leaves them
//! within a count of the truth; MCXA keeps the NXP SDK's two-count
//! subtraction. Pulse-width and external-pin inputs, and the async mode (MCXN
//! has no FREQME interrupt line), are not available on MCXN.

use core::marker::PhantomData;
#[cfg(not(feature = "_mcxn"))]
use core::mem::DropGuard;
#[cfg(not(feature = "_mcxn"))]
use core::sync::atomic::{AtomicU32, Ordering};

#[cfg(not(feature = "_mcxn"))]
use maitake_sync::WaitCell;

pub use crate::clocks::periph_helpers::FreqmeClockSel as ClockSource;
pub use crate::clocks::periph_helpers::FreqmeTargetClockSel;
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::{FreqmeConfig, SPConfHelper};
use crate::clocks::{ClockError, Gate, WakeGuard};
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::{PoweredClock, enable_and_reset, with_clocks};
#[cfg(not(feature = "_mcxn"))]
use crate::interrupt;
#[cfg(not(feature = "_mcxn"))]
use crate::interrupt::typelevel::Interrupt;
use crate::{Peri, PeripheralType, pac, peripherals};

#[cfg(not(feature = "_mcxn"))]
// Software completion tag; hardware RESULT occupies only the lower 31 bits.
const COMPLETED: u32 = 1 << 31;

/// Counts added to RESULT before conversion.
#[cfg(not(feature = "_mcxn"))]
const COUNT_CORRECTION: i64 = -2;
#[cfg(feature = "_mcxn")]
const COUNT_CORRECTION: i64 = 1;

/// Measurement window of 2^exponent reference-clock cycles.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ReferenceScale(u8);

impl ReferenceScale {
    /// Select an exponent in 0..=31, or return `None` if it is out of range.
    pub const fn new(exponent: u8) -> Option<Self> {
        if exponent <= 31 { Some(Self(exponent)) } else { None }
    }

    /// Reference-clock cycles in this measurement window.
    pub const fn cycles(self) -> u32 {
        1u32 << self.0
    }

    const fn exponent(self) -> u8 {
        self.0
    }
}

// Reserve two counts for the SDK's correction. Use cross multiplication so
// fractional target cycles are not rounded down at the capacity boundary.
pub(crate) fn window_fits(reference_hz: u32, target_hz: u32, scale: ReferenceScale) -> bool {
    u64::from(target_hz) * u64::from(scale.cycles()) <= u64::from(0x7fff_fffdu32) * u64::from(reference_hz)
}

/// A raw measurement cannot be represented as a frequency in Hz.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConversionError {
    /// Raw count is below two on MCXA, so the SDK's subtraction would
    /// underflow.
    ResultTooSmall,
    /// Calculated frequency exceeds `u32::MAX` Hz.
    Overflow,
}

/// A completed frequency measurement, with its reference frequency and window.
#[derive(Debug, Copy, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Measurement {
    raw_count: u32,
    reference_hz: u32,
    scale: ReferenceScale,
}

impl Measurement {
    const fn new(raw_count: u32, reference_hz: u32, scale: ReferenceScale) -> Self {
        Self {
            raw_count,
            reference_hz,
            scale,
        }
    }

    /// Unmodified 31-bit hardware RESULT, before any count correction.
    pub const fn raw_count(self) -> u32 {
        self.raw_count
    }

    /// Target frequency in Hz, rounded down.
    pub fn frequency_hz(self) -> Result<u32, ConversionError> {
        let count =
            u64::try_from(i64::from(self.raw_count) + COUNT_CORRECTION).map_err(|_| ConversionError::ResultTooSmall)?;
        let hz = count * u64::from(self.reference_hz) / u64::from(self.scale.cycles());
        u32::try_from(hz).map_err(|_| ConversionError::Overflow)
    }
}

/// One-shot and continuous frequency measurement configuration.
#[derive(Debug, Copy, Clone)]
#[non_exhaustive]
pub struct Config {
    /// Required input-clock availability. Active-only operation retains a
    /// wake guard; `AlwaysEnabled` requires both inputs to run in deep sleep.
    #[cfg(not(feature = "_mcxn"))]
    pub power: PoweredClock,
    /// Reference clock; its configured frequency is used in Hz conversion.
    pub reference: ClockSource,
    /// Target signal to measure, independent of the reference-clock selection.
    pub target: FreqmeTargetClockSel,
    /// Reference window. Longer windows reduce count quantization error, but
    /// must not overflow the 31-bit target counter. Clock setup checks the
    /// nominal clock ratio with two counts of correction headroom. Leave
    /// additional margin for oscillator tolerance; this is not an overflow
    /// detector for the actual hardware counter.
    pub reference_scale: ReferenceScale,
    /// The reference's frequency, for a reference running without the HAL's
    /// clock configuration (started through its registers, for example).
    /// `None` takes it from the HAL, which fails with
    /// [`ClockError::SourceDisabled`] for a source it did not start. The
    /// driver does not check that the source runs; a stopped reference
    /// leaves a measurement waiting.
    #[cfg(feature = "_mcxn")]
    pub reference_hz: Option<u32>,
    /// The target's expected frequency, for a target running without the
    /// HAL's clock configuration. It is used only to check that the window
    /// cannot overflow the counter, so a generous upper bound will do.
    /// `None` takes it from the HAL, as for the reference.
    #[cfg(feature = "_mcxn")]
    pub target_hz: Option<u32>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            #[cfg(not(feature = "_mcxn"))]
            power: PoweredClock::NormalEnabledDeepSleepDisabled,
            reference: ClockSource::Fro12m,
            target: FreqmeTargetClockSel::Fro12m,
            reference_scale: ReferenceScale::default(),
            #[cfg(feature = "_mcxn")]
            reference_hz: None,
            #[cfg(feature = "_mcxn")]
            target_hz: None,
        }
    }
}

/// Driver setup or measurement error.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// Clock setup failed or a selected input is not enabled.
    ClockSetup(ClockError),
    /// No measurement has completed since the last start, restart or stop.
    NotReady,
    /// The raw measurement is below the hardware MIN threshold.
    BelowMinimum,
    /// The raw measurement is above the hardware MAX threshold.
    AboveMaximum,
    /// The per-instance wait cell was closed.
    WaitClosed,
}

mod sealed {
    pub trait SealedMode {}
}

/// Sealed driver mode.
#[allow(private_bounds)]
pub trait Mode: sealed::SealedMode {}

/// Blocking measurement mode.
pub struct Blocking;
impl sealed::SealedMode for Blocking {}
impl Mode for Blocking {}

/// Interrupt-driven measurement mode.
#[cfg(not(feature = "_mcxn"))]
pub struct Async;
#[cfg(not(feature = "_mcxn"))]
impl sealed::SealedMode for Async {}
#[cfg(not(feature = "_mcxn"))]
impl Mode for Async {}

/// Owned frequency measurement driver, independent of the peripheral instance.
pub struct Freqme<'d, M: Mode> {
    info: &'static Info,
    reference_hz: u32,
    scale: ReferenceScale,
    _wake_guard: Option<WakeGuard>,
    _phantom: PhantomData<&'d mut M>,
}

impl<'d, M: Mode> Freqme<'d, M> {
    #[cfg(feature = "_mcxn")]
    fn new_inner<T: Instance>(_peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        let info = T::info();
        let reference_hz = critical_section::with(|_| {
            // SAFETY: the peripheral token proves exclusive ownership.
            unsafe { T::initialize() }.map_err(Error::ClockSetup)?;
            let hz = crate::clocks::periph_helpers::route_freqme(
                config.reference,
                config.target,
                config.reference_scale,
                config.reference_hz,
                config.target_hz,
            )
            .map_err(Error::ClockSetup)?;
            info.stop();
            Ok(hz)
        })?;
        Ok(Self {
            info,
            reference_hz,
            scale: config.reference_scale,
            _wake_guard: None,
            _phantom: PhantomData,
        })
    }

    #[cfg(not(feature = "_mcxn"))]
    fn new_inner<T: Instance>(_peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        let clock_config = FreqmeConfig {
            power: config.power,
            reference: config.reference,
            target: config.target,
            reference_scale: config.reference_scale,
        };
        let info = T::info();
        let parts = critical_section::with(|_| {
            T::Interrupt::disable();
            // The clock helper validates and routes both inputs and manages
            // the source-power vote. Serialize shared MRCC gate updates.
            // SAFETY: the peripheral token proves exclusive ownership.
            let parts = unsafe { enable_and_reset::<T>(&clock_config) }.map_err(Error::ClockSetup)?;
            info.stop();
            Ok(parts)
        })?;
        Ok(Self {
            info,
            reference_hz: parts.freq,
            scale: config.reference_scale,
            _wake_guard: parts.wake_guard,
            _phantom: PhantomData,
        })
    }

    /// Start repeated measurements, replacing any previous measurement.
    ///
    /// Each result still covers the configured reference window. Poll
    /// [`Self::result`] for the most recently completed measurement; result
    /// reads do not stop counting. Peripheral interrupts remain disabled,
    /// regardless of the driver's blocking or async mode.
    pub fn continuous(&mut self) {
        self.info
            .start(self.scale, InterruptEnable::Disabled, MeasurementMode::Continuous);
    }

    /// Start one measurement without waiting, replacing any previous one.
    ///
    /// Poll [`Self::result`] for completion. For a blocking wait or an
    /// interrupt-driven wait, use [`Freqme::blocking_measure`] or
    /// [`Freqme::measure`] respectively. This polling operation leaves the
    /// peripheral interrupt disabled in either driver mode.
    pub fn oneshot(&mut self) {
        self.info
            .start(self.scale, InterruptEnable::Disabled, MeasurementMode::OneShot);
    }

    /// Read the latest completed measurement without consuming it.
    ///
    /// Returns [`Error::NotReady`] before the first completion after starting
    /// or restarting, and after [`Self::stop`]. The latest continuous result
    /// remains readable while the next measurement is in progress;
    /// successive reads need not return a new sample.
    ///
    /// Threshold errors take precedence over readiness and remain latched
    /// until stop/restart. Hardware suspends continuous operation on either
    /// threshold violation. If both flags are set, `BelowMinimum` is reported.
    pub fn result(&self) -> Result<Measurement, Error> {
        if !self.info.read_status()?.result_ready_stat() {
            return Err(Error::NotReady);
        }
        let raw_count = self.info.regs.ctrl_r().read().result();
        // A continuous window can complete between the status and result reads.
        // Recheck latched errors before accepting the newly captured result.
        self.info.read_status()?;
        Ok(Measurement::new(raw_count, self.reference_hz, self.scale))
    }

    /// Stop counting, mask peripheral interrupts and clear result readiness.
    pub fn stop(&mut self) {
        self.info.stop();
    }
}

impl<'d> Freqme<'d, Blocking> {
    /// Create a blocking driver; no interrupt binding is needed.
    pub fn new_blocking<T: Instance>(peri: Peri<'d, T>, config: Config) -> Result<Self, Error> {
        Self::new_inner(peri, config)
    }

    /// Start a fresh measurement and busy-wait for its result.
    ///
    /// Both input clocks must remain running. This method has no timeout.
    /// Any continuous measurement is stopped before the new one-shot starts.
    pub fn blocking_measure(&mut self) -> Result<Measurement, Error> {
        self.oneshot();
        loop {
            match self.result() {
                Err(Error::NotReady) => cortex_m::asm::nop(),
                result => {
                    self.stop();
                    return result;
                }
            }
        }
    }
}

/// The result of [`Freqme::trim_firc`].
#[cfg(feature = "_mcxn")]
#[derive(Debug, Copy, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FircTrim {
    /// FIRC before trimming, in Hz.
    pub before_hz: u32,
    /// FIRC after trimming, in Hz.
    pub after_hz: u32,
    /// `FIRCTRIM[TRIMFINE]` as the boot ROM left it.
    pub factory_fine: u8,
    /// `FIRCTRIM[TRIMFINE]` now.
    pub fine: u8,
}

#[cfg(feature = "_mcxn")]
impl<'d> Freqme<'d, Blocking> {
    /// Trim FIRC (`fro_hf`, 48 MHz) against the 32.768 kHz crystal by
    /// adjusting `FIRCTRIM[TRIMFINE]`, in about 0.5 s.
    ///
    /// FIRC is specified to 2% from -20 to 85 °C untrimmed; a trim holds only
    /// at the temperature it was made at, so call this again as the
    /// temperature changes. The trim lasts until the next reset, which
    /// reloads the factory value. FIRC and OSC32K must be running.
    ///
    /// The search stays within 32 steps of the factory value, and if FIRC is
    /// ever measured outside 47 to 49 MHz it restores the factory value and
    /// returns [`Error::AboveMaximum`] or [`Error::BelowMinimum`]: FIRC may
    /// be driving the CPU at 1.0 V, where 50 MHz is the limit. The driver's
    /// configuration is left for these measurements: Osc32k against FroHf
    /// over 2^11 reference cycles.
    pub fn trim_firc(&mut self) -> Result<FircTrim, Error> {
        use crate::clocks::{firc_trim_fine, set_firc_trim_fine};
        const TARGET: u32 = 48_000_000;
        let mut config = Config::default();
        config.reference = ClockSource::Osc32k;
        config.target = ClockSource::FroHf;
        config.reference_scale =
            ReferenceScale::new(11).ok_or(Error::ClockSetup(crate::clocks::ClockError::InvalidConfig))?;
        embassy_embedded_hal::SetConfig::set_config(self, &config)?;

        let factory = firc_trim_fine();
        let measure = |this: &mut Self, fine: u8| -> Result<u32, Error> {
            set_firc_trim_fine(fine);
            let hz = this
                .blocking_measure()?
                .frequency_hz()
                .map_err(|_| Error::BelowMinimum)?;
            if hz > 49_000_000 {
                set_firc_trim_fine(factory);
                return Err(Error::AboveMaximum);
            }
            if hz < 47_000_000 {
                set_firc_trim_fine(factory);
                return Err(Error::BelowMinimum);
            }
            Ok(hz)
        };
        let before = measure(self, factory)?;
        let (mut lo, mut hi) = (factory.saturating_sub(32), factory.saturating_add(32));
        let hz_lo = measure(self, lo)?;
        let hz_hi = measure(self, hi)?;
        let rising = hz_hi >= hz_lo;
        let mut best = (factory, before);
        for (fine, hz) in [(lo, hz_lo), (hi, hz_hi)] {
            if hz.abs_diff(TARGET) < best.1.abs_diff(TARGET) {
                best = (fine, hz);
            }
        }
        while hi - lo > 1 {
            let mid = lo + (hi - lo) / 2;
            let hz = measure(self, mid)?;
            if hz.abs_diff(TARGET) < best.1.abs_diff(TARGET) {
                best = (mid, hz);
            }
            if (hz < TARGET) == rising {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        set_firc_trim_fine(best.0);
        Ok(FircTrim {
            before_hz: before,
            after_hz: best.1,
            factory_fine: factory,
            fine: best.0,
        })
    }
}

#[cfg(not(feature = "_mcxn"))]
impl<'d> Freqme<'d, Async> {
    /// Create an interrupt-driven driver with its FREQME interrupt binding.
    pub fn new_async<T: Instance>(
        peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, Error> {
        let driver = Self::new_inner(peri, config)?;
        T::Interrupt::unpend();
        // SAFETY: the binding ensures this instance's handler is installed.
        unsafe { T::Interrupt::enable() };
        Ok(driver)
    }

    /// Start a fresh measurement and await its completion.
    ///
    /// Cancellation stops counting, masks interrupts and clears status. The
    /// retained hardware RESULT is never returned as a fresh result on reuse.
    /// Wrap this in a timeout if the input clocks might stop.
    /// Any continuous measurement is stopped before the new one-shot starts.
    pub async fn measure(&mut self) -> Result<Measurement, Error> {
        let _stop = DropGuard::new((), |()| self.info.stop());
        self.info
            .start(self.scale, InterruptEnable::Enabled, MeasurementMode::OneShot);
        self.info
            .wait_cell
            .wait_for(|| self.info.completed_result.load(Ordering::Acquire) & COMPLETED != 0)
            .await
            .map_err(|_| Error::WaitClosed)?;
        self.info.read_status()?;
        let raw_count = self.info.completed_result.load(Ordering::Acquire) & !COMPLETED;
        Ok(Measurement::new(raw_count, self.reference_hz, self.scale))
    }
}

impl<'d, M: Mode> embassy_embedded_hal::SetConfig for Freqme<'d, M> {
    type Config = Config;
    type ConfigError = Error;

    /// Stop acquisition and apply new clock inputs, power policy and window.
    ///
    /// Acquisition remains stopped on success or failure. On error the last
    /// accepted routing, cached frequency/window and WakeGuard are retained.
    /// Start again with `oneshot`, `continuous` or a mode-specific wait method.
    #[cfg(feature = "_mcxn")]
    fn set_config(&mut self, config: &Self::Config) -> Result<(), Self::ConfigError> {
        self.stop();
        self.reference_hz = crate::clocks::periph_helpers::route_freqme(
            config.reference,
            config.target,
            config.reference_scale,
            config.reference_hz,
            config.target_hz,
        )
        .map_err(Error::ClockSetup)?;
        self.scale = config.reference_scale;
        Ok(())
    }

    #[cfg(not(feature = "_mcxn"))]
    fn set_config(&mut self, config: &Self::Config) -> Result<(), Self::ConfigError> {
        self.stop();
        let clock_config = FreqmeConfig {
            power: config.power,
            reference: config.reference,
            target: config.target,
            reference_scale: config.reference_scale,
        };
        let parts = with_clocks(|clocks| clock_config.pre_enable_config(clocks))
            .ok_or(Error::ClockSetup(ClockError::NeverInitialized))?
            .map_err(Error::ClockSetup)?;
        self.reference_hz = parts.freq;
        self.scale = config.reference_scale;
        self._wake_guard = parts.wake_guard;
        Ok(())
    }
}

impl<M: Mode> Drop for Freqme<'_, M> {
    fn drop(&mut self) {
        // Quiesce before the clock helper's WakeGuard is released. Like the
        // other instance-erased drivers, leave gate policy to the clock layer.
        self.info.stop();
    }
}

#[cfg(not(feature = "_mcxn"))]
trait InstanceGate: Gate<MrccPeriphConfig = FreqmeConfig> {}
#[cfg(not(feature = "_mcxn"))]
impl<T: Gate<MrccPeriphConfig = FreqmeConfig>> InstanceGate for T {}
#[cfg(feature = "_mcxn")]
trait InstanceGate: Gate {}
#[cfg(feature = "_mcxn")]
impl<T: Gate> InstanceGate for T {}

trait SealedInstance: InstanceGate {
    fn info() -> &'static Info;
    #[cfg(not(feature = "_mcxn"))]
    const PERF_INT_INCR: fn();
    #[cfg(not(feature = "_mcxn"))]
    const PERF_INT_WAKE_INCR: fn();
}

/// FREQME peripheral instance.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static + Send {
    /// Associated interrupt.
    #[cfg(not(feature = "_mcxn"))]
    type Interrupt: interrupt::typelevel::Interrupt;
}

enum InterruptEnable {
    Disabled,
    #[cfg_attr(feature = "_mcxn", allow(dead_code))]
    Enabled,
}

impl From<InterruptEnable> for bool {
    fn from(interrupt: InterruptEnable) -> Self {
        matches!(interrupt, InterruptEnable::Enabled)
    }
}

enum MeasurementMode {
    OneShot,
    Continuous,
}

impl From<MeasurementMode> for bool {
    fn from(mode: MeasurementMode) -> Self {
        matches!(mode, MeasurementMode::Continuous)
    }
}

struct Info {
    regs: pac::freqme::Freqme,
    #[cfg(not(feature = "_mcxn"))]
    wait_cell: WaitCell,
    #[cfg(not(feature = "_mcxn"))]
    completed_result: AtomicU32,
}

// SAFETY: register mutation is serialized by exclusive driver ownership and
// critical sections shared with the interrupt handler; WaitCell is Sync.
unsafe impl Sync for Info {}

impl Info {
    fn read_status(&self) -> Result<pac::freqme::Ctrlstat, Error> {
        let status = self.regs.ctrlstat().read();
        if status.lt_min_stat() {
            return Err(Error::BelowMinimum);
        }
        if status.gt_max_stat() {
            return Err(Error::AboveMaximum);
        }
        Ok(status)
    }

    fn stop(&self) {
        critical_section::with(|_| {
            // Do not assume this clears RESULT: hardware retains it on abort.
            self.regs.ctrl_w().write(|_| {});
            self.regs.ctrlstat().write(|w| {
                w.set_lt_min_stat(true);
                w.set_gt_max_stat(true);
                w.set_result_ready_stat(true);
            });
            cortex_m::asm::dsb();
            #[cfg(not(feature = "_mcxn"))]
            self.completed_result.store(0, Ordering::Release);
        });
    }

    fn start(&self, scale: ReferenceScale, interrupt: InterruptEnable, mode: MeasurementMode) {
        critical_section::with(|_| {
            self.stop();
            self.regs.ctrl_w().write(|w| {
                w.set_ref_scale(scale.exponent());
                w.set_result_ready_int_en(interrupt.into());
                w.set_continuous_mode_en(mode.into());
                w.set_measure_in_progress(true);
            });
        });
    }
}

/// FREQME interrupt handler. Bind it to the instance's interrupt.
#[cfg(not(feature = "_mcxn"))]
pub struct InterruptHandler<T: Instance>(PhantomData<T>);

#[cfg(not(feature = "_mcxn"))]
impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        T::PERF_INT_INCR();
        critical_section::with(|_| {
            let info = T::info();
            // An active lower-priority ISR may resume after a higher-priority
            // task drops the driver. NVIC masking alone cannot stop it. Check
            // the gate inside the same CS as teardown before accessing MMIO.
            // (MCXN never gates FREQME off after construction.)
            #[cfg(not(feature = "_mcxn"))]
            if !T::is_clock_enabled() {
                T::Interrupt::disable();
                return;
            }
            let status = info.regs.ctrlstat().read();
            if status.result_ready_stat() && status.result_ready_int_en() {
                // Capture RESULT before masking via CTRL_W: a zero write is
                // documented to reset RESULT, so never read it after masking.
                // CTRLSTAT's configuration fields are only readback mirrors.
                let result = info.regs.ctrl_r().read().result();
                info.regs.ctrl_w().write(|_| {});
                info.completed_result.store(COMPLETED | result, Ordering::Release);
                T::PERF_INT_WAKE_INCR();
                info.wait_cell.wake();
            }
        });
    }
}

impl SealedInstance for peripherals::FREQME0 {
    fn info() -> &'static Info {
        static INFO: Info = Info {
            regs: pac::FREQME0,
            #[cfg(not(feature = "_mcxn"))]
            wait_cell: WaitCell::new(),
            #[cfg(not(feature = "_mcxn"))]
            completed_result: AtomicU32::new(0),
        };
        &INFO
    }

    #[cfg(not(feature = "_mcxn"))]
    const PERF_INT_INCR: fn() = crate::perf_counters::incr_interrupt_freqme0;
    #[cfg(not(feature = "_mcxn"))]
    const PERF_INT_WAKE_INCR: fn() = crate::perf_counters::incr_interrupt_freqme0_wake;
}

impl Instance for peripherals::FREQME0 {
    #[cfg(not(feature = "_mcxn"))]
    type Interrupt = interrupt::typelevel::FREQME0;
}
