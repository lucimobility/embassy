//! Windowed Watchdog Timer (WWDT) driver for MCXA and MCXN microcontrollers.
//!
//! The WWDT is a hardware timer that can reset the system or generate an interrupt if the software fails to
//! periodically "feed" the watchdog within a specified time window. This helps detect
//! and recover from software failures or system hangs.
//!
//! WWDT0 is hardwired to `clk_1m`, the 1 MHz clock derived from FRO12M. On MCXA5xx, WWDT1
//! instead has a source mux and can additionally be driven from `clk_16k` or `fro_hf_div`; see
//! [`ClockConfig`]. Both instances have a `CLKDIV` pre-divider, and both then divide by a further
//! fixed factor of 4 inside the peripheral.
//!
//! On MCXN the WWDT1 mux and both dividers are in SYSCON (`WDT1CLKSEL`,
//! `WDTnCLKDIV`, up to divide-by-64), and the source enum is
//! [`WwdtClockSel`](crate::clocks::periph_helpers::WwdtClockSel).
//!
//! A timeout, or a feed outside the window, either resets the chip or raises
//! the WWDT interrupt ([`TimeoutAction`]). The warning interrupt fires a set
//! time before the timeout in either mode, so a reset can be preceded by a
//! chance to log or save state: [`Watchdog::wait_event`] returns when it
//! arrives. The warning period is at most 1023 counter ticks (about 4 ms at
//! the default `clk_1m / 4`), so the task waiting for it must be able to run
//! within that time; for work that must finish before the reset whatever the
//! executor is doing, bind a handler of your own to the interrupt instead.

#[cfg(feature = "embedded-mcu-hal")]
use core::convert::Infallible;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_time::Duration;
use maitake_sync::WaitCell;

#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::{Div4, PreEnableParts, WwdtClockSel, WwdtConfig, WwdtInstance};
#[cfg(feature = "_mcxn")]
use crate::clocks::periph_helpers::{Div8, PreEnableParts, WwdtClockSel};
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::{ClockError, Gate, PoweredClock, WakeGuard, enable_and_reset};
#[cfg(feature = "_mcxn")]
use crate::clocks::{ClockError, Gate, WakeGuard};
use crate::interrupt::typelevel;
use crate::interrupt::typelevel::{Handler, Interrupt};
use crate::pac;

/// WWDT0 Error types
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Clock configuration error.
    ClockSetup(ClockError),
    TimeoutTooSmall,
    TimeoutTooLarge,
    WarningTooLarge,
    /// The window is no longer than the warning, or longer than the timeout.
    InvalidWindow,
    /// [`TimeoutAction::Reset`] was requested for an instance that has timed
    /// out, or been fed outside its window, in interrupt mode since the chip
    /// last reset. The WWDT then resets the chip as soon as `MOD[WDRESET]` is
    /// set, whatever its flags and counter read.
    ResetAfterTimeout,
}

/// What the watchdog does on a timeout or a feed outside its window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TimeoutAction {
    /// Reset the chip (`MOD[WDRESET]`).
    Reset,
    /// Raise the WWDT interrupt and report [`Event::Timeout`]; the chip keeps
    /// running. The event also stops the watchdog (`MOD[WDEN]` clears; the
    /// counter holds after a feed outside the window and reloads after
    /// reaching zero); [`Watchdog::start`] restarts it. Until the chip next
    /// resets, the instance cannot then be set up with [`TimeoutAction::Reset`]
    /// ([`Error::ResetAfterTimeout`]).
    Interrupt,
}

/// A watchdog event, from [`Watchdog::wait_event`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Event {
    /// The counter reached the warning value: the timeout is `warning` away.
    Warning,
    /// The watchdog timed out or was fed outside its window, with
    /// [`TimeoutAction::Interrupt`].
    Timeout,
}

const EVENT_WARNING: u8 = 1 << 0;
const EVENT_TIMEOUT: u8 = 1 << 1;

/// WWDT clock configuration
///
/// The resolved frequency is divided by the WWDT's own fixed divide-by-4
/// prescaler (MCXA5xx RM Rev 1 34.2.2, Figure 172) before it reaches the
/// counter, so the tick rate is `source / div / 4`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockConfig {
    /// Powered clock configuration
    #[cfg(not(feature = "_mcxn"))]
    pub power: PoweredClock,
    /// WWDT clock source
    ///
    /// WWDT0 is hardwired to `clk_1m` and accepts only
    /// [`WwdtClockSel::Clk1M`]; anything else is rejected with
    /// [`Error::ClockSetup`].
    pub source: WwdtClockSel,
    /// WWDT pre-divider
    #[cfg(not(feature = "_mcxn"))]
    pub div: Div4,
    /// WWDT pre-divider (`WDTnCLKDIV`), 1 to 64.
    #[cfg(feature = "_mcxn")]
    pub div: Div8,
}

impl Default for ClockConfig {
    fn default() -> Self {
        Self {
            #[cfg(not(feature = "_mcxn"))]
            power: PoweredClock::NormalEnabledDeepSleepDisabled,
            // `clk_1m` is WWDT0's only source, and is the frequency the driver
            // assumed for both instances before the source became selectable.
            source: WwdtClockSel::Clk1M,
            #[cfg(not(feature = "_mcxn"))]
            div: const { Div4::no_div() },
            #[cfg(feature = "_mcxn")]
            div: const { Div8::no_div() },
        }
    }
}

/// WWDT configuration
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The time from a feed to the timeout.
    pub timeout: Duration,
    /// Raise the warning interrupt this long before the timeout, up to 1023
    /// counter ticks.
    pub warning: Option<Duration>,
    /// Accept feeds only once at most this long is left before the timeout:
    /// an earlier feed triggers [`Config::action`]. `None` accepts feeds at
    /// any time. It must be longer than `warning` and no longer than
    /// `timeout`.
    pub window: Option<Duration>,
    /// What a timeout or a feed outside the window does.
    pub action: TimeoutAction,
    /// Clock configuration
    pub clock: ClockConfig,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            timeout: Duration::from_secs(1),
            warning: None,
            window: None,
            action: TimeoutAction::Reset,
            clock: ClockConfig::default(),
        }
    }
}

/// Watchdog peripheral
pub struct Watchdog<'d> {
    info: &'static Info,
    /// Counter ticks per second, after the fixed divide-by-4.
    tick_hz: u32,
    action: TimeoutAction,
    /// Whether a warning was configured. With none, `WARNINT` is 0 and
    /// `WDINT` sets as the counter reaches 0, which is not reported.
    warning: bool,
    _phantom: PhantomData<&'d mut ()>,
    _wg: Option<WakeGuard>,
}

impl<'d> Watchdog<'d> {
    /// Create a new WWDT instance.
    ///
    /// Configure the WWDT, enables the interrupt, set the timeout and or warning value.
    ///
    /// # Arguments
    ///
    /// * `_peri` - The WWDT peripheral instance
    /// * `_irq` - Interrupt binding for WWDT0
    /// * `config - WWDT config with timeout and optional warning value
    pub fn new<T: Instance>(
        _peri: Peri<'d, T>,
        _irq: impl crate::interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, Error> {
        if config.action == TimeoutAction::Reset && T::info().timed_out.load(Ordering::Acquire) {
            return Err(Error::ResetAfterTimeout);
        }
        let parts = enable_clock::<T>(&config.clock)?;

        let frequency = parts.freq / 4;
        let watchdog = Self {
            info: T::info(),
            tick_hz: frequency,
            action: config.action,
            warning: config.warning.is_some(),
            _phantom: PhantomData,
            _wg: parts.wake_guard,
        };
        let cycles = |d: Duration| (frequency as u64 * d.as_micros()) / 1_000_000;

        let timeout_cycles = cycles(config.timeout);

        // Ensure the value fits in u32 and is within valid range
        //
        // Writing a value below FFh causes 00_00FFh to load into the
        // register. Therefore, the minimum timeout interval is TWDCLK
        // X 256 X 4.
        if timeout_cycles > 0xFFFFFF {
            return Err(Error::TimeoutTooLarge);
        }

        if timeout_cycles <= 0xFF {
            return Err(Error::TimeoutTooSmall);
        }

        let warning_cycles = config.warning.map(cycles).unwrap_or(0);
        if warning_cycles > 0x3FF {
            return Err(Error::WarningTooLarge);
        }
        // WINDOW resets to its maximum, which accepts feeds at any time.
        let window_cycles = match config.window.map(cycles) {
            Some(w) if w <= warning_cycles || w > timeout_cycles => return Err(Error::InvalidWindow),
            Some(w) => w,
            None => 0xFF_FFFF,
        };

        // WDTOF survives a watchdog reset.
        watchdog.clear_flags();
        watchdog.set_timeout_value(timeout_cycles as u32);
        watchdog
            .info
            .regs()
            .warnint()
            .write(|w| w.set_warnint(warning_cycles as u16));
        watchdog.set_window(window_cycles as u32);
        watchdog.write_mod(|w| w.set_wdreset(config.action == TimeoutAction::Reset));

        watchdog.lock_oscillator();

        T::Interrupt::unpend();

        // Safety: `_irq` ensures an Interrupt Handler exists.
        unsafe {
            T::Interrupt::enable();
        }

        Ok(watchdog)
    }

    /// Start the watchdog timer with the specified timeout period, or, in
    /// interrupt mode, restart it after a timeout.
    pub fn start(&mut self) {
        // After a timeout in interrupt mode the counter holds where a feed
        // error stopped it, or at the timeout it reloaded. If that is above
        // the window, open the window for the restarting feed and close it
        // again once the counter has reloaded.
        let window = self.info.regs().window().read().window();
        let held = self.info.regs().tv().read().count();
        let reopen = held > window;
        if reopen {
            self.set_window(0xFF_FFFF);
        }
        self.enable();
        self.feed();
        // The counter takes the feed a few watchdog clock cycles later. Until
        // then it can read at or below WARNINT (it resets to 0xFF), which
        // raises a warning that does not belong to this run.
        let mut polls = 10_000_000u32;
        while self.info.regs().tv().read().count() == held && polls > 0 {
            polls -= 1;
        }
        if reopen {
            self.set_window(window);
        }
        self.clear_flags();

        // Set the WDPROTECT bit to false after the Feed Sequence (0xAA, 0x55)
        self.set_flexible_mode();
    }

    /// Feed the watchdog to prevent timeout.
    ///
    /// This must be called periodically before the timeout period expires to prevent
    /// the watchdog from triggering a reset or interrupt.
    pub fn feed(&self) {
        critical_section::with(|_cs| {
            self.info.regs().feed().write(|w| w.set_feed(0xAA));
            self.info.regs().feed().write(|w| w.set_feed(0x55));
        });
    }

    /// Whether the watchdog is counting: after [`Self::start`] and until a
    /// timeout in interrupt mode.
    pub fn is_running(&self) -> bool {
        self.info.regs().mod_().read().wden()
    }

    /// The time left before the watchdog times out, from the counter.
    ///
    /// With a window configured, a feed is accepted once this is no longer
    /// than the window. The counter takes a feed a few watchdog clock cycles
    /// after it is written (about 20 µs at the default 250 kHz).
    pub fn time_left(&self) -> Duration {
        let ticks = self.info.regs().tv().read().count();
        Duration::from_micros(ticks as u64 * 1_000_000 / self.tick_hz as u64)
    }

    /// Wait for the next warning (if [`Config::warning`] is set), or, with
    /// [`TimeoutAction::Interrupt`], timeout. An event that arrived since the last call returns at once; a
    /// timeout is reported before a warning when both are pending.
    ///
    /// In interrupt mode a feed outside the window raises the interrupt, but
    /// the counter reaching zero only sets `MOD[WDTOF]` and stops the
    /// watchdog. While the watchdog runs in that mode this also waits on an
    /// [`embassy_time`] timer for the time left, and then reads the flag.
    pub async fn wait_event(&self) -> Event {
        loop {
            if let Some(event) = self.take_event() {
                return event;
            }
            let woken = self.info.waker.wait();
            if self.action == TimeoutAction::Interrupt && self.is_running() {
                // A tick past the counter's end.
                let left = self.time_left() + Duration::from_micros(1_000_000 / self.tick_hz as u64 + 1);
                let _ = embassy_futures::select::select(woken, embassy_time::Timer::after(left)).await;
            } else {
                let _ = woken.await;
            }
        }
    }

    /// Take a latched event, or a timeout the interrupt did not report.
    fn take_event(&self) -> Option<Event> {
        let events = &self.info.events;
        let take = |bit: u8| events.fetch_and(!bit, Ordering::AcqRel) & bit != 0;
        if take(EVENT_TIMEOUT) {
            return Some(Event::Timeout);
        }
        if self.action == TimeoutAction::Interrupt {
            let timed_out = critical_section::with(|_| {
                let mut v = self.info.regs().mod_().read();
                if !v.wdtof() {
                    return false;
                }
                // A written 0 clears WDTOF; a written 0 leaves WDINT alone.
                v.set_wdtof(false);
                v.set_wdint(false);
                self.info.regs().mod_().write_value(v);
                true
            });
            if timed_out {
                self.info.timed_out.store(true, Ordering::Release);
                return Some(Event::Timeout);
            }
        }
        (take(EVENT_WARNING) && self.warning).then_some(Event::Warning)
    }

    /// Write `MOD` through `f`, leaving the flags alone. `WDINT` clears on a
    /// written 1, so it is written 0; `WDTOF` takes the written value, so it
    /// is written back as read.
    fn write_mod(&self, f: impl FnOnce(&mut pac::wwdt::Mod)) {
        let mut v = self.info.regs().mod_().read();
        v.set_wdint(false);
        f(&mut v);
        self.info.regs().mod_().write_value(v);
    }

    /// Clear the warning and timeout flags, and any event they latched.
    fn clear_flags(&self) {
        critical_section::with(|_| {
            let mut v = self.info.regs().mod_().read();
            v.set_wdint(true);
            v.set_wdtof(false);
            self.info.regs().mod_().write_value(v);
            self.info.events.store(0, Ordering::Relaxed);
        });
    }

    /// Enable the watchdog timer.
    /// Function is blocking until the watchdog is actually started.
    fn enable(&self) {
        self.write_mod(|w| w.set_wden(true));
        while self.info.regs().tc().read().count() == 0xFF {}
    }

    /// Set the watchdog protection mode to flexible.
    fn set_flexible_mode(&self) {
        self.write_mod(|w| w.set_wdprotect(false));
    }

    /// Set the window value in clock cycles.
    fn set_window(&self, window: u32) {
        self.info.regs().window().write(|w| w.set_window(window));
    }

    /// Set the timeout value in clock cycles.
    ///
    /// # Arguments
    ///
    /// * `timeout` - Number of clock cycles before timeout.
    fn set_timeout_value(&self, timeout: u32) {
        self.info.regs().tc().write(|w| w.set_count(timeout));
    }

    /// Lock the oscillator to prevent disabling or powering down the watchdog oscillator.
    fn lock_oscillator(&self) {
        self.write_mod(|w| w.set_lock(true));
    }
}

/// WWDT interrupt handler.
///
/// Clears the warning and timeout flags and wakes [`Watchdog::wait_event`].
/// A timeout in reset mode resets the chip before this runs.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        crate::perf_counters::incr_interrupt_wwdt();
        let info = T::info();
        let mut v = info.regs().mod_().read();
        let mut events = 0;
        if v.wdtof() {
            events |= EVENT_TIMEOUT;
            // In reset mode the chip resets instead, so this is interrupt mode.
            info.timed_out.store(true, Ordering::Release);
        }
        if v.wdint() {
            events |= EVENT_WARNING;
        }
        if events != 0 {
            // A written 0 clears WDTOF and a written 1 clears WDINT.
            v.set_wdtof(false);
            info.regs().mod_().write_value(v);
            info.events.fetch_or(events, Ordering::AcqRel);
            info.waker.wake();
        }
    }
}

#[cfg(not(feature = "_mcxn"))]
fn enable_clock<T: Instance>(clock: &ClockConfig) -> Result<PreEnableParts, Error> {
    let conf = WwdtConfig {
        power: clock.power,
        source: clock.source,
        div: clock.div,
        instance: T::CLOCK_INSTANCE,
    };
    // SAFETY: the caller holds the `Peri<T>` exclusively.
    unsafe { enable_and_reset::<T>(&conf) }.map_err(Error::ClockSetup)
}

#[cfg(feature = "_mcxn")]
fn enable_clock<T: Instance>(clock: &ClockConfig) -> Result<PreEnableParts, Error> {
    // SAFETY: the caller holds the `Peri<T>` exclusively.
    unsafe { crate::clocks::periph_helpers::enable_wwdt::<T>(T::INDEX, clock.source, clock.div) }
        .map_err(Error::ClockSetup)
}

#[cfg(not(feature = "_mcxn"))]
pub(crate) trait InstanceGate: Gate<MrccPeriphConfig = WwdtConfig> {}
#[cfg(not(feature = "_mcxn"))]
impl<T: Gate<MrccPeriphConfig = WwdtConfig>> InstanceGate for T {}
#[cfg(feature = "_mcxn")]
pub(crate) trait InstanceGate: Gate {}
#[cfg(feature = "_mcxn")]
impl<T: Gate> InstanceGate for T {}

pub(crate) trait SealedInstance: InstanceGate {
    /// Clock instance
    #[cfg(not(feature = "_mcxn"))]
    const CLOCK_INSTANCE: WwdtInstance;
    /// The instance number, `n` in `WWDTn`.
    #[cfg(feature = "_mcxn")]
    const INDEX: usize;

    fn info() -> &'static Info;
}

/// WWDT Instance
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static + Send {
    /// Interrupt for this WWDT instance.
    type Interrupt: typelevel::Interrupt;
}

pub(crate) struct Info {
    pub(crate) regs: pac::wwdt::Wwdt,
    pub(crate) events: AtomicU8,
    pub(crate) waker: WaitCell,
    /// A timeout or feed error has occurred in interrupt mode since the chip
    /// reset; see [`Error::ResetAfterTimeout`].
    pub(crate) timed_out: AtomicBool,
}

impl Info {
    #[inline(always)]
    fn regs(&self) -> pac::wwdt::Wwdt {
        self.regs
    }
}

unsafe impl Sync for Info {}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_wwdt_instance {
    ($n:literal) => {
        pastey::paste! {
            impl $crate::wwdt::SealedInstance for $crate::peripherals::[<WWDT $n>] {
                #[cfg(not(feature = "_mcxn"))]
                const CLOCK_INSTANCE: $crate::clocks::periph_helpers::WwdtInstance =
                    $crate::clocks::periph_helpers::WwdtInstance::[<Wwdt $n>];
                #[cfg(feature = "_mcxn")]
                const INDEX: usize = $n;

                fn info() -> &'static $crate::wwdt::Info {
                    static INFO: $crate::wwdt::Info = $crate::wwdt::Info {
                        regs: $crate::pac::[<WWDT $n>],
                        events: ::core::sync::atomic::AtomicU8::new(0),
                        waker: maitake_sync::WaitCell::new(),
                        timed_out: ::core::sync::atomic::AtomicBool::new(false),
                    };
                    &INFO
                }
            }

            impl $crate::wwdt::Instance for $crate::peripherals::[<WWDT $n>] {
                type Interrupt = $crate::interrupt::typelevel::[<WWDT $n>];
            }
        }
    };
}

#[cfg(feature = "embedded-mcu-hal")]
impl embedded_mcu_hal::watchdog::Watchdog for Watchdog<'_> {
    type Error = Infallible;

    fn feed(&mut self) -> Result<(), Self::Error> {
        Self::feed(self);
        Ok(())
    }
}
