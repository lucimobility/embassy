//! MCXN clock support for CPU0.
//!
//! [`config::MainClock`] selects one of a fixed set of `main_clk` operating
//! points: FRO12 at 12 MHz, FIRC at 48 MHz, or PLL0 at 150 MHz. With
//! `main_clk` parked on FRO12, `init` sets the core rail to the lowest voltage
//! that supports the profile ([`config::ClocksConfig::core_voltage`] can ask
//! for a higher one), the flash wait states to exactly what that voltage and
//! frequency need, and the SRAM timing to match, in the order RM 37.3.2 gives
//! for raising or for lowering. Then it starts the source and attaches it.
//! `clk_1m` runs at 1 MHz in every profile.
//!
//! The boot ROM leaves the rail at 1.0 V, but `ACTIVE_CFG` resets only on a
//! power-on reset, so a 150 MHz boot leaves 1.2 V behind for the next one.
//! Changing the rail disables the glitch detectors' chip reset, as NXP's
//! startup code does; the transient would otherwise reset the chip.

use core::cell::RefCell;

pub use self::power::CoreVoltage;
pub use self::sleep::{PoweredClock, WakeGuard, active_wake_guards, deep_sleep_if_possible};
pub(crate) use self::sleep::{WakeHold, deep_sleep_count};
use crate::pac;

mod osc;
mod pll;
mod power;
mod sleep;

/// Configuration of the MCXN clock profile.
pub mod config {
    pub use super::sleep::CoreSleep;

    /// The source and rate of `main_clk`, and so of the CPU.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum MainClock {
        /// FRO12 (SIRC) at 12 MHz, at 1.0 V with no flash wait states. FIRC,
        /// and so `fro_hf`, is stopped unless
        /// [`ClocksConfig::fro_hf`] or [`ClocksConfig::fro_hf_div`] asks for
        /// it; peripherals that select `fro_hf` (the default FlexSPI clock,
        /// `AdcClockSel::FroHf`) then fail with
        /// [`ClockError::SourceDisabled`](super::ClockError::SourceDisabled).
        #[default]
        Fro12m,
        /// FIRC at 48 MHz, at 1.0 V with one flash wait state. `fro_hf` is
        /// the same 48 MHz clock.
        Firc48m,
        /// PLL0 at 150 MHz from FIRC at 48 MHz, with the core rail at 1.2 V
        /// (overdrive). FIRC, and so `fro_hf`, stays at 48 MHz.
        ///
        /// This disables the VDD_CORE glitch detectors' chip reset, as NXP's
        /// startup code does on every MCXN part: changing the rail would
        /// otherwise reset the chip.
        Pll0At150m,
        /// PLL0 at 150 MHz from the system oscillator, with the core rail at
        /// 1.2 V as for [`Self::Pll0At150m`]. [`ClocksConfig::sosc`] must be
        /// set, with a frequency that is a multiple of 6 MHz (such as 24 MHz).
        /// FIRC still runs at 48 MHz for `fro_hf`.
        Pll0At150mFromSosc,
    }

    /// MCXN clock configuration.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub struct ClocksConfig {
        /// What drives `main_clk`.
        pub main_clock: MainClock,
        /// Keep FIRC running at 48 MHz for `fro_hf` with
        /// [`MainClock::Fro12m`]. The other profiles run it anyway.
        pub fro_hf: bool,
        /// Run the core rail at this voltage instead of the lowest one the
        /// profile supports (1.0 V for FRO12 and FIRC, 1.2 V for PLL0). A
        /// voltage too low for the profile fails with
        /// [`ClockError::InvalidConfig`](super::ClockError::InvalidConfig).
        pub core_voltage: Option<super::CoreVoltage>,
        /// Run `fro_hf_div`, FIRC's 48 MHz output divided by this divisor
        /// (`FROHFDIV`), for peripherals that select it, such as
        /// [`FlexcommClockSel::FroHfDiv`](super::periph_helpers::FlexcommClockSel::FroHfDiv).
        /// `None` leaves the divider halted, as at reset.
        pub fro_hf_div: Option<super::periph_helpers::Div8>,
        /// Start the system oscillator (SOSC) on `XTAL48M`/`EXTAL48M` (P1_30
        /// and P1_31), which drives `clk_in`. `None` leaves it off. Those two
        /// pads must not be used for anything else.
        pub sosc: Option<Sosc>,
        /// Start the 32.768 kHz crystal oscillator (OSC32K, on `EXTAL32K` P5_0
        /// and `XTAL32K` P5_1) in normal mode. `None` leaves it as it is: VBAT
        /// keeps it running across resets.
        pub osc32k: Option<Osc32k>,
        /// How deeply CPU0 sleeps when idle.
        pub core_sleep: CoreSleep,
        /// Deep Sleep options, used with [`CoreSleep::DeepSleep`].
        pub deep_sleep: DeepSleepConfig,
        /// Turn off the core, system and I/O supply voltage detectors (LVD and
        /// HVD) in Active mode, which the boot ROM leaves on. They stay off
        /// in Deep Sleep either way. Without them a sagging supply is not
        /// caught before the brown-out reset.
        pub disable_voltage_detectors: bool,
    }

    /// What keeps running in Deep Sleep, beyond what drivers ask for.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub struct DeepSleepConfig {
        /// Keep FRO12M, and so `clk_1m`, running in Deep Sleep. The OSTIMER
        /// time driver always keeps it, and so does a driver set up with
        /// [`PoweredClock::AlwaysEnabled`](super::PoweredClock::AlwaysEnabled)
        /// on it.
        pub keep_fro12m: bool,
        /// Keep FIRC (`fro_hf`) and the bandgap running in Deep Sleep.
        pub keep_firc: bool,
        /// Experimental: run the DCDC in pulse refresh in Deep Sleep instead
        /// of at low drive strength, recharging the rail every
        /// `PULSE_REFRESH_CNT + 2` periods of the low-power reference clock
        /// and leaving it unregulated in between (RM 37.3.4.1). Too long a
        /// period lets the rail droop into a brown-out; check the current and
        /// the rail on the board before relying on it.
        pub dcdc_pulse_refresh: Option<u16>,
    }

    /// Internal load capacitance on one OSC32K pin, 0 to 30 pF in 2 pF steps
    /// (`OSCCTLA[EXTAL_CAP_SEL]`/`[XTAL_CAP_SEL]`).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct Osc32kCap(u8);

    impl Osc32kCap {
        /// `pf` picofarads; `None` unless it is even and at most 30.
        pub const fn from_pf(pf: u8) -> Option<Self> {
            if pf <= 30 && pf.is_multiple_of(2) {
                Some(Self(pf / 2))
            } else {
                None
            }
        }

        /// The capacitance in picofarads.
        pub const fn pf(self) -> u8 {
            self.0 * 2
        }

        pub(crate) const fn bits(self) -> u8 {
            self.0
        }
    }

    /// OSC32K amplifier gain for the crystal's ESR (`OSCCTLA[COARSE_AMP_GAIN]`;
    /// see the datasheet for the ranges).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[repr(u8)]
    pub enum Osc32kGain {
        /// ESR range 0.
        EsrRange0 = 0,
        /// ESR range 1.
        EsrRange1 = 1,
        /// ESR range 2.
        EsrRange2 = 2,
        /// ESR range 3.
        EsrRange3 = 3,
    }

    /// OSC32K configuration for normal mode with the internal load capacitor
    /// banks. Normal mode keeps the banks connected, so it suits boards
    /// without external load capacitors.
    ///
    /// The total load on each pin is the selected capacitance plus the pin
    /// and PCB parasitics; choose them for the crystal's specified load.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub struct Osc32k {
        /// Capacitance on `EXTAL32K`.
        pub extal_cap: Osc32kCap,
        /// Capacitance on `XTAL32K`.
        pub xtal_cap: Osc32kCap,
        /// Amplifier gain.
        pub gain: Osc32kGain,
        /// Lock the oscillator settings (`OSCLCKA`) until a VBAT power-on
        /// reset.
        pub lock: bool,
    }

    impl Osc32k {
        /// Normal mode with `cap` on both pins and `gain`, unlocked.
        pub const fn new(cap: Osc32kCap, gain: Osc32kGain) -> Self {
            Self {
                extal_cap: cap,
                xtal_cap: cap,
                gain,
                lock: false,
            }
        }
    }

    /// The system oscillator's input.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum SoscMode {
        /// A crystal between `XTAL48M` and `EXTAL48M`, driven by the internal
        /// oscillator.
        Crystal,
        /// An external clock on `EXTAL48M`.
        ExternalClock,
    }

    /// System oscillator configuration.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct Sosc {
        /// Crystal or input frequency in hertz, 16 to 66 MHz.
        pub frequency: u32,
        /// Crystal or external clock.
        pub mode: SoscMode,
    }

    impl Sosc {
        /// A crystal of `frequency` hertz, such as the FRDM-MCXN947's 24 MHz.
        pub const fn crystal(frequency: u32) -> Self {
            Self {
                frequency,
                mode: SoscMode::Crystal,
            }
        }
    }
}

/// A nominal clock frequency established by source/divider readback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Clock {
    /// Nominal frequency in hertz, following the MCXA clock API's `u32` convention.
    ///
    /// This is calculated from source/divider readback, not independently measured.
    pub frequency: u32,
}

/// Clocks available in the non-deep-sleep MCXN profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Clocks {
    /// Main clock before the AHB divider.
    pub main_clk: Clock,
    /// Primary CPU/system/AHB clock after the AHB divider.
    pub cpu_system_clk: Clock,
    /// Slow peripheral-bus clock, fixed at one quarter of the system clock.
    pub slow_clk: Clock,
    /// Independent 1 MHz FRO12 output used by the OSTIMER time driver.
    pub clk_1m: Clock,
    /// PLL0's output, when the profile brought it up.
    pub pll0_clk: Option<Clock>,
    /// FIRC's 48 MHz output (`fro_hf`), when FIRC runs: in the FIRC and PLL0
    /// profiles, or with [`ClocksConfig::fro_hf`](config::ClocksConfig::fro_hf)
    /// or [`ClocksConfig::fro_hf_div`](config::ClocksConfig::fro_hf_div) set.
    pub fro_hf: Option<Clock>,
    /// FIRC's 48 MHz output through `FROHFDIV`, when configured.
    pub fro_hf_div: Option<Clock>,
    /// `clk_in`, from the system oscillator, when configured.
    pub clk_in: Option<Clock>,
    /// The 32.768 kHz crystal oscillator, when it runs.
    pub osc32k: Option<Clock>,
    /// What OSC32K setup did.
    pub osc32k_status: Osc32kStatus,
    /// The core rail voltage, as read back after initialization. `None` if
    /// the enabled regulator reports a reserved level.
    pub core_voltage: Option<CoreVoltage>,
    /// How deeply CPU0 sleeps when idle.
    pub core_sleep: config::CoreSleep,
}

/// Outcome of OSC32K setup against the oscillator retained in the VBAT
/// domain.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Osc32kStatus {
    /// OSC32K was not requested.
    #[default]
    NotRequested,
    /// It runs with the requested settings: started now, or already running
    /// with them.
    Requested,
    /// An unlocked oscillator ran with other settings and was restarted. The
    /// RTC loses up to the start-up time once.
    Restarted,
    /// A locked oscillator runs with other settings. It keeps running; the
    /// requested settings apply after a VBAT power-on reset.
    LockedMismatch,
    /// A locked oscillator is disabled. There is no 32 kHz crystal clock until
    /// a VBAT power-on reset.
    LockedDisabled,
}

/// Startup phase retained in diagnostics when hardware does not settle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ClockPhase {
    /// Enable and validate the slow internal oscillator (FRO12).
    Sirc,
    /// Select and verify the source of the main system clock.
    MainSource,
    /// Configure and stabilize the AHB clock divider.
    AhbDivider,
    /// Release and stabilize the fixed slow-clock divider.
    SlowDivider,
    /// Raise the SPC core regulators' voltage.
    CoreVoltage,
    /// Retime the SRAM for the core voltage.
    SramVoltage,
    /// Enable and validate the fast internal oscillator (FIRC).
    Firc,
    /// Configure and lock PLL0.
    Pll0,
    /// Start the `FROHFDIV` divider.
    FroHfDiv,
    /// Start and validate the system oscillator (SOSC).
    Sosc,
    /// Start the 32.768 kHz crystal oscillator (OSC32K).
    Osc32k,
    /// Enable or disable a peripheral's register-interface clock.
    PeripheralGate,
    /// Assert, release, or verify a peripheral reset.
    PeripheralReset,
}

impl core::fmt::Display for ClockPhase {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Sirc => "SIRC setup",
            Self::MainSource => "main clock source selection",
            Self::AhbDivider => "AHB divider setup",
            Self::SlowDivider => "slow clock divider setup",
            Self::CoreVoltage => "core voltage change",
            Self::SramVoltage => "SRAM voltage change",
            Self::Firc => "FIRC setup",
            Self::Pll0 => "PLL0 setup",
            Self::FroHfDiv => "fro_hf_div setup",
            Self::Sosc => "SOSC setup",
            Self::Osc32k => "OSC32K setup",
            Self::PeripheralGate => "peripheral clock gating",
            Self::PeripheralReset => "peripheral reset",
        })
    }
}

/// A failure while establishing the MCXN clock profile or peripheral clocks.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ClockError {
    /// A clock snapshot was already published by an earlier initialization.
    AlreadyInitialized,
    /// The numeric device-type readback does not match the selected chip feature.
    /// Contains the observed `DEVICE_TYPE_NUM` value.
    WrongChip(u16),
    /// CPU1 is not held in reset on a dual-core chip.
    OtherCoreActive,
    /// Hardware did not reach the required state within the startup polling budget.
    Timeout(ClockPhase),
    /// A register readback did not match the supported profile or required state.
    InvalidReadback(ClockPhase),
    /// `LP_FLEXCOMMn` is owned by a driver of another personality (LPUARTn,
    /// LPSPIn or LPI2Cn). Contains `n`.
    FlexcommInUse(u8),
    /// LPUARTn and LPI2Cn share `LP_FLEXCOMMn`, and the second driver requested
    /// a different functional clock from the one the first programmed.
    /// Contains `n`.
    FlexcommClockMismatch(u8),
    /// A peripheral selected a clock source that [`init`] did not enable.
    SourceDisabled,
    /// The configuration asks for something the hardware cannot do, such as
    /// a system oscillator frequency outside 16 to 66 MHz.
    InvalidConfig,
}

impl core::fmt::Display for ClockError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::AlreadyInitialized => f.write_str("clocks are already initialized"),
            Self::WrongChip(part) => write!(f, "unexpected MCXN device type {part:#06x}"),
            Self::OtherCoreActive => f.write_str("CPU1 must be held in reset"),
            Self::Timeout(phase) => write!(f, "timed out during {phase}"),
            Self::InvalidReadback(phase) => write!(f, "invalid readback during {phase}"),
            Self::FlexcommInUse(n) => write!(f, "LP_FLEXCOMM{n} is in use by another personality"),
            Self::FlexcommClockMismatch(n) => write!(f, "LP_FLEXCOMM{n} is shared with a different functional clock"),
            Self::SourceDisabled => f.write_str("the selected clock source is not enabled"),
            Self::InvalidConfig => f.write_str("the clock configuration is not supported"),
        }
    }
}

impl core::error::Error for ClockError {}

static CLOCKS: critical_section::Mutex<RefCell<Option<Clocks>>> = critical_section::Mutex::new(RefCell::new(None));

// A finite polling budget, not a wall-clock timeout or an Embassy timer. No
// initialized timer is available while switching the clocks that feed it.
pub(crate) use pll::{firc_trim_fine, set_firc_trim_fine};

/// FIRC's frequency, which is `fro_hf`, in every MCXN clock profile.
#[cfg(mcxn_clkout)]
pub(crate) const FIRC_48M_HZ: u32 = pll::FIRC_48M_HZ;

/// CLKOUT's frequency limit at `voltage` (RM 33.2); mid drive's when unknown.
#[cfg(mcxn_clkout)]
pub(crate) fn clkout_max_hz(voltage: Option<CoreVoltage>) -> u32 {
    match voltage {
        Some(CoreVoltage::Over) => 100_000_000,
        Some(CoreVoltage::Normal) => 64_000_000,
        Some(CoreVoltage::Mid) | None => 32_000_000,
    }
}

pub(crate) fn wait(phase: ClockPhase, mut ready: impl FnMut() -> bool) -> Result<(), ClockError> {
    for _ in 0..1_000_000 {
        if ready() {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(ClockError::Timeout(phase))
}

/// Establish the configured clock profile exactly once.
pub fn init(config: config::ClocksConfig) -> Result<(), ClockError> {
    critical_section::with(|cs| {
        if CLOCKS.borrow_ref(cs).is_some() {
            return Err(ClockError::AlreadyInitialized);
        }
        let syscon = pac::SYSCON0;
        let part = (syscon.device_type().read().0 & 0xffff) as u16;
        if part != crate::_generated::MCXN_DEVICE_TYPE {
            return Err(ClockError::WrongChip(part));
        }
        #[cfg(not(feature = "_mcxn2xx"))]
        if !syscon.cpuctrl().read().cpu1rsten() {
            return Err(ClockError::OtherCoreActive);
        }

        // Enable the register interface only. Never reset a live clock block.
        syscon.ahbclkctrl2().modify(|w| w.set_scg(true));
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        let scg = pac::SCG0;
        if scg.sirccsr().read().sircerr() {
            return Err(ClockError::InvalidReadback(ClockPhase::Sirc));
        }
        scg.sirccsr().modify(|w| {
            // SIRCERR is W1C: do not clear a newly latched error in this RMW.
            w.set_sircerr(false);
            w.set_lk(false);
        });
        scg.sirccsr().modify(|w| {
            w.set_sircerr(false);
            w.set_sirc_clk_periph_en(true);
            w.set_sircsten(false);
        });
        wait(ClockPhase::Sirc, || scg.sirccsr().read().sircvld())?;
        if scg.sirccsr().read().sircerr() {
            return Err(ClockError::InvalidReadback(ClockPhase::Sirc));
        }

        // Park on FRO12, which is valid at every core voltage and wait-state
        // count, so the steps below cannot under-clock the flash or load the
        // regulator while it moves. The FRO12 profile stays here with the
        // inherited voltage and flash timing, which suffice at 12 MHz.
        attach(SCS_SIRC)?;
        syscon.ahbclkdiv().modify(|w| w.set_div(0));
        wait(ClockPhase::AhbDivider, || !syscon.ahbclkdiv().read().unstab())?;
        syscon.slowclkdiv().modify(|w| {
            w.set_reset(false);
            w.set_halt(false);
        });
        wait(ClockPhase::SlowDivider, || !syscon.slowclkdiv().read().unstab())?;

        let clk_in = match &config.sosc {
            None => None,
            Some(sosc) => Some(Clock {
                frequency: osc::configure_sosc(sosc)?,
            }),
        };

        let osc32k_status = match &config.osc32k {
            None => Osc32kStatus::NotRequested,
            Some(osc32k) => osc::configure_osc32k(osc32k)?,
        };
        let osc32k = matches!(
            osc32k_status,
            Osc32kStatus::Requested | Osc32kStatus::Restarted | Osc32kStatus::LockedMismatch
        )
        .then_some(Clock { frequency: 32_768 });

        // The rail and flash timing for the target, set while main_clk is
        // parked on FRO12, which every voltage and wait-state count supports.
        let target_hz = match config.main_clock {
            config::MainClock::Fro12m => SIRC_HZ,
            config::MainClock::Firc48m => pll::FIRC_48M_HZ,
            config::MainClock::Pll0At150m | config::MainClock::Pll0At150mFromSosc => pll::PLL0_HZ,
        };
        let voltage = match config.core_voltage {
            Some(v) => v,
            None if target_hz <= power::max_system_clk_hz(CoreVoltage::Mid) => CoreVoltage::Mid,
            None if target_hz <= power::max_system_clk_hz(CoreVoltage::Normal) => CoreVoltage::Normal,
            None => CoreVoltage::Over,
        };
        let rwsc = power::flash_wait_states(voltage, target_hz).ok_or(ClockError::InvalidConfig)?;
        let current = power::core_voltage().ok_or(ClockError::InvalidReadback(ClockPhase::CoreVoltage))?;
        if voltage != current {
            power::disable_glitch_reset();
        }
        if voltage > current {
            power::set_core_voltage(voltage)?;
            power::set_flash_wait_states(rwsc);
            power::set_sram_voltage(voltage)?;
        } else {
            power::set_flash_wait_states(rwsc);
            if voltage < current {
                power::set_sram_voltage(voltage)?;
                power::set_core_voltage(voltage)?;
            }
        }
        if power::core_voltage() != Some(voltage) {
            return Err(ClockError::InvalidReadback(ClockPhase::CoreVoltage));
        }

        let (main_hz, scs, pll0_clk) = match config.main_clock {
            config::MainClock::Fro12m => (SIRC_HZ, SCS_SIRC, None),
            config::MainClock::Firc48m => {
                pll::configure_firc_48m()?;
                attach(SCS_FIRC)?;
                (pll::FIRC_48M_HZ, SCS_FIRC, None)
            }
            config::MainClock::Pll0At150m | config::MainClock::Pll0At150mFromSosc => {
                let source = match config.main_clock {
                    config::MainClock::Pll0At150mFromSosc => {
                        pll::Pll0Source::Sosc(clk_in.ok_or(ClockError::InvalidConfig)?.frequency)
                    }
                    _ => pll::Pll0Source::Firc,
                };
                if source.ndiv().is_none() {
                    return Err(ClockError::InvalidConfig);
                }
                pll::configure_firc_48m()?;
                let hz = pll::configure_pll0_150m(source)?;
                attach(SCS_PLL0)?;
                (hz, SCS_PLL0, Some(Clock { frequency: hz }))
            }
        };

        gate_unused_clocks();
        if config.disable_voltage_detectors {
            power::disable_active_voltage_detectors()?;
        }
        sleep::configure(config.core_sleep, &config.deep_sleep)?;

        // FIRC runs for the FIRC and PLL0 profiles. With FRO12 it runs only
        // when asked for, directly or through `fro_hf_div`; otherwise it is
        // stopped, as the boot ROM leaves it running.
        let fro_hf_wanted = config.fro_hf || config.fro_hf_div.is_some();
        if config.main_clock == config::MainClock::Fro12m {
            if fro_hf_wanted {
                // Safe while FRO12 drives main_clk.
                pll::configure_firc_48m()?;
            } else {
                pll::stop_firc()?;
            }
        }
        let fro_hf = (config.main_clock != config::MainClock::Fro12m || fro_hf_wanted).then_some(Clock {
            frequency: pll::FIRC_48M_HZ,
        });

        let fro_hf_div = match config.fro_hf_div {
            None => None,
            Some(div) => {
                // FROHFDIV has no RESET field, and a write clears HALT.
                let reg = syscon.frohfdiv();
                reg.write(|w| w.set_div(div.into_bits()));
                wait(ClockPhase::FroHfDiv, || !reg.read().unstab())?;
                if reg.read().div() != div.into_bits() {
                    return Err(ClockError::InvalidReadback(ClockPhase::FroHfDiv));
                }
                Some(Clock {
                    frequency: pll::FIRC_48M_HZ / div.into_divisor(),
                })
            }
        };

        let divider = syscon.ahbclkdiv().read();
        let slow = syscon.slowclkdiv().read();
        if scg.csr().read().scs().to_bits() != scs || divider.div() != 0 {
            return Err(ClockError::InvalidReadback(ClockPhase::MainSource));
        }
        if slow.halt() || slow.reset() {
            return Err(ClockError::InvalidReadback(ClockPhase::SlowDivider));
        }
        let system = main_hz / (u32::from(divider.div()) + 1);
        *CLOCKS.borrow_ref_mut(cs) = Some(Clocks {
            main_clk: Clock { frequency: main_hz },
            cpu_system_clk: Clock { frequency: system },
            slow_clk: Clock { frequency: system / 4 },
            clk_1m: Clock { frequency: 1_000_000 },
            pll0_clk,
            fro_hf,
            fro_hf_div,
            clk_in,
            osc32k,
            osc32k_status,
            core_voltage: power::core_voltage(),
            core_sleep: config.core_sleep,
        });
        Ok(())
    })
}

/// Stop clocks that the boot ROM leaves running and nothing in the HAL needs
/// until a driver asks for them: CPU1 (held in reset), ELS, PKC and PKC RAM.
/// Together these cost about 0.3 mA. The ELS driver enables its own clock.
fn gate_unused_clocks() {
    let syscon = pac::SYSCON0;
    #[cfg(not(feature = "_mcxn2xx"))]
    {
        // PROT key 0xC0C4; CPU1RSTEN (bit 5) kept, CPU1CLKEN (bit 3) clear.
        syscon.cpuctrl().write(|w| w.0 = 0xc0c4_0020);
    }
    syscon.ahbclkctrl2().modify(|w| {
        w.set_els(false);
        w.set_pkc(false);
    });
    syscon.ahbclkctrl1().modify(|w| w.set_pkc_ram(false));
}

/// FRO12 (SIRC) rate.
const SIRC_HZ: u32 = 12_000_000;
/// `RCCR[SCS]`/`CSR[SCS]` value for SIRC.
const SCS_SIRC: u8 = 2;
/// `RCCR[SCS]`/`CSR[SCS]` value for FIRC.
const SCS_FIRC: u8 = 3;
/// `RCCR[SCS]`/`CSR[SCS]` value for PLL0.
const SCS_PLL0: u8 = 5;

/// Request a `main_clk` source and wait until `CSR[SCS]` reports it in use.
fn attach(scs: u8) -> Result<(), ClockError> {
    let scg = pac::SCG0;
    scg.rccr().modify(|w| w.set_scs(scs.into()));
    wait(ClockPhase::MainSource, || scg.csr().read().scs().to_bits() == scs)?;
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    Ok(())
}

/// Read the clock snapshot only after successful hardware initialization.
pub fn with_clocks<R: 'static>(f: impl FnOnce(&Clocks) -> R) -> Option<R> {
    critical_section::with(|cs| CLOCKS.borrow_ref(cs).as_ref().map(f))
}

pub(crate) trait Gate {
    /// Enable the register clock without disturbing inherited peripheral state.
    /// An already asserted reset is incompatible with non-destructive enabling.
    fn enable() -> Result<(), ClockError>;

    /// Gate the register clock off.
    ///
    /// # Safety
    ///
    /// No active user may access this peripheral while it is gated.
    unsafe fn disable() -> Result<(), ClockError>;

    /// Gate the clock, pulse the reset, then enable the clock.
    ///
    /// # Safety
    ///
    /// No active user may own this peripheral while its reset is pulsed.
    unsafe fn initialize() -> Result<(), ClockError>;
}

/// Gate a peripheral's register clock off.
///
/// # Safety
///
/// No active user may access this peripheral while it is gated.
pub(crate) unsafe fn disable<G: Gate>() {
    // A gate that fails to clear within the polling budget leaves nothing
    // further for a driver teardown path to do.
    let _ = unsafe { G::disable() };
}

/// N resets are active-high, with clocks disabled for the reset pulse.
#[doc(hidden)]
#[macro_export]
macro_rules! impl_mcxn_gate {
    (@noreset $name:ident, $clk_reg:ident, $clk_bit:ident, $group:expr) => {
        impl $crate::clocks::Gate for $crate::peripherals::$name {
            fn enable() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    let clock = syscon.$clk_reg();
                    let mut mask = clock.read();
                    mask.0 = 0;
                    mask.[<set_ $clk_bit>](true);
                    syscon.ahbclkctrlset($group).write(|w| w.set_data(mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralGate,
                        || clock.read().$clk_bit())?;
                    cortex_m::asm::dsb();
                    cortex_m::asm::isb();
                    Ok(())
                }
            }

            unsafe fn disable() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    let clock = syscon.$clk_reg();
                    let mut mask = clock.read();
                    mask.0 = 0;
                    mask.[<set_ $clk_bit>](true);
                    syscon.ahbclkctrlclr($group).write(|w| w.set_data(mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralGate,
                        || !clock.read().$clk_bit())
                }
            }

            /// This peripheral has no reset control: cycle its clock only.
            unsafe fn initialize() -> Result<(), $crate::clocks::ClockError> {
                unsafe { <Self as $crate::clocks::Gate>::disable()? };
                <Self as $crate::clocks::Gate>::enable()
            }
        }
    };
    ($name:ident, $clk_reg:ident, $rst_reg:ident, $clk_bit:ident, $rst_bit:ident, $group:expr) => {
        impl $crate::clocks::Gate for $crate::peripherals::$name {
            fn enable() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    if syscon.$rst_reg().read().$rst_bit() {
                        return Err($crate::clocks::ClockError::InvalidReadback(
                            $crate::clocks::ClockPhase::PeripheralReset,
                        ));
                    }
                    let clock = syscon.$clk_reg();
                    let mut mask = clock.read();
                    mask.0 = 0;
                    mask.[<set_ $clk_bit>](true);
                    syscon.ahbclkctrlset($group).write(|w| w.set_data(mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralGate,
                        || clock.read().$clk_bit())?;
                    cortex_m::asm::dsb();
                    cortex_m::asm::isb();
                    Ok(())
                }
            }

            unsafe fn disable() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    let clock = syscon.$clk_reg();
                    let mut mask = clock.read();
                    mask.0 = 0;
                    mask.[<set_ $clk_bit>](true);
                    syscon.ahbclkctrlclr($group).write(|w| w.set_data(mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralGate,
                        || !clock.read().$clk_bit())
                }
            }

            unsafe fn initialize() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    let reset = syscon.$rst_reg();
                    let mut reset_mask = reset.read();
                    reset_mask.0 = 0;
                    reset_mask.[<set_ $rst_bit>](true);
                    unsafe { <Self as $crate::clocks::Gate>::disable()? };
                    syscon.presetctrlset($group).write(|w| w.set_data(reset_mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralReset,
                        || reset.read().$rst_bit())?;
                    cortex_m::asm::dsb();
                    syscon.presetctrlclr($group).write(|w| w.set_data(reset_mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralReset,
                        || !reset.read().$rst_bit())?;
                    <Self as $crate::clocks::Gate>::enable()
                }
            }
        }
    };
}

pub(crate) fn init_gpio_clocks() -> Result<(), ClockError> {
    // Resetting whole GPIO/PORT blocks would discard inherited access policy,
    // protection locks, and the state of pads this HAL does not own.
    crate::_generated::enable_gpio_clocks()
}

#[cfg(time_driver_ostimer)]
pub(crate) fn enable_ostimer_clock() -> Result<(), ClockError> {
    // SYSCON mux reset selects no clock. clk_1m is an independent FRO12 output.
    pac::SYSCON0.ostimerclksel().modify(|w| w.set_sel(2u8.into()));
    if pac::SYSCON0.ostimerclksel().read().sel().to_bits() != 2 {
        return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
    }
    unsafe { <crate::peripherals::OSTIMER0 as Gate>::initialize() }
}

/// Peripheral functional-clock selection for MCXN.
pub mod periph_helpers {
    use core::cell::Cell;

    use critical_section::Mutex;

    use super::{ClockError, ClockPhase, Gate, wait};
    use crate::pac;
    use crate::pac::lp_flexcomm::Persel;

    /// Frequency and sleep requirements of a peripheral's functional clock.
    pub struct PreEnableParts {
        /// The frequency fed into the peripheral after source selection and division.
        pub freq: u32,
        /// Held for the driver's lifetime when its clock stops in Deep Sleep.
        pub wake_guard: Option<super::WakeGuard>,
    }

    /// `LP_FLEXCOMMn` functional clock source (`FCCLKSELn`), shared by the
    /// LPUART, LPSPI and LPI2C personalities.
    ///
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum FlexcommClockSel {
        /// FRO 12 MHz.
        Fro12m,
        /// `fro_hf_div`: FIRC's 48 MHz output through `FROHFDIV`. Requires
        /// [`ClocksConfig::fro_hf_div`](super::config::ClocksConfig::fro_hf_div).
        FroHfDiv,
    }

    impl FlexcommClockSel {
        const fn sel_bits(self) -> u8 {
            match self {
                Self::Fro12m => 2,
                Self::FroHfDiv => 3,
            }
        }

        fn freq(self) -> Result<u32, ClockError> {
            match self {
                Self::Fro12m => Ok(12_000_000),
                Self::FroHfDiv => super::with_clocks(|c| c.fro_hf_div.map(|c| c.frequency))
                    .flatten()
                    .ok_or(ClockError::SourceDisabled),
            }
        }
    }

    /// LPUART functional clock source.
    pub type LpuartClockSel = FlexcommClockSel;
    /// LPI2C functional clock source.
    pub type Lpi2cClockSel = FlexcommClockSel;
    /// LPSPI functional clock source.
    pub type LpspiClockSel = FlexcommClockSel;

    /// An 8-bit SYSCON clock divider: divides the source by `n + 1`.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct Div8(u8);

    impl Div8 {
        /// Divide by one, or no division.
        pub const fn no_div() -> Self {
            Self(0)
        }

        /// Store a "raw" divisor value that divides the source by `n + 1`.
        pub const fn from_raw(n: u8) -> Self {
            Self(n)
        }

        /// Store a divisor that divides the source by `n`, for `n` in `1..=256`.
        pub const fn from_divisor(n: u16) -> Option<Self> {
            if n == 0 || n > 256 {
                None
            } else {
                Some(Self((n - 1) as u8))
            }
        }

        /// Convert into "raw" bits form.
        #[inline(always)]
        pub const fn into_bits(self) -> u8 {
            self.0
        }

        /// Convert into "divisor" form.
        #[inline(always)]
        pub const fn into_divisor(self) -> u32 {
            self.0 as u32 + 1
        }
    }

    /// `ADCn` functional clock source (`ADCnCLKSEL`).
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum AdcClockSel {
        /// FRO 12 MHz.
        Fro12m,
        /// `fro_hf`: FIRC's 48 MHz output. Requires FIRC to run at 48 MHz,
        /// as it does in the [`MainClock::Pll0At150m`](super::config::MainClock::Pll0At150m)
        /// profile or with [`ClocksConfig::fro_hf_div`](super::config::ClocksConfig::fro_hf_div)
        /// set.
        FroHf,
    }

    impl AdcClockSel {
        const fn sel_bits(self) -> u32 {
            match self {
                Self::FroHf => 2,
                Self::Fro12m => 3,
            }
        }

        fn freq(self) -> Result<u32, ClockError> {
            match self {
                Self::Fro12m => Ok(12_000_000),
                Self::FroHf => super::with_clocks(|c| c.fro_hf.is_some())
                    .filter(|&running| running)
                    .map(|_| super::pll::FIRC_48M_HZ)
                    .ok_or(ClockError::SourceDisabled),
            }
        }
    }

    /// Enable VREF's low-power bandgap and its buffer, which supplies the
    /// bias current the ADCs need (RM 41.1.4; NXP's LPADC examples do the
    /// same with `kVREF_ModeBandgapOnly`). VREF is enabled in active mode
    /// through `SPC ACTIVE_CFG1[SOC_CNTRL]` bit 0 and left running, since
    /// other analog blocks share it.
    pub(crate) fn enable_vref_bias() -> Result<(), ClockError> {
        let spc = pac::SPC0;
        spc.active_cfg1().modify(|w| w.0 |= 1);
        let vref = pac::VREF0;
        // Enabling fails while VREF is held in reset, as it is at power-up;
        // then release it.
        if <crate::peripherals::VREF0 as Gate>::enable().is_err() {
            // SAFETY: only the VREF bias, which this function owns, uses VREF0.
            unsafe { <crate::peripherals::VREF0 as Gate>::initialize()? };
        }
        if vref.csr().read().lpbgen() && vref.csr().read().lpbg_buf_en() {
            return Ok(());
        }
        vref.csr().modify(|w| w.set_lpbgen(true));
        // The bandgap needs 20 us before its buffer is enabled.
        let cpu_hz = super::with_clocks(|c| c.cpu_system_clk.frequency).unwrap_or(150_000_000);
        cortex_m::asm::delay(cpu_hz / 50_000);
        vref.csr().modify(|w| w.set_lpbg_buf_en(true));
        Ok(())
    }

    /// Select and divide `ADCn`'s functional clock, then reset and enable
    /// the ADC. The source and divider are programmed while the ADC's bus
    /// clock is gated.
    ///
    /// # Safety
    ///
    /// No other driver may be using `ADCn`.
    pub(crate) unsafe fn enable_adc<G: Gate>(
        index: usize,
        source: AdcClockSel,
        div: Div8,
    ) -> Result<PreEnableParts, ClockError> {
        let source_hz = source.freq()?;
        let syscon = pac::SYSCON0;
        let (clksel, clkdiv) = match index {
            0 => (syscon.adc0clksel().as_ptr() as *mut u32, syscon.adc0clkdiv()),
            _ => (syscon.adc1clksel().as_ptr() as *mut u32, syscon.adc1clkdiv()),
        };

        enable_vref_bias()?;
        unsafe { G::disable()? };
        // SAFETY: `ADCnCLKSEL` is a SYSCON register whose SEL field occupies
        // bits 2:0; the two instances' fields have different PAC types.
        unsafe { clksel.write_volatile(source.sel_bits()) };
        clkdiv.write(|w| {
            w.set_div(div.into_bits());
            w.set_halt(true);
            w.set_reset(true);
        });
        clkdiv.write(|w| w.set_div(div.into_bits()));
        wait(ClockPhase::PeripheralGate, || !clkdiv.read().unstab())?;
        // SAFETY: as above.
        let sel = unsafe { clksel.read_volatile() } & 0x7;
        if sel != source.sel_bits() || clkdiv.read().div() != div.into_bits() {
            return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
        }
        unsafe { G::initialize()? };

        Ok(PreEnableParts {
            freq: source_hz / div.into_divisor(),
            // The driver holds a guard only while it is busy.
            wake_guard: None,
        })
    }

    /// `CTIMERn` functional clock source (`CTIMERCLKSELn`).
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum CTimerClockSel {
        /// The 1 MHz FRO12 output.
        Clk1m,
        /// PLL0's output, when the clock profile runs PLL0.
        Pll0,
        /// FRO_HF, FIRC's 48 MHz output.
        FroHf,
        /// FRO12M.
        Fro12m,
    }

    impl CTimerClockSel {
        fn sel_bits(self) -> u32 {
            match self {
                Self::Clk1m => 0,
                Self::Pll0 => 1,
                Self::FroHf => 3,
                Self::Fro12m => 4,
            }
        }

        fn freq(self) -> Result<u32, ClockError> {
            match self {
                Self::Clk1m => super::with_clocks(|c| c.clk_1m.frequency).ok_or(ClockError::SourceDisabled),
                Self::Pll0 => super::with_clocks(|c| c.pll0_clk.map(|c| c.frequency))
                    .flatten()
                    .ok_or(ClockError::SourceDisabled),
                Self::FroHf => super::with_clocks(|c| c.fro_hf.is_some())
                    .filter(|&running| running)
                    .map(|_| super::pll::FIRC_48M_HZ)
                    .ok_or(ClockError::SourceDisabled),
                Self::Fro12m => Ok(12_000_000),
            }
        }
    }

    /// Select and divide `CTIMERn`'s functional clock, then reset and enable
    /// the timer. The source and divider are programmed while the timer's
    /// bus clock is gated.
    ///
    /// # Safety
    ///
    /// No other driver may be using `CTIMERn`.
    pub(crate) unsafe fn enable_ctimer<G: Gate>(
        index: usize,
        source: CTimerClockSel,
        div: Div8,
        power: super::PoweredClock,
    ) -> Result<PreEnableParts, ClockError> {
        let source_hz = source.freq()?;
        if source == CTimerClockSel::Clk1m {
            // CLOCK_CTRL[FRO1MHZ_CLK_ENA] gates clk_1m into the clock-gen
            // muxes and dividers, CTIMERnCLKDIV among them.
            pac::SYSCON0.clock_ctrl().modify(|w| w.set_fro1mhz_clk_ena(true));
        }
        let deep_sleep_source = match source {
            CTimerClockSel::Clk1m | CTimerClockSel::Fro12m => super::sleep::DeepSleepSource::Fro12m,
            CTimerClockSel::FroHf => super::sleep::DeepSleepSource::Firc,
            CTimerClockSel::Pll0 if power == super::PoweredClock::AlwaysEnabled => {
                return Err(ClockError::InvalidConfig);
            }
            // Only reached with a guard, which ignores the source.
            CTimerClockSel::Pll0 => super::sleep::DeepSleepSource::Firc,
        };
        let syscon = pac::SYSCON0;
        let clksel = syscon.ctimerclksel(index);
        let clkdiv = syscon.ctimerclkdiv(index);

        unsafe { G::disable()? };
        clksel.write(|w| w.0 = source.sel_bits());
        clkdiv.write(|w| {
            w.set_div(div.into_bits());
            w.set_halt(true);
            w.set_reset(true);
        });
        clkdiv.write(|w| w.set_div(div.into_bits()));
        wait(ClockPhase::PeripheralGate, || !clkdiv.read().unstab())?;
        if clksel.read().0 & 0xf != source.sel_bits() || clkdiv.read().div() != div.into_bits() {
            return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
        }
        unsafe { G::initialize()? };

        Ok(PreEnableParts {
            freq: source_hz / div.into_divisor(),
            wake_guard: super::sleep::guard_for(power, deep_sleep_source),
        })
    }

    #[cfg(mcx_n_flexspi)]
    /// FlexSPI functional clock source (`FLEXSPICLKSEL`, RM 33.3.8).
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum FlexspiClockSel {
        /// PLL0's output, when the clock profile runs PLL0.
        Pll0,
        /// FRO_HF, FIRC's 48 MHz output.
        FroHf,
    }

    #[cfg(mcx_n_flexspi)]
    /// Select and divide FlexSPI's functional clock, then reset and enable
    /// it. `div` divides by 1 to 8 (`FLEXSPICLKDIV[DIV]` is three bits).
    ///
    /// # Safety
    ///
    /// No other driver may be using the FlexSPI.
    pub(crate) unsafe fn enable_flexspi<G: Gate>(
        source: FlexspiClockSel,
        div: Div8,
    ) -> Result<PreEnableParts, ClockError> {
        if div.into_bits() > 7 {
            return Err(ClockError::InvalidConfig);
        }
        let (sel, source_hz) = match source {
            FlexspiClockSel::Pll0 => (
                1,
                super::with_clocks(|c| c.pll0_clk.map(|c| c.frequency))
                    .flatten()
                    .ok_or(ClockError::SourceDisabled)?,
            ),
            FlexspiClockSel::FroHf => (
                3,
                super::with_clocks(|c| c.fro_hf.is_some())
                    .filter(|&running| running)
                    .map(|_| super::pll::FIRC_48M_HZ)
                    .ok_or(ClockError::SourceDisabled)?,
            ),
        };
        let syscon = pac::SYSCON0;
        let clkdiv = syscon.flex_spiclkdiv();
        unsafe { G::disable()? };
        syscon.flex_spiclksel().write(|w| w.0 = sel);
        clkdiv.write(|w| {
            w.set_div(div.into_bits());
            w.set_halt(true);
            w.set_reset(true);
        });
        clkdiv.write(|w| w.set_div(div.into_bits()));
        wait(ClockPhase::PeripheralGate, || !clkdiv.read().unstab())?;
        if syscon.flex_spiclksel().read().0 & 0xf != sel || clkdiv.read().div() != div.into_bits() {
            return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
        }
        unsafe { G::initialize()? };
        Ok(PreEnableParts {
            freq: source_hz / div.into_divisor(),
            // The driver holds a guard only while it is busy.
            wake_guard: None,
        })
    }

    /// `CANn` functional clock source (`FLEXCANnCLKSEL`, RM 33.3.24).
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum CanClockSel {
        /// PLL0's output, when the clock profile runs PLL0.
        Pll0,
        /// `clk_in`, the system oscillator, when configured
        /// ([`ClocksConfig::sosc`](super::config::ClocksConfig::sosc)).
        ClkIn,
        /// FRO_HF, FIRC's 48 MHz output.
        FroHf,
    }

    impl CanClockSel {
        fn sel_bits(self) -> u32 {
            match self {
                Self::Pll0 => 1,
                Self::ClkIn => 2,
                Self::FroHf => 3,
            }
        }

        fn freq(self) -> Result<u32, ClockError> {
            match self {
                Self::Pll0 => super::with_clocks(|c| c.pll0_clk.map(|c| c.frequency))
                    .flatten()
                    .ok_or(ClockError::SourceDisabled),
                Self::ClkIn => super::with_clocks(|c| c.clk_in.map(|c| c.frequency))
                    .flatten()
                    .ok_or(ClockError::SourceDisabled),
                Self::FroHf => super::with_clocks(|c| c.fro_hf.is_some())
                    .filter(|&running| running)
                    .map(|_| super::pll::FIRC_48M_HZ)
                    .ok_or(ClockError::SourceDisabled),
            }
        }
    }

    /// Select and divide `CANn`'s functional clock, then reset and enable the
    /// controller. The source and divider are programmed while its bus clock is
    /// gated.
    ///
    /// # Safety
    ///
    /// No other driver may be using `CANn`.
    pub(crate) unsafe fn enable_can<G: Gate>(
        index: usize,
        source: CanClockSel,
        div: Div8,
    ) -> Result<PreEnableParts, ClockError> {
        let source_hz = source.freq()?;
        let syscon = pac::SYSCON0;
        let (clksel, clkdiv) = match index {
            0 => (syscon.flexcan0clksel().as_ptr() as *mut u32, syscon.flexcan0clkdiv()),
            _ => (syscon.flexcan1clksel().as_ptr() as *mut u32, syscon.flexcan1clkdiv()),
        };

        unsafe { G::disable()? };
        // SAFETY: `FLEXCANnCLKSEL` is a SYSCON register whose SEL field
        // occupies bits 2:0; the two instances' fields have different PAC
        // types.
        unsafe { clksel.write_volatile(source.sel_bits()) };
        clkdiv.write(|w| {
            w.set_div(div.into_bits());
            w.set_halt(true);
            w.set_reset(true);
        });
        clkdiv.write(|w| w.set_div(div.into_bits()));
        wait(ClockPhase::PeripheralGate, || !clkdiv.read().unstab())?;
        // SAFETY: as above.
        let sel = unsafe { clksel.read_volatile() } & 0x7;
        if sel != source.sel_bits() || clkdiv.read().div() != div.into_bits() {
            return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
        }
        unsafe { G::initialize()? };

        Ok(PreEnableParts {
            freq: source_hz / div.into_divisor(),
            wake_guard: Some(super::WakeGuard::new()),
        })
    }

    /// `WWDTn` functional clock source. WWDT0 takes `clk_1m` only; WWDT1
    /// selects among all three (`WDT1CLKSEL`, RM 33.3.19).
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum WwdtClockSel {
        /// The 1 MHz FRO12 output.
        Clk1M,
        /// FRO16K through `clk_16k[2]` (WWDT1 only).
        Clk16K,
        /// `fro_hf_div` (WWDT1 only).
        FroHfDiv,
    }

    /// Select and divide `WWDTn`'s functional clock and enable the timer's
    /// register clock. `div` divides by 1 to 64 (`WDTnCLKDIV[DIV]` is six
    /// bits). Returns the divided frequency.
    ///
    /// # Safety
    ///
    /// No other driver may be using `WWDTn`, and its `MOD[LOCK]` must not be
    /// set (it freezes the divider and select until reset).
    pub(crate) unsafe fn enable_wwdt<G: Gate>(
        index: usize,
        source: WwdtClockSel,
        div: Div8,
    ) -> Result<PreEnableParts, ClockError> {
        if div.into_bits() > 63 {
            return Err(ClockError::InvalidConfig);
        }
        let source_hz = match (index, source) {
            (_, WwdtClockSel::Clk1M) => {
                // CLOCK_CTRL[FRO1MHZ_CLK_ENA] gates clk_1m into the clock-gen
                // muxes and dividers, WDTnCLKDIV among them.
                pac::SYSCON0.clock_ctrl().modify(|w| w.set_fro1mhz_clk_ena(true));
                super::with_clocks(|c| c.clk_1m.frequency).ok_or(ClockError::SourceDisabled)?
            }
            (1, WwdtClockSel::Clk16K) => {
                let vbat = pac::VBAT0;
                if !vbat.froctla().read().fro_en() {
                    return Err(ClockError::SourceDisabled);
                }
                vbat.froclke().modify(|w| w.set_clke(w.clke() | (1 << 2)));
                16_384
            }
            (1, WwdtClockSel::FroHfDiv) => super::with_clocks(|c| c.fro_hf_div.map(|c| c.frequency))
                .flatten()
                .ok_or(ClockError::SourceDisabled)?,
            _ => return Err(ClockError::InvalidConfig),
        };
        // SAFETY: the caller owns `WWDTn`; it has no reset, so this only
        // cycles its register clock.
        unsafe { G::initialize()? };
        let syscon = pac::SYSCON0;
        let clkdiv = if index == 0 {
            syscon.wdt0clkdiv()
        } else {
            syscon.wdt1clkdiv()
        };
        if index == 1 {
            // WDT1CLKSEL: 0 = clk_16k[2], 1 = fro_hf_div, 2 = clk_1m.
            let sel = match source {
                WwdtClockSel::Clk16K => 0,
                WwdtClockSel::FroHfDiv => 1,
                WwdtClockSel::Clk1M => 2,
            };
            syscon.wdt1clksel().write(|w| w.0 = sel);
        }
        // As NXP's CLOCK_SetClkDiv: load the divider halted, then release it.
        // WDTnCLKDIV[UNSTAB] does not settle before the watchdog runs, so it
        // is not polled; the WWDT's counter shows whether the clock arrives.
        clkdiv.write(|w| {
            w.set_div(div.into_bits());
            w.set_halt(true);
        });
        clkdiv.write(|w| w.set_div(div.into_bits()));
        if clkdiv.read().div() != div.into_bits() {
            return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
        }
        Ok(PreEnableParts {
            freq: source_hz / div.into_divisor(),
            // WWDT0 runs from clk_1m, and the watchdog should not keep the
            // chip out of Deep Sleep.
            wake_guard: None,
        })
    }

    /// Power `CMPn` and its DAC in active mode (`SPC ACTIVE_CFG1[SOC_CNTRL]`
    /// bits `CMPn_EN` and `CMPn_DAC_EN`, RM 37.1.6), or power them down.
    pub(crate) fn set_cmp_power(index: usize, on: bool) {
        let bits = (1 << (16 + index)) | (1 << (20 + index));
        pac::SPC0.active_cfg1().modify(|w| {
            if on {
                w.0 |= bits;
            } else {
                w.0 &= !bits;
            }
        });
    }

    /// Route the FRO16K to `CMPn`'s filter (`FUNC_CLK_SEL` = 1): `clk_16k[1]`
    /// for CMP0 and CMP1, `clk_16k[2]` for CMP2 (RM Figure 151). Returns the
    /// nominal frequency.
    pub(crate) fn enable_cmp_filter_clock(index: usize) -> Result<u32, ClockError> {
        let vbat = pac::VBAT0;
        if !vbat.froctla().read().fro_en() {
            return Err(ClockError::SourceDisabled);
        }
        let output = if index < 2 { 1 << 1 } else { 1 << 2 };
        vbat.froclke().modify(|w| w.set_clke(w.clke() | output));
        Ok(16_384)
    }

    /// A FREQME input, through INPUTMUX `FREQMEAS_REF` or `FREQMEAS_TAR`.
    #[cfg(mcx_n_freqme)]
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum FreqmeClockSel {
        /// `clk_in`: the SOSC crystal or external clock. Requires
        /// [`ClocksConfig::sosc`](super::config::ClocksConfig::sosc).
        ClkIn,
        /// FRO 12 MHz.
        Fro12m,
        /// The 32.768 kHz crystal. Requires
        /// [`ClocksConfig::osc32k`](super::config::ClocksConfig::osc32k).
        Osc32k,
        /// The CPU and system clock.
        SystemClk,
        /// FIRC's output, `fro_hf` (48 MHz). Requires FIRC to run
        /// (`Clocks::fro_hf`).
        FroHf,
    }

    /// The signal FREQME measures; the same inputs as the reference.
    #[cfg(mcx_n_freqme)]
    pub type FreqmeTargetClockSel = FreqmeClockSel;

    #[cfg(mcx_n_freqme)]
    impl FreqmeClockSel {
        fn selector(self) -> u32 {
            match self {
                Self::ClkIn => 0,
                Self::Fro12m => 1,
                Self::Osc32k => 4,
                Self::SystemClk => 5,
                Self::FroHf => 2,
            }
        }

        fn frequency(self) -> Result<u32, ClockError> {
            super::with_clocks(|c| match self {
                Self::ClkIn => c.clk_in.map(|c| c.frequency),
                Self::Fro12m => Some(12_000_000),
                Self::Osc32k => c.osc32k.map(|c| c.frequency),
                Self::SystemClk => Some(c.cpu_system_clk.frequency),
                Self::FroHf => c.fro_hf.map(|c| c.frequency),
            })
            .flatten()
            .ok_or(ClockError::SourceDisabled)
        }
    }

    /// Route FREQME's reference and target inputs, after checking that a
    /// `scale` window of the nominal reference frequency fits the 31-bit
    /// counter. Returns the reference frequency.
    #[cfg(mcx_n_freqme)]
    pub(crate) fn route_freqme(
        reference: FreqmeClockSel,
        target: FreqmeClockSel,
        scale: crate::freqme::ReferenceScale,
        reference_hz: Option<u32>,
        target_hz: Option<u32>,
    ) -> Result<u32, ClockError> {
        let reference_hz = match reference_hz {
            Some(hz) => hz,
            None => reference.frequency()?,
        };
        let target_hz = match target_hz {
            Some(hz) => hz,
            None => target.frequency()?,
        };
        if reference_hz == 0 {
            return Err(ClockError::InvalidConfig);
        }
        if !crate::freqme::window_fits(reference_hz, target_hz, scale) {
            return Err(ClockError::InvalidConfig);
        }
        // CLOCK_CTRL[FRO12MHZ_ENA] passes FRO12M to the clock muxes,
        // INPUTMUX's FREQME inputs among them.
        if reference == FreqmeClockSel::Fro12m || target == FreqmeClockSel::Fro12m {
            pac::SYSCON0.clock_ctrl().modify(|w| w.set_fro12mhz_ena(true));
        }
        // CLOCK_CTRL[FRO_HF_ENA] does the same for FIRC's output.
        if reference == FreqmeClockSel::FroHf || target == FreqmeClockSel::FroHf {
            pac::SYSCON0.clock_ctrl().modify(|w| w.set_fro_hf_ena(true));
        }
        // INPUTMUX's register clock is AHBCLKCTRL0[MUX]. Enable it without a
        // reset: other INPUTMUX selections may be in use.
        const MUX: u32 = 1 << 12;
        let syscon = pac::SYSCON0;
        syscon.ahbclkctrlset(0).write(|w| w.set_data(MUX));
        wait(ClockPhase::PeripheralGate, || syscon.ahbclkctrl0().read().0 & MUX != 0)?;
        // FREQMEAS_REF and FREQMEAS_TAR, at INPUTMUX offsets 0x180 and 0x184.
        let base = pac::INPUTMUX0.as_ptr() as *mut u32;
        // SAFETY: both are 32-bit read/write INPUTMUX registers that select
        // only FREQME's inputs, which the caller owns.
        unsafe {
            base.byte_add(0x180).write_volatile(reference.selector());
            base.byte_add(0x184).write_volatile(target.selector());
        }
        Ok(reference_hz)
    }

    /// Number of `LP_FLEXCOMMn` slots tracked for ownership.
    const FLEXCOMM_COUNT: usize = 10;

    /// A communications function hosted by an `LP_FLEXCOMMn`.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub(crate) enum FlexcommFunction {
        /// LPUARTn with TXD/RXD on FC_P1/FC_P0 (`PERSEL` = UART).
        Uart,
        /// LPUARTn with TXD/RXD on FC_P2/FC_P3, beside LPI2Cn (`PERSEL` = UART
        /// and I2C).
        UartShared,
        /// LPSPIn (`PERSEL` = SPI).
        Spi,
        /// LPI2Cn, alone (`PERSEL` = I2C) or beside LPUARTn.
        I2c,
    }

    impl FlexcommFunction {
        const fn bit(self) -> u8 {
            match self {
                Self::Uart | Self::UartShared => 1 << 0,
                Self::Spi => 1 << 1,
                Self::I2c => 1 << 2,
            }
        }

        const fn persel(self) -> Persel {
            match self {
                Self::Uart => Persel::Uart,
                Self::UartShared => Persel::UartAndI2c,
                Self::Spi => Persel::Spi,
                Self::I2c => Persel::I2c,
            }
        }
    }

    /// The selected personality of one `LP_FLEXCOMMn` and the functions in use.
    #[derive(Copy, Clone)]
    struct Slot {
        persel: Persel,
        functions: u8,
    }

    /// Ownership of each `LP_FLEXCOMMn`.
    ///
    /// `LPUARTn`, `LPSPIn` and `LPI2Cn` are separate singletons over one block,
    /// so ownership is arbitrated here rather than by the type system. A claim
    /// by a function that already holds the slot succeeds: the singleton for
    /// that function is unique, so the holder is the same peripheral
    /// (re-initialized after a leaked driver, or by a controller/target pair
    /// constructed one after the other).
    static FLEXCOMM_SLOTS: Mutex<Cell<[Slot; FLEXCOMM_COUNT]>> = Mutex::new(Cell::new(
        [Slot {
            persel: Persel::None,
            functions: 0,
        }; FLEXCOMM_COUNT],
    ));

    /// How a claim brings up its function.
    enum Claim {
        /// No other function holds the block: gate, clock, reset and select.
        Fresh,
        /// Another function is live: leave the clock and reset alone.
        Join,
    }

    fn claim_flexcomm(index: usize, function: FlexcommFunction) -> Result<Claim, ClockError> {
        critical_section::with(|cs| {
            let cell = FLEXCOMM_SLOTS.borrow(cs);
            let mut slots = cell.get();
            let slot = &mut slots[index];
            let claim = if slot.functions & !function.bit() == 0 {
                slot.persel = function.persel();
                Claim::Fresh
            } else {
                // `slot.persel` only tells the UART personalities apart here;
                // whether `PSELID` still needs switching is read back from the
                // hardware, since a refused join may have left it unchanged.
                match (function, slot.persel) {
                    (FlexcommFunction::I2c, Persel::UartAndI2c) => Claim::Join,
                    (FlexcommFunction::UartShared, Persel::I2c | Persel::UartAndI2c) => {
                        slot.persel = Persel::UartAndI2c;
                        Claim::Join
                    }
                    _ => return Err(ClockError::FlexcommInUse(index as u8)),
                }
            };
            slot.functions |= function.bit();
            cell.set(slots);
            Ok(claim)
        })
    }

    /// Whether the personality `flexcomm` selects includes `function`, so its
    /// sub-block's registers are reachable.
    ///
    /// `LP_FLEXCOMMn` has one interrupt line, so a handler bound to it can run
    /// while another personality is selected, and must check this before
    /// touching its registers.
    pub(crate) fn flexcomm_hosts(flexcomm: pac::lp_flexcomm::LpFlexcomm, function: FlexcommFunction) -> bool {
        let persel = flexcomm.pselid().read().persel();
        match function {
            FlexcommFunction::Uart | FlexcommFunction::UartShared => {
                matches!(persel, Persel::Uart | Persel::UartAndI2c)
            }
            FlexcommFunction::Spi => persel == Persel::Spi,
            FlexcommFunction::I2c => matches!(persel, Persel::I2c | Persel::UartAndI2c),
        }
    }

    /// Release `function`'s hold on `LP_FLEXCOMMn`.
    ///
    /// Returns `true` if no function holds the block afterwards, so the caller
    /// may gate its clock and disable its interrupt.
    pub(crate) fn release_flexcomm(index: usize, function: FlexcommFunction) -> bool {
        critical_section::with(|cs| {
            let cell = FLEXCOMM_SLOTS.borrow(cs);
            let mut slots = cell.get();
            slots[index].functions &= !function.bit();
            let free = slots[index].functions == 0;
            cell.set(slots);
            free
        })
    }

    /// A function's hold on an `LP_FLEXCOMMn`, released on drop.
    pub(crate) struct FlexcommOwner {
        index: u8,
        function: FlexcommFunction,
    }

    impl FlexcommOwner {
        /// Keep the claim past this value's lifetime; the caller releases it
        /// with [`release_flexcomm`].
        pub(crate) fn forget(self) {
            core::mem::forget(self);
        }
    }

    impl Drop for FlexcommOwner {
        fn drop(&mut self) {
            release_flexcomm(self.index as usize, self.function);
        }
    }

    /// Claim `LP_FLEXCOMMn` for `function` and bring it up.
    ///
    /// When no other function holds the block, the clock source and divider
    /// are programmed while the bus clock is gated, then the block is reset
    /// and `PSELID.PERSEL` is written before any register of the selected
    /// sub-block is accessed (RM 66.2.4). The reset also clears any
    /// personality a previous owner selected.
    ///
    /// LPUARTn on FC_P2/FC_P3 and LPI2Cn can hold the block together in the
    /// UART and I2C personality. The second of them joins without a reset and
    /// must request the functional clock the first one programmed, since the
    /// two share it.
    ///
    /// Fails without touching the hardware with [`ClockError::FlexcommInUse`]
    /// if a function that cannot share the block holds it, or with
    /// [`ClockError::FlexcommClockMismatch`] if the shared clock differs.
    ///
    /// # Safety
    ///
    /// No other driver of the same function may be using `LP_FLEXCOMMn`.
    pub(crate) unsafe fn enable_flexcomm<G: Gate>(
        index: usize,
        flexcomm: pac::lp_flexcomm::LpFlexcomm,
        function: FlexcommFunction,
        source: FlexcommClockSel,
        div: Div8,
        power: Option<super::PoweredClock>,
    ) -> Result<(PreEnableParts, FlexcommOwner), ClockError> {
        let source_hz = source.freq()?;
        // A joining interrupt executor must see the selected personality
        // and stable clock as soon as the slot becomes visible.
        let owner = critical_section::with(|_| {
            let claim = claim_flexcomm(index, function)?;
            let owner = FlexcommOwner {
                index: index as u8,
                function,
            };

            let syscon = pac::SYSCON0;
            let clkdiv = syscon.flexcommclkdiv(index);
            let select = |persel: Persel| {
                flexcomm.pselid().write(|w| w.set_persel(persel));
                if flexcomm.pselid().read().persel() != persel {
                    return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
                }
                Ok(())
            };

            match claim {
                Claim::Join => {
                    if syscon.fcclksel(index).read().sel().to_bits() != source.sel_bits()
                        || clkdiv.read().div() != div.into_bits()
                    {
                        return Err(ClockError::FlexcommClockMismatch(index as u8));
                    }
                    // LPI2Cn keeps SDA/SCL on FC_P0/FC_P1 in both personalities, so
                    // switching from I2C to UART and I2C leaves it undisturbed.
                    let persel = function.persel();
                    if persel == Persel::UartAndI2c && flexcomm.pselid().read().persel() != persel {
                        select(persel)?;
                    }
                }
                Claim::Fresh => {
                    unsafe { G::disable()? };

                    syscon.fcclksel(index).write(|w| w.set_sel(source.sel_bits().into()));
                    clkdiv.write(|w| {
                        w.set_div(div.into_bits());
                        w.set_halt(true);
                        w.set_reset(true);
                    });
                    clkdiv.write(|w| w.set_div(div.into_bits()));
                    wait(ClockPhase::PeripheralGate, || !clkdiv.read().unstab())?;
                    if syscon.fcclksel(index).read().sel().to_bits() != source.sel_bits()
                        || clkdiv.read().div() != div.into_bits()
                    {
                        return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
                    }

                    unsafe { G::initialize()? };
                    select(function.persel())?;
                }
            }

            Ok::<_, ClockError>(owner)
        })?;

        Ok((
            PreEnableParts {
                freq: source_hz / div.into_divisor(),
                // `None`: the driver holds guards only while it is busy.
                wake_guard: power.and_then(|power| {
                    super::sleep::guard_for(
                        power,
                        match source {
                            FlexcommClockSel::Fro12m => super::sleep::DeepSleepSource::Fro12m,
                            FlexcommClockSel::FroHfDiv => super::sleep::DeepSleepSource::Firc,
                        },
                    )
                }),
            },
            owner,
        ))
    }
}
