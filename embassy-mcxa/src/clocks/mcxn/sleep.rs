//! Core clock gating and Deep Sleep for CPU0.
//!
//! [`CoreSleep`] sets how far the core goes when the executor idles. The CMC
//! gates the core clock on WFE (`CMC CKCTRL[CKMODE]` = 1) only with
//! `SCB SCR[SLEEPDEEP]` set; `GPMCTRL[LPMODE]` = 0 keeps the rest of the chip
//! in Sleep mode. With the core clock gated, `FLASHCR[FLASHDOZE]` is set as
//! ERR051993 requires: without it the flash can fail to become ready when an
//! interrupt arrives as it enters its low-power state, stalling the chip. The
//! RM says other bus masters then stall on flash reads until the core wakes
//! (MCXN has no `FLASHWAKE`); on the FRDM-MCXN947 a 16 KB DMA copy from
//! flash ran at full speed with the core gated.
//!
//! In Deep Sleep (`CKMODE` = Fh, `GPMCTRL[LPMODE]` = 1) the regulators follow
//! `SPC LP_CFG`: DCDC and LDO_CORE at 1.0 V and low drive strength, LDO_SYS
//! at low drive strength, and the bandgap, voltage detectors and glitch
//! detector off. ERR051704: dropping to low drive strength fails
//! intermittently unless the active DCDC level is above the low-power one,
//! so with the rail at 1.0 V each entry raises it to 1.1 V first, the
//! erratum's workaround, and lowers it after waking. PLL0, FIRC and SOSC stop
//! and restart by themselves on wake-up; FRO12M stops too, except with the
//! OSTIMER time driver, whose `clk_1m` comes from it, or for a driver set up
//! with [`PoweredClock::AlwaysEnabled`]. The 16 kHz and 32 kHz
//! oscillators keep running. Wake-up takes about 0.7 ms from PLL0 at
//! 150 MHz.
//!
//! In Deep Sleep mode `CMC DBGCTL[SOD]` is set, so a debugger does not keep
//! the chip awake: the debug port powers down at the first entry, and a probe
//! has to attach again while the chip is awake. `DBGCTL` resets only on a
//! cold reset, so [`configure`] always writes it; otherwise a setting left
//! by earlier firmware locks out a debugger whenever the core idles.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

use critical_section::CriticalSection;

use super::config::DeepSleepConfig;
use super::{ClockError, ClockPhase, CoreVoltage, power, wait};
use crate::pac;

/// How deeply CPU0 sleeps when the [`executor`](crate::executor) idles.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum CoreSleep {
    /// WFE with the core clock running (`CKMODE` = 0). A debugger stays
    /// attached, and the flash stays on.
    #[default]
    WfeUngated,
    /// WFE with the core clock gated (`CKMODE` = 1, `SLEEPDEEP`) and the
    /// flash allowed to doze (`FLASHDOZE`) while the core sleeps.
    /// Peripherals and DMA keep running. A debugger loses the core while it
    /// sleeps.
    WfeGated,
    /// Deep Sleep whenever no [`WakeGuard`] is held, otherwise as
    /// [`Self::WfeGated`]. Requires the `executor-platform` feature's
    /// executor; with another executor it acts as [`Self::WfeGated`].
    DeepSleep,
}

/// Whether a peripheral's functional clock keeps running in Deep Sleep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PoweredClock {
    /// The clock stops in Deep Sleep, so the driver holds a [`WakeGuard`]
    /// for its lifetime.
    #[default]
    NormalEnabledDeepSleepDisabled,
    /// The source keeps running in Deep Sleep (`SIRCSTEN` for FRO12M,
    /// `FIRCSTEN` for FIRC, which also keeps the bandgap on), so the
    /// peripheral can work, and wake the core, while the chip sleeps. The
    /// driver holds no guard. This costs the source's current in Deep Sleep.
    AlwaysEnabled,
}

/// A clock source that can be kept running in Deep Sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DeepSleepSource {
    /// FRO12M (SIRC), with `clk_1m`.
    Fro12m,
    /// FIRC, with `fro_hf` and `fro_hf_div`.
    Firc,
}

/// Keep `source` running in Deep Sleep from now on, and return the guard to
/// hold for `power`: none when the clock runs in Deep Sleep.
pub(crate) fn guard_for(power: PoweredClock, source: DeepSleepSource) -> Option<WakeGuard> {
    match power {
        PoweredClock::NormalEnabledDeepSleepDisabled => Some(WakeGuard::new()),
        PoweredClock::AlwaysEnabled => {
            critical_section::with(|_| match source {
                DeepSleepSource::Fro12m => pac::SCG0.sirccsr().modify(|w| {
                    // SIRCERR is W1C.
                    w.set_sircerr(false);
                    w.set_sircsten(true);
                }),
                DeepSleepSource::Firc => {
                    let csr = pac::SCG0.firccsr();
                    csr.modify(|w| w.set_lk(false));
                    // FIRCERR (bit 26) is W1C.
                    csr.modify(|w| w.0 = (w.0 & !(1 << 26)) | FIRCSTEN);
                    // FRO_HF needs the bandgap (RM 37.1.12).
                    let spc = pac::SPC0;
                    while spc.sc().read().busy() {}
                    spc.lp_cfg().modify(|w| w.0 = (w.0 & !LP_CFG_BGMODE) | LP_CFG_BGMODE_ON);
                    while spc.sc().read().busy() {}
                }
            });
            None
        }
    }
}

/// `FIRCCSR[FIRCSTEN]`.
const FIRCSTEN: u32 = 1 << 1;
/// `LP_CFG[BGMODE]`.
const LP_CFG_BGMODE: u32 = 0b11 << 20;
/// `LP_CFG[BGMODE]`: bandgap on, buffer off.
const LP_CFG_BGMODE_ON: u32 = 0b01 << 20;

/// Live [`WakeGuard`]s.
static WAKE_GUARDS: AtomicUsize = AtomicUsize::new(0);

/// Keeps the chip out of Deep Sleep while it exists.
///
/// Drivers whose clocks stop in Deep Sleep hold one for their lifetime.
/// Application code can hold one to stay awake, for example while a
/// debugger needs to stay attached.
#[must_use = "the guard allows Deep Sleep again when dropped"]
pub struct WakeGuard {
    _private: (),
}

impl WakeGuard {
    /// Take a guard.
    pub fn new() -> Self {
        WAKE_GUARDS.fetch_add(1, Ordering::AcqRel);
        Self { _private: () }
    }
}

impl Default for WakeGuard {
    fn default() -> Self {
        Self::new()
    }
}

impl Clone for WakeGuard {
    fn clone(&self) -> Self {
        Self::new()
    }
}

impl Drop for WakeGuard {
    fn drop(&mut self) {
        let old = WAKE_GUARDS.fetch_sub(1, Ordering::AcqRel);
        debug_assert!(old != 0);
    }
}

/// A wake guard that interrupt handlers can take and release, for drivers
/// that keep the chip awake only while their bus is active.
pub(crate) struct WakeHold(AtomicBool);

impl WakeHold {
    pub(crate) const fn new() -> Self {
        Self(AtomicBool::new(false))
    }

    /// Keep the chip out of Deep Sleep until [`Self::release`].
    pub(crate) fn hold(&self) {
        if !self.0.swap(true, Ordering::AcqRel) {
            WAKE_GUARDS.fetch_add(1, Ordering::AcqRel);
        }
    }

    /// Drop this hold, allowing Deep Sleep again if it was the last guard.
    /// Returns whether it was held.
    pub(crate) fn release(&self) -> bool {
        let held = self.0.swap(false, Ordering::AcqRel);
        if held {
            WAKE_GUARDS.fetch_sub(1, Ordering::AcqRel);
        }
        held
    }

    /// Whether this hold is taken.
    pub(crate) fn is_held(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }
}

/// Deep Sleep entries so far, wrapping.
static DEEP_SLEEPS: AtomicU32 = AtomicU32::new(0);

/// The number of Deep Sleep entries so far, wrapping. A driver compares two
/// readings to learn whether its functional clock may have stopped between
/// them.
pub(crate) fn deep_sleep_count() -> u32 {
    DEEP_SLEEPS.load(Ordering::Acquire)
}

/// Whether any [`WakeGuard`] is held.
#[inline(always)]
pub fn active_wake_guards(_cs: &CriticalSection) -> bool {
    WAKE_GUARDS.load(Ordering::Relaxed) != 0
}

/// `CKCTRL[CKMODE]` for WFE with the core clock gated.
const CKMODE_CORE_GATED: u8 = 0x1;
/// `CKCTRL[CKMODE]` for Deep Sleep and lower.
const CKMODE_ALL_GATED: u8 = 0xf;
/// `GPMCTRL[LPMODE]` for Deep Sleep.
const LPMODE_DEEP_SLEEP: u8 = 0x1;

/// `LP_CFG[COREVDD_IVS_EN]`.
const LP_CFG_IVS: u32 = 1 << 17;
/// `LP_CFG[GLITCH_DETECT_DISABLE]`.
const LP_CFG_GLITCH_DISABLE: u32 = 1 << 12;
/// `LP_CFG` regulator level for 1.0 V (`DCDC_VDD_LVL`, `CORELDO_VDD_LVL`).
const LP_LVL_1V0: u32 = 0b01;
/// `LP_CFG[DCDC_VDD_DS]` pulse refresh.
const LP_DCDC_DS_PULSE_REFRESH: u32 = 0b00;
/// `LP_CFG[DCDC_VDD_DS]` low drive strength.
const LP_DCDC_DS_LOW: u32 = 0b01;

/// Program the idle behavior for `sleep`, after the clock profile is set.
pub(super) fn configure(sleep: CoreSleep, deep: &DeepSleepConfig) -> Result<(), ClockError> {
    let mut scb = scb();
    scb.clear_sleeponexit();
    scb.clear_sleepdeep();
    // SEVONPEND: an interrupt that becomes pending while masked ends a WFE,
    // so the executor can sleep inside a critical section.
    // SAFETY: SCR read-modify-write of bit 4 only.
    unsafe { scb.scr.modify(|w| w | (1 << 4)) };
    let cmc = pac::CMC0;
    // DBGCTL resets only on a cold reset, so a setting left by earlier
    // firmware would otherwise survive. With SOD set the chip ignores a
    // debugger while the core sleeps, even in plain WFE.
    cmc.dbgctl().modify(|w| w.set_sod(sleep == CoreSleep::DeepSleep));
    match sleep {
        CoreSleep::WfeUngated => {
            cmc.gpmctrl().write(|w| w.0 = 0);
            cmc.ckctrl().write(|w| w.0 = 0);
            cmc.flashcr().modify(|w| {
                w.set_flashdis(false);
                w.set_flashdoze(false);
            });
        }
        CoreSleep::WfeGated | CoreSleep::DeepSleep => {
            // ERR051993: FLASHDOZE whenever the core clock may gate.
            cmc.flashcr().modify(|w| {
                w.set_flashdis(false);
                w.set_flashdoze(true);
            });
            cmc.gpmctrl().write(|w| w.0 = 0);
            cmc.ckctrl().write(|w| w.0 = CKMODE_CORE_GATED.into());
            scb.set_sleepdeep();
        }
    }
    if sleep == CoreSleep::DeepSleep {
        configure_deep_sleep(deep)?;
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    Ok(())
}

/// Whether each Deep Sleep entry raises the active rail from 1.0 V to 1.1 V
/// first (ERR051704), and lowers it again after waking.
static RAISE_FOR_ENTRY: AtomicBool = AtomicBool::new(false);

/// Set the regulators and clocks for Deep Sleep entries.
fn configure_deep_sleep(deep: &DeepSleepConfig) -> Result<(), ClockError> {
    let spc = pac::SPC0;
    let active = power::core_voltage().ok_or(ClockError::InvalidReadback(ClockPhase::CoreVoltage))?;
    // ERR051704: the regulators can brown out on dropping to low drive
    // strength unless the active level is above the low-power one (1.0 V).
    let raise = active == CoreVoltage::Mid;
    if raise {
        // Each entry moves the rail.
        power::disable_glitch_reset();
    }
    RAISE_FOR_ENTRY.store(raise, Ordering::Relaxed);
    wait(ClockPhase::CoreVoltage, || !spc.sc().read().busy())?;
    // No external voltage domains are switched off.
    spc.evd_cfg().write(|w| w.0 = 0);
    // DCDC and LDO_CORE at 1.0 V and low drive strength, LDO_SYS at low
    // drive strength; bandgap, its CMP buffer, the low-power current
    // reference, the voltage detectors and the glitch detector off; IVS as
    // inherited (it acts in Power Down only). LP_CFG resets only on POR or
    // LVD, so every field is written.
    let ivs = spc.lp_cfg().read().0 & LP_CFG_IVS;
    let dcdc_ds = match deep.dcdc_pulse_refresh {
        Some(count) => {
            spc.dcdc_burst_cfg()
                .modify(|w| w.0 = (w.0 & 0xffff) | (u32::from(count) << 16));
            LP_DCDC_DS_PULSE_REFRESH
        }
        None => LP_DCDC_DS_LOW,
    };
    let bgmode = if deep.keep_firc { LP_CFG_BGMODE_ON } else { 0 };
    let lp_cfg = ivs | bgmode | LP_CFG_GLITCH_DISABLE | (LP_LVL_1V0 << 10) | (dcdc_ds << 8) | (LP_LVL_1V0 << 2);
    spc.lp_cfg().write(|w| w.0 = lp_cfg);
    // RM Table 343: time for the rail to return from 1.0 V to the active
    // level, LDO_CORE's need included.
    let delay = match active {
        CoreVoltage::Over => 0x030c,
        _ => 0x0186,
    };
    spc.lpwkup_delay().write(|w| w.0 = delay);
    wait(ClockPhase::CoreVoltage, || !spc.sc().read().busy())?;

    // FRO12M feeds clk_1m, which counts time for the OSTIMER time driver.
    let keep_fro12m = cfg!(time_driver_ostimer) || deep.keep_fro12m;
    pac::SCG0.sirccsr().modify(|w| {
        // SIRCERR is W1C.
        w.set_sircerr(false);
        w.set_sircsten(keep_fro12m);
    });
    if deep.keep_firc {
        let csr = pac::SCG0.firccsr();
        csr.modify(|w| w.set_lk(false));
        csr.modify(|w| w.0 = (w.0 & !(1 << 26)) | FIRCSTEN);
    }
    // Allow Deep Sleep, the mode GPMCTRL requests for both domains.
    pac::CMC0.pmprot().write(|w| w.0 = u32::from(LPMODE_DEEP_SLEEP));
    Ok(())
}

/// Enter Deep Sleep once, unless a [`WakeGuard`] is held. Returns whether it
/// did.
///
/// # Safety
///
/// Call with interrupts masked (in `cs`), after [`super::init`] configured
/// [`CoreSleep::DeepSleep`]. An interrupt pending or arriving ends the sleep;
/// it is taken once `cs` ends.
pub unsafe fn deep_sleep_if_possible(cs: &CriticalSection) -> bool {
    if active_wake_guards(cs) {
        return false;
    }
    let cmc = pac::CMC0;
    let spc = pac::SPC0;
    let raise = RAISE_FOR_ENTRY.load(Ordering::Relaxed);
    if raise && power::set_core_voltage(CoreVoltage::Normal).is_err() {
        return false;
    }
    // The SPC must not be mid-transition when the request arrives.
    while spc.sc().read().busy() {}
    cmc.ckctrl().write(|w| w.0 = CKMODE_ALL_GATED.into());
    cmc.gpmctrl().write(|w| w.0 = LPMODE_DEEP_SLEEP.into());
    // The writes must land before WFE.
    let _ = cmc.gpmctrl().read();
    cortex_m::asm::dsb();
    // SLEEPDEEP is already set for the gated WFE. SEVONPEND lets a masked
    // interrupt end the WFE.
    cortex_m::asm::wfe();
    DEEP_SLEEPS.fetch_add(1, Ordering::AcqRel);
    cmc.gpmctrl().write(|w| w.0 = 0);
    cmc.ckctrl().write(|w| w.0 = CKMODE_CORE_GATED.into());
    if raise {
        // Back to 1.0 V, without waiting: the clocks run at either voltage,
        // and the next entry, or any other rail change, waits for SC[BUSY].
        // Waiting here would delay the interrupt that woke the chip. The
        // SRAM keeps its 1.0 V timing throughout, as in the RM's own raise
        // sequence before the retiming step.
        power::start_core_voltage(CoreVoltage::Mid);
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    true
}

/// The SCB, for its sleep control bits.
fn scb() -> cortex_m::peripheral::SCB {
    // SAFETY: SCB is a zero-sized handle; only its SCR read-modify-write
    // accessors are used, on CPU0, with interrupts masked or during init.
    unsafe { core::mem::transmute(()) }
}
