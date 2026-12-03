//! FIRC and PLL0 (APLL) bring-up for the 150 MHz main clock.
//!
//! PLL0 runs at 150 MHz from a 6 MHz reference, the configuration of NXP's
//! `BOARD_BootClockPLL150M`: reference / N = 6 MHz, x M(50) = 300 MHz,
//! / 2*P(1) = 150 MHz. From FIRC's 48 MHz output N is 8; from the system
//! oscillator N is its frequency over 6 MHz. FIRC stays at 48 MHz, so `fro_hf`
//! keeps its reset rate.

use super::{ClockError, ClockPhase, wait};
use crate::pac;

/// FIRC's rate at `FIRCCFG[RANGE] = 0`.
pub(super) const FIRC_48M_HZ: u32 = 48_000_000;

/// PLL0's reference after the pre-divider.
const PLL0_REF_HZ: u32 = 6_000_000;
const MDIV: u16 = 50;
/// The post-divider divides by `2 * PDIV`, as `BYPASSPOSTDIV2` stays clear.
const PDIV: u8 = 1;
/// Loop-filter settings for this divider ratio, from NXP's PLL150M setup.
const SELI: u8 = 27;
const SELP: u8 = 13;

/// PLL0's output rate.
pub(super) const PLL0_HZ: u32 = 150_000_000;

/// PLL0's reference clock.
#[derive(Clone, Copy)]
pub(super) enum Pll0Source {
    /// FIRC at 48 MHz.
    Firc,
    /// The system oscillator (`clk_in`) at this frequency.
    Sosc(u32),
}

impl Pll0Source {
    /// `APLLCTRL[SOURCE]`.
    fn select(self) -> u8 {
        match self {
            Self::Sosc(_) => 0,
            Self::Firc => 1,
        }
    }

    fn hz(self) -> u32 {
        match self {
            Self::Firc => FIRC_48M_HZ,
            Self::Sosc(hz) => hz,
        }
    }

    /// The pre-divider that gives the 6 MHz reference, if there is one.
    pub(super) fn ndiv(self) -> Option<u8> {
        let hz = self.hz();
        if !hz.is_multiple_of(PLL0_REF_HZ) {
            return None;
        }
        u8::try_from(hz / PLL0_REF_HZ).ok().filter(|&n| n >= 1)
    }
}
/// Unlocks `APLLLOCK_CNFG` when written to `TRIM_LOCK[TRIM_LOCK_KEY]`.
const TRIM_LOCK_KEY: u16 = 0x5a5a;

/// Run FIRC at 48 MHz with its outputs to the peripheral muxes enabled.
///
/// `FIRCCFG` may only be rewritten while FIRC does not drive `main_clk`.
pub(super) fn configure_firc_48m() -> Result<(), ClockError> {
    let scg = pac::SCG0;
    let csr = scg.firccsr();
    if csr.read().lk() {
        csr.modify(|w| w.set_lk(false));
        if csr.read().lk() {
            return Err(ClockError::InvalidReadback(ClockPhase::Firc));
        }
    }
    scg.firccfg().write(|w| w.set_range(false));
    csr.modify(|w| {
        w.set_firc_sclk_periph_en(true);
        w.set_firc_fclk_periph_en(true);
        w.set_fircen(true);
    });
    wait(ClockPhase::Firc, || csr.read().fircvld())
}

/// `FIRCTRIM[TRIMFINE]`, FIRC's fine trim. The boot ROM loads it, with the
/// rest of `FIRCTRIM`, from IFR on every reset.
pub(crate) fn firc_trim_fine() -> u8 {
    (pac::SCG0.firctrim().read().0 & 0xff) as u8
}

/// Write `FIRCTRIM[TRIMFINE]` (writes are protected by `TRIM_LOCK`).
pub(crate) fn set_firc_trim_fine(fine: u8) {
    let scg = pac::SCG0;
    critical_section::with(|_| {
        scg.trim_lock().write(|w| {
            w.set_trim_lock_key(TRIM_LOCK_KEY);
            w.set_trim_unlock(true);
        });
        scg.firctrim().modify(|w| w.0 = (w.0 & !0xff) | u32::from(fine));
    });
}

/// Stop FIRC, which the boot ROM leaves running. FIRC must not drive
/// `main_clk` or PLL0.
pub(super) fn stop_firc() -> Result<(), ClockError> {
    let csr = pac::SCG0.firccsr();
    if csr.read().lk() {
        csr.modify(|w| w.set_lk(false));
        if csr.read().lk() {
            return Err(ClockError::InvalidReadback(ClockPhase::Firc));
        }
    }
    csr.modify(|w| {
        w.set_firc_sclk_periph_en(false);
        w.set_firc_fclk_periph_en(false);
        w.set_fircen(false);
    });
    Ok(())
}

/// Bring PLL0 up at 150 MHz from `source` and wait for lock.
///
/// The source must be running: FIRC at 48 MHz with `FIRC_SCLK_PERIPH_EN` set,
/// or the system oscillator. PLL0 must not drive `main_clk`.
pub(super) fn configure_pll0_150m(source: Pll0Source) -> Result<u32, ClockError> {
    let scg = pac::SCG0;
    let ndiv = source.ndiv().ok_or(ClockError::InvalidConfig)?;

    // PLL analog supply.
    scg.ldocsr().modify(|w| w.set_ldoen(true));

    scg.apllcsr().modify(|w| {
        w.set_apllpwren(false);
        w.set_apllclken(false);
    });
    scg.apllctrl().modify(|w| {
        w.set_source(source.select().into());
        w.set_seli(SELI);
        w.set_selp(SELP);
        w.set_selr(0);
        w.set_bypassprediv(false);
        w.set_bypasspostdiv(false);
        w.set_bypasspostdiv2(false);
    });

    // Each divider takes its value on a request bit set in a second write.
    scg.apllndiv().write(|w| w.set_ndiv(ndiv));
    scg.apllndiv().write(|w| {
        w.set_ndiv(ndiv);
        w.set_nreq(true);
    });
    scg.apllpdiv().write(|w| w.set_pdiv(PDIV));
    scg.apllpdiv().write(|w| {
        w.set_pdiv(PDIV);
        w.set_preq(true);
    });
    scg.apllmdiv().write(|w| w.set_mdiv(MDIV));
    scg.apllmdiv().write(|w| {
        w.set_mdiv(MDIV);
        w.set_mreq(true);
    });

    // Spread spectrum off, so MDIV alone sets the multiplier.
    scg.apllsscg0().write(|w| w.0 = 0);
    scg.apllsscg1().write(|w| w.0 = 0);

    // Lock time: 500 us in post-predivider reference periods, plus 300,
    // as NXP's CLOCK_SetPLL0Freq computes it.
    scg.trim_lock().write(|w| {
        w.set_trim_lock_key(TRIM_LOCK_KEY);
        w.set_trim_unlock(true);
    });
    scg.aplllock_cnfg().write(|w| w.set_lock_time(PLL0_REF_HZ / 2000 + 300));

    scg.apllcsr().modify(|w| {
        w.set_apllpwren(true);
        w.set_apllclken(true);
    });
    wait(ClockPhase::Pll0, || scg.apllcsr().read().apll_lock())?;

    // A divider that failed to latch would otherwise leave the core at a rate
    // the clock snapshot misreports.
    let rate = pll0_out_hz(source.hz());
    if rate != PLL0_HZ {
        return Err(ClockError::InvalidReadback(ClockPhase::Pll0));
    }
    Ok(rate)
}

/// PLL0's output rate from its divider registers, with spread spectrum off.
fn pll0_out_hz(source_hz: u32) -> u32 {
    let scg = pac::SCG0;
    let ctrl = scg.apllctrl().read();
    let prediv = if ctrl.bypassprediv() {
        1
    } else {
        u32::from(scg.apllndiv().read().ndiv()).max(1)
    };
    let postdiv = if ctrl.bypasspostdiv() {
        1
    } else {
        let pdiv = u32::from(scg.apllpdiv().read().pdiv());
        let scaled = if ctrl.bypasspostdiv2() { pdiv } else { 2 * pdiv };
        if scaled == 0 { 2 } else { scaled }
    };
    let mult = u32::from(scg.apllmdiv().read().mdiv()).max(1);
    source_hz / prediv * mult / postdiv
}

const _: () = assert!(PLL0_REF_HZ * MDIV as u32 / (2 * PDIV as u32) == PLL0_HZ);
