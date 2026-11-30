//! External oscillators: the system oscillator (SOSC) on `XTAL48M`/`EXTAL48M`,
//! which drives `clk_in`.

use super::config::{Sosc, SoscMode};
use super::{ClockError, ClockPhase, wait};
use crate::pac;

/// Start SOSC and gate `clk_in` to the peripherals that select it. Returns
/// the oscillator frequency.
///
/// The pads (P1_30 and P1_31) are set to their analog function. SOSC must not
/// drive `main_clk` or PLL0 here; `init` calls this while FRO12 does.
pub(super) fn configure_sosc(sosc: &Sosc) -> Result<u32, ClockError> {
    // SOSCCFG[RANGE] by frequency (RM 16.6.1.11; NXP's CLOCK_SetupExtClocking).
    let range: u8 = match sosc.frequency {
        16_000_000..20_000_000 => 0,
        20_000_000..30_000_000 => 1,
        30_000_000..50_000_000 => 2,
        50_000_000..66_000_000 => 3,
        _ => return Err(ClockError::InvalidConfig),
    };

    // The crystal or clock input pads: analog, no pull, input buffer off.
    // Enable PORT1's register clock only; as in the GPIO setup, the block is
    // not reset.
    <crate::peripherals::PORT1 as super::Gate>::enable()?;
    for pad in [30u8, 31] {
        crate::_generated::mcxn_pcr_modify!(1u8, pad, |w| {
            w.set_mux(0u8.into());
            w.set_pe(false);
            w.set_ibe(false);
        });
    }

    let scg = pac::SCG0;
    let csr = scg.sosccsr();
    if csr.read().soscsel() {
        return Err(ClockError::InvalidReadback(ClockPhase::Sosc));
    }
    if csr.read().lk() {
        csr.modify(|w| w.set_lk(false));
        if csr.read().lk() {
            return Err(ClockError::InvalidReadback(ClockPhase::Sosc));
        }
    }
    // Disable SOSC and clear a latched error before reconfiguring it.
    csr.write(|w| w.set_soscerr(true));
    scg.ldocsr().modify(|w| w.set_ldoen(true));
    scg.sosccfg().write(|w| {
        w.set_erefs(sosc.mode == SoscMode::Crystal);
        w.set_range(range.into());
    });
    csr.write(|w| w.set_soscen(true));
    wait(ClockPhase::Sosc, || csr.read().soscvld())?;
    if csr.read().soscerr() {
        return Err(ClockError::InvalidReadback(ClockPhase::Sosc));
    }

    // CLKIN_ENA gates clk_in to CAN, I3C, SAI, MICFIL, EMVSIM and others;
    // CLKIN_ENA_FM_USBH_LPT to FREQME, USBHS and the LPTMRs (RM 33.3.2).
    pac::SYSCON0.clock_ctrl().modify(|w| {
        w.set_clkin_ena(true);
        w.set_clkin_ena_fm_usbh_lpt(true);
    });
    Ok(sosc.frequency)
}

/// Write a VBAT control pair: `A` takes `value` and `B` its bitwise inverse
/// (`B[INVERSE]`), as every VBAT control and lock register requires
/// (RM 36.5).
macro_rules! vbat_write {
    ($a:ident, $b:ident, $value:expr) => {{
        let value: u32 = $value;
        let vbat = pac::VBAT0;
        vbat.$a().write(|w| w.0 = value);
        vbat.$b().write(|w| w.0 = !value);
    }};
}

/// `OSCCTLA[OSC_EN]`.
const OSC_EN: u32 = 1 << 0;
/// `OSCCTLA[OSC_BYP_EN]`.
const OSC_BYP_EN: u32 = 1 << 1;
/// `OSCCTLA[CAP_SEL_EN]`.
const CAP_SEL_EN: u32 = 1 << 7;
/// The `OSCCTLA` fields this driver programs: enable, bypass, gain, cap bank
/// and caps, and mode. `SUPPLY_DET` applies to low-power mode only.
const OSCCTLA_MASK: u32 = OSC_EN | OSC_BYP_EN | (0b11 << 2) | CAP_SEL_EN | (0xff << 8) | (0b11 << 16);

/// The `OSCCTLA` value for normal mode with `osc32k`'s caps and gain.
fn oscctla_normal(osc32k: &super::config::Osc32k) -> u32 {
    OSC_EN
        | (u32::from(osc32k.gain as u8) << 2)
        | CAP_SEL_EN
        | (u32::from(osc32k.extal_cap.bits()) << 8)
        | (u32::from(osc32k.xtal_cap.bits()) << 12)
}

/// Start OSC32K in normal mode with the internal load capacitors and gate its
/// output to every domain (`OSCCLKE`), or adopt one already running with the
/// same settings. VBAT keeps these registers across every reset except a
/// VBAT power-on reset.
pub(super) fn configure_osc32k(osc32k: &super::config::Osc32k) -> Result<super::Osc32kStatus, ClockError> {
    use super::Osc32kStatus;

    let vbat = pac::VBAT0;
    let wanted = oscctla_normal(osc32k);
    let current = vbat.oscctla().read().0;
    let locked = vbat.osclcka().read().lock();
    let running = current & OSC_EN != 0;
    let matches = running && current & OSCCTLA_MASK == wanted && vbat.statusa().read().osc_rdy();

    let status = match (matches, locked, running) {
        (true, _, _) => Osc32kStatus::Requested,
        (false, true, true) => Osc32kStatus::LockedMismatch,
        (false, true, false) => return Ok(Osc32kStatus::LockedDisabled),
        (false, false, _) => {
            // The pads (P5_0 EXTAL32K, P5_1 XTAL32K) reset with their digital
            // function disabled, which the oscillator needs.
            if running {
                // Stop before reprogramming, leaving bypass with both enables
                // clear (RM 36.7.1.10).
                vbat_write!(oscctla, oscctlb, current & !(OSC_EN | OSC_BYP_EN));
                wait(ClockPhase::Osc32k, || !vbat.statusa().read().osc_rdy())?;
            }
            vbat_write!(oscctla, oscctlb, (current & !OSCCTLA_MASK) | wanted);
            // Crystal start-up takes up to seconds, beyond the shared polling
            // budget.
            let mut polls = OSC32K_READY_POLLS;
            while !vbat.statusa().read().osc_rdy() {
                polls -= 1;
                if polls == 0 {
                    return Err(ClockError::Timeout(ClockPhase::Osc32k));
                }
                core::hint::spin_loop();
            }
            if osc32k.lock {
                vbat_write!(osclcka, osclckb, 1);
            }
            if running {
                Osc32kStatus::Restarted
            } else {
                Osc32kStatus::Requested
            }
        }
    };
    // Gate xtal32k[0..3] to the VBAT, VSYS, WAKE and MAIN domains.
    vbat.oscclke().modify(|w| w.set_clke(0xf));
    Ok(status)
}

/// Status polls for OSC32K readiness: several seconds at 150 MHz.
const OSC32K_READY_POLLS: u32 = 400_000_000;
