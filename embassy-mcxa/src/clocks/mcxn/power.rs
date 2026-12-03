//! Core rail, SRAM timing and flash wait states for raising `main_clk`.
//!
//! RM 37.3.2 orders a voltage increase as: raise the rail and wait for
//! `SC[BUSY]` to clear, raise the flash read wait states, retime the SRAM, and
//! only then raise the frequency. The caller parks `main_clk` on FRO12 first, as
//! NXP's `BOARD_BootClock*` functions do; the regulator transient is smaller
//! with the core on a slow clock.
//!
//! Lowering mirrors it (RM 37.3.2): with `main_clk` already slow, set the
//! flash wait states, retime the SRAM, then lower the rail. `ACTIVE_CFG`
//! resets only on a power-on reset, so a profile that wants a lower rail than
//! an earlier boot left has to lower it.

use super::{ClockError, ClockPhase, wait};
use crate::pac;

/// Core rail voltage, as `ACTIVE_CFG[CORELDO_VDD_LVL]`/`[DCDC_VDD_LVL]` encode it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CoreVoltage {
    /// 1.0 V, mid drive (MD).
    Mid,
    /// 1.1 V, standard drive (SD).
    Normal,
    /// 1.2 V, overdrive (OD). Required for `system_clk` above 100 MHz.
    Over,
}

impl CoreVoltage {
    pub(super) const fn from_bits(bits: u8) -> Option<Self> {
        match bits {
            1 => Some(Self::Mid),
            2 => Some(Self::Normal),
            3 => Some(Self::Over),
            _ => None,
        }
    }

    pub(super) const fn bits(self) -> u8 {
        match self {
            Self::Mid => 1,
            Self::Normal => 2,
            Self::Over => 3,
        }
    }
}

/// `ACTIVE_CFG[CORELDO_VDD_DS]` normal drive strength.
const CORELDO_DS_NORMAL: bool = true;
/// `ACTIVE_CFG[DCDC_VDD_DS]` normal drive strength.
const DCDC_DS_NORMAL: u8 = 2;
/// `SRAMCTL[VSM]` timing for 1.0 V.
const VSM_1V0: u8 = 1;
/// `SRAMCTL[VSM]` timing for 1.1 V.
const VSM_1V1: u8 = 2;
/// `SRAMCTL[VSM]` timing for 1.2 V. RM 37.7 and the MCXN SVDs mark this
/// encoding reserved, but NXP's SDK (`kSPC_sramOperateAt1P2V`, enabled on
/// every MCXN by `FSL_FEATURE_MCX_SPC_SUPPORT_OVERDRIVE_VOLTAGE`) writes it
/// in overdrive, and the MCXA manuals document it for the same SPC block.
const VSM_1V2: u8 = 3;

/// The voltage the core rail is held at: DCDC's level when it is enabled,
/// since it then supplies `VDD_CORE`, otherwise LDO_CORE's.
pub(super) fn core_voltage() -> Option<CoreVoltage> {
    let spc = pac::SPC0;
    let cntrl = spc.cntrl().read();
    let cfg = spc.active_cfg().read();
    if cntrl.dcdc_en() {
        CoreVoltage::from_bits(cfg.dcdc_vdd_lvl().to_bits())
    } else if cntrl.coreldo_en() {
        CoreVoltage::from_bits(cfg.coreldo_vdd_lvl().to_bits())
    } else {
        None
    }
}

/// Maximum `system_clk` at core voltage `v`, in hertz (RM Table 320). PLL0's
/// output has the same limits.
pub(super) const fn max_system_clk_hz(v: CoreVoltage) -> u32 {
    match v {
        CoreVoltage::Mid => 50_000_000,
        CoreVoltage::Normal => 100_000_000,
        CoreVoltage::Over => 150_000_000,
    }
}

/// Additional flash read wait states (`FMU0.FCTRL[RWSC]`) for a CPU clock at
/// core voltage `v` (RM Table 37). `None` above that voltage's limit.
pub(super) const fn flash_wait_states(v: CoreVoltage, cpu_hz: u32) -> Option<u8> {
    if cpu_hz > max_system_clk_hz(v) {
        return None;
    }
    let rwsc = match v {
        CoreVoltage::Mid => match cpu_hz {
            0..=24_000_000 => 0,
            _ => 1,
        },
        CoreVoltage::Normal | CoreVoltage::Over => match cpu_hz {
            0..=36_000_000 => 0,
            36_000_001..=64_000_000 => 1,
            64_000_001..=100_000_000 => 2,
            _ => 3,
        },
    };
    Some(rwsc)
}

/// Keep the VDD_CORE glitch detectors from resetting the chip.
///
/// Changing the core rail puts a transient on `VDD_CORE` that the analog
/// glitch detector (aGDET) flags, and the ITRC routes that event, and the
/// digital detectors' (dGDET), to `CHIP_RESET`. These are the writes NXP's
/// `SystemInit` makes on every MCXN part before `main`: aGDET's reset and
/// interrupt off, and both detectors detached from `CHIP_RESET`. They stay
/// off afterwards, as in NXP's startup, so firmware that relies on glitch
/// detection as a tamper response has to re-arm it.
pub(super) fn disable_glitch_reset() {
    let spc = pac::SPC0;
    spc.active_cfg().modify(|w| w.set_glitch_detect_disable(true));
    // LOCK protects RE. 0x3C: maximum timeout, reset and interrupt off,
    // flag cleared.
    spc.glitch_detect_sc().modify(|w| w.set_lock(false));
    spc.glitch_detect_sc().write(|w| w.0 = 0x3c);
    spc.glitch_detect_sc().modify(|w| w.set_lock(true));

    // OUT_SEL[4][m] is the CHIP_RESET response; input 9 is aGDET and input 0
    // dGDET, and the selector value 0b10 detaches an input from it.
    for m in 0..2 {
        pac::ITRC0.ou_tx_sel(4).out_sel(m).modify(|w| {
            w.set_in9_se_ln(0b10);
            w.set_in0_se_ln(0b10);
        });
    }
    pac::GDET0.gdet_enable1().write(|w| w.0 = 0);
    pac::GDET1.gdet_enable1().write(|w| w.0 = 0);
}

/// Set the enabled core regulators to exactly `target`, at normal drive
/// strength, in either direction. Lowering must follow the flash and SRAM
/// steps of RM 37.3.2, and the voltage detectors' thresholds follow
/// `CORELDO_VDD_LVL`, which moves with the rail.
pub(super) fn set_core_voltage(target: CoreVoltage) -> Result<(), ClockError> {
    let spc = pac::SPC0;
    let cntrl = spc.cntrl().read();
    let (dcdc_en, coreldo_en) = (cntrl.dcdc_en(), cntrl.coreldo_en());
    if !dcdc_en && !coreldo_en {
        return Err(ClockError::InvalidReadback(ClockPhase::CoreVoltage));
    }
    let not_busy = || !spc.sc().read().busy();
    wait(ClockPhase::CoreVoltage, not_busy)?;
    // LDO_CORE changes level only at normal drive strength (RM 37.7.8). The
    // RM asks for both levels to match even when one regulator is off.
    spc.active_cfg().modify(|w| {
        w.set_dcdc_vdd_lvl(target.bits().into());
        w.set_dcdc_vdd_ds(DCDC_DS_NORMAL.into());
        w.set_coreldo_vdd_lvl(target.bits().into());
        w.set_coreldo_vdd_ds(CORELDO_DS_NORMAL);
    });
    wait(ClockPhase::CoreVoltage, not_busy)?;
    Ok(())
}

/// Start moving the enabled core regulators to `level` without waiting for
/// `SC[BUSY]` to clear. The caller must be able to run at either voltage
/// meanwhile, and wait for `SC[BUSY]` before the next SPC change.
pub(super) fn start_core_voltage(level: CoreVoltage) {
    pac::SPC0.active_cfg().modify(|w| {
        w.set_dcdc_vdd_lvl(level.bits().into());
        w.set_coreldo_vdd_lvl(level.bits().into());
    });
}

/// Turn off the Active-mode LVD and HVD of the core, system and I/O
/// supplies (`ACTIVE_CFG[29:24]`).
pub(super) fn disable_active_voltage_detectors() -> Result<(), ClockError> {
    let spc = pac::SPC0;
    let not_busy = || !spc.sc().read().busy();
    wait(ClockPhase::CoreVoltage, not_busy)?;
    spc.active_cfg().modify(|w| w.0 &= !(0x3f << 24));
    wait(ClockPhase::CoreVoltage, not_busy)
}

/// Set `FMU0.FCTRL[RWSC]` to exactly `rwsc`. More wait states than the
/// clock needs are safe; fewer are not, so lower the count only once the
/// clock is at or below the rate it is meant for.
pub(super) fn set_flash_wait_states(rwsc: u8) {
    pac::FMU0.fctrl().modify(|w| w.set_rwsc(rwsc));
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

/// Retime the SRAM for the core voltage `v` (RM 37.3.2 steps 4-7), with the
/// timing NXP's board code pairs with each rail voltage.
pub(super) fn set_sram_voltage(v: CoreVoltage) -> Result<(), ClockError> {
    let sramctl = pac::SPC0.sramctl();
    let vsm = match v {
        CoreVoltage::Mid => VSM_1V0,
        CoreVoltage::Normal => VSM_1V1,
        CoreVoltage::Over => VSM_1V2,
    };
    sramctl.modify(|w| w.set_vsm(vsm.into()));
    sramctl.modify(|w| w.set_req(true));
    let acked = wait(ClockPhase::SramVoltage, || sramctl.read().ack());
    sramctl.modify(|w| w.set_req(false));
    acked
}

const _: () = {
    use CoreVoltage::*;
    // The wait-state table and the frequency limits agree on where each
    // voltage runs out.
    assert!(flash_wait_states(Mid, max_system_clk_hz(Mid)).is_some());
    assert!(flash_wait_states(Normal, max_system_clk_hz(Normal)).is_some());
    assert!(flash_wait_states(Over, max_system_clk_hz(Over)).is_some());
    assert!(flash_wait_states(Mid, max_system_clk_hz(Mid) + 1).is_none());
    assert!(flash_wait_states(Normal, max_system_clk_hz(Normal) + 1).is_none());
    assert!(flash_wait_states(Over, max_system_clk_hz(Over) + 1).is_none());
};
