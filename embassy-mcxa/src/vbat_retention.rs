//! RAM that survives on the VBAT supply alone (RM 35.3.6, 36.3.1.4 and 36.6).
//!
//! With VDD_SYS and VDD_CORE switched off externally, the chip is in VBAT
//! mode: only the VBAT domain runs (OSC32K, FRO16K, the RTC, the VBAT
//! registers) and the four 8 KB RAMA banks at `0x2000_0000` to
//! `0x2000_7FFF` can be kept, powered by VBAT's SRAM regulator. The rest of
//! RAM and every other register is lost, and the chip comes back through a
//! power-on reset when VDD returns.
//!
//! [`VbatRetention::new`] starts the regulator and picks the banks to keep.
//! The RM advises leaving the regulator on, as it takes about 8 ms to start:
//! with it on, the chosen banks survive VDD going away at any time.
//! Before a power-off that software controls, [`VbatRetention::hand_over`]
//! moves RAMA onto the regulator. After the next power-on reset,
//! [`take_back`] returns RAMA to VDD_CORE, and must run before RAMA is
//! read or written.
//!
//! VBAT also keeps two 32-bit registers, [`backup_register`] and
//! [`set_backup_register`], and drives the `VBAT_WAKEUP_b` output (P5_2's
//! function after reset), which can switch VDD through an external switch
//! or PMIC: [`VbatRetention::request_power_off`] drives it high, and any
//! enabled VBAT wake-up source drives it low again.
//!
//! Every VBAT register keeps its value until VBAT itself loses power.
//!
//! The linker places nothing in RAMA on its own: with flip-link the stack
//! starts below `.data`, at the top of RAM, and grows down towards RAMA.
//! Data to keep is placed in RAMA by address, through [`rama_bank`].

use crate::pac;

/// Size of one RAMA bank.
pub const RAMA_BANK_SIZE: usize = 0x2000;
/// Number of RAMA banks.
pub const RAMA_BANKS: usize = 4;
/// Address of RAMA0.
pub const RAMA_START: usize = 0x2000_0000;

/// VBAT `FROCTLA[FRO_EN]`.
const FROCTL_FRO_EN: u32 = 1 << 0;
/// VBAT `LDOCTLA`: bandgap, LDO_RAM and the bandgap's refresh mode.
const LDOCTL_ON: u32 = 0b111;
/// VBAT `LDORAMC[RET]` shift: a set bit drops that RAMA bank.
const LDORAMC_RET_SHIFT: u32 = 8;
/// VBAT `LDORAMC[ISO]`.
const LDORAMC_ISO: u32 = 1 << 0;
/// VBAT `LDORAMC[SWI]`.
const LDORAMC_SWI: u32 = 1 << 1;
/// Polls for `STATUSA[LDO_RDY]`, which the RM gives as about 8 ms: about
/// 100 ms at 150 MHz.
const LDO_READY_POLLS: u32 = 5_000_000;

/// Error from [`VbatRetention`] and [`set_backup_register`].
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// No bank was chosen: the regulator must keep at least one.
    NoBanks,
    /// The SRAM regulator did not report ready.
    RegulatorTimeout,
    /// FRO16K or the SRAM regulator is locked off until VBAT loses power.
    RegulatorLocked,
    /// The backup registers are locked until VBAT loses power.
    BackupRegistersLocked,
    /// There are only two backup registers.
    InvalidRegister,
}

/// The VBAT SRAM regulator, running and set to keep some RAMA banks.
pub struct VbatRetention {
    banks: u8,
}

impl VbatRetention {
    /// Start the SRAM regulator, with FRO16K which it needs, and keep the
    /// RAMA banks set in `banks` (bit n for RAMAn) from then on. The other
    /// banks lose their contents in Deep Power Down and VBAT mode.
    ///
    /// Waits for the regulator to report ready, about 8 ms after it first
    /// starts; it stays on afterwards, through resets.
    ///
    /// # Errors
    ///
    /// [`Error::NoBanks`] when `banks` has no bank in it,
    /// [`Error::RegulatorLocked`] or [`Error::RegulatorTimeout`] when the
    /// regulator cannot be started.
    pub fn new(banks: u8) -> Result<Self, Error> {
        let banks = banks & 0xf;
        if banks == 0 {
            return Err(Error::NoBanks);
        }
        start_regulator()?;
        set_retained_banks(banks);
        Ok(Self { banks })
    }

    /// The RAMA banks kept, bit n for RAMAn.
    pub fn banks(&self) -> u8 {
        self.banks
    }

    /// Move RAMA onto the SRAM regulator ahead of a power-off that software
    /// controls: isolate it (`LDORAMC[ISO]`), then switch its supply
    /// (`LDORAMC[SWI]`). Retention then does not depend on how VDD falls.
    ///
    /// # Safety
    ///
    /// Nothing may read or write any of RAMA (`0x2000_0000` to `0x2000_7FFF`)
    /// from this call until [`take_back`], including the stack, DMA and the
    /// other core.
    pub unsafe fn hand_over(&mut self) {
        let vbat = pac::VBAT0;
        cortex_m::asm::dsb();
        vbat.ldoramc().modify(|w| w.0 |= LDORAMC_ISO);
        vbat.ldoramc().modify(|w| w.0 |= LDORAMC_SWI);
    }

    /// Drive `VBAT_WAKEUP_b` high: VDD may be switched off. An enabled VBAT
    /// wake-up source drives it low again; [`take_back`] does too.
    ///
    /// The pin is P5_2, which carries `VBAT_WAKEUP_b` unless its PORT
    /// settings choose another function.
    pub fn request_power_off(&self) {
        pac::VBAT0.wakecfg().write(|w| w.0 = 1);
    }
}

/// Whether RAMA is on the SRAM regulator after [`VbatRetention::hand_over`],
/// and so must not be accessed until [`take_back`].
pub fn handed_over() -> bool {
    pac::VBAT0.ldoramc().read().0 & (LDORAMC_ISO | LDORAMC_SWI) != 0
}

/// Return RAMA to its normal supply after [`VbatRetention::hand_over`],
/// switching its supply and then ending its isolation, and drive
/// `VBAT_WAKEUP_b` low again. Does nothing to RAMA if it was not handed over.
pub fn take_back() {
    let vbat = pac::VBAT0;
    let ramc = vbat.ldoramc().read().0;
    if ramc & LDORAMC_SWI != 0 {
        vbat.ldoramc().write(|w| w.0 = ramc & !LDORAMC_SWI);
    }
    if ramc & LDORAMC_ISO != 0 {
        vbat.ldoramc().modify(|w| w.0 &= !LDORAMC_ISO);
    }
    cortex_m::asm::dsb();
    vbat.wakecfg().write(|w| w.0 = 0);
}

/// The RAMA banks set to be kept in low-power modes (`LDORAMC[RET]`), bit n
/// for RAMAn.
pub fn retained_banks() -> u8 {
    !(pac::VBAT0.ldoramc().read().0 >> LDORAMC_RET_SHIFT) as u8 & 0xf
}

/// RAMA bank `n` (0 to 3), or `None` for another `n`.
///
/// The pointer is valid for reads and writes whenever RAMA is not handed
/// over; nothing else in the HAL or the linker layout uses RAMA, but an
/// application that places data or a deep stack there must keep it apart
/// from what it keeps here.
pub fn rama_bank(n: usize) -> Option<*mut [u8; RAMA_BANK_SIZE]> {
    (n < RAMA_BANKS).then(|| (RAMA_START + n * RAMA_BANK_SIZE) as *mut [u8; RAMA_BANK_SIZE])
}

/// VBAT backup register `n` (0 or 1), or `None` for another `n` or when the
/// register and its inverse copy disagree. It reads 0 after VBAT power-on.
pub fn backup_register(n: usize) -> Option<u32> {
    if n > 1 {
        return None;
    }
    let reg = pac::VBAT0.wakeup(n);
    let a = reg.wakeupa().read().0;
    let b = reg.wakeupb().read().0;
    (a == !b).then_some(a)
}

/// Write VBAT backup register `n` (0 or 1), which keeps `value` until VBAT
/// loses power.
///
/// # Errors
///
/// [`Error::InvalidRegister`] for `n` above 1,
/// [`Error::BackupRegistersLocked`] when `WAKLCKA[LOCK]` is set.
pub fn set_backup_register(n: usize, value: u32) -> Result<(), Error> {
    if n > 1 {
        return Err(Error::InvalidRegister);
    }
    let vbat = pac::VBAT0;
    if vbat.waklcka().read().0 & 1 != 0 {
        return Err(Error::BackupRegistersLocked);
    }
    let reg = vbat.wakeup(n);
    reg.wakeupa().write(|w| w.0 = value);
    reg.wakeupb().write(|w| w.0 = !value);
    Ok(())
}

/// Start FRO16K, the SRAM regulator's bandgap and the regulator, and wait
/// for it to report ready.
pub(crate) fn start_regulator() -> Result<(), Error> {
    let vbat = pac::VBAT0;
    if vbat.froctla().read().0 & FROCTL_FRO_EN == 0 {
        if vbat.frolcka().read().0 & 1 != 0 {
            return Err(Error::RegulatorLocked);
        }
        vbat.froctla().write(|w| w.0 = FROCTL_FRO_EN);
        // B holds the inverse of A's implemented bits.
        vbat.froctlb().write(|w| w.0 = 0);
    }
    if vbat.ldoctla().read().0 & LDOCTL_ON != LDOCTL_ON {
        if vbat.ldolcka().read().0 & 1 != 0 {
            return Err(Error::RegulatorLocked);
        }
        vbat.ldoctla().write(|w| w.0 = LDOCTL_ON);
        vbat.ldoctlb().write(|w| w.0 = 0);
    }
    let mut polls = LDO_READY_POLLS;
    while !vbat.statusa().read().ldo_rdy() {
        polls -= 1;
        if polls == 0 {
            return Err(Error::RegulatorTimeout);
        }
    }
    Ok(())
}

/// Keep the RAMA banks in `banks` in low-power modes, and drop the others.
pub(crate) fn set_retained_banks(banks: u8) {
    let ret = u32::from(!banks & 0xf) << LDORAMC_RET_SHIFT;
    pac::VBAT0
        .ldoramc()
        .modify(|w| w.0 = (w.0 & !(0xf << LDORAMC_RET_SHIFT)) | ret);
}
