//! ROM eFuse (OTP) driver (RM 13.2.5).
//!
//! eFuse words are addressed by index. Indices 0-2 cover fuse bits 0-383 in
//! 128-bit groups; from index 3 on, each index is one 32-bit word, starting at
//! fuse bit 800 (RM Table 156). Index 43 is the first customer word, fuse bits
//! 2080-2111.

use core::sync::atomic::{AtomicBool, Ordering};

use super::{RomError, StandardVersion, Status};
use crate::pac;

/// `efuse_driver_t` (RM 13.2.5.1).
#[repr(C)]
pub(super) struct EfuseVtable {
    version: StandardVersion,
    init: unsafe extern "C" fn() -> Status,
    deinit: unsafe extern "C" fn() -> Status,
    read: unsafe extern "C" fn(index: u32, data: *mut u32) -> Status,
    program: unsafe extern "C" fn(index: u32, data: u32) -> Status,
}

/// The ROM eFuse driver. See [`super::RomApi::efuse`].
///
/// Dropping it turns the OTP controller's clock back off.
pub struct Efuse {
    vtable: &'static EfuseVtable,
}

static TAKEN: AtomicBool = AtomicBool::new(false);

/// How long `VDD_SYS` takes to settle back to 1.8 V after programming, in
/// microseconds, as NXP's `EFUSE_Program` waits.
const SYS_LDO_SETTLE_US: u32 = 5000;
/// The CPU clock NXP's wait is counted at; the delay is at least as long at
/// any lower clock.
const MAX_CPU_HZ: u32 = 150_000_000;

impl Efuse {
    pub(super) fn new(vtable: &'static EfuseVtable) -> Result<Self, RomError> {
        if TAKEN
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(RomError::Unavailable);
        }
        if let Err(e) = unsafe { (vtable.init)() }.ok() {
            TAKEN.store(false, Ordering::Release);
            return Err(e);
        }
        Ok(Self { vtable })
    }

    /// The eFuse driver's version.
    pub fn version(&self) -> StandardVersion {
        self.vtable.version
    }

    /// Read the eFuse word at `index`.
    pub fn read(&mut self, index: u32) -> Result<u32, RomError> {
        let mut data = 0;
        unsafe { (self.vtable.read)(index, &raw mut data) }.ok()?;
        Ok(data)
    }

    /// Program `value` into the eFuse word at `index`.
    ///
    /// **This is permanent.** A fuse bit set to 1 can never be cleared, and a
    /// word that holds the wrong value cannot be corrected. Check the index
    /// against the fuse map (RM 15) before calling this.
    ///
    /// The ROM raises `VDD_SYS` to program fuses and does not lower it again
    /// (ROM erratum ERR052108). As NXP's `EFUSE_Program` does, this disables
    /// the `VDD_SYS` high-voltage detector during the call, returns
    /// `SPC0.ACTIVE_CFG[SYSLDO_VDD_LVL]` to 1.8 V afterwards, waits 5 ms for it
    /// to settle, and then restores the detector.
    pub fn program(&mut self, index: u32, value: u32) -> Result<(), RomError> {
        let spc = pac::SPC0;
        let hvd_enabled = spc.active_cfg().read().sys_hvde();
        if hvd_enabled {
            spc.active_cfg().modify(|w| w.set_sys_hvde(false));
        }

        let result = unsafe { (self.vtable.program)(index, value) }.ok();

        spc.active_cfg().modify(|w| w.set_sysldo_vdd_lvl(false));
        cortex_m::asm::delay(SYS_LDO_SETTLE_US * (MAX_CPU_HZ / 1_000_000));
        if hvd_enabled {
            spc.active_cfg().modify(|w| w.set_sys_hvde(true));
        }
        result
    }
}

impl Drop for Efuse {
    fn drop(&mut self) {
        // Only gates the OTP controller's clock.
        let _ = unsafe { (self.vtable.deinit)() };
        TAKEN.store(false, Ordering::Release);
    }
}
