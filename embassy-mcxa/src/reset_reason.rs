//! Reset reason
//!
//! MCXA and MCXN families keep reset reasons in two registers of the Core
//! Mode Controller (CMC):
//!
//! - `SRS` holds the reason for the most recent reset only;
//! - `SSRS` is sticky: each reset adds its reason, until software clears
//!   them. A power-on reset clears it.
//!
//! When the boot ROM resets the chip again after another reset, `SRS` shows
//! only the ROM's software reset. On MCXN with `FLASH_REMAP_SIZE` set in the
//! CMPA, for example, a watchdog reset reads back from `SRS` as a software
//! and warm reset; `SSRS` still holds the watchdog's reason.
//!
//! The first call to [`reset_reason`] or [`sticky_reset_reason`] in a boot
//! reads both registers and clears `SSRS` whole, so that the next boot's
//! [`sticky_reset_reason`] holds only the resets since this one. Both
//! readings are cached for the rest of the boot.

use core::cell::Cell;

use critical_section::Mutex;

/// `SRS`, `SSRS` as read at the first call this boot.
static REASONS: Mutex<Cell<Option<(u32, u32)>>> = Mutex::new(Cell::new(None));

fn reasons() -> (u32, u32) {
    #[cfg(not(feature = "_mcxn"))]
    let regs = crate::pac::CMC;
    #[cfg(feature = "_mcxn")]
    let regs = crate::pac::CMC0;

    critical_section::with(|cs| {
        let cell = REASONS.borrow(cs);
        if let Some(r) = cell.get() {
            return r;
        }
        let srs = regs.srs().read().0;
        let ssrs = regs.ssrs().read().0;
        // Write 1 to clear.
        regs.ssrs().write(|w| w.0 = ssrs);
        cell.set(Some((srs, ssrs)));
        (srs, ssrs)
    })
}

/// The reason for the most recent reset (`CMC SRS`).
pub fn reset_reason() -> ResetReasonRaw {
    ResetReasonRaw(reasons().0)
}

/// Every reset since the sticky record was last cleared (`CMC SSRS`): by a
/// power-on reset, or by the first call to this function or
/// [`reset_reason`] in an earlier boot. With one of them called early in
/// every boot, this holds the resets since the previous boot, including
/// any that a later reset, such as one by the boot ROM, hides from
/// [`reset_reason`].
pub fn sticky_reset_reason() -> ResetReasonRaw {
    ResetReasonRaw(reasons().1)
}

/// Raw reset reason bits. Can be queried or all reasons can be iterated over
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Copy, Clone, Debug)]
pub struct ResetReasonRaw(u32);

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Copy, Clone, Debug)]
pub struct ResetReasonRawIter(u32);

impl IntoIterator for ResetReasonRaw {
    type Item = ResetReason;

    type IntoIter = ResetReasonRawIter;

    /// Convert to an iterator of contained reset reasons
    fn into_iter(self) -> Self::IntoIter {
        ResetReasonRawIter(self.0)
    }
}

impl ResetReasonRaw {
    /// The register value.
    pub const fn raw(&self) -> u32 {
        self.0
    }

    const MAP: &[(u32, ResetReason)] = &[
        (1 << 0, ResetReason::WakeUp),
        (1 << 1, ResetReason::Por),
        (1 << 2, ResetReason::VoltageDetect),
        (1 << 4, ResetReason::Warm),
        (1 << 5, ResetReason::Fatal),
        (1 << 8, ResetReason::Pin),
        (1 << 9, ResetReason::Dap),
        (1 << 10, ResetReason::ResetAckTimeout),
        (1 << 11, ResetReason::LowPowerAckTimeout),
        (1 << 12, ResetReason::SystemClockGeneration),
        (1 << 13, ResetReason::Wwdt0),
        (1 << 14, ResetReason::Software),
        (1 << 15, ResetReason::Lockup),
        #[cfg(any(feature = "_mcxa5xx", feature = "_mcxn"))]
        (1 << 25, ResetReason::Wwdt1),
        (1 << 26, ResetReason::Cdog0),
        (1 << 27, ResetReason::Cdog1),
        (1 << 28, ResetReason::Jtag),
        #[cfg(feature = "_mcxa5xx")]
        (1 << 30, ResetReason::SecurityViolation),
    ];

    /// Wake up
    #[inline]
    pub fn is_wakeup(&self) -> bool {
        (self.0 & (1 << 0)) != 0
    }

    /// Power-on Reset
    #[inline]
    pub fn is_por(&self) -> bool {
        (self.0 & (1 << 1)) != 0
    }

    /// Voltage detect
    #[inline]
    pub fn is_voltage_detect(&self) -> bool {
        (self.0 & (1 << 2)) != 0
    }

    /// Warm
    #[inline]
    pub fn is_warm(&self) -> bool {
        (self.0 & (1 << 4)) != 0
    }

    /// Fatal
    #[inline]
    pub fn is_fatal(&self) -> bool {
        (self.0 & (1 << 5)) != 0
    }

    /// Pin
    #[inline]
    pub fn is_pin(&self) -> bool {
        (self.0 & (1 << 8)) != 0
    }

    /// DAP
    #[inline]
    pub fn is_dap(&self) -> bool {
        (self.0 & (1 << 9)) != 0
    }

    /// Reset ack timeout
    #[inline]
    pub fn is_reset_ack_timeout(&self) -> bool {
        (self.0 & (1 << 10)) != 0
    }

    /// Low power ack timeout
    #[inline]
    pub fn is_low_power_ack_timeout(&self) -> bool {
        (self.0 & (1 << 11)) != 0
    }

    /// System clock generation
    #[inline]
    pub fn is_system_clock_generation(&self) -> bool {
        (self.0 & (1 << 12)) != 0
    }

    /// Watchdog 0
    #[inline]
    pub fn is_watchdog0(&self) -> bool {
        (self.0 & (1 << 13)) != 0
    }

    /// Software
    pub fn is_software(&self) -> bool {
        (self.0 & (1 << 14)) != 0
    }

    /// Lockup
    pub fn is_lockup(&self) -> bool {
        (self.0 & (1 << 15)) != 0
    }

    /// Watchdog 1
    #[inline]
    #[cfg(any(feature = "_mcxa5xx", feature = "_mcxn"))]
    pub fn is_watchdog1(&self) -> bool {
        (self.0 & (1 << 25)) != 0
    }

    /// Code watchdog 0
    pub fn is_code_watchdog0(&self) -> bool {
        (self.0 & (1 << 26)) != 0
    }

    /// Code watchdog 1
    pub fn is_code_watchdog1(&self) -> bool {
        (self.0 & (1 << 27)) != 0
    }

    /// JTAG
    pub fn is_jtag(&self) -> bool {
        (self.0 & (1 << 28)) != 0
    }

    /// Security Violation
    #[cfg(feature = "_mcxa5xx")]
    pub fn is_security_violation(&self) -> bool {
        (self.0 & (1 << 30)) != 0
    }
}

impl Iterator for ResetReasonRawIter {
    type Item = ResetReason;

    fn next(&mut self) -> Option<Self::Item> {
        if self.0 == 0 {
            return None;
        }

        for (mask, var) in ResetReasonRaw::MAP {
            // If the bit is set...
            if self.0 & mask != 0 {
                // clear the bit
                self.0 &= !mask;
                // and return the answer
                return Some(*var);
            }
        }

        // Shouldn't happen, but oh well.
        None
    }
}

/// Indicates the type and source of the most recent reset.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ResetReason {
    /// Tamper reset.
    Tamper,

    /// JTAG System Reset request.
    Jtag,

    /// Code Watchdog 0 reset.
    Cdog0,

    /// Code Watchdog 1 reset.
    Cdog1,

    /// Lockup reset.
    Lockup,

    /// Software reset.
    Software,

    /// Windowed Watchdog 0 reset.
    Wwdt0,

    /// Windowed Watchdog 1 reset.
    #[cfg(any(feature = "_mcxa5xx", feature = "_mcxn"))]
    Wwdt1,

    /// Security Violation reset.
    #[cfg(feature = "_mcxa5xx")]
    SecurityViolation,

    /// System clock generation reset.
    SystemClockGeneration,

    /// Low Power Acknowledge Timeout reset.
    LowPowerAckTimeout,

    /// Reset Timeout.
    ResetAckTimeout,

    /// Debug Access Port reset.
    Dap,

    /// External assertion of RESET_b pin.
    Pin,

    /// Fatal reset.
    Fatal,

    /// Warm reset.
    Warm,

    /// Voltage detect reset.
    VoltageDetect,

    /// Power-on reset.
    Por,

    /// Wake-up reset.
    WakeUp,
}
