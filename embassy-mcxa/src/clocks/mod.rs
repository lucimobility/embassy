//! Family-selected clock configuration and peripheral control.

#[cfg(any(feature = "_mcxa2xx", feature = "_mcxa5xx"))]
mod mcxa;
#[cfg(any(feature = "_mcxa2xx", feature = "_mcxa5xx"))]
pub use mcxa::*;

#[cfg(feature = "_mcxn")]
mod mcxn;
#[cfg(any(feature = "_mcxa2xx", feature = "_mcxa5xx"))]
pub(crate) use mcxa::default_register_value;
#[cfg(any(mcxa_eim, mcxa_erm))]
pub(crate) use mcxa::enable_ecc_ram_a_clock;
#[cfg(all(any(feature = "_mcxa2xx", feature = "_mcxa5xx"), time_driver_ostimer))]
pub(crate) use mcxa::enable_ostimer_clock;
#[cfg(mcxa_gdet)]
pub(crate) use mcxa::gdet_access_ready;
#[cfg(mcxa_glikey)]
pub(crate) use mcxa::glikey_access_ready;
#[cfg(all(feature = "_mcxn", time_driver_ostimer))]
pub(crate) use mcxn::enable_ostimer_clock;
#[cfg(feature = "_mcxn")]
pub use mcxn::*;

/// A wake guard for one operation that needs clocks Deep Sleep stops.
///
/// On MCXN, drivers that are idle between operations hold no guard for
/// their lifetime and take one per operation instead, so an idle driver
/// does not keep the chip out of Deep Sleep. MCXA drivers hold theirs for
/// their lifetime, so this returns none there.
pub(crate) fn busy_guard() -> Option<WakeGuard> {
    #[cfg(feature = "_mcxn")]
    return Some(WakeGuard::new());
    #[cfg(not(feature = "_mcxn"))]
    None
}
#[cfg(feature = "_mcxn")]
pub(crate) use mcxn::{Gate, disable, init_gpio_clocks, wait};
