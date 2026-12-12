#![no_std]
#![allow(async_fn_in_trait)]
#![doc = include_str!("../README.md")]
// Clippy Exceptions
//
// Allow functions with too many args - we have a lot of HAL constructors like this for now
#![allow(clippy::too_many_arguments)]

/// Module for MCXA2xx-specific HAL drivers
///
/// NOTE: *for now*, some items are here because we haven't validated them on the MCXA5xx yet.
/// This note will be removed when the two reach parity.
#[cfg(feature = "_mcxa2xx")]
mod mcxa2xx_exclusive {
    pub use crate::chips::mcxa2xx::init;
}

/// Module for MCXA5xx-specific HAL drivers
#[cfg(feature = "_mcxa5xx")]
mod mcxa5xx_exclusive {
    pub use crate::chips::mcxa5xx::init;
}

#[cfg(any(feature = "_mcxa2xx", feature = "_mcxa5xx"))]
pub mod rom;
/// MCXN boot ROM services, on the parts that share the MCXN947 ROM API tree.
/// The MCXN23x and MCXN55x have other ROMs.
#[cfg(all(
    feature = "_mcxn",
    not(feature = "_mcxn23x"),
    not(feature = "mcxn556"),
    not(feature = "mcxn557")
))]
#[path = "rom/mcxn/mod.rs"]
pub mod rom;
pub mod trace;

#[cfg(any(mcxa_adc, mcx_n_adc))]
pub mod adc;
#[cfg(mcxa_aoi)]
pub mod aoi;
#[cfg(mcxa_cdog)]
pub mod cdog;
#[cfg(any(mcxa_mrcc5xx, mcxa_mrcc2xx))]
pub mod clkout; // TODO: Add dummy driver to metadata
#[cfg(mcxn_clkout)]
#[path = "clkout/mcxn.rs"]
pub mod clkout;
#[cfg(any(mcxa_mrcc5xx, mcxa_mrcc2xx, feature = "_mcxn"))]
pub mod clocks;
#[cfg(any(mcxa_cmp, mcx_n_cmp))]
pub mod cmp;
pub mod config;
#[cfg(any(mcxa_crc, mcx_n_crc))]
pub mod crc;
#[cfg(any(mcxa_ctimer, mcx_n_ctimer))]
pub mod ctimer;
#[cfg(mcxa_dac)]
pub mod dac;
#[cfg(feature = "_mcxn")]
pub mod deep_power_down;
#[cfg(any(mcxa_dma, mcx_n_dma))]
pub mod dma;
#[cfg(mcxa_eim)]
pub mod eim;
#[cfg(feature = "_mcxn")]
pub mod els;
#[cfg(mcxa_erm)]
pub mod erm;
#[cfg(feature = "executor-platform")]
pub mod executor;
#[cfg(any(mcxa_can, mcx_n_can))]
pub mod flexcan;
#[cfg(any(mcxa_flexspi, mcx_n_flexspi))]
pub mod flexspi;
#[cfg(any(mcxa_freqme, mcx_n_freqme))]
pub mod freqme;
#[cfg(mcxa_gdet)]
pub mod gdet;
#[cfg(mcxa_glikey)]
pub mod glikey;
#[cfg(any(mcxa_gpio, mcx_n_gpio))]
pub mod gpio;
#[cfg(any(mcxa_lpi2c, mcx_n_lpi2c))]
pub mod i2c;
#[cfg(mcxa_i3c)]
pub mod i3c;
#[cfg(mcxa_inputmux)]
pub mod inputmux;
#[cfg(mcxa_lptmr)]
pub mod lptmr;
#[cfg(all(feature = "_mcxn", time_driver_lptmr))]
mod lptmr_time_driver_mcxn;
#[cfg(any(mcxa_lpuart, mcx_n_lpuart))]
pub mod lpuart;
#[cfg(mcxa_mbc)]
pub mod mbc;
#[cfg(mcx_n_opamp)]
pub mod opamp;
#[cfg(all(any(mcxa_ostimer, mcx_n_ostimer), time_driver_ostimer))]
pub mod ostimer;
pub mod perf_counters;
#[cfg(any(mcxa_cmc, mcx_n_cmc))]
pub mod reset_reason;
#[cfg(any(mcxa_rtc5xx, mcx_n_rtc))]
#[path = "rtc/mcxa5xx.rs"]
pub mod rtc;
#[cfg(mcxa_rtc2xx)]
#[path = "rtc/mcxa2xx.rs"]
pub mod rtc;
#[cfg(mcxa_sgi)]
pub mod sgi;
#[cfg(any(mcxa_lpspi, mcx_n_lpspi))]
pub mod spi;
#[cfg(mcxa_trng)]
pub mod trng;
#[cfg(feature = "_mcxn")]
pub mod vbat_retention;
#[cfg(mcx_n_vref)]
pub mod vref;
#[cfg(any(mcxa_wwdt, mcx_n_wwdt))]
pub mod wwdt;

#[cfg(feature = "_mcxn")]
pub use chips::mcxn::init;
#[cfg(feature = "_mcxa2xx")]
pub use mcxa2xx_exclusive::*;
#[cfg(feature = "_mcxa5xx")]
pub use mcxa5xx_exclusive::*;

pub(crate) mod chips;

pub(crate) mod _generated {
    #![allow(dead_code)]
    #![allow(unused_imports)]
    #![allow(non_snake_case)]
    #![allow(missing_docs)]
    #![allow(clippy::missing_safety_doc)]

    include!(concat!(env!("OUT_DIR"), "/_generated.rs"));
}

// Re-export interrupt traits and types
// Re-export Peri and PeripheralType to allow applications to express Peri types and requirements.
pub use embassy_hal_internal::{Peri, PeripheralType};
#[cfg(feature = "unstable-pac")]
pub use nxp_pac as pac;
#[cfg(not(feature = "unstable-pac"))]
pub(crate) use nxp_pac as pac;

pub use crate::_generated::{Peripherals, interrupt, peripherals};

#[cfg(all(feature = "time-driver-ostimer", feature = "time-driver-lptmr"))]
compile_error!("Select at most one explicit time driver: time-driver-ostimer or time-driver-lptmr");

pub(crate) fn init_time_driver(priority: interrupt::Priority) {
    #[cfg(time_driver_ostimer)]
    ostimer::init(priority);
    #[cfg(all(time_driver_lptmr, not(feature = "_mcxn")))]
    lptmr::time_driver::init(priority);
    #[cfg(all(time_driver_lptmr, feature = "_mcxn"))]
    lptmr_time_driver_mcxn::init(priority);
    #[cfg(not(any(time_driver_ostimer, time_driver_lptmr)))]
    let _ = priority;
}

const HALS_SELECTED: usize = const {
    cfg!(feature = "_mcxa2xx") as usize + cfg!(feature = "_mcxa5xx") as usize + cfg!(feature = "_mcxn") as usize
};

/// Ensure exactly one chip feature is set.
#[doc(hidden)]
pub const _SINGLE_HAL_CHECK: bool = const {
    assert!(HALS_SELECTED == 1, "Select exactly one chip feature!");
    HALS_SELECTED == 1
};

/// Macro to bind interrupts to handlers, similar to embassy-imxrt.
///
/// Example:
/// - Bind OS_EVENT to the OSTIMER time-driver handler
///   bind_interrupts!(struct Irqs { OS_EVENT => crate::ostimer::time_driver::OsEventHandler; });
#[macro_export]
macro_rules! bind_interrupts {
    ($(#[$attr:meta])* $vis:vis struct $name:ident {
        $(
            $(#[cfg($cond_irq:meta)])?
            $irq:ident => $(
                $(#[cfg($cond_handler:meta)])?
                $handler:ty
            ),*;
        )*
    }) => {
        #[derive(Copy, Clone)]
        $(#[$attr])*
        $vis struct $name;

        $(
            #[allow(non_snake_case)]
            #[unsafe(no_mangle)]
            $(#[cfg($cond_irq)])?
            unsafe extern "C" fn $irq() {
                use embassy_mcxa::interrupt::typelevel::Interrupt;

                $crate::trace::irq_start($crate::interrupt::typelevel::$irq::IRQ);
                unsafe {
                    $(
                        $(#[cfg($cond_handler)])?
                        <$handler as $crate::interrupt::typelevel::Handler<$crate::interrupt::typelevel::$irq>>::on_interrupt();
                    )*
                }
                $crate::trace::irq_end($crate::interrupt::typelevel::$irq::IRQ);
            }

            $(#[cfg($cond_irq)])?
            $crate::bind_interrupts!(@inner
                $(
                    $(#[cfg($cond_handler)])?
                    unsafe impl $crate::interrupt::typelevel::Binding<$crate::interrupt::typelevel::$irq, $handler> for $name {}
                )*
            );
        )*
    };
    (@inner $($t:tt)*) => {
        $($t)*
    }
}
