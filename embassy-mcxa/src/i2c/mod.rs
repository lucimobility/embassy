//! I2C Support

use embassy_hal_internal::PeripheralType;
use maitake_sync::WaitCell;

use crate::clocks::Gate;
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::Lpi2cConfig;
#[cfg(not(feature = "_mcxn"))]
use crate::dma::{DmaChannel, DmaRequest};
use crate::gpio::GpioPin;
use crate::{interrupt, pac};

pub mod controller;
pub mod target;

pub(crate) mod sealed {
    /// Seal a trait
    pub trait Sealed {}
    pub trait SealedPin<Instance> {}
}

/// The family clock gate of an LPI2C instance.
#[cfg(not(feature = "_mcxn"))]
pub(crate) trait InstanceGate: Gate<MrccPeriphConfig = Lpi2cConfig> {}
#[cfg(not(feature = "_mcxn"))]
impl<T: Gate<MrccPeriphConfig = Lpi2cConfig>> InstanceGate for T {}
/// The family clock gate of an LPI2C instance.
#[cfg(feature = "_mcxn")]
pub(crate) trait InstanceGate: Gate {}
#[cfg(feature = "_mcxn")]
impl<T: Gate> InstanceGate for T {}

pub(crate) trait SealedInstance: InstanceGate {
    fn info() -> &'static Info;

    /// Clock instance
    #[cfg(not(feature = "_mcxn"))]
    const CLOCK_INSTANCE: crate::clocks::periph_helpers::Lpi2cInstance;
    const PERF_INT_INCR: fn();
    const PERF_INT_WAKE_INCR: fn();
    #[cfg(not(feature = "_mcxn"))]
    const TX_DMA_REQUEST: DmaRequest;
    #[cfg(not(feature = "_mcxn"))]
    const RX_DMA_REQUEST: DmaRequest;
    /// `n` of the `LP_FLEXCOMMn` that hosts this LPI2C.
    #[cfg(feature = "_mcxn")]
    const FLEXCOMM_INDEX: usize;
    /// The hosting `LP_FLEXCOMMn`, for `PSELID`.
    #[cfg(feature = "_mcxn")]
    const FLEXCOMM: pac::lp_flexcomm::LpFlexcomm;
}

/// Claim and bring up the `LP_FLEXCOMMn` hosting `T` for its I2C function.
#[cfg(feature = "_mcxn")]
pub(crate) fn enable_flexcomm<T: Instance>(
    source: crate::clocks::periph_helpers::FlexcommClockSel,
    div: crate::clocks::periph_helpers::Div8,
) -> Result<
    (
        crate::clocks::periph_helpers::PreEnableParts,
        crate::clocks::periph_helpers::FlexcommOwner,
    ),
    crate::clocks::ClockError,
> {
    // SAFETY: `T` is the only LPI2C singleton for this flexcomm, and the
    // drivers that own it hold the `Peri<T>` exclusively.
    unsafe {
        crate::clocks::periph_helpers::enable_flexcomm::<T>(
            T::FLEXCOMM_INDEX,
            T::FLEXCOMM,
            crate::clocks::periph_helpers::FlexcommFunction::I2c,
            source,
            div,
            Some(crate::clocks::PoweredClock::NormalEnabledDeepSleepDisabled),
        )
    }
}

/// I2C Instance
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static + Send {
    /// Interrupt for this I2C instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

pub(crate) struct Info {
    pub(crate) regs: pac::lpi2c::Lpi2c,
    pub(crate) wait_cell: WaitCell,
}

impl Info {
    #[inline(always)]
    fn regs(&self) -> pac::lpi2c::Lpi2c {
        self.regs
    }

    #[inline(always)]
    fn wait_cell(&self) -> &WaitCell {
        &self.wait_cell
    }
}

unsafe impl Sync for Info {}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_lpi2c_instance {
    ($n:literal) => {
        pastey::paste! {
            #[cfg(not(feature = "_mcxn"))]
            $crate::impl_lpi2c_instance!($n, [<LPI2C $n>]);
            #[cfg(feature = "_mcxn")]
            $crate::impl_lpi2c_instance!($n, [<LP_FLEXCOMM $n>]);
        }
    };
    ($n:literal, $irq:ident) => {
        pastey::paste! {
            impl $crate::i2c::SealedInstance for $crate::peripherals::[<LPI2C $n>] {
                fn info() -> &'static $crate::i2c::Info {
                    static INFO: $crate::i2c::Info = $crate::i2c::Info {
                        regs: $crate::pac::[<LPI2C $n>],
                        wait_cell: maitake_sync::WaitCell::new(),
                    };
                    &INFO
                }

                #[cfg(not(feature = "_mcxn"))]
                const CLOCK_INSTANCE: $crate::clocks::periph_helpers::Lpi2cInstance
                    = $crate::clocks::periph_helpers::Lpi2cInstance::[<Lpi2c $n>];
                const PERF_INT_INCR: fn() = $crate::perf_counters::[<incr_interrupt_i2c $n>];
                const PERF_INT_WAKE_INCR: fn() = $crate::perf_counters::[<incr_interrupt_i2c $n _wake>];
                #[cfg(not(feature = "_mcxn"))]
                const TX_DMA_REQUEST: $crate::dma::DmaRequest = $crate::dma::DmaRequest::[<Lpi2C $n Tx>];
                #[cfg(not(feature = "_mcxn"))]
                const RX_DMA_REQUEST: $crate::dma::DmaRequest = $crate::dma::DmaRequest::[<Lpi2C $n Rx>];
                #[cfg(feature = "_mcxn")]
                const FLEXCOMM_INDEX: usize = $n;
                #[cfg(feature = "_mcxn")]
                const FLEXCOMM: $crate::pac::lp_flexcomm::LpFlexcomm = $crate::pac::[<LP_FLEXCOMM $n>];
            }

            impl $crate::i2c::Instance for $crate::peripherals::[<LPI2C $n>] {
                type Interrupt = $crate::interrupt::typelevel::$irq;
            }
        }
    };
}

/// SCL pin trait.
pub trait SclPin<Instance>: GpioPin + sealed::SealedPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// SDA pin trait.
pub trait SdaPin<Instance>: GpioPin + sealed::SealedPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// SCLS pin trait. (SCL secondary)
pub trait SclsPin<Instance>: GpioPin + sealed::SealedPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// SDAS pin trait. (SDA secondary)
pub trait SdasPin<Instance>: GpioPin + sealed::SealedPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// HREQ pin trait. (Host request)
pub trait HreqPin<Instance>: GpioPin + sealed::SealedPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// Driver mode.
#[allow(private_bounds)]
pub trait Mode: sealed::Sealed {}

/// Async driver mode.
#[allow(private_bounds)]
pub trait AsyncMode: sealed::Sealed + Mode {}

/// Blocking mode.
pub struct Blocking;
impl sealed::Sealed for Blocking {}
impl Mode for Blocking {}

/// Async mode.
pub struct Async;
impl sealed::Sealed for Async {}
impl Mode for Async {}
impl AsyncMode for Async {}

/// DMA mode.
#[cfg(not(feature = "_mcxn"))]
pub struct Dma<'d> {
    tx_dma: DmaChannel<'d>,
    rx_dma: DmaChannel<'d>,
    rx_request: DmaRequest,
    tx_request: DmaRequest,
}
#[cfg(not(feature = "_mcxn"))]
impl sealed::Sealed for Dma<'_> {}
#[cfg(not(feature = "_mcxn"))]
impl Mode for Dma<'_> {}
#[cfg(not(feature = "_mcxn"))]
impl AsyncMode for Dma<'_> {}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_lpi2c_pin {
    ($pin:ident, $peri:ident, $fn:ident, $trait:ident) => {
        impl $crate::i2c::sealed::SealedPin<$crate::peripherals::$peri> for $crate::peripherals::$pin {}

        impl $crate::i2c::$trait<$crate::peripherals::$peri> for $crate::peripherals::$pin {
            fn mux(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_slew_rate($crate::gpio::SlewRate::Fast.into());
                self.set_drive_strength($crate::gpio::DriveStrength::Double.into());
                self.set_function($crate::gpio::Mux::$fn);
                self.set_enable_input_buffer(true);
                // I2C requires open-drain so multiple devices can share the bus.
                self.set_open_drain($crate::gpio::OpenDrain::Yes);
            }
        }
    };
}
