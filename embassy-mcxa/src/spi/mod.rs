//! LPSPI driver
use embassy_hal_internal::PeripheralType;
use maitake_sync::WaitCell;

use crate::clocks::Gate;
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::LpspiConfig;
#[cfg(not(feature = "_mcxn"))]
use crate::dma::{DmaChannel, DmaRequest};
use crate::gpio::GpioPin;
use crate::{interrupt, pac};

pub mod controller;
pub(crate) mod sealed {
    /// Seal a trait
    pub trait Sealed {}

    pub trait SealedSpiPin<Instance> {}
}

/// The family clock gate of an LPSPI instance.
#[cfg(not(feature = "_mcxn"))]
pub(crate) trait InstanceGate: Gate<MrccPeriphConfig = LpspiConfig> {}
#[cfg(not(feature = "_mcxn"))]
impl<T: Gate<MrccPeriphConfig = LpspiConfig>> InstanceGate for T {}
/// The family clock gate of an LPSPI instance.
#[cfg(feature = "_mcxn")]
pub(crate) trait InstanceGate: Gate {}
#[cfg(feature = "_mcxn")]
impl<T: Gate> InstanceGate for T {}

pub(crate) trait SealedInstance: InstanceGate {
    fn info() -> &'static Info;

    /// Clock instance
    #[cfg(not(feature = "_mcxn"))]
    const CLOCK_INSTANCE: crate::clocks::periph_helpers::LpspiInstance;
    const PERF_INT_INCR: fn();
    const PERF_INT_WAKE_INCR: fn();
    #[cfg(not(feature = "_mcxn"))]
    const TX_DMA_REQUEST: DmaRequest;
    #[cfg(not(feature = "_mcxn"))]
    const RX_DMA_REQUEST: DmaRequest;
    /// `n` of the `LP_FLEXCOMMn` that hosts this LPSPI.
    #[cfg(feature = "_mcxn")]
    const FLEXCOMM_INDEX: usize;
    /// The hosting `LP_FLEXCOMMn`, for `PSELID`.
    #[cfg(feature = "_mcxn")]
    const FLEXCOMM: pac::lp_flexcomm::LpFlexcomm;
}

/// Claim and bring up the `LP_FLEXCOMMn` hosting `T` for its SPI function.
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
    // SAFETY: `T` is the only LPSPI singleton for this flexcomm, and the
    // drivers that own it hold the `Peri<T>` exclusively.
    unsafe {
        crate::clocks::periph_helpers::enable_flexcomm::<T>(
            T::FLEXCOMM_INDEX,
            T::FLEXCOMM,
            crate::clocks::periph_helpers::FlexcommFunction::Spi,
            source,
            div,
        )
    }
}

/// SPI Instance
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static + Send {
    /// Interrupt for this SPI instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

pub(crate) struct Info {
    pub(crate) regs: pac::lpspi::Lpspi,
    pub(crate) wait_cell: WaitCell,
}

impl Info {
    #[inline(always)]
    fn regs(&self) -> pac::lpspi::Lpspi {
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
macro_rules! impl_lpspi_instance {
    ($n:expr) => {
        pastey::paste! {
            #[cfg(not(feature = "_mcxn"))]
            $crate::impl_lpspi_instance!($n, [<LPSPI $n>]);
            #[cfg(feature = "_mcxn")]
            $crate::impl_lpspi_instance!($n, [<LP_FLEXCOMM $n>]);
        }
    };
    ($n:expr, $irq:ident) => {
        pastey::paste! {
            impl $crate::spi::SealedInstance for $crate::peripherals::[<LPSPI $n>] {
                fn info() -> &'static $crate::spi::Info {
                    static INFO: $crate::spi::Info = $crate::spi::Info {
                        regs: $crate::pac::[<LPSPI $n>],
                        wait_cell: maitake_sync::WaitCell::new(),
                    };
                    &INFO
                }

                #[cfg(not(feature = "_mcxn"))]
                const CLOCK_INSTANCE: $crate::clocks::periph_helpers::LpspiInstance
                    = $crate::clocks::periph_helpers::LpspiInstance::[<Lpspi $n>];
                const PERF_INT_INCR: fn() = $crate::perf_counters::[<incr_interrupt_spi $n>];
                const PERF_INT_WAKE_INCR: fn() = $crate::perf_counters::[<incr_interrupt_spi $n _wake>];
                #[cfg(not(feature = "_mcxn"))]
                const TX_DMA_REQUEST: $crate::dma::DmaRequest = $crate::dma::DmaRequest::[<Lpspi $n Tx>];
                #[cfg(not(feature = "_mcxn"))]
                const RX_DMA_REQUEST: $crate::dma::DmaRequest = $crate::dma::DmaRequest::[<Lpspi $n Rx>];
                #[cfg(feature = "_mcxn")]
                const FLEXCOMM_INDEX: usize = $n;
                #[cfg(feature = "_mcxn")]
                const FLEXCOMM: $crate::pac::lp_flexcomm::LpFlexcomm = $crate::pac::[<LP_FLEXCOMM $n>];
            }

            impl $crate::spi::Instance for $crate::peripherals::[<LPSPI $n>] {
                type Interrupt = $crate::interrupt::typelevel::$irq;
            }
        }
    };
}

/// MOSI or data pin 0 during parallel data transfers pin trait.
#[allow(private_bounds)]
pub trait SdiPin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// MISO or data pin 1 during parallel data transfers pin trait.
#[allow(private_bounds)]
pub trait SdoPin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// SCK pin trait.
#[allow(private_bounds)]
pub trait SckPin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// Peripheral chip select pin trait.
#[allow(private_bounds)]
pub trait Pcs0Pin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// Peripheral chip select or host request pin trait.
#[allow(private_bounds)]
pub trait Pcs1Pin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// Peripheral chip select or data pin 2 during parallel data transfers pin trait.
#[allow(private_bounds)]
pub trait Pcs2Pin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
    fn mux(&self);
}

/// Peripheral chip select or data pin 3 during parallel data transfers pin trait.
#[allow(private_bounds)]
pub trait Pcs3Pin<Instance>: GpioPin + sealed::SealedSpiPin<Instance> + PeripheralType {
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
macro_rules! impl_spi_pin {
    ($pin:ident, $peri:ident, $fn:ident, $trait:ident) => {
        impl $crate::spi::sealed::SealedSpiPin<$crate::peripherals::$peri> for $crate::peripherals::$pin {}

        impl $crate::spi::$trait<$crate::peripherals::$peri> for $crate::peripherals::$pin {
            fn mux(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_slew_rate($crate::gpio::SlewRate::Fast.into());
                self.set_drive_strength($crate::gpio::DriveStrength::Double.into());
                self.set_function($crate::gpio::Mux::$fn);
                self.set_enable_input_buffer(true);
            }
        }
    };
}
