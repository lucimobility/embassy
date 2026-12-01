//! Operational amplifier (OPAMP) driver for MCXN.
//!
//! Each OPAMP has two positive input pads (INP0 and INP1), a negative input
//! (INN) on a dedicated analog pad, an output pad (OUT) and an internal gain
//! resistor ladder. The ADCs can convert three internal nodes as well as the
//! output pad:
//!
//! - `OPAMPx_INT` (`Vsw1`): the amplifier output through the ladder switch.
//!   This is the node to measure in every mode except standalone.
//! - `OPAMPx_OBS` (`Vpref`): the positive reference, in PGA mode.
//! - `OPAMPx_OUT`: the output pad.
//!
//! [`Opamp::int_adc1`], [`Opamp::obs_adc0`] and the other channel methods give
//! [`AnyAdcPin`]s for these nodes (RM Table 358).
//!
//! INN has no pin token, since its pad has no GPIO function: `ANA_14`
//! (OPAMP0), `ANA_18` (OPAMP1) and `ANA_22` (OPAMP2). Every gain mode
//! connects INN through the gain resistors, so it must be driven, usually to
//! ground; left floating, the ladder carries no current and the stage
//! follows its positive input.

use embassy_hal_internal::{Peri, PeripheralType};

use crate::adc::{AnyAdcPin, Side};
use crate::clocks::periph_helpers::enable_vref_bias;
use crate::clocks::{ClockError, Gate};
use crate::gpio::{AnyPin, DriveStrength, GpioPin, Mux, Pull, SealedPin, SlewRate};
use crate::pac;
use crate::pac::opamp::{Biasc, Intref, Ngain, OpampCtr, Pgain, Pref};
use crate::peripherals::{ADC0, ADC1};

/// OPAMP error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The clock gate or reset could not be configured.
    Clock(ClockError),
}

impl From<ClockError> for Error {
    fn from(e: ClockError) -> Self {
        Self::Clock(e)
    }
}

/// Gain of the resistor ladder: `R2/R1` (Ngain) and `R4/R3` (Pgain).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Gain {
    /// 1
    X1,
    /// 2
    X2,
    /// 4
    X4,
    /// 8
    X8,
    /// 16
    X16,
    /// 33
    X33,
    /// 64
    X64,
}

impl Gain {
    /// The ratio as a number.
    pub const fn ratio(self) -> u32 {
        match self {
            Self::X1 => 1,
            Self::X2 => 2,
            Self::X4 => 4,
            Self::X8 => 8,
            Self::X16 => 16,
            Self::X33 => 33,
            Self::X64 => 64,
        }
    }

    const fn ngain(self) -> Ngain {
        match self {
            Self::X1 => Ngain::Gain1,
            Self::X2 => Ngain::Gain2,
            Self::X4 => Ngain::Gain4,
            Self::X8 => Ngain::Gain8,
            Self::X16 => Ngain::Gain16,
            Self::X33 => Ngain::Gain33,
            Self::X64 => Ngain::Gain64,
        }
    }

    const fn pgain(self) -> Pgain {
        match self {
            Self::X1 => Pgain::Gain1,
            Self::X2 => Pgain::Gain2,
            Self::X4 => Pgain::Gain4,
            Self::X8 => Pgain::Gain8,
            Self::X16 => Pgain::Gain16,
            Self::X33 => Pgain::Gain33,
            Self::X64 => Pgain::Gain64,
        }
    }
}

/// Positive reference, through the reference buffer (`PREF`, RM Table 386).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reference {
    /// The output of the DAC with the same index (DAC0 for OPAMP0). The
    /// DAC must be configured separately.
    Dac,
    /// `VDD_ANA / 2`.
    HalfVdda,
    /// `VREFO`, the VREF output. VREF must be configured to drive it.
    Vrefo,
    /// 0.52 V, divided from VREF's 1 V reference.
    V0p52,
}

impl Reference {
    const fn pref(self) -> Pref {
        match self {
            Self::Dac => Pref::Input0,
            Self::HalfVdda => Pref::Input1,
            Self::Vrefo => Pref::Input2,
            Self::V0p52 => Pref::Input3,
        }
    }
}

/// Performance and power mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PowerMode {
    /// High performance.
    #[default]
    HighPerformance,
    /// Low power.
    LowPower,
}

/// Input common-mode range (`INTREF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InputRange {
    /// 0 V to `VDD_ANA`.
    #[default]
    FullRange,
    /// 0 V to `VDD_ANA - 0.8 V`.
    Low,
    /// 0.8 V to `VDD_ANA`.
    High,
}

/// Bias current trim (`BIASC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BiasTrim {
    /// The default current.
    #[default]
    Default,
    /// 12.5% more.
    Increase,
    /// 12.5% less.
    Decrease,
    /// 25% less.
    FurtherDecrease,
}

/// Settings common to every mode.
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Performance and power mode.
    pub power: PowerMode,
    /// Input common-mode range.
    pub input_range: InputRange,
    /// Bias current trim.
    pub bias: BiasTrim,
}

/// The switch and gain settings that make up a mode (RM Table 387).
struct Setup {
    inpsel: Input,
    ngain: Ngain,
    pgain: Pgain,
    reference: Option<Reference>,
    outsw: bool,
    adcsw1: bool,
    adcsw2: bool,
}

/// An enabled OPAMP. Dropping it disables and powers down the amplifier.
pub struct Opamp<'d, T: Instance> {
    pins: [Peri<'d, AnyPin>; 2],
    _peri: Peri<'d, T>,
}

impl<'d, T: Instance> Opamp<'d, T> {
    /// Unity-gain buffer of INP1: `Vout = Vinp1`.
    ///
    /// The output is on the OUT pad and on `OPAMPx_INT`. OUTSW joins the gain
    /// ladder to the output (RM 46.3.1.6), so INN should float: a grounded
    /// INN draws current through the ladder, and near the upper rail INT
    /// reads tens of millivolts below OUT.
    pub fn new_buffer(
        peri: Peri<'d, T>,
        input: Peri<'d, impl Inp1Pin<T>>,
        out: Peri<'d, impl OutPin<T>>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::new_inner(
            peri,
            [input.into(), out.into()],
            Setup {
                inpsel: Input::Inp1,
                ngain: Ngain::Buffer,
                pgain: Pgain::Input1,
                reference: None,
                outsw: true,
                adcsw1: true,
                adcsw2: false,
            },
            config,
        )
    }

    /// Noninverting amplifier: `Vsw1 = (1 + G) * Vinp - G * Vinm`, where
    /// `Vinp` is the chosen positive input pad and `Vinm` is INN. With INN
    /// grounded, `Vsw1 = (1 + G) * Vinp`.
    pub fn new_non_inverting(
        peri: Peri<'d, T>,
        input: Peri<'d, impl PositivePin<T>>,
        out: Peri<'d, impl OutPin<T>>,
        gain: Gain,
        config: Config,
    ) -> Result<Self, Error> {
        let inpsel = input.input();
        Self::new_inner(
            peri,
            [input.into(), out.into()],
            Setup {
                inpsel,
                ngain: gain.ngain(),
                // INP1 is connected only while PGAIN is 0. INP0 reaches the
                // amplifier through R3, and with the reference buffer off,
                // R4 carries no current.
                pgain: match inpsel {
                    Input::Inp1 => Pgain::Input1,
                    Input::Inp0 => gain.pgain(),
                },
                reference: None,
                outsw: true,
                adcsw1: true,
                adcsw2: false,
            },
            config,
        )
    }

    /// Inverting amplifier with INP1 as the positive input:
    /// `Vsw1 = (1 + G) * Vinp1 - G * Vinm`, where `Vinm` is INN.
    pub fn new_inverting(
        peri: Peri<'d, T>,
        positive: Peri<'d, impl Inp1Pin<T>>,
        out: Peri<'d, impl OutPin<T>>,
        gain: Gain,
        config: Config,
    ) -> Result<Self, Error> {
        Self::new_inner(
            peri,
            [positive.into(), out.into()],
            Setup {
                inpsel: Input::Inp1,
                ngain: gain.ngain(),
                pgain: Pgain::Input1,
                reference: None,
                outsw: true,
                adcsw1: true,
                adcsw2: false,
            },
            config,
        )
    }

    /// Inverting amplifier with an internal reference as the positive
    /// input: `Vsw1 = (1 + G) * Vref - G * Vinm`, where `Vinm` is INN.
    ///
    /// This is an offset stage: with INN grounded, `Vsw1 = (1 + G) * Vref`.
    /// The reference reaches the amplifier through the R3/R4 ladder from
    /// INP0, which must float, so the driver takes the INP0 pad and leaves it
    /// unconnected.
    pub fn new_inverting_with_reference(
        peri: Peri<'d, T>,
        inp0: Peri<'d, impl Inp0Pin<T>>,
        out: Peri<'d, impl OutPin<T>>,
        reference: Reference,
        gain: Gain,
        config: Config,
    ) -> Result<Self, Error> {
        Self::new_inner(
            peri,
            [inp0.into(), out.into()],
            Setup {
                inpsel: Input::Inp0,
                ngain: gain.ngain(),
                pgain: gain.pgain(),
                reference: Some(reference),
                outsw: true,
                adcsw1: true,
                adcsw2: false,
            },
            config,
        )
    }

    /// Programmable gain amplifier, differential from INP0 to INN and offset
    /// by a reference: `Vsw1 - Vpref = G * (Vinp0 - Vinm)`.
    ///
    /// Measure `Vpref` on `OPAMPx_OBS` and `Vsw1` on `OPAMPx_INT`
    /// (RM 46.6.1).
    pub fn new_pga(
        peri: Peri<'d, T>,
        input: Peri<'d, impl Inp0Pin<T>>,
        out: Peri<'d, impl OutPin<T>>,
        reference: Reference,
        gain: Gain,
        config: Config,
    ) -> Result<Self, Error> {
        Self::new_inner(
            peri,
            [input.into(), out.into()],
            Setup {
                inpsel: Input::Inp0,
                ngain: gain.ngain(),
                pgain: gain.pgain(),
                reference: Some(reference),
                outsw: true,
                adcsw1: true,
                adcsw2: true,
            },
            config,
        )
    }

    /// Standalone amplifier: the ladder is disconnected from the output, so
    /// the feedback network is external, from OUT to INN.
    pub fn new_standalone(
        peri: Peri<'d, T>,
        input: Peri<'d, impl PositivePin<T>>,
        out: Peri<'d, impl OutPin<T>>,
        config: Config,
    ) -> Result<Self, Error> {
        let inpsel = input.input();
        Self::new_inner(
            peri,
            [input.into(), out.into()],
            Setup {
                inpsel,
                ngain: Ngain::Gain4,
                pgain: Pgain::Gain4,
                reference: None,
                outsw: false,
                adcsw1: false,
                adcsw2: false,
            },
            config,
        )
    }

    fn new_inner(peri: Peri<'d, T>, pins: [Peri<'d, AnyPin>; 2], setup: Setup, config: Config) -> Result<Self, Error> {
        if matches!(setup.reference, Some(Reference::Vrefo | Reference::V0p52)) {
            enable_vref_bias()?;
        }
        // SAFETY: the OPAMP instance is owned by this driver.
        unsafe { T::initialize()? };
        pac::SPC0.active_cfg1().modify(|w| w.0 |= T::SPC_ENABLE);

        for pin in pins.iter() {
            pin.set_pull(Pull::Disabled);
            pin.set_slew_rate(SlewRate::Fast);
            pin.set_drive_strength(DriveStrength::Normal);
            pin.set_enable_input_buffer(false);
            pin.set_function(Mux::Mux0);
        }

        let mut ctr = OpampCtr(0);
        ctr.set_mode(config.power == PowerMode::LowPower);
        ctr.set_biasc(match config.bias {
            BiasTrim::Default => Biasc::Default,
            BiasTrim::Increase => Biasc::Increase,
            BiasTrim::Decrease => Biasc::Decrease,
            BiasTrim::FurtherDecrease => Biasc::FurtherDecrease,
        });
        ctr.set_intref(match config.input_range {
            InputRange::FullRange => Intref::FullRange,
            InputRange::Low => Intref::LowRange,
            InputRange::High => Intref::HighRange,
        });
        ctr.set_inpsel(setup.inpsel == Input::Inp1);
        ctr.set_ngain(setup.ngain);
        ctr.set_pgain(setup.pgain);
        ctr.set_bufen(setup.reference.is_some());
        ctr.set_pref(setup.reference.map_or(Pref::Input0, Reference::pref));
        ctr.set_outsw(setup.outsw);
        ctr.set_adcsw1(setup.adcsw1);
        ctr.set_adcsw2(setup.adcsw2);
        let regs = T::regs();
        regs.opamp_ctr().write_value(ctr);
        ctr.set_en(true);
        regs.opamp_ctr().write_value(ctr);

        Ok(Self { pins, _peri: peri })
    }

    /// `OPAMPx_OUT`, the output pad, as an ADC0 channel.
    pub fn out_adc0(&self) -> Peri<'_, AnyAdcPin<ADC0>> {
        let (channel, side) = T::OUT_ADC0;
        // SAFETY: the pad is owned and muxed by this driver for the
        // returned borrow.
        unsafe { AnyAdcPin::unowned(channel, side) }
    }

    /// `OPAMPx_INT` (`Vsw1`) as an ADC1 channel.
    pub fn int_adc1(&self) -> Peri<'_, AnyAdcPin<ADC1>> {
        let (channel, side) = T::INT_ADC1;
        // SAFETY: an internal node, with no pad.
        unsafe { AnyAdcPin::unowned(channel, side) }
    }

    /// `OPAMPx_OBS` (`Vpref`) as an ADC0 channel.
    pub fn obs_adc0(&self) -> Peri<'_, AnyAdcPin<ADC0>> {
        let (channel, side) = T::OBS;
        // SAFETY: an internal node, with no pad.
        unsafe { AnyAdcPin::unowned(channel, side) }
    }

    /// `OPAMPx_OBS` (`Vpref`) as an ADC1 channel.
    pub fn obs_adc1(&self) -> Peri<'_, AnyAdcPin<ADC1>> {
        let (channel, side) = T::OBS;
        // SAFETY: an internal node, with no pad.
        unsafe { AnyAdcPin::unowned(channel, side) }
    }

    /// `OPAMPx_INT` (`Vsw1`) as positive input 5 of the comparator with the
    /// same index.
    pub fn cmp_input(&self) -> crate::cmp::OpampInput<'_, T> {
        crate::cmp::OpampInput::new()
    }

    /// Which positive input is connected (`INPF`).
    pub fn connected_input(&self) -> Input {
        if T::regs().opamp_ctr().read().inpf() {
            Input::Inp1
        } else {
            Input::Inp0
        }
    }
}

impl<'d> Opamp<'d, crate::peripherals::OPAMP2> {
    /// `OPAMP2_INT` (`Vsw1`) as an ADC0 channel (3B).
    pub fn int_adc0(&self) -> Peri<'_, AnyAdcPin<ADC0>> {
        // SAFETY: an internal node, with no pad.
        unsafe { AnyAdcPin::unowned(3, Side::B) }
    }
}

impl<'d, T: Instance> Drop for Opamp<'d, T> {
    fn drop(&mut self) {
        T::regs().opamp_ctr().write_value(OpampCtr(0));
        pac::SPC0.active_cfg1().modify(|w| w.0 &= !T::SPC_ENABLE);
        for pin in self.pins.iter() {
            pin.set_as_disabled();
        }
        // SAFETY: the instance is owned by this driver.
        let _ = unsafe { T::disable() };
    }
}

/// A positive input of the amplifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Input {
    /// INP0.
    Inp0,
    /// INP1.
    Inp1,
}

pub(crate) mod sealed {
    pub trait SealedInstance {
        fn regs() -> crate::pac::opamp::Opamp;
        /// `SPC ACTIVE_CFG1[SOC_CNTRL]` bit that powers the amplifier
        /// (RM 37.1.6).
        const SPC_ENABLE: u32;
        /// The ADC0 channel that converts the OUT pad.
        const OUT_ADC0: (u8, crate::adc::Side);
        /// The ADC1 channel that converts `OPAMPx_INT`.
        const INT_ADC1: (u8, crate::adc::Side);
        /// The channel, on either ADC, that converts `OPAMPx_OBS`.
        const OBS: (u8, crate::adc::Side);
    }

    pub trait SealedPositivePin<T> {
        fn input(&self) -> super::Input;
    }
    pub trait SealedOutPin<T> {}
}

/// An OPAMP instance.
#[allow(private_bounds)]
pub trait Instance: sealed::SealedInstance + PeripheralType + Gate {}

/// A positive input pad (INP0 or INP1) of OPAMP `T`.
#[allow(private_bounds)]
pub trait PositivePin<T: Instance>: sealed::SealedPositivePin<T> + GpioPin + PeripheralType {}

/// The INP0 pad of OPAMP `T`.
pub trait Inp0Pin<T: Instance>: PositivePin<T> {}

/// The INP1 pad of OPAMP `T`.
pub trait Inp1Pin<T: Instance>: PositivePin<T> {}

/// The OUT pad of OPAMP `T`.
#[allow(private_bounds)]
pub trait OutPin<T: Instance>: sealed::SealedOutPin<T> + GpioPin + PeripheralType {}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_opamp_instance {
    ($n:literal) => {
        ::pastey::paste! {
            impl $crate::opamp::sealed::SealedInstance for $crate::peripherals::[<OPAMP $n>] {
                fn regs() -> $crate::pac::opamp::Opamp {
                    $crate::pac::[<OPAMP $n>]
                }
                const SPC_ENABLE: u32 = 1 << (8 + $n);
                const OUT_ADC0: (u8, $crate::adc::Side) = $crate::opamp::channels($n).0;
                const INT_ADC1: (u8, $crate::adc::Side) = $crate::opamp::channels($n).1;
                const OBS: (u8, $crate::adc::Side) = $crate::opamp::channels($n).2;
            }
            impl $crate::opamp::Instance for $crate::peripherals::[<OPAMP $n>] {}
        }
    };
}

/// ADC channels for OPAMP `n`'s OUT pad on ADC0, its `INT` node on ADC1 and
/// its `OBS` node on either ADC (RM Table 358).
#[doc(hidden)]
pub const fn channels(n: u8) -> ((u8, Side), (u8, Side), (u8, Side)) {
    match n {
        0 => ((1, Side::A), (1, Side::A), (24, Side::B)),
        1 => ((1, Side::B), (1, Side::B), (24, Side::A)),
        _ => ((2, Side::A), (2, Side::A), (25, Side::B)),
    }
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_opamp_pin {
    ($pin:ident, $peri:ident, INP0) => {
        $crate::impl_opamp_pin!(@positive $pin, $peri, Inp0, Inp0Pin);
    };
    ($pin:ident, $peri:ident, INP1) => {
        $crate::impl_opamp_pin!(@positive $pin, $peri, Inp1, Inp1Pin);
    };
    ($pin:ident, $peri:ident, OUT) => {
        impl $crate::opamp::sealed::SealedOutPin<$crate::peripherals::$peri> for $crate::peripherals::$pin {}
        impl $crate::opamp::OutPin<$crate::peripherals::$peri> for $crate::peripherals::$pin {}
    };
    (@positive $pin:ident, $peri:ident, $input:ident, $trait:ident) => {
        impl $crate::opamp::sealed::SealedPositivePin<$crate::peripherals::$peri> for $crate::peripherals::$pin {
            fn input(&self) -> $crate::opamp::Input {
                $crate::opamp::Input::$input
            }
        }
        impl $crate::opamp::PositivePin<$crate::peripherals::$peri> for $crate::peripherals::$pin {}
        impl $crate::opamp::$trait<$crate::peripherals::$peri> for $crate::peripherals::$pin {}
    };
}
