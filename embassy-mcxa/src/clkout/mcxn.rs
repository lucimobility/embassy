//! CLKOUT pseudo-peripheral (MCXN)
//!
//! SYSCON `CLKOUTSEL` picks one of the clock-generation outputs, and
//! `CLKOUTDIV` divides it by 1 to 256 onto the CLKOUT pad (RM 33.3.2), for
//! measuring the clock tree or clocking external logic.

use core::marker::PhantomData;

use embassy_hal_internal::Peri;

pub use crate::clocks::periph_helpers::Div8;
use crate::clocks::{ClockError, ClockPhase, with_clocks};
use crate::gpio::{AnyPin, SealedPin};
use crate::pac;
use crate::peripherals::CLKOUT;

/// `CLKOUTSEL` value that selects no clock.
const SEL_NONE: u8 = 0xF;

/// A clock routed to a CLKOUT pad.
pub struct ClockOut<'a> {
    _p: PhantomData<&'a mut CLKOUT>,
    pin: Peri<'a, AnyPin>,
    freq: u32,
}

/// The clock to output.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ClockOutSel {
    /// `main_clk`, ahead of the AHB divider.
    MainClk,
    /// PLL0's output. Requires a PLL0 main clock profile.
    Pll0Clk,
    /// `clk_in`: the SOSC crystal or external clock. Requires
    /// [`ClocksConfig::sosc`](crate::clocks::config::ClocksConfig::sosc).
    ClkIn,
    /// `fro_hf`: FIRC at 48 MHz.
    FroHf,
    /// FRO 12 MHz.
    Fro12M,
}

impl ClockOutSel {
    fn selector(self) -> u8 {
        match self {
            Self::MainClk => 0,
            Self::Pll0Clk => 1,
            Self::ClkIn => 2,
            Self::FroHf => 3,
            Self::Fro12M => 4,
        }
    }
}

/// CLKOUT configuration.
#[derive(Copy, Clone, Debug)]
pub struct Config {
    /// The clock to output.
    pub sel: ClockOutSel,
    /// `CLKOUTDIV`: divides the selected clock by 1 to 256.
    pub div: Div8,
}

impl<'a> ClockOut<'a> {
    /// Route `cfg.sel`, divided by `cfg.div`, to `pin`.
    ///
    /// Fails with [`ClockError::SourceDisabled`] if the clock is not running,
    /// or [`ClockError::InvalidConfig`] if the divided clock exceeds CLKOUT's
    /// limit for the core voltage (100 MHz overdrive, 64 MHz standard, 32 MHz
    /// mid drive; RM 33.2).
    pub fn new(_peri: Peri<'a, CLKOUT>, pin: Peri<'a, impl ClockOutPin>, cfg: Config) -> Result<Self, ClockError> {
        let (source_hz, fmax) = with_clocks(|c| {
            let hz = match cfg.sel {
                ClockOutSel::MainClk => Some(c.main_clk.frequency),
                ClockOutSel::Pll0Clk => c.pll0_clk.map(|c| c.frequency),
                ClockOutSel::ClkIn => c.clk_in.map(|c| c.frequency),
                ClockOutSel::FroHf => Some(crate::clocks::FIRC_48M_HZ),
                ClockOutSel::Fro12M => Some(12_000_000),
            };
            let fmax = crate::clocks::clkout_max_hz(c.core_voltage);
            hz.map(|hz| (hz, fmax))
        })
        .flatten()
        .ok_or(ClockError::SourceDisabled)?;
        let freq = source_hz / cfg.div.into_divisor();
        if freq > fmax {
            return Err(ClockError::InvalidConfig);
        }

        let syscon = pac::SYSCON0;
        if cfg.sel == ClockOutSel::Fro12M {
            // CLOCK_CTRL[FRO12MHZ_ENA] passes FRO12M to the clock-gen muxes.
            syscon.clock_ctrl().modify(|w| w.set_fro12mhz_ena(true));
        }
        // As NXP's CLOCK_SetClkDiv: select with the divider halted, load the
        // divisor, then release it and wait for it to settle.
        syscon.clkoutdiv().write(|w| {
            w.set_halt(true);
            w.set_reset(true);
            w.set_div(cfg.div.into_bits());
        });
        syscon.clkoutsel().write(|w| w.set_sel(cfg.sel.selector().into()));
        syscon.clkoutdiv().write(|w| w.set_div(cfg.div.into_bits()));
        crate::clocks::wait(ClockPhase::PeripheralGate, || !syscon.clkoutdiv().read().unstab())?;

        pin.mux();
        Ok(Self {
            _p: PhantomData,
            pin: pin.into(),
            freq,
        })
    }

    /// Frequency on the pad, in hertz.
    #[inline]
    pub fn frequency(&self) -> u32 {
        self.freq
    }
}

impl Drop for ClockOut<'_> {
    fn drop(&mut self) {
        self.pin.set_as_disabled();
        let syscon = pac::SYSCON0;
        syscon.clkoutdiv().write(|w| w.set_halt(true));
        syscon.clkoutsel().write(|w| w.set_sel(SEL_NONE.into()));
    }
}

/// A pad that can carry CLKOUT.
#[allow(private_bounds)]
pub trait ClockOutPin: crate::gpio::GpioPin + sealed::ClockOutPin + embassy_hal_internal::PeripheralType {}

pub(crate) mod sealed {
    pub trait ClockOutPin {
        fn mux(&self);
    }
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_clkout_pin {
    ($pin:ident, $mux:ident) => {
        impl $crate::clkout::sealed::ClockOutPin for $crate::peripherals::$pin {
            fn mux(&self) {
                use $crate::gpio::SealedPin;
                self.set_pull($crate::gpio::Pull::Disabled);
                self.set_enable_input_buffer(false);
                self.set_function($crate::gpio::Mux::$mux);
            }
        }
        impl $crate::clkout::ClockOutPin for $crate::peripherals::$pin {}
    };
}
