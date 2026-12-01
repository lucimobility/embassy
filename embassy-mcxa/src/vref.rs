//! Voltage reference (VREF) output, MCXN.
//!
//! VREF0's Buffer21 drives a 1.0 V to 2.1 V reference, in 100 mV steps, onto
//! the dedicated VREFO pad (`ANA_7`). The ADCs can take it as their reference
//! (`CFG[REFSEL]` = `VrefI`) or convert it on channel 7A, and the op amps can
//! take it as their positive reference. The pad needs a 220 nF capacitor to
//! analog ground (RM 45.3.2).
//!
//! The low-power bandgap that biases the op amps is shared: [`Vref`] turns it
//! on if it is off and leaves it on when dropped.

use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use crate::clocks::ClockError;
use crate::pac;
use crate::peripherals::VREF0;

/// VREF error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The output voltage is not a multiple of 100 mV from 1000 to 2100 mV.
    InvalidVoltage,
    /// VREF0's register clock could not be enabled.
    ClockSetup(ClockError),
    /// The bandgap did not report stable (`CSR[VREFST]`).
    Timeout,
}

/// Buffer21's drive (`CSR[HI_PWR_LV]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BufferPower {
    /// Low-power buffer.
    #[default]
    Low,
    /// High-power buffer, for heavier loads on VREFO.
    High,
}

/// VREF output configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Output voltage in millivolts: 1000 to 2100, in steps of 100.
    pub millivolts: u16,
    /// Buffer drive.
    pub power: BufferPower,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            millivolts: 1000,
            power: BufferPower::Low,
        }
    }
}

/// `UTRIM[TRIM2V1]` for `millivolts`.
fn trim2v1(millivolts: u16) -> Result<u8, Error> {
    if !(1000..=2100).contains(&millivolts) || millivolts % 100 != 0 {
        return Err(Error::InvalidVoltage);
    }
    Ok(((millivolts - 1000) / 100) as u8)
}

/// The buffered VREF output.
pub struct Vref<'d> {
    millivolts: u16,
    _p: PhantomData<&'d mut VREF0>,
}

impl<'d> Vref<'d> {
    /// Enable the regulator, chop oscillator and HC bandgap, then Buffer21 at
    /// `config.millivolts`, and wait for the output to settle (about 1 ms).
    ///
    /// The factory fine trim (`UTRIM[VREFTRIM]`) is kept.
    pub fn new(_peri: Peri<'d, VREF0>, config: Config) -> Result<Self, Error> {
        let trim = trim2v1(config.millivolts)?;
        crate::clocks::periph_helpers::enable_vref_bias().map_err(Error::ClockSetup)?;

        let vref = pac::VREF0;
        // RM 45.3.3: regulator, then chop oscillator, then the bandgaps;
        // ICOMPEN with them for the data sheet's accuracy (RM 45.5).
        vref.csr().modify(|w| w.set_regen(true));
        vref.csr().modify(|w| w.set_chopen(true));
        vref.csr().modify(|w| {
            w.set_icompen(true);
            w.set_lpbgen(true);
            w.set_hcbgen(true);
        });
        vref.utrim().modify(|w| w.set_trim2v1(trim));
        vref.csr().modify(|w| {
            w.set_hi_pwr_lv(config.power == BufferPower::High);
            w.set_buf21en(true);
        });

        let cpu_hz = crate::clocks::with_clocks(|c| c.cpu_system_clk.frequency).unwrap_or(150_000_000);
        let mut polls = 100_000u32;
        while !vref.csr().read().vrefst() {
            if polls == 0 {
                return Err(Error::Timeout);
            }
            polls -= 1;
            cortex_m::asm::delay(cpu_hz / 10_000_000);
        }
        // With the chop oscillator the bandgap settles within its startup
        // time rather than by VREFST, and Buffer21 then needs its own
        // startup time; 1 ms covers both.
        cortex_m::asm::delay(cpu_hz / 1_000);

        Ok(Self {
            millivolts: config.millivolts,
            _p: PhantomData,
        })
    }

    /// Change the output voltage. The output takes about Buffer21's startup
    /// time to settle at the new level.
    pub fn set_millivolts(&mut self, millivolts: u16) -> Result<(), Error> {
        let trim = trim2v1(millivolts)?;
        pac::VREF0.utrim().modify(|w| w.set_trim2v1(trim));
        self.millivolts = millivolts;
        Ok(())
    }

    /// The output voltage set, in millivolts.
    pub fn millivolts(&self) -> u16 {
        self.millivolts
    }
}

impl Drop for Vref<'_> {
    fn drop(&mut self) {
        // Leave LPBGEN and its buffer: they bias the op amps.
        pac::VREF0.csr().modify(|w| {
            w.set_buf21en(false);
            w.set_hcbgen(false);
            w.set_icompen(false);
            w.set_chopen(false);
            w.set_regen(false);
        });
    }
}
