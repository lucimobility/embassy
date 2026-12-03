//! Trimming FIRC against the 32.768 kHz crystal on the FRDM-MCXN947.
//!
//! The CPU runs from FIRC at 48 MHz while `Freqme::trim_firc` adjusts
//! `FIRCTRIM[TRIMFINE]`. After the trim FIRC must be within 0.1% of 48 MHz
//! and no further off than before, and a separate measurement of the system
//! clock against OSC32K over one second must agree with it.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clocks::config::{MainClock, Osc32k, Osc32kCap, Osc32kGain};
use hal::freqme::{ClockSource, Config, Freqme, ReferenceScale};
use panic_probe as _;

fn ppm(hz: u32) -> i64 {
    (i64::from(hz) - 48_000_000) * 1_000_000 / 48_000_000
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Firc48m;
    config.clock_cfg.osc32k = Some(Osc32k::new(Osc32kCap::from_pf(12).unwrap(), Osc32kGain::EsrRange1));
    let p = hal::init(config);

    let mut freqme = Freqme::new_blocking(p.FREQME0, Config::default()).unwrap();
    let trim = freqme.trim_firc().unwrap();
    defmt::info!(
        "FIRC {} Hz ({} ppm) with TRIMFINE {}, trimmed to {} Hz ({} ppm) with TRIMFINE {}",
        trim.before_hz,
        ppm(trim.before_hz),
        trim.factory_fine,
        trim.after_hz,
        ppm(trim.after_hz),
        trim.fine
    );

    let mut c = Config::default();
    c.reference = ClockSource::Osc32k;
    c.target = ClockSource::SystemClk;
    c.reference_scale = ReferenceScale::new(15).unwrap();
    embassy_embedded_hal::SetConfig::set_config(&mut freqme, &c).unwrap();
    let system = freqme.blocking_measure().unwrap().frequency_hz().unwrap();
    defmt::info!("system clock over 1 s: {} Hz ({} ppm)", system, ppm(system));

    let checks = [
        ppm(trim.after_hz).abs() <= 1_000,
        ppm(trim.after_hz).abs() <= ppm(trim.before_hz).abs(),
        system.abs_diff(trim.after_hz) <= 48_000_000 / 10_000,
    ];
    let pass = checks.iter().filter(|&&c| c).count();
    defmt::info!("DONE pass={} fail={}", pass, checks.len() - pass);
}
