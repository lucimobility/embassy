//! FREQME0 on the FRDM-MCXN947: the 24 MHz crystal (`clk_in`) as the
//! reference for the other clocks.
//!
//! - The CPU clock is PLL0 from the same crystal at 150 MHz, so a window of
//!   2^20 `clk_in` cycles spans exactly 6 553 600 of its cycles. RESULT
//!   reads one or two counts less; `frequency_hz` adds one back, so it must
//!   be within one count (23 Hz) of 150 MHz.
//! - FRO12M must be within 1% of 12 MHz.
//! - OSC32K as the reference measures `clk_in` to a fraction of a ppm, which
//!   predicts OSC32K's count as the target over 2^26 `clk_in` cycles; that
//!   count, plus the one `frequency_hz` adds, must be within one count of
//!   the prediction.
//!   OSC32K must be within
//!   200 ppm of 32.768 kHz.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clocks::config::{MainClock, Osc32k, Osc32kCap, Osc32kGain, Sosc};
use hal::freqme::{ClockSource, Config, Freqme, ReferenceScale};
use panic_probe as _;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

fn config(reference: ClockSource, target: ClockSource, exponent: u8) -> Config {
    let mut c = Config::default();
    c.reference = reference;
    c.target = target;
    c.reference_scale = ReferenceScale::new(exponent).unwrap();
    c
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut hal_config = hal::config::Config::default();
    hal_config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    hal_config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    hal_config.clock_cfg.osc32k = Some(Osc32k::new(Osc32kCap::from_pf(12).unwrap(), Osc32kGain::EsrRange1));
    let mut p = hal::init(hal_config);
    let (mut pass, mut fail) = (0, 0);

    let mut freqme = Freqme::new_blocking(
        p.FREQME0.reborrow(),
        config(ClockSource::ClkIn, ClockSource::SystemClk, 20),
    )
    .unwrap();
    let m = freqme.blocking_measure().unwrap();
    defmt::info!("150 MHz CPU clock over 2^20 clk_in cycles: {} counts", m.raw_count());
    check(
        (6_553_598..=6_553_599).contains(&m.raw_count()),
        "RESULT is the exact clock ratio less one or two",
        &mut pass,
        &mut fail,
    );
    check(
        m.frequency_hz().is_ok_and(|hz| hz.abs_diff(150_000_000) <= 23),
        "frequency_hz gives 150 MHz",
        &mut pass,
        &mut fail,
    );

    embassy_embedded_hal::SetConfig::set_config(&mut freqme, &config(ClockSource::ClkIn, ClockSource::Fro12m, 20))
        .unwrap();
    let hz = freqme.blocking_measure().unwrap().frequency_hz().unwrap();
    defmt::info!("FRO12M: {} Hz", hz);
    check(
        hz.abs_diff(12_000_000) < 120_000,
        "FRO12M within 1%",
        &mut pass,
        &mut fail,
    );

    // 2^15 cycles of 32.768 kHz is 1 s, about 24 000 000 counts of clk_in.
    embassy_embedded_hal::SetConfig::set_config(&mut freqme, &config(ClockSource::Osc32k, ClockSource::ClkIn, 15))
        .unwrap();
    let as_reference = freqme.blocking_measure().unwrap().raw_count();
    let osc_hz = 24e6 * (1u64 << 15) as f64 / as_reference as f64;
    let ppm = (osc_hz / 32_768.0 - 1.0) * 1e6;
    // 2^26 cycles of 24 MHz is 2.8 s, about 91 600 counts of 32.768 kHz.
    let predicted = (1u64 << 41) as f64 / as_reference as f64;
    embassy_embedded_hal::SetConfig::set_config(&mut freqme, &config(ClockSource::ClkIn, ClockSource::Osc32k, 26))
        .unwrap();
    let as_target = freqme.blocking_measure().unwrap().raw_count() + 1;
    defmt::info!(
        "OSC32K: {} Hz ({} ppm); as the target {} counts, predicted {}",
        osc_hz,
        ppm,
        as_target,
        predicted
    );
    check(
        (predicted - as_target as f64).abs() < 1.0,
        "OSC32K as the target is within a count of the prediction",
        &mut pass,
        &mut fail,
    );
    check(ppm.abs() < 200.0, "OSC32K within 200 ppm", &mut pass, &mut fail);

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
