//! FREQME0 on the FRDM-MCXN947 with an input the HAL did not start.
//!
//! The HAL starts only the 24 MHz crystal (`clk_in`). OSC32K is started
//! through its VBAT registers, as a tool sweeping its gain and load
//! capacitance would, so the HAL's clock tree does not know it runs:
//!
//! - without frequencies in the configuration, FREQME refuses OSC32K with
//!   `SourceDisabled`;
//! - with `target_hz`, it measures OSC32K over 2^26 `clk_in` cycles, within
//!   200 ppm of 32.768 kHz;
//! - with `reference_hz`, OSC32K as the reference measures `clk_in` within
//!   200 ppm of 24 MHz.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clocks::ClockError;
use hal::clocks::config::{MainClock, Sosc};
use hal::freqme::{ClockSource, Config, Error, Freqme, ReferenceScale};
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

/// Start OSC32K in normal mode with 12 pF on each pin and ESR range 1, and
/// gate its output to every domain. VBAT keeps it running across resets.
fn start_osc32k() {
    let vbat = hal::pac::VBAT0;
    // OSC_EN, COARSE_AMP_GAIN = 1, CAP_SEL_EN, EXTAL_CAP_SEL and
    // XTAL_CAP_SEL = 6 (12 pF).
    let wanted: u32 = 1 | (1 << 2) | (1 << 7) | (6 << 8) | (6 << 12);
    if vbat.oscctla().read().0 & 1 == 0 {
        // Each VBAT control register has a complement register B.
        vbat.oscctla().write(|w| w.0 = wanted);
        vbat.oscctlb().write(|w| w.0 = !wanted);
    }
    while !vbat.statusa().read().osc_rdy() {}
    vbat.oscclke().modify(|w| w.set_clke(0xf));
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut hal_config = hal::config::Config::default();
    hal_config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    hal_config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    let mut p = hal::init(hal_config);
    let (mut pass, mut fail) = (0, 0);

    let refused = Freqme::new_blocking(
        p.FREQME0.reborrow(),
        config(ClockSource::ClkIn, ClockSource::Osc32k, 26),
    );
    check(
        matches!(refused, Err(Error::ClockSetup(ClockError::SourceDisabled))),
        "OSC32K refused without a frequency",
        &mut pass,
        &mut fail,
    );
    drop(refused);

    start_osc32k();

    let mut c = config(ClockSource::ClkIn, ClockSource::Osc32k, 26);
    c.target_hz = Some(32_768);
    let mut freqme = Freqme::new_blocking(p.FREQME0.reborrow(), c).unwrap();
    let m = freqme.blocking_measure().unwrap();
    let hz = m.frequency_hz().unwrap();
    defmt::info!("OSC32K as the target: {} counts, {} Hz", m.raw_count(), hz);
    check(
        hz.abs_diff(32_768) <= 7,
        "OSC32K as the target within 200 ppm",
        &mut pass,
        &mut fail,
    );
    drop(freqme);

    let mut c = config(ClockSource::Osc32k, ClockSource::ClkIn, 15);
    c.reference_hz = Some(32_768);
    let mut freqme = Freqme::new_blocking(p.FREQME0.reborrow(), c).unwrap();
    let hz = freqme.blocking_measure().unwrap().frequency_hz().unwrap();
    defmt::info!("clk_in against OSC32K: {} Hz", hz);
    check(
        hz.abs_diff(24_000_000) <= 4_800,
        "clk_in against OSC32K within 200 ppm",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
