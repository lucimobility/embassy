//! CLKOUT on the FRDM-MCXN947's P3_6 (the FlexSPI DQS pad, unused by the
//! flash), with the CPU at 150 MHz from PLL0 on the 24 MHz crystal.
//!
//! Each source, divided to a few hundred kilohertz, is read back through the
//! pad's input buffer and its rising edges timed against the DWT cycle
//! counter; the frequency must match `ClockOut::frequency` within 0.2%
//! (1.5% for FRO12M and FIRC, which are trimmed, not crystal-locked). An
//! undivided PLL0 exceeds CLKOUT's 100 MHz limit and must be refused.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clkout::{ClockOut, ClockOutSel, Config, Div8};
use hal::clocks::ClockError;
use hal::clocks::config::{MainClock, Sosc};
use panic_probe as _;

const CPU_HZ: f64 = 150e6;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// The frequency on P3_6 over 20 ms, from its rising edges, in hertz.
fn p3_6_hz() -> f64 {
    // Read the pad through its input buffer and GPIO3, whose input path
    // (`PIDR`) a dropped `ClockOut` disables along with the pad.
    hal::pac::PORT3.pcr6().modify(|w| w.set_ibe(true));
    hal::pac::GPIO3.pidr().modify(|w| w.set_pid(6, false));
    let read = || hal::pac::GPIO3.pdir().read().0 & (1 << 6) != 0;
    let window = (CPU_HZ * 0.02) as u32;
    let start = DWT::cycle_count();
    let mut last = read();
    let (mut first, mut latest, mut edges) = (None, 0u32, 0u32);
    while DWT::cycle_count().wrapping_sub(start) < window {
        let level = read();
        if level && !last {
            let now = DWT::cycle_count();
            first.get_or_insert(now);
            latest = now;
            edges += 1;
        }
        last = level;
    }
    match first {
        Some(first) if edges > 1 => (edges - 1) as f64 * CPU_HZ / latest.wrapping_sub(first) as f64,
        _ => 0.0,
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    let mut p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    let cases: [(&str, ClockOutSel, u16, u32, f64); 5] = [
        ("main_clk / 250", ClockOutSel::MainClk, 250, 600_000, 0.002),
        ("pll0_clk / 256", ClockOutSel::Pll0Clk, 256, 585_937, 0.002),
        ("clk_in / 240", ClockOutSel::ClkIn, 240, 100_000, 0.002),
        ("fro_hf / 240", ClockOutSel::FroHf, 240, 200_000, 0.015),
        ("fro_12m / 120", ClockOutSel::Fro12M, 120, 100_000, 0.015),
    ];
    for (name, sel, div, want, tolerance) in cases {
        let cfg = Config {
            sel,
            div: Div8::from_divisor(div).unwrap(),
        };
        let clkout = ClockOut::new(p.CLKOUT.reborrow(), p.P3_6.reborrow(), cfg).unwrap();
        let hz = p3_6_hz();
        let error = (hz / clkout.frequency() as f64 - 1.0).abs();
        defmt::info!("{}: {} Hz on P3_6, {} Hz expected", name, hz, clkout.frequency());
        check(
            clkout.frequency() == want && error < tolerance,
            name,
            &mut pass,
            &mut fail,
        );
    }

    let r = ClockOut::new(
        p.CLKOUT.reborrow(),
        p.P3_6.reborrow(),
        Config {
            sel: ClockOutSel::Pll0Clk,
            div: Div8::no_div(),
        },
    );
    check(
        matches!(r, Err(ClockError::InvalidConfig)),
        "150 MHz exceeds CLKOUT's limit",
        &mut pass,
        &mut fail,
    );
    drop(r);
    let hz = p3_6_hz();
    check(hz == 0.0, "dropping ClockOut stops the output", &mut pass, &mut fail);

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
