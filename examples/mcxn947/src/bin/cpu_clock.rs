//! Runs CPU0 from PLL0 at 150 MHz and checks the rate against the OSTIMER.
//!
//! The DWT cycle counter counts CPU cycles while the 1 MHz OSTIMER, clocked
//! from FRO12 independently of `main_clk`, times the interval. The measured
//! rate should be within FRO12's tolerance of 150 MHz.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant};
use hal::clocks::config::MainClock;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Pll0At150m;
    let _p = hal::init(config);

    let clocks = hal::clocks::with_clocks(|c| *c).unwrap();
    defmt::info!(
        "main_clk {} Hz, system_clk {} Hz, slow_clk {} Hz, core voltage {}",
        clocks.main_clk.frequency,
        clocks.cpu_system_clk.frequency,
        clocks.slow_clk.frequency,
        clocks.core_voltage
    );

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    for _ in 0..3 {
        let start = Instant::now();
        let cycles_start = DWT::cycle_count();
        while start.elapsed() < Duration::from_millis(500) {}
        let cycles = DWT::cycle_count().wrapping_sub(cycles_start);
        let micros = start.elapsed().as_micros();
        let hz = u64::from(cycles) * 1_000_000 / micros;
        defmt::info!("measured CPU clock: {} Hz over {} us", hz, micros);
    }
}
