//! The LPTMR time driver on the FRDM-MCXN947. Build it with
//! `--no-default-features --features time-lptmr,default-executor`.
//!
//! The CPU runs at 150 MHz from PLL0 on the 24 MHz crystal, so the DWT cycle
//! counter is a crystal-accurate reference. With OSC32K started, the driver
//! counts the 32.768 kHz crystal:
//!
//! - `Instant` keeps crystal time, within 200 ppm.
//! - Timers of 100 µs to 500 ms fire no earlier than their deadline (in
//!   driver time) and within four 31 µs ticks after it.
//! - Eight concurrent timers fire in deadline order.

#![no_std]
#![no_main]

use core::cell::RefCell;

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join_array;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer};
use hal::clocks::config::{MainClock, Osc32k, Osc32kCap, Osc32kGain, Sosc};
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

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    config.clock_cfg.osc32k = Some(Osc32k::new(Osc32kCap::from_pf(12).unwrap(), Osc32kGain::EsrRange1));
    let _p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    // 20 s of driver time is 3e9 cycles, so time a 10 s span (1.5e9 cycles,
    // inside the 32-bit DWT range).
    let t0 = Instant::now();
    let c0 = DWT::cycle_count();
    Timer::after_secs(10).await;
    let driver_s = t0.elapsed().as_micros() as f64 / 1e6;
    let cpu_s = DWT::cycle_count().wrapping_sub(c0) as f64 / CPU_HZ;
    let ppm = (driver_s / cpu_s - 1.0) * 1e6;
    defmt::info!("10 s of driver time took {} s of CPU time ({} ppm)", cpu_s, ppm);
    check(ppm.abs() < 200.0, "Instant keeps crystal time", &mut pass, &mut fail);

    let mut late_ok = true;
    for us in [100u64, 250, 1_000, 3_333, 10_000, 100_000, 500_000] {
        let start = Instant::now();
        let deadline = start + Duration::from_micros(us);
        Timer::at(deadline).await;
        let woke = Instant::now();
        let late = woke.as_micros() as i64 - deadline.as_micros() as i64;
        defmt::info!("{} us timer: woke {} us after its deadline", us, late);
        late_ok &= (0..=122).contains(&late);
    }
    check(
        late_ok,
        "timers fire within four ticks after their deadline",
        &mut pass,
        &mut fail,
    );

    let order = RefCell::new([0u8; 8]);
    let next = RefCell::new(0usize);
    let start = Instant::now();
    let delays = [7u64, 3, 5, 1, 8, 2, 6, 4];
    let futures = delays.map(|d| {
        let order = &order;
        let next = &next;
        async move {
            Timer::at(start + Duration::from_millis(d * 3)).await;
            let mut n = next.borrow_mut();
            order.borrow_mut()[*n] = d as u8;
            *n += 1;
        }
    });
    join_array(futures).await;
    let order = order.into_inner();
    defmt::info!("concurrent timers fired in order {}", order);
    check(
        order == [1, 2, 3, 4, 5, 6, 7, 8],
        "concurrent timers fire in deadline order",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
