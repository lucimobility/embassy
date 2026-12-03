//! LPSPI and Deep Sleep on the FRDM-MCXN947.
//!
//! LPSPI1 (SCK P0_25, SDI P0_26, SDO P0_24) with SDO jumpered to SDI. The
//! controller holds a wake guard only while an async operation runs, so:
//!
//! - with the driver idle, a 100 ms timer enters Deep Sleep;
//! - a 512-byte transfer at 100 kHz (about 41 ms) does not, and the data
//!   comes back intact through the jumper;
//! - Deep Sleep resumes afterwards with the driver still alive.
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-ostimer,executor-platform --bin power_spi
//! ```
//!
//! The probe loses the chip at the first Deep Sleep; attach again to read the
//! result.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Timer};
use hal::bind_interrupts;
use hal::clocks::config::{CoreSleep, MainClock};
use hal::peripherals::LPSPI1;
use hal::spi::controller::{self, InterruptHandler, Spi};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM1 => InterruptHandler<LPSPI1>;
});

fn clear_lp_flag() {
    hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
}

fn lp_flag() -> bool {
    hal::pac::SPC0.sc().read().0 & (1 << 1) != 0
}

#[cfg_attr(
    feature = "executor-platform",
    embassy_executor::main(executor = "embassy_mcxa::executor::Executor", entry = "cortex_m_rt::entry")
)]
#[cfg_attr(not(feature = "executor-platform"), embassy_executor::main)]
async fn main(_spawner: Spawner) {
    defmt::info!("starting in 3 s");
    cortex_m::asm::delay(36_000_000);

    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Firc48m;
    config.clock_cfg.core_sleep = CoreSleep::DeepSleep;
    let p = hal::init(config);

    let mut config = controller::Config::default();
    config.frequency = 100_000;
    let mut spi = Spi::new_async(p.LPSPI1, p.P0_25, p.P0_26, p.P0_24, Irqs, config).unwrap();

    clear_lp_flag();
    Timer::after_millis(100).await;
    let idle_slept = lp_flag();

    let mut tx = [0u8; 512];
    for (i, b) in tx.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(13).wrapping_add(5);
    }
    let mut rx = [0u8; 512];
    clear_lp_flag();
    let ok = spi.async_transfer(&mut rx, &tx).await.is_ok() && rx == tx;
    let busy_slept = lp_flag();

    clear_lp_flag();
    Timer::after_millis(100).await;
    let after_slept = lp_flag();

    let checks = [idle_slept, !busy_slept, ok, after_slept];
    let pass = checks.iter().filter(|&&c| c).count();
    loop {
        defmt::info!(
            "idle driver: deep sleep {}; during transfer: deep sleep {}, data intact {}; afterwards: deep sleep {}",
            idle_slept,
            busy_slept,
            ok,
            after_slept
        );
        defmt::info!("DONE pass={} fail={}", pass, checks.len() - pass);
        embassy_time::block_for(Duration::from_secs(1));
    }
}
