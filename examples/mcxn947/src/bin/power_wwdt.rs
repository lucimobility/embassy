//! WWDT0 across Deep Sleep on the FRDM-MCXN947.
//!
//! WWDT0 counts `clk_1m`, which comes from FRO12M. In interrupt mode with a
//! 500 ms timeout it is started and not fed while the chip sleeps for 1 s.
//! The test reports whether the timeout came during the sleep (the watchdog
//! kept counting) and how much time it had left afterwards (if it paused).
//!
//! With the OSTIMER time driver FRO12M runs in Deep Sleep; with the LPTMR
//! time driver it stops. Run both:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-ostimer,executor-platform --bin power_wwdt
//! cargo run --release --no-default-features --features time-lptmr,executor-platform --bin power_wwdt
//! ```
//!
//! The probe loses the chip at the first Deep Sleep; attach again to read the
//! result.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer};
use hal::clocks::config::{CoreSleep, MainClock};
use hal::wwdt::{Config, InterruptHandler, TimeoutAction, Watchdog};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    WWDT0 => InterruptHandler<peripherals::WWDT0>;
});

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

    let config = Config {
        timeout: Duration::from_millis(500),
        warning: None,
        window: None,
        action: TimeoutAction::Interrupt,
        clock: Default::default(),
    };
    let mut wd = Watchdog::new(p.WWDT0, Irqs, config).unwrap();
    hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
    wd.start();
    let t0 = Instant::now();
    let r = select(wd.wait_event(), Timer::after_secs(1)).await;
    let elapsed = t0.elapsed().as_millis();
    let slept = hal::pac::SPC0.sc().read().0 & (1 << 1) != 0;
    let fired = matches!(r, Either::First(_));
    let left = wd.time_left().as_millis();

    loop {
        if fired {
            defmt::info!(
                "WWDT0 kept counting in Deep Sleep: timeout after {} ms (deep sleep {})",
                elapsed,
                slept
            );
        } else {
            defmt::info!(
                "WWDT0 paused in Deep Sleep: no timeout in 1 s, {} ms left (deep sleep {})",
                left,
                slept
            );
        }
        embassy_time::block_for(Duration::from_secs(1));
    }
}
