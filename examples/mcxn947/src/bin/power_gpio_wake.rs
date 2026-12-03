//! A GPIO edge waking the FRDM-MCXN947 from Deep Sleep.
//!
//! P1_8 is the MCU-Link virtual COM port's RXD, idle high: each byte the
//! host sends starts with a falling edge. As an async GPIO input it waits
//! for that edge with the chip in Deep Sleep (no driver holds a wake guard),
//! three times. The CPU runs from FIRC at 48 MHz at 1.0 V.
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-ostimer,executor-platform --bin power_gpio_wake
//! ```
//!
//! then, once the probe has lost the chip, send three bytes, a second or
//! more apart, to the board's serial port. Attach again to read, for each
//! edge, whether the chip was in Deep Sleep while it waited
//! (`SPC SC[SPC_LP_REQ]`).

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Timer, with_timeout};
use hal::clocks::config::{CoreSleep, MainClock};
use hal::gpio::{Input, InterruptHandler, Pull};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    GPIO10 => InterruptHandler<peripherals::GPIO1>;
});

const EDGES: usize = 3;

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

    let mut rx = Input::new_async(p.P1_8, Irqs, Pull::Up);
    let mut results = [(false, false); EDGES];
    for r in results.iter_mut() {
        hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
        let got = with_timeout(Duration::from_secs(60), rx.wait_for_falling_edge()).await;
        let slept = hal::pac::SPC0.sc().read().0 & (1 << 1) != 0;
        *r = (got.is_ok(), slept);
        // Let the rest of the byte pass.
        Timer::after_millis(5).await;
    }

    // Busy-wait from here so a probe can attach.
    loop {
        let mut pass = 0;
        for (i, (got, slept)) in results.iter().enumerate() {
            defmt::info!("edge {}: seen {}, slept {}", i, got, slept);
            if *got && *slept {
                pass += 1;
            }
        }
        defmt::info!("DONE pass={} fail={}", pass, EDGES - pass);
        embassy_time::block_for(Duration::from_secs(1));
    }
}
