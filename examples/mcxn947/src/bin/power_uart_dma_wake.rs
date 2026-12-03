//! An LPUART DMA receiver that lets the FRDM-MCXN947 sleep and wakes it.
//!
//! As `power_uart_wake`, with LPUART4 in DMA mode: each message is one
//! `read_until_idle` (the DMA transfer ends after four idle characters).
//! LPUART4 runs from FRO12M with `power: PoweredClock::AlwaysEnabled`, so the
//! chip enters Deep Sleep while the read waits, and the DMA moves the bytes
//! as they arrive. The CPU runs from FIRC at 48 MHz at 1.0 V.
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-ostimer,executor-platform --bin power_uart_dma_wake
//! ```
//!
//! then, once the probe has lost the chip, send five 32-byte messages, a
//! second or more apart, to the board's serial port at 921600 8N1. Each one
//! is echoed back. Attach again to read, for each message, whether the chip
//! had been in Deep Sleep while waiting (`SPC SC[SPC_LP_REQ]`) and whether
//! all 32 bytes arrived intact in one read.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, with_timeout};
use hal::clocks::PoweredClock;
use hal::clocks::config::{CoreSleep, MainClock};
use hal::lpuart::{Config, Lpuart};
use hal::pac::lpuart::Idlecfg;
use panic_probe as _;

const MESSAGES: usize = 5;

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
        baudrate_bps: 921_600,
        power: PoweredClock::AlwaysEnabled,
        rx_idle_config: Idlecfg::Idle4,
        rx_idle_type: true,
        ..Default::default()
    };
    let mut uart = Lpuart::new_async_with_dma(p.LPUART4, p.P1_9, p.P1_8, p.DMA0_CH0, p.DMA0_CH1, config).unwrap();
    let (tx, rx) = uart.split_ref();

    let mut results = [(false, 0usize, [0u8; 32], 0u32); MESSAGES];
    for r in results.iter_mut() {
        hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
        let mut msg = [0u8; 32];
        let mut n = 0;
        let mut errors = 0;
        let got = with_timeout(Duration::from_secs(60), async {
            match rx.read_until_idle(&mut msg).await {
                Ok(k) => n = k,
                Err(_) => errors += 1,
            }
        })
        .await;
        let slept = hal::pac::SPC0.sc().read().0 & (1 << 1) != 0;
        *r = (slept, if got.is_ok() { n } else { 0 }, msg, errors);
        tx.write(&msg[..n]).await.unwrap();
    }

    // Busy-wait from here so a probe can attach.
    loop {
        let mut pass = 0;
        for (i, (slept, n, msg, errors)) in results.iter().enumerate() {
            defmt::info!(
                "message {}: slept {}, {} bytes {=[u8]:a}, {} receive errors",
                i,
                slept,
                n,
                &msg[..*n],
                errors
            );
            if *slept && *n == 32 && *errors == 0 {
                pass += 1;
            }
        }
        defmt::info!("DONE pass={} fail={}", pass, MESSAGES - pass);
        embassy_time::block_for(Duration::from_secs(1));
    }
}
