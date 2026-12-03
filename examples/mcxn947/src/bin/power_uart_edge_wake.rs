//! LPUART receive-edge wake-up from Deep Sleep on the FRDM-MCXN947.
//!
//! LPUART4 on the MCU-Link's virtual COM port (TXD P1_9, RXD P1_8) runs from
//! FRO12M with `wake_on_rx_edge`: FRO12M stops in Deep Sleep (the LPTMR time
//! driver does not need it), the driver holds no wake guard while idle, and
//! the first edge on RXD wakes the chip. Data received until the line is
//! idle for two character times is discarded, and the chip stays awake until
//! the line has been idle for 9216 bit times (10 ms at 921600 baud).
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-lptmr,executor-platform --bin power_uart_edge_wake
//! ```
//!
//! then, once the probe has lost the chip, send five pairs of 32-byte
//! messages at 921600 8N1: a wake-up message, and 3 ms later the message
//! itself, with a second or more between pairs. Each message that arrives is
//! echoed back. The test then prints, over RTT (attach again to read it),
//! for each pair: whether the chip had been in Deep Sleep while waiting
//! (`SPC SC[SPC_LP_REQ]`), the 32 bytes received, and how many wake-ups
//! discarded data. A pair passes when the chip slept, exactly one wake-up
//! discarded data, and the bytes are the second message.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, with_timeout};
use embedded_io_async::Write;
use hal::clocks::config::{CoreSleep, MainClock};
use hal::lpuart::{BufferedInterruptHandler, Config, Lpuart};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM4 => BufferedInterruptHandler<peripherals::LPUART4>;
});

const PAIRS: usize = 5;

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
        wake_on_rx_edge: Some(9216),
        ..Default::default()
    };
    let mut tx_buf = [0u8; 64];
    let mut rx_buf = [0u8; 128];
    let mut uart = Lpuart::new_buffered(p.LPUART4, p.P1_9, p.P1_8, Irqs, &mut tx_buf, &mut rx_buf, config).unwrap();

    let mut results = [(false, 0usize, [0u8; 32], 0u32); PAIRS];
    for r in results.iter_mut() {
        hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
        let drops = uart.wake_drops();
        let mut msg = [0u8; 32];
        let mut n = 0;
        let got = with_timeout(Duration::from_secs(60), async {
            while n < msg.len() {
                if let Ok(k) = uart.read(&mut msg[n..]).await {
                    n += k;
                }
            }
        })
        .await;
        let slept = hal::pac::SPC0.sc().read().0 & (1 << 1) != 0;
        *r = (
            slept,
            if got.is_ok() { n } else { 0 },
            msg,
            uart.wake_drops().wrapping_sub(drops),
        );
        uart.write_all(&msg[..n]).await.unwrap();
        uart.flush().await.unwrap();
    }

    // Busy-wait from here so a probe can attach.
    loop {
        let mut pass = 0;
        for (i, (slept, n, msg, drops)) in results.iter().enumerate() {
            defmt::info!(
                "pair {}: slept {}, {} bytes {=[u8]:a}, {} discarding wake-ups",
                i,
                slept,
                n,
                &msg[..*n],
                drops
            );
            if *slept && *n == 32 && *drops == 1 && msg.starts_with(b"data") {
                pass += 1;
            }
        }
        defmt::info!("DONE pass={} fail={}", pass, PAIRS - pass);
        embassy_time::block_for(Duration::from_secs(1));
    }
}
