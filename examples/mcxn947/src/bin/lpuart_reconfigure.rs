//! Runtime baud-rate and parity changes on the FRDM-MCXN947.
//!
//! LPUART2 runs in internal loopback (`CTRL[LOOPS]`), so no wiring is needed.
//! The test switches between 115200 8N1 and 921600 8O1, checks that a block
//! of bytes comes back intact after each switch, and times the block: the
//! line time is 10 bits per byte at 8N1 and 11 at 8O1.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, with_timeout};
use hal::lpuart::{BufferedInterruptHandler, Config, Lpuart};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM2 => BufferedInterruptHandler<peripherals::LPUART2>;
});

const LEN: usize = 100;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Send `LEN` bytes and read them back. Returns whether they matched and the
/// time from the first byte queued to the last one received, in microseconds.
async fn round_trip(uart: &mut Lpuart<'_, hal::lpuart::Buffered>, seed: u8) -> (bool, u64) {
    let mut tx = [0u8; LEN];
    for (i, b) in tx.iter_mut().enumerate() {
        *b = seed.wrapping_add(i as u8);
    }
    let mut rx = [0u8; LEN];
    let start = Instant::now();
    let (tx_half, rx_half) = uart.split_ref();
    let read = async {
        let mut n = 0;
        while n < LEN {
            n += rx_half.read(&mut rx[n..]).await.unwrap();
        }
    };
    let write = async {
        embedded_io_async::Write::write_all(tx_half, &tx).await.unwrap();
        tx_half.flush().await.unwrap();
    };
    let done = with_timeout(Duration::from_millis(100), embassy_futures::join::join(read, write)).await;
    let micros = start.elapsed().as_micros();
    (done.is_ok() && rx == tx, micros)
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    let config = Config {
        baudrate_bps: 115_200,
        ..Default::default()
    };
    let mut tx_buf = [0u8; 256];
    let mut rx_buf = [0u8; 256];
    // LPUART2 on FC2_P1/FC2_P0: TXD P4_1 (J8[3]), RXD P4_0 (J8[4]).
    let mut uart = Lpuart::new_buffered(p.LPUART2, p.P4_1, p.P4_0, Irqs, &mut tx_buf, &mut rx_buf, config).unwrap();
    hal::pac::LPUART2.ctrl().modify(|w| w.set_loops(true));

    let (mut pass, mut fail) = (0, 0);

    // (baud, parity, bits per character)
    let steps = [
        (115_200u32, None, 10u64),
        (921_600, Some(true), 11),
        (115_200, None, 10),
        (921_600, Some(false), 11),
    ];
    for (i, &(baud, parity, bits)) in steps.iter().enumerate() {
        if i > 0 {
            uart.set_baudrate(baud).unwrap();
            uart.set_parity(parity).unwrap();
        }
        let ctrl = hal::pac::LPUART2.ctrl().read();
        let (ok, micros) = round_trip(&mut uart, i as u8 * 37).await;
        // The block's line time, allowing for the FIFO's first byte and the
        // interrupt latency on either end.
        let expect = LEN as u64 * bits * 1_000_000 / u64::from(baud);
        defmt::info!(
            "{} baud, PE={} PT={} M={}: {} us for {} bytes (line time {} us)",
            baud,
            ctrl.pe(),
            ctrl.pt(),
            ctrl.m(),
            micros,
            LEN,
            expect
        );
        check(ok, "bytes intact after reconfiguration", &mut pass, &mut fail);
        check(
            ctrl.pe() == parity.is_some() && ctrl.pt() == parity.unwrap_or(false) && ctrl.m() == parity.is_some(),
            "CTRL parity bits",
            &mut pass,
            &mut fail,
        );
        check(
            micros >= expect && micros <= expect + expect / 10 + 200,
            "block time matches the frame format",
            &mut pass,
            &mut fail,
        );
    }

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
