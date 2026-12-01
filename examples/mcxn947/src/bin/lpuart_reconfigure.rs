//! Runtime baud-rate and parity changes on the FRDM-MCXN947.
//!
//! LPUART2 runs in internal loopback (`CTRL[LOOPS]`), so no wiring is needed.
//! The test switches between 115200 8N1 and 921600 8O1, checks that a block
//! of bytes comes back intact after each switch, and times the block: the
//! line time is 10 bits per byte at 8N1 and 11 at 8O1.
//!
//! It then splits the LPUART, changes the rate and parity through each half,
//! rejoins the halves, and checks that a lone byte and a short tail (fewer
//! bytes than the RX watermark needs to raise RDRF) are delivered with no
//! other UART interrupt to drain the FIFO.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, with_timeout};
use hal::lpuart::{Buffered, BufferedInterruptHandler, Config, Lpuart, LpuartRx, LpuartTx};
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
async fn round_trip(
    tx_half: &mut LpuartTx<'_, Buffered>,
    rx_half: &mut LpuartRx<'_, Buffered>,
    seed: u8,
) -> (bool, u64) {
    let mut tx = [0u8; LEN];
    for (i, b) in tx.iter_mut().enumerate() {
        *b = seed.wrapping_add(i as u8);
    }
    let mut rx = [0u8; LEN];
    let start = Instant::now();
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
        let (tx_half, rx_half) = uart.split_ref();
        let (ok, micros) = round_trip(tx_half, rx_half, i as u8 * 37).await;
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

    // Reconfigure through the split halves, then rejoin them.
    let (mut tx, mut rx) = uart.split();
    tx.set_baudrate(921_600).unwrap();
    rx.set_parity(Some(true)).unwrap();
    let ctrl = hal::pac::LPUART2.ctrl().read();
    let (ok, micros) = round_trip(&mut tx, &mut rx, 91).await;
    let expect = LEN as u64 * 11 * 1_000_000 / 921_600;
    defmt::info!("split halves at 921600 8O1: {} us (line time {} us)", micros, expect);
    check(
        ok && ctrl.pe() && ctrl.pt() && micros <= expect + expect / 10 + 200,
        "rate and parity changed through the split halves",
        &mut pass,
        &mut fail,
    );
    let r = Lpuart::join(tx, rx);
    check(r.is_ok(), "halves rejoin", &mut pass, &mut fail);
    let mut uart = r.ok().unwrap();
    uart.set_baudrate(115_200).unwrap();
    uart.set_parity(None).unwrap();

    // A tail shorter than the watermark must arrive without help from
    // another interrupt. The driver's transmitter ends each write with a
    // transmit-complete interrupt, which in loopback fires as the last byte
    // lands and would drain the RX FIFO, so the bytes go straight into DATA.
    let watermark = hal::pac::LPUART2.water().read().rxwater();
    let (_, rx) = uart.split_ref();
    for len in [1usize, 3] {
        let out = [0x5a, 0xc3, 0x0f];
        for &b in &out[..len] {
            hal::pac::LPUART2.data().write(|w| w.0 = b.into());
        }
        let mut got = [0u8; 3];
        let mut n = 0;
        let r = with_timeout(Duration::from_millis(20), async {
            while n < len {
                n += rx.read(&mut got[n..len]).await.unwrap();
            }
        })
        .await;
        defmt::info!("{} byte(s) sent, {} received (RXWATER {})", len, n, watermark);
        check(
            r.is_ok() && got[..len] == out[..len],
            "a tail below the RX watermark is delivered",
            &mut pass,
            &mut fail,
        );
    }

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
