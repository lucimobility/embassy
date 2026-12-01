//! Single-wire half-duplex LPUART on the FRDM-MCXN947.
//!
//! Wiring: one jumper between Arduino header J2 pin 20 (P4_1, LPUART2 TXD)
//! and J2 pin 15 (P1_1, LPUART3 TXD). Both LPUARTs run in single-wire mode
//! on their TXD pad: LPUART2 buffered, LPUART3 blocking. The pins are clear
//! of LPSPI1 (P0_24 to P0_27), so the SPI loopback jumper can stay fitted.
//!
//! The test sends a block each way, checks that neither side receives its
//! own transmission and that both release the line afterwards, then repeats
//! at 921600 8O1.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Timer, with_timeout};
use hal::lpuart::{Blocking, Buffered, BufferedInterruptHandler, Config, Lpuart};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM2 => BufferedInterruptHandler<peripherals::LPUART2>;
});

const LEN: usize = 24;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

fn pattern(seed: u8) -> [u8; LEN] {
    let mut b = [0u8; LEN];
    for (i, x) in b.iter_mut().enumerate() {
        *x = seed.wrapping_mul(31).wrapping_add(i as u8);
    }
    b
}

/// Whether neither LPUART is driving its TXD pad.
fn lines_released() -> bool {
    !hal::pac::LPUART2.ctrl().read().txdir() && !hal::pac::LPUART3.ctrl().read().txdir()
}

async fn exchange(
    a: &mut Lpuart<'_, Buffered>,
    b: &mut Lpuart<'_, Blocking>,
    seed: u8,
    pass: &mut u32,
    fail: &mut u32,
) {
    // A (buffered) to B (blocking).
    let sent = pattern(seed);
    embedded_io_async::Write::write_all(a, &sent).await.unwrap();
    let mut got = [0u8; LEN];
    if let Err(e) = b.blocking_read(&mut got) {
        defmt::error!("blocking_read: {}", e);
    }
    a.flush().await.unwrap();
    check(got == sent, "buffered to blocking", pass, fail);

    // A did not hear itself.
    Timer::after_millis(2).await;
    let mut echo = [0u8; LEN];
    check(a.try_read(&mut echo) == 0, "buffered side hears no echo", pass, fail);
    check(lines_released(), "both lines released after buffered send", pass, fail);

    // B (blocking) to A (buffered).
    let sent = pattern(seed.wrapping_add(1));
    b.blocking_write(&sent).unwrap();
    let mut got = [0u8; LEN];
    let mut n = 0;
    let read = with_timeout(Duration::from_millis(50), async {
        while n < LEN {
            n += a.read(&mut got[n..]).await.unwrap();
        }
    })
    .await;
    check(read.is_ok() && got == sent, "blocking to buffered", pass, fail);

    // B did not hear itself, and B released the line before
    // blocking_write returned.
    let mut echo = [0u8; 1];
    check(
        matches!(b.read(&mut echo), Err(hal::lpuart::Error::RxFifoEmpty)),
        "blocking side hears no echo",
        pass,
        fail,
    );
    check(lines_released(), "both lines released after blocking send", pass, fail);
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
    let mut tx_buf = [0u8; 64];
    let mut rx_buf = [0u8; 64];
    let mut a = Lpuart::new_buffered_half_duplex(p.LPUART2, p.P4_1, Irqs, &mut tx_buf, &mut rx_buf, config).unwrap();
    let mut b = Lpuart::new_blocking_half_duplex(p.LPUART3, p.P1_1, config).unwrap();

    let (mut pass, mut fail) = (0, 0);
    check(lines_released(), "both lines start released", &mut pass, &mut fail);

    defmt::info!("115200 8N1");
    exchange(&mut a, &mut b, 1, &mut pass, &mut fail).await;

    defmt::info!("921600 8O1");
    a.set_baudrate(921_600).unwrap();
    a.set_parity(Some(true)).unwrap();
    b.set_baudrate(921_600).unwrap();
    b.set_parity(Some(true)).unwrap();
    exchange(&mut a, &mut b, 7, &mut pass, &mut fail).await;

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
