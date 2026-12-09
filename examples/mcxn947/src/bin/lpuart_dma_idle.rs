//! Idle-terminated LPUART DMA reception on the FRDM-MCXN947.
//!
//! `read_until_idle` returns one packet per call: the DMA transfer ends early
//! when the line has been idle for `rx_idle_config` characters. LPUART2 runs
//! in internal loopback, so no wiring is needed; the transmitter sends 11-byte
//! frames every 10 ms and the receiver checks each one. A break character
//! (`CTRL[SBK]`), which the receiver takes with a framing error, checks that
//! a packet's receive errors are returned with that packet.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer};
use hal::lpuart::{Config, Dma, Error, Lpuart, LpuartRx, LpuartTx};
use hal::pac::lpuart::Idlecfg;
use panic_probe as _;

const FRAME_LEN: usize = 11;
const FRAMES: u32 = 500;

static mut PASS: u32 = 0;
static mut FAIL: u32 = 0;

fn check(name: &str, ok: bool) {
    if ok {
        unsafe { PASS += 1 };
        defmt::info!("PASS {}", name);
    } else {
        unsafe { FAIL += 1 };
        defmt::error!("FAIL {}", name);
    }
}

fn frame(seq: u32, len: usize) -> [u8; 64] {
    let mut f = [0u8; 64];
    for (i, b) in f[..len].iter_mut().enumerate() {
        *b = (seq as u8).wrapping_mul(31).wrapping_add(i as u8);
    }
    f
}

/// Send `data` after `delay` while a read is armed; return what one read got.
async fn exchange<'a>(
    tx: &mut LpuartTx<'a, Dma<'a>>,
    rx: &mut LpuartRx<'a, Dma<'a>>,
    data: &[u8],
    delay: Duration,
    buf: &mut [u8],
) -> usize {
    let (n, _) = join(rx.read_until_idle(buf), async {
        Timer::after(delay).await;
        tx.write(data).await.unwrap();
    })
    .await;
    n.unwrap()
}

/// Queue a break character after the transmitter's current data.
async fn send_break<'a>(tx: &mut LpuartTx<'a, Dma<'a>>) {
    tx.flush().await.unwrap();
    let regs = hal::pac::LPUART2;
    regs.ctrl().modify(|w| w.set_sbk(true));
    regs.ctrl().modify(|w| w.set_sbk(false));
    // The break and its stop bits, at 115200 baud.
    Timer::after_micros(200).await;
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    let config = Config {
        baudrate_bps: 115_200,
        // Four idle characters end a packet, counted from the stop bit so a
        // trailing 0xFF byte does not count as idle.
        rx_idle_config: Idlecfg::Idle4,
        rx_idle_type: true,
        ..Default::default()
    };
    // LPUART2 on FC2_P1/FC2_P0: TXD P4_1 (J8[3]), RXD P4_0 (J8[4]).
    let mut uart = Lpuart::new_async_with_dma(p.LPUART2, p.P4_1, p.P4_0, p.DMA0_CH0, p.DMA0_CH1, config).unwrap();

    // Internal loopback, then drop anything the unconnected RXD pin clocked in.
    let regs = hal::pac::LPUART2;
    regs.ctrl().modify(|w| w.set_loops(true));
    Timer::after_millis(2).await;
    regs.fifo().modify(|w| w.set_rxflush(true));
    // Clear only the write-1-to-clear flags (LBKDIF, RXEDGIF, IDLE, OR, NF,
    // FE, PF, MA1F, MA2F); STAT also holds configuration bits.
    regs.stat().write(|w| w.0 = 0xc01f_c000);

    // RX FIFO depth: 4 entries on MCXA, 8 on MCXN.
    let rx_fifo = 1usize << regs.param().read().rxfifo();

    let (tx, rx) = uart.split_ref();
    let mut buf = [0u8; 32];

    // 11-byte frames every 10 ms, each read armed ahead of its frame.
    let mut good = 0;
    let mut worst_latency = Duration::from_ticks(0);
    for seq in 0..FRAMES {
        let f = frame(seq, FRAME_LEN);
        let (n, sent_at) = join(rx.read_until_idle(&mut buf), async {
            Timer::after_millis(10).await;
            tx.write(&f[..FRAME_LEN]).await.unwrap();
            Instant::now()
        })
        .await;
        let latency = Instant::now() - sent_at;
        worst_latency = worst_latency.max(latency);
        let n = n.unwrap();
        if n == FRAME_LEN && buf[..n] == f[..FRAME_LEN] {
            good += 1;
        } else {
            defmt::warn!("frame {}: got {} bytes {=[u8]:x}", seq, n, &buf[..n]);
        }
    }
    defmt::info!(
        "{}/{} frames intact, worst TX-done to RX-return {} us",
        good,
        FRAMES,
        worst_latency.as_micros()
    );
    check("11-byte frames every 10 ms", good == FRAMES);

    // Every length up to one less than the buffer.
    let mut lengths_ok = true;
    for len in 1..buf.len() {
        let f = frame(len as u32, len);
        let n = exchange(tx, rx, &f[..len], Duration::from_millis(1), &mut buf).await;
        if n != len || buf[..n] != f[..len] {
            defmt::warn!("length {}: got {}", len, n);
            lengths_ok = false;
        }
    }
    check("packet lengths 1..31", lengths_ok);

    // A packet longer than the buffer: the first read fills it, the next read
    // returns the rest of the packet. Until that read is armed, the rest waits
    // in the RX FIFO, so it is sized to fit there.
    let total = buf.len() + rx_fifo;
    let f = frame(7, total);
    let n1 = exchange(tx, rx, &f[..total], Duration::from_millis(1), &mut buf).await;
    let first_ok = n1 == 32 && buf[..32] == f[..32];
    let n2 = rx.read_until_idle(&mut buf).await.unwrap();
    check("full buffer returns its length", first_ok);
    check(
        "rest of packet in next read",
        n2 == rx_fifo && buf[..n2] == f[32..total],
    );

    // A gap shorter than the idle time does not split a packet.
    let a = frame(1, 5);
    let b = frame(2, 6);
    let (n, _) = join(rx.read_until_idle(&mut buf), async {
        Timer::after_millis(1).await;
        tx.write(&a[..5]).await.unwrap();
        tx.flush().await.unwrap();
        // About 1.5 characters at 115200 baud.
        Timer::after_micros(130).await;
        tx.write(&b[..6]).await.unwrap();
    })
    .await;
    let n = n.unwrap();
    check(
        "short gap keeps one packet",
        n == 11 && buf[..5] == a[..5] && buf[5..11] == b[..6],
    );

    // A gap longer than the idle time ends the packet.
    let (n1, _) = join(rx.read_until_idle(&mut buf), async {
        Timer::after_millis(1).await;
        tx.write(&a[..5]).await.unwrap();
    })
    .await;
    let n1 = n1.unwrap();
    let first_ok = n1 == 5 && buf[..5] == a[..5];
    let n2 = exchange(tx, rx, &b[..6], Duration::from_millis(1), &mut buf).await;
    check("long gap splits packets", first_ok && n2 == 6 && buf[..6] == b[..6]);

    // A break inside a packet: that read fails, the next succeeds.
    let (r, _) = join(rx.read_until_idle(&mut buf), async {
        Timer::after_millis(1).await;
        tx.write(&a[..5]).await.unwrap();
        send_break(tx).await;
        tx.write(&b[..6]).await.unwrap();
    })
    .await;
    let n2 = exchange(tx, rx, &b[..6], Duration::from_millis(1), &mut buf).await;
    check(
        "error inside a packet returned with it",
        r == Err(Error::Framing) && n2 == 6 && buf[..6] == b[..6],
    );

    // A break received before the read is armed: the characters waiting in
    // the FIFO start the next packet, and that read fails.
    tx.write(&a[..5]).await.unwrap();
    send_break(tx).await;
    Timer::after_millis(1).await;
    let (r, _) = join(rx.read_until_idle(&mut buf), async {
        Timer::after_millis(1).await;
        tx.write(&b[..6]).await.unwrap();
    })
    .await;
    let n2 = exchange(tx, rx, &b[..6], Duration::from_millis(1), &mut buf).await;
    check(
        "error waiting in the FIFO returned with the next packet",
        r == Err(Error::Framing) && n2 == 6 && buf[..6] == b[..6],
    );

    defmt::info!("DONE pass={} fail={}", unsafe { PASS }, unsafe { FAIL });
    loop {
        Timer::after_secs(1).await;
    }
}
