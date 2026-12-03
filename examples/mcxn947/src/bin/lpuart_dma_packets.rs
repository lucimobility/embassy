//! Continuous packet reception with LPUART DMA on the FRDM-MCXN947.
//!
//! `into_packet_dma_rx` receives into a ring of DMA slots, one idle-terminated
//! packet per slot. The DMA moves to the next slot at each packet boundary
//! from its interrupt handler, so reception continues between reads. LPUART2 runs in
//! internal loopback, so no wiring is needed.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use hal::dma::PacketRing;
use hal::lpuart::{Config, Error, Lpuart};
use hal::pac::lpuart::Idlecfg;
use panic_probe as _;

const FRAME_LEN: usize = 11;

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

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    let config = Config {
        baudrate_bps: 115_200,
        // Four idle characters end a packet, counted from the stop bit.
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
    // Clear only the write-1-to-clear flags; STAT also holds configuration.
    regs.stat().write(|w| w.0 = 0xc01f_c000);

    // RX FIFO depth: 4 entries on MCXA, 8 on MCXN.
    let rx_fifo = 1usize << regs.param().read().rxfifo();

    let (tx, rx) = uart.split_ref();
    // Double buffering: two 32-byte slots.
    let mut ring = PacketRing::<2, 32>::new();
    let mut rx = rx.into_packet_dma_rx(&mut ring).unwrap();

    // 11-byte frames every 10 ms, received concurrently.
    const FRAMES: u32 = 500;
    let (good, _) = join(
        async {
            let mut good = 0;
            for seq in 0..FRAMES {
                let pkt = rx.read().await.unwrap();
                if pkt[..] == frame(seq, FRAME_LEN)[..FRAME_LEN] {
                    good += 1;
                } else {
                    defmt::warn!("frame {}: got {=[u8]:x}", seq, &pkt[..]);
                }
            }
            good
        },
        async {
            for seq in 0..FRAMES {
                Timer::after_millis(10).await;
                tx.write(&frame(seq, FRAME_LEN)[..FRAME_LEN]).await.unwrap();
            }
        },
    )
    .await;
    defmt::info!("{}/{} frames at 10 ms", good, FRAMES);
    check("11-byte frames every 10 ms", good == FRAMES);

    // Back-to-back frames 1 ms apart: the DMA re-arms between packets without
    // waiting for the reader.
    const BURST: u32 = 200;
    let t0 = Instant::now();
    let (good, _) = join(
        async {
            let mut good = 0;
            for seq in 0..BURST {
                let pkt = rx.read().await.unwrap();
                if pkt[..] == frame(seq + 1000, FRAME_LEN)[..FRAME_LEN] {
                    good += 1;
                }
            }
            good
        },
        async {
            for seq in 0..BURST {
                tx.write(&frame(seq + 1000, FRAME_LEN)[..FRAME_LEN]).await.unwrap();
                Timer::after_millis(1).await;
            }
        },
    )
    .await;
    defmt::info!(
        "{}/{} frames 1 ms apart in {} ms",
        good,
        BURST,
        t0.elapsed().as_millis()
    );
    check("back-to-back frames 1 ms apart", good == BURST);

    // A packet longer than a slot continues in the next slot.
    let long = frame(7, 40);
    let (parts, _) = join(
        async {
            let a = rx.read().await.unwrap();
            let a_ok = a.len() == 32 && a[..] == long[..32];
            drop(a);
            let b = rx.read().await.unwrap();
            a_ok && b.len() == 8 && b[..] == long[32..40]
        },
        async {
            Timer::after_millis(1).await;
            tx.write(&long[..40]).await.unwrap();
        },
    )
    .await;
    check("40-byte packet spans two 32-byte slots", parts);

    // Double buffering: the next packet lands in the other slot while the
    // first is still held.
    let a = frame(21, FRAME_LEN);
    let b = frame(22, FRAME_LEN);
    tx.write(&a[..FRAME_LEN]).await.unwrap();
    let held = rx.read().await.unwrap();
    let held_ok = held[..] == a[..FRAME_LEN];
    tx.write(&b[..FRAME_LEN]).await.unwrap();
    Timer::after_millis(5).await;
    let held_intact = held[..] == a[..FRAME_LEN];
    drop(held);
    let next = rx.read().await.unwrap();
    check(
        "packet received while another is held",
        held_ok && held_intact && next[..] == b[..FRAME_LEN],
    );
    drop(next);

    let to = Duration::from_millis(200);
    // Reads one packet, as its contents, or the error.
    macro_rules! next_packet {
        () => {
            with_timeout(to, rx.read())
                .await
                .expect("read timed out")
                .map(|p| {
                    let mut v = [0u8; 32];
                    v[..p.len()].copy_from_slice(&p);
                    (v, p.len())
                })
        };
    }
    let is = |r: &Result<([u8; 32], usize), Error>, f: &[u8]| matches!(r, Ok((v, n)) if v[..*n] == *f);

    // With both slots full and no reader, the DMA pauses and the FIFO holds
    // a packet that fits in it until a slot is released; nothing is lost.
    let (c, d, e) = (frame(31, FRAME_LEN), frame(32, FRAME_LEN), frame(33, rx_fifo));
    tx.write(&c[..FRAME_LEN]).await.unwrap();
    Timer::after_millis(5).await;
    tx.write(&d[..FRAME_LEN]).await.unwrap();
    Timer::after_millis(5).await;
    tx.write(&e[..rx_fifo]).await.unwrap();
    Timer::after_millis(5).await;
    let r1 = next_packet!();
    let r2 = next_packet!();
    let r3 = next_packet!();
    check(
        "pause with all slots full loses nothing",
        is(&r1, &c[..FRAME_LEN]) && is(&r2, &d[..FRAME_LEN]) && is(&r3, &e[..rx_fifo]),
    );

    // More than the FIFO holds while paused: the overrun is reported first,
    // the packets received before it are intact, and reception continues.
    for seq in 0..4 {
        tx.write(&frame(seq + 50, FRAME_LEN)[..FRAME_LEN]).await.unwrap();
        Timer::after_millis(5).await;
    }
    let r1 = next_packet!();
    let r2 = next_packet!();
    let r3 = next_packet!();
    check("FIFO overflow reported as Overrun", matches!(r1, Err(Error::Overrun)));
    check(
        "packets before the overflow intact",
        is(&r2, &frame(50, FRAME_LEN)[..FRAME_LEN]) && is(&r3, &frame(51, FRAME_LEN)[..FRAME_LEN]),
    );
    // The packet that overflowed arrives truncated to the FIFO's contents.
    let after = frame(60, FRAME_LEN);
    let mut resumed = false;
    for _ in 0..3 {
        let (r, _) = join(with_timeout(to, rx.read()), async {
            Timer::after_millis(1).await;
            tx.write(&after[..FRAME_LEN]).await.unwrap();
        })
        .await;
        match r {
            Ok(Ok(p)) if p[..] == after[..FRAME_LEN] => {
                resumed = true;
                break;
            }
            Ok(Ok(p)) => defmt::info!("partial packet after overflow: {=[u8]:x}", &p[..]),
            Ok(Err(e)) => defmt::info!("read error after overflow: {}", defmt::Debug2Format(&e)),
            Err(_) => defmt::info!("read timed out after overflow"),
        }
    }
    check("reception continues after overrun", resumed);

    defmt::info!("DONE pass={} fail={}", unsafe { PASS }, unsafe { FAIL });
    loop {
        Timer::after_secs(1).await;
    }
}
