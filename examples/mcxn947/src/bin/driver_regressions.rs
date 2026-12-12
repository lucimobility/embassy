//! FRDM-MCXN947 regression suite. Leave SW2 released. No jumpers required.
//! Run with cargo run --release --bin driver_regressions. A stalled baseline may
//! require a probe reset. External flash is never programmed or erased.
#![no_std]
#![no_main]

use core::pin::pin;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Timer, with_timeout};
use embedded_hal_async::spi::{Operation, SpiDevice};
use hal::lpuart::{BufferedInterruptHandler, Config, Lpuart};
use hal::spi::controller::{self, Spi};
use hal::{bind_interrupts, flexspi, gpio, pac, peripherals};
use panic_probe as _;

#[path = "../flexspi_common.rs"]
mod flexspi_common;

bind_interrupts!(struct Irqs {
    GPIO00 => gpio::InterruptHandler<peripherals::GPIO0>;
    LP_FLEXCOMM1 => controller::InterruptHandler<peripherals::LPSPI1>;
    LP_FLEXCOMM4 => BufferedInterruptHandler<peripherals::LPUART4>;
    FLEXSPI0 => flexspi::InterruptHandler<peripherals::FLEXSPI0>;
});

static FAIL: AtomicU32 = AtomicU32::new(0);
fn check(name: &str, ok: bool) {
    if ok {
        defmt::info!("PASS {}", name)
    } else {
        FAIL.fetch_add(1, Ordering::Relaxed);
        defmt::error!("FAIL {}", name)
    }
}

// Count just the RX future's wakeups. Sharing the executor's task waker
// with a timer or the transmitter masks missed DMA notifications.
static WOKE: AtomicBool = AtomicBool::new(false);
fn wake(_: *const ()) {
    WOKE.store(true, Ordering::SeqCst);
}
fn raw(_: *const ()) -> RawWaker {
    RawWaker::new(core::ptr::null(), &RawWakerVTable::new(raw, wake, wake, |_| {}))
}
fn poll<F: Future>(f: core::pin::Pin<&mut F>) -> Poll<F::Output> {
    // SAFETY: all callbacks ignore the pointer and use only a static atomic.
    let w = unsafe { Waker::from_raw(raw(core::ptr::null())) };
    f.poll(&mut Context::from_waker(&w))
}

async fn send() {
    for byte in [1, 2, 3, 4] {
        pac::LPUART2.data().write(|w| w.0 = byte);
    }
    Timer::after_millis(3).await;
}

fn dma_error() {
    // With the loopback line idle, request a 16-bit source transfer for
    // a one-byte minor loop. eDMA rejects it before moving any data.
    let t = pac::TCD0.tcd(1);
    t.tcd_attr().modify(|w| w.0 = (w.0 & !0x0700) | 0x0100);
    t.tcd_csr().modify(|w| w.set_start(true));
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut cfg = hal::config::Config::default();
    cfg.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(cfg);
    Timer::after_millis(150).await;
    let mut button = gpio::Input::new_async(p.P0_23, Irqs, gpio::Pull::Up);
    check(
        "GPIO wait cancelled",
        with_timeout(Duration::from_millis(2), button.wait_for_falling_edge())
            .await
            .is_err(),
    );
    check(
        "GPIO disarmed",
        pac::GPIO0.icr(23).read().irqc() == pac::gpio::Irqc::Irqc0,
    );

    let mut spi_config = controller::Config::default();
    spi_config.frequency = 100_000;
    let mut spi = Spi::new_async(p.LPSPI1, p.P0_25, p.P0_26, p.P0_24, Irqs, spi_config)
        .unwrap()
        .with_pcs0(p.P0_27);
    pac::GPIO0.pidr().modify(|w| w.set_pid(27, false));
    let high = || pac::GPIO0.pdir().read().0 & (1 << 27) != 0;
    check("PCS initially high", high());
    {
        let mut ops = [Operation::Write(&[0xaa]), Operation::DelayNs(100_000_000)];
        let (result, asserted) = embassy_futures::join::join(
            with_timeout(Duration::from_millis(5), spi.transaction(&mut ops)),
            async {
                Timer::after_millis(2).await;
                !high()
            },
        )
        .await;
        check("PCS asserted before cancellation", asserted && result.is_err());
    }
    Timer::after_millis(1).await;
    check("PCS released after cancellation", high());
    {
        // Cancel a long transfer while its transmit FIFO is full.
        let mut ops = [Operation::Write(&[0xaa; 128])];
        let mut f = pin!(spi.transaction(&mut ops));
        assert!(poll(f.as_mut()).is_pending());
    }
    Timer::after_millis(1).await;
    check("PCS released after mid-write cancellation", high());
    check(
        "SPI reusable",
        matches!(
            with_timeout(
                Duration::from_millis(5),
                spi.transaction(&mut [Operation::Write(&[0x55])])
            )
            .await,
            Ok(Ok(()))
        ) && high(),
    );

    let mut uart = Lpuart::new_async_with_dma(
        p.LPUART2,
        p.P4_1,
        p.P4_0,
        p.DMA0_CH0,
        p.DMA0_CH1,
        Config {
            baudrate_bps: 115200,
            rx_idle_config: pac::lpuart::Idlecfg::Idle4,
            rx_idle_type: true,
            ..Default::default()
        },
    )
    .unwrap();
    let regs = pac::LPUART2;
    regs.ctrl().modify(|w| w.set_loops(true));
    Timer::after_millis(2).await;
    regs.fifo().modify(|w| w.set_rxflush(true));
    regs.stat().write(|w| w.0 = 0xc01f_c000);
    let (_, rx) = uart.split_ref();
    let mut buf = [0; 32];
    // Leave a completed transfer's wake pending by cancelling before repoll.
    {
        let mut f = pin!(rx.read_until_idle(&mut buf));
        assert!(poll(f.as_mut()).is_pending());
        send().await;
        check("idle completion primed", pac::TCD0.tcd(1).ch_csr().read().done());
    }
    {
        let mut f = pin!(rx.read_until_idle(&mut buf));
        assert!(poll(f.as_mut()).is_pending());
        WOKE.store(false, Ordering::SeqCst);
        send().await;
        check("idle DMA woke reader", WOKE.load(Ordering::SeqCst));
        check("idle payload", matches!(poll(f.as_mut()), Poll::Ready(Ok(4))));
    }
    {
        let mut f = pin!(rx.read_until_idle(&mut buf));
        assert!(poll(f.as_mut()).is_pending());
        dma_error();
        Timer::after_millis(1).await;
        check("idle DMA fault injected", pac::TCD0.tcd(1).ch_es().read().err());
        check(
            "idle DMA fault returned",
            matches!(poll(f.as_mut()), Poll::Ready(Err(hal::lpuart::Error::Dma(_)))),
        );
    }
    {
        let mut ring = hal::dma::PacketRing::<2, 32>::new();
        let mut packets = rx.into_packet_dma_rx(&mut ring).unwrap();
        send().await;
        check(
            "packet primed",
            matches!(poll(pin!(packets.read())), Poll::Ready(Ok(_))),
        );
        {
            let mut f = pin!(packets.read());
            assert!(poll(f.as_mut()).is_pending());
            WOKE.store(false, Ordering::SeqCst);
            send().await;
            check("packet DMA woke reader", WOKE.load(Ordering::SeqCst));
            check(
                "packet payload",
                matches!(poll(f.as_mut()), Poll::Ready(Ok(pkt)) if pkt[..] == [1, 2, 3, 4]),
            );
        }
        dma_error();
        Timer::after_millis(1).await;
        check("packet DMA fault injected", pac::TCD0.tcd(1).ch_es().read().err());
        check(
            "packet DMA fault returned",
            matches!(poll(pin!(packets.read())), Poll::Ready(Err(hal::lpuart::Error::Dma(_)))),
        );
    }
    // Run one ISR with interrupts masked to inspect the level source
    // without starving the test runner on a broken driver.
    let mut tx = [0; 8];
    let mut rx = [0; 2];
    let mut u = Lpuart::new_buffered(
        p.LPUART4,
        p.P1_9,
        p.P1_8,
        Irqs,
        &mut tx,
        &mut rx,
        Config {
            baudrate_bps: 115200,
            ..Default::default()
        },
    )
    .unwrap();
    let r = pac::LPUART4;
    r.ctrl().modify(|w| w.set_loops(true));
    r.fifo().modify(|w| w.set_rxflush(true));
    let mut received = [0; 4];
    critical_section::with(|_| {
        for b in 1..=4 {
            r.data().write(|w| w.0 = b);
        }
        cortex_m::asm::delay(300000);
        use hal::interrupt::typelevel::Handler;
        // SAFETY: this is the bound handler, with exclusive interrupt access.
        unsafe { BufferedInterruptHandler::<peripherals::LPUART4>::on_interrupt() };
        check(
            "full ring quiesces RX interrupt",
            !(r.ctrl().read().rie() && r.stat().read().rdrf()),
        );
        check("first pair", u.try_read(&mut received[..2]) == 2);
    });
    Timer::after_millis(2).await;
    check(
        "FIFO resumes",
        u.try_read(&mut received[2..]) == 2 && received == [1, 2, 3, 4],
    );

    // Leave exactly one byte below RXWATER after acknowledging IDLE.
    critical_section::with(|_| {
        for b in 1..=3 {
            r.data().write(|w| w.0 = b);
        }
        cortex_m::asm::delay(300000);
        use hal::interrupt::typelevel::Handler;
        // SAFETY: exclusive access as above.
        unsafe { BufferedInterruptHandler::<peripherals::LPUART4>::on_interrupt() };
        hal::interrupt::InterruptExt::unpend(hal::interrupt::LP_FLEXCOMM4);
        assert_eq!(u.try_read(&mut received[..2]), 2);
    });
    Timer::after_millis(2).await;
    check(
        "FIFO tail below watermark",
        u.try_read(&mut received) == 1 && received[0] == 3,
    );

    use flexspi::lookup::{
        Instr, Pads, SequenceBuilder,
        opcodes::sdr::{CMD, WRITE},
    };
    let mut flash = flexspi::NorFlash::new(
        flexspi::Flexspi::new_async(
            p.FLEXSPI0,
            p.P3_0,
            p.P3_7,
            p.P3_6,
            p.P3_8,
            p.P3_9,
            p.P3_10,
            p.P3_11,
            Irqs,
            flexspi::ClockConfig::default(),
            flexspi::FlashConfig {
                device_mode_command: None,
                ..flexspi_common::FLASH_CONFIG
            },
        )
        .unwrap(),
    );
    // WRITE DISABLE plus an unfilled TX FIFO models a cancelled IP write.
    let seq = SequenceBuilder::new()
        .instr(Instr::new(CMD, Pads::One, 4))
        .instr(Instr::new(WRITE, Pads::One, 0))
        .build();
    flash.set_sequence(14, seq).unwrap();
    let fs = pac::FLEXSPI0;
    fs.ipcr1().write(|w| {
        w.set_iseqid(14);
        w.set_idatsz(256)
    });
    fs.ipcmd().write(|w| w.set_trg(true));
    cortex_m::asm::delay(1000);
    check("FlexSPI stalled", !fs.sts0().read().seqidle());
    defmt::info!("Replacing LUT after cancelled write");
    flash.set_sequence(14, seq).unwrap();
    check("FlexSPI recovered", fs.sts0().read().seqidle());
    let jedec = SequenceBuilder::new()
        .instr(Instr::new(CMD, Pads::One, 0x9f))
        .instr(Instr::new(flexspi::lookup::opcodes::sdr::READ, Pads::One, 0))
        .build();
    flash.set_sequence(14, jedec).unwrap();
    let mut id = [0; 3];
    flash
        .blocking_command(14, 0, flexspi::CommandData::Read(&mut id))
        .unwrap();
    check("JEDEC ID after recovery", id[0] == 0xef && id[2] == 0x17);
    defmt::info!("DONE failures={}", FAIL.load(Ordering::Relaxed));
    assert_eq!(FAIL.load(Ordering::Relaxed), 0);
    core::future::pending::<()>().await;
}
