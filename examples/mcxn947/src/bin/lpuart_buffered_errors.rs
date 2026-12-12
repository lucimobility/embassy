//! Receive errors and idle-line tails of the buffered LPUART, on the
//! FRDM-MCXN947's LP_FLEXCOMM4 at 921600 baud, the core at 48 MHz from FIRC, with its receiver looped back
//! to its transmitter inside the LPUART (`CTRL[LOOPS]`):
//!
//! - an overrun, forced by filling the receive FIFO with interrupts masked,
//!   is returned once by `read`, counted, and the FIFO's bytes follow it;
//! - a break is received as a framing error;
//! - `STAT[MSBF]` survives the handler clearing flags;
//! - 4000 frames of 2 to 7 bytes arrive whole, each sent as all but its last
//!   byte and then, after an idle gap of 10 to 40 bit times queued in the
//!   transmit FIFO, its last byte, so that the idle-line interrupt of the
//!   first part is being handled as the last byte arrives. With the default receive watermark of 1, only another
//!   idle-line interrupt brings that byte in. A SysTick exception above the
//!   LPUART's priority takes 25 µs out of every 40 µs, landing at every
//!   point of the handler.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use cortex_m::peripheral::scb::SystemHandler;
use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::exception;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, with_timeout};
use hal::interrupt::{InterruptExt, Priority};
use hal::lpuart::{BufferedInterruptHandler, Config, Error, Lpuart, RxErrorCounts};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM4 => BufferedInterruptHandler<peripherals::LPUART4>;
});

const FRAMES: u32 = 4000;
/// `DATA` with `FRETSC` and `R9T9`: an idle character.
const DATA_IDLE: u32 = (1 << 13) | (1 << 9);

static SYSTICKS: AtomicU32 = AtomicU32::new(0);
/// Core cycles SysTick spends in each exception.
static BUSY_CYCLES: AtomicU32 = AtomicU32::new(0);

#[exception]
fn SysTick() {
    SYSTICKS.fetch_add(1, Ordering::Relaxed);
    cortex_m::asm::delay(BUSY_CYCLES.load(Ordering::Relaxed));
}

fn check(pass: &mut u32, fail: &mut u32, ok: bool, what: &str) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Read exactly `buf.len()` bytes, or fail with the first error or after
/// 20 ms.
async fn read_exact(
    rx: &mut hal::lpuart::LpuartRx<'_, hal::lpuart::Buffered>,
    buf: &mut [u8],
) -> Result<(), Option<Error>> {
    let mut got = 0;
    while got < buf.len() {
        match with_timeout(Duration::from_millis(20), rx.read(&mut buf[got..])).await {
            Ok(Ok(n)) => got += n,
            Ok(Err(e)) => return Err(Some(e)),
            Err(_) => return Err(None),
        }
    }
    Ok(())
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut hal_config = hal::config::Config::default();
    hal_config.clock_cfg.main_clock = hal::clocks::config::MainClock::Firc48m;
    let p = hal::init(hal_config);
    let core_hz = hal::clocks::with_clocks(|c| c.cpu_system_clk.frequency).unwrap();
    defmt::info!("core clock {} Hz", core_hz);
    let (mut pass, mut fail) = (0, 0);

    let config = Config {
        baudrate_bps: 921_600,
        msb_first: true,
        ..Default::default()
    };
    let mut tx_buf = [0u8; 256];
    let mut rx_buf = [0u8; 256];
    let uart = Lpuart::new_buffered(p.LPUART4, p.P1_9, p.P1_8, Irqs, &mut tx_buf, &mut rx_buf, config).unwrap();
    let regs = hal::pac::LPUART4;
    // Internal loopback: the receiver takes the transmitter's output.
    regs.ctrl().modify(|w| {
        w.set_loops(true);
        w.set_rsrc(false);
    });
    hal::interrupt::LP_FLEXCOMM4.set_priority(Priority::P2);
    let (mut tx, mut rx) = uart.split();
    let fifo_depth = 1usize << regs.param().read().rxfifo();
    defmt::info!("receive FIFO {} words", fifo_depth);

    // Plain traffic.
    let msg = *b"buffered loopback";
    embedded_io_async::Write::write_all(&mut tx, &msg).await.unwrap();
    let mut back = [0u8; 17];
    let r = read_exact(&mut rx, &mut back).await;
    check(&mut pass, &mut fail, r.is_ok() && back == msg, "loopback data");
    check(
        &mut pass,
        &mut fail,
        rx.rx_error_counts() == RxErrorCounts::default(),
        "no errors counted",
    );
    check(
        &mut pass,
        &mut fail,
        regs.stat().read().msbf(),
        "MSBF kept after the idle clear",
    );

    // Overrun: send more than the FIFO holds with interrupts masked.
    let sent = fifo_depth + 8;
    critical_section::with(|_| {
        for i in 0..sent {
            while !regs.stat().read().tdre() {}
            regs.data().write(|w| w.0 = i as u32);
        }
        while !regs.stat().read().tc() {}
    });
    let first = with_timeout(Duration::from_millis(20), rx.read(&mut back)).await;
    check(
        &mut pass,
        &mut fail,
        matches!(first, Ok(Err(Error::Overrun))),
        "read returns the overrun",
    );
    let mut kept = [0u8; 64];
    let r = read_exact(&mut rx, &mut kept[..fifo_depth]).await;
    let expected_ok = kept[..fifo_depth].iter().enumerate().all(|(i, &b)| b == i as u8);
    check(
        &mut pass,
        &mut fail,
        r.is_ok() && expected_ok,
        "the bytes in the FIFO follow the overrun",
    );
    check(
        &mut pass,
        &mut fail,
        with_timeout(Duration::from_millis(5), rx.read(&mut back))
            .await
            .is_err(),
        "nothing more after them",
    );
    check(
        &mut pass,
        &mut fail,
        rx.rx_error_counts().overrun == 1,
        "one overrun counted",
    );

    // Break: a character of zeros without a stop bit.
    regs.ctrl().modify(|w| w.set_sbk(true));
    regs.ctrl().modify(|w| w.set_sbk(false));
    let r = with_timeout(Duration::from_millis(20), rx.read(&mut back)).await;
    check(
        &mut pass,
        &mut fail,
        matches!(r, Ok(Err(Error::Framing))),
        "a break reads as a framing error",
    );
    // Its zero byte follows.
    let _ = with_timeout(Duration::from_millis(5), rx.read(&mut back)).await;
    check(
        &mut pass,
        &mut fail,
        rx.rx_error_counts().framing == 1,
        "one framing error counted",
    );
    check(
        &mut pass,
        &mut fail,
        regs.stat().read().msbf(),
        "MSBF kept after the error clears",
    );

    // Frames under preemption.
    let period = core_hz / 25_000;
    BUSY_CYCLES.store(period * 5 / 8, Ordering::Relaxed);
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    unsafe { cp.SCB.set_priority(SystemHandler::SysTick, 0) };
    cp.SYST.set_clock_source(SystClkSource::Core);
    cp.SYST.set_reload(period - 1);
    cp.SYST.clear_current();
    cp.SYST.enable_interrupt();
    cp.SYST.enable_counter();

    let (mut lost, mut errors) = (0u32, 0u32);
    let mut frame = [0u8; 9];
    let mut got = [0u8; 9];
    for n in 0..FRAMES {
        let len = (n % 6 + 2) as usize;
        for (i, b) in frame[..len].iter_mut().enumerate() {
            *b = (n as u8).wrapping_add(i as u8);
        }
        // The transmitter's idle character lasts IDTIME bits; it is set with
        // the transmitter off.
        regs.ctrl().modify(|w| w.set_te(false));
        while regs.ctrl().read().te() {}
        regs.teir().write(|w| w.0 = 10 + n % 31);
        regs.ctrl().modify(|w| w.set_te(true));
        // All but the last byte, an idle character, and the last byte, all
        // queued in the transmit FIFO so that the gap does not depend on
        // what the CPU is doing.
        critical_section::with(|_| {
            for &b in &frame[..len - 1] {
                regs.data().write(|w| w.0 = u32::from(b));
            }
            regs.data().write(|w| w.0 = DATA_IDLE);
            regs.data().write(|w| w.0 = u32::from(frame[len - 1]));
        });
        while !regs.stat().read().tc() {}
        match read_exact(&mut rx, &mut got[..len]).await {
            Ok(()) if got[..len] == frame[..len] => {}
            Ok(()) => errors += 1,
            Err(None) => {
                lost += 1;
                // Resynchronise: wait out the frame and discard what came.
                let mut sink = [0u8; 16];
                while with_timeout(Duration::from_millis(5), rx.read(&mut sink)).await.is_ok() {}
            }
            Err(Some(e)) => {
                defmt::warn!("frame {}: {}", n, e);
                errors += 1;
            }
        }
    }
    cp.SYST.disable_interrupt();
    cp.SYST.disable_counter();
    defmt::info!(
        "{} SysTicks; frames stranded {}, wrong {}; counts {}",
        SYSTICKS.load(Ordering::Relaxed),
        lost,
        errors,
        rx.rx_error_counts()
    );
    check(
        &mut pass,
        &mut fail,
        lost == 0,
        "no frame tail stranded under preemption",
    );
    check(&mut pass, &mut fail, errors == 0, "no frame wrong under preemption");

    defmt::info!("DONE pass={} fail={}", pass, fail);
    loop {
        embassy_time::Timer::after_secs(1).await;
    }
}
