//! WWDT0 and WWDT1 on the FRDM-MCXN947: windows, warnings, and resets.
//!
//! Run it once. After any reset other than a watchdog one:
//!
//! - WWDT1, in interrupt mode with a 200 ms timeout, a 50 ms window and a
//!   3 ms warning, accepts a feed inside the window, reports a feed outside
//!   it as a timeout, and, once starved, reports the warning 3 ms before the
//!   timeout. Each timeout stops it until it is started again.
//! - WWDT0, in reset mode with a 500 ms timeout and a 3 ms warning, is fed
//!   for a second and then starved. The warning arrives first and is recorded
//!   in RAM that the reset leaves alone; WWDT0 then resets the chip.
//!
//! The next boot, finding the warning's record, resets the chip again by
//! software before it reads the reset reason, as the boot ROM does after a
//! watchdog reset when the CMPA sets up dual-image boot. The boot after that
//! checks that `sticky_reset_reason` reports both resets and reports the
//! result. (Under probe-rs, `reset_reason` shows the debugger's own reset as
//! it re-attaches, so the sticky record is the one to check.)

#![no_std]
#![no_main]

use core::mem::MaybeUninit;

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use hal::reset_reason::{reset_reason, sticky_reset_reason};
use hal::wwdt::{Config, Event, InterruptHandler, TimeoutAction, Watchdog};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    WWDT0 => InterruptHandler<peripherals::WWDT0>;
    WWDT1 => InterruptHandler<peripherals::WWDT1>;
});

/// Kept across the resets: a marker, the boot-1 pass and fail counts, the
/// time from the last feed to the warning in microseconds, and a marker for
/// the software reset.
#[unsafe(link_section = ".uninit.WWDT_RECORD")]
static mut RECORD: MaybeUninit<[u32; 5]> = MaybeUninit::uninit();
const MAGIC: u32 = 0x5744_5430;
const SW_MAGIC: u32 = 0x5357_5253;

fn record() -> &'static mut [u32; 5] {
    // SAFETY: only `main` touches RECORD; any bit pattern is a valid [u32; 5].
    unsafe { (*core::ptr::addr_of_mut!(RECORD)).assume_init_mut() }
}

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Feed `watchdog` once it is inside its window; returns the feed time.
async fn feed_in_window(watchdog: &Watchdog<'_>, window: Duration) -> Instant {
    while watchdog.time_left() > window {
        Timer::after_micros(500).await;
    }
    watchdog.feed();
    Instant::now()
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let rec = record();
    if rec[0] == MAGIC && rec[4] != SW_MAGIC {
        rec[4] = SW_MAGIC;
        cortex_m::peripheral::SCB::sys_reset();
    }

    let p = hal::init(hal::config::Config::default());
    let srs = reset_reason();
    let sticky = sticky_reset_reason();
    defmt::info!("reset reason {}, sticky {}", srs, sticky);
    let after_sw = rec[4] == SW_MAGIC;
    rec[4] = 0;

    if sticky.is_watchdog0() {
        let (mut pass, mut fail) = (0, 0);
        let recorded = rec[0] == MAGIC;
        if recorded {
            pass += rec[1];
            fail += rec[2];
        }
        check(true, "WWDT0 reset the chip after feeding stopped", &mut pass, &mut fail);
        check(
            after_sw && sticky.is_software(),
            "the sticky reason keeps WWDT0 across the software reset that followed",
            &mut pass,
            &mut fail,
        );
        // The first call cleared CMC SSRS and cached what it read.
        check(
            hal::pac::CMC0.ssrs().read().0 & ((1 << 13) | (1 << 14)) == 0 && sticky_reset_reason().is_watchdog0(),
            "the sticky record is cleared for the next boot",
            &mut pass,
            &mut fail,
        );
        let before = Duration::from_micros(rec[3] as u64);
        defmt::info!("warning {} us after the last feed (timeout 500 ms)", before.as_micros());
        check(
            recorded && before >= Duration::from_millis(495) && before < Duration::from_millis(500),
            "the warning came 3 ms before the reset",
            &mut pass,
            &mut fail,
        );
        rec[0] = 0;
        defmt::info!("DONE pass={} fail={}", pass, fail);
        loop {
            Timer::after_secs(1).await;
        }
    }
    rec[0] = 0;
    let (mut pass, mut fail) = (0, 0);

    // WWDT1 in interrupt mode.
    let window = Duration::from_millis(50);
    let config = Config {
        timeout: Duration::from_millis(200),
        warning: Some(Duration::from_millis(3)),
        window: Some(window),
        action: TimeoutAction::Interrupt,
        clock: Default::default(),
    };
    let mut wd1 = Watchdog::new(p.WWDT1, Irqs, config).unwrap();
    wd1.start();
    Timer::after_millis(1).await;
    let left = wd1.time_left();
    defmt::info!("WWDT1 started: {} ms left", left.as_millis());
    check(
        left > Duration::from_millis(190) && left <= Duration::from_millis(200),
        "time_left starts at the timeout",
        &mut pass,
        &mut fail,
    );

    feed_in_window(&wd1, window).await;
    let r = with_timeout(Duration::from_millis(20), wd1.wait_event()).await;
    check(r.is_err(), "a feed inside the window is accepted", &mut pass, &mut fail);

    let early = Instant::now();
    wd1.feed();
    let r = with_timeout(Duration::from_millis(5), wd1.wait_event()).await;
    defmt::info!("feed with {} ms left: {}", wd1.time_left().as_millis(), r);
    check(
        r == Ok(Event::Timeout) && early.elapsed() < Duration::from_millis(2),
        "a feed outside the window reports a timeout",
        &mut pass,
        &mut fail,
    );
    check(!wd1.is_running(), "the timeout stops WWDT1", &mut pass, &mut fail);
    wd1.start();

    let fed = feed_in_window(&wd1, window).await;
    let warning = with_timeout(Duration::from_millis(300), wd1.wait_event()).await;
    let at_warning = fed.elapsed();
    let timeout = with_timeout(Duration::from_millis(20), wd1.wait_event()).await;
    let at_timeout = fed.elapsed();
    defmt::info!(
        "starved: {} at {} us, {} at {} us",
        warning,
        at_warning.as_micros(),
        timeout,
        at_timeout.as_micros()
    );
    check(
        warning == Ok(Event::Warning)
            && at_warning >= Duration::from_millis(196)
            && at_warning <= Duration::from_millis(198),
        "WWDT1 warns 3 ms before the timeout",
        &mut pass,
        &mut fail,
    );
    check(
        timeout == Ok(Event::Timeout)
            && at_timeout >= Duration::from_millis(199)
            && at_timeout <= Duration::from_millis(201),
        "WWDT1 reports the timeout without a reset",
        &mut pass,
        &mut fail,
    );
    // Restarted, WWDT1 is fed inside its window from here on.
    wd1.start();

    // WWDT0 in reset mode, with a warning first.
    let config = Config {
        timeout: Duration::from_millis(500),
        warning: Some(Duration::from_millis(3)),
        window: None,
        action: TimeoutAction::Reset,
        clock: Default::default(),
    };
    let mut wd0 = Watchdog::new(p.WWDT0, Irqs, config).unwrap();
    wd0.start();
    let start = Instant::now();
    let mut last_feed = Instant::now();
    while start.elapsed() < Duration::from_secs(1) {
        Timer::after_millis(100).await;
        wd0.feed();
        last_feed = Instant::now();
        if wd1.time_left() <= window {
            wd1.feed();
        }
    }
    defmt::info!("WWDT0 fed for 1 s; starving it now");
    rec[1] = pass;
    rec[2] = fail;
    rec[0] = MAGIC;
    rec[3] = u32::MAX;
    let event = wd0.wait_event().await;
    rec[3] = last_feed.elapsed().as_micros() as u32;
    defmt::info!("WWDT0 {} {} us after the last feed", event, rec[3]);
    let starved = Instant::now();
    loop {
        Timer::after_millis(1).await;
        if wd1.time_left() <= window {
            wd1.feed();
        }
        if starved.elapsed() > Duration::from_secs(1) {
            defmt::error!("FAIL no watchdog reset 1 s after the warning");
            defmt::info!("DONE pass={} fail={}", pass, fail + 1);
            loop {
                Timer::after_secs(1).await;
            }
        }
    }
}
