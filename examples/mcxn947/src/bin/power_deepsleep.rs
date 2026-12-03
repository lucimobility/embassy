//! Deep Sleep on the FRDM-MCXN947, with the HAL's low-power executor.
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-ostimer,executor-platform --bin power_deepsleep
//! ```
//!
//! The first Deep Sleep powers the debug port down, so the probe loses the
//! chip. The test records its results and then prints them every second
//! without sleeping; attach again to read them:
//!
//! ```sh
//! probe-rs attach --chip MCXN947 target/thumbv8m.main-none-eabihf/release/power_deepsleep
//! ```
//!
//! With the CPU on FIRC at 48 MHz and the core rail at 1.0 V (each entry
//! raises it to 1.1 V for ERR051704 and lowers it after waking), and the time
//! driver selected:
//!
//! - While a `WakeGuard` is held, 100 ms timers do not enter Deep Sleep
//!   (`SPC SC[SPC_LP_REQ]` stays clear).
//! - Without one they do, and fire within 2 ms of their deadline.
//! - Over a 1 s sleep, OSTIMER time agrees within 3% with LPTMR0 counting
//!   FRO16K, an independent clock.
//!
//! With `time-lptmr` in place of `time-ostimer`, FRO12M stops in Deep Sleep
//! and the LPTMR time driver keeps time; the reference check is skipped.
//! - An LPUART driver holds a guard while it exists, and works after the
//!   chip has been in Deep Sleep: FIRC and FRO12M are back.
//! - The rail is back at 1.0 V (`ACTIVE_CFG` levels 1) after waking.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Instant, Timer};
use hal::clocks::WakeGuard;
use hal::clocks::config::{CoreSleep, MainClock};
use hal::lpuart::{Config, Lpuart};
use panic_probe as _;

/// Clear `SPC SC[SPC_LP_REQ]`, which latches when the chip enters a
/// low-power mode.
fn clear_lp_flag() {
    hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
}

fn lp_flag() -> bool {
    hal::pac::SPC0.sc().read().0 & (1 << 1) != 0
}

/// LPTMR0 free-running on FRO16K (`clk_16k[1]`), as a reference clock.
#[cfg(feature = "time-ostimer")]
fn start_reference() {
    let vbat = hal::pac::VBAT0;
    vbat.froclke().modify(|w| w.set_clke(w.clke() | 0b0010));
    let lptmr = hal::pac::LPTMR0;
    lptmr.csr().write(|_| {});
    lptmr.psr().write(|w| {
        w.set_pcs(hal::pac::lptmr::Pcs::Pcs01);
        w.set_pbyp(true);
    });
    lptmr.cmr().write(|w| w.set_compare(u32::MAX));
    lptmr.csr().write(|w| {
        w.set_tfc(true);
        w.set_ten(true);
    });
}

#[cfg(feature = "time-ostimer")]
fn reference_ticks() -> u32 {
    let lptmr = hal::pac::LPTMR0;
    lptmr.cnr().write(|w| w.set_counter(0));
    lptmr.cnr().read().counter()
}

struct Results {
    held: [(bool, u64); 3],
    free: [(bool, u64); 3],
    long_os_us: u64,
    long_ref_us: u64,
    long_lp: bool,
    uart_lp: bool,
    uart_ok: bool,
    after_uart_lp: bool,
    rail_back: bool,
}

/// Sleep 100 ms; whether the chip entered a low-power mode, and how long it took.
async fn nap() -> (bool, u64) {
    clear_lp_flag();
    let t0 = Instant::now();
    Timer::after_millis(100).await;
    (lp_flag(), t0.elapsed().as_micros())
}

#[cfg_attr(
    feature = "executor-platform",
    embassy_executor::main(executor = "embassy_mcxa::executor::Executor", entry = "cortex_m_rt::entry")
)]
#[cfg_attr(not(feature = "executor-platform"), embassy_executor::main)]
async fn main(_spawner: Spawner) {
    // A few seconds to attach or reflash before anything sleeps.
    defmt::info!("starting in 3 s");
    cortex_m::asm::delay(36_000_000);

    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Firc48m;
    config.clock_cfg.core_sleep = CoreSleep::DeepSleep;
    let mut p = hal::init(config);
    #[cfg(feature = "time-ostimer")]
    start_reference();

    let guard = WakeGuard::new();
    let mut held = [(false, 0); 3];
    for r in held.iter_mut() {
        *r = nap().await;
    }
    drop(guard);
    let mut free = [(false, 0); 3];
    for r in free.iter_mut() {
        *r = nap().await;
    }

    clear_lp_flag();
    #[cfg(feature = "time-ostimer")]
    let ref0 = reference_ticks();
    let t0 = Instant::now();
    Timer::after_secs(1).await;
    let long_os_us = t0.elapsed().as_micros();
    // The LPTMR time driver owns LPTMR0 and counts FRO16K itself.
    #[cfg(feature = "time-ostimer")]
    let long_ref_us = u64::from(reference_ticks().wrapping_sub(ref0)) * 1_000_000 / 16_384;
    #[cfg(not(feature = "time-ostimer"))]
    let long_ref_us = long_os_us;
    let long_lp = lp_flag();

    let config = Config {
        baudrate_bps: 115_200,
        ..Default::default()
    };
    let mut uart = Lpuart::new_blocking(p.LPUART2.reborrow(), p.P4_1.reborrow(), p.P4_0.reborrow(), config).unwrap();
    // Internal loopback, then drop anything the unconnected RXD pad clocked in.
    let regs = hal::pac::LPUART2;
    regs.ctrl().modify(|w| w.set_loops(true));
    cortex_m::asm::delay(150_000);
    regs.fifo().modify(|w| w.set_rxflush(true));
    // Clear only the write-1-to-clear flags; STAT also holds configuration.
    regs.stat().write(|w| w.0 = 0xc01f_c000);
    let (uart_lp, _) = nap().await;
    let mut uart_ok = true;
    for &b in b"awake ok" {
        uart.blocking_write(&[b]).unwrap();
        let mut back = [0u8; 1];
        uart_ok &= uart.blocking_read(&mut back).is_ok() && back[0] == b;
    }
    drop(uart);
    let (after_uart_lp, _) = nap().await;
    let active = hal::pac::SPC0.active_cfg().read().0;
    let rail_back = active >> 10 & 3 == 1 && active >> 2 & 3 == 1;

    let r = Results {
        held,
        free,
        long_os_us,
        long_ref_us,
        long_lp,
        uart_lp,
        uart_ok,
        after_uart_lp,
        rail_back,
    };

    // From here on the core busy-waits instead of sleeping, so a probe can
    // attach: with the core clock gated it ignores the debugger.
    let (mut pass, mut fail) = (0u32, 0u32);
    let mut check = |ok: bool| if ok { pass += 1 } else { fail += 1 };
    check(r.held.iter().all(|&(lp, _)| !lp));
    check(r.free.iter().all(|&(lp, us)| lp && (100_000..102_000).contains(&us)));
    check(r.long_lp && r.long_ref_us.abs_diff(r.long_os_us) * 100 < 3 * r.long_os_us);
    check(!r.uart_lp && r.uart_ok);
    check(r.after_uart_lp);
    check(r.rail_back);
    loop {
        for (i, (lp, us)) in r.held.iter().enumerate() {
            defmt::info!("guard held, nap {}: low power {}, {} us", i, lp, us);
        }
        for (i, (lp, us)) in r.free.iter().enumerate() {
            defmt::info!("no guard, nap {}: low power {}, {} us", i, lp, us);
        }
        defmt::info!(
            "1 s sleep: time driver {} us, FRO16K reference {} us, low power {}",
            r.long_os_us,
            r.long_ref_us,
            r.long_lp
        );
        defmt::info!(
            "LPUART alive: low power {}; loopback after deep sleep {}; after drop: low power {}",
            r.uart_lp,
            r.uart_ok,
            r.after_uart_lp
        );
        defmt::info!("rail back at 1.0 V after waking: {}", r.rail_back);
        defmt::info!("DONE pass={} fail={}", pass, fail);
        embassy_time::block_for(embassy_time::Duration::from_secs(1));
    }
}
