//! Does WWDT0 keep counting while a debugger halts the core?
//!
//! At boot this records `CMC SSRS` in `BOOT_SSRS` and clears it, starts WWDT0
//! with a 1 s timeout and feeds it every 100 ms, counting feeds in `FEEDS`.
//! Halt the core for longer than the timeout and resume: if the watchdog
//! counts through the halt, the chip resets and the next boot's `BOOT_SSRS`
//! has the WWDT0 bit (13) set and `FEEDS` restarts from zero. Read both with
//! `probe-rs read`; their addresses are in the ELF symbol table.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Timer};
use hal::wwdt::{Config, InterruptHandler, Watchdog};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    WWDT0 => InterruptHandler<peripherals::WWDT0>;
});

#[unsafe(no_mangle)]
static BOOT_SSRS: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
static FEEDS: AtomicU32 = AtomicU32::new(0);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = hal::init(hal::config::Config::default());
    let cmc = hal::pac::CMC0;
    let ssrs = cmc.ssrs().read().0;
    BOOT_SSRS.store(ssrs, Ordering::Relaxed);
    cmc.ssrs().write(|w| w.0 = ssrs);
    defmt::info!("boot SSRS {:08x}", ssrs);

    let config = Config {
        timeout: Duration::from_millis(1000),
        warning: None,
        window: None,
        action: hal::wwdt::TimeoutAction::Reset,
        clock: Default::default(),
    };
    let mut watchdog = Watchdog::new(p.WWDT0, Irqs, config).unwrap();
    watchdog.start();
    loop {
        Timer::after_millis(100).await;
        watchdog.feed();
        FEEDS.fetch_add(1, Ordering::Relaxed);
    }
}
