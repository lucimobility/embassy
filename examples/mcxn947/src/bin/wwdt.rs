//! WWDT0 on the FRDM-MCXN947: feeding keeps the chip running, and starving
//! the watchdog resets it.
//!
//! Run it once: after any reset other than a watchdog one, it starts WWDT0
//! with a 500 ms timeout from `clk_1m`, feeds it every 100 ms for two
//! seconds, then stops feeding and spins. WWDT0 resets the chip about
//! 500 ms later; the next boot finds `CMC SSRS[WWDT0]` set and reports the
//! result. (Under probe-rs, `SRS` shows the debugger's own reset as it
//! re-attaches, so the sticky `SSRS` is the record.)

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer};
use hal::wwdt::{Config, InterruptHandler, Watchdog};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    WWDT0 => InterruptHandler<peripherals::WWDT0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = hal::init(hal::config::Config::default());
    // SSRS accumulates every reset cause until cleared. SRS reports only the
    // latest, and a debugger that re-attaches after the watchdog reset issues
    // a system reset of its own, so SSRS is the record to check.
    let cmc = hal::pac::CMC0;
    let ssrs = cmc.ssrs().read().0;
    defmt::info!("SRS {:08x} SSRS {:08x}", cmc.srs().read().0, ssrs);
    const WWDT0: u32 = 1 << 13;
    if ssrs & WWDT0 != 0 {
        cmc.ssrs().write(|w| w.0 = ssrs);
        defmt::info!("PASS WWDT0 reset the chip after feeding stopped");
        defmt::info!("DONE pass=1 fail=0");
        loop {
            Timer::after_secs(1).await;
        }
    }
    cmc.ssrs().write(|w| w.0 = ssrs);

    let config = Config {
        timeout: Duration::from_millis(500),
        warning: None,
        clock: Default::default(),
    };
    let r = Watchdog::new(p.WWDT0, Irqs, config);
    if let Err(e) = &r {
        let syscon = hal::pac::SYSCON0;
        defmt::error!(
            "{}: CLOCK_CTRL {:08x} WDT0CLKDIV {:08x} AHBCLKCTRL0 {:08x}",
            e,
            syscon.clock_ctrl().read().0,
            syscon.wdt0clkdiv().read().0,
            syscon.ahbclkctrl0().read().0
        );
    }
    let mut watchdog = r.unwrap();
    watchdog.start();
    // The first feed loads TC (125000 counts: 500 ms at clk_1m / 4) into TV.
    watchdog.feed();
    let tv0 = hal::pac::WWDT0.tv().read().0;
    Timer::after_millis(20).await;
    let tv1 = hal::pac::WWDT0.tv().read().0;
    defmt::info!("TV {} -> {} over 20 ms (about 5000 counts expected)", tv0, tv1);
    watchdog.feed();
    defmt::info!("WWDT0 started with a 500 ms timeout; feeding every 100 ms for 2 s");
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(2) {
        Timer::after_millis(100).await;
        watchdog.feed();
    }
    defmt::info!(
        "fed for {} ms without a reset; starving it now",
        start.elapsed().as_millis()
    );
    let starved = Instant::now();
    loop {
        Timer::after_millis(50).await;
        if starved.elapsed() > Duration::from_secs(2) {
            defmt::error!("FAIL no watchdog reset 2 s after feeding stopped");
            defmt::info!("DONE pass=0 fail=1");
            loop {
                Timer::after_secs(1).await;
            }
        }
    }
}
