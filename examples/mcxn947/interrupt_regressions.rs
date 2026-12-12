//! Built only by interrupt_regressions.py.
#![no_std]
#![no_main]
use core::sync::atomic::{AtomicU32, Ordering};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::lpuart::{BufferedInterruptHandler, Config, Lpuart};
use hal::{bind_interrupts, pac, peripherals};
use panic_probe as _;
bind_interrupts!(struct Irqs {
    LP_FLEXCOMM4 => BufferedInterruptHandler<peripherals::LPUART4>;
});
static SAMPLES: AtomicU32 = AtomicU32::new(0);
#[cortex_m_rt::exception]
fn PendSV() {
    let gate = pac::SYSCON0.ahbclkctrl1().read().fc2();
    SAMPLES.store(
        SAMPLES.load(Ordering::Relaxed) * 10 + if gate { 1 } else { 2 },
        Ordering::Relaxed,
    );
}
#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut cfg = hal::config::Config::default();
    cfg.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(cfg);
    embassy_time::Timer::after_millis(150).await;
    let mut tx = [0; 8];
    let mut rx = [0; 8];
    let held = || critical_section::with(|cs| hal::clocks::active_wake_guards(&cs));
    assert!(!held());
    let u = Lpuart::new_buffered(
        p.LPUART4,
        p.P1_9,
        p.P1_8,
        Irqs,
        &mut tx,
        &mut rx,
        Config {
            wake_on_rx_edge: Some(4096),
            baudrate_bps: 115200,
            ..Default::default()
        },
    )
    .unwrap();
    let edge_handled = !pac::LPUART4.baud().read().rxedgie() && pac::LPUART4.tocr().read().0 != 0;
    let awake = held();
    drop(u);
    let uart = Lpuart::new_blocking_shared(p.LPUART2, p.P4_2, p.P4_3, Config::default()).unwrap();
    drop(uart);
    let gates = SAMPLES.load(Ordering::Relaxed);
    defmt::info!(
        "edge handled={} wake guard={} clock gates={} (1 enabled, 2 disabled)",
        edge_handled,
        awake,
        gates
    );
    assert!(edge_handled && awake && gates == 12);
    defmt::info!("PASS RX edge, Flexcomm claim and release");
    core::future::pending::<()>().await;
}
