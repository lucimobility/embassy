//! FlexCAN self wake-up from Deep Sleep on the FRDM-MCXN947.
//!
//! CAN0 (TXD P1_10, RXD P1_11, through the board's transceiver) runs at
//! 500 kbit/s from FIRC with `wake_on_bus` and a 50 ms window, so the driver
//! holds no wake guard while the bus is quiet. The CPU runs from FIRC at
//! 48 MHz with `CoreSleep::DeepSleep`.
//!
//! The test makes its own bus activity while the chip sleeps: P1_10 is
//! switched from CAN0 TXD to CTIMER2 MAT0 (ALT4), and CTIMER2, counting
//! `clk_1m` in Deep Sleep, pulls it low 200 ms after it starts. The
//! transceiver drives the bus dominant, RXD falls, and FlexCAN raises
//! `ESR1[WAKINT]`, which it does only in Stop mode, that is with the chip in
//! Deep Sleep. Each of three rounds waits in `receive` for one second and
//! checks:
//!
//! - the chip was in Deep Sleep (`SPC SC[SPC_LP_REQ]`);
//! - exactly one wake-up from the bus was counted;
//! - no wake guard is held afterwards, and a following 100 ms timer enters
//!   Deep Sleep again.
//!
//! A last round without the pulse must count no wake-up.
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-lptmr,executor-platform --bin power_can_wake
//! ```
//!
//! The probe loses the chip at the first Deep Sleep; attach again to read the
//! result.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Timer, with_timeout};
use hal::bind_interrupts;
use hal::clocks::PoweredClock;
use hal::clocks::config::{CoreSleep, MainClock};
use hal::clocks::periph_helpers::{CTimerClockSel, CanClockSel, Div8};
use hal::ctimer::{CTimer, Config as CTimerConfig};
use hal::flexcan::classic::{FlexCan, FlexCanConfig, InterruptHandler, RxQueue};
use hal::flexcan::filter::{Filter, filters};
use hal::peripherals::CAN0;
use panic_probe as _;
use static_cell::ConstStaticCell;

bind_interrupts!(struct Irqs {
    CAN0 => InterruptHandler<CAN0>;
});

static RX_QUEUE: ConstStaticCell<RxQueue<8>> = ConstStaticCell::new(RxQueue::new());

fn clear_lp_flag() {
    hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
}

fn lp_flag() -> bool {
    hal::pac::SPC0.sc().read().0 & (1 << 1) != 0
}

/// Drive MAT0 high (recessive) and, with `pulse`, start CTIMER2 so MAT0 goes
/// low after 200 ms.
fn arm_ctimer(pulse: bool) {
    let ct = hal::pac::CTIMER2;
    // TCR: CRST, counter stopped.
    ct.tcr().write(|w| w.0 = 1 << 1);
    ct.pr().write(|w| w.0 = 0);
    ct.mr(0).write(|w| w.0 = 200_000);
    // MCR: MR0S, stop on match.
    ct.mcr().write(|w| w.0 = 1 << 2);
    // EMR: EM0 = 1, EMC0 = clear on match.
    ct.emr().write(|w| w.0 = 1 | (0b01 << 4));
    // TCR: CEN.
    ct.tcr().write(|w| w.0 = u32::from(pulse));
}

#[cfg_attr(
    feature = "executor-platform",
    embassy_executor::main(executor = "embassy_mcxa::executor::Executor", entry = "cortex_m_rt::entry")
)]
#[cfg_attr(not(feature = "executor-platform"), embassy_executor::main)]
async fn main(_spawner: Spawner) {
    defmt::info!("starting in 3 s");
    cortex_m::asm::delay(36_000_000);

    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Firc48m;
    config.clock_cfg.core_sleep = CoreSleep::DeepSleep;
    let p = hal::init(config);

    let mut ct_config = CTimerConfig::default();
    ct_config.source = CTimerClockSel::Clk1m;
    ct_config.power = PoweredClock::AlwaysEnabled;
    let _ctimer = CTimer::new(p.CTIMER2, ct_config).unwrap();
    arm_ctimer(false);

    let can_config = FlexCanConfig {
        filters: filters!(Filter::AcceptAllStandard, Filter::AcceptAllExtended),
        bitrate: 500_000,
        clock_source: CanClockSel::FroHf,
        clock_div: Div8::no_div(),
        wake_on_bus: Some(Duration::from_millis(50)),
        ..FlexCanConfig::default()
    };
    let can = FlexCan::new_async(p.CAN0, p.P1_11, p.P1_10, RX_QUEUE.take(), can_config).unwrap();

    // P1_10 to CT2_MAT0, which is high until the match.
    hal::pac::PORT1.pcr10().modify(|w| w.0 = (w.0 & !(0xf << 8)) | (4 << 8));

    const ROUNDS: usize = 4;
    let mut results = [(false, 0u32, false, false); ROUNDS];
    for (round, r) in results.iter_mut().enumerate() {
        let pulse = round < ROUNDS - 1;
        let wakes = can.bus_wakes();
        clear_lp_flag();
        arm_ctimer(pulse);
        let _ = with_timeout(Duration::from_secs(1), can.receive()).await;
        let slept = lp_flag();
        let woke = can.bus_wakes().wrapping_sub(wakes);
        arm_ctimer(false);
        let no_guard = critical_section::with(|cs| !hal::clocks::active_wake_guards(&cs));
        clear_lp_flag();
        Timer::after_millis(100).await;
        *r = (slept, woke, no_guard, lp_flag());
    }

    let mut pass = 0;
    for (round, &(slept, woke, no_guard, slept_after)) in results.iter().enumerate() {
        let expected = if round < ROUNDS - 1 { 1 } else { 0 };
        if slept && woke == expected && no_guard && slept_after {
            pass += 1;
        }
    }
    loop {
        for (round, &(slept, woke, no_guard, slept_after)) in results.iter().enumerate() {
            defmt::info!(
                "round {} (pulse {}): deep sleep {}, bus wake-ups {}, no guard afterwards {}, deep sleep afterwards {}",
                round,
                round < ROUNDS - 1,
                slept,
                woke,
                no_guard,
                slept_after
            );
        }
        defmt::info!("DONE pass={} fail={}", pass, ROUNDS - pass);
        embassy_time::block_for(Duration::from_secs(1));
    }
}
