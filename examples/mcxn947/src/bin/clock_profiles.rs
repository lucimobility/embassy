//! The MCXN clock profiles on the FRDM-MCXN947, one per boot.
//!
//! The test resets itself between profiles and keeps its results in RAM
//! that the reset leaves alone, then prints them all. It starts at 150 MHz,
//! so the FIRC profile after it has to lower the core rail that boot left at
//! 1.2 V (`ACTIVE_CFG` resets only on a power-on reset). For each profile:
//!
//! - `SCG CSR[SCS]` reports the source;
//! - `FMU0 FCTRL[RWSC]` is exactly the count RM Table 37 gives;
//! - DCDC and LDO_CORE (`ACTIVE_CFG`) and the SRAM timing (`SRAMCTL[VSM]`)
//!   are at the profile's voltage;
//! - FIRC runs only when the profile needs it;
//! - the clock snapshot matches, and the CPU clock measured against the
//!   OSTIMER (on FRO12) is within 2% of it;
//! - CPU1, ELS and PKC are not clocked.
//!
//! A probe that reattaches after each reset halts the core briefly, which
//! upsets the CPU clock measurement, so load it without a session and attach
//! once it has finished:
//!
//! ```sh
//! probe-rs download --chip MCXN947 target/thumbv8m.main-none-eabihf/release/clock_profiles
//! probe-rs reset --chip MCXN947
//! probe-rs attach --chip MCXN947 target/thumbv8m.main-none-eabihf/release/clock_profiles
//! ```

#![no_std]
#![no_main]

use core::mem::MaybeUninit;

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant};
use hal::clocks::CoreVoltage;
use hal::clocks::config::MainClock;
use panic_probe as _;

struct Step {
    name: &'static str,
    clock: MainClock,
    fro_hf: bool,
    voltage: Option<CoreVoltage>,
    hz: u32,
    scs: u32,
    rwsc: u32,
    level: u32,
    firc: bool,
}

const STEPS: [Step; 6] = [
    Step {
        name: "PLL0 150 MHz",
        clock: MainClock::Pll0At150m,
        fro_hf: false,
        voltage: None,
        hz: 150_000_000,
        scs: 5,
        rwsc: 3,
        level: 3,
        firc: true,
    },
    Step {
        name: "FIRC 48 MHz after 1.2 V",
        clock: MainClock::Firc48m,
        fro_hf: false,
        voltage: None,
        hz: 48_000_000,
        scs: 3,
        rwsc: 1,
        level: 1,
        firc: true,
    },
    Step {
        name: "FRO12M, FIRC off",
        clock: MainClock::Fro12m,
        fro_hf: false,
        voltage: None,
        hz: 12_000_000,
        scs: 2,
        rwsc: 0,
        level: 1,
        firc: false,
    },
    Step {
        name: "FRO12M with fro_hf",
        clock: MainClock::Fro12m,
        fro_hf: true,
        voltage: None,
        hz: 12_000_000,
        scs: 2,
        rwsc: 0,
        level: 1,
        firc: true,
    },
    Step {
        name: "FIRC 48 MHz at 1.1 V",
        clock: MainClock::Firc48m,
        fro_hf: false,
        voltage: Some(CoreVoltage::Normal),
        hz: 48_000_000,
        scs: 3,
        rwsc: 1,
        level: 2,
        firc: true,
    },
    Step {
        name: "FIRC 48 MHz back to 1.0 V",
        clock: MainClock::Firc48m,
        fro_hf: false,
        voltage: None,
        hz: 48_000_000,
        scs: 3,
        rwsc: 1,
        level: 1,
        firc: true,
    },
];

/// Kept across the resets: a marker, the next step, and per step the number
/// of failed checks (or u32::MAX if it did not run) and the measured CPU
/// clock.
#[unsafe(link_section = ".uninit.CLOCK_PROFILES")]
static mut RECORD: MaybeUninit<[u32; 2 + 2 * 6]> = MaybeUninit::uninit();
const MAGIC: u32 = 0x434c_4b50;

fn record() -> &'static mut [u32; 14] {
    // SAFETY: only `main` touches RECORD; any bit pattern is valid.
    unsafe { (*core::ptr::addr_of_mut!(RECORD)).assume_init_mut() }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let rec = record();
    if rec[0] != MAGIC || rec[1] as usize > STEPS.len() {
        rec.fill(u32::MAX);
        rec[0] = MAGIC;
        rec[1] = 0;
    }
    let index = rec[1] as usize;
    if index == STEPS.len() {
        report(rec);
    }
    let step = &STEPS[index];

    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = step.clock;
    config.clock_cfg.fro_hf = step.fro_hf;
    config.clock_cfg.core_voltage = step.voltage;
    let _p = hal::init(config);

    let mut fails = 0u32;
    let mut check = |ok: bool, what: &str| {
        if !ok {
            fails += 1;
            defmt::error!("{}: FAIL {}", step.name, what);
        }
    };
    let scg = hal::pac::SCG0;
    let spc = hal::pac::SPC0;
    check(scg.csr().read().0 >> 24 & 0xf == step.scs, "SCS");
    check(
        u32::from(hal::pac::FMU0.fctrl().read().rwsc()) == step.rwsc,
        "flash wait states",
    );
    let active = spc.active_cfg().read().0;
    check(
        active >> 10 & 3 == step.level && active >> 2 & 3 == step.level,
        "ACTIVE_CFG levels",
    );
    check(spc.sramctl().read().0 & 3 == step.level, "SRAMCTL VSM");
    check(scg.firccsr().read().0 & 1 == step.firc as u32, "FIRC enable");
    let clocks = hal::clocks::with_clocks(|c| *c).unwrap();
    check(clocks.cpu_system_clk.frequency == step.hz, "snapshot system clock");
    check(clocks.slow_clk.frequency == step.hz / 4, "snapshot slow clock");
    check(clocks.fro_hf.is_some() == step.firc, "snapshot fro_hf");
    let syscon = hal::pac::SYSCON0;
    check(syscon.cpuctrl().read().0 & (1 << 3) == 0, "CPU1 clock gated");
    let ahb2 = syscon.ahbclkctrl2().read();
    check(!ahb2.els() && !ahb2.pkc(), "ELS and PKC gated");

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    let start = Instant::now();
    let c0 = DWT::cycle_count();
    while start.elapsed() < Duration::from_millis(200) {}
    let cycles = DWT::cycle_count().wrapping_sub(c0);
    let hz = (u64::from(cycles) * 1_000_000 / start.elapsed().as_micros()) as u32;
    check(hz.abs_diff(step.hz) < step.hz / 50, "measured CPU clock");

    rec[2 + 2 * index] = fails;
    rec[3 + 2 * index] = hz;
    rec[1] = index as u32 + 1;
    cortex_m::peripheral::SCB::sys_reset();
}

fn report(rec: &mut [u32; 14]) -> ! {
    let mut pass = 0;
    let mut fail = 0;
    for (i, step) in STEPS.iter().enumerate() {
        let (fails, hz) = (rec[2 + 2 * i], rec[3 + 2 * i]);
        if fails == 0 {
            pass += 1;
            defmt::info!("PASS {}: CPU measured at {} Hz", step.name, hz);
        } else {
            fail += 1;
            defmt::error!("FAIL {}: {} checks failed, CPU measured at {} Hz", step.name, fails, hz);
        }
    }
    rec[0] = 0;
    defmt::info!("DONE pass={} fail={}", pass, fail);
    loop {
        cortex_m::asm::wfe();
    }
}
