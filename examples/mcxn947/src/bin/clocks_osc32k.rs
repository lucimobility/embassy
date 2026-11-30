//! The 32.768 kHz crystal (OSC32K) on the FRDM-MCXN947 in normal mode with
//! the internal load capacitors.
//!
//! The CPU runs at 150 MHz from PLL0 on the 24 MHz crystal, so the DWT cycle
//! counter is crystal-accurate. LPTMR0 counts `32K_CLK` (`PSR[PCS]` = 2) for
//! one second of CPU cycles, which gives OSC32K's frequency error in ppm
//! against the 24 MHz crystal.
//!
//! VBAT keeps OSC32K running across resets: the first run after a VBAT power
//! cycle starts it, and later runs with the same settings adopt it.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clocks::Osc32kStatus;
use hal::clocks::config::{MainClock, Osc32k, Osc32kCap, Osc32kGain, Sosc};
use hal::pac::lptmr::Pcs;
use panic_probe as _;

const CPU_HZ: u32 = 150_000_000;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Count LPTMR0's prescaler clock `pcs` for `cycles` CPU cycles; returns the
/// clock's frequency in hertz.
fn measure(pcs: u8, cycles: u32) -> f64 {
    let lptmr = hal::pac::LPTMR0;
    let count = || {
        lptmr.cnr().write(|w| w.set_counter(0));
        lptmr.cnr().read().counter()
    };
    lptmr.csr().write(|w| w.set_ten(false));
    lptmr.psr().write(|w| {
        w.set_pcs(Pcs::from_bits(pcs));
        w.set_pbyp(true);
    });
    lptmr.cmr().write(|w| w.set_compare(u32::MAX));
    lptmr.csr().write(|w| {
        w.set_tfc(true);
        w.set_ten(true);
    });
    // Align the window to a counter edge.
    let first = count();
    while count() == first {}
    let start_count = count();
    let start = DWT::cycle_count();
    while DWT::cycle_count().wrapping_sub(start) < cycles {}
    let mut end_count = count();
    while count() == end_count {}
    end_count = count();
    let elapsed = DWT::cycle_count().wrapping_sub(start);
    lptmr.csr().write(|w| w.set_ten(false));
    end_count.wrapping_sub(start_count) as f64 * CPU_HZ as f64 / elapsed as f64
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let cap = Osc32kCap::from_pf(12).unwrap();
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    config.clock_cfg.osc32k = Some(Osc32k::new(cap, Osc32kGain::EsrRange1));
    let _p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    let clocks = hal::clocks::with_clocks(|c| *c).unwrap();
    defmt::info!(
        "osc32k {} ({})",
        clocks.osc32k.map(|c| c.frequency),
        clocks.osc32k_status
    );
    check(
        matches!(clocks.osc32k_status, Osc32kStatus::Requested | Osc32kStatus::Restarted),
        "OSC32K runs with the requested settings",
        &mut pass,
        &mut fail,
    );
    let vbat = hal::pac::VBAT0;
    let ctla = vbat.oscctla().read().0;
    let ctlb = vbat.oscctlb().read().0;
    defmt::info!(
        "OSCCTLA {:08x} OSCCTLB {:08x} STATUSA {:08x}",
        ctla,
        ctlb,
        vbat.statusa().read().0
    );
    check(
        ctlb & 0xf_ffff == !ctla & 0xf_ffff,
        "OSCCTLB holds the inverse of OSCCTLA",
        &mut pass,
        &mut fail,
    );
    check(
        (ctla >> 16) & 0b11 == 0 && ctla & (1 << 7) != 0 && (ctla >> 8) & 0xf == 6 && (ctla >> 12) & 0xf == 6,
        "normal mode with 12 pF on both pins",
        &mut pass,
        &mut fail,
    );

    let hz = measure(2, CPU_HZ);
    let ppm = (hz / 32_768.0 - 1.0) * 1e6;
    defmt::info!("32K_CLK measured {} Hz ({} ppm against the 24 MHz crystal)", hz, ppm);
    check(
        ppm.abs() < 500.0,
        "32K_CLK runs from the 32.768 kHz crystal",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
