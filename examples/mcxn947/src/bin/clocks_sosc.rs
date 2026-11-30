//! The 24 MHz crystal (SOSC) on the FRDM-MCXN947 as `clk_in` and as PLL0's
//! reference.
//!
//! The CPU runs at 150 MHz from PLL0 on the crystal. LPTMR0 counts `clk_in`
//! (`PSR[PCS]` = 3) for a fixed number of CPU cycles, timed with the DWT cycle
//! counter: both come from the crystal, so the count must match 24/150 of the
//! cycles almost exactly, which a FIRC-referenced PLL0 would not. The same
//! measurement of FRO12M (`PCS` = 0) reports that oscillator's error against
//! the crystal.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clocks::config::{MainClock, Sosc};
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

/// LPTMR0's counter, latched by a write to `CNR`.
fn lptmr_count() -> u32 {
    let lptmr = hal::pac::LPTMR0;
    lptmr.cnr().write(|w| w.set_counter(0));
    lptmr.cnr().read().counter()
}

/// Count LPTMR0's prescaler clock `pcs` for `cycles` CPU cycles; returns the
/// clock's frequency in hertz.
fn measure(pcs: u8, cycles: u32) -> f64 {
    let lptmr = hal::pac::LPTMR0;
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
    let start_count = lptmr_count();
    let start = DWT::cycle_count();
    while DWT::cycle_count().wrapping_sub(start) < cycles {}
    let end_count = lptmr_count();
    let elapsed = DWT::cycle_count().wrapping_sub(start);
    lptmr.csr().write(|w| w.set_ten(false));
    end_count.wrapping_sub(start_count) as f64 * CPU_HZ as f64 / elapsed as f64
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    let _p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    let clocks = hal::clocks::with_clocks(|c| *c).unwrap();
    defmt::info!(
        "main_clk {} Hz, clk_in {} Hz, pll0 {} Hz",
        clocks.main_clk.frequency,
        clocks.clk_in.map(|c| c.frequency),
        clocks.pll0_clk.map(|c| c.frequency)
    );
    check(
        clocks.clk_in.map(|c| c.frequency) == Some(24_000_000),
        "clk_in reported at 24 MHz",
        &mut pass,
        &mut fail,
    );
    check(
        clocks.main_clk.frequency == CPU_HZ && clocks.pll0_clk.map(|c| c.frequency) == Some(CPU_HZ),
        "main_clk at 150 MHz from PLL0",
        &mut pass,
        &mut fail,
    );
    let scg = hal::pac::SCG0;
    let csr = scg.sosccsr().read();
    check(
        csr.soscen() && csr.soscvld() && !csr.soscerr(),
        "SOSC enabled and valid",
        &mut pass,
        &mut fail,
    );
    check(
        scg.apllctrl().read().source().to_bits() == 0,
        "PLL0 referenced to SOSC",
        &mut pass,
        &mut fail,
    );

    // 100 ms windows. A one-count quantization is about 4 ppm of clk_in.
    let window = CPU_HZ / 10;
    let clk_in = measure(3, window);
    let ppm = (clk_in / 24e6 - 1.0) * 1e6;
    defmt::info!("clk_in measured {} Hz ({} ppm against the CPU)", clk_in, ppm);
    check(ppm.abs() < 20.0, "clk_in locked to the CPU clock", &mut pass, &mut fail);

    // CLOCK_CTRL[FRO12MHZ_ENA] gates FRO12M to the LPTMRs.
    hal::pac::SYSCON0.clock_ctrl().modify(|w| w.set_fro12mhz_ena(true));
    let fro12m = measure(0, window);
    let fro_ppm = (fro12m / 12e6 - 1.0) * 1e6;
    defmt::info!("FRO12M measured {} Hz ({} ppm against the crystal)", fro12m, fro_ppm);
    check(
        fro_ppm.abs() < 20_000.0,
        "FRO12M within 2% of the crystal",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
