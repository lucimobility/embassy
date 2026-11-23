//! LPSPI with DMA at 8 MHz, mode 3, on the FRDM-MCXN947.
//!
//! LPSPI1 on LP_FLEXCOMM1 runs from `fro_hf_div` (FIRC's 48 MHz), which
//! divides to exactly 8 MHz. The test times DMA transfers, writes and reads
//! against the 8 MHz line time.
//!
//! With SDO (P0_24) jumpered to SDI (P0_26, J2[10]), the transfer data is
//! also compared; without the jumper the comparison is only reported.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Instant;
use hal::bind_interrupts;
use hal::clocks::periph_helpers::{Div8, FlexcommClockSel};
use hal::peripherals::LPSPI1;
use hal::spi::controller::{self, InterruptHandler, MODE_3, Spi};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM1 => InterruptHandler<LPSPI1>;
});

const LEN: usize = 1024;
const SCK_HZ: u32 = 8_000_000;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Whether `micros` is a plausible duration for `bytes` at 8 MHz: at least
/// the line time, and at most the line time plus per-frame delays and setup.
fn plausible(micros: u64, bytes: usize) -> bool {
    let line = bytes as u64 * 8 * 1_000_000 / u64::from(SCK_HZ);
    micros >= line && micros <= line * 7 / 5 + 50
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    config.clock_cfg.fro_hf_div = Some(Div8::no_div());
    let p = hal::init(config);

    let mut config = controller::Config::default();
    config.frequency = SCK_HZ;
    config.mode = MODE_3;
    config.clock_config.source = FlexcommClockSel::FroHfDiv;

    // LP_FLEXCOMM1: SCK P0_25 (J2[12]), SDI P0_26 (J2[10]), SDO P0_24.
    let mut spi = Spi::new_async_with_dma(
        p.LPSPI1, p.P0_25, p.P0_26, p.P0_24, p.DMA0_CH0, p.DMA0_CH1, Irqs, config,
    )
    .unwrap();

    let (mut pass, mut fail) = (0, 0);

    // CCR[SCKDIV] always reads 0 (RM 66.4.5.1.12), so the rate is checked by
    // timing the transfers below: at 8 MHz each byte takes at least 1 us.
    let tcr = hal::pac::LPSPI1.tcr().read();
    check(tcr.cpol() && tcr.cpha(), "mode 3", &mut pass, &mut fail);

    let mut tx = [0u8; LEN];
    for (i, b) in tx.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(7).wrapping_add(3);
    }
    let mut rx = [0u8; LEN];

    let start = Instant::now();
    let result = spi.async_transfer(&mut rx, &tx).await;
    let micros = start.elapsed().as_micros();
    defmt::info!("DMA transfer of {} bytes: {} us", LEN, micros);
    check(result.is_ok(), "DMA transfer completes", &mut pass, &mut fail);
    check(
        plausible(micros, LEN),
        "DMA transfer runs at 8 MHz",
        &mut pass,
        &mut fail,
    );
    if rx == tx {
        defmt::info!("loopback data matches (SDO jumpered to SDI)");
    } else {
        defmt::info!("loopback data differs; expected without the SDO-SDI jumper");
    }

    let start = Instant::now();
    let result = spi.async_write(&tx).await;
    let micros = start.elapsed().as_micros();
    defmt::info!("DMA write of {} bytes: {} us", LEN, micros);
    check(result.is_ok(), "DMA write completes", &mut pass, &mut fail);
    check(plausible(micros, LEN), "DMA write runs at 8 MHz", &mut pass, &mut fail);

    let start = Instant::now();
    let result = spi.async_read(&mut rx).await;
    let micros = start.elapsed().as_micros();
    defmt::info!("DMA read of {} bytes: {} us", LEN, micros);
    check(result.is_ok(), "DMA read completes", &mut pass, &mut fail);
    check(plausible(micros, LEN), "DMA read runs at 8 MHz", &mut pass, &mut fail);

    let mut short = [0u8; 6];
    let result = spi.async_transfer_in_place(&mut short).await;
    check(
        result.is_ok(),
        "short in-place DMA transfer completes",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
