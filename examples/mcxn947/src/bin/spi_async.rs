#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Timer;
use hal::bind_interrupts;
use hal::peripherals::LPSPI1;
use hal::spi::controller::{self, InterruptHandler, Spi};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM1 => InterruptHandler<LPSPI1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    defmt::info!("SPI loopback: connect P0_24 (SDO) to P0_26 (SDI, J2[10])");

    let mut config = controller::Config::default();
    config.frequency = 1_000_000;

    // LP_FLEXCOMM1: SCK P0_25 (J2[12]), SDI P0_26, SDO P0_24.
    let mut spi = Spi::new_async(p.LPSPI1, p.P0_25, p.P0_26, p.P0_24, Irqs, config).unwrap();

    let tx = [0x55u8, 0xaa, 0x0f, 0xf0];
    loop {
        let mut rx = [0u8; 4];
        spi.async_transfer(&mut rx, &tx).await.unwrap();
        if rx == tx {
            defmt::info!("loopback ok: {:02x}", rx);
        } else {
            defmt::warn!("loopback mismatch: sent {:02x}, got {:02x}", tx, rx);
        }
        Timer::after_secs(1).await;
    }
}
