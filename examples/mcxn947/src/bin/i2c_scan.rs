#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::i2c::controller::{self, I2c, Speed};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    defmt::info!("I2C scan");

    let mut config = controller::Config::default();
    config.speed = Speed::Standard;

    // LP_FLEXCOMM2 on the FRDM-MCXN947 header: SCL P4_1 (J8[3]), SDA P4_0 (J8[4]).
    let mut i2c = I2c::new_blocking(p.LPI2C2, p.P4_1, p.P4_0, config).unwrap();

    for addr in 0x08..0x78 {
        if i2c.blocking_write(addr, &[]).is_ok() {
            defmt::info!("Device found at addr {:02x}", addr);
        }
    }

    defmt::info!("Scan done");
}
