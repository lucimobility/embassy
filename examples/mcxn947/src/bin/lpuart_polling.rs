#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::lpuart::{Config, Lpuart};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    defmt::info!("boot");

    let config = Config {
        baudrate_bps: 115_200,
        ..Default::default()
    };

    // LP_FLEXCOMM4 is the FRDM-MCXN947's MCU-Link virtual COM port.
    let lpuart = Lpuart::new_blocking(p.LPUART4, p.P1_9, p.P1_8, config).unwrap();
    let (mut tx, mut rx) = lpuart.split();

    tx.blocking_write(b"Hello world.\r\n").unwrap();
    tx.blocking_write(b"Echoing. Type characters...\r\n").unwrap();

    loop {
        let mut buf = [0u8; 1];
        rx.blocking_read(&mut buf).unwrap();
        tx.blocking_write(&buf).unwrap();
    }
}
