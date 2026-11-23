#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embedded_io_async::Write;
use hal::lpuart::{BufferedInterruptHandler, Config, Lpuart};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM4 => BufferedInterruptHandler<peripherals::LPUART4>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    let config = Config {
        baudrate_bps: 115_200,
        rx_fifo_watermark: 0,
        tx_fifo_watermark: 0,
        ..Default::default()
    };

    let mut tx_buf = [0u8; 256];
    let mut rx_buf = [0u8; 256];

    // LP_FLEXCOMM4 is the FRDM-MCXN947's MCU-Link virtual COM port.
    let mut uart = Lpuart::new_buffered(p.LPUART4, p.P1_9, p.P1_8, Irqs, &mut tx_buf, &mut rx_buf, config).unwrap();
    let (tx, rx) = uart.split_ref();

    tx.write_all(b"Hello buffered LPUART.\r\n").await.unwrap();
    tx.write_all(b"Type characters to echo them back.\r\n").await.unwrap();

    let mut buf = [0u8; 4];
    loop {
        let used = rx.read(&mut buf).await.unwrap();
        tx.write_all(&buf[..used]).await.unwrap();
    }
}
