#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Timer;
use embedded_io_async::Write;
use hal::i2c::controller::{self, I2c, Speed};
use hal::lpuart::{self, BufferedInterruptHandler, Lpuart};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

// LPUART2 and LPI2C2 share LP_FLEXCOMM2 and its interrupt line.
bind_interrupts!(struct Irqs {
    LP_FLEXCOMM2 => BufferedInterruptHandler<peripherals::LPUART2>, controller::InterruptHandler<peripherals::LPI2C2>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    let mut i2c_config = controller::Config::default();
    i2c_config.speed = Speed::Standard;
    // LPI2C2 on FC2_P1/FC2_P0: SCL P4_1 (J8[3]), SDA P4_0 (J8[4]).
    let mut i2c = I2c::new_async(p.LPI2C2, p.P4_1, p.P4_0, Irqs, i2c_config).unwrap();

    let uart_config = lpuart::Config {
        baudrate_bps: 115_200,
        ..Default::default()
    };
    let mut tx_buf = [0u8; 256];
    let mut rx_buf = [0u8; 16];
    // LPUART2 on FC2_P2/FC2_P3: TXD P4_2 (J1[4]), RXD P4_3 (J1[2]).
    let mut uart =
        Lpuart::new_buffered_shared(p.LPUART2, p.P4_2, p.P4_3, Irqs, &mut tx_buf, &mut rx_buf, uart_config).unwrap();

    loop {
        uart.write_all(b"I2C scan:").await.unwrap();
        for addr in 0x08..0x78 {
            if i2c.async_write(addr, &[]).await.is_ok() {
                const HEX: &[u8; 16] = b"0123456789abcdef";
                let line = [b' ', HEX[(addr >> 4) as usize], HEX[(addr & 0xf) as usize]];
                uart.write_all(&line).await.unwrap();
            }
        }
        uart.write_all(b"\r\n").await.unwrap();
        Timer::after_secs(2).await;
    }
}
