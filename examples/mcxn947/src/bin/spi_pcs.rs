//! LPSPI1's hardware chip select on the FRDM-MCXN947: PCS0 on P0_27, with
//! SCK P0_25, SDI P0_26 and SDO P0_24 (no wiring needed).
//!
//! The PCS0 pad is read back through its input buffer while transfers run:
//!
//! - It idles high, stays low for the whole of a 128-byte write at 100 kHz,
//!   and is high again afterwards.
//! - Two writes 2 ms apart release it in between.
//! - An `SpiDevice` transaction of a write, a 2 ms delay and another write
//!   holds it low throughout.

#![no_std]
#![no_main]

use core::cell::Cell;

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::yield_now;
use embassy_mcxa as hal;
use embassy_time::Timer;
use embedded_hal_async::spi::{Operation, SpiDevice};
use hal::bind_interrupts;
use hal::peripherals::LPSPI1;
use hal::spi::controller::{self, InterruptHandler, Spi};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    LP_FLEXCOMM1 => InterruptHandler<LPSPI1>;
});

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

fn pcs_high() -> bool {
    hal::pac::GPIO0.pdir().read().0 & (1 << 27) != 0
}

/// Sample PCS0 from its first assertion until `done`; returns the low
/// samples and the high samples between low ones (gaps in the assertion,
/// not the release at the end).
async fn sample(done: &Cell<bool>) -> (u32, u32) {
    while pcs_high() && !done.get() {
        yield_now().await;
    }
    let (mut low, mut gaps, mut pending) = (0, 0, 0);
    while !done.get() {
        if pcs_high() {
            pending += 1;
        } else {
            low += 1;
            gaps += pending;
            pending = 0;
        }
        yield_now().await;
    }
    (low, gaps)
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let mut config = controller::Config::default();
    config.frequency = 100_000;
    let mut spi = Spi::new_async(p.LPSPI1, p.P0_25, p.P0_26, p.P0_24, Irqs, config)
        .unwrap()
        .with_pcs0(p.P0_27);
    hal::pac::GPIO0.pidr().modify(|w| w.set_pid(27, false));
    Timer::after_millis(1).await;
    check(pcs_high(), "PCS0 idles high", &mut pass, &mut fail);

    let data = [0xa5u8; 128];
    let done = Cell::new(false);
    let ((), (low, high)) = join(
        async {
            spi.async_write(&data).await.unwrap();
            done.set(true);
        },
        sample(&done),
    )
    .await;
    defmt::info!(
        "128-byte write: PCS0 low in {} samples, high in {} between them",
        low,
        high
    );
    check(
        low > 100 && high == 0,
        "PCS0 stays low for the whole write",
        &mut pass,
        &mut fail,
    );
    check(pcs_high(), "PCS0 high after the write", &mut pass, &mut fail);

    let done = Cell::new(false);
    let ((), (low, high)) = join(
        async {
            spi.async_write(&data[..32]).await.unwrap();
            Timer::after_millis(2).await;
            spi.async_write(&data[..32]).await.unwrap();
            done.set(true);
        },
        sample(&done),
    )
    .await;
    defmt::info!("two writes 2 ms apart: low {}, high {}", low, high);
    check(
        low > 0 && high > 20,
        "separate writes release PCS0 between them",
        &mut pass,
        &mut fail,
    );

    let done = Cell::new(false);
    let (r, (low, high)) = join(
        async {
            let r = spi
                .transaction(&mut [
                    Operation::Write(&data[..32]),
                    Operation::DelayNs(2_000_000),
                    Operation::Write(&data[..32]),
                ])
                .await;
            done.set(true);
            r
        },
        sample(&done),
    )
    .await;
    defmt::info!("transaction with a 2 ms delay: low {}, high {}", low, high);
    check(
        r.is_ok() && low > 20 && high == 0,
        "a transaction holds PCS0 low throughout",
        &mut pass,
        &mut fail,
    );
    check(pcs_high(), "PCS0 high after the transaction", &mut pass, &mut fail);

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
