//! Initial MCXN primary-core startup.

use crate::Peripherals;
use crate::interrupt::InterruptExt;

/// Initialize CPU0's clocks, GPIO, the OSTIMER time driver and DMA once.
pub fn init(config: crate::config::Config) -> Peripherals {
    critical_section::with(|_| {
        // ERR051379: with ECC and automatic clock gating both enabled, reads
        // that are misaligned or consecutive across block boundaries within
        // a RAM can return incorrect data. ECC resets enabled for RAMA and
        // RAMX, which also reset with automatic clock gating enabled, so
        // keep their clocks running.
        crate::pac::SYSCON0.autoclkgateoverridec().modify(|w| {
            w.set_rama(true);
            w.set_ramx(true);
        });
        crate::clocks::init(config.clock_cfg).unwrap();
        let peripherals = Peripherals::take();
        crate::clocks::init_gpio_clocks().unwrap();
        // The async GPIO driver routes every pin to the port's first interrupt line.
        for irq in [
            crate::interrupt::GPIO00,
            crate::interrupt::GPIO10,
            crate::interrupt::GPIO20,
            crate::interrupt::GPIO30,
            crate::interrupt::GPIO40,
            crate::interrupt::GPIO50,
        ] {
            irq.set_priority(config.gpio_interrupt_priority);
        }
        crate::init_time_driver(config.time_interrupt_priority);
        crate::dma::init();
        peripherals
    })
}
