//! Deep Power Down on the FRDM-MCXN947, over three boots:
//!
//! 1. After a reset other than a wake-up, arm the RTC alarm 2 s ahead and
//!    enter Deep Power Down, waking on the RTC and retaining RAMA
//!    bank 0, where a record of the test lives.
//! 2. After the wake-up, check that the RTC reached the alarm time and that
//!    the record survived, and release the pads. Then enter Deep Power Down
//!    again, waking on a falling edge of P1_8 (`WUU_P10`, the VCOM
//!    receive line from the MCU-Link) with the RTC 20 s ahead as a fallback.
//! 3. Send any byte to the board's serial port within 20 s. On the wake-up,
//!    check that the RTC alarm time has not come.
//!
//! The reset registers of each wake-up boot are logged. With the CMPA set for
//! dual-image boot (`FLASH_REMAP_SIZE`), as on the board this was checked on,
//! the boot ROM follows the wake-up reset with a software reset: `SRS` reads
//! software and warm reset, `SSRS` adds a voltage detect, and the warm reset
//! clears the WUU's pin flags and the pad isolation.
//!
//! The probe loses the chip at each Deep Power Down; attach after the third
//! boot to read the result.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Timer;
use hal::clocks::config::{Osc32k, Osc32kCap, Osc32kGain};
use hal::deep_power_down::{self, DeepPowerDown, Edge, WakeModule};
use hal::gpio::Pull;
use hal::reset_reason::reset_reason;
use hal::rtc::{self, ClkSel, DateTime, Month, Rtc, Weekday};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    RTC => rtc::InterruptHandler<peripherals::RTC0>;
});

/// Kept in RAMA0 across Deep Power Down: marker, stage, pass and fail counts,
/// and the RTC alarm time in seconds since midnight. With flip-link the
/// stack grows down from below `.data` towards the start of RAM, so it does
/// not reach this far.
const RECORD: *mut [u32; 11] = 0x2000_0100 as *mut [u32; 11];
const MAGIC: u32 = 0x4450_4430;

fn record() -> &'static mut [u32; 11] {
    // SAFETY: only `main` touches RECORD, which nothing else uses; any bit
    // pattern is a valid [u32; 11].
    unsafe { &mut *RECORD }
}

fn check(rec: &mut [u32; 11], ok: bool, what: &str) {
    if ok {
        rec[2] += 1;
        defmt::info!("PASS {}", what);
    } else {
        rec[3] += 1;
        defmt::error!("FAIL {}", what);
    }
}

fn seconds(t: &DateTime) -> u32 {
    u32::from(t.hour) * 3600 + u32::from(t.minute) * 60 + u32::from(t.second)
}

fn at(start: DateTime, s: u32) -> DateTime {
    DateTime {
        hour: (s / 3600) as u8,
        minute: (s / 60 % 60) as u8,
        second: (s % 60) as u8,
        ..start
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // A window for the probe after every reset.
    cortex_m::asm::delay(36_000_000);
    // Raw CMC SRS and SSRS, WUU PF and SPC SC as this boot found them.
    let raw = [
        hal::pac::CMC0.srs().read().0,
        hal::pac::CMC0.ssrs().read().0,
        deep_power_down::wake_pins(),
        hal::pac::SPC0.sc().read().0,
    ];
    let woke = reset_reason().is_wakeup();
    let isolated = deep_power_down::pads_isolated();

    let mut config = hal::config::Config::default();
    config.clock_cfg.osc32k = Some(Osc32k::new(Osc32kCap::from_pf(12).unwrap(), Osc32kGain::EsrRange1));
    let p = hal::init(config);
    let (mut rtc, _time) = Rtc::new(p.RTC0, Irqs, rtc::Config::default().with_clksel(ClkSel::Clk32768)).unwrap();

    let rec = record();
    let rec_addr = rec.as_ptr() as u32;
    // A record from a run that ended long ago, or never finished, starts
    // the test again.
    let now = rtc.now().unwrap();
    let stage = if rec[0] == MAGIC && seconds(&now) <= rec[4] + 30 {
        rec[1]
    } else {
        0
    };
    defmt::info!(
        "boot: stage {}, wake-up reset {}, pads isolated {}, SRS {=u32:x}, SSRS {=u32:x}",
        stage,
        woke,
        isolated,
        raw[0],
        raw[1]
    );

    match stage {
        0 => {
            *rec = [MAGIC, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0];
            check(rec, rec_addr < 0x2000_8000, "the record is in RAMA");
            let start = DateTime {
                year: 2026,
                month: Month::December,
                day: 9,
                dow: Weekday::Wednesday,
                hour: 12,
                minute: 0,
                second: 0,
            };
            rtc.set_datetime(start).unwrap();
            rec[4] = seconds(&start) + 2;
            rtc.arm_alarm(at(start, rec[4])).unwrap();
            defmt::info!("entering Deep Power Down until the RTC alarm");
            Timer::after_millis(50).await;
            let r = DeepPowerDown::new()
                .wake_on_module(WakeModule::Rtc)
                .retain_rama(0b0001)
                .enter();
            defmt::error!("did not enter: {}", r);
        }
        1 => {
            rec[5..7].copy_from_slice(&raw[..2]);
            check(rec, true, "woke from Deep Power Down with RAMA retained");
            check(
                rec,
                (rec[4]..=rec[4] + 1).contains(&seconds(&now)),
                "the RTC alarm woke the chip at its time",
            );
            deep_power_down::release_isolation();
            check(rec, !deep_power_down::pads_isolated(), "the pads are released");

            rec[1] = 2;
            rec[4] = seconds(&now) + 20;
            rtc.arm_alarm(at(now, rec[4])).unwrap();
            defmt::info!("entering Deep Power Down until a byte arrives on VCOM (P1_8)");
            Timer::after_millis(50).await;
            let r = DeepPowerDown::new()
                .wake_on_pin(p.P1_8, Edge::Falling, Pull::Up)
                .wake_on_module(WakeModule::Rtc)
                .retain_rama(0b0001)
                .enter();
            defmt::error!("did not enter: {}", r);
        }
        _ => {
            rec[7..11].copy_from_slice(&raw);
            defmt::info!(
                "stage 1 boot: SRS {=u32:x} SSRS {=u32:x}; stage 2 boot: SRS {=u32:x} SSRS {=u32:x} PF {=u32:x} SC {=u32:x}",
                rec[5],
                rec[6],
                rec[7],
                rec[8],
                rec[9],
                rec[10]
            );
            let pins = deep_power_down::wake_pins();
            defmt::info!("wake pins {=u32:x}", pins);
            check(
                rec,
                seconds(&now) < rec[4],
                "a falling edge on P1_8 woke the chip before the fallback alarm",
            );
            if pins & deep_power_down::wake_bit::<peripherals::P1_8>() != 0 {
                defmt::info!("wake_pins names P1_8");
            } else {
                defmt::info!("wake_pins is clear: the boot ROM's warm reset cleared the WUU");
            }
            deep_power_down::clear_wake_pins();
            deep_power_down::release_isolation();
            // Nothing reads the record again in this boot.
            // SAFETY: a plain store to the record.
            unsafe { core::ptr::write_volatile(&mut rec[0], 0) };
        }
    }

    loop {
        defmt::info!("DONE pass={} fail={}", rec[2], rec[3]);
        Timer::after_secs(1).await;
    }
}
