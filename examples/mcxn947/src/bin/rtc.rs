//! RTC on the FRDM-MCXN947, from the 32.768 kHz crystal, with its clock on
//! `RTC_CLKOUT` (P5_3).
//!
//! The CPU runs at 150 MHz from PLL0 on the 24 MHz crystal, so the DWT cycle
//! counter is a crystal-accurate reference:
//!
//! - The RTC's seconds must advance once every 150 M cycles, within OSC32K's
//!   error, and the date and time set must read back.
//! - An alarm two seconds ahead must complete through the `RTC` interrupt.
//! - P5_3, read back through its input buffer, must toggle at 32.768 kHz.
//! - With FRO16K selected instead, the seconds follow FRO16K's (looser) rate.
//!
//! It starts with FRO16K's outputs gated, as after a VBAT power-on: the RTC's
//! register interface needs `clk_16k[3]`, which `Rtc::new` enables.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_embedded_hal::SetConfig;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::clocks::config::{MainClock, Osc32k, Osc32kCap, Osc32kGain, Sosc};
use hal::rtc::{ClkSel, Clkout, Config, DateTime, InterruptHandler, Month, Rtc, Weekday};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    RTC => InterruptHandler<peripherals::RTC0>;
});

const CPU_HZ: f64 = 150e6;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Spin until the RTC's seconds change; returns the DWT cycle count then.
fn next_second(rtc: &Rtc<'_>) -> u32 {
    let start = rtc.now().unwrap().second;
    loop {
        if let Ok(t) = rtc.now()
            && t.second != start
        {
            return DWT::cycle_count();
        }
    }
}

/// The mean RTC second over `n` seconds, in CPU cycles.
fn second_length(rtc: &Rtc<'_>, n: u32) -> f64 {
    let first = next_second(rtc);
    let mut last = first;
    for _ in 0..n {
        last = next_second(rtc);
    }
    last.wrapping_sub(first) as f64 / n as f64
}

/// The frequency of P5_3 over 100 ms, from its rising edges, in hertz.
fn clkout_hz() -> f64 {
    let read = || hal::pac::GPIO5.pdir().read().0 & (1 << 3) != 0;
    let window = (CPU_HZ * 0.1) as u32;
    let start = DWT::cycle_count();
    let mut last = read();
    let (mut first, mut latest, mut edges) = (None, 0u32, 0u32);
    while DWT::cycle_count().wrapping_sub(start) < window {
        let level = read();
        if level && !last {
            let now = DWT::cycle_count();
            first.get_or_insert(now);
            latest = now;
            edges += 1;
        }
        last = level;
    }
    match first {
        Some(first) if edges > 1 => (edges - 1) as f64 * CPU_HZ / latest.wrapping_sub(first) as f64,
        _ => 0.0,
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    config.clock_cfg.osc32k = Some(Osc32k::new(Osc32kCap::from_pf(12).unwrap(), Osc32kGain::EsrRange1));
    let p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    // Start from FRO16K's reset output gates. VBAT keeps FROCLKE across
    // resets, so without this an earlier run's gates would hide whether
    // `Rtc::new` enables the ones the RTC needs.
    hal::pac::VBAT0.froclke().write(|w| w.set_clke(0));

    let rtc_config = Config::default()
        .with_clksel(ClkSel::Clk32768)
        .with_clkout(Clkout::Main);
    let r = Rtc::new_with_clkout(p.RTC0, Irqs, p.P5_3, rtc_config);
    check(r.is_ok(), "RTC on OSC32K with RTC_CLKOUT", &mut pass, &mut fail);
    let (mut rtc, time) = r.unwrap();
    let clke = hal::pac::VBAT0.froclke().read().clke();
    check(
        clke & 0b1001 == 0b1001,
        "Rtc::new gates on clk_16k[0] and clk_16k[3]",
        &mut pass,
        &mut fail,
    );

    let set = DateTime {
        year: 2026,
        month: Month::November,
        day: 30,
        dow: Weekday::Monday,
        hour: 23,
        minute: 59,
        second: 58,
    };
    rtc.set_datetime(set).unwrap();
    let now = time.now().unwrap();
    defmt::info!("set {}, read {}", set, now);
    check(
        now.year == 2026 && now.month == Month::November && now.day == 30 && now.hour == 23 && now.minute == 59,
        "date and time read back",
        &mut pass,
        &mut fail,
    );

    let cycles = second_length(&rtc, 3);
    let ppm = (cycles / CPU_HZ - 1.0) * 1e6;
    defmt::info!(
        "RTC second on OSC32K: {} cycles ({} ppm against the 24 MHz crystal)",
        cycles,
        ppm
    );
    check(
        ppm.abs() < 100.0,
        "RTC seconds follow the 32.768 kHz crystal",
        &mut pass,
        &mut fail,
    );
    let now = time.now().unwrap();
    defmt::info!("after rollover: {}", now);
    check(
        now.month == Month::December && now.day == 1 && now.hour == 0 && now.dow == Weekday::Tuesday,
        "midnight rolls over into 1 December, a Tuesday",
        &mut pass,
        &mut fail,
    );

    // P5_3 is muxed to RTC_CLKOUT; its input buffer lets GPIO5 read it.
    hal::pac::PORT5.pcr3().modify(|w| w.set_ibe(true));
    let hz = clkout_hz();
    defmt::info!("RTC_CLKOUT on P5_3: {} Hz", hz);
    check(
        (hz - 32_768.0).abs() < 5.0,
        "RTC_CLKOUT gives 32.768 kHz",
        &mut pass,
        &mut fail,
    );

    let mut alarm = rtc.now().unwrap();
    alarm.second += 2;
    let start = DWT::cycle_count();
    let r = rtc.wait_for_alarm(alarm).await;
    let waited = DWT::cycle_count().wrapping_sub(start) as f64 / CPU_HZ;
    defmt::info!("alarm at {}: {} after {} s", alarm, r, waited);
    check(
        r.is_ok() && (1.0..=2.1).contains(&waited),
        "alarm fires two seconds ahead",
        &mut pass,
        &mut fail,
    );

    let r = rtc.set_config(&Config::default().with_clksel(ClkSel::Clk16384));
    check(r.is_ok(), "switch to FRO16K", &mut pass, &mut fail);
    rtc.set_datetime(set).unwrap();
    let cycles = second_length(&rtc, 3);
    let ppm = (cycles / CPU_HZ - 1.0) * 1e6;
    defmt::info!("RTC second on FRO16K: {} cycles ({} ppm)", cycles, ppm);
    check(
        ppm.abs() < 60_000.0,
        "RTC seconds follow FRO16K within 6%",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
