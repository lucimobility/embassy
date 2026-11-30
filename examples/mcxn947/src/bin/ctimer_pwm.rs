//! CTIMER1 PWM on the FRDM-MCXN947: CT1_MAT0 to CT1_MAT2 on P3_10 to P3_12.
//!
//! Three PWM outputs share match channel 3 as the period. The test reads the
//! pads back through their input buffers and GPIO3's `PDIR`, so no wiring or
//! instrument is needed: the DWT cycle counter times each transition, which
//! gives the duty cycle and the frequency.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Duration;
use embedded_hal::pwm::SetDutyCycle;
use hal::clocks::periph_helpers::{CTimerClockSel, Div8};
use hal::ctimer::pwm::{Config as PwmConfig, TriplePwm};
use hal::ctimer::{CTimer, Config};
use panic_probe as _;

const PINS: [u32; 3] = [10, 11, 12];

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Enable the input buffer of PORT3 pad `pin` and GPIO3's input for it, so
/// `PDIR` follows the PWM.
fn enable_input(pin: u32) {
    let pcr = (0x4011_9000 + 0x80 + 4 * pin) as *mut u32;
    // SAFETY: PORT3 PCRn is a valid register; only IBE (bit 12) changes.
    unsafe { pcr.write_volatile(pcr.read_volatile() | 1 << 12) };
    hal::pac::GPIO3.pidr().modify(|w| w.0 &= !(1 << pin));
}

const CPU_HZ: f32 = 150e6;

/// Watch GPIO3 pad `pin` for 50 ms, timing its transitions with the DWT
/// cycle counter: the duty cycle in percent and the frequency in hertz, over
/// the whole periods between the first and last rising edges. A pad with no
/// edges reads 0% or 100%.
fn measure(pin: u32) -> (f32, f32) {
    let read = || hal::pac::GPIO3.pdir().read().0 & (1 << pin) != 0;
    let window = (CPU_HZ * 0.05) as u32;
    let start = DWT::cycle_count();
    let mut last = read();
    let (mut first_rise, mut last_rise, mut rise) = (None, 0u32, 0u32);
    let (mut high, mut high_at_last_rise, mut periods) = (0u32, 0u32, 0u32);
    loop {
        let level = read();
        let now = DWT::cycle_count();
        if level != last {
            if level {
                if first_rise.is_some() {
                    periods += 1;
                    high_at_last_rise = high;
                } else {
                    first_rise = Some(now);
                }
                last_rise = now;
                rise = now;
            } else if first_rise.is_some() {
                high += now.wrapping_sub(rise);
            }
            last = level;
        }
        if now.wrapping_sub(start) >= window {
            break;
        }
    }
    match first_rise {
        Some(first) if periods > 0 => {
            let span = last_rise.wrapping_sub(first) as f32;
            (high_at_last_rise as f32 * 100.0 / span, periods as f32 * CPU_HZ / span)
        }
        _ => (if last { 100.0 } else { 0.0 }, 0.0),
    }
}

fn near(v: f32, expected: f32, tolerance: f32) -> bool {
    (v - expected).abs() <= tolerance
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let mut p = hal::init(config);
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    let (mut pass, mut fail) = (0, 0);

    for (source, name, freq) in [
        (CTimerClockSel::Fro12m, "FRO12M", 1_000u16),
        (CTimerClockSel::Pll0, "PLL0", 20_000),
        (CTimerClockSel::FroHf, "FRO_HF", 10_000),
    ] {
        let mut ctimer_config = Config::default();
        ctimer_config.source = source;
        ctimer_config.div = Div8::no_div();
        let ctimer = CTimer::new(p.CTIMER1.reborrow(), ctimer_config).unwrap();
        let mut pwm_config = PwmConfig::default();
        pwm_config.freq = freq;
        pwm_config.duty_cycle = 50;
        let pwm = TriplePwm::new(
            ctimer,
            p.CTIMER1_CH0.reborrow(),
            p.CTIMER1_CH1.reborrow(),
            p.CTIMER1_CH2.reborrow(),
            p.CTIMER1_CH3.reborrow(),
            p.P3_10.reborrow(),
            p.P3_11.reborrow(),
            p.P3_12.reborrow(),
            pwm_config,
        )
        .unwrap();
        for pin in PINS {
            enable_input(pin);
        }

        for (i, pin) in PINS.iter().enumerate() {
            let (duty, hz) = measure(*pin);
            defmt::info!(
                "{} {} Hz, 50%: CT1_MAT{} (P3_{}) {}% at {} Hz",
                name,
                freq,
                i,
                pin,
                duty,
                hz
            );
            check(
                near(duty, 50.0, 0.5) && near(hz, freq as f32, freq as f32 * 0.01),
                "PWM at the configured frequency and 50% duty",
                &mut pass,
                &mut fail,
            );
        }

        let (mut pwm0, mut pwm1, mut pwm2) = pwm.split();
        pwm0.set_duty_cycle_percent(25).unwrap();
        pwm1.set_duty_cycle_percent(50).unwrap();
        pwm2.set_duty_cycle_percent(75).unwrap();
        // New duty cycles take effect at the end of the current period.
        embassy_time::block_for(Duration::from_millis(2));
        for (i, (pin, expected)) in PINS.iter().zip([25.0, 50.0, 75.0]).enumerate() {
            let (duty, hz) = measure(*pin);
            defmt::info!(
                "{} after split: CT1_MAT{} {}% at {} Hz (set {}%)",
                name,
                i,
                duty,
                hz,
                expected
            );
            check(
                near(duty, expected, 0.5),
                "duty cycle follows set_duty_cycle_percent",
                &mut pass,
                &mut fail,
            );
        }
        pwm0.set_duty_cycle_fully_off().unwrap();
        pwm2.set_duty_cycle_fully_on().unwrap();
        // New duty cycles take effect at the end of the current period.
        embassy_time::block_for(Duration::from_millis(2));
        let (off, _) = measure(PINS[0]);
        let (on, _) = measure(PINS[2]);
        defmt::info!("{} fully off: {}%, fully on: {}%", name, off, on);
        check(
            off == 0.0 && on == 100.0,
            "fully off and fully on",
            &mut pass,
            &mut fail,
        );
    }

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
