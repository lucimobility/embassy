//! CMP0 on the FRDM-MCXN947: the threshold DAC, P1_3 (`CMP0_IN1`) and edge
//! interrupts.
//!
//! - Threshold: OPAMP0, as an inverting stage on its 0.52 V reference, drives
//!   CMP0's positive input 5 (`OPAMP0_INT`). ADC1 measures that voltage, and a
//!   sweep of the CMP0 DAC must switch COUT within two codes of it. The
//!   voltage is 0.52 V with OPAMP0_INN floating and `(1 + G) * 0.52 V` with
//!   it grounded, so the test holds either way.
//! - P1_3 against the DAC at `VDD/2`, driven by the pad's pull-up and
//!   pull-down: COUT level, async rising and falling edges through the
//!   `HSCMP0` interrupt, and the FRO16K filter.
//! - SPC power on construction and power-down on drop.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_mcxa as hal;
use embassy_mcxa::Peri;
use embassy_time::{Duration, Instant, Timer};
use hal::adc::{self, Adc, AnyAdcPin, Command, CommandConfig, ReferenceVoltage, Trigger};
use hal::clocks::periph_helpers::{AdcClockSel, Div8};
use hal::cmp::{self, Cmp, DacInput, Filter, PinInput, SampleCount};
use hal::opamp::{Config as OpampConfig, Gain, Opamp, Reference};
use hal::pac::adc::{CalAvgs, Sts};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    HSCMP0 => cmp::InterruptHandler<peripherals::CMP0>;
});

const VDD: f32 = 3.3;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Set PORT1 pad `pin`'s pull: `Some(true)` up, `Some(false)` down, `None` off.
fn set_pull(pin: u32, pull: Option<bool>) {
    let pcr = (0x4011_7000 + 0x80 + 4 * pin) as *mut u32;
    // SAFETY: PORT1 PCRn is a valid register; only PE (bit 1) and PS
    // (bit 0) change, on a pad the CMP driver set to analog.
    unsafe {
        let v = pcr.read_volatile() & !0b11;
        let bits = match pull {
            Some(true) => 0b11,
            Some(false) => 0b10,
            None => 0,
        };
        pcr.write_volatile(v | bits);
    }
}

/// Convert one channel with a fresh, calibrated ADC and return volts.
fn measure<T: adc::Instance>(adc: Peri<'_, T>, channel: Peri<'_, AnyAdcPin<T>>) -> f32 {
    let commands = [Command::new_single(
        channel,
        CommandConfig {
            averaging: CalAvgs::Average16,
            sample_time: Sts::Sample131p5,
            resolution: true,
            ..Default::default()
        },
    )];
    let config = adc::Config {
        reference_voltage_source: ReferenceVoltage::VddaAnaPin,
        calibration_average_mode: CalAvgs::Average128,
        source: AdcClockSel::FroHf,
        div: Div8::no_div(),
        ..Default::default()
    };
    let mut adc = Adc::new_blocking(adc, &commands, &[Trigger::default()], config).unwrap();
    adc.do_offset_calibration().unwrap();
    adc.do_auto_calibration().unwrap();
    adc.do_software_trigger(0b0001).unwrap();
    let c = loop {
        if let Ok(c) = adc.try_get_conversion() {
            break c;
        }
    };
    c.conv_value as f32 / 65536.0 * VDD
}

/// COUT once the comparator has primed.
fn settled_output<M: cmp::Mode>(cmp: &Cmp<'_, M>) -> bool {
    loop {
        match cmp.is_high() {
            Ok(high) => return high,
            Err(cmp::Error::NotReady) => {}
            Err(e) => defmt::panic!("{}", e),
        }
    }
}

/// The DAC voltage for `code`: `VDD * (code + 1) / 256`.
fn dac_volts(code: u8) -> f32 {
    VDD * (code as f32 + 1.0) / 256.0
}

fn spc_cmp0_powered() -> bool {
    hal::pac::SPC0.active_cfg1().read().0 & (1 << 16 | 1 << 20) == (1 << 16 | 1 << 20)
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let mut p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    // Threshold: sweep the DAC across OPAMP0_INT.
    for gain in [Gain::X1, Gain::X2] {
        let opamp = Opamp::new_inverting_with_reference(
            p.OPAMP0.reborrow(),
            p.P4_12.reborrow(),
            p.P4_15.reborrow(),
            Reference::V0p52,
            gain,
            OpampConfig::default(),
        )
        .unwrap();
        let volts = measure(p.ADC1.reborrow(), opamp.int_adc1());
        let mut cmp = Cmp::new_blocking(
            p.CMP0.reborrow(),
            opamp.cmp_input(),
            DacInput::new(0),
            cmp::Config::default(),
        )
        .unwrap();
        check(
            spc_cmp0_powered(),
            "CMP0 and its DAC powered in SPC",
            &mut pass,
            &mut fail,
        );
        let mut switch = None;
        for code in 0..=255u8 {
            cmp.disable();
            cmp.set_dac_code(code).unwrap();
            cmp.enable();
            if !settled_output(&cmp) {
                switch = Some(code);
                break;
            }
        }
        let expected = volts / VDD * 256.0 - 1.0;
        match switch {
            Some(code) => defmt::info!(
                "OPAMP0_INT {} V (ADC1); COUT goes low at DAC code {} ({} V), expected about {}",
                volts,
                code,
                dac_volts(code),
                expected
            ),
            None => defmt::info!("OPAMP0_INT {} V (ADC1); COUT stayed high", volts),
        }
        check(
            switch.is_some_and(|code| (code as f32 - expected).abs() <= 2.0),
            "DAC threshold crosses OPAMP0_INT at its ADC voltage",
            &mut pass,
            &mut fail,
        );
    }
    check(!spc_cmp0_powered(), "CMP0 powered down on drop", &mut pass, &mut fail);

    // P1_3 against VDD/2, blocking.
    {
        let mut cmp = Cmp::new_blocking(
            p.CMP0.reborrow(),
            PinInput::new(p.P1_3.reborrow()),
            DacInput::new(127),
            cmp::Config::default(),
        )
        .unwrap();
        cmp.enable();
        set_pull(3, Some(true));
        let high = settled_output(&cmp);
        set_pull(3, Some(false));
        Timer::after_micros(100).await;
        let low = settled_output(&cmp);
        defmt::info!("P1_3 vs VDD/2: pulled up {}, pulled down {}", high, low);
        check(high && !low, "COUT follows P1_3's pull", &mut pass, &mut fail);

        let mut filtered = cmp::Config::default();
        filtered.filter = Filter::Consecutive {
            samples: SampleCount::Four,
            period: core::num::NonZeroU8::new(2).unwrap(),
        };
        cmp.disable();
        let r = cmp.set_config(&filtered);
        check(r.is_ok(), "FRO16K filter configures", &mut pass, &mut fail);
        cmp.enable();
        let low = settled_output(&cmp);
        set_pull(3, Some(true));
        // Four samples of two FRO16K cycles: about 0.5 ms.
        Timer::after_millis(2).await;
        let high = settled_output(&cmp);
        defmt::info!("filtered: pulled down {}, pulled up {}", low, high);
        check(!low && high, "filtered COUT follows P1_3's pull", &mut pass, &mut fail);
        set_pull(3, None);
    }

    // Async edges through the HSCMP0 interrupt.
    {
        let mut cmp = Cmp::new_async(
            p.CMP0.reborrow(),
            PinInput::new(p.P1_3.reborrow()),
            DacInput::new(127),
            Irqs,
            cmp::Config::default(),
        )
        .unwrap();
        set_pull(3, Some(false));
        cmp.enable();
        for (rising, name) in [(true, "rising"), (false, "falling")] {
            let start = Instant::now();
            let wait = async {
                if rising {
                    cmp.wait_for_rising_edge().await
                } else {
                    cmp.wait_for_falling_edge().await
                }
            };
            let toggle = async {
                Timer::after_millis(5).await;
                set_pull(3, Some(rising));
                Instant::now()
            };
            let r = select(join(wait, toggle), Timer::after_millis(100)).await;
            match r {
                Either::First((result, toggled)) => {
                    let after = Instant::now() - toggled;
                    defmt::info!(
                        "{} edge: {} at {} us after the pull change ({} us after the wait began)",
                        name,
                        result,
                        after.as_micros(),
                        (Instant::now() - start).as_micros()
                    );
                    check(
                        result.is_ok() && after < Duration::from_millis(1),
                        "edge wait completes through the interrupt",
                        &mut pass,
                        &mut fail,
                    );
                }
                Either::Second(()) => {
                    defmt::error!("{} edge: timed out", name);
                    check(false, "edge wait completes through the interrupt", &mut pass, &mut fail);
                }
            }
        }
        set_pull(3, None);
    }
    check(!spc_cmp0_powered(), "CMP0 powered down on drop", &mut pass, &mut fail);

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
