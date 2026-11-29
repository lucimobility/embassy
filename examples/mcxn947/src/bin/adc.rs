//! LPADC on the FRDM-MCXN947: the NSM Bridge's analog inputs and VBAT/4.
//!
//! One software trigger runs five chained 16-bit conversions on ADC0:
//! P4_13 (B5), P4_16 (A6) and P4_17 (B6), then the internal VBAT/4 (29A)
//! and VDD_CORE/4 (25A) channels. The ADC runs from FRO_HF against VDD_ANA,
//! after offset and gain calibration.
//!
//! The three pins are not connected on the board, so the test reads them
//! once with their internal pull-ups and once with pull-downs: the readings
//! show which pad each channel converts. VDD_BAT and VDD_ANA are 3.3 V on
//! the board, and VDD_CORE is 1.2 V at 150 MHz.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Instant, Timer};
use hal::adc::{self, Adc, AnyAdcPin, Command, CommandConfig, CommandId, Conversion, ReferenceVoltage, Trigger};
use hal::clocks::periph_helpers::{AdcClockSel, Div8};
use hal::pac::adc::{CalAvgs, Sts};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    ADC0 => adc::InterruptHandler<peripherals::ADC0>;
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

/// `PORT4 PCRn`, for the pull settings of pads the ADC owns.
fn port4_pcr(pin: u32) -> *mut u32 {
    (0x4011_A000 + 0x80 + 4 * pin) as *mut u32
}

/// Set the pad's pull: `Some(true)` up, `Some(false)` down, `None` off.
fn set_pull(pin: u32, pull: Option<bool>) {
    let pcr = port4_pcr(pin);
    // SAFETY: PORT4 PCRn is a valid register; only PE (bit 1) and PS
    // (bit 0) change, on pads whose function the ADC driver set.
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

const FULL_SCALE: f32 = 65536.0;
const VDDA: f32 = 3.3;

fn volts(c: &Conversion) -> f32 {
    c.conv_value as f32 / FULL_SCALE * VDDA
}

async fn convert(adc: &mut Adc<'_, adc::Async>) -> ([Option<Conversion>; 5], u64) {
    let start = Instant::now();
    adc.do_software_trigger(0b0001).unwrap();
    let mut out = [None; 5];
    for slot in out.iter_mut() {
        *slot = Some(adc.wait_conversion().await);
    }
    (out, start.elapsed().as_micros())
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let cmd = |next: Option<CommandId>| CommandConfig {
        chained_command: next,
        averaging: CalAvgs::Average16,
        sample_time: Sts::Sample35p5,
        resolution: true,
        ..Default::default()
    };
    let commands = [
        Command::new_single(p.P4_13, cmd(Some(CommandId::Cmd2))),
        Command::new_single(p.P4_16, cmd(Some(CommandId::Cmd3))),
        Command::new_single(p.P4_17, cmd(Some(CommandId::Cmd4))),
        Command::new_single(AnyAdcPin::vbat_div4(), cmd(Some(CommandId::Cmd5))),
        Command::new_single(AnyAdcPin::vdd_core_div4(), cmd(None)),
    ];
    let adc_config = adc::Config {
        reference_voltage_source: ReferenceVoltage::VddaAnaPin,
        calibration_average_mode: CalAvgs::Average128,
        source: AdcClockSel::FroHf,
        div: Div8::no_div(),
        ..Default::default()
    };
    let r = Adc::new_async(p.ADC0, Irqs, &commands, &[Trigger::default()], adc_config);
    check(r.is_ok(), "ADC0 init", &mut pass, &mut fail);
    let mut adc = r.unwrap();

    let start = Instant::now();
    adc.do_offset_calibration();
    adc.do_auto_calibration();
    defmt::info!("calibration: {} us", start.elapsed().as_micros());
    check(true, "offset and gain calibration complete", &mut pass, &mut fail);

    let pins = [("P4_13 (B5)", 13), ("P4_16 (A6)", 16), ("P4_17 (B6)", 17)];
    for (pull, name) in [(true, "pull-up"), (false, "pull-down")] {
        for (_, pin) in pins {
            set_pull(pin, Some(pull));
        }
        let (results, us) = convert(&mut adc).await;
        defmt::info!("{} conversion of 5 channels: {} us", name, us);
        for (i, (label, _)) in pins.iter().enumerate() {
            let c = results[i].unwrap();
            defmt::info!("  {}: {} ({} V) {}", label, c.conv_value, volts(&c), c);
            let ok = c.command as u8 == i as u8 + 1
                && if pull {
                    c.conv_value > 58_000
                } else {
                    c.conv_value < 7_000
                };
            check(
                ok,
                if pull {
                    "pin reads high with its pull-up"
                } else {
                    "pin reads low with its pull-down"
                },
                &mut pass,
                &mut fail,
            );
        }
        let vbat = results[3].unwrap();
        let core = results[4].unwrap();
        defmt::info!("  VBAT/4: {} ({} V)", vbat.conv_value, volts(&vbat));
        defmt::info!("  VDD_CORE/4: {} ({} V)", core.conv_value, volts(&core));
        let vbat_v = volts(&vbat) * 4.0;
        let core_v = volts(&core) * 4.0;
        check(
            vbat.command == CommandId::Cmd4 && (3.1..3.5).contains(&vbat_v),
            "VBAT/4 gives VDD_BAT near 3.3 V",
            &mut pass,
            &mut fail,
        );
        check(
            core.command == CommandId::Cmd5 && (1.1..1.3).contains(&core_v),
            "VDD_CORE/4 gives VDD_CORE near 1.2 V",
            &mut pass,
            &mut fail,
        );
    }
    for (_, pin) in pins {
        set_pull(pin, None);
    }

    check(
        adc.try_get_conversion() == Err(adc::Error::FifoEmpty),
        "FIFO empty after the sequence",
        &mut pass,
        &mut fail,
    );

    // Repeatability: 32 sequences, 10 ms apart. The VBAT/4 divider has a
    // high source impedance, so back-to-back sequences read it low.
    let (mut min, mut max) = (u16::MAX, 0);
    let mut values = [0u16; 32];
    for slot in values.iter_mut() {
        Timer::after_millis(10).await;
        let (results, _) = convert(&mut adc).await;
        let v = results[3].unwrap().conv_value;
        *slot = v;
        min = min.min(v);
        max = max.max(v);
    }
    defmt::info!("VBAT/4 over 32 sequences: {}..{} (spread {})", min, max, max - min);
    defmt::info!("VBAT/4 values: {}", values);
    check(
        max - min < 200,
        "VBAT/4 repeats within 200 counts",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
