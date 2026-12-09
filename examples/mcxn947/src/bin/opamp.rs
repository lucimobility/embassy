//! OPAMP on the FRDM-MCXN947, measured with the ADCs.
//!
//! The amplifier inputs are not connected on the board, so the test drives
//! them with the pads' internal pull resistors and the internal references:
//!
//! - The references, `VDD_ANA/2` and 0.52 V, on `OPAMPx_OBS` in PGA mode.
//! - Unity-gain buffers on all three OPAMPs, with INP1 pulled up and down,
//!   read on `OPAMPx_INT` and the OUT pad.
//! - The inverting stage with an internal reference, which gives
//!   `(1 + G) * Vref` when INN is grounded and follows `Vref` when INN
//!   floats.
//! - With INN grounded, PGA mode from INP0, with INP0's level measured on
//!   ADC0 channel 5A.
//!
//! In buffer mode OUTSW joins the gain ladder to the output (RM 46.3.1.6),
//! so a grounded INN loads it: pulled up, INT reads below OUT.
//!
//! Gain checks need OPAMP0's INN grounded: a jumper from J4-3 (`ANA_14`,
//! OPAMP0_INN) to GND. The test detects the jumper and skips those checks
//! without it.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_mcxa::{Peri, PeripheralType};

use hal::adc::{self, Adc, AnyAdcPin, Command, CommandConfig, ReferenceVoltage, Trigger};
use hal::clocks::periph_helpers::{AdcClockSel, Div8};
use hal::gpio::Pull;
use hal::opamp::{Config, Gain, Opamp, PowerMode, Reference};
use hal::pac::adc::{CalAvgs, Sts};
use hal::peripherals::ADC0;
use panic_probe as _;

const VDDA: f32 = 3.3;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// Set a PORT4 pad's pull: `Some(true)` up, `Some(false)` down, `None` off.
fn set_pull(pin: u32, pull: Option<bool>) {
    let pcr = (0x4011_A000 + 0x80 + 4 * pin) as *mut u32;
    // SAFETY: PORT4 PCRn is a valid register; only PE (bit 1) and PS
    // (bit 0) change, on pads whose function the OPAMP driver set.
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

fn command_config() -> CommandConfig {
    CommandConfig {
        averaging: CalAvgs::Average16,
        sample_time: Sts::Sample131p5,
        resolution: true,
        ..Default::default()
    }
}

/// Run `command` once on a fresh, calibrated ADC and return volts.
fn convert<T: adc::Instance>(adc: Peri<'_, T>, command: Command<'_, T>) -> f32 {
    let config = adc::Config {
        reference_voltage_source: ReferenceVoltage::VddaAnaPin,
        calibration_average_mode: CalAvgs::Average128,
        source: AdcClockSel::FroHf,
        div: Div8::no_div(),
        ..Default::default()
    };
    let commands = [command];
    let mut adc = Adc::new_blocking(adc, &commands, &[Trigger::default()], config).unwrap();
    adc.do_offset_calibration().unwrap();
    adc.do_auto_calibration().unwrap();
    adc.do_software_trigger(0b0001).unwrap();
    let c = loop {
        if let Ok(c) = adc.try_get_conversion() {
            break c;
        }
    };
    c.conv_value as f32 / 65536.0 * VDDA
}

/// Convert one channel and return volts.
fn measure<T: adc::Instance>(adc: Peri<'_, T>, channel: Peri<'_, AnyAdcPin<T>>) -> f32 {
    convert(adc, Command::new_single(channel, command_config()))
}

/// Convert a pad on ADC0 with `pull` applied, and return volts.
fn measure_pad(adc: Peri<'_, ADC0>, pin: Peri<'_, impl Into<AnyAdcPin<ADC0>> + PeripheralType>, pull: Pull) -> f32 {
    convert(adc, Command::new_single(pin, command_config()).with_pull(pull))
}

fn near(v: f32, expected: f32, tolerance: f32) -> bool {
    (v - expected).abs() <= tolerance
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let mut p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    // References on OBS, in PGA mode.
    for (reference, expected, name) in [
        (Reference::HalfVdda, VDDA / 2.0, "VDD_ANA/2"),
        (Reference::V0p52, 0.52, "0.52 V"),
    ] {
        let opamp = Opamp::new_pga(
            p.OPAMP0.reborrow(),
            p.P4_12.reborrow(),
            p.P4_15.reborrow(),
            reference,
            Gain::X1,
            Config::default(),
        )
        .unwrap();
        let obs1 = measure(p.ADC1.reborrow(), opamp.obs_adc1());
        let obs0 = measure(p.ADC0.reborrow(), opamp.obs_adc0());
        let int = measure(p.ADC1.reborrow(), opamp.int_adc1());
        defmt::info!("PGA {}: OBS {} V (ADC1), {} V (ADC0); INT {} V", name, obs1, obs0, int);
        check(
            near(obs1, expected, 0.05),
            "reference on OBS, ADC1",
            &mut pass,
            &mut fail,
        );
        check(
            near(obs0, expected, 0.05),
            "reference on OBS, ADC0",
            &mut pass,
            &mut fail,
        );
    }
    {
        let opamp = Opamp::new_pga(
            p.OPAMP0.reborrow(),
            p.P4_12.reborrow(),
            p.P4_15.reborrow(),
            Reference::Vrefo,
            Gain::X1,
            Config::default(),
        )
        .unwrap();
        let obs = measure(p.ADC1.reborrow(), opamp.obs_adc1());
        defmt::info!("PGA VREFO (VREF not configured): OBS {} V", obs);
    }

    // Inverting stage with the 0.52 V reference: (1 + G) * Vref with INN
    // grounded, Vref with INN floating.
    let mut inn_grounded = None;
    for gain in [Gain::X1, Gain::X2] {
        let opamp = Opamp::new_inverting_with_reference(
            p.OPAMP0.reborrow(),
            p.P4_12.reborrow(),
            p.P4_15.reborrow(),
            Reference::V0p52,
            gain,
            Config::default(),
        )
        .unwrap();
        let int = measure(p.ADC1.reborrow(), opamp.int_adc1());
        let grounded = *inn_grounded.get_or_insert(int > 0.8);
        let expected = if grounded {
            0.52 * (1 + gain.ratio()) as f32
        } else {
            0.52
        };
        defmt::info!(
            "inverting, 0.52 V reference, gain {}: INT {} V (INN {})",
            gain.ratio(),
            int,
            if grounded { "grounded" } else { "floating" }
        );
        check(
            near(int, expected, 0.06),
            if grounded {
                "inverting stage gives (1 + G) * Vref"
            } else {
                "inverting stage follows Vref with INN floating"
            },
            &mut pass,
            &mut fail,
        );
    }
    // Unity-gain buffers of INP1 on each instance.
    {
        let opamp = Opamp::new_buffer(
            p.OPAMP0.reborrow(),
            p.P4_13.reborrow(),
            p.P4_15.reborrow(),
            Config::default(),
        )
        .unwrap();
        let spc = hal::pac::SPC0.active_cfg1().read().0;
        check(spc & (1 << 8) != 0, "OPAMP0 powered in SPC", &mut pass, &mut fail);
        for (pull, name) in [(true, "pull-up"), (false, "pull-down")] {
            set_pull(13, Some(pull));
            let int = measure(p.ADC1.reborrow(), opamp.int_adc1());
            let out = measure(p.ADC0.reborrow(), opamp.out_adc0());
            defmt::info!("OPAMP0 buffer, INP1 {}: INT {} V, OUT {} V", name, int, out);
            let ok = |v: f32| if pull { v > 2.4 } else { v < 0.1 };
            check(ok(int) && ok(out), "OPAMP0 buffer follows INP1", &mut pass, &mut fail);
            if pull && inn_grounded == Some(true) {
                // OUTSW joins the gain ladder to the output, so a grounded
                // INN draws current through it and INT sits below OUT.
                check(
                    int > 3.0 && int < out,
                    "OPAMP0 INT loaded by the ladder to grounded INN",
                    &mut pass,
                    &mut fail,
                );
            } else {
                check(near(int, out, 0.05), "OPAMP0 INT matches OUT", &mut pass, &mut fail);
            }
        }
        set_pull(13, None);
    }
    let spc = hal::pac::SPC0.active_cfg1().read().0;
    check(spc & (1 << 8) == 0, "OPAMP0 powered down on drop", &mut pass, &mut fail);
    {
        let mut config = Config::default();
        config.power = PowerMode::LowPower;
        let opamp = Opamp::new_buffer(p.OPAMP0.reborrow(), p.P4_13.reborrow(), p.P4_15.reborrow(), config).unwrap();
        set_pull(13, Some(false));
        let low = measure(p.ADC1.reborrow(), opamp.int_adc1());
        set_pull(13, Some(true));
        let high = measure(p.ADC1.reborrow(), opamp.int_adc1());
        set_pull(13, None);
        defmt::info!("OPAMP0 low-power buffer: {} V pulled down, {} V pulled up", low, high);
        check(
            low < 0.1 && high > 2.4,
            "OPAMP0 low-power buffer follows INP1",
            &mut pass,
            &mut fail,
        );
    }
    {
        let opamp = Opamp::new_buffer(
            p.OPAMP1.reborrow(),
            p.P4_17.reborrow(),
            p.P4_19.reborrow(),
            Config::default(),
        )
        .unwrap();
        for (pull, name) in [(true, "pull-up"), (false, "pull-down")] {
            set_pull(17, Some(pull));
            let int = measure(p.ADC1.reborrow(), opamp.int_adc1());
            let out = measure(p.ADC0.reborrow(), opamp.out_adc0());
            defmt::info!("OPAMP1 buffer, INP1 {}: INT {} V, OUT {} V", name, int, out);
            let ok = |v: f32| if pull { v > 2.4 } else { v < 0.1 };
            check(ok(int) && ok(out), "OPAMP1 buffer follows INP1", &mut pass, &mut fail);
        }
        set_pull(17, None);
    }
    {
        let opamp = Opamp::new_buffer(
            p.OPAMP2.reborrow(),
            p.P4_21.reborrow(),
            p.P4_23.reborrow(),
            Config::default(),
        )
        .unwrap();
        for (pull, name) in [(true, "pull-up"), (false, "pull-down")] {
            set_pull(21, Some(pull));
            let int1 = measure(p.ADC1.reborrow(), opamp.int_adc1());
            let int0 = measure(p.ADC0.reborrow(), opamp.int_adc0());
            let out = measure(p.ADC0.reborrow(), opamp.out_adc0());
            defmt::info!(
                "OPAMP2 buffer, INP1 {}: INT {} V (ADC1), {} V (ADC0), OUT {} V",
                name,
                int1,
                int0,
                out
            );
            let ok = |v: f32| if pull { v > 2.4 } else { v < 0.1 };
            check(
                ok(int1) && ok(int0) && ok(out),
                "OPAMP2 buffer follows INP1",
                &mut pass,
                &mut fail,
            );
        }
        set_pull(21, None);
    }

    if inn_grounded == Some(true) {
        // PGA from INP0 to the grounded INN. The pad's pull-down only
        // drags INP0 part of the way from Vref through the R3/R4 ladder,
        // so INP0 is measured on its own channel, ADC0 5A.
        // SAFETY: the ADC reads INP0 and sets its pull while the OPAMP
        // holds it in analog use.
        let mut inp0 = unsafe { p.P4_12.clone_unchecked() };
        let opamp = Opamp::new_pga(
            p.OPAMP0.reborrow(),
            p.P4_12.reborrow(),
            p.P4_15.reborrow(),
            Reference::V0p52,
            Gain::X4,
            Config::default(),
        )
        .unwrap();
        let vinp0 = measure_pad(p.ADC0.reborrow(), inp0.reborrow(), Pull::Down);
        let int = measure(p.ADC1.reborrow(), opamp.int_adc1());
        let obs = measure(p.ADC1.reborrow(), opamp.obs_adc1());
        defmt::info!(
            "PGA x4, INP0 pulled down: INP0 {} V, INT {} V, OBS {} V",
            vinp0,
            int,
            obs
        );
        check(
            near(int - obs, 4.0 * vinp0, 0.08),
            "PGA gives Vsw1 - Vpref = G * (Vinp0 - Vinm)",
            &mut pass,
            &mut fail,
        );
        set_pull(12, None);
    } else {
        defmt::warn!("INN floating: ground J4-3 (OPAMP0_INN) for the gain checks");
    }

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
