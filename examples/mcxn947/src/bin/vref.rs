//! VREF0's programmable output on the FRDM-MCXN947.
//!
//! ADC0 converts the VREFO pad (channel 7A) against VDD_ANA (3.3 V on the
//! board) while VREF steps from 1.0 V to 2.1 V. Each level must be within 3%
//! of its setting and the steps 100 mV apart within 1%. Dropping `Vref`
//! turns Buffer21 and the HC bandgap off but keeps the low-power bandgap that
//! biases the op amps; the pad is then high-impedance, and the board's
//! capacitor holds it near its last level.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Timer;
use hal::adc::{self, Adc, AnyAdcPin, Command, CommandConfig, ReferenceVoltage, Trigger};
use hal::clocks::periph_helpers::{AdcClockSel, Div8};
use hal::pac::adc::{CalAvgs, Sts};
use hal::vref::{self, Vref};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    ADC0 => adc::InterruptHandler<peripherals::ADC0>;
});

const VDDA_MV: f32 = 3300.0;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

async fn vrefo_mv(adc: &mut Adc<'_, adc::Async>) -> f32 {
    adc.do_software_trigger(0b0001).unwrap();
    adc.wait_conversion().await.conv_value as f32 / 65536.0 * VDDA_MV
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let mut p = hal::init(config);
    let (mut pass, mut fail) = (0, 0);

    let commands = [Command::new_single(
        AnyAdcPin::<peripherals::ADC0>::vref_out(),
        CommandConfig {
            averaging: CalAvgs::Average128,
            sample_time: Sts::Sample131p5,
            resolution: true,
            ..Default::default()
        },
    )];
    let adc_config = adc::Config {
        reference_voltage_source: ReferenceVoltage::VddaAnaPin,
        calibration_average_mode: CalAvgs::Average128,
        source: AdcClockSel::FroHf,
        div: Div8::no_div(),
        ..Default::default()
    };
    let mut adc = Adc::new_async(p.ADC0, Irqs, &commands, &[Trigger::default()], adc_config).unwrap();
    adc.do_offset_calibration().unwrap();
    adc.do_auto_calibration().unwrap();

    let before = vrefo_mv(&mut adc).await;
    defmt::info!("VREFO before VREF is enabled: {} mV", before);

    check(
        Vref::new(
            p.VREF0.reborrow(),
            vref::Config {
                millivolts: 2150,
                ..Default::default()
            },
        )
        .err()
            == Some(vref::Error::InvalidVoltage),
        "2150 mV is refused",
        &mut pass,
        &mut fail,
    );

    let mut vref = Vref::new(p.VREF0.reborrow(), vref::Config::default()).unwrap();
    let mut levels = [0f32; 12];
    let mut all_close = true;
    for (i, level) in levels.iter_mut().enumerate() {
        let mv = 1000 + 100 * i as u16;
        vref.set_millivolts(mv).unwrap();
        Timer::after_millis(2).await;
        *level = vrefo_mv(&mut adc).await;
        let error = (*level / mv as f32 - 1.0) * 100.0;
        defmt::info!("set {} mV: {} mV ({}%)", mv, *level, error);
        all_close &= error.abs() < 3.0;
    }
    check(all_close, "each level within 3% of its setting", &mut pass, &mut fail);
    let steps_ok = levels.windows(2).all(|w| ((w[1] - w[0]) / 100.0 - 1.0).abs() < 0.1)
        && ((levels[11] - levels[0]) / 1100.0 - 1.0).abs() < 0.01;
    check(steps_ok, "levels step by 100 mV", &mut pass, &mut fail);

    drop(vref);
    let csr = hal::pac::VREF0.csr().read();
    check(
        !csr.buf21en() && !csr.hcbgen() && csr.lpbgen() && csr.lpbg_buf_en(),
        "dropping Vref turns off Buffer21 and the HC bandgap only",
        &mut pass,
        &mut fail,
    );

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
