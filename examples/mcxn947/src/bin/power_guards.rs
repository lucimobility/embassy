//! Wake guards and wake sources on the FRDM-MCXN947, under Deep Sleep.
//!
//! The CPU runs from FIRC at 48 MHz with `CoreSleep::DeepSleep`. For each
//! driver the test records whether the chip entered a low-power mode
//! (`SPC SC[SPC_LP_REQ]`):
//!
//! - ADC0, idle: Deep Sleep. A conversion afterwards reads VDD_CORE/4 at
//!   0.2 to 0.35 V.
//! - CTIMER1 PWM on `clk_1m` with `PoweredClock::AlwaysEnabled`: Deep Sleep,
//!   and its counter advances by the 100 ms the chip slept (within 2 ms).
//! - CTIMER2 with the default power setting: no Deep Sleep while it exists.
//! - ELS `fill_random` and a 16 KB memory-to-memory DMA transfer: they
//!   complete, without Deep Sleep while they run.
//! - The RTC alarm, two seconds ahead with no timer pending: it wakes the
//!   chip from Deep Sleep.
//!
//! Build and run with:
//!
//! ```sh
//! cargo run --release --no-default-features --features time-ostimer,executor-platform --bin power_guards
//! ```
//!
//! The probe loses the chip at the first Deep Sleep; attach again to read the
//! result.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer};
use hal::adc::{self, Adc, AnyAdcPin, Command, CommandConfig, ReferenceVoltage, Trigger};
use hal::clocks::PoweredClock;
use hal::clocks::config::{CoreSleep, MainClock, Osc32k, Osc32kCap, Osc32kGain};
use hal::clocks::periph_helpers::{AdcClockSel, CTimerClockSel};
use hal::ctimer::{CTimer, Config as CTimerConfig};
use hal::dma::{DmaChannel, TransferOptions};
use hal::els::{self, Els};
use hal::pac::adc::{CalAvgs, Sts};
use hal::rtc::{self, ClkSel, DateTime, Month, Rtc, Weekday};
use hal::{bind_interrupts, peripherals};
use panic_probe as _;
use static_cell::ConstStaticCell;

bind_interrupts!(struct Irqs {
    ADC0 => adc::InterruptHandler<peripherals::ADC0>;
    ELS => els::InterruptHandler;
    RTC => rtc::InterruptHandler<peripherals::RTC0>;
});

static SRC: ConstStaticCell<[u32; 4096]> = ConstStaticCell::new([0; 4096]);
static DST: ConstStaticCell<[u32; 4096]> = ConstStaticCell::new([0; 4096]);

fn clear_lp_flag() {
    hal::pac::SPC0.sc().write(|w| w.0 = 1 << 1);
}

fn lp_flag() -> bool {
    hal::pac::SPC0.sc().read().0 & (1 << 1) != 0
}

async fn nap() -> bool {
    clear_lp_flag();
    Timer::after_millis(100).await;
    lp_flag()
}

#[cfg_attr(
    feature = "executor-platform",
    embassy_executor::main(executor = "embassy_mcxa::executor::Executor", entry = "cortex_m_rt::entry")
)]
#[cfg_attr(not(feature = "executor-platform"), embassy_executor::main)]
async fn main(_spawner: Spawner) {
    defmt::info!("starting in 3 s");
    cortex_m::asm::delay(36_000_000);

    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = MainClock::Firc48m;
    config.clock_cfg.osc32k = Some(Osc32k::new(Osc32kCap::from_pf(12).unwrap(), Osc32kGain::EsrRange1));
    config.clock_cfg.core_sleep = CoreSleep::DeepSleep;
    let p = hal::init(config);

    // ADC0, idle, then one conversion of VDD_CORE/4.
    let commands = [Command::new_single(
        AnyAdcPin::vdd_core_div4(),
        CommandConfig {
            averaging: CalAvgs::Average16,
            sample_time: Sts::Sample35p5,
            resolution: true,
            ..Default::default()
        },
    )];
    let adc_config = adc::Config {
        reference_voltage_source: ReferenceVoltage::VddaAnaPin,
        source: AdcClockSel::FroHf,
        ..Default::default()
    };
    let mut adc = Adc::new_async(p.ADC0, Irqs, &commands, &[Trigger::default()], adc_config).unwrap();
    let adc_idle_slept = nap().await;
    adc.do_software_trigger(0b0001).unwrap();
    let conv = adc.wait_conversion().await;
    let vdd_core_div4 = conv.conv_value as f32 / 65536.0 * 3.3;
    drop(adc);

    // CTIMER1 PWM on clk_1m, kept running in Deep Sleep: 16 Hz, so a period
    // is 62 500 ticks (the driver's period fits 16 bits), and 100 ms of
    // counting leaves the counter 37 500 ticks further on.
    let mut ct_config = CTimerConfig::default();
    ct_config.source = CTimerClockSel::Clk1m;
    ct_config.power = PoweredClock::AlwaysEnabled;
    let ctimer = CTimer::new(p.CTIMER1, ct_config).unwrap();
    let mut pwm_config = hal::ctimer::pwm::Config::default();
    pwm_config.freq = 16;
    pwm_config.duty_cycle = 50;
    let pwm = hal::ctimer::pwm::SinglePwm::new(ctimer, p.CTIMER1_CH0, p.CTIMER1_CH3, p.P3_10, pwm_config).unwrap();
    const PERIOD: u32 = 62_500;
    let tc0 = hal::pac::CTIMER1.tc().read().0;
    let pwm_slept = nap().await;
    let tc1 = hal::pac::CTIMER1.tc().read().0;
    let advanced = (tc1 + PERIOD - tc0) % PERIOD;
    drop(pwm);

    // CTIMER2 with the default power setting holds a guard.
    let ctimer2 = CTimer::new(p.CTIMER2, CTimerConfig::default()).unwrap();
    let ctimer_default_slept = nap().await;
    drop(ctimer2);

    // ELS and DMA operations hold a guard while they run.
    let mut els = Els::new_async(p.ELS, Irqs).unwrap();
    let mut random = [0u8; 1024];
    clear_lp_flag();
    let els_ok = els.fill_random(&mut random).await.is_ok() && random.iter().any(|&b| b != 0);
    let els_slept = lp_flag();
    drop(els);

    let src = SRC.take();
    for (i, w) in src.iter_mut().enumerate() {
        *w = (i as u32).wrapping_mul(2_654_435_761);
    }
    let dst = DST.take();
    let mut ch = DmaChannel::new(p.DMA0_CH0);
    clear_lp_flag();
    let dma_ok = unsafe { ch.mem_to_mem(&src[..], &mut dst[..], TransferOptions::COMPLETE_INTERRUPT) }
        .unwrap()
        .await
        .is_ok()
        && src[..] == dst[..];
    let dma_slept = lp_flag();

    // The RTC alarm wakes the chip with nothing else pending.
    let (mut rtc, _time) = Rtc::new(p.RTC0, Irqs, rtc::Config::default().with_clksel(ClkSel::Clk32768)).unwrap();
    let start = DateTime {
        year: 2026,
        month: Month::December,
        day: 3,
        dow: Weekday::Thursday,
        hour: 12,
        minute: 0,
        second: 0,
    };
    rtc.set_datetime(start).unwrap();
    let mut alarm = start;
    alarm.second = 2;
    clear_lp_flag();
    let t0 = Instant::now();
    let alarm_ok = rtc.wait_for_alarm(alarm).await.is_ok();
    let alarm_ms = t0.elapsed().as_millis();
    let alarm_slept = lp_flag();

    let checks = [
        adc_idle_slept,
        (0.2..0.35).contains(&vdd_core_div4),
        pwm_slept,
        advanced.abs_diff(100_000 % PERIOD) < 2_000,
        !ctimer_default_slept,
        els_ok && !els_slept,
        dma_ok && !dma_slept,
        alarm_ok && alarm_slept && (1_000..=2_100).contains(&alarm_ms),
    ];
    let pass = checks.iter().filter(|&&c| c).count();
    loop {
        defmt::info!(
            "ADC idle: deep sleep {}; VDD_CORE/4 {} V",
            adc_idle_slept,
            vdd_core_div4
        );
        defmt::info!(
            "CTIMER1 PWM AlwaysEnabled: deep sleep {}, counter advanced {} ticks in 100 ms (mod 62 500)",
            pwm_slept,
            advanced
        );
        defmt::info!("CTIMER2 default: deep sleep {}", ctimer_default_slept);
        defmt::info!("ELS fill_random ok {}, deep sleep during it {}", els_ok, els_slept);
        defmt::info!("DMA mem_to_mem ok {}, deep sleep during it {}", dma_ok, dma_slept);
        defmt::info!(
            "RTC alarm ok {} after {} ms, deep sleep {}",
            alarm_ok,
            alarm_ms,
            alarm_slept
        );
        defmt::info!("DONE pass={} fail={}", pass, checks.len() - pass);
        embassy_time::block_for(Duration::from_secs(1));
    }
}
