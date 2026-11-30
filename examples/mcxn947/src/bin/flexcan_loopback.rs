//! FlexCAN0 on the FRDM-MCXN947 in internal loopback, from the 24 MHz crystal.
//!
//! CAN0 is on P1_10 (TXD) and P1_11 (RXD); loopback keeps TXD recessive, so
//! no transceiver or bus is needed. The enhanced RX FIFO accepts every
//! standard and extended ID.
//!
//! - Data frames of 0 to 8 bytes with standard and extended IDs, and a remote
//!   frame, come back intact with receive timestamps.
//! - Back-to-back frames arrive one frame time apart at 125 kbit/s and
//!   1 Mbit/s, which shows `clk_in` gives the configured bit rate.
//! - In listen-only mode a send stays pending; back in loopback it goes out.
//! - The error counters stay at zero.
//! - In CAN FD mode (500 kbit/s nominal, 2 Mbit/s data), FD frames of up to 64
//!   bytes and classic frames come back intact, and the bit rate switch
//!   shortens 64-byte frames to the data-phase rate.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use hal::bind_interrupts;
use hal::clocks::config::{MainClock, Sosc};
use hal::clocks::periph_helpers::{CanClockSel, Div8};
use hal::flexcan::classic::frame::{ExtendedId, Frame, StandardId};
use hal::flexcan::classic::{
    ErrorCounters, FdConfig, FlexCan, FlexCanConfig, InterruptHandler, OperatingMode, RxQueue,
};
use hal::flexcan::filter::{Filter, filters};
use hal::peripherals::CAN0;
use panic_probe as _;
use static_cell::ConstStaticCell;

bind_interrupts!(struct Irqs {
    CAN0 => InterruptHandler<CAN0>;
});

static RX_QUEUE_A: ConstStaticCell<RxQueue<16>> = ConstStaticCell::new(RxQueue::new());
static RX_QUEUE_B: ConstStaticCell<RxQueue<16>> = ConstStaticCell::new(RxQueue::new());
static RX_QUEUE_C: ConstStaticCell<RxQueue<16>> = ConstStaticCell::new(RxQueue::new());
static RX_QUEUE_D: ConstStaticCell<RxQueue<16>> = ConstStaticCell::new(RxQueue::new());

static mut PASS: u32 = 0;
static mut FAIL: u32 = 0;

fn check(what: &str, ok: bool) {
    unsafe {
        if ok {
            PASS += 1;
            defmt::info!("PASS {}", what);
        } else {
            FAIL += 1;
            defmt::error!("FAIL {}", what);
        }
    }
}

fn config(bitrate: u32) -> FlexCanConfig<'static> {
    FlexCanConfig {
        filters: filters!(Filter::AcceptAllStandard, Filter::AcceptAllExtended),
        bitrate,
        clock_source: CanClockSel::ClkIn,
        clock_div: Div8::no_div(),
        mode: OperatingMode::Loopback,
        ..FlexCanConfig::default()
    }
}

/// Bits on the wire for a classic data frame with `bytes` of data, before
/// stuffing: SOF..EOF plus three bits of intermission.
fn frame_bits(extended: bool, bytes: usize) -> u32 {
    (if extended { 67 } else { 47 }) + 8 * bytes as u32
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut hal_config = hal::config::Config::default();
    hal_config.clock_cfg.main_clock = MainClock::Pll0At150mFromSosc;
    hal_config.clock_cfg.sosc = Some(Sosc::crystal(24_000_000));
    let mut p = hal::init(hal_config);

    // Round trips at 500 kbit/s.
    {
        let mut can = FlexCan::new_async(
            p.CAN0.reborrow(),
            p.P1_11.reborrow(),
            p.P1_10.reborrow(),
            RX_QUEUE_A.take(),
            config(500_000),
        )
        .unwrap();
        check(
            "CAN0 starts in loopback",
            can.operating_mode() == OperatingMode::Loopback,
        );

        let frames = [
            Frame::new(StandardId::new(0x123).unwrap(), &[]).unwrap(),
            Frame::new(StandardId::new(0x7ff).unwrap(), &[0xa5]).unwrap(),
            Frame::new(StandardId::new(0x001).unwrap(), &[1, 2, 3, 4, 5, 6, 7, 8]).unwrap(),
            Frame::new(ExtendedId::new(0x1abc_def0).unwrap(), &[9, 8, 7, 6, 5]).unwrap(),
            Frame::new(ExtendedId::new(0x0000_0001).unwrap(), &[0x55; 8]).unwrap(),
            Frame::new_remote(StandardId::new(0x321).unwrap(), 4).unwrap(),
        ];
        let mut all_ok = true;
        let mut last = None;
        for frame in frames.iter() {
            let sent = Instant::now();
            can.send(frame).await;
            let r = with_timeout(Duration::from_millis(50), can.receive()).await;
            match r {
                Ok(rx) => {
                    let ok = rx.id() == frame.id()
                        && rx.is_remote_frame() == frame.is_remote_frame()
                        && rx.dlc() == frame.dlc()
                        && rx.data() == frame.data();
                    let ts = rx.timestamp();
                    let in_window = ts.is_some_and(|t| t >= sent && t - sent < Duration::from_millis(5));
                    let ordered = match (last, ts) {
                        (Some(a), Some(b)) => b > a,
                        _ => true,
                    };
                    last = ts;
                    defmt::info!(
                        "id {} dlc {} remote {} data {=[u8]:x} at +{} us",
                        defmt::Debug2Format(&rx.id()),
                        rx.dlc(),
                        rx.is_remote_frame(),
                        rx.data(),
                        ts.map(|t| (t - sent).as_micros())
                    );
                    all_ok &= ok && in_window && ordered;
                }
                Err(_) => {
                    defmt::error!("no frame back for {}", defmt::Debug2Format(&frame.id()));
                    all_ok = false;
                }
            }
        }
        check("frames come back intact with timestamps", all_ok);

        // Listen-only holds transmissions; loopback releases them.
        can.set_operating_mode(OperatingMode::ListenOnly).unwrap();
        check(
            "switch to listen-only",
            can.operating_mode() == OperatingMode::ListenOnly,
        );
        let pending = Frame::new(StandardId::new(0x456).unwrap(), &[0xde, 0xad]).unwrap();
        can.try_send(&pending).unwrap();
        let r = with_timeout(Duration::from_millis(20), can.receive()).await;
        check("listen-only sends nothing", r.is_err());
        can.set_operating_mode(OperatingMode::Loopback).unwrap();
        let r = with_timeout(Duration::from_millis(20), can.receive()).await;
        check(
            "the pending frame goes out back in loopback",
            r.is_ok_and(|f| f.id() == pending.id() && f.data() == pending.data()),
        );
        let counters = can.error_counters();
        defmt::info!("error counters {}", counters);
        check("error counters at zero", counters == ErrorCounters { tx: 0, rx: 0 });
    }

    // Frame spacing at 125 kbit/s and 1 Mbit/s: frames queued back to back
    // arrive one frame time apart. The data is chosen so no stuff bits are
    // needed (alternating bytes), so the frame length is exact to a few bits.
    for (bitrate, rx_queue) in [(125_000u32, RX_QUEUE_B.take()), (1_000_000, RX_QUEUE_C.take())] {
        let mut can = FlexCan::new_async(
            p.CAN0.reborrow(),
            p.P1_11.reborrow(),
            p.P1_10.reborrow(),
            rx_queue,
            config(bitrate),
        )
        .unwrap();
        let frame = Frame::new(StandardId::new(0x2aa).unwrap(), &[0xaa; 8]).unwrap();
        for _ in 0..4 {
            can.try_send(&frame).unwrap();
        }
        let mut stamps = [0u64; 4];
        let mut got = 0;
        for stamp in stamps.iter_mut() {
            if let Ok(f) = with_timeout(Duration::from_millis(50), can.receive()).await {
                *stamp = f.timestamp().unwrap().as_micros();
                got += 1;
            }
        }
        let spacing = (stamps[3] - stamps[1]) as f32 / 2.0;
        let nominal = frame_bits(false, 8) as f32 * 1e6 / bitrate as f32;
        defmt::info!(
            "{} bit/s: {} frames, spacing {} us (unstuffed frame {} us)",
            bitrate,
            got,
            spacing,
            nominal
        );
        check(
            "back-to-back frames one frame time apart",
            got == 4 && spacing >= nominal && spacing < nominal * 1.25,
        );
        Timer::after_millis(1).await;
    }

    // CAN FD.
    {
        let mut fd_config = config(500_000);
        fd_config.fd = Some(FdConfig {
            data_bitrate: 2_000_000,
        });
        let mut can = FlexCan::new_async(
            p.CAN0.reborrow(),
            p.P1_11.reborrow(),
            p.P1_10.reborrow(),
            RX_QUEUE_D.take(),
            fd_config,
        )
        .unwrap();
        let mut payload = [0u8; 64];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = i as u8 ^ 0x5a;
        }
        let frames = [
            Frame::new_fd(StandardId::new(0x111).unwrap(), &payload[..12], true).unwrap(),
            Frame::new_fd(ExtendedId::new(0x0123_4567).unwrap(), &payload[..32], false).unwrap(),
            Frame::new_fd(StandardId::new(0x222).unwrap(), &payload, true).unwrap(),
            Frame::new(StandardId::new(0x333).unwrap(), &payload[..8]).unwrap(),
        ];
        let mut all_ok = true;
        for frame in frames.iter() {
            can.send(frame).await;
            match with_timeout(Duration::from_millis(50), can.receive()).await {
                Ok(rx) => {
                    let ok = rx.id() == frame.id()
                        && rx.data() == frame.data()
                        && rx.is_fd() == frame.is_fd()
                        && rx.bit_rate_switch() == frame.bit_rate_switch();
                    defmt::info!(
                        "FD {} BRS {} {} bytes {}",
                        rx.is_fd(),
                        rx.bit_rate_switch(),
                        rx.data().len(),
                        if ok { "intact" } else { "MISMATCH" }
                    );
                    all_ok &= ok;
                }
                Err(_) => {
                    defmt::error!("no FD frame back");
                    all_ok = false;
                }
            }
        }
        check("FD and classic frames intact in FD mode", all_ok);

        // Spacing of back-to-back 64-byte frames with and without the switch.
        let mut spacing = [0f32; 2];
        for (slot, brs) in spacing.iter_mut().zip([false, true]) {
            let frame = Frame::new_fd(StandardId::new(0x2aa).unwrap(), &[0xaa; 64], brs).unwrap();
            for _ in 0..3 {
                can.try_send(&frame).unwrap();
            }
            let mut stamps = [0u64; 3];
            for stamp in stamps.iter_mut() {
                if let Ok(f) = with_timeout(Duration::from_millis(50), can.receive()).await {
                    *stamp = f.timestamp().unwrap().as_micros();
                }
            }
            *slot = (stamps[2] - stamps[1]) as f32;
        }
        defmt::info!(
            "64-byte FD frame spacing: {} us at 500 kbit/s, {} us with BRS to 2 Mbit/s",
            spacing[0],
            spacing[1]
        );
        check(
            "bit rate switch runs the data phase at 2 Mbit/s",
            spacing[1] > 0.0 && spacing[1] < spacing[0] * 0.5,
        );

        // Transceiver delay compensation runs on a bus above 1 Mbit/s data
        // rate, but not in loopback.
        let etdcen = || hal::pac::CAN0.etdc().read().etdcen();
        let in_loopback = etdcen();
        can.set_operating_mode(OperatingMode::ListenOnly).unwrap();
        let on_bus = etdcen();
        can.set_operating_mode(OperatingMode::Loopback).unwrap();
        check(
            "delay compensation off in loopback, on in listen-only at 2 Mbit/s",
            !in_loopback && on_bus && !etdcen(),
        );
    }

    defmt::info!("DONE pass={} fail={}", unsafe { PASS }, unsafe { FAIL });
    loop {
        Timer::after_secs(1).await;
    }
}
