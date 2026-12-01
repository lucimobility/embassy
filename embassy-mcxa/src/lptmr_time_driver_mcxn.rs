//! Embassy time driver on LPTMR0 and LPTMR1, MCXN.
//!
//! LPTMR0 counts continuously from a clock that keeps running in Sleep, Deep
//! Sleep and Power Down, unlike OSTIMER's `clk_1m`: the 32.768 kHz crystal
//! (`32K_CLK`, `PSR[PCS]` = 2) when the clock setup started OSC32K, otherwise
//! FRO16K (`clk_16k[1]`, `PSR[PCS]` = 1), which is only trimmed to a few
//! percent. Timestamps are reported in µs with a resolution of one tick
//! (about 31 µs or 61 µs).
//!
//! LPTMR0 is never stopped. Its compare cannot be rewritten while it runs
//! (RM 59.3.6), so LPTMR1, on the same clock, is the alarm: it is stopped,
//! given the ticks to the next deadline, and restarted. It handles both queue
//! deadlines and LPTMR0 half-wrap maintenance, so an idle system wakes once
//! every 35.8 minutes. Deadlines crossed while processing the queue are
//! serviced by the next alarm.

use core::cell::RefCell;
use core::task::Waker;

use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::interrupt::InterruptExt;
use crate::pac::lptmr::Pcs;
use crate::{interrupt, pac};

/// Longest alarm interval in µs (about 35.8 minutes): well inside half of the
/// 32-bit LPTMR0 wrap (about 36.4 hours at 32.768 kHz).
const MAX_ALARM_US: u64 = 1 << 31;

/// LPTMR1 ticks for an alarm `delta` µs away, at least one. The first count
/// after enabling takes one or two extra ticks (RM 59.3.2), which covers the
/// phase of FRO16K; only the LPTMR0 timestamp decides when a queued waker is
/// due.
fn alarm_ticks(delta: u64, hz: u64) -> u32 {
    ((delta * hz).div_ceil(1_000_000) as u32).max(1)
}

/// Read LPTMR0's counter: writing CNR latches it for the read (RM 59.3.5).
fn read_counter() -> u32 {
    pac::LPTMR0.cnr().write(|w| w.set_counter(0));
    pac::LPTMR0.cnr().read().counter()
}

/// Stop LPTMR1. Clearing `TEN` resets its counter and `TCF`.
fn stop_alarm() {
    pac::LPTMR1.csr().write(|_| {});
    interrupt::LPTMR1.unpend();
}

fn extend(previous: u64, counter: u32) -> u64 {
    previous + counter.wrapping_sub(previous as u32) as u64
}

struct State {
    initialized: bool,
    /// The counter clock in hertz.
    hz: u64,
    time: u64,
    queue: Queue,
}

impl State {
    fn now(&mut self) -> u64 {
        self.time = extend(self.time, read_counter());
        // `time * 1_000_000` overflows after about 17.8 years of uptime.
        self.time * 1_000_000 / self.hz
    }

    fn update_alarm(&mut self) {
        stop_alarm();
        let now = self.now();
        let next = self.queue.next_expiration(now);
        // A fresh sample discounts queue processing time; an overdue deadline
        // saturates to zero, which alarm_ticks maps to one tick. An empty
        // queue (u64::MAX) still needs an observation before LPTMR0 wraps.
        let now = self.now();
        let delta = next.saturating_sub(now).min(MAX_ALARM_US);
        // TCF sets when CNR equals CMR and then increments.
        pac::LPTMR1
            .cmr()
            .write(|w| w.set_compare(alarm_ticks(delta, self.hz) - 1));
        pac::LPTMR1.csr().write(|w| {
            w.set_tie(true);
            w.set_ten(true);
        });
    }
}

embassy_time_driver::time_driver_impl!(static DRIVER: LptmrTimeDriver = LptmrTimeDriver {
    state: Mutex::new(RefCell::new(State {
        initialized: false,
        hz: 16_384,
        time: 0,
        queue: Queue::new(),
    })),
});

struct LptmrTimeDriver {
    state: Mutex<RefCell<State>>,
}

impl Driver for LptmrTimeDriver {
    fn now(&self) -> u64 {
        critical_section::with(|cs| {
            let mut state = self.state.borrow(cs).borrow_mut();
            if state.initialized { state.now() } else { 0 }
        })
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut state = self.state.borrow(cs).borrow_mut();
            if state.queue.schedule_wake(at, waker) && state.initialized {
                state.update_alarm();
            }
        });
    }
}

#[interrupt]
#[allow(non_snake_case)]
fn LPTMR1() {
    critical_section::with(|cs| {
        if !pac::LPTMR1.csr().read().tcf() {
            return;
        }
        DRIVER.state.borrow(cs).borrow_mut().update_alarm();
    });
}

/// Configure LPTMRn to count `pcs` with the prescaler bypassed.
fn configure(lptmr: pac::lptmr::Lptmr, pcs: Pcs) {
    lptmr.csr().write(|_| {});
    lptmr.psr().write(|w| {
        w.set_pcs(pcs);
        w.set_pbyp(true);
    });
}

pub(crate) fn init(priority: interrupt::Priority) {
    interrupt::LPTMR0.disable();
    interrupt::LPTMR1.disable();
    // OSC32K's clock setup gates xtal32k to every domain. FRO16K runs from
    // VBAT power-on (FROCTLA[FRO_EN] resets to 1), but its output to the
    // LPTMRs, clk_16k[1], resets gated.
    let osc32k = crate::clocks::with_clocks(|c| c.osc32k).flatten();
    let (pcs, hz) = match osc32k {
        Some(clock) => (Pcs::Pcs10, clock.frequency as u64),
        None => {
            let vbat = pac::VBAT0;
            assert!(vbat.froctla().read().fro_en(), "LPTMR time driver requires FRO16K");
            vbat.froclke().modify(|w| w.set_clke(w.clke() | 0b0010));
            (Pcs::Pcs01, 16_384)
        }
    };
    configure(pac::LPTMR0, pcs);
    configure(pac::LPTMR1, pcs);
    pac::LPTMR0.cmr().write(|w| w.set_compare(u32::MAX));
    critical_section::with(|cs| {
        let mut state = DRIVER.state.borrow(cs).borrow_mut();
        state.hz = hz;
        state.time = 0;
        state.initialized = true;
        pac::LPTMR0.csr().write(|w| {
            w.set_tfc(true);
            w.set_ten(true);
        });
        state.update_alarm();
    });
    interrupt::LPTMR0.unpend();
    interrupt::LPTMR1.set_priority(priority);
    // SAFETY: the time driver owns LPTMR1 and its interrupt.
    unsafe {
        interrupt::LPTMR1.enable();
    }
}
