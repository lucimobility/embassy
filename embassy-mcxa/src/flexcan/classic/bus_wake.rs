//! Waking from Deep Sleep on CAN bus activity, for async drivers set up with
//! [`FlexCanConfig::wake_on_bus`](super::FlexCanConfig::wake_on_bus).
//!
//! The driver holds no wake guard for its lifetime. FlexCAN's self wake-up
//! (`MCR[SLFWAK]`, `MCR[WAKMSK]`) raises `ESR1[WAKINT]` on a recessive to
//! dominant edge on RX while the chip is in Deep Sleep, with the protocol
//! engine's clock stopped; the handler then holds a guard. FlexCAN waits
//! for 11 recessive bits before it takes part in the bus again, so the frame
//! that woke it is lost (RM 68.3.1.1.3).
//!
//! The guard stays held until the bus has been quiet for the configured
//! window: each wake-up, received frame and completed transmission restarts
//! it. FlexCAN has no idle timer, so the window is timed by a pending
//! [`FlexCanRx::receive`](super::FlexCanRx::receive), which releases the
//! guard when it expires. A transmission holds a guard of its own until it
//! completes.

use core::cell::Cell;
use core::convert::Infallible;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_time::{Duration, Instant, Timer};
use maitake_sync::WaitCell;

use super::pac;
use crate::clocks::WakeHold;

/// `MCR[WAKMSK]`.
const MCR_WAKMSK: u32 = 1 << 26;
/// `MCR[SLFWAK]`.
const MCR_SLFWAK: u32 = 1 << 22;
/// `MCR[WAKSRC]`.
const MCR_WAKSRC: u32 = 1 << 19;
/// `ESR1[WAKINT]`, write 1 to clear.
pub(super) const ESR1_WAKINT: u32 = 1 << 0;

/// Turn self wake-up off.
pub(super) fn disable(regs: pac::Can) {
    regs.mcr().modify(|w| w.0 &= !(MCR_WAKMSK | MCR_SLFWAK));
    regs.esr1().write(|w| w.0 = ESR1_WAKINT);
}

pub struct BusWake {
    enabled: AtomicBool,
    /// The receiver exists to release its guard.
    rx_alive: AtomicBool,
    rx: WakeHold,
    tx: WakeHold,
    /// The awake window, in time driver ticks.
    window: AtomicU32,
    /// When the receiver's guard may be released, in time driver ticks.
    deadline: critical_section::Mutex<Cell<u64>>,
    /// Signalled when the receiver's guard is taken.
    held: WaitCell,
    /// Wake-ups from bus activity so far.
    wakes: AtomicU32,
}

impl BusWake {
    pub const fn new() -> Self {
        Self {
            enabled: AtomicBool::new(false),
            rx_alive: AtomicBool::new(false),
            rx: WakeHold::new(),
            tx: WakeHold::new(),
            window: AtomicU32::new(0),
            deadline: critical_section::Mutex::new(Cell::new(0)),
            held: WaitCell::new(),
            wakes: AtomicU32::new(0),
        }
    }

    pub(super) fn enabled(&self) -> bool {
        self.enabled.load(Ordering::Acquire)
    }

    /// Enable self wake-up with an awake window of `window`. The controller
    /// must be frozen.
    pub(super) fn enable(&self, regs: pac::Can, window: Duration) {
        self.window
            .store(window.as_ticks().min(u64::from(u32::MAX)) as u32, Ordering::Relaxed);
        // The filtered RX input (WAKSRC), so a short glitch does not wake
        // the chip.
        regs.mcr().modify(|w| w.0 |= MCR_WAKMSK | MCR_SLFWAK | MCR_WAKSRC);
        regs.esr1().write(|w| w.0 = ESR1_WAKINT);
        self.rx_alive.store(true, Ordering::Release);
        self.enabled.store(true, Ordering::Release);
    }

    /// The receiver is dropped: release its guard, and take it no more.
    pub(super) fn stop_rx(&self) {
        self.rx_alive.store(false, Ordering::Release);
        let _ = self.rx.release();
    }

    /// Disable and release both guards.
    pub(super) fn forget(&self) {
        self.enabled.store(false, Ordering::Release);
        self.rx_alive.store(false, Ordering::Release);
        let _ = self.rx.release();
        let _ = self.tx.release();
    }

    /// Restart the awake window, holding the receiver's guard.
    fn activity(&self) {
        if !self.rx_alive.load(Ordering::Acquire) {
            return;
        }
        let deadline = Instant::now().as_ticks() + u64::from(self.window.load(Ordering::Relaxed));
        critical_section::with(|cs| {
            self.deadline.borrow(cs).set(deadline);
            self.rx.hold();
        });
        self.held.wake();
    }

    /// In the interrupt handler: handle `ESR1[WAKINT]`.
    pub(super) fn on_interrupt(&self, regs: pac::Can) {
        if !self.enabled() || regs.esr1().read().0 & ESR1_WAKINT == 0 {
            return;
        }
        regs.esr1().write(|w| w.0 = ESR1_WAKINT);
        self.wakes.fetch_add(1, Ordering::Relaxed);
        self.activity();
    }

    /// In the interrupt handler: frames were received.
    pub(super) fn on_receive(&self) {
        if self.enabled() {
            self.activity();
        }
    }

    /// A frame was queued for transmission.
    pub(super) fn tx_start(&self) {
        if self.enabled() {
            self.tx.hold();
        }
    }

    /// Every queued frame has been sent.
    pub(super) fn tx_done(&self) {
        if self.enabled() && self.tx.release() {
            self.activity();
        }
    }

    /// Wake-ups from bus activity so far, wrapping.
    pub(super) fn wakes(&self) -> u32 {
        self.wakes.load(Ordering::Relaxed)
    }

    /// Release the receiver's guard whenever its window expires. Runs
    /// alongside a pending receive.
    pub(super) async fn release_when_idle(&self) -> Infallible {
        loop {
            let _ = self.held.wait_for(|| self.rx.is_held()).await;
            loop {
                let deadline = critical_section::with(|cs| {
                    let deadline = self.deadline.borrow(cs).get();
                    if Instant::now().as_ticks() >= deadline {
                        let _ = self.rx.release();
                        None
                    } else {
                        Some(deadline)
                    }
                });
                match deadline {
                    Some(at) => Timer::at(Instant::from_ticks(at)).await,
                    None => break,
                }
            }
        }
    }
}
