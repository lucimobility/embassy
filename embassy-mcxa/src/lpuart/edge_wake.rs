//! Waking from Deep Sleep on receive activity, for buffered drivers set up
//! with [`Config::wake_on_rx_edge`](super::Config::wake_on_rx_edge).
//!
//! The driver holds no wake guard for its lifetime. Instead:
//!
//! - the transmitter holds one from queuing data until transmission
//!   completes;
//! - the receiver arms `BAUD[RXEDGIE]`. An active edge on RXD raises the
//!   interrupt even with the functional clock stopped in Deep Sleep, and the
//!   handler then holds a guard and starts `TIMEOUT0` in its "idle for N bit
//!   clocks" mode. When the line has been idle that long, the guard is
//!   released and the edge interrupt re-armed. A lone glitch that never forms
//!   a character still ends with the timeout.
//!
//! If the chip entered Deep Sleep since the edge interrupt was armed, the
//! characters up to the first two character times of idle line (`TIMEOUT1`)
//! are discarded: the functional clock was still starting while they
//! arrived, so the first of them may be lost or corrupted.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::clocks::{WakeHold, deep_sleep_count};
use crate::pac::lpuart::Lpuart;

/// `STAT` read-write fields (`MSBF`, `RXINV`, `RWUID`, `BRK13`, `LBKDE`),
/// preserved when writing 1 to a single flag.
const STAT_RW: u32 = 0x3e00_0000;
/// `STAT[RXEDGIF]`.
const STAT_RXEDGIF: u32 = 1 << 30;
/// `TOCR[TOEN]` for timeouts 0 and 1.
const TOCR_TOEN0: u32 = 1 << 0;
const TOCR_TOEN1: u32 = 1 << 1;
/// `TOCR[TOIE]` for timeouts 0 and 1.
const TOCR_TOIE0: u32 = 1 << 8;
const TOCR_TOIE1: u32 = 1 << 9;
/// `TOSR[TOF]` for timeouts 0 and 1.
const TOSR_TOF0: u32 = 1 << 8;
const TOSR_TOF1: u32 = 1 << 9;
/// Idle bit clocks that end discarding: two 10-bit characters.
const DISCARD_IDLE_BITS: u32 = 20;
/// `TIMEOUT[CFG]`: becomes 1 when idle for `TIMEOUT` bit clocks.
const TIMEOUT_CFG_IDLE: u32 = 0b01 << 30;
/// Largest `TIMEOUT[TIMEOUT]`.
pub(super) const MAX_IDLE_BITS: u16 = 0x3fff;

pub(crate) struct EdgeWake {
    enabled: AtomicBool,
    rx: WakeHold,
    tx: WakeHold,
    /// [`deep_sleep_count`] when the edge interrupt was last armed.
    armed_at: AtomicU32,
    /// Received characters are dropped until the idle timeout.
    discarding: AtomicBool,
    /// Wake-ups that discarded received data.
    drops: AtomicU32,
}

impl EdgeWake {
    pub(crate) const fn new() -> Self {
        Self {
            enabled: AtomicBool::new(false),
            rx: WakeHold::new(),
            tx: WakeHold::new(),
            armed_at: AtomicU32::new(0),
            discarding: AtomicBool::new(false),
            drops: AtomicU32::new(0),
        }
    }

    pub(super) fn enabled(&self) -> bool {
        self.enabled.load(Ordering::Acquire)
    }

    /// Enable for a driver being constructed; the receiver is armed
    /// separately by [`Self::arm`].
    pub(super) fn enable(&self, regs: Lpuart, idle_bits: u16) {
        regs.timeout(0)
            .write(|w| w.0 = TIMEOUT_CFG_IDLE | u32::from(idle_bits.min(MAX_IDLE_BITS)));
        regs.timeout(1).write(|w| w.0 = TIMEOUT_CFG_IDLE | DISCARD_IDLE_BITS);
        self.enabled.store(true, Ordering::Release);
    }

    /// Disable and release both guards. The registers are left to the
    /// LPUART software reset that follows.
    pub(super) fn forget(&self) {
        self.enabled.store(false, Ordering::Release);
        self.discarding.store(false, Ordering::Release);
        let _ = self.rx.release();
        let _ = self.tx.release();
    }

    /// Release the receiver's guard and stop waking on its edges, when the
    /// receiver is dropped.
    pub(super) fn stop_rx(&self, regs: Lpuart) {
        critical_section::with(|_| {
            regs.baud().modify(|w| w.set_rxedgie(false));
            regs.tocr().write(|w| w.0 = 0);
        });
        self.discarding.store(false, Ordering::Release);
        let _ = self.rx.release();
    }

    /// Release the transmitter's guard, when the transmitter is dropped.
    pub(super) fn stop_tx(&self) {
        let _ = self.tx.release();
    }

    /// Let the next edge on RXD wake the chip, and the chip sleep until then.
    pub(super) fn arm(&self, regs: Lpuart) {
        if !self.enabled() {
            return;
        }
        critical_section::with(|_| {
            self.armed_at.store(deep_sleep_count(), Ordering::Release);
            let stat = regs.stat().read().0;
            regs.stat().write(|w| w.0 = (stat & STAT_RW) | STAT_RXEDGIF);
            regs.baud().modify(|w| w.set_rxedgie(true));
        });
        let _ = self.rx.release();
    }

    /// Stay awake while transmitting.
    pub(super) fn tx_start(&self) {
        if self.enabled() {
            self.tx.hold();
        }
    }

    /// Transmission complete.
    pub(super) fn tx_done(&self) {
        let _ = self.tx.release();
    }

    /// Whether received characters are being dropped.
    pub(super) fn discarding(&self) -> bool {
        self.discarding.load(Ordering::Acquire)
    }

    /// Wake-ups so far that discarded received data.
    pub(super) fn drops(&self) -> u32 {
        self.drops.load(Ordering::Relaxed)
    }

    /// In the interrupt handler, before the receive path: on an RXD edge,
    /// hold a guard and start the idle timeout.
    pub(super) fn on_interrupt_edge(&self, regs: Lpuart) {
        if !self.enabled() {
            return;
        }
        let stat = regs.stat().read().0;
        if stat & STAT_RXEDGIF == 0 || !regs.baud().read().rxedgie() {
            return;
        }
        self.rx.hold();
        regs.baud().modify(|w| w.set_rxedgie(false));
        regs.stat().write(|w| w.0 = (stat & STAT_RW) | STAT_RXEDGIF);
        let mut tocr = TOCR_TOEN0 | TOCR_TOIE0;
        if deep_sleep_count() != self.armed_at.load(Ordering::Acquire) {
            self.discarding.store(true, Ordering::Release);
            self.drops.fetch_add(1, Ordering::Relaxed);
            tocr |= TOCR_TOEN1 | TOCR_TOIE1;
        }
        regs.tosr().write(|w| w.0 = TOSR_TOF0 | TOSR_TOF1);
        regs.tocr().write(|w| w.0 = tocr);
    }

    /// In the interrupt handler, after the receive path has drained the
    /// FIFO: end discarding after two idle character times, and re-arm the
    /// edge interrupt once the line has been idle for the configured time.
    pub(super) fn on_interrupt_idle(&self, regs: Lpuart) {
        if !self.enabled() {
            return;
        }
        let tocr = regs.tocr().read().0;
        let tosr = regs.tosr().read().0;
        if tocr & TOCR_TOIE1 != 0 && tosr & TOSR_TOF1 != 0 {
            regs.tocr().write(|w| w.0 = tocr & !(TOCR_TOEN1 | TOCR_TOIE1));
            regs.tosr().write(|w| w.0 = TOSR_TOF1);
            regs.fifo().modify(|w| w.set_rxflush(true));
            self.discarding.store(false, Ordering::Release);
        }
        if tocr & TOCR_TOIE0 != 0 && tosr & TOSR_TOF0 != 0 {
            regs.tocr().write(|w| w.0 = 0);
            regs.tosr().write(|w| w.0 = TOSR_TOF0 | TOSR_TOF1);
            if self.discarding.swap(false, Ordering::AcqRel) {
                regs.fifo().modify(|w| w.set_rxflush(true));
            }
            self.arm(regs);
        }
    }
}
