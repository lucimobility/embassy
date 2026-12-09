//! Deep Power Down, the lowest-power mode the chip leaves without a power-on
//! reset (RM 35.3.5).
//!
//! The whole core domain is powered off: CPU, flash, peripherals and RAM
//! lose their state, except the RAMA banks chosen with
//! [`DeepPowerDown::retain_rama`], the VBAT domain (OSC32K, FRO16K and their
//! users, such as the RTC) and the VDD_SYS domain. The chip wakes through a
//! reset: [`reset_reason`](crate::reset_reason::reset_reason) then reports
//! [`ResetReason::WakeUp`](crate::reset_reason::ResetReason::WakeUp), and
//! [`wake_pins`] which wake-up pins fired (but see below for dual-image
//! boot).
//!
//! Wake sources are the Wake-up Unit's (WUU) pins, each a fixed pad, and its
//! module inputs, such as an RTC alarm (RM Tables 302 and 303). A module
//! wakes the chip by raising its interrupt, so it must be set up to do so
//! before [`DeepPowerDown::enter`]; for the RTC, see
//! [`Rtc::arm_alarm`](crate::rtc::Rtc::arm_alarm). The reset pin always
//! wakes the chip.
//!
//! The pads keep the state they had on entry until [`release_isolation`]
//! after the wake-up: until then, writes to their PORT and GPIO registers do
//! not reach the pins of ports 0 to 4.
//!
//! With the CMPA set for dual-image boot (`FLASH_REMAP_SIZE`), the boot ROM
//! follows the wake-up reset with a software reset. That warm reset releases
//! the pads and clears the WUU, so [`wake_pins`] reads 0, and
//! [`reset_reason`](crate::reset_reason::reset_reason) reports a software and
//! warm reset; [`sticky_reset_reason`](crate::reset_reason::sticky_reset_reason)
//! adds a voltage detect. RAMA retention and the wake-up itself are
//! unaffected.

use core::convert::Infallible;
use core::marker::PhantomData;

use embassy_hal_internal::{Peri, PeripheralType};

use crate::gpio::{GpioPin, Mux, Pull};
use crate::pac;

/// `SPC SC[ISO_CLR]`: pad isolation of VDD_CORE_MAIN (ports 1 to 4) and
/// VDD_CORE_WAKE (port 0), write 1 to release.
const SC_ISO_CLR: u32 = 0b11 << 16;
/// `CKCTRL[CKMODE]` with every clock gated.
const CKMODE_ALL_GATED: u32 = 0xf;
/// `PMPROT[LPMODE]` allowing Deep Power Down.
const PMPROT_DEEP_POWER_DOWN: u32 = 1 << 3;
/// `GPMCTRL[LPMODE]` for Deep Power Down.
const LPMODE_DEEP_POWER_DOWN: u32 = 0xf;
/// `LP_CFG` fields cleared for the lowest current: the bandgap (`BGMODE`),
/// the low-power current reference (`LP_IREFEN`), the voltage detectors and
/// the glitch detector's enable (`GLITCH_DETECT_DISABLE` set).
const LP_CFG_BGMODE: u32 = 0b11 << 20;
const LP_CFG_LP_IREFEN: u32 = 1 << 23;
const LP_CFG_DETECTORS: u32 = 0b111111 << 24;
const LP_CFG_GLITCH_DETECT_DISABLE: u32 = 1 << 12;
/// `ACTIVE_CFG` LVD and HVD enables of the core, system and I/O supplies.
const ACTIVE_CFG_DETECTORS: u32 = 0b111111 << 24;
/// VBAT `FROCTLA[FRO_EN]`.
const FROCTL_FRO_EN: u32 = 1 << 0;
/// VBAT `LDOCTLA`: bandgap, LDO_RAM and the bandgap's refresh mode.
const LDOCTL_ON: u32 = 0b111;
/// VBAT `LDORAMC[RET]` shift: a set bit drops that RAMA bank.
const LDORAMC_RET_SHIFT: u32 = 8;
/// Polls for `STATUSA[LDO_RDY]`, which the RM gives as about 8 ms: about
/// 100 ms at 150 MHz.
const LDO_READY_POLLS: u32 = 5_000_000;

/// Which edges of a wake-up pin wake the chip.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Edge {
    Rising,
    Falling,
    Any,
}

impl Edge {
    /// `PEn[WUPEn]`.
    const fn bits(self) -> u32 {
        match self {
            Self::Rising => 0b01,
            Self::Falling => 0b10,
            Self::Any => 0b11,
        }
    }
}

/// A WUU module input that can wake the chip (RM Table 303), by raising its
/// interrupt.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum WakeModule {
    Spc = 0,
    Vbat = 1,
    Rtc = 2,
    Tdet = 3,
    Gpio5Interrupt0 = 4,
    Gpio5Interrupt1 = 5,
    Lptmr0 = 6,
    Lptmr1 = 7,
    Cmp0 = 8,
    Cmp1 = 9,
}

/// Error from [`DeepPowerDown::enter`].
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The VBAT SRAM regulator, needed to retain RAMA, did not report ready.
    RetentionRegulatorTimeout,
    /// The VBAT SRAM regulator is locked off, so RAMA cannot be retained.
    RetentionRegulatorLocked,
    /// The chip did not enter Deep Power Down: a debugger may be keeping
    /// it awake.
    NotEntered,
}

mod sealed {
    pub trait SealedWakePin {
        /// The pin's WUU input, `WUU_Pn`.
        const INPUT: u8;
    }
}

/// A pad with a WUU wake-up input (RM Table 302).
#[allow(private_bounds)]
pub trait WakePin: GpioPin + sealed::SealedWakePin + PeripheralType {}

macro_rules! wake_pins {
    ($($pin:ident => $input:literal),* $(,)?) => {
        $(
            impl sealed::SealedWakePin for crate::peripherals::$pin {
                const INPUT: u8 = $input;
            }
            impl WakePin for crate::peripherals::$pin {}
        )*
    };
}

wake_pins! {
    P0_4 => 0, P0_7 => 1, P0_16 => 2, P0_19 => 3, P0_20 => 4, P0_23 => 5,
    P1_0 => 6, P1_3 => 7, P1_4 => 8, P1_7 => 9, P1_8 => 10, P1_11 => 11,
    P1_12 => 12, P1_15 => 13, P1_16 => 14, P1_19 => 15, P2_2 => 16, P2_4 => 17,
    P4_0 => 18, P4_3 => 19, P4_12 => 20, P4_15 => 21, P3_0 => 22, P3_8 => 23,
    P3_11 => 24, P3_14 => 25, P3_17 => 26, P3_20 => 27,
}

/// Wake sources and RAMA retention for one entry into Deep Power Down.
pub struct DeepPowerDown<'d> {
    /// `PE1` and `PE2`, two bits per pin.
    pin_edges: u64,
    /// `ME`, one bit per module.
    modules: u32,
    /// RAMA banks to retain, one bit per 8 KB bank.
    rama: u8,
    _pins: PhantomData<&'d ()>,
}

impl Default for DeepPowerDown<'_> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'d> DeepPowerDown<'d> {
    /// No wake source but the reset pin, and no RAMA retained.
    pub const fn new() -> Self {
        Self {
            pin_edges: 0,
            modules: 0,
            rama: 0,
            _pins: PhantomData,
        }
    }

    /// Wake on `edge` of `pin`, which is set up as a GPIO input with `pull`.
    /// The pull, like the rest of the pad's state, holds through Deep Power
    /// Down.
    pub fn wake_on_pin(mut self, pin: Peri<'d, impl WakePin>, edge: Edge, pull: Pull) -> Self {
        configure_pin(&*pin, pull);
        let shift = 2 * u32::from(pin_input(&*pin));
        self.pin_edges = (self.pin_edges & !(0b11 << shift)) | (u64::from(edge.bits()) << shift);
        self
    }

    /// Wake when `module` raises its interrupt.
    pub fn wake_on_module(mut self, module: WakeModule) -> Self {
        self.modules |= 1 << module as u32;
        self
    }

    /// Retain the RAMA banks set in `banks` (bit n for RAMAn, the 8 KB at
    /// `0x2000_0000 + n * 0x2000`), powered by the VBAT SRAM regulator. The
    /// rest of RAM is lost.
    pub fn retain_rama(mut self, banks: u8) -> Self {
        self.rama = banks & 0xf;
        self
    }

    /// Enter Deep Power Down. The chip wakes through a reset, so this
    /// returns only on an error.
    ///
    /// Clears the wake-up pins' flags, turns off the voltage and glitch
    /// detectors (in Active mode as well, where they would otherwise reset
    /// the chip as the core rail powers down), sets the regulators for the
    /// lowest current (the bandgap and the low-power current reference off)
    /// and masks every interrupt.
    /// A module chosen with [`wake_on_module`](Self::wake_on_module) must
    /// have its interrupt flag clear, or the chip wakes at once.
    ///
    /// # Errors
    ///
    /// [`Error::RetentionRegulatorTimeout`] or
    /// [`Error::RetentionRegulatorLocked`] when RAMA is to be retained and
    /// the VBAT SRAM regulator cannot be started; [`Error::NotEntered`] if
    /// the chip did not power down.
    pub fn enter(self) -> Result<Infallible, Error> {
        configure_retention(self.rama)?;

        cortex_m::interrupt::disable();
        // No interrupt may be pending at WFI: one would end it.
        // SAFETY: NVIC ICER/ICPR writes only mask and unpend interrupts,
        // with interrupts disabled for good.
        unsafe {
            let nvic = &*cortex_m::peripheral::NVIC::PTR;
            for i in 0..nvic.icer.len() {
                nvic.icer[i].write(u32::MAX);
                nvic.icpr[i].write(u32::MAX);
            }
            let syst = &*cortex_m::peripheral::SYST::PTR;
            syst.csr.write(0);
        }

        let wuu = pac::WUU0;
        // Pin interrupts (PDCn = 0), detection in low-power modes only
        // (PMC = 0), no filters, then clear stale flags.
        wuu.pdc1().write(|w| w.0 = 0);
        wuu.pdc2().write(|w| w.0 = 0);
        wuu.pmc().write(|w| w.0 = 0);
        wuu.fmc().write(|w| w.0 = 0);
        wuu.filt().write(|w| w.0 = 0);
        wuu.de().write(|w| w.0 = 0);
        wuu.pe1().write(|w| w.0 = self.pin_edges as u32);
        wuu.pe2().write(|w| w.0 = (self.pin_edges >> 32) as u32);
        wuu.me().write(|w| w.0 = self.modules);
        wuu.pf().write(|w| w.0 = u32::MAX);

        let spc = pac::SPC0;
        while spc.sc().read().busy() {}
        // The Active-mode detectors would see the core rail fall on entry
        // and reset the chip instead of letting it power down.
        spc.active_cfg().modify(|w| {
            w.0 &= !ACTIVE_CFG_DETECTORS;
            w.set_glitch_detect_disable(true);
        });
        while spc.sc().read().busy() {}
        spc.lp_cfg().modify(|w| {
            w.0 = (w.0 & !(LP_CFG_BGMODE | LP_CFG_LP_IREFEN | LP_CFG_DETECTORS)) | LP_CFG_GLITCH_DETECT_DISABLE
        });
        while spc.sc().read().busy() {}

        let cmc = pac::CMC0;
        cmc.ckctrl().write(|w| w.0 = CKMODE_ALL_GATED);
        cmc.pmprot().write(|w| w.0 = PMPROT_DEEP_POWER_DOWN);
        cmc.gpmctrl().write(|w| w.0 = LPMODE_DEEP_POWER_DOWN);
        let _ = cmc.gpmctrl().read();
        // SAFETY: SCR read-modify-write setting SLEEPDEEP only.
        unsafe {
            let scb = &*cortex_m::peripheral::SCB::PTR;
            scb.scr.modify(|w| w | (1 << 2));
        }
        cortex_m::asm::dsb();
        cortex_m::asm::wfi();
        // Still running: the request did not take.
        cmc.gpmctrl().write(|w| w.0 = 0);
        Err(Error::NotEntered)
    }
}

/// The WUU input of a wake-up pin.
fn pin_input<P: WakePin>(_pin: &P) -> u8 {
    P::INPUT
}

/// A GPIO input with `pull` and its input buffer on, which the WUU samples.
fn configure_pin(pin: &impl GpioPin, pull: Pull) {
    pin.gpio().pddr().modify(|w| w.set_pdd(pin.pin().into(), false));
    pin.set_function(Mux::Mux0);
    pin.set_pull(pull);
    pin.set_enable_input_buffer(true);
    pin.set_input_enabled(true);
}

/// Start the VBAT SRAM regulator and retain `banks` of RAMA, or retain none.
fn configure_retention(banks: u8) -> Result<(), Error> {
    let vbat = pac::VBAT0;
    if banks != 0 {
        if vbat.froctla().read().0 & FROCTL_FRO_EN == 0 {
            if vbat.frolcka().read().0 & 1 != 0 {
                return Err(Error::RetentionRegulatorLocked);
            }
            vbat.froctla().write(|w| w.0 = FROCTL_FRO_EN);
            // B holds the inverse of A's implemented bits.
            vbat.froctlb().write(|w| w.0 = 0);
        }
        if vbat.ldoctla().read().0 & LDOCTL_ON != LDOCTL_ON {
            if vbat.ldolcka().read().0 & 1 != 0 {
                return Err(Error::RetentionRegulatorLocked);
            }
            vbat.ldoctla().write(|w| w.0 = LDOCTL_ON);
            vbat.ldoctlb().write(|w| w.0 = 0);
        }
        let mut polls = LDO_READY_POLLS;
        while !vbat.statusa().read().ldo_rdy() {
            polls -= 1;
            if polls == 0 {
                return Err(Error::RetentionRegulatorTimeout);
            }
        }
    }
    let ret = u32::from(!banks & 0xf) << LDORAMC_RET_SHIFT;
    vbat.ldoramc()
        .modify(|w| w.0 = (w.0 & !(0xf << LDORAMC_RET_SHIFT)) | ret);
    Ok(())
}

/// The wake-up pins that fired since their flags were last cleared, bit n for
/// `WUU_Pn` (RM Table 302); after a wake-up from Deep Power Down, the ones
/// that woke the chip. A module wake-up sets no flag here; the module's own
/// flag shows it.
pub fn wake_pins() -> u32 {
    pac::WUU0.pf().read().0
}

/// The bit of wake-up pin `P` in [`wake_pins`].
pub fn wake_bit<P: WakePin>() -> u32 {
    1 << P::INPUT
}

/// Clear the wake-up pins' flags.
pub fn clear_wake_pins() {
    pac::WUU0.pf().write(|w| w.0 = u32::MAX);
}

/// Whether the pads still hold the state they had on entry into Deep Power
/// Down (`SPC SC[ISO_CLR]`).
pub fn pads_isolated() -> bool {
    pac::SPC0.sc().read().0 & SC_ISO_CLR != 0
}

/// Release the pads to their PORT and GPIO settings after a wake-up from
/// Deep Power Down. Set up the wake-up pins as before first, so that
/// releasing them raises no stray wake-up flag.
pub fn release_isolation() {
    let spc = pac::SPC0;
    let iso = spc.sc().read().0 & SC_ISO_CLR;
    if iso != 0 {
        spc.sc().write(|w| w.0 = iso);
    }
}
