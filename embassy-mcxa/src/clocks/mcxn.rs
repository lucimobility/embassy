//! Initial MCXN clock support: CPU0 on FRO12, without voltage scaling or deep sleep.
//!
//! The fixed profile uses SIRC at 12 MHz and clk_1m at 1 MHz. Keep inherited
//! supply, SRAM ECC and flash wait states. Identical register maps do not imply
//! identical electrical limits, ROM/security behavior, or silicon errata.

use core::cell::RefCell;

use cortex_m::peripheral::SCB;

use crate::pac;

/// Configuration of the fixed MCXN clock profile.
pub mod config {
    /// Fixed FRO12 profile. No unsupported clock choices are accepted or ignored.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub struct ClocksConfig {}
}

/// A nominal clock frequency established by source/divider readback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Clock {
    /// Nominal frequency in hertz, following the MCXA clock API's `u32` convention.
    ///
    /// This is calculated from source/divider readback, not independently measured.
    pub frequency: u32,
}

/// Clocks available in the initial, non-deep-sleep MCXN profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Clocks {
    /// Main clock before the AHB divider; nominally 12 MHz in this profile.
    pub main_clk: Clock,
    /// Primary CPU/system/AHB clock after the AHB divider; nominally 12 MHz.
    pub cpu_system_clk: Clock,
    /// Slow peripheral-bus clock, fixed at one quarter of the system clock.
    pub slow_clk: Clock,
    /// Independent 1 MHz FRO12 output used by the OSTIMER time driver.
    pub clk_1m: Clock,
}

/// Startup phase retained in diagnostics when hardware does not settle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ClockPhase {
    /// Enable and validate the slow internal oscillator (FRO12).
    Sirc,
    /// Select and verify the source of the main system clock.
    MainSource,
    /// Configure and stabilize the AHB clock divider.
    AhbDivider,
    /// Release and stabilize the fixed slow-clock divider.
    SlowDivider,
    /// Enable or disable a peripheral's register-interface clock.
    PeripheralGate,
    /// Assert, release, or verify a peripheral reset.
    PeripheralReset,
}

impl core::fmt::Display for ClockPhase {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Sirc => "SIRC setup",
            Self::MainSource => "main clock source selection",
            Self::AhbDivider => "AHB divider setup",
            Self::SlowDivider => "slow clock divider setup",
            Self::PeripheralGate => "peripheral clock gating",
            Self::PeripheralReset => "peripheral reset",
        })
    }
}

/// A failure while establishing the MCXN clock profile or peripheral clocks.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ClockError {
    /// A clock snapshot was already published by an earlier initialization.
    AlreadyInitialized,
    /// The numeric device-type readback does not match the selected chip feature.
    /// Contains the observed `DEVICE_TYPE_NUM` value.
    WrongChip(u16),
    /// CPU1 is not held in reset on a dual-core chip.
    OtherCoreActive,
    /// Hardware did not reach the required state within the startup polling budget.
    Timeout(ClockPhase),
    /// A register readback did not match the supported profile or required state.
    InvalidReadback(ClockPhase),
    /// `LP_FLEXCOMMn` is owned by a driver of another personality (LPUARTn,
    /// LPSPIn or LPI2Cn). Contains `n`.
    FlexcommInUse(u8),
    /// LPUARTn and LPI2Cn share `LP_FLEXCOMMn`, and the second driver requested
    /// a different functional clock from the one the first programmed.
    /// Contains `n`.
    FlexcommClockMismatch(u8),
}

impl core::fmt::Display for ClockError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::AlreadyInitialized => f.write_str("clocks are already initialized"),
            Self::WrongChip(part) => write!(f, "unexpected MCXN device type {part:#06x}"),
            Self::OtherCoreActive => f.write_str("CPU1 must be held in reset"),
            Self::Timeout(phase) => write!(f, "timed out during {phase}"),
            Self::InvalidReadback(phase) => write!(f, "invalid readback during {phase}"),
            Self::FlexcommInUse(n) => write!(f, "LP_FLEXCOMM{n} is in use by another personality"),
            Self::FlexcommClockMismatch(n) => write!(f, "LP_FLEXCOMM{n} is shared with a different functional clock"),
        }
    }
}

impl core::error::Error for ClockError {}

static CLOCKS: critical_section::Mutex<RefCell<Option<Clocks>>> = critical_section::Mutex::new(RefCell::new(None));

// A finite polling budget, not a wall-clock timeout or an Embassy timer. No
// initialized timer is available while switching the clocks that feed it.
pub(crate) fn wait(phase: ClockPhase, mut ready: impl FnMut() -> bool) -> Result<(), ClockError> {
    for _ in 0..1_000_000 {
        if ready() {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(ClockError::Timeout(phase))
}

/// Establish the fixed FRO12 profile exactly once.
pub fn init(_config: config::ClocksConfig) -> Result<(), ClockError> {
    critical_section::with(|cs| {
        if CLOCKS.borrow_ref(cs).is_some() {
            return Err(ClockError::AlreadyInitialized);
        }
        let syscon = pac::SYSCON0;
        let part = (syscon.device_type().read().0 & 0xffff) as u16;
        if part != crate::_generated::MCXN_DEVICE_TYPE {
            return Err(ClockError::WrongChip(part));
        }
        #[cfg(not(feature = "_mcxn2xx"))]
        if !syscon.cpuctrl().read().cpu1rsten() {
            return Err(ClockError::OtherCoreActive);
        }

        // Enable the register interface only. Never reset a live clock block.
        syscon.ahbclkctrl2().modify(|w| w.set_scg(true));
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        let scg = pac::SCG0;
        if scg.sirccsr().read().sircerr() {
            return Err(ClockError::InvalidReadback(ClockPhase::Sirc));
        }
        scg.sirccsr().modify(|w| {
            // SIRCERR is W1C: do not clear a newly latched error in this RMW.
            w.set_sircerr(false);
            w.set_lk(false);
        });
        scg.sirccsr().modify(|w| {
            w.set_sircerr(false);
            w.set_sirc_clk_periph_en(true);
            w.set_sircsten(false);
        });
        wait(ClockPhase::Sirc, || scg.sirccsr().read().sircvld())?;
        if scg.sirccsr().read().sircerr() {
            return Err(ClockError::InvalidReadback(ClockPhase::Sirc));
        }

        // No regulator, SRAM-voltage or flash-wait-state write is needed for
        // this conservative profile. Retain adequate inherited flash timing
        // across the source/divider transition, including after downclocking.
        scg.rccr().modify(|w| w.set_scs(2u8.into()));
        wait(ClockPhase::MainSource, || scg.csr().read().scs().to_bits() == 2)?;
        syscon.ahbclkdiv().modify(|w| w.set_div(0));
        wait(ClockPhase::AhbDivider, || !syscon.ahbclkdiv().read().unstab())?;
        syscon.slowclkdiv().modify(|w| {
            w.set_reset(false);
            w.set_halt(false);
        });
        wait(ClockPhase::SlowDivider, || !syscon.slowclkdiv().read().unstab())?;

        // Establish ordinary WFE idle, not A's deep-sleep/FLASHWAKE policy.
        // As in the A clock driver, do not call Peripherals::steal(): it marks
        // the core singleton as taken even if we only use its SCB field.
        // SAFETY: SCB is a zero-sized handle containing only PhantomData.
        // This temporary handle is used on the primary core inside a critical
        // section solely for these two read-modify-write accessors. It does not
        // escape initialization or reserve the application's core peripherals.
        let mut scb: SCB = unsafe { core::mem::transmute(()) };
        scb.clear_sleeponexit();
        scb.clear_sleepdeep();
        pac::CMC0.ckctrl().modify(|w| w.set_ckmode(0u8.into()));
        pac::CMC0.flashcr().modify(|w| {
            w.set_flashdis(false);
            w.set_flashdoze(false);
        });
        cortex_m::asm::dsb();
        cortex_m::asm::isb();

        let divider = syscon.ahbclkdiv().read();
        let slow = syscon.slowclkdiv().read();
        if scg.csr().read().scs().to_bits() != 2 || divider.div() != 0 {
            return Err(ClockError::InvalidReadback(ClockPhase::MainSource));
        }
        if slow.halt() || slow.reset() {
            return Err(ClockError::InvalidReadback(ClockPhase::SlowDivider));
        }
        let system = 12_000_000 / (u32::from(divider.div()) + 1);
        *CLOCKS.borrow_ref_mut(cs) = Some(Clocks {
            main_clk: Clock { frequency: 12_000_000 },
            cpu_system_clk: Clock { frequency: system },
            slow_clk: Clock { frequency: system / 4 },
            clk_1m: Clock { frequency: 1_000_000 },
        });
        Ok(())
    })
}

/// Read the clock snapshot only after successful hardware initialization.
pub fn with_clocks<R: 'static>(f: impl FnOnce(&Clocks) -> R) -> Option<R> {
    critical_section::with(|cs| CLOCKS.borrow_ref(cs).as_ref().map(f))
}

pub(crate) trait Gate {
    /// Enable the register clock without disturbing inherited peripheral state.
    /// An already asserted reset is incompatible with non-destructive enabling.
    fn enable() -> Result<(), ClockError>;

    /// Gate the register clock off.
    ///
    /// # Safety
    ///
    /// No active user may access this peripheral while it is gated.
    unsafe fn disable() -> Result<(), ClockError>;

    /// Gate the clock, pulse the reset, then enable the clock.
    ///
    /// # Safety
    ///
    /// No active user may own this peripheral while its reset is pulsed.
    unsafe fn initialize() -> Result<(), ClockError>;
}

/// Gate a peripheral's register clock off.
///
/// # Safety
///
/// No active user may access this peripheral while it is gated.
pub(crate) unsafe fn disable<G: Gate>() {
    // A gate that fails to clear within the polling budget leaves nothing
    // further for a driver teardown path to do.
    let _ = unsafe { G::disable() };
}

/// N resets are active-high, with clocks disabled for the reset pulse.
#[doc(hidden)]
#[macro_export]
macro_rules! impl_mcxn_gate {
    ($name:ident, $clk_reg:ident, $rst_reg:ident, $clk_bit:ident, $rst_bit:ident, $group:expr) => {
        impl $crate::clocks::Gate for $crate::peripherals::$name {
            fn enable() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    if syscon.$rst_reg().read().$rst_bit() {
                        return Err($crate::clocks::ClockError::InvalidReadback(
                            $crate::clocks::ClockPhase::PeripheralReset,
                        ));
                    }
                    let clock = syscon.$clk_reg();
                    let mut mask = clock.read();
                    mask.0 = 0;
                    mask.[<set_ $clk_bit>](true);
                    syscon.ahbclkctrlset($group).write(|w| w.set_data(mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralGate,
                        || clock.read().$clk_bit())?;
                    cortex_m::asm::dsb();
                    cortex_m::asm::isb();
                    Ok(())
                }
            }

            unsafe fn disable() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    let clock = syscon.$clk_reg();
                    let mut mask = clock.read();
                    mask.0 = 0;
                    mask.[<set_ $clk_bit>](true);
                    syscon.ahbclkctrlclr($group).write(|w| w.set_data(mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralGate,
                        || !clock.read().$clk_bit())
                }
            }

            unsafe fn initialize() -> Result<(), $crate::clocks::ClockError> {
                ::pastey::paste! {
                    let syscon = $crate::pac::SYSCON0;
                    let reset = syscon.$rst_reg();
                    let mut reset_mask = reset.read();
                    reset_mask.0 = 0;
                    reset_mask.[<set_ $rst_bit>](true);
                    unsafe { <Self as $crate::clocks::Gate>::disable()? };
                    syscon.presetctrlset($group).write(|w| w.set_data(reset_mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralReset,
                        || reset.read().$rst_bit())?;
                    cortex_m::asm::dsb();
                    syscon.presetctrlclr($group).write(|w| w.set_data(reset_mask.0));
                    $crate::clocks::wait($crate::clocks::ClockPhase::PeripheralReset,
                        || !reset.read().$rst_bit())?;
                    <Self as $crate::clocks::Gate>::enable()
                }
            }
        }
    };
}

pub(crate) fn init_gpio_clocks() -> Result<(), ClockError> {
    // Resetting whole GPIO/PORT blocks would discard inherited access policy,
    // protection locks, and the state of pads this HAL does not own.
    crate::_generated::enable_gpio_clocks()
}

#[cfg(time_driver_ostimer)]
pub(crate) fn enable_ostimer_clock() -> Result<(), ClockError> {
    // SYSCON mux reset selects no clock. clk_1m is an independent FRO12 output.
    pac::SYSCON0.ostimerclksel().modify(|w| w.set_sel(2u8.into()));
    if pac::SYSCON0.ostimerclksel().read().sel().to_bits() != 2 {
        return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
    }
    unsafe { <crate::peripherals::OSTIMER0 as Gate>::initialize() }
}

/// Peripheral functional-clock selection for MCXN.
pub mod periph_helpers {
    use core::cell::Cell;

    use critical_section::Mutex;

    use super::{ClockError, ClockPhase, Gate, wait};
    use crate::pac;
    use crate::pac::lp_flexcomm::Persel;

    /// Frequency and sleep requirements of a peripheral's functional clock.
    pub struct PreEnableParts {
        /// The frequency fed into the peripheral after source selection and division.
        pub freq: u32,
        /// Always `None`: the MCXN clock profile has no deep-sleep support.
        pub wake_guard: Option<super::WakeGuard>,
    }

    /// `LP_FLEXCOMMn` functional clock source (`FCCLKSELn`), shared by the
    /// LPUART, LPSPI and LPI2C personalities.
    ///
    /// Only sources that the fixed FRO12 profile keeps running are offered.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[non_exhaustive]
    pub enum FlexcommClockSel {
        /// FRO 12 MHz.
        Fro12m,
    }

    impl FlexcommClockSel {
        const fn sel_bits(self) -> u8 {
            match self {
                Self::Fro12m => 2,
            }
        }

        const fn freq(self) -> u32 {
            match self {
                Self::Fro12m => 12_000_000,
            }
        }
    }

    /// LPUART functional clock source.
    pub type LpuartClockSel = FlexcommClockSel;
    /// LPI2C functional clock source.
    pub type Lpi2cClockSel = FlexcommClockSel;
    /// LPSPI functional clock source.
    pub type LpspiClockSel = FlexcommClockSel;

    /// An 8-bit SYSCON clock divider: divides the source by `n + 1`.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct Div8(u8);

    impl Div8 {
        /// Divide by one, or no division.
        pub const fn no_div() -> Self {
            Self(0)
        }

        /// Store a "raw" divisor value that divides the source by `n + 1`.
        pub const fn from_raw(n: u8) -> Self {
            Self(n)
        }

        /// Store a divisor that divides the source by `n`, for `n` in `1..=256`.
        pub const fn from_divisor(n: u16) -> Option<Self> {
            if n == 0 || n > 256 {
                None
            } else {
                Some(Self((n - 1) as u8))
            }
        }

        /// Convert into "raw" bits form.
        #[inline(always)]
        pub const fn into_bits(self) -> u8 {
            self.0
        }

        /// Convert into "divisor" form.
        #[inline(always)]
        pub const fn into_divisor(self) -> u32 {
            self.0 as u32 + 1
        }
    }

    /// Number of `LP_FLEXCOMMn` slots tracked for ownership.
    const FLEXCOMM_COUNT: usize = 10;

    /// A communications function hosted by an `LP_FLEXCOMMn`.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub(crate) enum FlexcommFunction {
        /// LPUARTn with TXD/RXD on FC_P1/FC_P0 (`PERSEL` = UART).
        Uart,
        /// LPUARTn with TXD/RXD on FC_P2/FC_P3, beside LPI2Cn (`PERSEL` = UART
        /// and I2C).
        UartShared,
        /// LPSPIn (`PERSEL` = SPI).
        Spi,
        /// LPI2Cn, alone (`PERSEL` = I2C) or beside LPUARTn.
        I2c,
    }

    impl FlexcommFunction {
        const fn bit(self) -> u8 {
            match self {
                Self::Uart | Self::UartShared => 1 << 0,
                Self::Spi => 1 << 1,
                Self::I2c => 1 << 2,
            }
        }

        const fn persel(self) -> Persel {
            match self {
                Self::Uart => Persel::Uart,
                Self::UartShared => Persel::UartAndI2c,
                Self::Spi => Persel::Spi,
                Self::I2c => Persel::I2c,
            }
        }
    }

    /// The selected personality of one `LP_FLEXCOMMn` and the functions in use.
    #[derive(Copy, Clone)]
    struct Slot {
        persel: Persel,
        functions: u8,
    }

    /// Ownership of each `LP_FLEXCOMMn`.
    ///
    /// `LPUARTn`, `LPSPIn` and `LPI2Cn` are separate singletons over one block,
    /// so ownership is arbitrated here rather than by the type system. A claim
    /// by a function that already holds the slot succeeds: the singleton for
    /// that function is unique, so the holder is the same peripheral
    /// (re-initialized after a leaked driver, or by a controller/target pair
    /// constructed one after the other).
    static FLEXCOMM_SLOTS: Mutex<Cell<[Slot; FLEXCOMM_COUNT]>> = Mutex::new(Cell::new(
        [Slot {
            persel: Persel::None,
            functions: 0,
        }; FLEXCOMM_COUNT],
    ));

    /// How a claim brings up its function.
    enum Claim {
        /// No other function holds the block: gate, clock, reset and select.
        Fresh,
        /// Another function is live: leave the clock and reset alone.
        Join,
    }

    fn claim_flexcomm(index: usize, function: FlexcommFunction) -> Result<Claim, ClockError> {
        critical_section::with(|cs| {
            let cell = FLEXCOMM_SLOTS.borrow(cs);
            let mut slots = cell.get();
            let slot = &mut slots[index];
            let claim = if slot.functions & !function.bit() == 0 {
                slot.persel = function.persel();
                Claim::Fresh
            } else {
                // `slot.persel` only tells the UART personalities apart here;
                // whether `PSELID` still needs switching is read back from the
                // hardware, since a refused join may have left it unchanged.
                match (function, slot.persel) {
                    (FlexcommFunction::I2c, Persel::UartAndI2c) => Claim::Join,
                    (FlexcommFunction::UartShared, Persel::I2c | Persel::UartAndI2c) => {
                        slot.persel = Persel::UartAndI2c;
                        Claim::Join
                    }
                    _ => return Err(ClockError::FlexcommInUse(index as u8)),
                }
            };
            slot.functions |= function.bit();
            cell.set(slots);
            Ok(claim)
        })
    }

    /// Whether the personality `flexcomm` selects includes `function`, so its
    /// sub-block's registers are reachable.
    ///
    /// `LP_FLEXCOMMn` has one interrupt line, so a handler bound to it can run
    /// while another personality is selected, and must check this before
    /// touching its registers.
    pub(crate) fn flexcomm_hosts(flexcomm: pac::lp_flexcomm::LpFlexcomm, function: FlexcommFunction) -> bool {
        let persel = flexcomm.pselid().read().persel();
        match function {
            FlexcommFunction::Uart | FlexcommFunction::UartShared => {
                matches!(persel, Persel::Uart | Persel::UartAndI2c)
            }
            FlexcommFunction::Spi => persel == Persel::Spi,
            FlexcommFunction::I2c => matches!(persel, Persel::I2c | Persel::UartAndI2c),
        }
    }

    /// Release `function`'s hold on `LP_FLEXCOMMn`.
    ///
    /// Returns `true` if no function holds the block afterwards, so the caller
    /// may gate its clock and disable its interrupt.
    pub(crate) fn release_flexcomm(index: usize, function: FlexcommFunction) -> bool {
        critical_section::with(|cs| {
            let cell = FLEXCOMM_SLOTS.borrow(cs);
            let mut slots = cell.get();
            slots[index].functions &= !function.bit();
            let free = slots[index].functions == 0;
            cell.set(slots);
            free
        })
    }

    /// A function's hold on an `LP_FLEXCOMMn`, released on drop.
    pub(crate) struct FlexcommOwner {
        index: u8,
        function: FlexcommFunction,
    }

    impl FlexcommOwner {
        /// Keep the claim past this value's lifetime; the caller releases it
        /// with [`release_flexcomm`].
        pub(crate) fn forget(self) {
            core::mem::forget(self);
        }
    }

    impl Drop for FlexcommOwner {
        fn drop(&mut self) {
            release_flexcomm(self.index as usize, self.function);
        }
    }

    /// Claim `LP_FLEXCOMMn` for `function` and bring it up.
    ///
    /// When no other function holds the block, the clock source and divider
    /// are programmed while the bus clock is gated, then the block is reset
    /// and `PSELID.PERSEL` is written before any register of the selected
    /// sub-block is accessed (RM 66.2.4). The reset also clears any
    /// personality a previous owner selected.
    ///
    /// LPUARTn on FC_P2/FC_P3 and LPI2Cn can hold the block together in the
    /// UART and I2C personality. The second of them joins without a reset and
    /// must request the functional clock the first one programmed, since the
    /// two share it.
    ///
    /// Fails without touching the hardware with [`ClockError::FlexcommInUse`]
    /// if a function that cannot share the block holds it, or with
    /// [`ClockError::FlexcommClockMismatch`] if the shared clock differs.
    ///
    /// # Safety
    ///
    /// No other driver of the same function may be using `LP_FLEXCOMMn`.
    pub(crate) unsafe fn enable_flexcomm<G: Gate>(
        index: usize,
        flexcomm: pac::lp_flexcomm::LpFlexcomm,
        function: FlexcommFunction,
        source: FlexcommClockSel,
        div: Div8,
    ) -> Result<(PreEnableParts, FlexcommOwner), ClockError> {
        let claim = claim_flexcomm(index, function)?;
        let owner = FlexcommOwner {
            index: index as u8,
            function,
        };

        let syscon = pac::SYSCON0;
        let clkdiv = syscon.flexcommclkdiv(index);
        let select = |persel: Persel| {
            flexcomm.pselid().write(|w| w.set_persel(persel));
            if flexcomm.pselid().read().persel() != persel {
                return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
            }
            Ok(())
        };

        match claim {
            Claim::Join => {
                if syscon.fcclksel(index).read().sel().to_bits() != source.sel_bits()
                    || clkdiv.read().div() != div.into_bits()
                {
                    return Err(ClockError::FlexcommClockMismatch(index as u8));
                }
                // LPI2Cn keeps SDA/SCL on FC_P0/FC_P1 in both personalities, so
                // switching from I2C to UART and I2C leaves it undisturbed.
                let persel = function.persel();
                if persel == Persel::UartAndI2c && flexcomm.pselid().read().persel() != persel {
                    select(persel)?;
                }
            }
            Claim::Fresh => {
                unsafe { G::disable()? };

                syscon.fcclksel(index).write(|w| w.set_sel(source.sel_bits().into()));
                clkdiv.write(|w| {
                    w.set_div(div.into_bits());
                    w.set_halt(true);
                    w.set_reset(true);
                });
                clkdiv.write(|w| w.set_div(div.into_bits()));
                wait(ClockPhase::PeripheralGate, || !clkdiv.read().unstab())?;
                if syscon.fcclksel(index).read().sel().to_bits() != source.sel_bits()
                    || clkdiv.read().div() != div.into_bits()
                {
                    return Err(ClockError::InvalidReadback(ClockPhase::PeripheralGate));
                }

                unsafe { G::initialize()? };
                select(function.persel())?;
            }
        }

        Ok((
            PreEnableParts {
                freq: source.freq() / div.into_divisor(),
                wake_guard: None,
            },
            owner,
        ))
    }
}

/// A token that keeps the core out of deep sleep.
///
/// The MCXN clock profile does not enter deep sleep, so no driver ever holds one.
#[derive(Clone)]
pub enum WakeGuard {}
