//! LPADC driver.
//!
//! On MCXN, ADC channels have an A side and a B side: a pin's channel is
//! converted on the side its pin routes to. Gain calibration covers both
//! sides, and conversion results go to FIFO 0.
use core::marker::PhantomData;
use core::ops::{Deref, RangeInclusive};

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_time::{Duration, Instant};
use maitake_sync::WaitCell;
use nxp_pac::adc::TcompIe;

#[cfg(not(feature = "_mcxn"))]
use crate::clocks::periph_helpers::{AdcClockSel, AdcConfig, Div4, PreEnableParts};
#[cfg(feature = "_mcxn")]
use crate::clocks::periph_helpers::{AdcClockSel, Div8, PreEnableParts};
use crate::clocks::{ClockError, Gate, WakeGuard};
#[cfg(not(feature = "_mcxn"))]
use crate::clocks::{PoweredClock, enable_and_reset};
#[cfg(feature = "_mcxn")]
use crate::gpio::Mux;
use crate::gpio::{AnyPin, GpioPin, SealedPin};
use crate::interrupt::typelevel::{Handler, Interrupt};
use crate::pac::adc::{CalAvgs as Avgs, CalAvgs, Cmpen, Loop as HwLoop, Next, Refsel, Sts, Tcmd, Tpri, Tprictrl};
#[cfg(not(feature = "_mcxn"))]
use crate::pac::port::Mux;
use crate::pac::{self};

/// Trigger priority policy for ADC conversions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum TriggerPriorityPolicy {
    ConvPreemptImmediatelyNotAutoResumed = 0,
    ConvPreemptSoftlyNotAutoResumed = 1,
    ConvPreemptImmediatelyAutoRestarted = 4,
    ConvPreemptSoftlyAutoRestarted = 5,
    ConvPreemptImmediatelyAutoResumed = 12,
    ConvPreemptSoftlyAutoResumed = 13,
    ConvPreemptSubsequentlyNotAutoResumed = 2,
    ConvPreemptSubsequentlyAutoRestarted = 6,
    ConvPreemptSubsequentlyAutoResumed = 14,
    TriggerPriorityExceptionDisabled = 16,
}

/// The reference voltage used by the ADC
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum ReferenceVoltage {
    #[default]
    VrefHReferencePin = 0b00,
    VrefI = 0b01,
    VddaAnaPin = 0b10,
}

/// Configuration for the LPADC peripheral.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Control system transition to Stop and Wait power modes while
    /// ADC is converting.
    ///
    /// When enabled in Doze mode, immediate entries to Wait or Stop
    /// are allowed.
    ///
    /// When disabled, the ADC will wait for the current averaging
    /// iteration/FIFO storage to complete before acknowledging stop
    /// or wait mode entry.
    pub enable_in_doze_mode: bool,

    /// Auto-Calibration Averages.
    pub calibration_average_mode: CalAvgs,

    /// When true, the ADC analog circuits are pre-enabled and ready to execute
    /// conversions without startup delays (at the cost of higher DC
    /// current consumption).
    pub power_pre_enabled: bool,

    /// Power-up delay value (in ADC clock cycles)
    pub power_up_delay: u8,

    /// Reference voltage source selection
    pub reference_voltage_source: ReferenceVoltage,

    /// Power mode: `false` selects low power and `true` selects high power
    /// (on MCXN, the lowest and highest `CFG[PWRSEL]` settings).
    pub power_level_mode: bool,

    /// Trigger priority policy for handling multiple triggers
    pub trigger_priority_policy: TriggerPriorityPolicy,

    /// Controls the duration of pausing during command execution
    /// sequencing. The pause delay is a count of (convPauseDelay*4)
    /// ADCK cycles.
    ///
    /// The available value range is in 9-bit.
    /// When None, the pausing function is not enabled
    pub conv_pause_delay: Option<u16>,

    /// Power configuration (normal/deep sleep behavior)
    #[cfg(not(feature = "_mcxn"))]
    pub power: PoweredClock,

    /// ADC clock source selection
    pub source: AdcClockSel,

    /// Clock divider for ADC clock
    #[cfg(not(feature = "_mcxn"))]
    pub div: Div4,

    /// Clock divider for the ADC clock (`ADCnCLKDIV`)
    #[cfg(feature = "_mcxn")]
    pub div: Div8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            enable_in_doze_mode: true,
            calibration_average_mode: CalAvgs::NoAverage,
            power_pre_enabled: false,
            power_up_delay: 0x80,
            reference_voltage_source: Default::default(),
            power_level_mode: false,
            trigger_priority_policy: TriggerPriorityPolicy::ConvPreemptImmediatelyNotAutoResumed,
            conv_pause_delay: None,
            #[cfg(not(feature = "_mcxn"))]
            power: PoweredClock::NormalEnabledDeepSleepDisabled,
            #[cfg(not(feature = "_mcxn"))]
            source: AdcClockSel::FroLfDiv,
            #[cfg(not(feature = "_mcxn"))]
            div: Div4::no_div(),
            #[cfg(feature = "_mcxn")]
            source: AdcClockSel::Fro12m,
            #[cfg(feature = "_mcxn")]
            div: Div8::no_div(),
        }
    }
}

/// The ID for a command
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CommandId {
    Cmd1 = 1,
    Cmd2 = 2,
    Cmd3 = 3,
    Cmd4 = 4,
    Cmd5 = 5,
    Cmd6 = 6,
    Cmd7 = 7,
}

impl From<u8> for CommandId {
    fn from(value: u8) -> Self {
        match value {
            1 => Self::Cmd1,
            2 => Self::Cmd2,
            3 => Self::Cmd3,
            4 => Self::Cmd4,
            5 => Self::Cmd5,
            6 => Self::Cmd6,
            7 => Self::Cmd7,
            _ => unreachable!(),
        }
    }
}

/// Select the compare functionality of the ADC
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Compare {
    /// Do not perform compare operation. Always store the conversion result to the FIFO.
    Disabled,
    /// Store conversion result to FIFO at end
    /// of averaging only if compare is true. If compare is false do not store
    /// the result to the FIFO. In either the true or false condition, the LOOP
    /// setting is considered and increments the LOOP counter before deciding
    /// whether the current command has completed or additional LOOP
    /// iterations are required.
    StoreIf(CompareFunction),
    /// Store conversion result to FIFO at end of
    /// averaging only if compare is true. Once the true condition is found the
    /// LOOP setting is considered and increments the LOOP counter before
    /// deciding whether the current command has completed or additional
    /// LOOP iterations are required. If the compare is false do not store the
    /// result to the FIFO. The conversion is repeated without consideration of
    /// LOOP setting and does not increment the LOOP counter.
    SkipUntil(CompareFunction),
}

impl Compare {
    fn cmp_en(&self) -> Cmpen {
        match self {
            Compare::Disabled => Cmpen::DisabledAlwaysStoreResult,
            Compare::StoreIf(_) => Cmpen::CompareResultStoreIfTrue,
            Compare::SkipUntil(_) => Cmpen::CompareResultKeepConvertingUntilTrueStoreIfTrue,
        }
    }

    /// Get the CVL & CVH values
    fn get_vals(&self) -> (u16, u16) {
        match self {
            Compare::Disabled => (0, 0),
            Compare::StoreIf(compare_function) | Compare::SkipUntil(compare_function) => compare_function.get_vals(),
        }
    }
}

/// Type that specifies the function used for the compare feature of the ADC.
///
/// This determines the `CVL` & `CVH` values.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CompareFunction {
    /// The compare will succeed when the value is *not* in the specified range
    OutsideRange(RangeInclusive<u16>),
    /// The compare will succeed when the value is lower than the specified value
    LessThan(u16),
    /// The compare will succeed when the value is higher than the specified value
    GreaterThan(u16),
    /// The compare will succeed when the value is in the specified range
    InsideRange(RangeInclusive<u16>),
}

impl CompareFunction {
    /// Get the CVL & CVH values
    fn get_vals(&self) -> (u16, u16) {
        match self {
            CompareFunction::OutsideRange(range) => {
                assert!(!range.is_empty());
                (*range.start(), *range.end())
            }
            CompareFunction::LessThan(val) => (*val, u16::MAX),
            CompareFunction::GreaterThan(val) => (0, *val),
            CompareFunction::InsideRange(range) => {
                assert!(!range.is_empty());
                (*range.end(), *range.start())
            }
        }
    }
}

enum Channels<'a, T> {
    Single([Peri<'a, AnyAdcPin<T>>; 1]),
    Multi(&'a [Peri<'a, AnyAdcPin<T>>]),
}

impl<'a, T> Deref for Channels<'a, T> {
    type Target = [Peri<'a, AnyAdcPin<T>>];

    fn deref(&self) -> &Self::Target {
        match self {
            Channels::Single(single) => single,
            Channels::Multi(multi) => multi,
        }
    }
}

/// A command that can be executed by the ADC
pub struct Command<'a, T> {
    /// When true, if
    increment_channel: bool,
    /// The number of times the command is run. Range = `0..=15`.
    /// If [Self::increment_channel] is true, the repeats happen on different channels
    loop_count: u8,

    config: CommandConfig,
    channels: Channels<'a, T>,
    /// Pull on the command's pads.
    pull: crate::gpio::Pull,
}

impl<'a, T: Instance> Command<'a, T> {
    /// A command that does one conversion on a channel
    pub fn new_single(channel: Peri<'a, impl Into<AnyAdcPin<T>> + PeripheralType>, config: CommandConfig) -> Self {
        Self {
            increment_channel: false,
            loop_count: 0,
            config,
            channels: Channels::Single([channel.into()]),
            pull: crate::gpio::Pull::Disabled,
        }
    }

    /// A command that does multiple conversions on a channel.
    /// - `num_loops`: The amount of times the command is run. Range: `1..=16`
    pub fn new_looping(
        channel: Peri<'a, impl Into<AnyAdcPin<T>> + PeripheralType>,
        num_loops: u8,
        config: CommandConfig,
    ) -> Result<Self, Error> {
        if !(1..=16).contains(&num_loops) {
            return Err(Error::InvalidConfig);
        }

        Ok(Self {
            increment_channel: false,
            loop_count: num_loops - 1,
            config,
            channels: Channels::Single([channel.into()]),
            pull: crate::gpio::Pull::Disabled,
        })
    }

    /// A command that does multiple conversions on multiple channels
    pub fn new_multichannel(channels: &'a [Peri<'a, AnyAdcPin<T>>], config: CommandConfig) -> Result<Self, Error> {
        if !(1..=15).contains(&channels.len()) {
            return Err(Error::InvalidConfig);
        }

        let mut next_channel = channels[0].channel + 1;
        for pin in channels.iter().skip(1) {
            if pin.channel != next_channel || pin.side != channels[0].side {
                return Err(Error::InvalidConfig);
            }
            next_channel = pin.channel + 1;
        }

        Ok(Self {
            increment_channel: true,
            loop_count: channels.len() as u8,
            config,
            channels: Channels::Multi(channels),
            pull: crate::gpio::Pull::Disabled,
        })
    }

    /// Pull the command's pads up or down while the ADC owns them; they have
    /// no pull by default. [`Adc::set_pull`] changes it later, for example to
    /// tell a floating input from one strapped high or low by converting with
    /// each pull. Internal channels have no pad and ignore it.
    pub fn with_pull(mut self, pull: crate::gpio::Pull) -> Self {
        self.pull = pull;
        self
    }
}

/// Configuration for a conversion command
#[derive(Clone, PartialEq, Eq)]
pub struct CommandConfig {
    /// The command that will be executed next.
    ///
    /// If None, conversion will end
    pub chained_command: Option<CommandId>,
    /// The averaging done on a conversion
    pub averaging: Avgs,
    /// The sampling time of a conversion
    pub sample_time: Sts,
    /// The compare function being used
    pub compare: Compare,
    /// Resolution: `false` selects standard single-ended 12-bit conversion and
    /// `true` selects high-resolution single-ended 16-bit conversion.
    pub resolution: bool,
    /// When false, the command will not wait for a trigger once the command sequence has been started.
    /// When true, a trigger is required before the command is started.
    pub wait_for_trigger: bool,
}

impl Default for CommandConfig {
    fn default() -> Self {
        Self {
            chained_command: None,
            averaging: Avgs::NoAverage,
            sample_time: Sts::Sample3p5,
            compare: Compare::Disabled,
            resolution: false,
            wait_for_trigger: false,
        }
    }
}

/// Configuration for a conversion trigger.
///
/// Defines how a trigger initiates ADC conversions.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Trigger {
    /// The command that is triggered by this trigger
    pub target_command_id: CommandId,
    pub delay_power: u8,
    /// The priority level of the trigger
    pub priority: Tpri,
    pub enable_hardware_trigger: bool,
    pub resync: bool,
    pub synchronous: bool,
}

impl Default for Trigger {
    fn default() -> Self {
        Trigger {
            target_command_id: CommandId::Cmd1,
            delay_power: 0,
            priority: Tpri::HighestPriority,
            enable_hardware_trigger: false,
            resync: false,
            synchronous: false,
        }
    }
}

/// ADC Error types
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// FIFO is empty, no conversion result available
    FifoEmpty,
    /// FIFO is empty, but the adc is active and a new conversion will be ready soon
    FifoPending,
    /// Invalid configuration
    InvalidConfig,
    /// Too many commands
    TooManyCommands,
    /// Too many triggers
    TooManyTriggers,
    /// Tried to call a trigger that was not configured
    NoTrigger,
    /// Clock configuration error.
    ClockSetup(ClockError),
    /// Calibration did not complete in the time its averaging setting and
    /// the ADC clock allow.
    CalibrationTimeout,
}

/// Result of an ADC conversion.
///
/// Contains the conversion value and metadata about the conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Conversion {
    /// The command that performed this conversion
    pub command: CommandId,
    /// For a looping command, the loop index. For a multichannel command, the channel index.
    pub loop_channel_index: u8,
    /// The trigger that triggered the command to run
    pub trigger_id_source: u8,
    /// The converted value, normalized to the configured resolution (0–4095 for 12-bit, 0–65535 for 16-bit)
    pub conv_value: u16,
}

/// ADC driver instance.
pub struct Adc<'a, M: Mode> {
    commands: &'a [Command<'a, ()>],
    num_triggers: u8,
    info: &'static Info,
    /// Bound on each calibration wait.
    cal_timeout: Duration,
    _wg: Option<WakeGuard>,
    _mode: PhantomData<M>,
}

impl<'a> Adc<'a, Blocking> {
    /// Create a new blocking instance of the ADC
    pub fn new_blocking<T: Instance>(
        _inst: Peri<'a, T>,
        commands: &'a [Command<'a, T>],
        triggers: &[Trigger],
        config: Config,
    ) -> Result<Self, Error> {
        // Safety:
        // We transmute the ADC instance to a `()`. This is fine since the `T` is only a phantomdata.
        // Because we're now in this function, we don't need this info anymore.
        let commands = unsafe { core::mem::transmute::<&[Command<'_, T>], &[Command<'_, ()>]>(commands) };

        let parts = enable_clock::<T>(&config)?;

        Self::new_inner(T::info(), commands, triggers, config, parts)
    }
}

impl<'a> Adc<'a, Async> {
    /// Create a new async instance of the ADC
    pub fn new_async<T: Instance>(
        _inst: Peri<'a, T>,
        _irq: impl crate::interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'a,
        commands: &'a [Command<'a, T>],
        triggers: &[Trigger],
        config: Config,
    ) -> Result<Self, Error> {
        // Safety:
        // We transmute the ADC instance to a `()`. This is fine since the `T` is only a phantomdata.
        // Because we're now in this function, we don't need this info anymore.
        let commands = unsafe { core::mem::transmute::<&[Command<'_, T>], &[Command<'_, ()>]>(commands) };

        let parts = enable_clock::<T>(&config)?;

        let adc = Self::new_inner(T::info(), commands, triggers, config, parts)?;

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        Ok(adc)
    }

    /// Reads the current conversion result from the fifo or waits for the next one if it's pending.
    ///
    /// If no conversion is pending, None is returned.
    pub async fn wait_get_conversion(&mut self) -> Option<Conversion> {
        let _busy = crate::clocks::busy_guard();
        self.info
            .wait_cell()
            .wait_for_value(|| {
                // Enable the interrupts. They get disabled in the interrupt handler
                self.info.regs().ie().write(|reg| {
                    reg.set_fwmie0(true);
                    reg.set_tcomp_ie(TcompIe::AllTriggerCompletesEnabled);
                });

                match self.try_get_conversion() {
                    Ok(result) => Some(Some(result)),
                    Err(Error::FifoPending) => None,
                    Err(Error::FifoEmpty) => Some(None),
                    _ => unreachable!(),
                }
            })
            .await
            .unwrap()
    }

    /// Reads the current conversion result from the fifo or waits for the next one even if no conversion is currently pending.
    ///
    /// If no conversion is pending, None is returned.
    pub async fn wait_conversion(&mut self) -> Conversion {
        let _busy = crate::clocks::busy_guard();
        self.info
            .wait_cell()
            .wait_for_value(|| {
                // Enable the interrupts. They get disabled in the interrupt handler
                self.info.regs().ie().write(|reg| {
                    reg.set_fwmie0(true);
                    reg.set_tcomp_ie(TcompIe::AllTriggerCompletesEnabled);
                });

                match self.try_get_conversion() {
                    Ok(result) => Some(result),
                    Err(Error::FifoPending) => None,
                    Err(Error::FifoEmpty) => None,
                    _ => unreachable!(),
                }
            })
            .await
            .unwrap()
    }
}

impl<'a, M: Mode> Adc<'a, M> {
    /// Change the pull on `command`'s pads (see [`Command::with_pull`]).
    ///
    /// Fails with [`Error::InvalidConfig`] if this ADC has no such command.
    pub fn set_pull(&mut self, command: CommandId, pull: crate::gpio::Pull) -> Result<(), Error> {
        let command = self.commands.get(command as usize - 1).ok_or(Error::InvalidConfig)?;
        for channel in command.channels.deref() {
            if let Some(pin) = &channel.pin {
                pin.set_pull(pull);
            }
        }
        Ok(())
    }

    /// Trigger ADC conversion(s) via software.
    ///
    /// Initiates conversion(s) for the trigger(s) specified in the bitmask.
    /// Each bit in the mask corresponds to a trigger ID (bit 0 = trigger 0, etc.).
    ///
    /// # Arguments
    /// * `trigger_id_mask` - Bitmask of trigger IDs to activate (bit N = trigger N)
    ///
    /// # Returns
    /// * `Ok(())` if the trigger mask was valid
    /// * [Error::NoTrigger] if the mask is calling a trigger that's not configured
    pub fn do_software_trigger(&mut self, trigger_id_mask: u8) -> Result<(), Error> {
        if (8 - trigger_id_mask.leading_zeros()) > self.num_triggers as u32 {
            return Err(Error::NoTrigger);
        }
        self.info.regs().swtrig().write(|w| w.0 = trigger_id_mask as u32);
        Ok(())
    }

    /// Reset the FIFO buffer.
    ///
    /// Clears all pending conversion results from the FIFO.
    pub fn do_reset_fifo(&mut self) {
        self.info.regs().ctrl().modify(|w| w.set_rstfifo0(true));
    }

    /// Get conversion result from FIFO.
    ///
    /// Returns:
    /// - `Ok(ConvResult)` if a result is available
    /// - [Error::FifoEmpty] if the FIFO is empty
    /// - [Error::FifoPending] if the FIFO is empty, but the adc is active
    pub fn try_get_conversion(&mut self) -> Result<Conversion, Error> {
        if fctrl0(self.info.regs()).read().fcount() == 0 {
            if self.info.regs().stat().read().adc_active() {
                return Err(Error::FifoPending);
            }
            return Err(Error::FifoEmpty);
        }

        let fifo = resfifo0(self.info.regs()).read();
        let cmd_index = fifo.cmdsrc() as usize;
        let raw_value = fifo.d();

        // Normalize the raw ADC result based on the configured resolution.
        // In 12-bit mode, the LPADC stores results left-justified in the
        // 16-bit RESFIFO D field (bits [15:3]), so right-shift by 3 to
        // produce the actual 12-bit value (0–4095).
        // In 16-bit mode, the full 16-bit range is used and no shift is needed.
        let conv_value = if cmd_index > 0 && cmd_index <= self.commands.len() {
            match self.commands[cmd_index - 1].config.resolution {
                false => raw_value >> 3,
                true => raw_value,
            }
        } else {
            raw_value
        };

        Ok(Conversion {
            command: (fifo.cmdsrc() as u8).into(),
            loop_channel_index: fifo.loopcnt() as u8,
            trigger_id_source: fifo.tsrc() as u8,
            conv_value,
        })
    }

    fn new_inner(
        info: &'static Info,
        commands: &'a [Command<'a, ()>],
        triggers: &[Trigger],
        config: Config,
        parts: PreEnableParts,
    ) -> Result<Self, Error> {
        if commands.len() > 7 {
            return Err(Error::TooManyCommands);
        }
        if triggers.len() > 4 {
            return Err(Error::TooManyTriggers);
        }

        // Commands must only chain other existing commands
        if commands.iter().any(|c| {
            c.config
                .chained_command
                .is_some_and(|cc| (cc as u8 - 1) >= commands.len() as u8)
        }) {
            return Err(Error::InvalidConfig);
        }

        // Triggers must only target existing commands
        if triggers
            .iter()
            .any(|t| (t.target_command_id as u8 - 1) >= commands.len() as u8)
        {
            return Err(Error::InvalidConfig);
        }

        let adc = info.regs();

        /* Reset the module. */
        adc.ctrl().modify(|w| w.set_rst(true));
        adc.ctrl().modify(|w| w.set_rst(false));

        adc.ctrl().modify(|w| w.set_rstfifo0(true));

        /* Disable the module before setting configuration. */
        adc.ctrl().modify(|w| w.set_adcen(false));

        /* Configure the module generally. */
        adc.ctrl().modify(|w| w.set_dozen(!config.enable_in_doze_mode));

        /* Set calibration average mode. */
        adc.ctrl().modify(|w| w.set_cal_avgs(config.calibration_average_mode));

        adc.cfg().write(|w| {
            w.set_pwren(config.power_pre_enabled);

            w.set_pudly(config.power_up_delay);
            w.set_refsel(Refsel::from_bits(config.reference_voltage_source as u8));
            #[cfg(not(feature = "_mcxn"))]
            w.set_pwrsel(config.power_level_mode);
            #[cfg(feature = "_mcxn")]
            w.set_pwrsel(if config.power_level_mode {
                pac::adc::Pwrsel::Highest
            } else {
                pac::adc::Pwrsel::Lowest
            });
            w.set_tprictrl(match config.trigger_priority_policy {
                TriggerPriorityPolicy::ConvPreemptSoftlyNotAutoResumed
                | TriggerPriorityPolicy::ConvPreemptSoftlyAutoRestarted
                | TriggerPriorityPolicy::ConvPreemptSoftlyAutoResumed => Tprictrl::FinishCurrentOnPriority,
                TriggerPriorityPolicy::ConvPreemptSubsequentlyNotAutoResumed
                | TriggerPriorityPolicy::ConvPreemptSubsequentlyAutoRestarted
                | TriggerPriorityPolicy::ConvPreemptSubsequentlyAutoResumed => Tprictrl::FinishSequenceOnPriority,
                _ => Tprictrl::AbortCurrentOnPriority,
            });
            w.set_tres(matches!(
                config.trigger_priority_policy,
                TriggerPriorityPolicy::ConvPreemptImmediatelyAutoRestarted
                    | TriggerPriorityPolicy::ConvPreemptSoftlyAutoRestarted
                    | TriggerPriorityPolicy::ConvPreemptImmediatelyAutoResumed
                    | TriggerPriorityPolicy::ConvPreemptSoftlyAutoResumed
                    | TriggerPriorityPolicy::ConvPreemptSubsequentlyAutoRestarted
                    | TriggerPriorityPolicy::ConvPreemptSubsequentlyAutoResumed
            ));
            w.set_tcmdres(matches!(
                config.trigger_priority_policy,
                TriggerPriorityPolicy::ConvPreemptImmediatelyAutoResumed
                    | TriggerPriorityPolicy::ConvPreemptSoftlyAutoResumed
                    | TriggerPriorityPolicy::ConvPreemptSubsequentlyAutoResumed
                    | TriggerPriorityPolicy::TriggerPriorityExceptionDisabled
            ));
            w.set_hpt_exdi(matches!(
                config.trigger_priority_policy,
                TriggerPriorityPolicy::TriggerPriorityExceptionDisabled
            ));
        });

        if let Some(pause_delay) = config.conv_pause_delay {
            adc.pause().write(|w| {
                w.set_pauseen(true);
                w.set_pausedly(pause_delay);
            });
        } else {
            adc.pause().write(|w| w.set_pauseen(false));
        }

        // Set fifo watermark level to 0, so any data will trigger the possible interrupt
        fctrl0(adc).write(|w| w.set_fwmark(0));

        for (index, command) in commands.iter().enumerate() {
            for channel in command.channels.deref() {
                channel.mux(command.pull);
            }

            let cmdl = adc.cmdl(index);
            let cmdh = adc.cmdh(index);

            cmdl.write(|w| {
                w.set_adch(command.channels[0].channel);
                w.set_mode(command.config.resolution);
                #[cfg(feature = "_mcxn")]
                w.set_ctype(match command.channels[0].side {
                    Side::A => pac::adc::Ctype::SingleEndedASideChannel,
                    Side::B => pac::adc::Ctype::SingleEndedBSideChannel,
                });
            });

            cmdh.write(|w| {
                w.set_next(Next::from_bits(
                    command.config.chained_command.map(|cc| cc as u8).unwrap_or_default(),
                ));
                w.set_loop_(HwLoop::from_bits(command.loop_count));
                w.set_avgs(command.config.averaging);
                w.set_sts(command.config.sample_time);
                w.set_cmpen(command.config.compare.cmp_en());
                w.set_wait_trig(command.config.wait_for_trigger);
                w.set_lwi(command.increment_channel);
            });

            info.regs().cv(index).write(|reg| {
                let (cvl, cvh) = command.config.compare.get_vals();
                reg.set_cvl(cvl);
                reg.set_cvh(cvh);
            });
        }

        for (index, trigger) in triggers.iter().enumerate() {
            let tctrl = adc.tctrl(index);

            tctrl.write(|w| {
                w.set_tcmd(Tcmd::from_bits(trigger.target_command_id as u8));
                w.set_tdly(trigger.delay_power);
                w.set_tpri(trigger.priority);
                w.set_hten(trigger.enable_hardware_trigger);
                w.set_rsync(trigger.resync);
                #[cfg(not(feature = "_mcxn"))]
                w.set_tsync(trigger.synchronous);
            });
        }

        // Enable ADC
        adc.ctrl().modify(|w| w.set_adcen(true));

        Ok(Self {
            commands,
            num_triggers: triggers.len() as u8,
            info,
            cal_timeout: calibration_timeout(parts.freq, config.calibration_average_mode),
            _wg: parts.wake_guard,
            _mode: PhantomData,
        })
    }

    /// Perform offset calibration, waiting for it to complete.
    ///
    /// # Errors
    ///
    /// Returns [`Error::CalibrationTimeout`] if the ADC does not report the
    /// calibration complete in time; the ADC is then left as it is, and
    /// constructing the driver again resets it.
    pub fn do_offset_calibration(&mut self) -> Result<(), Error> {
        self.info.regs().ctrl().modify(|w| w.set_calofs(true));
        self.wait_calibration(|adc| adc.stat().read().cal_rdy())
    }

    /// Spin until `ready`, for at most the calibration timeout.
    fn wait_calibration(&self, ready: impl Fn(pac::adc::Adc) -> bool) -> Result<(), Error> {
        let regs = self.info.regs();
        let deadline = Instant::now() + self.cal_timeout;
        loop {
            if ready(regs) {
                return Ok(());
            }
            if Instant::now() > deadline {
                // Read once more, in case the wait was preempted past the
                // deadline.
                return if ready(regs) {
                    Ok(())
                } else {
                    Err(Error::CalibrationTimeout)
                };
            }
        }
    }

    /// Calculate gain conversion result from gain adjustment factor.
    ///
    /// # Arguments
    /// * `gain_adjustment` - Gain adjustment factor
    ///
    /// # Returns
    /// Gain calibration register value
    fn get_gain_conv_result(&mut self, mut gain_adjustment: f32) -> u32 {
        let mut gcra_array = [0u32; 17];
        let mut gcalr: u32 = 0;

        for i in (1..=17).rev() {
            let shift = 16 - (i - 1);
            let step = 1.0 / (1u32 << shift) as f32;
            let tmp = (gain_adjustment / step) as u32;
            gcra_array[i - 1] = tmp;
            gain_adjustment -= tmp as f32 * step;
        }

        for i in (1..=17).rev() {
            gcalr += gcra_array[i - 1] << (i - 1);
        }
        gcalr
    }

    /// Perform automatic gain calibration.
    ///
    /// # Errors
    ///
    /// Returns [`Error::CalibrationTimeout`] as
    /// [`do_offset_calibration`](Self::do_offset_calibration) does.
    #[cfg(not(feature = "_mcxn"))]
    pub fn do_auto_calibration(&mut self) -> Result<(), Error> {
        self.info.regs().ctrl().modify(|w| w.set_cal_req(true));

        self.wait_calibration(|adc| adc.gcc0().read().rdy())?;

        let mut gcca = self.info.regs().gcc0().read().gain_cal() as u32;
        if gcca & 0x8000 != 0 {
            gcca |= !0xFFFF;
        }

        let gcra = 131072.0 / (131072.0 - gcca as f32);

        // Write to GCR0
        self.info.regs().gcr0().write(|w| w.0 = self.get_gain_conv_result(gcra));

        self.info.regs().gcr0().modify(|w| w.set_rdy(true));

        self.wait_calibration(|adc| adc.stat().read().cal_rdy())
    }

    /// Perform automatic gain calibration of the A and B sides (RM
    /// 41.5.1.2). `GCCn[GAIN_CAL]` is unsigned on MCXN.
    ///
    /// # Errors
    ///
    /// Returns [`Error::CalibrationTimeout`] as
    /// [`do_offset_calibration`](Self::do_offset_calibration) does.
    #[cfg(feature = "_mcxn")]
    pub fn do_auto_calibration(&mut self) -> Result<(), Error> {
        let adc = self.info.regs();
        adc.ctrl().modify(|w| w.set_cal_req(true));

        self.wait_calibration(|adc| adc.gcc(0).read().rdy() && adc.gcc(1).read().rdy())?;

        for side in 0..2 {
            let gcc = adc.gcc(side).read().gain_cal() as f32;
            let gcr = self.get_gain_conv_result(131072.0 / (131072.0 - gcc));
            adc.gcr(side).write(|w| w.0 = gcr);
        }
        for side in 0..2 {
            adc.gcr(side).modify(|w| w.set_rdy(true));
        }

        self.wait_calibration(|adc| adc.stat().read().cal_rdy())
    }
}

/// Bound on one calibration wait: a calibration step converts
/// `2^CAL_AVGS` samples, and each conversion takes well under 256 ADC clocks
/// with the longest sample time. Four times that, plus 10 ms for the
/// analog power-up, leaves ample margin.
fn calibration_timeout(adc_clock_hz: u32, averages: CalAvgs) -> Duration {
    let samples = 1u64 << averages.to_bits().min(10);
    let cycles = 4 * (samples + 1) * 256;
    Duration::from_millis(10) + Duration::from_micros(cycles * 1_000_000 / u64::from(adc_clock_hz.max(1)))
}

impl<'a, M: Mode> Drop for Adc<'a, M> {
    fn drop(&mut self) {
        // Turn off the ADC
        self.info.regs().ctrl().modify(|reg| reg.set_adcen(false));

        // Demux all the pins
        for command in self.commands {
            for channel in command.channels.deref() {
                channel.demux();
            }
        }
    }
}

/// ADC interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        T::PERF_INT_INCR();

        T::info().regs().ie().write(|_| {});
        // Stat tcomp should go to 0 when `ie` is disabled, but it doesn't.
        // So we have to do it manually. Errata?
        T::info().regs().stat().write(|reg| reg.set_tcomp_int(true));
        T::info().wait_cell().wake();
    }
}

pub(crate) mod sealed {
    /// Seal a trait
    pub trait Sealed {}

    /// Sealed pin trait
    pub trait SealedAdcPin<T: super::Instance> {}
}

pub(crate) struct Info {
    pub(crate) regs: pac::adc::Adc,
    pub(crate) wait_cell: WaitCell,
}

unsafe impl Sync for Info {}

impl Info {
    #[inline(always)]
    fn regs(&self) -> pac::adc::Adc {
        self.regs
    }

    #[inline(always)]
    fn wait_cell(&self) -> &WaitCell {
        &self.wait_cell
    }
}

/// FIFO 0's control register.
#[cfg(not(feature = "_mcxn"))]
#[inline(always)]
fn fctrl0(adc: pac::adc::Adc) -> pac::common::Reg<pac::adc::Fctrl0, pac::common::RW> {
    adc.fctrl0()
}

/// FIFO 0's control register.
#[cfg(feature = "_mcxn")]
#[inline(always)]
fn fctrl0(adc: pac::adc::Adc) -> pac::common::Reg<pac::adc::Fctrl, pac::common::RW> {
    adc.fctrl(0)
}

/// FIFO 0's result register.
#[cfg(not(feature = "_mcxn"))]
#[inline(always)]
fn resfifo0(adc: pac::adc::Adc) -> pac::common::Reg<pac::adc::Resfifo0, pac::common::R> {
    adc.resfifo0()
}

/// FIFO 0's result register.
#[cfg(feature = "_mcxn")]
#[inline(always)]
fn resfifo0(adc: pac::adc::Adc) -> pac::common::Reg<pac::adc::Resfifo, pac::common::R> {
    adc.resfifo(0)
}

#[cfg(not(feature = "_mcxn"))]
fn enable_clock<T: Instance>(config: &Config) -> Result<PreEnableParts, Error> {
    // SAFETY: the caller holds the `Peri<T>` exclusively.
    unsafe {
        enable_and_reset::<T>(&AdcConfig {
            power: config.power,
            source: config.source,
            div: config.div,
        })
    }
    .map_err(Error::ClockSetup)
}

#[cfg(feature = "_mcxn")]
fn enable_clock<T: Instance>(config: &Config) -> Result<PreEnableParts, Error> {
    // SAFETY: the caller holds the `Peri<T>` exclusively.
    unsafe { crate::clocks::periph_helpers::enable_adc::<T>(T::INDEX, config.source, config.div) }
        .map_err(Error::ClockSetup)
}

#[cfg(not(feature = "_mcxn"))]
pub(crate) trait InstanceGate: Gate<MrccPeriphConfig = AdcConfig> {}
#[cfg(not(feature = "_mcxn"))]
impl<T: Gate<MrccPeriphConfig = AdcConfig>> InstanceGate for T {}
#[cfg(feature = "_mcxn")]
pub(crate) trait InstanceGate: Gate {}
#[cfg(feature = "_mcxn")]
impl<T: Gate> InstanceGate for T {}

pub(crate) trait SealedInstance: InstanceGate {
    fn info() -> &'static Info;

    const PERF_INT_INCR: fn();

    /// The instance number, `n` in `ADCn`.
    #[cfg(feature = "_mcxn")]
    const INDEX: usize;
}

/// ADC Instance
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType {
    /// Interrupt for this ADC instance.
    type Interrupt: Interrupt;
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_adc_instance {
    ($n:expr) => {
        pastey::paste! {
            impl $crate::adc::SealedInstance for $crate::peripherals::[<ADC $n>] {
                fn info() -> &'static $crate::adc::Info {
                    static INFO: $crate::adc::Info =
                    $crate::adc::Info {
                        regs: $crate::pac::[<ADC $n>],
                        wait_cell: maitake_sync::WaitCell::new(),
                    };
                    &INFO
                }

                const PERF_INT_INCR: fn() = $crate::perf_counters::[<incr_interrupt_adc $n>];

                #[cfg(feature = "_mcxn")]
                const INDEX: usize = $n;
            }

            impl $crate::adc::Instance for $crate::peripherals::[<ADC $n>] {
                type Interrupt = $crate::interrupt::typelevel::[<ADC $n>];
            }
        }
    };
}

/// The converter side of an ADC channel. MCXA has only the A side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Side {
    /// The A-side converter (`ADCn_Am`).
    A,
    /// The B-side converter (`ADCn_Bm`).
    B,
}

/// Trait implemented by any possible ADC pin
pub trait AdcPin<T: Instance>: sealed::SealedAdcPin<T> + GpioPin + PeripheralType {
    /// The channel to be used
    fn channel(&self) -> u8;

    /// The converter side the pin is routed to.
    fn side(&self) -> Side {
        Side::A
    }

    /// Degrade the pin into an [AnyAdcPin]
    fn degrade(self) -> AnyAdcPin<T> {
        let channel = self.channel();
        let side = self.side();
        AnyAdcPin {
            channel,
            side,
            pin: Some(GpioPin::degrade(self)),
            _phantom: PhantomData,
        }
    }
}

/// A type-erased ADC pin
pub struct AnyAdcPin<T> {
    channel: u8,
    side: Side,
    pin: Option<AnyPin>,
    _phantom: PhantomData<T>,
}

impl<T> AnyAdcPin<T> {
    #[inline]
    fn mux(&self, pull: crate::gpio::Pull) {
        if let Some(pin) = &self.pin {
            // Set to digital GPIO with input buffer disabled.
            // TODO also clear digital output value?
            pin.set_pull(pull);
            #[cfg(not(feature = "_mcxn"))]
            {
                pin.set_slew_rate(crate::gpio::SlewRate::Fast.into());
                pin.set_drive_strength(crate::gpio::DriveStrength::Normal.into());
            }
            #[cfg(feature = "_mcxn")]
            {
                pin.set_slew_rate(crate::gpio::SlewRate::Fast);
                pin.set_drive_strength(crate::gpio::DriveStrength::Normal);
                pin.set_enable_input_buffer(false);
            }
            pin.set_function(Mux::Mux0);
        }
    }

    /// The channel number.
    pub fn channel(&self) -> u8 {
        self.channel
    }

    /// The converter side.
    pub fn side(&self) -> Side {
        self.side
    }

    #[inline]
    fn demux(&self) {
        if let Some(pin) = &self.pin {
            pin.set_as_disabled()
        }
    }

    /// Get the internal temperature sensor pin
    #[cfg(not(feature = "_mcxn"))]
    pub fn temperature() -> Peri<'static, Self> {
        Self::internal(26, Side::A)
    }

    /// An internal channel, which has no pin.
    fn internal(channel: u8, side: Side) -> Peri<'static, Self> {
        // Safety: internal channels don't gate or own anything, so it's fine
        // to give out as many as the user asks.
        unsafe { Self::unowned(channel, side) }
    }

    /// A channel whose pad, if any, the ADC leaves as it is.
    ///
    /// # Safety
    ///
    /// Any pad the channel converts must be in analog use for `'a`.
    #[allow(dead_code)]
    pub(crate) unsafe fn unowned<'a>(channel: u8, side: Side) -> Peri<'a, Self> {
        unsafe {
            Peri::new_unchecked(Self {
                channel,
                side,
                pin: None,
                _phantom: PhantomData,
            })
        }
    }
}

#[cfg(feature = "_mcxn")]
impl<T: Instance> AnyAdcPin<T> {
    /// The VREFI/VREFO pad (`ANA_7`): channel 7A on both ADCs (RM Table
    /// 358). With [`crate::vref::Vref`] enabled it carries VREF's output.
    pub fn vref_out() -> Peri<'static, Self> {
        Self::internal(7, Side::A)
    }
}

#[cfg(feature = "_mcxn")]
impl AnyAdcPin<crate::peripherals::ADC0> {
    /// `VDD_BAT / 4`: ADC0 channel 29A (RM Table 358).
    ///
    /// The divider has a high source impedance. On the FRDM-MCXN947,
    /// sequences converting it back to back read up to 2% low until they
    /// settle; sequences 10 ms apart repeat within 0.1%.
    pub fn vbat_div4() -> Peri<'static, Self> {
        Self::internal(29, Side::A)
    }

    /// `VDD_CORE / 4`: ADC0 channel 25A (RM Table 358).
    pub fn vdd_core_div4() -> Peri<'static, Self> {
        Self::internal(25, Side::A)
    }
}

#[cfg(feature = "_mcxn")]
impl AnyAdcPin<crate::peripherals::ADC1> {
    /// `VDD_SYS / 4`: ADC1 channel 25A (RM Table 358).
    pub fn vdd_sys_div4() -> Peri<'static, Self> {
        Self::internal(25, Side::A)
    }

    /// `VDD_DCDC / 4`: ADC1 channel 29A (RM Table 358).
    pub fn vdd_dcdc_div4() -> Peri<'static, Self> {
        Self::internal(29, Side::A)
    }
}

impl<T: Instance, P: AdcPin<T>> From<P> for AnyAdcPin<T> {
    fn from(value: P) -> Self {
        AdcPin::degrade(value)
    }
}

embassy_hal_internal::impl_peripheral!(AnyAdcPin<T>);

/// Driver mode.
#[allow(private_bounds)]
pub trait Mode: sealed::Sealed {}

/// Blocking mode.
pub struct Blocking;
impl sealed::Sealed for Blocking {}
impl Mode for Blocking {}

/// Async mode.
pub struct Async;
impl sealed::Sealed for Async {}
impl Mode for Async {}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_adc_pin {
    ($pin:ident, $peri:ident, $channel:literal) => {
        $crate::impl_adc_pin!($pin, $peri, $channel, A);
    };
    ($pin:ident, $peri:ident, $channel:literal, $side:ident) => {
        impl $crate::adc::sealed::SealedAdcPin<$crate::peripherals::$peri> for $crate::peripherals::$pin {}

        impl $crate::adc::AdcPin<$crate::peripherals::$peri> for $crate::peripherals::$pin {
            #[inline]
            fn channel(&self) -> u8 {
                $channel
            }

            #[inline]
            fn side(&self) -> $crate::adc::Side {
                $crate::adc::Side::$side
            }
        }
    };
}
