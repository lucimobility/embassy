# Embassy NXP MCX-A MCUs HAL

A Hardware Abstraction Layer (HAL) for the NXP MCX-A family of
microcontrollers using the Embassy async framework. This HAL provides
safe, idiomatic Rust interfaces for GPIO, UART, and OSTIMER
peripherals.

## Initial MCXN support

Chip features cover the NXP MCXN23x, N24x, N52x, N53x, N54x, N55x and N94x
device groups through 14 numeric chip selections, such as `mcxn556` and
`mcxn947`. There are no package selectors, separate S/T selectors, or MCXN
compatibility aliases.

Suffix variants share PAC register definitions only where those maps match;
this does not equate their security/ROM behavior, electrical limits, memory
capacity, or errata. Use a linker memory layout appropriate for the actual chip
and pins bonded on the actual package.

The primary core runs from one of two `clocks::config::MainClock` profiles:
FRO12 at 12 MHz (the default) with the inherited core voltage and flash wait
states, or PLL0 at 150 MHz from FIRC's 48 MHz output. The 150 MHz profile raises
the core rail to 1.2 V and sets three flash wait states first, and disables the
VDD_CORE glitch detectors' chip reset, as NXP's startup code does, since
changing the rail would otherwise trip it. The slow bus runs at a quarter of
the system clock. Every profile has the 1 MHz OSTIMER time driver, and blocking
and async GPIO on every
pad in the chip's PAC metadata. Async GPIO routes each pin's events to its
port's first interrupt line, so bind `GPIOn0` (e.g. `GPIO00 =>
gpio::InterruptHandler<peripherals::GPIO0>`); `GPIOn1` is not used. PORT5 pads (the VBAT domain) have no drive-strength or
slew-rate control, so `set_drive_strength` and `set_slew_rate` leave them
unchanged. N2xx is single-core; on dual-core N5xx/N9xx, CPU1 must remain held
in reset.

LPUART0-9, LPI2C0-9 (controller and target) and LPSPI0-9 (controller) use the
MCXA drivers in blocking and interrupt-driven modes: buffered for LPUART,
async for LPI2C and LPSPI. LPUART and LPSPI also have their DMA modes, on the
DMA0_CHn and DMA1_CHn channels of the two eDMA controllers; LPI2C's DMA mode
and LPUART's BBQ mode are not available on MCXN. Bind `LP_FLEXCOMMn` to the
instance's handler. The functional clock is FRO12M or `fro_hf_div` (FIRC's
48 MHz output through `FROHFDIV`, enabled by `ClocksConfig::fro_hf_div`),
through the 8-bit `FLEXCOMMCLKDIVn`
(`clocks::periph_helpers::{FlexcommClockSel, Div8}`). LPSPI needs `fro_hf_div`
for SCK above 6 MHz. MCXN's LPUART has no TXD/RXD swap.

Each `LP_FLEXCOMMn` hosts LPUARTn, LPSPIn and LPI2Cn behind one `PSELID`
personality. Constructing a driver claims the flexcomm for its function. While
a driver that cannot share it holds it, the constructor fails with
`ClockError::FlexcommInUse(n)`, inside the driver's `ClockSetup` error, without
touching the hardware. Dropping the driver releases the claim; for LPUART, that
happens when both halves are dropped.

LPUARTn and LPI2Cn can share a flexcomm through the UART and I2C personality.
Construct the UART with `Lpuart::new_blocking_shared` or
`Lpuart::new_buffered_shared`, which take TXD/RXD on the FC_P2/FC_P3 pads
(`lpuart::SharedTxPin`/`SharedRxPin`); LPI2Cn keeps SDA/SCL on FC_P0/FC_P1.
The two can be constructed in either order. The second must request the same
functional clock as the first, or it fails with
`ClockError::FlexcommClockMismatch(n)`. Bind both drivers' handlers to
`LP_FLEXCOMMn` (e.g. `LP_FLEXCOMM2 =>
lpuart::BufferedInterruptHandler<LPUART2>,
i2c::controller::InterruptHandler<LPI2C2>`). The shared UART has no RTS/CTS.

The buffered LPUART's `read` returns an overrun, framing, parity or noise
error once, ahead of the data received around it, and `rx_error_counts`
counts each kind.

`rom` binds the boot ROM API tree at `0x1303_FC00`, which the N24x, N52x, N53x,
N54x and N94x share (the N23x and N55x have other ROMs, and no `rom` module).
It provides internal flash erase, program, verify and read, with an
`embedded-storage` `NorFlash` implementation; the device UUID, CMPA/CFPA reads
and CMPA writes; eFuse read and program; and the IAP memory interface. A flash
program must start on a 128-byte page boundary, so `NorFlash` writes whole
pages.

`rom::image` supports the ROM's internal-flash dual image boot, which a
nonzero `CMPA[FLASH_REMAP_SIZE]` enables: two image slots, one at the start of
each flash bank, both linked at address 0. The ROM boots the CRC image with
the higher version and falls back to the other if that one fails its checks.
`ImageWriter` writes an update into the inactive slot and checks it as the ROM
will, programming its header last, and `RomApi::boot_image` restarts into the
older image to roll back. `examples/mcxn947/stamp_image.py` stamps a built
binary with a version and CRC.

`els` drives the EdgeLock Secure Subsystem: random numbers from its
TRNG-seeded DRBG (also as a `rand_core` `TryCryptoRng`), CKDF key derivation
from a keystore key, such as the device-unique key, into another keystore
slot, and AES-GCM under a keystore key or a key in memory. `Els::new_async`
awaits the ELS command-done interrupt (bind `ELS` to `els::InterruptHandler`)
and also has the `blocking_` methods; `Els::new_blocking` has only those. The
MCXN23x PAC has no ELS interrupt, so there ELS is blocking only.

ADC0 and ADC1 use the MCXA LPADC driver, with commands, triggers,
compare, and blocking and async conversion. MCXN channels have an A side and a
B side; each pin's channel converts on the side its pad reaches (a pad on both
sides gets its A-side channel), and `AnyAdcPin` provides the internal VBAT/4,
VDD_CORE/4, VDD_SYS/4 and VDD_DCDC/4 channels. Gain calibration covers both
sides, and results go to FIFO 0. The functional clock is FRO12M or FRO_HF
through the 8-bit `ADCnCLKDIV`. The driver enables VREF's low-power bandgap,
which supplies the ADC bias current. The temperature sensor is not supported on
MCXN yet. Offset and gain calibration return
`Error::CalibrationTimeout` if the ADC does not finish within a bound derived
from the ADC clock and the calibration averaging.

The `opamp` module drives OPAMP0 to OPAMP2, on the parts that have them, in
buffer, noninverting, inverting, PGA and standalone modes, with the reference
buffer's DAC, `VDD_ANA/2`, VREFO and 0.52 V inputs. `Opamp` hands out
`AnyAdcPin`s for the amplifier's internal output (`OPAMPx_INT`), its reference
(`OPAMPx_OBS`) and its output pad. The INN pads have no GPIO function, so they
have no pin tokens. Trigger mode, which switches between the two positive
inputs, is not supported.

CTIMER0 to CTIMER4 use the MCXA CTIMER driver for PWM, with match pin traits
generated from the PAC metadata (CTIMER1's CT1_MAT0 to CT1_MAT2 are on P3_10
to P3_12, among others). The functional clock is FRO12M, FRO_HF, PLL0 or the
1 MHz clock through the 8-bit `CTIMERnCLKDIV`. Capture is MCXA-only, since
MCXN routes capture inputs through INPUTMUX.

CMP0 to CMP2 use the MCXA comparator driver, with the threshold DAC, level
reads, blocking and async edge waits through the `HSCMPn` interrupts, and the
FRO16K filter. The driver powers the comparator and its DAC through the SPC
while it exists. Input pin traits are generated from the PAC metadata (CMP0's
`IN1` is P1_3), and `Opamp::cmp_input` selects an OPAMP's internal output as
positive input 5. Round-robin scanning, DMA and the output pin are not
supported.

`MainClock` selects FRO12M at 12 MHz, FIRC at 48 MHz or PLL0 at 150 MHz. `init`
sets the core rail to the lowest voltage the profile supports (1.0 V for FRO12M
and FIRC, 1.2 V for PLL0; `ClocksConfig::core_voltage` asks for more), the flash
wait states to exactly what that voltage and frequency need, and the SRAM timing
to match, raising or lowering them in the order RM 37.3.2 gives: `ACTIVE_CFG`
resets only on a power-on reset, so a 150 MHz boot leaves 1.2 V for the next.
With FRO12M, FIRC (`fro_hf`) is stopped unless `ClocksConfig::fro_hf` or
`fro_hf_div` asks for it. `Freqme::trim_firc` trims FIRC against OSC32K by
adjusting `FIRCTRIM[TRIMFINE]` (steps of about 450 ppm), until the next
reset; the SCG's automatic FIRC trim works only in FIRC's 144 MHz range.
FREQME's `Config::reference_hz` and `target_hz` let it measure inputs started
outside the HAL's clock configuration.
`init` also stops the clocks the boot ROM leaves running for
CPU1, ELS, PKC and PKC RAM, and DMA1 is clocked only once one of its channels
is taken.

`ClocksConfig::core_sleep` selects how CPU0 idles: WFE with the core clocked
(the default, which keeps a debugger attached), WFE with the core clock gated
and the flash in doze (ERR051993 requires `FLASHDOZE` whenever the core clock
gates), or Deep Sleep through the HAL's `executor-platform` executor. Deep
Sleep is entered whenever no `WakeGuard` is held; drivers whose clocks stop in
Deep Sleep hold one: the LPSPI and LPI2C controllers, FlexSPI and the ADC
only while an async operation runs (as do ELS operations and
memory-to-memory DMA), LPUART, the LPI2C target, CAN and CTIMER for their
lifetime. An LPUART or CTIMER configured with
`power: PoweredClock::AlwaysEnabled` keeps its source running instead, so a
receiver, including a DMA `read_until_idle`, can wake the chip (checked at
921600 baud) and a PWM keeps running. A buffered LPUART with
`Config::wake_on_rx_edge`, or an async CAN driver with
`FlexCanConfig::wake_on_bus`, lets its clock stop instead and holds a guard
only while its bus is active: an edge on RXD (`BAUD[RXEDGIE]`) or on the CAN
bus (FlexCAN self wake-up) wakes the chip, at the cost of the first data. The
LPUART discards what arrives until the line is first idle for two character
times, and FlexCAN does not receive the frame that woke it; both then stay
awake until their bus has been quiet for a configured time. GPIO edges and
the RTC alarm wake it too; WWDT, CMP and the time drivers hold no guard.
`ClocksConfig::deep_sleep` can keep FRO12M or FIRC running and selects an
experimental DCDC pulse-refresh mode; `disable_voltage_detectors` turns the
Active-mode LVD and HVD off. In Deep Sleep the regulators drop to 1.0 V at low
drive strength with the bandgap and voltage detectors off; with the rail at
1.0 V each entry raises it to 1.1 V first, ERR051704's workaround. PLL0, FIRC
and SOSC restart by themselves on wake-up; FRO12M keeps running with the
OSTIMER time driver, and the LPTMR time driver keeps time from FRO16K or
OSC32K. WWDT0 counts `clk_1m`, so it keeps counting in Deep Sleep while
FRO12M runs and pauses while it does not. Deep Sleep powers the debug port
down, so a probe has to attach again afterwards.

The clock profile can start the system oscillator (`ClocksConfig::sosc`, 16 to
66 MHz, crystal or external clock), which drives `clk_in` and can be PLL0's
reference (`MainClock::Pll0At150mFromSosc`, for a multiple of 6 MHz such as the
FRDM-MCXN947's 24 MHz). `ClocksConfig::osc32k` starts the 32.768 kHz crystal in
normal mode with the internal load capacitors (0 to 30 pF per pin) and gates it
to every domain. VBAT keeps OSC32K across resets: a running oscillator with the
same settings is adopted, an unlocked one with other settings is restarted, and
`Clocks::osc32k_status` reports a locked mismatch.

The RTC uses the MCXA5xx IRTC driver, from FRO16K or OSC32K, and can drive its
32 kHz or 1 Hz output on `RTC_CLKOUT` (P5_3) with `Rtc::new_with_clkout`. WWDT0
and WWDT1 use the MCXA watchdog driver, from `clk_1m` (WWDT1 also from FRO16K
or `fro_hf_div`) through a 1 to 64 divider; they stop while a debugger halts
the core. `reset_reason` reads the CMC reset status of the last reset, and
`sticky_reset_reason` every reset since the previous boot, including a
watchdog reset that the boot ROM follows with a software reset when the CMPA
sets up dual-image boot.

CAN0 and CAN1 use the FlexCAN driver, clocked from PLL0, `clk_in` or FRO_HF
through `FLEXCANnCLKDIV`, with pin traits generated from the PAC metadata.
The enhanced RX FIFO receives, timestamped when the frame leaves the FIFO.
`FlexCanConfig::mode` and `FlexCan::set_operating_mode` select normal,
listen-only or internal loopback operation; `error_mode` and `error_counters`
report the bus state, and bus-off recovery is automatic. With
`FlexCanConfig::fd` the controller runs ISO CAN FD with six 64-byte transmit
buffers, frames of up to 64 bytes and the bit rate switch.

FlexSPI0 uses the FlexSPI NOR driver, clocked from PLL0 or FRO_HF through the
3-bit `FLEXSPICLKDIV`, on port A or port B, with pin traits generated from the
PAC metadata (ALT8). The four flash devices (A1, A2, B1, B2) share one serial
address space; the driver gives the selected device all of it, so commands for
a port-B flash address it from 0. MCXN's octal data lines have pin traits, but
the driver uses at most four. Writes go out exactly as given (`FLSHCR4[WMOPT1]`
set, no DQS write mask), so page programs take any alignment.
`NorFlash::blocking_command` and `command_async` run any LUT sequence with an
address and up to 128 bytes read or 256 bytes written, for status and
configuration registers, resets and other erase sizes; `set_sequence` replaces
a LUT sequence, such as the read sequence, at run time.
`FlashConfig::pad_pulls` sets the pads' pull resistors, such as pull-ups on
`~WP` and `~HOLD` for single-line transfers.

Other MCXN peripherals are not supported yet. Only MCXN556S and
MCXN947 have been hardware validated; no hardware-validation claim is made for
other chip selections. Power Down is not supported. `deep_power_down` enters
Deep Power Down with WUU wake-up pins and modules (the RTC alarm, LPTMR, CMP
and others; `Rtc::arm_alarm` arms the RTC alarm without waiting) and keeps
chosen RAMA banks through the VBAT SRAM regulator; the chip wakes through a
reset. With the CMPA set for dual-image boot the boot ROM follows that reset
with a software reset, which clears the WUU's pin flags and reports a
software reset. `vbat_retention` keeps RAMA banks with VDD switched off (VBAT
mode): it starts the regulator, hands RAMA over to it before a software-driven
power-off, drives `VBAT_WAKEUP_b`, takes RAMA back after the power-on reset,
and reads and writes the two VBAT backup registers. The hand-over and take-back
are hardware validated across a software reset; VBAT mode itself needs a cell
on VDD_BAT and has not been.

The clock setup retains inherited RAM ECC settings and security/calibration
state. Nominal clock frequencies are checked through
source/divider register readback, not measured by an independent reference.

GPIO/PORT clocks are enabled without resetting the whole blocks, retaining
inherited access-protection and pad state. Initialization requires those blocks
to be out of reset, and the boot environment must permit access to the selected
pins. The HAL does not override access policy to make an otherwise denied pin
usable. Initialization preserves the caller's CPU interrupt-mask state.

### Dedicated pins

Initial MCXN support does not implement dedicated-pin reclamation through
`sosc-as-gpio`, `rosc-32k-as-gpio`, `swd-as-gpio`, `swd-swo-as-gpio`,
`jtag-extras-as-gpio`, or `dangerous-reset-as-gpio`. Their pin-mode initialization
applies to MCXA only. In particular, the default `swd-swo-as-gpio` feature does
not change the MCXN SWO pin's mode.

`sosc-as-gpio` does expose the SOSC pads' pin tokens, since the PAC metadata
gates them on it. MCXN initialization preserves inherited dedicated-pin modes,
so a reclaimed pad keeps its boot-time function until a driver reconfigures it.

### Boot policy

The MCXN556 blinky example is a plain, unsigned image. Autonomous startup
requires a device boot policy that permits it; a secure-boot-enabled device
requires an appropriately authenticated image instead. The HAL does not change
that policy. Debug-mailbox mass erase is a separate, destructive maintenance
operation, never part of HAL initialization or ordinary example programming.

### SRAM clock gating

The HAL preserves the inherited SRAM automatic clock-gating settings and does
not install a pre-initialization hook. Automatic clock gating does not remove
SRAM power; the documented cost is one extra bus cycle on the next access.
The reference manual recommends disabling it for code/data requiring
deterministic access latency, not for retaining ordinary SRAM contents.

The boot environment must provide usable SRAM, including any ECC initialization
required by its selected memory layout. The HAL does not change ECC enablement.
