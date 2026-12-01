use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::{env, fs};

use build_common::CfgSet;
use convert_case::{Casing, ccase};
use indexmap::IndexMap;
use nxp_pac::metadata::METADATA;
use proc_macro2::TokenStream;
use quote::{ToTokens, format_ident, quote};

mod build_common;

fn main() {
    let chips = env::vars()
        .filter(|(name, _)| {
            name.strip_prefix("CARGO_FEATURE_MCXA")
                .or_else(|| name.strip_prefix("CARGO_FEATURE_MCXN"))
                .is_some_and(|chip| chip.len() == 3 && chip.bytes().all(|c| c.is_ascii_digit()))
        })
        .count();
    match chips {
        0 => panic!("No MCXA/MCXN chip feature enabled"),
        1 => {}
        _ => panic!("Multiple MCXA/MCXN chip features enabled"),
    }

    let mut cfgs = CfgSet::new();
    build_common::set_target_cfgs(&mut cfgs);

    cfgs.declare("time_driver_ostimer");
    cfgs.declare("time_driver_lptmr");
    if env::var_os("CARGO_FEATURE_TIME_DRIVER_LPTMR").is_some() {
        cfgs.enable("time_driver_lptmr");
    } else if env::var_os("CARGO_FEATURE_TIME_DRIVER_OSTIMER").is_some()
        || env::var_os("CARGO_FEATURE_TIME_DRIVER_ANY").is_some()
    {
        cfgs.enable("time_driver_ostimer");
    }

    fn driver_to_cfg_name(name: &str) -> String {
        match name.split_once("::") {
            Some((path, _block)) => path,
            None => name,
        }
        .replace("/", "_")
        .to_lowercase()
    }

    // Declare all drivers in nxp-pac (used or unused)
    for peripheral in nxp_pac::metadata::META_PERIPHERALS {
        cfgs.declare(driver_to_cfg_name(peripheral));
    }

    // Enable all drivers for this chip
    for peripheral in METADATA.peripherals {
        if peripheral.driver_name.is_empty() {
            continue;
        }

        cfgs.enable(driver_to_cfg_name(peripheral.driver_name));
    }

    // The CLKOUT pseudo-peripheral lists the pads SYSCON's CLKOUT can use.
    cfgs.declare("mcxn_clkout");
    if is_mcxn() && METADATA.peripherals.iter().any(|p| p.name == "CLKOUT") {
        cfgs.enable("mcxn_clkout");
    }

    if is_mcxn() {
        assert!(
            env::var_os("CARGO_FEATURE_EXECUTOR_PLATFORM").is_none(),
            "MCXN currently requires embassy-executor/platform-cortex-m, not executor-platform"
        );
    }

    let mut generated = vec![
        generate_peripherals_call(),
        generate_interrupt_mod_call(),
        generate_cc_gates(),
        generate_gpio_pin_impls(),
    ];
    if is_mcxn() {
        // DEVICE_TYPE_NUM[15:12] identifies MCXN (1); [11:0] encodes the
        // three part-number digits. RM 17.4.1.130. This field identifies the
        // numeric part, not its package or boot/security policy.
        let digits = METADATA.name.strip_prefix("MCXN").expect("MCXN PAC metadata name");
        let device_type = 0x1000u16 | u16::from_str_radix(digits, 16).expect("MCXN part digits");
        generated.push(quote! { pub(crate) const MCXN_DEVICE_TYPE: u16 = #device_type; });
    }
    generated.push(generate_instance_calls());
    generated.push(generate_lpuart_pin_impls());
    generated.push(generate_lpi2c_pin_impls());
    generated.push(generate_spi_pin_impls());
    if is_mcxn() {
        generated.push(generate_mcxn_pcr_dispatch());
        generated.push(generate_mcxn_gpio_clock_enable());
        generated.push(generate_mcxn_adc_pin_impls());
        generated.push(generate_mcxn_opamp_pin_impls());
        generated.push(generate_ctimer_pin_impls());
        generated.push(generate_mcxn_cmp_pin_impls());
        generated.push(generate_mcxn_rtc_clkout_pin_impls());
        generated.push(generate_clkout_impls());
        generated.push(generate_flexcan_pin_impls());
        generated.push(generate_flexspi_pin_impls());
    }
    generated.extend([generate_dma_requests_enum(), generate_dma_impls()]);
    if !is_mcxn() {
        generated.extend([
            generate_adc_pin_impls(),
            generate_cmp_pin_impls(),
            generate_clkout_impls(),
            generate_i3c_pin_impls(),
            generate_ctimer_pin_impls(),
            generate_flexspi_pin_impls(),
            generate_dac_pin_impls(),
            generate_flexcan_pin_impls(),
        ]);
    }

    if env::var_os("CARGO_FEATURE_MEMORY_X").is_some() {
        write_memory_x();
    }

    let out_dir = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let out_file = out_dir.join("_generated.rs");
    fs::write(&out_file, generated.into_iter().collect::<TokenStream>().to_string()).unwrap();
    rustfmt(&out_file);
}

/// Write `memory.x` for the chip into `OUT_DIR` and put it on the linker's
/// search path.
///
/// From the MCXN reference manual (Tables 16 and 17) and the MCUXpresso SDK
/// linker scripts: parts ending in 7 have 2 MB of flash and RAMA to RAMH at
/// 0x2000_0000; parts ending in 6 have 1 MB and RAMA to RAME. Both have the
/// 96 KB RAMX at 0x0400_0000. `SYSCON ECC_ENABLE_CTRL` resets to 3, which
/// enables ECC for RAMA and for RAMB with RAMX, taking RAMH (parts ending in
/// 7) or RAME1 (parts ending in 6) for the ECC bits, so RAM stops below that
/// block.
fn write_memory_x() {
    assert!(is_mcxn(), "the memory-x feature is implemented for MCXN only");
    let digits = METADATA.name.strip_prefix("MCXN").expect("MCXN PAC metadata name");
    let (flash_k, ram_k) = match digits.as_bytes() {
        [b'5' | b'9', _, b'7'] => (2048, 384),
        [b'5' | b'9', _, b'6'] => (1024, 224),
        _ => panic!(
            "no memory map for {}: the memory-x feature covers MCXN5xx and MCXN9xx",
            METADATA.name
        ),
    };
    let memory_x = format!(
        "/* {name}: generated by embassy-mcxa's memory-x feature. */\n\
         MEMORY\n\
         {{\n  \
           FLASH : ORIGIN = 0x00000000, LENGTH = {flash_k}K\n  \
           RAM : ORIGIN = 0x20000000, LENGTH = {ram_k}K\n  \
           RAMX : ORIGIN = 0x04000000, LENGTH = 96K\n\
         }}\n",
        name = METADATA.name,
    );
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::write(out_dir.join("memory.x"), memory_x).unwrap();
    println!("cargo:rustc-link-search={}", out_dir.display());
}

fn is_mcxn() -> bool {
    env::var_os("CARGO_FEATURE__MCXN").is_some()
}

fn generate_peripherals_call() -> TokenStream {
    struct Singleton {
        name: String,
        feature: Option<String>,
    }

    impl Singleton {
        pub fn just_name(name: impl ToString) -> Self {
            Self {
                name: name.to_string(),
                feature: None,
            }
        }
    }

    let mut singletons: Vec<Singleton> = Vec::new();
    // Add pins
    singletons.extend(METADATA.pins.iter().map(|pin| Singleton {
        name: pin.name.to_owned(),
        feature: pin.feature.map(|str| str.to_owned()),
    }));

    // Add peripherals
    singletons.extend(
        METADATA
            .peripherals
            .iter()
            .map(|peripheral| Singleton::just_name(peripheral.name)),
    );

    // Narrow ownership of the digital detector's control register in SECCON.
    if METADATA
        .peripherals
        .iter()
        .any(|peripheral| peripheral.name == "DGDET0")
        && !singletons.iter().any(|singleton| singleton.name == "GDET0_CTRL")
    {
        singletons.push(Singleton::just_name("GDET0_CTRL"));
    }

    // Add DMA channels
    for (dma_num, dma_peripheral) in METADATA
        .peripherals
        .iter()
        .filter_map(|p| prefix_num(p.name, "DMA").map(|dma_num| (dma_num, p)))
    {
        let channels_num = dma_channel_count(dma_peripheral);

        for channel in 0..channels_num {
            singletons.push(Singleton::just_name(format!("DMA{dma_num}_CH{channel}")));
        }
    }

    // Add CTIMER channels
    for ctimer_num in METADATA.peripherals.iter().filter_map(|p| prefix_num(p.name, "CTIMER")) {
        for num in 0..4 {
            singletons.push(Singleton::just_name(format!("CTIMER{ctimer_num}_CH{num}")));
        }
    }

    // Output the singletons
    let singleton_tokens: Vec<_> = singletons
        .iter()
        .map(|s| {
            let feature = s
                .feature
                .as_ref()
                .map_or(TokenStream::default(), |feature| quote! { #[cfg(feature = #feature)] });
            let name = format_ident!("{}", s.name);
            quote! { #feature #name }
        })
        .collect();

    let available: Vec<_> = singletons
        .iter()
        .zip(&singleton_tokens)
        .map(|(s, tokens)| match s.name.as_str() {
            "OSTIMER0" => quote! { #[cfg(not(time_driver_ostimer))] #tokens },
            "LPTMR0" | "WAKETIMER0" => quote! { #[cfg(not(time_driver_lptmr))] #tokens },
            // MCXN's LPTMR time driver takes LPTMR1 as its alarm.
            "LPTMR1" if is_mcxn() => quote! { #[cfg(not(time_driver_lptmr))] #tokens },
            _ => tokens.clone(),
        })
        .collect();
    quote! {
        embassy_hal_internal::peripherals_definition!(#(#singleton_tokens),*);
        embassy_hal_internal::peripherals_struct!(#(#available),*);
    }
}

fn generate_interrupt_mod_call() -> TokenStream {
    let mut irqs = Vec::new();
    for (name, _) in METADATA.interrupts {
        irqs.push(format_ident!("{}", name));
    }

    quote! {
        embassy_hal_internal::interrupt_mod!(
            #(
                #irqs,
            )*
        );
    }
}

fn generate_cc_gates() -> TokenStream {
    let mut generated = TokenStream::new();

    for peripheral in METADATA.peripherals {
        if is_mcxn()
            && !(is_numbered(peripheral.name, "GPIO")
                || is_numbered(peripheral.name, "PORT")
                || is_numbered(peripheral.name, "LPUART")
                || is_numbered(peripheral.name, "LPI2C")
                || is_numbered(peripheral.name, "LPSPI")
                || is_numbered(peripheral.name, "ADC")
                || is_numbered(peripheral.name, "VREF")
                || is_numbered(peripheral.name, "OPAMP")
                || is_numbered(peripheral.name, "CTIMER")
                || is_numbered(peripheral.name, "CMP")
                || is_numbered(peripheral.name, "RTC")
                || is_numbered(peripheral.name, "WWDT")
                || is_numbered(peripheral.name, "CAN")
                || is_numbered(peripheral.name, "FLEXSPI")
                || is_numbered(peripheral.name, "CRC")
                || is_numbered(peripheral.name, "FREQME")
                || is_numbered(peripheral.name, "DMA")
                || peripheral.name == "OSTIMER0")
        {
            continue;
        }
        let Some(gate) = peripheral.gate.as_ref() else {
            continue;
        };

        let peripheral_name = format_ident!("{}", peripheral.name);
        let enable = format_ident!("{}", gate.enable);
        let reset = gate.reset.map(|reset| format_ident!("{reset}"));
        let config = gate.config.map(|config| format_ident!("{config}")).unwrap_or_else(|| {
            // FREQME's PAC metadata predates its HAL clock helper.
            if is_numbered(peripheral.name, "CMP") {
                format_ident!("CmpConfig")
            } else if peripheral.driver_name == "mcxa/FREQME" {
                format_ident!("FreqmeConfig")
            } else {
                format_ident!("NoConfig")
            }
        });
        let bit = format_ident!("{}", gate.bit);

        if is_mcxn() {
            let group = prefix_num(gate.enable, "ahbclkctrl").expect("MCXN AHB clock register");
            let group = proc_macro2::Literal::usize_unsuffixed(group as usize);
            // The WWDTs have a clock gate but no reset control.
            let Some(reset) = reset else {
                generated.extend(quote! {
                    crate::impl_mcxn_gate!(@noreset #peripheral_name, #enable, #bit, #group);
                });
                continue;
            };
            let reset_bit = format_ident!("{}", gate.reset_bit());
            generated.extend(quote! {
                crate::impl_mcxn_gate!(#peripheral_name, #enable, #reset, #bit, #reset_bit, #group);
            });
            continue;
        }

        // CC banks provide write-one SET/CLR aliases. ACC banks do not and
        // require an interrupt-protected RMW instead. Keep the metadata's bank
        // selection: automatic gating and forced-on control are not synonyms.
        let gate_kind = if prefix_num(gate.enable, "mrcc_glb_cc").is_some() {
            format_ident!("cc")
        } else if prefix_num(gate.enable, "mrcc_glb_acc").is_some() {
            format_ident!("acc")
        } else {
            panic!("Unsupported MCXA clock gate register: {}", gate.enable);
        };

        match reset {
            Some(reset) => generated.extend(quote! {
                crate::impl_cc_gate!(#peripheral_name, #gate_kind, #enable, #reset, #bit, #config);
            }),
            None => generated.extend(quote! {
                crate::impl_cc_gate!(#peripheral_name, #gate_kind, #enable, #bit, #config);
            }),
        }
    }

    generated
}

fn pin_feature_gate(pin_name: &str) -> TokenStream {
    let pin = METADATA
        .pins
        .iter()
        .find(|pin| pin.name == pin_name)
        .unwrap_or_else(|| panic!("Failed to find pin {pin_name}"));
    pin.feature
        .as_ref()
        .map_or(TokenStream::default(), |feature| quote! { #[cfg(feature = #feature)] })
}

fn generate_instance_calls() -> TokenStream {
    let mut generated = TokenStream::new();

    const REQUIRES_INSTANCE: &[&str] = &[
        "adc", "cmp", "crc", "dac", "gpio", "trng", "wwdt", "ctimer", "lpi2c", "i3c", "lpuart", "lpspi", "flexspi",
        "can",
    ];
    const MCXN_REQUIRES_INSTANCE: &[&str] = &[
        "adc", "gpio", "lpuart", "lpi2c", "lpspi", "opamp", "ctimer", "cmp", "wwdt", "can", "flexspi", "crc",
    ];
    let requires_instance = if is_mcxn() {
        MCXN_REQUIRES_INSTANCE
    } else {
        REQUIRES_INSTANCE
    };

    for peripheral in METADATA.peripherals {
        if peripheral.driver_name.is_empty() {
            // Only use peripherals that have a driver
            continue;
        }

        let name = peripheral.name.trim_end_matches(|c: char| c.is_ascii_digit());
        if name.is_empty() {
            panic!("Weird peripheral name: {}", peripheral.name);
        }

        let peripheral_name = name.to_lowercase();
        let peripheral_number = leading_num(&peripheral.name[name.len()..]);

        if requires_instance.contains(&peripheral_name.as_str()) {
            let arg = if let Some(peripheral_number) = peripheral_number {
                proc_macro2::Literal::u32_unsuffixed(peripheral_number).into_token_stream()
            } else {
                TokenStream::new()
            };

            let macro_ident = format_ident!("impl_{peripheral_name}_instance");

            // MCXN's CMP2 has a bus clock gate and reset; CMP0 and CMP1 do not.
            if is_mcxn() && peripheral_name == "cmp" && peripheral.gate.is_some() {
                generated.extend(quote! {
                    crate::#macro_ident!(#arg, gated);
                });
                continue;
            }

            generated.extend(quote! {
                crate::#macro_ident!(#arg);
            });
        }
    }

    generated
}

fn generate_gpio_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for (gpio_num, gpio_peripheral) in METADATA
        .peripherals
        .iter()
        .filter_map(|p| prefix_num(p.name, "GPIO").map(|gpio_num| (gpio_num, p)))
    {
        let peripheral = format_ident!("{}", gpio_peripheral.name);
        let gpio_num = proc_macro2::Literal::u32_unsuffixed(gpio_num);

        for s in gpio_peripheral.signals {
            assert_eq!(s.pins.len(), 1, "Each gpio signal should only have 1 pin: {s:?}");
            let pin = format_ident!("{}", s.pins[0].pin);
            let pin_num = proc_macro2::Literal::u32_unsuffixed(s.name.parse().unwrap());
            let feature_gate = pin_feature_gate(s.pins[0].pin);

            generated.extend(quote! {
                #feature_gate
                crate::impl_gpio_pin!(#pin, #gpio_num, #pin_num, #peripheral);
            });
        }
    }

    generated
}

/// Every MCXN GPIO pad as `(port, pin)`, from the GPIOn peripherals' signals.
fn mcxn_gpio_pads() -> Vec<(u32, u32)> {
    let mut pads = Vec::new();
    for (port, gpio) in METADATA
        .peripherals
        .iter()
        .filter_map(|p| prefix_num(p.name, "GPIO").map(|port| (port, p)))
    {
        for s in gpio.signals {
            pads.push((port, s.name.parse().unwrap()));
        }
    }
    pads
}

/// MCXN PCRs have a separate PAC type per pad, so pin control dispatches on
/// `(port, pin)` to the typed `PORTn.pcrN()` accessor.
///
/// `mcxn_pcr_modify!` covers every pad. `mcxn_pcr_modify_drive!` is for
/// `DSE`/`SRE` and leaves out PORT5, whose VBAT-domain pads have neither
/// field; on those pads it does nothing.
fn generate_mcxn_pcr_dispatch() -> TokenStream {
    const NO_DRIVE_CONTROLS_PORT: u32 = 5;

    let arm = |&(port, pin): &(u32, u32)| {
        let port_reg = format_ident!("PORT{port}");
        let pcr = format_ident!("pcr{pin}");
        let port = proc_macro2::Literal::u8_unsuffixed(port as u8);
        let pin = proc_macro2::Literal::u8_unsuffixed(pin as u8);
        quote! { (#port, #pin) => crate::pac::#port_reg.#pcr().modify(|$w| $body), }
    };

    let pads = mcxn_gpio_pads();
    let all: TokenStream = pads.iter().map(arm).collect();
    let drive: TokenStream = pads
        .iter()
        .filter(|(port, _)| *port != NO_DRIVE_CONTROLS_PORT)
        .map(arm)
        .collect();

    quote! {
        macro_rules! mcxn_pcr_modify {
            ($port:expr, $pin:expr, |$w:ident| $body:block) => {
                match ($port, $pin) {
                    #all
                    _ => unreachable!("not an MCXN GPIO pad"),
                }
            };
        }
        pub(crate) use mcxn_pcr_modify;

        macro_rules! mcxn_pcr_modify_drive {
            ($port:expr, $pin:expr, |$w:ident| $body:block) => {
                match ($port, $pin) {
                    #drive
                    _ => {}
                }
            };
        }
        pub(crate) use mcxn_pcr_modify_drive;
    }
}

/// Enable the register clock of every gated PORTn and GPIOn bank.
fn generate_mcxn_gpio_clock_enable() -> TokenStream {
    let gated: Vec<_> = METADATA
        .peripherals
        .iter()
        .filter(|p| (is_numbered(p.name, "PORT") || is_numbered(p.name, "GPIO")) && p.gate.is_some())
        .map(|p| format_ident!("{}", p.name))
        .collect();

    quote! {
        pub(crate) fn enable_gpio_clocks() -> Result<(), crate::clocks::ClockError> {
            #( <crate::peripherals::#gated as crate::clocks::Gate>::enable()?; )*
            Ok(())
        }
    }
}

fn generate_adc_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for adc in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "ADC")) {
        let adc_name = format_ident!("{}", adc.name);
        for signal in adc.signals {
            let channel: u8 = prefix_num(signal.name, "A")
                .unwrap_or_else(|| panic!("Could not get ADC channel from: {}", signal.name))
                .try_into()
                .unwrap();
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_adc_pin!(#pin_name, #adc_name, #channel);
                });
            }
        }
    }

    generated
}

/// MCXN ADC inputs are analog direct signals named by side and channel, such
/// as `A6` or `B5`. Only GPIO pads (`Pn_m`) get pin impls: the dedicated
/// analog pads (`ANA_n`) and reference inputs have no pin token. A pad that
/// reaches both sides of one ADC gets its A-side channel.
fn generate_mcxn_adc_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for adc in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "ADC")) {
        let adc_name = format_ident!("{}", adc.name);
        let mut signals: Vec<_> = adc.direct_signals().collect();
        // A-side signals first, so they win for pads on both sides.
        signals.sort_by_key(|s| !s.name.starts_with('A'));
        let mut seen = std::collections::BTreeSet::new();
        for signal in signals {
            let (side, channel) = match (prefix_num(signal.name, "A"), prefix_num(signal.name, "B")) {
                (Some(channel), _) => ("A", channel),
                (_, Some(channel)) => ("B", channel),
                _ => continue,
            };
            let side = format_ident!("{}", side);
            let channel = proc_macro2::Literal::u8_unsuffixed(channel.try_into().unwrap());
            for pin in signal.pins {
                let is_gpio_pad = pin
                    .pin
                    .strip_prefix('P')
                    .and_then(|rest| rest.split_once('_'))
                    .is_some_and(|(port, pad)| port.parse::<u8>().is_ok() && pad.parse::<u8>().is_ok());
                if !is_gpio_pad || !METADATA.pins.iter().any(|p| p.name == pin.pin) || !seen.insert(pin.pin) {
                    continue;
                }
                let pin_name = format_ident!("{}", pin.pin);
                let feature_gate = pin_feature_gate(pin.pin);
                generated.extend(quote! {
                    #feature_gate
                    crate::impl_adc_pin!(#pin_name, #adc_name, #channel, #side);
                });
            }
        }
    }

    generated
}

fn generate_mcxn_opamp_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for opamp in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "OPAMP")) {
        let opamp_name = format_ident!("{}", opamp.name);
        for signal in opamp.direct_signals() {
            // INN is on a dedicated analog pad with no GPIO function.
            if !matches!(signal.name, "INP0" | "INP1" | "OUT") {
                continue;
            }
            let kind = format_ident!("{}", signal.name);
            for pin in signal.pins {
                if !METADATA.pins.iter().any(|p| p.name == pin.pin) {
                    continue;
                }
                let pin_name = format_ident!("{}", pin.pin);
                let feature_gate = pin_feature_gate(pin.pin);
                generated.extend(quote! {
                    #feature_gate
                    crate::impl_opamp_pin!(#pin_name, #opamp_name, #kind);
                });
            }
        }
    }

    generated
}

/// MCXN comparator inputs, from the analog signals: `INn` (n = 0 to 3) is
/// both a positive and a negative input, `IN4P` and `IN4N` are separate pads,
/// and `IN5N` is negative only; positive input 5 is an OPAMP output (RM Table
/// 375).
fn generate_mcxn_cmp_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for cmp in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "CMP")) {
        let peripheral = format_ident!("{}", cmp.name);
        for signal in cmp.direct_signals() {
            let Some(rest) = signal.name.strip_prefix("IN") else {
                continue;
            };
            let (number, positive, negative) = match rest.strip_suffix('P').or(rest.strip_suffix('N')) {
                Some(number) => (number, rest.ends_with('P'), rest.ends_with('N')),
                None => (rest, true, true),
            };
            let channel: u8 = number.parse().expect("Unexpected comparator input signal");
            for pin in signal.pins {
                if !METADATA.pins.iter().any(|p| p.name == pin.pin) {
                    continue;
                }
                let pin_name = format_ident!("{}", pin.pin);
                let gate = pin_feature_gate(pin.pin);
                if positive {
                    generated.extend(quote! {
                        #gate
                        crate::impl_cmp_positive_pin!(#pin_name, #peripheral, #channel);
                    });
                }
                if negative {
                    generated.extend(quote! {
                        #gate
                        crate::impl_cmp_negative_pin!(#pin_name, #peripheral, #channel);
                    });
                }
            }
        }
    }

    // Positive input 5 of CMPn is OPAMPn's internal output.
    for opamp in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "OPAMP")) {
        let index = &opamp.name["OPAMP".len()..];
        let cmp = format!("CMP{index}");
        if METADATA.peripherals.iter().any(|p| p.name == cmp) {
            let opamp = format_ident!("{}", opamp.name);
            let cmp = format_ident!("{cmp}");
            generated.extend(quote! {
                crate::impl_cmp_opamp_input!(#opamp, #cmp);
            });
        }
    }

    generated
}

/// The RTC's `CLKOUT` pad, from the RTC signals.
fn generate_mcxn_rtc_clkout_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();
    for rtc in METADATA.peripherals.iter().filter(|p| p.name == "RTC0") {
        for signal in rtc.signals.iter().filter(|s| s.name == "CLKOUT") {
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let gate = pin_feature_gate(pin.pin);
                generated.extend(quote! {
                    #gate
                    crate::impl_rtc_clkout_pin!(#pin_name, #mux);
                });
            }
        }
    }
    generated
}

fn generate_cmp_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();
    let a2 = env::var_os("CARGO_FEATURE__MCXA2XX").is_some();
    for cmp in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "CMP")) {
        let peripheral = format_ident!("{}", cmp.name);
        for signal in cmp.signals {
            let (number, positive, negative) = if let Some(n) = signal.name.strip_prefix("INP") {
                (n, true, false)
            } else if let Some(n) = signal.name.strip_prefix("INN") {
                (n, false, true)
            } else if let Some(n) = signal.name.strip_prefix("IN") {
                (n, true, true)
            } else {
                continue;
            };
            let channel: u8 = number.parse().expect("Unexpected comparator input signal");
            // A2 RM46.1.2: channel4 is internal despite external-pin metadata.
            // A5 RM56.1.2: channels4/5 have separate positive/negative pins.
            if (a2 && channel >= 4) || channel >= 6 {
                continue;
            }
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let gate = pin_feature_gate(pin.pin);
                if positive {
                    generated.extend(quote! {
                        #gate
                        crate::impl_cmp_positive_pin!(#pin_name, #peripheral, #channel);
                    });
                }
                if negative {
                    generated.extend(quote! {
                        #gate
                        crate::impl_cmp_negative_pin!(#pin_name, #peripheral, #channel);
                    });
                }
            }
        }
    }
    generated
}

fn generate_clkout_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for clkout in METADATA
        .peripherals
        .iter()
        .filter(|p| p.name.eq_ignore_ascii_case("clkout"))
    {
        for signal in clkout.signals {
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_clkout_pin!(#pin_name, #mux);
                });
            }
        }
    }

    generated
}

fn generate_lpi2c_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for lpi2c in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "LPI2C")) {
        let lpi2c_name = format_ident!("{}", lpi2c.name);
        for signal in lpi2c.signals {
            // MCXN names the active-low host request HREQ_B; MCXA names it HREQ.
            let signal_name = signal.name.strip_suffix("_B").unwrap_or(signal.name);
            let signal_pin = format_ident!("{}Pin", ccase!(pascal, signal_name));
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_lpi2c_pin!(#pin_name, #lpi2c_name, #mux, #signal_pin);
                });
            }
        }
    }

    generated
}

fn generate_i3c_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for i3c in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "I3C")) {
        let i3c_name = format_ident!("{}", i3c.name);
        for signal in i3c.signals {
            let signal_pin = format_ident!("{}Pin", ccase!(pascal, signal.name));
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_i3c_pin!(#pin_name, #i3c_name, #mux, #signal_pin);
                });
            }
        }
    }

    generated
}

fn generate_spi_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for spi in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "LPSPI")) {
        let spi_name = format_ident!("{}", spi.name);
        for signal in spi.signals {
            let signal_pin = format_ident!("{}Pin", ccase!(pascal, signal.name));
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_spi_pin!(#pin_name, #spi_name, #mux, #signal_pin);
                });
            }
        }
    }

    generated
}

fn generate_flexspi_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for flexspi in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "FLEXSPI")) {
        let flexspi_name = format_ident!("{}", flexspi.name);

        for signal in flexspi.signals {
            let mut name_split = signal.name.split("_");
            let port = format_ident!("{}", name_split.next().unwrap());
            let signal_name = format_ident!("{}", name_split.next().unwrap().to_case(convert_case::Case::Pascal));

            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_flexspi_pin!(#pin_name, #flexspi_name, #port, #signal_name, #mux);
                });
            }
        }
    }

    generated
}

fn generate_dac_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for dac in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "DAC")) {
        let dac_name = format_ident!("{}", dac.name);

        for signal in dac.signals {
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_dac_pin!(#pin_name, #dac_name);
                });
            }
        }
    }

    generated
}

fn generate_ctimer_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for ctimer in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "CTIMER")) {
        let ctimer_name = format_ident!("{}", ctimer.name);

        let mut inp_pins = IndexMap::new();
        let mut mat_pins = IndexMap::new();

        // There are multiple INPn and MATn signals
        // And they share pins. We don't use that, so we need to filter out duplicates to prevent duplicate trait impls
        for signal in ctimer.signals {
            if signal.name.starts_with("INP") {
                for pin in signal.pins {
                    let pin_name = format_ident!("{}", pin.pin);
                    let mux = format_ident!("Mux{}", pin.alt);
                    inp_pins.insert(pin_name, mux);
                }
            } else if let Some(match_index) = prefix_num(signal.name, "MAT") {
                for pin in signal.pins {
                    let pin_name = format_ident!("{}", pin.pin);
                    let mux = format_ident!("Mux{}", pin.alt);
                    let feature_gate = pin_feature_gate(pin.pin);

                    mat_pins.insert(pin_name.clone(), mux);

                    let ctimer_channel = format_ident!("{}_CH{}", ctimer_name, match_index);
                    generated.extend(quote! {
                        #feature_gate
                        crate::impl_ctimer_match!(#ctimer_name, #ctimer_channel, #pin_name);
                    });
                }
            } else {
                unreachable!()
            }
        }

        for (pin_name, mux) in inp_pins {
            let feature_gate = pin_feature_gate(&pin_name.to_string());
            generated.extend(quote! {
                #feature_gate
                crate::impl_ctimer_input_pin!(#pin_name, #ctimer_name, #mux);
            });
        }
        for (pin_name, mux) in mat_pins {
            let feature_gate = pin_feature_gate(&pin_name.to_string());
            generated.extend(quote! {
                #feature_gate
                crate::impl_ctimer_output_pin!(#pin_name, #ctimer_name, #mux);
            });
        }
    }

    generated
}

fn generate_lpuart_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();

    for lpuart in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "LPUART")) {
        let lpuart_name = format_ident!("{}", lpuart.name);
        // The driver has no modem-control (DCD/DSR/DTR) support.
        for signal in lpuart
            .signals
            .iter()
            .filter(|s| matches!(s.name, "TXD" | "RXD" | "CTS_B" | "RTS_B"))
        {
            let signal_name = format_ident!("{}", signal.name);
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_lpuart_pin!(#lpuart_name, #pin_name, #mux, #signal_name);
                });

                // The MCXN UART and I2C personality carries TXD/RXD on the
                // FC_P2/FC_P3 pads, which are RTS_B/CTS_B in the UART one.
                let shared = match signal.name {
                    "RTS_B" if is_mcxn() => Some(format_ident!("SHARED_TXD")),
                    "CTS_B" if is_mcxn() => Some(format_ident!("SHARED_RXD")),
                    _ => None,
                };
                if let Some(shared) = shared {
                    generated.extend(quote! {
                        #feature_gate
                        crate::impl_lpuart_pin!(#lpuart_name, #pin_name, #mux, #shared);
                    });
                }
            }
        }
    }

    generated
}

fn generate_flexcan_pin_impls() -> TokenStream {
    let mut generated = TokenStream::new();
    for can in METADATA.peripherals.iter().filter(|p| is_numbered(p.name, "CAN")) {
        let can_name = format_ident!("{}", can.name);
        for signal in can.signals {
            // Signal names from the PAC metadata are `TXD` / `RXD`, which the
            // `impl_flexcan_pin!` macro matches on to pick the right trait.
            let signal_name = format_ident!("{}", signal.name);
            for pin in signal.pins {
                let pin_name = format_ident!("{}", pin.pin);
                let mux = format_ident!("Mux{}", pin.alt);
                let feature_gate = pin_feature_gate(pin.pin);

                generated.extend(quote! {
                    #feature_gate
                    crate::impl_flexcan_pin!(#can_name, #pin_name, #mux, #signal_name);
                });
            }
        }
    }

    generated
}

fn generate_dma_requests_enum() -> TokenStream {
    let mut generated = TokenStream::new();

    for (dma, dma_num) in METADATA
        .peripherals
        .iter()
        .filter_map(|p| prefix_num(p.name, "DMA").map(|num| (p, num)))
    {
        let num_channels = dma_channel_count(dma);

        for channel_num in 0..num_channels {
            let channel_ident = format_ident!("DMA{dma_num}_CH{channel_num}");
            // MCXN names the channel interrupts EDMA_n_CHm.
            let irq_ident = if is_mcxn() {
                format_ident!("EDMA_{dma_num}_CH{channel_num}")
            } else {
                channel_ident.clone()
            };
            let dma_num = proc_macro2::Literal::u32_unsuffixed(dma_num);
            let channel_num = proc_macro2::Literal::u32_unsuffixed(channel_num);

            generated.extend(quote! {
                crate::impl_dma_channel!(#channel_ident, #dma_num, #channel_num, #irq_ident);
                crate::impl_dma_interrupt_handler!(#irq_ident, #dma_num, #channel_num);
            });
        }
    }

    generated
}

fn generate_dma_impls() -> TokenStream {
    use convert_case::ccase;

    // MCXA signal names already carry the peripheral (`LPUART0Rx`); MCXN's are
    // bare (`RX`), so prefix the peripheral name.
    let mut dma_requests = HashMap::new();
    for peripheral in METADATA.peripherals {
        for dma_mux in peripheral.dma_muxing {
            let name = if is_mcxn() {
                ccase!(pascal, format!("{}_{}", peripheral.name, dma_mux.signal))
            } else {
                ccase!(pascal, dma_mux.signal)
            };
            dma_requests.insert(name, dma_mux.request);
        }
    }
    let mut sorted_dma_requests = dma_requests.into_iter().collect::<Vec<_>>();
    sorted_dma_requests.sort_unstable();
    sorted_dma_requests.sort_by_key(|(_, request)| *request);

    // On MCXN, the functions of one LP_FLEXCOMM share a request number. The
    // first name for each number is the variant; the rest alias it.
    let mut enum_variants = Vec::new();
    let mut aliases = Vec::new();
    let mut last: Option<(u8, proc_macro2::Ident)> = None;
    for (name, value) in sorted_dma_requests {
        let name = format_ident!("{}", name);
        match &last {
            Some((last_value, variant)) if *last_value == value => {
                aliases.push(quote! { pub const #name: Self = Self::#variant; });
            }
            _ => {
                enum_variants.push(quote! { #name = #value });
                last = Some((value, name));
            }
        }
    }
    quote! {
        /// DMA request sources
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        #[repr(u8)]
        #[allow(dead_code)]
        pub enum DmaRequest {
            #(#enum_variants),*
        }

        #[allow(non_upper_case_globals)]
        impl DmaRequest {
            #(#aliases)*

            /// Convert enumerated value into a raw integer
            pub const fn number(self) -> u8 {
                self as u8
            }

            /// Convert a raw integer into an enumerated value
            ///
            /// ## SAFETY
            ///
            /// The given number MUST be one of the defined variant, e.g. a number
            /// derived from [`Self::number()`], otherwise it is immediate undefined behavior.
            pub unsafe fn from_number_unchecked(num: u8) -> Self {
                unsafe { core::mem::transmute(num) }
            }
        }
    }
}

/// rustfmt a given path.
/// Failures are logged to stderr and ignored.
fn rustfmt(path: impl AsRef<Path>) {
    let path = path.as_ref();
    match Command::new("rustfmt").args([path]).output() {
        Err(e) => {
            eprintln!("failed to exec rustfmt {:?}: {:?}", path, e);
        }
        Ok(out) => {
            if !out.status.success() {
                eprintln!("rustfmt {:?} failed:", path);
                eprintln!("=== STDOUT:");
                std::io::stderr().write_all(&out.stdout).unwrap();
                eprintln!("=== STDERR:");
                std::io::stderr().write_all(&out.stderr).unwrap();
            }
        }
    }
}

/// Number of channels of a DMA controller, from its driver name (`mcxa/DMA::DMA8`,
/// `mcx/n/DMA::Dma16`, and `mcx/n/n2/DMA::DmaEight` for the MCXN23x DMA1).
fn dma_channel_count(dma: &nxp_pac::metadata::Peripheral) -> u32 {
    find_num(dma.driver_name, "::DMA")
        .or_else(|| find_num(dma.driver_name, "::Dma"))
        .or_else(|| dma.driver_name.ends_with("::DmaEight").then_some(8))
        .unwrap_or_else(|| panic!("no channel count in DMA driver name {}", dma.driver_name))
}

/// Parse the number directly following `prefix` at the start of `s`, e.g. `prefix_num("DMA0", "DMA") == Some(0)`.
fn prefix_num(s: &str, prefix: &str) -> Option<u32> {
    s.strip_prefix(prefix).and_then(leading_num)
}

/// Whether `s` is `prefix` directly followed by a number, e.g. `is_numbered("LPUART2", "LPUART")`.
fn is_numbered(s: &str, prefix: &str) -> bool {
    prefix_num(s, prefix).is_some()
}

/// Parse the number directly following the first occurrence of `needle` in `s` that is followed by a number.
fn find_num(s: &str, needle: &str) -> Option<u32> {
    s.match_indices(needle)
        .find_map(|(i, _)| leading_num(&s[i + needle.len()..]))
}

/// Parse the decimal number at the start of `s`, ignoring anything after it.
fn leading_num(s: &str) -> Option<u32> {
    let end = s.find(|c: char| !c.is_ascii_digit()).unwrap_or(s.len());
    s[..end].parse().ok()
}
