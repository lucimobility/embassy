//! RAMA kept by the VBAT SRAM regulator on the FRDM-MCXN947, over two boots:
//!
//! 1. Start the regulator keeping all four RAMA banks, fill them with a
//!    pattern from a seed kept in VBAT backup register 0, hand RAMA over to
//!    the regulator and drive `VBAT_WAKEUP_b` high. Remove the board's power
//!    within 20 s for VBAT mode; otherwise a software reset follows.
//! 2. After the power-on or software reset, check that RAMA is still handed
//!    over, take it back and check every byte of the pattern.
//!
//! VBAT mode needs a supply on VDD_BAT once USB power is gone: on this board
//! that is a cell at JP6 (pin 1 positive, pin 2 ground), which D17 combines
//! with the 3.3 V rail. Without one, removing power loses everything, VBAT
//! registers included, and the next boot starts again at step 1.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Timer;
use hal::reset_reason::{reset_reason, sticky_reset_reason};
use hal::vbat_retention::{self, Error, RAMA_BANK_SIZE, RAMA_BANKS, VbatRetention};
use panic_probe as _;

/// Backup register 1 while RAMA holds the pattern.
const MAGIC: u32 = 0x5642_4154;

fn check(pass: &mut u32, fail: &mut u32, ok: bool, what: &str) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

/// A byte of the pattern for `seed` at `offset` into RAMA.
fn pattern(seed: u32, offset: usize) -> u8 {
    let x = seed ^ (offset as u32).wrapping_mul(0x9E37_79B9);
    (x ^ (x >> 13) ^ (x >> 24)) as u8
}

/// The offset of the first byte of RAMA that does not match the pattern.
fn first_mismatch(seed: u32) -> Option<usize> {
    for n in 0..RAMA_BANKS {
        let bank = vbat_retention::rama_bank(n).unwrap();
        for i in 0..RAMA_BANK_SIZE {
            // SAFETY: RAMA is not handed over and nothing else uses it.
            let byte = unsafe { (bank as *const u8).add(i).read_volatile() };
            let offset = n * RAMA_BANK_SIZE + i;
            if byte != pattern(seed, offset) {
                return Some(offset);
            }
        }
    }
    None
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // A window for the probe after every reset.
    cortex_m::asm::delay(36_000_000);
    let reason = reset_reason();
    let sticky = sticky_reset_reason();
    let handed_over = vbat_retention::handed_over();
    let wakeup_out = hal::pac::VBAT0.wakecfg().read().0;
    let _p = hal::init(Default::default());
    let (mut pass, mut fail) = (0, 0);

    let seed = vbat_retention::backup_register(0);
    let stage = vbat_retention::backup_register(1);
    defmt::info!(
        "boot: SRS {}, SSRS {}, RAMA handed over {}, WAKECFG {}, backup registers {} {}",
        reason,
        sticky,
        handed_over,
        wakeup_out,
        seed,
        stage
    );

    if let (Some(seed), Some(MAGIC)) = (seed, stage) {
        let power_on = reason.is_por() || sticky.is_por();
        defmt::info!(
            "second boot, after {}",
            if power_on {
                "a power-on reset: VBAT mode"
            } else {
                "a reset with VDD on"
            }
        );
        check(&mut pass, &mut fail, handed_over, "RAMA is still handed over");
        check(
            &mut pass,
            &mut fail,
            wakeup_out == 1,
            "VBAT_WAKEUP_b still requests power-off",
        );
        vbat_retention::take_back();
        check(&mut pass, &mut fail, !vbat_retention::handed_over(), "RAMA taken back");
        check(
            &mut pass,
            &mut fail,
            hal::pac::VBAT0.wakecfg().read().0 == 0,
            "VBAT_WAKEUP_b low again",
        );
        check(
            &mut pass,
            &mut fail,
            vbat_retention::retained_banks() == 0b1111,
            "all four banks still set to be kept",
        );
        let mismatch = first_mismatch(seed);
        if let Some(offset) = mismatch {
            defmt::error!("RAMA differs at offset {=usize:#x}", offset);
        }
        check(&mut pass, &mut fail, mismatch.is_none(), "all 32 KB of RAMA kept");
        vbat_retention::set_backup_register(1, 0).unwrap();
    } else {
        if handed_over {
            defmt::warn!("RAMA handed over without a record: taking it back");
            vbat_retention::take_back();
        }
        check(
            &mut pass,
            &mut fail,
            matches!(VbatRetention::new(0), Err(Error::NoBanks)),
            "no banks refused",
        );
        check(
            &mut pass,
            &mut fail,
            vbat_retention::rama_bank(RAMA_BANKS).is_none()
                && vbat_retention::backup_register(2).is_none()
                && vbat_retention::set_backup_register(2, 0) == Err(Error::InvalidRegister),
            "bank 4 and backup register 2 refused",
        );

        let mut retention = VbatRetention::new(0b1111).unwrap();
        check(
            &mut pass,
            &mut fail,
            vbat_retention::retained_banks() == 0b1111,
            "all four banks set to be kept",
        );
        let seed = seed.unwrap_or(0x1234_5678).wrapping_mul(0x0101_0101).wrapping_add(1);
        for n in 0..RAMA_BANKS {
            let bank = vbat_retention::rama_bank(n).unwrap();
            for i in 0..RAMA_BANK_SIZE {
                // SAFETY: RAMA is not handed over and nothing else uses it.
                unsafe {
                    (bank as *mut u8)
                        .add(i)
                        .write_volatile(pattern(seed, n * RAMA_BANK_SIZE + i))
                };
            }
        }
        check(
            &mut pass,
            &mut fail,
            first_mismatch(seed).is_none(),
            "RAMA holds the pattern",
        );
        vbat_retention::set_backup_register(0, seed).unwrap();
        vbat_retention::set_backup_register(1, MAGIC).unwrap();
        check(
            &mut pass,
            &mut fail,
            vbat_retention::backup_register(0) == Some(seed),
            "backup register 0 holds the seed",
        );
        defmt::info!("first boot: DONE pass={} fail={}", pass, fail);

        // SAFETY: from here to the reset, only the stack at the top of RAM,
        // `.data` and `.bss` are used, all above RAMA.
        unsafe { retention.hand_over() };
        retention.request_power_off();
        defmt::info!("RAMA handed over: remove power now, or a software reset follows in 20 s");
        Timer::after_secs(20).await;
        cortex_m::peripheral::SCB::sys_reset();
    }

    loop {
        defmt::info!("DONE pass={} fail={}", pass, fail);
        Timer::after_secs(1).await;
    }
}
