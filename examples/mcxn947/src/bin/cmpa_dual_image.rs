//! Provision the FRDM-MCXN947's CMPA for internal-flash dual image boot with
//! 768 KB image slots.
//!
//! The page is NXP SPSDK's default MCXN947 CMPA (`pfr get-template -f
//! mcxn947 -t cmpa`, then `pfr export`) with `FLASH_REMAP_SIZE` set to 23:
//! the `0x5963` header marker, (23 + 1) x 32 KB slots, the debug credential
//! constraints with their inverse halves, and every other field zero. It is
//! written unsealed, so it can be rewritten.
//!
//! The example only writes the page if the CMPA is erased or already holds
//! this layout with another remap size; otherwise it leaves the CMPA alone.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::rom::{self, CMPA_PAGE_SIZE};
use panic_probe as _;

/// `FLASH_CFG[FLASH_REMAP_SIZE]`: slots of (n + 1) x 32 KB.
const REMAP_SIZE: u32 = 23;

/// Word offsets and values of the page's nonzero words.
const WORDS: [(usize, u32); 4] = [
    // BOOT_CFG: header marker 0x5963; internal flash boot at 48 MHz.
    (0x00, 0x5963_0000),
    // FLASH_CFG
    (0x04, REMAP_SIZE),
    // CC_SOCU_PIN and CC_SOCU_DFLT: zero, with their inverse halves.
    (0x40, 0xffff_0000),
    (0x44, 0xffff_0000),
];

fn page() -> [u8; CMPA_PAGE_SIZE] {
    let mut page = [0; CMPA_PAGE_SIZE];
    for (offset, word) in WORDS {
        page[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
    }
    page
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = hal::init(Default::default());
    let mut flash = rom::get().flash().unwrap();

    let mut current = [0u8; CMPA_PAGE_SIZE];
    flash.customer_factory_data(0, &mut current).unwrap();
    for (i, chunk) in current.chunks(32).enumerate() {
        defmt::info!("CMPA {=usize:#05x}: {=[u8]:02x}", i * 32, chunk);
    }

    let wanted = page();
    let mut same_layout = current;
    same_layout[4..8].copy_from_slice(&wanted[4..8]);
    if current == wanted {
        defmt::info!("CMPA already provisioned");
    } else if current.iter().all(|&b| b == 0xff) || same_layout == wanted {
        defmt::info!("writing CMPA, FLASH_REMAP_SIZE = {}", REMAP_SIZE);
        // SAFETY: the page is SPSDK's default MCXN947 CMPA with only the
        // remap size changed.
        let r = unsafe { flash.write_customer_factory_page(&wanted) };
        defmt::info!("write: {}", r);
        let mut back = [0u8; CMPA_PAGE_SIZE];
        flash.customer_factory_data(0, &mut back).unwrap();
        if back == wanted {
            defmt::info!("CMPA reads back as written; reset to apply");
        } else {
            defmt::error!("CMPA read back differs: {=[u8]:02x}", back[..64]);
        }
    } else {
        defmt::error!("CMPA holds another configuration; not writing it");
    }
    defmt::info!("DONE");
}
