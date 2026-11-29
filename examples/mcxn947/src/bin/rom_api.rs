//! Boot ROM services on the FRDM-MCXN947: internal flash, the device UUID and
//! CMPA, eFuse reads, and the IAP memory interface.
//!
//! The test erases and programs the second-to-last flash sector, then erases
//! it again. It only reads eFuses; it never programs one.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Instant;
use hal::rom::{self, FlashProperty, MemoryId, RomError};
use panic_probe as _;

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

fn read_flash(addr: u32, out: &mut [u8]) {
    for (i, b) in out.iter_mut().enumerate() {
        // SAFETY: `addr..addr + out.len()` is inside the internal flash.
        *b = unsafe { core::ptr::read_volatile((addr as usize + i) as *const u8) };
    }
}

/// The ROM's working memory, sized as in NXP's examples.
static mut IAP_BUFFER: [u32; 6 * 1024] = [0; 6 * 1024];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let _p = hal::init(config);

    let (mut pass, mut fail) = (0, 0);
    let api = rom::get();
    let v = api.version();
    defmt::info!(
        "ROM {=char} {}.{}.{}: {=str}",
        v.name as char,
        v.major,
        v.minor,
        v.bugfix,
        api.copyright().to_str().unwrap_or("?")
    );

    // ---- Flash ----
    let mut flash = api.flash().unwrap();
    let v = flash.version();
    let g = flash.geometry();
    defmt::info!(
        "flash driver {=char} {}.{}.{}, {}",
        v.name as char,
        v.major,
        v.minor,
        v.bugfix,
        g
    );
    check(
        g.total_size == 2 * 1024 * 1024
            && g.sector_size as usize == rom::SECTOR_SIZE
            && g.page_size as usize == rom::PAGE_SIZE,
        "geometry is 2 MiB, 8 KiB sectors, 128-byte pages",
        &mut pass,
        &mut fail,
    );
    check(
        api.flash().err() == Some(RomError::Unavailable),
        "second Flash refused",
        &mut pass,
        &mut fail,
    );
    defmt::info!(
        "system frequency property: {}",
        flash.property(FlashProperty::PflashSystemFreq)
    );

    let uuid = flash.uuid();
    defmt::info!("UUID: {=[u8]:02x}", uuid.as_ref().map(|u| &u[..]).unwrap_or(&[]));
    check(
        matches!(uuid, Ok(u) if u != [0; 16] && u != [0xff; 16]) && flash.uuid() == uuid,
        "UUID reads, is not blank and is stable",
        &mut pass,
        &mut fail,
    );
    let mut cmpa = [0u8; 16];
    let r = flash.customer_factory_data(0, &mut cmpa);
    defmt::info!("CMPA[0..16]: {} {=[u8]:02x}", r, cmpa);
    check(r.is_ok(), "CMPA reads", &mut pass, &mut fail);

    let sector = g.base + g.total_size - 2 * g.sector_size;
    let start = Instant::now();
    let r = flash.erase(sector, g.sector_size);
    defmt::info!("erase of sector {=u32:#x}: {} us", sector, start.elapsed().as_micros());
    check(r.is_ok(), "erase", &mut pass, &mut fail);
    check(
        flash.verify_erase(sector, g.sector_size).is_ok(),
        "verify erase",
        &mut pass,
        &mut fail,
    );

    // A program starts on a page boundary and may have any length; the rest
    // of its last page stays erased. Other starts are refused.
    let phrase: [u8; 16] = core::array::from_fn(|i| 0xa0 + i as u8);
    check(
        flash.program(sector, &phrase).is_ok(),
        "program a phrase at a page start",
        &mut pass,
        &mut fail,
    );
    check(
        flash.program(sector + 128 + 16, &phrase) == Err(RomError::AlignmentError),
        "program starting mid-page refused",
        &mut pass,
        &mut fail,
    );
    check(
        flash.program(sector + 384 + 4, &phrase[..4]) == Err(RomError::AlignmentError),
        "word-aligned mid-page start refused",
        &mut pass,
        &mut fail,
    );
    let page: [u8; 128] = core::array::from_fn(|i| i as u8);
    check(
        flash.program(sector + 256, &page).is_ok(),
        "program a whole page",
        &mut pass,
        &mut fail,
    );
    check(
        flash.program(sector + 512, &page[..3]).is_ok(),
        "program 3 bytes at a page start",
        &mut pass,
        &mut fail,
    );
    let two_pages: [u8; 200] = core::array::from_fn(|i| !(i as u8));
    check(
        flash.program(sector + 640, &two_pages).is_ok(),
        "program across a page boundary",
        &mut pass,
        &mut fail,
    );

    let mut got = [0u8; 128];
    read_flash(sector, &mut got);
    check(
        got[..16] == phrase && got[16..] == [0xff; 112],
        "rest of a partly programmed page stays erased",
        &mut pass,
        &mut fail,
    );
    read_flash(sector + 128, &mut got);
    check(
        got == [0xff; 128],
        "refused programs left their page erased",
        &mut pass,
        &mut fail,
    );
    read_flash(sector + 256, &mut got);
    check(got == page, "whole page reads back", &mut pass, &mut fail);
    read_flash(sector + 512, &mut got);
    check(
        got[..3] == page[..3] && got[3..] == [0xff; 125],
        "3-byte program reads back",
        &mut pass,
        &mut fail,
    );
    let mut got = [0u8; 256];
    read_flash(sector + 640, &mut got);
    check(
        got[..200] == two_pages && got[200..] == [0xff; 56],
        "two-page program reads back",
        &mut pass,
        &mut fail,
    );

    let mut rom_back = [0u8; 128];
    check(
        flash.read(sector + 256, &mut rom_back).is_ok() && rom_back == page,
        "ROM read matches",
        &mut pass,
        &mut fail,
    );
    check(
        flash.verify_program(sector, &phrase).is_ok(),
        "verify program",
        &mut pass,
        &mut fail,
    );
    let mut wrong = page;
    wrong[37] ^= 1;
    let r = flash.verify_program(sector + 256, &wrong);
    defmt::info!("verify against wrong data: {}", r);
    check(
        matches!(r, Err(RomError::VerifyError(a)) if a & !0xf == sector + 256 + 32),
        "verify reports the mismatching phrase",
        &mut pass,
        &mut fail,
    );

    {
        use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
        let offset = sector - g.base + 2048;
        let data: [u8; 256] = core::array::from_fn(|i| i as u8 ^ 0x3c);
        check(
            NorFlash::write(&mut flash, offset, &data).is_ok(),
            "NorFlash write",
            &mut pass,
            &mut fail,
        );
        let mut got = [0u8; 256];
        check(
            ReadNorFlash::read(&mut flash, offset, &mut got).is_ok() && got == data,
            "NorFlash read",
            &mut pass,
            &mut fail,
        );
        check(
            NorFlash::write(&mut flash, offset + 512 + 16, &data[..128]) == Err(RomError::AlignmentError),
            "NorFlash rejects a write that is not page-aligned",
            &mut pass,
            &mut fail,
        );
        let end = sector - g.base + g.sector_size;
        check(
            NorFlash::erase(&mut flash, end - g.sector_size, end).is_ok(),
            "NorFlash erase",
            &mut pass,
            &mut fail,
        );
    }
    check(
        flash.verify_erase(sector, g.sector_size).is_ok(),
        "sector erased again",
        &mut pass,
        &mut fail,
    );
    drop(flash);

    // ---- eFuse (read only) ----
    let mut efuse = api.efuse().unwrap();
    let v = efuse.version();
    defmt::info!(
        "eFuse driver {=char} {}.{}.{}",
        v.name as char,
        v.major,
        v.minor,
        v.bugfix
    );
    let mut all_ok = true;
    for index in 43..47 {
        let r = efuse.read(index);
        defmt::info!("eFuse[{}] = {:#010x}", index, r);
        all_ok &= r.is_ok();
    }
    check(all_ok, "customer eFuse words 43-46 read", &mut pass, &mut fail);
    drop(efuse);

    // ---- IAP ----
    // SAFETY: the buffer is only used here.
    let buffer = unsafe { &mut *core::ptr::addr_of_mut!(IAP_BUFFER) };
    match api.iap(buffer) {
        Err(e) => {
            defmt::error!("iap init: {}", e);
            check(false, "IAP init", &mut pass, &mut fail);
        }
        Ok(mut iap) => {
            let v = iap.version();
            defmt::info!(
                "IAP driver {=char} {}.{}.{}",
                v.name as char,
                v.major,
                v.minor,
                v.bugfix
            );
            check(true, "IAP init", &mut pass, &mut fail);
            let r = iap.erase(MemoryId::Internal, sector, g.sector_size);
            check(r.is_ok(), "IAP erase", &mut pass, &mut fail);

            let block: [u8; 512] = core::array::from_fn(|i| (i as u8).wrapping_mul(13));
            let r = iap.write(MemoryId::Internal, sector, &block);
            defmt::info!("IAP write 512: {}", r);
            let mut got = [0u8; 512];
            read_flash(sector, &mut got);
            check(r.is_ok() && got == block, "IAP 512-byte write", &mut pass, &mut fail);

            let tail: [u8; 100] = core::array::from_fn(|i| 0xc0 ^ i as u8);
            let r = iap.write(MemoryId::Internal, sector + 512, &tail);
            let r2 = iap.flush();
            defmt::info!("IAP write 100 + flush: {} {}", r, r2);
            let mut got = [0u8; 100];
            read_flash(sector + 512, &mut got);
            check(
                r.is_ok() && r2.is_ok() && got == tail,
                "IAP short write and flush",
                &mut pass,
                &mut fail,
            );

            let r = iap.fill(MemoryId::Internal, sector + 1024, 512, 0x1234_5678);
            let mut got = [0u8; 4];
            read_flash(sector + 1024 + 508, &mut got);
            defmt::info!("IAP fill: {} {=[u8]:02x}", r, got);
            check(
                r.is_ok() && u32::from_le_bytes(got) == 0x1234_5678,
                "IAP fill",
                &mut pass,
                &mut fail,
            );

            check(
                iap.erase(MemoryId::Internal, sector, g.sector_size).is_ok(),
                "IAP erase restores the sector",
                &mut pass,
                &mut fail,
            );
            let mut got = [0u8; 16];
            read_flash(sector, &mut got);
            check(got == [0xff; 16], "sector reads erased", &mut pass, &mut fail);

            // Without a remap configured in the CMPA the offset is 0, so
            // this only checks that the ROM accepts the option.
            let r = iap.enable_dual_image_update();
            defmt::info!("dual-image update option: {}", r);
        }
    }

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
