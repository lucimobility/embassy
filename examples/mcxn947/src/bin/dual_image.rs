//! Internal-flash dual image boot on the FRDM-MCXN947.
//!
//! Needs the CMPA provisioned for dual image boot (`cmpa_dual_image`). Flash
//! this example with the debugger as an ordinary, unversioned image in bank 0
//! and let it run. It installs copies of itself as versioned images and
//! restarts itself through seven stages, recording each in a flash sector
//! outside the image slots:
//!
//! 0. Install version 1 in the inactive slot, then reset.
//! 1. Expect version 1, from bank 1. Check that `ImageWriter` refuses an
//!    image that is not newer and one with a bad CRC. Then program version 2
//!    with a byte corrupted after its CRC was computed, bypassing the writer,
//!    and reset.
//! 2. Expect the ROM to have rejected version 2 and booted version 1 again,
//!    and `verify_inactive` to report the bad CRC. Install a valid version 2,
//!    then reset.
//! 3. Expect version 2, from bank 0. Restart through the ROM into the older
//!    image.
//! 4. Expect version 1, from bank 1, with a valid newer image inactive: roll
//!    back by erasing its header, then reset.
//! 5. Expect version 1 again. Install version 2, then reset.
//! 6. Expect version 2, from bank 0. Erase the other image's header, so the
//!    next debugger-flashed image boots, and report.
//!
//! The report repeats once a second; read it with `probe-rs attach`.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_time::Timer;
use hal::rom::image::{self, IMAGE_HEADER_SIZE, ImageCrc, ImageError, ImageHeader, ImageWriter, Slots};
use hal::rom::{self, DualImage, Flash, PAGE_SIZE, SECTOR_SIZE};
use panic_probe as _;

/// Test progress, one page per stage, in bank 1 above the 768 KB slot.
const STATE: u32 = 0x1F_A000;
const MAGIC: u32 = 0x4455_414c;
const STAGES: usize = 7;

unsafe extern "C" {
    static __sidata: u8;
    static __sdata: u8;
    static __edata: u8;
}

/// Length of the running image: everything up to the end of `.data`'s load
/// image.
fn image_len() -> u32 {
    let (sidata, sdata, edata) = (
        &raw const __sidata as u32,
        &raw const __sdata as u32,
        &raw const __edata as u32,
    );
    (sidata + (edata - sdata)).next_multiple_of(4)
}

/// Read flash as the CPU sees it. Volatile, since the image starts at 0.
fn read(addr: u32, out: &mut [u8]) {
    for (i, b) in out.iter_mut().enumerate() {
        // SAFETY: callers pass ranges inside the internal flash.
        *b = unsafe { core::ptr::read_volatile((addr as usize + i) as *const u8) };
    }
}

fn word(addr: u32) -> u32 {
    let mut b = [0; 4];
    read(addr, &mut b);
    u32::from_le_bytes(b)
}

#[derive(Clone, Copy, defmt::Format)]
struct Record {
    stage: u32,
    bank: u8,
    version: u16,
    ok: bool,
}

fn records() -> ([Option<Record>; STAGES], Option<u32>) {
    let mut out = [None; STAGES];
    let mut last = None;
    for (i, r) in out.iter_mut().enumerate() {
        let w = |n: u32| word(STATE + (i * PAGE_SIZE) as u32 + 4 * n);
        if w(0) == MAGIC {
            *r = Some(Record {
                stage: w(1),
                bank: w(2) as u8,
                version: w(3) as u16,
                ok: w(4) == 1,
            });
            last = Some(i as u32);
        }
    }
    (out, last)
}

fn record(flash: &mut Flash, r: Record) {
    let mut page = [0xffu8; PAGE_SIZE];
    for (n, w) in [MAGIC, r.stage, r.bank as u32, r.version as u32, r.ok as u32]
        .iter()
        .enumerate()
    {
        page[4 * n..4 * n + 4].copy_from_slice(&w.to_le_bytes());
    }
    flash.program(STATE + r.stage * PAGE_SIZE as u32, &page).unwrap();
}

/// The running image's first page, with a CRC XIP header for `version`.
fn stamped_first_page(version: u16) -> [u8; PAGE_SIZE] {
    let len = image_len();
    let mut first = [0u8; PAGE_SIZE];
    read(0, &mut first);
    let mut header = ImageHeader::crc_xip(len, version);
    header.write((&mut first[..IMAGE_HEADER_SIZE]).try_into().unwrap());
    let mut crc = ImageCrc::new();
    crc.update(&first);
    let mut page = [0u8; PAGE_SIZE];
    for offset in (PAGE_SIZE as u32..len).step_by(PAGE_SIZE) {
        let n = (len - offset).min(PAGE_SIZE as u32) as usize;
        read(offset, &mut page[..n]);
        crc.update(&page[..n]);
    }
    header.crc = crc.finish();
    header.write((&mut first[..IMAGE_HEADER_SIZE]).try_into().unwrap());
    first
}

/// Each page of the running image after the first, as a stamped copy has
/// it, with one byte flipped in the middle page if `corrupt`.
fn for_each_page(corrupt: bool, mut f: impl FnMut(u32, &[u8])) {
    let len = image_len();
    let flip = (len / 2) & !(PAGE_SIZE as u32 - 1);
    let mut page = [0u8; PAGE_SIZE];
    for offset in (PAGE_SIZE as u32..len).step_by(PAGE_SIZE) {
        let n = (len - offset).min(PAGE_SIZE as u32) as usize;
        read(offset, &mut page[..n]);
        if corrupt && offset == flip {
            page[5] ^= 0x01;
        }
        f(offset, &page[..n]);
    }
}

/// Write a stamped copy of the running image through an [`ImageWriter`].
fn install(flash: &mut Flash, slots: Slots, version: u16, corrupt: bool) -> Result<ImageHeader, ImageError> {
    let mut writer = ImageWriter::new(flash, slots)?;
    writer.write(&stamped_first_page(version))?;
    let mut result = Ok(());
    for_each_page(corrupt, |_, page| {
        if result.is_ok() {
            result = writer.write(page);
        }
    });
    result?;
    let r = writer.finish();
    defmt::info!("install version {}: {}", version, r);
    r
}

/// Program a stamped copy with a corrupted byte directly, as if the slot
/// were damaged after an install.
fn install_corrupted(flash: &mut Flash, slots: Slots, version: u16) {
    let len = image_len();
    flash
        .erase(slots.inactive, len.next_multiple_of(SECTOR_SIZE as u32))
        .unwrap();
    for_each_page(true, |offset, page| {
        flash.program(slots.inactive + offset, page).unwrap();
    });
    flash.program(slots.inactive, &stamped_first_page(version)).unwrap();
    defmt::info!("programmed a corrupted version {}", version);
}

fn reset() -> ! {
    defmt::info!("resetting");
    cortex_m::peripheral::SCB::sys_reset()
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = hal::config::Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let _p = hal::init(config);
    let api = rom::get();
    let mut flash = api.flash().unwrap();
    let slots = {
        let mut efuse = api.efuse().unwrap();
        Slots::read(&mut flash, &mut efuse).unwrap()
    };
    let Some(slots) = slots else {
        defmt::panic!("dual image boot is not configured; run cmpa_dual_image");
    };

    let running = image::running_header();
    let bank = image::active_bank();
    defmt::info!(
        "running {} from bank {}, {} bytes; {}; inactive {}",
        running,
        bank,
        image_len(),
        slots,
        slots.inactive_header()
    );

    let (_, last) = records();
    let stage = match (running.version(), last) {
        (0, _) => 0,
        (_, Some(s)) if s + 1 < STAGES as u32 => s + 1,
        _ => STAGES as u32,
    };
    if stage == 0 {
        flash.erase(STATE, SECTOR_SIZE as u32).unwrap();
    }

    // Each stage's expected bank and version.
    const EXPECTED: [(u8, u16); STAGES] = [(0, 0), (1, 1), (1, 1), (0, 2), (1, 1), (1, 1), (0, 2)];
    let mut ok = match EXPECTED.get(stage as usize) {
        Some(&(b, v)) => bank == b && running.version() == v,
        None => true,
    };

    let mut check = |good: bool, what: &str| {
        if good {
            defmt::info!("PASS {=str}", what);
        } else {
            defmt::error!("FAIL {=str}", what);
        }
        ok &= good;
    };
    let next: Option<fn(&mut Flash, Slots) -> !> = match stage {
        0 => {
            check(install(&mut flash, slots, 1, false).is_ok(), "install version 1");
            Some(|_, _| reset())
        }
        1 => {
            let r = install(&mut flash, slots, 1, false);
            check(
                r == Err(ImageError::NotNewer { running: 1, new: 1 }),
                "writer refuses an image that is not newer",
            );
            let r = install(&mut flash, slots, 2, true);
            check(
                matches!(r, Err(ImageError::Crc { .. })),
                "writer refuses an image with a bad CRC",
            );
            install_corrupted(&mut flash, slots, 2);
            Some(|_, _| reset())
        }
        2 => {
            let r = slots.verify_inactive();
            defmt::info!("verify_inactive: {}", r);
            check(
                matches!(r, Err(ImageError::Crc { .. })),
                "verify_inactive reports the corrupted image",
            );
            check(install(&mut flash, slots, 2, false).is_ok(), "install version 2");
            Some(|_, _| reset())
        }
        3 => Some(|_, _| {
            defmt::info!("booting the older image");
            rom::get().boot_image(DualImage::Older)
        }),
        4 => {
            let inactive = slots.verify_inactive();
            check(
                matches!(inactive, Ok(h) if h.version() > running.version()),
                "a valid newer image is inactive",
            );
            slots.erase_inactive_header(&mut flash).unwrap();
            check(
                slots.inactive_header().image_type == 0xffff_ffff,
                "its header is erased",
            );
            Some(|_, _| reset())
        }
        5 => {
            check(install(&mut flash, slots, 2, false).is_ok(), "install version 2");
            Some(|_, _| reset())
        }
        6 => {
            slots.erase_inactive_header(&mut flash).unwrap();
            defmt::info!("erased the other image's header");
            None
        }
        _ => None,
    };
    if (stage as usize) < STAGES {
        let version = running.version();
        record(
            &mut flash,
            Record {
                stage,
                bank,
                version,
                ok,
            },
        );
    }
    if let Some(next) = next {
        next(&mut flash, slots);
    }

    loop {
        let (recs, _) = records();
        let mut pass = 0;
        for r in recs.iter().flatten() {
            defmt::info!("stage {}: {}", r.stage, r);
            pass += r.ok as u32;
        }
        defmt::info!("DONE pass={} of {}", pass, STAGES);
        Timer::after_secs(1).await;
    }
}
