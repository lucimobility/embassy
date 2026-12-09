//! FlexSPI0 commands beyond the built-in read, program and erase on the
//! FRDM-MCXN947 W25Q64 (U8), with the DMA driver:
//!
//! - the pad pulls: pull-ups on DATA2 (`~WP`, P3_10) and DATA3 (`~HOLD`,
//!   P3_11) only;
//! - JEDEC ID (9Fh) and the SFDP signature (5Ah, 8 dummy cycles) read by
//!   custom sequences;
//! - status register 3 (15h): its output drive strength (DRV1:0) changed and
//!   restored by volatile writes (50h, then 11h with one data byte). This
//!   part's QE bit is fixed at 1, so status register 2 is not written;
//! - a single-line read (03h), installed over the quad read sequence,
//!   matches the quad read, and the quad read works again once restored;
//! - page programs at an unaligned address and length, through the IP FIFO
//!   and through DMA;
//! - a 64 KiB block erase (D8h) that clears pages at both ends of its block
//!   and leaves the next block alone;
//! - invalid sequence indices and data lengths are rejected.
//!
//! It uses blocks 62 and 63 (0x3E0000 to 0x3FFFFF) of the external flash.

#![no_std]
#![no_main]

use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use embassy_mcxa::flexspi::lookup::opcodes::sdr::{CMD, DUMMY, RADDR, READ, WRITE};
use embassy_mcxa::flexspi::lookup::{Command, Instr, Pads, Sequence, SequenceBuilder};
use embassy_mcxa::flexspi::{CommandData, FlashConfig, Flexspi, IoError, NorFlash, PadPulls};
use embassy_mcxa::{bind_interrupts, peripherals};
use embassy_time::Timer;
use hal::config::Config;
use hal::flexspi::{self, ClockConfig as FlexspiClockConfig};
use panic_probe as _;

#[path = "../flexspi_common.rs"]
mod flexspi_common;

use flexspi_common::{FLASH_CONFIG, FLASH_PAGE_SIZE, check_erased, check_pattern, fill_pattern};

bind_interrupts!(struct Irqs {
    FLEXSPI0 => flexspi::InterruptHandler<peripherals::FLEXSPI0>;
});

const SEQ_JEDEC_ID: u8 = 6;
const SEQ_SFDP: u8 = 7;
const SEQ_READ_SR3: u8 = 10;
const SEQ_WRITE_SR3: u8 = 12;
const SEQ_VOLATILE_WE: u8 = 13;
const SEQ_BLOCK_ERASE: u8 = 2;

const BLOCK: u32 = 0x3E_0000;
const BLOCK_SIZE: u32 = 0x1_0000;
/// `SR3[DRV1:DRV0]`.
const SR3_DRV: u8 = 0b11 << 5;

const fn seq1(opcode: u8) -> Sequence {
    SequenceBuilder::new().instr(Instr::new(CMD, Pads::One, opcode)).build()
}

const fn seq2(opcode: u8, second: Instr) -> Sequence {
    SequenceBuilder::new()
        .instr(Instr::new(CMD, Pads::One, opcode))
        .instr(second)
        .build()
}

const QUAD_READ: Sequence = FLASH_CONFIG.lookup_table.sequence(Command::Read);
const SINGLE_READ: Sequence = SequenceBuilder::new()
    .instr(Instr::new(CMD, Pads::One, 0x03))
    .instr(Instr::new(RADDR, Pads::One, 24))
    .instr(Instr::new(READ, Pads::One, 0))
    .build();

const CONFIG: FlashConfig = FlashConfig {
    lookup_table: FLASH_CONFIG
        .lookup_table
        .custom_command(SEQ_JEDEC_ID, seq2(0x9F, Instr::new(READ, Pads::One, 0)))
        .custom_command(
            SEQ_SFDP,
            SequenceBuilder::new()
                .instr(Instr::new(CMD, Pads::One, 0x5A))
                .instr(Instr::new(RADDR, Pads::One, 24))
                .instr(Instr::new(DUMMY, Pads::One, 8))
                .instr(Instr::new(READ, Pads::One, 0))
                .build(),
        )
        .custom_command(SEQ_READ_SR3, seq2(0x15, Instr::new(READ, Pads::One, 0)))
        .custom_command(SEQ_WRITE_SR3, seq2(0x11, Instr::new(WRITE, Pads::One, 0)))
        .custom_command(SEQ_VOLATILE_WE, seq1(0x50))
        .custom_command(SEQ_BLOCK_ERASE, seq2(0xD8, Instr::new(RADDR, Pads::One, 24))),
    pad_pulls: PadPulls::WP_HOLD_UP,
    ..FLASH_CONFIG
};

static mut PASS: u32 = 0;
static mut FAIL: u32 = 0;

fn check(name: &str, ok: bool) {
    if ok {
        unsafe { PASS += 1 };
        info!("PASS {}", name);
    } else {
        unsafe { FAIL += 1 };
        defmt::error!("FAIL {}", name);
    }
}

/// `PCR[PE]` and `PCR[PS]` of a PORT3 pin: (pull enabled, pull-up).
fn pull(pin: usize) -> (bool, bool) {
    // PCRn at offset 0x80 + 4n.
    let pcr = unsafe { (hal::pac::PORT3.as_ptr() as *const u32).add(0x20 + pin).read_volatile() };
    (pcr & 0b10 != 0, pcr & 0b01 != 0)
}

async fn read_sr3(flash: &mut NorFlash<'_, flexspi::Async>) -> u8 {
    let mut sr3 = [0u8; 1];
    unwrap!(flash.command_async(SEQ_READ_SR3, 0, CommandData::Read(&mut sr3)).await);
    sr3[0]
}

async fn write_sr3_volatile(flash: &mut NorFlash<'_, flexspi::Async>, value: u8) {
    unwrap!(flash.command_async(SEQ_VOLATILE_WE, 0, CommandData::None).await);
    unwrap!(
        flash
            .command_async(SEQ_WRITE_SR3, 0, CommandData::Write(&[value]))
            .await
    );
    unwrap!(flash.wait_ready_async().await);
}

async fn program(flash: &mut NorFlash<'_, flexspi::Async>, address: u32) {
    let mut page = [0u8; FLASH_PAGE_SIZE];
    fill_pattern(address, &mut page);
    unwrap!(flash.page_program_async(address, &page).await);
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    config.clock_cfg.main_clock = hal::clocks::config::MainClock::Pll0At150m;
    let p = hal::init(config);

    let mut flash = NorFlash::new(unwrap!(Flexspi::new_with_dma(
        p.FLEXSPI0,
        p.P3_0,
        p.P3_7,
        p.P3_6,
        p.P3_8,
        p.P3_9,
        p.P3_10,
        p.P3_11,
        p.DMA0_CH0,
        p.DMA0_CH1,
        Irqs,
        FlexspiClockConfig::default(),
        CONFIG,
    )));

    check(
        "pull-ups on DATA2 and DATA3 only",
        pull(10) == (true, true) && pull(11) == (true, true) && !pull(8).0 && !pull(9).0 && !pull(0).0,
    );

    let mut id = [0u8; 3];
    unwrap!(flash.command_async(SEQ_JEDEC_ID, 0, CommandData::Read(&mut id)).await);
    info!("JEDEC ID {=[u8]:02x}", id);
    check("JEDEC ID is a Winbond 64 Mbit part", id[0] == 0xEF && id[2] == 0x17);

    let mut sfdp = [0u8; 8];
    unwrap!(flash.command_async(SEQ_SFDP, 0, CommandData::Read(&mut sfdp)).await);
    check("SFDP signature", &sfdp[..4] == b"SFDP");

    // Reference data through the quad read.
    let mut quad = [0u8; 128];
    unwrap!(flash.read_async(0x1000, &mut quad).await);

    let sr3 = read_sr3(&mut flash).await;
    info!("SR3 {=u8:02x}", sr3);
    let changed = sr3 ^ (1 << 5);
    write_sr3_volatile(&mut flash, changed).await;
    let sr3_changed = read_sr3(&mut flash).await;
    write_sr3_volatile(&mut flash, sr3).await;
    let sr3_restored = read_sr3(&mut flash).await;
    check(
        "volatile status write changes the drive strength",
        sr3_changed & SR3_DRV == changed & SR3_DRV,
    );
    check("volatile status write restores it", sr3_restored == sr3);

    unwrap!(flash.set_sequence(Command::Read as u8, SINGLE_READ));
    let mut single = [0u8; 128];
    unwrap!(flash.read_async(0x1000, &mut single).await);
    unwrap!(flash.set_sequence(Command::Read as u8, QUAD_READ));
    let mut quad2 = [0u8; 128];
    unwrap!(flash.read_async(0x1000, &mut quad2).await);
    check("single-line read sequence matches the quad read", single == quad);
    check("quad read restored", quad2 == quad);

    // Page programs at any alignment: 5 bytes through the IP FIFO, 16 bytes
    // through DMA, each starting 3 bytes into an erased area, leave the bytes
    // around them erased.
    unwrap!(flash.erase_sector_async(BLOCK).await);
    let mut unaligned_ok = true;
    for (offset, len) in [(3u32, 5usize), (0x103, 16)] {
        let address = BLOCK + offset;
        let mut data = [0u8; 16];
        fill_pattern(address, &mut data[..len]);
        unwrap!(flash.page_program_async(address, &data[..len]).await);
        let mut back = [0u8; 32];
        unwrap!(flash.read_async(address - 3, &mut back[..len + 6]).await);
        let ok = back[..3] == [0xFF; 3] && back[3..3 + len] == data[..len] && back[3 + len..len + 6] == [0xFF; 3];
        if !ok {
            defmt::warn!("{} bytes at {=u32:x}: {=[u8]:02x}", len, address, &back[..len + 6]);
        }
        unaligned_ok &= ok;
    }
    check("unaligned page programs write exactly their bytes", unaligned_ok);

    // Block erase.
    let next = BLOCK + BLOCK_SIZE;
    let last_page = next - FLASH_PAGE_SIZE as u32;
    unwrap!(flash.erase_sector_async(BLOCK).await);
    unwrap!(flash.erase_sector_async(last_page & !0xFFF).await);
    unwrap!(flash.erase_sector_async(next).await);
    program(&mut flash, BLOCK).await;
    program(&mut flash, last_page).await;
    program(&mut flash, next).await;
    unwrap!(flash.write_enable_async().await);
    unwrap!(flash.command_async(SEQ_BLOCK_ERASE, BLOCK, CommandData::None).await);
    unwrap!(flash.wait_ready_async().await);
    let mut page = [0u8; FLASH_PAGE_SIZE];
    unwrap!(flash.read_async(BLOCK, &mut page).await);
    let first_erased = check_erased(BLOCK, &page).is_none();
    unwrap!(flash.read_async(last_page, &mut page).await);
    let last_erased = check_erased(last_page, &page).is_none();
    unwrap!(flash.read_async(next, &mut page).await);
    let next_intact = check_pattern(next, &page).is_none();
    check("block erase clears both ends of its block", first_erased && last_erased);
    check("block erase leaves the next block", next_intact);
    unwrap!(flash.erase_sector_async(next).await);

    let mut big = [0u8; 129];
    check(
        "sequence 16 rejected",
        flash.command_async(16, 0, CommandData::None).await == Err(IoError::InvalidSequence),
    );
    check(
        "129-byte read rejected",
        flash.command_async(SEQ_JEDEC_ID, 0, CommandData::Read(&mut big)).await == Err(IoError::InvalidTransferLength),
    );
    check(
        "empty write rejected",
        flash.command_async(SEQ_WRITE_SR3, 0, CommandData::Write(&[])).await == Err(IoError::InvalidTransferLength),
    );

    info!("DONE pass={} fail={}", unsafe { PASS }, unsafe { FAIL });
    loop {
        Timer::after_secs(1).await;
    }
}
