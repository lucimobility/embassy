//! CRC0 on the FRDM-MCXN947 against the `crc` crate's software CRCs.
//!
//! Each algorithm runs over byte, half-word and word input (the hardware
//! takes 8-, 16- and 32-bit writes to `DATA`), and over a 1 KiB block. The
//! hardware takes the bytes of a half-word or word least significant first,
//! so a slice of either gives the CRC of its bytes in memory order.

#![no_std]
#![no_main]

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_mcxa as hal;
use hal::crc::Crc;
use panic_probe as _;

const CCITT_FALSE: crc::Algorithm<u16> = crc::Algorithm {
    width: 16,
    poly: 0x1021,
    init: 0xffff,
    refin: false,
    refout: false,
    xorout: 0,
    check: 0x29b1,
    residue: 0x0000,
};

fn check(ok: bool, what: &str, pass: &mut u32, fail: &mut u32) {
    if ok {
        *pass += 1;
        defmt::info!("PASS {}", what);
    } else {
        *fail += 1;
        defmt::error!("FAIL {}", what);
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = hal::init(hal::config::Config::default());
    let (mut pass, mut fail) = (0, 0);

    let mut block = [0u8; 1024];
    let mut x = 0x1234_5678u32;
    for b in block.iter_mut() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *b = x as u8;
    }
    let bytes = [0x00u8, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
    let halves = [0x1100u16, 0x3322, 0x5544, 0x7766];
    let words = [0x3322_1100u32, 0x7766_5544];

    macro_rules! case16 {
        ($name:literal, $new:ident, $alg:expr) => {{
            let sw = crc::Crc::<u16>::new($alg);
            let want = sw.checksum(&bytes);
            let mut ok = true;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&bytes);
            ok &= crc.finalize() == want;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&halves);
            ok &= crc.finalize() == want;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&words);
            ok &= crc.finalize() == want;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&block);
            let got = crc.finalize();
            ok &= got == sw.checksum(&block);
            defmt::info!("{}: 1 KiB {:04x}", $name, got);
            check(ok, $name, &mut pass, &mut fail);
        }};
    }
    macro_rules! case32 {
        ($name:literal, $new:ident, $alg:expr) => {{
            let sw = crc::Crc::<u32>::new($alg);
            let want = sw.checksum(&bytes);
            let mut ok = true;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&bytes);
            ok &= crc.finalize() == want;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&halves);
            ok &= crc.finalize() == want;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&words);
            ok &= crc.finalize() == want;
            let mut crc = Crc::$new(p.CRC0.reborrow());
            crc.feed(&block);
            let got = crc.finalize();
            ok &= got == sw.checksum(&block);
            defmt::info!("{}: 1 KiB {:08x}", $name, got);
            check(ok, $name, &mut pass, &mut fail);
        }};
    }

    case16!("CRC-16/CCITT-FALSE", new_ccitt_false, &CCITT_FALSE);
    case16!("CRC-16/MAXIM-DOW", new_maxim, &crc::CRC_16_MAXIM_DOW);
    case16!("CRC-16/KERMIT", new_kermit, &crc::CRC_16_KERMIT);
    case16!("CRC-16/MODBUS", new_modbus, &crc::CRC_16_MODBUS);
    case32!("CRC-32/ISO-HDLC", new_iso_hdlc, &crc::CRC_32_ISO_HDLC);
    case32!("CRC-32/BZIP2", new_bzip2, &crc::CRC_32_BZIP2);
    case32!("CRC-32/ISCSI (CRC-32C)", new_c, &crc::CRC_32_ISCSI);
    case32!("CRC-32/MPEG-2", new_mpeg2, &crc::CRC_32_MPEG_2);

    defmt::info!("DONE pass={} fail={}", pass, fail);
}
