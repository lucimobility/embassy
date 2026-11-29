//! Internal-flash dual image boot (RM 15.3.1.1).
//!
//! With a nonzero `FLASH_REMAP_SIZE` in the CMPA (or eFuse 25), internal flash
//! holds two image slots of `(FLASH_REMAP_SIZE + 1) x 32 KB`, one at the start
//! of each flash bank. At reset the boot ROM boots the image with the higher
//! version, and the other one if that image fails its checks. When it boots
//! the image in bank 1, it swaps the two slots in the address map
//! ([`active_bank`] reports which is running). Both images are linked at
//! address 0; the running image is always at 0, and the other slot is always
//! at the start of bank 1 ([`Slots::inactive`]), for CPU reads and for the
//! [`Flash`] driver alike.
//!
//! The ROM reads an image header from reserved Cortex-M33 vector table
//! entries (RM Table 228):
//!
//! - `0x20`: the image length in bytes;
//! - `0x24`: the image type, with the image version in bits 31:16 when bit 10
//!   is set;
//! - `0x28`: for a CRC image, its CRC-32/MPEG-2, computed over the first
//!   `length` bytes of the image without these four bytes ([`ImageCrc`]).
//!
//! Without secure boot, the ROM checks a CRC image's CRC, stack pointer and
//! entry point before booting it. An image without a version has version 0.
//!
//! [`ImageWriter`] writes an update into the inactive slot and checks it as
//! the ROM will; it programs the header page last, so an interrupted update
//! never looks bootable. The update boots at the next reset. The ROM does not
//! know whether a booted image works: if it does not, it can restart into the
//! previous image with [`RomApi::boot_image`](super::RomApi::boot_image), and
//! that image, finding a newer image in the inactive slot at startup, can
//! remove it with [`Slots::erase_inactive_header`]. Otherwise the ROM keeps
//! booting the newer image.
//!
//! The ROM prefers a versioned image in either slot over an image without a
//! version, such as one a debugger programs at address 0. Erase the other
//! slot's header before going back to debugger-programmed images.

use super::{Efuse, Flash, PAGE_SIZE, RomError, SECTOR_SIZE};
use crate::pac;

/// Offset of the image length.
pub const IMAGE_LENGTH_OFFSET: usize = 0x20;
/// Offset of the image type and version.
pub const IMAGE_TYPE_OFFSET: usize = 0x24;
/// Offset of a CRC image's CRC.
pub const IMAGE_CRC_OFFSET: usize = 0x28;
/// Bytes of the image needed to read its header.
pub const IMAGE_HEADER_SIZE: usize = 0x2c;

/// `imageType[7:0]` for a plain XIP image with a CRC.
pub const IMAGE_TYPE_CRC_XIP: u8 = 0x05;
/// `imageType[10]`: the version is in `imageType[31:16]`.
const VERSION_INCLUDED: u32 = 1 << 10;

/// A boot image header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ImageHeader {
    /// Image length in bytes.
    pub length: u32,
    /// The `imageType` word: type, flags and version.
    pub image_type: u32,
    /// The word at `0x28`: the CRC of a CRC image.
    pub crc: u32,
}

impl ImageHeader {
    /// A CRC XIP image header with `version`. [`ImageCrc`] computes `crc`.
    pub const fn crc_xip(length: u32, version: u16) -> Self {
        Self {
            length,
            image_type: IMAGE_TYPE_CRC_XIP as u32 | VERSION_INCLUDED | (version as u32) << 16,
            crc: 0,
        }
    }

    /// Read the header from the start of an image.
    pub fn parse(image: &[u8; IMAGE_HEADER_SIZE]) -> Self {
        let word = |offset: usize| u32::from_le_bytes(image[offset..offset + 4].try_into().unwrap());
        Self {
            length: word(IMAGE_LENGTH_OFFSET),
            image_type: word(IMAGE_TYPE_OFFSET),
            crc: word(IMAGE_CRC_OFFSET),
        }
    }

    /// Write the header into the start of an image.
    pub fn write(&self, image: &mut [u8; IMAGE_HEADER_SIZE]) {
        image[IMAGE_LENGTH_OFFSET..IMAGE_LENGTH_OFFSET + 4].copy_from_slice(&self.length.to_le_bytes());
        image[IMAGE_TYPE_OFFSET..IMAGE_TYPE_OFFSET + 4].copy_from_slice(&self.image_type.to_le_bytes());
        image[IMAGE_CRC_OFFSET..IMAGE_CRC_OFFSET + 4].copy_from_slice(&self.crc.to_le_bytes());
    }

    /// `imageType[7:0]`.
    pub const fn kind(&self) -> u8 {
        self.image_type as u8
    }

    /// The image version the ROM compares: `imageType[31:16]` if bit 10 is
    /// set, otherwise 0.
    pub const fn version(&self) -> u16 {
        if self.image_type & VERSION_INCLUDED != 0 {
            (self.image_type >> 16) as u16
        } else {
            0
        }
    }

    /// Whether this is a CRC image (types 2 and 5).
    pub const fn is_crc_image(&self) -> bool {
        matches!(self.kind(), 0x02 | 0x05)
    }
}

const fn crc_table() -> [u32; 256] {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u32) << 24;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000_0000 != 0 {
                (crc << 1) ^ 0x04c1_1db7
            } else {
                crc << 1
            };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

static CRC_TABLE: [u32; 256] = crc_table();

/// The CRC the ROM checks: CRC-32/MPEG-2 over an image's bytes in order,
/// skipping the CRC field at [`IMAGE_CRC_OFFSET`].
///
/// Feed the image from its start with [`ImageCrc::update`], in pieces of any
/// size.
#[derive(Clone, Copy, Debug)]
pub struct ImageCrc {
    crc: u32,
    offset: usize,
}

impl Default for ImageCrc {
    fn default() -> Self {
        Self::new()
    }
}

impl ImageCrc {
    /// Start a CRC at image offset 0.
    pub const fn new() -> Self {
        Self {
            crc: 0xffff_ffff,
            offset: 0,
        }
    }

    /// Add the next bytes of the image.
    pub fn update(&mut self, data: &[u8]) {
        for &b in data {
            if !(IMAGE_CRC_OFFSET..IMAGE_CRC_OFFSET + 4).contains(&self.offset) {
                self.crc = (self.crc << 8) ^ CRC_TABLE[((self.crc >> 24) as u8 ^ b) as usize];
            }
            self.offset += 1;
        }
    }

    /// The CRC of the bytes added so far.
    pub const fn finish(&self) -> u32 {
        self.crc
    }
}

/// `BOOT_CFG[31:16]` of a valid CMPA.
const CMPA_HEADER_MARKER: u32 = 0x5963;
/// The eFuse word holding `FLASH_REMAP_SIZE[4:0]`, which overrides the CMPA.
const EFUSE_FLASH_REMAP_SIZE: u32 = 25;
/// `NPX REMAP[LIM]`: nonzero while bank 1's image is running.
const REMAP_LIM_MASK: u32 = 0x1f << 16;

/// The flash bank whose image is running: 0 or 1.
pub fn active_bank() -> u8 {
    (pac::FMC0.remap().read().0 & REMAP_LIM_MASK != 0) as u8
}

/// Read flash through the CPU's view of it. Volatile, since the image starts
/// at address 0.
fn read_mapped(addr: u32, out: &mut [u8]) {
    for (i, b) in out.iter_mut().enumerate() {
        // SAFETY: callers pass ranges inside the internal flash.
        *b = unsafe { core::ptr::read_volatile((addr as usize + i) as *const u8) };
    }
}

fn header_at(addr: u32) -> ImageHeader {
    let mut b = [0u8; IMAGE_HEADER_SIZE];
    read_mapped(addr, &mut b);
    ImageHeader::parse(&b)
}

/// The running image's header.
pub fn running_header() -> ImageHeader {
    header_at(0)
}

/// An error checking or writing a dual-boot image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ImageError {
    /// A flash driver error.
    Rom(RomError),
    /// The image does not fit in a slot.
    TooLarge,
    /// Fewer bytes were written than the header's length.
    Truncated,
    /// The image is not a CRC image.
    NotCrcImage,
    /// The stack pointer or entry point is not a RAM or slot address.
    InvalidVectors,
    /// The CRC does not match the header.
    Crc {
        /// The CRC in the header.
        expected: u32,
        /// The CRC of the image.
        computed: u32,
    },
    /// The image's version is not higher than the running image's, so the
    /// ROM would keep booting the running image.
    NotNewer {
        /// The running image's version.
        running: u16,
        /// The new image's version.
        new: u16,
    },
}

impl From<RomError> for ImageError {
    fn from(e: RomError) -> Self {
        Self::Rom(e)
    }
}

/// The dual image slot layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Slots {
    /// Slot size in bytes.
    pub size: u32,
    /// Address of the inactive slot: the start of flash bank 1.
    pub inactive: u32,
}

impl Slots {
    /// The slot layout from eFuse 25 or, if that is zero, the CMPA. `None`
    /// if dual image boot is not configured.
    ///
    /// The ROM's flash driver reports the program flash as one block; the
    /// second slot starts at its second half, the start of flash bank 1.
    pub fn read(flash: &mut Flash, efuse: &mut Efuse) -> Result<Option<Self>, RomError> {
        let mut remap = efuse.read(EFUSE_FLASH_REMAP_SIZE)? & 0x1f;
        if remap == 0 {
            let mut cmpa = [0u8; 8];
            flash.customer_factory_data(0, &mut cmpa)?;
            let boot_cfg = u32::from_le_bytes(cmpa[..4].try_into().unwrap());
            if boot_cfg >> 16 == CMPA_HEADER_MARKER {
                remap = u32::from_le_bytes(cmpa[4..].try_into().unwrap()) & 0x1f;
            }
        }
        let geometry = flash.geometry();
        let bank = geometry.total_size / 2;
        let size = (remap + 1) * 32 * 1024;
        if remap == 0 || size > bank {
            return Ok(None);
        }
        Ok(Some(Self {
            size,
            inactive: geometry.base + bank,
        }))
    }

    /// The inactive slot's header.
    pub fn inactive_header(&self) -> ImageHeader {
        header_at(self.inactive)
    }

    /// Check the inactive slot's image as the ROM will: a CRC image that fits
    /// the slot, with RAM and slot addresses for its stack pointer and entry
    /// point, and a matching CRC.
    pub fn verify_inactive(&self) -> Result<ImageHeader, ImageError> {
        let mut first = [0u8; PAGE_SIZE];
        read_mapped(self.inactive, &mut first);
        let header = ImageHeader::parse(first[..IMAGE_HEADER_SIZE].try_into().unwrap());
        self.check(&first, header)?;
        let mut crc = ImageCrc::new();
        crc.update(&first);
        // SAFETY: the slot is mapped flash, and `check` bounded the length
        // to the slot.
        let rest = unsafe {
            core::slice::from_raw_parts(
                (self.inactive as usize + PAGE_SIZE) as *const u8,
                header.length as usize - PAGE_SIZE,
            )
        };
        crc.update(rest);
        if crc.finish() != header.crc {
            return Err(ImageError::Crc {
                expected: header.crc,
                computed: crc.finish(),
            });
        }
        Ok(header)
    }

    /// Erase the inactive slot's first sector, which holds its header, so
    /// the ROM no longer boots that image.
    pub fn erase_inactive_header(&self, flash: &mut Flash) -> Result<(), RomError> {
        flash.erase(self.inactive, SECTOR_SIZE as u32)
    }

    /// The checks the ROM makes on a header and the image's first page,
    /// other than the CRC.
    fn check(&self, first: &[u8; PAGE_SIZE], header: ImageHeader) -> Result<(), ImageError> {
        if !header.is_crc_image() {
            return Err(ImageError::NotCrcImage);
        }
        if header.length > self.size {
            return Err(ImageError::TooLarge);
        }
        if (header.length as usize) < PAGE_SIZE {
            return Err(ImageError::Truncated);
        }
        let word = |offset: usize| u32::from_le_bytes(first[offset..offset + 4].try_into().unwrap());
        let (sp, pc) = (word(0), word(4));
        // Internal SRAM, through its non-secure or secure alias.
        let sp_ok = matches!(sp & !0x1000_0000, 0x2000_0000..=0x200f_ffff);
        let pc_ok = (pc & !0x1000_0001) < header.length;
        if !sp_ok || !pc_ok {
            return Err(ImageError::InvalidVectors);
        }
        Ok(())
    }
}

/// Writes an image into the inactive slot, in order from its start.
///
/// The writer erases each sector as it reaches it, and holds back the first
/// page, which holds the header, until [`ImageWriter::finish`] has checked
/// the image. Creating a writer erases the inactive slot's first sector, so
/// the image there no longer boots.
pub struct ImageWriter<'a> {
    flash: &'a mut Flash,
    slots: Slots,
    first: [u8; PAGE_SIZE],
    page: [u8; PAGE_SIZE],
    /// Bytes written so far.
    len: u32,
    /// End of the erased part of the slot.
    erased: u32,
}

impl<'a> ImageWriter<'a> {
    /// Start writing an image into `slots`' inactive slot.
    pub fn new(flash: &'a mut Flash, slots: Slots) -> Result<Self, ImageError> {
        slots.erase_inactive_header(flash)?;
        Ok(Self {
            flash,
            slots,
            first: [0; PAGE_SIZE],
            page: [0; PAGE_SIZE],
            len: 0,
            erased: SECTOR_SIZE as u32,
        })
    }

    /// Bytes written so far.
    pub fn len(&self) -> u32 {
        self.len
    }

    /// Whether nothing has been written yet.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Write the next bytes of the image.
    pub fn write(&mut self, mut data: &[u8]) -> Result<(), ImageError> {
        if self.len as usize + data.len() > self.slots.size as usize {
            return Err(ImageError::TooLarge);
        }
        while !data.is_empty() {
            let fill = self.len as usize % PAGE_SIZE;
            let n = data.len().min(PAGE_SIZE - fill);
            self.page[fill..fill + n].copy_from_slice(&data[..n]);
            self.len += n as u32;
            data = &data[n..];
            if fill + n == PAGE_SIZE {
                self.program_page(PAGE_SIZE)?;
            }
        }
        Ok(())
    }

    /// Program the buffered page that ends at `self.len`, `n` bytes long.
    fn program_page(&mut self, n: usize) -> Result<(), ImageError> {
        let offset = (self.len - 1) & !(PAGE_SIZE as u32 - 1);
        if offset == 0 {
            self.first[..n].copy_from_slice(&self.page[..n]);
            return Ok(());
        }
        let addr = self.slots.inactive + offset;
        while addr >= self.slots.inactive + self.erased {
            self.flash
                .erase(self.slots.inactive + self.erased, SECTOR_SIZE as u32)?;
            self.erased += SECTOR_SIZE as u32;
        }
        self.flash.program(addr, &self.page[..n])?;
        Ok(())
    }

    /// Finish the image: program the last partial page, check the image as
    /// the ROM will and that its version is higher than the running image's,
    /// then program the header page. The image boots at the next reset.
    pub fn finish(mut self) -> Result<ImageHeader, ImageError> {
        let tail = self.len as usize % PAGE_SIZE;
        if tail != 0 {
            self.program_page(tail)?;
        }
        if (self.len as usize) < PAGE_SIZE {
            return Err(ImageError::Truncated);
        }
        let header = ImageHeader::parse(self.first[..IMAGE_HEADER_SIZE].try_into().unwrap());
        self.slots.check(&self.first, header)?;
        if header.length > self.len {
            return Err(ImageError::Truncated);
        }
        let mut crc = ImageCrc::new();
        crc.update(&self.first);
        // SAFETY: the slot is mapped flash, and the image's bytes past the
        // first page have been programmed.
        let rest = unsafe {
            core::slice::from_raw_parts(
                (self.slots.inactive as usize + PAGE_SIZE) as *const u8,
                header.length as usize - PAGE_SIZE,
            )
        };
        crc.update(rest);
        if crc.finish() != header.crc {
            return Err(ImageError::Crc {
                expected: header.crc,
                computed: crc.finish(),
            });
        }
        let running = running_header().version();
        if header.version() <= running {
            return Err(ImageError::NotNewer {
                running,
                new: header.version(),
            });
        }
        self.flash.program(self.slots.inactive, &self.first)?;
        self.slots.verify_inactive()
    }
}
