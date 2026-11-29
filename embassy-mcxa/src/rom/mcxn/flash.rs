//! ROM internal flash driver (RM 13.2.2).
//!
//! Addresses are flash offsets from the block base at `0x0000_0000`. Erase
//! works on whole sectors. A program must start on a page boundary but may
//! have any length; the rest of its last page stays erased. Other starts are
//! refused with [`RomError::AlignmentError`]. Programming needs erased flash:
//! a page must not be programmed twice between erases (RM 8.3.1.4), which the
//! ROM does not check. The [`NorFlash`] implementation writes whole pages.

use core::sync::atomic::{AtomicBool, Ordering};

use embedded_storage::nor_flash::{ErrorType, NorFlash, ReadNorFlash};

use super::{RomError, StandardVersion, Status};
use crate::pac;

/// Erase granularity in bytes.
pub const SECTOR_SIZE: usize = 0x2000;
/// Page size in bytes: programs start on a page boundary, and each page is
/// programmed at most once per erase.
pub const PAGE_SIZE: usize = 128;

/// Size of the customer factory area (CMPA) page in bytes.
pub const CMPA_PAGE_SIZE: usize = 512;

/// The ROM's erase key, `FOUR_CHAR_CODE('l', 'f', 'e', 'k')` in `fsl_flash.h`.
const ERASE_KEY: u32 = u32::from_le_bytes(*b"lfek");

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FfrConfig {
    ffr_block_base: u32,
    ffr_total_size: u32,
    ffr_page_size: u32,
    sector_size: u32,
    cfpa_page_version: u32,
    cfpa_page_offset: u32,
}

/// `flash_config_t`, the driver state the ROM keeps between calls.
#[repr(C)]
#[derive(Clone, Copy)]
struct FlashConfig {
    pflash_block_base: u32,
    pflash_total_size: u32,
    pflash_block_count: u32,
    pflash_page_size: u32,
    pflash_sector_size: u32,
    ffr: FfrConfig,
    mode_config: [u32; 5],
    nboot_ctx: *mut u32,
    use_ahb_read: bool,
}

const _: () = assert!(core::mem::size_of::<FlashConfig>() == 72);

impl Default for FlashConfig {
    fn default() -> Self {
        Self {
            pflash_block_base: 0,
            pflash_total_size: 0,
            pflash_block_count: 0,
            pflash_page_size: 0,
            pflash_sector_size: 0,
            ffr: FfrConfig::default(),
            mode_config: [0; 5],
            nboot_ctx: core::ptr::null_mut(),
            use_ahb_read: false,
        }
    }
}

type Cfg = *mut FlashConfig;

/// `flash_driver_interface_t` (RM 13.2.2).
#[repr(C)]
pub(super) struct FlashVtable {
    version: StandardVersion,
    flash_init: unsafe extern "C" fn(Cfg) -> Status,
    flash_erase: unsafe extern "C" fn(Cfg, start: u32, len: u32, key: u32) -> Status,
    flash_program: unsafe extern "C" fn(Cfg, start: u32, src: *const u8, len: u32) -> Status,
    flash_verify_erase: unsafe extern "C" fn(Cfg, start: u32, len: u32) -> Status,
    flash_verify_program: unsafe extern "C" fn(
        Cfg,
        start: u32,
        len: u32,
        expected: *const u8,
        failed_address: *mut u32,
        failed_data: *mut u32,
    ) -> Status,
    flash_get_property: unsafe extern "C" fn(Cfg, property: u32, value: *mut u32) -> Status,
    _reserved0: [u32; 3],
    ffr_init: unsafe extern "C" fn(Cfg) -> Status,
    _ffr_lock: usize,
    ffr_cust_factory_page_write: unsafe extern "C" fn(Cfg, page: *const u8, seal: bool) -> Status,
    ffr_get_uuid: unsafe extern "C" fn(Cfg, uuid: *mut u8) -> Status,
    ffr_get_customer_data: unsafe extern "C" fn(Cfg, dest: *mut u8, offset: u32, len: u32) -> Status,
    _ffr_cust_keystore_write: usize,
    _reserved1: [u32; 2],
    _ffr_infield_page_write: usize,
    ffr_get_customer_infield_data: unsafe extern "C" fn(Cfg, dest: *mut u8, offset: u32, len: u32) -> Status,
    flash_read: unsafe extern "C" fn(Cfg, start: u32, dest: *mut u8, len: u32) -> Status,
    _reserved3: u32,
    _flash_get_cust_keystore: usize,
    _flash_deinit: usize,
}

const _: () = {
    assert!(core::mem::offset_of!(FlashVtable, ffr_init) == 0x28);
    assert!(core::mem::offset_of!(FlashVtable, flash_read) == 0x50);
    assert!(core::mem::size_of::<FlashVtable>() == 0x60);
};

/// A flash property the ROM reports.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FlashProperty {
    PflashSectorSize = 0x00,
    PflashTotalSize = 0x01,
    PflashBlockSize = 0x02,
    PflashBlockCount = 0x03,
    PflashBlockBaseAddr = 0x04,
    PflashPageSize = 0x30,
    PflashSystemFreq = 0x31,
    FfrSectorSize = 0x40,
    FfrTotalSize = 0x41,
    FfrBlockBaseAddr = 0x42,
    FfrPageSize = 0x43,
}

/// Internal flash geometry, as the ROM reports it after initialization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FlashGeometry {
    /// Base address of the first block.
    pub base: u32,
    /// Size of all blocks together, in bytes.
    pub total_size: u32,
    /// Number of blocks.
    pub block_count: u32,
    /// Page size in bytes.
    pub page_size: u32,
    /// Sector (erase unit) size in bytes.
    pub sector_size: u32,
}

/// The ROM internal flash driver. See [`super::RomApi::flash`].
pub struct Flash {
    vtable: &'static FlashVtable,
    config: FlashConfig,
    ffr_ready: bool,
}

static TAKEN: AtomicBool = AtomicBool::new(false);

impl Flash {
    pub(super) fn new(vtable: &'static FlashVtable) -> Result<Self, RomError> {
        if TAKEN
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(RomError::Unavailable);
        }
        let mut flash = Self {
            vtable,
            config: FlashConfig::default(),
            ffr_ready: false,
        };
        // On failure, dropping `flash` releases the claim.
        unsafe { (vtable.flash_init)(&raw mut flash.config) }.ok()?;
        Ok(flash)
    }

    /// The flash driver's version.
    pub fn version(&self) -> StandardVersion {
        self.vtable.version
    }

    /// The program flash geometry.
    pub fn geometry(&self) -> FlashGeometry {
        FlashGeometry {
            base: self.config.pflash_block_base,
            total_size: self.config.pflash_total_size,
            block_count: self.config.pflash_block_count,
            page_size: self.config.pflash_page_size,
            sector_size: self.config.pflash_sector_size,
        }
    }

    /// Erase the sectors covering `start..start + len`. Both must be
    /// sector-aligned.
    pub fn erase(&mut self, start: u32, len: u32) -> Result<(), RomError> {
        let result = unsafe { (self.vtable.flash_erase)(&raw mut self.config, start, len, ERASE_KEY) }.ok();
        clear_caches();
        result
    }

    /// Program `data` at `start`, which must be page-aligned. `data` may have
    /// any length; the rest of its last page stays erased. Every page it
    /// covers must be erased and not programmed since.
    pub fn program(&mut self, start: u32, data: &[u8]) -> Result<(), RomError> {
        let len = u32::try_from(data.len()).map_err(|_| RomError::SizeError)?;
        let result = unsafe { (self.vtable.flash_program)(&raw mut self.config, start, data.as_ptr(), len) }.ok();
        clear_caches();
        result
    }

    /// Check that `start..start + len` is erased.
    pub fn verify_erase(&mut self, start: u32, len: u32) -> Result<(), RomError> {
        unsafe { (self.vtable.flash_verify_erase)(&raw mut self.config, start, len) }.ok()
    }

    /// Check that the flash at `start` holds `expected`. A mismatch returns
    /// [`RomError::VerifyError`] with the first differing address.
    pub fn verify_program(&mut self, start: u32, expected: &[u8]) -> Result<(), RomError> {
        let len = u32::try_from(expected.len()).map_err(|_| RomError::SizeError)?;
        let mut failed_address = 0;
        let mut failed_data = 0;
        unsafe {
            (self.vtable.flash_verify_program)(
                &raw mut self.config,
                start,
                len,
                expected.as_ptr(),
                &raw mut failed_address,
                &raw mut failed_data,
            )
        }
        .ok()
        .map_err(|e| match e {
            RomError::CompareError => RomError::VerifyError(failed_address),
            e => e,
        })
    }

    /// Read flash at `start` into `dest`.
    pub fn read(&mut self, start: u32, dest: &mut [u8]) -> Result<(), RomError> {
        let len = u32::try_from(dest.len()).map_err(|_| RomError::SizeError)?;
        unsafe { (self.vtable.flash_read)(&raw mut self.config, start, dest.as_mut_ptr(), len) }.ok()
    }

    /// Read a flash property.
    pub fn property(&mut self, property: FlashProperty) -> Result<u32, RomError> {
        let mut value = 0;
        unsafe { (self.vtable.flash_get_property)(&raw mut self.config, property as u32, &raw mut value) }.ok()?;
        Ok(value)
    }

    fn ffr(&mut self) -> Result<Cfg, RomError> {
        if !self.ffr_ready {
            unsafe { (self.vtable.ffr_init)(&raw mut self.config) }.ok()?;
            self.ffr_ready = true;
        }
        Ok(&raw mut self.config)
    }

    /// The 16-byte device UUID from the factory (NMPA) area.
    pub fn uuid(&mut self) -> Result<[u8; 16], RomError> {
        let config = self.ffr()?;
        let mut uuid = [0; 16];
        unsafe { (self.vtable.ffr_get_uuid)(config, uuid.as_mut_ptr()) }.ok()?;
        Ok(uuid)
    }

    /// Read the customer factory configuration area (CMPA) from `offset`.
    pub fn customer_factory_data(&mut self, offset: u32, dest: &mut [u8]) -> Result<(), RomError> {
        let len = u32::try_from(dest.len()).map_err(|_| RomError::SizeError)?;
        let config = self.ffr()?;
        unsafe { (self.vtable.ffr_get_customer_data)(config, dest.as_mut_ptr(), offset, len) }.ok()
    }

    /// Erase the customer factory area (CMPA) and program it with `page`,
    /// without sealing it, so it can be written again. The boot ROM reads it
    /// at the next reset.
    ///
    /// # Safety
    ///
    /// The CMPA sets the boot source, secure boot, debug access, ISP entry and
    /// flash protection. A page with the `0x5963` header marker in
    /// `BOOT_CFG[31:16]` takes effect at the next reset, and a wrong field
    /// can keep the device from booting or lock out the debugger. The caller
    /// must supply a complete, valid page for the device, such as one
    /// generated by NXP's SPSDK `pfr export`.
    pub unsafe fn write_customer_factory_page(&mut self, page: &[u8; CMPA_PAGE_SIZE]) -> Result<(), RomError> {
        #[repr(C, align(4))]
        struct Page([u8; CMPA_PAGE_SIZE]);
        let page = Page(*page);
        let config = self.ffr()?;
        let r = unsafe { (self.vtable.ffr_cust_factory_page_write)(config, page.0.as_ptr(), false) }.ok();
        clear_caches();
        r
    }

    /// Read the customer in-field configuration area (CFPA) from `offset`.
    pub fn customer_infield_data(&mut self, offset: u32, dest: &mut [u8]) -> Result<(), RomError> {
        let len = u32::try_from(dest.len()).map_err(|_| RomError::SizeError)?;
        let config = self.ffr()?;
        unsafe { (self.vtable.ffr_get_customer_infield_data)(config, dest.as_mut_ptr(), offset, len) }.ok()
    }
}

impl Drop for Flash {
    fn drop(&mut self) {
        TAKEN.store(false, Ordering::Release);
    }
}

/// Discard flash contents the CPU may hold from before an erase or program:
/// the flash speculation buffers, the flash cache and the LPCAC, as NXP's
/// `flashiap` example does.
pub(super) fn clear_caches() {
    let syscon = pac::SYSCON0;
    let nvm = syscon.nvm_ctrl();
    let v = nvm.read();
    // The speculation buffers are only cleared while multi-bit ECC errors
    // raise bus faults, as in NXP's example.
    if !v.dis_mbecc_err_inst() && !v.dis_mbecc_err_data() {
        if !v.dis_flash_spec() {
            nvm.modify(|w| w.set_dis_flash_spec(true));
            nvm.modify(|w| w.set_dis_flash_spec(false));
        }
        if !nvm.read().dis_data_spec() {
            nvm.modify(|w| w.set_dis_data_spec(true));
            nvm.modify(|w| w.set_dis_data_spec(false));
        }
    }
    if !nvm.read().dis_flash_cache() {
        nvm.modify(|w| w.set_clr_flash_cache(true));
        nvm.modify(|w| w.set_clr_flash_cache(false));
    }
    if !syscon.lpcac_ctrl().read().dis_lpcac() {
        syscon.lpcac_ctrl().modify(|w| w.set_clr_lpcac(true));
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

impl ErrorType for Flash {
    type Error = RomError;
}

impl ReadNorFlash for Flash {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        self.check_range(offset, bytes.len())?;
        Flash::read(self, self.config.pflash_block_base + offset, bytes)
    }

    fn capacity(&self) -> usize {
        self.config.pflash_total_size as usize
    }
}

impl Flash {
    fn check_range(&self, offset: u32, len: usize) -> Result<(), RomError> {
        match (offset as usize).checked_add(len) {
            Some(end) if end <= self.capacity() => Ok(()),
            _ => Err(RomError::AddressError),
        }
    }
}

impl NorFlash for Flash {
    const WRITE_SIZE: usize = PAGE_SIZE;
    const ERASE_SIZE: usize = SECTOR_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        if to < from {
            return Err(RomError::AddressError);
        }
        self.check_range(from, (to - from) as usize)?;
        if !(from as usize).is_multiple_of(SECTOR_SIZE) || !(to as usize).is_multiple_of(SECTOR_SIZE) {
            return Err(RomError::AlignmentError);
        }
        Flash::erase(self, self.config.pflash_block_base + from, to - from)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.check_range(offset, bytes.len())?;
        if !(offset as usize).is_multiple_of(PAGE_SIZE) || !bytes.len().is_multiple_of(PAGE_SIZE) {
            return Err(RomError::AlignmentError);
        }
        self.program(self.config.pflash_block_base + offset, bytes)
    }
}
