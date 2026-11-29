//! ROM in-application programming (IAP) memory interface (RM 13.2.6).
//!
//! The memory interface erases and writes internal flash (and FlexSPI NOR,
//! once configured) through one context. Writes are buffered by the ROM in
//! 512-byte units: a write that does not end on a 512-byte boundary leaves
//! its tail buffered until [`Iap::flush`].
//!
//! With the dual-image update option ([`Iap::enable_dual_image_update`]) and
//! a flash remap configured in the CMPA (RM 15.3.1.1.2), the ROM adds the
//! remap offset to erase and write addresses, so an update written to the
//! running image's addresses lands in the inactive image.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, Ordering};

use super::{RomError, StandardVersion, Status};
use crate::pac;

/// Size of `api_core_context_t` in bytes.
const CONTEXT_SIZE: usize = 688;
const CONTEXT_WORDS: usize = CONTEXT_SIZE / 4;

/// `kp_api_init_param_t`: the working memory the ROM allocates from.
#[repr(C)]
struct InitParam {
    alloc_start: u32,
    alloc_size: u32,
}

type Ctx = *mut u32;

/// `iap_api_interface_t` (RM 13.2.6.1).
#[repr(C)]
pub(super) struct IapVtable {
    version: StandardVersion,
    api_init: unsafe extern "C" fn(Ctx, param: *const InitParam) -> Status,
    api_deinit: unsafe extern "C" fn(Ctx) -> Status,
    _mem_init: usize,
    _reserved: usize,
    mem_write: unsafe extern "C" fn(Ctx, start: u32, len: u32, src: *const u8, memory_id: u32) -> Status,
    mem_fill: unsafe extern "C" fn(Ctx, start: u32, len: u32, pattern: u32, memory_id: u32) -> Status,
    mem_flush: unsafe extern "C" fn(Ctx) -> Status,
    mem_erase: unsafe extern "C" fn(Ctx, start: u32, len: u32, memory_id: u32) -> Status,
    mem_config: unsafe extern "C" fn(Ctx, config: *const u32, memory_id: u32) -> Status,
    _mem_erase_all: usize,
    _sbloader_init: usize,
    _sbloader_pump: usize,
    _sbloader_finalize: usize,
}

const _: () = assert!(core::mem::offset_of!(IapVtable, mem_config) == 0x24);

/// A memory the IAP interface addresses (RM Table 163).
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MemoryId {
    /// Internal flash and RAM.
    Internal = 0x0,
    /// FlexSPI NOR flash.
    FlexspiNor = 0x9,
}

/// `dual_image_update_option_t` with its tag, `'R'`, in bits 31:24.
const DUAL_IMAGE_UPDATE_OPTION: u32 = (b'R' as u32) << 24;

/// The ROM IAP memory interface. See [`super::RomApi::iap`].
pub struct Iap<'d> {
    vtable: &'static IapVtable,
    ctx: Ctx,
    _buffer: PhantomData<&'d mut [u32]>,
}

static TAKEN: AtomicBool = AtomicBool::new(false);

impl<'d> Iap<'d> {
    pub(super) fn new(vtable: &'static IapVtable, buffer: &'d mut [u32]) -> Result<Self, RomError> {
        if buffer.len() <= CONTEXT_WORDS {
            return Err(RomError::SizeError);
        }
        if TAKEN
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(RomError::Unavailable);
        }

        pac::SYSCON0.ahbclkctrl2().modify(|w| w.set_els(true));

        buffer.fill(0);
        let (ctx, arena) = buffer.split_at_mut(CONTEXT_WORDS);
        let param = InitParam {
            alloc_start: arena.as_mut_ptr() as u32,
            alloc_size: (arena.len() * 4) as u32,
        };
        let iap = Self {
            vtable,
            ctx: ctx.as_mut_ptr(),
            _buffer: PhantomData,
        };
        if let Err(e) = unsafe { (vtable.api_init)(iap.ctx, &raw const param) }.ok() {
            // Nothing to deinitialize; skip Drop's api_deinit.
            core::mem::forget(iap);
            TAKEN.store(false, Ordering::Release);
            return Err(e);
        }
        Ok(iap)
    }

    /// The IAP driver's version.
    pub fn version(&self) -> StandardVersion {
        self.vtable.version
    }

    /// Erase `start..start + len` of `memory`. For internal flash both must be
    /// sector-aligned (8 KiB).
    pub fn erase(&mut self, memory: MemoryId, start: u32, len: u32) -> Result<(), RomError> {
        let result = unsafe { (self.vtable.mem_erase)(self.ctx, start, len, memory as u32) }.ok();
        super::flash::clear_caches();
        result
    }

    /// Write `data` to `memory` at `start`, which must be erased. Internal
    /// flash writes start on a 512-byte boundary; a tail short of the next
    /// boundary stays buffered until [`Self::flush`].
    pub fn write(&mut self, memory: MemoryId, start: u32, data: &[u8]) -> Result<(), RomError> {
        let len = u32::try_from(data.len()).map_err(|_| RomError::SizeError)?;
        let result = unsafe { (self.vtable.mem_write)(self.ctx, start, len, data.as_ptr(), memory as u32) }.ok();
        super::flash::clear_caches();
        result
    }

    /// Fill `start..start + len` of `memory` with the 32-bit `pattern`. `len`
    /// must be a multiple of 4.
    pub fn fill(&mut self, memory: MemoryId, start: u32, len: u32, pattern: u32) -> Result<(), RomError> {
        let result = unsafe { (self.vtable.mem_fill)(self.ctx, start, len, pattern, memory as u32) }.ok();
        super::flash::clear_caches();
        result
    }

    /// Write out data the ROM still holds from earlier writes.
    pub fn flush(&mut self) -> Result<(), RomError> {
        let result = unsafe { (self.vtable.mem_flush)(self.ctx) }.ok();
        super::flash::clear_caches();
        result
    }

    /// Enable the dual-image update option on internal flash (RM 13.2.6.10,
    /// example 3): later erases and writes have the flash remap offset added,
    /// so they reach the image that is not running.
    pub fn enable_dual_image_update(&mut self) -> Result<(), RomError> {
        let option = DUAL_IMAGE_UPDATE_OPTION;
        unsafe { (self.vtable.mem_config)(self.ctx, &raw const option, MemoryId::Internal as u32) }.ok()
    }
}

impl Drop for Iap<'_> {
    fn drop(&mut self) {
        let _ = unsafe { (self.vtable.api_deinit)(self.ctx) };
        TAKEN.store(false, Ordering::Release);
    }
}
