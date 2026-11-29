//! On-chip boot ROM services for MCXN devices.
//!
//! These bindings cover the ROM API tree at `0x1303_FC00` (RM 13.2.1) shared by
//! the MCXN24x, N52x, N53x, N54x and N94x. [`get`] returns it, and it hands out
//! three services:
//!
//! - [`Flash`]: erase, program, verify and read the internal program flash,
//!   read the device UUID and the CMPA/CFPA customer data, and write the
//!   CMPA.
//! - [`Efuse`]: read and program eFuse words.
//! - [`Iap`]: the in-application programming memory interface.
//!
//! [`image`] builds internal-flash dual image boot on [`Flash`], and
//! [`RomApi::boot_image`] restarts into a chosen image.
//!
//! ROM calls are synchronous and are callable from Secure state only
//! (RM 13.2). Erase, program and eFuse operations change persistent contents;
//! eFuse programming cannot be undone.
//!
//! While a flash command runs, a read from the same flash block stalls until
//! the command completes (`NVM_CTRL[FLASH_STALL_EN]`, set at reset), so
//! interrupt handlers executing from that block are delayed rather than
//! faulted. The other block of a dual-block part stays readable (RM 8.3.1.4).

mod efuse;
mod flash;
mod iap;
pub mod image;

pub use efuse::*;
pub use flash::*;
pub use iap::*;

/// Address of the ROM API tree.
const ROM_API_TREE: usize = 0x1303_FC00;

#[repr(transparent)]
#[derive(Clone, Copy)]
struct Status(u32);

impl Status {
    fn ok(self) -> Result<(), RomError> {
        RomError::check(self.0)
    }
}

/// A ROM driver's version: `name` is a character identifying the driver.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StandardVersion {
    pub bugfix: u8,
    pub minor: u8,
    pub major: u8,
    pub name: u8,
}

/// The ROM API tree.
pub fn get() -> &'static RomApi {
    // SAFETY: the tree is a static ROM structure with this layout.
    unsafe { &*(ROM_API_TREE as *const RomApi) }
}

/// The root of the ROM API tree (RM Figure 54).
#[repr(C)]
pub struct RomApi {
    run_bootloader: unsafe extern "C" fn(arg: *mut u32),
    version: StandardVersion,
    copyright: *const core::ffi::c_char,
    _reserved0: u32,
    flash: *const FlashVtable,
    _reserved1: [u32; 5],
    _nboot: usize,
    _flexspi_nor: usize,
    efuse: *const EfuseVtable,
    iap: *const IapVtable,
}

const _: () = {
    assert!(core::mem::offset_of!(RomApi, flash) == 0x10);
    assert!(core::mem::offset_of!(RomApi, efuse) == 0x30);
    assert!(core::mem::offset_of!(RomApi, iap) == 0x34);
};

impl RomApi {
    /// The bootloader version.
    pub fn version(&self) -> StandardVersion {
        self.version
    }

    /// The ROM's NUL-terminated copyright string.
    pub fn copyright(&self) -> &'static core::ffi::CStr {
        // SAFETY: the ROM's copyright pointer refers to a static C string.
        unsafe { core::ffi::CStr::from_ptr(self.copyright) }
    }

    /// Initialize the internal flash driver. Only one [`Flash`] exists at a
    /// time; a second call while one is alive returns
    /// [`RomError::Unavailable`].
    pub fn flash(&self) -> Result<Flash, RomError> {
        // SAFETY: the tree's flash pointer refers to the ROM's static table.
        Flash::new(unsafe { &*self.flash })
    }

    /// Initialize the eFuse controller. Only one [`Efuse`] exists at a time.
    pub fn efuse(&self) -> Result<Efuse, RomError> {
        // SAFETY: the tree's eFuse pointer refers to the ROM's static table.
        Efuse::new(unsafe { &*self.efuse })
    }

    /// Restart through the boot ROM from internal flash, booting dual image
    /// `index` (`runBootloader`, RM 13.2.5): [`DualImage::Newer`], the image
    /// with the higher version, or [`DualImage::Older`]. The ROM still
    /// checks the image, as at reset. Interrupts are disabled first; this
    /// does not return.
    pub fn boot_image(&self, index: DualImage) -> ! {
        // Tag 0xEB, master boot mode (0) from internal flash (0).
        let mut arg = 0xEB00_0000 | (index as u32) << 8;
        cortex_m::interrupt::disable();
        // SAFETY: the tree's runBootloader entry takes a pointer to the
        // option word and restarts the boot flow.
        unsafe { (self.run_bootloader)(&raw mut arg) };
        loop {
            cortex_m::asm::wfi();
        }
    }

    /// Initialize the IAP memory interface (`iap_api_init`).
    ///
    /// `buffer` holds the ROM's 688-byte context followed by the working
    /// memory it allocates from; both stay borrowed until the [`Iap`] is
    /// dropped. NXP's examples give the ROM 24 KiB of working memory. A buffer
    /// with no room past the context returns [`RomError::SizeError`].
    ///
    /// This enables the ELS clock, which the IAP calls need (RM 13.2.6.1).
    /// Only one [`Iap`] exists at a time.
    pub fn iap<'d>(&self, buffer: &'d mut [u32]) -> Result<Iap<'d>, RomError> {
        // SAFETY: the tree's IAP pointer refers to the ROM's static table.
        Iap::new(unsafe { &*self.iap }, buffer)
    }
}

/// A dual image boot image, by the ROM's index (RM 15.3.1.1.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum DualImage {
    /// Image 0: the image with the higher version, or the one at address 0
    /// if the versions are equal.
    Newer = 0,
    /// Image 1: the other image.
    Older = 1,
}

/// A ROM API error, decoded from its `status_t` (RM Tables 158 and 172,
/// `fsl_flash.h`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RomError {
    /// Generic failure.
    Fail,
    /// The value is read-only.
    ReadOnly,
    /// A value is out of range.
    OutOfRange,
    /// An argument is invalid.
    InvalidArgument,
    /// The operation timed out.
    Timeout,
    /// A size is invalid.
    SizeError,
    /// An address or length is not aligned to the operation's unit.
    AlignmentError,
    /// An address is out of range.
    AddressError,
    /// Invalid command or out-of-bound address.
    AccessError,
    /// The target region is protected.
    ProtectionViolation,
    /// The flash command failed during execution.
    CommandFailure,
    /// The property is unknown.
    UnknownProperty,
    /// The erase key is invalid.
    EraseKeyError,
    /// The region is execute-only.
    RegionExecuteOnly,
    /// The command is not supported.
    CommandNotSupported,
    /// A correctable or uncorrectable ECC error during the command.
    EccError,
    /// The flash contents do not match the expected data.
    CompareError,
    /// Loss of regulation during a read.
    RegulationLoss,
    /// The flash wait states are invalid for the read/write mode.
    InvalidWaitStateCycles,
    /// Programming or erasing a firewall-locked page.
    ModifyProtectedAreaDisallowed,
    /// Reading a flash-hiding region.
    ReadHidingAreaDisallowed,
    /// A flash command is already in progress.
    CommandOperationInProgress,
    /// The address range is invalid for the memory interface.
    MemoryRangeInvalid,
    /// The memory interface could not read.
    MemoryReadFailed,
    /// The memory interface could not write.
    MemoryWriteFailed,
    /// Programming over bits that are already programmed.
    MemoryCumulativeWrite,
    /// The memory has not been configured.
    MemoryNotConfigured,
    /// The memory interface's alignment rules are not met.
    MemoryAlignmentError,
    /// Verifying the written data failed.
    MemoryVerifyFailed,
    /// The memory is write-protected.
    MemoryWriteProtected,
    /// The memory address is invalid.
    MemoryAddressError,
    /// The memory interface command is not supported.
    MemoryUnsupportedCommand,
    /// The bootloader command is not supported.
    CommandUnsupported,
    /// Any other status code.
    Unknown(u32),
    /// The driver already exists and cannot be created a second time.
    Unavailable,
    /// Verification failed at this flash address.
    VerifyError(u32),
}

impl RomError {
    fn check(status: u32) -> Result<(), Self> {
        use RomError::*;
        Err(match status {
            0 => return Ok(()),
            1 => Fail,
            2 => ReadOnly,
            3 => OutOfRange,
            4 => InvalidArgument,
            5 => Timeout,
            100 => SizeError,
            101 => AlignmentError,
            102 => AddressError,
            103 => AccessError,
            104 => ProtectionViolation,
            105 => CommandFailure,
            106 => UnknownProperty,
            107 => EraseKeyError,
            108 => RegionExecuteOnly,
            111 => CommandNotSupported,
            116 => EccError,
            117 => CompareError,
            118 => RegulationLoss,
            119 => InvalidWaitStateCycles,
            150 => ReadHidingAreaDisallowed,
            151 => ModifyProtectedAreaDisallowed,
            152 => CommandOperationInProgress,
            10006 => CommandUnsupported,
            10200 => MemoryRangeInvalid,
            10201 => MemoryReadFailed,
            10202 => MemoryWriteFailed,
            10203 => MemoryCumulativeWrite,
            10205 => MemoryNotConfigured,
            10206 => MemoryAlignmentError,
            10207 => MemoryVerifyFailed,
            10208 => MemoryWriteProtected,
            10209 => MemoryAddressError,
            10214 => MemoryUnsupportedCommand,
            other => Unknown(other),
        })
    }
}

impl embedded_storage::nor_flash::NorFlashError for RomError {
    fn kind(&self) -> embedded_storage::nor_flash::NorFlashErrorKind {
        use embedded_storage::nor_flash::NorFlashErrorKind;
        match self {
            Self::AddressError | Self::MemoryAddressError | Self::MemoryRangeInvalid => NorFlashErrorKind::OutOfBounds,
            Self::AlignmentError | Self::MemoryAlignmentError => NorFlashErrorKind::NotAligned,
            _ => NorFlashErrorKind::Other,
        }
    }
}
