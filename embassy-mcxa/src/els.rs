//! EdgeLock Secure Subsystem (ELS) on MCXN.
//!
//! [`Els`] drives the ELS command interface for:
//!
//! - random numbers from its DRBG, which its internal TRNG seeds
//!   ([`Els::blocking_fill_random`], [`Els::fill_random`], and `rand_core`'s
//!   `TryCryptoRng`);
//! - CKDF, the NIST SP 800-108 counter-mode KDF with AES-CMAC, from one
//!   keystore key into another keystore slot ([`Els::blocking_ckdf`]), so a derived key
//!   never leaves the ELS;
//! - AES-GCM with a keystore key, a 12-byte nonce and a 16-byte tag
//!   ([`Els::blocking_gcm_encrypt_in_place`],
//!   [`Els::blocking_gcm_decrypt_in_place`]).
//!
//! The command layout follows NXP's `mcuxClEls` driver for MCXN. In
//! [`Blocking`] mode the CPU polls `ELS_STATUS[BUSY]` until a command
//! finishes; in [`Async`] mode a command awaits the ELS command-done
//! interrupt, and the `blocking_` methods remain available. ELS moves data
//! with its own bus master; the driver stages every buffer it hands to ELS in
//! its own memory, and zeroes it afterwards.

#[cfg(not(feature = "_mcxn23x"))]
use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{Ordering, compiler_fence};
#[cfg(not(feature = "_mcxn23x"))]
use core::task::Poll;

use embassy_futures::block_on;
use embassy_hal_internal::Peri;
#[cfg(not(feature = "_mcxn23x"))]
use embassy_sync::waitqueue::AtomicWaker;

#[cfg(not(feature = "_mcxn23x"))]
use crate::interrupt::typelevel::{self, Binding, Handler, Interrupt};
use crate::pac;
use crate::peripherals::ELS;

/// Number of keystore slots.
pub const KEY_SLOTS: u8 = 20;

const CTRL_EN: u32 = 1 << 0;
const CTRL_START: u32 = 1 << 1;
const CTRL_CMD_SHIFT: u32 = 3;
const CTRL_BIG_ENDIAN: u32 = 1 << 8;

const STATUS_BUSY: u32 = 1 << 0;
const STATUS_ERR: u32 = 1 << 2;
const STATUS_PRNG_RDY: u32 = 1 << 3;

/// `ELS_INT_ENABLE[INT_EN]` and `ELS_INT_STATUS_CLR[INT_CLR]`: the
/// command-done interrupt.
const INT_DONE: u32 = 1 << 0;

const ERR_BUS: u32 = 1 << 0;
const ERR_OPERATIONAL: u32 = 1 << 1;
const ERR_ALGORITHM: u32 = 1 << 2;
const ERR_INTEGRITY: u32 = 1 << 3;
const ERR_FAULT: u32 = 1 << 4;
const ERR_PRNG: u32 = 1 << 5;
const ERR_DTRNG: u32 = 1 << 8;

/// `SYSCON.REF_CLK_CTRL` enables for the GDET and TRNG reference clocks.
const REF_CLK_GDET_TRNG: u32 = 0b11;

/// ELS command codes (`ip_css_design_configuration.h`).
#[derive(Clone, Copy)]
#[repr(u8)]
enum Command {
    AuthCipher = 1,
    KeyDelete = 11,
    Ckdf = 16,
    RandomRequest = 24,
}

/// `AUTH_CIPHER` (AES-GCM) command options (`mcuxClEls_AeadOption_t`).
mod gcm {
    pub const DECRYPT: u32 = 1 << 1;
    pub const MODE_INIT: u32 = 0 << 2;
    pub const MODE_AAD: u32 = 1 << 2;
    pub const MODE_MESSAGE: u32 = 2 << 2;
    pub const MODE_FINAL: u32 = 3 << 2;
    /// Load the GCM state from the context instead of the ELS.
    pub const STATE_IN: u32 = 1 << 5;
    pub const MSG_END_SHIFT: u32 = 6;
    pub const LAST_INIT: u32 = 1 << 10;
    pub const EXTERNAL_KEY: u32 = 1 << 13;
}

/// The key for an AES-GCM operation.
#[derive(Clone, Copy)]
pub enum GcmKey<'a> {
    /// A keystore key with the [`KeyProperties::AES`] permission.
    Slot(KeySlot),
    /// A 128-bit key in memory.
    Aes128(&'a [u8; 16]),
    /// A 256-bit key in memory.
    Aes256(&'a [u8; 32]),
}

/// An ELS error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// A bus error on one of the ELS's DMA transfers.
    Bus,
    /// The command was not permitted: for example a key slot that is empty,
    /// or a key without the usage permission the command needs.
    Operational,
    /// An algorithm error.
    Algorithm,
    /// An internal integrity check failed.
    Integrity,
    /// A fault was detected, such as a glitch.
    Fault,
    /// The DRBG failed.
    Prng,
    /// The TRNG failed.
    Dtrng,
    /// ELS reported an error without a cause bit.
    Unknown,
    /// The key slot number is out of range.
    InvalidSlot,
    /// A length is out of range for the command.
    InvalidLength,
    /// GCM decryption: the tag does not match. The buffer has been zeroed.
    AuthenticationFailed,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
    }
}

impl core::error::Error for Error {}

/// A keystore slot, `0..KEY_SLOTS`. A 256-bit key occupies its slot and the
/// next one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KeySlot(u8);

impl KeySlot {
    /// Slot `index`, or `None` if it is out of range.
    pub const fn new(index: u8) -> Option<Self> {
        if index < KEY_SLOTS { Some(Self(index)) } else { None }
    }

    /// The slot number.
    pub const fn index(self) -> u8 {
        self.0
    }
}

/// Key properties: a keystore slot's status and usage permissions
/// (`ELS_KSn`), or the properties requested for a new key (`ELS_KPROPIN`).
///
/// Combine constants with `|`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KeyProperties(pub u32);

impl KeyProperties {
    /// 128-bit key.
    pub const SIZE_128: Self = Self(0);
    /// 256-bit key, occupying two slots.
    pub const SIZE_256: Self = Self(1);
    /// The slot holds a key (status only).
    pub const ACTIVE: Self = Self(1 << 5);
    /// The slot is a key's first slot (status only).
    pub const BASE_SLOT: Self = Self(1 << 6);
    /// Usable for CMAC.
    pub const CMAC: Self = Self(1 << 13);
    /// Usable as a CKDF derivation key.
    pub const CKDF: Self = Self(1 << 16);
    /// Usable as an HKDF derivation key.
    pub const HKDF: Self = Self(1 << 17);
    /// Usable for AES, including AES-GCM.
    pub const AES: Self = Self(1 << 20);
    /// Usable for HMAC.
    pub const HMAC: Self = Self(1 << 21);
    /// Usable as a key-wrapping key.
    pub const KEY_WRAP: Self = Self(1 << 22);
    /// May be wrapped and exported.
    pub const WRAPPABLE: Self = Self(1 << 28);
    /// A device-unique key.
    pub const DEVICE_UNIQUE: Self = Self(1 << 29);
    /// Usable only from privileged code.
    pub const PRIVILEGED: Self = Self(1 << 30);
    /// Usable from the non-secure state as well as the secure state.
    pub const NON_SECURE: Self = Self(1 << 31);

    const SIZE_MASK: u32 = 0b11;

    /// Whether every bit of `other` is set.
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// Whether the key is 256 bits.
    pub const fn is_256(self) -> bool {
        self.0 & Self::SIZE_MASK == Self::SIZE_256.0
    }

    /// Whether the slot holds a key.
    pub const fn is_active(self) -> bool {
        self.contains(Self::ACTIVE)
    }
}

impl core::ops::BitOr for KeyProperties {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

/// One AES block, word-aligned for the ELS's DMA.
#[repr(C, align(4))]
#[derive(Clone, Copy, Default)]
struct Block([u8; 16]);

/// Bytes staged per `AUTH_CIPHER` data or AAD command.
const CHUNK: usize = 256;

/// Everything an AES-GCM operation hands to the ELS's DMA.
///
/// Every field is a byte array with a size that is a multiple of 4, so the
/// struct has no padding.
#[repr(C, align(4))]
struct GcmStaging {
    /// J0 = nonce || 0x00000001.
    j0: Block,
    /// The final-length block.
    lengths: Block,
    /// The GCM state `AUTH_CIPHER` reads and updates between commands
    /// (`MCUXCLELS_AEAD_CONTEXT_SIZE`).
    state: [u8; 64],
    /// An external key.
    key: [u8; 32],
    tag: Block,
    chunk: [u8; CHUNK],
}

impl Drop for GcmStaging {
    fn drop(&mut self) {
        // SAFETY: `GcmStaging` is plain bytes without padding.
        let bytes =
            unsafe { core::slice::from_raw_parts_mut(self as *mut Self as *mut u8, core::mem::size_of::<Self>()) };
        release(bytes);
    }
}

/// A word-aligned buffer handed to the ELS's DMA.
#[repr(C, align(4))]
struct Staged<const N: usize>([u8; N]);

impl<const N: usize> Drop for Staged<N> {
    fn drop(&mut self) {
        release(&mut self.0);
    }
}

/// Wait for any command still using `bytes` to finish, then zero them.
///
/// An async command whose future is dropped keeps running, so a staging
/// buffer is only released once the ELS is idle.
fn release(bytes: &mut [u8]) {
    while status() & STATUS_BUSY != 0 {}
    for b in bytes {
        // SAFETY: `b` is a valid, aligned `u8`.
        unsafe { core::ptr::write_volatile(b, 0) };
    }
    compiler_fence(Ordering::SeqCst);
}

mod sealed {
    pub trait SealedMode {}
}

/// The driver mode, [`Blocking`] or [`Async`].
pub trait Mode: sealed::SealedMode {}

/// Blocking mode: every command busy-waits for the ELS.
pub struct Blocking;
impl sealed::SealedMode for Blocking {}
impl Mode for Blocking {}

/// Async mode: commands wait for the ELS interrupt, and blocking commands
/// are also available. The MCXN23x PAC has no ELS interrupt, so it has only
/// [`Blocking`] mode.
#[cfg(not(feature = "_mcxn23x"))]
pub struct Async;
#[cfg(not(feature = "_mcxn23x"))]
impl sealed::SealedMode for Async {}
#[cfg(not(feature = "_mcxn23x"))]
impl Mode for Async {}

#[cfg(not(feature = "_mcxn23x"))]
static WAKER: AtomicWaker = AtomicWaker::new();

/// ELS command-done interrupt handler. Bind it to `ELS`.
#[cfg(not(feature = "_mcxn23x"))]
pub struct InterruptHandler;

#[cfg(not(feature = "_mcxn23x"))]
impl Handler<typelevel::ELS> for InterruptHandler {
    unsafe fn on_interrupt() {
        // The ELS ignores register writes while it reports an error, so the
        // interrupt is masked in the NVIC; the next command clears and
        // re-enables it.
        typelevel::ELS::disable();
        WAKER.wake();
    }
}

/// The ELS driver.
///
/// Every method starting a command takes `&mut self`, so one command runs at
/// a time. If the future of an async command is dropped, the command still
/// runs to completion: dropping it waits for the ELS to go idle before its
/// buffers are released and zeroed.
pub struct Els<'d, M: Mode> {
    _peri: Peri<'d, ELS>,
    _mode: PhantomData<M>,
}

impl<'d> Els<'d, Blocking> {
    /// Enable the ELS for blocking use. See [`Els::new_async`].
    pub fn new_blocking(peri: Peri<'d, ELS>) -> Result<Self, Error> {
        Self::new_inner(peri)
    }
}

#[cfg(not(feature = "_mcxn23x"))]
impl<'d> Els<'d, Async> {
    /// Enable the ELS and make sure its DRBG is seeded.
    ///
    /// This follows NXP's `ELS_PowerDownWakeupInit`: it enables the GDET and
    /// TRNG reference clocks and the ELS clock, sets `ELS_CTRL[ELS_EN]` and,
    /// if the DRBG is not yet ready, deletes an empty keystore slot, which
    /// makes the ELS seed it. This setup is blocking.
    pub fn new_async(
        peri: Peri<'d, ELS>,
        _irq: impl Binding<typelevel::ELS, InterruptHandler> + 'd,
    ) -> Result<Self, Error> {
        Self::new_inner(peri)
    }

    /// Delete the key in `slot` (both slots of a 256-bit key).
    pub async fn delete_key(&mut self, slot: KeySlot) -> Result<(), Error> {
        let _busy = crate::clocks::busy_guard();
        self.delete_key_inner::<true>(slot).await
    }

    /// Derive a key with CKDF. See [`Els::blocking_ckdf`].
    pub async fn ckdf(
        &mut self,
        source: KeySlot,
        target: KeySlot,
        properties: KeyProperties,
        derivation_data: &[u8; 12],
    ) -> Result<(), Error> {
        let _busy = crate::clocks::busy_guard();
        self.ckdf_inner::<true>(source, target, properties, derivation_data)
            .await
    }

    /// Fill `dest` from the ELS DRBG. See [`Els::blocking_fill_random`].
    pub async fn fill_random(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        let _busy = crate::clocks::busy_guard();
        self.fill_random_inner::<true>(dest).await
    }

    /// Encrypt `buffer` in place with AES-GCM. See
    /// [`Els::blocking_gcm_encrypt_in_place`].
    pub async fn gcm_encrypt_in_place(
        &mut self,
        key: GcmKey<'_>,
        nonce: &[u8; 12],
        aad: &[u8],
        buffer: &mut [u8],
    ) -> Result<[u8; 16], Error> {
        let _busy = crate::clocks::busy_guard();
        self.gcm::<true>(key, nonce, aad, buffer, 0).await
    }

    /// Decrypt `buffer` in place with AES-GCM and check `tag`. See
    /// [`Els::blocking_gcm_decrypt_in_place`].
    pub async fn gcm_decrypt_in_place(
        &mut self,
        key: GcmKey<'_>,
        nonce: &[u8; 12],
        aad: &[u8],
        buffer: &mut [u8],
        tag: &[u8; 16],
    ) -> Result<(), Error> {
        let _busy = crate::clocks::busy_guard();
        let result = self.gcm::<true>(key, nonce, aad, buffer, gcm::DECRYPT).await;
        check_tag(result, buffer, tag)
    }
}

impl<'d, M: Mode> Els<'d, M> {
    fn new_inner(peri: Peri<'d, ELS>) -> Result<Self, Error> {
        pac::SYSCON0.ref_clk_ctrl_set().write(|w| w.0 = REF_CLK_GDET_TRNG);
        pac::SYSCON0.ahbclkctrl2().modify(|w| w.set_els(true));
        let mut els = Self {
            _peri: peri,
            _mode: PhantomData,
        };
        regs().ctrl().write(|w| w.0 = CTRL_EN);
        wait_blocking()?;

        if status() & STATUS_PRNG_RDY == 0 {
            let empty = (0..KEY_SLOTS)
                .map(KeySlot)
                .find(|&slot| !els.key_properties(slot).is_active())
                .ok_or(Error::InvalidSlot)?;
            els.blocking_delete_key(empty)?;
        }
        Ok(els)
    }

    /// The ELS hardware and firmware version (`ELS_VERSION`).
    pub fn version(&self) -> u32 {
        regs().version().read().0
    }

    /// The properties of the key in `slot`.
    pub fn key_properties(&self, slot: KeySlot) -> KeyProperties {
        let ks0 = regs().els_ks0().as_ptr() as *const u32;
        // SAFETY: ELS_KS0..ELS_KS19 are consecutive read-only registers.
        KeyProperties(unsafe { ks0.add(slot.0 as usize).read_volatile() })
    }

    /// The first slot holding an active device-unique key that permits CKDF.
    /// On the MCXN947 the boot ROM leaves the 256-bit device-unique key in
    /// slot 0, usable only from privileged code.
    pub fn device_unique_key(&self) -> Option<KeySlot> {
        (0..KEY_SLOTS).map(KeySlot).find(|&slot| {
            let props = self.key_properties(slot);
            props.is_active() && props.contains(KeyProperties::DEVICE_UNIQUE | KeyProperties::CKDF)
        })
    }

    /// Delete the key in `slot` (both slots of a 256-bit key).
    pub fn blocking_delete_key(&mut self, slot: KeySlot) -> Result<(), Error> {
        block_on(self.delete_key_inner::<false>(slot))
    }

    /// Derive a key into `target` from the key in `source`, which needs the
    /// [`KeyProperties::CKDF`] permission, with NIST SP 800-108 in counter
    /// mode with AES-CMAC (`CKDF`). `properties` sets the new key's size and
    /// permissions; a 256-bit key also takes the slot after `target`.
    /// `derivation_data` is the KDF's fixed input; the same source key and
    /// data always derive the same key.
    pub fn blocking_ckdf(
        &mut self,
        source: KeySlot,
        target: KeySlot,
        properties: KeyProperties,
        derivation_data: &[u8; 12],
    ) -> Result<(), Error> {
        block_on(self.ckdf_inner::<false>(source, target, properties, derivation_data))
    }

    /// Fill `dest` from the ELS DRBG (`RND_REQ`). The first request after the
    /// ELS is enabled waits for the TRNG to seed the DRBG, about 37 ms on the
    /// MCXN947.
    pub fn blocking_fill_random(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        block_on(self.fill_random_inner::<false>(dest))
    }

    /// Encrypt `buffer` in place with AES-GCM under `key`. Returns the 16-byte
    /// tag.
    ///
    /// `nonce` must never repeat for the same key.
    pub fn blocking_gcm_encrypt_in_place(
        &mut self,
        key: GcmKey<'_>,
        nonce: &[u8; 12],
        aad: &[u8],
        buffer: &mut [u8],
    ) -> Result<[u8; 16], Error> {
        block_on(self.gcm::<false>(key, nonce, aad, buffer, 0))
    }

    /// Decrypt `buffer` in place with AES-GCM and check `tag`. On a tag
    /// mismatch the buffer is zeroed and [`Error::AuthenticationFailed`]
    /// returned.
    pub fn blocking_gcm_decrypt_in_place(
        &mut self,
        key: GcmKey<'_>,
        nonce: &[u8; 12],
        aad: &[u8],
        buffer: &mut [u8],
        tag: &[u8; 16],
    ) -> Result<(), Error> {
        let result = block_on(self.gcm::<false>(key, nonce, aad, buffer, gcm::DECRYPT));
        check_tag(result, buffer, tag)
    }

    async fn delete_key_inner<const ASYNC: bool>(&mut self, slot: KeySlot) -> Result<(), Error> {
        start::<ASYNC>(
            |r| r.kidx0().write(|w| w.0 = slot.0 as u32),
            Command::KeyDelete,
            0,
            true,
        );
        wait::<ASYNC>().await
    }

    async fn ckdf_inner<const ASYNC: bool>(
        &mut self,
        source: KeySlot,
        target: KeySlot,
        properties: KeyProperties,
        derivation_data: &[u8; 12],
    ) -> Result<(), Error> {
        if properties.is_256() && target.0 + 1 >= KEY_SLOTS {
            return Err(Error::InvalidSlot);
        }
        let data = Staged(*derivation_data);
        start::<ASYNC>(
            |r| {
                r.kidx0().write(|w| w.0 = source.0 as u32);
                r.kidx1().write(|w| w.0 = target.0 as u32);
                r.kpropin().write(|w| w.0 = properties.0);
                r.dma_src0().write(|w| w.0 = data.0.as_ptr() as u32);
            },
            Command::Ckdf,
            0,
            true,
        );
        wait::<ASYNC>().await
    }

    async fn fill_random_inner<const ASYNC: bool>(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        let mut words = Staged([0u8; 64]);
        for chunk in dest.chunks_mut(64) {
            let len = chunk.len().next_multiple_of(4);
            let res = words.0.as_mut_ptr() as u32;
            start::<ASYNC>(
                |r| {
                    r.dma_res0().write(|w| w.0 = res);
                    r.dma_res0_len().write(|w| w.0 = len as u32);
                },
                Command::RandomRequest,
                0,
                false,
            );
            wait::<ASYNC>().await?;
            chunk.copy_from_slice(&words.0[..chunk.len()]);
        }
        Ok(())
    }

    async fn gcm<const ASYNC: bool>(
        &mut self,
        key: GcmKey<'_>,
        nonce: &[u8; 12],
        aad: &[u8],
        buffer: &mut [u8],
        direction: u32,
    ) -> Result<[u8; 16], Error> {
        // GCM's bit lengths are 64-bit, but ELS takes each as 32 bits.
        let aad_bits = u32::try_from(aad.len() as u64 * 8).map_err(|_| Error::InvalidLength)?;
        let data_bits = u32::try_from(buffer.len() as u64 * 8).map_err(|_| Error::InvalidLength)?;

        let mut st = GcmStaging {
            j0: Block::default(),
            lengths: Block::default(),
            state: [0; 64],
            key: [0; 32],
            tag: Block::default(),
            chunk: [0; CHUNK],
        };
        let (slot, key_len, key_option) = match key {
            GcmKey::Slot(slot) => (slot.0, 0, 0),
            GcmKey::Aes128(k) => {
                st.key[..16].copy_from_slice(k);
                (0, 16, gcm::EXTERNAL_KEY)
            }
            GcmKey::Aes256(k) => {
                st.key.copy_from_slice(k);
                (0, 32, gcm::EXTERNAL_KEY)
            }
        };
        let state = st.state.as_mut_ptr() as u32;
        let key_ptr = if key_len == 0 { 0 } else { st.key.as_ptr() as u32 };
        // Start one `AUTH_CIPHER` step with source 0 and result 0 as given.
        let step = |src: u32, len: u32, res: u32, options: u32| {
            start::<ASYNC>(
                |r| {
                    r.kidx0().write(|w| w.0 = slot as u32);
                    r.dma_src0().write(|w| w.0 = src);
                    r.dma_src0_len().write(|w| w.0 = len);
                    r.dma_src1().write(|w| w.0 = state);
                    r.dma_src2().write(|w| w.0 = key_ptr);
                    r.dma_src2_len().write(|w| w.0 = key_len);
                    r.dma_res0().write(|w| w.0 = res);
                },
                Command::AuthCipher,
                direction | key_option | options,
                true,
            )
        };

        st.j0.0[..12].copy_from_slice(nonce);
        st.j0.0[15] = 1;
        step(st.j0.0.as_ptr() as u32, 16, 0, gcm::MODE_INIT | gcm::LAST_INIT);
        wait::<ASYNC>().await?;

        let chunk = st.chunk.as_mut_ptr() as u32;
        for part in aad.chunks(CHUNK) {
            let padded = part.len().next_multiple_of(16);
            st.chunk[..part.len()].copy_from_slice(part);
            st.chunk[part.len()..padded].fill(0);
            step(chunk, padded as u32, 0, gcm::MODE_AAD | gcm::STATE_IN);
            wait::<ASYNC>().await?;
        }

        let parts = buffer.len().div_ceil(CHUNK);
        for (i, part) in buffer.chunks_mut(CHUNK).enumerate() {
            let padded = part.len().next_multiple_of(16);
            st.chunk[..part.len()].copy_from_slice(part);
            st.chunk[part.len()..padded].fill(0);
            // The final block's true length, when it is partial.
            let msg_end = if i + 1 == parts { (part.len() % 16) as u32 } else { 0 };
            step(
                chunk,
                padded as u32,
                chunk,
                gcm::MODE_MESSAGE | gcm::STATE_IN | (msg_end << gcm::MSG_END_SHIFT),
            );
            wait::<ASYNC>().await?;
            part.copy_from_slice(&st.chunk[..part.len()]);
        }

        st.lengths.0[4..8].copy_from_slice(&aad_bits.to_be_bytes());
        st.lengths.0[12..16].copy_from_slice(&data_bits.to_be_bytes());
        step(
            st.lengths.0.as_ptr() as u32,
            16,
            st.tag.0.as_mut_ptr() as u32,
            gcm::MODE_FINAL | gcm::STATE_IN,
        );
        wait::<ASYNC>().await?;
        Ok(st.tag.0)
    }
}

impl<M: Mode> Drop for Els<'_, M> {
    fn drop(&mut self) {
        while status() & STATUS_BUSY != 0 {}
        regs().int_enable().write(|w| w.0 = 0);
        #[cfg(not(feature = "_mcxn23x"))]
        typelevel::ELS::disable();
    }
}

/// Finish a GCM decryption: check the computed tag, and zero `buffer` unless
/// it matches.
fn check_tag(result: Result<[u8; 16], Error>, buffer: &mut [u8], tag: &[u8; 16]) -> Result<(), Error> {
    let ok = match result {
        Ok(computed) => constant_time_eq(&computed, tag),
        Err(_) => false,
    };
    if ok {
        return Ok(());
    }
    buffer.fill(0);
    result.and(Err(Error::AuthenticationFailed))
}

fn regs() -> pac::els::ElsAlpha {
    pac::ELS
}

fn status() -> u32 {
    regs().status().read().0
}

/// Program a command's registers with `setup` and start it, with the
/// command-done interrupt enabled if `ASYNC`.
///
/// The ELS reports an operational error for a register write while it is
/// busy, and a command cancelled before it finished may still be running, so
/// this first waits for the ELS to go idle, and the interrupt is set up
/// before the command starts. The previous command's error has been cleared
/// by then.
fn start<const ASYNC: bool>(setup: impl FnOnce(pac::els::ElsAlpha), command: Command, options: u32, big_endian: bool) {
    let r = regs();
    while status() & STATUS_BUSY != 0 {}
    setup(r);
    r.cmdcfg0().write(|w| w.0 = options);
    r.int_status_clr().write(|w| w.0 = INT_DONE);
    r.int_enable().write(|w| w.0 = if ASYNC { INT_DONE } else { 0 });
    #[cfg(not(feature = "_mcxn23x"))]
    if ASYNC {
        typelevel::ELS::unpend();
        // SAFETY: the handler only masks the interrupt and wakes the waiting
        // command.
        unsafe { typelevel::ELS::enable() };
    }
    let order = if big_endian { CTRL_BIG_ENDIAN } else { 0 };
    r.ctrl()
        .write(|w| w.0 = CTRL_EN | CTRL_START | ((command as u32) << CTRL_CMD_SHIFT) | order);
}

/// Wait for the running command: on the ELS interrupt if `ASYNC`, otherwise
/// by polling `ELS_STATUS[BUSY]`.
async fn wait<const ASYNC: bool>() -> Result<(), Error> {
    #[cfg(not(feature = "_mcxn23x"))]
    if ASYNC {
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            if status() & STATUS_BUSY == 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }
    wait_blocking()
}

/// Wait for the ELS to go idle, then report and clear any error.
fn wait_blocking() -> Result<(), Error> {
    while status() & STATUS_BUSY != 0 {}
    if status() & STATUS_ERR == 0 {
        return Ok(());
    }
    let err = regs().err_status().read().0;
    regs().err_status_clr().write(|w| w.0 = 1);
    while status() & STATUS_ERR != 0 {}
    // The same precedence as NXP's mcuxClEls_GetErrorCode.
    Err(if err & ERR_FAULT != 0 {
        Error::Fault
    } else if err & ERR_INTEGRITY != 0 {
        Error::Integrity
    } else if err & ERR_OPERATIONAL != 0 {
        Error::Operational
    } else if err & ERR_ALGORITHM != 0 {
        Error::Algorithm
    } else if err & ERR_BUS != 0 {
        Error::Bus
    } else if err & ERR_PRNG != 0 {
        Error::Prng
    } else if err & ERR_DTRNG != 0 {
        Error::Dtrng
    } else {
        Error::Unknown
    })
}

fn constant_time_eq(a: &[u8; 16], b: &[u8; 16]) -> bool {
    let diff = a.iter().zip(b).fold(0u8, |acc, (x, y)| acc | (x ^ y));
    // Keep the comparison from being turned into an early-exit loop.
    core::hint::black_box(diff) == 0
}

impl<M: Mode> rand_core_10::TryRng for Els<'_, M> {
    type Error = Error;

    fn try_next_u32(&mut self) -> Result<u32, Self::Error> {
        let mut b = [0; 4];
        self.blocking_fill_random(&mut b)?;
        Ok(u32::from_le_bytes(b))
    }

    fn try_next_u64(&mut self) -> Result<u64, Self::Error> {
        let mut b = [0; 8];
        self.blocking_fill_random(&mut b)?;
        Ok(u64::from_le_bytes(b))
    }

    fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Self::Error> {
        self.blocking_fill_random(dest)
    }
}

impl<M: Mode> rand_core_10::TryCryptoRng for Els<'_, M> {}
