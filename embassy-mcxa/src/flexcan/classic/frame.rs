//! Module containing the tools needed to define and configure CAN frames for Classic CAN.
//!
//! The type(s) defined in this module are compatible with the `embedded-can` crate.

pub use crate::flexcan::id::{ExtendedId, Id, StandardId};

/// Represents the possible kinds of CAN frames.
#[derive(PartialEq, Debug, Copy, Clone, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(in crate::flexcan) enum FrameKind {
    /// A "normal" CAN frame. Corresponds to RTR bit = 0.
    DataFrame,

    /// A Remote CAN frame. Corresponds to RTR bit = 1.
    RemoteFrame,
}

/// Payload lengths a CAN FD frame can carry, indexed by DLC code.
pub(in crate::flexcan) const FD_LENGTHS: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

/// The DLC code for an FD payload of `len` bytes, if it is a valid length.
pub(in crate::flexcan) fn fd_dlc(len: usize) -> Option<u8> {
    FD_LENGTHS.iter().position(|&l| l == len).map(|code| code as u8)
}

/// A CAN frame: a classic frame of up to 8 bytes, or a CAN FD frame of up to
/// 64 bytes.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Frame {
    pub(in crate::flexcan) kind: FrameKind,
    pub(in crate::flexcan) id: Id,
    pub(in crate::flexcan) length: usize,
    pub(in crate::flexcan) data: [u8; 64],
    /// A CAN FD frame (EDL).
    pub(in crate::flexcan) fd: bool,
    /// Switch to the data bit rate for the data phase (BRS); FD only.
    pub(in crate::flexcan) brs: bool,
    /// Receive time in `embassy-time` ticks.
    pub(in crate::flexcan) timestamp: Option<u64>,
}

impl Frame {
    /// Creates a new data frame.
    ///
    /// Returns `None` if `data` is longer than 8 bytes.
    pub fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        if data.len() > 8 {
            return None;
        } // Make sure we're the right size.

        let mut buf = [0u8; 64];
        buf[..data.len()].copy_from_slice(data);

        Some(Frame {
            kind: FrameKind::DataFrame,
            id: id.into(),
            length: data.len(),
            data: buf,
            fd: false,
            brs: false,
            timestamp: None,
        })
    }

    /// Creates a new remote frame.
    ///
    /// Returns `None` if `dlc` is greater than 8.
    pub fn new_remote(id: impl Into<Id>, dlc: usize) -> Option<Self> {
        if dlc > 8 {
            return None;
        } // Make sure we're the right size.

        Some(Frame {
            kind: FrameKind::RemoteFrame,
            id: id.into(),
            length: dlc,
            data: [0u8; 64],
            fd: false,
            brs: false,
            timestamp: None,
        })
    }

    /// Creates a CAN FD data frame, sent at the data bit rate after
    /// arbitration if `bit_rate_switch` is set. The controller must be
    /// configured for CAN FD (`FlexCanConfig::fd`).
    ///
    /// Returns `None` unless `data` has a length an FD frame can carry: 0 to
    /// 8, 12, 16, 20, 24, 32, 48 or 64 bytes.
    pub fn new_fd(id: impl Into<Id>, data: &[u8], bit_rate_switch: bool) -> Option<Self> {
        fd_dlc(data.len())?;
        let mut buf = [0u8; 64];
        buf[..data.len()].copy_from_slice(data);
        Some(Frame {
            kind: FrameKind::DataFrame,
            id: id.into(),
            length: data.len(),
            data: buf,
            fd: true,
            brs: bit_rate_switch,
            timestamp: None,
        })
    }

    /// Returns `true` for a CAN FD frame.
    pub fn is_fd(&self) -> bool {
        self.fd
    }

    /// Returns `true` if this FD frame switches to the data bit rate.
    pub fn bit_rate_switch(&self) -> bool {
        self.brs
    }

    /// Returns `true` if this frame uses an extended (29-bit) ID.
    pub fn is_extended(&self) -> bool {
        matches!(self.id, Id::Extended(_))
    }

    /// Returns `true` if this is a remote frame (RTR = 1).
    pub fn is_remote_frame(&self) -> bool {
        self.kind == FrameKind::RemoteFrame
    }

    /// Returns this frame's identifier.
    pub fn id(&self) -> Id {
        self.id
    }

    /// Returns the number of data bytes (for FD frames, not the DLC code).
    pub fn dlc(&self) -> usize {
        self.length
    }

    /// When a received frame left the receive FIFO, which in async mode is
    /// in the FlexCAN interrupt handler. `None` for frames built to send.
    pub fn timestamp(&self) -> Option<embassy_time::Instant> {
        self.timestamp.map(embassy_time::Instant::from_ticks)
    }

    /// Returns this frame's payload bytes (empty for remote frames).
    pub fn data(&self) -> &[u8] {
        match self.kind {
            FrameKind::RemoteFrame => &[],
            FrameKind::DataFrame => &self.data[..self.length],
        }
    }
}

impl embedded_can::Frame for Frame {
    fn new(id: impl Into<embedded_can::Id>, data: &[u8]) -> Option<Self> {
        Self::new(id.into(), data)
    }
    fn new_remote(id: impl Into<embedded_can::Id>, dlc: usize) -> Option<Self> {
        Self::new_remote(id.into(), dlc)
    }
    fn is_extended(&self) -> bool {
        Self::is_extended(self)
    }
    fn is_remote_frame(&self) -> bool {
        Self::is_remote_frame(self)
    }
    fn id(&self) -> embedded_can::Id {
        Self::id(self).into()
    }
    fn dlc(&self) -> usize {
        Self::dlc(self)
    }
    fn data(&self) -> &[u8] {
        Self::data(self)
    }
}
