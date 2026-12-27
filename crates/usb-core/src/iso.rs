//! Isochronous transfer primitives.
//!
//! Isochronous endpoints are scheduled by the host controller; the driver must
//! keep a ring of in-flight URBs/packets to avoid gaps. This module models the
//! buffer layout and per-packet status. A concrete backend binds this to
//! platform primitives (Linux usbfs URBs, Windows WinUSB isoch, macOS IOUSBHost).

use crate::error::{Result, UsbError};

/// Per-packet status reported by the controller/backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum IsoPacketStatus {
    /// Packet completed successfully.
    Ok,
    /// Packet was missed by the controller/scheduler (timing overrun/underrun).
    Missed,
    /// Bus transaction error (CRC/timeout/babble).
    TransactionError,
    /// Transfer was cancelled.
    Cancelled,
}

/// Policy for handling missed packets reported by the backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IsoMissedPolicy {
    /// Report missed packets to the caller and continue resubmitting buffers.
    #[default]
    Report,
    /// Treat a missed packet as a stream error (`UsbError::Protocol`).
    FailStream,
}

/// One packet within an isochronous transfer buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsoPacket {
    /// Byte offset into the buffer.
    pub offset: usize,
    /// Actual bytes transferred.
    pub actual_len: usize,
    /// Requested bytes for this packet.
    pub requested_len: usize,
    /// Completion status.
    pub status: IsoPacketStatus,
}

/// A fixed-layout isochronous IN buffer.
///
/// Layout is immutable after creation so it can be resubmitted without
/// reallocation. The buffer owns a contiguous region sized to
/// `packets_per_urb * packet_size`.
#[derive(Debug)]
pub struct IsoInBuffer {
    data: Box<[u8]>,
    packets: Vec<IsoPacket>,
    packet_size: usize,
}

impl IsoInBuffer {
    /// Allocate a buffer for `packets_per_urb` packets of `packet_size` bytes.
    pub fn new(packets_per_urb: usize, packet_size: usize) -> Result<Self> {
        if packets_per_urb == 0 || packet_size == 0 {
            return Err(UsbError::Buffer("iso buffer must have non-zero size"));
        }
        let total = packets_per_urb
            .checked_mul(packet_size)
            .ok_or(UsbError::Buffer("iso buffer size overflow"))?;
        let mut packets = Vec::with_capacity(packets_per_urb);
        for i in 0..packets_per_urb {
            packets.push(IsoPacket {
                offset: i * packet_size,
                actual_len: 0,
                requested_len: packet_size,
                status: IsoPacketStatus::Missed,
            });
        }
        Ok(Self {
            data: vec![0u8; total].into_boxed_slice(),
            packets,
            packet_size,
        })
    }

    /// Raw contiguous data.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// Mutable raw contiguous data (used by backend to fill).
    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }

    /// Packet metadata.
    pub fn packets(&self) -> &[IsoPacket] {
        &self.packets
    }

    /// Mutable packet metadata (used by backend to report status).
    pub fn packets_mut(&mut self) -> &mut [IsoPacket] {
        &mut self.packets
    }

    /// Iterate over received packet payloads and statuses.
    pub fn iter(&self) -> impl Iterator<Item = (&[u8], IsoPacketStatus)> + '_ {
        self.packets.iter().map(move |p| {
            let end = p.offset.saturating_add(p.actual_len).min(self.data.len());
            let start = p.offset.min(end);
            (&self.data[start..end], p.status)
        })
    }

    /// Packet size.
    pub fn packet_size(&self) -> usize {
        self.packet_size
    }

    /// Reset metadata before resubmission.
    pub fn reset(&mut self) {
        for p in &mut self.packets {
            p.actual_len = 0;
            p.status = IsoPacketStatus::Missed;
        }
    }
}

/// A fixed-layout isochronous OUT buffer.
///
/// Each packet carries `requested_len` bytes from the contiguous data region.
/// Backends update `actual_len`/`status` after completion.
#[derive(Debug)]
pub struct IsoOutBuffer {
    data: Box<[u8]>,
    packets: Vec<IsoPacket>,
    packet_size: usize,
}

impl IsoOutBuffer {
    /// Allocate a buffer for `packets_per_urb` packets of `packet_size` bytes.
    pub fn new(packets_per_urb: usize, packet_size: usize) -> Result<Self> {
        if packets_per_urb == 0 || packet_size == 0 {
            return Err(UsbError::Buffer("iso buffer must have non-zero size"));
        }
        let total = packets_per_urb
            .checked_mul(packet_size)
            .ok_or(UsbError::Buffer("iso buffer size overflow"))?;
        let mut packets = Vec::with_capacity(packets_per_urb);
        for i in 0..packets_per_urb {
            packets.push(IsoPacket {
                offset: i * packet_size,
                actual_len: 0,
                requested_len: packet_size,
                status: IsoPacketStatus::Missed,
            });
        }
        Ok(Self {
            data: vec![0u8; total].into_boxed_slice(),
            packets,
            packet_size,
        })
    }

    /// Raw contiguous data.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// Mutable raw contiguous data (fill before submit).
    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }

    /// Packet metadata.
    pub fn packets(&self) -> &[IsoPacket] {
        &self.packets
    }

    /// Mutable packet metadata.
    pub fn packets_mut(&mut self) -> &mut [IsoPacket] {
        &mut self.packets
    }

    /// Iterate over packet payload slices and statuses.
    pub fn iter(&self) -> impl Iterator<Item = (&[u8], IsoPacketStatus)> + '_ {
        self.packets.iter().map(move |p| {
            let end = p
                .offset
                .saturating_add(p.requested_len)
                .min(self.data.len());
            let start = p.offset.min(end);
            (&self.data[start..end], p.status)
        })
    }

    /// Packet size.
    pub fn packet_size(&self) -> usize {
        self.packet_size
    }

    /// Reset metadata before resubmission.
    pub fn reset(&mut self) {
        for p in &mut self.packets {
            p.actual_len = 0;
            p.status = IsoPacketStatus::Missed;
        }
    }
}
