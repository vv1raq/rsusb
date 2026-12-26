//! ST-Link V2/V3 probe driver (SWD/JTAG transport).
//!
//! This module provides the USB transport and command framing. Higher-level SWD
//! debug operations (AHB-AP/DP reads, flash programming) can be layered on top.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::device::{UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, UsbError};

/// STMicroelectronics vendor ID.
pub const VID_ST: u16 = 0x0483;
/// ST-Link V2 PID.
pub const PID_STLINK_V2: u16 = 0x3748;
/// ST-Link V2-1 PID.
pub const PID_STLINK_V2_1: u16 = 0x374B;
/// ST-Link V3 PID (composite; debug interface varies).
pub const PID_STLINK_V3: u16 = 0x374F;

/// ST-Link mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// SWD.
    Swd,
    /// JTAG.
    Jtag,
}

/// ST-Link error.
#[derive(Debug, thiserror::Error)]
pub enum StLinkError {
    /// USB error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Command returned error status.
    #[error("st-link status: {0:#04x}")]
    Status(u16),
    /// Protocol/response malformed.
    #[error("protocol error: {0}")]
    Protocol(&'static str),
}

/// ST-Link USB transport.
pub struct StLink<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    timeout: Duration,
}

impl<B: Backend> StLink<B> {
    /// Open the first ST-Link device.
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, StLinkError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| {
                d.vid == VID_ST && matches!(d.pid, PID_STLINK_V2 | PID_STLINK_V2_1 | PID_STLINK_V3)
            })
            .ok_or(UsbError::NotFound("ST-Link"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open by device id.
    pub async fn open_id(
        host: &Host<B>,
        id: &usb_core::device::DeviceId,
    ) -> std::result::Result<Self, StLinkError> {
        let dev = host.open_id(id).await?.into_active().await?;
        let iface = dev.claim_interface(0).await?.activate_default().await?;
        // V2 typical endpoints: IN 0x81, OUT 0x02. V3 may differ; real impl selects by descriptor.
        let ep_in = iface.bulk_in(0x81)?;
        let ep_out = iface.bulk_out(0x02)?;
        Ok(Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            timeout: Duration::from_secs(1),
        })
    }

    /// Read ST-Link version (command 0xF1). Returns raw bytes.
    pub async fn get_version(&self) -> std::result::Result<Vec<u8>, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = 0xF1;
        self.ep_out.write_all(&cmd, self.timeout).await?;
        let mut buf = [0u8; 6];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        Ok(buf[..n].to_vec())
    }

    /// Enter SWD/JTAG mode.
    pub async fn enter_mode(&self, mode: Mode) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = 0xF2; // DEBUG_COMMAND
        cmd[1] = match mode {
            Mode::Swd => 0x30,  // ENTER_SWD
            Mode::Jtag => 0x20, // ENTER_JTAG
        };
        self.ep_out.write_all(&cmd, self.timeout).await?;
        self.read_status().await
    }

    /// Read a 32-bit DP/AP register.
    pub async fn read_debug_reg(&self, addr: u16) -> std::result::Result<u32, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = 0xF2;
        cmd[1] = 0x36; // READDEBUGREG
        cmd[2..4].copy_from_slice(&addr.to_le_bytes());
        self.ep_out.write_all(&cmd, self.timeout).await?;
        let mut buf = [0u8; 8];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 8 {
            return Err(StLinkError::Protocol("short read_debug_reg response"));
        }
        // bytes [0..2] status on V2, [4..8] value (layout varies by firmware; skeleton).
        Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]))
    }

    async fn read_status(&self) -> std::result::Result<(), StLinkError> {
        let mut buf = [0u8; 2];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 2 {
            return Err(StLinkError::Protocol("short status"));
        }
        let status = u16::from_le_bytes([buf[0], buf[1]]);
        if status == 0x80 {
            Ok(())
        } else {
            Err(StLinkError::Status(status))
        }
    }
}
