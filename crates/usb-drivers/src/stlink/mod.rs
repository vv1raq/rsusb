//! ST-Link V2/V2-1/V3 probe driver (USB transport + core debug commands).
//!
//! This module provides a production-ready USB transport for common ST-Link
//! probes and implements the core command set used for SWD/JTAG debug access:
//! version/mode/voltage queries, mode enter/exit, DP/AP register access, and
//! 32-bit memory access.
//!
//! It is intentionally lower-level than a full debug-probe stack (no SWD
//! bitbanging, no flash algorithms, no DP bank caching). Higher layers can build
//! on top of [`StLink`].
//!
//! ## Supported devices (USB PID)
//! - ST-Link/V2 (`0x3748`)
//! - ST-Link/V2-1 (`0x374B`, `0x3752` no-MSD)
//! - ST-Link/V3E / V3 variants (`0x374E`, `0x374F`, `0x3753`, `0x3754`, `0x3757`)
//!
//! V1 and DFU/bootloader-only PIDs are not supported.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::descriptors::{Dir, TransferKind};
use usb_core::device::{DeviceId, UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, UsbError};

/// STMicroelectronics vendor ID.
pub const VID_ST: u16 = 0x0483;
/// ST-Link V2 PID.
pub const PID_STLINK_V2: u16 = 0x3748;
/// ST-Link V2-1 PID.
pub const PID_STLINK_V2_1: u16 = 0x374B;
/// ST-Link V2-1 (no mass storage) PID.
pub const PID_STLINK_V2_1_NO_MSD: u16 = 0x3752;
/// ST-Link V3E PID.
pub const PID_STLINK_V3E: u16 = 0x374E;
/// ST-Link V3 (bridge / V3S) PID.
pub const PID_STLINK_V3S: u16 = 0x374F;
/// ST-Link V3 dual-VCP PID.
pub const PID_STLINK_V3_2VCP: u16 = 0x3753;
/// ST-Link V3 no-MSD PID.
pub const PID_STLINK_V3E_NO_MSD: u16 = 0x3754;
/// ST-Link V3PWR PID.
pub const PID_STLINK_V3PWR: u16 = 0x3757;

/// Known ST-Link debug-capable PIDs.
pub const SUPPORTED_PIDS: &[u16] = &[
    PID_STLINK_V2,
    PID_STLINK_V2_1,
    PID_STLINK_V2_1_NO_MSD,
    PID_STLINK_V3E,
    PID_STLINK_V3S,
    PID_STLINK_V3_2VCP,
    PID_STLINK_V3E_NO_MSD,
    PID_STLINK_V3PWR,
];

// ST-Link command bytes.
const CMD_GET_VERSION: u8 = 0xF1;
const CMD_DEBUG_COMMAND: u8 = 0xF2;
const CMD_DFU_COMMAND: u8 = 0xF3;
const CMD_DFU_EXIT: u8 = 0x07;
const CMD_GET_CURRENT_MODE: u8 = 0xF5;
const CMD_GET_TARGET_VOLTAGE: u8 = 0xF7;

// Debug subcommands (after CMD_DEBUG_COMMAND).
const DEBUG_ENTER_JTAG: u8 = 0x20;
const DEBUG_EXIT: u8 = 0x21;
const DEBUG_ENTER_SWD: u8 = 0x30;
const DEBUG_READCOREID: u8 = 0x22;
const DEBUG_GETSTATUS: u8 = 0x01;
const DEBUG_FORCEDEBUG: u8 = 0x02;
const DEBUG_RESETSYS: u8 = 0x03;
const DEBUG_READDEBUGREG: u8 = 0x36;
const DEBUG_WRITEDEBUGREG: u8 = 0x37;
const DEBUG_READMEM_32BIT: u8 = 0x07;
const DEBUG_WRITEMEM_32BIT: u8 = 0x08;

const STATUS_OK: u16 = 0x80;
const STATUS_AP_WAIT: u16 = 0x10;
const STATUS_AP_FAULT: u16 = 0x11;
const STATUS_AP_ERROR: u16 = 0x12;
const STATUS_AP_PARITY: u16 = 0x13;
const STATUS_DP_WAIT: u16 = 0x14;
const STATUS_DP_FAULT: u16 = 0x15;
const STATUS_DP_ERROR: u16 = 0x16;
const STATUS_DP_PARITY: u16 = 0x17;

/// ST-Link runtime mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StLinkMode {
    /// DFU mode.
    Dfu,
    /// Mass storage mode.
    MassStorage,
    /// Debug mode (SWD or JTAG; probe may report generic debug).
    Debug,
    /// Unknown mode.
    Unknown(u8),
}

impl StLinkMode {
    fn from_byte(v: u8) -> Self {
        match v {
            0 => Self::Dfu,
            1 => Self::MassStorage,
            2 => Self::Debug,
            other => Self::Unknown(other),
        }
    }
}

/// Requested debug transport mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DebugMode {
    /// SWD.
    Swd,
    /// JTAG.
    Jtag,
}

/// Parsed ST-Link version (from GET_VERSION response).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StLinkVersion {
    /// ST-Link hardware type (V2/V2-1/V3 encoding varies by firmware).
    pub stlink: u8,
    /// JTAG/SWD interface version.
    pub jtag: u8,
    /// SWIM interface version.
    pub swim: u8,
    /// Bridge/other API version (V2-1/V3).
    pub bridge: u8,
    /// Vendor ID reported by firmware.
    pub vid: u16,
    /// Product ID reported by firmware.
    pub pid: u16,
}

impl StLinkVersion {
    /// Parse the 6-byte GET_VERSION response.
    pub fn from_bytes(buf: &[u8]) -> std::result::Result<Self, StLinkError> {
        if buf.len() < 6 {
            return Err(StLinkError::Protocol("short version response"));
        }
        // Byte layout varies by firmware generation (V2/V2-1/V3). We expose the
        // raw version nibbles/bytes conservatively and parse PID reliably.
        let stlink = (buf[0] & 0xF0) >> 4;
        let jtag = ((buf[0] & 0x0F) << 2) | ((buf[1] & 0xC0) >> 6);
        let swim = buf[1] & 0x3F;
        let bridge = buf[3] & 0x0F;
        let pid = u16::from_le_bytes([buf[4], buf[5]]);
        Ok(Self {
            stlink,
            jtag,
            swim,
            bridge,
            vid: VID_ST,
            pid,
        })
    }
}

/// Target voltage measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TargetVoltage {
    /// ADC reading for target voltage (Vtarget).
    pub target_adc: u32,
    /// ADC reading for reference voltage (Vref).
    pub vref_adc: u32,
}

impl TargetVoltage {
    /// Convert ADC readings to millivolts (assuming 12-bit ADC, 2.4V reference scaling).
    ///
    /// Returns `None` if `vref_adc` is zero.
    pub fn millivolts(self) -> Option<u32> {
        if self.vref_adc == 0 {
            return None;
        }
        // ST formula: Vtarget = 2 * Vdd * target_adc / vref_adc, Vdd typically 3300mV
        let mv = 2u32.saturating_mul(3300).saturating_mul(self.target_adc) / self.vref_adc;
        Some(mv)
    }
}

/// ST-Link driver error.
#[derive(Debug, thiserror::Error)]
pub enum StLinkError {
    /// USB/core error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Command returned ST-Link status error.
    #[error("st-link status: {status:#04x} ({name})")]
    Status {
        /// Raw status code.
        status: u16,
        /// Human-readable status name.
        name: &'static str,
    },
    /// Protocol/response malformed.
    #[error("protocol error: {0}")]
    Protocol(&'static str),
    /// Unsupported ST-Link variant/PID.
    #[error("unsupported st-link variant: pid={pid:#06x}")]
    UnsupportedVariant {
        /// USB PID.
        pid: u16,
    },
    /// No suitable bulk endpoints found.
    #[error("no suitable bulk endpoints found")]
    NoEndpoints,
}

impl From<StLinkError> for UsbError {
    fn from(value: StLinkError) -> Self {
        match value {
            StLinkError::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

/// ST-Link endpoint layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct EndpointLayout {
    ep_out: u8,
    ep_in: u8,
    #[allow(dead_code)]
    ep_trace: u8,
}

fn endpoint_layout_for_pid(pid: u16) -> Option<EndpointLayout> {
    match pid {
        PID_STLINK_V2 => Some(EndpointLayout {
            ep_out: 0x02,
            ep_in: 0x81,
            ep_trace: 0x83,
        }),
        PID_STLINK_V2_1 | PID_STLINK_V2_1_NO_MSD => Some(EndpointLayout {
            ep_out: 0x01,
            ep_in: 0x81,
            ep_trace: 0x82,
        }),
        PID_STLINK_V3E
        | PID_STLINK_V3S
        | PID_STLINK_V3_2VCP
        | PID_STLINK_V3E_NO_MSD
        | PID_STLINK_V3PWR => Some(EndpointLayout {
            ep_out: 0x01,
            ep_in: 0x81,
            ep_trace: 0x82,
        }),
        _ => None,
    }
}

fn status_name(status: u16) -> &'static str {
    match status {
        STATUS_OK => "OK",
        STATUS_AP_WAIT => "AP_WAIT",
        STATUS_AP_FAULT => "AP_FAULT",
        STATUS_AP_ERROR => "AP_ERROR",
        STATUS_AP_PARITY => "AP_PARITY",
        STATUS_DP_WAIT => "SWD_DP_WAIT",
        STATUS_DP_FAULT => "SWD_DP_FAULT",
        STATUS_DP_ERROR => "SWD_DP_ERROR",
        STATUS_DP_PARITY => "SWD_DP_PARITY",
        0x01 => "UNKNOWN_ERROR",
        0x02 => "PROTOCOL_ERROR",
        0x04 => "CMD_NOT_FOUND",
        0x08 => "ACCESS_DENIED",
        0x0C => "COM_FREQ_ERROR",
        0x0D => "USB_ERROR",
        0x18 => "JTAG_UNKNOWN_JTAG_CHAIN",
        0x19 => "JTAG_NO_DEVICE_CONNECTED",
        0x1A => "JTAG_INTERNAL_ERROR",
        0x20 => "NO_DEVICE_CONNECTED",
        _ => "UNKNOWN",
    }
}

fn status_result(status: u16) -> std::result::Result<(), StLinkError> {
    if status == STATUS_OK {
        Ok(())
    } else {
        Err(StLinkError::Status {
            status,
            name: status_name(status),
        })
    }
}

/// ST-Link USB transport.
pub struct StLink<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    timeout: Duration,
    pid: u16,
}

impl<B: Backend> StLink<B> {
    /// Open the first supported ST-Link device.
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, StLinkError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_ST && SUPPORTED_PIDS.contains(&d.pid))
            .ok_or(UsbError::NotFound("ST-Link"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open an ST-Link by stable runtime device id.
    pub async fn open_id(host: &Host<B>, id: &DeviceId) -> std::result::Result<Self, StLinkError> {
        let dev = host.open_id(id).await?.into_active().await?;
        let pid = dev.info().pid;
        if dev.info().vid != VID_ST || !SUPPORTED_PIDS.contains(&pid) {
            return Err(StLinkError::UnsupportedVariant { pid });
        }

        let iface = dev.claim_interface(0).await?.activate_default().await?;
        let (ep_out_addr, ep_in_addr) = resolve_endpoints(&iface, pid)?;
        let ep_in = iface.bulk_in(ep_in_addr)?;
        let ep_out = iface.bulk_out(ep_out_addr)?;

        Ok(Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            timeout: Duration::from_secs(1),
            pid,
        })
    }

    /// Open an ST-Link by serial number.
    pub async fn open_by_serial(
        host: &Host<B>,
        serial: &str,
    ) -> std::result::Result<Self, StLinkError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| {
                d.vid == VID_ST
                    && SUPPORTED_PIDS.contains(&d.pid)
                    && d.serial.as_deref() == Some(serial)
            })
            .ok_or(UsbError::NotFound("ST-Link with matching serial"))?;
        Self::open_id(host, &info.id).await
    }

    /// USB PID of the opened probe.
    pub fn pid(&self) -> u16 {
        self.pid
    }

    /// Set command transfer timeout.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Read ST-Link version (command 0xF1). Returns raw 6-byte response.
    pub async fn get_version_raw(&self) -> std::result::Result<[u8; 6], StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_GET_VERSION;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 6];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 6 {
            return Err(StLinkError::Protocol("short version response"));
        }
        Ok(buf)
    }

    /// Read and parse ST-Link version.
    pub async fn get_version(&self) -> std::result::Result<StLinkVersion, StLinkError> {
        let raw = self.get_version_raw().await?;
        StLinkVersion::from_bytes(&raw)
    }

    /// Read current ST-Link mode.
    pub async fn current_mode(&self) -> std::result::Result<StLinkMode, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_GET_CURRENT_MODE;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 2];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 2 {
            return Err(StLinkError::Protocol("short mode response"));
        }
        Ok(StLinkMode::from_byte(buf[0]))
    }

    /// Read target voltage ADC values (command 0xF7).
    pub async fn get_target_voltage(&self) -> std::result::Result<TargetVoltage, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_GET_TARGET_VOLTAGE;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 8];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 8 {
            return Err(StLinkError::Protocol("short target voltage response"));
        }
        let vref_adc = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        let target_adc = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        Ok(TargetVoltage {
            target_adc,
            vref_adc,
        })
    }

    /// Read target voltage in millivolts.
    pub async fn get_target_voltage_millivolts(&self) -> std::result::Result<u32, StLinkError> {
        let v = self.get_target_voltage().await?;
        v.millivolts().ok_or(StLinkError::Protocol(
            "invalid target voltage reference (0)",
        ))
    }

    /// Exit DFU mode (for probes currently in DFU mode).
    pub async fn exit_dfu(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DFU_COMMAND;
        cmd[1] = CMD_DFU_EXIT;
        self.write_cmd(&cmd).await
    }

    /// Enter SWD or JTAG debug mode.
    pub async fn enter_debug(&self, mode: DebugMode) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = match mode {
            DebugMode::Swd => DEBUG_ENTER_SWD,
            DebugMode::Jtag => DEBUG_ENTER_JTAG,
        };
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Exit debug mode.
    pub async fn exit_debug(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_EXIT;
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Read the core ID (SWD DPIDR / JTAG IDCODE path, command 0xF2 0x22).
    pub async fn read_core_id(&self) -> std::result::Result<u32, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_READCOREID;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 8];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 8 {
            return Err(StLinkError::Protocol("short read_core_id response"));
        }
        let status = u16::from_le_bytes([buf[0], buf[1]]);
        status_result(status)?;
        Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]))
    }

    /// Read a 32-bit DP/AP debug register.
    pub async fn read_debug_reg(&self, addr: u16) -> std::result::Result<u32, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_READDEBUGREG;
        cmd[2..4].copy_from_slice(&addr.to_le_bytes());
        self.write_cmd(&cmd).await?;

        let mut buf = [0u8; 8];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 8 {
            return Err(StLinkError::Protocol("short read_debug_reg response"));
        }
        let status = u16::from_le_bytes([buf[0], buf[1]]);
        status_result(status)?;
        Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]))
    }

    /// Write a 32-bit DP/AP debug register.
    pub async fn write_debug_reg(
        &self,
        addr: u16,
        value: u32,
    ) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_WRITEDEBUGREG;
        cmd[2..4].copy_from_slice(&addr.to_le_bytes());
        cmd[4..8].copy_from_slice(&value.to_le_bytes());
        self.write_cmd(&cmd).await?;
        // V2 returns 2-byte status.
        self.read_status().await
    }

    /// Read a 32-bit memory word (ST-Link READMEM_32BIT command).
    ///
    /// `addr` must be 32-bit aligned.
    pub async fn read_mem32(&self, addr: u32) -> std::result::Result<u32, StLinkError> {
        if addr % 4 != 0 {
            return Err(StLinkError::Protocol(
                "read_mem32 address must be 4-byte aligned",
            ));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_READMEM_32BIT;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..8].copy_from_slice(&4u16.to_le_bytes());
        self.write_cmd(&cmd).await?;

        let mut buf = [0u8; 8];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 8 {
            return Err(StLinkError::Protocol("short read_mem32 response"));
        }
        // Some firmware variants prepend status; others return raw data.
        // Heuristic: if bytes[0..2] look like a known ST-Link status, treat as
        // [status:u16][reserved:u16][value:u32]. Otherwise treat as raw u32.
        let maybe_status = u16::from_le_bytes([buf[0], buf[1]]);
        let known_status = matches!(
            maybe_status,
            STATUS_OK
                | STATUS_AP_WAIT
                | STATUS_AP_FAULT
                | STATUS_AP_ERROR
                | STATUS_AP_PARITY
                | STATUS_DP_WAIT
                | STATUS_DP_FAULT
                | STATUS_DP_ERROR
                | STATUS_DP_PARITY
                | 0x01
                | 0x02
                | 0x04
                | 0x08
                | 0x0C
                | 0x0D
                | 0x18
                | 0x19
                | 0x1A
                | 0x20
        );
        if known_status {
            status_result(maybe_status)?;
            return Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]));
        }
        Ok(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]))
    }

    /// Write a 32-bit memory word (ST-Link WRITEMEM_32BIT command).
    ///
    /// `addr` must be 32-bit aligned.
    pub async fn write_mem32(&self, addr: u32, value: u32) -> std::result::Result<(), StLinkError> {
        if addr % 4 != 0 {
            return Err(StLinkError::Protocol(
                "write_mem32 address must be 4-byte aligned",
            ));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_WRITEMEM_32BIT;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..8].copy_from_slice(&4u16.to_le_bytes());
        self.write_cmd(&cmd).await?;
        self.ep_out
            .write_all(&value.to_le_bytes(), self.timeout)
            .await?;
        self.read_status().await
    }

    /// Force debug (halt core) - DEBUG FORCEDEBUG.
    pub async fn force_debug(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_FORCEDEBUG;
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Reset target system (DEBUG RESETSYS).
    pub async fn reset_target(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_RESETSYS;
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Read debug status (DEBUG GETSTATUS).
    pub async fn debug_status(&self) -> std::result::Result<u16, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_GETSTATUS;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 2];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 2 {
            return Err(StLinkError::Protocol("short debug status response"));
        }
        Ok(u16::from_le_bytes([buf[0], buf[1]]))
    }

    async fn write_cmd(&self, cmd: &[u8; 16]) -> std::result::Result<(), StLinkError> {
        self.ep_out.write_all(cmd, self.timeout).await?;
        Ok(())
    }

    async fn read_status(&self) -> std::result::Result<(), StLinkError> {
        let mut buf = [0u8; 2];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 2 {
            return Err(StLinkError::Protocol("short status response"));
        }
        let status = u16::from_le_bytes([buf[0], buf[1]]);
        status_result(status)
    }
}

fn resolve_endpoints<B: Backend>(
    iface: &Interface<B, iface_state::Claimed>,
    pid: u16,
) -> std::result::Result<(u8, u8), StLinkError> {
    // Prefer PID-known layout when present.
    if let Some(layout) = endpoint_layout_for_pid(pid) {
        let has_out = iface.descriptor().endpoints.iter().any(|ep| {
            ep.address == layout.ep_out && ep.kind == TransferKind::Bulk && ep.direction == Dir::Out
        });
        let has_in = iface.descriptor().endpoints.iter().any(|ep| {
            ep.address == layout.ep_in && ep.kind == TransferKind::Bulk && ep.direction == Dir::In
        });
        if has_out && has_in {
            return Ok((layout.ep_out, layout.ep_in));
        }
        // Fall through to descriptor scan for odd firmware/interface layouts.
    }

    let mut ep_in: Option<u8> = None;
    let mut ep_out: Option<u8> = None;
    for ep in &iface.descriptor().endpoints {
        match (ep.direction, ep.kind) {
            (Dir::In, TransferKind::Bulk) if ep_in.is_none() => ep_in = Some(ep.address),
            (Dir::Out, TransferKind::Bulk) if ep_out.is_none() => ep_out = Some(ep.address),
            _ => {}
        }
    }
    match (ep_out, ep_in) {
        (Some(out_addr), Some(in_addr)) => Ok((out_addr, in_addr)),
        _ => Err(StLinkError::NoEndpoints),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use usb_core::descriptors::{Dir, TransferKind};
    use usb_core::mock::{MockBackend, ep, simple_device};

    fn build_stlink_v2() -> (MockBackend, usb_core::device::DeviceId) {
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x02, TransferKind::Bulk, Dir::Out, 64),
            ep(0x83, TransferKind::Bulk, Dir::In, 64),
        ];
        let mut dev = simple_device(VID_ST, PID_STLINK_V2, endpoints);
        // get_version response
        dev = dev.push_control_in_response(vec![]); // not used (stlink uses bulk, not control)
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    #[tokio::test]
    async fn open_first_v2() {
        let (backend, _id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_first(&host).await.unwrap();
        assert_eq!(st.pid(), PID_STLINK_V2);
    }

    #[tokio::test]
    async fn get_version_reads_bulk() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in
            .mock_pipe()
            .push(vec![0x31, 0x43, 0x00, 0x00, 0x48, 0x37]); // sample-like
        let raw = st.get_version_raw().await.unwrap();
        assert_eq!(raw[0], 0x31);
        assert_eq!(raw[4], 0x48);
        assert_eq!(raw[5], 0x37);

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0][0], CMD_GET_VERSION);
        assert_eq!(out[0].len(), 16);
    }

    #[tokio::test]
    async fn enter_swd_checks_status() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // OK status
        st.enter_debug(DebugMode::Swd).await.unwrap();

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][0], CMD_DEBUG_COMMAND);
        assert_eq!(out[0][1], DEBUG_ENTER_SWD);
    }

    #[tokio::test]
    async fn read_debug_reg_parses_status_and_value() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0x00, 0x00, 0x00, 0xEF, 0xBE, 0xAD, 0xDE]);
        let v = st.read_debug_reg(0x0C).await.unwrap();
        assert_eq!(v, 0xDEADBEEF);

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][0], CMD_DEBUG_COMMAND);
        assert_eq!(out[0][1], DEBUG_READDEBUGREG);
        assert_eq!(out[0][2], 0x0C);
        assert_eq!(out[0][3], 0x00);
    }

    #[tokio::test]
    async fn write_debug_reg_sends_value_and_checks_status() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x80, 0x00]);
        st.write_debug_reg(0x04, 0xA2000000).await.unwrap();

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][0], CMD_DEBUG_COMMAND);
        assert_eq!(out[0][1], DEBUG_WRITEDEBUGREG);
        assert_eq!(&out[0][4..8], &0xA2000000u32.to_le_bytes());
    }

    #[tokio::test]
    async fn read_mem32_sends_command_and_returns_data() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in
            .mock_pipe()
            .push(vec![0x78, 0x56, 0x34, 0x12, 0, 0, 0, 0]);
        let v = st.read_mem32(0x2000_0000).await.unwrap();
        assert_eq!(v, 0x12345678);

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][1], DEBUG_READMEM_32BIT);
        assert_eq!(&out[0][2..6], &0x2000_0000u32.to_le_bytes());
        assert_eq!(&out[0][6..8], &4u16.to_le_bytes());
    }

    #[tokio::test]
    async fn write_mem32_writes_data_and_status() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x80, 0x00]);
        st.write_mem32(0x2000_0010, 0xDEAD_BEEF).await.unwrap();

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out.len(), 2);
        assert_eq!(out[0][1], DEBUG_WRITEMEM_32BIT);
        assert_eq!(&out[0][2..6], &0x2000_0010u32.to_le_bytes());
        assert_eq!(&out[1], &0xDEAD_BEEFu32.to_le_bytes());
    }

    #[tokio::test]
    async fn status_error_is_reported() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x11, 0x00]); // AP_FAULT
        let err = st.enter_debug(DebugMode::Swd).await.unwrap_err();
        match err {
            StLinkError::Status { status, name } => {
                assert_eq!(status, STATUS_AP_FAULT);
                assert_eq!(name, "AP_FAULT");
            }
            other => panic!("unexpected: {other:?}"),
        }
    }

    #[tokio::test]
    async fn target_voltage_decodes() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // vref_adc=4095, target_adc=2048
        let mut resp = vec![0u8; 8];
        resp[0..4].copy_from_slice(&4095u32.to_le_bytes());
        resp[4..8].copy_from_slice(&2048u32.to_le_bytes());
        st.ep_in.mock_pipe().push(resp);

        let v = st.get_target_voltage().await.unwrap();
        assert_eq!(v.vref_adc, 4095);
        assert_eq!(v.target_adc, 2048);
        let mv = v.millivolts().unwrap();
        assert!(mv > 3200 && mv < 3400, "mv={mv}");
    }

    #[test]
    fn version_parse() {
        let raw = [0x31, 0x43, 0x00, 0x04, 0x48, 0x37];
        let v = StLinkVersion::from_bytes(&raw).unwrap();
        assert_eq!(v.pid, 0x3748);
        assert_eq!(v.vid, VID_ST);
        assert_eq!(v.stlink, 0x03);
        assert_eq!(v.jtag, 0x05);
    }

    #[test]
    fn endpoint_layouts() {
        assert_eq!(endpoint_layout_for_pid(PID_STLINK_V2).unwrap().ep_out, 0x02);
        assert_eq!(
            endpoint_layout_for_pid(PID_STLINK_V2_1).unwrap().ep_out,
            0x01
        );
        assert_eq!(
            endpoint_layout_for_pid(PID_STLINK_V3E).unwrap().ep_trace,
            0x82
        );
    }
}
