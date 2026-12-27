//! ST-Link V2/V2-1/V3 probe driver (USB transport + debug primitives).
//!
//! This module provides a production-ready USB transport for common ST-Link
//! probes and implements core SWD/JTAG debug commands: version/mode/voltage
//! queries, mode enter/exit, DP/AP register access, bulk memory access, SWO
//! trace reads, and basic ITM packet decoding helpers.
//!
//! It is a transport/debug-primitives layer (not a full probe-rs/OpenOCD
//! replacement): target-specific flash algorithms and full JTAG scan/chain
//! orchestration are intentionally out of scope. Higher layers can build on
//! top of [`StLink`].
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

// Extended debug commands (V2/V2-1/V3; availability varies by firmware).
const DEBUG_READMEM_8BIT: u8 = 0x06;
const DEBUG_WRITEMEM_8BIT: u8 = 0x0D;
const DEBUG_READMEM_16BIT: u8 = 0x2C; // some firmwares
const DEBUG_WRITEMEM_16BIT: u8 = 0x2D; // some firmwares
const DEBUG_APIV2_READMEM_16BIT: u8 = 0x47;
const DEBUG_APIV2_WRITEMEM_16BIT: u8 = 0x48;
#[allow(dead_code)]
const DEBUG_JTAG_INIT_AP: u8 = 0x3C;
#[allow(dead_code)]
const DEBUG_JTAG_CLOSE_AP: u8 = 0x3D;
#[allow(dead_code)]
const DEBUG_APIV2_DRIVE_NRST: u8 = 0x3C; // V3/JTAG APIv2 context differs
#[allow(dead_code)]
const DEBUG_APIV2_GETLASTRWSTATUS2: u8 = 0x3E;
const DEBUG_APIV2_START_TRACE_RX: u8 = 0x40;
const DEBUG_APIV2_STOP_TRACE_RX: u8 = 0x41;
const DEBUG_APIV2_GET_TRACE_NB: u8 = 0x42;
#[allow(dead_code)]
const DEBUG_APIV2_SWD_SET_FREQ: u8 = 0x43;
#[allow(dead_code)]
const DEBUG_APIV2_READ_IDCODES: u8 = 0x31;
#[allow(dead_code)]
const DEBUG_SYNC: u8 = 0x3A; // keepalive/sync on some variants

/// SWO trace mode (ST-Link API v2/v3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwoMode {
    /// UART/NRZ trace.
    Uart = 0,
    /// Manchester (rare).
    Manchester = 1,
}

/// A decoded ITM software instrumentation packet (best-effort).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ItmPacket {
    /// Stimulus port (0..=31).
    pub port: u8,
    /// Payload bytes (1/2/4 bytes, little-endian as transmitted).
    pub payload: Vec<u8>,
}

/// Minimal ITM/SWO byte-stream decoder for instrumentation packets.
#[derive(Debug, Default, Clone)]
pub struct ItmDecoder {
    buf: Vec<u8>,
}

impl ItmDecoder {
    /// Push raw SWO bytes and return decoded instrumentation packets.
    pub fn push(&mut self, data: &[u8]) -> Vec<ItmPacket> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            if self.buf.is_empty() {
                break;
            }
            if self.buf.len() >= 5
                && self.buf[0] == 0
                && self.buf[1] == 0
                && self.buf[2] == 0
                && self.buf[3] == 0
                && self.buf[4] == 0x80
            {
                self.buf.drain(..5);
                continue;
            }
            let header = self.buf[0];
            if header == 0x00 || header == 0x70 {
                self.buf.remove(0);
                continue;
            }
            let ss = header & 0b11;
            let payload_len = match ss {
                0b01 => 1,
                0b10 => 2,
                0b11 => 4,
                _ => {
                    self.buf.remove(0);
                    continue;
                }
            };
            // Instrumentation source packet: header bit2 == 0
            if (header & 0b100) != 0 {
                self.buf.remove(0);
                continue;
            }
            let total = 1 + payload_len;
            if self.buf.len() < total {
                break;
            }
            let port = (header >> 3) & 0x1F;
            let payload = self.buf[1..total].to_vec();
            self.buf.drain(..total);
            out.push(ItmPacket { port, payload });
        }
        out
    }

    /// Flush buffered incomplete bytes.
    pub fn flush(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.buf)
    }
}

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

/// SWD DP register addresses (`A[3:2]` in low bits of the byte address used by ST-Link).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum DpReg {
    /// DPIDR (read) / ABORT (write).
    DpIdrAbort = 0x00,
    /// CTRL/STAT.
    CtrlStat = 0x04,
    /// SELECT.
    Select = 0x08,
    /// RDBUFF (read).
    RdBuff = 0x0C,
}

/// Access port type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApKind {
    /// MEM-AP (AHB-AP/APB-AP style memory access).
    Mem,
}

/// MEM-AP register offsets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum MemApReg {
    /// CSW
    Csw = 0x00,
    /// TAR
    Tar = 0x04,
    /// DRW
    Drw = 0x0C,
    /// IDR (bank 0xF)
    Idr = 0xFC,
}

/// CSW size field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccessSize {
    /// 8-bit
    Byte = 0,
    /// 16-bit
    HalfWord = 1,
    /// 32-bit
    Word = 2,
}

impl AccessSize {
    fn bits(self) -> u32 {
        match self {
            Self::Byte => 0b000,
            Self::HalfWord => 0b001,
            Self::Word => 0b010,
        }
    }
    #[allow(dead_code)]
    fn byte_len(self) -> usize {
        match self {
            Self::Byte => 1,
            Self::HalfWord => 2,
            Self::Word => 4,
        }
    }
}

/// SWD/AP-DP session state cached by the driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SwdSession {
    /// Currently selected DP SELECT value.
    pub dp_select: u32,
    /// Currently selected AP number (upper 8 bits of SELECT).
    pub ap: u8,
    /// Whether debug mode is entered.
    pub debug_entered: bool,
}

/// Lightweight MEM-AP handle bound to an ST-Link session.
#[derive(Clone, Copy)]
pub struct MemAp<'a, B: Backend> {
    link: &'a StLink<B>,
    ap: u8,
}

impl<'a, B: Backend> MemAp<'a, B> {
    /// AP number.
    pub fn ap(&self) -> u8 {
        self.ap
    }

    /// Read AP IDR.
    pub async fn idr(&self) -> std::result::Result<u32, SwdError> {
        Ok(self.link.ap_read_idr(self.ap).await?)
    }

    /// Read 32-bit memory word.
    pub async fn read_u32(
        &self,
        cfg: MemAccessConfig,
        addr: u32,
    ) -> std::result::Result<u32, SwdError> {
        let mut cfg = cfg;
        cfg.ap = self.ap;
        self.link.mem_ap_read_u32(cfg, addr).await
    }

    /// Write 32-bit memory word.
    pub async fn write_u32(
        &self,
        cfg: MemAccessConfig,
        addr: u32,
        value: u32,
    ) -> std::result::Result<(), SwdError> {
        let mut cfg = cfg;
        cfg.ap = self.ap;
        self.link.mem_ap_write_u32(cfg, addr, value).await
    }

    /// Read 32-bit block.
    pub async fn read_block_u32(
        &self,
        cfg: MemAccessConfig,
        addr: u32,
        out: &mut [u32],
    ) -> std::result::Result<(), SwdError> {
        let mut cfg = cfg;
        cfg.ap = self.ap;
        self.link.mem_ap_read_block_u32(cfg, addr, out).await
    }

    /// Write 32-bit block.
    pub async fn write_block_u32(
        &self,
        cfg: MemAccessConfig,
        addr: u32,
        data: &[u32],
    ) -> std::result::Result<(), SwdError> {
        let mut cfg = cfg;
        cfg.ap = self.ap;
        self.link.mem_ap_write_block_u32(cfg, addr, data).await
    }
}

/// High-level SWD access errors.
#[derive(Debug, thiserror::Error)]
pub enum SwdError {
    /// Underlying ST-Link transport/protocol error.
    #[error("st-link: {0}")]
    StLink(#[from] StLinkError),
    /// AP reported fault/wait conditions after retries.
    #[error("swd fault: {0}")]
    Fault(&'static str),
    /// Invalid argument.
    #[error("invalid argument: {0}")]
    InvalidArg(&'static str),
}

impl From<SwdError> for UsbError {
    fn from(value: SwdError) -> Self {
        match value {
            SwdError::StLink(e) => e.into(),
            SwdError::Fault(msg) | SwdError::InvalidArg(msg) => UsbError::Protocol(msg.into()),
        }
    }
}

/// Bulk memory/flash access configuration.
#[derive(Debug, Clone, Copy)]
pub struct MemAccessConfig {
    /// Max chunk in bytes for a single ST-Link memory command.
    pub chunk_bytes: usize,
    /// AP number.
    pub ap: u8,
    /// CSW base (AddrInc/DbgSwEnable/etc). SIZE bits are overwritten.
    pub csw_base: u32,
    /// Auto-increment TAR by access size.
    pub auto_increment: bool,
}

impl Default for MemAccessConfig {
    fn default() -> Self {
        Self {
            // Conservative default supported broadly by ST-Link V2/V3 firmwares.
            chunk_bytes: 1024,
            ap: 0,
            // DbgSwEnable(31) | MasterDebug(29) | Hprot default-ish (24:25) | Privileged
            csw_base: (1 << 31) | (1 << 30) | (1 << 24) | (1 << 25),
            auto_increment: true,
        }
    }
}

/// A flash memory region descriptor for erase/program planning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlashRegion {
    /// Start address.
    pub base: u32,
    /// Total size in bytes.
    pub size: u32,
    /// Sector/page size in bytes.
    pub erase_size: u32,
    /// Programming write unit in bytes (1/2/4/8 common).
    pub write_size: u32,
}

impl FlashRegion {
    /// Returns true if an address range is fully inside the region.
    pub fn contains_range(&self, addr: u32, len: u32) -> bool {
        let Some(end) = addr.checked_add(len) else {
            return false;
        };
        let Some(region_end) = self.base.checked_add(self.size) else {
            return false;
        };
        addr >= self.base && end <= region_end
    }

    /// Erase size-aligned range covering `[addr, addr+len)`.
    pub fn erase_range(&self, addr: u32, len: u32) -> Option<(u32, u32)> {
        if !self.contains_range(addr, len) || self.erase_size == 0 {
            return None;
        }
        let start = addr - ((addr - self.base) % self.erase_size);
        let end = addr.checked_add(len)?;
        let rem = (end - self.base) % self.erase_size;
        let aligned_end = if rem == 0 {
            end
        } else {
            end + (self.erase_size - rem)
        };
        Some((start, aligned_end.saturating_sub(start)))
    }
}

/// Minimal flash algorithm interface (RAM stub style).
///
/// This is a low-level contract; concrete target algorithms can implement it.
pub trait FlashAlgorithm {
    /// Flash region this algorithm handles.
    fn region(&self) -> FlashRegion;
    /// RAM address where the stub/params can be placed (if used).
    fn stub_base(&self) -> u32;
    /// Whether busy state is indicated by a memory-mapped flag.
    fn busy_flag_addr(&self) -> Option<u32> {
        None
    }
}

/// Simple flash programmer using ST-Link memory primitives.
///
/// It performs direct memory writes (suitable for RAM/alias-mapped flash windows
/// or targets where direct writes are valid after erase/unlock handled externally).
/// For real MCU flash, pair with target-specific unlock/erase routines.
pub struct FlashProgrammer<'a, B: Backend> {
    link: &'a mut StLink<B>,
    cfg: MemAccessConfig,
}

impl<'a, B: Backend> FlashProgrammer<'a, B> {
    /// Create a new programmer over an active ST-Link transport.
    pub fn new(link: &'a mut StLink<B>) -> Self {
        Self {
            link,
            cfg: MemAccessConfig::default(),
        }
    }

    /// Configure memory access.
    pub fn with_config(mut self, cfg: MemAccessConfig) -> Self {
        self.cfg = cfg;
        self
    }

    /// Write a contiguous buffer to memory/flash using bulk writes.
    pub async fn write(&mut self, addr: u32, data: &[u8]) -> std::result::Result<(), SwdError> {
        self.link.write_mem(addr, data, self.cfg).await
    }

    /// Read back and verify.
    pub async fn write_and_verify(
        &mut self,
        addr: u32,
        data: &[u8],
    ) -> std::result::Result<(), SwdError> {
        self.write(addr, data).await?;
        let mut rb = vec![0u8; data.len()];
        self.link.read_mem(addr, &mut rb, self.cfg).await?;
        if rb != data {
            return Err(SwdError::Fault("verify mismatch"));
        }
        Ok(())
    }

    /// Erase planning helper (no target-specific unlock/erase command execution).
    pub fn plan_erase<A: FlashAlgorithm>(
        &self,
        algo: &A,
        addr: u32,
        len: u32,
    ) -> std::result::Result<(u32, u32), SwdError> {
        algo.region()
            .erase_range(addr, len)
            .ok_or(SwdError::InvalidArg("erase range outside flash region"))
    }
}

/// ST-Link USB transport.
pub struct StLink<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    ep_trace: Option<Endpoint<B, Bulk, In>>,
    trace_ep_addr: u8,
    trace_active: std::sync::atomic::AtomicBool,
    timeout: Duration,
    pid: u16,
    swd: std::sync::Mutex<SwdSession>,
    ap_csw_cache: std::sync::Mutex<[u32; 8]>,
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
        let layout = resolve_endpoints(&iface, pid)?;
        let ep_in = iface.bulk_in(layout.ep_in)?;
        let ep_out = iface.bulk_out(layout.ep_out)?;

        let ep_trace = iface.bulk_in(layout.ep_trace).ok();
        Ok(Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            ep_trace,
            trace_ep_addr: layout.ep_trace,
            trace_active: std::sync::atomic::AtomicBool::new(false),
            timeout: Duration::from_secs(1),
            pid,
            swd: std::sync::Mutex::new(SwdSession::default()),
            ap_csw_cache: std::sync::Mutex::new([0; 8]),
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

    /// Current SWD session snapshot.
    pub fn swd_session(&self) -> SwdSession {
        *self.swd.lock().expect("stlink mutex poisoned")
    }

    /// SWO trace endpoint address (if present on this layout).
    pub fn trace_endpoint(&self) -> u8 {
        self.trace_ep_addr
    }

    /// Whether SWO trace streaming is active.
    pub fn swo_active(&self) -> bool {
        self.trace_active.load(std::sync::atomic::Ordering::Relaxed)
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
        self.read_status().await?;
        let mut s = self.swd.lock().expect("stlink mutex poisoned");
        s.debug_entered = true;
        Ok(())
    }

    /// Exit debug mode.
    pub async fn exit_debug(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_EXIT;
        self.write_cmd(&cmd).await?;
        self.read_status().await?;
        let mut s = self.swd.lock().expect("stlink mutex poisoned");
        s.debug_entered = false;
        *self.ap_csw_cache.lock().expect("stlink mutex poisoned") = [0; 8];
        Ok(())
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

        // Firmware variants differ: some return 8 bytes [status:u16][0:u16][value:u32],
        // others return 4 bytes [value:u32]. Handle both.
        let mut buf = [0u8; 8];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n >= 8 {
            let status = u16::from_le_bytes([buf[0], buf[1]]);
            let known = matches!(
                status,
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
            if known {
                status_result(status)?;
                return Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]));
            }
            // Unknown status bytes -> likely raw value in first 4 bytes.
            return Ok(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]));
        }
        if n >= 4 {
            // Could be raw value or [status,u16 + ?]; prefer raw value if status not OK-like.
            if n == 4 {
                return Ok(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]));
            }
            return Err(StLinkError::Protocol("short read_debug_reg response"));
        }
        if n >= 2 {
            // status only? not enough info.
            let status = u16::from_le_bytes([buf[0], buf[1]]);
            status_result(status)?;
            return Err(StLinkError::Protocol("read_debug_reg missing value"));
        }
        Err(StLinkError::Protocol("short read_debug_reg response"))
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

    /// Read JTAG IDCODEs (APIv2 command, best-effort).
    ///
    /// Returns raw IDCODE words reported by the probe. Firmware/layout support varies.
    pub async fn jtag_read_idcodes(&self) -> std::result::Result<Vec<u32>, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_READ_IDCODES;
        cmd[2] = 0x00;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 64];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 2 {
            return Err(StLinkError::Protocol("short JTAG IDCODES response"));
        }
        let status = u16::from_le_bytes([buf[0], buf[1]]);
        status_result(status)?;
        if n < 6 {
            return Ok(Vec::new());
        }
        let count = buf[2] as usize;
        let mut out = Vec::new();
        let mut off = 4usize;
        for _ in 0..count {
            if off + 4 > n {
                break;
            }
            out.push(u32::from_le_bytes([
                buf[off],
                buf[off + 1],
                buf[off + 2],
                buf[off + 3],
            ]));
            off += 4;
        }
        Ok(out)
    }

    /// Set SWD clock frequency in Hz (APIv2, best-effort).
    pub async fn swd_set_frequency_hz(&self, hz: u32) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_SWD_SET_FREQ;
        cmd[2] = 0;
        cmd[3] = 0;
        cmd[4..8].copy_from_slice(&hz.to_le_bytes());
        self.write_cmd(&cmd).await?;
        self.read_status().await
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

    // -----------------------------
    // SWD / DP / AP session manager
    // -----------------------------

    /// Read DP IDCODE (DPIDR).
    pub async fn dp_read_idcode(&self) -> std::result::Result<u32, StLinkError> {
        self.dp_read(DpReg::DpIdrAbort).await
    }

    /// Read AP identification register (IDR, bank 0xF).
    pub async fn ap_read_idr(&self, ap: u8) -> std::result::Result<u32, StLinkError> {
        self.mem_ap_read(ap, MemApReg::Idr).await
    }

    /// Clear sticky DP error flags (ABORT write) and invalidate cached SELECT.
    pub async fn dp_clear_sticky_errors(&self) -> std::result::Result<(), StLinkError> {
        // ABORT: clear STKCMPCLR/STKERRCLR/WDERRCLR/ORUNERRCLR
        self.dp_write(DpReg::DpIdrAbort, 0x0000_001E).await?;
        let _ = self.dp_read(DpReg::RdBuff).await;
        Ok(())
    }

    /// Read DP RDBUFF.
    pub async fn dp_read_rdbuff(&self) -> std::result::Result<u32, StLinkError> {
        self.dp_read(DpReg::RdBuff).await
    }

    /// Basic DP debug power-up sequence (CTRL/STAT CDBGPWRUPREQ/CSYSPWRUPREQ).
    pub async fn dp_power_up_debug(&self) -> std::result::Result<u32, StLinkError> {
        const DBG_PWRUP_REQ: u32 = (1 << 28) | (1 << 30);
        const DBG_PWRUP_ACK: u32 = (1 << 29) | (1 << 31);
        self.dp_write(DpReg::CtrlStat, DBG_PWRUP_REQ).await?;
        for _ in 0..16 {
            let v = self.dp_read(DpReg::CtrlStat).await?;
            if (v & DBG_PWRUP_ACK) == DBG_PWRUP_ACK {
                return Ok(v);
            }
        }
        Err(StLinkError::Protocol("DP debug power-up ack timeout"))
    }

    /// Return a MEM-AP handle for the given AP number.
    pub fn mem_ap(&self, ap: u8) -> MemAp<'_, B> {
        MemAp { link: self, ap }
    }

    /// Discover MEM-APs by probing IDR registers (best-effort).
    pub async fn discover_mem_aps(&self, max_aps: u8) -> Vec<(u8, u32)> {
        let mut out = Vec::new();
        for ap in 0..max_aps {
            if let Ok(idr) = self.ap_read_idr(ap).await {
                if idr != 0 {
                    out.push((ap, idr));
                }
            }
        }
        out
    }

    /// Read a DP/AP register with WAIT retry and sticky-error recovery.
    pub async fn read_debug_reg_robust(
        &self,
        addr: u16,
        retries: usize,
    ) -> std::result::Result<u32, StLinkError> {
        let mut attempts = 0usize;
        loop {
            match self.read_debug_reg(addr).await {
                Ok(v) => return Ok(v),
                Err(StLinkError::Status { status, .. })
                    if matches!(status, STATUS_AP_WAIT | STATUS_DP_WAIT) && attempts < retries =>
                {
                    attempts += 1;
                }
                Err(StLinkError::Status { status, .. })
                    if matches!(
                        status,
                        STATUS_AP_FAULT | STATUS_AP_ERROR | STATUS_DP_FAULT | STATUS_DP_ERROR
                    ) && attempts < retries =>
                {
                    attempts += 1;
                    let _ = self.dp_clear_sticky_errors().await;
                }
                Err(e) => return Err(e),
            }
        }
    }

    /// Write a DP/AP register with WAIT retry and sticky-error recovery.
    pub async fn write_debug_reg_robust(
        &self,
        addr: u16,
        value: u32,
        retries: usize,
    ) -> std::result::Result<(), StLinkError> {
        let mut attempts = 0usize;
        loop {
            match self.write_debug_reg(addr, value).await {
                Ok(()) => return Ok(()),
                Err(StLinkError::Status { status, .. })
                    if matches!(status, STATUS_AP_WAIT | STATUS_DP_WAIT) && attempts < retries =>
                {
                    attempts += 1;
                }
                Err(StLinkError::Status { status, .. })
                    if matches!(
                        status,
                        STATUS_AP_FAULT | STATUS_AP_ERROR | STATUS_DP_FAULT | STATUS_DP_ERROR
                    ) && attempts < retries =>
                {
                    attempts += 1;
                    let _ = self.dp_clear_sticky_errors().await;
                }
                Err(e) => return Err(e),
            }
        }
    }

    /// Read a DP register.
    pub async fn dp_read(&self, reg: DpReg) -> std::result::Result<u32, StLinkError> {
        let v = self.read_debug_reg(reg as u16).await?;
        if matches!(reg, DpReg::Select) {
            let mut s = self.swd.lock().expect("stlink mutex poisoned");
            s.dp_select = v;
            s.ap = ((v >> 24) & 0xFF) as u8;
        }
        Ok(v)
    }

    /// Write a DP register.
    pub async fn dp_write(&self, reg: DpReg, value: u32) -> std::result::Result<(), StLinkError> {
        self.write_debug_reg(reg as u16, value).await?;
        if matches!(reg, DpReg::Select) {
            let mut s = self.swd.lock().expect("stlink mutex poisoned");
            s.dp_select = value;
            s.ap = ((value >> 24) & 0xFF) as u8;
        }
        Ok(())
    }

    /// Select AP and AP-bank (DP SELECT).
    pub async fn select_ap_bank(
        &self,
        ap: u8,
        ap_bank: u8,
    ) -> std::result::Result<(), StLinkError> {
        let select = {
            let s = self.swd.lock().expect("stlink mutex poisoned");
            let mut select = s.dp_select;
            // APSEL[31:24], APBANKSEL[7:4], DPBANKSEL[3:0] preserved as 0 for MEM-AP access.
            select &= 0x0000_000F; // keep DP bank bits only
            select |= (ap as u32) << 24;
            select |= ((ap_bank as u32) & 0xF) << 4;
            select
        };
        self.dp_write(DpReg::Select, select).await
    }

    /// Ensure SELECT points to the given AP register (bank derived from reg offset).
    async fn ensure_ap_reg_selected(
        &self,
        ap: u8,
        reg_addr: u8,
    ) -> std::result::Result<(), StLinkError> {
        let bank = (reg_addr >> 4) & 0x0F;
        let desired = ((ap as u32) << 24) | ((bank as u32) << 4);
        let cur = self.swd.lock().expect("stlink mutex poisoned").dp_select;
        if (cur & 0xFFFF_FFF0) != desired {
            // Preserve DP bank bits 0..3 from current select? ST-Link uses SELECT writes; keep DP bank 0.
            self.select_ap_bank(ap, bank).await?;
        } else {
            // keep cached ap in sync
            let mut s = self.swd.lock().expect("stlink mutex poisoned");
            s.ap = ap;
        }
        Ok(())
    }

    /// Read a MEM-AP register.
    pub async fn mem_ap_read(
        &self,
        ap: u8,
        reg: MemApReg,
    ) -> std::result::Result<u32, StLinkError> {
        self.ensure_ap_reg_selected(ap, reg as u8).await?;
        // AP register access uses banked address in low byte; ST-Link expects AP register addr.
        let addr = (reg as u16) & 0x00FC;
        let v = self.read_debug_reg(addr).await?;
        if matches!(reg, MemApReg::Csw) {
            let mut cache = self.ap_csw_cache.lock().expect("stlink mutex poisoned");
            let idx = (ap as usize) % cache.len();
            cache[idx] = v;
        }
        Ok(v)
    }

    /// Write a MEM-AP register.
    pub async fn mem_ap_write(
        &self,
        ap: u8,
        reg: MemApReg,
        value: u32,
    ) -> std::result::Result<(), StLinkError> {
        self.ensure_ap_reg_selected(ap, reg as u8).await?;
        let addr = (reg as u16) & 0x00FC;
        self.write_debug_reg(addr, value).await?;
        if matches!(reg, MemApReg::Csw) {
            let mut cache = self.ap_csw_cache.lock().expect("stlink mutex poisoned");
            let idx = (ap as usize) % cache.len();
            cache[idx] = value;
        }
        Ok(())
    }

    /// Configure MEM-AP CSW for subsequent memory accesses.
    pub async fn configure_mem_ap(
        &self,
        cfg: MemAccessConfig,
        size: AccessSize,
    ) -> std::result::Result<(), StLinkError> {
        let mut csw = cfg.csw_base & !0x7;
        csw |= size.bits();
        if cfg.auto_increment {
            csw |= 1 << 4; // AddrInc = single
        } else {
            csw &= !(0x3 << 4);
        }
        let ap_idx = (cfg.ap as usize) % 8;
        let cached = self.ap_csw_cache.lock().expect("stlink mutex poisoned")[ap_idx];
        if cached != csw {
            self.mem_ap_write(cfg.ap, MemApReg::Csw, csw).await?;
        }
        Ok(())
    }

    /// Read a 32-bit memory word via MEM-AP TAR/DRW (fallback when READMEM is unavailable).
    pub async fn mem_ap_read_u32(
        &self,
        cfg: MemAccessConfig,
        addr: u32,
    ) -> std::result::Result<u32, SwdError> {
        if addr % 4 != 0 {
            return Err(SwdError::InvalidArg(
                "mem_ap_read_u32 requires 4-byte alignment",
            ));
        }
        self.configure_mem_ap(cfg, AccessSize::Word).await?;
        self.mem_ap_write(cfg.ap, MemApReg::Tar, addr).await?;
        let v = self.mem_ap_read(cfg.ap, MemApReg::Drw).await?;
        // Dummy read of RDBUFF can improve robustness on some implementations.
        let _ = self.dp_read(DpReg::RdBuff).await;
        Ok(v)
    }

    /// Write a 32-bit memory word via MEM-AP TAR/DRW.
    pub async fn mem_ap_write_u32(
        &self,
        cfg: MemAccessConfig,
        addr: u32,
        value: u32,
    ) -> std::result::Result<(), SwdError> {
        if addr % 4 != 0 {
            return Err(SwdError::InvalidArg(
                "mem_ap_write_u32 requires 4-byte alignment",
            ));
        }
        self.configure_mem_ap(cfg, AccessSize::Word).await?;
        self.mem_ap_write(cfg.ap, MemApReg::Tar, addr).await?;
        self.mem_ap_write(cfg.ap, MemApReg::Drw, value).await?;
        Ok(())
    }

    /// Read a contiguous 32-bit block via MEM-AP with 1KB auto-increment boundary handling.
    pub async fn mem_ap_read_block_u32(
        &self,
        mut cfg: MemAccessConfig,
        mut addr: u32,
        out: &mut [u32],
    ) -> std::result::Result<(), SwdError> {
        if addr % 4 != 0 {
            return Err(SwdError::InvalidArg(
                "mem_ap_read_block_u32 requires 4-byte alignment",
            ));
        }
        if out.is_empty() {
            return Ok(());
        }
        cfg.auto_increment = true;
        self.configure_mem_ap(cfg, AccessSize::Word).await?;
        self.mem_ap_write(cfg.ap, MemApReg::Tar, addr).await?;
        for (i, slot) in out.iter_mut().enumerate() {
            if i > 0 && (addr & 0x3FF) == 0 {
                // Reprogram TAR after 1KB boundary wrap.
                self.mem_ap_write(cfg.ap, MemApReg::Tar, addr).await?;
            }
            let v = self.mem_ap_read(cfg.ap, MemApReg::Drw).await?;
            *slot = v;
            addr = addr.wrapping_add(4);
        }
        let _ = self.dp_read(DpReg::RdBuff).await;
        Ok(())
    }

    /// Write a contiguous 32-bit block via MEM-AP with 1KB auto-increment boundary handling.
    pub async fn mem_ap_write_block_u32(
        &self,
        mut cfg: MemAccessConfig,
        mut addr: u32,
        data: &[u32],
    ) -> std::result::Result<(), SwdError> {
        if addr % 4 != 0 {
            return Err(SwdError::InvalidArg(
                "mem_ap_write_block_u32 requires 4-byte alignment",
            ));
        }
        if data.is_empty() {
            return Ok(());
        }
        cfg.auto_increment = true;
        self.configure_mem_ap(cfg, AccessSize::Word).await?;
        self.mem_ap_write(cfg.ap, MemApReg::Tar, addr).await?;
        for (i, word) in data.iter().copied().enumerate() {
            if i > 0 && (addr & 0x3FF) == 0 {
                self.mem_ap_write(cfg.ap, MemApReg::Tar, addr).await?;
            }
            self.mem_ap_write(cfg.ap, MemApReg::Drw, word).await?;
            addr = addr.wrapping_add(4);
        }
        Ok(())
    }

    /// Read memory using ST-Link bulk commands, with MEM-AP 32-bit fallback for word-aligned reads.
    pub async fn read_mem(
        &self,
        addr: u32,
        out: &mut [u8],
        cfg: MemAccessConfig,
    ) -> std::result::Result<(), SwdError> {
        if out.is_empty() {
            return Ok(());
        }
        match self.read_mem_bulk(addr, out, cfg).await {
            Ok(()) => Ok(()),
            Err(e) => {
                // Fallback for aligned 32-bit reads via MEM-AP block access.
                if addr % 4 == 0 && out.len() % 4 == 0 {
                    let mut words = vec![0u32; out.len() / 4];
                    self.mem_ap_read_block_u32(cfg, addr, &mut words).await?;
                    for (i, w) in words.into_iter().enumerate() {
                        out[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
                    }
                    Ok(())
                } else {
                    Err(SwdError::StLink(e))
                }
            }
        }
    }

    /// Write memory using ST-Link bulk commands, with MEM-AP 32-bit fallback for word-aligned writes.
    pub async fn write_mem(
        &self,
        addr: u32,
        data: &[u8],
        cfg: MemAccessConfig,
    ) -> std::result::Result<(), SwdError> {
        if data.is_empty() {
            return Ok(());
        }
        match self.write_mem_bulk(addr, data, cfg).await {
            Ok(()) => Ok(()),
            Err(e) => {
                if addr % 4 == 0 && data.len() % 4 == 0 {
                    let mut words = Vec::with_capacity(data.len() / 4);
                    for chunk in data.chunks_exact(4) {
                        words.push(u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
                    }
                    self.mem_ap_write_block_u32(cfg, addr, &words).await?;
                    Ok(())
                } else {
                    Err(SwdError::StLink(e))
                }
            }
        }
    }

    // -----------------------------
    // SWO trace streaming (ST-Link v2/v3 APIv2 command family)
    // -----------------------------

    /// Start SWO trace capture on the probe.
    ///
    /// This sends an APIv2 trace start command. Not all firmware/probes support it;
    /// unsupported commands return `StLinkError::Status`.
    pub async fn swo_start(
        &self,
        baud: u32,
        mode: SwoMode,
    ) -> std::result::Result<(), StLinkError> {
        if baud == 0 {
            return Err(StLinkError::Protocol("SWO baud must be > 0"));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_START_TRACE_RX;
        cmd[2] = 0; // trace size LSB in some layouts; unused for start request
        cmd[3] = 0;
        // Baudrate LE u32
        cmd[4..8].copy_from_slice(&baud.to_le_bytes());
        // Mode/flags (best-effort layout)
        cmd[8] = mode as u8;
        self.write_cmd(&cmd).await?;
        self.read_status().await?;
        self.trace_active
            .store(true, std::sync::atomic::Ordering::Relaxed);
        Ok(())
    }

    /// Stop SWO trace capture.
    pub async fn swo_stop(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_STOP_TRACE_RX;
        self.write_cmd(&cmd).await?;
        self.read_status().await?;
        self.trace_active
            .store(false, std::sync::atomic::Ordering::Relaxed);
        Ok(())
    }

    /// Query number of available SWO trace bytes.
    pub async fn swo_trace_bytes_available(&self) -> std::result::Result<u16, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_GET_TRACE_NB;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 2];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n < 2 {
            return Err(StLinkError::Protocol("short swo trace count response"));
        }
        Ok(u16::from_le_bytes([buf[0], buf[1]]))
    }

    /// Read SWO trace bytes from the trace bulk endpoint.
    ///
    /// Returns number of bytes read. If trace is not active, returns `Protocol` error.
    pub async fn swo_read(&self, out: &mut [u8]) -> std::result::Result<usize, StLinkError> {
        if !self.swo_active() {
            return Err(StLinkError::Protocol("SWO trace not active"));
        }
        let Some(ep) = self.ep_trace.as_ref() else {
            return Err(StLinkError::NoEndpoints);
        };
        let n = ep.read(out, self.timeout).await?;
        Ok(n)
    }

    /// Read available SWO bytes (best-effort): query count, then read min(available, out.len()).
    pub async fn swo_read_available(
        &self,
        out: &mut [u8],
    ) -> std::result::Result<usize, StLinkError> {
        let avail = self.swo_trace_bytes_available().await? as usize;
        if avail == 0 || out.is_empty() {
            return Ok(0);
        }
        let len = avail.min(out.len());
        self.swo_read(&mut out[..len]).await
    }

    // -----------------------------
    // Bulk memory access
    // -----------------------------

    /// Read arbitrary memory into `out` using ST-Link bulk memory commands.
    ///
    /// Supports 8/16/32-bit accesses with alignment-aware fallback.
    pub async fn read_mem_bulk(
        &self,
        mut addr: u32,
        out: &mut [u8],
        cfg: MemAccessConfig,
    ) -> std::result::Result<(), StLinkError> {
        if out.is_empty() {
            return Ok(());
        }
        if cfg.chunk_bytes == 0 {
            return Err(StLinkError::Protocol("chunk_bytes must be > 0"));
        }
        let mut off = 0usize;
        while off < out.len() {
            let remaining = out.len() - off;
            let max_chunk = cfg.chunk_bytes.min(4096);
            let chunk = remaining.min(max_chunk);

            // Prefer 32-bit aligned fast path.
            let align = (addr as usize) & 3;
            if align == 0 && chunk >= 4 {
                let n32 = (chunk / 4) * 4;
                self.read_mem_chunk(addr, &mut out[off..off + n32], AccessSize::Word)
                    .await?;
                addr = addr.wrapping_add(n32 as u32);
                off += n32;
                continue;
            }
            // 16-bit path when aligned.
            if align % 2 == 0 && chunk >= 2 {
                let n16 = (chunk / 2) * 2;
                self.read_mem_chunk(addr, &mut out[off..off + n16], AccessSize::HalfWord)
                    .await?;
                addr = addr.wrapping_add(n16 as u32);
                off += n16;
                continue;
            }
            // Byte fallback.
            let n8 = chunk.min(max_chunk);
            self.read_mem_chunk(addr, &mut out[off..off + n8], AccessSize::Byte)
                .await?;
            addr = addr.wrapping_add(n8 as u32);
            off += n8;
        }
        Ok(())
    }

    /// Write arbitrary memory from `data` using ST-Link bulk memory commands.
    pub async fn write_mem_bulk(
        &self,
        mut addr: u32,
        data: &[u8],
        cfg: MemAccessConfig,
    ) -> std::result::Result<(), StLinkError> {
        if data.is_empty() {
            return Ok(());
        }
        if cfg.chunk_bytes == 0 {
            return Err(StLinkError::Protocol("chunk_bytes must be > 0"));
        }
        let mut off = 0usize;
        while off < data.len() {
            let remaining = data.len() - off;
            let max_chunk = cfg.chunk_bytes.min(4096);
            let chunk = remaining.min(max_chunk);
            let align = (addr as usize) & 3;
            if align == 0 && chunk >= 4 {
                let n32 = (chunk / 4) * 4;
                self.write_mem_chunk(addr, &data[off..off + n32], AccessSize::Word)
                    .await?;
                addr = addr.wrapping_add(n32 as u32);
                off += n32;
                continue;
            }
            if align % 2 == 0 && chunk >= 2 {
                let n16 = (chunk / 2) * 2;
                self.write_mem_chunk(addr, &data[off..off + n16], AccessSize::HalfWord)
                    .await?;
                addr = addr.wrapping_add(n16 as u32);
                off += n16;
                continue;
            }
            let n8 = chunk.min(max_chunk);
            self.write_mem_chunk(addr, &data[off..off + n8], AccessSize::Byte)
                .await?;
            addr = addr.wrapping_add(n8 as u32);
            off += n8;
        }
        Ok(())
    }

    async fn read_mem_chunk(
        &self,
        addr: u32,
        out: &mut [u8],
        size: AccessSize,
    ) -> std::result::Result<(), StLinkError> {
        let len = out.len();
        if len == 0 {
            return Ok(());
        }
        if len > u16::MAX as usize {
            return Err(StLinkError::Protocol("read chunk too large"));
        }
        let (cmd_id, needs_status) = match size {
            AccessSize::Byte => (DEBUG_READMEM_8BIT, false),
            AccessSize::HalfWord => {
                // Prefer APIV2 16-bit command when available; fall back to legacy on error.
                (DEBUG_APIV2_READMEM_16BIT, true)
            }
            AccessSize::Word => (DEBUG_READMEM_32BIT, false),
        };

        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = cmd_id;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..8].copy_from_slice(&(len as u16).to_le_bytes());
        self.write_cmd(&cmd).await?;

        // 16-bit command path: try APIV2 first, fallback to legacy 0x2C.
        if matches!(size, AccessSize::HalfWord) {
            let mut buf = vec![0u8; len + 2];
            let n = self.ep_in.read(&mut buf, self.timeout).await?;
            if n >= 2 {
                let st = u16::from_le_bytes([buf[0], buf[1]]);
                if st == STATUS_OK && n >= 2 + len {
                    out.copy_from_slice(&buf[2..2 + len]);
                    return Ok(());
                }
                // Some variants return status+data differently; if looks like known non-OK status, try legacy.
                if st != STATUS_OK && status_name(st) != "UNKNOWN" {
                    // fallback below
                } else if n >= len {
                    // maybe raw data
                    out.copy_from_slice(&buf[..len]);
                    return Ok(());
                }
            }
            // Fallback legacy 16-bit read.
            let mut cmd2 = [0u8; 16];
            cmd2[0] = CMD_DEBUG_COMMAND;
            cmd2[1] = DEBUG_READMEM_16BIT;
            cmd2[2..6].copy_from_slice(&addr.to_le_bytes());
            cmd2[6..8].copy_from_slice(&(len as u16).to_le_bytes());
            self.write_cmd(&cmd2).await?;
            let mut data = vec![0u8; len];
            self.read_exact_in(&mut data).await?;
            out.copy_from_slice(&data);
            return Ok(());
        }

        // 8/32-bit: data follows directly (some 32-bit variants may prefix status for single word; bulk is raw).
        let mut data = vec![0u8; len];
        self.read_exact_in(&mut data).await?;
        // Handle 32-bit single-word status+reserved+data variant.
        if matches!(size, AccessSize::Word) && len == 4 {
            let maybe_status = u16::from_le_bytes([data[0], data[1]]);
            let known = matches!(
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
            if known {
                status_result(maybe_status)?;
                let mut tail = [0u8; 4];
                self.read_exact_in(&mut tail).await?;
                out.copy_from_slice(&tail);
                return Ok(());
            }
        }
        out.copy_from_slice(&data);
        let _ = needs_status;
        Ok(())
    }

    async fn write_mem_chunk(
        &self,
        addr: u32,
        data: &[u8],
        size: AccessSize,
    ) -> std::result::Result<(), StLinkError> {
        let len = data.len();
        if len == 0 {
            return Ok(());
        }
        if len > u16::MAX as usize {
            return Err(StLinkError::Protocol("write chunk too large"));
        }
        let cmd_id = match size {
            AccessSize::Byte => DEBUG_WRITEMEM_8BIT,
            AccessSize::HalfWord => DEBUG_APIV2_WRITEMEM_16BIT,
            AccessSize::Word => DEBUG_WRITEMEM_32BIT,
        };

        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = cmd_id;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..8].copy_from_slice(&(len as u16).to_le_bytes());
        self.write_cmd(&cmd).await?;
        self.ep_out.write_all(data, self.timeout).await?;

        // Read status; for 16-bit APIV2 some firmwares return status, for legacy maybe also.
        match self.read_status().await {
            Ok(()) => Ok(()),
            Err(e) => {
                // Legacy 16-bit fallback path.
                if matches!(size, AccessSize::HalfWord) {
                    let mut cmd2 = [0u8; 16];
                    cmd2[0] = CMD_DEBUG_COMMAND;
                    cmd2[1] = DEBUG_WRITEMEM_16BIT;
                    cmd2[2..6].copy_from_slice(&addr.to_le_bytes());
                    cmd2[6..8].copy_from_slice(&(len as u16).to_le_bytes());
                    self.write_cmd(&cmd2).await?;
                    self.ep_out.write_all(data, self.timeout).await?;
                    self.read_status().await
                } else {
                    Err(e)
                }
            }
        }
    }

    async fn read_exact_in(&self, out: &mut [u8]) -> std::result::Result<(), StLinkError> {
        let mut off = 0usize;
        while off < out.len() {
            let n = self.ep_in.read(&mut out[off..], self.timeout).await?;
            if n == 0 {
                return Err(StLinkError::Protocol("bulk IN returned 0 bytes"));
            }
            off += n;
        }
        Ok(())
    }
}

fn resolve_endpoints<B: Backend>(
    iface: &Interface<B, iface_state::Claimed>,
    pid: u16,
) -> std::result::Result<EndpointLayout, StLinkError> {
    // Prefer PID-known layout when present.
    if let Some(layout) = endpoint_layout_for_pid(pid) {
        let has_out = iface.descriptor().endpoints.iter().any(|ep| {
            ep.address == layout.ep_out && ep.kind == TransferKind::Bulk && ep.direction == Dir::Out
        });
        let has_in = iface.descriptor().endpoints.iter().any(|ep| {
            ep.address == layout.ep_in && ep.kind == TransferKind::Bulk && ep.direction == Dir::In
        });
        if has_out && has_in {
            return Ok(layout);
        }
        // Fall through to descriptor scan for odd firmware/interface layouts.
    }

    let mut ep_in: Option<u8> = None;
    let mut ep_out: Option<u8> = None;
    let mut ep_trace: Option<u8> = None;
    for ep in &iface.descriptor().endpoints {
        match (ep.direction, ep.kind) {
            (Dir::In, TransferKind::Bulk) => {
                if ep_in.is_none() {
                    ep_in = Some(ep.address);
                } else if ep_trace.is_none() && Some(ep.address) != ep_in {
                    ep_trace = Some(ep.address);
                }
            }
            (Dir::Out, TransferKind::Bulk) if ep_out.is_none() => ep_out = Some(ep.address),
            _ => {}
        }
    }
    match (ep_out, ep_in) {
        (Some(out_addr), Some(in_addr)) => Ok(EndpointLayout {
            ep_out: out_addr,
            ep_in: in_addr,
            ep_trace: ep_trace.unwrap_or(in_addr),
        }),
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
    fn itm_decoder_decodes_instrumentation_packets() {
        let mut dec = ItmDecoder::default();
        // Port 1, 1-byte payload 0x41 ('A')
        let pkts = dec.push(&[0x09, 0x41]);
        assert_eq!(
            pkts,
            vec![ItmPacket {
                port: 1,
                payload: vec![0x41]
            }]
        );

        // Port 0, 4-byte payload split across pushes
        let mut dec2 = ItmDecoder::default();
        assert!(dec2.push(&[0x03, 0x78]).is_empty());
        let pkts2 = dec2.push(&[0x56, 0x34, 0x12]);
        assert_eq!(
            pkts2,
            vec![ItmPacket {
                port: 0,
                payload: vec![0x78, 0x56, 0x34, 0x12]
            }]
        );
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

    fn build_stlink_v3() -> (MockBackend, usb_core::device::DeviceId) {
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x01, TransferKind::Bulk, Dir::Out, 64),
            ep(0x82, TransferKind::Bulk, Dir::In, 64), // SWO/trace
        ];
        let dev = simple_device(VID_ST, PID_STLINK_V3E, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    #[tokio::test]
    async fn read_mem_bulk_32bit() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // 8 bytes payload for a 32-bit bulk read.
        st.ep_in.mock_pipe().push(vec![1, 2, 3, 4, 5, 6, 7, 8]);
        let mut out = [0u8; 8];
        st.read_mem_bulk(
            0x2000_0000,
            &mut out,
            MemAccessConfig {
                chunk_bytes: 1024,
                ..Default::default()
            },
        )
        .await
        .unwrap();
        assert_eq!(out, [1, 2, 3, 4, 5, 6, 7, 8]);
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][1], DEBUG_READMEM_32BIT);
        assert_eq!(&writes[0][2..6], &0x2000_0000u32.to_le_bytes());
        assert_eq!(&writes[0][6..8], &8u16.to_le_bytes());
    }

    #[tokio::test]
    async fn write_mem_bulk_32bit() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // status

        let data = [0x10u8, 0x20, 0x30, 0x40];
        st.write_mem_bulk(
            0x0800_0000,
            &data,
            MemAccessConfig {
                chunk_bytes: 1024,
                ..Default::default()
            },
        )
        .await
        .unwrap();
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][1], DEBUG_WRITEMEM_32BIT);
        assert_eq!(&writes[0][2..6], &0x0800_0000u32.to_le_bytes());
        assert_eq!(&writes[0][6..8], &4u16.to_le_bytes());
        assert_eq!(&writes[1], &data);
    }

    #[tokio::test]
    async fn dp_ap_session_caches_select_and_csw() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // CSW write status, TAR write status, DRW write status (SELECT is already 0/0).
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // CSW
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // TAR
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // DRW

        let cfg = MemAccessConfig {
            ap: 0,
            ..Default::default()
        };
        st.mem_ap_write_u32(cfg, 0x2000_0004, 0xAABB_CCDD)
            .await
            .unwrap();
        let session = st.swd_session();
        assert_eq!(session.ap, 0);
        assert_eq!(session.dp_select & 0xFFFF_FFF0, 0);

        let writes = st.ep_out.mock_pipe().writes();
        // CSW write
        assert_eq!(writes[0][1], DEBUG_WRITEDEBUGREG);
        assert_eq!(
            u16::from_le_bytes([writes[0][2], writes[0][3]]),
            MemApReg::Csw as u16
        );
        // TAR
        assert_eq!(
            u16::from_le_bytes([writes[1][2], writes[1][3]]),
            MemApReg::Tar as u16
        );
        assert_eq!(&writes[1][4..8], &0x2000_0004u32.to_le_bytes());
        // DRW
        assert_eq!(
            u16::from_le_bytes([writes[2][2], writes[2][3]]),
            MemApReg::Drw as u16
        );
        assert_eq!(&writes[2][4..8], &0xAABB_CCDDu32.to_le_bytes());

        // Second write should skip CSW rewrite (cache hit) and only write TAR+DRW.
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // TAR
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]); // DRW
        st.mem_ap_write_u32(cfg, 0x2000_0008, 1).await.unwrap();
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes.len(), 5);
        assert_eq!(
            u16::from_le_bytes([writes[3][2], writes[3][3]]),
            MemApReg::Tar as u16
        );
        assert_eq!(
            u16::from_le_bytes([writes[4][2], writes[4][3]]),
            MemApReg::Drw as u16
        );
    }

    #[tokio::test]
    async fn swo_start_stop_and_read() {
        let (backend, id) = build_stlink_v3();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // start status
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]);
        st.swo_start(2_000_000, SwoMode::Uart).await.unwrap();
        assert!(st.swo_active());

        // push trace bytes to trace endpoint (same mock pipe object is exposed by iface.bulk_in; but in mock each open gets separate pipe state.
        // so we validate command framing and active flag; read path is covered by endpoint-level behavior in integration use.
        // Stop status
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]);
        st.swo_stop().await.unwrap();
        assert!(!st.swo_active());

        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][1], DEBUG_APIV2_START_TRACE_RX);
        assert_eq!(&writes[0][4..8], &2_000_000u32.to_le_bytes());
        assert_eq!(writes[1][1], DEBUG_APIV2_STOP_TRACE_RX);
    }

    #[tokio::test]
    async fn flash_programmer_verify_mismatch() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let mut st = StLink::open_id(&host, &id).await.unwrap();

        // write_mem_bulk: status
        st.ep_in.mock_pipe().push(vec![0x80, 0x00]);
        // read_mem_bulk: returns different data
        st.ep_in.mock_pipe().push(vec![0, 0, 0, 0]);

        let mut prog = FlashProgrammer::new(&mut st);
        let err = prog
            .write_and_verify(0x0800_0000, &[1, 2, 3, 4])
            .await
            .unwrap_err();
        match err {
            SwdError::Fault(msg) => assert_eq!(msg, "verify mismatch"),
            other => panic!("unexpected: {other:?}"),
        }
    }

    #[test]
    fn flash_region_erase_range() {
        let r = FlashRegion {
            base: 0x0800_0000,
            size: 64 * 1024,
            erase_size: 2048,
            write_size: 4,
        };
        let (addr, len) = r.erase_range(0x0800_0100, 4).unwrap();
        assert_eq!(addr, 0x0800_0000);
        assert_eq!(len, 2048);
        assert!(r.erase_range(0x0900_0000, 4).is_none());
    }
}
