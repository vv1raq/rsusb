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
//!
//! ## Protocol notes
//! - All supported probes use the ST-Link debug API v2 or v3 command set;
//!   API v1 (ST-Link/V1) is not implemented.
//! - Every USB command block is a zero-padded 16-byte transfer.
//! - Memory read/write commands carry the MEM-AP number and CSW\[31:8\] when
//!   the probe firmware supports it (V2 J32+ / V3 J2+ / V4), and their data
//!   phase is followed by a separate last-R/W status query.
//! - Status byte `0x0d` (`JTAG_WRITE_VERIF_ERROR`) is reported as an error
//!   here; OpenOCD ignores it. Callers that want to tolerate write-verify
//!   failures can match on [`StLinkError::Status`] with status `0x0d`.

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
const CMD_GET_VERSION_EX: u8 = 0xFB;

// Debug subcommands (after CMD_DEBUG_COMMAND).
const DEBUG_EXIT: u8 = 0x21;
const DEBUG_APIV2_ENTER: u8 = 0x30;
const DEBUG_APIV2_READ_IDCODES: u8 = 0x31;
const DEBUG_APIV2_RESETSYS: u8 = 0x32;
const DEBUG_APIV2_WRITEDEBUGREG: u8 = 0x35;
const DEBUG_APIV2_READDEBUGREG: u8 = 0x36;
const DEBUG_APIV2_DRIVE_NRST: u8 = 0x3C;
const DEBUG_APIV2_GETLASTRWSTATUS: u8 = 0x3B;
const DEBUG_APIV2_GETLASTRWSTATUS2: u8 = 0x3E;
const DEBUG_APIV2_START_TRACE_RX: u8 = 0x40;
const DEBUG_APIV2_STOP_TRACE_RX: u8 = 0x41;
const DEBUG_APIV2_GET_TRACE_NB: u8 = 0x42;
const DEBUG_APIV2_SWD_SET_FREQ: u8 = 0x43;
const DEBUG_APIV2_READ_DAP_REG: u8 = 0x45;
const DEBUG_APIV2_WRITE_DAP_REG: u8 = 0x46;
const DEBUG_APIV2_READMEM_16BIT: u8 = 0x47;
const DEBUG_APIV2_WRITEMEM_16BIT: u8 = 0x48;
const DEBUG_APIV2_INIT_AP: u8 = 0x4B;
const DEBUG_APIV2_CLOSE_AP_DBG: u8 = 0x4C;
const DEBUG_APIV3_SET_COM_FREQ: u8 = 0x61;
const DEBUG_APIV3_GET_COM_FREQ: u8 = 0x62;

// Memory debug subcommands.
const DEBUG_READMEM_32BIT: u8 = 0x07;
const DEBUG_WRITEMEM_32BIT: u8 = 0x08;
const DEBUG_READMEM_8BIT: u8 = 0x0C;
const DEBUG_WRITEMEM_8BIT: u8 = 0x0D;

const DEBUG_ENTER_SWD_NO_RESET: u8 = 0xA3;
const DEBUG_ENTER_JTAG_NO_RESET: u8 = 0xA4;

/// DAP port selector for DP accesses in DAP register commands.
const DEBUG_PORT_ACCESS: u16 = 0xFFFF;

const TRACE_SIZE: u16 = 4096;
const MAX_MEM16_32_TRANSFER: usize = 6144;
const MAX_RW8_TRANSFER: usize = 64;
const MAX_RW8_TRANSFER_V3: usize = 512;
const MAX_V3_FREQ_COUNT: usize = 10;

/// Cortex-M debug halting control and status register address (PPB).
const DCB_DHCSR: u32 = 0xE000_EDF0;
const DHCSR_DBGKEY: u32 = 0xA05F << 16;
const DHCSR_C_DEBUGEN: u32 = 1 << 0;
const DHCSR_C_HALT: u32 = 1 << 1;
const DHCSR_C_STEP: u32 = 1 << 2;
const DHCSR_C_MASKINTS: u32 = 1 << 3;
const DCB_AIRCR: u32 = 0xE000_ED0C;
const AIRCR_VECTKEY: u32 = 0x05FA << 16;
const AIRCR_SYSRESETREQ: u32 = 1 << 2;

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

const STATUS_OK: u8 = 0x80;
const STATUS_FAULT: u8 = 0x81;
const STATUS_JTAG_NOT_ACTIVE: u8 = 0x08;
const STATUS_GET_IDCODE: u8 = 0x09;
const STATUS_WRITE: u8 = 0x0C;
const STATUS_WRITE_VERIFY: u8 = 0x0D;
const STATUS_AP_WAIT: u8 = 0x10;
const STATUS_AP_FAULT: u8 = 0x11;
const STATUS_AP_ERROR: u8 = 0x12;
const STATUS_AP_PARITY: u8 = 0x13;
const STATUS_DP_WAIT: u8 = 0x14;
const STATUS_DP_FAULT: u8 = 0x15;
const STATUS_DP_ERROR: u8 = 0x16;
const STATUS_DP_PARITY: u8 = 0x17;
const STATUS_AP_WDATA: u8 = 0x18;
const STATUS_AP_STICKY: u8 = 0x19;
const STATUS_AP_STICKYORUN: u8 = 0x1A;
const STATUS_BAD_AP: u8 = 0x1D;
const STATUS_UNKNOWN_CMD: u8 = 0x42;
const STATUS_UNKNOWN_ERROR: u8 = 0x01;
const STATUS_PROTOCOL_ERROR: u8 = 0x02;
const STATUS_CMD_NOT_FOUND: u8 = 0x04;

/// ST-Link runtime mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StLinkMode {
    /// DFU mode.
    Dfu,
    /// Mass storage mode.
    MassStorage,
    /// Debug mode (SWD or JTAG; probe may report generic debug).
    Debug,
    /// SWIM mode.
    Swim,
    /// Bootloader mode.
    Bootloader,
    /// Unknown mode.
    Unknown(u8),
}

impl StLinkMode {
    fn from_byte(v: u8) -> Self {
        match v {
            0 => Self::Dfu,
            1 => Self::MassStorage,
            2 => Self::Debug,
            3 => Self::Swim,
            4 => Self::Bootloader,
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

/// Target reset policy for high-level connect workflows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetPolicy {
    /// Do not reset or halt the target.
    None,
    /// Request a Cortex-M software reset via AIRCR.SYSRESETREQ.
    Software,
    /// Drive hardware reset through the ST-Link (RESETSYS/NRST).
    Hardware,
    /// Halt the core using DHCSR.
    Halt,
    /// Hardware reset, then halt the core.
    HardwareThenHalt,
}

/// Options for high-level SWD connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SwdConnectOptions {
    /// Requested SWD clock in Hz (  keeps the probe default).
    pub frequency_hz: u32,
    /// Reset policy applied after entering debug mode.
    pub reset: ResetPolicy,
    /// Number of AP slots to scan after power-up (  disables scan).
    pub ap_scan_count: u8,
}

impl Default for SwdConnectOptions {
    fn default() -> Self {
        Self {
            frequency_hz: 0,
            reset: ResetPolicy::None,
            ap_scan_count: 8,
        }
    }
}

/// Result of a high-level SWD connect workflow.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwdConnectInfo {
    /// DP IDCODE (DPIDR).
    pub dpidr: u32,
    /// CTRL/STAT value after debug power-up request.
    pub ctrl_stat: u32,
    /// Discovered MEM-APs as (ap, idr).
    pub mem_aps: Vec<(u8, u32)>,
}

/// Options for high-level JTAG connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JtagConnectOptions {
    /// Requested JTAG clock in Hz (  keeps the probe default; V3+ only).
    pub frequency_hz: u32,
    /// Reset policy applied after entering debug mode.
    pub reset: ResetPolicy,
}

impl Default for JtagConnectOptions {
    fn default() -> Self {
        Self {
            frequency_hz: 0,
            reset: ResetPolicy::None,
        }
    }
}

/// Result of a high-level JTAG connect workflow.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JtagConnectInfo {
    /// IDCODEs reported by the probe.
    pub idcodes: Vec<u32>,
}

/// JTAG TAP controller states (IEEE 1149.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TapState {
    /// Test-Logic-Reset.
    Reset,
    /// Run-Test/Idle.
    Idle,
    /// Select-DR-Scan.
    SelectDr,
    /// Capture-DR.
    CaptureDr,
    /// Shift-DR.
    ShiftDr,
    /// Exit1-DR.
    Exit1Dr,
    /// Pause-DR.
    PauseDr,
    /// Exit2-DR.
    Exit2Dr,
    /// Update-DR.
    UpdateDr,
    /// Select-IR-Scan.
    SelectIr,
    /// Capture-IR.
    CaptureIr,
    /// Shift-IR.
    ShiftIr,
    /// Exit1-IR.
    Exit1Ir,
    /// Pause-IR.
    PauseIr,
    /// Exit2-IR.
    Exit2Ir,
    /// Update-IR.
    UpdateIr,
}

impl TapState {
    /// Transition on TMS=0.
    pub fn on_tms0(self) -> Self {
        match self {
            Self::Reset => Self::Idle,
            Self::Idle => Self::Idle,
            Self::SelectDr => Self::CaptureDr,
            Self::CaptureDr => Self::ShiftDr,
            Self::ShiftDr => Self::ShiftDr,
            Self::Exit1Dr => Self::PauseDr,
            Self::PauseDr => Self::PauseDr,
            Self::Exit2Dr => Self::ShiftDr,
            Self::UpdateDr => Self::Idle,
            Self::SelectIr => Self::CaptureIr,
            Self::CaptureIr => Self::ShiftIr,
            Self::ShiftIr => Self::ShiftIr,
            Self::Exit1Ir => Self::PauseIr,
            Self::PauseIr => Self::PauseIr,
            Self::Exit2Ir => Self::ShiftIr,
            Self::UpdateIr => Self::Idle,
        }
    }

    /// Transition on TMS=1.
    pub fn on_tms1(self) -> Self {
        match self {
            Self::Reset => Self::Reset,
            Self::Idle => Self::SelectDr,
            Self::SelectDr => Self::SelectIr,
            Self::CaptureDr => Self::Exit1Dr,
            Self::ShiftDr => Self::Exit1Dr,
            Self::Exit1Dr => Self::UpdateDr,
            Self::PauseDr => Self::Exit2Dr,
            Self::Exit2Dr => Self::UpdateDr,
            Self::UpdateDr => Self::SelectDr,
            Self::SelectIr => Self::Reset,
            Self::CaptureIr => Self::Exit1Ir,
            Self::ShiftIr => Self::Exit1Ir,
            Self::Exit1Ir => Self::UpdateIr,
            Self::PauseIr => Self::Exit2Ir,
            Self::Exit2Ir => Self::UpdateIr,
            Self::UpdateIr => Self::SelectDr,
        }
    }

    fn shortest_path(self, target: Self) -> Vec<bool> {
        if self == target {
            return Vec::new();
        }
        // BFS over 16-state graph.
        use std::collections::{HashMap, VecDeque};
        let mut q = VecDeque::new();
        let mut prev: HashMap<u8, (u8, bool)> = HashMap::new();
        let mut seen = [false; 16];
        let start = self as u8;
        let goal = target as u8;
        q.push_back(start);
        seen[start as usize] = true;
        while let Some(cur) = q.pop_front() {
            if cur == goal {
                break;
            }
            let state = Self::from_u8(cur);
            for (tms, next) in [(false, state.on_tms0()), (true, state.on_tms1())] {
                let n = next as u8;
                if !seen[n as usize] {
                    seen[n as usize] = true;
                    prev.insert(n, (cur, tms));
                    q.push_back(n);
                }
            }
        }
        if start != goal && !prev.contains_key(&goal) {
            return Vec::new();
        }
        let mut out = Vec::new();
        let mut cur = goal;
        while cur != start {
            let (p, tms) = prev[&cur];
            out.push(tms);
            cur = p;
        }
        out.reverse();
        out
    }

    fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Reset,
            1 => Self::Idle,
            2 => Self::SelectDr,
            3 => Self::CaptureDr,
            4 => Self::ShiftDr,
            5 => Self::Exit1Dr,
            6 => Self::PauseDr,
            7 => Self::Exit2Dr,
            8 => Self::UpdateDr,
            9 => Self::SelectIr,
            10 => Self::CaptureIr,
            11 => Self::ShiftIr,
            12 => Self::Exit1Ir,
            13 => Self::PauseIr,
            14 => Self::Exit2Ir,
            _ => Self::UpdateIr,
        }
    }
}

/// JTAG scan register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JtagReg {
    /// Instruction register.
    Ir,
    /// Data register.
    Dr,
}

/// One JTAG scan operation (IR/DR shift script element).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JtagScanOp {
    /// Register to scan.
    pub reg: JtagReg,
    /// Bits to shift out (LSB first).
    pub tdi: Vec<u8>,
    /// Number of bits to shift.
    pub bit_count: usize,
    /// Capture TDO bits.
    pub capture_tdo: bool,
    /// End state after scan.
    pub end_state: TapState,
}

/// JTAG script (ordered scan operations).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct JtagScript {
    /// Operations in execution order.
    pub ops: Vec<JtagScanOp>,
}

impl JtagScript {
    /// Append an IR scan.
    pub fn ir_scan(mut self, ir: u32, bit_count: usize, capture_tdo: bool) -> Self {
        self.ops.push(JtagScanOp {
            reg: JtagReg::Ir,
            tdi: ir.to_le_bytes().to_vec(),
            bit_count,
            capture_tdo,
            end_state: TapState::Idle,
        });
        self
    }

    /// Append a DR scan.
    pub fn dr_scan_bytes(
        mut self,
        tdi: Vec<u8>,
        bit_count: usize,
        capture_tdo: bool,
        end_state: TapState,
    ) -> Self {
        self.ops.push(JtagScanOp {
            reg: JtagReg::Dr,
            tdi,
            bit_count,
            capture_tdo,
            end_state,
        });
        self
    }
}

/// JTAG chain device description.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JtagTap {
    /// IR length in bits.
    pub ir_len: u8,
    /// Optional expected IDCODE.
    pub expected_idcode: Option<u32>,
}

/// JTAG scan-chain description.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct JtagChain {
    /// TAPs in chain order (TDI -> first TAP ... last TAP -> TDO).
    pub taps: Vec<JtagTap>,
}

impl JtagChain {
    /// Build a chain from IR lengths.
    pub fn from_ir_lens(ir_lens: &[u8]) -> Self {
        Self {
            taps: ir_lens
                .iter()
                .copied()
                .map(|ir_len| JtagTap {
                    ir_len,
                    expected_idcode: None,
                })
                .collect(),
        }
    }

    /// Total IR length.
    pub fn total_ir_len(&self) -> usize {
        self.taps.iter().map(|t| t.ir_len as usize).sum()
    }
}

/// Target-specific reset/halt sequencing profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TargetProfile {
    /// ARM Cortex-M (DHCSR/AIRCR based).
    CortexM,
    /// ARM Cortex-A (best-effort; halt uses debug reg where available).
    CortexA,
    /// ARM Cortex-R (best-effort).
    CortexR,
    /// RISC-V (best-effort; probe reset/halt only).
    RiscV,
    /// Generic ARM core (best-effort halt/reset via debug registers).
    GenericArm,
    /// Generic target (only probe reset/enter-debug actions).
    Generic,
}

/// Reset/halt sequencing request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResetHaltSequence {
    /// Target profile.
    pub profile: TargetProfile,
    /// Probe reset action.
    pub reset: ResetPolicy,
    /// Assert halt after reset when supported.
    pub halt_after_reset: bool,
}

impl Default for ResetHaltSequence {
    fn default() -> Self {
        Self {
            profile: TargetProfile::CortexM,
            reset: ResetPolicy::None,
            halt_after_reset: false,
        }
    }
}

/// Parsed ST-Link version (from GET_VERSION / GET_VERSION_EX responses).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StLinkVersion {
    /// ST-Link hardware generation (`1`=V1, `2`=V2/V2-1, `3`=V3, `4`=V3P).
    pub stlink: u8,
    /// JTAG/SWD interface version.
    pub jtag: u8,
    /// SWIM interface version.
    pub swim: u8,
    /// Mass-storage interface version (V2-1/V3).
    pub msd: u8,
    /// Bridge/other API version (V2-1/V3).
    pub bridge: u8,
    /// Vendor ID reported by firmware.
    pub vid: u16,
    /// Product ID reported by firmware.
    pub pid: u16,
}

impl StLinkVersion {
    /// Parse the 6-byte GET_VERSION (command `0xF1`) response.
    ///
    /// V3/V3P probes report `stlink >= 3` with `jtag == 0 && swim == 0` and
    /// require the extended `0xFB` query for the full version (handled by
    /// [`StLink::get_version`]).
    pub fn from_bytes(buf: &[u8]) -> std::result::Result<Self, StLinkError> {
        if buf.len() < 6 {
            return Err(StLinkError::Protocol("short version response"));
        }
        let word = u16::from_be_bytes([buf[0], buf[1]]);
        let stlink = ((word >> 12) & 0x0F) as u8;
        let x = ((word >> 6) & 0x3F) as u8;
        let y = (word & 0x3F) as u8;
        let vid = u16::from_le_bytes([buf[2], buf[3]]);
        let pid = u16::from_le_bytes([buf[4], buf[5]]);
        let (jtag, swim, msd) = match pid {
            PID_STLINK_V2_1 | PID_STLINK_V2_1_NO_MSD => {
                if (x <= 22 && y == 7) || (x >= 25 && (7..=12).contains(&y)) {
                    // MxSy: STM8 V2-1, SWIM only.
                    (0, y, x)
                } else {
                    // JxMy: STM32 V2-1, JTAG/SWD only.
                    (x, 0, y)
                }
            }
            _ => (x, y, 0),
        };
        Ok(Self {
            stlink,
            jtag,
            swim,
            msd,
            bridge: 0,
            vid,
            pid,
        })
    }

    fn is_api_v3(&self) -> bool {
        self.stlink >= 3
    }

    fn has_trace(&self) -> bool {
        self.is_api_v3() || (self.stlink == 2 && self.jtag >= 13)
    }

    fn has_getlast(&self) -> bool {
        self.is_api_v3() || (self.stlink == 2 && self.jtag >= 15)
    }

    fn has_swd_freq(&self) -> bool {
        self.stlink == 2 && self.jtag >= 22
    }

    fn has_dap_reg(&self) -> bool {
        self.is_api_v3() || (self.stlink == 2 && self.jtag >= 24)
    }

    fn has_mem16(&self) -> bool {
        self.is_api_v3() || (self.stlink == 2 && self.jtag >= 26)
    }

    fn has_ap_init(&self) -> bool {
        self.is_api_v3() || (self.stlink == 2 && self.jtag >= 28)
    }

    fn has_fix_close_ap(&self) -> bool {
        self.is_api_v3() || (self.stlink == 2 && self.jtag >= 29)
    }

    fn has_csw(&self) -> bool {
        self.stlink >= 4
            || (self.stlink == 3 && self.jtag >= 2)
            || (self.stlink == 2 && self.jtag >= 32)
    }

    fn has_rw8_512(&self) -> bool {
        self.stlink >= 4 || (self.stlink == 3 && self.jtag >= 6)
    }

    fn max_rw8(&self) -> usize {
        if self.has_rw8_512() {
            MAX_RW8_TRANSFER_V3
        } else {
            MAX_RW8_TRANSFER
        }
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
    /// Convert ADC readings to millivolts using the ST-Link formula
    /// `Vtarget = 2 * 1.2V * target_adc / vref_adc`.
    ///
    /// Returns `None` if `vref_adc` is zero.
    pub fn millivolts(self) -> Option<u32> {
        if self.vref_adc == 0 {
            return None;
        }
        let mv = (2400u64 * u64::from(self.target_adc) / u64::from(self.vref_adc))
            .min(u64::from(u32::MAX));
        Some(mv as u32)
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
        status: u8,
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

/// ST-Link endpoint layout. The trace IN endpoint is optional.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct EndpointLayout {
    ep_out: u8,
    ep_in: u8,
    ep_trace: Option<u8>,
}

fn endpoint_layout_for_pid(pid: u16) -> Option<EndpointLayout> {
    match pid {
        PID_STLINK_V2 => Some(EndpointLayout {
            ep_out: 0x02,
            ep_in: 0x81,
            ep_trace: Some(0x83),
        }),
        PID_STLINK_V2_1 | PID_STLINK_V2_1_NO_MSD => Some(EndpointLayout {
            ep_out: 0x01,
            ep_in: 0x81,
            ep_trace: Some(0x82),
        }),
        PID_STLINK_V3E
        | PID_STLINK_V3S
        | PID_STLINK_V3_2VCP
        | PID_STLINK_V3E_NO_MSD
        | PID_STLINK_V3PWR => Some(EndpointLayout {
            ep_out: 0x01,
            ep_in: 0x81,
            ep_trace: Some(0x82),
        }),
        _ => None,
    }
}

fn status_name(status: u8) -> &'static str {
    match status {
        STATUS_OK => "OK",
        STATUS_FAULT => "FAULT",
        STATUS_JTAG_NOT_ACTIVE => "JTAG_NOT_ACTIVE",
        STATUS_GET_IDCODE => "GET_IDCODE",
        STATUS_WRITE => "WRITE",
        STATUS_WRITE_VERIFY => "WRITE_VERIFY",
        STATUS_AP_WAIT => "AP_WAIT",
        STATUS_AP_FAULT => "AP_FAULT",
        STATUS_AP_ERROR => "AP_ERROR",
        STATUS_AP_PARITY => "AP_PARITY",
        STATUS_DP_WAIT => "DP_WAIT",
        STATUS_DP_FAULT => "DP_FAULT",
        STATUS_DP_ERROR => "DP_ERROR",
        STATUS_DP_PARITY => "DP_PARITY",
        STATUS_AP_WDATA => "AP_WDATA",
        STATUS_AP_STICKY => "AP_STICKY",
        STATUS_AP_STICKYORUN => "AP_STICKYORUN",
        STATUS_BAD_AP => "BAD_AP",
        STATUS_UNKNOWN_CMD => "UNKNOWN_CMD",
        STATUS_UNKNOWN_ERROR => "UNKNOWN_ERROR",
        STATUS_PROTOCOL_ERROR => "PROTOCOL_ERROR",
        STATUS_CMD_NOT_FOUND => "CMD_NOT_FOUND",
        _ => "UNKNOWN",
    }
}

fn status_result(status: u8) -> std::result::Result<(), StLinkError> {
    if status == STATUS_OK {
        Ok(())
    } else {
        Err(StLinkError::Status {
            status,
            name: status_name(status),
        })
    }
}

fn is_unsupported_status(status: u8) -> bool {
    matches!(status, STATUS_UNKNOWN_CMD | STATUS_CMD_NOT_FOUND)
}

fn is_unsupported(err: &StLinkError) -> bool {
    matches!(err, StLinkError::Status { status, .. } if is_unsupported_status(*status))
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
    /// AP number from the last SELECT write (upper 8 bits of SELECT).
    pub ap: u8,
    /// Whether debug mode is entered.
    pub debug_entered: bool,
    /// Bitmask of APs initialized with `DEBUG_APIV2_INIT_AP`.
    pub opened_aps: u32,
}

const SWD_SPEED_MAP: &[(u32, u16)] = &[
    (4000, 0),
    (1800, 1),
    (1200, 2),
    (950, 3),
    (480, 7),
    (240, 15),
    (125, 31),
    (100, 40),
    (50, 79),
    (25, 158),
    (15, 265),
    (5, 798),
];

fn match_speed_index(map: &[(u32, u16)], khz: u32) -> usize {
    let mut best: Option<(u32, usize)> = None;
    let mut last_valid: Option<usize> = None;
    for (i, &(speed, _)) in map.iter().enumerate() {
        if speed == 0 {
            continue;
        }
        last_valid = Some(i);
        if khz == speed {
            return i;
        }
        if khz >= speed {
            let diff = khz - speed;
            if best.is_none_or(|(best_diff, _)| diff < best_diff) {
                best = Some((diff, i));
            }
        }
    }
    match best {
        Some((_, i)) => i,
        None => last_valid.unwrap_or(0),
    }
}

fn ap_bit(ap: u8) -> std::result::Result<u32, StLinkError> {
    if ap >= 32 {
        return Err(StLinkError::Protocol("AP number out of range (max 31)"));
    }
    Ok(1u32 << ap)
}

fn check_mem_chunk(
    ver: &StLinkVersion,
    addr: u32,
    len: usize,
    size: AccessSize,
) -> std::result::Result<(), StLinkError> {
    match size {
        AccessSize::Byte => {
            if len > ver.max_rw8() {
                return Err(StLinkError::Protocol("8-bit memory transfer too large"));
            }
        }
        AccessSize::HalfWord => {
            if !ver.has_mem16() {
                return Err(StLinkError::Protocol(
                    "16-bit memory access requires ST-Link V2 J26+ / V3+",
                ));
            }
            if addr % 2 != 0 || len % 2 != 0 {
                return Err(StLinkError::Protocol(
                    "16-bit memory access requires 2-byte alignment",
                ));
            }
            if len > MAX_MEM16_32_TRANSFER {
                return Err(StLinkError::Protocol("16-bit memory transfer too large"));
            }
        }
        AccessSize::Word => {
            if addr % 4 != 0 || len % 4 != 0 {
                return Err(StLinkError::Protocol(
                    "32-bit memory access requires 4-byte alignment",
                ));
            }
            if len > MAX_MEM16_32_TRANSFER {
                return Err(StLinkError::Protocol("32-bit memory transfer too large"));
            }
        }
    }
    Ok(())
}

fn mem_csw(cfg: &MemAccessConfig, size: AccessSize) -> u32 {
    let mut csw = cfg.csw_base & !0x7;
    csw |= size.bits();
    if cfg.auto_increment {
        csw |= 1 << 4;
    } else {
        csw &= !(0x3 << 4);
    }
    csw
}

fn check_mem_csw(
    ver: &StLinkVersion,
    cfg: &MemAccessConfig,
    size: AccessSize,
) -> std::result::Result<(), StLinkError> {
    let csw = mem_csw(cfg, size);
    if (cfg.ap != 0 || (csw & 0xFFFF_FF00) != 0) && !ver.has_csw() {
        return Err(StLinkError::Protocol(
            "memory access with AP/CSW requires ST-Link V2 J32+ / V3 J2+",
        ));
    }
    Ok(())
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
    trace_ep_addr: Option<u8>,
    trace_active: std::sync::atomic::AtomicBool,
    timeout: Duration,
    pid: u16,
    swd: std::sync::Mutex<SwdSession>,
    ap_csw_cache: std::sync::Mutex<[u32; 8]>,
    version_cache: std::sync::Mutex<Option<StLinkVersion>>,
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
        let ep_trace = match layout.ep_trace {
            Some(addr) => Some(iface.bulk_in(addr)?),
            None => None,
        };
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
            version_cache: std::sync::Mutex::new(None),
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

    /// SWO trace endpoint address, if this layout/descriptor exposes one.
    pub fn trace_endpoint(&self) -> Option<u8> {
        self.trace_ep_addr
    }

    /// Whether SWO trace streaming is active.
    pub fn swo_active(&self) -> bool {
        self.trace_active.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Read ST-Link version (command 0xF1). Returns the raw 6-byte response.
    pub async fn get_version_raw(&self) -> std::result::Result<[u8; 6], StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_GET_VERSION;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 6];
        self.read_exact_in(&mut buf).await?;
        Ok(buf)
    }

    /// Query and parse ST-Link version, caching the result.
    ///
    /// V3/V3P probes that report a zero `jtag`/`swim` in the legacy `0xF1`
    /// response are queried with the extended `0xFB` command to obtain the
    /// full version and VID/PID.
    pub async fn get_version(&self) -> std::result::Result<StLinkVersion, StLinkError> {
        let raw = self.get_version_raw().await?;
        let mut ver = StLinkVersion::from_bytes(&raw)?;
        let word = u16::from_be_bytes([raw[0], raw[1]]);
        let v = (word >> 12) & 0x0F;
        let x = (word >> 6) & 0x3F;
        let y = word & 0x3F;
        if v >= 3 && x == 0 && y == 0 {
            let mut cmd = [0u8; 16];
            cmd[0] = CMD_GET_VERSION_EX;
            self.write_cmd(&cmd).await?;
            let mut ext = [0u8; 12];
            self.read_exact_in(&mut ext).await?;
            ver = StLinkVersion {
                stlink: ext[0],
                swim: ext[1],
                jtag: ext[2],
                msd: ext[3],
                bridge: ext[4],
                vid: u16::from_le_bytes([ext[8], ext[9]]),
                pid: u16::from_le_bytes([ext[10], ext[11]]),
            };
        }
        *self.version_cache.lock().expect("stlink mutex poisoned") = Some(ver);
        Ok(ver)
    }

    async fn version(&self) -> std::result::Result<StLinkVersion, StLinkError> {
        let cached = *self.version_cache.lock().expect("stlink mutex poisoned");
        match cached {
            Some(v) => Ok(v),
            None => self.get_version().await,
        }
    }

    /// Read current ST-Link mode.
    pub async fn current_mode(&self) -> std::result::Result<StLinkMode, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_GET_CURRENT_MODE;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 2];
        self.read_exact_in(&mut buf).await?;
        Ok(StLinkMode::from_byte(buf[0]))
    }

    /// Read target voltage ADC values (command 0xF7).
    ///
    /// Requires probe firmware with trace/voltage support (V2 J13+ / V3+).
    pub async fn get_target_voltage(&self) -> std::result::Result<TargetVoltage, StLinkError> {
        let ver = self.version().await?;
        if !ver.has_trace() {
            return Err(StLinkError::Protocol(
                "target voltage query requires ST-Link V2 J13+ / V3+",
            ));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_GET_TARGET_VOLTAGE;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 8];
        self.read_exact_in(&mut buf).await?;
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

    /// Exit DFU mode (command with no response).
    pub async fn exit_dfu(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DFU_COMMAND;
        cmd[1] = CMD_DFU_EXIT;
        self.write_cmd(&cmd).await
    }

    /// Enter SWD or JTAG debug mode (API v2 enter command).
    pub async fn enter_debug(&self, mode: DebugMode) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_ENTER;
        cmd[2] = match mode {
            DebugMode::Swd => DEBUG_ENTER_SWD_NO_RESET,
            DebugMode::Jtag => DEBUG_ENTER_JTAG_NO_RESET,
        };
        self.write_cmd(&cmd).await?;
        self.read_status().await?;
        let mut s = self.swd.lock().expect("stlink mutex poisoned");
        s.debug_entered = true;
        s.opened_aps = 0;
        *self.ap_csw_cache.lock().expect("stlink mutex poisoned") = [0; 8];
        Ok(())
    }

    /// Exit debug mode (command with no response).
    pub async fn exit_debug(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_EXIT;
        self.write_cmd(&cmd).await?;
        let mut s = self.swd.lock().expect("stlink mutex poisoned");
        s.debug_entered = false;
        s.opened_aps = 0;
        *self.ap_csw_cache.lock().expect("stlink mutex poisoned") = [0; 8];
        Ok(())
    }

    /// Read the core ID using API v2 IDCODE query (`0xF2 0x31`, 12-byte reply).
    pub async fn read_core_id(&self) -> std::result::Result<u32, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_READ_IDCODES;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 12];
        self.read_exact_in(&mut buf).await?;
        status_result(buf[0])?;
        Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]))
    }

    /// Read a 32-bit Cortex-M debug register (`0xF2 0x36`).
    pub async fn read_debug_reg(&self, addr: u32) -> std::result::Result<u32, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_READDEBUGREG;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 8];
        self.read_exact_in(&mut buf).await?;
        status_result(buf[0])?;
        Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]))
    }

    /// Write a 32-bit Cortex-M debug register (`0xF2 0x35`).
    pub async fn write_debug_reg(
        &self,
        addr: u32,
        value: u32,
    ) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_WRITEDEBUGREG;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..10].copy_from_slice(&value.to_le_bytes());
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Read a 32-bit memory word (`DEBUG_READMEM_32BIT`).
    ///
    /// `addr` must be 32-bit aligned. The data phase is followed by a separate
    /// last-R/W status query.
    pub async fn read_mem32(&self, addr: u32) -> std::result::Result<u32, StLinkError> {
        if addr % 4 != 0 {
            return Err(StLinkError::Protocol(
                "read_mem32 address must be 4-byte aligned",
            ));
        }
        let ver = self.version().await?;
        let cfg = MemAccessConfig {
            ap: 0,
            csw_base: 0,
            auto_increment: true,
            chunk_bytes: 4,
        };
        let mut buf = [0u8; 4];
        self.read_mem_chunk(&ver, addr, &mut buf, AccessSize::Word, &cfg)
            .await?;
        Ok(u32::from_le_bytes(buf))
    }

    /// Write a 32-bit memory word (`DEBUG_WRITEMEM_32BIT`).
    ///
    /// `addr` must be 32-bit aligned. The data phase is followed by a separate
    /// last-R/W status query.
    pub async fn write_mem32(&self, addr: u32, value: u32) -> std::result::Result<(), StLinkError> {
        if addr % 4 != 0 {
            return Err(StLinkError::Protocol(
                "write_mem32 address must be 4-byte aligned",
            ));
        }
        let ver = self.version().await?;
        let cfg = MemAccessConfig {
            ap: 0,
            csw_base: 0,
            auto_increment: true,
            chunk_bytes: 4,
        };
        self.write_mem_chunk(&ver, addr, &value.to_le_bytes(), AccessSize::Word, &cfg)
            .await
    }

    /// Halt the target core by writing `DHCSR` (`C_HALT | C_DEBUGEN`).
    pub async fn halt(&self) -> std::result::Result<(), StLinkError> {
        self.write_debug_reg(DCB_DHCSR, DHCSR_DBGKEY | DHCSR_C_HALT | DHCSR_C_DEBUGEN)
            .await
    }

    /// Force debug / halt the core (API v2 `DHCSR` write).
    pub async fn force_debug(&self) -> std::result::Result<(), StLinkError> {
        self.halt().await
    }

    /// Resume the target core by writing `DHCSR` (`C_DEBUGEN`).
    pub async fn run(&self) -> std::result::Result<(), StLinkError> {
        self.write_debug_reg(DCB_DHCSR, DHCSR_DBGKEY | DHCSR_C_DEBUGEN)
            .await
    }

    /// Single-step the target core using the API v2 `DHCSR` sequence.
    pub async fn step(&self) -> std::result::Result<(), StLinkError> {
        self.write_debug_reg(
            DCB_DHCSR,
            DHCSR_DBGKEY | DHCSR_C_HALT | DHCSR_C_MASKINTS | DHCSR_C_DEBUGEN,
        )
        .await?;
        self.write_debug_reg(
            DCB_DHCSR,
            DHCSR_DBGKEY | DHCSR_C_STEP | DHCSR_C_MASKINTS | DHCSR_C_DEBUGEN,
        )
        .await?;
        self.write_debug_reg(DCB_DHCSR, DHCSR_DBGKEY | DHCSR_C_HALT | DHCSR_C_DEBUGEN)
            .await
    }

    /// Reset the target system (`DEBUG_APIV2_RESETSYS`).
    pub async fn reset_target(&self) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_RESETSYS;
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Read the raw Cortex-M `DHCSR` core status register.
    ///
    /// Bit 17 (`S_HALT`) indicates the core is halted; bit 25 (`S_RESET_ST`)
    /// indicates a reset occurred since the last read. API v1's `GETSTATUS`
    /// command is not used because all supported probes use API v2/v3.
    pub async fn debug_status(&self) -> std::result::Result<u32, StLinkError> {
        self.read_debug_reg(DCB_DHCSR).await
    }

    /// Returns `true` when the core is halted (`DHCSR.S_HALT`).
    pub async fn core_halted(&self) -> std::result::Result<bool, StLinkError> {
        Ok((self.debug_status().await? & (1 << 17)) != 0)
    }

    /// Read JTAG IDCODEs using `DEBUG_APIV2_READ_IDCODES` (12-byte reply).
    pub async fn jtag_read_idcodes(&self) -> std::result::Result<Vec<u32>, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_READ_IDCODES;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 12];
        self.read_exact_in(&mut buf).await?;
        status_result(buf[0])?;
        let idcode = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        Ok(vec![idcode])
    }

    /// Set the SWD clock frequency in Hz.
    ///
    /// The requested frequency is converted to kHz and matched to the nearest
    /// supported speed not exceeding the request (falling back to the slowest
    /// supported speed). API v3/V4 probes query and set their frequency map
    /// with `GET_COM_FREQ`/`SET_COM_FREQ`; API v2 probes use the fixed speed
    /// table with `DEBUG_APIV2_SWD_SET_FREQ` (V2 J22+).
    pub async fn swd_set_frequency_hz(&self, hz: u32) -> std::result::Result<(), StLinkError> {
        let ver = self.version().await?;
        let khz = hz / 1000;
        if ver.is_api_v3() {
            let map = self.get_com_freq(false).await?;
            let index = match_speed_index(&map, khz);
            let (speed, _) = map[index];
            return self.set_com_freq(false, speed).await;
        }
        if !ver.has_swd_freq() {
            return Err(StLinkError::Protocol(
                "SWD frequency change requires ST-Link V2 J22+",
            ));
        }
        let index = match_speed_index(SWD_SPEED_MAP, khz);
        let divisor = SWD_SPEED_MAP[index].1;
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_SWD_SET_FREQ;
        cmd[2..4].copy_from_slice(&divisor.to_le_bytes());
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Set JTAG clock frequency in Hz (API v3/V4 only).
    pub async fn jtag_set_frequency_hz(&self, hz: u32) -> std::result::Result<(), StLinkError> {
        let ver = self.version().await?;
        let khz = hz / 1000;
        if !ver.is_api_v3() {
            return Err(StLinkError::Protocol(
                "JTAG frequency change is only supported on ST-Link V3/V4",
            ));
        }
        let map = self.get_com_freq(true).await?;
        let index = match_speed_index(&map, khz);
        let (speed, _) = map[index];
        self.set_com_freq(true, speed).await
    }

    /// Request a Cortex-M software reset via `AIRCR.SYSRESETREQ`.
    pub async fn software_reset(&self) -> std::result::Result<(), StLinkError> {
        self.write_debug_reg(DCB_AIRCR, AIRCR_VECTKEY | AIRCR_SYSRESETREQ)
            .await
    }

    /// Drive NRST via ST-Link (`DEBUG_APIV2_DRIVE_NRST`).
    ///
    /// `assert_nrst=true` asserts reset (low), `false` deasserts (high).
    pub async fn drive_nrst(&self, assert_nrst: bool) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_DRIVE_NRST;
        cmd[2] = u8::from(assert_nrst);
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Apply a target reset/halt policy.
    pub async fn apply_reset_policy(
        &self,
        policy: ResetPolicy,
    ) -> std::result::Result<(), StLinkError> {
        match policy {
            ResetPolicy::None => Ok(()),
            ResetPolicy::Software => self.software_reset().await,
            ResetPolicy::Hardware => self.reset_target().await,
            ResetPolicy::Halt => self.halt().await,
            ResetPolicy::HardwareThenHalt => {
                self.reset_target().await?;
                self.halt().await
            }
        }
    }

    /// High-level SWD connect workflow: optional frequency setup, debug enter,
    /// DP sticky-error clear, debug power-up, DPIDR read, optional AP scan,
    /// then reset policy.
    pub async fn connect_swd(
        &self,
        options: SwdConnectOptions,
    ) -> std::result::Result<SwdConnectInfo, StLinkError> {
        if options.frequency_hz != 0 {
            // Best-effort: some firmware needs mode entered before SWD freq.
            // Try before enter, then retry after enter on error.
            if self
                .swd_set_frequency_hz(options.frequency_hz)
                .await
                .is_err()
            {
                self.enter_debug(DebugMode::Swd).await?;
                self.swd_set_frequency_hz(options.frequency_hz).await?;
            } else {
                self.enter_debug(DebugMode::Swd).await?;
            }
        } else {
            self.enter_debug(DebugMode::Swd).await?;
        }

        let _ = self.dp_clear_sticky_errors().await;
        let ctrl_stat = self.dp_power_up_debug().await?;
        let dpidr = self.dp_read_idcode().await?;
        let mem_aps = if options.ap_scan_count == 0 {
            Vec::new()
        } else {
            self.discover_mem_aps(options.ap_scan_count).await
        };
        self.apply_reset_policy(options.reset).await?;
        Ok(SwdConnectInfo {
            dpidr,
            ctrl_stat,
            mem_aps,
        })
    }

    /// High-level JTAG connect workflow: debug enter, optional V3 frequency
    /// setup, IDCODE scan, then reset policy.
    pub async fn connect_jtag(
        &self,
        options: JtagConnectOptions,
    ) -> std::result::Result<JtagConnectInfo, StLinkError> {
        self.enter_debug(DebugMode::Jtag).await?;
        if options.frequency_hz != 0 {
            self.jtag_set_frequency_hz(options.frequency_hz).await?;
        }
        let _ = self.dp_clear_sticky_errors().await;
        let _ = self.dp_power_up_debug().await;
        let idcodes = self.jtag_read_idcodes().await?;
        self.apply_reset_policy(options.reset).await?;
        Ok(JtagConnectInfo { idcodes })
    }

    /// Scan JTAG IDCODEs (alias for [`Self::jtag_read_idcodes`]).
    pub async fn scan_jtag_chain(&self) -> std::result::Result<Vec<u32>, StLinkError> {
        self.jtag_read_idcodes().await
    }

    /// Compute a TMS path between TAP states (IEEE 1149.1 state machine).
    pub fn jtag_tms_path(from: TapState, to: TapState) -> Vec<bool> {
        from.shortest_path(to)
    }

    /// Execute a target reset/halt sequence.
    ///
    /// This applies a probe reset policy and then optional halt behavior based on
    /// `profile`. Cortex-M uses DHCSR/AIRCR; generic profiles use only probe-level
    /// actions plus best-effort halt.
    pub async fn apply_reset_halt_sequence(
        &self,
        seq: ResetHaltSequence,
    ) -> std::result::Result<(), StLinkError> {
        match seq.profile {
            TargetProfile::CortexM => {
                match seq.reset {
                    ResetPolicy::None => {}
                    ResetPolicy::Software => self.software_reset().await?,
                    ResetPolicy::Hardware => self.reset_target().await?,
                    ResetPolicy::Halt => self.halt().await?,
                    ResetPolicy::HardwareThenHalt => {
                        self.reset_target().await?;
                        if seq.halt_after_reset {
                            // Best-effort: target may need time after NRST.
                            self.halt().await?;
                        }
                        return Ok(());
                    }
                }
                if seq.halt_after_reset {
                    self.halt().await?;
                }
                Ok(())
            }
            TargetProfile::CortexA | TargetProfile::CortexR | TargetProfile::GenericArm => {
                match seq.reset {
                    ResetPolicy::None => {}
                    ResetPolicy::Software => {
                        // No universal software reset register; use probe reset.
                        self.reset_target().await?;
                    }
                    ResetPolicy::Hardware => self.reset_target().await?,
                    ResetPolicy::Halt => {
                        let _ = self.halt().await;
                    }
                    ResetPolicy::HardwareThenHalt => {
                        self.reset_target().await?;
                        if seq.halt_after_reset {
                            let _ = self.halt().await;
                        }
                        return Ok(());
                    }
                }
                if seq.halt_after_reset {
                    let _ = self.halt().await;
                }
                Ok(())
            }
            TargetProfile::RiscV | TargetProfile::Generic => {
                self.apply_reset_policy(seq.reset).await?;
                if seq.halt_after_reset {
                    let _ = self.halt().await;
                }
                Ok(())
            }
        }
    }

    /// Validate a JTAG IR/DR script against a known chain.
    pub fn validate_jtag_script(
        chain: &JtagChain,
        script: &JtagScript,
    ) -> std::result::Result<(), StLinkError> {
        let total_ir = chain.total_ir_len();
        if total_ir == 0 && !chain.taps.is_empty() {
            return Err(StLinkError::Protocol("JTAG chain has zero-length IR"));
        }
        for op in &script.ops {
            if op.bit_count == 0 {
                return Err(StLinkError::Protocol("JTAG scan bit_count must be > 0"));
            }
            let needed = op.bit_count.div_ceil(8);
            if op.tdi.len() < needed {
                return Err(StLinkError::Protocol("JTAG scan TDI buffer too small"));
            }
            if matches!(op.reg, JtagReg::Ir) && !chain.taps.is_empty() && op.bit_count != total_ir {
                return Err(StLinkError::Protocol(
                    "IR scan bit_count must match chain total IR length",
                ));
            }
        }
        Ok(())
    }

    /// Execute a JTAG script (state-machine validated).
    ///
    /// This transport currently exposes JTAG enter/IDCODE scan but does not
    /// expose raw ST-Link JTAG bit-shift commands for arbitrary IR/DR scripting.
    /// The script is validated and TAP transitions are computed; execution of raw
    /// shifts returns `Unsupported` until raw JTAG command support is added.
    pub async fn execute_jtag_script(
        &self,
        chain: &JtagChain,
        script: &JtagScript,
        tap_state: TapState,
    ) -> std::result::Result<TapState, StLinkError> {
        Self::validate_jtag_script(chain, script)?;
        if let Some(op) = script.ops.first() {
            let shift_state = match op.reg {
                JtagReg::Ir => TapState::ShiftIr,
                JtagReg::Dr => TapState::ShiftDr,
            };
            let _path = tap_state.shortest_path(shift_state);
            let _ = op.end_state;
            // Raw bit-shift transport is not implemented in this driver yet.
            return Err(StLinkError::Protocol(
                "raw JTAG IR/DR scripting is not supported by this ST-Link transport; use scan_jtag_chain/connect_jtag or extend with raw JTAG commands",
            ));
        }
        Ok(tap_state)
    }

    async fn get_com_freq(
        &self,
        is_jtag: bool,
    ) -> std::result::Result<Vec<(u32, u16)>, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV3_GET_COM_FREQ;
        cmd[2] = u8::from(is_jtag);
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 52];
        self.read_exact_in(&mut buf).await?;
        status_result(buf[0])?;
        let count = usize::from(buf[8]).min(MAX_V3_FREQ_COUNT);
        let mut map = Vec::with_capacity(count);
        for i in 0..count {
            let off = 12 + 4 * i;
            let speed = u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]]);
            map.push((speed, i as u16));
        }
        if count == 0 || map.iter().all(|(speed, _)| *speed == 0) {
            return Err(StLinkError::Protocol("empty COM_FREQ map"));
        }
        Ok(map)
    }

    async fn set_com_freq(
        &self,
        is_jtag: bool,
        frequency: u32,
    ) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV3_SET_COM_FREQ;
        cmd[2] = u8::from(is_jtag);
        cmd[3] = 0;
        cmd[4..8].copy_from_slice(&frequency.to_le_bytes());
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 8];
        self.read_exact_in(&mut buf).await?;
        status_result(buf[0])
    }

    async fn write_cmd(&self, cmd: &[u8; 16]) -> std::result::Result<(), StLinkError> {
        self.ep_out.write_all(cmd, self.timeout).await?;
        Ok(())
    }

    async fn read_status_raw(&self) -> std::result::Result<u8, StLinkError> {
        let mut buf = [0u8; 2];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        if n == 0 {
            return Err(StLinkError::Protocol("short status response"));
        }
        Ok(buf[0])
    }

    async fn read_status(&self) -> std::result::Result<(), StLinkError> {
        let status = self.read_status_raw().await?;
        status_result(status)
    }

    // -----------------------------
    // SWD / DP / AP session manager
    // -----------------------------

    /// Read DP IDCODE (DPIDR).
    pub async fn dp_read_idcode(&self) -> std::result::Result<u32, StLinkError> {
        self.dp_read(DpReg::DpIdrAbort).await
    }

    /// Read AP identification register (IDR, register `0xFC`).
    pub async fn ap_read_idr(&self, ap: u8) -> std::result::Result<u32, StLinkError> {
        self.mem_ap_read(ap, MemApReg::Idr).await
    }

    /// Initialize an AP with `DEBUG_APIV2_INIT_AP` when firmware supports it.
    ///
    /// Firmware without AP-init support (V2 below J28) needs no initialization
    /// and this is a no-op. Repeated calls for an already-open AP are no-ops.
    pub async fn init_ap(&self, ap: u8) -> std::result::Result<(), StLinkError> {
        let ver = self.version().await?;
        if !ver.has_ap_init() {
            return Ok(());
        }
        let bit = ap_bit(ap)?;
        let already_open = {
            let s = self.swd.lock().expect("stlink mutex poisoned");
            (s.opened_aps & bit) != 0
        };
        if already_open {
            return Ok(());
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_INIT_AP;
        cmd[2] = ap;
        self.write_cmd(&cmd).await?;
        self.read_status().await?;
        let mut s = self.swd.lock().expect("stlink mutex poisoned");
        s.opened_aps |= bit;
        Ok(())
    }

    /// Close an initialized AP with `DEBUG_APIV2_CLOSE_AP_DBG`.
    ///
    /// On firmware without `STLINK_F_FIX_CLOSE_AP` (V2 below J29) the probe
    /// returns bogus close errors; those are ignored as OpenOCD does.
    pub async fn close_ap(&self, ap: u8) -> std::result::Result<(), StLinkError> {
        let ver = self.version().await?;
        if !ver.has_ap_init() {
            return Ok(());
        }
        let bit = ap_bit(ap)?;
        let was_open = {
            let s = self.swd.lock().expect("stlink mutex poisoned");
            (s.opened_aps & bit) != 0
        };
        if !was_open {
            return Ok(());
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_CLOSE_AP_DBG;
        cmd[2] = ap;
        self.write_cmd(&cmd).await?;
        let status = self.read_status_raw().await?;
        let result = if ver.has_fix_close_ap() {
            status_result(status)
        } else {
            Ok(())
        };
        if result.is_ok() {
            let mut s = self.swd.lock().expect("stlink mutex poisoned");
            s.opened_aps &= !bit;
        }
        result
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

    /// Read a Cortex-M debug register with WAIT retry and sticky-error recovery.
    pub async fn read_debug_reg_robust(
        &self,
        addr: u32,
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

    /// Write a Cortex-M debug register with WAIT retry and sticky-error recovery.
    pub async fn write_debug_reg_robust(
        &self,
        addr: u32,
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

    async fn dap_read_register(
        &self,
        dap_port: u16,
        addr: u16,
    ) -> std::result::Result<u32, StLinkError> {
        let ver = self.version().await?;
        if !ver.has_dap_reg() {
            return Err(StLinkError::Protocol(
                "DAP register access requires ST-Link V2 J24+ / V3+",
            ));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_READ_DAP_REG;
        cmd[2..4].copy_from_slice(&dap_port.to_le_bytes());
        cmd[4..6].copy_from_slice(&addr.to_le_bytes());
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 8];
        self.read_exact_in(&mut buf).await?;
        status_result(buf[0])?;
        Ok(u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]))
    }

    async fn dap_write_register(
        &self,
        dap_port: u16,
        addr: u16,
        value: u32,
    ) -> std::result::Result<(), StLinkError> {
        let ver = self.version().await?;
        if !ver.has_dap_reg() {
            return Err(StLinkError::Protocol(
                "DAP register access requires ST-Link V2 J24+ / V3+",
            ));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_WRITE_DAP_REG;
        cmd[2..4].copy_from_slice(&dap_port.to_le_bytes());
        cmd[4..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..10].copy_from_slice(&value.to_le_bytes());
        self.write_cmd(&cmd).await?;
        self.read_status().await
    }

    /// Read a DP register (`READ_DAP_REG` with port `0xFFFF`).
    pub async fn dp_read(&self, reg: DpReg) -> std::result::Result<u32, StLinkError> {
        let v = self
            .dap_read_register(DEBUG_PORT_ACCESS, reg as u16)
            .await?;
        if matches!(reg, DpReg::Select) {
            let mut s = self.swd.lock().expect("stlink mutex poisoned");
            s.dp_select = v;
            s.ap = ((v >> 24) & 0xFF) as u8;
        }
        Ok(v)
    }

    /// Write a DP register (`WRITE_DAP_REG` with port `0xFFFF`).
    pub async fn dp_write(
        &self,
        reg: DpReg,
        mut value: u32,
    ) -> std::result::Result<(), StLinkError> {
        if matches!(reg, DpReg::CtrlStat) {
            // STLINK clears CORUNDETECT on CTRL/STAT writes (OpenOCD behavior).
            value &= !(1u32 << 2);
        }
        self.dap_write_register(DEBUG_PORT_ACCESS, reg as u16, value)
            .await?;
        if matches!(reg, DpReg::Select) {
            let mut s = self.swd.lock().expect("stlink mutex poisoned");
            s.dp_select = value;
            s.ap = ((value >> 24) & 0xFF) as u8;
        }
        Ok(())
    }

    /// Select AP and AP-bank (DP SELECT write).
    pub async fn select_ap_bank(
        &self,
        ap: u8,
        ap_bank: u8,
    ) -> std::result::Result<(), StLinkError> {
        let ver = self.version().await?;
        let select = {
            let s = self.swd.lock().expect("stlink mutex poisoned");
            let dp_bank = if ver.has_csw() { s.dp_select & 0xF } else { 0 };
            ((ap as u32) << 24) | (((ap_bank as u32) & 0xF) << 4) | dp_bank
        };
        self.dp_write(DpReg::Select, select).await
    }

    /// Read a MEM-AP register via `READ_DAP_REG` (port = AP number).
    pub async fn mem_ap_read(
        &self,
        ap: u8,
        reg: MemApReg,
    ) -> std::result::Result<u32, StLinkError> {
        if !matches!(reg, MemApReg::Idr) {
            self.init_ap(ap).await?;
        }
        let v = self.dap_read_register(ap as u16, reg as u16).await?;
        if matches!(reg, MemApReg::Csw) {
            let mut cache = self.ap_csw_cache.lock().expect("stlink mutex poisoned");
            let idx = (ap as usize) % cache.len();
            cache[idx] = v;
        }
        Ok(v)
    }

    /// Write a MEM-AP register via `WRITE_DAP_REG` (port = AP number).
    pub async fn mem_ap_write(
        &self,
        ap: u8,
        reg: MemApReg,
        value: u32,
    ) -> std::result::Result<(), StLinkError> {
        self.init_ap(ap).await?;
        self.dap_write_register(ap as u16, reg as u16, value)
            .await?;
        if matches!(reg, MemApReg::Csw) {
            let mut cache = self.ap_csw_cache.lock().expect("stlink mutex poisoned");
            let idx = (ap as usize) % cache.len();
            cache[idx] = value;
        }
        Ok(())
    }

    /// Configure MEM-AP CSW for subsequent MEM-AP register accesses.
    pub async fn configure_mem_ap(
        &self,
        cfg: MemAccessConfig,
        size: AccessSize,
    ) -> std::result::Result<(), StLinkError> {
        let csw = mem_csw(&cfg, size);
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
            Err(e) if is_unsupported(&e) => {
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
            Err(e) => Err(SwdError::StLink(e)),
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
            Err(e) if is_unsupported(&e) => {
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
            Err(e) => Err(SwdError::StLink(e)),
        }
    }

    // -----------------------------
    // SWO trace streaming (ST-Link v2/v3 APIv2 command family)
    // -----------------------------

    /// Start SWO trace capture on the probe (`START_TRACE_RX`, 4096-byte buffer).
    ///
    /// `mode` is accepted for API compatibility; the ST-Link start-trace
    /// command only carries the buffer size and SWO source frequency (UART/NRZ
    /// input). Requires firmware with trace support (V2 J13+ / V3+).
    pub async fn swo_start(
        &self,
        baud: u32,
        mode: SwoMode,
    ) -> std::result::Result<(), StLinkError> {
        if baud == 0 {
            return Err(StLinkError::Protocol("SWO baud must be > 0"));
        }
        let _ = mode;
        let ver = self.version().await?;
        if !ver.has_trace() {
            return Err(StLinkError::Protocol(
                "SWO trace requires ST-Link V2 J13+ / V3+",
            ));
        }
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_START_TRACE_RX;
        cmd[2..4].copy_from_slice(&TRACE_SIZE.to_le_bytes());
        cmd[4..8].copy_from_slice(&baud.to_le_bytes());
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
    ///
    /// The two-byte reply is a raw count with no status byte.
    pub async fn swo_trace_bytes_available(&self) -> std::result::Result<u16, StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = DEBUG_APIV2_GET_TRACE_NB;
        self.write_cmd(&cmd).await?;
        let mut buf = [0u8; 2];
        self.read_exact_in(&mut buf).await?;
        Ok(u16::from_le_bytes(buf))
    }

    /// Read exactly `out.len()` SWO trace bytes from the trace bulk endpoint.
    ///
    /// Loops over short USB reads until the requested buffer is filled.
    /// Returns `Protocol` if trace is not active, or `NoEndpoints` if the
    /// layout has no trace IN endpoint.
    pub async fn swo_read(&self, out: &mut [u8]) -> std::result::Result<usize, StLinkError> {
        if !self.swo_active() {
            return Err(StLinkError::Protocol("SWO trace not active"));
        }
        let Some(ep) = self.ep_trace.as_ref() else {
            return Err(StLinkError::NoEndpoints);
        };
        let mut off = 0usize;
        while off < out.len() {
            let n = ep.read(&mut out[off..], self.timeout).await?;
            if n == 0 {
                return Err(StLinkError::Protocol("trace bulk IN returned 0 bytes"));
            }
            off += n;
        }
        Ok(off)
    }

    /// Read available SWO bytes: query count, then read `min(available, out.len())`.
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

    /// Read available SWO bytes and decode complete ITM packets.
    ///
    /// `buf` is a scratch buffer for raw SWO bytes. Incomplete ITM frames are
    /// kept inside `decoder` until more bytes arrive.
    pub async fn swo_read_itm(
        &self,
        decoder: &mut ItmDecoder,
        buf: &mut [u8],
    ) -> std::result::Result<Vec<ItmPacket>, StLinkError> {
        let n = self.swo_read_available(buf).await?;
        if n == 0 {
            return Ok(Vec::new());
        }
        Ok(decoder.push(&buf[..n]))
    }

    // -----------------------------
    // Bulk memory access
    // -----------------------------

    /// Read arbitrary memory into `out` using ST-Link bulk memory commands.
    ///
    /// Uses 32-bit accesses when aligned, 16-bit accesses when supported and
    /// aligned, and 8-bit accesses for unaligned head/tail bytes. Chunk sizes
    /// are bounded by `cfg.chunk_bytes` and each command's probe limit.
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
        let ver = self.version().await?;
        let mut off = 0usize;
        while off < out.len() {
            let remaining = out.len() - off;
            let chunk = remaining.min(cfg.chunk_bytes);
            let align = addr & 3;
            if align == 0 && chunk >= 4 {
                let n = ((chunk / 4) * 4).min(MAX_MEM16_32_TRANSFER);
                self.read_mem_chunk(&ver, addr, &mut out[off..off + n], AccessSize::Word, &cfg)
                    .await?;
                addr = addr.wrapping_add(n as u32);
                off += n;
            } else if align % 2 == 0 && chunk >= 2 && ver.has_mem16() {
                let n = ((chunk / 2) * 2).min(MAX_MEM16_32_TRANSFER);
                self.read_mem_chunk(
                    &ver,
                    addr,
                    &mut out[off..off + n],
                    AccessSize::HalfWord,
                    &cfg,
                )
                .await?;
                addr = addr.wrapping_add(n as u32);
                off += n;
            } else {
                let mut n = chunk.min(ver.max_rw8());
                if align != 0 {
                    n = n.min((4 - align) as usize);
                }
                self.read_mem_chunk(&ver, addr, &mut out[off..off + n], AccessSize::Byte, &cfg)
                    .await?;
                addr = addr.wrapping_add(n as u32);
                off += n;
            }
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
        let ver = self.version().await?;
        let mut off = 0usize;
        while off < data.len() {
            let remaining = data.len() - off;
            let chunk = remaining.min(cfg.chunk_bytes);
            let align = addr & 3;
            if align == 0 && chunk >= 4 {
                let n = ((chunk / 4) * 4).min(MAX_MEM16_32_TRANSFER);
                self.write_mem_chunk(&ver, addr, &data[off..off + n], AccessSize::Word, &cfg)
                    .await?;
                addr = addr.wrapping_add(n as u32);
                off += n;
            } else if align % 2 == 0 && chunk >= 2 && ver.has_mem16() {
                let n = ((chunk / 2) * 2).min(MAX_MEM16_32_TRANSFER);
                self.write_mem_chunk(&ver, addr, &data[off..off + n], AccessSize::HalfWord, &cfg)
                    .await?;
                addr = addr.wrapping_add(n as u32);
                off += n;
            } else {
                let mut n = chunk.min(ver.max_rw8());
                if align != 0 {
                    n = n.min((4 - align) as usize);
                }
                self.write_mem_chunk(&ver, addr, &data[off..off + n], AccessSize::Byte, &cfg)
                    .await?;
                addr = addr.wrapping_add(n as u32);
                off += n;
            }
        }
        Ok(())
    }

    async fn get_rw_status(&self, ver: &StLinkVersion) -> std::result::Result<(), StLinkError> {
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        if ver.has_getlast() {
            cmd[1] = DEBUG_APIV2_GETLASTRWSTATUS2;
            self.write_cmd(&cmd).await?;
            let mut buf = [0u8; 12];
            self.read_exact_in(&mut buf).await?;
            status_result(buf[0])
        } else {
            cmd[1] = DEBUG_APIV2_GETLASTRWSTATUS;
            self.write_cmd(&cmd).await?;
            let mut buf = [0u8; 2];
            self.read_exact_in(&mut buf).await?;
            status_result(buf[0])
        }
    }

    async fn read_mem_chunk(
        &self,
        ver: &StLinkVersion,
        addr: u32,
        out: &mut [u8],
        size: AccessSize,
        cfg: &MemAccessConfig,
    ) -> std::result::Result<(), StLinkError> {
        let len = out.len();
        if len == 0 {
            return Ok(());
        }
        check_mem_chunk(ver, addr, len, size)?;
        check_mem_csw(ver, cfg, size)?;
        let cmd_id = match size {
            AccessSize::Byte => DEBUG_READMEM_8BIT,
            AccessSize::HalfWord => DEBUG_APIV2_READMEM_16BIT,
            AccessSize::Word => DEBUG_READMEM_32BIT,
        };
        let csw = mem_csw(cfg, size);
        let csw_hi = (csw >> 8).to_le_bytes();
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = cmd_id;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..8].copy_from_slice(&(len as u16).to_le_bytes());
        cmd[8] = cfg.ap;
        cmd[9..12].copy_from_slice(&csw_hi[..3]);
        self.write_cmd(&cmd).await?;

        // OpenOCD requests 2 bytes for a single-byte read and keeps the first.
        let read_len = if matches!(size, AccessSize::Byte) && len == 1 {
            2
        } else {
            len
        };
        let mut data = vec![0u8; read_len];
        self.read_exact_in(&mut data).await?;
        if matches!(size, AccessSize::Byte) && len == 1 {
            out[0] = data[0];
        } else {
            out.copy_from_slice(&data);
        }
        self.get_rw_status(ver).await
    }

    async fn write_mem_chunk(
        &self,
        ver: &StLinkVersion,
        addr: u32,
        data: &[u8],
        size: AccessSize,
        cfg: &MemAccessConfig,
    ) -> std::result::Result<(), StLinkError> {
        let len = data.len();
        if len == 0 {
            return Ok(());
        }
        check_mem_chunk(ver, addr, len, size)?;
        check_mem_csw(ver, cfg, size)?;
        let cmd_id = match size {
            AccessSize::Byte => DEBUG_WRITEMEM_8BIT,
            AccessSize::HalfWord => DEBUG_APIV2_WRITEMEM_16BIT,
            AccessSize::Word => DEBUG_WRITEMEM_32BIT,
        };
        let csw = mem_csw(cfg, size);
        let csw_hi = (csw >> 8).to_le_bytes();
        let mut cmd = [0u8; 16];
        cmd[0] = CMD_DEBUG_COMMAND;
        cmd[1] = cmd_id;
        cmd[2..6].copy_from_slice(&addr.to_le_bytes());
        cmd[6..8].copy_from_slice(&(len as u16).to_le_bytes());
        cmd[8] = cfg.ap;
        cmd[9..12].copy_from_slice(&csw_hi[..3]);
        self.write_cmd(&cmd).await?;
        self.ep_out.write_all(data, self.timeout).await?;
        self.get_rw_status(ver).await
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
    if let Some(mut layout) = endpoint_layout_for_pid(pid) {
        let has_out = iface.descriptor().endpoints.iter().any(|ep| {
            ep.address == layout.ep_out && ep.kind == TransferKind::Bulk && ep.direction == Dir::Out
        });
        let has_in = iface.descriptor().endpoints.iter().any(|ep| {
            ep.address == layout.ep_in && ep.kind == TransferKind::Bulk && ep.direction == Dir::In
        });
        if has_out && has_in {
            let has_trace = layout.ep_trace.is_some_and(|addr| {
                iface.descriptor().endpoints.iter().any(|ep| {
                    ep.address == addr && ep.kind == TransferKind::Bulk && ep.direction == Dir::In
                })
            });
            if !has_trace {
                layout.ep_trace = None;
            }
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
            ep_trace,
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
        let dev = simple_device(VID_ST, PID_STLINK_V2, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    fn build_stlink_v3() -> (MockBackend, usb_core::device::DeviceId) {
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x01, TransferKind::Bulk, Dir::Out, 64),
            ep(0x82, TransferKind::Bulk, Dir::In, 64),
        ];
        let dev = simple_device(VID_ST, PID_STLINK_V3E, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    fn v2_j37_version_raw() -> [u8; 6] {
        // V2, J=41, S=7, VID=0x0483, PID=0x3748
        [0x2A, 0x47, 0x83, 0x04, 0x48, 0x37]
    }

    #[tokio::test]
    async fn open_first_v2() {
        let (backend, _id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_first(&host).await.unwrap();
        assert_eq!(st.pid(), PID_STLINK_V2);
        assert_eq!(st.trace_endpoint(), Some(0x83));
    }

    #[tokio::test]
    async fn get_version_reads_bulk_and_caches() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        let ver = st.get_version().await.unwrap();
        assert_eq!(ver.stlink, 2);
        assert_eq!(ver.jtag, 41);
        assert_eq!(ver.swim, 7);
        assert_eq!(ver.msd, 0);
        assert_eq!(ver.vid, VID_ST);
        assert_eq!(ver.pid, PID_STLINK_V2);
        assert!(ver.has_csw());
        assert!(ver.has_getlast());
        assert!(ver.has_trace());

        // cached: no extra USB traffic
        let ver2 = st.version().await.unwrap();
        assert_eq!(ver2, ver);
        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0][0], CMD_GET_VERSION);
        assert_eq!(out[0].len(), 16);
    }

    #[tokio::test]
    async fn get_version_v3_extended() {
        let (backend, id) = build_stlink_v3();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // V3 legacy response: V=3, x=0, y=0
        st.ep_in
            .mock_pipe()
            .push(vec![0x30, 0x00, 0x83, 0x04, 0x4E, 0x37]);
        // Extended: [stlink, swim, jtag, msd, bridge, ?, ?, ?, vid_le, pid_le]
        st.ep_in
            .mock_pipe()
            .push(vec![3, 7, 12, 5, 1, 0, 0, 0, 0x83, 0x04, 0x4E, 0x37]);
        let ver = st.get_version().await.unwrap();
        assert_eq!(ver.stlink, 3);
        assert_eq!(ver.jtag, 12);
        assert_eq!(ver.swim, 7);
        assert_eq!(ver.msd, 5);
        assert_eq!(ver.bridge, 1);
        assert_eq!(ver.pid, PID_STLINK_V3E);
        assert!(ver.is_api_v3());
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][0], CMD_GET_VERSION);
        assert_eq!(writes[1][0], CMD_GET_VERSION_EX);
    }

    #[tokio::test]
    async fn enter_swd_uses_apiv2_enter_and_no_exit_response() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x80]); // enter status
        st.enter_debug(DebugMode::Swd).await.unwrap();
        st.exit_debug().await.unwrap(); // no response

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][0], CMD_DEBUG_COMMAND);
        assert_eq!(out[0][1], DEBUG_APIV2_ENTER);
        assert_eq!(out[0][2], DEBUG_ENTER_SWD_NO_RESET);
        assert_eq!(out[1][0], CMD_DEBUG_COMMAND);
        assert_eq!(out[1][1], DEBUG_EXIT);
    }

    #[tokio::test]
    async fn read_debug_reg_uses_36_and_8_byte_response() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0xEF, 0xBE, 0xAD, 0xDE]);
        let v = st.read_debug_reg(0xE000_EDF0).await.unwrap();
        assert_eq!(v, 0xDEAD_BEEF);

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][1], DEBUG_APIV2_READDEBUGREG);
        assert_eq!(&out[0][2..6], &0xE000_EDF0u32.to_le_bytes());
    }

    #[tokio::test]
    async fn write_debug_reg_uses_35() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x80]);
        st.write_debug_reg(DCB_DHCSR, DHCSR_DBGKEY | DHCSR_C_HALT | DHCSR_C_DEBUGEN)
            .await
            .unwrap();

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][1], DEBUG_APIV2_WRITEDEBUGREG);
        assert_eq!(&out[0][2..6], &DCB_DHCSR.to_le_bytes());
        assert_eq!(
            &out[0][6..10],
            &(DHCSR_DBGKEY | DHCSR_C_HALT | DHCSR_C_DEBUGEN).to_le_bytes()
        );
    }

    #[tokio::test]
    async fn read_mem32_uses_command_then_rw_status2() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // version (J37 => GETLASTRWSTATUS2)
        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        // data phase
        st.ep_in.mock_pipe().push(vec![0x78, 0x56, 0x34, 0x12]);
        // rw status2: 12 bytes, status at 0
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);

        let v = st.read_mem32(0x2000_0000).await.unwrap();
        assert_eq!(v, 0x1234_5678);

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[0][0], CMD_GET_VERSION);
        assert_eq!(out[1][0], CMD_DEBUG_COMMAND);
        assert_eq!(out[1][1], DEBUG_READMEM_32BIT);
        assert_eq!(&out[1][2..6], &0x2000_0000u32.to_le_bytes());
        assert_eq!(&out[1][6..8], &4u16.to_le_bytes());
        assert_eq!(out[2][1], DEBUG_APIV2_GETLASTRWSTATUS2);
    }

    #[tokio::test]
    async fn write_mem32_writes_data_then_rw_status2() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        st.write_mem32(0x2000_0010, 0xDEAD_BEEF).await.unwrap();

        let out = st.ep_out.mock_pipe().writes();
        assert_eq!(out[1][1], DEBUG_WRITEMEM_32BIT);
        assert_eq!(&out[1][2..6], &0x2000_0010u32.to_le_bytes());
        assert_eq!(&out[1][6..8], &4u16.to_le_bytes());
        assert_eq!(&out[2], &0xDEAD_BEEFu32.to_le_bytes());
        assert_eq!(out[3][1], DEBUG_APIV2_GETLASTRWSTATUS2);
    }

    #[tokio::test]
    async fn read_mem_bulk_32bit() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        st.ep_in.mock_pipe().push(vec![1, 2, 3, 4, 5, 6, 7, 8]);
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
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
        assert_eq!(writes[1][1], DEBUG_READMEM_32BIT);
        assert_eq!(&writes[1][6..8], &8u16.to_le_bytes());
        // CSW encoding present for J37
        assert_eq!(writes[1][8], 0);
    }

    #[tokio::test]
    async fn write_mem_bulk_32bit() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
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
        assert_eq!(writes[1][1], DEBUG_WRITEMEM_32BIT);
        assert_eq!(&writes[2], &data);
        assert_eq!(writes[3][1], DEBUG_APIV2_GETLASTRWSTATUS2);
    }

    #[tokio::test]
    async fn status_error_is_reported() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![STATUS_AP_FAULT]); // AP_FAULT, 1-byte status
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

        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec()); // has_trace => true
        // vref_adc=4095, target_adc=2048 (LE u32)
        let mut resp = vec![0u8; 8];
        resp[0..4].copy_from_slice(&4095u32.to_le_bytes());
        resp[4..8].copy_from_slice(&2048u32.to_le_bytes());
        st.ep_in.mock_pipe().push(resp);

        let v = st.get_target_voltage().await.unwrap();
        assert_eq!(v.vref_adc, 4095);
        assert_eq!(v.target_adc, 2048);
        let mv = v.millivolts().unwrap();
        // 2400 * 2048 / 4095 ~= 1200 mV
        assert!((1199..=1201).contains(&mv), "mv={mv}");
    }

    #[test]
    fn version_parse_v2j37() {
        let raw = [0x2A, 0x47, 0x83, 0x04, 0x48, 0x37];
        let v = StLinkVersion::from_bytes(&raw).unwrap();
        assert_eq!(v.stlink, 2);
        assert_eq!(v.jtag, 41);
        assert_eq!(v.swim, 7);
        assert_eq!(v.msd, 0);
        assert_eq!(v.pid, 0x3748);
        assert_eq!(v.vid, VID_ST);
    }

    #[test]
    fn version_parse_v2_1_msd_variant() {
        // MxSy form for STM8 V2-1 PID (x=41>=25, y=7 => swim only)
        let raw = [0x2A, 0x47, 0x83, 0x04, 0x4B, 0x37];
        let v = StLinkVersion::from_bytes(&raw).unwrap();
        assert_eq!(v.jtag, 0);
        assert_eq!(v.swim, 7);
        assert_eq!(v.msd, 41);
    }

    #[test]
    fn itm_decoder_decodes_instrumentation_packets() {
        let mut dec = ItmDecoder::default();
        let pkts = dec.push(&[0x09, 0x41]);
        assert_eq!(
            pkts,
            vec![ItmPacket {
                port: 1,
                payload: vec![0x41]
            }]
        );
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
            Some(0x82)
        );
    }

    #[tokio::test]
    async fn dp_ap_session_uses_dap_reg_commands() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec()); // version
        // init_ap status, CSW write status, TAR write status, DRW write status
        st.ep_in.mock_pipe().push(vec![0x80]); // init_ap
        st.ep_in.mock_pipe().push(vec![0x80]); // CSW
        st.ep_in.mock_pipe().push(vec![0x80]); // TAR
        st.ep_in.mock_pipe().push(vec![0x80]); // DRW

        let cfg = MemAccessConfig {
            ap: 0,
            ..Default::default()
        };
        st.mem_ap_write_u32(cfg, 0x2000_0004, 0xAABB_CCDD)
            .await
            .unwrap();
        let session = st.swd_session();
        assert_eq!(session.ap, 0);

        let writes = st.ep_out.mock_pipe().writes();
        // [0]=get_version, [1]=init_ap, [2]=CSW dap write, [3]=TAR, [4]=DRW
        assert_eq!(writes[1][1], DEBUG_APIV2_INIT_AP);
        assert_eq!(writes[1][2], 0);
        assert_eq!(writes[2][1], DEBUG_APIV2_WRITE_DAP_REG);
        assert_eq!(u16::from_le_bytes([writes[2][2], writes[2][3]]), 0x0000); // AP 0
        assert_eq!(
            u16::from_le_bytes([writes[2][4], writes[2][5]]),
            MemApReg::Csw as u16
        );
        assert_eq!(
            u16::from_le_bytes([writes[3][4], writes[3][5]]),
            MemApReg::Tar as u16
        );
        assert_eq!(&writes[3][6..10], &0x2000_0004u32.to_le_bytes());
        assert_eq!(
            u16::from_le_bytes([writes[4][4], writes[4][5]]),
            MemApReg::Drw as u16
        );
        assert_eq!(&writes[4][6..10], &0xAABB_CCDDu32.to_le_bytes());

        // Second write should skip CSW rewrite (cache hit) and only write TAR+DRW.
        st.ep_in.mock_pipe().push(vec![0x80]); // TAR
        st.ep_in.mock_pipe().push(vec![0x80]); // DRW
        st.mem_ap_write_u32(cfg, 0x2000_0008, 1).await.unwrap();
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes.len(), 7);
        assert_eq!(
            u16::from_le_bytes([writes[5][4], writes[5][5]]),
            MemApReg::Tar as u16
        );
        assert_eq!(
            u16::from_le_bytes([writes[6][4], writes[6][5]]),
            MemApReg::Drw as u16
        );
    }

    #[tokio::test]
    async fn swo_start_stop_and_trace_read() {
        let (backend, id) = build_stlink_v3();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in
            .mock_pipe()
            .push(vec![0x30, 0x00, 0x83, 0x04, 0x4E, 0x37]);
        st.ep_in
            .mock_pipe()
            .push(vec![3, 7, 12, 5, 1, 0, 0, 0, 0x83, 0x04, 0x4E, 0x37]);
        st.ep_in.mock_pipe().push(vec![0x80]); // start status
        st.swo_start(2_000_000, SwoMode::Uart).await.unwrap();
        assert!(st.swo_active());

        // trace endpoint is the stored ep_trace; push data there
        st.ep_trace
            .as_ref()
            .unwrap()
            .mock_pipe()
            .push(vec![0x01, 0x02, 0x03]);
        let mut out = [0u8; 3];
        let n = st.swo_read(&mut out).await.unwrap();
        assert_eq!(n, 3);
        assert_eq!(out, [1, 2, 3]);

        st.ep_in.mock_pipe().push(vec![0x80]); // stop status
        st.swo_stop().await.unwrap();
        assert!(!st.swo_active());

        let writes = st.ep_out.mock_pipe().writes();
        // [0]=get_version, [1]=get_version_ex, [2]=start, [3]=stop
        assert_eq!(writes[2][1], DEBUG_APIV2_START_TRACE_RX);
        assert_eq!(&writes[2][2..4], &TRACE_SIZE.to_le_bytes());
        assert_eq!(&writes[2][4..8], &2_000_000u32.to_le_bytes());
        assert_eq!(writes[3][1], DEBUG_APIV2_STOP_TRACE_RX);
    }

    #[tokio::test]
    async fn flash_programmer_verify_mismatch() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let mut st = StLink::open_id(&host, &id).await.unwrap();

        // version
        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        // write_mem_bulk: rwstatus2
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        // read_mem_bulk: data + rwstatus2 (different data)
        st.ep_in.mock_pipe().push(vec![0, 0, 0, 0]);
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);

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

    #[tokio::test]
    async fn core_halted_reads_dhcsr() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        let mut dhcsr = vec![0x80, 0, 0, 0];
        dhcsr.extend_from_slice(&((1u32 << 17) | 1u32).to_le_bytes()); // S_HALT + C_DEBUGEN
        st.ep_in.mock_pipe().push(dhcsr);
        assert!(st.core_halted().await.unwrap());
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][1], DEBUG_APIV2_READDEBUGREG);
        assert_eq!(&writes[0][2..6], &DCB_DHCSR.to_le_bytes());
    }

    #[tokio::test]
    async fn swo_read_itm_decodes_packets() {
        let (backend, id) = build_stlink_v3();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in
            .mock_pipe()
            .push(vec![0x30, 0x00, 0x83, 0x04, 0x4E, 0x37]);
        st.ep_in
            .mock_pipe()
            .push(vec![3, 7, 12, 5, 1, 0, 0, 0, 0x83, 0x04, 0x4E, 0x37]);
        st.ep_in.mock_pipe().push(vec![0x80]); // start
        st.swo_start(2_000_000, SwoMode::Uart).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x02, 0x00]); // trace byte count = 2
        st.ep_trace
            .as_ref()
            .unwrap()
            .mock_pipe()
            .push(vec![0x09, 0x41]); // ITM port 1, 'A'
        let mut dec = ItmDecoder::default();
        let mut scratch = [0u8; 64];
        let pkts = st.swo_read_itm(&mut dec, &mut scratch).await.unwrap();
        assert_eq!(
            pkts,
            vec![ItmPacket {
                port: 1,
                payload: vec![0x41]
            }]
        );
    }

    #[tokio::test]
    async fn connect_swd_workflow() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        // enter_debug status (no version call)
        st.ep_in.mock_pipe().push(vec![0x80]);
        // dp_clear_sticky_errors -> dap_write_register triggers lazy get_version
        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec());
        st.ep_in.mock_pipe().push(vec![0x80]); // ABORT write status
        st.ep_in.mock_pipe().push(vec![0x80, 0, 0, 0, 0, 0, 0, 0]); // RDBUFF read
        // dp_power_up_debug: CTRL/STAT write + read
        st.ep_in.mock_pipe().push(vec![0x80]);
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0xF0]); // CDBGPWRUPACK|CSYSPWRUPACK
        // dp_read_idcode
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0x77, 0x14, 0xA0, 0x0B]); // DPIDR

        let info = st
            .connect_swd(SwdConnectOptions {
                frequency_hz: 0,
                reset: ResetPolicy::None,
                ap_scan_count: 0,
            })
            .await
            .unwrap();
        assert_eq!(info.dpidr, 0x0BA01477);
        assert_eq!(
            info.ctrl_stat & ((1 << 29) | (1 << 31)),
            (1 << 29) | (1 << 31)
        );
        assert!(info.mem_aps.is_empty());
    }

    #[tokio::test]
    async fn connect_jtag_scans_idcodes() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();

        st.ep_in.mock_pipe().push(vec![0x80]); // enter_debug status
        st.ep_in.mock_pipe().push(v2_j37_version_raw().to_vec()); // lazy version
        st.ep_in.mock_pipe().push(vec![0x80]); // ABORT write status
        st.ep_in.mock_pipe().push(vec![0x80, 0, 0, 0, 0, 0, 0, 0]); // RDBUFF read
        st.ep_in.mock_pipe().push(vec![0x80]); // power up CTRL/STAT write
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 0xF0]); // power up CTRL/STAT read
        // jtag_read_idcodes: 12-byte response
        st.ep_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0x41, 0xBA, 0x00, 0x41, 0, 0, 0, 0]);

        let info = st
            .connect_jtag(JtagConnectOptions {
                frequency_hz: 0,
                reset: ResetPolicy::None,
            })
            .await
            .unwrap();
        assert_eq!(info.idcodes, vec![0x4100_BA41]);
    }
    #[test]
    fn jtag_tap_state_machine_paths() {
        let path = StLink::<MockBackend>::jtag_tms_path(TapState::Reset, TapState::ShiftIr);
        assert_eq!(path, vec![false, true, true, false, false]);
        let path = StLink::<MockBackend>::jtag_tms_path(TapState::ShiftDr, TapState::Idle);
        assert_eq!(path, vec![true, true, false]);
    }

    #[test]
    fn jtag_script_validation() {
        let chain = JtagChain::from_ir_lens(&[4, 5]);
        let script = JtagScript::default().ir_scan(0x00, 9, true).dr_scan_bytes(
            vec![0x00, 0x00, 0x00, 0x00],
            32,
            true,
            TapState::Idle,
        );
        StLink::<MockBackend>::validate_jtag_script(&chain, &script).unwrap();
        let bad = JtagScript::default().ir_scan(0x00, 4, false);
        assert!(StLink::<MockBackend>::validate_jtag_script(&chain, &bad).is_err());
    }

    #[tokio::test]
    async fn reset_halt_sequence_cortex_m_halt() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();
        st.ep_in.mock_pipe().push(vec![0x80]); // halt write_debug_reg status
        st.apply_reset_halt_sequence(ResetHaltSequence {
            profile: TargetProfile::CortexM,
            reset: ResetPolicy::Halt,
            halt_after_reset: false,
        })
        .await
        .unwrap();
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][1], DEBUG_APIV2_WRITEDEBUGREG);
        assert_eq!(&writes[0][2..6], &DCB_DHCSR.to_le_bytes());
    }

    #[tokio::test]
    async fn drive_nrst_command() {
        let (backend, id) = build_stlink_v2();
        let host = Host::from_backend(backend);
        let st = StLink::open_id(&host, &id).await.unwrap();
        st.ep_in.mock_pipe().push(vec![0x80]);
        st.drive_nrst(true).await.unwrap();
        let writes = st.ep_out.mock_pipe().writes();
        assert_eq!(writes[0][0], CMD_DEBUG_COMMAND);
        assert_eq!(writes[0][1], DEBUG_APIV2_DRIVE_NRST);
        assert_eq!(writes[0][2], 1);
    }
}
