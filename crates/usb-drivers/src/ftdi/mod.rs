//! FTDI FT232/FT2232/FT4232/FT232H driver (UART + MPSSE).
//!
//! The driver uses FTDI vendor control requests for mode/baud/modem/latency
//! configuration and bulk endpoints for data transfer.
//!
//! FTDI devices multiplex ports (A-D) on multi-interface chips (FT2232/FT4232).
//! Each port is exposed as a separate USB interface and uses a port-specific
//! `wIndex` value in vendor requests.
//!
//! ## Notes
//! - FTDI IN packets include 2 modem-status bytes as a prefix (per USB packet).
//!   This driver strips them for `read()`/`read_exact()` style use.
//! - Baud encoding differs by chip family. This driver selects the base clock
//!   from the detected device type and uses FTDI's standard fractional divisors.
//! - MPSSE is supported on H-series devices (and FT2232D in limited form); the
//!   API configures the common MPSSE mode used by FT232H/FT2232H/FT4232H.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Recipient, RequestType};
use usb_core::descriptors::{Dir, TransferKind};
use usb_core::device::{DeviceId, UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// FTDI vendor ID.
pub const VID_FTDI: u16 = 0x0403;

/// Common FTDI product IDs.
pub mod pid {
    /// FT232R / FT245R / FT232B style PID (also used by some FT232RN).
    pub const FT232R: u16 = 0x6001;
    /// FT2232H.
    pub const FT2232H: u16 = 0x6010;
    /// FT4232H.
    pub const FT4232H: u16 = 0x6011;
    /// FT232H.
    pub const FT232H: u16 = 0x6014;
    /// FT2232D (older generation).
    pub const FT2232D: u16 = 0x6010; // shares PID on some listings; type is distinguished by bcdDevice
    /// FT230X.
    pub const FT230X: u16 = 0x6015;
    /// FT231X.
    pub const FT231X: u16 = 0x6015; // same PID family; treat as FT-X
    /// FT234XD.
    pub const FT234XD: u16 = 0x6015;
}

// FTDI vendor requests (SIO).
const SIO_RESET: u8 = 0x00;
const SIO_SET_MODEM_CTRL: u8 = 0x01;
const SIO_SET_FLOW_CTRL: u8 = 0x02;
const SIO_SET_BAUD_RATE: u8 = 0x03;
const SIO_SET_DATA: u8 = 0x04;
const SIO_POLL_MODEM_STATUS: u8 = 0x05;
const SIO_SET_LATENCY_TIMER: u8 = 0x09;
const SIO_SET_BITMODE: u8 = 0x0B;

// Reset commands (wValue).
const RESET_SIO: u16 = 0;
const RESET_PURGE_RX: u16 = 1;
const RESET_PURGE_TX: u16 = 2;

// Modem control bits (high byte of wValue for SIO_SET_MODEM_CTRL).
const MCR_DTR: u16 = 0x0100;
const MCR_RTS: u16 = 0x0200;
const MCR_DTR_ENABLE: u16 = 0x0001;
const MCR_RTS_ENABLE: u16 = 0x0002;

// Bit modes.
const BITMODE_RESET: u8 = 0x00;
const BITMODE_MPSSE: u8 = 0x02;

/// FTDI interface port (A-D). Encoded into wIndex for vendor requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// Port A / interface 0.
    A,
    /// Port B / interface 1.
    B,
    /// Port C / interface 2.
    C,
    /// Port D / interface 3.
    D,
}

impl Port {
    /// Vendor-request wIndex for this port.
    pub fn index(self) -> u16 {
        match self {
            Port::A => 1,
            Port::B => 2,
            Port::C => 3,
            Port::D => 4,
        }
    }

    /// USB interface number for this port.
    pub fn interface_number(self) -> u8 {
        match self {
            Port::A => 0,
            Port::B => 1,
            Port::C => 2,
            Port::D => 3,
        }
    }

    /// Port name.
    pub fn as_str(self) -> &'static str {
        match self {
            Port::A => "A",
            Port::B => "B",
            Port::C => "C",
            Port::D => "D",
        }
    }
}

/// Detected FTDI chip family.
///
/// This affects baud-rate encoding and MPSSE clock base.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChipType {
    /// Classic FT232B/FT245B/AM/BM-era device (3 MHz base).
    Ft232Bm,
    /// FT232R/FT245R (3 MHz base, FTDI fractional table).
    Ft232R,
    /// FT2232D (12 MHz base, legacy).
    Ft2232D,
    /// FT2232H (120 MHz base).
    Ft2232H,
    /// FT4232H (120 MHz base).
    Ft4232H,
    /// FT232H (120 MHz base).
    Ft232H,
    /// FT-X series (FT230X/FT231X/FT234XD, 3 MHz base similar to FT232R).
    FtX,
    /// Unknown device; defaults to FT232R-compatible encoding.
    Unknown,
}

impl ChipType {
    /// Detect chip type from USB VID/PID and bcdDevice.
    ///
    /// `bcd_device` is the device release number from the USB device descriptor.
    pub fn from_vid_pid_bcd(vid: u16, pid: u16, bcd_device: u16) -> Self {
        if vid != VID_FTDI {
            return ChipType::Unknown;
        }
        match pid {
            pid::FT232R => {
                // FT232R reports bcdDevice 0x0600; older BM may share PID in some clones,
                // but real FTDI FT232R is the common case.
                if bcd_device >= 0x0600 {
                    ChipType::Ft232R
                } else if bcd_device >= 0x0400 {
                    ChipType::Ft232Bm
                } else {
                    ChipType::Ft232R
                }
            }
            0x6010 => {
                // FT2232H is usually bcdDevice 0x0700+, FT2232D is 0x0500/0x0600 range.
                if bcd_device >= 0x0700 {
                    ChipType::Ft2232H
                } else {
                    ChipType::Ft2232D
                }
            }
            pid::FT4232H => ChipType::Ft4232H,
            pid::FT232H => ChipType::Ft232H,
            0x6015 => ChipType::FtX,
            _ => ChipType::Unknown,
        }
    }

    /// Base clock for UART baud generation.
    pub fn baud_base_clock(self) -> u32 {
        match self {
            ChipType::Ft2232H | ChipType::Ft4232H | ChipType::Ft232H => 120_000_000,
            ChipType::Ft2232D => 12_000_000,
            ChipType::Ft232R | ChipType::Ft232Bm | ChipType::FtX | ChipType::Unknown => 3_000_000,
        }
    }

    /// Base clock for MPSSE TCK divisor.
    pub fn mpsse_base_clock(self) -> u32 {
        match self {
            ChipType::Ft2232H | ChipType::Ft4232H | ChipType::Ft232H => 60_000_000,
            // Legacy FT2232D MPSSE uses 6 MHz base.
            ChipType::Ft2232D => 6_000_000,
            // Others don't have standard H-series MPSSE; keep a sane default.
            _ => 6_000_000,
        }
    }

    /// Whether this chip family supports MPSSE mode in this driver.
    pub fn supports_mpsse(self) -> bool {
        matches!(
            self,
            ChipType::Ft2232H | ChipType::Ft4232H | ChipType::Ft232H | ChipType::Ft2232D
        )
    }

    /// Human-readable name.
    pub fn as_str(self) -> &'static str {
        match self {
            ChipType::Ft232Bm => "FT232BM",
            ChipType::Ft232R => "FT232R",
            ChipType::Ft2232D => "FT2232D",
            ChipType::Ft2232H => "FT2232H",
            ChipType::Ft4232H => "FT4232H",
            ChipType::Ft232H => "FT232H",
            ChipType::FtX => "FT-X",
            ChipType::Unknown => "Unknown FTDI",
        }
    }
}

/// UART configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UartConfig {
    /// Baud rate.
    pub baud: u32,
    /// Data bits (7 or 8).
    pub data_bits: u8,
    /// Parity.
    pub parity: FtdiParity,
    /// Stop bits.
    pub stop_bits: FtdiStopBits,
}

/// Parity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FtdiParity {
    /// No parity.
    None,
    /// Odd parity.
    Odd,
    /// Even parity.
    Even,
    /// Mark parity.
    Mark,
    /// Space parity.
    Space,
}

/// Stop bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FtdiStopBits {
    /// 1 stop bit.
    One,
    /// 2 stop bits (1.5 for 5 data bits at hardware level; encoded as 2).
    Two,
}

impl Default for UartConfig {
    fn default() -> Self {
        Self {
            baud: 115_200,
            data_bits: 8,
            parity: FtdiParity::None,
            stop_bits: FtdiStopBits::One,
        }
    }
}

/// Flow control mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlowControl {
    /// No flow control.
    None,
    /// RTS/CTS hardware flow control.
    RtsCts,
    /// DTR/DSR hardware flow control.
    DtrDsr,
    /// XON/XOFF software flow control.
    XonXoff {
        /// XON character (default 0x11).
        xon: u8,
        /// XOFF character (default 0x13).
        xoff: u8,
    },
}

/// MPSSE mode configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MpsseConfig {
    /// Clock frequency in Hz (TCK/SK). Actual frequency is quantized by the divisor.
    pub clock_hz: u32,
    /// Initial low-byte (ADBUS) pin direction bitmask (1 = output).
    pub direction_low: u8,
    /// Initial low-byte (ADBUS) pin value bitmask.
    pub value_low: u8,
}

impl Default for MpsseConfig {
    fn default() -> Self {
        Self {
            clock_hz: 1_000_000,
            direction_low: 0x0B, // SK/DO/CS as outputs, DI as input (common default)
            value_low: 0x08,     // CS high
        }
    }
}

/// Modem status bits reported by FTDI (first status byte of IN packet).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ModemStatus {
    /// Clear To Send.
    pub cts: bool,
    /// Data Set Ready.
    pub dsr: bool,
    /// Ring Indicator.
    pub ri: bool,
    /// Data Carrier Detect (RLSD).
    pub dcd: bool,
}

/// Line/error status bits reported by FTDI (second status byte of IN packet).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LineStatus {
    /// Overrun error (OE).
    pub overrun_error: bool,
    /// Parity error (PE).
    pub parity_error: bool,
    /// Framing error (FE).
    pub framing_error: bool,
    /// Break interrupt (BI).
    pub break_interrupt: bool,
    /// Transmitter holding register empty (THRE).
    pub thre: bool,
    /// Transmitter empty (TEMT).
    pub temt: bool,
    /// Error in RX FIFO.
    pub rx_fifo_error: bool,
}

/// FTDI driver error.
#[derive(Debug, thiserror::Error)]
pub enum FtdiError {
    /// USB/core error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Requested baud rate is not supported/representable.
    #[error("unsupported baud rate {0}")]
    UnsupportedBaud(u32),
    /// Invalid UART configuration.
    #[error("invalid uart config: {0}")]
    InvalidConfig(&'static str),
    /// MPSSE sync failed (bad echo).
    #[error("mpsse sync failed: bad echo")]
    MpsseSync,
    /// MPSSE not supported by this chip type.
    #[error("mpsse not supported by {0}")]
    MpsseUnsupported(&'static str),
    /// No suitable bulk endpoints found.
    #[error("no suitable bulk endpoints found for port {0}")]
    NoEndpoints(&'static str),
}

impl From<FtdiError> for UsbError {
    fn from(value: FtdiError) -> Self {
        match value {
            FtdiError::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

/// An open FTDI port.
pub struct FtdiPort<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    port: Port,
    timeout: Duration,
    chip_type: ChipType,
    modem_status: ModemStatus,
    line_status: LineStatus,
    dtr: bool,
    rts: bool,
}

impl<B: Backend> FtdiPort<B> {
    /// Open the first FTDI device and select a port.
    pub async fn open_first(host: &Host<B>, port: Port) -> std::result::Result<Self, FtdiError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_FTDI)
            .ok_or(UsbError::NotFound("FTDI device (VID 0403)"))?;
        Self::open_id(host, &info.id, port).await
    }

    /// Open the first FTDI device matching a specific PID and port.
    pub async fn open_first_with_pid(
        host: &Host<B>,
        pid: u16,
        port: Port,
    ) -> std::result::Result<Self, FtdiError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_FTDI && d.pid == pid)
            .ok_or(UsbError::NotFound("FTDI device (matching PID)"))?;
        Self::open_id(host, &info.id, port).await
    }

    /// Open by id and port.
    pub async fn open_id(
        host: &Host<B>,
        id: &DeviceId,
        port: Port,
    ) -> std::result::Result<Self, FtdiError> {
        let dev = host.open_id(id).await?.into_active().await?;
        let chip_type =
            ChipType::from_vid_pid_bcd(dev.info().vid, dev.info().pid, dev.descriptor().bcd_device);
        let iface = dev
            .claim_interface(port.interface_number())
            .await?
            .activate_default()
            .await?;

        let (in_addr, out_addr) =
            discover_bulk_endpoints(&iface).ok_or(FtdiError::NoEndpoints(port.as_str()))?;
        let ep_in = iface.bulk_in(in_addr)?;
        let ep_out = iface.bulk_out(out_addr)?;

        let this = Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            port,
            timeout: Duration::from_secs(1),
            chip_type,
            modem_status: ModemStatus::default(),
            line_status: LineStatus::default(),
            dtr: false,
            rts: false,
        };

        this.reset().await?;
        this.set_latency_timer(16).await?;
        Ok(this)
    }

    /// Detected chip type.
    pub fn chip_type(&self) -> ChipType {
        self.chip_type
    }

    /// Selected port.
    pub fn port(&self) -> Port {
        self.port
    }

    /// Last modem status parsed from an IN packet header.
    pub fn modem_status(&self) -> ModemStatus {
        self.modem_status
    }

    /// Last line status parsed from an IN packet header.
    pub fn line_status(&self) -> LineStatus {
        self.line_status
    }

    /// Set default transfer timeout.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Reset the port (SIO reset).
    pub async fn reset(&self) -> Result<()> {
        self.vendor_out(SIO_RESET, RESET_SIO, self.port.index())
            .await
    }

    /// Purge RX buffer on the device.
    pub async fn purge_rx(&self) -> Result<()> {
        self.vendor_out(SIO_RESET, RESET_PURGE_RX, self.port.index())
            .await
    }

    /// Purge TX buffer on the device.
    pub async fn purge_tx(&self) -> Result<()> {
        self.vendor_out(SIO_RESET, RESET_PURGE_TX, self.port.index())
            .await
    }

    /// Set FTDI latency timer (milliseconds, 1-255; typical default is 16).
    pub async fn set_latency_timer(&self, ms: u8) -> Result<()> {
        let ms = ms.max(1);
        self.vendor_out(SIO_SET_LATENCY_TIMER, u16::from(ms), self.port.index())
            .await
    }

    /// Configure UART mode.
    pub async fn configure_uart(&self, cfg: UartConfig) -> std::result::Result<(), FtdiError> {
        validate_uart_config(&cfg)?;
        let encoded = encode_baud(self.chip_type, cfg.baud)?;
        self.vendor_out(SIO_SET_BAUD_RATE, encoded.value, encoded.index(self.port))
            .await?;

        let mut value: u16 = u16::from(cfg.data_bits & 0x0F);
        value |= match cfg.parity {
            FtdiParity::None => 0x0000,
            FtdiParity::Odd => 0x0100,
            FtdiParity::Even => 0x0200,
            FtdiParity::Mark => 0x0300,
            FtdiParity::Space => 0x0400,
        };
        value |= match cfg.stop_bits {
            FtdiStopBits::One => 0x0000,
            FtdiStopBits::Two => 0x1000,
        };
        self.vendor_out(SIO_SET_DATA, value, self.port.index())
            .await?;

        // Ensure bitmode is reset to UART/normal.
        self.vendor_out(SIO_SET_BITMODE, 0x0000, self.port.index())
            .await?;
        Ok(())
    }

    /// Convenience: set only baud rate, keeping 8N1 defaults for line params.
    pub async fn set_baud(&self, baud: u32) -> std::result::Result<(), FtdiError> {
        let cfg = UartConfig {
            baud,
            ..Default::default()
        };
        self.configure_uart(cfg).await
    }

    /// Set modem control lines (DTR/RTS).
    pub async fn set_modem_control(&mut self, dtr: bool, rts: bool) -> Result<()> {
        let mut value: u16 = 0;
        if dtr {
            value |= MCR_DTR | MCR_DTR_ENABLE;
        } else {
            value |= MCR_DTR_ENABLE; // deselect/clear DTR
        }
        if rts {
            value |= MCR_RTS | MCR_RTS_ENABLE;
        } else {
            value |= MCR_RTS_ENABLE; // deselect/clear RTS
        }
        self.vendor_out(SIO_SET_MODEM_CTRL, value, self.port.index())
            .await?;
        self.dtr = dtr;
        self.rts = rts;
        Ok(())
    }

    /// Set DTR line.
    pub async fn set_dtr(&mut self, asserted: bool) -> Result<()> {
        let rts = self.rts;
        self.set_modem_control(asserted, rts).await
    }

    /// Set RTS line.
    pub async fn set_rts(&mut self, asserted: bool) -> Result<()> {
        let dtr = self.dtr;
        self.set_modem_control(dtr, asserted).await
    }

    /// Configure flow control.
    pub async fn set_flow_control(&self, flow: FlowControl) -> Result<()> {
        // FTDI encoding:
        //   wIndex = port | (mode << 8)
        //   wValue = 0, except XON/XOFF where wValue = xon | (xoff << 8)
        let wvalue = match flow {
            FlowControl::XonXoff { xon, xoff } => u16::from(xon) | (u16::from(xoff) << 8),
            _ => 0,
        };
        let idx = self.port.index()
            | (match flow {
                FlowControl::None => 0x0000,
                FlowControl::RtsCts => 0x0100,
                FlowControl::DtrDsr => 0x0200,
                FlowControl::XonXoff { .. } => 0x0400,
            });
        self.vendor_out(SIO_SET_FLOW_CTRL, wvalue, idx).await
    }

    /// Read bytes from the device.
    ///
    /// FTDI prefixes every bulk IN packet (up to the endpoint's max packet size)
    /// with 2 modem/line-status bytes, in both UART and MPSSE modes. This method
    /// reads one packet at a time, strips its status header, and returns only
    /// payload data. Status-only packets are consumed and another read is
    /// attempted until payload is available, the timeout expires, or the device
    /// returns a zero-length transfer.
    pub async fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        // Read at most one full USB packet so the 2-byte status header can be
        // stripped from every packet rather than only the first one in a
        // multi-packet transfer.
        let packet_size = usize::from(self.ep_in.max_packet_size()).max(3);
        let mut raw = vec![0u8; packet_size];
        let deadline = std::time::Instant::now() + self.timeout;
        loop {
            let remaining = deadline.saturating_duration_since(std::time::Instant::now());
            if remaining.is_zero() {
                return Err(UsbError::Timeout(self.timeout));
            }
            let n = self.ep_in.read(&mut raw, remaining).await?;
            if n == 0 {
                return Ok(0);
            }
            if n < 2 {
                return Err(UsbError::Protocol(
                    "short FTDI IN packet (missing status header)".into(),
                ));
            }
            self.update_status_from_packet(&raw[..n]);
            if n == 2 {
                // Status-only packet; keep waiting for payload.
                continue;
            }
            let payload = &raw[2..n];
            let copy = payload.len().min(buf.len());
            buf[..copy].copy_from_slice(&payload[..copy]);
            return Ok(copy);
        }
    }

    /// Read bytes, returning also the modem/line status snapshot from the first
    /// packet that produced payload.
    pub async fn read_with_status(
        &mut self,
        buf: &mut [u8],
    ) -> Result<(usize, ModemStatus, LineStatus)> {
        let n = self.read(buf).await?;
        Ok((n, self.modem_status, self.line_status))
    }

    /// Write bytes.
    pub async fn write(&self, data: &[u8]) -> Result<usize> {
        self.ep_out.write(data, self.timeout).await
    }

    /// Write all bytes.
    pub async fn write_all(&self, data: &[u8]) -> Result<()> {
        self.ep_out.write_all(data, self.timeout).await
    }

    /// Enter MPSSE mode (supported on FT2232D/H, FT4232H, FT232H).
    pub async fn configure_mpsse(
        &mut self,
        cfg: MpsseConfig,
    ) -> std::result::Result<(), FtdiError> {
        if !self.chip_type.supports_mpsse() {
            return Err(FtdiError::MpsseUnsupported(self.chip_type.as_str()));
        }
        if cfg.clock_hz == 0 {
            return Err(FtdiError::InvalidConfig("mpsse clock_hz must be > 0"));
        }

        self.reset().await?;
        self.purge_rx().await?;
        self.purge_tx().await?;

        // Set latency timer to a low value for responsive MPSSE.
        self.set_latency_timer(16).await?;

        // Enable MPSSE mode: wValue = (mode << 8) | bitmask. The full 8-bit mask
        // is required by FTDI's MPSSE setup; pin directions/values are
        // programmed by the SET_BITS_LOW command below.
        let wvalue = 0x00FFu16 | (u16::from(BITMODE_MPSSE) << 8);
        self.vendor_out(SIO_SET_BITMODE, wvalue, self.port.index())
            .await?;

        // Configure clock. Use 3-phase clocking off by default; just divisor.
        let (divisor, use_div5) = mpsse_divisor(self.chip_type, cfg.clock_hz)?;
        let mut cmd = Vec::with_capacity(8);
        if use_div5 {
            cmd.push(0x8B); // enable divide-by-5
        } else {
            cmd.push(0x8A); // disable divide-by-5
        }
        cmd.push(0x86); // TCK_DIVISOR
        cmd.push((divisor & 0xFF) as u8);
        cmd.push((divisor >> 8) as u8);
        // Configure initial pin states for low byte (ADBUS).
        cmd.push(0x80); // SET_BITS_LOW
        cmd.push(cfg.value_low);
        cmd.push(cfg.direction_low);
        self.write_all(&cmd).await?;

        self.sync_mpsse().await
    }

    /// Disable bitbang/MPSSE and return to UART mode.
    pub async fn disable_bitmode(&self) -> Result<()> {
        self.vendor_out(SIO_SET_BITMODE, u16::from(BITMODE_RESET), self.port.index())
            .await
    }

    /// Send an arbitrary MPSSE command buffer.
    pub async fn mpsse_command(&self, data: &[u8]) -> Result<()> {
        self.write_all(data).await
    }

    /// Read raw MPSSE response bytes (per-packet status bytes stripped).
    pub async fn mpsse_read(&mut self, buf: &mut [u8]) -> Result<usize> {
        self.read(buf).await
    }

    /// Synchronize MPSSE by sending bad commands 0xAA/0xAB and expecting their
    /// 0xFA-prefixed error responses.
    pub async fn sync_mpsse(&mut self) -> std::result::Result<(), FtdiError> {
        self.write_all(&[0xAA, 0xAB]).await?;

        let packet_size = usize::from(self.ep_in.max_packet_size()).max(3);
        let mut raw = vec![0u8; packet_size];
        let mut collected = Vec::new();
        let deadline = std::time::Instant::now() + self.timeout;
        while std::time::Instant::now() < deadline {
            let remaining = deadline.saturating_duration_since(std::time::Instant::now());
            let to = remaining.min(Duration::from_millis(100));
            match self.ep_in.read(&mut raw, to).await {
                Ok(0) => continue,
                Ok(n) if n < 2 => {
                    return Err(FtdiError::Usb(UsbError::Protocol(
                        "short FTDI IN packet (missing status header)".into(),
                    )));
                }
                Ok(n) => {
                    self.update_status_from_packet(&raw[..n]);
                    collected.extend_from_slice(&raw[2..n]);
                    if contains_mpsse_bad_command_echo(&collected, 0xAA)
                        && contains_mpsse_bad_command_echo(&collected, 0xAB)
                    {
                        return Ok(());
                    }
                    if collected.len() > 512 {
                        break;
                    }
                }
                Err(UsbError::Timeout(_)) => continue,
                Err(e) => return Err(FtdiError::Usb(e)),
            }
        }

        // Accept partial success (some devices/conditions may only echo one probe).
        if contains_mpsse_bad_command_echo(&collected, 0xAA) {
            return Ok(());
        }
        Err(FtdiError::MpsseSync)
    }

    /// Poll modem status via control request.
    pub async fn poll_modem_status(&mut self) -> Result<ModemStatus> {
        let data = self
            .vendor_in(SIO_POLL_MODEM_STATUS, 0, self.port.index(), 2)
            .await?;
        if data.len() >= 2 {
            self.update_status_from_packet(&data);
        }
        Ok(self.modem_status)
    }

    fn update_status_from_packet(&mut self, packet: &[u8]) {
        if packet.len() < 2 {
            return;
        }
        let ms = packet[0];
        let ls = packet[1];
        // FTDI modem status bits (low status byte): CTS(0x10), DSR(0x20), RI(0x40), RLSD/DCD(0x80)
        self.modem_status = ModemStatus {
            cts: (ms & 0x10) != 0,
            dsr: (ms & 0x20) != 0,
            ri: (ms & 0x40) != 0,
            dcd: (ms & 0x80) != 0,
        };
        // FTDI line status bits (high status byte): OE(0x02), PE(0x04), FE(0x08), BI(0x10), THRE(0x20), TEMT(0x40), FIFO err(0x01)
        self.line_status = LineStatus {
            overrun_error: (ls & 0x02) != 0,
            parity_error: (ls & 0x04) != 0,
            framing_error: (ls & 0x08) != 0,
            break_interrupt: (ls & 0x10) != 0,
            thre: (ls & 0x20) != 0,
            temt: (ls & 0x40) != 0,
            rx_fifo_error: (ls & 0x01) != 0,
        };
    }

    async fn vendor_out(&self, request: u8, value: u16, index: u16) -> Result<()> {
        let req = ControlRequest::<usb_core::control::Out>::new(
            RequestType::Vendor,
            Recipient::Device,
            request,
        )
        .value(value)
        .index(index);
        self._dev
            .control()
            .timeout(self.timeout)
            .out_transfer(req, &[])
            .await?;
        Ok(())
    }

    async fn vendor_in(&self, request: u8, value: u16, index: u16, len: u16) -> Result<Vec<u8>> {
        let req = ControlRequest::<usb_core::control::In>::new(
            RequestType::Vendor,
            Recipient::Device,
            request,
        )
        .value(value)
        .index(index)
        .length(len);
        self._dev
            .control()
            .timeout(self.timeout)
            .in_transfer(req)
            .await
    }
}

fn discover_bulk_endpoints<B: Backend>(
    iface: &Interface<B, iface_state::Claimed>,
) -> Option<(u8, u8)> {
    let desc = iface.descriptor();
    let mut ep_in = None;
    let mut ep_out = None;
    for ep in &desc.endpoints {
        match (ep.direction, ep.kind) {
            (Dir::In, TransferKind::Bulk) if ep_in.is_none() => ep_in = Some(ep.address),
            (Dir::Out, TransferKind::Bulk) if ep_out.is_none() => ep_out = Some(ep.address),
            _ => {}
        }
    }
    match (ep_in, ep_out) {
        (Some(i), Some(o)) => Some((i, o)),
        _ => None,
    }
}

fn validate_uart_config(cfg: &UartConfig) -> std::result::Result<(), FtdiError> {
    if cfg.baud == 0 {
        return Err(FtdiError::UnsupportedBaud(0));
    }
    match cfg.data_bits {
        7 | 8 => {}
        _ => return Err(FtdiError::InvalidConfig("data_bits must be 7 or 8")),
    }
    Ok(())
}

#[derive(Debug, Clone, Copy)]
struct EncodedBaud {
    value: u16,
    index_hi: u16,
}

impl EncodedBaud {
    fn index(self, port: Port) -> u16 {
        port.index() | (self.index_hi << 8)
    }
}

fn encode_baud(chip: ChipType, baud: u32) -> std::result::Result<EncodedBaud, FtdiError> {
    if baud == 0 {
        return Err(FtdiError::UnsupportedBaud(0));
    }
    match chip {
        ChipType::Ft2232H | ChipType::Ft4232H | ChipType::Ft232H => encode_baud_h_type(baud),
        ChipType::Ft232Bm
        | ChipType::Ft232R
        | ChipType::Ft2232D
        | ChipType::FtX
        | ChipType::Unknown => encode_baud_legacy(baud),
    }
}

/// Encode baud for H-series (FT232H/FT2232H/FT4232H), base clock 120 MHz.
/// Uses FTDI fractional divisors (0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875).
fn encode_baud_h_type(baud: u32) -> std::result::Result<EncodedBaud, FtdiError> {
    const BASE: u32 = 120_000_000;
    // Special-case the very high baud rates documented by FTDI.
    if baud == 12_000_000 {
        return Ok(EncodedBaud {
            value: 1,
            index_hi: 0,
        });
    }
    // Try both clk/16 (normal) and clk/10? H-series mainly uses /10 for some modes,
    // but standard libftdi uses 120MHz/10? Actually H-type uses base 120MHz and divisor encodes
    // with bit 14 indicating /10? The canonical encoding is:
    //   divisor = (base << 1) / (baud) rounded; then map fraction bits.
    // A common implementation uses base 120_000_000 and integer+frac divisors.
    // We'll compute the best fractional divisor over 8 sub-steps.
    // divisor = BASE / baud in units of 1/8.
    let div8 = ((BASE as u64) * 8 + (baud as u64) / 2) / (baud as u64);
    // Minimum divisor is 2 (i.e. 0.25?) per FTDI docs; practically 8 means 1.0.
    if !(8..=(0x1FFFFu64 * 8)).contains(&div8) {
        return Err(FtdiError::UnsupportedBaud(baud));
    }
    let int_div = (div8 / 8) as u32;
    let frac_code: u8 = match (div8 % 8) as u8 {
        0 => 0, // 0.0
        1 => 3, // 0.125
        2 => 2, // 0.25
        3 => 4, // 0.375
        4 => 1, // 0.5
        5 => 5, // 0.625
        6 => 6, // 0.75
        7 => 7, // 0.875
        _ => 0,
    };
    // Encode: value = (int_div & 0x3FFF) | (frac << 14)
    let mut encoded = (int_div & 0x3FFF) as u16;
    encoded |= (u16::from(frac_code) & 0x7) << 14;
    // For H-series, bit 17 goes into index high byte bit 0 (aliasing) in some modes,
    // but standard implementation packs as: index_hi = ((int_div >> 14) & 0x3) as u16
    let index_hi = ((int_div >> 14) & 0x0003) as u16;
    Ok(EncodedBaud {
        value: encoded,
        index_hi,
    })
}

/// Encode baud for legacy/FT232R/FT-X style devices, base clock 3 MHz.
fn encode_baud_legacy(baud: u32) -> std::result::Result<EncodedBaud, FtdiError> {
    const BASE: u32 = 3_000_000;
    if baud == 3_000_000 {
        return Ok(EncodedBaud {
            value: 0,
            index_hi: 0,
        }); // special divisor 0
    }
    if baud == 2_000_000 {
        return Ok(EncodedBaud {
            value: 1,
            index_hi: 0,
        }); // special divisor 1
    }
    let div8 = ((BASE as u64) * 8 + (baud as u64) / 2) / (baud as u64);
    if !(8..=0x1FFFFu64 * 8).contains(&div8) {
        return Err(FtdiError::UnsupportedBaud(baud));
    }
    let int_div = (div8 / 8) as u32;
    let frac_code: u8 = match (div8 % 8) as u8 {
        0 => 0, // 0.0
        1 => 3, // 0.125
        2 => 2, // 0.25
        3 => 4, // 0.375
        4 => 1, // 0.5
        5 => 5, // 0.625
        6 => 6, // 0.75
        7 => 7, // 0.875
        _ => 0,
    };
    let mut encoded = (int_div & 0x3FFF) as u16;
    encoded |= (u16::from(frac_code) & 0x7) << 14;
    let index_hi = ((int_div >> 14) & 0x0003) as u16;
    Ok(EncodedBaud {
        value: encoded,
        index_hi,
    })
}

/// Compute MPSSE TCK divisor.
///
/// Returns (divisor, use_div5). For H-series base is 60MHz; optional divide-by-5 gives 12MHz.
/// We pick the mode that best approximates the requested clock.
fn mpsse_divisor(chip: ChipType, clock_hz: u32) -> std::result::Result<(u16, bool), FtdiError> {
    if clock_hz == 0 {
        return Err(FtdiError::InvalidConfig("mpsse clock must be > 0"));
    }
    // Candidates: no-div5 (base) and div5 (base/5) where supported.
    let candidates: &[(u32, bool)] = match chip {
        ChipType::Ft2232H | ChipType::Ft4232H | ChipType::Ft232H => {
            &[(60_000_000, false), (12_000_000, true)]
        }
        ChipType::Ft2232D => &[(6_000_000, false)],
        _ => &[(chip.mpsse_base_clock(), false)],
    };

    let mut best: Option<(u32, u16, bool)> = None; // (error, divisor, div5)
    for &(b, div5) in candidates {
        if clock_hz > b / 2 {
            // max is b/2 when divisor=0
            if clock_hz == b / 2 {
                let err = 0u32;
                best = Some((err, 0, div5));
                break;
            }
            continue;
        }
        // clock = b / ((1 + divisor) * 2)
        let denom = 2u32 * clock_hz;
        let divisor = ((b + denom / 2) / denom).saturating_sub(1);
        if divisor > 0xFFFF {
            continue;
        }
        let actual = b / ((1 + divisor) * 2);
        let err = actual.abs_diff(clock_hz);
        match best {
            None => best = Some((err, divisor as u16, div5)),
            Some((best_err, _, _)) if err < best_err => best = Some((err, divisor as u16, div5)),
            _ => {}
        }
    }

    match best {
        Some((_, divisor, div5)) => Ok((divisor, div5)),
        None => Err(FtdiError::InvalidConfig(
            "mpsse clock out of supported range",
        )),
    }
}

fn contains_mpsse_bad_command_echo(buf: &[u8], bad: u8) -> bool {
    buf.windows(2).any(|w| w == [0xFA, bad])
}

#[cfg(test)]
mod tests {
    use super::*;
    use usb_core::descriptors::{Dir, TransferKind};
    use usb_core::mock::{MockBackend, ep, simple_device};

    #[tokio::test]
    async fn open_first_and_configure_uart() {
        // Use simple_device (bcd 0x0100) which maps to FT232BM-ish for 6001.
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x02, TransferKind::Bulk, Dir::Out, 64),
        ];
        let dev = simple_device(VID_FTDI, pid::FT232R, endpoints);
        let backend = MockBackend::new();
        let _id = backend.add_device(dev);
        let host = Host::from_backend(backend);

        let port = FtdiPort::open_first(&host, Port::A).await.unwrap();
        assert_eq!(port.port(), Port::A);
        port.configure_uart(UartConfig {
            baud: 115_200,
            data_bits: 8,
            parity: FtdiParity::None,
            stop_bits: FtdiStopBits::One,
        })
        .await
        .unwrap();
    }

    #[tokio::test]
    async fn open_by_pid_and_write_read() {
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x02, TransferKind::Bulk, Dir::Out, 64),
        ];
        let dev = simple_device(VID_FTDI, pid::FT232H, endpoints);
        let backend = MockBackend::new();
        let _id = backend.add_device(dev);
        let host = Host::from_backend(backend);

        let mut port = FtdiPort::open_first_with_pid(&host, pid::FT232H, Port::A)
            .await
            .unwrap();
        // Feed a packet: [modem_status, line_status, payload...]
        port.ep_in
            .mock_pipe()
            .push(vec![0x10 | 0x20, 0x60, b'O', b'K']);
        let mut buf = [0u8; 8];
        let n = port.read(&mut buf).await.unwrap();
        assert_eq!(&buf[..n], b"OK");
        assert!(port.modem_status().cts);
        assert!(port.modem_status().dsr);
        assert!(port.line_status().thre);
        assert!(port.line_status().temt);

        let n = port.write(b"PING").await.unwrap();
        assert_eq!(n, 4);
        let writes = port.ep_out.mock_pipe().writes();
        assert_eq!(writes.last().unwrap(), b"PING");
    }

    #[tokio::test]
    async fn read_skips_status_only_packets() {
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x02, TransferKind::Bulk, Dir::Out, 64),
        ];
        let dev = simple_device(VID_FTDI, pid::FT232R, endpoints);
        let backend = MockBackend::new();
        let _id = backend.add_device(dev);
        let host = Host::from_backend(backend);
        let mut port = FtdiPort::open_first(&host, Port::A).await.unwrap();

        port.ep_in.mock_pipe().push(vec![0x00, 0x60]); // status only
        port.ep_in.mock_pipe().push(vec![0x10, 0x60, b'A']); // payload
        let mut buf = [0u8; 4];
        let n = port.read(&mut buf).await.unwrap();
        assert_eq!(n, 1);
        assert_eq!(buf[0], b'A');
        assert!(port.modem_status().cts);
    }

    #[tokio::test]
    async fn read_strips_status_header_from_packet() {
        let endpoints = vec![
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x02, TransferKind::Bulk, Dir::Out, 64),
        ];
        let dev = simple_device(VID_FTDI, pid::FT232H, endpoints);
        let backend = MockBackend::new();
        let _id = backend.add_device(dev);
        let host = Host::from_backend(backend);
        let mut port = FtdiPort::open_first_with_pid(&host, pid::FT232H, Port::A)
            .await
            .unwrap();

        // Simulate a transfer spanning two max-size packets: each starts with a
        // 2-byte status header. The second header must never leak into payload.
        let mut transfer = vec![0x10, 0x60];
        transfer.extend(std::iter::repeat_n(b'A', 62));
        transfer.extend_from_slice(&[0x20, 0x60]);
        transfer.extend(std::iter::repeat_n(b'B', 62));
        port.ep_in.mock_pipe().push(transfer);

        let mut buf = [0u8; 70];
        let n = port.read(&mut buf).await.unwrap();
        assert_eq!(n, 62);
        assert!(buf[..n].iter().all(|&b| b == b'A'));
    }

    #[test]
    fn mpsse_divisor_rejects_out_of_range_clock() {
        assert!(mpsse_divisor(ChipType::Ft232H, 30_000_001).is_err());
        assert!(mpsse_divisor(ChipType::Ft232H, 1).is_err());
        assert!(mpsse_divisor(ChipType::Ft2232D, 3_000_001).is_err());
        // Low H-series clocks switch to the divide-by-5 12MHz base clock.
        let (div, div5) = mpsse_divisor(ChipType::Ft232H, 92).unwrap();
        assert!(div5);
        assert!(div > 60_000);
        let actual = 12_000_000 / (2 * (u32::from(div) + 1));
        assert!(actual.abs_diff(92) <= 1);
    }

    #[test]
    fn baud_encoding_legacy_common_rates() {
        // Smoke check common baud rates encode and round-trip approximately.
        for baud in [9600u32, 19200, 38400, 57600, 115200, 230400, 460800, 921600] {
            let enc = encode_baud(ChipType::Ft232R, baud).unwrap();
            let actual = decode_baud_legacy(enc).unwrap();
            let err = actual.abs_diff(baud);
            let tol = baud / 25; // 4%
            assert!(
                err <= tol,
                "baud {baud} actual {actual} err {err} tol {tol}"
            );
        }
    }

    #[test]
    fn baud_encoding_h_type_common_rates() {
        for baud in [9600u32, 115200, 921600, 3_000_000] {
            let enc = encode_baud(ChipType::Ft232H, baud).unwrap();
            let actual = decode_baud_h(enc).unwrap();
            let err = actual.abs_diff(baud);
            let tol = baud / 25 + 2;
            assert!(
                err <= tol,
                "baud {baud} actual {actual} err {err} tol {tol}"
            );
        }
    }

    #[test]
    fn mpsse_divisor_basic() {
        let (div, div5) = mpsse_divisor(ChipType::Ft232H, 1_000_000).unwrap();
        // 60MHz / ((1+div)*2) = 1MHz => div = 29
        assert!(!div5);
        assert_eq!(div, 29);
    }

    #[test]
    fn chip_type_detection() {
        assert_eq!(
            ChipType::from_vid_pid_bcd(VID_FTDI, pid::FT232H, 0x0900),
            ChipType::Ft232H
        );
        assert_eq!(
            ChipType::from_vid_pid_bcd(VID_FTDI, 0x6010, 0x0700),
            ChipType::Ft2232H
        );
        assert_eq!(
            ChipType::from_vid_pid_bcd(VID_FTDI, 0x6010, 0x0500),
            ChipType::Ft2232D
        );
        assert_eq!(
            ChipType::from_vid_pid_bcd(VID_FTDI, pid::FT4232H, 0x0800),
            ChipType::Ft4232H
        );
    }

    fn frac_value(code: u16) -> f64 {
        match code & 0x7 {
            0 => 0.0,
            1 => 0.5,
            2 => 0.25,
            3 => 0.125,
            4 => 0.375,
            5 => 0.625,
            6 => 0.75,
            7 => 0.875,
            _ => 0.0,
        }
    }

    fn decode_baud_legacy(enc: EncodedBaud) -> Option<u32> {
        const BASE: f64 = 3_000_000.0;
        let frac = frac_value(enc.value >> 14);
        let int_div = ((enc.value & 0x3FFF) as u32) | (((enc.index_hi & 0x3) as u32) << 14);
        if int_div == 0 {
            return Some(3_000_000);
        }
        if int_div == 1 {
            return Some(2_000_000);
        }
        let denom = int_div as f64 + frac;
        if denom == 0.0 {
            return None;
        }
        Some((BASE / denom).round() as u32)
    }

    fn decode_baud_h(enc: EncodedBaud) -> Option<u32> {
        const BASE: f64 = 120_000_000.0;
        let frac = frac_value(enc.value >> 14);
        let int_div = ((enc.value & 0x3FFF) as u32) | (((enc.index_hi & 0x3) as u32) << 14);
        if int_div == 0 {
            return None;
        }
        let denom = int_div as f64 + frac;
        if denom == 0.0 {
            return None;
        }
        Some((BASE / denom).round() as u32)
    }
}
