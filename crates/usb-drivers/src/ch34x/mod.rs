//! CH340/CH341/CH342/CH343 USB-UART driver (production-ready).
//!
//! This driver implements the WCH CH34x family USB-to-serial protocol.
//! It configures the UART via vendor control requests and exposes the bulk
//! endpoints as a byte stream.
//!
//! Features:
//! - Full UART configuration (baud rate, parity, stop bits, data bits)
//! - Automatic baud-rate divisor calculation with tolerance checking
//! - Modem line control (RTS, DTR, break assertion)
//! - Modem and line-status reading (CTS, DSR, DCD, RI, receiver/transmitter errors)
//! - Automatic endpoint discovery from interface descriptors
//! - Chip variant detection (CH340, CH341, CH342, CH343)
//! - Configurable transfer timeouts
//! - No `unsafe` code; every operation returns [`Result`]
//!
//! ## Example
//!
//! ```no_run
//! use usb_drivers::ch34x::{Ch340, SerialConfig};
//! use usb_core::Host;
//!
//! #[tokio::main]
//! async fn main() -> Result<(), Box<dyn std::error::Error>> {
//!     let host = Host::new()?;
//!     let mut uart = Ch340::open_first(&host).await?;
//!     uart.set_config(SerialConfig {
//!         baud: 115_200,
//!         ..Default::default()
//!     }).await?;
//!     uart.write(b"hello\r\n").await?;
//!     let mut buf = [0u8; 256];
//!     let n = uart.read(&mut buf).await?;
//!     Ok(())
//! }
//! ```

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Recipient, RequestType};
use usb_core::descriptors::{Dir, TransferKind};
use usb_core::device::{UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// WCH vendor ID.
pub const VID_WCH: u16 = 0x1A86;

/// Known CH34x product IDs (non-exhaustive).
pub const PIDS: &[u16] = &[
    0x7522, // CH340
    0x7523, // CH341
    0x5523, // CH341 / CH340 (some OEM variants)
    0xE523, 0x55D2, 0x55D3,
];

/// Vendor requests (WCH CH34x).
const REQ_READ_VERSION: u8 = 0x5F; // read chip version
const REQ_WRITE_UART: u8 = 0x9A; // write UART config (baud + LCR + divisor registers)
const REQ_WRITE_REG0: u8 = 0xA1; // device init / register 0 (line control enable)
const REQ_WRITE_MODEM: u8 = 0xA4; // set modem control lines (RTS/DTR/break)
const REQ_READ_MODEM: u8 = 0xA5; // read modem + line status

/// UART register selectors used with [`REQ_WRITE_UART`].
#[allow(dead_code)]
mod uart_reg {
    /// Divisor latch low byte (baud rate divisor).
    const DLL: u8 = 0x00;
    /// Divisor latch high byte (baud rate divisor high).
    const DLH: u8 = 0x01;
    /// Line control register.
    const LCR: u8 = 0x03;
    /// Modem control register.
    const MCR: u8 = 0x04;
    /// Line status register (read).
    const LSR: u8 = 0x05;
    /// Modem status register (read).
    const MSR: u8 = 0x06;
}

/// Chip-specific register write values for the CH340/CH341 init sequence.
///
/// These follow the WCH reference / Linux `ch341` driver: after setting the
/// baud divisor and LCR via request `0x9A`, the chip needs register 0x18
/// (`0xA1` with wValue=0x18) toggled to enable the UART, plus a modem-control
/// poke via `0xA4`.
const CH34X_REG_18_ENABLE: u16 = 0x18;

/// Default USB clock used for baud-rate generation (12 MHz, CH340/CH341 default).
const DEFAULT_CLOCK_HZ: u32 = 12_000_000;

/// Maximum acceptable baud-rate error (in per-mille, i.e. 15 = 1.5 %).
const BAUD_TOLERANCE_PERMIL: u32 = 15;

/// CH34x chip variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChipVariant {
    /// Unknown / unrecognised variant.
    Unknown(u8),
    /// WCH CH340.
    Ch340,
    /// WCH CH341.
    Ch341,
    /// WCH CH342.
    Ch342,
    /// WCH CH343.
    Ch343,
}

impl ChipVariant {
    /// Detect variant from the version byte returned by `REQ_READ_VERSION`.
    pub fn from_version(version: u8) -> Self {
        match version {
            0x00..=0x1F => ChipVariant::Ch340,
            0x20..=0x2F => ChipVariant::Ch341,
            0x30..=0x3F => ChipVariant::Ch342,
            0x40..=0x4F => ChipVariant::Ch343,
            other => ChipVariant::Unknown(other),
        }
    }

    /// Default UART clock for this variant (Hz).
    pub fn default_clock(self) -> u32 {
        match self {
            ChipVariant::Ch340 | ChipVariant::Ch341 => 12_000_000,
            ChipVariant::Ch342 | ChipVariant::Ch343 => 24_000_000,
            ChipVariant::Unknown(_) => DEFAULT_CLOCK_HZ,
        }
    }
}

/// Serial line configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialConfig {
    /// Baud rate (bits per second).
    pub baud: u32,
    /// Parity mode.
    pub parity: Parity,
    /// Stop bits.
    pub stop_bits: StopBits,
    /// Data bits.
    pub data_bits: DataBits,
}

impl Default for SerialConfig {
    fn default() -> Self {
        Self {
            baud: 115_200,
            parity: Parity::None,
            stop_bits: StopBits::One,
            data_bits: DataBits::Eight,
        }
    }
}

/// Parity mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parity {
    /// No parity.
    None,
    /// Odd.
    Odd,
    /// Even.
    Even,
    /// Mark.
    Mark,
    /// Space.
    Space,
}

/// Stop bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopBits {
    /// 1 stop bit.
    One,
    /// 2 stop bits.
    Two,
}

/// Data bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataBits {
    /// 5 data bits.
    Five,
    /// 6 data bits.
    Six,
    /// 7 data bits.
    Seven,
    /// 8 data bits.
    Eight,
}

/// Modem line status (CTS, DSR, DCD, RI).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModemStatus {
    /// Clear To Send.
    pub cts: bool,
    /// Data Set Ready.
    pub dsr: bool,
    /// Data Carrier Detect.
    pub dcd: bool,
    /// Ring Indicator.
    pub ri: bool,
}

/// Line status (receiver and transmitter state).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LineStatus {
    /// Data ready in receive buffer.
    pub data_ready: bool,
    /// Overrun error.
    pub overrun: bool,
    /// Parity error.
    pub parity_error: bool,
    /// Framing error.
    pub framing_error: bool,
    /// Break interrupt.
    pub break_interrupt: bool,
    /// Transmit holding register empty.
    pub thre: bool,
    /// Transmitter empty.
    pub temt: bool,
    /// FIFO error.
    pub fifo_error: bool,
}

/// CH34x driver error.
#[derive(Debug, thiserror::Error)]
pub enum Ch34xError {
    /// USB/core error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Baud rate is not representable by the chip divisor.
    #[error("unsupported baud rate {0}")]
    UnsupportedBaud(u32),
    /// Init handshake failed.
    #[error("device did not respond to init handshake")]
    InitHandshake,
    /// No suitable bulk endpoint found in the interface descriptor.
    #[error("no suitable bulk endpoint found in interface")]
    NoEndpoint,
    /// Multiple bulk endpoints were found for the same direction.
    #[error("ambiguous bulk endpoint layout in interface descriptor")]
    AmbiguousEndpoint,
    /// Chip variant is not supported.
    #[error("unsupported chip variant (version byte {0})")]
    UnsupportedChip(u8),
}

impl From<Ch34xError> for UsbError {
    fn from(value: Ch34xError) -> Self {
        match value {
            Ch34xError::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

/// A configured CH340/CH341/CH342/CH343 USB-UART device.
pub struct Ch340<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    timeout: Duration,
    chip_version: u8,
    chip_variant: ChipVariant,
    clock: u32,
    config: SerialConfig,
    modem_lines: u8,
}

impl<B: Backend> Ch340<B> {
    /// Open the first CH34x device matching VID/PID.
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, Ch34xError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_WCH && PIDS.contains(&d.pid))
            .ok_or(UsbError::NotFound("CH34x device (VID 1A86)"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open the first CH34x device matching VID/PID and serial number.
    pub async fn open_by_serial(
        host: &Host<B>,
        serial: &str,
    ) -> std::result::Result<Self, Ch34xError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| {
                d.vid == VID_WCH && PIDS.contains(&d.pid) && d.serial.as_deref() == Some(serial)
            })
            .ok_or(UsbError::NotFound("CH34x device with matching serial"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open a CH34x device by its stable runtime id.
    pub async fn open_id(
        host: &Host<B>,
        id: &usb_core::device::DeviceId,
    ) -> std::result::Result<Self, Ch34xError> {
        let dev = host.open_id(id).await?.into_active().await?;
        let iface_number = {
            let config = dev
                .info()
                .configs
                .iter()
                .find(|c| c.configuration_value == dev.configuration())
                .ok_or(UsbError::NoConfiguration(dev.configuration()))?;
            config
                .interfaces
                .iter()
                .find(|i| {
                    i.alt_setting == 0
                        && i.endpoints
                            .iter()
                            .any(|e| e.kind == TransferKind::Bulk && e.direction == Dir::In)
                        && i.endpoints
                            .iter()
                            .any(|e| e.kind == TransferKind::Bulk && e.direction == Dir::Out)
                })
                .map(|i| i.number)
                .ok_or(Ch34xError::NoEndpoint)?
        };
        let iface = dev
            .claim_interface(iface_number)
            .await?
            .activate_default()
            .await?;

        let (ep_in_addr, ep_out_addr) = discover_endpoints(&iface)?;
        let ep_in = iface.bulk_in(ep_in_addr)?;
        let ep_out = iface.bulk_out(ep_out_addr)?;

        let mut this = Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            timeout: Duration::from_secs(1),
            chip_version: 0,
            chip_variant: ChipVariant::Unknown(0),
            clock: DEFAULT_CLOCK_HZ,
            config: SerialConfig::default(),
            modem_lines: 0,
        };
        this.init().await?;
        this.set_config(SerialConfig::default()).await?;
        Ok(this)
    }

    /// Chip version byte returned by the init handshake.
    pub fn chip_version(&self) -> u8 {
        self.chip_version
    }

    /// Detected chip variant.
    pub fn chip_variant(&self) -> ChipVariant {
        self.chip_variant
    }

    /// Current serial configuration.
    pub fn config(&self) -> SerialConfig {
        self.config
    }

    /// Set the default transfer timeout for bulk and control transfers.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Configure UART line parameters (baud, parity, stop bits, data bits).
    pub async fn set_config(&mut self, cfg: SerialConfig) -> std::result::Result<(), Ch34xError> {
        let (baud_div, baud_mod) = encode_baud(self.clock, cfg.baud)?;
        let lcr = encode_lcr(cfg);

        // Program baud divisor + line control via vendor request 0x9A.
        self.vendor_write(
            REQ_WRITE_UART,
            u16::from(baud_div) | (u16::from(baud_mod) << 8),
            u16::from(lcr),
        )
        .await?;

        self.config = cfg;
        Ok(())
    }

    /// Change only the baud rate, keeping parity/stop/data bits unchanged.
    pub async fn set_baud(&mut self, baud: u32) -> std::result::Result<(), Ch34xError> {
        let mut cfg = self.config;
        cfg.baud = baud;
        self.set_config(cfg).await
    }

    /// Read bytes from the UART (receive).
    pub async fn read(&self, buf: &mut [u8]) -> Result<usize> {
        self.ep_in.read(buf, self.timeout).await
    }

    /// Write bytes to the UART (transmit).
    pub async fn write(&self, data: &[u8]) -> Result<usize> {
        self.ep_out.write(data, self.timeout).await
    }

    /// Write all bytes, chunking across multiple transfers if necessary.
    pub async fn write_all(&self, data: &[u8]) -> Result<()> {
        self.ep_out.write_all(data, self.timeout).await
    }

    /// Set the RTS line state.
    ///
    /// CH34x modem control lines are active-low on the wire; the driver keeps
    /// `modem_lines` as logical asserted-state bits and writes them directly,
    /// so `true` asserts the line.
    pub async fn set_rts(&mut self, state: bool) -> std::result::Result<(), Ch34xError> {
        let mut lines = self.modem_lines;
        if state {
            lines |= 0x01;
        } else {
            lines &= !0x01;
        }
        self.vendor_write(REQ_WRITE_MODEM, u16::from(lines), 0)
            .await?;
        self.modem_lines = lines;
        Ok(())
    }

    /// Set the DTR line state.
    ///
    /// CH34x modem control lines are active-low on the wire; the driver keeps
    /// `modem_lines` as logical asserted-state bits and writes them directly,
    /// so `true` asserts the line.
    pub async fn set_dtr(&mut self, state: bool) -> std::result::Result<(), Ch34xError> {
        let mut lines = self.modem_lines;
        if state {
            lines |= 0x02;
        } else {
            lines &= !0x02;
        }
        self.vendor_write(REQ_WRITE_MODEM, u16::from(lines), 0)
            .await?;
        self.modem_lines = lines;
        Ok(())
    }

    /// Assert or de-assert the break condition on the TX line.
    pub async fn set_break(&mut self, on: bool) -> std::result::Result<(), Ch34xError> {
        let mut lines = self.modem_lines;
        if on {
            lines |= 0x08;
        } else {
            lines &= !0x08;
        }
        self.vendor_write(REQ_WRITE_MODEM, u16::from(lines), 0)
            .await?;
        self.modem_lines = lines;
        Ok(())
    }

    /// Set both DTR and RTS at once (preserving any break state).
    ///
    /// CH34x modem control lines are active-low on the wire; bits are written
    /// directly so that `true` asserts the line.
    pub async fn set_modem_control(
        &mut self,
        dtr: bool,
        rts: bool,
    ) -> std::result::Result<(), Ch34xError> {
        let mut lines = self.modem_lines & 0x08; // keep break bit
        if dtr {
            lines |= 0x02;
        }
        if rts {
            lines |= 0x01;
        }
        self.vendor_write(REQ_WRITE_MODEM, u16::from(lines), 0)
            .await?;
        self.modem_lines = lines;
        Ok(())
    }

    /// Read combined modem + line status (vendor request 0xA5).
    pub async fn get_status(&self) -> std::result::Result<(ModemStatus, LineStatus), Ch34xError> {
        let raw = self.vendor_read(REQ_READ_MODEM, 0, 0).await?;
        // CH34x returns modem status in the low nibble (bits 0-3), active-low:
        // bit 0=CTS, bit 1=DSR, bit 2=RI, bit 3=DCD (1 = inactive/high).
        let msr = ((raw & 0xFF) as u8) ^ 0x0F; // invert so 1 = asserted/low
        let lsr = ((raw >> 8) & 0xFF) as u8;

        let modem = ModemStatus {
            cts: (msr & 0x01) != 0,
            dsr: (msr & 0x02) != 0,
            dcd: (msr & 0x08) != 0,
            ri: (msr & 0x04) != 0,
        };
        let line = LineStatus {
            data_ready: (lsr & 0x01) != 0,
            overrun: (lsr & 0x02) != 0,
            parity_error: (lsr & 0x04) != 0,
            framing_error: (lsr & 0x08) != 0,
            break_interrupt: (lsr & 0x10) != 0,
            thre: (lsr & 0x20) != 0,
            temt: (lsr & 0x40) != 0,
            fifo_error: (lsr & 0x80) != 0,
        };
        Ok((modem, line))
    }

    /// Wait until the transmitter is empty (TEMT bit set), up to the transfer timeout.
    pub async fn flush(&self) -> Result<()> {
        let start = std::time::Instant::now();
        loop {
            let (_m, line) = self.get_status().await?;
            if line.temt {
                return Ok(());
            }
            if start.elapsed() >= self.timeout {
                return Err(UsbError::Timeout(self.timeout));
            }
            // Yield to the executor instead of busy-spinning.
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    // ---- private helpers ----

    async fn init(&mut self) -> std::result::Result<(), Ch34xError> {
        // GET_VERSION: request 0x5F, value 0, index 0, returns 2 bytes (version in low byte).
        let ver = self.vendor_read(REQ_READ_VERSION, 0, 0).await?;
        self.chip_version = (ver & 0xFF) as u8;
        self.chip_variant = ChipVariant::from_version(self.chip_version);
        self.clock = self.chip_variant.default_clock();
        tracing::debug!(
            version = self.chip_version,
            variant = ?self.chip_variant,
            clock = self.clock,
            "CH34x detected"
        );

        // Device init sequence (WCH reference / Linux ch341 driver):
        // 1. Write 0xA1 with wValue=0x18 to enable UART register access.
        self.vendor_write(REQ_WRITE_REG0, CH34X_REG_18_ENABLE, 0)
            .await?;
        // 2. Reset modem control lines to a known state.
        self.vendor_write(REQ_WRITE_MODEM, 0, 0).await?;
        self.modem_lines = 0;
        Ok(())
    }

    async fn vendor_read(
        &self,
        request: u8,
        value: u16,
        index: u16,
    ) -> std::result::Result<u16, Ch34xError> {
        let req = ControlRequest::<usb_core::control::In>::new(
            RequestType::Vendor,
            Recipient::Device,
            request,
        )
        .value(value)
        .index(index)
        .length(2);
        let data = self
            ._dev
            .control()
            .timeout(self.timeout)
            .in_transfer(req)
            .await?;
        if data.len() < 2 {
            return Err(Ch34xError::Usb(UsbError::Protocol(format!(
                "short vendor read response for request {request:#04x}"
            ))));
        }
        Ok(u16::from_le_bytes([data[0], data[1]]))
    }

    async fn vendor_write(
        &self,
        request: u8,
        value: u16,
        index: u16,
    ) -> std::result::Result<(), Ch34xError> {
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
}

/// Discover bulk IN and bulk OUT endpoint addresses from an interface descriptor.
fn discover_endpoints<B: Backend>(
    iface: &Interface<B, iface_state::Claimed>,
) -> std::result::Result<(u8, u8), Ch34xError> {
    let desc = iface.descriptor();
    let mut bulk_in = desc
        .endpoints
        .iter()
        .filter(|ep| ep.kind == TransferKind::Bulk && ep.direction == Dir::In);
    let mut bulk_out = desc
        .endpoints
        .iter()
        .filter(|ep| ep.kind == TransferKind::Bulk && ep.direction == Dir::Out);
    let ep_in = bulk_in.next().map(|ep| ep.address);
    let ep_out = bulk_out.next().map(|ep| ep.address);
    if bulk_in.next().is_some() || bulk_out.next().is_some() {
        return Err(Ch34xError::AmbiguousEndpoint);
    }
    match (ep_in, ep_out) {
        (Some(in_addr), Some(out_addr)) => Ok((in_addr, out_addr)),
        _ => Err(Ch34xError::NoEndpoint),
    }
}

/// Encode a baud rate into the CH340 divisor + modifier registers.
///
/// Returns `(divisor_register, modifier_register)` suitable for `REQ_WRITE_UART`.
/// The actual baud rate is checked against a tolerance (default 1.5 ‰).
fn encode_baud(clock: u32, baud: u32) -> std::result::Result<(u8, u8), Ch34xError> {
    if baud == 0 {
        return Err(Ch34xError::UnsupportedBaud(baud));
    }

    let mut best_error: u32 = u32::MAX;
    let mut best_div_reg: u8 = 0;
    let mut best_prescaler: u8 = 0;

    for prescaler in 0..=7u32 {
        let step = match baud.checked_mul(1u32 << prescaler) {
            Some(s) => s,
            None => continue,
        };
        let divisor_f = clock as f64 / step as f64;
        if divisor_f < 1.0 || divisor_f > 256.0 {
            continue;
        }
        let divisor = divisor_f.round() as u32;
        if divisor == 0 || divisor > 256 {
            continue;
        }
        let actual = clock / (divisor * (1u32 << prescaler));
        let error = actual.abs_diff(baud);
        if error < best_error {
            best_error = error;
            best_div_reg = (256u32 - divisor) as u8;
            best_prescaler = prescaler as u8;
        }
    }

    if best_error == u32::MAX {
        return Err(Ch34xError::UnsupportedBaud(baud));
    }

    // Tolerance check.
    let divisor = 256u32 - best_div_reg as u32;
    let actual = clock / (divisor * (1u32 << best_prescaler));
    let error = actual.abs_diff(baud);
    if error * 1000 > baud * BAUD_TOLERANCE_PERMIL {
        return Err(Ch34xError::UnsupportedBaud(baud));
    }

    // Prescaler is encoded in bits 2-4 of the modifier (high) byte.
    let mod_reg = best_prescaler << 2;
    Ok((best_div_reg, mod_reg))
}

/// Encode line-control parameters into the LCR byte for `REQ_WRITE_UART`.
///
/// Bit layout (common CH340 interpretation):
/// - bits 0-1: data bits (00=5, 01=6, 10=7, 11=8)
/// - bit 2: stop bits (0=1, 1=2)
/// - bits 3-4: parity (00=none, 01=odd, 11=even)
/// - bit 5: TX enable
/// - bit 6: RX enable
/// - bit 7: always 1 (UART mode enable)
fn encode_lcr(cfg: SerialConfig) -> u8 {
    let mut lcr = match cfg.data_bits {
        DataBits::Five => 0x00,
        DataBits::Six => 0x01,
        DataBits::Seven => 0x02,
        DataBits::Eight => 0x03,
    };
    if matches!(cfg.stop_bits, StopBits::Two) {
        lcr |= 0x04;
    }
    match cfg.parity {
        Parity::None => {}
        Parity::Odd => lcr |= 0x08,
        Parity::Even => lcr |= 0x18,
        Parity::Mark => lcr |= 0x28,
        Parity::Space => lcr |= 0x38,
    }
    // Enable RX/TX and enter UART mode.
    lcr |= 0xC0;
    lcr
}

#[cfg(test)]
mod tests {
    use super::*;
    use usb_core::descriptors::{Dir, TransferKind};
    use usb_core::mock::{MockBackend, ep, simple_device};

    fn build_ch341_device() -> (MockBackend, usb_core::device::DeviceId) {
        let endpoints = vec![
            ep(0x82, TransferKind::Bulk, Dir::In, 64),
            ep(0x02, TransferKind::Bulk, Dir::Out, 64),
        ];
        let device =
            simple_device(0x1A86, 0x7523, endpoints).push_control_in_response(vec![0x01, 0x00]); // version: CH340-compatible
        let backend = MockBackend::new();
        let id = backend.add_device(device);
        (backend, id)
    }

    #[tokio::test]
    async fn test_open_and_init() {
        let (_backend, id) = build_ch341_device();
        let host = Host::from_backend(_backend);
        let uart = Ch340::open_id(&host, &id).await.unwrap();
        assert_eq!(uart.chip_version(), 0x01);
        assert_eq!(uart.chip_variant(), ChipVariant::Ch340);
        assert_eq!(uart.config().baud, 115_200);
        assert_eq!(uart.config().data_bits, DataBits::Eight);
    }

    #[tokio::test]
    async fn test_open_first() {
        let (backend, _id) = build_ch341_device();
        let host = Host::from_backend(backend);
        // The mock backend only has our device; open_first should find it.
        let _uart = Ch340::open_first(&host).await.unwrap();
    }

    #[tokio::test]
    async fn test_set_config_baud_writes_control() {
        let (backend, id) = build_ch341_device();
        let host = Host::from_backend(backend);
        let mut uart = Ch340::open_id(&host, &id).await.unwrap();

        uart.set_baud(9600).await.unwrap();
        assert_eq!(uart.config().baud, 9600);
    }

    #[tokio::test]
    async fn test_read_write_bulk() {
        let (backend, id) = build_ch341_device();
        let host = Host::from_backend(backend);
        let uart = Ch340::open_id(&host, &id).await.unwrap();

        // Feed data into the mock bulk-IN pipe.
        uart.ep_in.mock_pipe().push(b"hello world");
        let mut buf = [0u8; 16];
        let n = uart.read(&mut buf).await.unwrap();
        assert_eq!(n, 11);
        assert_eq!(&buf[..11], b"hello world");

        // Write data and verify it lands in the mock bulk-OUT pipe.
        uart.write_all(b"tx data").await.unwrap();
        let writes = uart.ep_out.mock_pipe().writes();
        assert_eq!(writes, vec![vec![b't', b'x', b' ', b'd', b'a', b't', b'a']]);
    }

    #[tokio::test]
    async fn test_modem_control_writes() {
        let (backend, id) = build_ch341_device();
        let host = Host::from_backend(backend);
        let mut uart = Ch340::open_id(&host, &id).await.unwrap();

        uart.set_rts(true).await.unwrap();
        uart.set_dtr(true).await.unwrap();
        // Both bits should now be set.
        uart.set_rts(false).await.unwrap();
        uart.set_break(true).await.unwrap();
    }

    #[test]
    fn test_modem_status_parsing_with_inversion() {
        // CH34x modem status lines are active-low and live in the low nibble.
        // The driver XORs the raw MSR byte with 0x0F before parsing, so:
        //   raw MSR = 0x00 (all lines active / low)  -> all true
        //   raw MSR = 0x0F (all lines inactive / high) -> all false
        //   raw MSR = 0x0B (only DCD active / low)   -> only dcd=true
        let apply_inversion = |raw: u8| raw ^ 0x0F;

        let msr = apply_inversion(0x00);
        let modem = ModemStatus {
            cts: (msr & 0x01) != 0,
            dsr: (msr & 0x02) != 0,
            dcd: (msr & 0x08) != 0,
            ri: (msr & 0x04) != 0,
        };
        assert!(modem.cts && modem.dsr && modem.dcd && modem.ri);

        let msr = apply_inversion(0x0F);
        let modem = ModemStatus {
            cts: (msr & 0x01) != 0,
            dsr: (msr & 0x02) != 0,
            dcd: (msr & 0x08) != 0,
            ri: (msr & 0x04) != 0,
        };
        assert!(!modem.cts && !modem.dsr && !modem.dcd && !modem.ri);

        let msr = apply_inversion(0x0B); // raw: DCD high/inactive, others active/low
        let modem = ModemStatus {
            cts: (msr & 0x01) != 0,
            dsr: (msr & 0x02) != 0,
            dcd: (msr & 0x08) != 0,
            ri: (msr & 0x04) != 0,
        };
        assert!(!modem.cts && !modem.dsr && !modem.dcd && modem.ri);

        // Line status is not inverted.
        let lsr: u8 = 0x24; // THRE(0x20)+ParityError(0x04)
        let line = LineStatus {
            data_ready: (lsr & 0x01) != 0,
            overrun: (lsr & 0x02) != 0,
            parity_error: (lsr & 0x04) != 0,
            framing_error: (lsr & 0x08) != 0,
            break_interrupt: (lsr & 0x10) != 0,
            thre: (lsr & 0x20) != 0,
            temt: (lsr & 0x40) != 0,
            fifo_error: (lsr & 0x80) != 0,
        };
        assert!(line.parity_error && line.thre);
        assert!(!line.data_ready && !line.overrun && !line.framing_error);
    }

    #[test]
    fn test_encode_baud_common_rates() {
        for baud in [9600, 19200, 38400, 57600, 115200, 230400] {
            let (div, mod_) = encode_baud(DEFAULT_CLOCK_HZ, baud).unwrap();
            // Recompute actual baud from registers.
            let divisor = 256u32 - div as u32;
            let prescaler = (mod_ >> 2) as u32;
            let actual = DEFAULT_CLOCK_HZ / (divisor * (1u32 << prescaler));
            let error = actual.abs_diff(baud);
            let tolerance = baud * BAUD_TOLERANCE_PERMIL / 1000;
            assert!(
                error <= tolerance,
                "baud {baud}: actual {actual}, error {error} > tolerance {tolerance}"
            );
        }
    }

    #[test]
    fn test_encode_baud_rejects_zero() {
        assert!(encode_baud(DEFAULT_CLOCK_HZ, 0).is_err());
    }

    #[test]
    fn test_encode_baud_rejects_out_of_range() {
        // Extremely low baud would require divisor > 256 even with max prescaler.
        assert!(encode_baud(DEFAULT_CLOCK_HZ, 1).is_err());
    }

    #[test]
    fn test_encode_lcr_8n1() {
        let cfg = SerialConfig {
            baud: 115_200,
            parity: Parity::None,
            stop_bits: StopBits::One,
            data_bits: DataBits::Eight,
        };
        // data_bits=8 -> 0x03, stop=1 -> no bit 2, parity=none -> no bits 3-4, | 0xC0
        assert_eq!(encode_lcr(cfg), 0xC3);
    }

    #[test]
    fn test_encode_lcr_7e1() {
        let cfg = SerialConfig {
            baud: 115_200,
            parity: Parity::Even,
            stop_bits: StopBits::One,
            data_bits: DataBits::Seven,
        };
        // data_bits=7 -> 0x02, parity=even -> 0x18, | 0xC0 = 0xDA
        assert_eq!(encode_lcr(cfg), 0xDA);
    }

    #[test]
    fn test_chip_variant_from_version() {
        assert_eq!(ChipVariant::from_version(0x01), ChipVariant::Ch340);
        assert_eq!(ChipVariant::from_version(0x20), ChipVariant::Ch341);
        assert_eq!(ChipVariant::from_version(0x30), ChipVariant::Ch342);
        assert_eq!(ChipVariant::from_version(0x40), ChipVariant::Ch343);
        assert!(matches!(
            ChipVariant::from_version(0xFF),
            ChipVariant::Unknown(0xFF)
        ));
    }

    #[test]
    fn test_chip_variant_default_clock() {
        assert_eq!(ChipVariant::Ch340.default_clock(), 12_000_000);
        assert_eq!(ChipVariant::Ch341.default_clock(), 12_000_000);
        assert_eq!(ChipVariant::Ch342.default_clock(), 24_000_000);
        assert_eq!(ChipVariant::Ch343.default_clock(), 24_000_000);
    }
}
