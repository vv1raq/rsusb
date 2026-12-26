//! CH340/CH341 USB-UART driver.
//!
//! Supports common WCH CH340/CH341 family devices. The driver configures the
//! UART via vendor control requests and exposes bulk endpoints as a byte stream.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Recipient, RequestType};
use usb_core::device::{UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// WCH vendor ID.
pub const VID_WCH: u16 = 0x1A86;
/// Known product IDs (non-exhaustive).
pub const PIDS: &[u16] = &[0x7522, 0x7523, 0x5523, 0xE523, 0x55D2, 0x55D3];

/// Serial configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialConfig {
    /// Baud rate.
    pub baud: u32,
    /// Parity.
    pub parity: Parity,
    /// Stop bits.
    pub stop_bits: StopBits,
    /// Data bits.
    pub data_bits: DataBits,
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
    /// 5.
    Five,
    /// 6.
    Six,
    /// 7.
    Seven,
    /// 8.
    Eight,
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
}

impl From<Ch34xError> for UsbError {
    fn from(value: Ch34xError) -> Self {
        match value {
            Ch34xError::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

/// A configured CH340/CH341 USB-UART device.
pub struct Ch340<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    timeout: Duration,
    chip_version: u8,
}

impl<B: Backend> Ch340<B> {
    /// Open the first matching CH34x device.
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, Ch34xError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_WCH && PIDS.contains(&d.pid))
            .ok_or(UsbError::NotFound("CH340/CH341 (VID 1A86)"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open by device id.
    pub async fn open_id(
        host: &Host<B>,
        id: &usb_core::device::DeviceId,
    ) -> std::result::Result<Self, Ch34xError> {
        let dev = host.open_id(id).await?;
        let dev = dev.into_active().await?;
        let iface = dev.claim_interface(0).await?.activate_default().await?;

        // Classic CH340 layout: bulk IN 0x82, bulk OUT 0x02.
        let ep_in = iface.bulk_in(0x82)?;
        let ep_out = iface.bulk_out(0x02)?;

        let mut this = Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            timeout: Duration::from_secs(1),
            chip_version: 0,
        };
        this.init().await?;
        this.set_config(SerialConfig::default()).await?;
        Ok(this)
    }

    /// Chip version byte returned by the init handshake.
    pub fn chip_version(&self) -> u8 {
        self.chip_version
    }

    /// Set serial parameters.
    pub async fn set_config(&mut self, cfg: SerialConfig) -> std::result::Result<(), Ch34xError> {
        let (baud_div, baud_mod) = encode_baud(cfg.baud)?;
        let lcr = encode_lcr(cfg);

        // CH340 baud programming sequence (common for CH340G).
        self.vendor_write(
            0x9A,
            0x1312,
            u16::from(baud_div) | (u16::from(baud_mod) << 8),
        )
        .await?;
        self.vendor_write(0x9A, 0x0F2C, u16::from(lcr)).await?;
        Ok(())
    }

    /// Read bytes from the UART.
    pub async fn read(&self, buf: &mut [u8]) -> Result<usize> {
        self.ep_in.read(buf, self.timeout).await
    }

    /// Write bytes to the UART.
    pub async fn write(&self, data: &[u8]) -> Result<usize> {
        self.ep_out.write(data, self.timeout).await
    }

    /// Write all bytes.
    pub async fn write_all(&self, data: &[u8]) -> Result<()> {
        self.ep_out.write_all(data, self.timeout).await
    }

    /// Set the default transfer timeout.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    async fn init(&mut self) -> std::result::Result<(), Ch34xError> {
        // GET_VERSION: request 0x5F, value 0, index 0, returns 2 bytes (version in low byte).
        let ver = self.vendor_read(0x5F, 0, 0).await?;
        self.chip_version = (ver & 0xff) as u8;
        tracing::debug!(version = self.chip_version, raw = ver, "CH34x detected");

        // Vendor init sequence (CH340 classic).
        self.vendor_write(0xA1, 0, 0).await?;
        // Some variants need an extra modem-control poke; harmless for common chips.
        let _ = self.vendor_write(0xA4, 0xFF, 0x00).await;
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
            return Err(Ch34xError::InitHandshake);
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
    // Enable RX/TX (bit 6/7) as per common CH340 init.
    lcr |= 0xC0;
    lcr
}

fn encode_baud(baud: u32) -> std::result::Result<(u8, u8), Ch34xError> {
    // Common CH340 baud formula. For some CH341 variants the base differs.
    const BASE: u32 = 12_000_000;
    if baud == 0 {
        return Err(Ch34xError::UnsupportedBaud(baud));
    }
    let mut div = BASE / baud;
    let mut mod_ = 0u8;
    // Simplified: pick power-of-two prescaler.
    // Real driver refines with mod=0/1/2 for common rates; this covers standard bauds.
    let mut prescaler: u8 = 0;
    while div > 0xFF && prescaler < 7 {
        div >>= 1;
        prescaler += 1;
        mod_ = mod_.saturating_add(1);
    }
    if div == 0 || div > 0xFF {
        return Err(Ch34xError::UnsupportedBaud(baud));
    }
    let div_reg = (256u16 - div as u16) as u8;
    // Encode prescaler into high bits of mod as CH340 expects.
    // This is a pragmatic encoding; production code should use the table from
    // the WCH reference / Linux ch341 driver for exact fractional rates.
    let mod_reg = (prescaler << 2) | (mod_ & 0x03);
    Ok((div_reg, mod_reg))
}
