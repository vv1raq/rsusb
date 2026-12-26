//! FTDI FT232/FT2232/FT4232 driver (UART + MPSSE).
//!
//! The driver uses vendor control requests for mode/baud configuration and
//! bulk endpoints for data. FTDI devices multiplex interfaces (A-D) on FT2232/4232.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Recipient, RequestType};
use usb_core::device::{UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// FTDI vendor ID.
pub const VID_FTDI: u16 = 0x0403;

/// Common FTDI product IDs.
pub mod pid {
    /// FT232R.
    pub const FT232R: u16 = 0x6001;
    /// FT2232H.
    pub const FT2232H: u16 = 0x6010;
    /// FT4232H.
    pub const FT4232H: u16 = 0x6011;
    /// FT232H.
    pub const FT232H: u16 = 0x6014;
}

/// FTDI interface port (A-D). Encoded into wIndex.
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
    fn index(self) -> u16 {
        match self {
            Port::A => 1,
            Port::B => 2,
            Port::C => 3,
            Port::D => 4,
        }
    }
    fn interface_number(self) -> u8 {
        match self {
            Port::A => 0,
            Port::B => 1,
            Port::C => 2,
            Port::D => 3,
        }
    }
}

/// UART bitmode (default).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UartConfig {
    /// Baud rate.
    pub baud: u32,
    /// Data bits (7 or 8 typical).
    pub data_bits: u8,
    /// Parity.
    pub parity: FtdiParity,
    /// Stop bits.
    pub stop_bits: FtdiStopBits,
}

/// Parity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FtdiParity {
    /// None.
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
pub enum FtdiStopBits {
    /// 1.
    One,
    /// 2.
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

/// MPSSE mode configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MpsseConfig {
    /// Clock divisor (TCK/SK frequency derived from 60/12 MHz base).
    pub clock_hz: u32,
    /// Initial low-byte pin direction.
    pub direction_low: u8,
    /// Initial low-byte pin value.
    pub value_low: u8,
}

/// FTDI driver error.
#[derive(Debug, thiserror::Error)]
pub enum FtdiError {
    /// USB error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Unsupported baud.
    #[error("unsupported baud rate {0}")]
    UnsupportedBaud(u32),
    /// MPSSE sync failed.
    #[error("mpsse sync failed: bad echo")]
    MpsseSync,
}

/// An open FTDI port.
pub struct FtdiPort<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    ep_out: Endpoint<B, Bulk, Out>,
    port: Port,
    timeout: Duration,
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

    /// Open by id and port.
    pub async fn open_id(
        host: &Host<B>,
        id: &usb_core::device::DeviceId,
        port: Port,
    ) -> std::result::Result<Self, FtdiError> {
        let dev = host.open_id(id).await?.into_active().await?;
        let iface = dev
            .claim_interface(port.interface_number())
            .await?
            .activate_default()
            .await?;
        // FTDI convention: IN 0x81/0x83/..., OUT 0x02/0x04/...
        let in_addr = 0x81 + port.interface_number() * 2;
        let out_addr = 0x02 + port.interface_number() * 2;
        let ep_in = iface.bulk_in(in_addr)?;
        let ep_out = iface.bulk_out(out_addr)?;
        let this = Self {
            _dev: dev,
            _iface: iface,
            ep_in,
            ep_out,
            port,
            timeout: Duration::from_secs(1),
        };
        this.reset().await?;
        Ok(this)
    }

    /// Reset the port.
    pub async fn reset(&self) -> Result<()> {
        self.vendor_out(0x00, 0, self.port.index()).await // SIO_RESET
    }

    /// Configure UART mode.
    pub async fn configure_uart(&self, cfg: UartConfig) -> std::result::Result<(), FtdiError> {
        let (div, _frac) = baud_divisor(cfg.baud)?;
        self.vendor_out(0x03, div, self.port.index()).await?; // SIO_SET_BAUD_RATE
        let mut value: u16 = u16::from(cfg.data_bits & 0x0f);
        value |= match cfg.parity {
            FtdiParity::None => 0x00,
            FtdiParity::Odd => 0x100,
            FtdiParity::Even => 0x200,
            FtdiParity::Mark => 0x300,
            FtdiParity::Space => 0x400,
        };
        value |= match cfg.stop_bits {
            FtdiStopBits::One => 0x000,
            FtdiStopBits::Two => 0x1000,
        };
        self.vendor_out(0x04, value, self.port.index()).await?; // SIO_SET_DATA
        self.vendor_out(0x0B, 0, self.port.index()).await?; // SET_BITMODE reset (UART)
        Ok(())
    }

    /// Enter MPSSE mode (FT2232H/FT232H/FT4232H).
    pub async fn configure_mpsse(&self, cfg: MpsseConfig) -> std::result::Result<(), FtdiError> {
        self.reset().await?;
        // Enable MPSSE: bitmode 0x02.
        self.vendor_out(
            0x0B,
            u16::from(cfg.value_low) | (u16::from(cfg.direction_low) << 8) | 0x0200,
            self.port.index(),
        )
        .await?;
        // Set clock divisor command sequence over bulk OUT.
        let divisor =
            (30_000_000u32 / cfg.clock_hz.saturating_sub(1).max(1)).saturating_sub(1) as u16;
        let cmd = [0x86, (divisor & 0xff) as u8, (divisor >> 8) as u8]; // TCK_DIVISOR
        self.ep_out.write_all(&cmd, self.timeout).await?;
        self.sync_mpsse().await
    }

    /// Read bytes (UART RX / MPSSE responses). FTDI prefixes 2 modem-status bytes per packet.
    pub async fn read(&self, buf: &mut [u8]) -> Result<usize> {
        let mut raw = vec![0u8; buf.len() + 2];
        let n = self.ep_in.read(&mut raw, self.timeout).await?;
        if n <= 2 {
            return Ok(0); // modem status only
        }
        let payload = &raw[2..n];
        let copy = payload.len().min(buf.len());
        buf[..copy].copy_from_slice(&payload[..copy]);
        Ok(copy)
    }

    /// Write bytes.
    pub async fn write(&self, data: &[u8]) -> Result<usize> {
        self.ep_out.write(data, self.timeout).await
    }

    async fn sync_mpsse(&self) -> std::result::Result<(), FtdiError> {
        // Bad command 0xAA should echo 0xFA 0xAA.
        self.ep_out.write_all(&[0xAA], self.timeout).await?;
        let mut buf = [0u8; 64];
        let n = self.ep_in.read(&mut buf, self.timeout).await?;
        let payload = if n > 2 { &buf[2..n] } else { &buf[..n] };
        if payload.windows(2).any(|w| w == [0xFA, 0xAA]) {
            Ok(())
        } else {
            Err(FtdiError::MpsseSync)
        }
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
}

fn baud_divisor(baud: u32) -> std::result::Result<(u16, u8), FtdiError> {
    if baud == 0 {
        return Err(FtdiError::UnsupportedBaud(baud));
    }
    // Simplified FT232R base (3MHz). FT232H uses 12MHz and different encoding.
    // Production: select base by chip type and use FTDI's fractional table.
    let div = (3_000_000u32 + baud / 2) / baud;
    if div == 0 || div > 0xFFFF {
        return Err(FtdiError::UnsupportedBaud(baud));
    }
    Ok((div as u16, 0))
}
