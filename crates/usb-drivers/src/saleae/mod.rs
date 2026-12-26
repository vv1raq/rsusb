//! Saleae Logic/Logic8/Logic16 driver skeleton.
//!
//! Captures logic samples over bulk IN. The original Logic (8ch, 24MHz) uses a
//! simple vendor-command + bulk-stream protocol; Logic 16 uses a different FPGA
//! bitstream/command set.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Recipient, RequestType};
use usb_core::device::{UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// Saleae vendor ID.
pub const VID_SALEAE: u16 = 0x0925;
/// Logic (original) PID.
pub const PID_LOGIC: u16 = 0x3881;
/// Logic 16 PID.
pub const PID_LOGIC_16: u16 = 0x3883;
/// Logic 8 PID.
pub const PID_LOGIC_8: u16 = 0x3881; // same family; distinguish by descriptor/product string

/// Sample rate for original Logic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleRate {
    /// 24 MHz.
    MHz24,
    /// 16 MHz.
    MHz16,
    /// 8 MHz.
    MHz8,
    /// 4 MHz.
    MHz4,
    /// Custom divisor: rate = 48MHz / (divisor*2), divisor >= 1.
    Custom(u16),
}

impl SampleRate {
    fn divisor(self) -> u16 {
        match self {
            SampleRate::MHz24 => 1,
            SampleRate::MHz16 => 1, // requires different clock selection; simplified
            SampleRate::MHz8 => 3,
            SampleRate::MHz4 => 6,
            SampleRate::Custom(d) => d.max(1),
        }
    }
}

/// Saleae Logic driver error.
#[derive(Debug, thiserror::Error)]
pub enum SaleaeError {
    /// USB error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Unsupported device/variant.
    #[error("unsupported saleae variant: pid={0:#06x}")]
    UnsupportedVariant(u16),
}

/// Saleae Logic (original 8-channel) capture device.
pub struct Logic<B: Backend> {
    dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    timeout: Duration,
}

impl<B: Backend> Logic<B> {
    /// Open the first Saleae Logic device.
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, SaleaeError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_SALEAE && matches!(d.pid, PID_LOGIC | PID_LOGIC_16))
            .ok_or(UsbError::NotFound("Saleae Logic"))?;
        if info.pid != PID_LOGIC {
            return Err(SaleaeError::UnsupportedVariant(info.pid));
        }
        let dev = host.open_id(&info.id).await?.into_active().await?;
        let iface = dev.claim_interface(0).await?.activate_default().await?;
        let ep_in = iface.bulk_in(0x82)?; // typical for Logic 8
        Ok(Self {
            dev,
            _iface: iface,
            ep_in,
            timeout: Duration::from_secs(2),
        })
    }

    /// Start sampling.
    pub async fn start(&self, rate: SampleRate, sample_limit: u32) -> Result<()> {
        // Vendor request layout is device-specific; this is the classic Logic 8 shape.
        // bRequest=0xB1: set sample rate / read length.
        let mut payload = [0u8; 8];
        payload[0..2].copy_from_slice(&rate.divisor().to_le_bytes());
        payload[4..8].copy_from_slice(&sample_limit.to_le_bytes());
        let req = ControlRequest::<usb_core::control::Out>::new(
            RequestType::Vendor,
            Recipient::Device,
            0xB1,
        )
        .value(0)
        .index(0);
        self.dev
            .control()
            .timeout(self.timeout)
            .out_transfer(req, &payload)
            .await?;
        Ok(())
    }

    /// Read a chunk of raw sample bytes. Each bit is a channel.
    pub async fn read_samples(&self, buf: &mut [u8]) -> Result<usize> {
        self.ep_in.read(buf, self.timeout).await
    }

    /// Cancel in-flight capture.
    pub fn cancel(&self) {
        self.ep_in.cancel();
    }
}
