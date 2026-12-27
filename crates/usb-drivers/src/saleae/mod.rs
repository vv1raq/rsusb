//! Saleae Logic (original 8-channel FX2-based) USB driver.
//!
//! This driver targets the original Saleae Logic / Logic 8 (VID `0x0925`, PID
//! `0x3881`) and compatible FX2 logic-analyzer devices that speak the
//! fx2lafw-style vendor protocol.
//!
//! ## Protocol (fx2lafw-compatible)
//! - `CMD_GET_FW_VERSION` (`0xB0`, vendor IN): returns 2 bytes (`major`, `minor`).
//! - `CMD_GET_REVID_VERSION` (`0xB2`, vendor IN): returns 1 byte (FX2 REVID).
//! - `CMD_START` (`0xB1`, vendor OUT): starts acquisition with 3-byte payload:
//!   - `flags` (clock source / sample width)
//!   - `sample_delay_h`, `sample_delay_l` (big-endian 16-bit delay)
//!
//! The device streams raw sample bytes over bulk IN until the host cancels/stops
//! reading. For 8-channel mode each byte is one sample (bit = channel).
//!
//! ## Notes
//! - This module's [`Logic`] driver targets 8-channel FX2/fx2lafw devices.
//!   Logic 16 and Logic Pro 16 use different protocols and are implemented in
//!   [`logic16`] and [`logic_pro`].
//! - Stock Saleae firmware may differ from open fx2lafw firmware; this driver
//!   implements the documented open protocol used by fx2lafw-compatible devices.

pub mod logic16;
pub mod logic_pro;

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Recipient, RequestType};
use usb_core::descriptors::{Dir, TransferKind};
use usb_core::device::{DeviceId, UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// Saleae vendor ID.
pub const VID_SALEAE: u16 = 0x0925;
/// Original Saleae Logic / Logic 8 PID (FX2-based).
pub const PID_LOGIC_8: u16 = 0x3881;
/// Legacy Logic 16 PID (requires FX2 firmware; see [`logic16`]).
pub const PID_LOGIC_16: u16 = 0x3883;

/// Supported Saleae Logic 8 / fx2lafw-compatible PIDs for [`Logic`].
pub const LOGIC8_SUPPORTED_PIDS: &[u16] = &[PID_LOGIC_8];

/// Returns true if the PID is supported by the Logic 8 (fx2lafw) driver.
pub fn is_logic8_pid(pid: u16) -> bool {
    LOGIC8_SUPPORTED_PIDS.contains(&pid)
}

const CMD_GET_FW_VERSION: u8 = 0xB0;
const CMD_START: u8 = 0xB1;
const CMD_GET_REVID_VERSION: u8 = 0xB2;

const CMD_START_FLAGS_SAMPLE_8BIT: u8 = 0 << 5;
const CMD_START_FLAGS_SAMPLE_16BIT: u8 = 1 << 5;
const CMD_START_FLAGS_CLK_30MHZ: u8 = 0 << 6;
const CMD_START_FLAGS_CLK_48MHZ: u8 = 1 << 6;

const MAX_SAMPLE_DELAY: u16 = 6 * 256; // matches fx2lafw
const MAX_8BIT_SAMPLE_RATE_HZ: u32 = 24_000_000;
const MAX_16BIT_SAMPLE_RATE_HZ: u32 = 12_000_000;

/// Supported Saleae/FX2 logic analyzer variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SaleaeModel {
    /// Original Saleae Logic / Logic 8 (8 channels, fx2lafw protocol).
    Logic8,
    /// Logic 16 (uses [`logic16`], not the 8-channel [`Logic`] driver).
    Logic16,
    /// Unknown Saleae PID.
    Unknown(u16),
}

impl SaleaeModel {
    /// Detect model from PID.
    pub fn from_pid(pid: u16) -> Self {
        match pid {
            PID_LOGIC_8 => Self::Logic8,
            PID_LOGIC_16 => Self::Logic16,
            other => Self::Unknown(other),
        }
    }

    /// Whether this driver supports the model.
    pub fn is_supported(self) -> bool {
        matches!(self, Self::Logic8)
    }
}

/// Firmware version reported by fx2lafw-compatible firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareVersion {
    /// Major version.
    pub major: u8,
    /// Minor version.
    pub minor: u8,
}

/// Acquisition configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureConfig {
    /// Requested sample rate in Hz.
    pub sample_rate_hz: u32,
    /// Number of channels to sample: 8 or 16.
    ///
    /// Original Logic/Logic8 hardware supports 8 channels. 16-bit mode is
    /// accepted by the protocol encoder for compatible FX2 devices.
    pub channels: u8,
}

impl Default for CaptureConfig {
    fn default() -> Self {
        Self {
            sample_rate_hz: 24_000_000,
            channels: 8,
        }
    }
}

/// Saleae driver error.
#[derive(Debug, thiserror::Error)]
pub enum SaleaeError {
    /// USB/core error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Unsupported device/variant.
    #[error("unsupported saleae variant: pid={pid:#06x}")]
    UnsupportedVariant {
        /// Product ID.
        pid: u16,
    },
    /// Invalid capture configuration.
    #[error("invalid capture config: {0}")]
    InvalidConfig(&'static str),
    /// Requested sample rate is not representable.
    #[error("unsupported sample rate: {0} Hz")]
    UnsupportedSampleRate(u32),
    /// No suitable bulk IN endpoint was found.
    #[error("no bulk IN endpoint found")]
    NoEndpoint,
    /// Firmware version response was malformed.
    #[error("malformed firmware version response")]
    BadFirmwareVersion,
}

impl From<SaleaeError> for UsbError {
    fn from(value: SaleaeError) -> Self {
        match value {
            SaleaeError::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

/// Saleae Logic (8-channel FX2) capture device.
pub struct Logic<B: Backend> {
    dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_in: Endpoint<B, Bulk, In>,
    timeout: Duration,
    model: SaleaeModel,
}

impl<B: Backend> Logic<B> {
    /// Open the first supported Saleae Logic device.
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, SaleaeError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_SALEAE && SaleaeModel::from_pid(d.pid).is_supported())
            .ok_or(UsbError::NotFound("Saleae Logic (supported PID)"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open a Saleae device by runtime device ID.
    pub async fn open_id(host: &Host<B>, id: &DeviceId) -> std::result::Result<Self, SaleaeError> {
        let dev = host.open_id(id).await?.into_active().await?;
        let model = SaleaeModel::from_pid(dev.info().pid);
        if !model.is_supported() {
            return Err(SaleaeError::UnsupportedVariant {
                pid: dev.info().pid,
            });
        }

        let iface = dev.claim_interface(0).await?.activate_default().await?;
        let ep_in_addr = find_bulk_in_endpoint(&iface).ok_or(SaleaeError::NoEndpoint)?;
        let ep_in = iface.bulk_in(ep_in_addr)?;

        Ok(Self {
            dev,
            _iface: iface,
            ep_in,
            timeout: Duration::from_secs(2),
            model,
        })
    }

    /// Open a Saleae device by serial number.
    pub async fn open_by_serial(
        host: &Host<B>,
        serial: &str,
    ) -> std::result::Result<Self, SaleaeError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| {
                d.vid == VID_SALEAE
                    && SaleaeModel::from_pid(d.pid).is_supported()
                    && d.serial.as_deref() == Some(serial)
            })
            .ok_or(UsbError::NotFound("Saleae Logic with matching serial"))?;
        Self::open_id(host, &info.id).await
    }

    /// Detected model.
    pub fn model(&self) -> SaleaeModel {
        self.model
    }

    /// Set transfer timeout used by control and bulk operations.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Query fx2lafw firmware version (CMD_GET_FW_VERSION).
    pub async fn get_firmware_version(&self) -> std::result::Result<FirmwareVersion, SaleaeError> {
        let req = ControlRequest::<usb_core::control::In>::new(
            RequestType::Vendor,
            Recipient::Device,
            CMD_GET_FW_VERSION,
        )
        .value(0)
        .index(0)
        .length(2);
        let data = self
            .dev
            .control()
            .timeout(self.timeout)
            .in_transfer(req)
            .await?;
        if data.len() < 2 {
            return Err(SaleaeError::BadFirmwareVersion);
        }
        Ok(FirmwareVersion {
            major: data[0],
            minor: data[1],
        })
    }

    /// Query FX2 REVID (CMD_GET_REVID_VERSION).
    pub async fn get_revid(&self) -> Result<u8> {
        let req = ControlRequest::<usb_core::control::In>::new(
            RequestType::Vendor,
            Recipient::Device,
            CMD_GET_REVID_VERSION,
        )
        .value(0)
        .index(0)
        .length(1);
        let data = self
            .dev
            .control()
            .timeout(self.timeout)
            .in_transfer(req)
            .await?;
        data.first()
            .copied()
            .ok_or_else(|| UsbError::Protocol("empty REVID response".into()))
    }

    /// Start acquisition using the fx2lafw-compatible CMD_START command.
    ///
    /// The device streams samples continuously after this command. Use
    /// [`Self::read_samples`] to consume data and [`Self::stop`] / [`Self::cancel`]
    /// to stop.
    pub async fn start(&self, config: CaptureConfig) -> std::result::Result<(), SaleaeError> {
        let payload = encode_start_command(config)?;
        let req = ControlRequest::<usb_core::control::Out>::new(
            RequestType::Vendor,
            Recipient::Device,
            CMD_START,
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

    /// Convenience wrapper for starting 8-channel capture at a sample rate.
    pub async fn start_8ch(&self, sample_rate_hz: u32) -> std::result::Result<(), SaleaeError> {
        self.start(CaptureConfig {
            sample_rate_hz,
            channels: 8,
        })
        .await
    }

    /// Read a chunk of raw sample bytes.
    ///
    /// In 8-channel mode, each byte contains one sample (bit 0 = channel 0, etc.).
    pub async fn read_samples(&self, buf: &mut [u8]) -> Result<usize> {
        self.ep_in.read(buf, self.timeout).await
    }

    /// Read raw sample bytes with an explicit timeout.
    pub async fn read_samples_timeout(&self, buf: &mut [u8], timeout: Duration) -> Result<usize> {
        self.ep_in.read(buf, timeout).await
    }

    /// Read exactly `buf.len()` bytes of sample data.
    pub async fn read_exact(&self, buf: &mut [u8]) -> Result<()> {
        let mut off = 0;
        while off < buf.len() {
            let n = self.read_samples(&mut buf[off..]).await?;
            if n == 0 {
                return Err(UsbError::Protocol(
                    "sample stream ended unexpectedly".into(),
                ));
            }
            off += n;
        }
        Ok(())
    }

    /// Stop/cancel in-flight capture transfers.
    ///
    /// fx2lafw devices stream until transfers are cancelled/closed; there is no
    /// dedicated stop vendor command.
    pub fn stop(&self) {
        self.cancel();
    }

    /// Cancel in-flight capture.
    pub fn cancel(&self) {
        self.ep_in.cancel();
    }
}

fn find_bulk_in_endpoint<B: Backend>(iface: &Interface<B, iface_state::Claimed>) -> Option<u8> {
    iface
        .descriptor()
        .endpoints
        .iter()
        .find(|ep| ep.direction == Dir::In && ep.kind == TransferKind::Bulk)
        .map(|ep| ep.address)
}

fn encode_start_command(config: CaptureConfig) -> std::result::Result<[u8; 3], SaleaeError> {
    let channels = config.channels;
    if channels != 8 && channels != 16 {
        return Err(SaleaeError::InvalidConfig("channels must be 8 or 16"));
    }
    if config.sample_rate_hz == 0 {
        return Err(SaleaeError::UnsupportedSampleRate(0));
    }

    let max_rate = if channels == 16 {
        MAX_16BIT_SAMPLE_RATE_HZ
    } else {
        MAX_8BIT_SAMPLE_RATE_HZ
    };
    if config.sample_rate_hz > max_rate {
        return Err(SaleaeError::UnsupportedSampleRate(config.sample_rate_hz));
    }

    // Match fx2lafw: prefer 48MHz clock when divisible, fall back to 30MHz.
    let mut selected: Option<(u8, u16)> = None;
    for (clock_flag, base_hz) in [
        (CMD_START_FLAGS_CLK_48MHZ, 48_000_000u32),
        (CMD_START_FLAGS_CLK_30MHZ, 30_000_000u32),
    ] {
        if base_hz % config.sample_rate_hz != 0 {
            continue;
        }
        let delay = (base_hz / config.sample_rate_hz) - 1;
        if delay <= u32::from(MAX_SAMPLE_DELAY) {
            selected = Some((clock_flag, delay as u16));
            break;
        }
    }
    let (clock_flag, delay) =
        selected.ok_or(SaleaeError::UnsupportedSampleRate(config.sample_rate_hz))?;

    let mut flags = clock_flag;
    flags |= if channels == 16 {
        CMD_START_FLAGS_SAMPLE_16BIT
    } else {
        CMD_START_FLAGS_SAMPLE_8BIT
    };
    // No analog channels in this driver, so CTL2 clock is not enabled.

    Ok([flags, (delay >> 8) as u8, (delay & 0xFF) as u8])
}

#[cfg(test)]
mod tests {
    use super::*;
    use usb_core::descriptors::{Dir, TransferKind};
    use usb_core::mock::{MockBackend, ep, simple_device};

    fn build_logic_device() -> (MockBackend, usb_core::device::DeviceId) {
        let endpoints = vec![ep(0x82, TransferKind::Bulk, Dir::In, 64)];
        let mut dev = simple_device(VID_SALEAE, PID_LOGIC_8, endpoints);
        // Queue a firmware version response (major=1, minor=2).
        dev = dev.push_control_in_response(vec![1, 2]);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    #[test]
    fn encode_start_24mhz_8ch() {
        let cmd = encode_start_command(CaptureConfig {
            sample_rate_hz: 24_000_000,
            channels: 8,
        })
        .unwrap();
        // 48MHz clock, delay = 48/24 - 1 = 1
        assert_eq!(cmd, [CMD_START_FLAGS_CLK_48MHZ, 0x00, 0x01]);
    }

    #[test]
    fn encode_start_1mhz_8ch() {
        let cmd = encode_start_command(CaptureConfig {
            sample_rate_hz: 1_000_000,
            channels: 8,
        })
        .unwrap();
        // 48MHz clock, delay = 47
        assert_eq!(cmd, [CMD_START_FLAGS_CLK_48MHZ, 0x00, 47]);
    }

    #[test]
    fn encode_start_15mhz_8ch_uses_30mhz_clock() {
        let cmd = encode_start_command(CaptureConfig {
            sample_rate_hz: 15_000_000,
            channels: 8,
        })
        .unwrap();
        // 30MHz clock, delay = 30/15 - 1 = 1 (48MHz not divisible)
        assert_eq!(cmd, [CMD_START_FLAGS_CLK_30MHZ, 0x00, 0x01]);
    }

    #[test]
    fn encode_start_16bit_sets_wide_flag() {
        let cmd = encode_start_command(CaptureConfig {
            sample_rate_hz: 12_000_000,
            channels: 16,
        })
        .unwrap();
        assert_eq!(
            cmd[0] & CMD_START_FLAGS_SAMPLE_16BIT,
            CMD_START_FLAGS_SAMPLE_16BIT
        );
    }

    #[test]
    fn encode_start_rejects_invalid_rate() {
        let err = encode_start_command(CaptureConfig {
            sample_rate_hz: 123,
            channels: 8,
        })
        .unwrap_err();
        assert!(matches!(err, SaleaeError::UnsupportedSampleRate(123)));
    }

    #[test]
    fn encode_start_rejects_too_fast_16bit() {
        let err = encode_start_command(CaptureConfig {
            sample_rate_hz: 24_000_000,
            channels: 16,
        })
        .unwrap_err();
        assert!(matches!(
            err,
            SaleaeError::UnsupportedSampleRate(24_000_000)
        ));
    }

    #[test]
    fn model_detection() {
        assert_eq!(SaleaeModel::from_pid(PID_LOGIC_8), SaleaeModel::Logic8);
        assert_eq!(SaleaeModel::from_pid(PID_LOGIC_16), SaleaeModel::Logic16);
        assert!(SaleaeModel::from_pid(PID_LOGIC_8).is_supported());
        assert!(!SaleaeModel::from_pid(PID_LOGIC_16).is_supported());
    }

    #[tokio::test]
    async fn open_reads_firmware_version_and_captures() {
        let (backend, id) = build_logic_device();
        let host = Host::from_backend(backend);
        let logic = Logic::open_id(&host, &id).await.unwrap();
        assert_eq!(logic.model(), SaleaeModel::Logic8);

        let fw = logic.get_firmware_version().await.unwrap();
        assert_eq!(fw, FirmwareVersion { major: 1, minor: 2 });

        logic.start_8ch(24_000_000).await.unwrap();

        logic.ep_in.mock_pipe().push(vec![0xAA, 0x55, 0x00, 0xFF]);
        let mut buf = [0u8; 4];
        let n = logic.read_samples(&mut buf).await.unwrap();
        assert_eq!(n, 4);
        assert_eq!(buf, [0xAA, 0x55, 0x00, 0xFF]);
    }

    #[tokio::test]
    async fn open_first_finds_supported_device() {
        let (backend, _id) = build_logic_device();
        let host = Host::from_backend(backend);
        let logic = Logic::open_first(&host).await.unwrap();
        assert_eq!(logic.model(), SaleaeModel::Logic8);
    }

    #[tokio::test]
    async fn unsupported_pid_is_rejected() {
        let endpoints = vec![ep(0x82, TransferKind::Bulk, Dir::In, 64)];
        let dev = simple_device(VID_SALEAE, PID_LOGIC_16, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        let host = Host::from_backend(backend);
        let err = match Logic::open_id(&host, &id).await {
            Ok(_) => panic!("expected unsupported variant"),
            Err(e) => e,
        };
        assert!(matches!(
            err,
            SaleaeError::UnsupportedVariant { pid: PID_LOGIC_16 }
        ));
    }
}
