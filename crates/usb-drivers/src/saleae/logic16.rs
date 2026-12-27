//! Saleae Logic 16 USB driver (16-channel FX2 + FPGA analyzer).
//!
//! This driver implements the open Logic 16 protocol documented by libsigrok
//! (`saleae-logic16`) for configured devices (VID `0x21A9`, PID `0x1001`) and
//! compatible clones.
//!
//! ## Transport
//! - Bulk EP `0x01` OUT / `0x81` IN: encrypted 64-byte-max command channel.
//!   Requests and responses use a stateful byte cipher; each transaction
//!   advances the cipher state.
//! - Bulk EP `0x82` IN: raw sample stream (little-endian `u16` words,
//!   `channels` words per decoded 16-channel sample).
//!
//! ## Initialization
//! A stock Logic 16 needs an FX2 firmware upload (renumerating as
//! `0x21A9:0x1001`) and an FPGA bitstream for the selected input voltage range.
//! This driver operates on the *configured* FX2 device. Callers provide the
//! FPGA bitstream bytes via [`Logic16::initialize`] (or
//! [`Logic16::set_bitstream`] before [`Logic16::setup_acquisition`]); already
//! configured FPGAs (e.g. MCUPRO clones or a device initialized by another
//! tool) are detected automatically.
//!
//! The bitstream files are external firmware resources and are not bundled
//! with this crate (`saleae-logic16-fpga-18.bitstream`,
//! `saleae-logic16-fpga-33.bitstream` in libsigrok).

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::descriptors::{Dir, TransferKind};
use usb_core::device::{DeviceId, UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// Logic 16 vendor ID (after FX2 firmware upload).
pub const VID_LOGIC16: u16 = 0x21A9;
/// Logic 16 product ID (after FX2 firmware upload).
pub const PID_LOGIC16: u16 = 0x1001;
/// Legacy/unconfigured Saleae 16-channel PID (requires external FX2 firmware).
pub const PID_LOGIC16_LEGACY: u16 = 0x3883;

/// Maximum supported sample rate (Hz).
pub const MAX_SAMPLE_RATE_HZ: u32 = 100_000_000;
/// Maximum combined sample rate across all active channels (`channels * rate`).
pub const MAX_SAMPLE_RATE_X_CHANNEL: u64 = 300_000_000;

const BASE_CLOCK_0_HZ: u32 = 100_000_000;
const BASE_CLOCK_1_HZ: u32 = 160_000_000;

// EP1 command bytes.
const CMD_START_ACQUISITION: u8 = 0x01;
const CMD_ABORT_ACQUISITION_ASYNC: u8 = 0x02;
const CMD_READ_EEPROM: u8 = 0x07;
const CMD_WRITE_LED_TABLE: u8 = 0x7A;
const CMD_SET_LED_MODE: u8 = 0x7B;
const CMD_RETURN_TO_BOOTLOADER: u8 = 0x7C;
const CMD_ABORT_ACQUISITION_SYNC: u8 = 0x7D;
const CMD_FPGA_UPLOAD_INIT: u8 = 0x7E;
const CMD_FPGA_UPLOAD_SEND_DATA: u8 = 0x7F;
const CMD_FPGA_WRITE_REGISTER: u8 = 0x80;
const CMD_FPGA_READ_REGISTER: u8 = 0x81;
const CMD_GET_REVID: u8 = 0x82;

const READ_EEPROM_COOKIE1: u8 = 0x33;
const READ_EEPROM_COOKIE2: u8 = 0x81;
const ABORT_SYNC_PATTERN: u8 = 0x55;
const MAX_CMD_PAYLOAD: usize = 62; // 64-byte EP1 packet minus [cmd, len]

/// Input voltage range / FPGA bitstream selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VoltageRange {
    /// 1.8 V and 3.3 V logic (default; `saleae-logic16-fpga-18.bitstream`).
    #[default]
    V18To33V,
    /// 5 V logic (`saleae-logic16-fpga-33.bitstream`).
    V5V,
    /// Unknown / not configured.
    Unknown,
}

/// Hardware/FPGA variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FpgaVariant {
    /// Original Saleae Logic 16 with the original FPGA bitstream.
    #[default]
    Original,
    /// Original Saleae Logic 16 with the newer FPGA bitstream (remapped registers).
    OriginalNewBitstream,
    /// MCUPRO clone with a preloaded Actel FPGA (no bitstream upload required).
    Mcupro,
}

/// FPGA status/control register snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FpgaStatus {
    /// Capture engine is running.
    pub running: bool,
    /// Configuration update pending.
    pub update: bool,
    /// FX2 FIFO overflow occurred during the last capture.
    pub overflow: bool,
    /// Raw status-control register value.
    pub raw: u8,
}

/// Logic 16 error.
#[derive(Debug, thiserror::Error)]
pub enum Logic16Error {
    /// USB/core error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Invalid configuration.
    #[error("invalid config: {0}")]
    InvalidConfig(&'static str),
    /// Unsupported sample rate or channel/rate combination.
    #[error("unsupported sample rate: {0} Hz")]
    UnsupportedSampleRate(u32),
    /// An FPGA bitstream upload is required for this voltage range.
    #[error("fpga bitstream required for {voltage:?} voltage range")]
    BitstreamRequired {
        /// Selected voltage range.
        voltage: VoltageRange,
    },
    /// Firmware/bitstream upload or handshake failed.
    #[error("firmware error: {0}")]
    Firmware(&'static str),
    /// Protocol/response malformed or unexpected.
    #[error("protocol error: {0}")]
    Protocol(&'static str),
    /// No suitable bulk endpoints found.
    #[error("no suitable bulk endpoints found")]
    NoEndpoints,
    /// Unsupported FPGA version byte.
    #[error("unsupported fpga version: {0:#04x}")]
    UnsupportedFpgaVersion(u8),
}

impl From<Logic16Error> for UsbError {
    fn from(value: Logic16Error) -> Self {
        match value {
            Logic16Error::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct RegisterMap {
    version: u8,
    status_control: u8,
    channel_low: u8,
    channel_high: u8,
    divisor: u8,
    primer_data1: u8,
    primer_control: u8,
    mode: u8,
    primer_data2: u8,
    status_running: u8,
    status_update: u8,
    status_unknown1: u8,
    status_overflow: u8,
    status_unknown2: u8,
    mode_clock: u8,
    mode_unknown1: u8,
    mode_unknown2: u8,
}

const REG_MAP_OLD: RegisterMap = RegisterMap {
    version: 0,
    status_control: 1,
    channel_low: 2,
    channel_high: 3,
    divisor: 4,
    primer_data1: 6,
    primer_control: 7,
    mode: 10,
    primer_data2: 12,
    status_running: 0x01,
    status_update: 0x02,
    status_unknown1: 0x08,
    status_overflow: 0x20,
    status_unknown2: 0x40,
    mode_clock: 0x01,
    mode_unknown1: 0x40,
    mode_unknown2: 0x80,
};

const REG_MAP_NEW: RegisterMap = RegisterMap {
    version: 7,
    status_control: 15,
    channel_low: 1,
    channel_high: 6,
    divisor: 11,
    primer_data1: 14,
    primer_control: 2,
    mode: 4,
    primer_data2: 3,
    status_running: 0x20,
    status_update: 0x08,
    status_unknown1: 0x10,
    status_overflow: 0x01,
    status_unknown2: 0x04,
    mode_clock: 0x04,
    mode_unknown1: 0x80,
    mode_unknown2: 0x01,
};

impl RegisterMap {
    fn for_variant(variant: FpgaVariant) -> Self {
        match variant {
            FpgaVariant::Original | FpgaVariant::Mcupro => REG_MAP_OLD,
            FpgaVariant::OriginalNewBitstream => REG_MAP_NEW,
        }
    }
}

/// Logic 16 acquisition configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Logic16Config {
    /// Sample rate in Hz (100 kHz ..= 100 MHz, derived from 100/160 MHz clocks).
    pub sample_rate_hz: u32,
    /// Bitmask of enabled channels (bits 0..15; must be non-zero).
    pub channels: u16,
    /// Input voltage range (selects FPGA bitstream variant).
    pub voltage: VoltageRange,
}

impl Default for Logic16Config {
    fn default() -> Self {
        Self {
            sample_rate_hz: 24_000_000,
            channels: 0xFFFF,
            voltage: VoltageRange::V18To33V,
        }
    }
}

/// Logic 16 USB device.
pub struct Logic16<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_cmd_out: Endpoint<B, Bulk, Out>,
    ep_cmd_in: Endpoint<B, Bulk, In>,
    ep_data_in: Endpoint<B, Bulk, In>,
    timeout: Duration,
    variant: FpgaVariant,
    map: RegisterMap,
    voltage: VoltageRange,
    bitstream: Option<Vec<u8>>,
    initialized: bool,
    eeprom_data: [u8; 8],
    config: Option<Logic16Config>,
    last_overflow: bool,
    decoder: std::sync::Mutex<Option<SampleDecoder>>,
}

impl<B: Backend> Logic16<B> {
    /// Open the first configured Logic 16 device (`VID 0x21A9`, `PID 0x1001`).
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, Logic16Error> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_LOGIC16 && d.pid == PID_LOGIC16)
            .ok_or(UsbError::NotFound("Saleae Logic 16 (configured)"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open a Logic 16 by runtime device id.
    pub async fn open_id(host: &Host<B>, id: &DeviceId) -> std::result::Result<Self, Logic16Error> {
        let dev = host.open_id(id).await?.into_active().await?;
        if dev.info().vid != VID_LOGIC16 || dev.info().pid != PID_LOGIC16 {
            return Err(Logic16Error::Firmware(
                "device is not a configured Logic 16; upload the FX2 firmware first",
            ));
        }
        let iface = dev.claim_interface(0).await?.activate_default().await?;
        let (cmd_out, cmd_in, data_in) = resolve_endpoints(&iface)?;
        let ep_cmd_out = iface.bulk_out(cmd_out)?;
        let ep_cmd_in = iface.bulk_in(cmd_in)?;
        let ep_data_in = iface.bulk_in(data_in)?;

        Ok(Self {
            _dev: dev,
            _iface: iface,
            ep_cmd_out,
            ep_cmd_in,
            ep_data_in,
            timeout: Duration::from_secs(1),
            variant: FpgaVariant::Original,
            map: REG_MAP_OLD,
            voltage: VoltageRange::Unknown,
            bitstream: None,
            initialized: false,
            eeprom_data: [0; 8],
            config: None,
            last_overflow: false,
            decoder: std::sync::Mutex::new(None),
        })
    }

    /// Open a Logic 16 by serial number.
    pub async fn open_by_serial(
        host: &Host<B>,
        serial: &str,
    ) -> std::result::Result<Self, Logic16Error> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| {
                d.vid == VID_LOGIC16 && d.pid == PID_LOGIC16 && d.serial.as_deref() == Some(serial)
            })
            .ok_or(UsbError::NotFound("Saleae Logic 16 with matching serial"))?;
        Self::open_id(host, &info.id).await
    }

    /// Set the transfer timeout for commands and sample reads.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Set the FPGA bitstream used when switching voltage ranges.
    pub fn set_bitstream(&mut self, bitstream: impl Into<Vec<u8>>) {
        self.bitstream = Some(bitstream.into());
    }

    /// Detected FPGA variant (valid after [`Self::initialize`]).
    pub fn variant(&self) -> FpgaVariant {
        self.variant
    }

    /// Currently configured input voltage range.
    pub fn voltage(&self) -> VoltageRange {
        self.voltage
    }

    /// Last applied acquisition configuration.
    pub fn config(&self) -> Option<Logic16Config> {
        self.config
    }

    /// Whether an FIFO overflow was observed before the last setup.
    pub fn last_overflow(&self) -> bool {
        self.last_overflow
    }

    /// EEPROM serial bytes (offset 8, 8 bytes) read during initialization.
    pub fn eeprom_data(&self) -> [u8; 8] {
        self.eeprom_data
    }

    /// Initialize the device for the requested voltage range.
    ///
    /// Aborts any running acquisition, reads the EEPROM, detects the FPGA
    /// variant, and uploads/primes the FPGA bitstream if needed. For original
    /// Logic 16 hardware a bitstream must be supplied via
    /// [`Self::set_bitstream`] or `bitstream` unless the FPGA is already
    /// configured for `voltage`.
    pub async fn initialize(
        &mut self,
        voltage: VoltageRange,
        bitstream: Option<&[u8]>,
    ) -> std::result::Result<(), Logic16Error> {
        if voltage == VoltageRange::Unknown {
            return Err(Logic16Error::InvalidConfig("voltage range required"));
        }
        if let Some(bs) = bitstream {
            self.set_bitstream(bs.to_vec());
        }
        if self.initialized && self.voltage == voltage {
            return Ok(());
        }
        // Drop the initialized flag before touching the device so a failure
        // part-way through leaves the object needing a full re-initialization.
        self.initialized = false;

        self.abort_acquisition_sync().await?;
        self.eeprom_data = {
            let mut data = [0u8; 8];
            data.copy_from_slice(&self.read_eeprom(8, 8).await?);
            data
        };

        // MCUPRO clones expose version 0x40/0x41 at raw register 0.
        let reg0 = self.read_fpga_register_raw(0).await?;
        self.variant = if reg0 == 0x40 || reg0 == 0x41 {
            FpgaVariant::Mcupro
        } else {
            FpgaVariant::Original
        };

        let need_upload = self.variant != FpgaVariant::Mcupro
            && (self.bitstream.is_some() || self.voltage != voltage);

        if need_upload {
            if let Some(bs) = self.bitstream.as_deref() {
                self.upload_fpga_bitstream(bs).await?;
            } else {
                // Check whether an FPGA bitstream is already loaded by probing
                // the version register at both old and new locations.
                let reg7 = self.read_fpga_register_raw(7).await?;
                if reg0 == 0 && reg7 > 0x10 {
                    self.variant = FpgaVariant::OriginalNewBitstream;
                } else if matches!(reg0, 0x10 | 0x13) {
                    self.variant = FpgaVariant::Original;
                } else {
                    return Err(Logic16Error::BitstreamRequired { voltage });
                }
            }
        }

        self.map = RegisterMap::for_variant(self.variant);

        if self.variant != FpgaVariant::Mcupro || !self.initialized {
            self.setup_register_mapping().await?;
            self.prime_fpga().await?;
            self.configure_led().await?;
        }

        self.voltage = voltage;
        self.initialized = true;
        Ok(())
    }

    /// Validate and configure sample rate / channel mask and prepare acquisition.
    ///
    /// Calls [`Self::initialize`] with `config.voltage` if the device is not
    /// initialized for that voltage range yet.
    pub async fn setup_acquisition(
        &mut self,
        config: Logic16Config,
    ) -> std::result::Result<(), Logic16Error> {
        let (clock_select, divisor) = encode_sample_rate(config.sample_rate_hz)?;
        let active_channels = config.channels.count_ones();
        if active_channels == 0 {
            return Err(Logic16Error::InvalidConfig(
                "at least one channel is required",
            ));
        }
        if u64::from(config.sample_rate_hz) * u64::from(active_channels) > MAX_SAMPLE_RATE_X_CHANNEL
        {
            return Err(Logic16Error::UnsupportedSampleRate(config.sample_rate_hz));
        }

        if !self.initialized || self.voltage != config.voltage {
            self.initialize(config.voltage, None).await?;
        }

        let map = self.map;
        let status = self.read_fpga_register(map.status_control).await?;
        self.last_overflow = (status & map.status_overflow) != 0;

        self.write_fpga_register(map.status_control, map.status_unknown2)
            .await?;
        self.write_fpga_register(map.mode, if clock_select { map.mode_clock } else { 0 })
            .await?;
        self.write_fpga_register(map.divisor, (divisor - 1) as u8)
            .await?;
        self.write_fpga_register(map.channel_low, (config.channels & 0xFF) as u8)
            .await?;
        self.write_fpga_register(map.channel_high, (config.channels >> 8) as u8)
            .await?;
        self.write_fpga_register(map.status_control, map.status_unknown2 | map.status_update)
            .await?;
        self.write_fpga_register(map.status_control, map.status_unknown2)
            .await?;

        self.config = Some(config);
        Ok(())
    }

    /// Start acquisition (EP1 `START_ACQUISITION` + FPGA RUNNING bit).
    pub async fn start_acquisition(&self) -> std::result::Result<(), Logic16Error> {
        self.command(&[CMD_START_ACQUISITION], 0).await?;
        let map = self.map;
        self.write_fpga_register(map.status_control, map.status_unknown2 | map.status_running)
            .await
    }

    /// Abort acquisition. Returns `true` if an FIFO overflow was detected.
    pub async fn abort_acquisition(&self) -> std::result::Result<bool, Logic16Error> {
        self.command(&[CMD_ABORT_ACQUISITION_ASYNC], 0).await?;
        let map = self.map;
        self.write_fpga_register(map.status_control, 0x00).await?;
        let status = self.read_fpga_register(map.status_control).await?;
        if self.variant != FpgaVariant::Mcupro
            && (status & !map.status_overflow) != map.status_unknown1
        {
            return Err(Logic16Error::Protocol("unexpected FPGA state after abort"));
        }
        Ok((status & map.status_overflow) != 0)
    }

    /// Read the current FPGA status/control register.
    pub async fn status(&self) -> std::result::Result<FpgaStatus, Logic16Error> {
        let map = self.map;
        let raw = self.read_fpga_register(map.status_control).await?;
        Ok(FpgaStatus {
            running: (raw & map.status_running) != 0,
            update: (raw & map.status_update) != 0,
            overflow: (raw & map.status_overflow) != 0,
            raw,
        })
    }

    /// Read a single FPGA register using the active register map.
    pub async fn read_fpga_register(&self, address: u8) -> std::result::Result<u8, Logic16Error> {
        let reply = self
            .command(&[CMD_FPGA_READ_REGISTER, 1, address], 1)
            .await?;
        Ok(reply[0])
    }

    /// Write a single FPGA register using the active register map.
    pub async fn write_fpga_register(
        &self,
        address: u8,
        value: u8,
    ) -> std::result::Result<(), Logic16Error> {
        self.command(&[CMD_FPGA_WRITE_REGISTER, 1, address, value], 0)
            .await?;
        Ok(())
    }

    /// Write multiple FPGA registers in one EP1 transaction (max 31 pairs).
    pub async fn write_fpga_registers(
        &self,
        regs: &[(u8, u8)],
    ) -> std::result::Result<(), Logic16Error> {
        if regs.is_empty() || regs.len() > 31 {
            return Err(Logic16Error::InvalidConfig(
                "expected 1..=31 register pairs",
            ));
        }
        let mut cmd = [0u8; 64];
        cmd[0] = CMD_FPGA_WRITE_REGISTER;
        cmd[1] = regs.len() as u8;
        for (i, &(addr, value)) in regs.iter().enumerate() {
            cmd[2 + 2 * i] = addr;
            cmd[3 + 2 * i] = value;
        }
        self.command(&cmd[..2 + 2 * regs.len()], 0).await?;
        Ok(())
    }

    /// Read `len` bytes from the device EEPROM (max 64).
    pub async fn read_eeprom(
        &self,
        address: u8,
        len: u8,
    ) -> std::result::Result<Vec<u8>, Logic16Error> {
        if len > 64 {
            return Err(Logic16Error::InvalidConfig(
                "EEPROM read limited to 64 bytes",
            ));
        }
        self.command(
            &[
                CMD_READ_EEPROM,
                READ_EEPROM_COOKIE1,
                READ_EEPROM_COOKIE2,
                address,
                len,
            ],
            len as usize,
        )
        .await
    }

    /// Read the FX2 revision ID (EP1 `CMD_GET_REVID`).
    pub async fn revid(&self) -> std::result::Result<u8, Logic16Error> {
        let reply = self.command(&[CMD_GET_REVID], 1).await?;
        Ok(reply[0])
    }

    /// Reboot the device into the FX2 bootloader.
    pub async fn return_to_bootloader(&self) -> std::result::Result<(), Logic16Error> {
        self.command(&[CMD_RETURN_TO_BOOTLOADER], 0).await?;
        Ok(())
    }

    /// Read raw sample bytes from bulk EP2 IN.
    pub async fn read_samples(&self, buf: &mut [u8]) -> Result<usize> {
        self.ep_data_in.read(buf, self.timeout).await
    }

    /// Read raw sample bytes with an explicit timeout.
    pub async fn read_samples_timeout(&self, buf: &mut [u8], timeout: Duration) -> Result<usize> {
        self.ep_data_in.read(buf, timeout).await
    }

    /// Read exactly `buf.len()` raw sample bytes.
    pub async fn read_exact(&self, buf: &mut [u8]) -> Result<()> {
        read_exact_ep(&self.ep_data_in, buf, self.timeout).await
    }

    /// Cancel in-flight sample transfers (stops acquisition stream).
    pub fn stop(&self) {
        self.ep_data_in.cancel();
    }

    /// Read one raw sample transfer and decode it into 16-channel samples.
    ///
    /// `raw` receives USB bytes, `decoded` receives little-endian `u16` samples
    /// (32 bytes per decoded sample frame). Returns `(raw_bytes, decoded_bytes)`.
    pub async fn read_samples_decoded(
        &self,
        raw: &mut [u8],
        decoded: &mut [u8],
        channels: u16,
    ) -> std::result::Result<(usize, usize), Logic16Error> {
        let n = self.read_samples(raw).await.map_err(Logic16Error::Usb)?;
        let mut guard = self.decoder.lock().expect("decoder mutex poisoned");
        if guard
            .as_ref()
            .is_none_or(|decoder| decoder.channel_mask() != channels)
        {
            *guard = Some(SampleDecoder::new(channels)?);
        }
        let decoder = guard.as_mut().expect("decoder initialized above");
        let m = decoder.decode(&raw[..n], decoded)?;
        Ok((n, m))
    }

    async fn read_fpga_register_raw(&self, address: u8) -> std::result::Result<u8, Logic16Error> {
        let reply = self
            .command(&[CMD_FPGA_READ_REGISTER, 1, address], 1)
            .await?;
        Ok(reply[0])
    }

    async fn setup_register_mapping(&mut self) -> std::result::Result<(), Logic16Error> {
        if self.variant == FpgaVariant::Mcupro {
            self.map = REG_MAP_OLD;
            return Ok(());
        }
        let reg0 = self.read_fpga_register_raw(0).await?;
        let reg7 = self.read_fpga_register_raw(7).await?;
        self.variant = if reg0 == 0 && reg7 > 0x10 {
            FpgaVariant::OriginalNewBitstream
        } else {
            FpgaVariant::Original
        };
        self.map = RegisterMap::for_variant(self.variant);
        Ok(())
    }

    async fn abort_acquisition_sync(&self) -> std::result::Result<(), Logic16Error> {
        let reply = self
            .command(&[CMD_ABORT_ACQUISITION_SYNC, ABORT_SYNC_PATTERN], 1)
            .await?;
        let expected = !ABORT_SYNC_PATTERN;
        if reply[0] != expected {
            return Err(Logic16Error::Firmware(
                "invalid abort-acquisition sync reply",
            ));
        }
        Ok(())
    }

    async fn upload_fpga_bitstream(
        &self,
        bitstream: &[u8],
    ) -> std::result::Result<(), Logic16Error> {
        if bitstream.is_empty() {
            return Err(Logic16Error::Firmware("empty FPGA bitstream"));
        }
        self.command(&[CMD_FPGA_UPLOAD_INIT], 0).await?;
        for chunk in bitstream.chunks(MAX_CMD_PAYLOAD) {
            let mut cmd = [0u8; 64];
            cmd[0] = CMD_FPGA_UPLOAD_SEND_DATA;
            cmd[1] = chunk.len() as u8;
            cmd[2..2 + chunk.len()].copy_from_slice(chunk);
            self.command(&cmd[..2 + chunk.len()], 0).await?;
        }
        Ok(())
    }

    async fn prime_fpga(&self) -> std::result::Result<(), Logic16Error> {
        let map = self.map;
        let eeprom = self.read_eeprom(16, 16).await?;
        if eeprom.len() < 16 {
            return Err(Logic16Error::Protocol("short EEPROM prime data"));
        }
        let old_mode = self.read_fpga_register(map.mode).await? & !map.mode_unknown2;

        let mut regs = [
            (map.mode, 0x00),
            (map.mode, map.mode_unknown1 | old_mode),
            (map.primer_data2, 0u8),
            (map.mode, map.mode_unknown1 | map.mode_unknown2 | old_mode),
            (map.mode, map.mode_unknown1 | old_mode),
            (map.primer_data1, 0u8),
            (map.primer_control, 1u8),
            (map.primer_control, 0u8),
        ];

        for (i, &byte) in eeprom.iter().enumerate() {
            regs[2].1 = byte;
            regs[5].1 = map_eeprom_data(byte);
            if i == 0 {
                self.write_fpga_registers(&regs).await?;
            } else {
                self.write_fpga_registers(&regs[2..8]).await?;
            }
        }
        self.write_fpga_register(map.mode, old_mode).await?;
        let version = self.read_fpga_register(map.version).await?;
        if !matches!(version, 0x10 | 0x13 | 0x40 | 0x41) {
            return Err(Logic16Error::UnsupportedFpgaVersion(version));
        }
        Ok(())
    }

    async fn configure_led(&self) -> std::result::Result<(), Logic16Error> {
        // Heartbeat ramp (sigrok uses sin(j*pi/8) * 255, repeated twice).
        const RAMP: [u8; 8] = [0, 97, 180, 235, 255, 235, 180, 97];
        let mut table = [0u8; 64];
        for (i, b) in table.iter_mut().enumerate() {
            *b = RAMP[i % 8];
        }
        for offset in (0..64).step_by(32) {
            let mut cmd = [0u8; 35];
            cmd[0] = CMD_WRITE_LED_TABLE;
            cmd[1] = offset as u8;
            cmd[2] = 32;
            cmd[3..35].copy_from_slice(&table[offset..offset + 32]);
            self.command(&cmd, 0).await?;
        }
        // animate=1, t2reload=6250 (0x186A), div=0, repeat=1.
        self.command(&[CMD_SET_LED_MODE, 1, 0x6A, 0x18, 0, 1], 0)
            .await?;
        Ok(())
    }

    /// Execute an encrypted EP1 command and optionally read/decrypt a reply.
    async fn command(
        &self,
        plain: &[u8],
        reply_len: usize,
    ) -> std::result::Result<Vec<u8>, Logic16Error> {
        if plain.is_empty() || plain.len() > 64 || reply_len > 64 {
            return Err(Logic16Error::InvalidConfig("invalid EP1 command length"));
        }
        let encrypted = encrypt_block(plain);
        self.ep_cmd_out.write_all(&encrypted, self.timeout).await?;
        if reply_len == 0 {
            return Ok(Vec::new());
        }
        let mut buf = vec![0u8; reply_len];
        read_exact_ep(&self.ep_cmd_in, &mut buf, self.timeout).await?;
        Ok(decrypt_block(&buf))
    }
}

fn resolve_endpoints<B: Backend>(
    iface: &Interface<B, iface_state::Claimed>,
) -> std::result::Result<(u8, u8, u8), Logic16Error> {
    let eps = &iface.descriptor().endpoints;
    let has =
        |addr: u8, kind: TransferKind, dir: Dir| eps.iter().any(|ep| ep.matches(addr, kind, dir));
    if has(0x01, TransferKind::Bulk, Dir::Out)
        && has(0x81, TransferKind::Bulk, Dir::In)
        && has(0x82, TransferKind::Bulk, Dir::In)
    {
        return Ok((0x01, 0x81, 0x82));
    }
    let mut out = None;
    let mut ins = Vec::new();
    for ep in eps {
        if ep.kind != TransferKind::Bulk {
            continue;
        }
        match ep.direction {
            Dir::Out if out.is_none() => out = Some(ep.address),
            Dir::In => ins.push((ep.address, ep.max_packet_size)),
            _ => {}
        }
    }
    if let Some(out) = out
        && ins.len() >= 2
    {
        // The command endpoint has the smaller max packet size (64 bytes);
        // the sample stream endpoint uses a larger packet size.
        ins.sort_by_key(|&(_, packet_size)| packet_size);
        return Ok((out, ins[0].0, ins[1].0));
    }
    Err(Logic16Error::NoEndpoints)
}

fn encode_sample_rate(rate: u32) -> std::result::Result<(bool, u32), Logic16Error> {
    if rate == 0 || rate > MAX_SAMPLE_RATE_HZ {
        return Err(Logic16Error::UnsupportedSampleRate(rate));
    }
    for (clock_select, base) in [(false, BASE_CLOCK_0_HZ), (true, BASE_CLOCK_1_HZ)] {
        if base % rate == 0 {
            let div = base / rate;
            if (1..=256).contains(&div) {
                return Ok((clock_select, div));
            }
        }
    }
    Err(Logic16Error::UnsupportedSampleRate(rate))
}

fn map_eeprom_data(v: u8) -> u8 {
    ((v ^ 0x80).wrapping_add(0x44) ^ 0xd5).wrapping_add(0x69)
}

fn encrypt_block(src: &[u8]) -> Vec<u8> {
    let mut state1 = 0x9bu8;
    let mut state2 = 0x54u8;
    let mut out = Vec::with_capacity(src.len());
    for &v in src {
        let mut t = (v ^ state2 ^ 0x2b).wrapping_sub(0x05) ^ 0x35;
        t = t.wrapping_sub(0x39);
        t = (t ^ state1 ^ 0x5a).wrapping_sub(0xb0) ^ 0x38;
        t = t.wrapping_sub(0x45);
        out.push(t);
        state2 = t;
        state1 = v;
    }
    out
}

fn decrypt_block(src: &[u8]) -> Vec<u8> {
    let mut state1 = 0x9bu8;
    let mut state2 = 0x54u8;
    let mut out = Vec::with_capacity(src.len());
    for &v in src {
        let mut t = (v.wrapping_add(0x45) ^ 0x38).wrapping_add(0xb0) ^ 0x5a ^ state1;
        t = (t.wrapping_add(0x39) ^ 0x35).wrapping_add(0x05) ^ 0x2b ^ state2;
        out.push(t);
        state1 = t;
        state2 = v;
    }
    out
}

async fn read_exact_ep<B: Backend>(
    ep: &Endpoint<B, Bulk, In>,
    buf: &mut [u8],
    timeout: Duration,
) -> Result<()> {
    let mut off = 0;
    while off < buf.len() {
        let len = (buf.len() - off).min(64);
        let n = ep.read(&mut buf[off..off + len], timeout).await?;
        if n == 0 {
            return Err(UsbError::Protocol("short bulk IN transfer".into()));
        }
        off += n;
    }
    Ok(())
}

/// Decodes the Logic 16 interleaved `u16` sample stream into 16-channel samples.
///
/// Each group of `active_channels` raw `u16` words encodes one sample; bit 0 of
/// the first word corresponds to channel 15 and bit 15 to channel 0. Output is
/// little-endian `u16` words with one bit per physical channel (`1 << channel`),
/// matching libsigrok's `saleae-logic16` datafeed format (32 bytes per sample).
#[derive(Debug, Clone)]
pub struct SampleDecoder {
    channel_mask: u16,
    channel_masks: Vec<u16>,
    pending: Vec<u8>,
}

impl SampleDecoder {
    /// Create a decoder for the given enabled-channel bitmask.
    pub fn new(channel_mask: u16) -> std::result::Result<Self, Logic16Error> {
        if channel_mask == 0 {
            return Err(Logic16Error::InvalidConfig(
                "at least one channel is required",
            ));
        }
        let mut channel_masks = Vec::new();
        for ch in 0..16 {
            if channel_mask & (1 << ch) != 0 {
                channel_masks.push(1u16 << ch);
            }
        }
        Ok(Self {
            channel_mask,
            channel_masks,
            pending: Vec::new(),
        })
    }

    /// Enabled-channel bitmask.
    pub fn channel_mask(&self) -> u16 {
        self.channel_mask
    }

    /// Decode raw bytes into `out` (little-endian `u16` 16-channel samples).
    ///
    /// Returns the number of bytes written to `out`. Unconsumed raw bytes are
    /// buffered internally for the next call, so arbitrary read/output chunking
    /// is supported.
    pub fn decode(
        &mut self,
        raw: &[u8],
        out: &mut [u8],
    ) -> std::result::Result<usize, Logic16Error> {
        let mut combined = std::mem::take(&mut self.pending);
        combined.extend_from_slice(raw);
        let group_len = 2 * self.channel_masks.len();
        let mut offset = 0;
        let mut written = 0;

        while combined.len() - offset >= group_len && written + 32 <= out.len() {
            let mut channel_data = [0u16; 16];
            for (idx, mask) in self.channel_masks.iter().enumerate() {
                let base = offset + 2 * idx;
                let word = u16::from_le_bytes([combined[base], combined[base + 1]]);
                let mut bits = word;
                for ch in (0..16).rev() {
                    if bits & 1 != 0 {
                        channel_data[ch] |= *mask;
                    }
                    bits >>= 1;
                }
            }
            for value in channel_data {
                out[written..written + 2].copy_from_slice(&value.to_le_bytes());
                written += 2;
            }
            offset += group_len;
        }
        self.pending = combined.split_off(offset);
        Ok(written)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use usb_core::descriptors::{Dir, TransferKind};
    use usb_core::mock::{MockBackend, ep, simple_device};

    fn build_device() -> (MockBackend, DeviceId) {
        let endpoints = vec![
            ep(0x01, TransferKind::Bulk, Dir::Out, 64),
            ep(0x81, TransferKind::Bulk, Dir::In, 64),
            ep(0x82, TransferKind::Bulk, Dir::In, 512),
        ];
        let dev = simple_device(VID_LOGIC16, PID_LOGIC16, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    #[test]
    fn cipher_roundtrip() {
        let plain = [0x07, 0x33, 0x81, 0x08, 0x08, 0x00, 0xFF, 0x5A];
        let enc = encrypt_block(&plain);
        assert_ne!(enc, plain);
        assert_eq!(decrypt_block(&enc), plain);
    }

    #[test]
    fn sample_rate_encoding() {
        assert!(matches!(encode_sample_rate(100_000_000), Ok((false, 1))));
        assert!(matches!(encode_sample_rate(1_000_000), Ok((false, 100))));
        assert!(matches!(encode_sample_rate(16_000_000), Ok((true, 10))));
        assert!(matches!(
            encode_sample_rate(160_000_000),
            Err(Logic16Error::UnsupportedSampleRate(160_000_000))
        ));
        assert!(matches!(
            encode_sample_rate(123_456),
            Err(Logic16Error::UnsupportedSampleRate(123_456))
        ));
    }

    #[test]
    fn eeprom_map() {
        assert_eq!(
            map_eeprom_data(0x00),
            ((0x80u8).wrapping_add(0x44) ^ 0xd5).wrapping_add(0x69)
        );
    }

    #[test]
    fn decoder_single_channel() {
        // Two words for channel 0 (mask 0x0001), covering 32 time slices.
        let mut decoder = SampleDecoder::new(0x0001).unwrap();
        let raw = [0x00, 0x80, 0x01, 0x00]; // bit 15 set in word 0, bit 0 in word 1
        let mut out = [0u8; 64];
        let n = decoder.decode(&raw, &mut out).unwrap();
        assert_eq!(n, 64);
        assert_eq!(u16::from_le_bytes([out[0], out[1]]), 0x0001); // ch15 -> physical ch0
        assert_eq!(u16::from_le_bytes([out[62], out[63]]), 0x0001); // ch0 -> physical ch0
    }

    #[tokio::test]
    async fn initialize_mcupro_and_capture() {
        let (backend, id) = build_device();
        let host = Host::from_backend(backend);
        let mut logic = Logic16::open_id(&host, &id).await.unwrap();

        let cmd_in = logic.ep_cmd_in.mock_pipe();
        // abort_acquisition_sync() -> 1-byte reply (!0x55)
        cmd_in.push(encrypt_block(&[!ABORT_SYNC_PATTERN]));
        // read_eeprom(8,8)
        cmd_in.push(encrypt_block(&[1, 2, 3, 4, 5, 6, 7, 8]));
        // read_fpga_register_raw(0) => 0x41 (MCUPRO)
        cmd_in.push(encrypt_block(&[0x41]));
        // setup_register_mapping() returns early for MCUPRO (no reads).
        // prime_fpga(): read_eeprom(16,16)
        cmd_in.push(encrypt_block(&[0x10; 16]));
        // prime_fpga(): read MODE register
        cmd_in.push(encrypt_block(&[0x00]));
        // prime_fpga(): read VERSION register after priming
        cmd_in.push(encrypt_block(&[0x40]));
        // configure_led() has no reply-reading commands.

        logic
            .initialize(VoltageRange::V18To33V, None)
            .await
            .unwrap();
        assert_eq!(logic.variant(), FpgaVariant::Mcupro);
        assert_eq!(logic.eeprom_data(), [1, 2, 3, 4, 5, 6, 7, 8]);

        // setup_acquisition reads STATUS_CONTROL once.
        cmd_in.push(encrypt_block(&[0x08]));
        logic
            .setup_acquisition(Logic16Config {
                sample_rate_hz: 20_000_000,
                channels: 0x0003,
                voltage: VoltageRange::V18To33V,
            })
            .await
            .unwrap();

        // start_acquisition: command + FPGA status write (no replies)
        logic.start_acquisition().await.unwrap();

        logic
            .ep_data_in
            .mock_pipe()
            .push(vec![0x00, 0x01, 0x00, 0x02]);
        let mut buf = [0u8; 4];
        let n = logic.read_samples(&mut buf).await.unwrap();
        assert_eq!(n, 4);
        assert_eq!(buf, [0x00, 0x01, 0x00, 0x02]);

        let writes = logic.ep_cmd_out.mock_pipe().writes();
        assert_eq!(
            decrypt_block(&writes[0]),
            vec![CMD_ABORT_ACQUISITION_SYNC, ABORT_SYNC_PATTERN]
        );
    }

    #[test]
    fn register_maps_differ() {
        assert_eq!(REG_MAP_OLD.version, 0);
        assert_eq!(REG_MAP_NEW.version, 7);
        assert_eq!(REG_MAP_OLD.status_overflow, 0x20);
        assert_eq!(REG_MAP_NEW.status_overflow, 0x01);
    }
}
