//! Saleae Logic Pro 16 USB driver (16-channel FX3 + FPGA analyzer).
//!
//! Implements the open Logic Pro 16 protocol documented by libsigrok
//! (`saleae-logic-pro`) for configured devices (VID `0x21A9`, PID `0x1006`).
//!
//! ## Transport
//! - Bulk EP `0x01` OUT / `0x81` IN: LFSR-encrypted command channel (max 1024
//!   bytes request, 128 bytes response). Every transaction advances the LFSR.
//! - Bulk EP `0x82` IN: raw sample stream of 32-bit little-endian words; one
//!   word per active channel holds 32 consecutive samples (MSB first).
//!
//! ## Initialization & authentication
//! The FX3 bootloader firmware (`saleae-logicpro16-fx3.fw`) must be loaded
//! before this driver can talk to the device; [`upload_fx3_firmware`] implements
//! the control-transfer loader for callers who supply the firmware file.
//!
//! After opening, [`LogicPro::initialize`] reseeds the cipher, reads the
//! firmware version/EEPROM, optionally uploads the user-supplied FPGA
//! bitstream (`saleae-logicpro16-fpga.bitstream`), and runs the ADC init
//! sequence. [`LogicPro::prepare`] runs the cryptographic authentication via
//! the on-board I2C crypto controller and configures channels/sample rate.
//!
//! Firmware and FPGA bitstream files are external resources and are not
//! bundled with this crate.

use core::time::Duration;
use usb_core::backend::Backend;
use usb_core::control::{ControlRequest, Out, Recipient, RequestType};
use usb_core::descriptors::{Dir, TransferKind};
use usb_core::device::{DeviceId, UsbDevice, state};
use usb_core::endpoint::{Bulk, Endpoint, In, Out as BulkOut};
use usb_core::interface::{Interface, state as iface_state};
use usb_core::{Host, Result, UsbError};

/// Saleae Logic Pro vendor ID.
pub const VID_LOGIC_PRO: u16 = 0x21A9;
/// Logic Pro 16 product ID (after FX3 firmware upload).
pub const PID_LOGIC_PRO_16: u16 = 0x1006;

/// Supported digital sample rates (Hz).
pub const SUPPORTED_SAMPLE_RATES_HZ: &[u32] = &[
    1_000_000, 2_000_000, 2_500_000, 10_000_000, 25_000_000, 50_000_000,
];

// Command bytes (second byte of a command request; first byte is 0x00 except reseed).
const COMMAND_START_CAPTURE: u8 = 0x01;
const COMMAND_STOP_CAPTURE: u8 = 0x02;
const COMMAND_READ_EEPROM: u8 = 0x07;
const COMMAND_INIT_BITSTREAM: u8 = 0x7E;
const COMMAND_SEND_BITSTREAM: u8 = 0x7F;
const COMMAND_WRITE_REG: u8 = 0x80;
const COMMAND_READ_REG: u8 = 0x81;
const COMMAND_READ_TEMP: u8 = 0x86;
const COMMAND_WRITE_I2C: u8 = 0x87;
const COMMAND_READ_I2C: u8 = 0x88;
const COMMAND_WAKE_I2C: u8 = 0x89;
const COMMAND_READ_FW_VER: u8 = 0x8B;
const COMMAND_RESEED: u8 = 0x20;

const REG_STATUS: u8 = 0x40;
const REG_SCRATCH: u8 = 0x7F;
const BITSTREAM_MAGIC: u8 = 0xAA;
const I2C_ADDRESS: u8 = 0xC0;
const MAX_REQ_LEN: usize = 1024;
const MAX_BITSTREAM_CHUNK: usize = 1020;

/// Logic Pro error.
#[derive(Debug, thiserror::Error)]
pub enum LogicProError {
    /// USB/core error.
    #[error("usb: {0}")]
    Usb(#[from] UsbError),
    /// Invalid configuration.
    #[error("invalid config: {0}")]
    InvalidConfig(&'static str),
    /// Unsupported sample rate.
    #[error("unsupported sample rate: {0} Hz")]
    UnsupportedSampleRate(u32),
    /// An FPGA bitstream upload is required.
    #[error("fpga bitstream required")]
    BitstreamRequired,
    /// Firmware/bitstream loader failure.
    #[error("firmware error: {0}")]
    Firmware(&'static str),
    /// Device authentication failed.
    #[error("authentication failed: {0}")]
    Authentication(&'static str),
    /// Capture error status reported by the device.
    #[error("capture error: status={status:#04x}")]
    CaptureStatus {
        /// Raw status register value.
        status: u8,
    },
    /// Protocol/response malformed or unexpected.
    #[error("protocol error: {0}")]
    Protocol(&'static str),
    /// No suitable bulk endpoints found.
    #[error("no suitable bulk endpoints found")]
    NoEndpoints,
}

impl From<LogicProError> for UsbError {
    fn from(value: LogicProError) -> Self {
        match value {
            LogicProError::Usb(e) => e,
            other => UsbError::Protocol(other.to_string()),
        }
    }
}

/// Logic Pro acquisition configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogicProConfig {
    /// Digital sample rate in Hz (1/2/2.5/10/25/50 MHz).
    pub sample_rate_hz: u32,
    /// Bitmask of enabled digital channels (bits 0..15, non-zero).
    pub channels: u16,
}

impl Default for LogicProConfig {
    fn default() -> Self {
        Self {
            sample_rate_hz: 10_000_000,
            channels: 0xFFFF,
        }
    }
}

/// Upload an FX3 firmware image to a Logic Pro 16 in bootloader mode.
///
/// The image consists of 7-byte part headers (`size: u16 LE`,
/// `address: u32 LE`, `final: u8`) followed by part payload bytes. Each part is
/// sent as a vendor control OUT transfer (`bRequest = 0xA0`, `wValue = addr_lo`,
/// `wIndex = addr_hi`). The device re-enumerates with PID `0x1006` and the
/// `Logic Pro` product string after the final part.
pub async fn upload_fx3_firmware<B: Backend>(
    host: &Host<B>,
    id: &DeviceId,
    firmware: &[u8],
) -> std::result::Result<(), LogicProError> {
    let dev = host.open_id(id).await?;
    let timeout = Duration::from_secs(1);
    let mut offset = 0usize;
    let mut last_part_size = 0u16;
    let mut last_final = 0u8;

    while offset + 7 <= firmware.len() {
        let part_size = u16::from_le_bytes([firmware[offset], firmware[offset + 1]]);
        let part_address = u32::from_le_bytes([
            firmware[offset + 2],
            firmware[offset + 3],
            firmware[offset + 4],
            firmware[offset + 5],
        ]);
        let part_final = firmware[offset + 6];
        offset += 7;
        if usize::from(part_size) > 4096 || offset + usize::from(part_size) > firmware.len() {
            return Err(LogicProError::Firmware(
                "invalid or truncated FX3 firmware part",
            ));
        }
        let req = ControlRequest::<Out>::new(RequestType::Vendor, Recipient::Device, 0xA0)
            .value((part_address & 0xFFFF) as u16)
            .index((part_address >> 16) as u16);
        dev.control()
            .timeout(timeout)
            .out_transfer(req, &firmware[offset..offset + usize::from(part_size)])
            .await?;
        offset += usize::from(part_size);
        last_part_size = part_size;
        last_final = part_final;
    }

    if offset != firmware.len() {
        return Err(LogicProError::Firmware(
            "trailing bytes after FX3 firmware header",
        ));
    }
    if last_final == 0 || last_part_size != 0 {
        return Err(LogicProError::Firmware("FX3 firmware missing final part"));
    }
    Ok(())
}

/// LFSR stream cipher used by the Logic Pro command channel.
#[derive(Debug, Clone, Default)]
pub struct Cipher {
    lfsr: u32,
}

impl Cipher {
    /// Current LFSR state.
    pub fn state(&self) -> u32 {
        self.lfsr
    }

    /// Reset the cipher state (used by the reseed command).
    pub fn reset(&mut self) {
        self.lfsr = 0;
    }

    fn iterate(&mut self) {
        for _ in 0..=((self.lfsr & 0x1F) + 34) {
            let x = self.lfsr;
            self.lfsr = (x >> 1) | ((x ^ (x >> 1) ^ (x >> 21) ^ (x >> 31)) << 31);
        }
    }

    /// Encrypt `input` into `output` (equal lengths) and advance the state.
    pub fn encrypt(&mut self, input: &[u8], output: &mut [u8]) {
        assert_eq!(input.len(), output.len());
        for (i, &value) in input.iter().enumerate() {
            let mask = (self.lfsr >> ((i % 4) * 8)) as u8;
            output[i] = if i == 0 {
                (value & 0x28) | ((value ^ mask) & !0x28)
            } else {
                value ^ mask
            };
        }
        self.iterate();
    }

    /// Decrypt `data` in place and advance the state.
    pub fn decrypt(&mut self, data: &mut [u8]) {
        for (i, byte) in data.iter_mut().enumerate() {
            *byte ^= (self.lfsr >> ((i % 4) * 8)) as u8;
        }
        self.iterate();
    }
}

/// Logic Pro 16 USB device.
pub struct LogicPro<B: Backend> {
    _dev: UsbDevice<B, state::Active>,
    _iface: Interface<B, iface_state::Claimed>,
    ep_cmd_out: Endpoint<B, Bulk, BulkOut>,
    ep_cmd_in: Endpoint<B, Bulk, In>,
    ep_data_in: Endpoint<B, Bulk, In>,
    timeout: Duration,
    crypto_delay: Duration,
    cipher: Cipher,
    initialized: bool,
    serial: [u8; 8],
    firmware_version: Option<String>,
    config: Option<LogicProConfig>,
    decoder: std::sync::Mutex<Option<SampleDecoder>>,
}

impl<B: Backend> LogicPro<B> {
    /// Open the first configured Logic Pro 16 device (`0x21A9:0x1006`).
    pub async fn open_first(host: &Host<B>) -> std::result::Result<Self, LogicProError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| d.vid == VID_LOGIC_PRO && d.pid == PID_LOGIC_PRO_16)
            .ok_or(UsbError::NotFound("Saleae Logic Pro 16"))?;
        Self::open_id(host, &info.id).await
    }

    /// Open a Logic Pro 16 by runtime device id.
    pub async fn open_id(
        host: &Host<B>,
        id: &DeviceId,
    ) -> std::result::Result<Self, LogicProError> {
        let dev = host.open_id(id).await?.into_active().await?;
        if dev.info().vid != VID_LOGIC_PRO || dev.info().pid != PID_LOGIC_PRO_16 {
            return Err(LogicProError::Firmware(
                "device is not a configured Logic Pro 16; upload the FX3 firmware first",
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
            crypto_delay: Duration::from_millis(100),
            cipher: Cipher::default(),
            initialized: false,
            serial: [0; 8],
            firmware_version: None,
            config: None,
            decoder: std::sync::Mutex::new(None),
        })
    }

    /// Open a Logic Pro 16 by serial number.
    pub async fn open_by_serial(
        host: &Host<B>,
        serial: &str,
    ) -> std::result::Result<Self, LogicProError> {
        let infos = host.enumerate().await?;
        let info = infos
            .iter()
            .find(|d| {
                d.vid == VID_LOGIC_PRO
                    && d.pid == PID_LOGIC_PRO_16
                    && d.serial.as_deref() == Some(serial)
            })
            .ok_or(UsbError::NotFound(
                "Saleae Logic Pro 16 with matching serial",
            ))?;
        Self::open_id(host, &info.id).await
    }

    /// Set the transfer timeout for commands and sample reads.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Set the wait after I2C crypto operations (default 100 ms).
    pub fn set_crypto_delay(&mut self, delay: Duration) {
        self.crypto_delay = delay;
    }

    /// Current cipher LFSR state (useful for diagnostics).
    pub fn cipher_state(&self) -> u32 {
        self.cipher.state()
    }

    /// Firmware version string reported by the device.
    pub fn firmware_version(&self) -> Option<&str> {
        self.firmware_version.as_deref()
    }

    /// 8-byte EEPROM serial number read during initialization.
    pub fn serial(&self) -> [u8; 8] {
        self.serial
    }

    /// Last applied acquisition configuration.
    pub fn config(&self) -> Option<LogicProConfig> {
        self.config
    }

    /// Initialize the device: reseed cipher, query version/serial, upload the
    /// FPGA bitstream if needed, and run the ADC init sequence.
    ///
    /// `bitstream` is required when the FPGA scratch register `0x7F` does not
    /// contain `0xAA` (i.e. no bitstream is loaded yet).
    pub async fn initialize(
        &mut self,
        bitstream: Option<&[u8]>,
    ) -> std::result::Result<(), LogicProError> {
        // Any partial initialization leaves the device in an unknown state; do
        // not report it as initialized if a step below fails.
        self.initialized = false;
        self.reseed().await?;
        self.firmware_version = Some(self.get_firmware_version().await?);

        let mut serial = [0u8; 8];
        serial.copy_from_slice(&self.read_eeprom(0x08, 8).await?);
        self.serial = serial;

        let scratch = self.read_reg(REG_SCRATCH).await?;
        if scratch != BITSTREAM_MAGIC {
            let bs = bitstream.ok_or(LogicProError::BitstreamRequired)?;
            self.upload_bitstream(bs).await?;
        }

        // Reset and initialize the ADC (libsigrok sequence).
        self.write_reg(0x00, 0x00).await?;
        self.write_reg(0x00, 0x80).await?;
        for (addr, value) in [
            (0x11, 0x0444u16),
            (0x12, 0x0777),
            (0x25, 0x0000),
            (0x45, 0x0000),
            (0x2A, 0x1111),
            (0x2B, 0x1111),
            (0x46, 0x0004),
            (0x50, 0x0000),
            (0x55, 0x0020),
            (0x56, 0x0000),
            (0x0F, 0x0100),
        ] {
            self.write_adc(addr, value).await?;
        }
        self.write_reg(0x15, 0x00).await?;
        for bit in [0x02, 0x04, 0x08] {
            self.write_reg(0x00, bit).await?;
            self.write_reg(0x00, 0x00).await?;
        }
        for addr in 0x41..=0x48 {
            let _ = self.read_reg(addr).await?;
        }
        let magic = self.read_eeprom(0x10, 16).await?;
        for byte in magic {
            self.write_reg(0x17, byte).await?;
        }
        let _ = self.read_temperature().await?;

        self.initialized = true;
        Ok(())
    }

    /// Authenticate with the on-board crypto controller and configure capture.
    pub async fn prepare(
        &mut self,
        config: LogicProConfig,
    ) -> std::result::Result<(), LogicProError> {
        if !SUPPORTED_SAMPLE_RATES_HZ.contains(&config.sample_rate_hz) {
            return Err(LogicProError::UnsupportedSampleRate(config.sample_rate_hz));
        }
        if config.channels == 0 {
            return Err(LogicProError::InvalidConfig(
                "at least one channel is required",
            ));
        }
        if !self.initialized {
            return Err(LogicProError::Protocol("device not initialized"));
        }

        self.authenticate().await?;

        let channel_count = config.channels.count_ones() as u8;
        let (rate_div, predown) = match config.sample_rate_hz {
            1_000_000 => (0x64, 0xFF),
            2_000_000 => (0x32, 0xFF),
            2_500_000 => (0x28, 0xFF),
            10_000_000 => (0x0A, 0xFF),
            25_000_000 => (0x04, 0x80),
            50_000_000 => (0x02, 0x40),
            _ => unreachable!(),
        };

        self.write_reg(0x15, 0x03).await?;
        self.write_regs(&[(0x03, 0x0F), (0x04, 0x00), (0x05, 0x00)])
            .await?;
        self.write_regs(&[
            (0x00, 0x00),
            (0x08, 0x00), // analog channel mask LSB
            (0x09, 0x00), // analog channel mask MSB
            (0x06, (config.channels & 0xFF) as u8),
            (0x07, (config.channels >> 8) as u8),
            (0x0A, 0x00),
            (0x0B, rate_div),
            (0x0C, 0x00),
            (0x0D, 0x00),
            (0x0E, channel_count),
            (0x12, 0x04),
            (0x13, 0x00),
            (0x14, predown),
        ])
        .await?;
        self.transact(&[0x00, COMMAND_START_CAPTURE], 2).await?;
        self.config = Some(config);
        Ok(())
    }

    /// Start capture (digital enable register `0x00 = 0x01`).
    pub async fn start(&mut self) -> std::result::Result<(), LogicProError> {
        self.write_reg(0x00, 0x01).await
    }

    /// Stop capture and verify the status register (`0x40 == 0x20`).
    pub async fn stop(&mut self) -> std::result::Result<(), LogicProError> {
        self.write_reg(0x00, 0x00).await?;
        self.transact(&[0x00, COMMAND_STOP_CAPTURE], 2).await?;
        let status = self.read_reg(REG_STATUS).await?;
        if status != 0x20 {
            return Err(LogicProError::CaptureStatus { status });
        }
        Ok(())
    }

    /// Read a single FPGA/ADC register.
    pub async fn read_reg(&mut self, address: u8) -> std::result::Result<u8, LogicProError> {
        let reply = self
            .transact(&[0x00, COMMAND_READ_REG, 1, address], 1)
            .await?;
        Ok(reply[0])
    }

    /// Write a single FPGA/ADC register.
    pub async fn write_reg(
        &mut self,
        address: u8,
        value: u8,
    ) -> std::result::Result<(), LogicProError> {
        self.transact(&[0x00, COMMAND_WRITE_REG, 1, address, value], 0)
            .await?;
        Ok(())
    }

    /// Write multiple registers in one transaction (1..=30 pairs).
    pub async fn write_regs(
        &mut self,
        regs: &[(u8, u8)],
    ) -> std::result::Result<(), LogicProError> {
        if regs.is_empty() || regs.len() > 30 {
            return Err(LogicProError::InvalidConfig(
                "expected 1..=30 register pairs",
            ));
        }
        let mut req = [0u8; 64];
        req[0] = 0x00;
        req[1] = COMMAND_WRITE_REG;
        req[2] = regs.len() as u8;
        for (i, &(addr, value)) in regs.iter().enumerate() {
            req[3 + 2 * i] = addr;
            req[4 + 2 * i] = value;
        }
        self.transact(&req[..3 + 2 * regs.len()], 0).await?;
        Ok(())
    }

    /// Read `len` bytes from the device EEPROM (max 128).
    pub async fn read_eeprom(
        &mut self,
        address: u16,
        len: u8,
    ) -> std::result::Result<Vec<u8>, LogicProError> {
        if len == 0 || len > 128 {
            return Err(LogicProError::InvalidConfig(
                "EEPROM read length must be 1..=128 bytes",
            ));
        }
        self.transact(
            &[
                0x00,
                COMMAND_READ_EEPROM,
                0x33,
                0x81,
                (address & 0xFF) as u8,
                (address >> 8) as u8,
                len,
                0,
            ],
            len as usize,
        )
        .await
    }

    /// Read the raw temperature sensor value.
    pub async fn read_temperature(&mut self) -> std::result::Result<i8, LogicProError> {
        let reply = self.transact(&[0x00, COMMAND_READ_TEMP], 1).await?;
        Ok(reply[0] as i8)
    }

    /// Read the NUL-terminated firmware version string.
    pub async fn get_firmware_version(&mut self) -> std::result::Result<String, LogicProError> {
        let reply = self.transact(&[0x00, COMMAND_READ_FW_VER], 128).await?;
        let end = reply.iter().position(|&b| b == 0).unwrap_or(reply.len());
        Ok(String::from_utf8_lossy(&reply[..end]).into_owned())
    }

    /// Run the I2C crypto authentication sequence and derive the stream cipher seed.
    pub async fn authenticate(&mut self) -> std::result::Result<(), LogicProError> {
        // Wake crypto chip.
        let wake = self.transact(&[0x00, COMMAND_WAKE_I2C], 1).await?;
        if wake[0] != 0x00 {
            return Err(LogicProError::Authentication("wake failed"));
        }
        let wake_read = self.i2c_read(4).await?;
        if wake_read[1] != 0x11 {
            return Err(LogicProError::Authentication("wake read mismatch"));
        }

        let _random = self
            .crypto_command(&[0x03, 0x07, 0x1B, 0x00, 0x00, 0x00, 0x24, 0xCD], 32)
            .await?;
        let mut nonce_req = [0u8; 28];
        nonce_req[..6].copy_from_slice(&[0x03, 0x1B, 0x16, 0x00, 0x00, 0x00]);
        nonce_req[26..28].copy_from_slice(&[0x7D, 0xE0]);
        let (_nonce1, _) = self.crypto_command(&nonce_req, 32).await?;
        let (nonce, _) = self.crypto_command(&nonce_req, 32).await?;
        let (_sig, sig_crc) = self
            .crypto_command(&[0x03, 0x07, 0x41, 0x80, 0x00, 0x00, 0x28, 0x05], 64)
            .await?;

        let mut lfsr = 0u32;
        for (i, byte) in nonce.iter().take(28).enumerate() {
            lfsr ^= (*byte as u32) << (8 * (i % 4));
        }
        let crc0 = sig_crc.first().copied().unwrap_or(0);
        let crc1 = sig_crc.get(1).copied().unwrap_or(0);
        lfsr ^= (crc0 as u32) | ((crc1 as u32) << 8);
        self.cipher.lfsr = lfsr;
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

    /// Cancel in-flight sample transfers.
    pub fn stop_stream(&self) {
        self.ep_data_in.cancel();
    }

    /// Read one raw sample transfer and decode it into 16-channel samples.
    ///
    /// Returns `(raw_bytes, decoded_bytes)`.
    pub async fn read_samples_decoded(
        &self,
        raw: &mut [u8],
        decoded: &mut [u8],
        channels: u16,
    ) -> std::result::Result<(usize, usize), LogicProError> {
        let n = self.read_samples(raw).await.map_err(LogicProError::Usb)?;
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

    async fn reseed(&mut self) -> std::result::Result<(), LogicProError> {
        self.cipher.reset();
        self.transact(&[COMMAND_RESEED, 0x24, 0x4B, 0x35, 0x8E], 0)
            .await?;
        Ok(())
    }

    async fn write_adc(
        &mut self,
        address: u8,
        value: u16,
    ) -> std::result::Result<(), LogicProError> {
        self.write_regs(&[
            (0x03, address),
            (0x04, (value & 0xFF) as u8),
            (0x05, (value >> 8) as u8),
        ])
        .await
    }

    async fn upload_bitstream(
        &mut self,
        bitstream: &[u8],
    ) -> std::result::Result<(), LogicProError> {
        if bitstream.is_empty() {
            return Err(LogicProError::Firmware("empty FPGA bitstream"));
        }
        let init = self.transact(&[0x00, COMMAND_INIT_BITSTREAM], 1).await?;
        if init[0] != 0x00 {
            return Err(LogicProError::Firmware("FPGA bitstream init rejected"));
        }
        for chunk in bitstream.chunks(MAX_BITSTREAM_CHUNK) {
            let mut req = [0u8; 4 + MAX_BITSTREAM_CHUNK];
            req[0] = 0x00;
            req[1] = COMMAND_SEND_BITSTREAM;
            req[2..4].copy_from_slice(&(chunk.len() as u16).to_le_bytes());
            req[4..4 + chunk.len()].copy_from_slice(chunk);
            let reply = self.transact(&req[..4 + chunk.len()], 1).await?;
            if reply[0] != 0x00 {
                return Err(LogicProError::Firmware("FPGA bitstream chunk rejected"));
            }
        }
        self.write_reg(REG_SCRATCH, BITSTREAM_MAGIC).await?;
        if self.read_reg(REG_SCRATCH).await? != BITSTREAM_MAGIC {
            return Err(LogicProError::Firmware("FPGA register readback failed"));
        }
        Ok(())
    }

    async fn i2c_read(&mut self, len: u8) -> std::result::Result<Vec<u8>, LogicProError> {
        let req = [0x00, COMMAND_READ_I2C, I2C_ADDRESS, len, 0];
        let reply = self.transact(&req, usize::from(len) + 1).await?;
        if reply[0] != 0x02 {
            return Err(LogicProError::Authentication("I2C read failed"));
        }
        Ok(reply[1..].to_vec())
    }

    async fn i2c_write(&mut self, data: &[u8]) -> std::result::Result<(), LogicProError> {
        if data.is_empty() || data.len() > 128 {
            return Err(LogicProError::InvalidConfig(
                "I2C write must be 1..=128 bytes",
            ));
        }
        let mut req = [0u8; 5 + 128];
        req[0] = 0x00;
        req[1] = COMMAND_WRITE_I2C;
        req[2] = I2C_ADDRESS;
        req[3] = data.len() as u8;
        req[5..5 + data.len()].copy_from_slice(data);
        let reply = self.transact(&req[..5 + data.len()], 1).await?;
        if reply[0] != 0x02 {
            return Err(LogicProError::Authentication("I2C write failed"));
        }
        Ok(())
    }

    /// Execute a crypto-chip command and return `data_len` result bytes plus the
    /// 2 trailing CRC bytes.
    ///
    /// Per the Logic Pro protocol (and libsigrok), the I2C payload has the
    /// layout `[status/header, data (data_len), crc (2)]`, so the I2C read
    /// requests `3 + data_len` bytes. Short or oversized replies are rejected
    /// rather than silently zero-padded.
    async fn crypto_command(
        &mut self,
        cmd: &[u8],
        data_len: usize,
    ) -> std::result::Result<(Vec<u8>, Vec<u8>), LogicProError> {
        if data_len > 128 - 3 {
            return Err(LogicProError::InvalidConfig(
                "crypto response too large for I2C read",
            ));
        }
        self.i2c_write(cmd).await?;
        if !self.crypto_delay.is_zero() {
            tokio::time::sleep(self.crypto_delay).await;
        }
        let payload_len = data_len + 3;
        let reply = self.i2c_read(payload_len as u8).await?;
        if reply.len() != payload_len {
            return Err(LogicProError::Protocol("unexpected crypto response length"));
        }
        let data = reply[1..1 + data_len].to_vec();
        let crc = reply[1 + data_len..].to_vec();
        Ok((data, crc))
    }

    /// Execute an encrypted command transaction on EP1 and decrypt the response.
    ///
    /// Re-seed requests (`req[0] == 0x20`) have no response; other commands
    /// always read `max(1, response_len)` bytes (the device sends a 1-byte ack
    /// when no payload is expected) and advance the cipher state.
    async fn transact(
        &mut self,
        req: &[u8],
        response_len: usize,
    ) -> std::result::Result<Vec<u8>, LogicProError> {
        if req.len() < 2 || req.len() > MAX_REQ_LEN || response_len > 128 {
            return Err(LogicProError::InvalidConfig(
                "invalid EP1 transaction length",
            ));
        }
        let mut encrypted = vec![0u8; req.len()];
        self.cipher.encrypt(req, &mut encrypted);
        self.ep_cmd_out.write_all(&encrypted, self.timeout).await?;

        if req[0] == COMMAND_RESEED {
            return Ok(Vec::new());
        }
        let len = response_len.max(1);
        let mut reply = vec![0u8; len];
        read_exact_ep(&self.ep_cmd_in, &mut reply, self.timeout).await?;
        self.cipher.decrypt(&mut reply);
        reply.truncate(response_len);
        Ok(reply)
    }
}

fn resolve_endpoints<B: Backend>(
    iface: &Interface<B, iface_state::Claimed>,
) -> std::result::Result<(u8, u8, u8), LogicProError> {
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
    Err(LogicProError::NoEndpoints)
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

/// Decodes the Logic Pro 32-bit-per-channel sample stream into 16-channel
/// 16-bit samples (64 bytes per batch of 32 samples).
///
/// Each batch consists of `active_channels` little-endian `u32` words; bit 31
/// of a word is sample 0, bit 0 is sample 31. Output is little-endian `u16`
/// words with one bit per physical channel (`1 << channel`).
#[derive(Debug, Clone)]
pub struct SampleDecoder {
    channel_mask: u16,
    channel_masks: Vec<u16>,
    pending: Vec<u8>,
}

impl SampleDecoder {
    /// Create a decoder for the given enabled-channel bitmask.
    pub fn new(channel_mask: u16) -> std::result::Result<Self, LogicProError> {
        if channel_mask == 0 {
            return Err(LogicProError::InvalidConfig(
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

    /// Decode raw bytes into `out`, returning the number of bytes written.
    /// Unconsumed raw bytes are buffered across calls.
    pub fn decode(
        &mut self,
        raw: &[u8],
        out: &mut [u8],
    ) -> std::result::Result<usize, LogicProError> {
        let mut combined = std::mem::take(&mut self.pending);
        combined.extend_from_slice(raw);
        let group_len = 4 * self.channel_masks.len();
        let mut offset = 0;
        let mut written = 0;

        while combined.len() - offset >= group_len && written + 64 <= out.len() {
            let mut samples = [0u16; 32];
            for (idx, mask) in self.channel_masks.iter().enumerate() {
                let base = offset + 4 * idx;
                let word = u32::from_le_bytes([
                    combined[base],
                    combined[base + 1],
                    combined[base + 2],
                    combined[base + 3],
                ]);
                for (sample_index, dst) in samples.iter_mut().enumerate() {
                    if (word >> (31 - sample_index)) & 1 != 0 {
                        *dst |= *mask;
                    }
                }
            }
            for value in samples {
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
            ep(0x82, TransferKind::Bulk, Dir::In, 16 * 1024),
        ];
        let dev = simple_device(VID_LOGIC_PRO, PID_LOGIC_PRO_16, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        (backend, id)
    }

    /// Queue encrypted device replies for commands.
    /// `None` = reseed (no reply). `Some(bytes)` = plaintext reply bytes.
    /// For zero-payload commands, pass `Some(vec![0x00])` (1-byte ack) because
    /// the host always reads at least 1 byte.
    fn enqueue_replies(logic: &LogicPro<MockBackend>, specs: &[Option<Vec<u8>>]) {
        let mut cipher = logic.cipher.clone();
        let pipe = logic.ep_cmd_in.mock_pipe();
        for spec in specs {
            cipher.iterate(); // host encrypts request
            if let Some(plain) = spec {
                let mut enc = plain.clone();
                if enc.is_empty() {
                    enc.push(0x00);
                }
                for (i, b) in enc.iter_mut().enumerate() {
                    *b ^= (cipher.lfsr >> ((i % 4) * 8)) as u8;
                }
                cipher.iterate(); // host decrypts response
                for chunk in enc.chunks(64) {
                    pipe.push(chunk.to_vec());
                }
            }
        }
    }

    #[test]
    fn cipher_roundtrip() {
        let mut host = Cipher::default();
        let mut device = Cipher::default();
        let plain = [0x00u8, 0x80, 0x81, 0x40, 0x11, 0x22, 0x33, 0x44];
        let mut enc = [0u8; 8];
        host.encrypt(&plain, &mut enc);
        let mut dec = enc;
        dec[0] = (enc[0] ^ (device.lfsr as u8)) & !0x28 | (plain[0] & 0x28);
        for (i, byte) in dec.iter_mut().enumerate().skip(1) {
            *byte ^= (device.lfsr >> ((i % 4) * 8)) as u8;
        }
        assert_eq!(dec, plain);
        device.iterate();
        assert_eq!(host.state(), device.state());

        let plain_reply = [0xAAu8, 0x55, 0x01, 0x02];
        let mut enc_reply = plain_reply;
        for (i, b) in enc_reply.iter_mut().enumerate() {
            *b ^= (device.lfsr >> ((i % 4) * 8)) as u8;
        }
        device.iterate();
        host.decrypt(&mut enc_reply);
        assert_eq!(enc_reply, plain_reply);
        assert_eq!(host.state(), device.state());
    }

    #[test]
    fn decoder_two_channels() {
        let mut decoder = SampleDecoder::new(0x0003).unwrap();
        let mut raw = [0u8; 8];
        raw[0..4].copy_from_slice(&0x8000_0000u32.to_le_bytes());
        raw[4..8].copy_from_slice(&0x0000_0001u32.to_le_bytes());
        let mut out = [0u8; 64];
        let n = decoder.decode(&raw, &mut out).unwrap();
        assert_eq!(n, 64);
        assert_eq!(u16::from_le_bytes([out[0], out[1]]), 0x0001);
        assert_eq!(u16::from_le_bytes([out[62], out[63]]), 0x0002);
    }

    #[test]
    fn decoder_handles_chunking() {
        let mut decoder = SampleDecoder::new(0x0001).unwrap();
        let raw = 0x8000_0000u32.to_le_bytes();
        let mut out = [0u8; 64];
        assert_eq!(decoder.decode(&raw[..3], &mut out).unwrap(), 0);
        assert_eq!(decoder.decode(&raw[3..], &mut out).unwrap(), 64);
        assert_eq!(u16::from_le_bytes([out[0], out[1]]), 0x0001);
    }

    fn init_specs() -> Vec<Option<Vec<u8>>> {
        let ack = || Some(vec![0x00]);
        let mut specs = vec![None]; // reseed
        let mut fw = b"Logic Pro 16 v1.0".to_vec();
        fw.resize(128, 0);
        specs.push(Some(fw)); // fw version
        specs.push(Some((1..=8).collect())); // EEPROM serial
        specs.push(Some(vec![BITSTREAM_MAGIC])); // scratch reg
        specs.extend((0..2).map(|_| ack())); // ADC reset
        specs.extend((0..11).map(|_| ack())); // write_adc
        specs.push(ack()); // write_reg 0x15
        specs.extend((0..6).map(|_| ack())); // resets
        specs.extend(std::iter::repeat_n(Some(vec![0u8]), 8)); // dummy regs
        specs.push(Some((0..16).collect())); // EEPROM magic
        specs.extend((0..16).map(|_| ack())); // write magic bytes
        specs.push(Some(vec![25])); // temperature
        specs
    }

    #[tokio::test]
    async fn initialize_prepare_and_capture() {
        let (backend, id) = build_device();
        let host = Host::from_backend(backend);
        let mut logic = LogicPro::open_id(&host, &id).await.unwrap();
        logic.set_crypto_delay(Duration::ZERO);

        enqueue_replies(&logic, &init_specs());
        logic.initialize(None).await.unwrap();
        assert_eq!(logic.firmware_version(), Some("Logic Pro 16 v1.0"));
        assert_eq!(logic.serial(), [1, 2, 3, 4, 5, 6, 7, 8]);

        let ack = || Some(vec![0x00]);
        let mut prepare_specs = vec![
            Some(vec![0x00]),                         // wake_i2c
            Some(vec![0x02, 0x00, 0x11, 0x00, 0x00]), // wake i2c_read(4)
        ];
        // crypto_random
        prepare_specs.push(Some(vec![0x02]));
        prepare_specs.push(Some({
            let mut v = vec![0x02, 0x00];
            v.extend(std::iter::repeat_n(0xABu8, 32));
            v.extend([0x12, 0x34]);
            v
        }));
        // crypto_nonce x2
        for _ in 0..2 {
            prepare_specs.push(Some(vec![0x02]));
            prepare_specs.push(Some({
                let mut v = vec![0x02, 0x00];
                v.extend(0u8..32);
                v.extend([0x55, 0x66]);
                v
            }));
        }
        // crypto_sign
        prepare_specs.push(Some(vec![0x02]));
        prepare_specs.push(Some({
            let mut v = vec![0x02, 0x00];
            v.extend(std::iter::repeat_n(0xCDu8, 64));
            v.extend([0x7D, 0xE0]);
            v
        }));
        // prepare register writes + start capture command
        prepare_specs.push(ack()); // write_reg 0x15 0x03
        prepare_specs.push(ack()); // write_regs unknown
        prepare_specs.push(ack()); // write_regs config
        prepare_specs.push(Some(vec![0x00, 0x00])); // start capture transact

        enqueue_replies(&logic, &prepare_specs);
        logic
            .prepare(LogicProConfig {
                sample_rate_hz: 10_000_000,
                channels: 0x0003,
            })
            .await
            .unwrap();
        assert_eq!(logic.config().unwrap().channels, 0x0003);
        // LFSR is seeded from nonce bytes and signature CRC during authenticate().
        assert_ne!(logic.cipher_state(), 0);

        enqueue_replies(
            &logic,
            &[
                ack(),                  // start: write_reg 0x00 0x01
                ack(),                  // stop: write_reg 0x00 0x00
                Some(vec![0x00, 0x00]), // stop capture transact
                Some(vec![0x20]),       // status reg
            ],
        );
        logic.start().await.unwrap();
        logic.stop().await.unwrap();

        let writes = logic.ep_cmd_out.mock_pipe().writes();
        assert_eq!(writes[0], [COMMAND_RESEED, 0x24, 0x4B, 0x35, 0x8E]);

        logic
            .ep_data_in
            .mock_pipe()
            .push(vec![0x80, 0, 0, 0, 0, 0, 0, 1]);
        let mut buf = [0u8; 8];
        assert_eq!(logic.read_samples(&mut buf).await.unwrap(), 8);
        assert_eq!(buf, [0x80, 0, 0, 0, 0, 0, 0, 1]);
    }
    #[tokio::test]
    async fn bitstream_required_error() {
        let (backend, id) = build_device();
        let host = Host::from_backend(backend);
        let mut logic = LogicPro::open_id(&host, &id).await.unwrap();
        let mut specs = init_specs();
        // override scratch register response (4th command: index 3 in specs) to "not programmed"
        specs[3] = Some(vec![0x00]);
        // only enqueue up to and including scratch read
        enqueue_replies(&logic, &specs[..4]);
        let err = logic.initialize(None).await.unwrap_err();
        assert!(matches!(err, LogicProError::BitstreamRequired));
    }

    #[tokio::test]
    async fn fx3_firmware_loader() {
        let endpoints = vec![ep(0x01, TransferKind::Bulk, Dir::Out, 64)];
        let dev = simple_device(VID_LOGIC_PRO, PID_LOGIC_PRO_16, endpoints);
        let backend = MockBackend::new();
        let id = backend.add_device(dev);
        let host = Host::from_backend(backend);

        let mut fw = Vec::new();
        fw.extend_from_slice(&3u16.to_le_bytes());
        fw.extend_from_slice(&0u32.to_le_bytes());
        fw.push(0);
        fw.extend_from_slice(&[0xAA, 0xBB, 0xCC]);
        fw.extend_from_slice(&0u16.to_le_bytes());
        fw.extend_from_slice(&3u32.to_le_bytes());
        fw.push(1);
        upload_fx3_firmware(&host, &id, &fw).await.unwrap();

        let bad = fw[..12].to_vec();
        assert!(matches!(
            upload_fx3_firmware(&host, &id, &bad).await,
            Err(LogicProError::Firmware(_))
        ));
    }

    #[test]
    fn supported_rates() {
        assert!(SUPPORTED_SAMPLE_RATES_HZ.contains(&10_000_000));
        assert!(!SUPPORTED_SAMPLE_RATES_HZ.contains(&24_000_000));
    }
}
