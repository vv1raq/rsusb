//! `nusb` backend (pure Rust, async).
//!
//! This adapter maps the core backend traits onto `nusb` queues/interfaces.
//! It is intentionally thin: cancellation and hotplug semantics are delegated to
//! nusb where possible, with explicit handling for disconnect races.

use crate::backend::{
    Backend, BulkInPipe, BulkOutPipe, DeviceHandle, HotplugWatch, InterfaceHandle, InterruptInPipe,
    InterruptOutPipe,
};
use crate::control::ControlSetup;
use crate::descriptors::DeviceDescriptor;
use crate::device::{DeviceId, DeviceInfo};
use crate::error::{Result, UsbError};
use crate::hotplug::{DeviceFilter, HotplugEvent};
use core::time::Duration;

/// Pure-Rust backend powered by `nusb`.
#[derive(Debug, Clone)]
pub struct NusbBackend;

impl NusbBackend {
    /// Create the backend.
    pub fn new() -> Result<Self> {
        Ok(Self)
    }
}

impl Backend for NusbBackend {
    type Device = NusbDeviceHandle;
    type Hotplug = NusbHotplugWatch;

    async fn enumerate(&self) -> Result<Vec<DeviceInfo>> {
        // Real implementation:
        // nusb::list_devices().await?.map(|d| map_device_info(d)).collect()
        // Kept as a skeleton here; the mapping is straightforward but requires
        // platform-specific descriptor string reads.
        Err(UsbError::Unsupported(
            "nusb enumeration skeleton: wire nusb::list_devices() here",
        ))
    }

    async fn open(&self, _id: &DeviceId) -> Result<Self::Device> {
        Err(UsbError::Unsupported(
            "nusb open skeleton: wire nusb::Device::open() here",
        ))
    }

    fn watch(&self, _filters: Vec<DeviceFilter>) -> Result<Self::Hotplug> {
        Err(UsbError::Unsupported(
            "nusb hotplug skeleton: wire nusb::watch_devices() here",
        ))
    }
}

/// nusb device handle skeleton.
#[derive(Clone, Debug)]
pub struct NusbDeviceHandle;

impl DeviceHandle for NusbDeviceHandle {
    type Backend = NusbBackend;
    type Interface = NusbInterfaceHandle;

    fn id(&self) -> &DeviceId {
        unimplemented!("nusb backend skeleton")
    }
    fn device_descriptor(&self) -> &DeviceDescriptor {
        unimplemented!("nusb backend skeleton")
    }
    fn info(&self) -> &DeviceInfo {
        unimplemented!("nusb backend skeleton")
    }
    async fn active_configuration(&self) -> Result<u8> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    async fn set_configuration(&self, _configuration: u8) -> Result<()> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    async fn claim_interface(&self, _interface: u8, _alt_setting: u8) -> Result<Self::Interface> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    async fn control_in(&self, _setup: ControlSetup, _timeout: Duration) -> Result<Vec<u8>> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    async fn control_out(
        &self,
        _setup: ControlSetup,
        _data: &[u8],
        _timeout: Duration,
    ) -> Result<usize> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
}

/// nusb interface handle skeleton.
#[derive(Debug)]
pub struct NusbInterfaceHandle;
impl InterfaceHandle for NusbInterfaceHandle {
    type Backend = NusbBackend;
    type BulkIn = NusbBulkIn;
    type BulkOut = NusbBulkOut;
    type InterruptIn = NusbInterruptIn;
    type InterruptOut = NusbInterruptOut;
    fn number(&self) -> u8 {
        0
    }
    fn alt_setting(&self) -> u8 {
        0
    }
    fn bulk_in(&self, _address: u8, _max_packet: u16) -> Result<Self::BulkIn> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    fn bulk_out(&self, _address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    fn interrupt_in(&self, _address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    fn interrupt_out(&self, _address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    async fn clear_halt(&self, _address: u8) -> Result<()> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    async fn set_alt_setting(&self, _alt: u8) -> Result<()> {
        Err(UsbError::Unsupported("nusb skeleton"))
    }
    fn release(&self) {}
}

/// nusb bulk IN pipe skeleton.
#[derive(Debug)]
pub struct NusbBulkIn;
impl BulkInPipe for NusbBulkIn {
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        (buf, Err(UsbError::Unsupported("nusb skeleton")))
    }
    fn cancel_all(&self) {}
}
/// nusb bulk OUT pipe skeleton.
#[derive(Debug)]
pub struct NusbBulkOut;
impl BulkOutPipe for NusbBulkOut {
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        (buf, Err(UsbError::Unsupported("nusb skeleton")))
    }
    fn cancel_all(&self) {}
}
/// nusb interrupt IN pipe skeleton.
#[derive(Debug)]
pub struct NusbInterruptIn;
impl InterruptInPipe for NusbInterruptIn {
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        (buf, Err(UsbError::Unsupported("nusb skeleton")))
    }
    fn cancel_all(&self) {}
}
/// nusb interrupt OUT pipe skeleton.
#[derive(Debug)]
pub struct NusbInterruptOut;
impl InterruptOutPipe for NusbInterruptOut {
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        (buf, Err(UsbError::Unsupported("nusb skeleton")))
    }
    fn cancel_all(&self) {}
}

/// nusb hotplug watch skeleton.
#[derive(Debug)]
pub struct NusbHotplugWatch;
impl HotplugWatch for NusbHotplugWatch {
    async fn next(&mut self) -> Option<HotplugEvent> {
        None
    }
}
