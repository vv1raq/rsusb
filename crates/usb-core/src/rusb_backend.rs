//! `rusb` (libusb) backend skeleton.
//!
//! This backend is intended for environments where nusb is not available.
//! Because libusb is largely synchronous, transfers are executed on a blocking
//! pool and completed through oneshot channels. Cancellation uses
//! `libusb_cancel_transfer` on the native transfer pointer.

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

/// libusb-based backend.
#[derive(Debug, Clone)]
pub struct RusbBackend;

impl RusbBackend {
    /// Create the backend.
    pub fn new() -> Result<Self> {
        Ok(Self)
    }
}

impl Backend for RusbBackend {
    type Device = RusbDeviceHandle;
    type Hotplug = RusbHotplugWatch;
    async fn enumerate(&self) -> Result<Vec<DeviceInfo>> {
        Err(UsbError::Unsupported("rusb backend skeleton"))
    }
    async fn open(&self, _id: &DeviceId) -> Result<Self::Device> {
        Err(UsbError::Unsupported("rusb backend skeleton"))
    }
    fn watch(&self, _filters: Vec<DeviceFilter>) -> Result<Self::Hotplug> {
        Err(UsbError::Unsupported("rusb backend skeleton"))
    }
}

/// rusb device handle skeleton.
#[derive(Clone, Debug)]
pub struct RusbDeviceHandle;
impl DeviceHandle for RusbDeviceHandle {
    type Backend = RusbBackend;
    type Interface = RusbInterfaceHandle;
    fn id(&self) -> &DeviceId {
        unimplemented!("rusb skeleton")
    }
    fn device_descriptor(&self) -> &DeviceDescriptor {
        unimplemented!("rusb skeleton")
    }
    fn info(&self) -> &DeviceInfo {
        unimplemented!("rusb skeleton")
    }
    async fn active_configuration(&self) -> Result<u8> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    async fn set_configuration(&self, _configuration: u8) -> Result<()> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    async fn claim_interface(&self, _interface: u8, _alt_setting: u8) -> Result<Self::Interface> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    async fn control_in(&self, _setup: ControlSetup, _timeout: Duration) -> Result<Vec<u8>> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    async fn control_out(
        &self,
        _setup: ControlSetup,
        _data: &[u8],
        _timeout: Duration,
    ) -> Result<usize> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
}

/// rusb interface handle skeleton.
#[derive(Debug)]
pub struct RusbInterfaceHandle;
impl InterfaceHandle for RusbInterfaceHandle {
    type Backend = RusbBackend;
    type BulkIn = RusbBulkIn;
    type BulkOut = RusbBulkOut;
    type InterruptIn = RusbInterruptIn;
    type InterruptOut = RusbInterruptOut;
    fn number(&self) -> u8 {
        0
    }
    fn alt_setting(&self) -> u8 {
        0
    }
    fn bulk_in(&self, _address: u8, _max_packet: u16) -> Result<Self::BulkIn> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    fn bulk_out(&self, _address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    fn interrupt_in(&self, _address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    fn interrupt_out(&self, _address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    async fn clear_halt(&self, _address: u8) -> Result<()> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    async fn set_alt_setting(&self, _alt: u8) -> Result<()> {
        Err(UsbError::Unsupported("rusb skeleton"))
    }
    fn release(&self) {}
}

macro_rules! stub_pipe {
    ($name:ident, $trait:ident) => {
        /// rusb pipe skeleton.
        #[derive(Debug)]
        pub struct $name;
        impl $trait for $name {
            type Cancel = crate::backend::NoopCancel;
            async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
                (buf, Err(UsbError::Unsupported("rusb skeleton")))
            }
            fn cancel_all(&self) {}
        }
    };
}
stub_pipe!(RusbBulkIn, BulkInPipe);
stub_pipe!(RusbBulkOut, BulkOutPipe);
stub_pipe!(RusbInterruptIn, InterruptInPipe);
stub_pipe!(RusbInterruptOut, InterruptOutPipe);

/// rusb hotplug watch skeleton.
#[derive(Debug)]
pub struct RusbHotplugWatch;
impl HotplugWatch for RusbHotplugWatch {
    async fn next(&mut self) -> Option<HotplugEvent> {
        None
    }
}

