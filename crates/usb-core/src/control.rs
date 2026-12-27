use crate::backend::{Backend, DeviceHandle};
use crate::error::{Result, UsbError};
use core::marker::PhantomData;
use core::time::Duration;

/// Control transfer direction marker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Host to device.
    Out,
    /// Device to host.
    In,
}

/// bmRequestType.type field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RequestType {
    /// Standard USB request.
    Standard,
    /// Class-specific request.
    Class,
    /// Vendor-specific request.
    Vendor,
}

/// bmRequestType.recipient field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recipient {
    /// Device recipient.
    Device,
    /// Interface recipient.
    Interface,
    /// Endpoint recipient.
    Endpoint,
    /// Other recipient.
    Other,
}

/// Raw 8-byte setup packet fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlSetup {
    /// bmRequestType.
    pub request_type: u8,
    /// bRequest.
    pub request: u8,
    /// wValue.
    pub value: u16,
    /// wIndex.
    pub index: u16,
    /// wLength.
    pub length: u16,
}

fn bm_request_type(dir: Direction, ty: RequestType, recipient: Recipient) -> u8 {
    let dir_bits = match dir {
        Direction::Out => 0x00,
        Direction::In => 0x80,
    };
    let type_bits = match ty {
        RequestType::Standard => 0x00,
        RequestType::Class => 0x20,
        RequestType::Vendor => 0x40,
    };
    let recip_bits = match recipient {
        Recipient::Device => 0x00,
        Recipient::Interface => 0x01,
        Recipient::Endpoint => 0x02,
        Recipient::Other => 0x03,
    };
    dir_bits | type_bits | recip_bits
}

/// A typed control request.
///
/// The direction is encoded in the type parameter, so [`ControlPipe::in_transfer`]
/// only accepts `ControlRequest<In>` and [`ControlPipe::out_transfer`] only accepts
/// `ControlRequest<Out>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlRequest<D> {
    setup: ControlSetup,
    _dir: PhantomData<D>,
}

/// Marker for IN control requests.
pub enum In {}
/// Marker for OUT control requests.
pub enum Out {}

impl ControlRequest<Out> {
    /// Create a host-to-device control request.
    pub fn to_device(ty: RequestType, recipient: Recipient, request: u8) -> Self {
        Self::new(ty, recipient, request)
    }

    /// Create a new OUT control request.
    pub fn new(ty: RequestType, recipient: Recipient, request: u8) -> Self {
        Self {
            setup: ControlSetup {
                request_type: bm_request_type(Direction::Out, ty, recipient),
                request,
                value: 0,
                index: 0,
                length: 0,
            },
            _dir: PhantomData,
        }
    }

    /// Set wValue.
    pub fn value(mut self, value: u16) -> Self {
        self.setup.value = value;
        self
    }

    /// Set wIndex.
    pub fn index(mut self, index: u16) -> Self {
        self.setup.index = index;
        self
    }

    /// Build the raw setup packet. `length` is set by the pipe from the data slice.
    pub fn build(self) -> ControlSetup {
        self.setup
    }
}

impl ControlRequest<In> {
    /// Create a device-to-host control request.
    pub fn to_host(ty: RequestType, recipient: Recipient, request: u8) -> Self {
        Self::new(ty, recipient, request)
    }

    /// Create a new IN control request.
    pub fn new(ty: RequestType, recipient: Recipient, request: u8) -> Self {
        Self {
            setup: ControlSetup {
                request_type: bm_request_type(Direction::In, ty, recipient),
                request,
                value: 0,
                index: 0,
                length: 0,
            },
            _dir: PhantomData,
        }
    }

    /// Set wValue.
    pub fn value(mut self, value: u16) -> Self {
        self.setup.value = value;
        self
    }

    /// Set wIndex.
    pub fn index(mut self, index: u16) -> Self {
        self.setup.index = index;
        self
    }

    /// Set wLength (number of bytes to read).
    pub fn length(mut self, length: u16) -> Self {
        self.setup.length = length;
        self
    }

    /// Build the raw setup packet.
    pub fn build(self) -> ControlSetup {
        self.setup
    }
}

/// Standard USB control-request helpers.
pub mod standard {
    use super::{ControlRequest, In, Out, Recipient, RequestType};

    /// `GET_DESCRIPTOR` (device-to-host, standard, device).
    pub fn get_descriptor(
        desc_type: u8,
        desc_index: u8,
        lang_id: u16,
        length: u16,
    ) -> ControlRequest<In> {
        ControlRequest::<In>::new(RequestType::Standard, Recipient::Device, 0x06)
            .value(u16::from(desc_type) << 8 | u16::from(desc_index))
            .index(lang_id)
            .length(length)
    }

    /// `SET_CONFIGURATION`.
    pub fn set_configuration(config: u8) -> ControlRequest<Out> {
        ControlRequest::<Out>::new(RequestType::Standard, Recipient::Device, 0x09)
            .value(u16::from(config))
    }

    /// `GET_CONFIGURATION`.
    pub fn get_configuration() -> ControlRequest<In> {
        ControlRequest::<In>::new(RequestType::Standard, Recipient::Device, 0x08).length(1)
    }

    /// `SET_FEATURE`.
    pub fn set_feature(recipient: Recipient, feature: u16, index: u16) -> ControlRequest<Out> {
        ControlRequest::<Out>::new(RequestType::Standard, recipient, 0x03)
            .value(feature)
            .index(index)
    }

    /// `CLEAR_FEATURE`.
    pub fn clear_feature(recipient: Recipient, feature: u16, index: u16) -> ControlRequest<Out> {
        ControlRequest::<Out>::new(RequestType::Standard, recipient, 0x01)
            .value(feature)
            .index(index)
    }

    /// `GET_STATUS`.
    pub fn get_status(recipient: Recipient, index: u16) -> ControlRequest<In> {
        ControlRequest::<In>::new(RequestType::Standard, recipient, 0x00)
            .index(index)
            .length(2)
    }

    /// `SET_INTERFACE` (alt setting).
    pub fn set_interface(interface: u8, alt_setting: u8) -> ControlRequest<Out> {
        ControlRequest::<Out>::new(RequestType::Standard, Recipient::Interface, 0x0B)
            .value(u16::from(alt_setting))
            .index(u16::from(interface))
    }
}

/// EP0 control pipe bound to an open device handle.
pub struct ControlPipe<'d, B: Backend> {
    dev: &'d B::Device,
    timeout: Duration,
}

impl<'d, B: Backend> ControlPipe<'d, B> {
    pub(crate) fn new(dev: &'d B::Device, timeout: Duration) -> Self {
        Self { dev, timeout }
    }

    /// Set the default timeout for transfers on this pipe.
    pub fn timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Execute a typed IN control transfer.
    pub async fn in_transfer(&self, req: ControlRequest<In>) -> Result<Vec<u8>> {
        self.dev.control_in(req.build(), self.timeout).await
    }

    /// Execute a typed OUT control transfer.
    ///
    /// Returns [`UsbError::Buffer`] when `data` is longer than the 16-bit
    /// `wLength` field can represent.
    pub async fn out_transfer(&self, req: ControlRequest<Out>, data: &[u8]) -> Result<usize> {
        let length = u16::try_from(data.len())
            .map_err(|_| UsbError::Buffer("control OUT data exceeds 65535 bytes"))?;
        let mut setup = req.build();
        setup.length = length;
        self.dev.control_out(setup, data, self.timeout).await
    }
}
