use serde::{Deserialize, Serialize};

/// USB device speed as reported by the backend/OS.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Speed {
    /// Low speed (1.5 Mbit/s).
    Low,
    /// Full speed (12 Mbit/s).
    Full,
    /// High speed (480 Mbit/s).
    High,
    /// SuperSpeed (5 Gbit/s).
    Super,
    /// SuperSpeed+.
    SuperPlus,
    /// Unknown or not reported.
    Unknown,
}

/// A device descriptor snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceDescriptor {
    /// USB-IF vendor id.
    pub id_vendor: u16,
    /// USB-IF product id.
    pub id_product: u16,
    /// Device release number (bcdDevice).
    pub bcd_device: u16,
    /// Device class.
    pub device_class: u8,
    /// Device subclass.
    pub device_subclass: u8,
    /// Device protocol.
    pub device_protocol: u8,
    /// Max packet size for EP0.
    pub max_packet_size0: u8,
    /// Number of configurations.
    pub num_configurations: u8,
}

/// A configuration descriptor snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConfigDescriptor {
    /// Configuration value used by SET_CONFIGURATION.
    pub configuration_value: u8,
    /// Configuration attributes bitmap.
    pub attributes: u8,
    /// Max power in milliamps (decoded).
    pub max_power_ma: u16,
    /// Interfaces in this configuration.
    pub interfaces: Vec<InterfaceDescriptor>,
}

/// An interface descriptor snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct InterfaceDescriptor {
    /// Interface number.
    pub number: u8,
    /// Alternate setting.
    pub alt_setting: u8,
    /// USB class.
    pub class: u8,
    /// USB subclass.
    pub subclass: u8,
    /// USB protocol.
    pub protocol: u8,
    /// Endpoints belonging to this interface/alt setting.
    pub endpoints: Vec<EndpointDescriptor>,
}

/// Transfer type from an endpoint descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TransferKind {
    /// Control.
    Control,
    /// Isochronous.
    Isochronous,
    /// Bulk.
    Bulk,
    /// Interrupt.
    Interrupt,
}

/// Endpoint direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Dir {
    /// Host to device.
    Out,
    /// Device to host.
    In,
}

/// An endpoint descriptor snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct EndpointDescriptor {
    /// Endpoint address (includes direction bit).
    pub address: u8,
    /// Transfer kind.
    pub kind: TransferKind,
    /// Direction.
    pub direction: Dir,
    /// Maximum packet size.
    pub max_packet_size: u16,
    /// Polling interval (raw bInterval).
    pub interval: u8,
}

impl EndpointDescriptor {
    /// Returns true if this descriptor matches the requested type/direction/address.
    pub fn matches(&self, addr: u8, kind: TransferKind, dir: Dir) -> bool {
        self.address == addr && self.kind == kind && self.direction == dir
    }
}
