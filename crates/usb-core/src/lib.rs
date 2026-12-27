//! Async, cross-platform, typestate-driven USB core.
//!
//! The public API is backend-agnostic. Enable a backend feature to use it:
//! `backend-nusb` (pure Rust, async, primary production backend) or
//! `backend-rusb` (legacy libusb compatibility backend via `rusb`).
//! The default features only enable Tokio runtime support and no backend.
//!
//! # Design
//! - **Typestate**: device/interface/endpoint states are encoded in types.
//! - **Typed endpoints**: direction and transfer type are type parameters, so
//!   invalid transfers (e.g. write to an IN bulk endpoint) do not compile.
//! - **Async**: transfer futures are cancel-safe at the API boundary; dropping a
//!   future requests backend cancellation.
//! - **No panics**: library code returns [`Result`] for expected failure paths.
//!
//! # Unsafe code
//! The core crate denies `unsafe_code` everywhere except the isolated
//! `rusb_backend` module, which needs it to bridge `libusb`'s C event loop.

#![deny(unsafe_code)]
#![deny(missing_docs)]
#![deny(rustdoc::broken_intra_doc_links)]

/// Backend traits and cancellation contract.
pub mod backend;
/// Typed control-request builder and standard helpers.
pub mod control;
/// USB descriptor snapshot types.
pub mod descriptors;
/// Device handle and typestate transitions.
pub mod device;
/// Typed endpoints and transfer primitives.
pub mod endpoint;
/// Error types.
pub mod error;
/// Hotplug events and filters.
pub mod hotplug;
/// Interface handle and claim typestate.
pub mod interface;
/// Isochronous buffer layout and packet status.
pub mod iso;
#[cfg(any(test, feature = "test-util"))]
/// Mock backend for tests.
pub mod mock;
#[cfg(feature = "backend-nusb")]
/// Pure-Rust `nusb` backend adapter.
pub mod nusb_backend;
#[cfg(feature = "backend-rusb")]
/// libusb/rusb backend adapter.
pub mod rusb_backend;

pub use backend::BackendCapabilities;
pub use control::{
    ControlPipe, ControlRequest, Direction as ControlDirection, Recipient, RequestType,
};
pub use descriptors::{
    ConfigDescriptor, DeviceDescriptor, EndpointDescriptor, InterfaceDescriptor,
};
pub use device::{DeviceId, DeviceInfo, Speed, UsbDevice};
pub use endpoint::{
    Bulk, Endpoint, EndpointAddr, In, Interrupt, IsoInCompletion, IsoInStream, IsoInStreamConfig,
    IsoOutCompletion, IsoOutStreamConfig, Isochronous, Out,
};
pub use error::{Result, UsbError};
pub use hotplug::{DeviceFilter, HotplugEvent};
pub use interface::Interface;
pub use iso::{IsoInBuffer, IsoMissedPolicy, IsoOutBuffer, IsoPacket, IsoPacketStatus};

/// Host entry point parameterized by a backend.
///
/// With the `backend-nusb` feature enabled, use `Host::new()`. Otherwise build
/// a host from any backend with [`Host::from_backend`].
pub struct Host<B: backend::Backend> {
    backend: B,
}

impl<B: backend::Backend> Host<B> {
    /// Wrap a backend instance.
    pub fn from_backend(backend: B) -> Self {
        Self { backend }
    }

    /// Backend capability flags.
    pub fn capabilities(&self) -> backend::BackendCapabilities {
        self.backend.capabilities()
    }

    /// Enumerate currently connected devices.
    pub async fn enumerate(&self) -> Result<Vec<DeviceInfo>> {
        self.backend.enumerate().await
    }

    /// Open the first device matching a filter.
    pub async fn open(&self, filter: &DeviceFilter) -> Result<UsbDevice<B, device::state::Open>> {
        let info = self
            .enumerate()
            .await?
            .into_iter()
            .find(|d| filter.matches(d))
            .ok_or(UsbError::NotFound("no device matching filter"))?;
        self.open_id(&info.id).await
    }

    /// Open a device by its stable-ish runtime id.
    pub async fn open_id(&self, id: &DeviceId) -> Result<UsbDevice<B, device::state::Open>> {
        let handle = self.backend.open(id).await?;
        Ok(UsbDevice::from_handle(handle))
    }

    /// Subscribe to hotplug events.
    pub fn watch(&self, filters: Vec<DeviceFilter>) -> Result<B::Hotplug> {
        self.backend.watch(filters)
    }
}

#[cfg(feature = "backend-nusb")]
impl Host<nusb_backend::NusbBackend> {
    /// Create a host using the pure-Rust `nusb` backend.
    ///
    /// Requires the `backend-nusb` feature.
    pub fn new() -> Result<Self> {
        Ok(Self::from_backend(nusb_backend::NusbBackend::new()?))
    }
}
