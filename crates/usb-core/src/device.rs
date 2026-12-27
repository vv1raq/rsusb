use crate::backend::{Backend, DeviceHandle};
use crate::control::ControlPipe;
use crate::descriptors::{ConfigDescriptor, DeviceDescriptor};
use crate::error::{Result, UsbError};
use crate::interface::{self, Interface};

use serde::{Deserialize, Serialize};
use smallvec::SmallVec;
use std::sync::Arc;
use std::time::Duration;

/// Typestate markers for [`UsbDevice`].
pub mod state {
    /// Device is open but no configuration has been selected by this API.
    #[derive(Debug)]
    pub struct Open;
    /// Device has an active configuration selected.
    #[derive(Debug)]
    pub struct Active {
        pub(crate) configuration: u8,
    }
}

/// Stable-ish runtime device identifier.
///
/// Not guaranteed to survive replug on all platforms; use VID/PID/serial for
/// durable identity.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct DeviceId {
    /// Backend-specific bus number.
    pub bus: u8,
    /// Backend-specific address.
    pub address: u8,
    /// Physical port path when available.
    pub port_path: SmallVec<[u8; 8]>,
    /// Backend-assigned stable key (e.g. devnode/registry path hash).
    pub backend_key: u64,
}

/// USB speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Speed {
    /// Low speed.
    Low,
    /// Full speed.
    Full,
    /// High speed.
    High,
    /// SuperSpeed.
    Super,
    /// SuperSpeed+.
    SuperPlus,
    /// Unknown.
    Unknown,
}

/// Device information snapshot used for enumeration and hotplug.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceInfo {
    /// Runtime id.
    pub id: DeviceId,
    /// Vendor id.
    pub vid: u16,
    /// Product id.
    pub pid: u16,
    /// Device speed.
    pub speed: Speed,
    /// Manufacturer string, if available.
    pub manufacturer: Option<String>,
    /// Product string, if available.
    pub product: Option<String>,
    /// Serial string, if available.
    pub serial: Option<String>,
    /// USB device class.
    pub class: u8,
    /// Configuration descriptors.
    pub configs: Vec<ConfigDescriptor>,
}

/// An open USB device with typestate-tracked configuration state.
pub struct UsbDevice<B: Backend, S = state::Open> {
    handle: Arc<B::Device>,
    state: S,
}

impl<B: Backend> UsbDevice<B, state::Open> {
    pub(crate) fn from_handle(handle: B::Device) -> Self {
        Self {
            handle: Arc::new(handle),
            state: state::Open,
        }
    }

    /// Device info snapshot.
    pub fn info(&self) -> &DeviceInfo {
        self.handle.info()
    }

    /// Device descriptor.
    pub fn descriptor(&self) -> &DeviceDescriptor {
        self.handle.device_descriptor()
    }

    /// Read the active configuration from the OS/backend.
    pub async fn active_configuration(&self) -> Result<u8> {
        self.handle.active_configuration().await
    }

    /// Select a configuration and transition to [`state::Active`].
    pub async fn configure(self, configuration: u8) -> Result<UsbDevice<B, state::Active>> {
        let exists = self
            .info()
            .configs
            .iter()
            .any(|c| c.configuration_value == configuration);
        if !exists {
            return Err(UsbError::NoConfiguration(configuration));
        }
        self.handle.set_configuration(configuration).await?;
        Ok(UsbDevice {
            handle: self.handle,
            state: state::Active { configuration },
        })
    }

    /// Select the single configuration, or the first one if only one exists.
    pub async fn into_active(self) -> Result<UsbDevice<B, state::Active>> {
        let config = match self.info().configs.as_slice() {
            [only] => only.configuration_value,
            [] => return Err(UsbError::Descriptor("device has no configurations")),
            many => many
                .iter()
                .find(|c| c.configuration_value == 1)
                .or_else(|| many.first())
                .map(|c| c.configuration_value)
                .ok_or(UsbError::Descriptor("no selectable configuration"))?,
        };
        self.configure(config).await
    }

    /// EP0 control pipe. Available before interface claim.
    pub fn control(&self) -> ControlPipe<'_, B> {
        ControlPipe::new(self.handle.as_ref(), Duration::from_secs(1))
    }

    /// Reset the device.
    ///
    /// This is backend/platform-dependent and may invalidate the current handle.
    pub async fn reset(&self) -> Result<()> {
        self.handle.reset_device().await
    }
}

impl<B: Backend> UsbDevice<B, state::Active> {
    /// Active configuration value.
    pub fn configuration(&self) -> u8 {
        self.state.configuration
    }

    /// Active configuration descriptor, if present in the cached snapshot.
    pub fn active_config_descriptor(&self) -> Result<&ConfigDescriptor> {
        self.info()
            .configs
            .iter()
            .find(|c| c.configuration_value == self.state.configuration)
            .ok_or(UsbError::NoConfiguration(self.state.configuration))
    }

    /// Device info snapshot.
    pub fn info(&self) -> &DeviceInfo {
        self.handle.info()
    }

    /// Device descriptor.
    pub fn descriptor(&self) -> &DeviceDescriptor {
        self.handle.device_descriptor()
    }

    /// EP0 control pipe.
    pub fn control(&self) -> ControlPipe<'_, B> {
        ControlPipe::new(self.handle.as_ref(), Duration::from_secs(1))
    }

    /// Reset the device.
    ///
    /// This is backend/platform-dependent and may invalidate the current handle.
    pub async fn reset(&self) -> Result<()> {
        self.handle.reset_device().await
    }

    /// Claim an interface by number (dynamic).
    pub async fn claim_interface(
        &self,
        number: u8,
    ) -> Result<Interface<B, interface::state::Unclaimed>> {
        self.claim_interface_with_alt(number, 0).await
    }

    /// Claim an interface and select an alternate setting.
    pub async fn claim_interface_with_alt(
        &self,
        number: u8,
        alt: u8,
    ) -> Result<Interface<B, interface::state::Unclaimed>> {
        let config = self
            .info()
            .configs
            .iter()
            .find(|c| c.configuration_value == self.state.configuration)
            .ok_or(UsbError::NoConfiguration(self.state.configuration))?;
        let iface_desc = config
            .interfaces
            .iter()
            .find(|i| i.number == number && i.alt_setting == alt)
            .cloned()
            .ok_or(UsbError::NoInterface { iface: number, alt })?;
        let alts: Vec<_> = config
            .interfaces
            .iter()
            .filter(|i| i.number == number)
            .cloned()
            .collect();
        let handle = self.handle.claim_interface(number, alt).await?;
        Ok(Interface::new(handle, iface_desc, alts.into()))
    }
}
