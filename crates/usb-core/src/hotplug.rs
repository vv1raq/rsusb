use crate::device::{DeviceId, DeviceInfo};
use serde::{Deserialize, Serialize};

/// A hotplug event.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum HotplugEvent {
    /// A device was connected and enumerated.
    Arrived(DeviceInfo),
    /// A device was disconnected.
    Left(DeviceId),
}

/// Filter for device enumeration/hotplug.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceFilter {
    /// USB vendor id.
    pub vid: Option<u16>,
    /// USB product id.
    pub pid: Option<u16>,
    /// USB device class.
    pub class: Option<u8>,
    /// Serial number (exact match).
    pub serial: Option<String>,
}

impl DeviceFilter {
    /// Create an empty filter (matches all devices).
    pub fn any() -> Self {
        Self::default()
    }

    /// Filter by VID/PID.
    pub fn vid_pid(vid: u16, pid: u16) -> Self {
        Self {
            vid: Some(vid),
            pid: Some(pid),
            ..Self::default()
        }
    }

    /// Returns true when the filter matches a device info snapshot.
    pub fn matches(&self, info: &DeviceInfo) -> bool {
        if let Some(vid) = self.vid {
            if info.vid != vid {
                return false;
            }
        }
        if let Some(pid) = self.pid {
            if info.pid != pid {
                return false;
            }
        }
        if let Some(class) = self.class {
            if info.class != class {
                return false;
            }
        }
        if let Some(serial) = &self.serial {
            if info.serial.as_deref() != Some(serial.as_str()) {
                return false;
            }
        }
        true
    }
}

/// A hotplug watch. See [`crate::backend::HotplugWatch`] for the backend trait.
pub trait HotplugWatch: crate::backend::HotplugWatch {}
impl<T: crate::backend::HotplugWatch> HotplugWatch for T {}
