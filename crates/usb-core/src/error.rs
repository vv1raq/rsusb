use std::time::Duration;

/// USB core error.
///
/// Errors are explicit and non-panicking. The enum is `#[non_exhaustive]` so
/// backends can grow without breaking downstream matches.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum UsbError {
    /// No device matched the requested selector.
    #[error("device not found: {0}")]
    NotFound(&'static str),

    /// Permission denied by the OS/backend.
    #[error("permission denied (check udev rules / WinUSB or WinUSB-compatible driver)")]
    Access,

    /// The device was disconnected.
    #[error("device disconnected")]
    Disconnected,

    /// A transfer or operation was cancelled.
    #[error("transfer cancelled")]
    Cancelled,

    /// A transfer timed out.
    #[error("transfer timed out after {0:?}")]
    Timeout(Duration),

    /// The endpoint is stalled.
    #[error("stall on endpoint {endpoint:#04x}")]
    Stall {
        /// Endpoint address.
        endpoint: u8,
    },

    /// The device returned malformed or unexpected protocol data.
    #[error("usb protocol error: {0}")]
    Protocol(String),

    /// Descriptor validation failed.
    #[error("invalid descriptor: {0}")]
    Descriptor(&'static str),

    /// Requested configuration does not exist.
    #[error("configuration {0} not found")]
    NoConfiguration(u8),

    /// Requested interface/alt setting does not exist.
    #[error("interface {iface} alt {alt} not found")]
    NoInterface {
        /// Interface number.
        iface: u8,
        /// Alternate setting.
        alt: u8,
    },

    /// Requested endpoint does not exist or is incompatible.
    #[error("endpoint {addr:#04x} not found or incompatible with requested type/direction")]
    NoEndpoint {
        /// Endpoint address.
        addr: u8,
    },

    /// Interface is already claimed.
    #[error("interface {0} is busy/already claimed")]
    Busy(u8),

    /// The operation is not supported by this backend/platform.
    #[error("unsupported on this platform/backend: {0}")]
    Unsupported(&'static str),

    /// Caller-provided buffer is invalid.
    #[error("buffer error: {0}")]
    Buffer(&'static str),

    /// Backend-specific error.
    #[error("backend error: {0}")]
    Backend(String),
}

/// Convenience result type.
pub type Result<T> = std::result::Result<T, UsbError>;

impl UsbError {
    /// Returns true when the error indicates the device is gone.
    pub fn is_disconnected(&self) -> bool {
        matches!(self, Self::Disconnected)
    }
}
