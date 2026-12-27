use crate::control::ControlSetup;
use crate::descriptors::{DeviceDescriptor, Dir, TransferKind};
use crate::device::{DeviceId, DeviceInfo};
use crate::error::Result;
use crate::hotplug::{DeviceFilter, HotplugEvent};
use crate::iso::{IsoInBuffer, IsoOutBuffer};
use core::future::Future;
use core::time::Duration;

/// Static capability flags reported by a backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BackendCapabilities {
    /// Backend can enumerate/open devices.
    pub enumerate: bool,
    /// Backend supports hotplug watch.
    pub hotplug: bool,
    /// Backend supports control transfers.
    pub control: bool,
    /// Backend supports bulk transfers.
    pub bulk: bool,
    /// Backend supports interrupt transfers.
    pub interrupt: bool,
    /// Backend supports isochronous transfer queues.
    pub isochronous: bool,
    /// Backend supports device reset.
    pub reset_device: bool,
    /// Backend supports clear_halt.
    pub clear_halt: bool,
}

/// A USB backend capable of enumerating/opening devices and providing hotplug.
pub trait Backend: Send + Sync + Sized + 'static {
    /// Open device handle type.
    type Device: DeviceHandle<Backend = Self>;
    /// Hotplug watch type.
    type Hotplug: HotplugWatch;

    /// Report backend capabilities.
    fn capabilities(&self) -> BackendCapabilities;
    /// Enumerate connected devices.
    fn enumerate(&self) -> impl Future<Output = Result<Vec<DeviceInfo>>> + Send;
    /// Open a device by id.
    fn open(&self, id: &DeviceId) -> impl Future<Output = Result<Self::Device>> + Send;
    /// Start a hotplug watch.
    fn watch(&self, filters: Vec<DeviceFilter>) -> Result<Self::Hotplug>;
}

/// A handle to an open USB device (EP0 + configuration).
pub trait DeviceHandle: Send + Sync + Clone + 'static {
    /// Backend type.
    type Backend: Backend<Device = Self>;
    /// Open interface handle type.
    type Interface: InterfaceHandle<Backend = Self::Backend>;

    /// Runtime id.
    fn id(&self) -> &DeviceId;
    /// Device descriptor snapshot.
    fn device_descriptor(&self) -> &DeviceDescriptor;
    /// Full device info snapshot.
    fn info(&self) -> &DeviceInfo;

    /// Read active configuration value.
    fn active_configuration(&self) -> impl Future<Output = Result<u8>> + Send;
    /// Set active configuration.
    fn set_configuration(&self, configuration: u8) -> impl Future<Output = Result<()>> + Send;

    /// Open/claim an interface with an alternate setting.
    fn claim_interface(
        &self,
        interface: u8,
        alt_setting: u8,
    ) -> impl Future<Output = Result<Self::Interface>> + Send;

    /// EP0 IN control transfer.
    fn control_in(
        &self,
        setup: ControlSetup,
        timeout: Duration,
    ) -> impl Future<Output = Result<Vec<u8>>> + Send;

    /// EP0 OUT control transfer.
    fn control_out(
        &self,
        setup: ControlSetup,
        data: &[u8],
        timeout: Duration,
    ) -> impl Future<Output = Result<usize>> + Send;

    /// Reset the device (platform/backend-dependent).
    fn reset_device(&self) -> impl Future<Output = Result<()>> + Send;
}

/// A claimed interface handle.
pub trait InterfaceHandle: Send + Sync + 'static {
    /// Backend type.
    type Backend: Backend;
    /// Bulk IN pipe.
    type BulkIn: BulkInPipe;
    /// Bulk OUT pipe.
    type BulkOut: BulkOutPipe;
    /// Interrupt IN pipe.
    type InterruptIn: InterruptInPipe;
    /// Interrupt OUT pipe.
    type InterruptOut: InterruptOutPipe;
    /// Isochronous IN pipe.
    type IsoIn: IsoInPipe;
    /// Isochronous OUT pipe.
    type IsoOut: IsoOutPipe;

    /// Interface number.
    fn number(&self) -> u8;
    /// Active alt setting.
    fn alt_setting(&self) -> u8;

    /// Open a bulk IN pipe for an endpoint already validated by core.
    fn bulk_in(&self, address: u8, max_packet: u16) -> Result<Self::BulkIn>;
    /// Open a bulk OUT pipe.
    fn bulk_out(&self, address: u8, max_packet: u16) -> Result<Self::BulkOut>;
    /// Open an interrupt IN pipe.
    fn interrupt_in(&self, address: u8, max_packet: u16) -> Result<Self::InterruptIn>;
    /// Open an interrupt OUT pipe.
    fn interrupt_out(&self, address: u8, max_packet: u16) -> Result<Self::InterruptOut>;
    /// Open an isochronous IN pipe.
    fn iso_in(&self, address: u8, max_packet: u16, packets_per_urb: usize) -> Result<Self::IsoIn>;
    /// Open an isochronous OUT pipe.
    fn iso_out(&self, address: u8, max_packet: u16, packets_per_urb: usize)
    -> Result<Self::IsoOut>;

    /// Clear halt/stall condition.
    fn clear_halt(&self, address: u8) -> impl Future<Output = Result<()>> + Send;
    /// Select alternate setting.
    fn set_alt_setting(&self, alt: u8) -> impl Future<Output = Result<()>> + Send;

    /// Detach kernel driver from this interface (platform-specific).
    fn detach_kernel_driver(&self) -> impl Future<Output = Result<()>> + Send;
    /// Attach kernel driver to this interface (platform-specific).
    fn attach_kernel_driver(&self) -> impl Future<Output = Result<()>> + Send;

    /// Release/close the interface. Called by drop glue.
    fn release(&self);
}

/// Per-transfer cancellation handle.
///
/// Backends return/use this to cancel a specific in-flight transfer.
/// Dropping a transfer future SHOULD trigger cancellation for that transfer.
pub trait TransferCancel: Send + Sync + 'static {
    /// Request cancellation of the associated transfer. Best-effort, non-blocking.
    fn cancel(&self);
}

/// A no-op cancel handle for backends that only support cancel-all.
#[derive(Debug, Clone, Default)]
pub struct NoopCancel;
impl TransferCancel for NoopCancel {
    fn cancel(&self) {}
}

/// Guard that cancels a transfer when dropped unless disarmed.
#[derive(Debug)]
pub struct CancelOnDrop<T: TransferCancel> {
    token: Option<T>,
}
impl<T: TransferCancel> CancelOnDrop<T> {
    /// Create a new guard.
    pub fn new(token: T) -> Self {
        Self { token: Some(token) }
    }
    /// Disarm the guard (transfer completed normally).
    pub fn disarm(&mut self) {
        self.token = None;
    }
    /// Cancel now.
    pub fn cancel_now(&self) {
        if let Some(t) = &self.token {
            t.cancel();
        }
    }
}
impl<T: TransferCancel> Drop for CancelOnDrop<T> {
    fn drop(&mut self) {
        if let Some(t) = self.token.take() {
            t.cancel();
        }
    }
}

/// Bulk IN transfer primitive.
///
/// # Cancellation contract
/// Implementations MUST make `cancel_all()` best-effort non-blocking and MUST
/// ensure that pending transfer futures resolve with [`crate::UsbError::Cancelled`]
/// (or `Disconnected`) rather than hanging forever. Dropping the future returned by
/// `submit` SHOULD cancel that specific transfer (not necessarily others).
pub trait BulkInPipe: Send + Sync + 'static {
    /// Per-transfer cancel token.
    type Cancel: TransferCancel;
    /// Submit a read transfer. The returned buffer is the same buffer, for reuse.
    fn submit(
        &self,
        buf: Vec<u8>,
        timeout: Duration,
    ) -> impl Future<Output = (Vec<u8>, Result<usize>)> + Send;
    /// Cancel all in-flight transfers.
    fn cancel_all(&self);
}

/// Bulk OUT transfer primitive.
pub trait BulkOutPipe: Send + Sync + 'static {
    /// Per-transfer cancel token.
    type Cancel: TransferCancel;
    /// Submit a write transfer.
    fn submit(
        &self,
        buf: Vec<u8>,
        timeout: Duration,
    ) -> impl Future<Output = (Vec<u8>, Result<usize>)> + Send;
    /// Cancel all in-flight transfers.
    fn cancel_all(&self);
}

/// Interrupt IN transfer primitive.
pub trait InterruptInPipe: Send + Sync + 'static {
    /// Per-transfer cancel token.
    type Cancel: TransferCancel;
    /// Submit a read transfer.
    fn submit(
        &self,
        buf: Vec<u8>,
        timeout: Duration,
    ) -> impl Future<Output = (Vec<u8>, Result<usize>)> + Send;
    /// Cancel all in-flight transfers.
    fn cancel_all(&self);
}

/// Interrupt OUT transfer primitive.
pub trait InterruptOutPipe: Send + Sync + 'static {
    /// Per-transfer cancel token.
    type Cancel: TransferCancel;
    /// Submit a write transfer.
    fn submit(
        &self,
        buf: Vec<u8>,
        timeout: Duration,
    ) -> impl Future<Output = (Vec<u8>, Result<usize>)> + Send;
    /// Cancel all in-flight transfers.
    fn cancel_all(&self);
}

/// Isochronous IN transfer primitive.
///
/// The backend fills `IsoInBuffer` packet metadata (`actual_len`/`status`) and
/// payload bytes. The buffer is returned for resubmission without reallocation.
pub trait IsoInPipe: Clone + Send + Sync + 'static {
    /// Per-transfer cancel token.
    type Cancel: TransferCancel;
    /// Submit an isochronous IN transfer.
    fn submit(
        &self,
        buf: IsoInBuffer,
        timeout: Duration,
    ) -> impl Future<Output = (IsoInBuffer, Result<()>)> + Send;
    /// Cancel all in-flight transfers.
    fn cancel_all(&self);
}

/// Isochronous OUT transfer primitive.
///
/// The backend consumes packet payloads described by `IsoOutBuffer` metadata and
/// updates per-packet status/actual lengths on completion.
pub trait IsoOutPipe: Clone + Send + Sync + 'static {
    /// Per-transfer cancel token.
    type Cancel: TransferCancel;
    /// Submit an isochronous OUT transfer.
    fn submit(
        &self,
        buf: IsoOutBuffer,
        timeout: Duration,
    ) -> impl Future<Output = (IsoOutBuffer, Result<()>)> + Send;
    /// Cancel all in-flight transfers.
    fn cancel_all(&self);
}

/// Hotplug watch.
pub trait HotplugWatch: Send + 'static {
    /// Receive next event. Returns `None` when the watch is closed.
    fn next(&mut self) -> impl Future<Output = Option<HotplugEvent>> + Send;
}

/// Helper for descriptor validation.
pub fn matches_endpoint(
    kind: TransferKind,
    dir: Dir,
    addr: u8,
    ep: &crate::descriptors::EndpointDescriptor,
) -> bool {
    ep.matches(addr, kind, dir)
}
