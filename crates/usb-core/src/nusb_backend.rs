//! `nusb` backend (pure Rust, async).

use crate::backend::{
    Backend, BulkInPipe, BulkOutPipe, DeviceHandle, HotplugWatch, InterfaceHandle, InterruptInPipe,
    InterruptOutPipe, IsoInPipe, IsoOutPipe, TransferCancel,
};
use crate::control::ControlSetup;
use crate::descriptors::{
    ConfigDescriptor, DeviceDescriptor, Dir, EndpointDescriptor, InterfaceDescriptor, TransferKind,
};
use crate::device::{DeviceId, DeviceInfo, Speed};
use crate::error::{Result, UsbError};
use crate::hotplug::{DeviceFilter, HotplugEvent};
use crate::iso::{IsoInBuffer, IsoOutBuffer};
use core::time::Duration;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex as StdMutex};

use nusb::transfer::{
    Buffer, Bulk, ControlIn, ControlOut, ControlType, In, Interrupt, Out, Recipient, TransferError,
};

fn map_speed(s: Option<nusb::Speed>) -> Speed {
    match s {
        Some(nusb::Speed::Low) => Speed::Low,
        Some(nusb::Speed::Full) => Speed::Full,
        Some(nusb::Speed::High) => Speed::High,
        Some(nusb::Speed::Super) => Speed::Super,
        Some(nusb::Speed::SuperPlus) => Speed::SuperPlus,
        _ => Speed::Unknown,
    }
}

fn map_transfer_error(e: TransferError, endpoint: u8) -> UsbError {
    match e {
        TransferError::Cancelled => UsbError::Cancelled,
        TransferError::Stall => UsbError::Stall { endpoint },
        TransferError::Disconnected => UsbError::Disconnected,
        TransferError::Fault => UsbError::Protocol("bus fault".into()),
        TransferError::InvalidArgument => UsbError::Protocol("invalid transfer argument".into()),
        _ => UsbError::Backend(format!("transfer error: {e:?}")),
    }
}

fn map_nusb_error(e: nusb::Error) -> UsbError {
    let msg = e.to_string();
    let lower = msg.to_ascii_lowercase();
    if lower.contains("access") || lower.contains("permission") || lower.contains("denied") {
        UsbError::Access
    } else if lower.contains("busy") || lower.contains("claim") {
        UsbError::Busy(0)
    } else if lower.contains("disconnect") {
        UsbError::Disconnected
    } else if lower.contains("not found") || lower.contains("no device") {
        UsbError::NotFound("nusb device not found")
    } else {
        UsbError::Backend(msg)
    }
}

fn control_type(request_type: u8) -> ControlType {
    match (request_type >> 5) & 0x3 {
        0 => ControlType::Standard,
        1 => ControlType::Class,
        2 => ControlType::Vendor,
        _ => ControlType::Standard,
    }
}
fn control_recipient(request_type: u8) -> Recipient {
    match request_type & 0x1f {
        0 => Recipient::Device,
        1 => Recipient::Interface,
        2 => Recipient::Endpoint,
        _ => Recipient::Other,
    }
}

fn hash_id(parts: &[&str]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for p in parts {
        for b in p.as_bytes() {
            h ^= u64::from(*b);
            h = h.wrapping_mul(0x100000001b3);
        }
        h ^= 0xff;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

fn map_device_info(dev: &nusb::DeviceInfo) -> DeviceInfo {
    #[cfg(target_os = "linux")]
    let bus = dev.busnum();
    #[cfg(not(target_os = "linux"))]
    let bus = 0u8;
    let address = dev.device_address();
    let port_path = dev.port_chain().iter().copied().collect();
    let backend_key = hash_id(&[
        dev.bus_id(),
        &address.to_string(),
        &dev.vendor_id().to_string(),
        &dev.product_id().to_string(),
        dev.serial_number().unwrap_or(""),
    ]);
    let mut interfaces: Vec<InterfaceDescriptor> = Vec::new();
    for intf in dev.interfaces() {
        interfaces.push(InterfaceDescriptor {
            number: intf.interface_number(),
            alt_setting: 0,
            class: intf.class(),
            subclass: intf.subclass(),
            protocol: intf.protocol(),
            endpoints: Vec::new(),
        });
    }
    let configs = if interfaces.is_empty() {
        Vec::new()
    } else {
        vec![ConfigDescriptor {
            configuration_value: 1,
            attributes: 0x80,
            max_power_ma: 0,
            interfaces,
        }]
    };
    DeviceInfo {
        id: DeviceId {
            bus,
            address,
            port_path,
            backend_key,
        },
        vid: dev.vendor_id(),
        pid: dev.product_id(),
        speed: map_speed(dev.speed()),
        manufacturer: dev.manufacturer_string().map(|s| s.to_string()),
        product: dev.product_string().map(|s| s.to_string()),
        serial: dev.serial_number().map(|s| s.to_string()),
        class: dev.class(),
        configs,
    }
}

fn snapshot_device(
    dev: &nusb::Device,
    info_base: &nusb::DeviceInfo,
) -> (DeviceDescriptor, DeviceInfo) {
    let dd = dev.device_descriptor();
    let device_descriptor = DeviceDescriptor {
        id_vendor: dd.vendor_id(),
        id_product: dd.product_id(),
        bcd_device: dd.device_version(),
        device_class: dd.class(),
        device_subclass: dd.subclass(),
        device_protocol: dd.protocol(),
        max_packet_size0: dd.max_packet_size_0(),
        num_configurations: dd.num_configurations(),
    };
    let mut configs = Vec::new();
    for cfg in dev.configurations() {
        let mut interfaces = Vec::new();
        for intf in cfg.interfaces() {
            for alt in intf.alt_settings() {
                let mut endpoints = Vec::new();
                for ep in alt.endpoints() {
                    let (kind, direction) = match (ep.transfer_type(), ep.direction()) {
                        (nusb::descriptors::TransferType::Bulk, nusb::transfer::Direction::In) => {
                            (TransferKind::Bulk, Dir::In)
                        }
                        (nusb::descriptors::TransferType::Bulk, nusb::transfer::Direction::Out) => {
                            (TransferKind::Bulk, Dir::Out)
                        }
                        (
                            nusb::descriptors::TransferType::Interrupt,
                            nusb::transfer::Direction::In,
                        ) => (TransferKind::Interrupt, Dir::In),
                        (
                            nusb::descriptors::TransferType::Interrupt,
                            nusb::transfer::Direction::Out,
                        ) => (TransferKind::Interrupt, Dir::Out),
                        (
                            nusb::descriptors::TransferType::Isochronous,
                            nusb::transfer::Direction::In,
                        ) => (TransferKind::Isochronous, Dir::In),
                        (
                            nusb::descriptors::TransferType::Isochronous,
                            nusb::transfer::Direction::Out,
                        ) => (TransferKind::Isochronous, Dir::Out),
                        _ => (TransferKind::Bulk, Dir::In),
                    };
                    endpoints.push(EndpointDescriptor {
                        address: ep.address(),
                        kind,
                        direction,
                        max_packet_size: ep.max_packet_size() as u16,
                        interval: ep.interval(),
                    });
                }
                interfaces.push(InterfaceDescriptor {
                    number: alt.interface_number(),
                    alt_setting: alt.alternate_setting(),
                    class: alt.class(),
                    subclass: alt.subclass(),
                    protocol: alt.protocol(),
                    endpoints,
                });
            }
        }
        configs.push(ConfigDescriptor {
            configuration_value: cfg.configuration_value(),
            attributes: 0,
            max_power_ma: cfg.max_power() as u16,
            interfaces,
        });
    }
    let mut info = map_device_info(info_base);
    info.configs = configs;
    (device_descriptor, info)
}

/// Pure-Rust backend powered by `nusb`.
#[derive(Debug, Clone, Default)]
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
        let list = nusb::list_devices().await.map_err(map_nusb_error)?;
        Ok(list.map(|d| map_device_info(&d)).collect())
    }

    async fn open(&self, id: &DeviceId) -> Result<Self::Device> {
        let list = nusb::list_devices().await.map_err(map_nusb_error)?;
        let found = list
            .collect::<Vec<_>>()
            .into_iter()
            .find(|d| map_device_info(d).id == *id)
            .ok_or(UsbError::NotFound("device id not present (disconnected?)"))?;
        let dev = found.open().await.map_err(map_nusb_error)?;
        let (descriptor, mut info) = snapshot_device(&dev, &found);
        info.id = id.clone();
        Ok(NusbDeviceHandle {
            inner: Arc::new(NusbDeviceInner {
                dev,
                id: info.id.clone(),
                descriptor,
                info,
                disconnected: Arc::new(AtomicBool::new(false)),
            }),
        })
    }

    fn watch(&self, filters: Vec<DeviceFilter>) -> Result<Self::Hotplug> {
        let watch = nusb::watch_devices().map_err(map_nusb_error)?;
        Ok(NusbHotplugWatch { watch, filters })
    }
}

struct NusbDeviceInner {
    dev: nusb::Device,
    id: DeviceId,
    descriptor: DeviceDescriptor,
    info: DeviceInfo,
    disconnected: Arc<AtomicBool>,
}

/// nusb device handle.
#[derive(Clone)]
pub struct NusbDeviceHandle {
    inner: Arc<NusbDeviceInner>,
}

impl std::fmt::Debug for NusbDeviceHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbDeviceHandle")
            .field("id", &self.inner.id)
            .finish()
    }
}

impl NusbDeviceHandle {
    fn ensure_connected(&self) -> Result<()> {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        Ok(())
    }

    fn mark_disconnected(&self) {
        self.inner.disconnected.store(true, Ordering::Release);
    }
}

impl DeviceHandle for NusbDeviceHandle {
    type Backend = NusbBackend;
    type Interface = NusbInterfaceHandle;

    fn id(&self) -> &DeviceId {
        &self.inner.id
    }
    fn device_descriptor(&self) -> &DeviceDescriptor {
        &self.inner.descriptor
    }
    fn info(&self) -> &DeviceInfo {
        &self.inner.info
    }

    async fn active_configuration(&self) -> Result<u8> {
        self.ensure_connected()?;
        let cfg = self
            .inner
            .dev
            .active_configuration()
            .map_err(|e| UsbError::Backend(format!("{e:?}")))?;
        Ok(cfg.configuration_value())
    }

    async fn set_configuration(&self, configuration: u8) -> Result<()> {
        self.ensure_connected()?;
        self.inner
            .dev
            .set_configuration(configuration)
            .await
            .map_err(map_nusb_error)
    }

    async fn claim_interface(&self, interface: u8, alt_setting: u8) -> Result<Self::Interface> {
        self.ensure_connected()?;
        let iface = self
            .inner
            .dev
            .claim_interface(interface)
            .await
            .map_err(|e| {
                let msg = e.to_string().to_ascii_lowercase();
                if msg.contains("busy") || msg.contains("claim") {
                    UsbError::Busy(interface)
                } else if msg.contains("access") || msg.contains("permission") {
                    UsbError::Access
                } else if msg.contains("not found") {
                    UsbError::NoInterface {
                        iface: interface,
                        alt: alt_setting,
                    }
                } else {
                    map_nusb_error(e)
                }
            })?;
        if alt_setting != 0 {
            iface
                .set_alt_setting(alt_setting)
                .await
                .map_err(map_nusb_error)?;
        }
        Ok(NusbInterfaceHandle {
            inner: Arc::new(NusbInterfaceInner {
                iface: StdMutex::new(Some(iface)),
                number: interface,
                alt_setting: StdMutex::new(alt_setting),
                disconnected: self.inner.disconnected.clone(),
            }),
        })
    }

    async fn control_in(&self, setup: ControlSetup, timeout: Duration) -> Result<Vec<u8>> {
        self.ensure_connected()?;
        let req = ControlIn {
            control_type: control_type(setup.request_type),
            recipient: control_recipient(setup.request_type),
            request: setup.request,
            value: setup.value,
            index: setup.index,
            length: setup.length,
        };
        #[cfg(any(
            target_os = "linux",
            target_os = "macos",
            target_os = "android",
            target_arch = "wasm32"
        ))]
        {
            let data = self.inner.dev.control_in(req, timeout).await.map_err(|e| {
                let err = map_transfer_error(e, 0);
                if matches!(err, UsbError::Disconnected) {
                    self.mark_disconnected();
                }
                err
            })?;
            Ok(data)
        }
        #[cfg(not(any(
            target_os = "linux",
            target_os = "macos",
            target_os = "android",
            target_arch = "wasm32"
        )))]
        {
            // Windows: control transfers must go through an interface handle.
            let iface_num = (setup.index & 0x00ff) as u8;
            let iface = self
                .inner
                .dev
                .claim_interface(iface_num)
                .await
                .map_err(map_nusb_error)?;
            let data = iface.control_in(req, timeout).await.map_err(|e| {
                let err = map_transfer_error(e, 0);
                if matches!(err, UsbError::Disconnected) {
                    self.mark_disconnected();
                }
                err
            })?;
            Ok(data)
        }
    }

    async fn control_out(
        &self,
        setup: ControlSetup,
        data: &[u8],
        timeout: Duration,
    ) -> Result<usize> {
        self.ensure_connected()?;
        let req = ControlOut {
            control_type: control_type(setup.request_type),
            recipient: control_recipient(setup.request_type),
            request: setup.request,
            value: setup.value,
            index: setup.index,
            data,
        };
        let len = data.len();
        #[cfg(any(
            target_os = "linux",
            target_os = "macos",
            target_os = "android",
            target_arch = "wasm32"
        ))]
        {
            self.inner
                .dev
                .control_out(req, timeout)
                .await
                .map_err(|e| {
                    let err = map_transfer_error(e, 0);
                    if matches!(err, UsbError::Disconnected) {
                        self.mark_disconnected();
                    }
                    err
                })?;
            Ok(len)
        }
        #[cfg(not(any(
            target_os = "linux",
            target_os = "macos",
            target_os = "android",
            target_arch = "wasm32"
        )))]
        {
            let iface_num = (setup.index & 0x00ff) as u8;
            let iface = self
                .inner
                .dev
                .claim_interface(iface_num)
                .await
                .map_err(map_nusb_error)?;
            iface.control_out(req, timeout).await.map_err(|e| {
                let err = map_transfer_error(e, 0);
                if matches!(err, UsbError::Disconnected) {
                    self.mark_disconnected();
                }
                err
            })?;
            Ok(len)
        }
    }
}

struct NusbInterfaceInner {
    iface: StdMutex<Option<nusb::Interface>>,
    number: u8,
    alt_setting: StdMutex<u8>,
    disconnected: Arc<AtomicBool>,
}

/// nusb interface handle.
pub struct NusbInterfaceHandle {
    inner: Arc<NusbInterfaceInner>,
}

impl std::fmt::Debug for NusbInterfaceHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbInterfaceHandle")
            .field("number", &self.inner.number)
            .finish()
    }
}

impl NusbInterfaceHandle {
    fn with_iface<T>(&self, f: impl FnOnce(&nusb::Interface) -> Result<T>) -> Result<T> {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        let g = self
            .inner
            .iface
            .lock()
            .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
        let iface = g.as_ref().ok_or(UsbError::Disconnected)?;
        f(iface)
    }
}

impl InterfaceHandle for NusbInterfaceHandle {
    type Backend = NusbBackend;
    type BulkIn = NusbBulkIn;
    type BulkOut = NusbBulkOut;
    type InterruptIn = NusbInterruptIn;
    type InterruptOut = NusbInterruptOut;
    type IsoIn = NusbIsoIn;
    type IsoOut = NusbIsoOut;

    fn number(&self) -> u8 {
        self.inner.number
    }
    fn alt_setting(&self) -> u8 {
        *self
            .inner
            .alt_setting
            .lock()
            .unwrap_or_else(|e| e.into_inner())
    }

    fn bulk_in(&self, address: u8, _max_packet: u16) -> Result<Self::BulkIn> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Bulk, In>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbBulkIn {
            inner: Arc::new(PipeInner::new(ep, address, self.inner.disconnected.clone())),
        })
    }
    fn bulk_out(&self, address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Bulk, Out>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbBulkOut {
            inner: Arc::new(PipeInner::new(ep, address, self.inner.disconnected.clone())),
        })
    }
    fn interrupt_in(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Interrupt, In>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbInterruptIn {
            inner: Arc::new(PipeInner::new(ep, address, self.inner.disconnected.clone())),
        })
    }
    fn interrupt_out(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Interrupt, Out>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbInterruptOut {
            inner: Arc::new(PipeInner::new(ep, address, self.inner.disconnected.clone())),
        })
    }

    fn iso_in(
        &self,
        _address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoIn> {
        // nusb 0.2.10 does not expose isochronous endpoint queues.
        // Keep a typed, explicit error so callers can fall back gracefully.
        Err(UsbError::Unsupported(
            "nusb backend does not support isochronous endpoints (nusb 0.2.x)",
        ))
    }

    fn iso_out(
        &self,
        _address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoOut> {
        Err(UsbError::Unsupported(
            "nusb backend does not support isochronous endpoints (nusb 0.2.x)",
        ))
    }

    async fn clear_halt(&self, address: u8) -> Result<()> {
        if let Ok(mut ep) = self.with_iface(|iface| {
            iface
                .endpoint::<Bulk, In>(address)
                .map_err(|e| map_open_ep_error(address, e))
        }) {
            return ep.clear_halt().await.map_err(map_nusb_error);
        }
        if let Ok(mut ep) = self.with_iface(|iface| {
            iface
                .endpoint::<Bulk, Out>(address)
                .map_err(|e| map_open_ep_error(address, e))
        }) {
            return ep.clear_halt().await.map_err(map_nusb_error);
        }
        if let Ok(mut ep) = self.with_iface(|iface| {
            iface
                .endpoint::<Interrupt, In>(address)
                .map_err(|e| map_open_ep_error(address, e))
        }) {
            return ep.clear_halt().await.map_err(map_nusb_error);
        }
        if let Ok(mut ep) = self.with_iface(|iface| {
            iface
                .endpoint::<Interrupt, Out>(address)
                .map_err(|e| map_open_ep_error(address, e))
        }) {
            return ep.clear_halt().await.map_err(map_nusb_error);
        }
        Err(UsbError::NoEndpoint { addr: address })
    }

    async fn set_alt_setting(&self, alt: u8) -> Result<()> {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        // nusb::Interface::set_alt_setting takes &self.
        let fut = {
            let g = self
                .inner
                .iface
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            let iface = g.as_ref().ok_or(UsbError::Disconnected)?;
            iface.set_alt_setting(alt)
        };
        fut.await.map_err(map_nusb_error)?;
        *self
            .inner
            .alt_setting
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = alt;
        Ok(())
    }

    fn release(&self) {
        if let Ok(mut g) = self.inner.iface.lock() {
            // Dropping the interface releases it in nusb.
            let _ = g.take();
        }
    }
}

fn map_open_ep_error(addr: u8, e: nusb::Error) -> UsbError {
    let msg = e.to_string().to_ascii_lowercase();
    if msg.contains("not found") || msg.contains("invalid") || msg.contains("endpoint") {
        UsbError::NoEndpoint { addr }
    } else if msg.contains("busy") {
        UsbError::Busy(addr)
    } else {
        map_nusb_error(e)
    }
}

struct PipeInner<E> {
    endpoint: StdMutex<E>,
    address: u8,
    disconnected: Arc<AtomicBool>,
    cancelled: AtomicBool,
}

impl<E> PipeInner<E> {
    fn new(endpoint: E, address: u8, disconnected: Arc<AtomicBool>) -> Self {
        Self {
            endpoint: StdMutex::new(endpoint),
            address,
            disconnected,
            cancelled: AtomicBool::new(false),
        }
    }
}

/// Per-transfer cancellation token for the nusb backend.
#[derive(Clone)]
pub struct NusbCancelToken<E> {
    inner: Arc<PipeInner<E>>,
    // cancel_all requires &mut Endpoint; we do it by locking.
    // type-erased action stored as fn pointer is not enough, so we use a closure.
    #[allow(clippy::type_complexity)]
    do_cancel: Arc<dyn Fn(&Arc<PipeInner<E>>) + Send + Sync>,
}

impl<E: Send + Sync + 'static> TransferCancel for NusbCancelToken<E> {
    fn cancel(&self) {
        self.inner.cancelled.store(true, Ordering::Release);
        (self.do_cancel)(&self.inner);
    }
}

/// Bulk IN pipe.
pub struct NusbBulkIn {
    inner: Arc<PipeInner<nusb::Endpoint<Bulk, In>>>,
}
impl std::fmt::Debug for NusbBulkIn {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbBulkIn")
            .field("address", &self.inner.address)
            .finish()
    }
}
impl BulkInPipe for NusbBulkIn {
    type Cancel = NusbCancelToken<nusb::Endpoint<Bulk, In>>;
    async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return (buf, Err(UsbError::Disconnected));
        }
        self.inner.cancelled.store(false, Ordering::Release);
        let inner = self.inner.clone();
        let res = tokio::task::spawn_blocking(move || {
            let mut ep = match inner.endpoint.lock() {
                Ok(g) => g,
                Err(_) => return Err((buf, UsbError::Backend("endpoint mutex poisoned".into()))),
            };
            if inner.disconnected.load(Ordering::Acquire) {
                return Err((buf, UsbError::Disconnected));
            }
            let mut b = Buffer::new(buf.len());
            b.set_requested_len(buf.len());
            let completion = ep.transfer_blocking(b, timeout);
            match completion.status {
                Ok(()) => {
                    let n = completion.actual_len;
                    let mut out = buf;
                    let v = completion.buffer.into_vec();
                    let copy = n.min(out.len()).min(v.len());
                    out[..copy].copy_from_slice(&v[..copy]);
                    Ok((out, n))
                }
                Err(e) => {
                    let err = map_transfer_error(e, inner.address);
                    if matches!(err, UsbError::Disconnected) {
                        inner.disconnected.store(true, Ordering::Release);
                    }
                    Err((buf, err))
                }
            }
        })
        .await;
        match res {
            Ok(Ok((out, n))) => (out, Ok(n)),
            Ok(Err((out, err))) => (out, Err(err)),
            Err(e) => (
                Vec::new(),
                Err(UsbError::Backend(format!("transfer task join error: {e}"))),
            ),
        }
    }
    fn cancel_all(&self) {
        self.inner.cancelled.store(true, Ordering::Release);
        if let Ok(mut ep) = self.inner.endpoint.lock() {
            ep.cancel_all();
        }
    }
}

/// Bulk OUT pipe.
pub struct NusbBulkOut {
    inner: Arc<PipeInner<nusb::Endpoint<Bulk, Out>>>,
}
impl std::fmt::Debug for NusbBulkOut {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbBulkOut")
            .field("address", &self.inner.address)
            .finish()
    }
}
impl BulkOutPipe for NusbBulkOut {
    type Cancel = NusbCancelToken<nusb::Endpoint<Bulk, Out>>;
    async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return (buf, Err(UsbError::Disconnected));
        }
        self.inner.cancelled.store(false, Ordering::Release);
        let inner = self.inner.clone();
        let res = tokio::task::spawn_blocking(move || {
            let mut ep = match inner.endpoint.lock() {
                Ok(g) => g,
                Err(_) => return Err((buf, UsbError::Backend("endpoint mutex poisoned".into()))),
            };
            if inner.disconnected.load(Ordering::Acquire) {
                return Err((buf, UsbError::Disconnected));
            }
            let b = Buffer::from(buf.clone());
            let completion = ep.transfer_blocking(b, timeout);
            match completion.status {
                Ok(()) => Ok((buf, completion.actual_len)),
                Err(e) => {
                    let err = map_transfer_error(e, inner.address);
                    if matches!(err, UsbError::Disconnected) {
                        inner.disconnected.store(true, Ordering::Release);
                    }
                    Err((buf, err))
                }
            }
        })
        .await;
        match res {
            Ok(Ok((out, n))) => (out, Ok(n)),
            Ok(Err((out, err))) => (out, Err(err)),
            Err(e) => (
                Vec::new(),
                Err(UsbError::Backend(format!("transfer task join error: {e}"))),
            ),
        }
    }
    fn cancel_all(&self) {
        self.inner.cancelled.store(true, Ordering::Release);
        if let Ok(mut ep) = self.inner.endpoint.lock() {
            ep.cancel_all();
        }
    }
}

/// Interrupt IN pipe.
pub struct NusbInterruptIn {
    inner: Arc<PipeInner<nusb::Endpoint<Interrupt, In>>>,
}
impl std::fmt::Debug for NusbInterruptIn {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbInterruptIn")
            .field("address", &self.inner.address)
            .finish()
    }
}
impl InterruptInPipe for NusbInterruptIn {
    type Cancel = NusbCancelToken<nusb::Endpoint<Interrupt, In>>;
    async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return (buf, Err(UsbError::Disconnected));
        }
        let inner = self.inner.clone();
        let res = tokio::task::spawn_blocking(move || {
            let mut ep = match inner.endpoint.lock() {
                Ok(g) => g,
                Err(_) => return Err((buf, UsbError::Backend("endpoint mutex poisoned".into()))),
            };
            if inner.disconnected.load(Ordering::Acquire) {
                return Err((buf, UsbError::Disconnected));
            }
            let mut b = Buffer::new(buf.len());
            b.set_requested_len(buf.len());
            let completion = ep.transfer_blocking(b, timeout);
            match completion.status {
                Ok(()) => {
                    let n = completion.actual_len;
                    let mut out = buf;
                    let v = completion.buffer.into_vec();
                    let copy = n.min(out.len()).min(v.len());
                    out[..copy].copy_from_slice(&v[..copy]);
                    Ok((out, n))
                }
                Err(e) => {
                    let err = map_transfer_error(e, inner.address);
                    if matches!(err, UsbError::Disconnected) {
                        inner.disconnected.store(true, Ordering::Release);
                    }
                    Err((buf, err))
                }
            }
        })
        .await;
        match res {
            Ok(Ok((out, n))) => (out, Ok(n)),
            Ok(Err((out, err))) => (out, Err(err)),
            Err(e) => (
                Vec::new(),
                Err(UsbError::Backend(format!("transfer task join error: {e}"))),
            ),
        }
    }
    fn cancel_all(&self) {
        if let Ok(mut ep) = self.inner.endpoint.lock() {
            ep.cancel_all();
        }
    }
}

/// Interrupt OUT pipe.
pub struct NusbInterruptOut {
    inner: Arc<PipeInner<nusb::Endpoint<Interrupt, Out>>>,
}
impl std::fmt::Debug for NusbInterruptOut {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbInterruptOut")
            .field("address", &self.inner.address)
            .finish()
    }
}
impl InterruptOutPipe for NusbInterruptOut {
    type Cancel = NusbCancelToken<nusb::Endpoint<Interrupt, Out>>;
    async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return (buf, Err(UsbError::Disconnected));
        }
        let inner = self.inner.clone();
        let res = tokio::task::spawn_blocking(move || {
            let mut ep = match inner.endpoint.lock() {
                Ok(g) => g,
                Err(_) => return Err((buf, UsbError::Backend("endpoint mutex poisoned".into()))),
            };
            if inner.disconnected.load(Ordering::Acquire) {
                return Err((buf, UsbError::Disconnected));
            }
            let b = Buffer::from(buf.clone());
            let completion = ep.transfer_blocking(b, timeout);
            match completion.status {
                Ok(()) => Ok((buf, completion.actual_len)),
                Err(e) => {
                    let err = map_transfer_error(e, inner.address);
                    if matches!(err, UsbError::Disconnected) {
                        inner.disconnected.store(true, Ordering::Release);
                    }
                    Err((buf, err))
                }
            }
        })
        .await;
        match res {
            Ok(Ok((out, n))) => (out, Ok(n)),
            Ok(Err((out, err))) => (out, Err(err)),
            Err(e) => (
                Vec::new(),
                Err(UsbError::Backend(format!("transfer task join error: {e}"))),
            ),
        }
    }
    fn cancel_all(&self) {
        if let Ok(mut ep) = self.inner.endpoint.lock() {
            ep.cancel_all();
        }
    }
}

/// nusb hotplug watch.
pub struct NusbHotplugWatch {
    watch: nusb::hotplug::HotplugWatch,
    filters: Vec<DeviceFilter>,
}

impl std::fmt::Debug for NusbHotplugWatch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NusbHotplugWatch").finish()
    }
}

impl HotplugWatch for NusbHotplugWatch {
    async fn next(&mut self) -> Option<HotplugEvent> {
        use futures_core::Stream;
        use std::future::poll_fn;
        loop {
            let ev = poll_fn(|cx| std::pin::Pin::new(&mut self.watch).poll_next(cx)).await?;
            let mapped = match ev {
                nusb::hotplug::HotplugEvent::Connected(info) => {
                    HotplugEvent::Arrived(map_device_info(&info))
                }
                nusb::hotplug::HotplugEvent::Disconnected(id) => {
                    // We don't have full info; synthesize an id.
                    // nusb DeviceId is opaque; store hash.
                    let backend_key = hash_id(&[&format!("{:?}", id)]);
                    HotplugEvent::Left(DeviceId {
                        bus: 0,
                        address: 0,
                        port_path: Default::default(),
                        backend_key,
                    })
                }
            };
            let matches = self.filters.is_empty()
                || self.filters.iter().any(|f| match &mapped {
                    HotplugEvent::Arrived(info) => f.matches(info),
                    HotplugEvent::Left(_) => true,
                });
            if matches {
                return Some(mapped);
            }
        }
    }
}

/// Isochronous IN pipe (unsupported on nusb 0.2.x).
#[derive(Clone, Debug)]
pub struct NusbIsoIn;

impl IsoInPipe for NusbIsoIn {
    type Cancel = NoopNusbIsoCancel;
    async fn submit(
        &self,
        buf: IsoInBuffer,
        _timeout: core::time::Duration,
    ) -> (IsoInBuffer, crate::error::Result<()>) {
        (
            buf,
            Err(UsbError::Unsupported(
                "nusb backend does not support isochronous endpoints (nusb 0.2.x)",
            )),
        )
    }
    fn cancel_all(&self) {}
}

/// Isochronous OUT pipe (unsupported on nusb 0.2.x).
#[derive(Clone, Debug)]
pub struct NusbIsoOut;

impl IsoOutPipe for NusbIsoOut {
    type Cancel = NoopNusbIsoCancel;
    async fn submit(
        &self,
        buf: IsoOutBuffer,
        _timeout: core::time::Duration,
    ) -> (IsoOutBuffer, crate::error::Result<()>) {
        (
            buf,
            Err(UsbError::Unsupported(
                "nusb backend does not support isochronous endpoints (nusb 0.2.x)",
            )),
        )
    }
    fn cancel_all(&self) {}
}

/// No-op cancel token for unsupported nusb ISO pipes.
#[derive(Clone, Debug, Default)]
pub struct NoopNusbIsoCancel;
impl TransferCancel for NoopNusbIsoCancel {
    fn cancel(&self) {}
}
