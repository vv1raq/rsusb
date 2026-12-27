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
use core::future::poll_fn;
use core::time::Duration;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex as StdMutex};
use std::task::Poll;

use nusb::MaybeFuture;
use nusb::transfer::{
    Buffer, Bulk, BulkOrInterrupt, Completion, ControlIn, ControlOut, ControlType,
    Direction as NusbDirection, EndpointDirection, In, Interrupt, Out, Recipient, TransferError,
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
    if lower.contains("access")
        || lower.contains("permission")
        || lower.contains("denied")
        || lower.contains("not authorized")
    {
        UsbError::Access
    } else if lower.contains("busy") || lower.contains("claim") || lower.contains("in use") {
        UsbError::Busy(0)
    } else if lower.contains("disconnect") || lower.contains("no such device") {
        UsbError::Disconnected
    } else if lower.contains("not found") || lower.contains("no device") {
        UsbError::NotFound("nusb device not found")
    } else if lower.contains("timeout") || lower.contains("timed out") {
        UsbError::Timeout(Duration::from_secs(0))
    } else if lower.contains("stall") || lower.contains("pipe") {
        UsbError::Protocol(msg)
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
            attributes: cfg.attributes(),
            max_power_ma: u16::from(cfg.max_power()) * 2,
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

    fn capabilities(&self) -> crate::backend::BackendCapabilities {
        crate::backend::BackendCapabilities {
            enumerate: true,
            hotplug: true,
            control: true,
            bulk: true,
            interrupt: true,
            isochronous: false, // nusb 0.2.x has no ISO queue API
            reset_device: true,
            clear_halt: true,
        }
    }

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
                claims: tokio::sync::Mutex::new(HashMap::new()),
            }),
        })
    }

    fn watch(&self, filters: Vec<DeviceFilter>) -> Result<Self::Hotplug> {
        let watch = nusb::watch_devices().map_err(map_nusb_error)?;
        // Seed the map so disconnect events can be correlated with the same
        // runtime ids that were emitted for connected devices.
        let mut known = HashMap::new();
        if let Ok(list) = nusb::list_devices().wait() {
            for d in list {
                let info = map_device_info(&d);
                let matched = filters.is_empty() || filters.iter().any(|f| f.matches(&info));
                known.insert(d.id(), (info.id, matched));
            }
        }
        Ok(NusbHotplugWatch {
            watch,
            filters,
            known,
        })
    }
}

struct NusbDeviceInner {
    dev: nusb::Device,
    id: DeviceId,
    descriptor: DeviceDescriptor,
    info: DeviceInfo,
    disconnected: Arc<AtomicBool>,
    /// Claims keyed by interface number, shared between the device handle
    /// (Windows EP0 control transfers need a claimed interface) and the
    /// returned `NusbInterfaceHandle`.
    claims: tokio::sync::Mutex<HashMap<u8, Arc<StdMutex<ClaimedInterface>>>>,
}

struct ClaimedInterface {
    iface: Option<nusb::Interface>,
    user_owned: bool,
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

    fn map_claim_error(&self, interface: u8, alt: u8, e: nusb::Error) -> UsbError {
        let msg = e.to_string().to_ascii_lowercase();
        if msg.contains("busy") || msg.contains("claim") {
            UsbError::Busy(interface)
        } else if msg.contains("access") || msg.contains("permission") {
            UsbError::Access
        } else if msg.contains("not found") {
            UsbError::NoInterface {
                iface: interface,
                alt,
            }
        } else {
            map_nusb_error(e)
        }
    }

    /// Interface number used for Windows EP0 control transfers.
    #[cfg(not(any(
        target_os = "linux",
        target_os = "macos",
        target_os = "android",
        target_arch = "wasm32"
    )))]
    fn control_interface_number(&self, setup: &ControlSetup) -> u8 {
        if (setup.request_type & 0x1f) == 1 {
            (setup.index & 0x00ff) as u8
        } else {
            self.inner
                .info
                .configs
                .iter()
                .flat_map(|c| c.interfaces.iter())
                .map(|i| i.number)
                .min()
                .unwrap_or(0)
        }
    }

    /// Get (or create) a claimed interface slot for a Windows control transfer.
    #[cfg(not(any(
        target_os = "linux",
        target_os = "macos",
        target_os = "android",
        target_arch = "wasm32"
    )))]
    async fn control_slot(&self, interface: u8) -> Result<Arc<StdMutex<ClaimedInterface>>> {
        let mut map = self.inner.claims.lock().await;
        let slot = if let Some(s) = map.get(&interface) {
            s.clone()
        } else {
            let s = Arc::new(StdMutex::new(ClaimedInterface {
                iface: None,
                user_owned: false,
            }));
            map.insert(interface, s.clone());
            s
        };
        let needs_claim = slot
            .lock()
            .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?
            .iface
            .is_none();
        if needs_claim {
            let iface = self
                .inner
                .dev
                .claim_interface(interface)
                .await
                .map_err(|e| self.map_claim_error(interface, 0, e))?;
            let mut g = slot
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            if g.iface.is_none() {
                g.iface = Some(iface);
            }
        }
        drop(map);
        Ok(slot)
    }

    #[cfg(not(any(
        target_os = "linux",
        target_os = "macos",
        target_os = "android",
        target_arch = "wasm32"
    )))]
    async fn control_in_via_interface(
        &self,
        interface: u8,
        req: ControlIn,
        timeout: Duration,
    ) -> Result<Vec<u8>> {
        let slot = self.control_slot(interface).await?;
        let fut = {
            let g = slot
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            let iface = g.iface.as_ref().ok_or(UsbError::Disconnected)?;
            iface.control_in(req, timeout)
        };
        fut.await.map_err(|e| {
            let err = map_transfer_error(e, 0);
            if matches!(err, UsbError::Disconnected) {
                self.mark_disconnected();
            }
            err
        })
    }

    #[cfg(not(any(
        target_os = "linux",
        target_os = "macos",
        target_os = "android",
        target_arch = "wasm32"
    )))]
    async fn control_out_via_interface(
        &self,
        interface: u8,
        req: ControlOut<'_>,
        timeout: Duration,
    ) -> Result<usize> {
        let len = req.data.len();
        let slot = self.control_slot(interface).await?;
        let fut = {
            let g = slot
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            let iface = g.iface.as_ref().ok_or(UsbError::Disconnected)?;
            iface.control_out(req, timeout)
        };
        fut.await.map_err(|e| {
            let err = map_transfer_error(e, 0);
            if matches!(err, UsbError::Disconnected) {
                self.mark_disconnected();
            }
            err
        })?;
        Ok(len)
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
        // Hold the async claims lock across the awaitable claim so concurrent
        // claims/control transfers on this device are serialized; never hold a
        // std::sync guard across an await point.
        let mut map = self.inner.claims.lock().await;
        let slot = if let Some(s) = map.get(&interface) {
            s.clone()
        } else {
            let s = Arc::new(StdMutex::new(ClaimedInterface {
                iface: None,
                user_owned: false,
            }));
            map.insert(interface, s.clone());
            s
        };
        let (user_owned, has_iface) = {
            let g = slot
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            (g.user_owned, g.iface.is_some())
        };
        if user_owned {
            return Err(UsbError::Busy(interface));
        }
        if !has_iface {
            let iface = self
                .inner
                .dev
                .claim_interface(interface)
                .await
                .map_err(|e| self.map_claim_error(interface, alt_setting, e))?;
            let mut g = slot
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            g.iface = Some(iface);
        }
        if alt_setting != 0 {
            let fut = {
                let g = slot
                    .lock()
                    .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
                let iface = g.iface.as_ref().ok_or(UsbError::Disconnected)?;
                iface.set_alt_setting(alt_setting)
            };
            fut.await.map_err(|e| {
                let err = map_nusb_error(e);
                if matches!(err, UsbError::NotFound(_)) {
                    UsbError::NoInterface {
                        iface: interface,
                        alt: alt_setting,
                    }
                } else {
                    err
                }
            })?;
        }
        {
            let mut g = slot
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            g.user_owned = true;
        }
        drop(map);
        Ok(NusbInterfaceHandle {
            inner: Arc::new(NusbInterfaceInner {
                dev: self.inner.clone(),
                claim: slot,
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
            // Windows: control transfers must go through a claimed interface.
            let iface_num = self.control_interface_number(&setup);
            self.control_in_via_interface(iface_num, req, timeout).await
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
        #[cfg(any(
            target_os = "linux",
            target_os = "macos",
            target_os = "android",
            target_arch = "wasm32"
        ))]
        {
            let len = data.len();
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
            let iface_num = self.control_interface_number(&setup);
            self.control_out_via_interface(iface_num, req, timeout)
                .await
        }
    }

    async fn reset_device(&self) -> Result<()> {
        self.ensure_connected()?;
        self.inner.dev.reset().await.map_err(map_nusb_error)?;
        self.mark_disconnected();
        Ok(())
    }
}

struct NusbInterfaceInner {
    dev: Arc<NusbDeviceInner>,
    claim: Arc<StdMutex<ClaimedInterface>>,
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
            .claim
            .lock()
            .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
        let iface = g.iface.as_ref().ok_or(UsbError::Disconnected)?;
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
            inner: Arc::new(PipeInner::new(
                ep,
                address,
                self.inner.disconnected.clone(),
                nusb_endpoint_cancel::<Bulk, In>,
            )),
        })
    }
    fn bulk_out(&self, address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Bulk, Out>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbBulkOut {
            inner: Arc::new(PipeInner::new(
                ep,
                address,
                self.inner.disconnected.clone(),
                nusb_endpoint_cancel::<Bulk, Out>,
            )),
        })
    }
    fn interrupt_in(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Interrupt, In>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbInterruptIn {
            inner: Arc::new(PipeInner::new(
                ep,
                address,
                self.inner.disconnected.clone(),
                nusb_endpoint_cancel::<Interrupt, In>,
            )),
        })
    }
    fn interrupt_out(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        let ep = self.with_iface(|iface| {
            iface
                .endpoint::<Interrupt, Out>(address)
                .map_err(|e| map_open_ep_error(address, e))
        })?;
        Ok(NusbInterruptOut {
            inner: Arc::new(PipeInner::new(
                ep,
                address,
                self.inner.disconnected.clone(),
                nusb_endpoint_cancel::<Interrupt, Out>,
            )),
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
        // nusb::Interface::set_alt_setting takes &self and returns an owned future.
        let fut = {
            let g = self
                .inner
                .claim
                .lock()
                .map_err(|_| UsbError::Backend("interface mutex poisoned".into()))?;
            let iface = g.iface.as_ref().ok_or(UsbError::Disconnected)?;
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

    async fn detach_kernel_driver(&self) -> Result<()> {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        #[cfg(target_os = "linux")]
        {
            self.inner
                .dev
                .dev
                .detach_kernel_driver(self.inner.number)
                .map_err(map_nusb_error)
        }
        #[cfg(not(target_os = "linux"))]
        {
            let _ = self;
            Err(UsbError::Unsupported(
                "detach_kernel_driver is only supported on Linux",
            ))
        }
    }

    async fn attach_kernel_driver(&self) -> Result<()> {
        if self.inner.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        #[cfg(target_os = "linux")]
        {
            self.inner
                .dev
                .dev
                .attach_kernel_driver(self.inner.number)
                .map_err(map_nusb_error)
        }
        #[cfg(not(target_os = "linux"))]
        {
            let _ = self;
            Err(UsbError::Unsupported(
                "attach_kernel_driver is only supported on Linux",
            ))
        }
    }

    fn release(&self) {
        if let Ok(mut g) = self.inner.claim.lock() {
            if g.user_owned {
                // Dropping the interface releases it in nusb.
                g.iface.take();
                g.user_owned = false;
            }
        }
    }
}

impl Drop for NusbInterfaceHandle {
    fn drop(&mut self) {
        self.release();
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
    cancel_tx: tokio::sync::watch::Sender<u64>,
    cancel_fn: fn(&mut E),
    // Serializes transfers on this endpoint (a dropped future releases it).
    serial: tokio::sync::Mutex<()>,
}

impl<E> PipeInner<E> {
    fn new(endpoint: E, address: u8, disconnected: Arc<AtomicBool>, cancel_fn: fn(&mut E)) -> Self {
        Self {
            endpoint: StdMutex::new(endpoint),
            address,
            disconnected,
            cancel_tx: tokio::sync::watch::channel(0).0,
            cancel_fn,
            serial: tokio::sync::Mutex::new(()),
        }
    }

    fn cancel_endpoint(&self) {
        match self.endpoint.lock() {
            Ok(mut ep) => (self.cancel_fn)(&mut ep),
            Err(poisoned) => {
                let mut ep = poisoned.into_inner();
                (self.cancel_fn)(&mut ep);
            }
        }
    }

    fn cancel_all(&self) {
        self.cancel_tx.send_modify(|g| *g = g.wrapping_add(1));
        self.cancel_endpoint();
    }
}

impl<E> Drop for PipeInner<E> {
    fn drop(&mut self) {
        self.cancel_all();
    }
}

fn nusb_endpoint_cancel<EpType, Dir>(ep: &mut nusb::Endpoint<EpType, Dir>)
where
    EpType: BulkOrInterrupt,
    Dir: EndpointDirection,
{
    if ep.pending() > 0 {
        ep.cancel_all();
    }
}

struct SubmitGuard<E> {
    inner: Arc<PipeInner<E>>,
    armed: bool,
}

impl<E> Drop for SubmitGuard<E> {
    fn drop(&mut self) {
        if self.armed {
            self.inner.cancel_all();
        }
    }
}

/// Per-transfer cancellation token for the nusb backend.
#[derive(Clone)]
pub struct NusbCancelToken<E> {
    inner: Arc<PipeInner<E>>,
}

impl<E: Send + Sync + 'static> TransferCancel for NusbCancelToken<E> {
    fn cancel(&self) {
        self.inner.cancel_all();
    }
}

fn lock_endpoint<E>(endpoint: &StdMutex<E>) -> std::sync::MutexGuard<'_, E> {
    endpoint.lock().unwrap_or_else(|e| e.into_inner())
}

async fn drain_pending<EpType, Dir>(endpoint: &StdMutex<nusb::Endpoint<EpType, Dir>>)
where
    EpType: BulkOrInterrupt,
    Dir: EndpointDirection,
{
    poll_fn(|cx| {
        let mut ep = lock_endpoint(endpoint);
        while ep.pending() > 0 {
            match ep.poll_next_complete(cx) {
                Poll::Ready(completion) => drop(completion),
                Poll::Pending => return Poll::Pending,
            }
        }
        Poll::Ready(())
    })
    .await;
}

async fn wait_completion<EpType, Dir>(
    endpoint: &StdMutex<nusb::Endpoint<EpType, Dir>>,
) -> Completion
where
    EpType: BulkOrInterrupt,
    Dir: EndpointDirection,
{
    poll_fn(|cx| {
        let mut ep = lock_endpoint(endpoint);
        ep.poll_next_complete(cx)
    })
    .await
}

async fn submit_nusb<EpType, Dir>(
    inner: &Arc<PipeInner<nusb::Endpoint<EpType, Dir>>>,
    mut buf: Vec<u8>,
    timeout: Duration,
) -> (Vec<u8>, Result<usize>)
where
    EpType: BulkOrInterrupt,
    Dir: EndpointDirection,
{
    if inner.disconnected.load(Ordering::Acquire) {
        return (buf, Err(UsbError::Disconnected));
    }

    let _permit = inner.serial.lock().await;
    if inner.disconnected.load(Ordering::Acquire) {
        return (buf, Err(UsbError::Disconnected));
    }

    // Drain completions left behind by a previously cancelled/dropped transfer
    // before submitting a new one.
    let had_pending = {
        let mut ep = lock_endpoint(&inner.endpoint);
        if ep.pending() > 0 {
            (inner.cancel_fn)(&mut ep);
            true
        } else {
            false
        }
    };
    if had_pending {
        match tokio::time::timeout(Duration::from_secs(2), drain_pending(&inner.endpoint)).await {
            Ok(()) => {}
            Err(_) => {
                return (
                    buf,
                    Err(UsbError::Backend(
                        "timed out draining cancelled transfers".into(),
                    )),
                );
            }
        }
        if inner.disconnected.load(Ordering::Acquire) {
            return (buf, Err(UsbError::Disconnected));
        }
    }

    let is_in = Dir::DIR == NusbDirection::In;
    let original_len = buf.len();
    if is_in && original_len == 0 {
        return (buf, Ok(0));
    }

    let mut cancel_rx = inner.cancel_tx.subscribe();
    let deadline = tokio::time::Instant::now().checked_add(timeout);
    let mut guard = SubmitGuard {
        inner: inner.clone(),
        armed: false,
    };

    {
        let mut ep = lock_endpoint(&inner.endpoint);
        if is_in {
            let max_packet = ep.max_packet_size().max(1);
            let requested = original_len.div_ceil(max_packet).saturating_mul(max_packet);
            if requested > buf.len() {
                buf.resize(requested, 0);
            }
            let mut b = Buffer::from(buf);
            b.set_requested_len(requested);
            ep.submit(b);
        } else {
            let b = Buffer::from(buf);
            ep.submit(b);
        }
        guard.armed = true;
    }

    let mut cancelled = false;
    let mut timed_out = false;
    let completion = loop {
        let complete = wait_completion(&inner.endpoint);
        if !cancelled && !timed_out {
            tokio::select! {
                biased;
                c = complete => break c,
                changed = cancel_rx.changed() => {
                    if changed.is_ok() {
                        cancelled = true;
                        inner.cancel_endpoint();
                    }
                }
                _ = async {
                    match deadline {
                        Some(d) => tokio::time::sleep_until(d).await,
                        None => core::future::pending::<()>().await,
                    }
                } => {
                    timed_out = true;
                    inner.cancel_endpoint();
                }
            }
        } else {
            // The transfer was cancelled/timed out. Wait briefly for the
            // completion so the endpoint queue is clean and the buffer is
            // recovered; if the platform does not deliver it promptly, leave
            // it for the next submit to drain.
            match tokio::time::timeout(Duration::from_secs(2), complete).await {
                Ok(c) => break c,
                Err(_) => {
                    guard.armed = false;
                    let err = if timed_out && !cancelled {
                        UsbError::Timeout(timeout)
                    } else {
                        UsbError::Cancelled
                    };
                    return (Vec::new(), Err(err));
                }
            }
        }
    };
    guard.armed = false;

    let status = completion.status;
    let actual_len = completion.actual_len;
    let mut out = completion.buffer.into_vec();
    if is_in {
        if actual_len <= original_len {
            if out.len() < actual_len {
                out.resize(actual_len, 0);
            }
            out.truncate(original_len);
            out.resize(original_len, 0);
        } else {
            out.truncate(original_len);
            out.resize(original_len, 0);
        }
    } else if out.len() != original_len {
        out.resize(original_len, 0);
    }

    match status {
        Ok(()) if is_in && actual_len > original_len => (
            out,
            Err(UsbError::Protocol(format!(
                "IN transfer overflow: received {actual_len} bytes into {original_len}-byte buffer"
            ))),
        ),
        Ok(()) => (out, Ok(actual_len)),
        Err(e) => {
            let err = if matches!(e, TransferError::Cancelled) {
                if timed_out && !cancelled {
                    UsbError::Timeout(timeout)
                } else {
                    UsbError::Cancelled
                }
            } else {
                map_transfer_error(e, inner.address)
            };
            if matches!(err, UsbError::Disconnected) {
                inner.disconnected.store(true, Ordering::Release);
            }
            (out, Err(err))
        }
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
        submit_nusb(&self.inner, buf, timeout).await
    }
    fn cancel_all(&self) {
        self.inner.cancel_all();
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
        submit_nusb(&self.inner, buf, timeout).await
    }
    fn cancel_all(&self) {
        self.inner.cancel_all();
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
        submit_nusb(&self.inner, buf, timeout).await
    }
    fn cancel_all(&self) {
        self.inner.cancel_all();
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
        submit_nusb(&self.inner, buf, timeout).await
    }
    fn cancel_all(&self) {
        self.inner.cancel_all();
    }
}

/// nusb hotplug watch.
pub struct NusbHotplugWatch {
    watch: nusb::hotplug::HotplugWatch,
    filters: Vec<DeviceFilter>,
    /// Maps nusb's opaque device id to the runtime [`DeviceId`] and whether
    /// the device matched the configured filters.
    known: HashMap<nusb::DeviceId, (DeviceId, bool)>,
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
            match ev {
                nusb::hotplug::HotplugEvent::Connected(info) => {
                    let runtime = map_device_info(&info);
                    let matched =
                        self.filters.is_empty() || self.filters.iter().any(|f| f.matches(&runtime));
                    self.known.insert(info.id(), (runtime.id.clone(), matched));
                    if matched {
                        return Some(HotplugEvent::Arrived(runtime));
                    }
                }
                nusb::hotplug::HotplugEvent::Disconnected(id) => {
                    if let Some((runtime_id, matched)) = self.known.remove(&id) {
                        if matched {
                            return Some(HotplugEvent::Left(runtime_id));
                        }
                    }
                }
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
