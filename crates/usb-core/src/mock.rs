use crate::backend::{
    Backend, BulkInPipe, BulkOutPipe, DeviceHandle, HotplugWatch as HotplugWatchTrait,
    InterfaceHandle, InterruptInPipe, InterruptOutPipe, IsoInPipe, IsoOutPipe, NoopCancel,
};
use crate::control::ControlSetup;
use crate::descriptors::{
    ConfigDescriptor, DeviceDescriptor, Dir, EndpointDescriptor, InterfaceDescriptor, TransferKind,
};
use crate::device::{DeviceId, DeviceInfo, Speed};
use crate::error::{Result, UsbError};
use crate::hotplug::{DeviceFilter, HotplugEvent};
use crate::iso::{IsoInBuffer, IsoOutBuffer, IsoPacketStatus};
use core::time::Duration;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use tokio::sync::{Notify, broadcast};

/// A mock backend.
#[derive(Clone, Default)]
pub struct MockBackend {
    state: Arc<Mutex<MockState>>,
}

#[derive(Default)]
struct MockState {
    devices: Vec<MockDevice>,
    next_key: u64,
    hotplug_tx: Option<broadcast::Sender<HotplugEvent>>,
}

impl MockBackend {
    /// Create an empty mock backend.
    pub fn new() -> Self {
        let (tx, _) = broadcast::channel(64);
        Self {
            state: Arc::new(Mutex::new(MockState {
                devices: Vec::new(),
                next_key: 1,
                hotplug_tx: Some(tx),
            })),
        }
    }

    /// Add a device and emit an `Arrived` event.
    pub fn add_device(&self, mut device: MockDevice) -> DeviceId {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        let key = st.next_key;
        st.next_key += 1;
        device.info.id.backend_key = key;
        device.info.id.bus = 1;
        device.info.id.address = key as u8;
        let id = device.info.id.clone();
        let info = device.info.clone();
        st.devices.push(device);
        if let Some(tx) = &st.hotplug_tx {
            let _ = tx.send(HotplugEvent::Arrived(info));
        }
        id
    }

    /// Remove a device and emit a `Left` event.
    pub fn remove_device(&self, id: &DeviceId) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.devices.retain(|d| &d.info.id != id);
        if let Some(tx) = &st.hotplug_tx {
            let _ = tx.send(HotplugEvent::Left(id.clone()));
        }
    }
}

impl Backend for MockBackend {
    type Device = MockDeviceHandle;
    type Hotplug = MockHotplugWatch;

    async fn enumerate(&self) -> Result<Vec<DeviceInfo>> {
        let st = self.state.lock().expect("mock mutex poisoned");
        Ok(st.devices.iter().map(|d| d.info.clone()).collect())
    }

    async fn open(&self, id: &DeviceId) -> Result<Self::Device> {
        let st = self.state.lock().expect("mock mutex poisoned");
        let dev = st
            .devices
            .iter()
            .find(|d| &d.info.id == id)
            .cloned()
            .ok_or(UsbError::NotFound("mock device id"))?;
        let cached_id = dev.info.id.clone();
        let cached_desc = dev.descriptor.clone();
        let cached_info = dev.info.clone();
        Ok(MockDeviceHandle {
            backend: self.clone(),
            inner: Arc::new(Mutex::new(MockDeviceRuntime {
                info: dev.info,
                descriptor: dev.descriptor,
                active_config: dev.active_config,
                control_in_responses: dev.control_in_responses,
                control_out_log: Vec::new(),
                disconnected: false,
            })),
            cached_id,
            cached_desc,
            cached_info,
        })
    }

    fn watch(&self, filters: Vec<DeviceFilter>) -> Result<Self::Hotplug> {
        let rx = {
            let st = self.state.lock().expect("mock mutex poisoned");
            st.hotplug_tx
                .as_ref()
                .ok_or(UsbError::Unsupported("hotplug not available"))?
                .subscribe()
        };
        Ok(MockHotplugWatch { rx, filters })
    }
}

/// A mock device description used to seed the backend.
#[derive(Clone)]
pub struct MockDevice {
    info: DeviceInfo,
    descriptor: DeviceDescriptor,
    active_config: u8,
    control_in_responses: VecDeque<Vec<u8>>,
}

impl MockDevice {
    /// Create a simple mock USB device.
    pub fn new(vid: u16, pid: u16, configs: Vec<ConfigDescriptor>) -> Self {
        let info = DeviceInfo {
            id: DeviceId {
                bus: 0,
                address: 0,
                port_path: Default::default(),
                backend_key: 0,
            },
            vid,
            pid,
            speed: Speed::Full,
            manufacturer: Some("Mock".into()),
            product: Some("Mock Device".into()),
            serial: Some("0001".into()),
            class: 0,
            configs,
        };
        let descriptor = DeviceDescriptor {
            id_vendor: vid,
            id_product: pid,
            bcd_device: 0x0100,
            device_class: 0,
            device_subclass: 0,
            device_protocol: 0,
            max_packet_size0: 64,
            num_configurations: 1,
        };
        Self {
            info,
            descriptor,
            active_config: 1,
            control_in_responses: VecDeque::new(),
        }
    }

    /// Queue a control-IN response payload.
    pub fn push_control_in_response(mut self, data: impl Into<Vec<u8>>) -> Self {
        self.control_in_responses.push_back(data.into());
        self
    }
}

struct MockDeviceRuntime {
    info: DeviceInfo,
    #[allow(dead_code)]
    descriptor: DeviceDescriptor,
    active_config: u8,
    control_in_responses: VecDeque<Vec<u8>>,
    control_out_log: Vec<(ControlSetup, Vec<u8>)>,
    disconnected: bool,
}

/// Open mock device handle.
#[derive(Clone)]
pub struct MockDeviceHandle {
    #[allow(dead_code)]
    backend: MockBackend,
    inner: Arc<Mutex<MockDeviceRuntime>>,
    cached_id: DeviceId,
    cached_desc: DeviceDescriptor,
    cached_info: DeviceInfo,
}

impl DeviceHandle for MockDeviceHandle {
    type Backend = MockBackend;
    type Interface = MockInterfaceHandle;

    fn id(&self) -> &DeviceId {
        &self.cached_id
    }

    fn device_descriptor(&self) -> &DeviceDescriptor {
        &self.cached_desc
    }

    fn info(&self) -> &DeviceInfo {
        &self.cached_info
    }

    async fn active_configuration(&self) -> Result<u8> {
        let st = self.inner.lock().expect("mock mutex poisoned");
        if st.disconnected {
            return Err(UsbError::Disconnected);
        }
        Ok(st.active_config)
    }

    async fn set_configuration(&self, configuration: u8) -> Result<()> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.disconnected {
            return Err(UsbError::Disconnected);
        }
        st.active_config = configuration;
        Ok(())
    }

    async fn claim_interface(&self, interface: u8, alt_setting: u8) -> Result<Self::Interface> {
        let st = self.inner.lock().expect("mock mutex poisoned");
        if st.disconnected {
            return Err(UsbError::Disconnected);
        }
        let cfg = st
            .info
            .configs
            .iter()
            .find(|c| c.configuration_value == st.active_config)
            .ok_or(UsbError::NoConfiguration(st.active_config))?;
        let desc = cfg
            .interfaces
            .iter()
            .find(|i| i.number == interface && i.alt_setting == alt_setting)
            .cloned()
            .ok_or(UsbError::NoInterface {
                iface: interface,
                alt: alt_setting,
            })?;
        drop(st);
        Ok(MockInterfaceHandle {
            number: interface,
            alt: alt_setting,
            desc,
            device: self.inner.clone(),
            released: Arc::new(Mutex::new(false)),
        })
    }

    async fn control_in(&self, _setup: ControlSetup, _timeout: Duration) -> Result<Vec<u8>> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.disconnected {
            return Err(UsbError::Disconnected);
        }
        st.control_in_responses
            .pop_front()
            .ok_or_else(|| UsbError::Protocol("mock has no queued control-in response".into()))
    }

    async fn control_out(
        &self,
        setup: ControlSetup,
        data: &[u8],
        _timeout: Duration,
    ) -> Result<usize> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.disconnected {
            return Err(UsbError::Disconnected);
        }
        st.control_out_log.push((setup, data.to_vec()));
        Ok(data.len())
    }
}

/// Open mock interface handle.
pub struct MockInterfaceHandle {
    number: u8,
    alt: u8,
    desc: InterfaceDescriptor,
    #[allow(dead_code)]
    device: Arc<Mutex<MockDeviceRuntime>>,
    released: Arc<Mutex<bool>>,
}

impl InterfaceHandle for MockInterfaceHandle {
    type Backend = MockBackend;
    type BulkIn = MockBulkInPipe;
    type BulkOut = MockBulkOutPipe;
    type InterruptIn = MockInterruptInPipe;
    type InterruptOut = MockInterruptOutPipe;
    type IsoIn = MockIsoInPipe;
    type IsoOut = MockIsoOutPipe;

    fn number(&self) -> u8 {
        self.number
    }
    fn alt_setting(&self) -> u8 {
        self.alt
    }

    fn bulk_in(&self, address: u8, _max_packet: u16) -> Result<Self::BulkIn> {
        ensure_ep(&self.desc, address, TransferKind::Bulk, Dir::In)?;
        Ok(MockBulkInPipe::new(address))
    }
    fn bulk_out(&self, address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        ensure_ep(&self.desc, address, TransferKind::Bulk, Dir::Out)?;
        Ok(MockBulkOutPipe::new(address))
    }
    fn interrupt_in(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        ensure_ep(&self.desc, address, TransferKind::Interrupt, Dir::In)?;
        Ok(MockInterruptInPipe::new(address))
    }
    fn interrupt_out(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        ensure_ep(&self.desc, address, TransferKind::Interrupt, Dir::Out)?;
        Ok(MockInterruptOutPipe::new(address))
    }
    fn iso_in(
        &self,
        address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoIn> {
        ensure_ep(&self.desc, address, TransferKind::Isochronous, Dir::In)?;
        Ok(MockIsoInPipe::new(address))
    }
    fn iso_out(
        &self,
        address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoOut> {
        ensure_ep(&self.desc, address, TransferKind::Isochronous, Dir::Out)?;
        Ok(MockIsoOutPipe::new(address))
    }

    async fn clear_halt(&self, _address: u8) -> Result<()> {
        Ok(())
    }
    async fn set_alt_setting(&self, _alt: u8) -> Result<()> {
        Ok(())
    }
    fn release(&self) {
        *self.released.lock().expect("mock mutex poisoned") = true;
    }
}

fn ensure_ep(desc: &InterfaceDescriptor, addr: u8, kind: TransferKind, dir: Dir) -> Result<()> {
    if desc.endpoints.iter().any(|e| e.matches(addr, kind, dir)) {
        Ok(())
    } else {
        Err(UsbError::NoEndpoint { addr })
    }
}

struct PipeState {
    queue: VecDeque<Vec<u8>>,
    cancelled: bool,
    notify: Arc<Notify>,
}

/// Mock bulk IN pipe. Feed data with [`MockBulkInPipe::push`].
#[derive(Clone)]
pub struct MockBulkInPipe {
    addr: u8,
    state: Arc<Mutex<PipeState>>,
}
impl MockBulkInPipe {
    fn new(addr: u8) -> Self {
        Self {
            addr,
            state: Arc::new(Mutex::new(PipeState {
                queue: VecDeque::new(),
                cancelled: false,
                notify: Arc::new(Notify::new()),
            })),
        }
    }
    /// Push data that the next read will return.
    pub fn push(&self, data: impl Into<Vec<u8>>) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.queue.push_back(data.into());
        st.notify.notify_one();
    }
}
impl BulkInPipe for MockBulkInPipe {
    type Cancel = crate::backend::NoopCancel;
    async fn submit(&self, mut buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        loop {
            let notify = {
                let mut st = self.state.lock().expect("mock mutex poisoned");
                if st.cancelled {
                    return (buf, Err(UsbError::Cancelled));
                }
                if let Some(data) = st.queue.pop_front() {
                    let n = data.len().min(buf.len());
                    buf[..n].copy_from_slice(&data[..n]);
                    return (buf, Ok(n));
                }
                st.notify.clone()
            };
            notify.notified().await;
        }
    }
    fn cancel_all(&self) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.cancelled = true;
        st.notify.notify_waiters();
        let _ = self.addr;
    }
}

/// Mock bulk OUT pipe. Captures written data.
#[derive(Clone)]
pub struct MockBulkOutPipe {
    #[allow(dead_code)]
    addr: u8,
    log: Arc<Mutex<Vec<Vec<u8>>>>,
    cancelled: Arc<Mutex<bool>>,
}
impl MockBulkOutPipe {
    fn new(addr: u8) -> Self {
        Self {
            addr,
            log: Arc::new(Mutex::new(Vec::new())),
            cancelled: Arc::new(Mutex::new(false)),
        }
    }
    /// Inspect written payloads.
    pub fn writes(&self) -> Vec<Vec<u8>> {
        self.log.lock().expect("mock mutex poisoned").clone()
    }
}
impl BulkOutPipe for MockBulkOutPipe {
    type Cancel = crate::backend::NoopCancel;
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if *self.cancelled.lock().expect("mock mutex poisoned") {
            return (buf, Err(UsbError::Cancelled));
        }
        let n = buf.len();
        self.log
            .lock()
            .expect("mock mutex poisoned")
            .push(buf.clone());
        (buf, Ok(n))
    }
    fn cancel_all(&self) {
        *self.cancelled.lock().expect("mock mutex poisoned") = true;
    }
}

/// Mock interrupt IN pipe.
#[derive(Clone)]
pub struct MockInterruptInPipe {
    _addr: u8,
    state: Arc<Mutex<PipeState>>,
}
impl MockInterruptInPipe {
    fn new(addr: u8) -> Self {
        Self {
            _addr: addr,
            state: Arc::new(Mutex::new(PipeState {
                queue: VecDeque::new(),
                cancelled: false,
                notify: Arc::new(Notify::new()),
            })),
        }
    }
}
impl InterruptInPipe for MockInterruptInPipe {
    type Cancel = crate::backend::NoopCancel;
    async fn submit(&self, mut buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        loop {
            let notify = {
                let mut st = self.state.lock().expect("mock mutex poisoned");
                if st.cancelled {
                    return (buf, Err(UsbError::Cancelled));
                }
                if let Some(data) = st.queue.pop_front() {
                    let n = data.len().min(buf.len());
                    buf[..n].copy_from_slice(&data[..n]);
                    return (buf, Ok(n));
                }
                st.notify.clone()
            };
            notify.notified().await;
        }
    }
    fn cancel_all(&self) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.cancelled = true;
        st.notify.notify_waiters();
    }
}

/// Mock interrupt OUT pipe.
#[derive(Clone)]
pub struct MockInterruptOutPipe {
    _addr: u8,
    cancelled: Arc<Mutex<bool>>,
}
impl MockInterruptOutPipe {
    fn new(addr: u8) -> Self {
        Self {
            _addr: addr,
            cancelled: Arc::new(Mutex::new(false)),
        }
    }
}
impl InterruptOutPipe for MockInterruptOutPipe {
    type Cancel = crate::backend::NoopCancel;
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if *self.cancelled.lock().expect("mock mutex poisoned") {
            return (buf, Err(UsbError::Cancelled));
        }
        let n = buf.len();
        (buf, Ok(n))
    }
    fn cancel_all(&self) {
        *self.cancelled.lock().expect("mock mutex poisoned") = true;
    }
}

/// Mock hotplug watch.
pub struct MockHotplugWatch {
    rx: broadcast::Receiver<HotplugEvent>,
    filters: Vec<DeviceFilter>,
}

impl HotplugWatchTrait for MockHotplugWatch {
    async fn next(&mut self) -> Option<HotplugEvent> {
        loop {
            match self.rx.recv().await {
                Ok(ev) => {
                    let matches = self.filters.is_empty()
                        || self.filters.iter().any(|f| match &ev {
                            HotplugEvent::Arrived(info) => f.matches(info),
                            HotplugEvent::Left(_) => true,
                        });
                    if matches {
                        return Some(ev);
                    }
                }
                Err(broadcast::error::RecvError::Lagged(_)) => continue,
                Err(broadcast::error::RecvError::Closed) => return None,
            }
        }
    }
}

/// Helper to build a single-config, single-interface device with the given endpoints.
pub fn simple_device(vid: u16, pid: u16, endpoints: Vec<EndpointDescriptor>) -> MockDevice {
    let config = ConfigDescriptor {
        configuration_value: 1,
        attributes: 0x80,
        max_power_ma: 100,
        interfaces: vec![InterfaceDescriptor {
            number: 0,
            alt_setting: 0,
            class: 0xff,
            subclass: 0,
            protocol: 0,
            endpoints,
        }],
    };
    MockDevice::new(vid, pid, vec![config])
}

/// Convenience endpoint descriptor constructor.
pub fn ep(address: u8, kind: TransferKind, dir: Dir, max_packet_size: u16) -> EndpointDescriptor {
    EndpointDescriptor {
        address,
        kind,
        direction: dir,
        max_packet_size,
        interval: 0,
    }
}

impl crate::endpoint::Endpoint<MockBackend, crate::endpoint::Bulk, crate::endpoint::In> {
    /// Access the underlying mock bulk IN pipe (test utility).
    pub fn mock_pipe(&self) -> MockBulkInPipe {
        match self.pipe_ref() {
            crate::endpoint::PipeInner::BulkIn(p) => p.clone(),
            _ => panic!("wrong pipe kind"),
        }
    }
}

impl crate::endpoint::Endpoint<MockBackend, crate::endpoint::Bulk, crate::endpoint::Out> {
    /// Access the underlying mock bulk OUT pipe (test utility).
    pub fn mock_pipe(&self) -> MockBulkOutPipe {
        match self.pipe_ref() {
            crate::endpoint::PipeInner::BulkOut(p) => p.clone(),
            _ => panic!("wrong pipe kind"),
        }
    }
}

struct IsoInPipeState {
    /// Queue of per-packet (status, payload) for the next submitted buffer.
    frames: VecDeque<Vec<(IsoPacketStatus, Vec<u8>)>>,
    cancelled: bool,
    notify: Arc<Notify>,
}

/// Mock isochronous IN pipe.
///
/// Push a frame with [`Self::push_frame`]; each submit consumes one frame and fills
/// the provided `IsoInBuffer`.
#[derive(Clone)]
pub struct MockIsoInPipe {
    _addr: u8,
    state: Arc<Mutex<IsoInPipeState>>,
}

impl MockIsoInPipe {
    fn new(addr: u8) -> Self {
        Self {
            _addr: addr,
            state: Arc::new(Mutex::new(IsoInPipeState {
                frames: VecDeque::new(),
                cancelled: false,
                notify: Arc::new(Notify::new()),
            })),
        }
    }

    /// Enqueue one frame. Each entry maps to a packet in order.
    pub fn push_frame(&self, packets: Vec<(IsoPacketStatus, Vec<u8>)>) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.frames.push_back(packets);
        st.notify.notify_one();
    }
}

impl IsoInPipe for MockIsoInPipe {
    type Cancel = NoopCancel;
    async fn submit(&self, mut buf: IsoInBuffer, _timeout: Duration) -> (IsoInBuffer, Result<()>) {
        loop {
            let notify = {
                let mut st = self.state.lock().expect("mock mutex poisoned");
                if st.cancelled {
                    st.cancelled = false;
                    for p in buf.packets_mut() {
                        p.actual_len = 0;
                        p.status = IsoPacketStatus::Cancelled;
                    }
                    return (buf, Err(UsbError::Cancelled));
                }
                if let Some(frame) = st.frames.pop_front() {
                    for (i, (status, data)) in frame.into_iter().enumerate() {
                        if i >= buf.packets().len() {
                            break;
                        }
                        let (offset, requested_len) = {
                            let p = &buf.packets()[i];
                            (p.offset, p.requested_len)
                        };
                        let n = data.len().min(requested_len);
                        let start = offset;
                        let end = start + n;
                        if end <= buf.data_mut().len() {
                            buf.data_mut()[start..end].copy_from_slice(&data[..n]);
                        }
                        let p = &mut buf.packets_mut()[i];
                        p.actual_len = n;
                        p.status = status;
                    }
                    return (buf, Ok(()));
                }
                st.notify.clone()
            };
            notify.notified().await;
        }
    }
    fn cancel_all(&self) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.cancelled = true;
        st.notify.notify_waiters();
    }
}

struct IsoOutPipeState {
    /// Captured submitted frames: per-packet (status, payload_len, payload).
    frames: VecDeque<Vec<(IsoPacketStatus, usize, Vec<u8>)>>,
    cancelled: bool,
    notify: Arc<Notify>,
}

/// Mock isochronous OUT pipe.
#[derive(Clone)]
pub struct MockIsoOutPipe {
    _addr: u8,
    state: Arc<Mutex<IsoOutPipeState>>,
}

impl MockIsoOutPipe {
    fn new(addr: u8) -> Self {
        Self {
            _addr: addr,
            state: Arc::new(Mutex::new(IsoOutPipeState {
                frames: VecDeque::new(),
                cancelled: false,
                notify: Arc::new(Notify::new()),
            })),
        }
    }

    /// Pop next captured frame (for assertions).
    pub fn pop_frame(&self) -> Option<Vec<(IsoPacketStatus, usize, Vec<u8>)>> {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.frames.pop_front()
    }
}

impl IsoOutPipe for MockIsoOutPipe {
    type Cancel = NoopCancel;
    async fn submit(
        &self,
        mut buf: IsoOutBuffer,
        _timeout: Duration,
    ) -> (IsoOutBuffer, Result<()>) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        if st.cancelled {
            st.cancelled = false;
            for p in buf.packets_mut() {
                p.actual_len = 0;
                p.status = IsoPacketStatus::Cancelled;
            }
            return (buf, Err(UsbError::Cancelled));
        }
        let mut frame = Vec::new();
        let packet_count = buf.packets().len();
        for i in 0..packet_count {
            let (offset, requested_len) = {
                let p = &buf.packets()[i];
                (p.offset, p.requested_len)
            };
            let start = offset.min(buf.data().len());
            let end = start.saturating_add(requested_len).min(buf.data().len());
            let payload = buf.data()[start..end].to_vec();
            let actual_len = payload.len();
            let status = IsoPacketStatus::Ok;
            let p = &mut buf.packets_mut()[i];
            p.actual_len = actual_len;
            p.status = status;
            frame.push((status, actual_len, payload));
        }
        st.frames.push_back(frame);
        st.notify.notify_one();
        (buf, Ok(()))
    }
    fn cancel_all(&self) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.cancelled = true;
        st.notify.notify_waiters();
    }
}

impl crate::endpoint::Endpoint<MockBackend, crate::endpoint::Isochronous, crate::endpoint::In> {
    /// Access the underlying mock ISO IN pipe (test utility).
    pub fn mock_pipe(&self) -> MockIsoInPipe {
        match self.pipe_ref() {
            crate::endpoint::PipeInner::IsoIn(p) => p.clone(),
            _ => panic!("wrong pipe kind"),
        }
    }
}

impl crate::endpoint::Endpoint<MockBackend, crate::endpoint::Isochronous, crate::endpoint::Out> {
    /// Access the underlying mock ISO OUT pipe (test utility).
    pub fn mock_pipe(&self) -> MockIsoOutPipe {
        match self.pipe_ref() {
            crate::endpoint::PipeInner::IsoOut(p) => p.clone(),
            _ => panic!("wrong pipe kind"),
        }
    }
}
