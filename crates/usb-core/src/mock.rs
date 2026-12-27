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
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use tokio::sync::{Notify, broadcast, watch};

/// A mock backend.
#[derive(Clone)]
pub struct MockBackend {
    state: Arc<Mutex<MockState>>,
}

impl Default for MockBackend {
    fn default() -> Self {
        Self::new()
    }
}

struct MockDeviceEntry {
    info: DeviceInfo,
    runtime: Arc<Mutex<MockDeviceRuntime>>,
}

struct MockState {
    devices: Vec<MockDeviceEntry>,
    /// Last known info for every device ever added, used to filter `Left` events.
    history: HashMap<DeviceId, DeviceInfo>,
    next_key: u64,
    hotplug_tx: Option<broadcast::Sender<HotplugEvent>>,
}

struct MockDeviceShared {
    disconnected: AtomicBool,
    disconnected_tx: watch::Sender<bool>,
}

impl MockDeviceShared {
    fn new() -> Self {
        let (disconnected_tx, _) = watch::channel(false);
        Self {
            disconnected: AtomicBool::new(false),
            disconnected_tx,
        }
    }

    fn disconnect(&self) {
        self.disconnected.store(true, Ordering::SeqCst);
        let _ = self.disconnected_tx.send(true);
    }

    fn is_disconnected(&self) -> bool {
        self.disconnected.load(Ordering::SeqCst)
    }
}

async fn wait_disconnected(shared: &MockDeviceShared) {
    if shared.is_disconnected() {
        return;
    }
    let mut rx = shared.disconnected_tx.subscribe();
    let _ = rx.wait_for(|disconnected| *disconnected).await;
}

impl MockBackend {
    /// Create an empty mock backend.
    pub fn new() -> Self {
        let (tx, _) = broadcast::channel(64);
        Self {
            state: Arc::new(Mutex::new(MockState {
                devices: Vec::new(),
                history: HashMap::new(),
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
        let runtime = Arc::new(Mutex::new(MockDeviceRuntime {
            info: info.clone(),
            descriptor: device.descriptor,
            active_config: device.active_config,
            control_in_responses: device.control_in_responses,
            control_out_log: Vec::new(),
            shared: Arc::new(MockDeviceShared::new()),
        }));
        st.history.insert(id.clone(), info.clone());
        st.devices.push(MockDeviceEntry {
            info: info.clone(),
            runtime,
        });
        let tx = st.hotplug_tx.clone();
        drop(st);
        if let Some(tx) = tx {
            let _ = tx.send(HotplugEvent::Arrived(info));
        }
        id
    }

    /// Remove a device and emit a `Left` event if it was present.
    ///
    /// Open device handles observe [`UsbError::Disconnected`] and pending
    /// transfers are woken up.
    pub fn remove_device(&self, id: &DeviceId) {
        let tx = {
            let mut st = self.state.lock().expect("mock mutex poisoned");
            let Some(pos) = st.devices.iter().position(|d| &d.info.id == id) else {
                return;
            };
            let entry = st.devices.remove(pos);
            {
                let runtime = entry.runtime.lock().expect("mock mutex poisoned");
                runtime.shared.disconnect();
            }
            st.hotplug_tx.clone()
        };
        if let Some(tx) = tx {
            let _ = tx.send(HotplugEvent::Left(id.clone()));
        }
    }
}

impl Backend for MockBackend {
    type Device = MockDeviceHandle;
    type Hotplug = MockHotplugWatch;

    fn capabilities(&self) -> crate::backend::BackendCapabilities {
        crate::backend::BackendCapabilities {
            enumerate: true,
            hotplug: true,
            control: true,
            bulk: true,
            interrupt: true,
            isochronous: true,
            reset_device: true,
            clear_halt: true,
        }
    }

    async fn enumerate(&self) -> Result<Vec<DeviceInfo>> {
        let st = self.state.lock().expect("mock mutex poisoned");
        Ok(st.devices.iter().map(|d| d.info.clone()).collect())
    }

    async fn open(&self, id: &DeviceId) -> Result<Self::Device> {
        let (runtime, info, descriptor) = {
            let st = self.state.lock().expect("mock mutex poisoned");
            let entry = st
                .devices
                .iter()
                .find(|d| &d.info.id == id)
                .ok_or(UsbError::NotFound("mock device id"))?;
            let runtime = entry.runtime.clone();
            let descriptor = runtime
                .lock()
                .expect("mock mutex poisoned")
                .descriptor
                .clone();
            (runtime, entry.info.clone(), descriptor)
        };
        Ok(MockDeviceHandle {
            inner: runtime,
            cached_id: info.id.clone(),
            cached_desc: descriptor,
            cached_info: info,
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
        Ok(MockHotplugWatch {
            rx,
            filters,
            state: self.state.clone(),
        })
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
    descriptor: DeviceDescriptor,
    active_config: u8,
    control_in_responses: VecDeque<Vec<u8>>,
    control_out_log: Vec<(ControlSetup, Vec<u8>)>,
    shared: Arc<MockDeviceShared>,
}

/// Open mock device handle.
#[derive(Clone)]
pub struct MockDeviceHandle {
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
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        Ok(st.active_config)
    }

    async fn set_configuration(&self, configuration: u8) -> Result<()> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        if !st
            .info
            .configs
            .iter()
            .any(|c| c.configuration_value == configuration)
        {
            return Err(UsbError::NoConfiguration(configuration));
        }
        st.active_config = configuration;
        Ok(())
    }

    async fn claim_interface(&self, interface: u8, alt_setting: u8) -> Result<Self::Interface> {
        let st = self.inner.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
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
        let shared = st.shared.clone();
        drop(st);
        Ok(MockInterfaceHandle {
            number: interface,
            alt: Mutex::new(alt_setting),
            desc,
            device: self.inner.clone(),
            shared,
        })
    }

    async fn control_in(&self, setup: ControlSetup, _timeout: Duration) -> Result<Vec<u8>> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        if setup.length == 0 {
            return Ok(Vec::new());
        }
        let mut response = st
            .control_in_responses
            .pop_front()
            .ok_or_else(|| UsbError::Protocol("mock has no queued control-in response".into()))?;
        response.truncate(usize::from(setup.length));
        Ok(response)
    }

    async fn control_out(
        &self,
        setup: ControlSetup,
        data: &[u8],
        _timeout: Duration,
    ) -> Result<usize> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        st.control_out_log.push((setup, data.to_vec()));
        Ok(data.len())
    }

    async fn reset_device(&self) -> Result<()> {
        let mut st = self.inner.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        st.active_config = 0;
        st.shared.disconnect();
        Ok(())
    }
}

/// Open mock interface handle.
pub struct MockInterfaceHandle {
    number: u8,
    alt: Mutex<u8>,
    #[allow(dead_code)]
    desc: InterfaceDescriptor,
    device: Arc<Mutex<MockDeviceRuntime>>,
    shared: Arc<MockDeviceShared>,
}

impl MockInterfaceHandle {
    fn current_descriptor(&self) -> Result<InterfaceDescriptor> {
        let st = self.device.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        let cfg = st
            .info
            .configs
            .iter()
            .find(|c| c.configuration_value == st.active_config)
            .ok_or(UsbError::NoConfiguration(st.active_config))?;
        let alt = *self.alt.lock().expect("mock mutex poisoned");
        cfg.interfaces
            .iter()
            .find(|i| i.number == self.number && i.alt_setting == alt)
            .cloned()
            .ok_or(UsbError::NoInterface {
                iface: self.number,
                alt,
            })
    }

    fn endpoint_desc(&self, address: u8, kind: TransferKind, dir: Dir) -> Result<()> {
        let desc = self.current_descriptor()?;
        ensure_ep(&desc, address, kind, dir)
    }

    fn new_bulk_in(&self, address: u8) -> Result<MockBulkInPipe> {
        Ok(MockBulkInPipe {
            addr: address,
            state: Arc::new(Mutex::new(PipeState::new())),
            shared: self.shared.clone(),
        })
    }
    fn new_bulk_out(&self, address: u8) -> Result<MockBulkOutPipe> {
        Ok(MockBulkOutPipe {
            addr: address,
            log: Arc::new(Mutex::new(Vec::new())),
            shared: self.shared.clone(),
        })
    }
    fn new_interrupt_in(&self, address: u8) -> Result<MockInterruptInPipe> {
        Ok(MockInterruptInPipe {
            addr: address,
            state: Arc::new(Mutex::new(PipeState::new())),
            shared: self.shared.clone(),
        })
    }
    fn new_interrupt_out(&self, address: u8) -> Result<MockInterruptOutPipe> {
        Ok(MockInterruptOutPipe {
            addr: address,
            shared: self.shared.clone(),
        })
    }
    fn new_iso_in(&self, address: u8) -> Result<MockIsoInPipe> {
        Ok(MockIsoInPipe {
            addr: address,
            state: Arc::new(Mutex::new(IsoInPipeState::new())),
            shared: self.shared.clone(),
        })
    }
    fn new_iso_out(&self, address: u8) -> Result<MockIsoOutPipe> {
        Ok(MockIsoOutPipe {
            addr: address,
            state: Arc::new(Mutex::new(IsoOutPipeState::new())),
            shared: self.shared.clone(),
        })
    }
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
        *self.alt.lock().expect("mock mutex poisoned")
    }

    fn bulk_in(&self, address: u8, _max_packet: u16) -> Result<Self::BulkIn> {
        self.endpoint_desc(address, TransferKind::Bulk, Dir::In)?;
        self.new_bulk_in(address)
    }
    fn bulk_out(&self, address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        self.endpoint_desc(address, TransferKind::Bulk, Dir::Out)?;
        self.new_bulk_out(address)
    }
    fn interrupt_in(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        self.endpoint_desc(address, TransferKind::Interrupt, Dir::In)?;
        self.new_interrupt_in(address)
    }
    fn interrupt_out(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        self.endpoint_desc(address, TransferKind::Interrupt, Dir::Out)?;
        self.new_interrupt_out(address)
    }
    fn iso_in(
        &self,
        address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoIn> {
        self.endpoint_desc(address, TransferKind::Isochronous, Dir::In)?;
        self.new_iso_in(address)
    }
    fn iso_out(
        &self,
        address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoOut> {
        self.endpoint_desc(address, TransferKind::Isochronous, Dir::Out)?;
        self.new_iso_out(address)
    }

    async fn clear_halt(&self, address: u8) -> Result<()> {
        let desc = self.current_descriptor()?;
        if desc.endpoints.iter().any(|e| e.address == address) {
            Ok(())
        } else {
            Err(UsbError::NoEndpoint { addr: address })
        }
    }

    async fn set_alt_setting(&self, alt: u8) -> Result<()> {
        let st = self.device.lock().expect("mock mutex poisoned");
        if st.shared.is_disconnected() {
            return Err(UsbError::Disconnected);
        }
        let cfg = st
            .info
            .configs
            .iter()
            .find(|c| c.configuration_value == st.active_config)
            .ok_or(UsbError::NoConfiguration(st.active_config))?;
        if !cfg
            .interfaces
            .iter()
            .any(|i| i.number == self.number && i.alt_setting == alt)
        {
            return Err(UsbError::NoInterface {
                iface: self.number,
                alt,
            });
        }
        drop(st);
        *self.alt.lock().expect("mock mutex poisoned") = alt;
        Ok(())
    }

    async fn detach_kernel_driver(&self) -> Result<()> {
        if self
            .device
            .lock()
            .expect("mock mutex poisoned")
            .shared
            .is_disconnected()
        {
            return Err(UsbError::Disconnected);
        }
        Err(UsbError::Unsupported(
            "detach_kernel_driver not supported by mock backend",
        ))
    }

    async fn attach_kernel_driver(&self) -> Result<()> {
        if self
            .device
            .lock()
            .expect("mock mutex poisoned")
            .shared
            .is_disconnected()
        {
            return Err(UsbError::Disconnected);
        }
        Err(UsbError::Unsupported(
            "attach_kernel_driver not supported by mock backend",
        ))
    }

    fn release(&self) {}
}

fn ensure_ep(desc: &InterfaceDescriptor, addr: u8, kind: TransferKind, dir: Dir) -> Result<()> {
    if desc.endpoints.iter().any(|e| e.matches(addr, kind, dir)) {
        Ok(())
    } else {
        Err(UsbError::NoEndpoint { addr })
    }
}

struct PipeState {
    queue: VecDeque<std::result::Result<Vec<u8>, UsbError>>,
    notify: Arc<Notify>,
    cancel: watch::Sender<u64>,
}

impl PipeState {
    fn new() -> Self {
        let (cancel, _) = watch::channel(0u64);
        Self {
            queue: VecDeque::new(),
            notify: Arc::new(Notify::new()),
            cancel,
        }
    }

    fn cancel(&self) {
        let next = self.cancel.borrow().wrapping_add(1);
        let _ = self.cancel.send(next);
    }
}

async fn submit_in(
    mut buf: Vec<u8>,
    timeout: Duration,
    state: &Mutex<PipeState>,
    shared: &MockDeviceShared,
) -> (Vec<u8>, Result<usize>) {
    if buf.is_empty() {
        return (buf, Ok(0));
    }
    let mut cancel = state
        .lock()
        .expect("mock mutex poisoned")
        .cancel
        .subscribe();
    let deadline = tokio::time::Instant::now() + timeout;
    loop {
        if shared.is_disconnected() {
            return (buf, Err(UsbError::Disconnected));
        }
        let notify = {
            let mut st = state.lock().expect("mock mutex poisoned");
            if let Some(item) = st.queue.pop_front() {
                match item {
                    Ok(data) => {
                        let n = data.len().min(buf.len());
                        buf[..n].copy_from_slice(&data[..n]);
                        return (buf, Ok(n));
                    }
                    Err(e) => return (buf, Err(e)),
                }
            }
            st.notify.clone()
        };
        tokio::select! {
            biased;
            _ = cancel.changed() => return (buf, Err(UsbError::Cancelled)),
            _ = wait_disconnected(shared) => return (buf, Err(UsbError::Disconnected)),
            _ = tokio::time::sleep_until(deadline) => {
                return (buf, Err(UsbError::Timeout(timeout)));
            }
            _ = notify.notified() => {}
        }
    }
}

/// Mock bulk IN pipe. Feed data with [`MockBulkInPipe::push`].
#[derive(Clone)]
pub struct MockBulkInPipe {
    #[allow(dead_code)]
    addr: u8,
    state: Arc<Mutex<PipeState>>,
    shared: Arc<MockDeviceShared>,
}
impl MockBulkInPipe {
    /// Push data that the next read will return.
    pub fn push(&self, data: impl Into<Vec<u8>>) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.queue.push_back(Ok(data.into()));
        st.notify.notify_one();
    }

    /// Push an error to be returned by the next IN transfer.
    pub fn push_error(&self, err: UsbError) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.queue.push_back(Err(err));
        st.notify.notify_one();
    }
}
impl BulkInPipe for MockBulkInPipe {
    type Cancel = NoopCancel;
    async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
        submit_in(buf, timeout, &self.state, &self.shared).await
    }
    fn cancel_all(&self) {
        self.state.lock().expect("mock mutex poisoned").cancel();
    }
}

/// Mock bulk OUT pipe. Captures written data.
#[derive(Clone)]
pub struct MockBulkOutPipe {
    #[allow(dead_code)]
    addr: u8,
    log: Arc<Mutex<Vec<Vec<u8>>>>,
    shared: Arc<MockDeviceShared>,
}
impl MockBulkOutPipe {
    /// Inspect written payloads.
    pub fn writes(&self) -> Vec<Vec<u8>> {
        self.log.lock().expect("mock mutex poisoned").clone()
    }
}
impl BulkOutPipe for MockBulkOutPipe {
    type Cancel = NoopCancel;
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if self.shared.is_disconnected() {
            return (buf, Err(UsbError::Disconnected));
        }
        let n = buf.len();
        self.log
            .lock()
            .expect("mock mutex poisoned")
            .push(buf.clone());
        (buf, Ok(n))
    }
    fn cancel_all(&self) {}
}

/// Mock interrupt IN pipe.
#[derive(Clone)]
pub struct MockInterruptInPipe {
    #[allow(dead_code)]
    addr: u8,
    state: Arc<Mutex<PipeState>>,
    shared: Arc<MockDeviceShared>,
}
impl InterruptInPipe for MockInterruptInPipe {
    type Cancel = NoopCancel;
    async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
        submit_in(buf, timeout, &self.state, &self.shared).await
    }
    fn cancel_all(&self) {
        self.state.lock().expect("mock mutex poisoned").cancel();
    }
}

/// Mock interrupt OUT pipe.
#[derive(Clone)]
pub struct MockInterruptOutPipe {
    #[allow(dead_code)]
    addr: u8,
    shared: Arc<MockDeviceShared>,
}
impl InterruptOutPipe for MockInterruptOutPipe {
    type Cancel = NoopCancel;
    async fn submit(&self, buf: Vec<u8>, _timeout: Duration) -> (Vec<u8>, Result<usize>) {
        if self.shared.is_disconnected() {
            return (buf, Err(UsbError::Disconnected));
        }
        let n = buf.len();
        (buf, Ok(n))
    }
    fn cancel_all(&self) {}
}

/// Mock hotplug watch.
pub struct MockHotplugWatch {
    rx: broadcast::Receiver<HotplugEvent>,
    filters: Vec<DeviceFilter>,
    state: Arc<Mutex<MockState>>,
}

impl HotplugWatchTrait for MockHotplugWatch {
    async fn next(&mut self) -> Option<HotplugEvent> {
        loop {
            match self.rx.recv().await {
                Ok(ev) => {
                    let matches = if self.filters.is_empty() {
                        true
                    } else {
                        match &ev {
                            HotplugEvent::Arrived(info) => {
                                self.filters.iter().any(|f| f.matches(info))
                            }
                            HotplugEvent::Left(id) => {
                                let st = self.state.lock().expect("mock mutex poisoned");
                                st.history.get(id).is_some_and(|info| {
                                    self.filters.iter().any(|f| f.matches(info))
                                })
                            }
                        }
                    };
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
    notify: Arc<Notify>,
    cancel: watch::Sender<u64>,
}

impl IsoInPipeState {
    fn new() -> Self {
        let (cancel, _) = watch::channel(0u64);
        Self {
            frames: VecDeque::new(),
            notify: Arc::new(Notify::new()),
            cancel,
        }
    }

    fn cancel(&self) {
        let next = self.cancel.borrow().wrapping_add(1);
        let _ = self.cancel.send(next);
    }
}

/// Mock isochronous IN pipe.
///
/// Push a frame with [`Self::push_frame`]; each submit consumes one frame and fills
/// the provided `IsoInBuffer`.
#[derive(Clone)]
pub struct MockIsoInPipe {
    #[allow(dead_code)]
    addr: u8,
    state: Arc<Mutex<IsoInPipeState>>,
    shared: Arc<MockDeviceShared>,
}

impl MockIsoInPipe {
    /// Enqueue one frame. Each entry maps to a packet in order.
    pub fn push_frame(&self, packets: Vec<(IsoPacketStatus, Vec<u8>)>) {
        let mut st = self.state.lock().expect("mock mutex poisoned");
        st.frames.push_back(packets);
        st.notify.notify_one();
    }
}

fn mark_iso_in_cancelled(buf: &mut IsoInBuffer) {
    for p in buf.packets_mut() {
        p.actual_len = 0;
        p.status = IsoPacketStatus::Cancelled;
    }
}

impl IsoInPipe for MockIsoInPipe {
    type Cancel = NoopCancel;
    async fn submit(&self, mut buf: IsoInBuffer, timeout: Duration) -> (IsoInBuffer, Result<()>) {
        let mut cancel = self
            .state
            .lock()
            .expect("mock mutex poisoned")
            .cancel
            .subscribe();
        let deadline = tokio::time::Instant::now() + timeout;
        loop {
            if self.shared.is_disconnected() {
                mark_iso_in_cancelled(&mut buf);
                return (buf, Err(UsbError::Disconnected));
            }
            let notify = {
                let mut st = self.state.lock().expect("mock mutex poisoned");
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
                        let end = offset.saturating_add(n);
                        if end <= buf.data_mut().len() {
                            buf.data_mut()[offset..end].copy_from_slice(&data[..n]);
                        }
                        let p = &mut buf.packets_mut()[i];
                        p.actual_len = n;
                        p.status = status;
                    }
                    return (buf, Ok(()));
                }
                st.notify.clone()
            };
            tokio::select! {
                biased;
                _ = cancel.changed() => {
                    mark_iso_in_cancelled(&mut buf);
                    return (buf, Err(UsbError::Cancelled));
                }
                _ = wait_disconnected(&self.shared) => {
                    mark_iso_in_cancelled(&mut buf);
                    return (buf, Err(UsbError::Disconnected));
                }
                _ = tokio::time::sleep_until(deadline) => {
                    return (buf, Err(UsbError::Timeout(timeout)));
                }
                _ = notify.notified() => {}
            }
        }
    }
    fn cancel_all(&self) {
        self.state.lock().expect("mock mutex poisoned").cancel();
    }
}

struct IsoOutPipeState {
    /// Captured submitted frames: per-packet (status, payload_len, payload).
    frames: VecDeque<Vec<(IsoPacketStatus, usize, Vec<u8>)>>,
    cancel: watch::Sender<u64>,
}

impl IsoOutPipeState {
    fn new() -> Self {
        let (cancel, _) = watch::channel(0u64);
        Self {
            frames: VecDeque::new(),
            cancel,
        }
    }
}

/// Mock isochronous OUT pipe.
#[derive(Clone)]
pub struct MockIsoOutPipe {
    #[allow(dead_code)]
    addr: u8,
    state: Arc<Mutex<IsoOutPipeState>>,
    shared: Arc<MockDeviceShared>,
}

impl MockIsoOutPipe {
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
        if self.shared.is_disconnected() {
            for p in buf.packets_mut() {
                p.actual_len = 0;
                p.status = IsoPacketStatus::Cancelled;
            }
            return (buf, Err(UsbError::Disconnected));
        }
        let mut st = self.state.lock().expect("mock mutex poisoned");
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
        (buf, Ok(()))
    }
    fn cancel_all(&self) {
        let st = self.state.lock().expect("mock mutex poisoned");
        let next = st.cancel.borrow().wrapping_add(1);
        let _ = st.cancel.send(next);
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
