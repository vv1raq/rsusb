//! `rusb` (libusb) backend.
//!
//! libusb is largely synchronous, so control operations run on a blocking
//! pool (`tokio::task::spawn_blocking`). Bulk/interrupt transfers use libusb
//! async transfers driven by a dedicated event thread so they can be cancelled
//! per-transfer via `libusb_cancel_transfer`.
#![allow(unsafe_code)]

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
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicPtr, Ordering};
use std::sync::{Arc, Mutex as StdMutex};
use std::thread;

fn map_speed(s: rusb::Speed) -> Speed {
    match s {
        rusb::Speed::Low => Speed::Low,
        rusb::Speed::Full => Speed::Full,
        rusb::Speed::High => Speed::High,
        rusb::Speed::Super => Speed::Super,
        rusb::Speed::SuperPlus => Speed::SuperPlus,
        _ => Speed::Unknown,
    }
}

fn map_rusb_err(e: rusb::Error) -> UsbError {
    match e {
        rusb::Error::Timeout => UsbError::Timeout(Duration::from_secs(0)),
        rusb::Error::Pipe => UsbError::Stall { endpoint: 0 },
        rusb::Error::NoDevice | rusb::Error::NotFound => UsbError::Disconnected,
        rusb::Error::Busy => UsbError::Busy(0),
        rusb::Error::Access => UsbError::Access,
        rusb::Error::InvalidParam => UsbError::Protocol("invalid parameter".into()),
        rusb::Error::NotSupported => UsbError::Unsupported("libusb: not supported"),
        rusb::Error::Overflow => UsbError::Protocol("libusb overflow".into()),
        rusb::Error::Interrupted => UsbError::Cancelled,
        rusb::Error::Io => UsbError::Backend("libusb I/O error".into()),
        other => UsbError::Backend(format!("libusb: {other}")),
    }
}

fn map_rusb_err_ctx(e: rusb::Error, timeout: Duration, endpoint: u8) -> UsbError {
    match e {
        rusb::Error::Timeout => UsbError::Timeout(timeout),
        rusb::Error::Pipe => UsbError::Stall { endpoint },
        rusb::Error::NoDevice => UsbError::Disconnected,
        rusb::Error::NotFound => UsbError::NotFound("libusb: not found"),
        rusb::Error::Busy => UsbError::Busy(endpoint),
        rusb::Error::Access => UsbError::Access,
        rusb::Error::InvalidParam => UsbError::Protocol("invalid parameter".into()),
        rusb::Error::NotSupported => UsbError::Unsupported("libusb: not supported"),
        rusb::Error::Overflow => UsbError::Protocol("libusb overflow".into()),
        rusb::Error::Interrupted => UsbError::Cancelled,
        rusb::Error::Io => UsbError::Backend("libusb I/O error".into()),
        other => UsbError::Backend(format!("libusb: {other}")),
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

fn port_path(dev: &rusb::Device<rusb::GlobalContext>) -> smallvec::SmallVec<[u8; 8]> {
    dev.port_numbers().unwrap_or_default().into_iter().collect()
}

fn make_device_id(dev: &rusb::Device<rusb::GlobalContext>) -> DeviceId {
    let bus = dev.bus_number();
    let address = dev.address();
    let pp = port_path(dev);
    let dd = dev.device_descriptor().ok();
    let (vid, pid) = dd
        .as_ref()
        .map(|d| (d.vendor_id(), d.product_id()))
        .unwrap_or((0, 0));
    let pp_str = pp
        .iter()
        .map(|b| b.to_string())
        .collect::<Vec<_>>()
        .join(".");
    // Runtime id must be computable without opening the device (which may be
    // claimed by us or another process) and must stay stable across hotplug polls.
    let backend_key = hash_id(&[
        &bus.to_string(),
        &address.to_string(),
        &pp_str,
        &format!("{vid:04x}"),
        &format!("{pid:04x}"),
    ]);
    DeviceId {
        bus,
        address,
        port_path: pp,
        backend_key,
    }
}

fn read_ascii_string(
    handle: &rusb::DeviceHandle<rusb::GlobalContext>,
    index: u8,
) -> Option<String> {
    if index == 0 {
        return None;
    }
    // Prefer ASCII helper (simple and widely supported).
    if let Ok(s) = handle.read_string_descriptor_ascii(index) {
        let s = s.trim().to_string();
        if !s.is_empty() {
            return Some(s);
        }
    }
    // Fallback: read via first reported language.
    let timeout = Duration::from_millis(250);
    let langs = handle.read_languages(timeout).ok()?;
    let lang = langs.first().cloned()?;
    let s = handle.read_string_descriptor(lang, index, timeout).ok()?;
    let s = s.trim().to_string();
    if s.is_empty() { None } else { Some(s) }
}

fn build_descriptors(
    dev: &rusb::Device<rusb::GlobalContext>,
) -> Result<(DeviceDescriptor, Vec<ConfigDescriptor>)> {
    let dd = dev
        .device_descriptor()
        .map_err(|e| UsbError::Backend(format!("device descriptor: {e}")))?;
    let dv = dd.device_version();
    let bcd_device =
        ((u16::from(dv.major())) << 8) | ((u16::from(dv.minor())) << 4) | u16::from(dv.sub_minor());
    let device_descriptor = DeviceDescriptor {
        id_vendor: dd.vendor_id(),
        id_product: dd.product_id(),
        bcd_device,
        device_class: dd.class_code(),
        device_subclass: dd.sub_class_code(),
        device_protocol: dd.protocol_code(),
        max_packet_size0: dd.max_packet_size(),
        num_configurations: dd.num_configurations(),
    };
    let mut configs = Vec::new();
    for i in 0..dd.num_configurations() {
        let cfg = match dev.config_descriptor(i) {
            Ok(c) => c,
            Err(_) => continue,
        };
        let mut interfaces = Vec::new();
        for intf in cfg.interfaces() {
            for alt in intf.descriptors() {
                let mut endpoints = Vec::new();
                for ep in alt.endpoint_descriptors() {
                    let direction = match ep.direction() {
                        rusb::Direction::In => Dir::In,
                        rusb::Direction::Out => Dir::Out,
                    };
                    let kind = match ep.transfer_type() {
                        rusb::TransferType::Control => TransferKind::Control,
                        rusb::TransferType::Isochronous => TransferKind::Isochronous,
                        rusb::TransferType::Bulk => TransferKind::Bulk,
                        rusb::TransferType::Interrupt => TransferKind::Interrupt,
                    };
                    endpoints.push(EndpointDescriptor {
                        address: ep.address(),
                        kind,
                        direction,
                        max_packet_size: ep.max_packet_size(),
                        interval: ep.interval(),
                    });
                }
                interfaces.push(InterfaceDescriptor {
                    number: alt.interface_number(),
                    alt_setting: alt.setting_number(),
                    class: alt.class_code(),
                    subclass: alt.sub_class_code(),
                    protocol: alt.protocol_code(),
                    endpoints,
                });
            }
        }
        configs.push(ConfigDescriptor {
            configuration_value: cfg.number(),
            attributes: 0x80, // rusb 0.9 doesn't expose bmAttributes directly; safe default.
            max_power_ma: cfg.max_power() * 2,
            interfaces,
        });
    }
    Ok((device_descriptor, configs))
}

fn build_device_info(dev: &rusb::Device<rusb::GlobalContext>) -> Result<DeviceInfo> {
    let dd = dev
        .device_descriptor()
        .map_err(|e| UsbError::Backend(format!("device descriptor: {e}")))?;
    let (manufacturer, product, serial) = match dev.open() {
        Ok(h) => {
            let m = dd
                .manufacturer_string_index()
                .and_then(|i| read_ascii_string(&h, i));
            let p = dd
                .product_string_index()
                .and_then(|i| read_ascii_string(&h, i));
            let s = dd
                .serial_number_string_index()
                .and_then(|i| read_ascii_string(&h, i));
            (m, p, s)
        }
        Err(_) => (None, None, None),
    };
    let id = make_device_id(dev);
    let (_descriptor, configs) = build_descriptors(dev)?;
    Ok(DeviceInfo {
        id,
        vid: dd.vendor_id(),
        pid: dd.product_id(),
        speed: map_speed(dev.speed()),
        manufacturer,
        product,
        serial,
        class: dd.class_code(),
        configs,
    })
}

fn find_rusb_device(id: &DeviceId) -> Result<rusb::Device<rusb::GlobalContext>> {
    let list = rusb::devices().map_err(|e| UsbError::Backend(format!("list devices: {e}")))?;
    for dev in list.iter() {
        let cand = make_device_id(&dev);
        if &cand == id || cand.backend_key == id.backend_key {
            return Ok(dev);
        }
    }
    Err(UsbError::NotFound("device id not present (disconnected?)"))
}

/* -------------------------------------------------------------------------- */
/* libusb event loop (default context)                                        */
/* -------------------------------------------------------------------------- */

static EVENT_LOOP: std::sync::OnceLock<EventLoop> = std::sync::OnceLock::new();

struct EventLoop {
    _running: Arc<AtomicBool>,
    event_thread: thread::ThreadId,
}

fn ensure_event_loop() {
    EVENT_LOOP.get_or_init(|| {
        let running = Arc::new(AtomicBool::new(true));
        let r = running.clone();
        let handle = thread::Builder::new()
            .name("rusb-libusb-events".into())
            .spawn(move || {
                while r.load(Ordering::Acquire) {
                    let mut tv = libc::timeval {
                        tv_sec: 0,
                        tv_usec: 100_000,
                    };
                    // NULL context => libusb default context (used by rusb::GlobalContext).
                    let rc = unsafe {
                        rusb::ffi::libusb_handle_events_timeout_completed(
                            std::ptr::null_mut(),
                            &mut tv as *mut _,
                            std::ptr::null_mut(),
                        )
                    };
                    if rc < 0 {
                        // Back off on persistent errors to avoid a hot loop.
                        thread::sleep(Duration::from_millis(20));
                    }
                }
            })
            .expect("spawn libusb event loop thread");
        EventLoop {
            _running: running,
            event_thread: handle.thread().id(),
        }
    });
}

fn is_event_thread() -> bool {
    EVENT_LOOP
        .get()
        .is_some_and(|e| e.event_thread == thread::current().id())
}

fn interrupt_event_loop() {
    unsafe { rusb::ffi::libusb_interrupt_event_handler(std::ptr::null_mut()) };
}

/* -------------------------------------------------------------------------- */
/* Async transfer plumbing                                                    */
/* -------------------------------------------------------------------------- */

/// Shared ownership of an allocated `libusb_transfer`.
///
/// The transfer is freed only when the last reference (completion callback or
/// cancel token) goes away. This guarantees `libusb_cancel_transfer` can never
/// race with `libusb_free_transfer`.
#[derive(Debug)]
struct TransferSlot {
    ptr: AtomicPtr<rusb::ffi::libusb_transfer>,
    done: AtomicBool,
}

impl TransferSlot {
    fn new(ptr: *mut rusb::ffi::libusb_transfer) -> Self {
        Self {
            ptr: AtomicPtr::new(ptr),
            done: AtomicBool::new(false),
        }
    }
}

impl Drop for TransferSlot {
    fn drop(&mut self) {
        let ptr = *self.ptr.get_mut();
        if !ptr.is_null() {
            unsafe { rusb::ffi::libusb_free_transfer(ptr) };
        }
    }
}

struct TransferState {
    sender: Option<tokio::sync::oneshot::Sender<(Vec<u8>, Result<usize>)>>,
    buf: Vec<u8>,
    endpoint: u8,
    timeout: Duration,
    slot: Arc<TransferSlot>,
    // Keep the device handle alive until the callback has run.
    _dev: Arc<RusbDeviceInner>,
}

extern "system" fn transfer_cb(transfer: *mut rusb::ffi::libusb_transfer) {
    unsafe {
        if transfer.is_null() {
            return;
        }
        let state_ptr = (*transfer).user_data as *mut TransferState;
        if state_ptr.is_null() {
            return;
        }
        let mut state = Box::from_raw(state_ptr);
        state.slot.done.store(true, Ordering::Release);

        let status = (*transfer).status;
        let actual = (*transfer).actual_length as usize;
        let endpoint = state.endpoint;
        let timeout = state.timeout;

        let res = match status {
            s if s == rusb::constants::LIBUSB_TRANSFER_COMPLETED => Ok(actual.min(state.buf.len())),
            s if s == rusb::constants::LIBUSB_TRANSFER_CANCELLED => Err(UsbError::Cancelled),
            s if s == rusb::constants::LIBUSB_TRANSFER_ERROR => {
                Err(UsbError::Backend("libusb transfer error".into()))
            }
            s if s == rusb::constants::LIBUSB_TRANSFER_TIMED_OUT => Err(UsbError::Timeout(timeout)),
            s if s == rusb::constants::LIBUSB_TRANSFER_STALL => Err(UsbError::Stall { endpoint }),
            s if s == rusb::constants::LIBUSB_TRANSFER_NO_DEVICE => Err(UsbError::Disconnected),
            s if s == rusb::constants::LIBUSB_TRANSFER_OVERFLOW => {
                Err(UsbError::Protocol("transfer overflow".into()))
            }
            other => Err(UsbError::Backend(format!(
                "libusb transfer status: {other}"
            ))),
        };

        let buf = std::mem::take(&mut state.buf);
        if let Some(tx) = state.sender.take() {
            let _ = tx.send((buf, res));
        }
        // `state` drops here, releasing its references to the slot and device.
    }
}

fn duration_to_millis(timeout: Duration) -> u32 {
    let ms = timeout.as_millis();
    if ms == 0 {
        0
    } else if ms > u128::from(u32::MAX) {
        u32::MAX
    } else {
        ms as u32
    }
}

/// Per-transfer cancellation token for rusb async transfers.
#[derive(Clone, Debug)]
pub struct RusbCancelToken {
    slot: Arc<TransferSlot>,
}

impl TransferCancel for RusbCancelToken {
    fn cancel(&self) {
        if self.slot.done.load(Ordering::Acquire) {
            return;
        }
        let ptr = self.slot.ptr.load(Ordering::Acquire);
        if ptr.is_null() {
            return;
        }
        // Safe against completion: the TransferSlot keeps the allocation alive
        // until all token references are dropped.
        let _ = unsafe { rusb::ffi::libusb_cancel_transfer(ptr) };
        interrupt_event_loop();
    }
}

fn fail_transfer(state_ptr: *mut TransferState, slot: &TransferSlot, err: UsbError) {
    let transfer = slot.ptr.swap(std::ptr::null_mut(), Ordering::AcqRel);
    if !transfer.is_null() {
        unsafe { rusb::ffi::libusb_free_transfer(transfer) };
    }
    unsafe {
        let mut st = Box::from_raw(state_ptr);
        let buf = std::mem::take(&mut st.buf);
        if let Some(tx) = st.sender.take() {
            let _ = tx.send((buf, Err(err)));
        }
    }
}

type RusbTransferHandle = (
    tokio::sync::oneshot::Receiver<(Vec<u8>, Result<usize>)>,
    RusbCancelToken,
);

fn submit_async_transfer(
    dev: &Arc<RusbDeviceInner>,
    endpoint: u8,
    transfer_type: u8,
    mut buf: Vec<u8>,
    timeout: Duration,
) -> RusbTransferHandle {
    let (tx, rx) = tokio::sync::oneshot::channel();

    if dev.disconnected.load(Ordering::Acquire) {
        let slot = Arc::new(TransferSlot::new(std::ptr::null_mut()));
        slot.done.store(true, Ordering::Release);
        let _ = tx.send((buf, Err(UsbError::Disconnected)));
        return (rx, RusbCancelToken { slot });
    }

    ensure_event_loop();

    let transfer = unsafe { rusb::ffi::libusb_alloc_transfer(0) };
    if transfer.is_null() {
        let slot = Arc::new(TransferSlot::new(std::ptr::null_mut()));
        slot.done.store(true, Ordering::Release);
        let _ = tx.send((
            buf,
            Err(UsbError::Backend("libusb_alloc_transfer failed".into())),
        ));
        return (rx, RusbCancelToken { slot });
    }

    let slot = Arc::new(TransferSlot::new(transfer));
    let token = RusbCancelToken { slot: slot.clone() };

    let len = buf.len();
    let buf_ptr = buf.as_mut_ptr();

    let state = Box::new(TransferState {
        sender: Some(tx),
        buf,
        endpoint,
        timeout,
        slot: slot.clone(),
        _dev: dev.clone(),
    });
    let state_ptr = Box::into_raw(state);

    let dev_handle = {
        let g = match dev.handle.lock() {
            Ok(g) => g,
            Err(_) => {
                fail_transfer(
                    state_ptr,
                    &slot,
                    UsbError::Backend("device mutex poisoned".into()),
                );
                return (rx, token);
            }
        };
        match g.as_ref() {
            Some(h) => h.as_raw(),
            None => {
                drop(g);
                fail_transfer(state_ptr, &slot, UsbError::Disconnected);
                return (rx, token);
            }
        }
    };

    unsafe {
        (*transfer).dev_handle = dev_handle;
        (*transfer).endpoint = endpoint;
        (*transfer).transfer_type = transfer_type;
        (*transfer).timeout = duration_to_millis(timeout);
        (*transfer).buffer = buf_ptr;
        (*transfer).length = len as i32;
        (*transfer).callback = transfer_cb;
        (*transfer).user_data = state_ptr as *mut c_void;
        (*transfer).num_iso_packets = 0;
    }

    let rc = unsafe { rusb::ffi::libusb_submit_transfer(transfer) };
    if rc < 0 {
        let err = match rc {
            rusb::constants::LIBUSB_ERROR_NO_DEVICE => UsbError::Disconnected,
            rusb::constants::LIBUSB_ERROR_BUSY => UsbError::Busy(endpoint),
            rusb::constants::LIBUSB_ERROR_INVALID_PARAM => {
                UsbError::Protocol("invalid transfer parameter".into())
            }
            rusb::constants::LIBUSB_ERROR_PIPE => UsbError::Stall { endpoint },
            rusb::constants::LIBUSB_ERROR_NOT_SUPPORTED => {
                UsbError::Unsupported("transfer not supported")
            }
            _ => UsbError::Backend(format!("libusb_submit_transfer: {rc}")),
        };
        slot.done.store(true, Ordering::Release);
        fail_transfer(state_ptr, &slot, err);
        return (rx, token);
    }

    (rx, token)
}
/* -------------------------------------------------------------------------- */
/* Backend                                                                    */
/* -------------------------------------------------------------------------- */

/// libusb-based backend.
#[derive(Debug, Clone, Default)]
pub struct RusbBackend;

impl RusbBackend {
    /// Create the backend.
    pub fn new() -> Result<Self> {
        // Ensure libusb is usable and the event loop is ready for async transfers.
        let _ = rusb::devices().map_err(|e| UsbError::Backend(format!("libusb init/list: {e}")))?;
        ensure_event_loop();
        Ok(Self)
    }
}

impl Backend for RusbBackend {
    type Device = RusbDeviceHandle;
    type Hotplug = RusbHotplugWatch;

    fn capabilities(&self) -> crate::backend::BackendCapabilities {
        crate::backend::BackendCapabilities {
            enumerate: true,
            hotplug: false, // legacy backend watch is polling/minimal; not parity-grade hotplug
            control: true,
            bulk: true,
            interrupt: true,
            isochronous: false, // not implemented yet
            reset_device: true,
            clear_halt: true,
        }
    }

    async fn enumerate(&self) -> Result<Vec<DeviceInfo>> {
        tokio::task::spawn_blocking(|| {
            let list =
                rusb::devices().map_err(|e| UsbError::Backend(format!("list devices: {e}")))?;
            let mut out = Vec::new();
            for dev in list.iter() {
                match build_device_info(&dev) {
                    Ok(info) => out.push(info),
                    Err(_) => {
                        // Skip devices we can't fully describe (permission/bad descriptor),
                        // but don't fail the whole enumeration.
                    }
                }
            }
            Ok(out)
        })
        .await
        .map_err(|e| UsbError::Backend(format!("enumerate task join: {e}")))?
    }

    async fn open(&self, id: &DeviceId) -> Result<Self::Device> {
        let id = id.clone();
        tokio::task::spawn_blocking(move || {
            let dev = find_rusb_device(&id)?;
            let handle = dev.open().map_err(|e| match e {
                rusb::Error::Access => UsbError::Access,
                rusb::Error::NoDevice => UsbError::Disconnected,
                rusb::Error::Busy => UsbError::Busy(0),
                other => map_rusb_err(other),
            })?;
            let (descriptor, _configs) = build_descriptors(&dev)?;
            let info = build_device_info(&dev)?;
            // Preserve the requested id if it matches logically (serial may be None in one view).
            let mut final_info = info;
            if final_info.id.backend_key == id.backend_key {
                final_info.id = id.clone();
            }
            Ok(RusbDeviceHandle {
                inner: Arc::new(RusbDeviceInner {
                    handle: StdMutex::new(Some(handle)),
                    id: final_info.id.clone(),
                    descriptor,
                    info: final_info,
                    disconnected: AtomicBool::new(false),
                }),
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("open task join: {e}")))?
    }

    fn watch(&self, filters: Vec<DeviceFilter>) -> Result<Self::Hotplug> {
        let mut known = std::collections::HashMap::new();
        for d in rusb::devices()
            .map_err(|e| UsbError::Backend(format!("list devices: {e}")))?
            .iter()
        {
            if let Ok(info) = build_device_info(&d) {
                known.insert(info.id.clone(), info);
            }
        }
        let matched = known
            .iter()
            .filter(|(_, info)| filters.is_empty() || filters.iter().any(|f| f.matches(info)))
            .map(|(id, _)| id.clone())
            .collect::<std::collections::HashSet<_>>();
        Ok(RusbHotplugWatch {
            filters,
            known,
            matched,
            pending: std::collections::VecDeque::new(),
        })
    }
}

/* -------------------------------------------------------------------------- */
/* Device                                                                     */
/* -------------------------------------------------------------------------- */

struct RusbDeviceInner {
    handle: StdMutex<Option<rusb::DeviceHandle<rusb::GlobalContext>>>,
    id: DeviceId,
    descriptor: DeviceDescriptor,
    info: DeviceInfo,
    disconnected: AtomicBool,
}

impl RusbDeviceInner {
    fn with_handle<T>(
        &self,
        f: impl FnOnce(&rusb::DeviceHandle<rusb::GlobalContext>) -> Result<T>,
    ) -> Result<T> {
        if self.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        let g = self
            .handle
            .lock()
            .map_err(|_| UsbError::Backend("device mutex poisoned".into()))?;
        let h = g.as_ref().ok_or(UsbError::Disconnected)?;
        f(h)
    }
}

impl Drop for RusbDeviceInner {
    fn drop(&mut self) {
        let handle = match self.handle.get_mut() {
            Ok(g) => g.take(),
            Err(e) => e.into_inner().take(),
        };
        if let Some(handle) = handle {
            if is_event_thread() {
                // Never close a libusb handle from inside the libusb event loop
                // thread (callbacks); offload the close to a short-lived thread.
                let _ = thread::Builder::new()
                    .name("rusb-handle-close".into())
                    .spawn(move || drop(handle));
            } else {
                drop(handle);
            }
        }
    }
}

/// rusb device handle.
#[derive(Clone)]
pub struct RusbDeviceHandle {
    inner: Arc<RusbDeviceInner>,
}

impl std::fmt::Debug for RusbDeviceHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RusbDeviceHandle")
            .field("id", &self.inner.id)
            .finish()
    }
}

impl DeviceHandle for RusbDeviceHandle {
    type Backend = RusbBackend;
    type Interface = RusbInterfaceHandle;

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
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.with_handle(|h| {
                h.active_configuration()
                    .map_err(|e| map_rusb_err_ctx(e, Duration::from_secs(1), 0))
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("active_configuration task join: {e}")))?
    }

    async fn set_configuration(&self, configuration: u8) -> Result<()> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.with_handle(|h| {
                h.set_active_configuration(configuration)
                    .map_err(|e| match e {
                        rusb::Error::NotFound => UsbError::NoConfiguration(configuration),
                        rusb::Error::Busy => UsbError::Busy(0),
                        rusb::Error::NoDevice => {
                            inner.disconnected.store(true, Ordering::Release);
                            UsbError::Disconnected
                        }
                        other => map_rusb_err(other),
                    })
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("set_configuration task join: {e}")))?
    }

    async fn claim_interface(&self, interface: u8, alt_setting: u8) -> Result<Self::Interface> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.with_handle(|h| {
                // Detach kernel driver if attached (best-effort, mainly Linux).
                #[cfg(any(target_os = "linux", target_os = "macos"))]
                {
                    if h.kernel_driver_active(interface).unwrap_or(false) {
                        let _ = h.detach_kernel_driver(interface);
                    }
                }
                h.claim_interface(interface).map_err(|e| match e {
                    rusb::Error::NotFound => UsbError::NoInterface {
                        iface: interface,
                        alt: alt_setting,
                    },
                    rusb::Error::Busy => UsbError::Busy(interface),
                    rusb::Error::NoDevice => {
                        inner.disconnected.store(true, Ordering::Release);
                        UsbError::Disconnected
                    }
                    rusb::Error::Access => UsbError::Access,
                    other => map_rusb_err(other),
                })?;
                if alt_setting != 0 {
                    h.set_alternate_setting(interface, alt_setting)
                        .map_err(|e| match e {
                            rusb::Error::NotFound => UsbError::NoInterface {
                                iface: interface,
                                alt: alt_setting,
                            },
                            rusb::Error::NoDevice => {
                                inner.disconnected.store(true, Ordering::Release);
                                UsbError::Disconnected
                            }
                            other => map_rusb_err(other),
                        })?;
                }
                Ok(())
            })?;

            Ok(RusbInterfaceHandle {
                inner: Arc::new(RusbInterfaceInner {
                    dev: inner,
                    number: interface,
                    alt_setting: StdMutex::new(alt_setting),
                    claimed: AtomicBool::new(true),
                }),
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("claim_interface task join: {e}")))?
    }

    async fn control_in(&self, setup: ControlSetup, timeout: Duration) -> Result<Vec<u8>> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.with_handle(|h| {
                let mut buf = vec![0u8; usize::from(setup.length)];
                let n = h
                    .read_control(
                        setup.request_type,
                        setup.request,
                        setup.value,
                        setup.index,
                        &mut buf,
                        timeout,
                    )
                    .map_err(|e| map_rusb_err_ctx(e, timeout, 0))?;
                buf.truncate(n);
                Ok(buf)
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("control_in task join: {e}")))?
    }

    async fn control_out(
        &self,
        setup: ControlSetup,
        data: &[u8],
        timeout: Duration,
    ) -> Result<usize> {
        let inner = self.inner.clone();
        let data = data.to_vec();
        tokio::task::spawn_blocking(move || {
            inner.with_handle(|h| {
                let n = h
                    .write_control(
                        setup.request_type,
                        setup.request,
                        setup.value,
                        setup.index,
                        &data,
                        timeout,
                    )
                    .map_err(|e| map_rusb_err_ctx(e, timeout, 0))?;
                Ok(n)
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("control_out task join: {e}")))?
    }

    async fn reset_device(&self) -> Result<()> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.with_handle(|h| {
                h.reset().map_err(map_rusb_err)?;
                inner.disconnected.store(true, Ordering::Release);
                Ok(())
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("reset_device task join: {e}")))?
    }
}
/* -------------------------------------------------------------------------- */
/* Interface                                                                  */
/* -------------------------------------------------------------------------- */

struct RusbInterfaceInner {
    dev: Arc<RusbDeviceInner>,
    number: u8,
    alt_setting: StdMutex<u8>,
    claimed: AtomicBool,
}

/// rusb interface handle.
pub struct RusbInterfaceHandle {
    inner: Arc<RusbInterfaceInner>,
}

impl std::fmt::Debug for RusbInterfaceHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RusbInterfaceHandle")
            .field("number", &self.inner.number)
            .finish()
    }
}

impl RusbInterfaceHandle {
    fn check_connected(&self) -> Result<()> {
        if self.inner.dev.disconnected.load(Ordering::Acquire) {
            return Err(UsbError::Disconnected);
        }
        Ok(())
    }
}

impl InterfaceHandle for RusbInterfaceHandle {
    type Backend = RusbBackend;
    type BulkIn = RusbBulkInPipe;
    type BulkOut = RusbBulkOutPipe;
    type InterruptIn = RusbInterruptInPipe;
    type InterruptOut = RusbInterruptOutPipe;
    type IsoIn = RusbIsoIn;
    type IsoOut = RusbIsoOut;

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
        self.check_connected()?;
        Ok(RusbBulkInPipe {
            inner: Arc::new(PipeInner::new(
                self.inner.dev.clone(),
                address,
                TransferKind::Bulk,
            )),
        })
    }

    fn bulk_out(&self, address: u8, _max_packet: u16) -> Result<Self::BulkOut> {
        self.check_connected()?;
        Ok(RusbBulkOutPipe {
            inner: Arc::new(PipeInner::new(
                self.inner.dev.clone(),
                address,
                TransferKind::Bulk,
            )),
        })
    }

    fn interrupt_in(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptIn> {
        self.check_connected()?;
        Ok(RusbInterruptInPipe {
            inner: Arc::new(PipeInner::new(
                self.inner.dev.clone(),
                address,
                TransferKind::Interrupt,
            )),
        })
    }

    fn interrupt_out(&self, address: u8, _max_packet: u16) -> Result<Self::InterruptOut> {
        self.check_connected()?;
        Ok(RusbInterruptOutPipe {
            inner: Arc::new(PipeInner::new(
                self.inner.dev.clone(),
                address,
                TransferKind::Interrupt,
            )),
        })
    }

    fn iso_in(
        &self,
        _address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoIn> {
        Err(UsbError::Unsupported(
            "rusb backend does not support isochronous endpoints yet",
        ))
    }

    fn iso_out(
        &self,
        _address: u8,
        _max_packet: u16,
        _packets_per_urb: usize,
    ) -> Result<Self::IsoOut> {
        Err(UsbError::Unsupported(
            "rusb backend does not support isochronous endpoints yet",
        ))
    }

    async fn clear_halt(&self, address: u8) -> Result<()> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.dev.with_handle(|h| {
                h.clear_halt(address).map_err(|e| match e {
                    rusb::Error::NoDevice => {
                        inner.dev.disconnected.store(true, Ordering::Release);
                        UsbError::Disconnected
                    }
                    rusb::Error::NotFound => UsbError::NoEndpoint { addr: address },
                    other => map_rusb_err_ctx(other, Duration::from_secs(1), address),
                })
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("clear_halt task join: {e}")))?
    }

    async fn set_alt_setting(&self, alt: u8) -> Result<()> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.dev.with_handle(|h| {
                h.set_alternate_setting(inner.number, alt)
                    .map_err(|e| match e {
                        rusb::Error::NoDevice => {
                            inner.dev.disconnected.store(true, Ordering::Release);
                            UsbError::Disconnected
                        }
                        rusb::Error::NotFound => UsbError::NoInterface {
                            iface: inner.number,
                            alt,
                        },
                        other => map_rusb_err(other),
                    })?;
                *inner.alt_setting.lock().unwrap_or_else(|e| e.into_inner()) = alt;
                Ok(())
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("set_alt_setting task join: {e}")))?
    }

    async fn detach_kernel_driver(&self) -> Result<()> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.dev.with_handle(|h| {
                #[cfg(any(target_os = "linux", target_os = "macos"))]
                {
                    match h.detach_kernel_driver(inner.number) {
                        Ok(()) | Err(rusb::Error::NotFound) => Ok(()),
                        Err(rusb::Error::NoDevice) => {
                            inner.dev.disconnected.store(true, Ordering::Release);
                            Err(UsbError::Disconnected)
                        }
                        Err(rusb::Error::NotSupported) => {
                            Err(UsbError::Unsupported("detach_kernel_driver not supported"))
                        }
                        Err(e) => Err(map_rusb_err(e)),
                    }
                }
                #[cfg(not(any(target_os = "linux", target_os = "macos")))]
                {
                    let _ = h;
                    Err(UsbError::Unsupported(
                        "detach_kernel_driver not supported on this platform",
                    ))
                }
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("detach_kernel_driver task join: {e}")))?
    }

    async fn attach_kernel_driver(&self) -> Result<()> {
        let inner = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            inner.dev.with_handle(|h| {
                #[cfg(any(target_os = "linux", target_os = "macos"))]
                {
                    match h.attach_kernel_driver(inner.number) {
                        Ok(()) | Err(rusb::Error::NotFound) => Ok(()),
                        Err(rusb::Error::NoDevice) => {
                            inner.dev.disconnected.store(true, Ordering::Release);
                            Err(UsbError::Disconnected)
                        }
                        Err(rusb::Error::NotSupported) => {
                            Err(UsbError::Unsupported("attach_kernel_driver not supported"))
                        }
                        Err(e) => Err(map_rusb_err(e)),
                    }
                }
                #[cfg(not(any(target_os = "linux", target_os = "macos")))]
                {
                    let _ = h;
                    Err(UsbError::Unsupported(
                        "attach_kernel_driver not supported on this platform",
                    ))
                }
            })
        })
        .await
        .map_err(|e| UsbError::Backend(format!("attach_kernel_driver task join: {e}")))?
    }

    fn release(&self) {
        if self.inner.claimed.swap(false, Ordering::AcqRel) {
            if let Ok(g) = self.inner.dev.handle.lock() {
                if let Some(h) = g.as_ref() {
                    let _ = h.release_interface(self.inner.number);
                }
            }
        }
    }
}

impl Drop for RusbInterfaceHandle {
    fn drop(&mut self) {
        self.release();
    }
}
/* -------------------------------------------------------------------------- */
/* Pipes                                                                      */
/* -------------------------------------------------------------------------- */

struct PipeInner {
    dev: Arc<RusbDeviceInner>,
    address: u8,
    transfer_type: u8,
    in_flight: StdMutex<Vec<RusbCancelToken>>,
}

impl PipeInner {
    fn new(dev: Arc<RusbDeviceInner>, address: u8, kind: TransferKind) -> Self {
        let transfer_type = match kind {
            TransferKind::Bulk => rusb::constants::LIBUSB_TRANSFER_TYPE_BULK,
            TransferKind::Interrupt => rusb::constants::LIBUSB_TRANSFER_TYPE_INTERRUPT,
            _ => rusb::constants::LIBUSB_TRANSFER_TYPE_BULK,
        };
        Self {
            dev,
            address,
            transfer_type,
            in_flight: StdMutex::new(Vec::new()),
        }
    }

    fn prune_locked(tokens: &mut Vec<RusbCancelToken>) {
        tokens.retain(|t| !t.slot.done.load(Ordering::Acquire));
    }

    fn register(&self, token: RusbCancelToken) {
        let mut g = self.in_flight.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut g);
        g.push(token);
    }

    fn cancel_all(&self) {
        let mut g = self.in_flight.lock().unwrap_or_else(|e| e.into_inner());
        for t in g.iter() {
            t.cancel();
        }
        g.clear();
    }
}

impl Drop for PipeInner {
    fn drop(&mut self) {
        self.cancel_all();
    }
}

struct CancelOnDropFuture {
    rx: tokio::sync::oneshot::Receiver<(Vec<u8>, Result<usize>)>,
    token: RusbCancelToken,
    done: bool,
}

impl CancelOnDropFuture {
    fn new(
        rx: tokio::sync::oneshot::Receiver<(Vec<u8>, Result<usize>)>,
        token: RusbCancelToken,
    ) -> Self {
        Self {
            rx,
            token,
            done: false,
        }
    }
}

impl std::future::Future for CancelOnDropFuture {
    type Output = (Vec<u8>, Result<usize>);

    fn poll(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Self::Output> {
        match std::pin::Pin::new(&mut self.rx).poll(cx) {
            std::task::Poll::Ready(Ok(v)) => {
                self.done = true;
                std::task::Poll::Ready(v)
            }
            std::task::Poll::Ready(Err(_canceled)) => {
                self.done = true;
                // Sender dropped unexpectedly; treat as backend error.
                std::task::Poll::Ready((
                    Vec::new(),
                    Err(UsbError::Backend(
                        "transfer completion channel closed".into(),
                    )),
                ))
            }
            std::task::Poll::Pending => std::task::Poll::Pending,
        }
    }
}

impl Drop for CancelOnDropFuture {
    fn drop(&mut self) {
        if !self.done {
            self.token.cancel();
        }
    }
}

fn submit_pipe(inner: &Arc<PipeInner>, buf: Vec<u8>, timeout: Duration) -> CancelOnDropFuture {
    if inner.dev.disconnected.load(Ordering::Acquire) {
        let (tx, rx) = tokio::sync::oneshot::channel();
        let slot = Arc::new(TransferSlot::new(std::ptr::null_mut()));
        slot.done.store(true, Ordering::Release);
        let token = RusbCancelToken { slot };
        let _ = tx.send((buf, Err(UsbError::Disconnected)));
        return CancelOnDropFuture::new(rx, token);
    }
    let (rx, token) =
        submit_async_transfer(&inner.dev, inner.address, inner.transfer_type, buf, timeout);
    inner.register(token.clone());
    CancelOnDropFuture::new(rx, token)
}

macro_rules! impl_pipe {
    ($name:ident, $trait:ident, $debug:literal) => {
        /// rusb pipe.
        pub struct $name {
            inner: Arc<PipeInner>,
        }
        impl std::fmt::Debug for $name {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.debug_struct($debug)
                    .field("address", &self.inner.address)
                    .finish()
            }
        }
        impl $trait for $name {
            type Cancel = RusbCancelToken;
            async fn submit(&self, buf: Vec<u8>, timeout: Duration) -> (Vec<u8>, Result<usize>) {
                submit_pipe(&self.inner, buf, timeout).await
            }
            fn cancel_all(&self) {
                self.inner.cancel_all();
            }
        }
    };
}

impl_pipe!(RusbBulkInPipe, BulkInPipe, "RusbBulkInPipe");
impl_pipe!(RusbBulkOutPipe, BulkOutPipe, "RusbBulkOutPipe");
impl_pipe!(RusbInterruptInPipe, InterruptInPipe, "RusbInterruptInPipe");
impl_pipe!(
    RusbInterruptOutPipe,
    InterruptOutPipe,
    "RusbInterruptOutPipe"
);
/* -------------------------------------------------------------------------- */
/* Hotplug                                                                    */
/* -------------------------------------------------------------------------- */

/// rusb hotplug watch.
///
/// Implemented as a polling watch (portable across platforms/libusb builds).
/// It emits `Arrived`/`Left` events by diffing enumerated device IDs.
pub struct RusbHotplugWatch {
    filters: Vec<DeviceFilter>,
    known: std::collections::HashMap<DeviceId, DeviceInfo>,
    matched: std::collections::HashSet<DeviceId>,
    pending: std::collections::VecDeque<HotplugEvent>,
}

impl RusbHotplugWatch {
    fn matches(&self, info: &DeviceInfo) -> bool {
        self.filters.is_empty() || self.filters.iter().any(|f| f.matches(info))
    }
}

impl std::fmt::Debug for RusbHotplugWatch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RusbHotplugWatch")
            .field("filters", &self.filters)
            .field("known", &self.known.len())
            .field("matched", &self.matched.len())
            .finish()
    }
}

impl HotplugWatch for RusbHotplugWatch {
    async fn next(&mut self) -> Option<HotplugEvent> {
        loop {
            if let Some(ev) = self.pending.pop_front() {
                return Some(ev);
            }

            let polled = tokio::task::spawn_blocking({
                // We need to poll inside blocking context? rusb::devices() is cheap but blocking.
                // We'll do it by moving a snapshot operation into spawn_blocking via a small helper.
                // But we can't move &mut self into spawn_blocking. So do the blocking part manually.
                // Instead, collect current snapshot in spawn_blocking and diff here.
                move || {
                    let list = rusb::devices()
                        .map_err(|e| UsbError::Backend(format!("list devices: {e}")))?;
                    let mut current: std::collections::HashMap<DeviceId, DeviceInfo> =
                        std::collections::HashMap::new();
                    for dev in list.iter() {
                        if let Ok(info) = build_device_info(&dev) {
                            current.insert(info.id.clone(), info);
                        }
                    }
                    Ok::<_, UsbError>(current)
                }
            })
            .await;

            let current = match polled {
                Ok(Ok(m)) => m,
                Ok(Err(_e)) => {
                    // Transient enumeration error; back off and retry.
                    tokio::time::sleep(Duration::from_millis(500)).await;
                    continue;
                }
                Err(_join) => return None,
            };

            let mut events = Vec::new();
            let mut matched = std::collections::HashSet::new();
            for (id, info) in &current {
                if self.matches(info) {
                    matched.insert(id.clone());
                    if !self.known.contains_key(id) {
                        events.push(HotplugEvent::Arrived(info.clone()));
                    }
                }
            }
            for old in self.known.keys() {
                if !current.contains_key(old) && self.matched.contains(old) {
                    events.push(HotplugEvent::Left(old.clone()));
                }
            }
            self.matched = matched;
            self.known = current;

            if !events.is_empty() {
                for ev in events {
                    self.pending.push_back(ev);
                }
                continue;
            }

            tokio::time::sleep(Duration::from_millis(500)).await;
        }
    }
}
/// Isochronous IN pipe (not supported by rusb backend yet).
#[derive(Clone, Debug)]
pub struct RusbIsoIn;
impl IsoInPipe for RusbIsoIn {
    type Cancel = RusbCancelToken;
    async fn submit(
        &self,
        buf: IsoInBuffer,
        _timeout: core::time::Duration,
    ) -> (IsoInBuffer, crate::error::Result<()>) {
        (
            buf,
            Err(UsbError::Unsupported(
                "rusb backend does not support isochronous endpoints yet",
            )),
        )
    }
    fn cancel_all(&self) {}
}

/// Isochronous OUT pipe (not supported by rusb backend yet).
#[derive(Clone, Debug)]
pub struct RusbIsoOut;
impl IsoOutPipe for RusbIsoOut {
    type Cancel = RusbCancelToken;
    async fn submit(
        &self,
        buf: IsoOutBuffer,
        _timeout: core::time::Duration,
    ) -> (IsoOutBuffer, crate::error::Result<()>) {
        (
            buf,
            Err(UsbError::Unsupported(
                "rusb backend does not support isochronous endpoints yet",
            )),
        )
    }
    fn cancel_all(&self) {}
}
