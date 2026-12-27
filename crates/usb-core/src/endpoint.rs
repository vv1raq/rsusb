use crate::backend::{
    Backend, BulkInPipe, BulkOutPipe, DeviceHandle, InterfaceHandle, InterruptInPipe,
    InterruptOutPipe, IsoInPipe, IsoOutPipe,
};
use crate::descriptors::{Dir, EndpointDescriptor, TransferKind};
use crate::error::{Result, UsbError};
use crate::iso::{IsoInBuffer, IsoMissedPolicy, IsoOutBuffer, IsoPacketStatus};
use bytes::BytesMut;
use core::future::Future;
use core::marker::PhantomData;
use core::pin::Pin;
use core::time::Duration;
use std::collections::VecDeque;
use std::sync::Arc;

type Iface<B> = <<B as Backend>::Device as DeviceHandle>::Interface;

/// Bulk transfer type marker.
pub enum Bulk {}
/// Interrupt transfer type marker.
pub enum Interrupt {}
/// Isochronous transfer type marker.
pub enum Isochronous {}

/// IN direction marker.
pub enum In {}
/// OUT direction marker.
pub enum Out {}

/// Transfer type marker trait.
pub trait TransferType: Send + Sync + 'static {
    /// Descriptor transfer kind.
    const KIND: TransferKind;
}
/// Direction marker trait.
pub trait Direction: Send + Sync + 'static {
    /// Descriptor direction.
    const DIR: Dir;
}

impl TransferType for Bulk {
    const KIND: TransferKind = TransferKind::Bulk;
}
impl TransferType for Interrupt {
    const KIND: TransferKind = TransferKind::Interrupt;
}
impl TransferType for Isochronous {
    const KIND: TransferKind = TransferKind::Isochronous;
}
impl Direction for In {
    const DIR: Dir = Dir::In;
}
impl Direction for Out {
    const DIR: Dir = Dir::Out;
}

/// A validated endpoint address.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
pub struct EndpointAddr(u8);
impl EndpointAddr {
    /// Create from a raw endpoint address.
    pub const fn new(addr: u8) -> Self {
        Self(addr)
    }
    /// Raw address.
    pub const fn raw(self) -> u8 {
        self.0
    }
    /// Whether the IN bit is set.
    pub const fn is_in(self) -> bool {
        self.0 & 0x80 != 0
    }
    /// Endpoint number (low 4 bits).
    pub const fn number(self) -> u8 {
        self.0 & 0x0f
    }
}

pub(crate) enum PipeInner<B: Backend> {
    BulkIn(<Iface<B> as InterfaceHandle>::BulkIn),
    BulkOut(<Iface<B> as InterfaceHandle>::BulkOut),
    InterruptIn(<Iface<B> as InterfaceHandle>::InterruptIn),
    InterruptOut(<Iface<B> as InterfaceHandle>::InterruptOut),
    IsoIn(<Iface<B> as InterfaceHandle>::IsoIn),
    IsoOut(<Iface<B> as InterfaceHandle>::IsoOut),
}

/// A typed USB endpoint.
///
/// The type parameters prevent invalid transfer directions at compile time.
pub struct Endpoint<B: Backend, T: TransferType, D: Direction> {
    pipe: Arc<PipeInner<B>>,
    addr: EndpointAddr,
    max_packet: u16,
    _marker: PhantomData<(T, D)>,
}

impl<B: Backend, T: TransferType, D: Direction> Endpoint<B, T, D> {
    /// Endpoint address.
    pub fn address(&self) -> EndpointAddr {
        self.addr
    }
    /// Maximum packet size.
    pub fn max_packet_size(&self) -> u16 {
        self.max_packet
    }

    #[cfg(any(test, feature = "test-util"))]
    /// Access the underlying pipe (test utility).
    pub(crate) fn pipe_ref(&self) -> &PipeInner<B> {
        &self.pipe
    }
}

impl<B: Backend> Endpoint<B, Bulk, In> {
    pub(crate) fn open_typed(iface: &Arc<Iface<B>>, desc: EndpointDescriptor) -> Result<Self> {
        let pipe = iface.bulk_in(desc.address, desc.max_packet_size)?;
        Ok(Self {
            pipe: Arc::new(PipeInner::BulkIn(pipe)),
            addr: EndpointAddr(desc.address),
            max_packet: desc.max_packet_size,
            _marker: PhantomData,
        })
    }
    /// Read into `buf`, returning bytes transferred.
    pub async fn read(&self, buf: &mut [u8], timeout: Duration) -> Result<usize> {
        let owned = vec![0u8; buf.len()];
        let (owned, res) = match self.pipe.as_ref() {
            PipeInner::BulkIn(p) => p.submit(owned, timeout).await,
            _ => return Err(UsbError::Unsupported("wrong pipe type")),
        };
        let n = res?;
        buf[..n].copy_from_slice(&owned[..n]);
        Ok(n)
    }
    /// Read a single transfer into a freshly allocated buffer.
    pub async fn read_transfer(&self, max_len: usize, timeout: Duration) -> Result<BytesMut> {
        let mut buf = vec![0u8; max_len];
        let n = self.read(&mut buf, timeout).await?;
        let mut out = BytesMut::from(&buf[..n]);
        out.truncate(n);
        Ok(out)
    }
    /// Cancel all in-flight transfers on this endpoint.
    pub fn cancel(&self) {
        if let PipeInner::BulkIn(p) = self.pipe.as_ref() {
            p.cancel_all();
        }
    }
}

impl<B: Backend> Endpoint<B, Bulk, Out> {
    pub(crate) fn open_typed(iface: &Arc<Iface<B>>, desc: EndpointDescriptor) -> Result<Self> {
        let pipe = iface.bulk_out(desc.address, desc.max_packet_size)?;
        Ok(Self {
            pipe: Arc::new(PipeInner::BulkOut(pipe)),
            addr: EndpointAddr(desc.address),
            max_packet: desc.max_packet_size,
            _marker: PhantomData,
        })
    }
    /// Write `data`, returning bytes transferred.
    pub async fn write(&self, data: &[u8], timeout: Duration) -> Result<usize> {
        let owned = data.to_vec();
        let (_owned, res) = match self.pipe.as_ref() {
            PipeInner::BulkOut(p) => p.submit(owned, timeout).await,
            _ => return Err(UsbError::Unsupported("wrong pipe type")),
        };
        res
    }
    /// Write the whole buffer, chunking as needed.
    pub async fn write_all(&self, mut data: &[u8], timeout: Duration) -> Result<()> {
        while !data.is_empty() {
            let n = self.write(data, timeout).await?;
            if n == 0 {
                return Err(UsbError::Protocol("bulk OUT wrote 0 bytes".into()));
            }
            data = &data[n..];
        }
        Ok(())
    }
    /// Cancel all in-flight transfers on this endpoint.
    pub fn cancel(&self) {
        if let PipeInner::BulkOut(p) = self.pipe.as_ref() {
            p.cancel_all();
        }
    }
}

impl<B: Backend> Endpoint<B, Interrupt, In> {
    pub(crate) fn open_typed(iface: &Arc<Iface<B>>, desc: EndpointDescriptor) -> Result<Self> {
        let pipe = iface.interrupt_in(desc.address, desc.max_packet_size)?;
        Ok(Self {
            pipe: Arc::new(PipeInner::InterruptIn(pipe)),
            addr: EndpointAddr(desc.address),
            max_packet: desc.max_packet_size,
            _marker: PhantomData,
        })
    }
    /// Read an interrupt transfer.
    pub async fn read(&self, buf: &mut [u8], timeout: Duration) -> Result<usize> {
        let owned = vec![0u8; buf.len()];
        let (owned, res) = match self.pipe.as_ref() {
            PipeInner::InterruptIn(p) => p.submit(owned, timeout).await,
            _ => return Err(UsbError::Unsupported("wrong pipe type")),
        };
        let n = res?;
        buf[..n].copy_from_slice(&owned[..n]);
        Ok(n)
    }
    /// Cancel all in-flight transfers.
    pub fn cancel(&self) {
        if let PipeInner::InterruptIn(p) = self.pipe.as_ref() {
            p.cancel_all();
        }
    }
}

impl<B: Backend> Endpoint<B, Interrupt, Out> {
    pub(crate) fn open_typed(iface: &Arc<Iface<B>>, desc: EndpointDescriptor) -> Result<Self> {
        let pipe = iface.interrupt_out(desc.address, desc.max_packet_size)?;
        Ok(Self {
            pipe: Arc::new(PipeInner::InterruptOut(pipe)),
            addr: EndpointAddr(desc.address),
            max_packet: desc.max_packet_size,
            _marker: PhantomData,
        })
    }
    /// Write an interrupt transfer.
    pub async fn write(&self, data: &[u8], timeout: Duration) -> Result<usize> {
        let owned = data.to_vec();
        let (_owned, res) = match self.pipe.as_ref() {
            PipeInner::InterruptOut(p) => p.submit(owned, timeout).await,
            _ => return Err(UsbError::Unsupported("wrong pipe type")),
        };
        res
    }
    /// Cancel all in-flight transfers.
    pub fn cancel(&self) {
        if let PipeInner::InterruptOut(p) = self.pipe.as_ref() {
            p.cancel_all();
        }
    }
}

type IsoInFut = Pin<Box<dyn Future<Output = (IsoInBuffer, Result<()>)> + Send + 'static>>;

/// Ring-stream configuration for isochronous IN endpoints.
#[derive(Debug, Clone, Copy)]
pub struct IsoInStreamConfig {
    /// Number of packets per submitted URB/buffer.
    pub packets_per_urb: usize,
    /// Number of buffers kept in flight (ring depth).
    pub ring_depth: usize,
    /// Per-URB completion timeout.
    pub timeout: Duration,
    /// Policy for packets reported as missed.
    pub missed_policy: IsoMissedPolicy,
}

impl IsoInStreamConfig {
    /// Conservative defaults: 8 packets, ring depth 2, 1s timeout, report misses.
    pub fn new(packets_per_urb: usize) -> Self {
        Self {
            packets_per_urb,
            ring_depth: 2,
            timeout: Duration::from_secs(1),
            missed_policy: IsoMissedPolicy::Report,
        }
    }
}

/// Ring-stream configuration for isochronous OUT endpoints.
#[derive(Debug, Clone, Copy)]
pub struct IsoOutStreamConfig {
    /// Number of packets per submitted URB/buffer.
    pub packets_per_urb: usize,
    /// Number of buffers kept in flight (ring depth).
    pub ring_depth: usize,
    /// Per-URB completion timeout.
    pub timeout: Duration,
    /// Policy for packets reported as missed.
    pub missed_policy: IsoMissedPolicy,
}

impl IsoOutStreamConfig {
    /// Conservative defaults: 8 packets, ring depth 2, 1s timeout, report misses.
    pub fn new(packets_per_urb: usize) -> Self {
        Self {
            packets_per_urb,
            ring_depth: 2,
            timeout: Duration::from_secs(1),
            missed_policy: IsoMissedPolicy::Report,
        }
    }
}

/// A completed isochronous IN buffer.
#[derive(Debug)]
pub struct IsoInCompletion {
    /// Buffer with packet metadata and payload filled by backend.
    pub buffer: IsoInBuffer,
}

impl IsoInCompletion {
    /// Iterate over packets as (payload, status).
    pub fn iter(&self) -> impl Iterator<Item = (&[u8], IsoPacketStatus)> + '_ {
        self.buffer.iter()
    }
}

/// A completed isochronous OUT buffer.
#[derive(Debug)]
pub struct IsoOutCompletion {
    /// Buffer returned by backend (metadata updated).
    pub buffer: IsoOutBuffer,
}

impl<B: Backend> Endpoint<B, Isochronous, In> {
    pub(crate) fn open_typed(
        iface: &Arc<Iface<B>>,
        desc: EndpointDescriptor,
        packets_per_urb: usize,
    ) -> Result<Self> {
        let pipe = iface.iso_in(desc.address, desc.max_packet_size, packets_per_urb)?;
        Ok(Self {
            pipe: Arc::new(PipeInner::IsoIn(pipe)),
            addr: EndpointAddr(desc.address),
            max_packet: desc.max_packet_size,
            _marker: PhantomData,
        })
    }

    fn iso_pipe(&self) -> Result<&<Iface<B> as InterfaceHandle>::IsoIn> {
        match self.pipe.as_ref() {
            PipeInner::IsoIn(p) => Ok(p),
            _ => Err(UsbError::Unsupported("wrong pipe type")),
        }
    }

    /// Submit one isochronous IN buffer.
    pub async fn submit(&self, mut buf: IsoInBuffer, timeout: Duration) -> Result<IsoInBuffer> {
        let pipe = self.iso_pipe()?;
        buf.reset();
        let (buf, res) = pipe.submit(buf, timeout).await;
        res.map(|()| buf)
    }

    /// Start a ring-resubmitting IN stream.
    ///
    /// The stream keeps `ring_depth` buffers in flight and resubmits each
    /// completed buffer automatically, preserving fixed buffer layout.
    pub fn start_stream(&self, config: IsoInStreamConfig) -> Result<IsoInStream<B>> {
        if config.packets_per_urb == 0 || config.ring_depth == 0 {
            return Err(UsbError::Buffer(
                "iso ring requires non-zero packets_per_urb and ring_depth",
            ));
        }
        let pipe = match self.pipe.as_ref() {
            PipeInner::IsoIn(p) => p.clone(),
            _ => return Err(UsbError::Unsupported("wrong pipe type")),
        };
        let mut stream = IsoInStream {
            pipe,
            timeout: config.timeout,
            missed_policy: config.missed_policy,
            inflight: VecDeque::new(),
            stopped: false,
        };
        for _ in 0..config.ring_depth {
            let buf = IsoInBuffer::new(config.packets_per_urb, self.max_packet as usize)?;
            stream.enqueue(buf);
        }
        Ok(stream)
    }

    /// Cancel all in-flight transfers.
    pub fn cancel(&self) {
        if let PipeInner::IsoIn(p) = self.pipe.as_ref() {
            p.cancel_all();
        }
    }
}

/// Asynchronous isochronous IN ring stream.
///
/// Keeps a fixed number of buffers in flight. Completed buffers are returned to
/// the caller; call [`recycle`](Self::recycle) to resubmit a buffer (zero
/// reallocation, fixed layout preserved). Missed packets are handled according
/// to [`IsoMissedPolicy`].
pub struct IsoInStream<B: Backend> {
    pipe: <Iface<B> as InterfaceHandle>::IsoIn,
    timeout: Duration,
    missed_policy: IsoMissedPolicy,
    inflight: VecDeque<IsoInFut>,
    stopped: bool,
}

impl<B: Backend> IsoInStream<B> {
    fn enqueue(&mut self, mut buf: IsoInBuffer) {
        buf.reset();
        let pipe = self.pipe.clone();
        let timeout = self.timeout;
        let fut = Box::pin(async move { pipe.submit(buf, timeout).await });
        self.inflight.push_back(fut);
    }

    /// Recycle a previously completed buffer back into the ring (no realloc).
    pub fn recycle(&mut self, buf: IsoInBuffer) {
        if !self.stopped {
            self.enqueue(buf);
        }
    }

    /// Number of buffers currently in flight.
    pub fn inflight(&self) -> usize {
        self.inflight.len()
    }

    /// Receive next completed buffer.
    ///
    /// On success the buffer is removed from the ring; call [`recycle`](Self::recycle)
    /// after processing to keep the ring full. On non-fatal transfer errors the
    /// buffer is automatically resubmitted.
    pub async fn next_completion(&mut self) -> Result<IsoInCompletion> {
        if self.stopped {
            return Err(UsbError::Cancelled);
        }
        let Some(fut) = self.inflight.pop_front() else {
            return Err(UsbError::Protocol(
                "iso ring has no in-flight buffers (call recycle)".into(),
            ));
        };
        let (buf, res) = fut.await;
        match res {
            Ok(()) => {
                if self.missed_policy == IsoMissedPolicy::FailStream
                    && buf
                        .packets()
                        .iter()
                        .any(|p| p.status == IsoPacketStatus::Missed)
                {
                    self.stopped = true;
                    self.pipe.cancel_all();
                    return Err(UsbError::Protocol(
                        "iso IN missed packet (ring overrun/underrun)".into(),
                    ));
                }
                Ok(IsoInCompletion { buffer: buf })
            }
            Err(e) => {
                let fatal = matches!(
                    e,
                    UsbError::Disconnected | UsbError::Cancelled | UsbError::NotFound(_)
                );
                if !fatal && !self.stopped {
                    // Auto-resubmit same buffer to keep ring alive.
                    self.enqueue(buf);
                } else {
                    self.stopped = true;
                }
                Err(e)
            }
        }
    }

    /// Stop the stream and cancel in-flight transfers.
    pub fn stop(&mut self) {
        self.stopped = true;
        self.pipe.cancel_all();
        self.inflight.clear();
    }
}

impl<B: Backend> Drop for IsoInStream<B> {
    fn drop(&mut self) {
        self.stop();
    }
}

impl<B: Backend> Endpoint<B, Isochronous, Out> {
    pub(crate) fn open_typed(
        iface: &Arc<Iface<B>>,
        desc: EndpointDescriptor,
        packets_per_urb: usize,
    ) -> Result<Self> {
        let pipe = iface.iso_out(desc.address, desc.max_packet_size, packets_per_urb)?;
        Ok(Self {
            pipe: Arc::new(PipeInner::IsoOut(pipe)),
            addr: EndpointAddr(desc.address),
            max_packet: desc.max_packet_size,
            _marker: PhantomData,
        })
    }

    fn iso_pipe(&self) -> Result<&<Iface<B> as InterfaceHandle>::IsoOut> {
        match self.pipe.as_ref() {
            PipeInner::IsoOut(p) => Ok(p),
            _ => Err(UsbError::Unsupported("wrong pipe type")),
        }
    }

    /// Submit one isochronous OUT buffer.
    pub async fn submit(&self, buf: IsoOutBuffer, timeout: Duration) -> Result<IsoOutBuffer> {
        let pipe = self.iso_pipe()?;
        let (buf, res) = pipe.submit(buf, timeout).await;
        res.map(|()| buf)
    }

    /// Cancel all in-flight transfers.
    pub fn cancel(&self) {
        if let PipeInner::IsoOut(p) = self.pipe.as_ref() {
            p.cancel_all();
        }
    }
}

impl<B: Backend, T: TransferType, D: Direction> Endpoint<B, T, D> {
    pub(crate) fn open_any(iface: &Arc<Iface<B>>, desc: EndpointDescriptor) -> Result<Self> {
        match (T::KIND, D::DIR) {
            (TransferKind::Bulk, Dir::In) => Ok(unsafe_transmute_endpoint(Endpoint::<
                B,
                Bulk,
                In,
            >::open_typed(
                iface, desc
            )?)),
            (TransferKind::Bulk, Dir::Out) => Ok(unsafe_transmute_endpoint(Endpoint::<
                B,
                Bulk,
                Out,
            >::open_typed(
                iface, desc
            )?)),
            (TransferKind::Interrupt, Dir::In) => Ok(unsafe_transmute_endpoint(Endpoint::<
                B,
                Interrupt,
                In,
            >::open_typed(
                iface, desc
            )?)),
            (TransferKind::Interrupt, Dir::Out) => Ok(unsafe_transmute_endpoint(
                Endpoint::<B, Interrupt, Out>::open_typed(iface, desc)?,
            )),
            (TransferKind::Isochronous, _) => Err(UsbError::Buffer(
                "isochronous endpoints require packets_per_urb; use Interface::iso_in/iso_out",
            )),
            _ => Err(UsbError::Unsupported(
                "endpoint type not implemented for this backend",
            )),
        }
    }
}

impl<B: Backend> Endpoint<B, Isochronous, In> {
    /// Open a validated isochronous IN endpoint.
    pub fn open(
        iface: &Arc<Iface<B>>,
        desc: EndpointDescriptor,
        packets_per_urb: usize,
    ) -> Result<Self> {
        Self::open_typed(iface, desc, packets_per_urb)
    }
}

impl<B: Backend> Endpoint<B, Isochronous, Out> {
    /// Open a validated isochronous OUT endpoint.
    pub fn open(
        iface: &Arc<Iface<B>>,
        desc: EndpointDescriptor,
        packets_per_urb: usize,
    ) -> Result<Self> {
        Self::open_typed(iface, desc, packets_per_urb)
    }
}

fn unsafe_transmute_endpoint<
    B: Backend,
    T1: TransferType,
    D1: Direction,
    T2: TransferType,
    D2: Direction,
>(
    ep: Endpoint<B, T1, D1>,
) -> Endpoint<B, T2, D2> {
    Endpoint {
        pipe: ep.pipe,
        addr: ep.addr,
        max_packet: ep.max_packet,
        _marker: PhantomData,
    }
}
