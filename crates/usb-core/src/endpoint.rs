use crate::backend::{
    Backend, BulkInPipe, BulkOutPipe, DeviceHandle, InterfaceHandle, InterruptInPipe,
    InterruptOutPipe,
};
use crate::descriptors::{Dir, EndpointDescriptor, TransferKind};
use crate::error::{Result, UsbError};
use bytes::BytesMut;
use core::marker::PhantomData;
use core::time::Duration;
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

impl<B: Backend, T: TransferType, D: Direction> Endpoint<B, T, D> {
    pub(crate) fn open_any(iface: &Arc<Iface<B>>, desc: EndpointDescriptor) -> Result<Self> {
        match (T::KIND, D::DIR) {
            (TransferKind::Bulk, Dir::In) => Ok(unsafe_transmute_endpoint(
                Endpoint::<B, Bulk, In>::open_typed(iface, desc)?,
            )),
            (TransferKind::Bulk, Dir::Out) => {
                Ok(unsafe_transmute_endpoint(
                    Endpoint::<B, Bulk, Out>::open_typed(iface, desc)?,
                ))
            }
            (TransferKind::Interrupt, Dir::In) => {
                Ok(unsafe_transmute_endpoint(
                    Endpoint::<B, Interrupt, In>::open_typed(iface, desc)?,
                ))
            }
            (TransferKind::Interrupt, Dir::Out) => {
                Ok(unsafe_transmute_endpoint(
                    Endpoint::<B, Interrupt, Out>::open_typed(iface, desc)?,
                ))
            }
            _ => Err(UsbError::Unsupported(
                "endpoint type not implemented for this backend",
            )),
        }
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
