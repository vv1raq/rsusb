use crate::backend::{Backend, DeviceHandle, InterfaceHandle};
use crate::descriptors::{Dir, EndpointDescriptor, InterfaceDescriptor, TransferKind};
use crate::endpoint::{
    Bulk, Direction, Endpoint, EndpointAddr, In, Interrupt, Isochronous, Out, TransferType,
};
use crate::error::{Result, UsbError};
use core::marker::PhantomData;
use std::sync::Arc;

type Iface<B> = <<B as Backend>::Device as DeviceHandle>::Interface;

/// Interface typestate markers.
pub mod state {
    /// Interface handle exists but is not yet active (alt setting not confirmed by this API).
    #[derive(Debug)]
    pub struct Unclaimed;
    /// Interface is claimed and ready for endpoint transfers.
    #[derive(Debug)]
    pub struct Claimed;
}

/// A USB interface with typestate-tracked claim state.
pub struct Interface<B: Backend, S, const N: u8 = 0> {
    handle: Arc<Iface<B>>,
    desc: InterfaceDescriptor,
    alts: Arc<[InterfaceDescriptor]>,
    released: bool,
    _state: PhantomData<S>,
}

impl<B: Backend, const N: u8> Interface<B, state::Unclaimed, N> {
    pub(crate) fn new(
        handle: Iface<B>,
        desc: InterfaceDescriptor,
        alts: Arc<[InterfaceDescriptor]>,
    ) -> Self {
        Self {
            handle: Arc::new(handle),
            desc,
            alts,
            released: false,
            _state: PhantomData,
        }
    }

    /// Activate this interface (alt setting already selected during claim).
    pub async fn activate(mut self) -> Result<Interface<B, state::Claimed, N>> {
        let handle = self.handle.clone();
        let desc = self.desc.clone();
        let alts = self.alts.clone();
        self.released = true; // transfer ownership; prevent OS release on drop of Unclaimed
        Ok(Interface {
            handle,
            desc,
            alts,
            released: false,
            _state: PhantomData,
        })
    }

    /// Select a different alternate setting and activate.
    ///
    /// The alternate setting is validated against the interface descriptors
    /// discovered at claim time, and the returned interface exposes the
    /// endpoints of the selected setting. Invalid alternate settings return
    /// [`UsbError::NoInterface`] without touching the device.
    pub async fn activate_alt(mut self, alt: u8) -> Result<Interface<B, state::Claimed, N>> {
        let target = self
            .alts
            .iter()
            .find(|d| d.alt_setting == alt)
            .cloned()
            .ok_or(UsbError::NoInterface {
                iface: self.desc.number,
                alt,
            })?;
        if alt != self.desc.alt_setting {
            self.handle.set_alt_setting(alt).await?;
        }
        let handle = self.handle.clone();
        let alts = self.alts.clone();
        self.released = true;
        Ok(Interface {
            handle,
            desc: target,
            alts,
            released: false,
            _state: PhantomData,
        })
    }

    /// Convenience alias.
    pub async fn activate_default(self) -> Result<Interface<B, state::Claimed, N>> {
        self.activate().await
    }
}

impl<B: Backend, S, const N: u8> Interface<B, S, N> {
    /// Interface number.
    pub fn number(&self) -> u8 {
        self.desc.number
    }
    /// Interface descriptor snapshot.
    pub fn descriptor(&self) -> &InterfaceDescriptor {
        &self.desc
    }

    fn find_endpoint(&self, addr: u8, kind: TransferKind, dir: Dir) -> Result<EndpointDescriptor> {
        self.desc
            .endpoints
            .iter()
            .copied()
            .find(|ep| ep.matches(addr, kind, dir))
            .ok_or(UsbError::NoEndpoint { addr })
    }
}

impl<B: Backend, const N: u8> Interface<B, state::Claimed, N> {
    /// Open a typed endpoint after validating it against the active descriptor.
    pub fn endpoint<T: TransferType, D: Direction>(
        &self,
        addr: EndpointAddr,
    ) -> Result<Endpoint<B, T, D>> {
        let ep = self.find_endpoint(addr.raw(), T::KIND, D::DIR)?;
        Endpoint::open_any(&self.handle, ep)
    }

    /// Open a bulk IN endpoint.
    pub fn bulk_in(&self, addr: u8) -> Result<Endpoint<B, Bulk, In>> {
        self.endpoint(EndpointAddr::new(addr))
    }
    /// Open a bulk OUT endpoint.
    pub fn bulk_out(&self, addr: u8) -> Result<Endpoint<B, Bulk, Out>> {
        self.endpoint(EndpointAddr::new(addr))
    }
    /// Open an interrupt IN endpoint.
    pub fn interrupt_in(&self, addr: u8) -> Result<Endpoint<B, Interrupt, In>> {
        self.endpoint(EndpointAddr::new(addr))
    }
    /// Open an interrupt OUT endpoint.
    pub fn interrupt_out(&self, addr: u8) -> Result<Endpoint<B, Interrupt, Out>> {
        self.endpoint(EndpointAddr::new(addr))
    }

    /// Open an isochronous IN endpoint.
    ///
    /// `packets_per_urb` controls how many ISO packets are submitted per backend
    /// transfer and must match buffers used with the endpoint/stream.
    pub fn iso_in(&self, addr: u8, packets_per_urb: usize) -> Result<Endpoint<B, Isochronous, In>> {
        let ep = self.find_endpoint(addr, TransferKind::Isochronous, Dir::In)?;
        Endpoint::<B, Isochronous, In>::open_typed(&self.handle, ep, packets_per_urb)
    }

    /// Open an isochronous OUT endpoint.
    ///
    /// `packets_per_urb` controls how many ISO packets are submitted per backend
    /// transfer and must match buffers used with the endpoint/stream.
    pub fn iso_out(
        &self,
        addr: u8,
        packets_per_urb: usize,
    ) -> Result<Endpoint<B, Isochronous, Out>> {
        let ep = self.find_endpoint(addr, TransferKind::Isochronous, Dir::Out)?;
        Endpoint::<B, Isochronous, Out>::open_typed(&self.handle, ep, packets_per_urb)
    }

    /// Clear a halt/stall condition on an endpoint.
    pub async fn clear_halt<T: TransferType, D: Direction>(
        &self,
        ep: &Endpoint<B, T, D>,
    ) -> Result<()> {
        self.handle.clear_halt(ep.address().raw()).await
    }

    /// Detach kernel driver from this interface (platform-specific).
    pub async fn detach_kernel_driver(&self) -> Result<()> {
        self.handle.detach_kernel_driver().await
    }

    /// Attach kernel driver to this interface (platform-specific).
    pub async fn attach_kernel_driver(&self) -> Result<()> {
        self.handle.attach_kernel_driver().await
    }
}

impl<B: Backend, S, const N: u8> Drop for Interface<B, S, N> {
    fn drop(&mut self) {
        if !self.released {
            // Best-effort release. Backends must also cancel in-flight transfers on release/drop.
            self.handle.release();
            self.released = true;
        }
    }
}
