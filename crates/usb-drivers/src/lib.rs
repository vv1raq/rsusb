//! Device drivers built on top of [`usb_core`].
//!
//! Each driver exposes a typed, safe API and keeps protocol details private.

#![forbid(unsafe_code)]
#![deny(missing_docs)]
#![deny(rustdoc::broken_intra_doc_links)]

#[cfg(feature = "ch34x")]
pub mod ch34x;
#[cfg(feature = "ftdi")]
pub mod ftdi;
#[cfg(feature = "stlink")]
pub mod stlink;
#[cfg(feature = "saleae")]
pub mod saleae;
