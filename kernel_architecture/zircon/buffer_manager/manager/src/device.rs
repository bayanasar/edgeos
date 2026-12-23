// SPDX-License-Identifier: BSD-3-Clause
//! Whether a buffer can be taken back from a device.

use zx::Status;

/// Why a device link cannot be enforced.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NotEnforced {
    /// Nothing stands between the device and memory: the BTI is a stub, or its IOMMU passes
    /// everything through. The kernel gave this as the memory that is sure to be contiguous.
    NoIommu {
        minimum_contiguity: u64,
    },
    Status(Status),
}

/// Whether an IOMMU enforces what this BTI pins.
///
/// The kernel answers a request for an IOMMU that it does not drive with a stub and does not say so.
/// What tells them apart is `minimum_contiguity`: it is `u64::MAX` only when an enforcing IOMMU maps
/// the pages, and a page size otherwise.
///
/// A yes is not enough to call the link enforced. The device must not be on a handoff stream, and
/// every other bus master that an untrusted process can drive must be confined as well. The BTI
/// tells neither.
pub fn enforces(bti: &zx::Bti) -> Result<(), NotEnforced> {
    let info = bti.info().map_err(NotEnforced::Status)?;
    if info.minimum_contiguity == u64::MAX {
        Ok(())
    } else {
        Err(NotEnforced::NoIommu { minimum_contiguity: info.minimum_contiguity })
    }
}
