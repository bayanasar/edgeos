// SPDX-License-Identifier: BSD-3-Clause
//! The manager's own piece of a client's address space.

use crate::Access;
use zx::{Status, VmarFlags};

/// A region inside a client's address space whose only handle is the manager's.
///
/// Through its root region the client can still destroy this region as a whole, or take permissions
/// away in it. That harms only itself. It cannot unmap a part of it, raise a permission in it, or
/// place anything in it.
#[derive(Debug)]
pub struct GrantRegion {
    vmar: zx::Vmar,
    base: usize,
}

impl GrantRegion {
    /// Allocates the region inside `offer`, a region that the client sent, and closes the client's
    /// handle.
    pub fn new(offer: zx::Vmar, len: usize) -> Result<Self, Status> {
        let (vmar, base) = offer.allocate(
            0,
            len,
            VmarFlags::CAN_MAP_READ | VmarFlags::CAN_MAP_WRITE | VmarFlags::CAN_MAP_SPECIFIC,
        )?;
        Ok(Self { vmar, base })
    }

    /// Address in the client of `offset` in this region.
    pub fn address(&self, offset: usize) -> usize {
        self.base + offset
    }

    /// Maps pages of `vmo` at `offset`, and the page table entries of those that exist with it.
    ///
    /// The mapping can never get a permission that the handle `vmo` lacks. So a read-only grant
    /// needs a handle without the right to write, not only a mapping without the permission.
    pub fn map(
        &self,
        offset: usize,
        vmo: &zx::Vmo,
        vmo_offset: u64,
        len: usize,
        access: Access,
    ) -> Result<usize, Status> {
        let permissions = match access {
            Access::Read => VmarFlags::PERM_READ,
            Access::ReadWrite => VmarFlags::PERM_READ | VmarFlags::PERM_WRITE,
        };
        let flags = permissions | VmarFlags::SPECIFIC | VmarFlags::MAP_RANGE;
        self.vmar.map(offset, vmo, vmo_offset, len, flags)
    }

    /// Removes the mappings in a range. After this no CPU reaches the memory through them, but a
    /// system call that looked them up earlier may still be at work on it.
    pub fn unmap(&self, offset: usize, len: usize) -> Result<(), Status> {
        // SAFETY: the range is in another process. This one has no reference into it.
        unsafe { self.vmar.unmap(self.address(offset), len) }
    }

    /// Writes the page table entries of the pages that exist in a mapped range, which saves the
    /// client the page faults.
    pub fn map_ahead(&self, offset: usize, len: usize) -> Result<(), Status> {
        self.vmar.op_range(zx::VmarOp::MAP_RANGE, self.address(offset), len)
    }

    /// The handle, for tests of what happens when a client gets it. Never send it to one.
    pub fn vmar(&self) -> &zx::Vmar {
        &self.vmar
    }
}
