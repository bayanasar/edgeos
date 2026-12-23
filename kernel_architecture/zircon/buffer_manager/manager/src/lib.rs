// SPDX-License-Identifier: BSD-3-Clause
//! A buffer manager for Zircon. It lends buffers to client processes without copying them, and takes
//! them back from a client that does not cooperate.
//!
//! Zircon cannot revoke a handle. So one rule carries everything here: **no handle that reaches a
//! buffer ever leaves the manager's process**, neither the VMO's nor a child's. A client gets an
//! address, and no system call turns a mapping back into a handle to its VMO.
//!
//! There are two kinds of buffer.
//!
//! - **Movable**, the default. Each client has one window: a VMO of its own, mapped for good. The
//!   pages of a buffer are always in the window of its owner. A step moves them to the next window
//!   with `zx_vmo_transfer_data`, and the last owner's mapping, its duplicates and its unfinished
//!   system calls all lead to a window that is now empty. Nothing has to be waited for.
//! - **Fixed**, for memory that cannot move: contiguous, physical, uncached or pinned. A grant maps a
//!   fresh slice of it, a take-back unmaps the slice. The unmap does not return the buffer. A system
//!   call that looked the mapping up earlier still holds the slice and can finish later. The buffer
//!   is back when the slice is gone, which `ZX_VMO_ZERO_CHILDREN` tells.
//!
//! Every grant has a deadline. [`Manager::poll`] takes back what is overdue without asking.

mod device;
mod region;

pub use device::{NotEnforced, enforces};
pub use region::GrantRegion;

use zx::{MonotonicInstant, Signals, Status, Task as _, VmoChildOptions, VmoOp, WaitResult};

/// A client that made this many moves fail gets no more buffers.
pub const MAX_FAILED_MOVES: u32 = 3;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ClientId(usize);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BufferId(usize);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Access {
    Read,
    ReadWrite,
}

/// What an access to a movable buffer does after it was taken back.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LateAccess {
    /// A read sees zeros and a write is thrown away: 1 system call per step. An honest client with a
    /// bug does not notice.
    Zeros,
    /// It faults: 3 system calls per step.
    Faults,
}

/// Sizes of the two parts of each client's grant region, in bytes, and how late accesses end.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub window: usize,
    pub fixed: usize,
    pub late_access: LateAccess,
}

/// Where a client finds a buffer.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Grant {
    pub address: usize,
    pub len: usize,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    /// The buffer is not back yet.
    NotReturned,
    /// The client missed a deadline or made too many moves fail.
    Barred,
    /// The move failed. Some pages may have moved, so the contents are cleared and the buffer is the
    /// manager's again.
    Lost(Status),
    /// The client's address space did not take the mapping, and the grant was taken back at once. A
    /// movable buffer is the manager's again. A fixed one may not be back yet, as after `take_back`:
    /// then `poll` tells when it is.
    Unmappable(Status),
    Status(Status),
}

impl From<Status> for Error {
    fn from(status: Status) -> Self {
        Self::Status(status)
    }
}

/// What [`Manager::poll`] did.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Event {
    /// The buffer is the manager's again.
    Returned(BufferId),
    /// The client's deadline has passed and something still holds the buffer. It goes to nobody until
    /// that ends. The client gets no more buffers, and its job was killed.
    SetAside(BufferId, ClientId),
}

struct Client {
    region: GrantRegion,
    window: zx::Vmo,
    job: zx::Job,
    failed_moves: u32,
    barred: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum State {
    /// The manager's.
    Idle,
    Granted {
        to: ClientId,
        deadline: MonotonicInstant,
    },
    /// Unmapped or never quite mapped, but something still holds the slice. Fixed buffers only.
    Returning {
        from: ClientId,
        deadline: MonotonicInstant,
    },
    /// The same, after the deadline.
    SetAside,
}

enum Memory {
    Movable,
    Fixed(zx::Vmo),
}

struct Buffer {
    memory: Memory,
    /// In every window for a movable buffer, in every grant region for a fixed one.
    offset: usize,
    len: usize,
    state: State,
}

pub struct Manager {
    config: Config,
    /// The manager's own window, where movable buffers are that no client has.
    own_window: zx::Vmo,
    clients: Vec<Client>,
    buffers: Vec<Buffer>,
    movable_len: usize,
    fixed_len: usize,
}

impl Manager {
    pub fn new(config: Config) -> Result<Self, Status> {
        Ok(Self {
            config,
            own_window: zx::Vmo::create(config.window as u64)?,
            clients: Vec::new(),
            buffers: Vec::new(),
            movable_len: 0,
            fixed_len: 0,
        })
    }

    /// Bytes of address space that a client has to offer. It has to offer more if other things may
    /// already lie in the region that it sends.
    pub fn region_len(&self) -> usize {
        self.config.window + self.config.fixed
    }

    /// Takes on a client. `offer` is a free region of its address space, and `job` the job to kill if
    /// it does not let go of a buffer. The window is new, and it is this client's for good: a client
    /// that went away may still have a system call at work on its old one.
    pub fn add_client(&mut self, offer: zx::Vmar, job: zx::Job) -> Result<ClientId, Status> {
        let region = GrantRegion::new(offer, self.region_len())?;
        let window = zx::Vmo::create(self.config.window as u64)?;
        if self.config.late_access == LateAccess::Zeros && self.config.window > 0 {
            region.map(0, &window, 0, self.config.window, Access::ReadWrite)?;
        }
        self.clients.push(Client { region, window, job, failed_moves: 0, barred: false });
        Ok(ClientId(self.clients.len() - 1))
    }

    /// Adds a buffer whose pages may move. It starts out empty.
    pub fn add_movable(&mut self, len: usize) -> Result<BufferId, Status> {
        let offset = self.movable_len;
        self.movable_len = place(offset, len, self.config.window)?;
        Ok(self.add(Memory::Movable, offset, len))
    }

    /// Adds a buffer that stays where it is. It must not be resizable and must have no children, and
    /// from here on the manager's process must be the only one that holds a handle to it.
    pub fn add_fixed(&mut self, vmo: zx::Vmo) -> Result<BufferId, Status> {
        if !is_returned(&vmo) {
            return Err(Status::BAD_STATE);
        }
        let len = vmo.get_size()? as usize;
        let offset = self.fixed_len;
        self.fixed_len = place(offset, len, self.config.fixed)?;
        Ok(self.add(Memory::Fixed(vmo), self.config.window + offset, len))
    }

    fn add(&mut self, memory: Memory, offset: usize, len: usize) -> BufferId {
        self.buffers.push(Buffer { memory, offset, len, state: State::Idle });
        BufferId(self.buffers.len() - 1)
    }

    /// Hands a movable buffer to `to`, from its owner of the moment, in one step. The last owner is
    /// not asked.
    pub fn hand(
        &mut self,
        id: BufferId,
        to: ClientId,
        deadline: MonotonicInstant,
    ) -> Result<Grant, Error> {
        if self.clients[to.0].barred {
            return Err(Error::Barred);
        }
        let Buffer { offset, len, state, .. } = self.buffers[id.0];
        let has_it = matches!(state, State::Granted { to: owner, .. } if owner == to);
        self.move_pages(id, Some(to))?;
        let client = &self.clients[to.0];
        if self.config.late_access == LateAccess::Faults && !has_it {
            let access = Access::ReadWrite;
            if let Err(s) = client.region.map(offset, &client.window, offset as u64, len, access) {
                self.buffers[id.0].state = State::Granted { to, deadline };
                self.move_pages(id, None)?;
                return Err(Error::Unmappable(s));
            }
        }
        self.buffers[id.0].state = State::Granted { to, deadline };
        Ok(Grant { address: self.clients[to.0].region.address(offset), len })
    }

    /// Lends a fixed buffer that is the manager's.
    ///
    /// If that fails with `Error::Unmappable`, the client may have reached the buffer all the same.
    /// The kernel puts the mapping in place first, and the call can still fail after that, for
    /// example because the client destroys the region in between. A system call that found the
    /// mapping by then holds the slice. So the failed grant is taken back like any other.
    pub fn lend(
        &mut self,
        id: BufferId,
        to: ClientId,
        access: Access,
        deadline: MonotonicInstant,
    ) -> Result<Grant, Error> {
        let client = &self.clients[to.0];
        if client.barred {
            return Err(Error::Barred);
        }
        let buffer = &mut self.buffers[id.0];
        let Memory::Fixed(vmo) = &buffer.memory else {
            return Err(Error::Status(Status::WRONG_TYPE));
        };
        if buffer.state != State::Idle {
            return Err(Error::NotReturned);
        }
        let options = match access {
            // The handle lacks the right to write, so the mapping can never be made writable.
            Access::Read => VmoChildOptions::SLICE | VmoChildOptions::NO_WRITE,
            Access::ReadWrite => VmoChildOptions::SLICE,
        };
        let slice = vmo.create_child(options, 0, buffer.len as u64)?;
        let mapped = client.region.map(buffer.offset, &slice, 0, buffer.len, access);
        // Before anything is asked about the buffer: this handle would keep it from coming back.
        drop(slice);
        buffer.state = State::Granted { to, deadline };
        let len = buffer.len;
        match mapped {
            Ok(address) => Ok(Grant { address, len }),
            Err(status) => {
                self.take_back(id)?;
                Err(Error::Unmappable(status))
            }
        }
    }

    /// Takes a buffer back from the client that has it, which is not asked. A movable buffer is back
    /// when this returns. A fixed one may not be: then `poll` tells when it is.
    pub fn take_back(&mut self, id: BufferId) -> Result<bool, Error> {
        let State::Granted { to, deadline } = self.buffers[id.0].state else {
            return Ok(self.buffers[id.0].state == State::Idle);
        };
        let buffer = &mut self.buffers[id.0];
        let Memory::Fixed(vmo) = &buffer.memory else {
            return self.move_pages(id, None).map(|()| true);
        };
        // The result says nothing about the buffer. It is an error when the client has destroyed the
        // region, and then the buffer comes back all the same. It is no error when a system call
        // still holds the slice, and then it does not.
        let _ = self.clients[to.0].region.unmap(buffer.offset, buffer.len);
        let returned = is_returned(vmo);
        buffer.state = if returned { State::Idle } else { State::Returning { from: to, deadline } };
        Ok(returned)
    }

    /// Takes back every buffer whose deadline has passed, and looks after the ones that are not back
    /// yet. A fixed buffer that has to be taken back here gets no time for that: its client is killed
    /// if a system call or a page fault is at work on it right then. `take_back` before the deadline
    /// gives it the time in between.
    ///
    /// To be called when `next_deadline` comes, and when a buffer that is on its way back gets
    /// `ZX_VMO_ZERO_CHILDREN`.
    pub fn poll(&mut self, now: MonotonicInstant) -> Vec<Event> {
        let mut events = Vec::new();
        for index in 0..self.buffers.len() {
            let id = BufferId(index);
            if let State::Granted { deadline, .. } = self.buffers[index].state
                && deadline <= now
            {
                // An error is no answer to whether the buffer is back. The state is.
                let _ = self.take_back(id);
                if self.buffers[index].state == State::Idle {
                    events.push(Event::Returned(id));
                }
            }
            let buffer = &mut self.buffers[index];
            let Memory::Fixed(vmo) = &buffer.memory else { continue };
            match buffer.state {
                State::Returning { .. } | State::SetAside if is_returned(vmo) => {
                    buffer.state = State::Idle;
                    events.push(Event::Returned(id));
                }
                State::Returning { from, deadline } if deadline <= now => {
                    buffer.state = State::SetAside;
                    let client = &mut self.clients[from.0];
                    client.barred = true;
                    // The call that holds the slice may be another process's, so this may not end it.
                    let _ = client.job.kill();
                    events.push(Event::SetAside(id, from));
                }
                _ => {}
            }
        }
        events
    }

    /// Waits until a buffer that is on its way back has returned, or until `until`. `poll` then acts
    /// on it. A manager that has other things to do waits for the signal on a port instead.
    pub fn wait(&self, id: BufferId, until: MonotonicInstant) {
        if let Memory::Fixed(vmo) = &self.buffers[id.0].memory {
            let _ = vmo.wait_one(Signals::VMO_ZERO_CHILDREN, until);
        }
    }

    /// When `poll` is due next, if nothing else happens.
    pub fn next_deadline(&self) -> Option<MonotonicInstant> {
        self.buffers
            .iter()
            .filter_map(|buffer| match buffer.state {
                State::Granted { deadline, .. } | State::Returning { deadline, .. } => {
                    Some(deadline)
                }
                State::Idle | State::SetAside => None,
            })
            .min()
    }

    /// Writes the page table entries of a granted buffer, which saves its owner the page faults.
    pub fn map_ahead(&self, id: BufferId) -> Result<(), Status> {
        let Buffer { offset, len, state, .. } = self.buffers[id.0];
        match state {
            State::Granted { to, .. } => self.clients[to.0].region.map_ahead(offset, len),
            _ => Err(Status::BAD_STATE),
        }
    }

    pub fn is_barred(&self, client: ClientId) -> bool {
        self.clients[client.0].barred
    }

    /// A client's grant region, for tests of what happens when it gets the handle.
    pub fn region(&self, client: ClientId) -> &GrantRegion {
        &self.clients[client.0].region
    }

    /// A client's window, for tests of what happens when it gets the handle. With it a client can
    /// make every move fail.
    pub fn window(&self, client: ClientId) -> &zx::Vmo {
        &self.clients[client.0].window
    }

    /// Moves the pages of a movable buffer from the window of its owner to that of `to`, or to the
    /// manager's. This one call is the whole step.
    fn move_pages(&mut self, id: BufferId, to: Option<ClientId>) -> Result<(), Error> {
        let Buffer { ref memory, offset, len, state } = self.buffers[id.0];
        if !matches!(memory, Memory::Movable) {
            return Err(Error::Status(Status::WRONG_TYPE));
        }
        let owner = match state {
            State::Granted { to, .. } => Some(to),
            _ => None,
        };
        if owner == to {
            return Ok(());
        }
        let (at, size) = (offset as u64, len as u64);
        let (source, target) = (self.window_of(owner), self.window_of(to));
        let options = zx::TransferDataOptions::empty();
        let result = target.transfer_data(options, at, size, source, at);
        if self.config.late_access == LateAccess::Faults
            && let Some(ClientId(owner)) = owner
        {
            // Nothing rests on this: the pages are gone. It lets a bug show.
            let _ = self.clients[owner].region.unmap(offset, len);
        }
        self.buffers[id.0].state = State::Idle;
        let Err(status) = result else { return Ok(()) };

        // Some pages may have moved, and the rest is still in the window of the last owner. Clear
        // both. The kernel does not free pages that are pinned, which shows whose fault it was.
        // The contract also lets a write to either window during the call make it fail, and then
        // nothing tells which. The last owner is blamed for it, which may be unjust.
        let mut at_fault = None;
        for party in [to, owner] {
            let window = self.window_of(party);
            if window.op_range(VmoOp::DECOMMIT, at, size).is_err() {
                let _ = window.op_range(VmoOp::ZERO, at, size);
                at_fault = party;
            }
        }
        if let Some(ClientId(client)) = at_fault.or(owner) {
            let client = &mut self.clients[client];
            client.failed_moves += 1;
            client.barred |= client.failed_moves >= MAX_FAILED_MOVES;
        }
        Err(Error::Lost(status))
    }

    fn window_of(&self, party: Option<ClientId>) -> &zx::Vmo {
        party.map_or(&self.own_window, |ClientId(client)| &self.clients[client].window)
    }
}

/// Checks that a buffer of `len` bytes fits at `offset` into a part of `size` bytes, and gives the
/// offset after it.
fn place(offset: usize, len: usize, size: usize) -> Result<usize, Status> {
    if len == 0 || len % zx::system_get_page_size() as usize != 0 {
        return Err(Status::INVALID_ARGS);
    }
    offset.checked_add(len).filter(|end| *end <= size).ok_or(Status::NO_SPACE)
}

/// Whether nothing holds a child of this buffer any more: no handle, no mapping, and no system call
/// that is still at work on one.
fn is_returned(vmo: &zx::Vmo) -> bool {
    matches!(
        vmo.wait_one(Signals::VMO_ZERO_CHILDREN, MonotonicInstant::INFINITE_PAST),
        WaitResult::Ok(_)
    )
}
