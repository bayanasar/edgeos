// SPDX-License-Identifier: BSD-3-Clause
//! A manager with an attacker, a next owner and one buffer, new for each check.

use crate::clients::{Client, Env};
use buffer_manager::{
    Access, BufferId, ClientId, Config, Error, Event, Grant, GrantRegion, LateAccess, Manager,
};
use wire::Op;
use zx::{MonotonicDuration, MonotonicInstant, Status, VmarFlags, VmoChildOptions};

/// How a buffer changes hands.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Construction {
    /// Page moves; a late access reads zeros.
    Move,
    /// Page moves; a late access faults.
    MoveFaults,
    /// Mapped grants of a contiguous buffer.
    Mapped,
}

impl Construction {
    pub const ALL: [Self; 3] = [Self::Move, Self::MoveFaults, Self::Mapped];

    pub fn name(self) -> &'static str {
        match self {
            Self::Move => "move-zeros",
            Self::MoveFaults => "move-faults",
            Self::Mapped => "mapped",
        }
    }
}

pub fn page() -> usize {
    zx::system_get_page_size() as usize
}

pub fn after(milliseconds: i64) -> MonotonicInstant {
    MonotonicInstant::after(MonotonicDuration::from_millis(milliseconds))
}

/// A deadline that no check is meant to reach.
pub fn far() -> MonotonicInstant {
    after(600_000)
}

pub struct Rig {
    pub construction: Construction,
    pub manager: Manager,
    pub attacker: Client,
    pub attacker_id: ClientId,
    pub next: Client,
    pub next_id: ClientId,
    pub buffer: BufferId,
    /// The manager's handle to a fixed buffer, for the controls.
    pub fixed: Option<zx::Vmo>,
    pub len: usize,
    /// Take-backs that were not complete when the unmap returned.
    pub waits: u32,
}

impl Rig {
    pub fn new(env: &Env, construction: Construction, len: usize) -> Result<Self, Status> {
        let fixed = match construction {
            Construction::Mapped => Some(zx::Vmo::create_contiguous(&env.bti()?, len, 0)?),
            _ => None,
        };
        Self::with(env, construction, len, fixed)
    }

    /// The same with a fixed buffer of the caller's.
    pub fn with(
        env: &Env,
        construction: Construction,
        len: usize,
        fixed: Option<zx::Vmo>,
    ) -> Result<Self, Status> {
        let late_access = match construction {
            Construction::MoveFaults => LateAccess::Faults,
            _ => LateAccess::Zeros,
        };
        let config = match fixed {
            Some(_) => Config { window: 0, fixed: len, late_access },
            None => Config { window: len, fixed: 0, late_access },
        };
        let mut manager = Manager::new(config)?;

        let attacker = Client::start(env, "attacker", |_| Ok(()))?;
        let next = Client::start(env, "next-owner", |_| Ok(()))?;
        let attacker_id = admit(&mut manager, &attacker)?;
        let next_id = admit(&mut manager, &next)?;

        let buffer = match &fixed {
            Some(vmo) => manager.add_fixed(vmo.duplicate_handle(zx::Rights::SAME_RIGHTS)?)?,
            None => manager.add_movable(len)?,
        };
        Ok(Self {
            construction,
            manager,
            attacker,
            attacker_id,
            next,
            next_id,
            buffer,
            fixed,
            len,
            waits: 0,
        })
    }

    /// Gives the buffer to a client, as soon as it is there to give.
    pub fn grant(&mut self, to: ClientId, deadline: MonotonicInstant) -> Result<Grant, Error> {
        if self.construction == Construction::Mapped {
            self.manager.lend(self.buffer, to, Access::ReadWrite, deadline)
        } else {
            self.manager.hand(self.buffer, to, deadline)
        }
    }

    /// Takes a buffer back and waits for it, up to `patience` milliseconds. True if it came.
    pub fn retrieve(&mut self, patience: i64) -> Result<bool, Error> {
        if self.manager.take_back(self.buffer)? {
            return Ok(true);
        }
        self.waits += 1;
        self.manager.wait(self.buffer, after(patience));
        let events = self.manager.poll(MonotonicInstant::get());
        Ok(events.contains(&Event::Returned(self.buffer)))
    }

    /// A whole step to a client: from the last owner, who is not asked.
    pub fn step(&mut self, to: ClientId) -> Result<Grant, Error> {
        if self.construction == Construction::Mapped && !self.retrieve(5_000)? {
            return Err(Error::NotReturned);
        }
        self.grant(to, far())
    }

    /// Where an owner finds the buffer. It is the same place at each grant.
    pub fn address(&self, client: ClientId) -> usize {
        self.manager.region(client).address(0)
    }

    /// The careless manager of the controls: maps the pages of a buffer into a region, whoever may
    /// still have them.
    pub fn map_carelessly(&self, into: ClientId) -> Result<Grant, Status> {
        let region = self.manager.region(into);
        let address = match &self.fixed {
            Some(buffer) => map_slice(region, buffer, self.len)?,
            None => {
                // The attacker's window goes to both.
                let _ = region.unmap(0, self.len);
                let window = self.manager.window(self.attacker_id);
                region.map(0, window, 0, self.len, Access::ReadWrite)?
            }
        };
        Ok(Grant { address, len: self.len })
    }

    /// Fills a client's grant, which has to work.
    pub fn fill(&self, client: &Client, grant: Grant, seed: u64) {
        let [_, faulted, ..] =
            client.ask(Op::Fill, &[grant.address as u64, grant.len as u64, seed]);
        assert_eq!(faulted, 0, "{} cannot write its own grant", client.name);
    }

    /// Words of a client's grant that are not the pattern `seed`. All of them if it cannot be read.
    pub fn damage(&self, client: &Client, grant: Grant, seed: u64) -> u64 {
        let [bad, _, _, faulted, ..] =
            client.ask(Op::Check, &[grant.address as u64, grant.len as u64, seed]);
        if faulted == 0 { bad } else { grant.len as u64 / 8 }
    }
}

/// Takes a client on with a region of the size that the manager asks for.
pub fn admit(manager: &mut Manager, client: &Client) -> Result<ClientId, Status> {
    let offer = client.offer(manager.region_len())?;
    let job = client.job.duplicate_handle(zx::Rights::SAME_RIGHTS)?;
    manager.add_client(offer, job)
}

/// Maps a fresh slice of all of a buffer, writable.
pub fn map_slice(region: &GrantRegion, buffer: &zx::Vmo, len: usize) -> Result<usize, Status> {
    let slice = buffer.create_child(VmoChildOptions::SLICE, 0, len as u64)?;
    region.map(0, &slice, 0, len, Access::ReadWrite)
}

/// The same straight into a region that the client can name too, which the manager never does.
pub fn map_into_offer(offer: &zx::Vmar, buffer: &zx::Vmo, len: usize) -> Result<usize, Status> {
    let slice = buffer.create_child(VmoChildOptions::SLICE, 0, len as u64)?;
    let flags = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE | VmarFlags::SPECIFIC;
    offer.map(0, &slice, 0, len, flags)
}
