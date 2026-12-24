// SPDX-License-Identifier: BSD-3-Clause
//! For measuring only (`meter`): each server writes down when it is done, just
//! before it gives up the processor. With the feature `meter` off, as in every
//! image that ships, [`done`] is nothing.
//!
//! The kernel charges the time from one entry into it to the next to whoever
//! runs after the first. So a call costs the server from the client's system
//! call to its own next one, and the client from there to its next.

/// Whose word in the shared page it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Server {
    Timer = 0,
    I2c = 1,
    Framer = 2,
}

#[cfg(not(feature = "meter"))]
#[inline(always)]
pub fn done(_: Server) {}

#[cfg(feature = "meter")]
pub use stamps::{SERVERS, done, last, ticks};

#[cfg(feature = "meter")]
mod stamps {
    use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

    use sel4_microkit::memory_region_symbol;

    use super::Server;
    use crate::CounterClock;

    pub const SERVERS: [Server; 3] = [Server::Timer, Server::I2c, Server::Framer];

    fn word(server: Server) -> &'static AtomicU64 {
        let page = memory_region_symbol!(stamps: *mut AtomicU64);
        // SAFETY: the system file maps the page to the servers and the domain
        // that measures, which use it as atomic words and nothing else.
        unsafe { &*page.as_ptr().add(server as usize) }
    }

    /// The shared counter, unconverted.
    #[inline(always)]
    pub fn ticks() -> u64 {
        CounterClock::ticks()
    }

    #[inline(always)]
    pub fn done(server: Server) {
        word(server).store(ticks(), Relaxed);
    }

    /// When the server was last done.
    pub fn last(server: Server) -> u64 {
        word(server).load(Relaxed)
    }
}
