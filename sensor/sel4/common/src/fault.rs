// SPDX-License-Identifier: BSD-3-Clause
//! Faults on purpose, for QEMU only (`qemu.sh WORK faults`), never for the
//! board: a domain does its work for a while and then goes wrong. With the
//! feature `fault` off, as in every image that ships, [`event`] is nothing.

/// What a domain does wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Fault {
    /// Writes to an address it does not have, so the kernel stops it for good.
    Stop = 1,
    /// Never blocks again, and does nothing.
    Spin = 2,
    /// A driver: stops while a transfer it submitted is under way.
    Leave = 3,
    /// The consumer: fetches nothing for a second, once.
    Sleep = 4,
    /// The consumer: never blocks again, and calls every server it can.
    Flood = 5,
    /// The controller's domain: the bus never reads busy again.
    Stuck = 6,
    /// The controller's domain: its interrupt line never goes down again.
    Line = 7,
}

/// Counts one event at which any of `possible` can begin. Returns the planned
/// fault if it is one of them and its event has come, and from then on every
/// time. [`Fault::Stop`] and [`Fault::Spin`] begin here and never return.
#[cfg(not(feature = "fault"))]
pub fn event(_possible: &[Fault]) -> Option<Fault> {
    None
}

#[cfg(feature = "fault")]
pub use planned::event;

#[cfg(feature = "fault")]
mod planned {
    use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

    use super::Fault;

    /// Which fault, and at which event. `build.sh` writes both into this
    /// section of the program, so that one build of it serves for every fault.
    #[used]
    #[unsafe(link_section = ".fault")]
    static PLAN: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
    static EVENTS: AtomicU32 = AtomicU32::new(0);

    pub fn event(possible: &[Fault]) -> Option<Fault> {
        let [planned, at] = PLAN.each_ref().map(|word| word.load(Relaxed));
        let fault = possible.iter().copied().find(|f| *f as u32 == planned)?;
        let events = EVENTS.load(Relaxed).saturating_add(1);
        EVENTS.store(events, Relaxed);
        if events < at {
            return None;
        }
        match fault {
            Fault::Stop | Fault::Leave => loop {
                // SAFETY: none. The page is not mapped, and the kernel stops
                // the domain here, which is the point.
                unsafe { core::ptr::without_provenance_mut::<u32>(8).write_volatile(0) };
            },
            Fault::Spin => loop {
                core::hint::spin_loop();
            },
            _ => Some(fault),
        }
    }
}
