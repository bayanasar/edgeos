// SPDX-License-Identifier: BSD-3-Clause
//! Faults on purpose, in images that `build.sh faults` makes for QEMU and
//! `build.sh board-faults` for the board, and that are never to ship: a domain
//! does its work for a while and then goes wrong. With the feature `fault` off,
//! as in every image that ships, [`event`] is nothing.

use core::time::Duration;

use sel4_microkit::{MessageInfo, with_msg_regs_mut};
use sensor_core::bus::Clock;
use sensor_framer::FRAMER_PUSH;
use sensor_wire::{I2C_COLLECT, I2C_SUBMIT, REQUEST_WORDS, SAMPLE_WORDS, request_to_words};

use crate::{DRIVER_TO_FRAMER, DRIVER_TO_I2C, DRIVER_TO_TIMER, TimerClient, wait_input};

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
    /// A driver or the consumer: for a second never blocks, and calls every
    /// server it can as fast as they answer. Then it goes on as before.
    Flood = 5,
    /// The controller's domain: the bus never reads busy again. The timer's:
    /// its interrupt line never goes down again, whatever is written.
    Stuck = 6,
    /// The controller's domain: its interrupt line never goes down again. The
    /// timer's: a compare's flag is never cleared again, which holds the line up
    /// while that compare's interrupt is enabled.
    Line = 7,
    /// A driver: as [`Fault::Flood`], but it only sets deadlines so close ahead
    /// that they come before it runs again. On the board nothing costs `timer`
    /// more.
    Close = 8,
    /// A driver on the bus: for a second it only reads from its chip, one
    /// transfer after the other, each with a deadline a little further ahead
    /// than the last, so that they come at every point of a transfer.
    Hasty = 9,
    /// A driver on the bus: for a second it only submits the shortest transfer,
    /// one after the other.
    Transfers = 10,
}

/// How long a [`Fault::Flood`] lasts.
pub const FLOOD: Duration = Duration::from_secs(1);

/// What a driver does in a [`Fault::Flood`]: to each server the call that costs
/// it most, by the count of instructions in QEMU. `bus` says whether it has a
/// channel to the I2C controller's domain.
pub fn flood(clock: &impl Clock, bus: bool) {
    /// The most words the kernel copies.
    const LONGEST: usize = 120;
    let Some(end) = clock.now().checked_add(FLOOD) else {
        return;
    };
    while clock.now() < end {
        if bus {
            DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_SUBMIT, LONGEST));
        }
        // The registers still hold the driver's last sample, so this is refused
        // for its sequence number.
        DRIVER_TO_FRAMER.pp_call(MessageInfo::new(FRAMER_PUSH, SAMPLE_WORDS));
        // Ahead by so little that the timer keeps interrupting.
        if let Some(t) = clock.now().checked_add(Duration::from_micros(5)) {
            TimerClient::new(DRIVER_TO_TIMER).set(t);
        }
    }
}

/// What a driver does in a [`Fault::Close`]. The time is the board's: there the
/// timer's domain spends most on a call with a deadline 2.75 to 3.25 us ahead.
pub fn close_deadlines(clock: &impl Clock) {
    let timer = TimerClient::new(DRIVER_TO_TIMER);
    let end = clock.now().checked_add(FLOOD);
    while end.is_some_and(|end| clock.now() < end) {
        if let Some(t) = clock.now().checked_add(Duration::from_micros(3)) {
            timer.set(t);
        }
    }
}

/// What a driver does in a [`Fault::Hasty`] or a [`Fault::Transfers`]: reads of
/// one byte from the device at `addr`, without a pause.
pub fn transfers(clock: &impl Clock, addr: u8, hasty: bool) {
    let mut words = [0; REQUEST_WORDS];
    let mut ahead = 0;
    let end = clock.now().checked_add(FLOOD);
    while end.is_some_and(|end| clock.now() < end) {
        // Until after the end of a transfer that follows another's.
        ahead = if hasty { (ahead + 1) % 700 } else { 20_000 };
        let deadline = clock.now().checked_add(Duration::from_micros(ahead));
        let Some(Ok(n)) = deadline.map(|d| request_to_words(addr, &[], 1, d, &mut words)) else {
            return;
        };
        with_msg_regs_mut(|mrs| mrs[..n].copy_from_slice(&words[..n]));
        if DRIVER_TO_I2C
            .pp_call(MessageInfo::new(I2C_SUBMIT, n))
            .label()
            == 0
        {
            while wait_input() & (1 << DRIVER_TO_I2C.index()) == 0 {}
            DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_COLLECT, 0));
        }
    }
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
