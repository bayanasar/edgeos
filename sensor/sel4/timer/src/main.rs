// SPDX-License-Identifier: BSD-3-Clause
//! A general-purpose timer in a protection domain of its own. It holds the
//! timer's register page and its interrupt, nothing else. A client asks by
//! protected procedure call for a signal at a deadline on the shared counter
//! clock, and the domain signals it on the same channel once that has passed.
//!
//! The I2C controller's domain has the first compare to itself, because the
//! end of every transfer rests on it. The other clients share the second,
//! with a deadline each. Each compare is the alarm of its own table of
//! deadlines (`sensor-deadlines`). The domain never blocks inside a call, so it
//! can serve any number of clients.
//!
//! It does not rely on the interrupt alone: each time it runs, it signals
//! whatever the clock says is due. A match that is lost would otherwise leave a
//! transfer that hangs on the bus for ever. QEMU's model of the timer loses one
//! (seen with 10.0.11): it recomputes the next match whenever a compare's
//! registers are written, and leaves out another compare that matches in that
//! very tick.

#![no_std]
#![no_main]

use core::ptr::NonNull;
use core::time::Duration;

use pd_common::fault::{self, Fault};
use pd_common::meter::{self, Server};
use pd_common::{
    CounterClock, ERR_REQUEST, OP_TIMEOUT_CANCEL, OP_TIMEOUT_SET, TIMEOUT_PASSED,
    TIMER_FROM_BMP280, TIMER_FROM_CONSUMER, TIMER_FROM_I2C, TIMER_FROM_MATRIX, TIMER_FROM_PCF8591,
    TIMER_FROM_TMU, TIMER_IRQ, TIMER_STOPPED,
};
use sel4_microkit::{
    Channel, ChannelSet, Handler, Infallible, MessageInfo, debug_println, memory_region_symbol,
    protection_domain, with_msg_regs,
};
use sensor_core::bus::Instant;
use sensor_deadlines::{Alarm, Deadlines};
use sensor_imx_gpt::{Arm, CNT, Compare, IR, ImxGpt, Regs, SR};

/// How long the timer's rate is measured for at start: 16 ms, which spins.
/// A counter tick is then about 21 ppm of the rate, 1 us over a 50 ms
/// sleep, well below the time a signal takes to reach a client. Over 1 ms a
/// tick was 333 ppm, 17 us over 50 ms, enough to signal a long sleep early.
const MEASURE: Duration = Duration::from_millis(16);

/// The channels of the clients other than the I2C controller's domain, which
/// share a compare.
const CLIENTS: [Channel; 5] = [
    TIMER_FROM_MATRIX,
    TIMER_FROM_BMP280,
    TIMER_FROM_PCF8591,
    TIMER_FROM_TMU,
    TIMER_FROM_CONSUMER,
];

/// The register page, mapped uncached.
struct Mmio(NonNull<u8>);

impl Regs for Mmio {
    fn read(&mut self, offset: usize) -> u32 {
        assert!(offset <= CNT && offset.is_multiple_of(4));
        // SAFETY: the page is mapped for this domain alone and the offset is
        // one of the timer's registers.
        unsafe { self.0.as_ptr().add(offset).cast::<u32>().read_volatile() }
    }

    fn write(&mut self, offset: usize, mut value: u32) {
        assert!(offset <= CNT && offset.is_multiple_of(4));
        match offset {
            // As if the flags could not be cleared, or nothing lowered the line.
            SR if fault::event(&[Fault::Line, Fault::Stuck]).is_some() => return,
            IR if fault::event(&[Fault::Stuck]).is_some() => value |= self.read(IR),
            _ => {}
        }
        // SAFETY: as above.
        unsafe {
            self.0
                .as_ptr()
                .add(offset)
                .cast::<u32>()
                .write_volatile(value)
        }
    }
}

#[protection_domain]
fn init() -> HandlerImpl {
    let clock = CounterClock::new();
    let mut gpt = ImxGpt::start(Mmio(memory_region_symbol!(gpt_regs: *mut u8)));
    let counting = match gpt.calibrate(&clock, MEASURE) {
        Some(hz) => {
            debug_println!("timer: counts at {} Hz", hz);
            true
        }
        None => {
            debug_println!("timer: does not count; every deadline is refused");
            false
        }
    };
    HandlerImpl {
        gpt,
        clock,
        counting,
        bus: Alarmed::new([TIMER_FROM_I2C], Compare::One),
        others: Alarmed::new(CLIENTS, Compare::Two),
    }
}

/// Clients with a deadline each, and the compare that is their alarm.
struct Alarmed<const N: usize> {
    clients: [Channel; N],
    compare: Compare,
    deadlines: Deadlines<N>,
}

struct Match<'a> {
    gpt: &'a mut ImxGpt<Mmio>,
    compare: Compare,
}

impl Alarm for Match<'_> {
    fn set(&mut self, at: Instant, now: Instant) -> bool {
        let ticks = self.gpt.ticks_for(at.saturating_duration_since(now));
        self.gpt.arm(self.compare, ticks) == Arm::Armed
    }

    fn clear(&mut self) {
        self.gpt.disarm(self.compare);
    }
}

impl<const N: usize> Alarmed<N> {
    const fn new(clients: [Channel; N], compare: Compare) -> Self {
        Alarmed {
            clients,
            compare,
            deadlines: Deadlines::new(),
        }
    }

    /// Serves `channel` if it is one of these clients': sets its deadline, or
    /// drops it for `None`. `Some(false)` if the deadline has passed and no
    /// signal will come.
    fn serve(
        &mut self,
        channel: Channel,
        deadline: Option<Instant>,
        clock: &CounterClock,
        gpt: &mut ImxGpt<Mmio>,
    ) -> Option<bool> {
        let client = self.clients.iter().position(|c| *c == channel)?;
        let compare = self.compare;
        let mut alarm = Match { gpt, compare };
        let signal = |n: usize| self.clients[n].notify();
        Some(match deadline {
            Some(at) => self.deadlines.set(client, at, clock, &mut alarm, signal),
            None => {
                self.deadlines.cancel(client, clock, &mut alarm, signal);
                true
            }
        })
    }

    /// Signals every client whose deadline has passed. `rang` if the compare
    /// has matched and its flag has been taken.
    fn look(&mut self, rang: bool, clock: &CounterClock, gpt: &mut ImxGpt<Mmio>) {
        let compare = self.compare;
        let mut alarm = Match { gpt, compare };
        let signal = |n: usize| self.clients[n].notify();
        if rang {
            self.deadlines.alarmed(clock, &mut alarm, signal);
        } else {
            self.deadlines.catch_up(clock, &mut alarm, signal);
        }
    }
}

struct HandlerImpl {
    gpt: ImxGpt<Mmio>,
    clock: CounterClock,
    counting: bool,
    bus: Alarmed<1>,
    others: Alarmed<{ CLIENTS.len() }>,
}

impl HandlerImpl {
    /// Sets the client's deadline, or drops it for `None`, and returns the
    /// answer's label.
    fn serve(&mut self, channel: Channel, deadline: Option<Instant>) -> u64 {
        let (clock, gpt) = (&self.clock, &mut self.gpt);
        let served = self
            .bus
            .serve(channel, deadline, clock, gpt)
            .or_else(|| self.others.serve(channel, deadline, clock, gpt));
        match served {
            Some(true) => 0,
            Some(false) => TIMEOUT_PASSED,
            None => ERR_REQUEST,
        }
    }

    /// Signals whatever is due. After an interrupt, takes the matches first.
    fn look(&mut self, interrupted: bool) {
        let (clock, gpt) = (&self.clock, &mut self.gpt);
        let rang = interrupted && gpt.take_expiry(self.bus.compare);
        self.bus.look(rang, clock, gpt);
        let rang = interrupted && gpt.take_expiry(self.others.compare);
        self.others.look(rang, clock, gpt);
    }
}

impl Handler for HandlerImpl {
    type Error = Infallible;

    fn protected(
        &mut self,
        channel: Channel,
        msg_info: MessageInfo,
    ) -> Result<MessageInfo, Self::Error> {
        fault::event(&[Fault::Stop, Fault::Spin]);
        let ns = with_msg_regs(|mrs| mrs[0]) as i64;
        self.look(false);
        let label = match (msg_info.label(), msg_info.count()) {
            (OP_TIMEOUT_SET, 1) if !self.counting => TIMER_STOPPED,
            (OP_TIMEOUT_SET, 1) => self.serve(channel, Some(Instant::from_nanos(ns))),
            (OP_TIMEOUT_CANCEL, 0) => self.serve(channel, None),
            _ => ERR_REQUEST,
        };
        meter::done(Server::Timer);
        Ok(MessageInfo::new(label, 0))
    }

    /// The compares share one interrupt line, which stays raised while any
    /// armed compare's flag is set: each is taken before the one
    /// acknowledgement, and a match after its check raises the line again.
    fn notified(&mut self, channels: ChannelSet) -> Result<(), Self::Error> {
        if channels.contains(TIMER_IRQ) {
            self.look(true);
            TIMER_IRQ.irq_ack().unwrap();
        }
        meter::done(Server::Timer);
        Ok(())
    }
}
