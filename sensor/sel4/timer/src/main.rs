// SPDX-License-Identifier: BSD-3-Clause
//! A general-purpose timer in a protection domain of its own. It holds the
//! timer's register page and its interrupt, nothing else. A client asks by
//! protected procedure call for a signal at a deadline on the shared counter
//! clock, and the domain signals it on the same channel once that has passed.
//!
//! The I2C controller's domain has the first compare to itself, because the
//! end of every transfer rests on it. The other clients share the second,
//! with a deadline each (`sensor-deadlines`). The domain never blocks inside
//! a call, so it can serve any number of them.

#![no_std]
#![no_main]

use core::ptr::NonNull;
use core::time::Duration;

use pd_common::fault::{self, Fault};
use pd_common::{
    CounterClock, ERR_REQUEST, OP_TIMEOUT_CANCEL, OP_TIMEOUT_SET, TIMEOUT_PASSED,
    TIMER_FROM_BMP280, TIMER_FROM_CONSUMER, TIMER_FROM_I2C, TIMER_FROM_MATRIX, TIMER_FROM_PCF8591,
    TIMER_FROM_TMU, TIMER_IRQ, TIMER_STOPPED,
};
use sel4_microkit::{
    Channel, ChannelSet, Handler, Infallible, MessageInfo, debug_println, memory_region_symbol,
    protection_domain, with_msg_regs,
};
use sensor_core::bus::{Clock, Instant};
use sensor_deadlines::{Alarm, Deadlines};
use sensor_imx_gpt::{Arm, CNT, Compare, ImxGpt, Regs};

/// How long the timer's rate is measured for at start: 16 ms, which spins.
/// A counter tick is then about 21 ppm of the rate, 1 us over a 50 ms
/// sleep, well below the time a signal takes to reach a client. Over 1 ms a
/// tick was 333 ppm, 17 us over 50 ms, enough to signal a long sleep early.
const MEASURE: Duration = Duration::from_millis(16);

/// The compare of the I2C controller's domain.
const BUS: Compare = Compare::One;
/// The compare that the other clients share.
const SHARED: Compare = Compare::Two;
/// Their channels. A client's place here is its place in the table of
/// deadlines.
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

    fn write(&mut self, offset: usize, value: u32) {
        assert!(offset <= CNT && offset.is_multiple_of(4));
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
        gpt: Timer(gpt),
        clock,
        counting,
        deadlines: Deadlines::new(),
    }
}

struct Timer(ImxGpt<Mmio>);

impl Timer {
    /// Interrupts on `c` once `at` has passed, `now` being the time. `false`
    /// if the counter got there first.
    fn arm(&mut self, c: Compare, at: Instant, now: Instant) -> bool {
        let ticks = self.0.ticks_for(at.saturating_duration_since(now));
        self.0.arm(c, ticks) == Arm::Armed
    }
}

impl Alarm for Timer {
    fn set(&mut self, at: Instant, now: Instant) -> bool {
        self.arm(SHARED, at, now)
    }

    fn clear(&mut self) {
        self.0.disarm(SHARED);
    }
}

fn signal(client: usize) {
    CLIENTS[client].notify();
}

struct HandlerImpl {
    gpt: Timer,
    clock: CounterClock,
    counting: bool,
    deadlines: Deadlines<{ CLIENTS.len() }>,
}

impl HandlerImpl {
    /// The bus's deadline, on its own compare.
    fn set_bus(&mut self, deadline: Instant) -> bool {
        let now = self.clock.now();
        if deadline <= now {
            self.gpt.0.disarm(BUS);
            return false;
        }
        self.gpt.arm(BUS, deadline, now)
    }

    /// `None` in `client` is the I2C controller's domain. `false` if the
    /// deadline has passed and no signal will come.
    fn set(&mut self, client: Option<usize>, deadline: Instant) -> bool {
        match client {
            None => self.set_bus(deadline),
            Some(n) => self
                .deadlines
                .set(n, deadline, &self.clock, &mut self.gpt, signal),
        }
    }

    fn cancel(&mut self, client: Option<usize>) {
        match client {
            None => self.gpt.0.disarm(BUS),
            Some(n) => self.deadlines.cancel(n, &self.clock, &mut self.gpt, signal),
        }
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
        let client = CLIENTS.iter().position(|c| *c == channel);
        if client.is_none() && channel != TIMER_FROM_I2C {
            return Ok(MessageInfo::new(ERR_REQUEST, 0));
        }
        let label = match (msg_info.label(), msg_info.count()) {
            (OP_TIMEOUT_SET, 1) if !self.counting => TIMER_STOPPED,
            (OP_TIMEOUT_SET, 1) => {
                let ns = with_msg_regs(|mrs| mrs[0]) as i64;
                if self.set(client, Instant::from_nanos(ns)) {
                    0
                } else {
                    TIMEOUT_PASSED
                }
            }
            (OP_TIMEOUT_CANCEL, 0) => {
                self.cancel(client);
                0
            }
            _ => ERR_REQUEST,
        };
        Ok(MessageInfo::new(label, 0))
    }

    /// The compares share one interrupt line, which stays raised while any
    /// armed compare's flag is set: each is taken before the one
    /// acknowledgement, and a match after its check raises the line again.
    fn notified(&mut self, channels: ChannelSet) -> Result<(), Self::Error> {
        if channels.contains(TIMER_IRQ) {
            if self.gpt.0.take_expiry(BUS) {
                TIMER_FROM_I2C.notify();
            }
            if self.gpt.0.take_expiry(SHARED) {
                self.deadlines.alarmed(&self.clock, &mut self.gpt, signal);
            }
            TIMER_IRQ.irq_ack().unwrap();
        }
        Ok(())
    }
}
