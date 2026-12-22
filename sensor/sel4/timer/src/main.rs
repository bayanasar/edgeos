// SPDX-License-Identifier: BSD-3-Clause
//! A general-purpose timer in a protection domain of its own. It holds the
//! timer's register page and its interrupt, nothing else. Each of its
//! clients has a compare of its own: it asks by protected procedure call for
//! a signal at a deadline on the shared counter clock, and the domain
//! signals it on the same channel when its compare matches.
//!
//! The domain never blocks inside a call, so it can serve one client per
//! compare: 3.

#![no_std]
#![no_main]

use core::ptr::NonNull;
use core::time::Duration;

use pd_common::{
    CounterClock, ERR_REQUEST, OP_TIMEOUT_CANCEL, OP_TIMEOUT_SET, TIMEOUT_PASSED,
    TIMER_FROM_BMP280, TIMER_FROM_I2C, TIMER_FROM_PCF8591, TIMER_IRQ, TIMER_STOPPED,
};
use sel4_microkit::{
    Channel, ChannelSet, Handler, Infallible, MessageInfo, debug_println, memory_region_symbol,
    protection_domain, with_msg_regs,
};
use sensor_core::bus::{Clock, Instant};
use sensor_imx_gpt::{Arm, CNT, Compare, ImxGpt, Regs};

/// How long the timer's rate is measured for at start: 16 ms, which spins.
/// A counter tick is then about 21 ppm of the rate, 1 us over a 50 ms
/// sleep, well below the time a signal takes to reach a client. Over 1 ms a
/// tick was 333 ppm, 17 us over 50 ms, enough to signal a long sleep early.
const MEASURE: Duration = Duration::from_millis(16);

/// Each client's channel and the compare that serves it.
const CLIENTS: [(Channel, Compare); 3] = [
    (TIMER_FROM_I2C, Compare::One),
    (TIMER_FROM_BMP280, Compare::Two),
    (TIMER_FROM_PCF8591, Compare::Three),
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
        gpt,
        clock,
        counting,
    }
}

struct HandlerImpl {
    gpt: ImxGpt<Mmio>,
    clock: CounterClock,
    counting: bool,
}

impl HandlerImpl {
    fn set(&mut self, c: Compare, deadline: Instant) -> u64 {
        if !self.counting {
            return TIMER_STOPPED;
        }
        let now = self.clock.now();
        if deadline <= now {
            self.gpt.disarm(c);
            return TIMEOUT_PASSED;
        }
        let ticks = self.gpt.ticks_for(deadline.saturating_duration_since(now));
        match self.gpt.arm(c, ticks) {
            Arm::Armed => 0,
            Arm::Passed => TIMEOUT_PASSED,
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
        let Some(&(_, c)) = CLIENTS.iter().find(|(ch, _)| *ch == channel) else {
            return Ok(MessageInfo::new(ERR_REQUEST, 0));
        };
        let label = match (msg_info.label(), msg_info.count()) {
            (OP_TIMEOUT_SET, 1) => {
                let ns = with_msg_regs(|mrs| mrs[0]) as i64;
                self.set(c, Instant::from_nanos(ns))
            }
            (OP_TIMEOUT_CANCEL, 0) => {
                self.gpt.disarm(c);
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
            for (channel, c) in CLIENTS {
                if self.gpt.take_expiry(c) {
                    channel.notify();
                }
            }
            TIMER_IRQ.irq_ack().unwrap();
        }
        Ok(())
    }
}
