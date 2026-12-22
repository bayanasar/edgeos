// SPDX-License-Identifier: BSD-3-Clause
//! What every sensor driver's domain does: wake, take a sample, push it to the
//! matrix's domain. A driver answers no one, so it may block on its own signals
//! for as long as its sensor takes.

use core::fmt::Debug;

use sel4_microkit::{Channel, MessageInfo, Never, debug_println, with_msg_regs_mut};
use sensor_core::bus::Clock;
use sensor_core::sample::Sample;
use sensor_matrix::{MATRIX_PUSH, next_start};
use sensor_wire::{SAMPLE_WORDS, sample_to_words};

use crate::fault::{self, Fault};
use crate::{
    DRIVER_TO_I2C, DRIVER_TO_MATRIX, DRIVER_TO_TIMER, TimerClient, TimerClock, i2c_counts,
};

/// A driver prints how things went once: its own pushes and sleeps after this
/// many samples and 3 more for each step of its sensor's ID, and, if it is asked
/// to, the bus's counts 12 after this many. Printing is slow, and slower under a
/// budget: a character takes 87 us at 115200 baud, so a budget of 40 us in 1000
/// allows one in about 2 ms, a line takes longer than a frame, and two domains
/// that print at once mix their lines. On the board the consumer's first report
/// lasts from the 25th frame to about the 35th, and the next comes after the
/// 60th. The drivers' lines go in between, each with time to itself.
const REPORT_AFTER: u32 = 38;

/// Puts `sample` in the slot of the driver that calls. The label of a refusal
/// if it is not accepted.
pub fn push(matrix: Channel, sample: &Sample) -> Result<(), u64> {
    with_msg_regs_mut(|mrs| mrs[..SAMPLE_WORDS].copy_from_slice(&sample_to_words(sample)));
    match matrix
        .pp_call(MessageInfo::new(MATRIX_PUSH, SAMPLE_WORDS))
        .label()
    {
        0 => Ok(()),
        refusal => Err(refusal),
    }
}

/// A driver's place among the others.
pub struct Driver {
    pub name: &'static str,
    pub sensor_id: u32,
    /// Its device's address, if it has a channel to the I2C controller's domain.
    pub on_bus: Option<u8>,
    /// Whether it prints the counts of the I2C controller's domain. One driver
    /// is enough.
    pub bus_counts: bool,
}

impl Driver {
    /// Takes a sample with `read` for every frame, for ever. It prints why
    /// there is none when that starts and not each time.
    pub fn run<E: Debug>(self, mut read: impl FnMut(&TimerClock) -> Result<Sample, E>) -> Never {
        let clock = TimerClock::new(TimerClient::new(DRIVER_TO_TIMER));
        let (mut failing, mut refused) = (false, 0u32);
        let (mut n, mut flooded) = (0u32, false);
        loop {
            clock.sleep_until(next_start(clock.now()));
            match read(&clock) {
                Ok(sample) => {
                    failing = false;
                    if push(DRIVER_TO_MATRIX, &sample).is_err() {
                        refused = refused.saturating_add(1);
                    }
                }
                Err(e) => {
                    if !failing {
                        debug_println!("{}: no sample: {e:?}", self.name);
                    }
                    failing = true;
                }
            }
            let possible = [
                Fault::Stop,
                Fault::Spin,
                Fault::Flood,
                Fault::Close,
                Fault::Hasty,
                Fault::Transfers,
            ];
            if let Some(fault) = fault::event(&possible)
                && !flooded
            {
                flooded = true;
                match (fault, self.on_bus) {
                    (Fault::Flood, addr) => fault::flood(&clock, addr.is_some()),
                    (Fault::Close, _) => fault::close_deadlines(&clock),
                    (Fault::Hasty, Some(addr)) => fault::transfers(&clock, addr, true),
                    (Fault::Transfers, Some(addr)) => fault::transfers(&clock, addr, false),
                    _ => {}
                }
            }
            n = n.saturating_add(1);
            self.report(n, refused, &clock);
        }
    }

    fn report(&self, n: u32, refused: u32, clock: &TimerClock) {
        let own = REPORT_AFTER + 3 * self.sensor_id;
        if n == own {
            debug_println!(
                "{}: samples={n} refused={refused} {}",
                self.name,
                clock.sleeps()
            );
        }
        if n == REPORT_AFTER + 12
            && self.bus_counts
            && let Some(counts) = i2c_counts(DRIVER_TO_I2C)
        {
            debug_println!("I2C_WAITS: {counts}");
        }
    }
}
