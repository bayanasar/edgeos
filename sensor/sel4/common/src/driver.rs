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
use crate::{DRIVER_TO_MATRIX, DRIVER_TO_TIMER, TimerClient, TimerClock};

/// How many samples a driver takes before it prints, once, how they went.
const REPORT_AFTER: u32 = 25;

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

/// Takes a sample with `read` for every frame, for ever. It prints why there is
/// none when that starts and not each time, because printing is slow.
pub fn run<E: Debug>(name: &str, mut read: impl FnMut(&TimerClock) -> Result<Sample, E>) -> Never {
    let clock = TimerClock::new(TimerClient::new(DRIVER_TO_TIMER));
    let (mut failing, mut refused) = (false, 0u32);
    let mut left = REPORT_AFTER;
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
                    debug_println!("{name}: no sample: {e:?}");
                }
                failing = true;
            }
        }
        fault::event(&[Fault::Stop, Fault::Spin]);
        if left > 0 {
            left -= 1;
            if left == 0 {
                let s = clock.sleeps();
                debug_println!(
                    "{name}: after {REPORT_AFTER} samples: refused={refused} sleeps: timer={} early={} spun={}",
                    s.timer,
                    s.early,
                    s.spun
                );
            }
        }
    }
}
