// SPDX-License-Identifier: BSD-3-Clause
//! What the consumer does wrong in the images of `qemu.sh WORK faults`.

use core::time::Duration;

use pd_common::{
    CONSUMER_TO_I2C, CONSUMER_TO_MATRIX, CONSUMER_TO_TIMER, CounterClock, TimerClient, TimerClock,
    i2c_counts,
};
use sel4_microkit::{MessageInfo, with_msg_regs};
use sensor_core::bus::Clock;
use sensor_matrix::MATRIX_FETCH;

/// Sleeps for a second, and drops the signals of the frames that close.
pub fn sleep() {
    let clock = TimerClock::new(TimerClient::new(CONSUMER_TO_TIMER));
    if let Some(t) = clock.now().checked_add(Duration::from_secs(1)) {
        clock.sleep_until(t);
    }
}

/// Instead of blocking until the next frame is signalled, calls every server as
/// fast as it answers until there is a frame other than `last`.
pub fn flood(clock: &CounterClock, timer: &TimerClient, last: Option<u32>) {
    loop {
        // Ahead by so little that the timer keeps interrupting.
        if let Some(t) = clock.now().checked_add(Duration::from_micros(5)) {
            timer.set(t);
        }
        i2c_counts(CONSUMER_TO_I2C);
        let reply = CONSUMER_TO_MATRIX.pp_call(MessageInfo::new(MATRIX_FETCH, 0));
        let number = with_msg_regs(|mrs| mrs[1] as u32);
        if reply.label() == 0 && last != Some(number) {
            return;
        }
    }
}
