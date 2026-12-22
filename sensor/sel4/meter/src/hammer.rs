// SPDX-License-Identifier: BSD-3-Clause
//! A client with a client's budget that costs the servers as much as it can, in
//! one way after the other (`patterns.rs`). `observer.rs` measures how much.

#![no_std]
#![no_main]

mod patterns;

use core::time::Duration;

use patterns::{WAYS, Way, count, current};
use pd_common::{
    BMP280_ADDR, BMP280_ID, CounterClock, DRIVER_TO_I2C, DRIVER_TO_MATRIX, DRIVER_TO_TIMER,
    OP_TIMEOUT_CANCEL, OP_TIMEOUT_SET, PCF8591_ADDR, Timeout, TimerClient, wait_input,
};
use sel4_microkit::{Channel, MessageInfo, Never, protection_domain, with_msg_regs_mut};
use sensor_core::bus::Clock;
use sensor_core::sample::{self, Kind, Sample, Unit};
use sensor_matrix::{MATRIX_FETCH, MATRIX_PUSH};
use sensor_wire::{
    I2C_COLLECT, I2C_SUBMIT, REQUEST_WORDS, SAMPLE_WORDS, request_to_words, sample_to_words,
};

/// Its channel to the matrix's domain as the consumer.
const FETCH: Channel = Channel::new(3);
/// The most words the kernel copies.
const LONGEST: usize = 120;
/// The BMP280's soft reset: its register and the value (datasheet
/// BST-BMP280-DS001, section 4.3.2).
const RESET: [u8; 2] = [0xE0, 0xB6];

fn call(to: Channel, label: u64, words: &[u64]) {
    with_msg_regs_mut(|mrs| mrs[..words.len()].copy_from_slice(words));
    to.pp_call(MessageInfo::new(label, words.len()));
}

/// Whether a signal will come at the deadline.
fn set(clock: &CounterClock, ahead: Duration) -> bool {
    let at = clock.now().checked_add(ahead).unwrap();
    TimerClient::new(DRIVER_TO_TIMER).set(at) == Timeout::Armed
}

fn wait_for(channel: Channel) {
    while wait_input() & (1 << channel.index()) == 0 {}
}

/// Its channel to the controller's domain as a client whose address no chip
/// answers.
const NOBODY: Channel = Channel::new(4);

/// Submits a transfer that writes `write`, or, with none, reads one byte.
fn submit(to: Channel, clock: &CounterClock, write: &[u8]) {
    submit_until(to, clock, write, Duration::from_millis(20));
}

/// As above, with a deadline this far ahead.
fn submit_until(to: Channel, clock: &CounterClock, write: &[u8], ahead: Duration) {
    let mut words = [0; REQUEST_WORDS];
    let deadline = clock.now().checked_add(ahead).unwrap();
    let read = usize::from(write.is_empty());
    let addr = if to == NOBODY {
        PCF8591_ADDR
    } else {
        BMP280_ADDR
    };
    let n = request_to_words(addr, write, read, deadline, &mut words).unwrap();
    call(to, I2C_SUBMIT, &words[..n]);
}

/// A transfer from the submit to the collect, with calls that are refused while
/// it lasts. Returns the status's label.
fn transfer(to: Channel, clock: &CounterClock, write: &[u8], refused: u32) -> u64 {
    submit(to, clock, write);
    for _ in 0..refused {
        call(to, I2C_SUBMIT, &[0; LONGEST]);
    }
    wait_for(to);
    to.pp_call(MessageInfo::new(I2C_COLLECT, 0)).label()
}

#[protection_domain]
fn init() -> Never {
    let clock = CounterClock::new();
    let mut sample = Sample {
        sensor_id: BMP280_ID,
        kind: Kind::Pressure as u16,
        nchannels: 2,
        ..Sample::default()
    };
    for (ch, unit) in sample.ch.iter_mut().zip([Unit::Pascal, Unit::DegC]) {
        *ch = sample::Channel {
            unit: unit as u16,
            ..sample::Channel::default()
        };
    }
    let longest = [0; LONGEST];
    let mut under_way = false;
    loop {
        let present = current();
        let way = WAYS[present.min(WAYS.len() - 1)];
        if under_way && !matches!(way, Way::Transfers(_) | Way::TransfersAndCalls) {
            wait_for(DRIVER_TO_I2C);
            call(DRIVER_TO_I2C, I2C_COLLECT, &[]);
            under_way = false;
        }
        count();
        match way {
            Way::Nothing => {
                // Not a flood: a look at the page every millisecond.
                if set(&clock, Duration::from_millis(1)) {
                    wait_for(DRIVER_TO_TIMER);
                }
            }
            Way::Set => {
                set(&clock, Duration::from_secs(1));
            }
            Way::SetAhead(ns) => {
                set(&clock, Duration::from_nanos(ns));
            }
            Way::SetAndWait(ns) => {
                if set(&clock, Duration::from_nanos(ns)) {
                    wait_for(DRIVER_TO_TIMER);
                }
            }
            Way::Cancel => call(DRIVER_TO_TIMER, OP_TIMEOUT_CANCEL, &[]),
            Way::TimerLongest => call(DRIVER_TO_TIMER, OP_TIMEOUT_SET, &longest),
            Way::Push => {
                sample.timestamp = clock.now().as_nanos();
                sample.seq += 1;
                call(
                    DRIVER_TO_MATRIX,
                    MATRIX_PUSH,
                    &sample_to_words(&sample)[..SAMPLE_WORDS],
                );
            }
            Way::MatrixLongest => call(DRIVER_TO_MATRIX, MATRIX_PUSH, &longest),
            Way::Fetch => call(FETCH, MATRIX_FETCH, &[]),
            Way::Collect => call(DRIVER_TO_I2C, I2C_COLLECT, &[]),
            Way::I2cLongest => call(DRIVER_TO_I2C, I2C_SUBMIT, &longest),
            Way::Expired => {
                let mut words = [0; REQUEST_WORDS];
                words[0] = u64::from(BMP280_ADDR) | 1 << 16;
                call(DRIVER_TO_I2C, I2C_SUBMIT, &words[..2]);
                call(DRIVER_TO_I2C, I2C_COLLECT, &[]);
            }
            Way::Transfers(write) => {
                if under_way {
                    wait_for(DRIVER_TO_I2C);
                    call(DRIVER_TO_I2C, I2C_COLLECT, &[]);
                }
                submit(DRIVER_TO_I2C, &clock, write);
                under_way = true;
            }
            Way::TransfersAndCalls => {
                // Refused while a transfer is under way, taken when it is not,
                // and the collect between them picks up what has ended.
                call(DRIVER_TO_I2C, I2C_COLLECT, &[]);
                submit(DRIVER_TO_I2C, &clock, &[]);
                under_way = true;
            }
            Way::TransfersAndRefused(n) => {
                transfer(DRIVER_TO_I2C, &clock, &[], n);
            }
            Way::Nobody(n) => {
                transfer(NOBODY, &clock, &[], n);
            }
            Way::Hasty(us) => {
                submit_until(DRIVER_TO_I2C, &clock, &[], Duration::from_micros(us));
                wait_for(DRIVER_TO_I2C);
                call(DRIVER_TO_I2C, I2C_COLLECT, &[]);
            }
            Way::Reset => {
                transfer(DRIVER_TO_I2C, &clock, &RESET, 0);
                while current() == present && transfer(DRIVER_TO_I2C, &clock, &[], 0) != 0 {}
            }
        }
    }
}
