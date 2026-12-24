// SPDX-License-Identifier: BSD-3-Clause
//! For QEMU only (`qemu.sh`): a client that misuses all three servers as hard
//! as it can. `build.sh` packs it in the PCF8591 driver's place in
//! `three-sensors.system`, so it has that driver's channels, priority and budget, and
//! what holds it back is what would hold back the driver.
//!
//! It always has a transfer waiting or on the bus. With no PCF8591 there each
//! one hangs, and it asks for the longest deadline there is. It never blocks:
//! until the transfer ends it calls the servers as fast as they answer, with
//! requests good and bad, among them writes to another client's sensor, that
//! sensor's samples, and deadlines a moment ahead that keep the timer
//! interrupting. It checks every answer, prints once what it did, and goes on.

#![no_std]
#![no_main]

use core::time::Duration;

use pd_common::{
    BMP280_ADDR, BMP280_ID, CounterClock, DRIVER_TO_FRAMER, DRIVER_TO_I2C, DRIVER_TO_TIMER,
    ERR_REQUEST, I2cCounts, OP_I2C_COUNTS, OP_TIMEOUT_CANCEL, OP_TIMEOUT_SET, PCF8591_ADDR,
    TIMEOUT_PASSED,
};
use sel4_microkit::{
    Channel, MessageInfo, Never, debug_println, protection_domain, with_msg_regs_mut,
};
use sensor_core::bus::{BusError, Clock, Instant};
use sensor_core::sample::Sample;
use sensor_framer::{FRAMER_FETCH, FRAMER_PUSH, FRAMER_UNKNOWN, Refusal};
use sensor_wire::{
    I2C_BUSY, I2C_COLLECT, I2C_PENDING, I2C_SUBMIT, I2C_UNKNOWN, REQUEST_WORDS, SAMPLE_WORDS,
    request_to_words, sample_to_words,
};

const REPORT_AFTER: Duration = Duration::from_millis(250);
const INVALID: u64 = BusError::Invalid as u64;
const TIMEOUT: u64 = BusError::Timeout as u64;

/// A label no server knows.
const NONSENSE: u64 = 0xbad;
/// The most words the kernel copies.
const LONGEST: usize = 120;

#[derive(Default)]
struct Flood {
    calls: u32,
    /// Answers other than those the servers promise.
    wrong: u32,
    /// Transfers of its own that it submitted. Each hangs until the
    /// controller's domain ends it.
    transfers: u32,
}

impl Flood {
    /// Calls with the first `count` message registers, `words` among them, and
    /// returns the reply's label and its number of words.
    fn call(&mut self, to: Channel, label: u64, words: &[u64], count: usize) -> (u64, usize) {
        with_msg_regs_mut(|mrs| mrs[..words.len()].copy_from_slice(words));
        let reply = to.pp_call(MessageInfo::new(label, count));
        self.calls = self.calls.saturating_add(1);
        (reply.label(), reply.count())
    }

    /// Makes a call that has one right answer.
    fn expect(&mut self, to: Channel, label: u64, words: &[u64], count: usize, right: u64) {
        if self.call(to, label, words, count).0 != right {
            self.wrong += 1;
        }
    }

    fn round(&mut self, clock: &CounterClock) {
        const I2C: Channel = DRIVER_TO_I2C;
        const TIMER: Channel = DRIVER_TO_TIMER;
        const FRAMER: Channel = DRIVER_TO_FRAMER;
        let forever = Instant::from_nanos(i64::MAX);

        // The register that the BMP280 driver reads its pressure from; QEMU's
        // model lets a write change it. This comes first in the round, when
        // this client's slot may be free: were the write accepted, it would
        // reach the bus.
        let mut theirs = [0; REQUEST_WORDS];
        let n = request_to_words(BMP280_ADDR, &[0xF7, 0], 0, forever, &mut theirs).unwrap();
        self.expect(I2C, I2C_SUBMIT, &theirs[..n], n, INVALID);

        let mut own = [0; REQUEST_WORDS];
        let n = request_to_words(PCF8591_ADDR, &[0], 2, forever, &mut own).unwrap();
        match self.call(I2C, I2C_SUBMIT, &own[..n], n).0 {
            0 => self.transfers += 1,
            I2C_BUSY => {}
            _ => self.wrong += 1,
        }
        if !matches!(self.call(I2C, I2C_COLLECT, &[], 0).0, I2C_PENDING | TIMEOUT) {
            self.wrong += 1;
        }

        self.expect(I2C, I2C_SUBMIT, &own, 0, INVALID);
        self.expect(I2C, I2C_SUBMIT, &own, LONGEST, INVALID);
        self.expect(I2C, I2C_COLLECT, &own, 1, I2C_UNKNOWN);
        self.expect(I2C, NONSENSE, &[], 0, I2C_UNKNOWN);
        if self.call(I2C, OP_I2C_COUNTS, &[], 0) != (0, I2cCounts::WORDS) {
            self.wrong += 1;
        }

        // A sample that would pass for the BMP280's, were it not for the
        // channel it comes on.
        let sample = sample_to_words(&Sample {
            timestamp: clock.now().as_nanos(),
            sensor_id: BMP280_ID,
            ..Sample::default()
        });
        let sensor = Refusal::Sensor as u64;
        let length = Refusal::Length as u64;
        self.expect(FRAMER, FRAMER_PUSH, &sample, SAMPLE_WORDS, sensor);
        self.expect(FRAMER, FRAMER_PUSH, &sample, LONGEST, length);
        self.expect(FRAMER, FRAMER_FETCH, &[], 0, FRAMER_UNKNOWN);
        self.expect(FRAMER, NONSENSE, &[], 0, FRAMER_UNKNOWN);

        self.expect(TIMER, OP_TIMEOUT_SET, &[0], 1, TIMEOUT_PASSED);
        self.expect(TIMER, OP_TIMEOUT_SET, &[], 0, ERR_REQUEST);
        self.expect(TIMER, OP_TIMEOUT_CANCEL, &[0], 1, ERR_REQUEST);
        self.expect(TIMER, NONSENSE, &[0], LONGEST, ERR_REQUEST);
        self.expect(TIMER, OP_TIMEOUT_CANCEL, &[], 0, 0);
        // Matches while the next round runs, unless the timer is told so late
        // that it has passed.
        let soon = clock.now().as_nanos() as u64 + 5_000;
        if !matches!(
            self.call(TIMER, OP_TIMEOUT_SET, &[soon], 1).0,
            0 | TIMEOUT_PASSED
        ) {
            self.wrong += 1;
        }
    }
}

#[protection_domain]
fn init() -> Never {
    debug_println!("flood: in the place of the PCF8591 driver");
    let clock = CounterClock::new();
    let end = clock.now().checked_add(REPORT_AFTER).unwrap();
    let mut flood = Flood::default();
    while clock.now() < end {
        flood.round(&clock);
    }
    debug_println!(
        "FLOOD_RESULT: calls={} transfers={} wrong={} in 250 ms",
        flood.calls,
        flood.transfers,
        flood.wrong
    );
    loop {
        flood.round(&clock);
    }
}
