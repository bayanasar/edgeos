// SPDX-License-Identifier: BSD-3-Clause
//! The consumer of the matrix's frames. It fetches each one when the matrix's
//! domain signals that it has closed, and after every 25 prints what was in
//! them: for each slot one letter a frame, the ages of its samples, and the
//! lowest and highest value of each channel. With the count of frames it prints
//! how long after its time the latest of those that it waited for got here.
//!
//! It asks the timer's domain to wake it if frames stay away, because the
//! matrix's domain cannot say that it has stopped. It then prints what it has.
//! It calls no other domain: a call to one that has stopped never returns, so
//! each would be one more that it stops with.

#![no_std]
#![no_main]

mod faults;

use core::fmt;
use core::time::Duration;

use pd_common::fault::{self, FLOOD, Fault};
use pd_common::{
    CONSUMER_TO_MATRIX, CONSUMER_TO_TIMER, CounterClock, SLOT_NAMES, SLOTS, TimerClient, wait_input,
};
use sel4_microkit::{
    MessageInfo, Never, debug_print, debug_println, protection_domain, with_msg_regs,
};
use sensor_core::bus::Clock;
use sensor_core::sample::{MAX_CHANNELS, Unit};
use sensor_matrix::{Frame, MATRIX_FETCH, PERIOD, STALE_PERIODS, Slot};

/// Frames to a report.
const FRAMES: usize = 25;

/// One slot over the frames of a report.
struct Seen {
    /// `F` fresh, `S` stale, `-` missing, a digit refused, the last
    /// [`Refusal`](sensor_matrix::Refusal); `.` for a frame that was malformed
    /// or did not come.
    states: [u8; FRAMES],
    /// Lowest and highest age of a sample shown, in microseconds.
    age: Range<u128>,
    /// Lowest and highest value of each channel in use, with its exponent and
    /// unit.
    values: [(Range<i32>, i8, u16); MAX_CHANNELS],
    channels: usize,
}

/// The lowest and the highest of what it was given.
#[derive(Clone, Copy)]
struct Range<T>(Option<(T, T)>);

impl<T: Ord + Copy> Range<T> {
    const NONE: Self = Range(None);

    fn add(&mut self, v: T) {
        let (low, high) = self.0.unwrap_or((v, v));
        self.0 = Some((low.min(v), high.max(v)));
    }
}

impl<T: fmt::Display> fmt::Display for Range<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.0 {
            Some((low, high)) => write!(f, "{low}..{high}"),
            None => write!(f, "none"),
        }
    }
}

impl Seen {
    const NONE: Self = Seen {
        states: [b'.'; FRAMES],
        age: Range::NONE,
        values: [(Range::NONE, 0, 0); MAX_CHANNELS],
        channels: 0,
    };

    fn add(&mut self, i: usize, frame: &Frame<SLOTS>, slot: usize) {
        self.states[i] = match frame.slots[slot] {
            Slot::Missing => b'-',
            Slot::Fresh(_) => b'F',
            Slot::Stale(_) => b'S',
            Slot::Refused { last, .. } => b'0' + last as u8,
        };
        if let Some(age) = frame.age(slot) {
            self.age.add(age.as_micros());
        }
        let sample = frame.slots[slot].sample();
        if let Some(ch) = sample.and_then(|s| s.channels()) {
            self.channels = ch.len();
            for ((range, exp, unit), c) in self.values.iter_mut().zip(ch) {
                range.add(c.value);
                (*exp, *unit) = (c.exp, c.unit);
            }
        }
    }

    fn print(&self, name: &str) {
        let states = core::str::from_utf8(&self.states).unwrap_or("?");
        debug_print!("FRAMES_SLOT {name}: {states} age {} us", self.age);
        for (range, exp, unit) in &self.values[..self.channels] {
            debug_print!(", {range} e{exp} {}", symbol(*unit));
        }
        debug_println!();
    }
}

fn symbol(unit: u16) -> &'static str {
    match Unit::from_u16(unit) {
        Some(Unit::Pascal) => "Pa",
        Some(Unit::DegC) => "C",
        Some(Unit::Volt) => "V",
        _ => "?",
    }
}

/// The matrix's newest frame, or `None` if it gives none or one that makes no
/// sense.
fn fetch() -> Option<Frame<SLOTS>> {
    let reply = CONSUMER_TO_MATRIX.pp_call(MessageInfo::new(MATRIX_FETCH, 0));
    if reply.label() != 0 {
        return None;
    }
    with_msg_regs(|mrs| Frame::from_words(&mrs[..reply.count()]))
}

#[protection_domain]
fn init() -> Never {
    let clock = CounterClock::new();
    let timer = TimerClient::new(CONSUMER_TO_TIMER);
    // The number of the last frame, and whether its followers stay away.
    let (mut last, mut silent) = (None, false);
    // A planned fault has begun, and the end of a flood.
    let (mut begun, mut flood) = (false, None);
    loop {
        let mut seen = [const { Seen::NONE }; SLOTS];
        let (mut frames, mut gaps, mut malformed) = (0, 0, 0);
        let mut late = Duration::ZERO;
        while frames < FRAMES {
            // Once they have stayed away, there is nothing to say until they
            // are back.
            let limit = clock.now().checked_add(PERIOD * STALE_PERIODS);
            if let Some(t) = limit.filter(|_| !silent) {
                timer.set(t);
            }
            let signals = if flood.is_some_and(|end| clock.now() < end) {
                faults::flood(&clock, &timer, last);
                1 << CONSUMER_TO_MATRIX.index()
            } else {
                wait_input()
            };
            if signals & (1 << CONSUMER_TO_MATRIX.index()) == 0 {
                if silent || limit.is_none_or(|t| clock.now() < t) {
                    continue;
                }
                silent = true;
                break;
            }
            silent = false;
            let Some(frame) = fetch() else {
                malformed += 1;
                frames += 1;
                continue;
            };
            // A signal can be left from a frame already fetched.
            let ahead = last.map_or(1, |n| frame.number.wrapping_sub(n));
            if ahead == 0 {
                continue;
            }
            gaps += ahead - 1;
            // The first after a report closed while that was printed.
            if last.is_some() {
                late = late.max(clock.now().saturating_duration_since(frame.time));
            }
            last = Some(frame.number);
            for (slot, seen) in seen.iter_mut().enumerate() {
                seen.add(frames, &frame, slot);
            }
            frames += 1;
            match fault::event(&[Fault::Stop, Fault::Spin, Fault::Sleep, Fault::Flood]) {
                Some(Fault::Sleep) if !begun => {
                    begun = true;
                    faults::sleep();
                }
                Some(Fault::Flood) if !begun => {
                    begun = true;
                    flood = clock.now().checked_add(FLOOD);
                }
                _ => {}
            }
        }
        for (name, seen) in SLOT_NAMES.iter().zip(&seen) {
            seen.print(name);
        }
        debug_println!(
            "FRAMES_RESULT: frames={frames} gaps={gaps} malformed={malformed} late={} us",
            late.as_micros()
        );
        if silent {
            debug_println!(
                "FRAMES_STOPPED: none for {} ms",
                (PERIOD * STALE_PERIODS).as_millis()
            );
        }
        // Printing takes longer than a period on the board. What it missed is
        // no gap in the frames.
        last = None;
    }
}
