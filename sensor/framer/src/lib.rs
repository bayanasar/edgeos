// SPDX-License-Identifier: BSD-3-Clause
//! Samples of several sensors as one time-aligned frame per period.
//!
//! Each sensor's driver pushes its samples into a slot of its own. At each
//! frame time, a multiple of [`PERIOD`] on the clock that every driver stamps
//! its samples with, a frame is closed from what the slots hold. No driver is
//! asked or waited for, so one that has stopped costs its own slot and nothing
//! else. The server chooses the slot by where a message came from, never by
//! anything in the message, and every field is checked, so a driver cannot
//! fill another's slot or pass off a sample as newer than it is.
//!
//! **The alignment rule.** The frame for time T carries, for each slot, the
//! newest sample that was pushed before T. A frame closes at the first event at
//! or after its time, and before that event is dealt with. So a sample pushed
//! at T itself is in the next frame, whatever its timestamp, and one sample
//! kept for each slot is enough. If events stay away for several periods, one
//! frame closes, for the last of the times that passed, and the gap shows in
//! the frames' numbers.
//!
//! No value is interpolated or altered, and none is judged: what a sample is
//! good for at its age is for the consumer to say.
//!
//! [`Framer`] holds no clock and signals no one. Its server passes the time in
//! with each event, tells the consumer when [`Framer::take_closed`] says that
//! a frame has closed, and wakes itself for [`Framer::next_time`].

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

use core::time::Duration;
use sensor_core::bus::{Instant, TsSource};
use sensor_core::sample::{Channel, Flags, Kind, MAX_CHANNELS, Sample, Unit};
use sensor_wire::{SAMPLE_WORDS, sample_from_words, sample_to_words};

/// The time from one frame to the next.
pub const PERIOD: Duration = Duration::from_millis(100);
/// How long before a frame's time every driver starts its sample. One lead for
/// all keeps the samples of a frame close together. It has to cover the
/// slowest driver at its slowest.
pub const LEAD: Duration = Duration::from_millis(60);
/// A sample older than this many periods is no longer shown.
pub const STALE_PERIODS: u32 = 5;

/// A sample that starts [`LEAD`] before a frame has to be fresh in it.
const _: () = assert!(LEAD.as_nanos() < PERIOD.as_nanos());

/// The words a message may carry: a Microkit protected procedure call takes
/// 64 at most.
pub const MESSAGE_WORDS: usize = 64;

/// Label of a driver's message with one sample. The reply's label is 0 once it
/// is in the driver's slot, or a [`Refusal`].
pub const FRAMER_PUSH: u64 = 1;
/// Label of the consumer's empty request for the newest frame. The reply's
/// label is 0, with the frame in its words, or [`FRAMER_NONE`].
pub const FRAMER_FETCH: u64 = 2;
/// Reply label: no frame has closed yet.
pub const FRAMER_NONE: u64 = 0x12;
/// Reply label: the server knows no such request.
pub const FRAMER_UNKNOWN: u64 = 0xffff;

/// The last multiple of [`PERIOD`] that is not after `now`, and its number.
fn frame_time(now: Instant) -> (Instant, i64) {
    let period = PERIOD.as_nanos() as i64;
    let number = now.as_nanos().div_euclid(period);
    (Instant::from_nanos(number.saturating_mul(period)), number)
}

/// `t` plus `d`, or the end of time.
fn later(t: Instant, d: Duration) -> Instant {
    t.checked_add(d).unwrap_or(Instant::from_nanos(i64::MAX))
}

/// When a driver should start its next sample: the first time after `now` that
/// is [`LEAD`] before a frame's. A driver that is late misses a frame instead
/// of drifting.
pub fn next_start(now: Instant) -> Instant {
    let (before, _) = frame_time(later(now, LEAD));
    let next = later(before, PERIOD).as_nanos();
    Instant::from_nanos(next.saturating_sub(LEAD.as_nanos() as i64))
}

/// What the samples of one driver must look like.
#[derive(Clone, Copy, Debug)]
pub struct Expected {
    pub sensor_id: u32,
    pub kind: Kind,
    /// The unit of each channel, in order.
    pub units: &'static [Unit],
}

/// Why a push was refused. The discriminants are the reply's labels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Refusal {
    /// Not the length of a sample.
    Length = 1,
    /// Another sensor's ID, or another kind.
    Sensor = 2,
    /// Channels other than expected, or a field with a value that means
    /// nothing.
    Shape = 3,
    /// Stamped with a time still to come.
    Future = 4,
    /// Not after the last one accepted.
    Order = 5,
}

impl Refusal {
    pub const fn from_u64(v: u64) -> Option<Self> {
        Some(match v {
            1 => Refusal::Length,
            2 => Refusal::Sensor,
            3 => Refusal::Shape,
            4 => Refusal::Future,
            5 => Refusal::Order,
            _ => return None,
        })
    }
}

impl Expected {
    /// The sample in `words`, if it is one this driver can have taken by `now`
    /// and it comes after `last`.
    fn check(&self, words: &[u64], last: Option<&Sample>, now: Instant) -> Result<Sample, Refusal> {
        let s = sample_from_words(words).ok_or(Refusal::Length)?;
        if s.sensor_id != self.sensor_id || s.kind != self.kind as u16 {
            return Err(Refusal::Sensor);
        }
        if !self.shape(&s) {
            return Err(Refusal::Shape);
        }
        if s.instant() > now {
            return Err(Refusal::Future);
        }
        let after =
            last.is_none_or(|l| s.timestamp > l.timestamp && (s.epoch, s.seq) > (l.epoch, l.seq));
        if !after {
            return Err(Refusal::Order);
        }
        Ok(s)
    }

    fn shape(&self, s: &Sample) -> bool {
        const FLAGS: u16 = Flags::SEQ_GAP
            .union(Flags::STALE)
            .union(Flags::SATURATED)
            .union(Flags::UNCALIBRATED)
            .union(Flags::RECOVERED)
            .union(Flags::NEW_EPOCH)
            .0;
        let (used, unused) = s.ch.split_at(self.units.len().min(MAX_CHANNELS));
        usize::from(s.nchannels) == self.units.len()
            && used
                .iter()
                .zip(self.units)
                .all(|(c, unit)| c.unit == *unit as u16 && c.exp().is_some() && c.reserved == 0)
            && unused.iter().all(|c| *c == Channel::default())
            && s.flags & !FLAGS == 0
            && TsSource::from_u8(s.ts_source).is_some()
            && (s.reserved0, s.reserved1) == (0, 0)
    }
}

/// What a frame says of one sensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    /// No sample yet, or none in the last [`STALE_PERIODS`] periods.
    Missing,
    /// A sample at most one period old.
    Fresh(Sample),
    /// An older one.
    Stale(Sample),
    /// The driver pushed something since the last frame that was refused. Its
    /// slot then shows no sample, even if a good one came as well: a driver
    /// caught in the wrong is not believed for the rest of the period.
    Refused {
        /// How often, up to `u16::MAX`.
        count: u16,
        last: Refusal,
    },
}

impl Slot {
    /// A sample as it stands at `time`.
    fn at(time: Instant, sample: Option<Sample>) -> Self {
        let Some(s) = sample else {
            return Slot::Missing;
        };
        let age = time.saturating_duration_since(s.instant());
        if age <= PERIOD {
            Slot::Fresh(s)
        } else if age <= PERIOD * STALE_PERIODS {
            Slot::Stale(s)
        } else {
            Slot::Missing
        }
    }

    pub fn sample(&self) -> Option<&Sample> {
        match self {
            Slot::Fresh(s) | Slot::Stale(s) => Some(s),
            Slot::Missing | Slot::Refused { .. } => None,
        }
    }
}

const SLOT_WORDS: usize = 1 + SAMPLE_WORDS;

/// The words of a frame with `n` slots.
pub const fn frame_words(n: usize) -> usize {
    2 + n * SLOT_WORDS
}

/// What the sensors showed at one time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<const N: usize> {
    /// A multiple of [`PERIOD`].
    pub time: Instant,
    /// `time` divided by the period, its low 32 bits. A number left out is a
    /// frame that was not closed or not fetched.
    pub number: u32,
    pub slots: [Slot; N],
}

impl<const N: usize> Frame<N> {
    /// How much older than the frame the slot's sample is.
    pub fn age(&self, slot: usize) -> Option<Duration> {
        let sample = self.slots.get(slot)?.sample()?;
        Some(self.time.saturating_duration_since(sample.instant()))
    }

    /// Puts the frame at the start of `out` and returns its length in words.
    ///
    /// - word 0: `time`, in nanoseconds;
    /// - word 1: bits 0 to 31 `number`, bits 32 to 39 the number of slots;
    /// - then for each slot one word, bits 0 to 7 its state (0 missing,
    ///   1 fresh, 2 stale, 3 refused), bits 8 to 15 the last refusal, bits 16
    ///   to 31 the number of refusals; and the 16 words of its sample, zeros if
    ///   it shows none.
    pub fn to_words(&self, out: &mut [u64; MESSAGE_WORDS]) -> usize {
        const { assert!(frame_words(N) <= MESSAGE_WORDS) };
        out[0] = self.time.as_nanos() as u64;
        out[1] = u64::from(self.number) | (N as u64) << 32;
        for (slot, w) in self.slots.iter().zip(out[2..].chunks_mut(SLOT_WORDS)) {
            w[0] = match *slot {
                Slot::Missing => 0,
                Slot::Fresh(_) => 1,
                Slot::Stale(_) => 2,
                Slot::Refused { count, last } => 3 | (last as u64) << 8 | u64::from(count) << 16,
            };
            let sample = slot.sample().map(sample_to_words);
            w[1..].copy_from_slice(&sample.unwrap_or_default());
        }
        frame_words(N)
    }

    /// `None` unless the words are what [`Frame::to_words`] makes of some
    /// frame.
    pub fn from_words(words: &[u64]) -> Option<Self> {
        if words.len() != frame_words(N) || words[1] >> 32 != N as u64 {
            return None;
        }
        let (time, number) = frame_time(Instant::from_nanos(words[0] as i64));
        if time.as_nanos() != words[0] as i64 || number as u32 != words[1] as u32 {
            return None;
        }
        let mut slots = [Slot::Missing; N];
        for (slot, w) in slots.iter_mut().zip(words[2..].chunks(SLOT_WORDS)) {
            let sample = sample_from_words(&w[1..])?;
            *slot = match w[0] {
                0 => Slot::Missing,
                1 => Slot::Fresh(sample),
                2 => Slot::Stale(sample),
                w if w & 0xff == 3 && w >> 32 == 0 => Slot::Refused {
                    count: (w >> 16) as u16,
                    last: Refusal::from_u64(w >> 8 & 0xff)?,
                },
                _ => return None,
            };
            let sound = match slot.sample() {
                Some(s) => s.instant() <= time && Slot::at(time, Some(*s)) == *slot,
                None => sample == Sample::default(),
            };
            if !sound {
                return None;
            }
        }
        Some(Frame {
            time,
            number: number as u32,
            slots,
        })
    }
}

/// Who sent a message, as the server knows it from where the message arrived.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Caller {
    /// The driver of this slot.
    Driver(usize),
    Consumer,
}

/// An answer to a message: its label, and how many words of the reply it fills.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    pub label: u64,
    pub words: usize,
}

/// What is kept for one driver.
#[derive(Clone, Copy)]
struct Kept {
    /// The last sample accepted.
    last: Option<Sample>,
    /// The refusals since the last frame.
    refused: Option<(u16, Refusal)>,
}

/// The slots of `N` drivers and the newest frame.
pub struct Framer<const N: usize> {
    expected: [Expected; N],
    kept: [Kept; N],
    /// The time of the next frame.
    next: Instant,
    frame: Option<Frame<N>>,
    /// A frame has closed since the server last asked.
    closed: bool,
}

impl<const N: usize> Framer<N> {
    /// The first frame is the next one after `now`.
    pub fn new(expected: [Expected; N], now: Instant) -> Self {
        Framer {
            expected,
            kept: [Kept {
                last: None,
                refused: None,
            }; N],
            next: later(frame_time(now).0, PERIOD),
            frame: None,
            closed: false,
        }
    }

    /// The time of the next frame, for the server to wake at.
    pub fn next_time(&self) -> Instant {
        self.next
    }

    /// Whether a frame has closed since this was last asked, for the server to
    /// signal the consumer.
    pub fn take_closed(&mut self) -> bool {
        core::mem::take(&mut self.closed)
    }

    /// The newest frame.
    pub fn frame(&self) -> Option<&Frame<N>> {
        self.frame.as_ref()
    }

    /// Closes the frame that is due at `now`, if one is.
    pub fn tick(&mut self, now: Instant) {
        if now < self.next {
            return;
        }
        let (time, number) = frame_time(now);
        self.next = later(time, PERIOD);
        self.frame = Some(Frame {
            time,
            number: number as u32,
            slots: self.kept.each_mut().map(|k| match k.refused.take() {
                Some((count, last)) => Slot::Refused { count, last },
                None => Slot::at(time, k.last),
            }),
        });
        self.closed = true;
    }

    /// Answers one message, whose words are `message`, that arrived at `now`,
    /// after closing the frame that is due. A reply with words has put them at
    /// the start of `reply`.
    ///
    /// Panics if the caller is the driver of a slot there is not: the number is
    /// the server's own.
    pub fn serve(
        &mut self,
        caller: Caller,
        label: u64,
        message: &[u64],
        now: Instant,
        reply: &mut [u64; MESSAGE_WORDS],
    ) -> Reply {
        self.tick(now);
        let (label, words) = match (caller, label, message.len()) {
            (Caller::Driver(slot), FRAMER_PUSH, _) => match self.push(slot, message, now) {
                Ok(()) => (0, 0),
                Err(refusal) => (refusal as u64, 0),
            },
            (Caller::Consumer, FRAMER_FETCH, 0) => match &self.frame {
                Some(frame) => (0, frame.to_words(reply)),
                None => (FRAMER_NONE, 0),
            },
            _ => (FRAMER_UNKNOWN, 0),
        };
        Reply { label, words }
    }

    /// Keeps the sample in `words` for the slot, or counts the refusal and
    /// changes nothing else.
    fn push(&mut self, slot: usize, words: &[u64], now: Instant) -> Result<(), Refusal> {
        let kept = &mut self.kept[slot];
        match self.expected[slot].check(words, kept.last.as_ref(), now) {
            Ok(sample) => {
                kept.last = Some(sample);
                Ok(())
            }
            Err(refusal) => {
                let count = kept.refused.map_or(0, |(count, _)| count);
                kept.refused = Some((count.saturating_add(1), refusal));
                Err(refusal)
            }
        }
    }
}

#[cfg(test)]
mod tests;
