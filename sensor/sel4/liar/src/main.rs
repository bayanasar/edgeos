// SPDX-License-Identifier: BSD-3-Clause
//! For QEMU only (`qemu.sh WORK faults`): a driver that lies to the framer's
//! domain. `build.sh` packs it in the PCF8591 driver's place in
//! `three-sensors.system`. For each frame it pushes one sample: a good one, then one
//! wrong in each way that can be told from the sample alone, and so on in a
//! circle. It checks each answer and prints once how many were not as they
//! should be.

#![no_std]
#![no_main]

use pd_common::{
    BMP280_ID, DRIVER_TO_FRAMER, DRIVER_TO_TIMER, PCF8591_ID, TimerClient, TimerClock,
};
use sel4_microkit::{MessageInfo, Never, debug_println, protection_domain, with_msg_regs_mut};
use sensor_core::bus::Clock;
use sensor_core::sample::{Channel, Kind, MAX_CHANNELS, Sample, Unit};
use sensor_framer::{FRAMER_PUSH, Refusal, next_start};
use sensor_wire::{SAMPLE_WORDS, sample_to_words};

const REPORT_AFTER: u32 = 25;

/// Changes a good sample, given the last one that was accepted, and says how
/// many words of it to send.
type Lie = fn(&mut Sample, &Sample) -> usize;

/// What to push, and the label of the answer it should get.
const PUSHES: [(Lie, u64); 10] = [
    (|_, _| SAMPLE_WORDS, 0),
    (|_, _| SAMPLE_WORDS - 1, Refusal::Length as u64),
    (|_, _| SAMPLE_WORDS + 1, Refusal::Length as u64),
    (
        |s, _| {
            s.sensor_id = BMP280_ID;
            SAMPLE_WORDS
        },
        Refusal::Sensor as u64,
    ),
    (
        |s, _| {
            s.kind = Kind::Pressure as u16;
            SAMPLE_WORDS
        },
        Refusal::Sensor as u64,
    ),
    (
        |s, _| {
            s.ch[0].unit = Unit::DegC as u16;
            SAMPLE_WORDS
        },
        Refusal::Shape as u64,
    ),
    (
        |s, _| {
            s.reserved0 = 1;
            SAMPLE_WORDS
        },
        Refusal::Shape as u64,
    ),
    (
        |s, _| {
            s.timestamp += 1_000_000;
            SAMPLE_WORDS
        },
        Refusal::Future as u64,
    ),
    (
        |s, last| {
            *s = *last;
            SAMPLE_WORDS
        },
        Refusal::Order as u64,
    ),
    (
        |s, _| {
            s.epoch = 0;
            SAMPLE_WORDS
        },
        Refusal::Order as u64,
    ),
];

/// As the PCF8591 driver makes them.
fn good(timestamp: i64, seq: u32) -> Sample {
    let mut ch = [Channel::default(); MAX_CHANNELS];
    for c in &mut ch[..4] {
        *c = Channel {
            raw: 128,
            value: 1650,
            unit: Unit::Volt as u16,
            exp: -3,
            reserved: 0,
        };
    }
    Sample {
        timestamp,
        sensor_id: PCF8591_ID,
        seq,
        epoch: 1,
        kind: Kind::Analog as u16,
        nchannels: 4,
        ch,
        ..Sample::default()
    }
}

#[protection_domain]
fn init() -> Never {
    debug_println!("liar: in the place of the PCF8591 driver");
    let clock = TimerClock::new(TimerClient::new(DRIVER_TO_TIMER));
    let mut last = Sample::default();
    let (mut n, mut wrong) = (0, 0);
    loop {
        clock.sleep_until(next_start(clock.now()));
        let (lie, right) = PUSHES[n as usize % PUSHES.len()];
        let mut sample = good(clock.now().as_nanos(), n);
        let count = lie(&mut sample, &last);
        with_msg_regs_mut(|mrs| {
            mrs[..SAMPLE_WORDS].copy_from_slice(&sample_to_words(&sample));
            mrs[SAMPLE_WORDS] = 0;
        });
        let reply = DRIVER_TO_FRAMER.pp_call(MessageInfo::new(FRAMER_PUSH, count));
        if reply.label() != right {
            wrong += 1;
        }
        if right == 0 {
            last = sample;
        }
        n += 1;
        if n == REPORT_AFTER {
            debug_println!("LIAR_RESULT: pushes={n} wrong={wrong}");
        }
    }
}
