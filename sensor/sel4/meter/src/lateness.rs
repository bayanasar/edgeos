// SPDX-License-Identifier: BSD-3-Clause
//! Takes the consumer's place in a system file that ships, with its channels,
//! priority and budget, and measures how long after its time each frame is
//! here. It prints nothing until it has 1000 of them, because printing takes
//! it longer than a frame.

#![no_std]
#![no_main]

use pd_common::{CONSUMER_TO_MATRIX, CounterClock, SLOT_NAMES, SLOTS, wait_input};
use sel4_microkit::{
    MessageInfo, Never, debug_print, debug_println, protection_domain, with_msg_regs,
};
use sensor_core::bus::Clock;
use sensor_matrix::{Frame, MATRIX_FETCH, Slot};

const FRAMES: usize = 1000;

#[protection_domain(stack_size = 0x4000)]
fn init() -> Never {
    let clock = CounterClock::new();
    let mut late = [0u32; FRAMES];
    let mut ages = [(u128::MAX, 0); SLOTS];
    let (mut fresh, mut stale, mut other) = ([0; SLOTS], [0; SLOTS], [0; SLOTS]);
    let (mut last, mut gaps, mut n) = (None, 0, 0);
    while n < FRAMES {
        wait_input();
        let reply = CONSUMER_TO_MATRIX.pp_call(MessageInfo::new(MATRIX_FETCH, 0));
        let now = clock.now();
        if reply.label() != 0 {
            continue;
        }
        let frame = with_msg_regs(|mrs| Frame::<SLOTS>::from_words(&mrs[..reply.count()]));
        let Some(frame) = frame else {
            debug_println!("LATENESS: a malformed frame");
            continue;
        };
        // The first frames have no samples yet.
        let Some(before) = last.replace(frame.number).filter(|n| *n != frame.number) else {
            continue;
        };
        gaps += frame.number - before - 1;
        late[n] = now.saturating_duration_since(frame.time).as_nanos() as u32;
        for (i, slot) in frame.slots.iter().enumerate() {
            match slot {
                Slot::Fresh(_) => fresh[i] += 1,
                Slot::Stale(_) => stale[i] += 1,
                _ => other[i] += 1,
            }
            if let Some(age) = frame.age(i) {
                let (low, high) = ages[i];
                ages[i] = (low.min(age.as_micros()), high.max(age.as_micros()));
            }
        }
        n += 1;
    }
    let sum: u64 = late.iter().map(|t| u64::from(*t)).sum();
    late.sort_unstable();
    let at = |per_mille: usize| late[(FRAMES - 1) * per_mille / 1000];
    debug_println!(
        "LATENESS: n={FRAMES} gaps={gaps} min={} med={} p99={} max={} mean={} ns",
        at(0),
        at(500),
        at(990),
        at(1000),
        sum / FRAMES as u64
    );
    debug_print!("LATENESS longest:");
    for t in &late[FRAMES - 10..] {
        debug_print!(" {t}");
    }
    debug_println!();
    for (i, name) in SLOT_NAMES.iter().enumerate() {
        debug_print!(
            "LATENESS {name}: fresh={} stale={} other={} age ",
            fresh[i],
            stale[i],
            other[i]
        );
        match ages[i] {
            (u128::MAX, _) => debug_println!("none"),
            (low, high) => debug_println!("{low}..{high} us"),
        }
    }
    debug_println!("LATENESS_RESULT: done");
    loop {
        wait_input();
    }
}
