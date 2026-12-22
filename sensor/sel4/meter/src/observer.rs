// SPDX-License-Identifier: BSD-3-Clause
//! Measures what one client can cost the servers. It runs below every other
//! domain, never pauses, and reads the clock without end: what is missing from
//! its readings, the others ran. In each period that is the budget of
//! `hammer.rs`, as the kernel counts it, and what that costs the servers, which
//! are the ones that ship but for budgets that never run out.
//!
//! In a second round it reads 2 MiB of memory meanwhile, so that the others
//! find little of theirs in the caches when their turn comes.

#![no_std]
#![no_main]

mod patterns;

use core::cell::UnsafeCell;
use core::hint::black_box;

use patterns::{WAYS, choose, counted};
use pd_common::meter::ticks;
use pd_common::{CounterClock, wait_input};
use sel4_microkit::{Never, debug_println, memory_region_symbol, protection_domain};

/// How many periods of 1000 us each way lasts.
const PERIODS: usize = 700;
/// Longer than a look at the clock and a miss in every cache.
const GAP_NS: u64 = 1000;
const WALK: usize = 2 << 20;
const LINE: usize = 64;

struct Shared(UnsafeCell<[u32; PERIODS]>);
// SAFETY: this domain has one thread, and `init` takes the only reference.
unsafe impl Sync for Shared {}
static BUSY: Shared = Shared(UnsafeCell::new([0; PERIODS]));

#[protection_domain]
fn init() -> Never {
    let hz = CounterClock::new().hz();
    // SAFETY: the only reference, taken once.
    let busy = unsafe { &mut *BUSY.0.get() };
    let base = memory_region_symbol!(walk: *mut u8).as_ptr();
    let period = hz / 1000;
    let long = GAP_NS * hz / 1_000_000_000;
    let ns = |t: u32| u64::from(t) * 1_000_000_000 / hz;
    let mut at = 0;
    debug_println!("observer: {} ways, {PERIODS} periods each", WAYS.len());
    for walk in [false, true] {
        for (i, way) in WAYS.iter().enumerate() {
            choose(i);
            // Time for the last way's transfer and signals to go.
            let begin = ticks() + 25 * period;
            let mut last = ticks();
            while last < begin {
                last = ticks();
            }
            busy.fill(0);
            let before = counted();
            loop {
                if walk {
                    // SAFETY: inside the region that is mapped for this alone.
                    black_box(unsafe { base.add(at).read_volatile() });
                    at = (at + LINE) % WALK;
                }
                let now = ticks();
                let Some(sum) = busy.get_mut(((now - begin) / period) as usize) else {
                    break;
                };
                if now - last > long {
                    *sum += (now - last) as u32;
                }
                last = now;
            }
            // Ten times how often it was, in a period.
            let times = counted().wrapping_sub(before) * 10 / PERIODS;
            choose(0);
            let sum: u64 = busy.iter().map(|t| ns(*t)).sum();
            busy.sort_unstable();
            let of = |per_mille: usize| ns(busy[(PERIODS - 1) * per_mille / 1000]) / 100;
            let mean = sum / PERIODS as u64 / 100;
            let us = |t: u64| (t / 10, t % 10);
            let [low, med, p99, max, mean] = [of(0), of(500), of(990), of(1000), mean].map(us);
            debug_println!(
                "LOAD {} {way:?}: times={}.{} min={}.{} med={}.{} p99={}.{} max={}.{} mean={}.{} us",
                if walk { "walking" } else { "quiet" },
                times / 10,
                times % 10,
                low.0,
                low.1,
                med.0,
                med.1,
                p99.0,
                p99.1,
                max.0,
                max.1,
                mean.0,
                mean.1
            );
        }
    }
    debug_println!("LOAD_RESULT: done");
    loop {
        wait_input();
    }
}
