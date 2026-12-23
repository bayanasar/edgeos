// SPDX-License-Identifier: BSD-3-Clause
//! Times the steps, for a real board. Under an emulator the figures mean nothing.
//!
//! One line per point: `ZBUF-TIME|construction|entries|load|bytes|what|lowest|median|highest`, in
//! ticks of the clock that the first line gives. A step is what the manager does for one change of
//! owner: the calls for a page move, or all 5 calls of a mapped grant and its take-back. `entries`
//! says when the next owner's page table entries are written: at its page faults, ahead by one more
//! call, or by the call that maps the grant, which the other two constructions make anyway.

use crate::clients::Env;
use crate::rig::{Construction, Rig};
use buffer_manager::{ClientId, Error};
use std::hint::{black_box, spin_loop};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering::SeqCst;
use wire::Op;
use zx::{MonotonicTicks, Status, Vmo};

const SAMPLES: usize = 64;
const SIZES: [usize; 6] = [4 << 10, 16 << 10, 64 << 10, 256 << 10, 1 << 20, 4 << 20];

#[derive(Clone, Copy, Debug)]
enum Load {
    Quiet,
    /// A thread that spins on every CPU.
    Busy,
    /// Threads of the last owner that clear its range all the time.
    Attacked,
}

fn now() -> i64 {
    MonotonicTicks::get().into_raw()
}

fn print(context: &str, len: usize, what: &str, mut ticks: Vec<i64>) {
    ticks.sort_unstable();
    let (low, high) = (ticks[0], ticks[ticks.len() - 1]);
    let median = ticks[ticks.len() / 2];
    crate::say(format_args!("ZBUF-TIME|{context}|{len}|{what}|{low}|{median}|{high}"));
}

pub fn run(env: &Env, cpus: usize) -> Result<(), Error> {
    let rate = zx::MonotonicTicks::per_second();
    crate::say(format_args!("ZBUF-TIME-START|ticks per second={rate}|samples={SAMPLES}"));
    for len in SIZES {
        copy(len)?;
        for construction in Construction::ALL {
            let ahead: &[bool] =
                if construction == Construction::Move { &[false, true] } else { &[false] };
            for ahead in ahead.iter().copied() {
                for load in [Load::Quiet, Load::Busy, Load::Attacked] {
                    steps(env, construction, len, ahead, load, cpus)?;
                }
            }
        }
    }
    crate::say(format_args!("ZBUF-TIME-END"));
    Ok(())
}

fn steps(
    env: &Env,
    construction: Construction,
    len: usize,
    ahead: bool,
    load: Load,
    cpus: usize,
) -> Result<(), Error> {
    let mut rig = Rig::new(env, construction, len)?;
    let stop = Arc::new(AtomicBool::new(false));
    let mut spinning = Vec::new();
    match load {
        Load::Quiet => {}
        Load::Busy => spinning.extend((0..cpus).map(|_| {
            let stop = stop.clone();
            std::thread::spawn(move || {
                while !stop.load(SeqCst) {
                    spin_loop();
                }
            })
        })),
        Load::Attacked => {
            let args = [rig.address(rig.attacker_id) as u64, len as u64, 3];
            rig.attacker.ask(Op::StartZeroing, &args);
        }
    }

    let (mut step_ticks, mut touch_ticks) = (Vec::new(), Vec::new());
    let mut change = |rig: &mut Rig, to: ClientId, timed: bool| -> Result<(), Error> {
        let start = now();
        let grant = rig.step(to)?;
        if ahead {
            rig.manager.map_ahead(rig.buffer)?;
        }
        let ticks = now() - start;
        // Writes, so that a page is there for the next step even if somebody clears them.
        let client = if to == rig.next_id { &rig.next } else { &rig.attacker };
        let [touch, ..] = client.ask(Op::Touch, &[grant.address as u64, len as u64]);
        if timed {
            step_ticks.push(ticks);
            touch_ticks.push(touch as i64);
        }
        Ok(())
    };
    for sample in 0..SAMPLES + 4 {
        // The first ones warm the caches up.
        let (to_attacker, to_next) = (rig.attacker_id, rig.next_id);
        change(&mut rig, to_attacker, false)?;
        change(&mut rig, to_next, sample >= 4)?;
    }
    stop.store(true, SeqCst);
    for thread in spinning {
        let _ = thread.join();
    }
    let entries = match (construction, ahead) {
        (Construction::Move, false) => "on-fault",
        (Construction::Move, true) => "ahead",
        _ => "at-grant",
    };
    let context = format!("{}|{entries}|{load:?}", construction.name());
    print(&context, len, "step", step_ticks);
    print(&context, len, "first-touch", touch_ticks);
    Ok(())
}

/// What moving the bytes would cost instead: a copy between two buffers that are mapped and warm.
fn copy(len: usize) -> Result<(), Status> {
    let (mut from, mut to) = (vec![1u8; len], vec![0u8; len]);
    let mut ticks = Vec::new();
    for _ in 0..SAMPLES {
        let start = now();
        to.copy_from_slice(black_box(&from));
        black_box(&mut to);
        ticks.push(now() - start);
        from[0] ^= 1;
    }
    print("copy|-|Quiet", len, "copy", ticks);

    // The same by system call, between a VMO and the caller's memory.
    let vmo = Vmo::create(len as u64)?;
    vmo.write(&from, 0)?;
    let ticks = (0..SAMPLES)
        .map(|_| {
            let start = now();
            vmo.read(&mut to, 0).map(|()| now() - start)
        })
        .collect::<Result<_, _>>()?;
    print("copy|-|Quiet", len, "vmo-read", ticks);
    Ok(())
}
