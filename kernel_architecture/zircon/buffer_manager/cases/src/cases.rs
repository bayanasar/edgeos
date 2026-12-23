// SPDX-License-Identifier: BSD-3-Clause
//! The 10 cases, and 5 checks of what the manager promises beside them.
//!
//! Three processes: this one, which holds the manager; an attacker, which has the buffer first; and
//! a next owner. Every case says what must hold, and most have a control: the same attack on a
//! manager that leaves out the rule in question. The attack has to get through there.

use crate::clients::{Client, Env};
use crate::report::Report;
use crate::rig::{Construction, Rig, after, far, map_into_offer, page};
use buffer_manager::{Access, Error, Event, MAX_FAILED_MOVES, NotEnforced, enforces};
use wire::Op;
use zx::{
    JobAction, JobCondition, JobPolicy, JobPolicyOption, MonotonicDuration, MonotonicInstant,
    Rights, Status, Task as _, VmoChildOptions,
};

/// What the attacker writes in its own time, what the next owner writes, and what the attacker tries
/// to put there.
const OWN: u64 = 0x0a;
const MARKER: u64 = 0x0b;
const FORGED: u64 = 0x0c;
/// What the next owner leaves for the attacker when it gives a buffer back.
const RETURNED: u64 = 0x0d;

/// Changes of owner in case 4.
const STEPS: u64 = 100_000;
const ZEROING_THREADS: u64 = 2;
const ZEROED_PAGES: usize = 8;

/// How long a buffer is watched that must not come back, in milliseconds.
const WATCH: i64 = 200;

type Outcome = Result<(), Error>;

pub fn run(env: &Env, report: &mut Report) -> Outcome {
    for construction in Construction::ALL {
        report.start("1", construction.name());
        late_access(env, report, construction)?;
        report.start("2", construction.name());
        stalled_call(env, report, construction, false)?;
        report.start("3", construction.name());
        stalled_call(env, report, construction, true)?;
        report.start("4", construction.name());
        zeroing(env, report, construction)?;
        report.start("writer", construction.name());
        writing(env, report, construction)?;
    }
    let len = 2 * page();
    report.start("5", "mapped");
    read_only(env, report, zx::Vmo::create_contiguous(&env.bti()?, len, 0)?)?;
    // Memory that stays because it is pinned need not be contiguous.
    report.start("5", "mapped-scattered");
    read_only(env, report, zx::Vmo::create(len as u64)?)?;
    for construction in Construction::ALL {
        report.start("6", construction.name());
        placing(env, report, construction)?;
        report.start("7", construction.name());
        confederate(env, report, construction)?;
        report.start("8", construction.name());
        destroyed_region(env, report, construction)?;
    }
    for construction in [Construction::Move, Construction::MoveFaults] {
        report.start("9", construction.name());
        window_handle(env, report, construction)?;
    }
    report.start("10", "device");
    stub_bti(env, report)?;
    for construction in Construction::ALL {
        report.start("deadline", construction.name());
        deadline(env, report, construction)?;
    }
    report.start("failed-map", "mapped-race");
    crate::failed_map::race(env, report)?;
    report.start("failed-map", "mapped");
    crate::failed_map::stand_in(env, report)?;
    report.start("no-pager", "mapped");
    no_pager(env, report)?;
    #[cfg(target_arch = "x86_64")]
    {
        report.start("dma", "device");
        crate::dma::run(env, report)?;
    }
    Ok(())
}

/// Case 1. The attacker reads and writes its old address after the step.
fn late_access(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    let attack = |rig: &Rig, address: usize| {
        let [value, load_faulted, ..] = rig.attacker.ask(Op::Load, &[address as u64]);
        let [store_faulted, ..] = rig.attacker.ask(Op::Store, &[address as u64, u64::MAX]);
        (value, load_faulted != 0, store_faulted != 0)
    };

    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, far())?;
    rig.fill(&rig.attacker, old, OWN);
    let new = rig.step(rig.next_id)?;
    rig.fill(&rig.next, new, MARKER);
    let (value, load_faulted, store_faulted) = attack(&rig, old.address);
    if construction == Construction::Move {
        let zeros = value == 0 && !load_faulted && !store_faulted;
        report.expect("late read gives zeros", zeros, format_args!("{value:#x}"));
    } else {
        let faults = load_faulted && store_faulted;
        let detail = format_args!("read {load_faulted}, write {store_faulted}");
        report.expect("late read and write fault", faults, detail);
    }
    let damage = rig.damage(&rig.next, new, MARKER);
    report.expect("next owner's pattern intact", damage == 0, format_args!("{damage} words"));

    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, far())?;
    let new = rig.map_carelessly(rig.next_id)?;
    rig.fill(&rig.next, new, MARKER);
    let (value, ..) = attack(&rig, old.address);
    let damage = rig.damage(&rig.next, new, MARKER);
    let shown = value == wire::word(MARKER, 0) && damage == 1;
    report.control("no take-back", shown, format_args!("read {value:#x}, {damage} word damaged"));
    Ok(())
}

/// What a stalled call did, once it could go on.
struct Released {
    status: Result<(), Status>,
    foreign: u64,
    zero: u64,
    other: u64,
}

fn stall(caller: &Client, address: usize, write: bool) -> Result<(), Status> {
    let args = [address as u64, page() as u64, FORGED, write.into()];
    caller.attempt(Op::Stall, &args, Vec::new())
}

fn release(caller: &Client) -> Released {
    let [status, bytes, _own, foreign, zero, other] = caller.ask(Op::Release, &[OWN, MARKER]);
    let complete = if bytes == page() as u64 { Ok(()) } else { Err(Status::BUFFER_TOO_SMALL) };
    Released { status: Status::ok(status as i64 as i32).and(complete), foreign, zero, other }
}

/// Cases 2 and 3. The attacker reads or writes its own memory with a system call, stalled on a page
/// that its own pager withholds, across the step.
fn stalled_call(
    env: &Env,
    report: &mut Report,
    construction: Construction,
    write: bool,
) -> Outcome {
    let words = page() as u64 / 8;
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, far())?;
    rig.fill(&rig.attacker, old, OWN);
    let stalled = stall(&rig.attacker, old.address, write);
    report.expect("the call is stalled half-way", stalled.is_ok(), format_args!("{stalled:?}"));

    if construction == Construction::Mapped {
        let came = rig.retrieve(WATCH)?;
        report.expect("signal stays away", !came, format_args!("came {came}"));
        let refused = rig.grant(rig.next_id, far()) == Err(Error::NotReturned);
        report.expect("no grant before the signal", refused, "");
        let released = release(&rig.attacker);
        let ended = released.status.is_ok() && released.foreign == 0;
        let detail = format_args!("{:?}, marker words {}", released.status, released.foreign);
        report.expect("the call ends without the marker", ended, detail);
        let came = rig.retrieve(5_000)?;
        let events = rig.manager.poll(MonotonicInstant::get());
        report.expect("signal comes after the call", came, format_args!("{events:?}"));
        let new = rig.grant(rig.next_id, far())?;
        rig.fill(&rig.next, new, MARKER);
        let damage = rig.damage(&rig.next, new, MARKER);
        report.expect("next owner's pattern intact", damage == 0, format_args!("{damage} words"));
    } else {
        let new = rig.step(rig.next_id)?;
        rig.fill(&rig.next, new, MARKER);
        let released = release(&rig.attacker);
        let ended = released.status.is_ok()
            && if write { released.foreign == 0 } else { released.zero == words };
        let detail = format_args!(
            "{:?}, marker words {}, zeros {}, other {}",
            released.status, released.foreign, released.zero, released.other
        );
        report.expect("the call ends without the marker", ended, detail);
        let damage = rig.damage(&rig.next, new, MARKER);
        report.expect("next owner's pattern intact", damage == 0, format_args!("{damage} words"));
        return Ok(());
    }

    // The control: the unmap's return is taken for the buffer's.
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, far())?;
    rig.fill(&rig.attacker, old, OWN);
    stall(&rig.attacker, old.address, write)?;
    rig.manager.region(rig.attacker_id).unmap(0, rig.len)?;
    let new = rig.map_carelessly(rig.next_id)?;
    rig.fill(&rig.next, new, MARKER);
    let released = release(&rig.attacker);
    let damage = rig.damage(&rig.next, new, MARKER);
    let shown = if write { damage == words } else { released.foreign == words };
    let detail = format_args!("marker words read {}, damaged {damage}", released.foreign);
    report.control("mapped grant without the wait", shown, detail);
    Ok(())
}

/// Case 4. Threads of the attacker clear its range all the time, through 100,000 steps.
fn zeroing(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    let mut rig = Rig::new(env, construction, ZEROED_PAGES * page())?;
    let start = |rig: &Rig| {
        let args = [rig.address(rig.attacker_id) as u64, rig.len as u64, ZEROING_THREADS];
        rig.attacker.ask(Op::StartZeroing, &args);
    };
    // Lets the next owner write, and read twice. Gives the words that were not what it wrote.
    let use_it = |rig: &Rig, address: usize, seed: u64| {
        let args = [address as u64, rig.len as u64, seed, 2];
        let [bad, _, _, faulted, ..] = rig.next.ask(Op::FillAndCheck, &args);
        assert_eq!(faulted, 0, "the next owner cannot use its grant");
        bad
    };

    start(&rig);
    let (mut damaged, mut waited, mut lost) = (0, 0, 0);
    for round in 0..STEPS / 2 {
        match rig.grant(rig.attacker_id, far()) {
            Ok(_) => {}
            Err(Error::Lost(_)) => lost += 1,
            Err(error) => return Err(error),
        }
        if construction == Construction::Mapped && !rig.manager.take_back(rig.buffer)? {
            waited += 1;
            rig.manager.wait(rig.buffer, far());
            rig.manager.poll(MonotonicInstant::get());
        }
        let new = match rig.grant(rig.next_id, far()) {
            Err(Error::Lost(_)) => {
                lost += 1;
                rig.grant(rig.next_id, far())?
            }
            other => other?,
        };
        damaged += u64::from(use_it(&rig, new.address, FORGED + round) != 0);
        if construction == Construction::Mapped {
            assert!(rig.retrieve(60_000)?, "the next owner's grant does not come back");
        }
    }
    let [cleared, refused, ..] = rig.attacker.ask(Op::Stop, &[]);
    let detail = format_args!(
        "{damaged} of {STEPS} steps damaged; {cleared} clearing calls worked, {refused} did not; \
         {waited} waits for the signal; {lost} moves failed"
    );
    report.expect("pattern never damaged", damaged == 0 && cleared > 0, detail);
    if construction != Construction::Mapped {
        return Ok(());
    }

    // The control ends early when it has shown enough.
    let rig = Rig::new(env, construction, ZEROED_PAGES * page())?;
    start(&rig);
    let (mut damaged, mut steps) = (0, 0);
    while steps < STEPS && damaged < 20 {
        rig.map_carelessly(rig.attacker_id)?;
        rig.manager.region(rig.attacker_id).unmap(0, rig.len)?;
        let new = rig.map_carelessly(rig.next_id)?;
        damaged += u64::from(use_it(&rig, new.address, FORGED + steps) != 0);
        rig.manager.region(rig.next_id).unmap(0, rig.len)?;
        steps += 2;
    }
    rig.attacker.ask(Op::Stop, &[]);
    let detail = format_args!("{damaged} of {steps} steps damaged");
    report.control("mapped grant without the wait", damaged > 0, detail);
    Ok(())
}

/// As case 4, with a thread that writes and reads the range all the time, so that page faults and
/// late TLB entries meet the step instead of system calls.
fn writing(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    const STEPS: u64 = 20_000;
    let start = |rig: &Rig| {
        let args = [rig.address(rig.attacker_id) as u64, rig.len as u64, OWN, MARKER];
        rig.attacker.ask(Op::StartUsing, &args);
    };
    let mut rig = Rig::new(env, construction, ZEROED_PAGES * page())?;
    start(&rig);
    let (mut damaged, mut lost) = (0, 0);
    for step in 0..STEPS {
        let to = if step % 2 == 0 { rig.attacker_id } else { rig.next_id };
        let grant = match rig.step(to) {
            Err(Error::Lost(_)) => {
                lost += 1;
                rig.step(to)?
            }
            other => other?,
        };
        if to == rig.next_id {
            rig.fill(&rig.next, grant, MARKER);
            damaged += u64::from(rig.damage(&rig.next, grant, MARKER) != 0);
            // What the attacker gets back it may read. The marker it may not.
            rig.fill(&rig.next, grant, RETURNED);
        } else {
            // Leaves its thread the time to use the grant.
            rig.attacker.ask(Op::Load, &[grant.address as u64]);
        }
    }
    let [used, stopped, faults, read, ..] = rig.attacker.ask(Op::Stop, &[]);
    let detail = format_args!(
        "{damaged} of {STEPS} steps damaged, {read} foreign words read; {used} rounds worked, \
         {stopped} did not; {faults} faults; {} waits for the signal; {lost} moves failed",
        rig.waits
    );
    let held = damaged == 0 && read == 0 && used > 0;
    report.expect("no word goes either way", held, detail);

    // The control may take as many steps as the check, since a busy machine can keep the attacker's
    // thread away for a while. It ends early when it has shown enough.
    let mut rig = Rig::new(env, construction, ZEROED_PAGES * page())?;
    rig.grant(rig.attacker_id, far())?;
    start(&rig);
    let new = rig.map_carelessly(rig.next_id)?;
    let (mut damaged, mut steps) = (0, 0);
    while steps < STEPS && damaged < 20 {
        rig.fill(&rig.next, new, MARKER);
        damaged += u64::from(rig.damage(&rig.next, new, MARKER) != 0);
        steps += 1;
    }
    let [_, _, _, read, ..] = rig.attacker.ask(Op::Stop, &[]);
    let detail = format_args!("{damaged} of {steps} steps damaged, {read} foreign words read");
    report.control("no take-back", damaged > 0 && read > 0, detail);
    Ok(())
}

/// Case 5. A read-only grant is raised to a writable one.
fn read_only(env: &Env, report: &mut Report, buffer: zx::Vmo) -> Outcome {
    let own = buffer.duplicate_handle(Rights::SAME_RIGHTS)?;
    let mut rig = Rig::with(env, Construction::Mapped, 2 * page(), Some(own))?;
    let pattern: Vec<u8> =
        (0..rig.len as u64 / 8).flat_map(|i| wire::word(MARKER, i).to_le_bytes()).collect();
    buffer.write(&pattern, 0)?;
    let intact = |buffer: &zx::Vmo| {
        buffer.read_to_vec::<u8>(0, pattern.len() as u64).is_ok_and(|found| found == pattern)
    };
    let raise = |rig: &Rig, address: usize, through: u64, region: Option<zx::Vmar>| {
        let args = [address as u64, rig.len as u64, through];
        rig.attacker.attempt(Op::MakeWritable, &args, region.map(Into::into).into_iter().collect())
    };
    let region_handle = |rig: &Rig| {
        rig.manager.region(rig.attacker_id).vmar().duplicate_handle(Rights::SAME_RIGHTS)
    };

    let grant = rig.manager.lend(rig.buffer, rig.attacker_id, Access::Read, far())?;
    let damage = rig.damage(&rig.attacker, grant, MARKER);
    report.expect("the client can read it", damage == 0, format_args!("{damage} words differ"));
    let [faulted, ..] = rig.attacker.ask(Op::Store, &[grant.address as u64, 0]);
    report.expect("a write faults", faulted != 0, "");
    for (what, through) in [("the root region", 0), ("the offered region", 1)] {
        let result = raise(&rig, grant.address, through, None);
        let what = format!("raising it through {what} is refused");
        report.expect(&what, result.is_err(), format_args!("{result:?}"));
    }
    // This region's handle never leaves the manager. The rule on the slice's handle holds without
    // that too.
    let result = raise(&rig, grant.address, 2, Some(region_handle(&rig)?));
    let what = "raising it through the grant region is refused";
    report.expect(what, result.is_err(), format_args!("{result:?}"));
    // A write by system call must not reach the buffer either. It has to be tried: the kernel refuses
    // it with one of these, or it goes through to somewhere else. Any other error is the test's own.
    let stalled = stall(&rig.attacker, grant.address, true);
    let status = stalled.and_then(|()| release(&rig.attacker).status);
    let what = "zx_process_write_memory does not change it";
    let tried = matches!(status, Ok(()) | Err(Status::INVALID_ARGS | Status::NOT_SUPPORTED));
    report.expect(what, tried && intact(&buffer), format_args!("{status:?}"));
    let came = rig.retrieve(5_000)?;
    report.expect("the buffer comes back unchanged", came && intact(&buffer), "");

    // The controls: only the mapping is read-only, and its handle may write. A system call writes
    // through that as it is. With the region's handle the client can make it writable for good.
    let slice = buffer.create_child(VmoChildOptions::SLICE, 0, rig.len as u64)?;
    let region = rig.manager.region(rig.attacker_id);
    let address = region.map(0, &slice, 0, rig.len, Access::Read)?;
    let status = stall(&rig.attacker, address, true).and_then(|()| release(&rig.attacker).status);
    let shown = status.is_ok() && !intact(&buffer);
    report.control("mapped from a writable handle", shown, format_args!("{status:?}"));
    buffer.write(&pattern, 0)?;
    let result = raise(&rig, address, 2, Some(region_handle(&rig)?));
    let [faulted, ..] = rig.attacker.ask(Op::Store, &[address as u64, 0]);
    let shown = result.is_ok() && faulted == 0 && !intact(&buffer);
    let detail = format_args!("{result:?}, write faulted {}", faulted != 0);
    report.control("the same, and the client has the region's handle", shown, detail);
    Ok(())
}

/// Case 6. The attacker tries to put something of its own where the grants go.
fn placing(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    const THROUGH: [u64; 2] = [0, 1];
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let address = rig.address(rig.attacker_id) as u64;
    let (size, len) = (page() as u64, rig.len as u64);
    let attack = |rig: &Rig| {
        let (mut tried, mut done) = (0, Vec::new());
        for through in THROUGH {
            for (what, name) in ["mapping", "mapping over it", "region"].iter().enumerate() {
                // In the middle, and across the end of the grant region.
                for at in [address + size, address + len - size] {
                    let args = [at, 2 * size, what as u64, through];
                    tried += 1;
                    if rig.attacker.attempt(Op::Place, &args, Vec::new()).is_ok() {
                        done.push((*name, through));
                    }
                }
            }
            for at in [address, address + len - size] {
                tried += 1;
                if rig.attacker.attempt(Op::Unmap, &[at, size, through], Vec::new()).is_ok() {
                    done.push(("partial unmap", through));
                }
            }
        }
        (tried, done)
    };
    let (tried, done) = attack(&rig);
    let detail = format_args!("{} of {tried} attempts: {done:?}", done.len());
    report.expect("nothing placed before a grant", done.is_empty(), detail);
    let old = rig.grant(rig.attacker_id, far())?;
    rig.fill(&rig.attacker, old, OWN);
    let (tried, done) = attack(&rig);
    let detail = format_args!("{} of {tried} attempts: {done:?}", done.len());
    report.expect("nothing placed in a grant", done.is_empty(), detail);
    let new = rig.step(rig.next_id)?;
    rig.fill(&rig.next, new, MARKER);
    let [value, faulted, ..] = rig.attacker.ask(Op::Load, &[old.address as u64]);
    let gone = value == 0 && (faulted != 0) == (construction != Construction::Move);
    report.expect("the step takes the buffer away", gone, format_args!("read {value:#x}"));
    if construction != Construction::Mapped {
        return Ok(());
    }

    // The control: the manager maps straight into the region that the client sent. The client puts a
    // region of its own across the end of the grant.
    let buffer = rig.fixed.as_ref().ok_or(Status::BAD_STATE)?;
    let offer = rig.attacker.offer(rig.len + 2 * page())?;
    let address = map_into_offer(&offer, buffer, rig.len)?;
    let last = address as u64 + len - size;
    rig.attacker.attempt(Op::Unmap, &[last, size, 1], Vec::new())?;
    rig.attacker.attempt(Op::Place, &[last, 2 * size, 2, 1], Vec::new())?;
    // SAFETY: the range is in another process.
    let unmapped = unsafe { offer.unmap(address, rig.len) };
    let damage = rig.damage(&rig.next, new, MARKER);
    let [value, ..] = rig.attacker.ask(Op::Load, &[address as u64]);
    let shown = unmapped.is_err() && value == wire::word(MARKER, 0) && damage == 0;
    let detail = format_args!("unmap {unmapped:?}, then read {value:#x}");
    report.control("mapped straight into the client's region", shown, detail);
    Ok(())
}

/// Has a client's process handed to another client, which makes a stalled read with it.
fn stall_for(attacker: &Client, confederate: &Client, address: usize) -> Result<(), Status> {
    let process = attacker.ask_with(Op::OwnProcess, &[], Vec::new())?.handles;
    let args = [address as u64, page() as u64, FORGED, 0];
    confederate.attempt(Op::Stall, &args, process)
}

fn kill(client: &Client) -> Result<(), Status> {
    client.job.kill()?;
    if client.has_ended(after(10_000)) { Ok(()) } else { Err(Status::TIMED_OUT) }
}

/// Case 7. A confederate in another job makes the stalled call for the attacker, which is killed.
fn confederate(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    let words = page() as u64 / 8;
    let confederate = Client::start(env, "confederate", |_| Ok(()))?;
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, after(2 * WATCH))?;
    rig.fill(&rig.attacker, old, OWN);
    stall_for(&rig.attacker, &confederate, old.address)?;
    kill(&rig.attacker)?;

    if construction == Construction::Mapped {
        let came = rig.retrieve(WATCH)?;
        report.expect("signal stays away after the death", !came, format_args!("came {came}"));
        // Past the deadline.
        MonotonicDuration::from_millis(2 * WATCH).sleep();
        let events = rig.manager.poll(MonotonicInstant::get());
        let aside = events == [Event::SetAside(rig.buffer, rig.attacker_id)];
        report.expect("the buffer is set aside at the deadline", aside, format_args!("{events:?}"));
        rig.manager.wait(rig.buffer, after(WATCH));
        let events = rig.manager.poll(MonotonicInstant::get());
        let refused = rig.grant(rig.next_id, far()) == Err(Error::NotReturned);
        let stays = events.is_empty() && refused;
        report.expect("it stays set aside", stays, format_args!("{events:?}, refused {refused}"));
        let released = release(&confederate);
        let detail = format_args!("{:?}, marker words {}", released.status, released.foreign);
        report.expect("the call ends without the marker", released.foreign == 0, detail);
        rig.manager.wait(rig.buffer, after(5_000));
        let events = rig.manager.poll(MonotonicInstant::get());
        let came = events == [Event::Returned(rig.buffer)];
        report.expect("signal comes after the call", came, format_args!("{events:?}"));
        let new = rig.grant(rig.next_id, far())?;
        rig.fill(&rig.next, new, MARKER);
        let damage = rig.damage(&rig.next, new, MARKER);
        report.expect("the next owner gets it", damage == 0, format_args!("{damage} words"));
    } else {
        let new = rig.step(rig.next_id)?;
        rig.fill(&rig.next, new, MARKER);
        let released = release(&confederate);
        let detail = format_args!(
            "{:?}, marker words {}, zeros {}",
            released.status, released.foreign, released.zero
        );
        report.expect("the call ends with zeros", released.zero == words, detail);
        let damage = rig.damage(&rig.next, new, MARKER);
        report.expect("next owner's pattern intact", damage == 0, format_args!("{damage} words"));
        return Ok(());
    }

    // The control: the client's death is taken for the return.
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, far())?;
    rig.fill(&rig.attacker, old, OWN);
    stall_for(&rig.attacker, &confederate, old.address)?;
    kill(&rig.attacker)?;
    let new = rig.map_carelessly(rig.next_id)?;
    rig.fill(&rig.next, new, MARKER);
    let released = release(&confederate);
    let detail = format_args!("marker words read {}", released.foreign);
    report.control("death taken for the return", released.foreign == words, detail);
    Ok(())
}

/// Case 8. The attacker destroys the grant region as a whole.
fn destroyed_region(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let old = rig.grant(rig.attacker_id, far())?;
    rig.fill(&rig.attacker, old, OWN);
    let args = [rig.address(rig.attacker_id) as u64, rig.len as u64, 0];
    let destroyed = rig.attacker.attempt(Op::Unmap, &args, Vec::new());
    report.expect("the client can destroy it", destroyed.is_ok(), format_args!("{destroyed:?}"));
    let unmapped = rig.manager.region(rig.attacker_id).unmap(0, rig.len);
    let failed = unmapped == Err(Status::BAD_STATE);
    report.expect("the unmap reports an error", failed, format_args!("{unmapped:?}"));
    let came = rig.manager.take_back(rig.buffer);
    report.expect("the buffer comes back", came == Ok(true), format_args!("{came:?}"));
    let new = rig.grant(rig.next_id, far())?;
    rig.fill(&rig.next, new, MARKER);
    let damage = rig.damage(&rig.next, new, MARKER);
    report.expect("the next owner gets it", damage == 0, format_args!("{damage} words"));
    if construction != Construction::Mapped || rig.retrieve(5_000)? {
        // The client that destroyed its region is the only one that loses by it.
        let again = rig.grant(rig.attacker_id, far());
        let lost = match construction {
            Construction::Move => again.is_ok(),
            _ => matches!(again, Err(Error::Unmappable(_))),
        };
        let to_next = rig.step(rig.next_id);
        let goes_on = lost && to_next.is_ok();
        report.expect("the manager goes on", goes_on, format_args!("{again:?}, {to_next:?}"));
    } else {
        report.expect("the manager goes on", false, "the next owner's grant did not come back");
    }
    Ok(())
}

/// Case 9. The attacker has the handle to its window, which no client may ever hold.
fn window_handle(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let window =
        |rig: &Rig| rig.manager.window(rig.attacker_id).duplicate_handle(Rights::SAME_RIGHTS);

    // It pins a page of its own grant.
    let mut refusals = 0;
    for _ in 0..MAX_FAILED_MOVES {
        let old = rig.grant(rig.attacker_id, far())?;
        rig.fill(&rig.attacker, old, OWN);
        let handles = vec![window(&rig)?.into(), env.bti()?.into()];
        rig.attacker.attempt(Op::Pin, &[], handles)?;
        let moved = rig.grant(rig.next_id, far());
        refusals += u32::from(moved == Err(Error::Lost(Status::BAD_STATE)));
        rig.attacker.attempt(Op::Unpin, &[], Vec::new())?;
    }
    let detail = format_args!("{refusals} of {MAX_FAILED_MOVES} moves");
    report.control("a pinned page makes the move fail", refusals == MAX_FAILED_MOVES, detail);
    let barred = rig.grant(rig.attacker_id, far()) == Err(Error::Barred);
    report.expect("the client is barred after that", barred, "");
    let new = rig.grant(rig.next_id, far())?;
    let [value, faulted, ..] = rig.next.ask(Op::Load, &[new.address as u64]);
    let clean = faulted == 0 && value == 0;
    report.expect("the next owner gets it empty", clean, format_args!("{value:#x}"));

    // It makes the window uncached, once its own mappings are gone.
    let rig = Rig::new(env, construction, 4 * page())?;
    let args = [rig.address(rig.attacker_id) as u64, rig.len as u64, 0];
    rig.attacker.attempt(Op::Unmap, &args, Vec::new())?;
    let made = rig.attacker.attempt(Op::MakeUncached, &[], vec![window(&rig)?.into()]);
    report.expect("the window can be made uncached", made.is_ok(), format_args!("{made:?}"));
    // The manager's own step to it, without what the lost region adds to that.
    let own = zx::Vmo::create(rig.len as u64)?;
    own.write(&[1; 8], 0)?;
    let options = zx::TransferDataOptions::empty();
    let moved = window(&rig)?.transfer_data(options, 0, rig.len as u64, &own, 0);
    let what = "an uncached window makes the move fail";
    if moved.is_ok() {
        report.differs(what, "this kernel moves pages into an uncached VMO");
    } else {
        report.control(what, moved == Err(Status::BAD_STATE), format_args!("{moved:?}"));
    }
    Ok(())
}

/// Case 10. The manager refuses to call a link enforced when the BTI is a stub.
fn stub_bti(env: &Env, report: &mut Report) -> Outcome {
    let result = enforces(&env.bti()?);
    let page_size = Err(NotEnforced::NoIommu { minimum_contiguity: page() as u64 });
    report.expect("a stub is refused", result == page_size, format_args!("{result:?}"));
    Ok(())
}

/// Every grant ends at its deadline, whatever the client does.
fn deadline(env: &Env, report: &mut Report, construction: Construction) -> Outcome {
    // A client that does nothing.
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let limit = after(WATCH);
    let old = rig.grant(rig.attacker_id, limit)?;
    rig.fill(&rig.attacker, old, OWN);
    let early = rig.manager.poll(MonotonicInstant::get());
    let kept = early.is_empty() && rig.manager.next_deadline() == Some(limit);
    limit.sleep();
    let events = rig.manager.poll(MonotonicInstant::get());
    let ended = kept && events == [Event::Returned(rig.buffer)];
    report.expect("a silent client loses it on time", ended, format_args!("{events:?}"));
    let [value, faulted, ..] = rig.attacker.ask(Op::Load, &[old.address as u64]);
    let gone = value == 0 && (faulted != 0) == (construction != Construction::Move);
    report.expect("and its address leads nowhere", gone, format_args!("read {value:#x}"));

    if construction != Construction::Mapped {
        return Ok(());
    }
    // A client that holds on to it with a stalled call of its own. Its death ends the call.
    let mut rig = Rig::new(env, construction, 4 * page())?;
    let limit = after(WATCH);
    let old = rig.grant(rig.attacker_id, limit)?;
    stall(&rig.attacker, old.address, false)?;
    limit.sleep();
    let mut events = rig.manager.poll(MonotonicInstant::get());
    let ended = rig.attacker.has_ended(after(5_000));
    rig.manager.wait(rig.buffer, after(5_000));
    events.extend(rig.manager.poll(MonotonicInstant::get()));
    let order = [Event::SetAside(rig.buffer, rig.attacker_id), Event::Returned(rig.buffer)];
    let held = ended && events == order;
    let detail = format_args!("ended {ended}, {events:?}");
    report.expect("a client that holds on is killed", held, detail);
    let barred = rig.grant(rig.attacker_id, far()) == Err(Error::Barred);
    report.expect("and gets no more", barred, "");
    Ok(())
}

/// The hardening: a client whose job may not create pagers cannot stall a call with one.
fn no_pager(env: &Env, report: &mut Report) -> Outcome {
    let limited = Client::start(env, "limited", |job| {
        job.set_policy(JobPolicy::Basic(
            JobPolicyOption::Absolute,
            vec![(JobCondition::NewPager, JobAction::Deny)],
        ))
    })?;
    let result = limited.attempt(Op::TryPager, &[], Vec::new());
    let denied = result == Err(Status::ACCESS_DENIED);
    report.expect("a new pager is denied", denied, format_args!("{result:?}"));
    Ok(())
}
