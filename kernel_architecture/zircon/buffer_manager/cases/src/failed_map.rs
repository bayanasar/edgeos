// SPDX-License-Identifier: BSD-3-Clause
//! A grant whose map call fails. The kernel puts the mapping in place first, and if the client
//! destroys its region right then, the call fails after that. A system call of the client's that
//! found the mapping in between holds the buffer, so the failure does not make it free.

use crate::clients::Env;
use crate::report::Report;
use crate::rig::{Construction, Rig, admit, after, far, map_slice, page};
use buffer_manager::{Access, Error, Event};
use fuchsia_runtime::vmar_root_self;
use std::hint::spin_loop;
use std::sync::atomic::Ordering::SeqCst;
use wire::{Op, Race, word};
use zx::{MonotonicInstant, MonotonicTicks, Status, VmarFlags, Vmo, VmoChildOptions};

const MARKER: u64 = 0x0b;

fn destroy_region(rig: &Rig) -> Result<(), Status> {
    let args = [rig.address(rig.attacker_id) as u64, rig.len as u64, 0];
    rig.attacker.attempt(Op::Unmap, &args, Vec::new())
}

/// The same every time: the map fails because the region is gone already, and a slice that the test
/// itself holds stands in for the system call.
pub fn stand_in(env: &Env, report: &mut Report) -> Result<(), Error> {
    let start = || -> Result<(Rig, Vmo, Vmo), Status> {
        let rig = Rig::new(env, Construction::Mapped, 4 * page())?;
        destroy_region(&rig)?;
        let buffer = rig.fixed.as_ref().ok_or(Status::BAD_STATE)?;
        let buffer = buffer.duplicate_handle(zx::Rights::SAME_RIGHTS)?;
        let held = buffer.create_child(VmoChildOptions::SLICE, 0, rig.len as u64)?;
        Ok((rig, buffer, held))
    };

    let (mut rig, _, held) = start()?;
    let failed = rig.grant(rig.attacker_id, far());
    let fails = matches!(failed, Err(Error::Unmappable(_)));
    report.expect("the map fails", fails, format_args!("{failed:?}"));
    let early = rig.manager.poll(MonotonicInstant::get());
    let next = rig.grant(rig.next_id, far());
    let refused = early.is_empty() && next == Err(Error::NotReturned);
    let what = "no grant while something holds it";
    report.expect(what, refused, format_args!("{early:?}, {next:?}"));
    drop(held);
    let events = rig.manager.poll(MonotonicInstant::get());
    let back = events == [Event::Returned(rig.buffer)];
    report.expect("it comes back when that ends", back, format_args!("{events:?}"));
    let new = rig.grant(rig.next_id, far())?;
    rig.fill(&rig.next, new, MARKER);
    let damage = rig.damage(&rig.next, new, MARKER);
    report.expect("the next owner gets it", damage == 0, format_args!("{damage} words"));

    // The deadline of the grant that failed counts as that of any other.
    let (mut rig, _, held) = start()?;
    let limit = after(100);
    let failed = rig.grant(rig.attacker_id, limit);
    limit.sleep();
    let events = rig.manager.poll(MonotonicInstant::get());
    let next = rig.grant(rig.next_id, far());
    let ended = rig.attacker.has_ended(after(5_000));
    drop(held);
    let after_that = rig.manager.poll(MonotonicInstant::get());
    let aside = matches!(failed, Err(Error::Unmappable(_)))
        && events == [Event::SetAside(rig.buffer, rig.attacker_id)]
        && next == Err(Error::NotReturned)
        && ended
        && rig.manager.is_barred(rig.attacker_id)
        && after_that == [Event::Returned(rig.buffer)];
    let detail = format_args!("{events:?}, {next:?}, ended {ended}, {after_that:?}");
    report.expect("it is set aside at the deadline", aside, detail);

    // The control: the failure is taken for the return.
    let (rig, buffer, held) = start()?;
    let failed = map_slice(rig.manager.region(rig.attacker_id), &buffer, rig.len);
    let new = rig.map_carelessly(rig.next_id)?;
    rig.fill(&rig.next, new, MARKER);
    let words = rig.len / 8;
    let read = held.read_to_vec::<u64>(0, words as u64)?;
    let seen = (0..words).filter(|&i| read[i] == word(MARKER, i as u64)).count();
    let shown = failed.is_err() && seen == words;
    let detail = format_args!("{failed:?}, then {seen} marker words read");
    report.control("a failed map taken for the return", shown, detail);
    Ok(())
}

/// The race itself. Each try takes the attacker on with a new region, and it destroys that at the
/// moment of the grant, while its other threads clear whatever is mapped there. The moment moves with
/// every outcome towards the gap inside the map call.
pub fn race(env: &Env, report: &mut Report) -> Result<(), Error> {
    const PAGES: usize = 256;
    const TRIES: u64 = 20_000;
    const ENOUGH: u64 = 10;
    let children = |buffer: &Vmo| buffer.info().map(|info| info.num_children);

    let mut rig = Rig::new(env, Construction::Mapped, PAGES * page())?;
    let buffer = rig.fixed.take().ok_or(Status::BAD_STATE)?;
    let shared = Vmo::create(page() as u64)?;
    let access = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE;
    let address = vmar_root_self().map(0, &shared, 0, page(), access)?;
    // SAFETY: the page stays mapped, a `Race` fits into it and may have any contents, and everybody
    // uses it through atomics only.
    let race: &'static Race = unsafe { &*(address as *const Race) };
    rig.attacker.attempt(Op::StartRace, &[rig.len as u64], vec![shared.into()])?;

    // The clearing gets to the last page last.
    let last_page = ((PAGES - 1) * page()) as u64;
    // A tenth of a microsecond.
    let fine = (MonotonicTicks::per_second() / 10_000_000).max(1);
    let (mut delay, mut stride, mut later) = (0, fine, true);
    let (mut tries, mut early, mut late, mut held) = (0, 0, 0, 0);
    let (mut wrong, mut damaged) = (0, 0);
    while tries < TRIES && held < ENOUGH && damaged < ENOUGH {
        tries += 1;
        let id = admit(&mut rig.manager, &rig.attacker)?;
        race.address.store(rig.address(id) as u64, SeqCst);
        let jitter = (word(MARKER, tries) % (4 * fine as u64)) as i64;
        race.delay.store((delay + jitter) as u64, SeqCst);
        race.started.store(tries, SeqCst);
        let lent = rig.manager.lend(rig.buffer, id, Access::ReadWrite, far());
        // Which way to move the moment, if the gap was missed.
        let miss = match lent {
            Ok(_) => {
                late += 1;
                Some(false)
            }
            Err(Error::Unmappable(_)) => match rig.grant(rig.next_id, far()) {
                Err(Error::NotReturned) => {
                    held += 1;
                    None
                }
                next => {
                    next?;
                    early += 1;
                    // The next owner writes something. The test does it, which is faster.
                    buffer.write(&word(MARKER, tries).to_le_bytes(), last_page)?;
                    // One child is the next owner's. Another one is somebody else's.
                    wrong += u64::from(children(&buffer)? > 1);
                    while children(&buffer)? > 1 {}
                    let found = buffer.read_to_vec::<u64>(last_page, 1)?;
                    damaged += u64::from(found != [word(MARKER, tries)]);
                    Some(true)
                }
            },
            Err(error) => return Err(error),
        };
        if let Some(miss) = miss {
            stride = if miss == later { (2 * stride).min(1000 * fine) } else { fine };
            later = miss;
            delay = (delay + if later { stride } else { -stride }).max(0);
        }
        if !rig.retrieve(5_000)? {
            return Err(Error::NotReturned);
        }
        while race.ended.load(SeqCst) != tries {
            spin_loop();
        }
    }
    rig.attacker.ask(Op::Stop, &[]);
    let detail = format_args!(
        "{tries} tries: {late} maps went through, {early} failed and left the buffer free, {held} \
         failed and left it held; {wrong} grants while somebody else held it, {damaged} damaged"
    );
    let holds = wrong == 0 && damaged == 0 && held > 0;
    report.expect("no grant while something holds it", holds, detail);
    Ok(())
}
