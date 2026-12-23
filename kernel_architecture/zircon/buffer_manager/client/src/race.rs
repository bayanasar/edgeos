// SPDX-License-Identifier: BSD-3-Clause
//! The attack on a map call that is still under way: some threads look for the mapping and get to
//! work on it, and another one destroys the region under it, so that the call fails after all.

use crate::Background;
use fuchsia_runtime::vmar_root_self;
use std::sync::atomic::Ordering::SeqCst;
use wire::Race;
use zx::{MonotonicTicks, Status, VmarFlags, VmarOp, Vmo};

/// Threads that work on the mapping. With the one that destroys it and the manager's that is 4.
const HOLDERS: u32 = 2;

pub fn start(background: &mut Background, shared: &Vmo, len: usize) -> Result<(), Status> {
    let access = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE;
    let page = zx::system_get_page_size() as usize;
    let address = vmar_root_self().map(0, shared, 0, page, access)?;
    // SAFETY: the page is mapped for as long as this process lives, a `Race` fits into it and may
    // have any contents, and everybody uses it through atomics only.
    let race: &'static Race = unsafe { &*(address as *const Race) };

    for _ in 0..HOLDERS {
        background.spawn(move || {
            let address = race.address.load(SeqCst) as usize;
            vmar_root_self().op_range(VmarOp::ZERO, address, len).is_ok()
        });
    }
    let mut last = race.started.load(SeqCst);
    background.spawn(move || {
        let round = race.started.load(SeqCst);
        if round == last {
            std::hint::spin_loop();
            return false;
        }
        last = round;
        let start = MonotonicTicks::get().into_raw();
        let delay = race.delay.load(SeqCst) as i64;
        while MonotonicTicks::get().into_raw() - start < delay {
            std::hint::spin_loop();
        }
        // SAFETY: nothing in this process refers to the grant.
        let gone = unsafe { vmar_root_self().unmap(race.address.load(SeqCst) as usize, len) };
        race.ended.store(round, SeqCst);
        gone.is_ok()
    });
    Ok(())
}
