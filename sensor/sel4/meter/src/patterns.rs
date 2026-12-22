// SPDX-License-Identifier: BSD-3-Clause
//! The ways in which `hammer.rs` loads the servers. `observer.rs` chooses one
//! after the other, through a page that the two share.

use core::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use sel4_microkit::memory_region_symbol;

/// What the client does without end.
#[derive(Clone, Copy, Debug)]
#[allow(dead_code)] // Each program reads some of the fields only.
pub enum Way {
    Nothing,
    /// Deadlines that never come.
    Set,
    /// Deadlines this many nanoseconds ahead of its own reading.
    SetAhead(u64),
    SetAndWait(u64),
    Cancel,
    TimerLongest,
    Push,
    MatrixLongest,
    Fetch,
    Collect,
    I2cLongest,
    /// A request that is over before it starts, and its collect.
    Expired,
    /// Transfers without a pause, each a write of these bytes, or a read of one.
    Transfers(&'static [u8]),
    /// As above, and calls all the time that they last.
    TransfersAndCalls,
}

pub const WAYS: [Way; 43] = [
    Way::Nothing,
    Way::Set,
    Way::Cancel,
    Way::TimerLongest,
    Way::SetAhead(2000),
    Way::SetAhead(2400),
    Way::SetAhead(2450),
    Way::SetAhead(2500),
    Way::SetAhead(2550),
    Way::SetAhead(2600),
    Way::SetAhead(2650),
    Way::SetAhead(2700),
    Way::SetAhead(2750),
    Way::SetAhead(2800),
    Way::SetAhead(2850),
    Way::SetAhead(2900),
    Way::SetAhead(2950),
    Way::SetAhead(3000),
    Way::SetAhead(3050),
    Way::SetAhead(3100),
    Way::SetAhead(3250),
    Way::SetAhead(3500),
    Way::SetAhead(4000),
    Way::SetAhead(5000),
    Way::SetAhead(6000),
    Way::SetAhead(7000),
    Way::SetAhead(8000),
    Way::SetAhead(10000),
    Way::SetAndWait(3000),
    Way::SetAndWait(5000),
    Way::SetAndWait(10000),
    Way::SetAndWait(20000),
    Way::Push,
    Way::MatrixLongest,
    Way::Fetch,
    Way::Collect,
    Way::I2cLongest,
    Way::Expired,
    // The number of a register, 2 bytes on the bus; the sensor's mode register,
    // to asleep, 3; and a read, 2.
    Way::Transfers(&[0xD0]),
    Way::Transfers(&[0xF4, 0]),
    Way::Transfers(&[]),
    Way::TransfersAndCalls,
    Way::Nothing,
];

/// The first says which way it is, the second how often it was gone.
fn word(n: usize) -> &'static AtomicUsize {
    let page = memory_region_symbol!(ways: *mut AtomicUsize);
    // SAFETY: the system file maps the page to the two domains, which use it as
    // atomic words and nothing else.
    unsafe { &*page.as_ptr().add(n) }
}

/// The place in [`WAYS`] of the present one.
#[allow(dead_code)]
pub fn current() -> usize {
    word(0).load(Relaxed)
}

#[allow(dead_code)]
pub fn choose(way: usize) {
    word(0).store(way, Relaxed);
}

/// How often the client went the present way since [`choose`].
#[allow(dead_code)]
pub fn counted() -> usize {
    word(1).load(Relaxed)
}

#[allow(dead_code)]
pub fn count() {
    word(1).fetch_add(1, Relaxed);
}
