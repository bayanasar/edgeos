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
    /// Reads of one byte, with this many refused calls while each lasts.
    TransfersAndRefused(u32),
    /// Reads from an address where there is no chip: the transfer ends after
    /// the first byte. With this many refused calls while each lasts.
    Nobody(u32),
    /// Reads of one byte that have to be over this many microseconds after the
    /// submit: too soon for some of them.
    Hasty(u64),
    /// The sensor's soft reset, then transfers for as long as the chip refuses
    /// them, and again.
    Reset,
}

pub const WAYS: [Way; 50] = [
    Way::Nothing,
    Way::Set,
    Way::Cancel,
    Way::TimerLongest,
    Way::SetAhead(2000),
    Way::SetAhead(2500),
    Way::SetAhead(2750),
    Way::SetAhead(3000),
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
    Way::TransfersAndRefused(1),
    Way::TransfersAndRefused(2),
    Way::TransfersAndRefused(3),
    Way::TransfersAndRefused(5),
    Way::Nobody(0),
    Way::Nobody(1),
    Way::Nobody(2),
    Way::Nobody(3),
    Way::Nobody(5),
    Way::Hasty(10),
    Way::Hasty(20),
    Way::Hasty(40),
    Way::Hasty(70),
    Way::Hasty(100),
    Way::Hasty(150),
    Way::Hasty(200),
    Way::Hasty(220),
    Way::Hasty(240),
    Way::Reset,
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
