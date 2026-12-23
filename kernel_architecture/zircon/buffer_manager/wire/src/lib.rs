// SPDX-License-Identifier: BSD-3-Clause
//! What the test's manager and its clients say to each other, and the patterns they fill buffers
//! with. A command and its answer are both one operation and 6 numbers, with handles as needed.

use std::sync::atomic::AtomicU64;

pub const ARGS: usize = 6;
pub type Args = [u64; ARGS];

/// What a client can be told to do.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u64)]
pub enum Op {
    /// (length) → a handle to a free region of that size in the client's address space. The client
    /// keeps a duplicate.
    Offer,
    /// (address, length, seed) → (words written, fault)
    Fill,
    /// (address, length, seed) → (words that differ, first bad offset, its value, fault)
    Check,
    /// (address, length, seed, rounds) → as `Check`. Fills, then checks this many times.
    FillAndCheck,
    /// (address) → (value, fault)
    Load,
    /// (address, value) → (fault)
    Store,
    /// (address, length) → (ticks) Writes a word in every page.
    Touch,
    /// (address, length, seed, 0 to read or 1 to write) + optionally the process to do it to. Starts
    /// a thread that makes `zx_process_read_memory` or `zx_process_write_memory` stall half-way, on
    /// a page that the client's own pager withholds. → (status, whether the thread is blocked on it)
    Stall,
    /// (own seed, foreign seed) → (status, bytes, words of its own pattern, of the foreign one, words
    /// that are 0, other words). Supplies the page and waits for the call to end. Then sorts what it
    /// read.
    Release,
    /// (address, length, threads) Starts threads that clear the range all the time, through the
    /// client's root region.
    StartZeroing,
    /// (address, length, own seed, foreign seed) Starts a thread that writes and reads the range all
    /// the time, and looks for the foreign pattern in what it reads.
    StartUsing,
    /// → (calls or rounds that succeeded, that failed, page faults, foreign words read) Stops those
    /// threads.
    Stop,
    /// (length) + a VMO that starts with a [`Race`] → (status) Starts threads that clear the range at
    /// `Race::address` all the time, and one that destroys the region there when it is told to.
    StartRace,
    /// (address, length, through) → (status) Tries to make a mapping writable. `through` is 0 for
    /// the root region, 1 for the region offered to the manager, 2 for one that came with this.
    MakeWritable,
    /// (address, length, what, through) → (status) Tries to put something of its own at an address:
    /// 0 a mapping, 1 a mapping over what is there, 2 a region.
    Place,
    /// (address, length, through) → (status)
    Unmap,
    /// + a VMO, + a BTI → (status) Pins the VMO's first page.
    Pin,
    /// → (status)
    Unpin,
    /// + a VMO → (status) Makes it uncached.
    MakeUncached,
    /// → a handle to the client's own process
    OwnProcess,
    /// → (status of `zx_pager_create`)
    TryPager,
}

impl Op {
    const ALL: [Self; 21] = [
        Self::Offer,
        Self::Fill,
        Self::Check,
        Self::FillAndCheck,
        Self::Load,
        Self::Store,
        Self::Touch,
        Self::Stall,
        Self::Release,
        Self::StartZeroing,
        Self::StartUsing,
        Self::Stop,
        Self::StartRace,
        Self::MakeWritable,
        Self::Place,
        Self::Unmap,
        Self::Pin,
        Self::Unpin,
        Self::MakeUncached,
        Self::OwnProcess,
        Self::TryPager,
    ];

    fn from_number(number: u64) -> Option<Self> {
        Self::ALL.into_iter().find(|op| *op as u64 == number)
    }
}

/// What the test and the threads of `Op::StartRace` tell each other, faster than by message.
#[repr(C)]
pub struct Race {
    /// Where the next mapping will be, which is where the region is.
    pub address: AtomicU64,
    /// How long after the start of a round the region goes, in ticks.
    pub delay: AtomicU64,
    /// The round that has started.
    pub started: AtomicU64,
    /// The last round whose region is gone.
    pub ended: AtomicU64,
}

pub const MESSAGE_LEN: usize = 8 * (1 + ARGS);

pub fn encode(op: Op, args: &Args) -> [u8; MESSAGE_LEN] {
    let mut bytes = [0; MESSAGE_LEN];
    let words = std::iter::once(op as u64).chain(args.iter().copied());
    for (chunk, word) in bytes.chunks_exact_mut(8).zip(words) {
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    bytes
}

pub fn decode(bytes: &[u8]) -> Option<(Op, Args)> {
    if bytes.len() != MESSAGE_LEN {
        return None;
    }
    let mut words = bytes.chunks_exact(8).map(|chunk| {
        let mut word = [0; 8];
        word.copy_from_slice(chunk);
        u64::from_le_bytes(word)
    });
    let op = Op::from_number(words.next()?)?;
    let mut args = [0; ARGS];
    for (arg, word) in args.iter_mut().zip(words) {
        *arg = word;
    }
    Some((op, args))
}

/// Word `index` of the pattern `seed`. No word of any pattern is 0, so that a cleared page never
/// passes for a written one.
pub fn word(seed: u64, index: u64) -> u64 {
    // SplitMix64's finalizer.
    let mut z = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(index);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    (z ^ (z >> 31)) | 1
}
