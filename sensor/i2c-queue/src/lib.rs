// SPDX-License-Identifier: BSD-3-Clause
//! The server's side of one I2C bus shared by several clients.
//!
//! A client submits a transfer, is signalled when it has ended, and collects
//! the result. Each client has one slot here. The server chooses the slot by
//! where a message came from, never by anything in the message, so a client
//! can neither fill nor empty another's. The server also says which device is
//! whose, and a client can reach only its own: on a shared bus it could
//! otherwise reset another client's sensor or change its settings.
//! [`Queue::serve`] answers a message from the slots alone and touches no bus,
//! so an answer never waits for a transfer. Transfers run one at a time, round
//! robin: a request that waits is passed over at most once by each other
//! client, however often they ask.
//!
//! The queue holds no clock and signals no one. Its server takes a request
//! with [`Queue::start`], runs it, records how it ended with [`Queue::end`]
//! and signals the client.

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

use sensor_core::bus::BusError;
use sensor_wire::{
    I2C_BUSY, I2C_COLLECT, I2C_NONE, I2C_PENDING, I2C_SUBMIT, I2C_UNKNOWN, I2cRequest, MAX_READ,
    REPLY_WORDS, pack, request_from_words, status_label,
};

/// One client's transfer.
#[derive(Clone, Copy)]
enum Slot {
    /// None submitted, or its result has been collected.
    Empty,
    /// Waiting for the bus.
    Waiting(I2cRequest),
    /// On the bus, reading this many bytes.
    Running(usize),
    /// Ended, its result not yet collected.
    Ended(Outcome),
}

#[derive(Clone, Copy)]
struct Outcome {
    status: Result<(), BusError>,
    data: [u8; MAX_READ],
    /// 0 unless the transfer succeeded.
    len: usize,
}

/// An answer to a message: its label, and how many words of the reply it
/// fills.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    pub label: u64,
    pub words: usize,
}

impl Reply {
    const fn bare(label: u64) -> Self {
        Reply { label, words: 0 }
    }
}

/// One slot for each of `N` clients.
pub struct Queue<const N: usize> {
    slots: [Slot; N],
    /// The address of each client's device.
    devices: [u8; N],
    /// The client considered first for the next transfer: the one after the
    /// last that had the bus.
    first: usize,
}

impl<const N: usize> Queue<N> {
    /// `devices` is the address of each client's device, the only one it can
    /// reach.
    pub const fn new(devices: [u8; N]) -> Self {
        const { assert!(N > 0) };
        Queue {
            slots: [Slot::Empty; N],
            devices,
            first: 0,
        }
    }

    /// Answers one message from `client`, whose words are `message`. A reply
    /// with words has put them at the start of `reply`.
    ///
    /// - [`I2C_SUBMIT`] queues the transfer the message describes. It
    ///   replaces a result that was never collected, so a client that lost
    ///   track of its last transfer can go on.
    /// - [`I2C_COLLECT`], an empty message, fetches the result and empties the
    ///   slot.
    ///
    /// Anything else, a message that is malformed, and a transfer with a
    /// device that is not the client's own are refused and change nothing.
    ///
    /// Panics unless `client < N`: the number is the server's own.
    pub fn serve(
        &mut self,
        client: usize,
        label: u64,
        message: &[u64],
        reply: &mut [u64; REPLY_WORDS],
    ) -> Reply {
        let slot = &mut self.slots[client];
        match (label, message.len()) {
            (I2C_SUBMIT, _) => {
                let request = match request_from_words(message) {
                    Ok(request) => request,
                    Err(e) => return Reply::bare(status_label(Err(e))),
                };
                if request.addr != self.devices[client] {
                    return Reply::bare(status_label(Err(BusError::Invalid)));
                }
                if matches!(slot, Slot::Waiting(_) | Slot::Running(_)) {
                    return Reply::bare(I2C_BUSY);
                }
                *slot = Slot::Waiting(request);
                Reply::bare(status_label(Ok(())))
            }
            (I2C_COLLECT, 0) => match *slot {
                Slot::Empty => Reply::bare(I2C_NONE),
                Slot::Waiting(_) | Slot::Running(_) => Reply::bare(I2C_PENDING),
                Slot::Ended(outcome) => {
                    *slot = Slot::Empty;
                    Reply {
                        label: status_label(outcome.status),
                        words: pack(&outcome.data[..outcome.len], reply),
                    }
                }
            },
            _ => Reply::bare(I2C_UNKNOWN),
        }
    }

    /// Takes the next request that waits for the bus, with its client. The
    /// server must [`end`](Queue::end) it before it takes another.
    pub fn start(&mut self) -> Option<(usize, I2cRequest)> {
        for i in 0..N {
            let client = (self.first + i) % N;
            if let Slot::Waiting(request) = self.slots[client] {
                self.slots[client] = Slot::Running(request.read_len);
                self.first = (client + 1) % N;
                return Some((client, request));
            }
        }
        None
    }

    /// Records how the transfer that [`start`](Queue::start) gave out for
    /// `client` ended, with the bytes it read. The bytes of a transfer that
    /// failed are dropped: some of them may never have been written.
    ///
    /// Panics if `client` has no transfer on the bus, or if it succeeded and
    /// `read` is not the length asked for: both are the server's own mistakes.
    pub fn end(&mut self, client: usize, status: Result<(), BusError>, read: &[u8]) {
        let Slot::Running(len) = self.slots[client] else {
            panic!("client {client} has no transfer on the bus");
        };
        let mut outcome = Outcome {
            status,
            data: [0; MAX_READ],
            len: 0,
        };
        if status.is_ok() {
            outcome.data[..len].copy_from_slice(read);
            outcome.len = len;
        }
        self.slots[client] = Slot::Ended(outcome);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sensor_core::bus::Instant;
    use sensor_wire::{REQUEST_WORDS, request_to_words, unpack};

    const ACCEPTED: Reply = Reply::bare(0);
    const BUSY: Reply = Reply::bare(I2C_BUSY);
    const PENDING: Reply = Reply::bare(I2C_PENDING);
    const NONE: Reply = Reply::bare(I2C_NONE);
    const INVALID: Reply = Reply::bare(BusError::Invalid as u64);
    const UNKNOWN: Reply = Reply::bare(I2C_UNKNOWN);

    /// A queue whose client `n` has the device at 0x10 + `n`.
    fn queue<const N: usize>() -> Queue<N> {
        Queue::new(std::array::from_fn(|n| 0x10 + n as u8))
    }

    /// Submits a transfer with the client's own device.
    fn submit<const N: usize>(q: &mut Queue<N>, client: usize, read_len: usize) -> Reply {
        submit_to(q, client, q.devices[client], read_len)
    }

    fn submit_to<const N: usize>(
        q: &mut Queue<N>,
        client: usize,
        addr: u8,
        read_len: usize,
    ) -> Reply {
        let mut words = [0; REQUEST_WORDS];
        let n = request_to_words(addr, &[0xF7], read_len, Instant::from_nanos(9), &mut words);
        q.serve(
            client,
            I2C_SUBMIT,
            &words[..n.unwrap()],
            &mut [0; REPLY_WORDS],
        )
    }

    /// The reply to a collect, and the first `len` bytes of its words.
    fn collect<const N: usize>(q: &mut Queue<N>, client: usize, len: usize) -> (Reply, Vec<u8>) {
        let mut words = [u64::MAX; REPLY_WORDS];
        let reply = q.serve(client, I2C_COLLECT, &[], &mut words);
        let mut bytes = vec![0; len];
        unpack(&words, &mut bytes);
        (reply, bytes)
    }

    /// Runs the next transfer, reading `byte` throughout, and returns whose
    /// it was.
    fn run<const N: usize>(q: &mut Queue<N>, byte: u8) -> Option<usize> {
        let (client, request) = q.start()?;
        q.end(client, Ok(()), &vec![byte; request.read_len]);
        Some(client)
    }

    #[test]
    fn a_transfer_goes_from_submit_to_collect() {
        let mut q = queue::<2>();
        assert_eq!(collect(&mut q, 1, 0).0, NONE);
        assert_eq!(submit(&mut q, 1, 6), ACCEPTED);
        assert_eq!(collect(&mut q, 1, 0).0, PENDING, "waiting");

        let (client, request) = q.start().unwrap();
        assert_eq!((client, request.addr, request.read_len), (1, 0x11, 6));
        assert_eq!(request.write(), [0xF7]);
        assert!(!request.is_over(Instant::from_nanos(8)));
        assert!(request.is_over(Instant::from_nanos(9)));
        assert_eq!(collect(&mut q, 1, 0).0, PENDING, "on the bus");

        q.end(client, Ok(()), &[1, 2, 3, 4, 5, 6]);
        let expected = Reply { label: 0, words: 1 };
        assert_eq!(
            collect(&mut q, 1, 8),
            (expected, vec![1, 2, 3, 4, 5, 6, 0, 0]),
            "nothing beyond the bytes read"
        );
        assert_eq!(collect(&mut q, 1, 0).0, NONE, "collected once");
    }

    #[test]
    fn the_longest_read_fills_the_reply_and_a_write_leaves_it_empty() {
        let mut q = queue::<1>();
        submit(&mut q, 0, MAX_READ);
        run(&mut q, 0xA5);
        let full = Reply {
            label: 0,
            words: REPLY_WORDS,
        };
        assert_eq!(collect(&mut q, 0, MAX_READ), (full, vec![0xA5; MAX_READ]));
        submit(&mut q, 0, 0);
        run(&mut q, 0);
        assert_eq!(collect(&mut q, 0, 0).0, ACCEPTED, "success, no words");
    }

    #[test]
    fn a_failed_transfer_gives_its_status_and_no_bytes() {
        let mut q = queue::<1>();
        for e in [BusError::Nak, BusError::Timeout, BusError::Io] {
            submit(&mut q, 0, 4);
            let (client, _) = q.start().unwrap();
            q.end(client, Err(e), &[0xEE; 4]);
            assert_eq!(
                collect(&mut q, 0, 8),
                (Reply::bare(e as u64), vec![0xFF; 8]),
                "the reply's words are left alone"
            );
        }
    }

    #[test]
    fn a_second_submit_is_refused_until_the_first_has_ended() {
        let mut q = queue::<2>();
        submit(&mut q, 0, 1);
        assert_eq!(submit(&mut q, 0, 2), BUSY, "waiting");
        let (client, request) = q.start().unwrap();
        assert_eq!(request.read_len, 1, "the refused request changed nothing");
        assert_eq!(submit(&mut q, 0, 2), BUSY, "on the bus");
        q.end(client, Ok(()), &[7]);
        // An uncollected result gives way.
        assert_eq!(submit(&mut q, 0, 3), ACCEPTED);
        assert_eq!(collect(&mut q, 0, 0).0, PENDING, "the old result is gone");
        assert_eq!(q.start().unwrap().1.read_len, 3);
    }

    #[test]
    fn clients_see_only_their_own_slot() {
        let mut q = queue::<3>();
        submit(&mut q, 0, 1);
        submit(&mut q, 2, 1);
        assert_eq!(collect(&mut q, 1, 0).0, NONE);
        assert_eq!(run(&mut q, 0xA0), Some(0));
        assert_eq!(run(&mut q, 0xA2), Some(2));
        assert_eq!(collect(&mut q, 1, 0).0, NONE);
        assert_eq!(collect(&mut q, 2, 1).1, [0xA2]);
        assert_eq!(collect(&mut q, 0, 1).1, [0xA0]);
    }

    #[test]
    fn a_client_reaches_no_device_but_its_own() {
        let mut q = queue::<2>();
        for (client, own) in [(0, 0x10), (1, 0x11)] {
            for addr in (0..=0x7F).filter(|a| *a != own) {
                assert_eq!(submit_to(&mut q, client, addr, 1), INVALID, "{addr:#x}");
            }
            assert_eq!(collect(&mut q, client, 0).0, NONE);
        }
        assert!(q.start().is_none(), "nothing reaches the bus");

        submit(&mut q, 0, 3);
        assert_eq!(submit_to(&mut q, 0, 0x11, 1), INVALID);
        assert_eq!(q.start().unwrap().1.read_len, 3, "the first stands");
    }

    #[test]
    fn malformed_messages_are_refused_and_change_nothing() {
        let mut good = [0; REQUEST_WORDS];
        let n = request_to_words(0x10, &[1, 2, 3], 4, Instant::from_nanos(0), &mut good).unwrap();
        let mut long = [0; 120];
        long[..n].copy_from_slice(&good[..n]);
        for prepared in [NONE, PENDING] {
            let mut q = queue::<1>();
            if prepared == PENDING {
                submit(&mut q, 0, 1);
            }
            for (label, message, expected) in [
                (I2C_SUBMIT, &good[..n - 1], INVALID),
                (I2C_SUBMIT, &long[..n + 1], INVALID),
                (I2C_SUBMIT, &long[..], INVALID),
                (I2C_SUBMIT, &[], INVALID),
                (I2C_COLLECT, &good[..1], UNKNOWN),
                (0, &good[..n], UNKNOWN),
                (I2C_COLLECT + 1, &[], UNKNOWN),
                (u64::MAX, &[], UNKNOWN),
            ] {
                assert_eq!(q.serve(0, label, message, &mut [0; REPLY_WORDS]), expected);
                assert_eq!(collect(&mut q, 0, 0).0, prepared, "{label} {message:?}");
            }
        }
    }

    #[test]
    fn a_client_that_always_asks_again_gets_every_other_turn() {
        let mut q = queue::<2>();
        let mut turns = Vec::new();
        for _ in 0..4 {
            submit(&mut q, 0, 1);
            submit(&mut q, 1, 1);
            turns.extend(run(&mut q, 0));
        }
        assert_eq!(turns, [0, 1, 0, 1]);
        // Alone, it need not wait for a client that asks for nothing.
        while run(&mut q, 0).is_some() {}
        for _ in 0..3 {
            submit(&mut q, 0, 1);
            assert_eq!(run(&mut q, 0), Some(0));
        }
        assert_eq!(run(&mut q, 0), None);
    }

    /// Every order of 8 steps in which 3 clients submit and transfers run: no
    /// request is passed over more than twice.
    #[test]
    fn no_request_is_passed_over_more_than_once_by_each_other_client() {
        fn step(q: &Queue<3>, passed: [Option<usize>; 3], depth: usize, worst: &mut usize) {
            if depth == 0 {
                return;
            }
            let copy = || Queue {
                slots: q.slots,
                devices: q.devices,
                first: q.first,
            };
            for client in 0..3 {
                let (mut next, mut passed) = (copy(), passed);
                if submit(&mut next, client, 0) == ACCEPTED {
                    passed[client] = Some(0);
                    step(&next, passed, depth - 1, worst);
                }
            }
            let (mut next, mut passed) = (copy(), passed);
            let expected = passed.iter().any(Option::is_some);
            let ran = run(&mut next, 0);
            assert_eq!(
                ran.is_some(),
                expected,
                "the bus idles only when no one waits"
            );
            if let Some(client) = ran {
                assert!(
                    passed[client].take().is_some(),
                    "only a waiting request runs"
                );
                for n in passed.iter_mut().flatten() {
                    *n += 1;
                    *worst = (*worst).max(*n);
                }
                step(&next, passed, depth - 1, worst);
            }
        }
        let mut worst = 0;
        step(&queue(), [None; 3], 8, &mut worst);
        assert_eq!(worst, 2);
    }

    #[test]
    #[should_panic]
    fn a_read_of_another_length_is_a_server_bug() {
        let mut q = queue::<1>();
        submit(&mut q, 0, 2);
        let (client, _) = q.start().unwrap();
        q.end(client, Ok(()), &[1]);
    }

    #[test]
    #[should_panic(expected = "client 1 has no transfer on the bus")]
    fn ending_a_transfer_that_was_not_started_is_a_server_bug() {
        let mut q = queue::<2>();
        submit(&mut q, 1, 0);
        q.end(1, Ok(()), &[]);
    }
}
