// SPDX-License-Identifier: BSD-3-Clause
//! The rule behind the budgets in the system files. The build reads the files
//! and fails if one of them breaks it.
//!
//! Every domain has a budget, and together they fit the period, so each gets
//! its own whatever the others do. A server's time is not charged to the domain
//! that calls. Its budget therefore covers its own work at the busiest and, on
//! top, one client that does nothing but call it, as often as that client's
//! budget allows. That is what the promise rests on: whatever any one client
//! does, the others get their samples through.
//!
//! It does not cover several such clients at once: for that the budgets would
//! not fit the period. A server that runs out pauses for up to the rest of the
//! period, and every caller with it.
//!
//! **The costs are measured on the board,** with the processor at 1.2 GHz, by
//! `../../meter`: of what a call costs the client the least, rounded down, of
//! what a flood of them costs the server on average, rounded up. A single call
//! can cost the server more. The time is the kernel's: a system call's entry ends
//! what is charged to the domain that makes it.
//!
//! A server that finds nothing of its own in the caches takes about 20 us for a
//! call instead of 2. The call after it is as fast as any, so that is counted
//! once in a period and not for each call. That holds for one core: what empties
//! the caches is then another domain at work between two calls, for which it
//! needs far more time than a client's budget gives it. A domain on another core
//! could go on emptying the cache that the cores share while a server runs.

/// Every domain's period, in microseconds, as the budgets are. The costs below
/// are in nanoseconds.
const PERIOD: u32 = 1000;
/// What the kernel wants to see left of a budget before it carries out a system
/// call: twice its own longest time, which it takes to be 10 us. What is less
/// is added to the next refill. So a client can call for this much less than
/// its budget.
const KERNEL_RESERVE: u32 = 20;

struct Costs {
    /// The least that a call to this server costs the client that makes it.
    client_call: u32,
    /// The most that a call costs the server, on average over a flood of them.
    call: u32,
    /// The most that empty caches add, once: the first call and, where there is
    /// one, the first interrupt.
    cold: u32,
}

const TIMER: Costs = Costs {
    client_call: 1_500,
    call: 2_500,
    cold: 29_000,
};
const I2C: Costs = Costs {
    client_call: 1_000,
    call: 4_000,
    cold: 44_000,
};
const FRAMER: Costs = Costs {
    client_call: 1_600,
    call: 2_500,
    cold: 31_000,
};

/// A deadline that comes, up to the signal to its client.
const DEADLINE: u32 = 5_500;
/// The worst that one call can cost `timer`: it sets a deadline about 3 us
/// ahead, which comes before the client runs again.
const CLOSE_DEADLINE: u32 = 12_000;
/// `framer` closes a frame.
const FRAME: u32 = 13_000;

/// A transfer: what it costs `i2c_imx` from the submit to the collect, and how
/// long it holds the bus at least.
struct Transfer {
    cost: u32,
    time: u32,
}
/// The one that costs the most for its time: the chip refuses its address, so it
/// ends after 1 byte. No client was seen to make its chip do that, but a sensor
/// may be missing. The shortest that a chip answers, 2 bytes, costs 47 us in 223.
const REFUSED: Transfer = Transfer {
    cost: 41_000,
    time: 126_000,
};
/// The shortest of the drivers here: 3 bytes.
const SHORTEST_USED: Transfer = Transfer {
    cost: 49_000,
    time: 317_000,
};

/// The drivers and the consumer.
const DRIVERS: u32 = 3;
const CLIENTS: u32 = DRIVERS + 1;

/// In microseconds, rounded up.
const fn us(ns: u32) -> u32 {
    ns.div_ceil(1000)
}

/// How many calls to a server one client can make in a period.
const fn calls(client: u32, server: &Costs) -> u32 {
    ((client - KERNEL_RESERVE) * 1000).div_ceil(server.client_call)
}

/// What one client that only calls can cost a server in a period.
const fn flood(client: u32, server: &Costs, call: u32) -> u32 {
    calls(client, server) * call
}

/// One such transfer after the other for a period.
const fn transfers(t: &Transfer) -> u32 {
    (PERIOD * t.cost).div_ceil(t.time) * 1000
}

/// `i2c_imx`'s two calls for each transfer, for `framer` and each client one
/// deadline set and one that comes, and a client that sets close ones. That one
/// has nothing left for transfers, so they are the others'.
const fn timer_needs(client: u32) -> u32 {
    let of_transfers = (2 * PERIOD * 1000).div_ceil(SHORTEST_USED.time) * TIMER.call;
    let of_others = (CLIENTS + 1) * (TIMER.call + DEADLINE);
    us(TIMER.cold + of_transfers + of_others + flood(client, &TIMER, CLOSE_DEADLINE))
        + KERNEL_RESERVE
}

/// The bus is never idle. Either the transfers are the client's own, and each
/// takes two of the calls it can make, or they are the others' and it makes all
/// its calls besides. What lies between the two costs less than the worse.
const fn i2c_needs(client: u32) -> u32 {
    let taken = 2 * (PERIOD * 1000 / REFUSED.time);
    let left = calls(client, &I2C).saturating_sub(taken);
    let own = transfers(&REFUSED) + left * I2C.call;
    let others = transfers(&SHORTEST_USED) + flood(client, &I2C, I2C.call);
    let work = if own > others { own } else { others };
    us(I2C.cold + work) + KERNEL_RESERVE
}

/// A frame, a push from each driver, the consumer's fetch, and a client that
/// only calls.
const fn framer_needs(client: u32) -> u32 {
    let calls = (DRIVERS + 1) * FRAMER.call;
    us(FRAMER.cold + FRAME + calls + flood(client, &FRAMER, FRAMER.call)) + KERNEL_RESERVE
}

const fn starts_with(text: &[u8], at: usize, what: &[u8]) -> bool {
    let mut i = 0;
    while i < what.len() {
        if at + i >= text.len() || text[at + i] != what[i] {
            return false;
        }
        i += 1;
    }
    true
}

/// The number behind the first `what` at or after `at`, and where it stands.
const fn number(text: &[u8], mut at: usize, what: &[u8]) -> (u32, usize) {
    while !starts_with(text, at, what) {
        at += 1;
        assert!(at < text.len(), "a domain without a budget or a period");
    }
    let (mut n, mut i) = (0, at + what.len());
    while text[i].is_ascii_digit() {
        n = n * 10 + (text[i] - b'0') as u32;
        i += 1;
    }
    (n, at)
}

const fn check(file: &str) {
    let text = file.as_bytes();
    let (mut total, mut client, mut at) = (0, 0, 0);
    let (mut timer, mut i2c, mut framer) = (0, 0, 0);
    while at < text.len() {
        if starts_with(text, at, b"<protection_domain ") {
            let (budget, b) = number(text, at, b" budget=\"");
            let (period, p) = number(text, at, b" period=\"");
            let (_, end) = number(text, at, b">");
            assert!(b < end && p < end, "a domain without a budget or a period");
            assert!(period == PERIOD, "a period other than the rule's");
            total += budget;
            at += b"<protection_domain ".len();
            if starts_with(text, at, b"name=\"timer\"") {
                timer = budget;
            } else if starts_with(text, at, b"name=\"i2c_imx\"") {
                i2c = budget;
            } else if starts_with(text, at, b"name=\"framer\"") {
                framer = budget;
            } else if budget > client {
                client = budget;
            }
        }
        at += 1;
    }
    assert!(total <= PERIOD, "the budgets do not fit the period");
    assert!(client > KERNEL_RESERVE, "clients cannot call at all");
    assert!(timer >= timer_needs(client), "timer's budget is too small");
    assert!(i2c >= i2c_needs(client), "i2c_imx's budget is too small");
    assert!(
        framer >= framer_needs(client),
        "framer's budget is too small"
    );
}

const _: () = {
    check(include_str!("../../rsb3720.system"));
    check(include_str!("../../two-sensors.system"));
    check(include_str!("../../three-sensors.system"));
};
