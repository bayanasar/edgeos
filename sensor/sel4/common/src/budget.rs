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
//! **The costs are first values, not measured on the chip,** and so are the
//! budgets that follow from them. Those of a call come from instruction counts
//! in QEMU, for want of better: the client's least, rounded down, and the
//! server's most, rounded up.

/// Every domain's period, in microseconds, as is all time here.
const PERIOD: u32 = 1000;

/// The least that a call costs the client that makes it.
const CLIENT_CALL: u32 = 4;
/// The most that a call or an interrupt costs the server that takes it.
const SERVER_CALL: u32 = 7;
/// What `i2c_imx` spins for in each transfer: the controller settles for 50 us,
/// and the bus takes about a bit's time to turn busy and idle again.
const TRANSFER_SPIN: u32 = 60;
/// What the kernel wants to see left of a budget before it carries out a system
/// call: twice its own longest time, which it takes to be 10 us. What is less
/// is added to the next refill.
const KERNEL_RESERVE: u32 = 20;

/// The shortest transfer of the drivers here is 3 bytes, of 90 us at 100 kHz.
const TRANSFER_BYTES: u32 = 3;
const TRANSFER_TIME: u32 = TRANSFER_SPIN + TRANSFER_BYTES * 90;
/// The drivers and the consumer.
const DRIVERS: u32 = 3;
const CLIENTS: u32 = DRIVERS + 1;

/// What one client that only calls can cost a server in a period.
const fn flood(client: u32) -> u32 {
    client.div_ceil(CLIENT_CALL) * SERVER_CALL
}

/// One short transfer after the other: for each the spinning, an interrupt a
/// byte, the client's submit and collect, and two calls to `timer`.
const I2C_WORK: u32 = (PERIOD
    * (TRANSFER_SPIN + (TRANSFER_BYTES + 2) * SERVER_CALL + 2 * CLIENT_CALL))
    .div_ceil(TRANSFER_TIME);
/// `i2c_imx`'s two calls for each of those transfers, and for `matrix` and each
/// client one deadline set and one that comes.
const TIMER_WORK: u32 = ((2 * PERIOD).div_ceil(TRANSFER_TIME) + 2 * (CLIENTS + 1)) * SERVER_CALL;
/// A push from each driver, the timer's signal, the deadline for the next frame
/// and the consumer's fetch.
const MATRIX_WORK: u32 = (DRIVERS + 3) * SERVER_CALL;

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
    let (mut timer, mut i2c, mut matrix) = (0, 0, 0);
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
            } else if starts_with(text, at, b"name=\"matrix\"") {
                matrix = budget;
            } else if budget > client {
                client = budget;
            }
        }
        at += 1;
    }
    assert!(total <= PERIOD, "the budgets do not fit the period");
    let one = flood(client) + KERNEL_RESERVE;
    assert!(timer >= TIMER_WORK + one, "timer's budget is too small");
    assert!(i2c >= I2C_WORK + one, "i2c_imx's budget is too small");
    assert!(matrix >= MATRIX_WORK + one, "matrix's budget is too small");
}

const _: () = {
    check(include_str!("../../rsb3720.system"));
    check(include_str!("../../two-sensors.system"));
    check(include_str!("../../matrix.system"));
};
