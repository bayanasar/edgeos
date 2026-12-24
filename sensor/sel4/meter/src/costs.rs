// SPDX-License-Identifier: BSD-3-Clause
//! Measures what the servers' calls and interrupts cost, for `budget.rs`. It
//! takes the place of the BMP280 driver and of the consumer in a system file
//! of its own (`meter.system`), with the servers as they ship but for the
//! stamp each leaves when it is done (`meter.rs` in `common`).
//!
//! A call is measured twice over: warm, one after the other, and cold, with
//! 2 MiB of other memory read and 64 KiB of other code run before each, which
//! is 4 times the size of the chip's second-level cache and twice that of its
//! first. An interrupt is seen as a gap: this domain reads the clock without
//! end, and what a server runs is missing from its readings.
//!
//! The counter ticks every 125 ns at 8 MHz, so a single reading is off by up to
//! that; means over many are better than that.

#![no_std]
#![no_main]

use core::arch::{asm, global_asm};
use core::cell::UnsafeCell;
use core::hint::black_box;
use core::time::Duration;

use pd_common::meter::{Server, last, ticks};
use pd_common::{
    BMP280_ADDR, BMP280_ID, CounterClock, DRIVER_TO_FRAMER, DRIVER_TO_I2C, DRIVER_TO_TIMER,
    OP_I2C_COUNTS, OP_TIMEOUT_CANCEL, OP_TIMEOUT_SET, PCF8591_ADDR, wait_input,
};
use sel4_microkit::{
    Channel, MessageInfo, Never, debug_println, memory_region_symbol, protection_domain,
    with_msg_regs, with_msg_regs_mut,
};
use sensor_core::bus::{Clock, Instant};
use sensor_core::sample::{self, Kind, Sample, Unit};
use sensor_framer::{FRAMER_FETCH, FRAMER_PUSH, PERIOD};
use sensor_wire::{
    I2C_COLLECT, I2C_SUBMIT, REQUEST_WORDS, SAMPLE_WORDS, request_to_words, sample_to_words,
};

/// Its channel to the framer's domain as the consumer.
const FETCH: Channel = Channel::new(3);
/// The most words the kernel copies.
const LONGEST: usize = 120;
const NONSENSE: u64 = 0xbad;

const WARM: usize = 4000;
const COLD: usize = 300;
const WINDOWS: usize = 500;
/// A gap in this domain's readings of the clock that is longer than a look at
/// the clock and a miss in every cache: something else ran.
const GAP_NS: u64 = 1000;

const WALK: usize = 2 << 20;
const LINE: usize = 64;

// Code that does nothing, twice the size of the first-level cache.
global_asm!(
    ".section .text.sled, \"ax\"",
    ".balign 64",
    ".globl sled",
    "sled:",
    ".rept 16384",
    "nop",
    ".endr",
    "ret",
);
unsafe extern "C" {
    safe fn sled();
}

/// Reads `lines` lines of the other memory, from where it last stopped.
struct Walk {
    base: *const u8,
    at: usize,
}

impl Walk {
    fn step(&mut self, lines: usize) {
        for _ in 0..lines {
            // SAFETY: inside the region that is mapped for this alone.
            black_box(unsafe { self.base.add(self.at).read_volatile() });
            self.at = (self.at + LINE) % WALK;
        }
    }

    fn all(&mut self) {
        self.step(WALK / LINE);
        sled();
    }
}

/// Durations in ticks, up to a fixed number.
struct Series {
    v: [u32; WARM],
    n: usize,
}

/// The most parts that one measurement has.
const PARTS: usize = 5;

struct Shared(UnsafeCell<[Series; PARTS]>);
// SAFETY: this domain has one thread, and `init` takes the only reference.
unsafe impl Sync for Shared {}
static SERIES: Shared = Shared(UnsafeCell::new(
    [const { Series { v: [0; WARM], n: 0 } }; PARTS],
));

impl Series {
    fn add(&mut self, ticks: u64) {
        if let Some(v) = self.v.get_mut(self.n) {
            *v = u32::try_from(ticks).unwrap_or(u32::MAX);
            self.n += 1;
        }
    }

    /// Prints and empties it. The mean leaves out the 1 % that are longest.
    fn print(&mut self, name: &str, state: &str, part: &str, hz: u64) {
        let v = &mut self.v[..self.n];
        let first = v.first().copied().unwrap_or(0);
        v.sort_unstable();
        let ns = |t: u64| t * 1_000_000_000 / hz;
        if v.is_empty() {
            debug_println!("COST {name} {state} {part}: none");
        } else {
            let at = |per_mille: usize| ns(v[(v.len() - 1) * per_mille / 1000].into());
            let most = &v[..(v.len() * 99).div_ceil(100)];
            let sum: u64 = most.iter().map(|t| u64::from(*t)).sum();
            debug_println!(
                "COST {name} {state} {part}: n={} min={} med={} p99={} max={} mean={} first={}",
                v.len(),
                at(0),
                at(500),
                at(990),
                at(1000),
                ns(sum * 1000 / most.len() as u64) / 1000,
                ns(first.into()),
            );
        }
        self.n = 0;
    }
}

/// A call, and the server that takes it.
struct Call {
    to: Channel,
    server: Server,
    label: u64,
    count: usize,
}

/// As which client of the controller's domain, and at which address.
const SENSOR: (Channel, u8) = (DRIVER_TO_I2C, BMP280_ADDR);
/// Its channel as a client whose address no chip answers.
const NOBODY: Channel = Channel::new(4);

/// What this domain, as the BMP280 driver, calls each server on.
const TIMER: (Channel, Server) = (DRIVER_TO_TIMER, Server::Timer);
const I2C: (Channel, Server) = (DRIVER_TO_I2C, Server::I2c);
const FRAMER: (Channel, Server) = (DRIVER_TO_FRAMER, Server::Framer);

const fn call((to, server): (Channel, Server), label: u64, count: usize) -> Call {
    Call {
        to,
        server,
        label,
        count,
    }
}

fn fill(words: &[u64]) {
    with_msg_regs_mut(|mrs| mrs[..words.len()].copy_from_slice(words));
}

/// Asks the timer's domain for a signal `ahead` of now.
fn set(clock: &CounterClock, ahead: Duration) {
    fill(&[(clock.now().as_nanos() + ahead.as_nanos() as i64) as u64]);
    DRIVER_TO_TIMER.pp_call(MessageInfo::new(OP_TIMEOUT_SET, 1));
}

struct Meter {
    clock: CounterClock,
    walk: Walk,
    series: &'static mut [Series; PARTS],
}

/// Something ran for a while in this domain's place.
#[derive(Clone, Copy)]
struct Gap {
    from: u64,
    /// When the server was done.
    done: u64,
    to: u64,
}

impl Meter {
    /// Waits until no frame closes in the next 3 ms, nor did in the last.
    fn quiet(&self) {
        const EDGE: i64 = 3_000_000;
        let period = PERIOD.as_nanos() as i64;
        while !(EDGE..period - EDGE).contains(&(self.clock.now().as_nanos() % period)) {}
    }

    /// Calls with a message that `fill` puts in the registers beforehand.
    fn call(&mut self, name: &str, call: Call, mut fill: impl FnMut(&CounterClock)) {
        for cold in [false, true] {
            for _ in 0..if cold { COLD } else { WARM } {
                self.quiet();
                if cold {
                    self.walk.all();
                }
                fill(&self.clock);
                let info = MessageInfo::new(call.label, call.count);
                let a = ticks();
                call.to.pp_call(info);
                let b = ticks();
                let done = last(call.server);
                self.series[0].add(done.saturating_sub(a));
                self.series[1].add(b.saturating_sub(done));
            }
            self.print(name, cold, &["server", "client"]);
        }
    }

    fn print(&mut self, name: &str, cold: bool, parts: &[&str]) {
        let state = if cold { "cold" } else { "warm" };
        for (series, part) in self.series.iter_mut().zip(parts) {
            series.print(name, state, part, self.clock.hz());
        }
    }

    fn ticks_of(&self, ns: u64) -> u64 {
        ns * self.clock.hz() / 1_000_000_000
    }

    /// Reads the clock until `server` has run, or until `end`. With `cold` it
    /// goes on emptying the caches meanwhile, so a gap can be one miss too long.
    fn gap(&mut self, server: Server, end: u64, cold: bool) -> Option<Gap> {
        let long = self.ticks_of(GAP_NS);
        let mut from = ticks();
        while from < end {
            if cold {
                self.walk.step(1);
            }
            let to = ticks();
            if to - from > long {
                let done = last(server);
                if from < done && done < to {
                    return Some(Gap { from, done, to });
                }
            }
            from = to;
        }
        None
    }

    /// What a client that does nothing but call costs a server: the server's
    /// time for each 40 us of the client's own, which is a client's budget in a
    /// period. `step` makes one call. An interrupt that comes between two calls
    /// is the server's time as well.
    fn flood(&mut self, name: &str, server: Server, mut step: impl FnMut(&CounterClock)) {
        let budget = self.ticks_of(40_000);
        let long = self.ticks_of(GAP_NS);
        for _ in 0..WINDOWS {
            self.quiet();
            let (mut theirs, mut own, mut calls) = (0, 0, 0u64);
            let mut before = ticks();
            while own < budget {
                let a = ticks();
                let done = last(server);
                if a - before > long && before < done && done < a {
                    theirs += done - before;
                    own += a - done;
                } else {
                    own += a - before;
                }
                step(&self.clock);
                let b = ticks();
                let done = last(server).max(a);
                theirs += done - a;
                own += b.saturating_sub(done);
                before = b;
                calls += 1;
            }
            self.series[0].add(theirs);
            // Printed as if it were time: 1000 is one call.
            self.series[1].add(calls * self.ticks_of(1_000_000) / 1000);
        }
        self.print(name, false, &["server-in-40us", "calls"]);
    }

    /// The first calls after the caches were emptied, one after the other.
    fn after_cold(&mut self, name: &str, call: Call, mut fill: impl FnMut(&CounterClock)) {
        for _ in 0..COLD {
            self.quiet();
            self.walk.all();
            for i in 0..PARTS {
                fill(&self.clock);
                let info = MessageInfo::new(call.label, call.count);
                let a = ticks();
                call.to.pp_call(info);
                self.series[i].add(last(call.server).saturating_sub(a));
            }
        }
        self.print(name, true, &["1st", "2nd", "3rd", "4th", "5th"]);
    }

    /// The timer's interrupt at a deadline of this domain's, which does not
    /// wait for it: the timer's domain wakes no one.
    fn interrupt(&mut self, cold: bool) {
        for _ in 0..if cold { COLD } else { WARM / 2 } {
            self.quiet();
            if cold {
                self.walk.all();
            }
            set(&self.clock, Duration::from_micros(60));
            let end = ticks() + self.ticks_of(200_000);
            if let Some(gap) = self.gap(Server::Timer, end, cold) {
                self.series[0].add(gap.done - gap.from);
                self.series[1].add(gap.to - gap.done);
            }
        }
        self.print("timer-interrupt", cold, &["server", "rest"]);
    }

    /// A frame that closes: the timer's interrupt, then the framer's domain,
    /// with a call to the timer's in between.
    fn frame(&mut self, cold: bool) {
        for _ in 0..60 {
            let period = PERIOD.as_nanos() as i64;
            let next = (self.clock.now().as_nanos() / period + 1) * period;
            while self.clock.now().as_nanos() < next - 5_000_000 {}
            if cold {
                self.walk.all();
            }
            while self.clock.now().as_nanos() < next - 100_000 {}
            let end = ticks() + self.ticks_of(500_000);
            if let Some(gap) = self.gap(Server::Framer, end, cold) {
                self.series[0].add(gap.done - gap.from);
                self.series[1].add(gap.to - gap.done);
            }
        }
        self.print("frame-closes", cold, &["timer+framer", "rest"]);
    }

    /// A transfer of `bytes` bytes on the bus, the addresses included: the submit up
    /// to where the controller's domain blocks for the first byte, each
    /// interrupt after it, and the last, which also stops the bus.
    fn transfer(
        &mut self,
        name: &str,
        cold: bool,
        (to, addr): (Channel, u8),
        write: &[u8],
        read: usize,
        bytes: usize,
    ) {
        let mut spare = 0u32;
        let mut words = [0; REQUEST_WORDS];
        for _ in 0..COLD {
            self.quiet();
            let deadline = self
                .clock
                .now()
                .checked_add(Duration::from_millis(20))
                .unwrap();
            let n = request_to_words(addr, write, read, deadline, &mut words).unwrap();
            if cold {
                self.walk.all();
            }
            fill(&words[..n]);
            let a = ticks();
            to.pp_call(MessageInfo::new(I2C_SUBMIT, n));
            let b = ticks();
            self.series[0].add(b - a);
            let mut sum = b - a;
            let end = b + self.ticks_of(100_000) * (bytes as u64 + 3);
            for i in 0..bytes {
                let Some(gap) = self.gap(Server::I2c, end, cold) else {
                    spare += 1;
                    break;
                };
                sum += gap.to - gap.from;
                if i + 1 < bytes {
                    self.series[1].add(gap.to - gap.from);
                } else {
                    self.series[2].add(gap.to - gap.from);
                }
            }
            self.series[3].add(sum);
            self.series[4].add(ticks() - a);
            // Signals of the timer or the framer may be left from before.
            while wait_input() & (1 << to.index()) == 0 {}
            to.pp_call(MessageInfo::new(I2C_COLLECT, 0));
        }
        self.print(name, cold, &["submit", "byte", "last", "all", "time"]);
        if spare > 0 {
            debug_println!("COST {name}: {spare} without a gap for each byte");
        }
    }
}

impl Meter {
    /// Whether the sensor refuses its address after a soft reset, and for how
    /// long: tries one short transfer after the other from the reset on.
    ///
    /// Each time it first writes to the mode register, asleep but with the
    /// measurements on, and looks whether the reset has cleared it.
    fn refusal(&mut self) {
        const MODE: u8 = 0xF4;
        const ON: u8 = 0b001 << 5 | 0b001 << 2;
        let (mut most, mut resets) = (0, 0);
        for _ in 0..100 {
            self.quiet();
            let set = self.short_transfer(&[MODE, ON], 0);
            let on = self.short_transfer(&[MODE], 1);
            let sent = self.short_transfer(&[0xE0, 0xB6], 0);
            let reset = ticks();
            let mut refused = 0;
            let mut start = ticks();
            while self.short_transfer(&[0xD0], 0).is_err() && refused < 1000 {
                refused += 1;
                start = ticks();
            }
            // From the reset's end to the start of the first that it took.
            self.series[0].add(start - reset);
            most = most.max(refused);
            let settled = ticks() + self.ticks_of(5_000_000);
            while ticks() < settled {}
            let off = self.short_transfer(&[MODE], 1);
            resets += u32::from([set, on, sent, off] == [Ok(0), Ok(ON), Ok(0), Ok(0)]);
        }
        self.print("i2c-after-reset", false, &["refuses-for"]);
        debug_println!(
            "COST i2c-after-reset: {resets} of 100 took, at most {most} transfers refused"
        );
    }

    /// Writes to the sensor, then reads `read` bytes. Returns the first of them,
    /// or 0 if there is none, or the status's label.
    fn short_transfer(&mut self, write: &[u8], read: usize) -> Result<u8, u64> {
        let mut words = [0; REQUEST_WORDS];
        let deadline = self.clock.now().checked_add(Duration::from_millis(20));
        let n = request_to_words(BMP280_ADDR, write, read, deadline.unwrap(), &mut words).unwrap();
        fill(&words[..n]);
        DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_SUBMIT, n));
        while wait_input() & (1 << DRIVER_TO_I2C.index()) == 0 {}
        let reply = DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_COLLECT, 0));
        let first = with_msg_regs(|mrs| mrs[0].to_ne_bytes()[0]);
        match reply.label() {
            0 => Ok(if read > 0 { first } else { 0 }),
            label => Err(label),
        }
    }
}

/// How fast the processor runs: additions that each need the one before take a
/// cycle each on a Cortex-A53.
fn processor_mhz(hz: u64) -> u64 {
    const ROUNDS: u64 = 300;
    let a = ticks();
    // SAFETY: changes the named registers and the flags, nothing else.
    unsafe {
        asm!(
            "2:",
            ".rept 1000",
            "add {x}, {x}, #1",
            ".endr",
            "subs {n}, {n}, #1",
            "b.ne 2b",
            x = inout(reg) 0u64 => _,
            n = inout(reg) ROUNDS => _,
            options(nomem, nostack),
        );
    }
    let b = ticks();
    ROUNDS * 1000 * hz / (b - a) / 1_000_000
}

#[protection_domain]
fn init() -> Never {
    let clock = CounterClock::new();
    debug_println!("costs: counter at {} Hz", clock.hz());
    let mut meter = Meter {
        clock,
        walk: Walk {
            base: memory_region_symbol!(walk: *mut u8).as_ptr(),
            at: 0,
        },
        // SAFETY: the only reference, taken once.
        series: unsafe { &mut *SERIES.0.get() },
    };
    let m = &mut meter;

    let ahead = |clock: &CounterClock| fill(&[clock.now().as_nanos() as u64 + 1_000_000_000]);
    m.call("timer-set", call(TIMER, OP_TIMEOUT_SET, 1), ahead);
    m.call("timer-set-past", call(TIMER, OP_TIMEOUT_SET, 1), |_| {
        fill(&[0])
    });
    m.call("timer-cancel", call(TIMER, OP_TIMEOUT_CANCEL, 0), |_| ());
    m.call("timer-longest", call(TIMER, NONSENSE, LONGEST), |_| ());
    m.interrupt(false);
    m.interrupt(true);
    for ahead in [2, 3, 4, 5, 6, 8, 10, 12, 15, 20] {
        debug_println!("COST the next floods the timer with deadlines {ahead} us ahead");
        m.flood("timer-flood-soon", Server::Timer, |clock| {
            set(clock, Duration::from_micros(ahead));
        });
    }
    m.flood("timer-flood-set", Server::Timer, |clock| {
        set(clock, Duration::from_secs(1));
    });
    m.flood("timer-flood-longest", Server::Timer, |_| {
        DRIVER_TO_TIMER.pp_call(MessageInfo::new(NONSENSE, LONGEST));
    });
    m.after_cold("timer-set", call(TIMER, OP_TIMEOUT_SET, 1), ahead);

    let mut sample = Sample {
        sensor_id: BMP280_ID,
        kind: Kind::Pressure as u16,
        nchannels: 2,
        ..Sample::default()
    };
    for (ch, unit) in sample.ch.iter_mut().zip([Unit::Pascal, Unit::DegC]) {
        *ch = sample::Channel {
            unit: unit as u16,
            ..sample::Channel::default()
        };
    }
    let mut good = move |clock: &CounterClock| {
        sample.timestamp = clock.now().as_nanos();
        sample.seq += 1;
        fill(&sample_to_words(&sample));
    };
    m.call(
        "framer-push",
        call(FRAMER, FRAMER_PUSH, SAMPLE_WORDS),
        &mut good,
    );
    good(&m.clock);
    m.call(
        "framer-push-again",
        call(FRAMER, FRAMER_PUSH, SAMPLE_WORDS),
        |_| (),
    );
    m.call("framer-longest", call(FRAMER, FRAMER_PUSH, LONGEST), |_| ());
    m.call(
        "framer-fetch",
        call((FETCH, Server::Framer), FRAMER_FETCH, 0),
        |_| (),
    );
    m.flood("framer-flood-push", Server::Framer, |clock| {
        good(clock);
        DRIVER_TO_FRAMER.pp_call(MessageInfo::new(FRAMER_PUSH, SAMPLE_WORDS));
    });
    m.flood("framer-flood-again", Server::Framer, |_| {
        DRIVER_TO_FRAMER.pp_call(MessageInfo::new(FRAMER_PUSH, SAMPLE_WORDS));
    });
    m.flood("framer-flood-longest", Server::Framer, |_| {
        DRIVER_TO_FRAMER.pp_call(MessageInfo::new(FRAMER_PUSH, LONGEST));
    });
    m.flood("framer-flood-fetch", Server::Framer, |_| {
        FETCH.pp_call(MessageInfo::new(FRAMER_FETCH, 0));
    });
    m.after_cold(
        "framer-push",
        call(FRAMER, FRAMER_PUSH, SAMPLE_WORDS),
        &mut good,
    );
    m.frame(false);
    m.frame(true);

    m.call("i2c-collect-none", call(I2C, I2C_COLLECT, 0), |_| ());
    m.call("i2c-counts", call(I2C, OP_I2C_COUNTS, 0), |_| ());
    m.call("i2c-longest", call(I2C, I2C_SUBMIT, LONGEST), |_| ());
    m.flood("i2c-flood-collect", Server::I2c, |_| {
        DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_COLLECT, 0));
    });
    m.flood("i2c-flood-longest", Server::I2c, |_| {
        DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_SUBMIT, LONGEST));
    });
    // Requests that are over before they start, each submitted and collected.
    let mut words = [0; REQUEST_WORDS];
    let n = request_to_words(BMP280_ADDR, &[0xD0], 1, Instant::from_nanos(0), &mut words).unwrap();
    let mut submit = false;
    m.flood("i2c-flood-expired", Server::I2c, |_| {
        submit = !submit;
        if submit {
            fill(&words[..n]);
            DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_SUBMIT, n));
        } else {
            DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_COLLECT, 0));
        }
    });
    if submit {
        DRIVER_TO_I2C.pp_call(MessageInfo::new(I2C_COLLECT, 0));
    }
    m.after_cold("i2c-collect-none", call(I2C, I2C_COLLECT, 0), |_| ());
    for cold in [false, true] {
        // The shortest that a client can submit, both harmless: the number of
        // the register to read next, and a read from it.
        m.transfer("i2c-write-2", cold, SENSOR, &[0xD0], 0, 2);
        m.transfer("i2c-read-2", cold, SENSOR, &[], 1, 2);
        // The sensor's mode register, to asleep, which it is.
        m.transfer("i2c-write-3", cold, SENSOR, &[0xF4, 0], 0, 3);
        // No chip answers, so the first byte is the last.
        m.transfer("i2c-nobody-1", cold, (NOBODY, PCF8591_ADDR), &[], 1, 1);
        // Its number.
        m.transfer("i2c-read-4", cold, SENSOR, &[0xD0], 1, 4);
    }
    m.refusal();

    // The most of 20: some of them were interrupted.
    let mhz = (0..20).map(|_| processor_mhz(m.clock.hz())).max();
    debug_println!("COST processor at {} MHz", mhz.unwrap_or(0));
    debug_println!("COSTS_RESULT: done");
    loop {
        wait_input();
    }
}
