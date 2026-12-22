// SPDX-License-Identifier: BSD-3-Clause
//! What the sensor protection domains share: channel numbers and labels from
//! the system files, the generic timer as a clock, an I2C client that submits
//! transfers to the controller's domain, a timeout client that calls the
//! timer's and a clock that sleeps with it, and a wait for the domain's own
//! signals.

#![no_std]

pub mod driver;

use core::arch::asm;
use core::cell::Cell;
use core::fmt;

use sel4_microkit::{Channel, MessageInfo, with_msg_regs, with_msg_regs_mut};
use sensor_bmp280::Error;
use sensor_core::bus::{BusError, Clock, I2c, Instant};
use sensor_wire::{
    I2C_COLLECT, I2C_PENDING, I2C_SUBMIT, REQUEST_WORDS, request_to_words, status_from_label,
    unpack, words_for,
};

/// In the BMP280 domain: its channel to the I2C controller's domain.
pub const BMP280_TO_I2C: Channel = Channel::new(0);
/// In the I2C controller's domain: the BMP280 domain's channel.
pub const I2C_FROM_BMP280: Channel = Channel::new(0);
/// In the consumer: its channel to the BMP280 domain.
pub const CONSUMER_TO_BMP280: Channel = Channel::new(0);
/// In the BMP280 domain: the consumer's channel.
pub const BMP280_FROM_CONSUMER: Channel = Channel::new(1);
/// In the I2C controller's domain: the controller's interrupt.
pub const I2C_IRQ: Channel = Channel::new(1);
/// In the I2C controller's domain: its channel to the timer's domain.
pub const I2C_TO_TIMER: Channel = Channel::new(2);
/// In the I2C controller's domain: the PCF8591 domain's channel.
pub const I2C_FROM_PCF8591: Channel = Channel::new(3);
/// In the timer's domain: the timer's interrupt.
pub const TIMER_IRQ: Channel = Channel::new(0);
/// In the timer's domain: the I2C controller's domain, which has the timer's
/// first compare to itself.
pub const TIMER_FROM_I2C: Channel = Channel::new(1);
/// In the timer's domain: the BMP280 domain.
pub const TIMER_FROM_BMP280: Channel = Channel::new(2);
/// In the timer's domain: the PCF8591 domain.
pub const TIMER_FROM_PCF8591: Channel = Channel::new(3);
/// In the BMP280 domain: its channel to the timer's domain.
pub const BMP280_TO_TIMER: Channel = Channel::new(2);
/// In a sensor driver's domain, the same in each: its channel to the I2C
/// controller's domain, if its sensor is on the bus.
pub const DRIVER_TO_I2C: Channel = Channel::new(0);
/// In a sensor driver's domain: its channel to the matrix's domain.
pub const DRIVER_TO_MATRIX: Channel = Channel::new(1);
/// In a sensor driver's domain: its channel to the timer's domain.
pub const DRIVER_TO_TIMER: Channel = Channel::new(2);
/// In the timer's domain: the matrix's domain.
pub const TIMER_FROM_MATRIX: Channel = Channel::new(4);
/// In the timer's domain: the domain that fetches the frames.
pub const TIMER_FROM_FRAMES: Channel = Channel::new(6);
/// In the matrix's domain: the BMP280 domain, whose samples fill slot 0.
pub const MATRIX_FROM_BMP280: Channel = Channel::new(0);
/// In the matrix's domain: the PCF8591 domain, slot 1.
pub const MATRIX_FROM_PCF8591: Channel = Channel::new(1);
/// In the matrix's domain: the domain of the chip's thermal sensor, slot 2.
pub const MATRIX_FROM_TMU: Channel = Channel::new(2);
/// In the matrix's domain: its channel to the timer's domain.
pub const MATRIX_TO_TIMER: Channel = Channel::new(3);
/// In the matrix's domain: the domain that fetches the frames.
pub const MATRIX_TO_FRAMES: Channel = Channel::new(4);
/// In the domain that fetches the frames: its channel to the matrix's domain.
pub const FRAMES_TO_MATRIX: Channel = Channel::new(0);
/// In the domain that fetches the frames: its channel to the timer's domain.
pub const FRAMES_TO_TIMER: Channel = Channel::new(1);

/// The slots of a frame.
pub const SLOTS: usize = 3;
/// What fills each.
pub const SLOT_NAMES: [&str; SLOTS] = ["bmp280", "pcf8591", "tmu"];
/// The sensors' IDs in their samples.
pub const BMP280_ID: u32 = 1;
pub const PCF8591_ID: u32 = 2;
pub const TMU_ID: u32 = 3;

/// The BMP280's address on the bus, with its SDO pin low.
pub const BMP280_ADDR: u8 = 0x76;
/// The PCF8591's, with its pins A0 to A2 low.
pub const PCF8591_ADDR: u8 = 0x48;

/// Label of a request for one sample; the reply's label is
/// [`sample_status`].
pub const OP_READ_SAMPLE: u64 = 1;
/// Label of an empty request for the [`I2cCounts`] of the controller's domain,
/// beside `sensor-wire`'s [`I2C_SUBMIT`] and [`I2C_COLLECT`]. The domain does
/// not print them itself: at 115200 baud a character takes about 87 us, so
/// each line would keep every client and the bus waiting for milliseconds.
pub const OP_I2C_COUNTS: u64 = 3;
/// Label of a request that the BMP280 domain print how its sleeps ended and
/// the counts of the controller's domain; the reply is empty.
pub const OP_REPORT: u64 = 2;
/// Label of a request for a signal at a deadline, in nanoseconds of
/// [`CounterClock`] in the first word. It replaces any earlier deadline.
pub const OP_TIMEOUT_SET: u64 = 2;
/// Label of a request to drop the deadline.
pub const OP_TIMEOUT_CANCEL: u64 = 3;
/// Reply label: no signal will come, because the deadline has passed.
pub const TIMEOUT_PASSED: u64 = 1;
/// Reply label: the timer is not counting, so no signal will ever come.
pub const TIMER_STOPPED: u64 = 2;
/// Reply label: the request was not understood.
pub const ERR_REQUEST: u64 = 0xffff;

/// A BMP280 outcome as a reply label: 0 for a sample, otherwise
/// 0x100 + bus error code, 0x200 | chip ID, or 0x300 and up.
pub fn sample_status(e: Option<Error>) -> u64 {
    match e {
        None => 0,
        Some(Error::Bus(b)) => 0x100 + b as u64,
        Some(Error::WrongChip(id)) => 0x200 | u64::from(id),
        Some(Error::BadCalibration) => 0x300,
        Some(Error::NotInitialized) => 0x301,
        Some(Error::NotReady) => 0x302,
        Some(Error::NoData) => 0x303,
        Some(Error::Clock) => 0x304,
    }
}

/// The generic timer's virtual counter, readable at EL0 because the kernel
/// is built with `KernelArmExportVCNTUser`. Every domain reading it shares
/// one timebase, so deadlines can cross domains.
#[derive(Clone, Copy)]
pub struct CounterClock {
    hz: u64,
}

impl CounterClock {
    pub fn new() -> Self {
        let hz: u64;
        // SAFETY: reading CNTFRQ_EL0 has no side effects; EL0 may read it
        // once the kernel enables EL0 access to the virtual counter.
        unsafe { asm!("mrs {}, cntfrq_el0", out(reg) hz) };
        CounterClock { hz }
    }

    pub fn hz(&self) -> u64 {
        self.hz
    }

    fn ticks() -> u64 {
        let t: u64;
        // SAFETY: as above; the ISB keeps the read from moving earlier.
        unsafe { asm!("isb", "mrs {}, cntvct_el0", out(reg) t) };
        t
    }
}

impl Default for CounterClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for CounterClock {
    /// Whole seconds and the remainder are converted apart, in 64 bits: polling
    /// loops call this, and a 128-bit division is a library call. The
    /// remainder is below the counter's rate, so its product with 10^9 fits
    /// for any rate under 18 GHz.
    fn now(&self) -> Instant {
        let (t, hz) = (Self::ticks(), self.hz.max(1));
        let ns = t / hz * 1_000_000_000 + t % hz * 1_000_000_000 / hz;
        Instant::from_nanos(ns as i64)
    }

    /// Spins. i2c_imx sleeps on it only for the controller's 50 us settling
    /// time; bmp280 only for what is left of a sleep the timer cannot signal
    /// (its end already passed, or the timer not counting); the consumer at
    /// the lowest priority, between requests, keeps no one else waiting.
    fn sleep_until(&self, t: Instant) {
        while self.now() < t {
            core::hint::spin_loop();
        }
    }
}

/// [`I2c`] through the controller's domain: submits the transfer, blocks with
/// [`wait_input`] until the domain signals that it has ended, and collects the
/// result. The bytes travel in message registers, copied both ways.
///
/// The controller's domain ends every transfer at its deadline at the latest,
/// and this client relies on it: if that domain stops, the wait does not end.
pub struct I2cClient {
    channel: Channel,
}

impl I2cClient {
    pub const fn new(channel: Channel) -> Self {
        I2cClient { channel }
    }
}

impl I2c for I2cClient {
    fn transfer(
        &mut self,
        addr: u8,
        write: &[u8],
        read: &mut [u8],
        deadline: Instant,
    ) -> Result<(), BusError> {
        let mut words = [0u64; REQUEST_WORDS];
        let n = request_to_words(addr, write, read.len(), deadline, &mut words)?;
        with_msg_regs_mut(|mrs| mrs[..n].copy_from_slice(&words[..n]));
        let reply = self.channel.pp_call(MessageInfo::new(I2C_SUBMIT, n));
        status_from_label(reply.label())?;
        loop {
            // The timer's signal can only be left from an earlier sleep here.
            while wait_input() & (1 << self.channel.index()) == 0 {}
            let reply = self.channel.pp_call(MessageInfo::new(I2C_COLLECT, 0));
            if reply.label() == I2C_PENDING {
                // The signal was an earlier transfer's.
                continue;
            }
            status_from_label(reply.label())?;
            let need = words_for(read.len());
            if reply.count() != need {
                return Err(BusError::Io);
            }
            with_msg_regs(|mrs| unpack(&mrs[..need], read));
            return Ok(());
        }
    }
}

impl I2cClient {
    /// How the transfers of all clients so far have gone. `None` if the domain
    /// does not say.
    pub fn counts(&self) -> Option<I2cCounts> {
        let reply = self.channel.pp_call(MessageInfo::new(OP_I2C_COUNTS, 0));
        if reply.label() != 0 || reply.count() != I2cCounts::WORDS {
            return None;
        }
        with_msg_regs(|mrs| I2cCounts::from_words(&mrs[..I2cCounts::WORDS]))
    }
}

/// How many transfers the controller's domain ran, how each wait for a byte
/// ended, and how often the timer woke one early, so a run shows which path it
/// took. A byte that completed before the driver looked at the status is not
/// waited for, and not counted.
#[derive(Default, Clone, Copy)]
pub struct I2cCounts {
    pub transfers: u32,
    /// Woken by the controller's interrupt.
    pub irq: u32,
    /// Ended in a timeout, the deadline passed by the counter clock: woken by
    /// the timer's signal, or, if the domain was held up, started after the
    /// deadline.
    pub expired: u32,
    /// Woken by the timer's signal with the deadline still ahead by the
    /// counter clock: a signal a little early, or one left from a deadline
    /// already cancelled. The clock overrules it, and the wait goes on. A
    /// signal that comes with the controller's interrupt is neither: the
    /// interrupt ends the wait.
    pub early: u32,
    /// Returned without blocking, for the driver to poll, because the timer
    /// could not help.
    pub polled: u32,
    /// Calls answered while a transfer waited for a byte.
    pub answered: u32,
}

impl I2cCounts {
    pub const WORDS: usize = 6;

    pub fn to_words(self) -> [u64; Self::WORDS] {
        [
            self.transfers,
            self.irq,
            self.expired,
            self.early,
            self.polled,
            self.answered,
        ]
        .map(u64::from)
    }

    fn from_words(words: &[u64]) -> Option<Self> {
        let words: [u64; Self::WORDS] = words.try_into().ok()?;
        let [transfers, irq, expired, early, polled, answered] = words.map(|w| w as u32);
        Some(I2cCounts {
            transfers,
            irq,
            expired,
            early,
            polled,
            answered,
        })
    }
}

impl fmt::Display for I2cCounts {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "transfers={} irq={} expired={} early={} polled={} answered={}",
            self.transfers, self.irq, self.expired, self.early, self.polled, self.answered
        )
    }
}

/// What the timer's domain answered to a deadline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Timeout {
    /// A signal will come on the channel at the deadline.
    Armed,
    /// The deadline has passed; no signal will come.
    Passed,
    /// The timer does not count; no signal will ever come.
    Stopped,
}

/// Deadlines by protected procedure call to the timer's domain, which
/// signals back on the same channel.
pub struct TimerClient {
    channel: Channel,
}

impl TimerClient {
    pub const fn new(channel: Channel) -> Self {
        TimerClient { channel }
    }

    pub fn channel(&self) -> Channel {
        self.channel
    }

    pub fn set(&self, deadline: Instant) -> Timeout {
        with_msg_regs_mut(|mrs| mrs[0] = deadline.as_nanos() as u64);
        match self
            .channel
            .pp_call(MessageInfo::new(OP_TIMEOUT_SET, 1))
            .label()
        {
            0 => Timeout::Armed,
            TIMEOUT_PASSED => Timeout::Passed,
            _ => Timeout::Stopped,
        }
    }

    pub fn cancel(&self) {
        self.channel.pp_call(MessageInfo::new(OP_TIMEOUT_CANCEL, 0));
    }
}

/// [`CounterClock`] with sleeps that block instead of spinning, so lower
/// priorities run in the meantime. A sleep asks the timer's domain for a
/// signal at its end and blocks with [`wait_input`], so it is sound only
/// where that is.
pub struct TimerClock {
    clock: CounterClock,
    timer: TimerClient,
    sleeps: Cell<Sleeps>,
}

/// How each sleep ended, so a run shows which path it took. A sleep whose
/// end has already passed when it starts is not counted.
#[derive(Default, Clone, Copy)]
pub struct Sleeps {
    /// Woken by the timer's signal at or after its end, by the counter
    /// clock.
    pub timer: u32,
    /// Woken by the timer's signal before its end, by the counter clock. The
    /// clock overrules it, and the sleep asks again.
    pub early: u32,
    /// Spun to the end, because the timer could not help: its clock had
    /// passed the end, or it does not count.
    pub spun: u32,
}

impl TimerClock {
    pub fn new(timer: TimerClient) -> Self {
        TimerClock {
            clock: CounterClock::new(),
            timer,
            sleeps: Cell::new(Sleeps::default()),
        }
    }

    /// How the sleeps so far have ended.
    pub fn sleeps(&self) -> Sleeps {
        self.sleeps.get()
    }
}

impl Clock for TimerClock {
    fn now(&self) -> Instant {
        self.clock.now()
    }

    fn sleep_until(&self, t: Instant) {
        if self.clock.now() >= t {
            return;
        }
        let mut s = self.sleeps.get();
        loop {
            if self.timer.set(t) != Timeout::Armed {
                self.clock.sleep_until(t);
                s.spun += 1;
                break;
            }
            while wait_input() & (1 << self.timer.channel().index()) == 0 {}
            if self.clock.now() >= t {
                s.timer += 1;
                break;
            }
            s.early += 1;
        }
        self.sleeps.set(s);
    }
}

/// This domain's endpoint, where Microkit's event loop receives: the slot of
/// Microkit's `INPUT_CAP`, which neither the SDK nor `sel4-microkit`
/// exports. `build.sh` checks that both still put it in slot 1.
pub const INPUT: sel4::cap::Endpoint = sel4::Cap::from_bits(1);

/// `seL4_Wait` on [`INPUT`]: blocks until a notification bound to the
/// domain arrives, and returns the badge of those that woke it. The `sel4`
/// crate offers `wait` on notification capabilities only, but the kernel
/// takes an endpoint as well (`handleRecv` without a reply object), which is
/// what is wanted here.
///
/// For a domain that no other calls, it is how the domain waits. A domain
/// with exactly one client, blocked in the call being served, can also wait
/// with it inside that call: with no reply object the reply it owes is kept.
/// It must not be used while any other call can arrive: that call would find
/// no reply object, and its caller would be left inactive (seL4's `sendIPC`),
/// with no fault and nothing logged.
pub fn wait_input() -> sel4::Badge {
    INPUT.cast::<sel4::cap_type::Notification>().wait().1
}
