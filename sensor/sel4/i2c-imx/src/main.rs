// SPDX-License-Identifier: BSD-3-Clause
//! The i.MX I2C controller in a protection domain of its own. It holds the
//! controller's register page and interrupt and nothing else: no pin
//! multiplexing, no clocks, no other device. Each client submits a transfer,
//! is signalled when it has ended, and collects the result
//! (`sensor-i2c-queue`); the bytes are copied in message registers.
//!
//! The domain never waits inside a call. It answers each call before it
//! receives the next, and starts a transfer only when it owes no one an
//! answer. While a byte is on the bus it blocks where it receives everything
//! else, so the controller's interrupt, the timer's signal and any client's
//! call each wake it, and calls are answered during a transfer as they are
//! between transfers.

#![no_std]
#![no_main]

#[cfg(feature = "byte-time")]
mod byte_time;

use core::cell::{Cell, RefCell};
use core::ptr::NonNull;
use core::time::Duration;

use pd_common::{
    CounterClock, I2C_FROM_BMP280, I2C_FROM_PCF8591, I2C_IRQ, I2C_TO_TIMER, OP_I2C_REPORT, Timeout,
    TimerClient,
};
use sel4_microkit::ipc::{self, Event};
use sel4_microkit::{
    Channel, MessageInfo, Never, debug_println, memory_region_symbol, protection_domain,
    with_msg_regs, with_msg_regs_mut,
};
use sensor_core::bus::{BusError, Clock, I2c, Instant};
use sensor_i2c_queue::Queue;
use sensor_imx_i2c::{I2DR, IFDR_24MHZ_100KHZ, ImxI2c, Regs, Wait};
use sensor_wire::{I2C_UNKNOWN, MAX_READ, REPLY_WORDS};

/// Each client's channel; its place here is its slot in the queue. One that
/// the system file leaves out never calls, so it is never signalled.
const CLIENTS: [Channel; 2] = [I2C_FROM_BMP280, I2C_FROM_PCF8591];

/// The longest one transfer may hold the bus, whatever deadline its client
/// sends: about twice the longest the wire format allows, 50 bytes or 4.5 ms
/// at 100 kHz. A client waits for at most one transfer of each other client
/// before its own, so this is what a client whose transfers hang can cost the
/// others, and it has to stay well below their own deadlines (50 ms in the
/// sensor drivers).
const TRANSFER_CAP: Duration = Duration::from_millis(10);

/// What answering a call takes. The event loop and the wait inside a transfer
/// share it.
struct Desk {
    queue: RefCell<Queue<{ CLIENTS.len() }>>,
    counts: Cell<Counts>,
}

impl Desk {
    /// Answers one call. It looks only at the queue and the counts, so the
    /// answer never waits for the bus.
    fn answer(&self, channel: Channel, message: MessageInfo) -> MessageInfo {
        let Some(client) = CLIENTS.iter().position(|c| *c == channel) else {
            return MessageInfo::new(I2C_UNKNOWN, 0);
        };
        let n = message.count();
        if message.label() == OP_I2C_REPORT && n == 0 {
            self.report();
            return MessageInfo::new(0, 0);
        }
        let mut words = [0u64; REPLY_WORDS];
        let mut queue = self.queue.borrow_mut();
        let reply =
            with_msg_regs(|mrs| queue.serve(client, message.label(), &mrs[..n], &mut words));
        let k = reply.words;
        with_msg_regs_mut(|mrs| mrs[..k].copy_from_slice(&words[..k]));
        MessageInfo::new(reply.label, k)
    }

    fn count(&self, f: impl FnOnce(&mut Counts)) {
        let mut counts = self.counts.get();
        f(&mut counts);
        self.counts.set(counts);
    }

    /// Prints the transfers so far and how their waits ended.
    fn report(&self) {
        let c = self.counts.get();
        debug_println!(
            "I2C_WAITS: transfers={} irq={} expired={} early={} polled={} answered={}",
            c.transfers,
            c.irq,
            c.expired,
            c.early,
            c.polled,
            c.answered
        );
    }
}

/// Blocks for the controller's interrupt or the timer's signal while a byte is
/// on the bus, and answers the calls that arrive meanwhile.
///
/// It receives with the reply object of the domain's only event loop. That is
/// sound because every call is answered before the next receive, here and in
/// the loop, so the object holds no one's reply when a receive needs it.
struct IrqWait<'a> {
    timer: TimerClient,
    deadline: Deadline,
    /// The interrupt was delivered and is masked until acknowledged, which
    /// waits until the driver has cleared the flag that raised it.
    ack_pending: bool,
    desk: &'a Desk,
}

/// What the timer's domain said about the deadline last sent to it.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Deadline {
    /// None since the last transfer, or its signal has come.
    Unset,
    /// A signal will come at this deadline.
    Armed(Instant),
    /// The timer's clock had passed this deadline, a tick or so before
    /// ours: the driver polls the rest of the way, without asking again.
    Passed(Instant),
    /// The timer does not count. The timer's domain decides that once, at
    /// its start, so the driver polls from then on without asking again.
    Stopped,
}

/// How many transfers ran, how each wait for a byte ended, and how often the
/// timer woke one early, so a run shows which path it took. A byte that
/// completed before the driver looked at the status is not waited for, and
/// not counted.
#[derive(Default, Clone, Copy)]
struct Counts {
    transfers: u32,
    /// Woken by the controller's interrupt.
    irq: u32,
    /// Ended in a timeout, the deadline passed by the counter clock: woken by
    /// the timer's signal, or, if the domain was held up, started after the
    /// deadline.
    expired: u32,
    /// Woken by the timer's signal with the deadline still ahead by the
    /// counter clock: a signal a little early, or one left from a deadline
    /// already cancelled. The clock overrules it, and the wait goes on. A
    /// signal that comes with the controller's interrupt is neither: the
    /// interrupt ends the wait.
    early: u32,
    /// Returned without blocking, for the driver to poll, because the timer
    /// could not help.
    polled: u32,
    /// Calls answered while a transfer waited for a byte.
    answered: u32,
}

impl IrqWait<'_> {
    /// Answers a call that came while a transfer waits.
    fn answer(&self, channel: Channel, message: MessageInfo) {
        ipc::reply(self.desk.answer(channel, message));
        self.desk.count(|c| c.answered += 1);
    }

    fn ack(&mut self) {
        if self.ack_pending {
            I2C_IRQ.irq_ack().unwrap();
            self.ack_pending = false;
        }
    }

    /// Lets the driver look at the status again, without blocking.
    fn poll(&mut self) -> Result<(), BusError> {
        self.desk.count(|c| c.polled += 1);
        Ok(())
    }
}

impl Wait for IrqWait<'_> {
    const INTERRUPT: bool = true;

    fn wait(&mut self, clock: &impl Clock, deadline: Instant) -> Result<(), BusError> {
        #[cfg(feature = "byte-time")]
        self.byte_time(clock);
        self.ack();
        // Whether the timer's signal woke this wait last time round: the
        // clock reading that follows says whether it was early.
        let mut signalled = false;
        loop {
            if clock.now() >= deadline {
                self.desk.count(|c| c.expired += 1);
                return Err(BusError::Timeout);
            }
            if signalled {
                self.desk.count(|c| c.early += 1);
                signalled = false;
            }
            match self.deadline {
                Deadline::Armed(d) if d == deadline => {}
                Deadline::Passed(d) if d == deadline => return self.poll(),
                Deadline::Stopped => return self.poll(),
                _ => match self.timer.set(deadline) {
                    Timeout::Armed => self.deadline = Deadline::Armed(deadline),
                    Timeout::Passed => {
                        self.deadline = Deadline::Passed(deadline);
                        return self.poll();
                    }
                    Timeout::Stopped => {
                        self.deadline = Deadline::Stopped;
                        return self.poll();
                    }
                },
            }
            match ipc::recv() {
                Event::Protected(channel, message) => self.answer(channel, message),
                Event::Notified(channels) => {
                    if channels.contains(I2C_TO_TIMER) {
                        signalled = true;
                        self.deadline = Deadline::Unset;
                    }
                    if channels.contains(I2C_IRQ) {
                        self.desk.count(|c| c.irq += 1);
                        self.ack_pending = true;
                        return Ok(());
                    }
                }
                // This domain has no children, so no fault can arrive.
                Event::Fault(..) => {}
            }
        }
    }

    fn finish(&mut self) {
        self.ack();
        match self.deadline {
            Deadline::Armed(_) => self.timer.cancel(),
            Deadline::Stopped => return,
            _ => {}
        }
        self.deadline = Deadline::Unset;
    }
}

/// The register page, mapped uncached.
struct Mmio(NonNull<u8>);

impl Regs for Mmio {
    fn read(&mut self, offset: usize) -> u8 {
        assert!(offset <= I2DR);
        // SAFETY: the page is mapped for this domain alone and the offset is
        // one of the controller's registers.
        unsafe { self.0.as_ptr().add(offset).read_volatile() }
    }

    fn write(&mut self, offset: usize, value: u8) {
        assert!(offset <= I2DR);
        // SAFETY: as above.
        unsafe { self.0.as_ptr().add(offset).write_volatile(value) }
    }
}

#[protection_domain]
fn init() -> Never {
    let regs = Mmio(memory_region_symbol!(i2c_regs: *mut u8));
    let clock = CounterClock::new();
    debug_println!(
        "i2c-imx: controller page mapped, counter at {} Hz, interrupt-driven",
        clock.hz()
    );
    #[cfg(feature = "byte-time")]
    let regs = byte_time::HideCompletion::new(regs);
    let desk = Desk {
        queue: RefCell::new(Queue::new()),
        counts: Cell::new(Counts::default()),
    };
    let wait = IrqWait {
        timer: TimerClient::new(I2C_TO_TIMER),
        deadline: Deadline::Unset,
        ack_pending: false,
        desk: &desk,
    };
    let i2c = ImxI2c::with_wait(regs, clock, IFDR_24MHZ_100KHZ, wait);
    serve(&desk, i2c, clock)
}

/// The domain's event loop, in place of Microkit's. Microkit's sends an answer
/// only together with its next receive, so it could not answer a submit and
/// then start the transfer.
fn serve(desk: &Desk, mut i2c: impl I2c, clock: CounterClock) -> ! {
    // As Microkit's loop does before its first receive: an interrupt that
    // came before the kernel had bound it to this domain stays masked until
    // acknowledged (seL4 issue 1536).
    I2C_IRQ.irq_ack().unwrap();
    loop {
        run_transfers(desk, &mut i2c, &clock);
        match ipc::recv() {
            Event::Protected(channel, message) => ipc::reply(desk.answer(channel, message)),
            // Between transfers: the interrupt of a byte that completed before
            // the driver needed to wait for it, or the signal of a deadline
            // that was cancelled after it fired. The block is disabled, so its
            // interrupt line is low and the interrupt can be acknowledged; the
            // deadline needs nothing.
            Event::Notified(channels) => {
                if channels.contains(I2C_IRQ) {
                    I2C_IRQ.irq_ack().unwrap();
                }
            }
            Event::Fault(..) => {}
        }
    }
}

/// Runs the transfers that wait, one at a time, until none does, and signals
/// each client as its own ends. A request whose deadline passed while it
/// waited ends in a timeout without taking the bus.
fn run_transfers(desk: &Desk, i2c: &mut impl I2c, clock: &CounterClock) {
    loop {
        let next = desk.queue.borrow_mut().start();
        let Some((client, request)) = next else {
            return;
        };
        let mut buf = [0u8; MAX_READ];
        let read = &mut buf[..request.read_len];
        let now = clock.now();
        let status = if request.deadline <= now {
            Err(BusError::Timeout)
        } else {
            let cap = now.checked_add(TRANSFER_CAP);
            let deadline = cap.map_or(request.deadline, |cap| cap.min(request.deadline));
            desk.count(|c| c.transfers += 1);
            i2c.transfer(request.addr, request.write(), read, deadline)
        };
        desk.queue.borrow_mut().end(client, status, read);
        CLIENTS[client].notify();
    }
}
