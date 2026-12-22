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
//!
//! Every wait ends, whatever the controller does: at a deadline if it is
//! silent, and if its interrupt line stays up, because the interrupt is
//! acknowledged only when a transfer has to wait for it. In between it stays
//! masked. The kernel hands over a pending signal before a queued call, so an
//! interrupt that came back at once would keep every client's call out.

#![no_std]
#![no_main]

#[cfg(feature = "byte-time")]
mod byte_time;

use core::cell::{Cell, RefCell};
use core::ptr::NonNull;
use core::time::Duration;

use pd_common::fault::{self, Fault};
use pd_common::meter::{self, Server};
use pd_common::{
    BMP280_ADDR, CounterClock, I2C_FROM_BMP280, I2C_FROM_PCF8591, I2C_IRQ, I2C_TO_TIMER, I2cCounts,
    OP_I2C_COUNTS, PCF8591_ADDR, Timeout, TimerClient,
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

/// Each client's channel and the address of its device, the only one on the bus
/// that it can reach. Its place here is its slot in the queue. A client that
/// the system file leaves out never calls, so it is never signalled.
const CLIENTS: [(Channel, u8); 2] = [
    (I2C_FROM_BMP280, BMP280_ADDR),
    (I2C_FROM_PCF8591, PCF8591_ADDR),
];

/// The longest one transfer may hold the bus: about twice the longest the wire
/// format allows, 50 bytes or 4.5 ms at 100 kHz. A client waits for at most one
/// transfer of each other client before its own, so this is what a client whose
/// transfers hang can cost the others, and it has to stay well below their own
/// deadlines (50 ms in the sensor drivers).
///
/// Nothing that a client sends ends a transfer that has started. On the board, a
/// driver that chose deadlines within its transfers had one cut off while its
/// chip held the data line low, and no transfer of anyone's succeeded again.
const TRANSFER_CAP: Duration = Duration::from_millis(10);

/// What answering a call takes. The event loop and the wait inside a transfer
/// share it.
struct Desk {
    queue: RefCell<Queue<{ CLIENTS.len() }>>,
    counts: Cell<I2cCounts>,
    /// The controller's interrupt was delivered and is masked until it is
    /// acknowledged, which only a transfer's next wait does. By then the driver
    /// has cleared the flag that raised it.
    masked: Cell<bool>,
}

impl Desk {
    /// Answers one call. It looks only at the queue and the counts, so the
    /// answer never waits for the bus.
    fn answer(&self, channel: Channel, message: MessageInfo) -> MessageInfo {
        let Some(client) = CLIENTS.iter().position(|(c, _)| *c == channel) else {
            return MessageInfo::new(I2C_UNKNOWN, 0);
        };
        let n = message.count();
        if message.label() == OP_I2C_COUNTS && n == 0 {
            let words = self.counts.get().to_words();
            with_msg_regs_mut(|mrs| mrs[..words.len()].copy_from_slice(&words));
            return MessageInfo::new(0, words.len());
        }
        let mut words = [0u64; REPLY_WORDS];
        let mut queue = self.queue.borrow_mut();
        let reply =
            with_msg_regs(|mrs| queue.serve(client, message.label(), &mrs[..n], &mut words));
        let k = reply.words;
        with_msg_regs_mut(|mrs| mrs[..k].copy_from_slice(&words[..k]));
        MessageInfo::new(reply.label, k)
    }

    fn count(&self, f: impl FnOnce(&mut I2cCounts)) {
        let mut counts = self.counts.get();
        f(&mut counts);
        self.counts.set(counts);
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

impl IrqWait<'_> {
    /// Answers a call that came while a transfer waits.
    fn answer(&self, channel: Channel, message: MessageInfo) {
        ipc::reply(self.desk.answer(channel, message));
        self.desk.count(|c| c.answered += 1);
    }

    fn ack(&mut self) {
        if self.desk.masked.replace(false) {
            I2C_IRQ.irq_ack().unwrap();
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
        fault::event(&[Fault::Stop, Fault::Spin]);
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
            meter::done(Server::I2c);
            match ipc::recv() {
                Event::Protected(channel, message) => self.answer(channel, message),
                Event::Notified(channels) => {
                    if channels.contains(I2C_TO_TIMER) {
                        signalled = true;
                        self.deadline = Deadline::Unset;
                    }
                    if channels.contains(I2C_IRQ) {
                        self.desk.count(|c| c.irq += 1);
                        self.desk.masked.set(true);
                        return Ok(());
                    }
                }
                // This domain has no children, so no fault can arrive.
                Event::Fault(..) => {}
            }
        }
    }

    fn finish(&mut self) {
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
        queue: RefCell::new(Queue::new(CLIENTS.map(|(_, device)| device))),
        counts: Cell::new(I2cCounts::default()),
        // As if one had been delivered: an interrupt that came before the
        // kernel had bound it to this domain stays masked until acknowledged
        // (seL4 issue 1536).
        masked: Cell::new(true),
    };
    let wait = IrqWait {
        timer: TimerClient::new(I2C_TO_TIMER),
        deadline: Deadline::Unset,
        desk: &desk,
    };
    let i2c = ImxI2c::with_wait(regs, clock, IFDR_24MHZ_100KHZ, wait);
    serve(&desk, i2c, clock)
}

/// The domain's event loop, in place of Microkit's. Microkit's sends an answer
/// only together with its next receive, so it could not answer a submit and
/// then start the transfer.
fn serve(desk: &Desk, mut i2c: impl I2c, clock: CounterClock) -> ! {
    loop {
        run_transfers(desk, &mut i2c, &clock);
        meter::done(Server::I2c);
        match ipc::recv() {
            Event::Protected(channel, message) => ipc::reply(desk.answer(channel, message)),
            // Between transfers: the interrupt of a byte that completed before
            // the driver needed to wait for it, or the signal of a deadline
            // that was cancelled after it fired. The deadline needs nothing,
            // and the interrupt is left masked.
            Event::Notified(channels) => {
                if channels.contains(I2C_IRQ) {
                    desk.masked.set(true);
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
        let status = if request.is_over(now) {
            Err(BusError::Timeout)
        } else {
            desk.count(|c| c.transfers += 1);
            let end = now.checked_add(TRANSFER_CAP).unwrap_or(now);
            i2c.transfer(request.addr, request.write(), read, end)
        };
        desk.queue.borrow_mut().end(client, status, read);
        CLIENTS[client].0.notify();
    }
}
