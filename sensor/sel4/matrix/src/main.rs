// SPDX-License-Identifier: BSD-3-Clause
//! The sensor matrix in a protection domain of its own, with no device. Each
//! driver pushes its samples here by protected procedure call, and once a
//! period the domain closes a frame from what it has, signals the consumer and
//! hands the frame out when asked (`sensor-matrix`).
//!
//! It answers every call at once from its own state, and calls no driver: it
//! calls the timer's domain alone, which answers at once too. So a driver that
//! hangs, stops or lies costs its own slot of the frame and nothing else.

#![no_std]
#![no_main]

use pd_common::fault::{self, Fault};
use pd_common::meter::{self, Server};
use pd_common::{
    BMP280_ID, CounterClock, MATRIX_FROM_BMP280, MATRIX_FROM_PCF8591, MATRIX_FROM_TMU,
    MATRIX_TO_CONSUMER, MATRIX_TO_TIMER, PCF8591_ID, SLOTS, TMU_ID, Timeout, TimerClient,
};
use sel4_microkit::{
    Channel, ChannelSet, Handler, Infallible, MessageInfo, debug_println, protection_domain,
    with_msg_regs, with_msg_regs_mut,
};
use sensor_core::bus::Clock;
use sensor_core::sample::{Kind, Unit};
use sensor_matrix::{Caller, Expected, MESSAGE_WORDS, Matrix, PERIOD};

/// Each driver's channel and what its samples must look like. Its place here is
/// its slot in the frame. A driver that the system file leaves out never
/// pushes, and its slot is always missing.
const DRIVERS: [(Channel, Expected); SLOTS] = [
    (
        MATRIX_FROM_BMP280,
        Expected {
            sensor_id: BMP280_ID,
            kind: Kind::Pressure,
            units: &[Unit::Pascal, Unit::DegC],
        },
    ),
    (
        MATRIX_FROM_PCF8591,
        Expected {
            sensor_id: PCF8591_ID,
            kind: Kind::Analog,
            units: &[Unit::Volt; 4],
        },
    ),
    (
        MATRIX_FROM_TMU,
        Expected {
            sensor_id: TMU_ID,
            kind: Kind::Temperature,
            units: &[Unit::DegC; 2],
        },
    ),
];

#[protection_domain]
fn init() -> HandlerImpl {
    debug_println!(
        "matrix: {SLOTS} slots, a frame every {} ms",
        PERIOD.as_millis()
    );
    let clock = CounterClock::new();
    let mut this = HandlerImpl {
        matrix: Matrix::new(DRIVERS.map(|(_, expected)| expected), clock.now()),
        clock,
        timer: TimerClient::new(MATRIX_TO_TIMER),
    };
    this.wake_for_next();
    this
}

struct HandlerImpl {
    matrix: Matrix<SLOTS>,
    clock: CounterClock,
    timer: TimerClient,
}

impl HandlerImpl {
    /// Asks for a signal at the next frame's time. If that has passed, closes
    /// the frame at once instead.
    fn wake_for_next(&mut self) {
        while self.timer.set(self.matrix.next_time()) == Timeout::Passed {
            self.matrix.tick(self.clock.now());
        }
    }

    /// After every event: if it closed a frame, tells the consumer.
    fn after_event(&mut self) {
        if self.matrix.take_closed() {
            fault::event(&[Fault::Stop, Fault::Spin]);
            self.wake_for_next();
            // One signal is enough for a frame that closed meanwhile: only the
            // newest is there to fetch.
            self.matrix.take_closed();
            MATRIX_TO_CONSUMER.notify();
        }
    }
}

impl Handler for HandlerImpl {
    type Error = Infallible;

    fn protected(
        &mut self,
        channel: Channel,
        msg_info: MessageInfo,
    ) -> Result<MessageInfo, Self::Error> {
        // Only the drivers and the consumer have a channel that can call.
        let caller = match DRIVERS.iter().position(|(c, _)| *c == channel) {
            Some(slot) => Caller::Driver(slot),
            None => Caller::Consumer,
        };
        let now = self.clock.now();
        let (label, n) = (msg_info.label(), msg_info.count());
        let mut words = [0u64; MESSAGE_WORDS];
        let reply =
            with_msg_regs(|mrs| self.matrix.serve(caller, label, &mrs[..n], now, &mut words));
        self.after_event();
        // Last: the call to the timer's domain uses the same registers.
        let k = reply.words;
        with_msg_regs_mut(|mrs| mrs[..k].copy_from_slice(&words[..k]));
        meter::done(Server::Matrix);
        Ok(MessageInfo::new(reply.label, k))
    }

    /// The timer's signal, the only one there is: a frame is due, unless a call
    /// that came first has closed it.
    fn notified(&mut self, _channels: ChannelSet) -> Result<(), Self::Error> {
        self.matrix.tick(self.clock.now());
        self.after_event();
        meter::done(Server::Matrix);
        Ok(())
    }
}
