// SPDX-License-Identifier: BSD-3-Clause
//! For QEMU only (`qemu.sh`), never for the board: makes each byte take as
//! long as it does at 100 kHz.
//!
//! QEMU's controller completes a byte and interrupts as soon as the driver
//! starts it, so the driver never waits for one and no client's call can come
//! during a transfer. This hides the completion from the driver's first look
//! at the status, which sends it into its wait, and blocks there for a byte's
//! time, answering the calls that come. The controller's own interrupt still
//! ends the wait: it is not acknowledged until the time is over, and then
//! comes again, because its line is still raised.
//!
//! With [`Fault::Stuck`] planned, the bus stops reading busy at some point, as
//! if a chip held its data line down: every start then waits in vain. With
//! [`Fault::Line`] the controller's interrupt line stays up from some point on:
//! the completion flag reads as the driver left it, but is not cleared, and
//! QEMU does not lower the line for anything else.

use core::time::Duration;

use pd_common::fault::{self, Fault};
use pd_common::{I2C_IRQ, I2C_TO_TIMER, Timeout};
use sel4_microkit::ipc::{self, Event};
use sensor_core::bus::Clock;
use sensor_imx_i2c::{I2DR, I2SR, I2SR_IBB, I2SR_IIF, Regs};

use crate::{Deadline, IrqWait};

/// 9 bits at 100 kHz.
const BYTE: Duration = Duration::from_micros(90);

/// Registers whose completion flag reads clear once after each access to the
/// data register, which is what starts a byte.
pub struct HideCompletion<R> {
    regs: R,
    started: bool,
    /// The driver has cleared the flag and started no byte since, while the
    /// line is to stay up.
    cleared: bool,
}

impl<R> HideCompletion<R> {
    pub fn new(regs: R) -> Self {
        HideCompletion {
            regs,
            started: false,
            cleared: false,
        }
    }
}

impl<R: Regs> Regs for HideCompletion<R> {
    fn read(&mut self, offset: usize) -> u8 {
        let value = self.regs.read(offset);
        match offset {
            I2DR => (self.started, self.cleared) = (true, false),
            I2SR if fault::event(&[Fault::Stuck]).is_some() => return value & !I2SR_IBB,
            I2SR if core::mem::take(&mut self.started) || self.cleared => {
                return value & !I2SR_IIF;
            }
            _ => {}
        }
        value
    }

    fn write(&mut self, offset: usize, value: u8) {
        match offset {
            I2DR => (self.started, self.cleared) = (true, false),
            I2SR if value & I2SR_IIF == 0 && fault::event(&[Fault::Line]).is_some() => {
                self.cleared = true;
                return;
            }
            _ => {}
        }
        self.regs.write(offset, value);
    }
}

impl IrqWait<'_> {
    pub fn byte_time(&mut self, clock: &impl Clock) {
        let end = clock.now().checked_add(BYTE).unwrap();
        if self.timer.set(end) != Timeout::Armed {
            return;
        }
        self.deadline = Deadline::Unset;
        loop {
            match ipc::recv() {
                Event::Protected(channel, message) => self.answer(channel, message),
                Event::Notified(channels) => {
                    if channels.contains(I2C_IRQ) {
                        self.desk.masked.set(true);
                    }
                    if channels.contains(I2C_TO_TIMER) {
                        return;
                    }
                }
                Event::Fault(..) => {}
            }
        }
    }
}
