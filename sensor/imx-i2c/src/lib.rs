// SPDX-License-Identifier: BSD-3-Clause
//! The I2C controller of the i.MX 8M family (`fsl,imx21-i2c`) as an [`I2c`]
//! master.
//!
//! The register sequence is Linux's `drivers/i2c/busses/i2c-imx.c`: single
//! master, no DMA. Registers are 8 bits wide and 4 bytes apart, and the
//! status flags clear when written as 0. Register access goes through
//! [`Regs`], so the same code drives the hardware from an isolated component
//! and a register model in tests.
//!
//! While a byte is on the bus the driver hands over to a [`Wait`]: [`Poll`]
//! reads the status until the deadline, as Linux's atomic mode does; an
//! interrupt-driven waiter blocks until the controller's interrupt, as
//! Linux's normal mode does. The short waits for the bus to turn busy or
//! idle always poll, as they do in Linux.
//!
//! One thing differs from Linux. Linux disables the block after every transfer
//! and lets it settle for 50 us before the next. Here it stays enabled after a
//! transfer that ended as it should, a refused one included, so that only the
//! first one waits: U-Boot's `drivers/i2c/mxc_i2c.c` does the same on the same
//! controller. After a timeout or lost arbitration it is disabled, which resets
//! it, as in Linux and U-Boot and as the i.MX 8M Plus reference manual asks
//! (IMX8MPRM rev. 3, page 7311, note).
//!
//! What the manual says about a block that stays enabled:
//! - The time that the bus has to be free between a stop and the next start is
//!   the hardware's business (page 7303, section 17.1.4.2).
//! - Between transfers it is a slave, at the address in IADR, 0 after reset
//!   (page 7314). A slave answers only when a master calls, and this is the only
//!   one on its bus. Its interrupt is disabled then in any case.
//! - It follows the bus, so that the busy flag tells the truth (page 7317). A
//!   block that was just enabled does not know of a transfer under way (page
//!   7315).
//! - IFDR may be written before any start and outlives a reset by IEN (page
//!   7315), so once would do. It is written with each enable, as in Linux.
//!
//! The controller must already be clocked and its pads muxed to I2C; neither
//! is this driver's to touch, since both registers are shared with the rest
//! of the chip.

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

use core::time::Duration;
use sensor_core::bus::{BusError, Clock, I2c, Instant};

pub const IADR: usize = 0x00;
pub const IFDR: usize = 0x04;
pub const I2CR: usize = 0x08;
pub const I2SR: usize = 0x0c;
pub const I2DR: usize = 0x10;

pub const I2CR_IEN: u8 = 0x80;
pub const I2CR_IIEN: u8 = 0x40;
pub const I2CR_MSTA: u8 = 0x20;
pub const I2CR_MTX: u8 = 0x10;
pub const I2CR_TXAK: u8 = 0x08;
pub const I2CR_RSTA: u8 = 0x04;

pub const I2SR_ICF: u8 = 0x80;
pub const I2SR_IBB: u8 = 0x20;
pub const I2SR_IAL: u8 = 0x10;
pub const I2SR_IIF: u8 = 0x02;
pub const I2SR_RXAK: u8 = 0x01;

/// IFDR for 100 kHz from a 24 MHz root clock: divider 240, `{ 240, 0x0F }`
/// in Linux's `imx_i2c_clk_div`.
pub const IFDR_24MHZ_100KHZ: u8 = 0x0f;

/// Linux waits 50 us after enabling the block before taking the bus.
const ENABLE_SETTLE: Duration = Duration::from_micros(50);
/// Budget for the bus to turn busy after a start or idle after a stop. Each
/// takes about one bit time, 10 us at 100 kHz, so a longer wait means a
/// stuck line; these waits poll, and the bound keeps them short whatever the
/// transfer's deadline. The stop's budget counts from when it is issued, so a
/// transfer that timed out still releases the bus.
const BUS_LIMIT: Duration = Duration::from_millis(1);

/// Byte access to the controller's registers, at the offsets above.
pub trait Regs {
    fn read(&mut self, offset: usize) -> u8;
    fn write(&mut self, offset: usize, value: u8);
}

/// What the driver does while a byte is on the bus.
pub trait Wait {
    /// Whether the controller raises its interrupt (I2CR.IIEN) when a byte
    /// completes.
    const INTERRUPT: bool;

    /// Called while a byte is on the bus and IIF is still clear. Returns once
    /// IIF may be set, after which the driver reads the status again, or
    /// `Err(Timeout)` once `deadline` has passed.
    fn wait(&mut self, clock: &impl Clock, deadline: Instant) -> Result<(), BusError>;

    /// Called at the end of every transfer that reached the controller, once
    /// its interrupt is disabled.
    fn finish(&mut self) {}
}

/// Polls the status register until the deadline.
pub struct Poll;

impl Wait for Poll {
    const INTERRUPT: bool = false;

    fn wait(&mut self, clock: &impl Clock, deadline: Instant) -> Result<(), BusError> {
        if clock.now() >= deadline {
            Err(BusError::Timeout)
        } else {
            Ok(())
        }
    }
}

impl<T: Regs + ?Sized> Regs for &mut T {
    fn read(&mut self, offset: usize) -> u8 {
        (**self).read(offset)
    }

    fn write(&mut self, offset: usize, value: u8) {
        (**self).write(offset, value)
    }
}

pub struct ImxI2c<R, C, W = Poll> {
    regs: R,
    clock: C,
    ifdr: u8,
    wait: W,
    /// The last transfer left the block enabled.
    enabled: bool,
}

impl<R: Regs, C: Clock> ImxI2c<R, C, Poll> {
    /// A polled driver. `ifdr` selects the bus clock from the controller's
    /// root clock, for example [`IFDR_24MHZ_100KHZ`].
    pub fn new(regs: R, clock: C, ifdr: u8) -> Self {
        Self::with_wait(regs, clock, ifdr, Poll)
    }
}

impl<R: Regs, C: Clock, W: Wait> ImxI2c<R, C, W> {
    /// A driver that waits for bytes with `wait`.
    pub fn with_wait(regs: R, clock: C, ifdr: u8, wait: W) -> Self {
        ImxI2c {
            regs,
            clock,
            ifdr,
            wait,
            enabled: false,
        }
    }

    /// The waiter, for whatever it keeps count of.
    pub fn waiter(&self) -> &W {
        &self.wait
    }

    pub fn release(self) -> (R, C) {
        (self.regs, self.clock)
    }

    fn control(&mut self) -> u8 {
        self.regs.read(I2CR)
    }

    fn set_control(&mut self, value: u8) {
        self.regs.write(I2CR, value)
    }

    /// Clears the given status flags, as Linux's `i2c_imx_clear_irq` does.
    /// On this controller IIF and IAL clear when written as 0 and the other
    /// bits are read-only, so writing 1 everywhere else changes nothing.
    /// (Vybrid's controller clears by writing 1; it is not supported.)
    fn clear_flags(&mut self, flags: u8) {
        self.regs.write(I2SR, !flags)
    }

    /// Waits until the bus-busy flag equals `busy`, for at most [`BUS_LIMIT`].
    /// Lost arbitration means another master or a stuck line: an I/O error,
    /// not a retry.
    ///
    /// The clock is read before the status, so that a status taken once the
    /// limit had passed always counts. A caller whose processor time is limited
    /// can be kept from running for most of the limit between the two; read the
    /// other way round, a bus that had long changed would time out.
    fn wait_bus(&mut self, busy: bool, deadline: Instant) -> Result<(), BusError> {
        let deadline = match self.clock.now().checked_add(BUS_LIMIT) {
            Some(limit) => limit.min(deadline),
            None => deadline,
        };
        loop {
            let now = self.clock.now();
            let sr = self.regs.read(I2SR);
            if sr & I2SR_IAL != 0 {
                return Err(BusError::Io);
            }
            if (sr & I2SR_IBB != 0) == busy {
                return Ok(());
            }
            if now >= deadline {
                return Err(BusError::Timeout);
            }
        }
    }

    /// Waits for the byte in flight, clears its flag and returns the status.
    fn wait_byte(&mut self, deadline: Instant) -> Result<u8, BusError> {
        loop {
            let sr = self.regs.read(I2SR);
            if sr & I2SR_IIF != 0 {
                self.clear_flags(I2SR_IIF | I2SR_IAL);
                if sr & I2SR_IAL != 0 {
                    return Err(BusError::Io);
                }
                return Ok(sr);
            }
            self.wait.wait(&self.clock, deadline)?;
        }
    }

    /// Sends one byte in transmit mode; the receiver must acknowledge it.
    fn send(&mut self, byte: u8, deadline: Instant) -> Result<(), BusError> {
        self.regs.write(I2DR, byte);
        if self.wait_byte(deadline)? & I2SR_RXAK != 0 {
            return Err(BusError::Nak);
        }
        Ok(())
    }

    fn start(&mut self, deadline: Instant) -> Result<(), BusError> {
        if self.enabled {
            self.clear_flags(I2SR_IIF | I2SR_IAL);
        } else {
            self.regs.write(IFDR, self.ifdr);
            self.clear_flags(I2SR_IIF | I2SR_IAL);
            self.set_control(I2CR_IEN);
            if let Some(t) = self.clock.now().checked_add(ENABLE_SETTLE) {
                self.clock.sleep_until(t);
            }
        }
        let control = self.control() | I2CR_MSTA;
        self.set_control(control);
        self.wait_bus(true, deadline)?;
        // From here every write to I2CR keeps IIEN, until stop() clears it.
        let iien = if W::INTERRUPT { I2CR_IIEN } else { 0 };
        self.set_control(control | I2CR_MTX | I2CR_TXAK | iien);
        Ok(())
    }

    /// Issues a stop if the controller still owns the bus. Leaves it enabled for
    /// the next transfer if this one was `sound` and the bus is idle, and
    /// disables it otherwise. Its interrupt is disabled either way.
    fn stop(&mut self, sound: bool) -> Result<(), BusError> {
        let control = self.control();
        let mut result = Ok(());
        if control & I2CR_MSTA != 0 {
            self.set_control(control & !(I2CR_MSTA | I2CR_MTX));
            result = self.wait_bus(false, Instant::from_nanos(i64::MAX));
        }
        // A byte that timed out may have completed since. The flag holds the
        // interrupt line up, and disabling the block need not lower it: in
        // QEMU's model the line then stays up until the next transfer.
        self.clear_flags(I2SR_IIF | I2SR_IAL);
        self.enabled = sound && result.is_ok();
        self.set_control(if self.enabled { I2CR_IEN } else { 0 });
        result
    }

    fn read_bytes(&mut self, addr: u8, buf: &mut [u8], deadline: Instant) -> Result<(), BusError> {
        self.send((addr << 1) | 1, deadline)?;
        let n = buf.len();
        let mut control = self.control() & !I2CR_MTX;
        if n > 1 {
            // Acknowledge every byte but the last; start() left TXAK set.
            control &= !I2CR_TXAK;
        }
        self.set_control(control);
        // In receive mode each read of I2DR clocks in the next byte, so this
        // first read only starts the transfer.
        let _ = self.regs.read(I2DR);
        for (i, slot) in buf.iter_mut().enumerate() {
            self.wait_byte(deadline)?;
            if i + 1 == n {
                // Stop before reading the last byte, so that reading it does
                // not clock in another.
                let control = self.control();
                self.set_control(control & !(I2CR_MSTA | I2CR_MTX));
                self.wait_bus(false, deadline)?;
            } else if i + 2 == n {
                // The byte now arriving is the last one: refuse it.
                let control = self.control();
                self.set_control(control | I2CR_TXAK);
            }
            *slot = self.regs.read(I2DR);
        }
        Ok(())
    }

    fn exchange(
        &mut self,
        addr: u8,
        write: &[u8],
        read: &mut [u8],
        deadline: Instant,
    ) -> Result<(), BusError> {
        if !write.is_empty() {
            self.send(addr << 1, deadline)?;
            for &b in write {
                self.send(b, deadline)?;
            }
            if !read.is_empty() {
                let control = self.control();
                self.set_control(control | I2CR_RSTA);
                self.wait_bus(true, deadline)?;
            }
        }
        if !read.is_empty() {
            self.read_bytes(addr, read, deadline)?;
        }
        Ok(())
    }
}

impl<R: Regs, C: Clock, W: Wait> I2c for ImxI2c<R, C, W> {
    fn transfer(
        &mut self,
        addr: u8,
        write: &[u8],
        read: &mut [u8],
        deadline: Instant,
    ) -> Result<(), BusError> {
        // 7-bit addresses 0x00 to 0x07 and 0x78 to 0x7f are reserved: general
        // call, start byte, CBUS, high-speed mode and 10-bit addressing
        // (I2C-bus specification UM10204, section 3.1.12).
        if !(0x08..=0x77).contains(&addr) || (write.is_empty() && read.is_empty()) {
            return Err(BusError::Invalid);
        }
        let result = self
            .start(deadline)
            .and_then(|()| self.exchange(addr, write, read, deadline));
        // A chip that refuses a byte is no fault of the controller's or the bus.
        let stopped = self.stop(matches!(result, Ok(()) | Err(BusError::Nak)));
        self.wait.finish();
        result.and(stopped)
    }
}
