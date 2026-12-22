// SPDX-License-Identifier: BSD-3-Clause
//! The BMP280 driver in a protection domain with no device access at all.
//! It reaches the sensor through the I2C controller's domain, sleeps through
//! the timer's domain, and hands each sample to its consumer by copy, in
//! message registers.

#![no_std]
#![no_main]

use pd_common::{
    BMP280_FROM_CONSUMER, BMP280_TO_I2C, BMP280_TO_TIMER, ERR_REQUEST, I2cClient, OP_READ_SAMPLE,
    OP_REPORT, TimerClient, TimerClock, sample_status,
};
use sel4_microkit::{
    Channel, ChannelSet, Handler, Infallible, MessageInfo, debug_println, protection_domain,
    with_msg_regs_mut,
};
use sensor_bmp280::{ADDR_SDO_LOW, Bmp280};
use sensor_wire::{SAMPLE_WORDS, sample_to_words};

/// The sensor's ID in its samples.
const SENSOR_ID: u32 = 1;

#[protection_domain]
fn init() -> HandlerImpl {
    debug_println!(
        "bmp280: expects a BMP280 at {:#04x}, no device mapped",
        ADDR_SDO_LOW
    );
    HandlerImpl {
        sensor: Bmp280::new(I2cClient::new(BMP280_TO_I2C), ADDR_SDO_LOW, SENSOR_ID, 1),
        // The driver's sleeps: the 2 ms start-up after a reset, the 5.5 ms of
        // each conversion and the 1 ms between status polls.
        clock: TimerClock::new(TimerClient::new(BMP280_TO_TIMER)),
        ready: false,
    }
}

struct HandlerImpl {
    sensor: Bmp280<I2cClient>,
    clock: TimerClock,
    ready: bool,
}

impl HandlerImpl {
    /// Prints how the sleeps so far have ended, and the counts of the
    /// controller's domain.
    fn report(&self) {
        let s = self.clock.sleeps();
        debug_println!(
            "BMP280_SLEEPS: timer={} early={} spun={}",
            s.timer,
            s.early,
            s.spun
        );
        if let Some(counts) = I2cClient::new(BMP280_TO_I2C).counts() {
            debug_println!("I2C_WAITS: {counts}");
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
        if channel != BMP280_FROM_CONSUMER {
            return Ok(MessageInfo::new(ERR_REQUEST, 0));
        }
        match msg_info.label() {
            OP_READ_SAMPLE => {}
            OP_REPORT => {
                self.report();
                return Ok(MessageInfo::new(0, 0));
            }
            _ => return Ok(MessageInfo::new(ERR_REQUEST, 0)),
        }
        // Initialise on demand, so a sensor connected later is found by the
        // next request.
        if !self.ready {
            if let Err(e) = self.sensor.init(&self.clock) {
                return Ok(MessageInfo::new(sample_status(Some(e)), 0));
            }
            self.ready = true;
        }
        match self.sensor.read(&self.clock) {
            Ok(sample) => {
                let words = sample_to_words(&sample);
                with_msg_regs_mut(|mrs| mrs[..SAMPLE_WORDS].copy_from_slice(&words));
                Ok(MessageInfo::new(0, SAMPLE_WORDS))
            }
            Err(e) => {
                self.ready = false;
                Ok(MessageInfo::new(sample_status(Some(e)), 0))
            }
        }
    }

    /// Between requests a signal can only be a stray: every sleep waits for
    /// the signal of the deadline it set. Nothing to do.
    fn notified(&mut self, _channels: ChannelSet) -> Result<(), Self::Error> {
        Ok(())
    }
}
