// SPDX-License-Identifier: BSD-3-Clause
//! The PCF8591 driver in a protection domain with no device access: the
//! second client of the I2C controller's domain, beside the BMP280's.
//!
//! The domain serves no one. It wakes on the timer's domain and samples, so
//! it may block on its own signals without owing anyone an answer. It has no
//! one to hand its samples to yet: it checks them, counts them and reports
//! once.

#![no_std]
#![no_main]

use core::time::Duration;

use pd_common::{
    I2cClient, PCF8591_ADDR, PCF8591_TO_I2C, PCF8591_TO_TIMER, TimerClient, TimerClock, wait_input,
};
use sel4_microkit::{Never, debug_println, protection_domain};
use sensor_core::bus::{BusError, Clock};
use sensor_pcf8591::{Error, INPUTS, Pcf8591};

/// The sensor's ID in its samples.
const SENSOR_ID: u32 = 2;
/// The module ties the reference to its 3.3 V supply.
const VREF_MV: u16 = 3300;
/// 100 samples, 20 ms apart, end before the consumer's 5 of the BMP280, half
/// a second apart, so both sensors use the bus all that time.
const SAMPLES: u32 = 100;
const PERIOD: Duration = Duration::from_millis(20);

#[protection_domain]
fn init() -> Never {
    debug_println!("pcf8591: expects a PCF8591 at {PCF8591_ADDR:#04x}, no device mapped");
    let clock = TimerClock::new(TimerClient::new(PCF8591_TO_TIMER));
    let mut adc = Pcf8591::new(
        I2cClient::new(PCF8591_TO_I2C),
        PCF8591_ADDR,
        VREF_MV,
        SENSOR_ID,
        1,
    );
    let (mut samples, mut nak, mut timeout, mut other) = (0, 0, 0, 0);
    // The lowest and highest code each input gave.
    let mut range = [(i32::MAX, i32::MIN); INPUTS];
    let mut due = clock.now();
    for _ in 0..SAMPLES {
        match adc.read(&clock) {
            Ok(sample) if sample.seq == samples => {
                samples += 1;
                for ((low, high), ch) in range.iter_mut().zip(&sample.ch) {
                    *low = ch.raw.min(*low);
                    *high = ch.raw.max(*high);
                }
            }
            Err(Error::Bus(BusError::Nak)) => nak += 1,
            Err(Error::Bus(BusError::Timeout)) => timeout += 1,
            _ => other += 1,
        }
        if let Some(t) = due.checked_add(PERIOD) {
            due = t;
            clock.sleep_until(t);
        }
    }
    if samples > 0 {
        debug_println!("PCF8591_CODES: lowest and highest of each input {range:?}");
    }
    let s = clock.sleeps();
    debug_println!(
        "PCF8591_SLEEPS: timer={} early={} spun={}",
        s.timer,
        s.early,
        s.spun
    );
    debug_println!(
        "PCF8591_RESULT: samples={samples} nak={nak} timeout={timeout} other={other} of {SAMPLES}"
    );
    loop {
        wait_input();
    }
}
