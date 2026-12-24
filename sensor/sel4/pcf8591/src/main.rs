// SPDX-License-Identifier: BSD-3-Clause
//! The PCF8591 driver in a protection domain with no device access: a client
//! of the I2C controller's domain, the timer's and the framer's, and a server
//! to no one.

#![no_std]
#![no_main]

use pd_common::{DRIVER_TO_I2C, I2cClient, PCF8591_ADDR, PCF8591_ID, driver::Driver};
use sel4_microkit::{Never, debug_println, protection_domain};
use sensor_pcf8591::Pcf8591;

/// The module ties the reference to its 3.3 V supply.
const VREF_MV: u16 = 3300;

#[protection_domain]
fn init() -> Never {
    debug_println!("pcf8591: expects a PCF8591 at {PCF8591_ADDR:#04x}, no device mapped");
    let mut adc = Pcf8591::new(
        I2cClient::new(DRIVER_TO_I2C),
        PCF8591_ADDR,
        VREF_MV,
        PCF8591_ID,
        1,
    );
    let driver = Driver {
        name: "pcf8591",
        sensor_id: PCF8591_ID,
        on_bus: Some(PCF8591_ADDR),
        bus_counts: false,
    };
    driver.run(|clock| adc.read(clock))
}
