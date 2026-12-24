// SPDX-License-Identifier: BSD-3-Clause
//! The BMP280 driver in a protection domain with no device access: a client of
//! the I2C controller's domain, the timer's and the framer's, and a server to
//! no one.

#![no_std]
#![no_main]

use pd_common::{BMP280_ADDR, BMP280_ID, DRIVER_TO_I2C, I2cClient, driver::Driver};
use sel4_microkit::{Never, debug_println, protection_domain};
use sensor_bmp280::Bmp280;

#[protection_domain]
fn init() -> Never {
    debug_println!("bmp280: expects a BMP280 at {BMP280_ADDR:#04x}, no device mapped");
    let mut sensor = Bmp280::new(I2cClient::new(DRIVER_TO_I2C), BMP280_ADDR, BMP280_ID, 1);
    // Initialised on demand and again after any error, so that a sensor
    // connected later, or one that lost its settings, is found.
    let mut ready = false;
    let driver = Driver {
        name: "bmp280",
        sensor_id: BMP280_ID,
        on_bus: Some(BMP280_ADDR),
        bus_counts: true,
    };
    driver.run(|clock| {
        if !ready {
            sensor.init(clock)?;
            ready = true;
        }
        sensor.read(clock).inspect_err(|_| ready = false)
    })
}
