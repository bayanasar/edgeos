// SPDX-License-Identifier: BSD-3-Clause
//! Reads an MPU-6050 on a Linux I2C bus at a fixed interval and prints each
//! sample: acceleration, angular rate and die temperature, at the driver's
//! default ranges (+-2 g, +-250 deg/s).
//!
//! Usage: mpu6050-read [--bus N] [--addr 0x68] [--count N] [--interval-ms N]

use std::process::ExitCode;

use sensor_core::bus::Clock;
use sensor_core::sample::Flags;
use sensor_linux::{LinuxI2c, MonotonicClock, ReadArgs, channels, decimal, exit_status};
use sensor_mpu6050::{ADDR_AD0_LOW, Config, Mpu6050};

const USAGE: &str = "usage: mpu6050-read [--bus N] [--addr 0x68] [--count N] [--interval-ms N]";

/// The other tools number a module by its lesson in the kit's manual; the
/// kit on the bench has no MPU-6050, so this one has none.
const SENSOR_ID: u32 = 0;

fn main() -> ExitCode {
    let args = match ReadArgs::parse(ADDR_AD0_LOW, std::env::args().skip(1)) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let i2c = match LinuxI2c::open(args.bus) {
        Ok(i) => i,
        Err(e) => {
            eprintln!("cannot open /dev/i2c-{}: {e}", args.bus);
            return ExitCode::FAILURE;
        }
    };
    let clock = MonotonicClock;
    let mut sensor = Mpu6050::new(i2c, args.addr, Config::default(), SENSOR_ID, 1);
    if let Err(e) = sensor.init(&clock) {
        eprintln!(
            "MPU-6050 at 0x{:02x} on bus {}: init failed: {e:?}",
            args.addr, args.bus
        );
        return ExitCode::FAILURE;
    }
    let start = clock.now();
    let mut next = start;
    let (mut n, mut failed) = (0u64, 0u64);
    while args.count.is_none_or(|c| n < c) {
        clock.sleep_until(next);
        match sensor.read(&clock) {
            Ok(s) => match channels(&s, 7) {
                Ok(ch) => {
                    let d = |i: usize| decimal(ch[i].value, ch[i].exp);
                    let saturated = if Flags(s.flags).contains(Flags::SATURATED) {
                        "  saturated"
                    } else {
                        ""
                    };
                    println!(
                        "seq={:<4} t={:>7} ms  accel={},{},{} m/s2  gyro={},{},{} rad/s  temperature={} degC{saturated}",
                        s.seq,
                        (s.timestamp - start.as_nanos()) / 1_000_000,
                        d(0),
                        d(1),
                        d(2),
                        d(3),
                        d(4),
                        d(5),
                        d(6),
                    );
                }
                Err(e) => {
                    failed += 1;
                    eprintln!("read failed: {e}");
                }
            },
            Err(e) => {
                failed += 1;
                eprintln!("read failed: {e:?}");
            }
        }
        n += 1;
        next = next.checked_add(args.interval).expect("clock range");
    }
    exit_status(n, failed)
}
