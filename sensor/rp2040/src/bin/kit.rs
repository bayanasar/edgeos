// SPDX-License-Identifier: BSD-3-Clause
//! Reads a DHT22, an HC-SR04, a DS18B20 and an MPU-6050 in rounds, and
//! reports a KY-040 encoder's detents and presses between them, on the
//! console. The wiring is `wokwi/diagram.json`'s.
//!
//! One line per reading, each value followed by its unit, so a scenario can
//! wait for an exact value and a longer one cannot match it:
//!
//! ```text
//! dht22 humidity=57.5 %RH temperature=31.5 degC
//! hcsr04 distance=1.454 m
//! ds18b20 temperature=21.5000 degC
//! mpu6050 raw accel=8192,-4096,16384 gyro=1310,-3930,0 temperature=-4260 saturated=0
//! mpu6050 accel=4.903325,-2.451663,9.806650 m/s2 gyro=0.174533,-0.523599,0.000000 rad/s temperature=24.003 degC
//! encoder detent=+1
//! round=1 end
//! ```
//!
//! A failed read prints `error <device> <reason>`.

#![no_std]
#![no_main]

use core::fmt::Write;
use core::time::Duration;

use rp2040_hal::entry;
use sensor_core::bus::Clock;
use sensor_core::sample::{EventType, Flags, Sample};
use sensor_dht::{Dht, Model};
use sensor_ds18b20::Ds18b20;
use sensor_encoder::{Encoder, Pins, Steps};
use sensor_hcsr04::HcSr04;
use sensor_mpu6050::{ADDR_AD0_LOW, Config, Mpu6050};
use sensor_rp2040::{Board, Console, Decimal};

const DHT: u32 = 15;
const TRIG: u32 = 16;
const ECHO: u32 = 17;
const DQ: u32 = 18;
const CLK: u32 = 20;
const DT: u32 = 21;
const SW: u32 = 22;
/// How long each round listens to the encoder.
const LISTEN: Duration = Duration::from_millis(200);

fn channels(console: &mut Console, device: &str, names: &[(&str, &str)], s: &Sample) {
    let _ = write!(console, "{device}");
    for ((name, unit), ch) in names.iter().zip(s.channels().unwrap_or(&[])) {
        let _ = write!(console, " {name}={} {unit}", Decimal(ch.value, ch.exp));
    }
    let _ = writeln!(console);
}

/// The MPU-6050's register words, then its values: three axes of
/// acceleration, three of angular rate, and the temperature.
fn imu_lines(console: &mut Console, s: &Sample) {
    let ch = s.channels().unwrap_or(&[]);
    if ch.len() != 7 {
        let _ = writeln!(console, "error mpu6050 channels={}", ch.len());
        return;
    }
    let _ = writeln!(
        console,
        "mpu6050 raw accel={},{},{} gyro={},{},{} temperature={} saturated={}",
        ch[0].raw,
        ch[1].raw,
        ch[2].raw,
        ch[3].raw,
        ch[4].raw,
        ch[5].raw,
        ch[6].raw,
        u8::from(Flags(s.flags).contains(Flags::SATURATED))
    );
    let d = |i: usize| Decimal(ch[i].value, ch[i].exp);
    let _ = writeln!(
        console,
        "mpu6050 accel={},{},{} m/s2 gyro={},{},{} rad/s temperature={} degC",
        d(0),
        d(1),
        d(2),
        d(3),
        d(4),
        d(5),
        d(6)
    );
}

#[entry]
fn main() -> ! {
    let mut board = Board::take();
    let clock = board.clock;
    let gpio = |board: &mut Board, mask| board.gpio(mask).expect("lines free");
    let mut dht = Dht::new(gpio(&mut board, 1 << DHT), DHT, Model::Dht22, 0, 1);
    let mut sonar = HcSr04::new(
        gpio(&mut board, (1 << TRIG) | (1 << ECHO)),
        TRIG,
        ECHO,
        0,
        1,
    );
    let mut encoder = Encoder::new(
        gpio(&mut board, (1 << CLK) | (1 << DT) | (1 << SW)),
        Pins {
            clk: CLK,
            dt: DT,
            sw: Some(SW),
        },
        Steps::Four,
        0,
        1,
    );
    let mut thermometer = Ds18b20::new(board.one_wire(DQ).expect("line free"), 0, 1);
    let i2c = board.i2c.take().expect("I2C0 free");
    let mut imu = Mpu6050::new(i2c, ADDR_AD0_LOW, Config::default(), 0, 1);
    let console = &mut board.console;
    let _ = writeln!(console, "sensor-rp2040 kit: start");
    if let Err(e) = dht.init() {
        let _ = writeln!(console, "error dht22 init {e:?}");
    }
    if let Err(e) = sonar.init() {
        let _ = writeln!(console, "error hcsr04 init {e:?}");
    }
    if let Err(e) = encoder.init() {
        let _ = writeln!(console, "error encoder init {e:?}");
    }
    if let Err(e) = imu.init(&clock) {
        let _ = writeln!(console, "error mpu6050 init {e:?}");
    }

    let mut round = 0u32;
    loop {
        round += 1;
        match dht.read(&clock) {
            Ok(s) => channels(
                console,
                "dht22",
                &[("humidity", "%RH"), ("temperature", "degC")],
                &s,
            ),
            Err(e) => {
                let _ = writeln!(console, "error dht22 {e:?}");
            }
        }
        match sonar.read(&clock) {
            Ok(s) => channels(console, "hcsr04", &[("distance", "m")], &s),
            Err(e) => {
                let _ = writeln!(console, "error hcsr04 {e:?}");
            }
        }
        match thermometer.read(&clock) {
            Ok(s) => channels(console, "ds18b20", &[("temperature", "degC")], &s),
            Err(e) => {
                let _ = writeln!(console, "error ds18b20 {e:?}");
            }
        }
        match imu.read(&clock) {
            Ok(s) => imu_lines(console, &s),
            Err(e) => {
                let _ = writeln!(console, "error mpu6050 {e:?}");
            }
        }
        let until = clock.now().checked_add(LISTEN).expect("clock range");
        loop {
            match encoder.next_event(&clock, until) {
                Ok(Some(e)) => {
                    let _ = match e.event_type() {
                        Some(EventType::Delta) => writeln!(console, "encoder detent={:+}", e.value),
                        Some(EventType::State) => writeln!(console, "encoder pressed={}", e.value),
                        _ => writeln!(console, "encoder event type={}", e.event_type),
                    };
                }
                Ok(None) => break,
                Err(e) => {
                    let _ = writeln!(console, "error encoder {e:?}");
                    break;
                }
            }
        }
        let _ = writeln!(console, "round={round} end");
    }
}
