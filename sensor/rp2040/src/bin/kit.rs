// SPDX-License-Identifier: BSD-3-Clause
//! Reads a DHT22, an HC-SR04 and a DS18B20 in rounds, and reports a KY-040
//! encoder's detents and presses between them, on the console. The wiring is
//! `wokwi/diagram.json`'s.
//!
//! One line per reading, each value followed by its unit, so a scenario can
//! wait for an exact value and a longer one cannot match it:
//!
//! ```text
//! dht22 humidity=57.5 %RH temperature=31.5 degC
//! hcsr04 distance=0.607 m
//! ds18b20 temperature=21.5000 degC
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
use sensor_core::sample::{EventType, Sample};
use sensor_dht::{Dht, Model};
use sensor_ds18b20::Ds18b20;
use sensor_encoder::{Encoder, Pins, Steps};
use sensor_hcsr04::HcSr04;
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
