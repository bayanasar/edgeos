# sensor-rp2040

The `sensor-core` bus primitives on an RP2040, so the portable drivers run
unchanged on a Raspberry Pi Pico: here, to run them against
[Wokwi](https://wokwi.com)'s device models.

Status: the scenario passes in Wokwi (wokwi-cli 0.29.1, 2026-12-13): the
DHT22, HC-SR04 and DS18B20 drivers read Wokwi's models exactly, above and
below zero. The encoder is not tested (no automation control). Nothing here
has run on a real Pico.

## Why Wokwi

The DHT, HC-SR04, DS18B20 and encoder drivers are otherwise tested only
against `sensor-fake`, whose device models were written from the same
reading of the data sheets as the drivers. Wokwi's models were written by
someone else. Neither QEMU nor Renode has models of these parts: Renode's
peripherals (renode-infrastructure `0de9a4b`, 2026-12-11) include a BME280
but no DHT, HC-SR04, DS18B20, KY-040 or MPU6050, and no 1-Wire bus.

This is a check of the drivers against a second reading of the same parts,
not against the parts. It does not exercise the Linux transport, which needs
a Linux board.

## Transport

- `PicoClock`: the 1 MHz system timer; instants have 1 us resolution.
- `PicoGpio`: levels through the SIO registers, and edges timestamped in
  the GPIO interrupt (`TsSource::Interrupt`), or by `wait_edges` or
  `configure` when they collect an edge the interrupt has not yet taken
  (`TsSource::DriverRead`, possibly much later). Each handle owns its
  lines and has its own queue of 128 edges, so drivers sharing the
  controller do not read each other's events. The interrupt's latches say
  which edges happened, not in what order: if a handle's lines have more
  than one edge latched when the handler runs (both edges of one line, or
  an edge on each of two), the next `wait_edges` reports `Overflow` and the
  driver resynchronises. So that this is always seen, a line reporting
  either polarity latches both, and the handler drops the one not asked
  for; and a handle's lines must lie in one group of eight (GP0 to GP7,
  GP8 to GP15, ...), whose status is one register read. A dropped handle
  gives its lines and queue back. Reconfiguring a line first queues the
  edges latched under the configuration it replaces, and `wait_edges`
  collects latched edges itself before it times out. A timestamp is read
  after the status it belongs to, so it can be late, and early only by
  less than the timer's 1 us tick. One
  loss remains: a second edge of the same polarity on a line, in the few
  cycles between the read of that latch and its clear, is cleared unseen.
- `PicoOneWire`: standard-speed 1-Wire bit-banged on one line, open drain,
  with application note 126's slot timings, shortened or lengthened by a
  microsecond where the timer's 1 us tick could otherwise break a limit,
  and interrupts off within each slot. Intervals are timed from a reading
  taken after each transition, so an interrupt can lengthen one but not
  shorten it. The deadline is checked with interrupts off just before the
  line is driven, so no slot starts more than a tick and a few
  instructions after it.
- `Console`: UART0 on GP0 and GP1, 115200 8N1.

## Build and run

```sh
rustup target add thumbv6m-none-eabi
cargo build --release            # in this directory
WOKWI_CLI_TOKEN=... wokwi-cli wokwi --scenario kit.test.yaml \
    --fail-text 'error ' --serial-log-file target/wokwi-serial.log
```

`wokwi-cli` is Wokwi's MIT client; the simulation runs on Wokwi's servers,
which take the firmware for the run. The token comes from a Wokwi account's
CI dashboard; the free plan has 50 simulation minutes in any 30 days, and a
session at most 5.

`src/bin/kit.rs` reads the DHT22, the HC-SR04 and the DS18B20 in rounds, and
prints the encoder's detents and presses between them. The firmware knows
no expected value: `wokwi/diagram.json` sets the parts' starting values and
`wokwi/kit.test.yaml` changes them and waits for the exact readings.

| Part | Pico pins | Starting value | Then |
|---|---|---|---|
| DHT22 (`dht1`) | GP15 | 31.5 degC, 57.5 %RH | -7.5 degC, 39 %RH |
| HC-SR04 (`sonar1`) | TRIG GP16, ECHO GP17 | 144 cm | no automation control |
| DS18B20 (`temp1`), 4.7 kOhm pull-up | GP18 | 21.5 degC | -10.125 degC |
| KY-040 (`encoder1`) | CLK GP20, DT GP21, SW GP22 | | no automation control |

The values are binary fractions, so Wokwi's floating-point models cannot
round them to a neighbouring tenth or sixteenth.

**HC-SR04.** Wokwi's documentation converts the echo at 58 us per cm, which
is sound at 344.8 m/s, but its model behaves as 340 m/s. The first run
(2026-12-13) set 61 cm and read 0.616 m: 340 m/s predicts 616.1 mm, and
58 us per cm 607.5 mm. The second set 144 cm, where the two predict 1.454 m
and 1.434 m, and read 1.454 m. The driver assumes 343.42 m/s, its default
for 20 degC, so its reading is 1 % long against the model: 144 cm is an
echo of 8.471 ms, which is 1454.5 mm, printed `1.454 m` (the driver
truncates to whole millimetres). 144 cm was chosen because that
reading sits half a millimetre from a rounding edge, 2.8 us of echo either
way.

**Encoder.** Wokwi exposes no automation control for the KY-040, so the
scenario cannot turn it; turn it by hand in the simulator (click the
arrows, or the arrow keys). The driver counts a detent per full quadrature
cycle (`Steps::Four`), and Wokwi's documentation does not say in which
order the two contacts return high, which decides whether its model makes
one.

## Limits

- Wokwi's models, not the parts: a reading here shows the driver agrees
  with Wokwi's reading of the data sheet.
- The RP2040 transport, not the Linux one. An interrupt timestamp is read
  after the handler reads the status of the edge's group of lines, about a
  microsecond after the edge, but up to about 70 us late while a 1-Wire
  slot or presence read has interrupts off; such a late edge is still
  marked `Interrupt`. An edge collected by `wait_edges` or `configure` is
  marked `DriverRead` and is late by however long interrupts were off. The
  kit firmware reads the DS18B20 between, not during, the GPIO drivers'
  reads, but the encoder can turn at any time.
- The transport has no tests of its own: the scenario checks the drivers'
  readings through it, and a fault that leaves those readings right, such
  as a wrong timestamp source, passes.
- wokwi-cli 0.29.1's `--serial-log-file` drops the newline after each line
  a `wait-serial` step matched; its standard output keeps them. The firmware
  sends every newline.
- On real hardware the HC-SR04's ECHO is a 5 V output and needs a divider
  before a Pico pin.
