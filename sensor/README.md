# sensor

Portable sensor drivers in Rust, written once and run on Linux, as isolated
seL4 components, and against a fake bus in tests.

Status: four drivers (BMP280, PCF8591, DS18B20, HC-SR04) verified on a
Raspberry Pi 5 over Linux, the HC-SR04 through the Linux GPIO transport. The
DHT and MPU-6050 drivers read Wokwi's device models exactly through an
RP2040 transport (`rp2040/README.md`) but have run on no real sensor; the
rotary encoder is tested against the fake bus only. On
seL4, the BMP280 driver and an i.MX I2C controller driver, each in an
isolated Microkit domain, sampled a BMP280 on an RSB-3720; so did the PCF8591
driver as a second client of the bus, with frames made of both sensors' samples
and the chip's own temperature (`sel4/README.md`).

| Crate | What it is |
|---|---|
| `core` (`sensor-core`) | The contract: bus traits and sample records |
| `drivers/bmp280` (`sensor-bmp280`) | Bosch BMP280 pressure and temperature, I2C |
| `drivers/pcf8591` (`sensor-pcf8591`) | NXP PCF8591 four-input 8-bit ADC, I2C |
| `drivers/ds18b20` (`sensor-ds18b20`) | Maxim DS18B20 thermometer, 1-Wire |
| `drivers/hcsr04` (`sensor-hcsr04`) | HC-SR04 ultrasonic ranging module, two GPIO lines |
| `drivers/encoder` (`sensor-encoder`) | Incremental rotary encoder with push switch (KY-040 class), three GPIO lines |
| `drivers/dht` (`sensor-dht`) | DHT11 and DHT22 (AM2302) humidity and temperature, one GPIO line |
| `drivers/mpu6050` (`sensor-mpu6050`) | InvenSense MPU-6050 accelerometer, gyroscope and temperature, I2C |
| `imx-i2c` (`sensor-imx-i2c`) | The i.MX 8M I2C controller as an I2C master, polled or interrupt-driven, over a register-access trait |
| `i2c-queue` (`sensor-i2c-queue`) | One I2C bus shared by several clients: a request slot for each, served round robin, with every message from a client checked |
| `deadlines` (`sensor-deadlines`) | One deadline for each of several clients, behind one alarm |
| `imx-gpt` (`sensor-imx-gpt`) | The i.MX 8M general-purpose timer as one-shot timeout sources, one per output compare, its rate measured against a clock |
| `imx-tmu` (`sensor-imx-tmu`) | The i.MX 8M Plus's own thermal sensor: the chip's temperature at two places, no wiring |
| `matrix` (`sensor-matrix`) | Samples of several sensors as one time-aligned frame per period, every message from a driver checked |
| `wire` (`sensor-wire`) | Samples and I2C requests as 64-bit message words, for IPC in registers |
| `fake` (`sensor-fake`) | Fake clock, I2C bus with pluggable device models, 1-Wire bus, GPIO lines with scheduled edges |
| `sel4/` | Microkit protection domains for the RSB-3720, in a workspace of its own on a pinned nightly |
| `rp2040/` (`sensor-rp2040`) | The bus primitives on an RP2040, and a firmware that runs the GPIO, 1-Wire and MPU-6050 drivers against Wokwi's device models, in a workspace of its own |
| `linux` (`sensor-linux`) | Linux transport (`/dev/i2c-N`, w1 netlink, GPIO character device, `CLOCK_MONOTONIC`) and the `bmp280-read`, `pcf8591-read`, `ds18b20-read`, `hcsr04-read`, `encoder-read`, `dht-read`, `mpu6050-read` tools |

## `sensor-core`

The contract every driver and transport shares. `no_std`, no heap, no floating
point, no `unsafe`.

- **Bus primitives** (`bus`): `Clock`, `Gpio` (levels and timestamped edges),
  `I2c`, `OneWire` and `Spi`. A transport implements the ones it provides; a
  driver that needs a primitive the transport lacks does not compile against
  it. Every blocking operation takes an absolute deadline on the monotonic
  clock, and a driver never retries on its own. On Linux, I2C checks the
  deadline before each transfer and is otherwise bounded by the kernel
  adapter's own timeout; 1-Wire waits no longer than the deadline.
- **Records** (`sample`): `Sample` (128 bytes, up to 8 channels) and `Event`
  (32 bytes). Fixed layout, no pointers, no padding, integer values scaled by
  a decimal exponent. Each record carries where its timestamp came from, a
  sequence number and an epoch that changes when a driver restarts.
  Consumers do not trust the producer: `Sample::channels` refuses a channel
  count above 8, and unknown registry values decode to `None`.

There is no ADC primitive (an ADC is a device on a bus) and no pulse primitive
(a pulse is two timestamped edges).

## Running on a Raspberry Pi

`.cargo/config.toml` links the static `aarch64-unknown-linux-musl` target with
`rust-lld`, so no cross C toolchain is needed:

```sh
rustup target add aarch64-unknown-linux-musl
cargo build --release --target aarch64-unknown-linux-musl -p sensor-linux --bin bmp280-read
# copy target/aarch64-unknown-linux-musl/release/bmp280-read to the Pi, then:
./bmp280-read --bus 1 --addr 0x76 --count 10 --interval-ms 1000
```

A reading a sampling tool (all but `encoder-read`) could not take is
reported on stderr as `read failed:`, and the run goes on. A run that ends
(`--count`) exits with status 1 if any reading failed, after saying how
many, so a script can tell a clean run from one that lost readings.
`encoder-read` stops at its first error, with status 1.

The user needs access to `/dev/i2c-1` (the `i2c` group on Raspberry Pi OS),
and I2C must be enabled (`raspi-config nonint do_i2c 0`). `mpu6050-read
--bus 1` reads an MPU-6050 at 0x68 (AD0 low; `--addr 0x69` with AD0 high)
at +-2 g and +-250 deg/s, and marks a sample at the end of either range
`saturated`. It has not yet run on a real sensor.

1-Wire goes through the kernel's w1 core (`raspi-config nonint do_onewire 0`
loads `w1-gpio` on GPIO 4). The transport sends raw reset, write and read
commands over the w1 netlink connector, so the DS18B20 protocol runs in the
driver, not in the kernel's `w1_therm`. On the tested kernel this needs no
root privileges. The DS18B20 must be externally powered (VCC connected);
parasite power needs a strong pull-up the transport cannot give. `ds18b20-read --bus N` takes the master number of
`w1_bus_masterN`.

GPIO goes through the character device (`/dev/gpiochipN`, uAPI v2). Each
configured line is its own line request, reconfigured in place; edges carry
the kernel's interrupt timestamp on `CLOCK_MONOTONIC`, and a gap in a line's
sequence number is reported as `Overflow`. Edges from several lines are
handed out oldest first: each wait empties every ready line's kernel queue
and merges them by timestamp. On a Raspberry Pi 5 the header's GPIOs are
line offsets on the RP1 chip; `gpiodetect` and `gpioinfo` show which
`/dev/gpiochipN` that is. `hcsr04-read --trig 23 --echo 24` uses BCM GPIO 23
and 24. The common HC-SR04 runs at 5 V and drives ECHO at 5 V, so ECHO needs
a divider (for example 1 kOhm over 2 kOhm) before a 3.3 V input.

Measured when the driver was added, on a Raspberry Pi 5 (kernel
`6.18.50+rpt-rpi-2712`, RP1 on `/dev/gpiochip0`), 300 readings at 5 Hz: the
253 taken with the target at rest had a median echo of 474 us, 1st to 99th
percentile 468 to 498 us, standard deviation 5.1 us. Distances followed a
hand-moved target; one read in 300 failed with `EchoStuck` while it moved.

`encoder-read --clk 17 --dt 27 --sw 22` prints each detent (+1 clockwise,
-1 counter-clockwise) and each press and release; start it with the shaft
at rest, since the resting levels define the detents. A press and a
release are changes, so a switch already held at the start shows nothing
until it is released. `--steps 2` or `1`
suits encoders with two detents per quadrature cycle or none. Power the
module from 3.3 V: its pull-ups go to its supply pin.

`dht-read --model dht11 --line 25` reads a DHT11 every 2 s (`dht22` for a
DHT22 or AM2302); the model must be named, since the two answer alike. The
driver decodes from falling-edge timestamps alone, so its accuracy is the
transport's: a failed read prints the frame it saw (edge count, delay to
the first edge, the shortest and longest bit periods), and the tool ends
with a tally of good and failed reads. Power the module from 3.3 V for the
same reason as the encoder; the DHT11 V1.3 manual allows 3.3 to 5.5 V,
earlier DHT11 manuals 3.5 to 5.5 V.

## Checks

```sh
cargo test
cargo clippy --all-targets -- -D warnings
for t in x86_64-unknown-linux-gnu i686-unknown-linux-gnu aarch64-unknown-linux-gnu \
         armv7-unknown-linux-gnueabihf riscv64gc-unknown-none-elf thumbv7em-none-eabihf; do
    cargo build --release -p sensor-core --target "$t"
done
```

Record sizes, offsets and alignment are compile-time assertions, so the
cross-target builds are the layout test. The records need their explicit
8-byte alignment: without it, i686 aligns the 64-bit timestamp to 4 and the
assertions fail.
