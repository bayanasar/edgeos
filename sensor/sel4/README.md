# sensor/sel4

The sensor stack on seL4: a timer, an I2C controller driver, one or two
sensor drivers and a consumer, each in a Microkit protection domain of its
own, for the Advantech RSB-3720 (NXP i.MX 8M Plus).

Status: interrupt-driven, with a timer domain for deadlines and for the BMP280's conversions; passes in QEMU's imx8mp-evk (`qemu.sh`). It sampled a BMP280 on the board before `i2c_imx` took transfers by submit, signal and collect; since then it has run in QEMU only, with one client and with two · Updated: 2026-12-22

There are two images. `rsb3720.system` has one sensor, the BMP280, and makes
`sensor.img`. `two-sensors.system` adds a PCF8591 on the same bus and makes
`two-sensors.img`.

## The domains

| Domain | Priority | Holds | Calls |
|---|---|---|---|
| `timer` | 254 | GPT1's register page at `0x302d0000`, uncached, and its interrupt (SPI 55) | nothing |
| `i2c_imx` | 253 | I2C4's register page at `0x30a50000`, uncached, and its interrupt (SPI 38) | `timer`, to set and cancel a deadline |
| `matrix`, in `two-sensors.system` | 252 | no device | `timer`, to set the time of the next frame |
| `bmp280` | 200 | no device | `i2c_imx`, twice per transfer, and once for its counts; `timer`, to set the end of each sleep |
| `pcf8591`, in `two-sensors.system` | 200 | no device | `i2c_imx`, twice per transfer; `timer`, to set the end of each sleep; `matrix`, once per sample |
| `consumer` | 100 | nothing | `bmp280`, once per sample, and once for the counts of `bmp280` and `i2c_imx` |
| `frames`, in `two-sensors.system` | 100 | nothing | `matrix`, once per frame; `timer`, to notice that frames have stopped |

- `timer` runs `sensor-imx-gpt`. A client asks for a signal at a deadline on
  the shared counter clock. `i2c_imx` has the first of GPT1's three compares
  to itself, because the end of every transfer rests on it. The others share
  the second, with a deadline each (`sensor-deadlines`): the compare is kept
  at the earliest, and a client is signalled once the clock says that its
  deadline has passed, so if the compare matches a little early the domain
  sets it again and the client never sees it. The domain never blocks in a
  call, so it can serve them all. It measures the timer's
  rate against the counter at start, spinning for 16 ms, with each counter
  read timed from both sides so the read's own time does not skew the rate.
  A count read straight after the timer's register writes comes back late,
  so one is read and dropped before the timed reads.
- `i2c_imx` runs `sensor-imx-i2c` on the mapped page, with an
  interrupt-driven waiter. It cannot reach pin multiplexing, clocks or any
  other device. A client submits a transfer, is signalled when it has ended,
  and collects the status and the bytes. Each client has one slot in the
  domain's queue (`sensor-i2c-queue`), found by the channel its call arrived
  on, and transfers run one at a time, round robin between the clients that
  wait. Each client can reach one address, that of its own device, and any
  other is refused: on a shared bus a faulty driver could otherwise change
  another sensor's settings. The domain never waits inside a call: it answers
  each one before it receives the next, so one reply object is enough however
  many clients it has.
- While a byte is on the bus `i2c_imx` blocks until the controller
  interrupts, the timer signals the deadline or a client calls, and it
  answers the call before it goes back to waiting; lower priorities run in
  the meantime. What still spins, per transfer: 50 us after enabling the
  controller, and at most three waits for the bus to turn busy or idle
  (after the start, after a repeated start, and for the stop), each at most
  1 ms and normally about one bit time. So a transfer keeps lower
  priorities waiting about 3 ms at worst and normally some tens of
  microseconds, where the polled version could keep them waiting the whole
  transfer. A transfer holds the bus for at most 10 ms, whatever deadline
  the client asks for: about twice the longest transfer allowed, 50 bytes or
  4.5 ms, and well under the 50 ms the sensor drivers give theirs, so a
  client whose transfers hang does not make another's time out. If the timer
  does not count, the domain polls instead, and that 10 ms is how long lower
  priorities and calls may wait.
- `i2c_imx` counts how its waits end: woken by the controller's interrupt
  (`irq`), ended at the deadline (`expired`), or returned to poll because
  the timer could not help (`polled`). Apart from those it counts the
  timer's signals that the counter clock overrules (`early`): a signal that
  comes while the deadline is still ahead, a little early or left from a
  deadline already cancelled, after which the wait asks again. It also
  counts the calls it answered during such waits (`answered`). A byte
  already complete when the driver first looks is not waited for and not
  counted, so `irq` above 0 is what shows the interrupt path was taken.
- `i2c_imx` and `bmp280` now depend on `timer` to end every wait and every
  sleep: if GPT1 stopped counting after its rate was measured, or its
  interrupt were lost, a wait or a sleep would never end, with no fault and
  nothing logged, and the domains below would stay blocked in their calls.
  The polled version always ended in a timeout.
- `i2c_imx` runs an event loop of its own instead of Microkit's, which sends
  an answer only together with its next receive and so could not answer a
  submit and then start the transfer. The loop uses `sel4-microkit`'s `ipc`
  module, which is public but not documented: check it when moving to
  another revision of rust-sel4.
- `bmp280` does its work inside the call it is serving. There it cannot
  return to Microkit's event loop, so it blocks with `seL4_Wait` on its own
  endpoint (`wait_input` in `common`), which keeps the reply owed to the
  caller and still receives the domain's notifications. That is sound only
  with one client, blocked in the call being served: a second client
  calling in would find no reply object.
- `bmp280` runs `sensor-bmp280` unchanged, over an `I2c` that submits to
  `i2c_imx` and collects. The bytes are copied both ways in message registers
  (`sensor-wire`): at most 16 written and 32 read per transfer. Its
  sleeps, 2 ms after a reset, 5.5 ms for each conversion and 1 ms between
  status polls, block: each asks `timer` for a signal at its end and waits
  for it, so lower priorities run in the meantime. It counts how they end:
  woken by the timer's signal at the end (`timer`), signals the counter
  clock overrules (`early`, after which it asks again), and sleeps spun to
  the end because the timer could not help (`spun`).
- `pcf8591` runs `sensor-pcf8591` unchanged over the same `I2c`. It serves
  no one: 60 ms before each frame it wakes on the timer, takes a sample and
  pushes it to `matrix` (`driver::run` in `common`), so it may block on its
  signals without owing anyone an answer. After 25 samples it prints once how
  its sleeps ended.
- `matrix` runs `sensor-matrix`. Each driver has a slot, found by the channel
  its push arrived on, and every field of the sample is checked. Every 100 ms
  the domain closes a frame from the newest sample in each slot, signals
  `frames` and hands the frame out when asked. It calls no driver and never
  waits inside a call, so a driver that stops makes its own slot stale, then
  missing, and changes nothing else. `bmp280` does not push yet, and nothing
  fills the third slot, so both are missing in every frame.
- `frames` fetches each frame when it is signalled. After every 25 it prints a
  line for each slot, with one letter a frame (`F` fresh, `S` stale, `-`
  missing, `R` refused), the lowest and highest age of the samples and the
  lowest and highest raw value of each channel, and then
  `FRAMES_RESULT: frames=... gaps=... malformed=...`. If no frame comes for
  5 periods it says so.
- Each driver may run for at most 100 us in any 1000 us (`budget` and
  `period` in the system files). A driver that never blocks would otherwise
  keep every domain below it from running. The servers' time on a driver's
  calls is their own and is not charged to it, so a flood of calls takes more
  than the driver's budget; how much more is not measured yet.
- `consumer` asks for 5 samples, 100 ms apart, and prints each with how
  long it took. It spins between them: at the lowest priority it keeps no
  one else waiting. Then it asks `bmp280` for the counts. `bmp280` prints its
  own as `BMP280_SLEEPS: timer=... early=... spun=...`, fetches those of
  `i2c_imx` and prints them as
  `I2C_WAITS: transfers=... irq=... expired=... early=... polled=... answered=...`.
  `consumer` then prints a summary:
  `SENSOR_RESULT: samples=... nak=... timeout=... other=... of 5`.
  The counts wait until the end because a line at 115200 baud takes
  milliseconds to print, which would swamp the timing of a transfer. For the
  same reason `i2c_imx` hands its counts out and never prints in a call: every
  client would wait for the line.

A sample is 128 bytes, 16 message words, and is copied, not lent: for
buffers this small a copy costs less than granting and revoking a frame.

## Build

```sh
bash build.sh sdk /tmp/sensor-work     # Microkit SDK with an rsb3720 board
bash build.sh image /tmp/sensor-work   # sensor.img and two-sensors.img in /tmp/sensor-work/out
```

The SDK step clones Microkit 2.3.0 and seL4 16.0.0, applies
`microkit-rsb3720.patch` and builds in the pinned seL4 build image
(`../../kernel_architecture/sel4/pins.sh`). The patch adds an `rsb3720`
board: the `imx8mp-evk` kernel platform with the RSB-3720 overlay
(`kernel_architecture/sel4/boards/rsb3720.dts`: the firmware's memory
reservations and the UART3 console), user access to the generic timer's
virtual counter, and the loader's console on UART3 instead of the EVK's
UART2. Rust is rust-sel4 at the revision in `Cargo.toml`, built with the
nightly in `rust-toolchain.toml`; both steps install it into the work
directory, not on the host.

The portable crates build and test on stable from `..`:
`cargo test -p sensor-imx-i2c -p sensor-i2c-queue -p sensor-imx-gpt -p sensor-deadlines -p sensor-matrix -p sensor-wire`.
The controller driver is tested against a register model of the controller
with the fake bus's devices behind it, including the BMP280 driver end to
end, polled and interrupt-driven; the queue in every order of 8 steps that 3
clients can take; the timer driver against a register model of the timer; the
deadlines in every order of 5 steps that 3 clients can take; the frames at
the edges of their rule and in every order of 6 steps.

## Run in QEMU

```sh
bash qemu.sh /tmp/sensor-work          # after build.sh image
```

Runs both images on QEMU's `imx8mp-evk`: `sensor.img` with I2C4 empty and
with a BMP280's registers on it, `two-sensors.img` with both sensors and
with the PCF8591 missing. It checks the summaries and values the domains
print, what 25 frames in a row held, and the counts of the controller
domain's waits and the drivers' sleeps. `qemu.sh` says where QEMU's machine differs from the board: it needs
a stub in place of the secure firmware's interrupt setup, its I2C controller
completes bytes at once and does not flag a refused address, and its timer
runs at a different rate. So QEMU checks the domains, the calls between
them, the copy of every byte, two clients sharing the bus, calls answered
while a transfer waits, the timer domain's timeouts and the drivers' sleeps
on the timer.

For what needs a transfer to last, `build.sh image` also makes images for QEMU
alone, in `out/qemu-only`. Their `i2c_imx` has the feature `byte-time`: it
does not look at a byte's completion until 90 us have passed, and then lets
the controller's interrupt, still raised, wake it as on the board. A fifth run
puts both sensors on such an image. A sixth has `flood` in the PCF8591
driver's place, with that driver's channels, priority and budget: a client
that always has a hanging transfer waiting or on the bus, and calls both
servers as fast as its budget allows, with requests good and bad.

## Run on the RSB-3720

The board's U-Boot leaves I2C4 clocked from the 24 MHz oscillator, but its
pads (ECSPI2_MISO and ECSPI2_SS0) muxed as GPIO. Mux them to I2C4, with the
values the board's own Linux device tree uses, then load the image at the
loader's link address and start it:

```
u-boot=> fatload mmc 1:1 0x41000000 sensor.img
u-boot=> mw.l 0x303301f8 0x12; mw.l 0x303301fc 0x12     # ALT2: I2C4_SCL, I2C4_SDA; SION
u-boot=> mw.l 0x30330458 0x1c3; mw.l 0x3033045c 0x1c3   # pad control
u-boot=> mw.l 0x303305bc 4; mw.l 0x303305c0 4           # I2C4 input select
u-boot=> go 0x41000000
```

The timer domain also needs GPT1 clocked, and U-Boot leaves it so: on the
board, before `go`, its root clock and gate read as below (offsets from
Linux's `clk-imx8mp.c`). If either reads otherwise, the `mw.l` line sets
them, with the root on the 24 MHz oscillator:

```
u-boot=> md.l 0x3038b580 1      # GPT1 root: 0x10000000, enabled, 24 MHz oscillator
u-boot=> md.l 0x30384100 1      # GPT1 gate: 0x00000003, on
u-boot=> mw.l 0x3038b580 0x10000000; mw.l 0x30384100 3
```

I2C4 reaches header UIO2: pin 16 SDA, 18 SCL, 19 3.3 V, 20 GND (RSB-3720
user manual, ed. 1, section 2.4.2.20).

## Result on the board, rate measured over 16 ms (2026-11-20)

This change's image (SHA-256 `7103c2bb...`) ran twice with the BMP280 on
the bus. The timer domain measures GPT1 at 3000000 Hz in both, and each
run returns 5 samples and ends with
`BMP280_SLEEPS: timer=6 early=0 spun=0` and
`I2C_WAITS: transfers=20 irq=121 expired=0 early=0 polled=0`.

Before it, the first count read after `start` came back late. In the three
runs that recorded the clock readings around it, they were 1.75 to 1.9 us
apart instead of 0.375 us, the count was sampled 0.65 to 0.96 us after their
midpoint, and the rate measured 0.065 % to 0.096 % low over 1 ms. Three
runs of an image that did not record those readings measured 0.065 % to
0.17 % low with the same calibration code. 0.17 % over 1 ms needs an
offset of 1.7 us, longer than any recorded, so its cause is not known.
With the counter running and no register written just before, the rate
measured exactly 3000000 Hz over 1, 4 and 16 ms: GPT1 counts 3 MHz, 3/8 of
the generic counter's 8 MHz, as the clock tree makes it.

A test build of this change that adds one 50 ms sleep through the timer to
the BMP280 domain's first request ran three times (`5186fea2...`). GPT1
measured 2999937, 3000000 and 3000000 Hz, within 63 Hz of 3 MHz, about a
tick (62.5 Hz over 16 ms), and each time the sleep was signalled 8.0 to
9.5 us after its end, never early. On the rate measured over 1 ms before
this change, the same sleep was signalled 23 to 38.5 us early.

## Result on the board with a BMP280 (2026-11-08)

A BMP280 module on UIO2: VCC to pin 19, GND to pin 20, SDI to pin 16 (SDA),
SCK to pin 18 (SCL), CS to 3.3 V, which selects I2C, and SDO to ground,
which sets address 0x76. From the board's Linux, `i2cdetect -y 3` finds it
at 0x76, and its chip ID register, 0xD0, reads 0x58.

The image built from the parent of this change (SHA-256 `a0e8848c...`)
ran twice, and this change's image (`004170e6...`) three times. In every
run all 5 requests return a sample, 101711 to 101737 Pa and 23.64 to
23.80 C. The first request takes 13.7 ms, the driver's initialisation
included; the others 7.31 to 7.32 ms, 5.5 ms of it the conversion. Every
run ends with `irq=121` and every other count 0: the 20 transfers put
121 bytes on the bus (41 to initialise, 16 per sample), and the
controller's interrupt woke the driver for each one.

GPT1 measures 2994876 Hz in both runs of the parent and 2997873 to
2998061 Hz in this change's, now that each counter read is timed from both
sides: 0.17 % below 3 MHz, and then 0.06 to 0.07 %. With this change every
run ends with `BMP280_SLEEPS: timer=6 early=0 spun=0`: the 2 ms start-up
after the reset and the 5 conversions each blocked until the timer's
signal on its second compare, with no early signal and no sleep spun. The
requests take as long as before; what changes is that the processor is
free while the BMP280 domain waits.

## Result in QEMU with frames (2026-12-22)

With both sensors on the bus, each of 25 frames in a row holds a fresh sample
of the PCF8591, 60 ms old, with the codes the model holds, and no frame is
left out. With bytes that take 90 us the samples are 57.5 ms old. With the
PCF8591 missing its slot is missing in each of the 25 frames, and the BMP280's
5 samples still arrive.

## Result in QEMU with two clients of the bus, before `matrix` (2026-12-22)

With both sensors on the bus, the BMP280's 5 samples and the PCF8591's 30
all arrive, with the values each model holds: `transfers=140`, 20 of the
BMP280 and 4 for each sample of the PCF8591. QEMU completes each byte at
once, so none of these transfers waits.

With the PCF8591 missing, its first transfer of each sample hangs until the
domain ends it after 10 ms, 30 times, and the BMP280's 5 samples still
arrive: `transfers=50 irq=0 expired=30 early=0 polled=0 answered=7`. The 7
calls came while a transfer of the other client was waiting.

With bytes that take 90 us, both sensors again give all their samples:
`transfers=140 irq=721 expired=0`. 721 is the number of bytes on the bus,
so the controller's interrupt ended the wait for each. 16 calls came during a
transfer of the other client and were answered then.

With `flood` in place of the PCF8591 driver, the BMP280's 5 samples still
arrive, with the right values. After the first, each takes about 13 ms, where
it takes at most 8 ms beside the PCF8591 driver, because its transfers wait
for ones that hang for 10 ms. In its first 250 ms `flood` makes 5208 calls and
submits 24 such transfers, and every call gets the answer it should.

## Result in QEMU, with the BMP280 domain's sleeps on the timer (2026-11-08)

Three runs of the same image. The timer domain measures GPT1 at 15953611
to 15975230 Hz; before each counter read was timed from both sides it read
15.5 to 15.7 MHz. With I2C4 empty, each of the 5 requests again ends in a
timeout (`0x101`) after about 50 ms (50.4 to 51.2 ms in the last run), and
each run ends with
`BMP280_SLEEPS: timer=0 early=0 spun=0` and
`I2C_WAITS: transfers=5 irq=0 expired=5 early=0 polled=0`. With the rate
measured as before, the same bus showed `expired=5 early=5`: the timer's
signal came early once in every 50 ms wait, and the wait asked again.

With a BMP280's registers on the bus, all 5 samples arrive with the same
values as before (in the last run, the first request after 13 ms and the
others after 6.7 to 7.0 ms), and each run ends with
`BMP280_SLEEPS: timer=6 early=0 spun=0` and
`I2C_WAITS: transfers=20 irq=0 expired=0 early=0 polled=0`: the 2 ms
start-up and the 5 conversions of 5.5 ms each slept until the timer's
signal on its second compare.

## Result in QEMU (2026-10-22)

With I2C4 empty, each of the 5 requests ends in a timeout (`0x101`) after
50 to 51 ms, the BMP280 driver's deadline, signalled by the timer domain.
With a BMP280's registers on the bus, all 5 samples arrive with the values
the host tests compute from the same registers: 100526.390 Pa and
31.06 C.

## Result on the board with no sensor connected (2026-10-22)

Three runs of the same image. In each, the timer domain measures GPT1 at
2993877 to 2994876 Hz, the 24 MHz oscillator divided by 8, and each of the
5 requests fails with a NAK (`0x102`) after 175 to 189 us, as with the
polled version below (171 to 184 us). Each run ends with
`I2C_WAITS: transfers=5 irq=5 timer=0 polled=0`: every transfer waited for
its address byte and was woken by the controller's interrupt, which the
chip raises for a refused address. No wait was ended by the timer or fell
back to polling. So on the board the controller domain blocks on its own
interrupt, which QEMU never makes it do.

## Result on the board with no sensor connected (polled version, 2026-10-21)

The loader, the kernel and all three domains start. Each of the 5 requests
fails with a NAK (`0x102`, a bus error) after 171 to 184 us: about one
address byte at 100 kHz plus the controller's 50 us settling time. That
shows the controller's sequence and the calls between domains working on
the chip. It does not show the pads: an empty bus reads as a NAK whether or
not they are muxed. A sensor on the bus will.

## Not yet covered

- `i2c_imx` with submit, signal and collect on the board, and with it two
  clients of the controller and all three of the timer's. The results on the
  board above are from before that change.
- A transfer ended by the timer's deadline on the board; QEMU covers it.
- Pins and clocks set by a component of the system rather than the boot
  loader.
- Both of the timer's clients waiting at once on the board: the BMP280
  domain sleeps only between transfers, so here they never overlap. The
  timer driver's host tests cover two compares armed together.
- A release build of the kernel and domains.
