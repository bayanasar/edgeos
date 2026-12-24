# sensor/sel4

The sensor stack on seL4: a timer, an I2C controller driver, one to three
sensor drivers, a domain that makes time-aligned frames of their samples and a
consumer of the frames, each in a Microkit protection domain of its own, for
the Advantech RSB-3720 (NXP i.MX 8M Plus).

Status: a frame every 100 ms from one to three sensors; passes in QEMU's imx8mp-evk (`qemu.sh`) and on the board, there also with a domain that goes wrong · Updated: 2026-12-22

There are three images. `rsb3720.system` has one sensor, the BMP280, and makes
`sensor.img`. `two-sensors.system` adds a PCF8591 on the same bus and makes
`two-sensors.img`. `three-sensors.system` adds the chip's own thermal sensor and
makes `three-sensors.img`.

## The domains

| Domain | Priority | Holds | Calls |
|---|---|---|---|
| `timer` | 254 | GPT1's register page at `0x302d0000`, uncached, and its interrupt (SPI 55) | nothing |
| `i2c_imx` | 253 | I2C4's register page at `0x30a50000`, uncached, and its interrupt (SPI 38) | `timer`, to set and cancel a deadline |
| `framer` | 252 | no device | `timer`, to set the time of the next frame |
| `bmp280` | 200 | no device | `i2c_imx`, twice per transfer, and once for its counts; `timer`, to set the end of each sleep; `framer`, once per sample |
| `pcf8591`, not in `rsb3720.system` | 200 | no device | as `bmp280` |
| `tmu`, in `three-sensors.system` | 200 | the thermal unit's register page at `0x30260000`, uncached | `timer`, to set the end of each sleep; `framer`, once per sample |
| `consumer` | 100 | no device | `framer`, once per frame; `timer`, to notice that frames have stopped |

The first three are servers: each answers a call at once from its own state and
never waits inside one. The others are clients only and serve no one, so they
may block for as long as their sensor or the next frame takes.

- `timer` runs `sensor-imx-gpt`. A client asks for a signal at a deadline on
  the shared counter clock. `i2c_imx` has the first of GPT1's three compares
  to itself, because the end of every transfer rests on it. The others share
  the second, with a deadline each (`sensor-deadlines`): the compare is kept
  at the earliest, and a client is signalled once the clock says that its
  deadline has passed, so if the compare matches a little early the domain
  sets it again and the client never sees it. The domain never blocks in a
  call, so it can serve them all. It measures the timer's rate against the
  counter at start, spinning for 16 ms, with each counter read timed from both
  sides so the read's own time does not skew the rate. A count read straight
  after the timer's register writes comes back late, so one is read and
  dropped before the timed reads.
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
  the meantime. What still spins, per transfer: at most three waits for the
  bus to turn busy or idle (after the start, after a repeated start, and for
  the stop), each at most 1 ms and normally about one bit time. The
  controller also takes 50 us to settle once it is enabled, which happens
  before the first transfer and again after one that failed for another
  reason than a chip that refused. So a transfer keeps lower
  priorities waiting about 3 ms at worst and normally some tens of
  microseconds, where the polled version could keep them waiting the whole
  transfer. A transfer holds the bus for at most 10 ms: about twice the
  longest transfer allowed, 50 bytes or 4.5 ms, and well under the 50 ms the
  sensor drivers give theirs, so a client whose transfers hang does not make
  another's time out. The client's own deadline only says until when its
  transfer may start. While it could also cut one off, a driver on the board
  that chose deadlines within its transfers left its chip holding the data
  line low, and no transfer of either sensor's succeeded again. If the timer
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
- Every domain but `timer` depends on it to end a wait: if GPT1 stopped
  counting after its rate was measured, or its interrupt were lost, a transfer
  that hangs, a driver's sleep and the wait for the next frame would never
  end. `consumer` would print nothing more either, because the signal that
  tells it so comes from `timer` too.
- `i2c_imx` runs an event loop of its own instead of Microkit's, which sends
  an answer only together with its next receive and so could not answer a
  submit and then start the transfer. The loop uses `sel4-microkit`'s `ipc`
  module, which is public but not documented: check it when moving to
  another revision of rust-sel4.
- `bmp280` and `pcf8591` run `sensor-bmp280` and `sensor-pcf8591` unchanged,
  over an `I2c` that submits to `i2c_imx` and collects. The bytes are copied
  both ways in message registers (`sensor-wire`): at most 16 written and 32
  read per transfer. 60 ms before each frame a driver wakes on the timer,
  takes a sample and pushes it to `framer` (`driver::run` in `common`). If the
  sample fails it says so once, pushes nothing and tries again for the next
  frame. The sleeps inside a driver, for the BMP280 2 ms after a reset, 5.5 ms
  for each conversion and 1 ms between status polls, block as well: each asks
  `timer` for a signal at its end and waits for it, so lower priorities run in
  the meantime. Each driver counts how its sleeps end: woken by the timer's
  signal at the end (`timer`), signals the counter clock overrules (`early`,
  after which it asks again), and sleeps spun to the end because the timer
  could not help (`spun`). It prints them once, after 41, 44 or 47 samples, as
  `bmp280: samples=... refused=... timer=... early=... spun=...`, and after 50
  `bmp280` prints the counts of `i2c_imx` as
  `I2C_WAITS: transfers=... irq=... expired=... early=... polled=... answered=...`.
  A line at 115200 baud takes milliseconds to print, and under a budget of 40 us
  in 1000 about 2 ms a character. So the lines are few and short, and come
  between the first and the second report of `consumer`, one at a time: two
  domains that print at once mix their lines. For the same reason `i2c_imx`
  hands its counts out and never prints in a call: every client would wait for
  the line.
- `tmu` runs `sensor-imx-tmu` on the mapped page, with the same loop. It has
  no clock and no fuses, so the boot loader must leave the unit clocked and
  calibrated. It prints at start whether it is calibrated, and each sample has
  a flag if not. How old a reading is, is not known: Linux's driver does not
  say how often the unit converts.
- The drivers and `consumer` wait with `seL4_Wait` on their own endpoint
  (`wait_input` in `common`), because they have no Microkit event loop to
  return to. That is sound because no channel lets another domain call them.
- `framer` runs `sensor-framer`. Each driver has a slot, found by the channel
  its push arrived on, and every field of the sample is checked. Every 100 ms
  the domain closes a frame from the newest sample in each slot, signals
  `consumer` and hands the frame out when asked. It calls no driver and never
  waits inside a call, so a driver that stops makes its own slot stale, then
  missing, and changes nothing else. There are always three slots, and one
  whose driver is not in the system file is always missing.
- `consumer` fetches each frame when it is signalled. After every 25 it prints
  a line for each slot, with one character a frame (`F` fresh, `S` stale, `-`
  missing, a digit refused, the last reason: 1 length, 2 sensor, 3 shape, 4
  time still to come, 5 order; `.` for no frame), the lowest and highest age
  of the samples and the lowest and highest value of each channel, and then
  `FRAMES_RESULT: frames=... gaps=... malformed=... late=... us`. A gap is a
  frame that was not closed or not fetched, and `late` is the longest time
  from a frame's own time until it was here. If no frame comes for 5 periods
  it prints what it has and says so. Printing takes it several periods on the
  board, and frames that close meanwhile count neither as gaps nor as late. It
  calls no other domain, because a call to one that has stopped never returns:
  with a channel to `i2c_imx` it stopped with it.
- Every domain has a budget in each period of 1000 us (`budget` and `period` in
  the system files). See below.

A sample is 128 bytes, 16 message words, and a frame of three slots 53 words.
Both are copied, not lent: for buffers this small a copy costs less than
granting and revoking a page.

### Budgets

One domain that never blocks would otherwise keep every domain below it from
running. A server's time on a call is its own and not charged to the domain
that calls, so a server's budget has to cover its own work and, on top, what a
client can make it do. The rule is in `common/src/budget.rs`, and the build
fails if a system file breaks it:

- all budgets together fit the period, so each domain gets its own whatever
  the others do;
- each server's budget covers its own work at the busiest, one client that
  does nothing but call it, and the 20 us that the kernel wants to see left of
  a budget before it carries out a system call. For the same reason a client
  with 40 us can call for 20 of them.

| Domain | Own work | Empty caches | One client's flood | Reserve | Sum | Budget |
|---|---|---|---|---|---|---|
| `timer` | 7 calls for transfers, 5 deadlines set and come: 57.5 | 29 | 14 deadlines close ahead: 168 | 20 | 275 | 280 |
| `i2c_imx` | in the flood | 44 | transfers that the chip refuses, one after the other: 326, and 6 calls: 24 | 20 | 414 | 420 |
| `framer` | a frame, 3 pushes and a fetch: 23 | 31 | 13 calls: 32.5 | 20 | 107 | 110 |
| the three drivers and `consumer` | | | | | | 40 each |
| together | | | | | | 970 of 1000 |

The costs were measured on the board at 1.2 GHz (see "What calls cost")
and are constants in `budget.rs`: of what a call costs a client the least,
rounded down, of what a flood of them costs a server on average, rounded up. A
single call can cost a server more (the last column there). Three things in
the table are not plain sums of calls:

- A call to a server that finds its code and data in no cache takes about 20 us
  instead of 2, and the next is fast again. That is counted once a period, not
  for each call: another domain would have to empty the caches between two calls
  of a client, and that takes far longer than the client's budget lasts. This
  holds for one core. A domain on another could empty the shared cache while a
  server runs.
- The worst a client can do to `timer` is to set a deadline about 3 us ahead. It
  comes before the client runs again, so each call costs the server an
  interrupt and a signal as well, 12 us, and the client no more than any other.
- The worst a client can do to `i2c_imx` is to keep the bus busy with transfers
  that its chip refuses. Such a one ends after 1 byte, so it costs the server
  the most for its time: 41 us in 126. Each takes 2 of the 20 calls that the
  client can make, and the 6 that are left cost 4 us each. With the others'
  transfers on the bus and all its calls to spend, a client makes the server
  work for less, 235 us. The BMP280 cannot be made to refuse by resetting it (see
  below), but a sensor that is missing refuses every time, whatever its driver
  does.

A budget that runs out has a price. Microkit 2.3.0 asks the kernel for no more
than the two refills every budget has, so a domain that blocks often gets most
of its budget back at once, a period after it began to use it, and pauses until
then: a server for up to 890 us, a client for up to 960 us. A sample takes up
to 5 ms longer for it in QEMU.

### What calls cost

```sh
bash build.sh meter /tmp/sensor-work   # after build.sh image
```

builds images that measure on the board, in `/tmp/sensor-work/out/meter`. They
run as the others do, end with a line `..._RESULT: done`, and none is for
anything else:

- `costs.img` (`meter.system`, `meter/src/costs.rs`): one domain calls the three
  servers in every way and times each call, warm and after 2 MiB of other memory
  and 64 KiB of other code have gone through the caches. Built with the feature
  `meter`, a server writes the time into a shared page when it is done, just
  before it waits again. That parts the server's time from the client's as the
  kernel does, which charges the time up to a system call's entry to the domain
  that makes it and the rest to the next. An interrupt is seen as a gap in the
  domain's readings of the clock.
- `load.img` (`load.system`, `meter/src/hammer.rs`, `meter/src/observer.rs`):
  the servers as they ship, but with budgets that never run out and an address
  without a chip in place of the PCF8591's, a client with a client's budget that
  costs them as much as it can in one way after the other, and below them a
  domain that adds up how much of each 1000 us the others ran.
- `lateness.img` and `lateness-two.img`: `three-sensors.system` and `two-sensors.system`
  with a `consumer` that measures how late each of 1000 frames gets to it.

On the board on 2026-12-22, with the processor at 1200 MHz, in microseconds. The
clock is the generic counter at 8 MHz, so a reading is off by up to 0.125.

| | samples | least | median | 99 % | most |
|---|---|---|---|---|---|
| a deadline set, `timer` | 4000 | 2.1 | 2.3 | 4.5 | 4.9 |
| its client | 4000 | 1.6 | 1.8 | 1.9 | 2.1 |
| a call of 120 words refused, `timer` | 4000 | 2.1 | 2.3 | 4.6 | 5.0 |
| its client | 4000 | 1.6 | 1.8 | 1.8 | 3.9 |
| a push, `framer` | 4000 | 2.1 | 2.3 | 2.3 | 8.9 |
| its client | 4000 | 1.6 | 1.8 | 1.9 | 2.9 |
| a call of 120 words refused, `i2c_imx` | 4000 | 3.3 | 3.5 | 5.8 | 6.1 |
| its client | 4000 | 1.1 | 1.1 | 1.3 | 1.4 |
| the first call after a cold cache, `timer` | 300 | 14.1 | 18.9 | 21.1 | 21.4 |
| the second | 300 | 2.4 | 2.6 | 4.8 | 4.8 |
| an interrupt of `timer`, up to the signal | 2000 | 5.0 | 5.3 | 5.4 | 10.3 |
| the same after a cold cache | 300 | 8.4 | 9.3 | 11.9 | 12.0 |
| a frame closes, `timer` and `framer` | 60 | 12.5 | 12.6 | 19.4 | 22.9 |
| the same after a cold cache | 60 | 35.8 | 39.9 | 43.6 | 44.1 |
| a transfer that ends after 1 byte, refused, `i2c_imx` and `timer` | 300 | 37.9 | 38.4 | 40.9 | 41.8 |
| how long it takes | 300 | 126.8 | 127.1 | 129.5 | 130.1 |
| a transfer of 2 bytes, read | 300 | 43.9 | 44.5 | 46.8 | 59.8 |
| how long it takes | 300 | 223.5 | 224.1 | 224.6 | 235.0 |
| a transfer of 3 bytes, written | 300 | 46.6 | 47.5 | 48.0 | 51.0 |
| how long it takes | 300 | 317.5 | 317.9 | 318.3 | 318.5 |

And what a client with 40 us in 1000 costs in a period, its own part included,
over 700 periods of each kind, with the caches left alone and then with 2 MiB of
other memory read all the time:

| | median | 99 % | most | with other memory: most |
|---|---|---|---|---|
| deadlines of `timer` 1 s ahead | 45.7 | 47.8 | 64.8 | 83.1 |
| 2.75 to 3.25 us ahead | 144.8 | 165.7 | 168.0 | 171.7 |
| 6 us ahead | 115.1 | 116.1 | 130.6 | 139.1 |
| pushes to `framer` | 49.0 | 49.7 | 63.8 | 78.5 |
| refused calls to `i2c_imx` | 65.0 | 65.8 | 80.8 | 97.0 |
| transfers of 2 bytes | 131.1 | 230.3 | 231.3 | 261.8 |
| the same, with 1 to 5 refused calls during each | 135.3 | 220.3 | 221.2 | 219.6 |
| the same, with deadlines 10 to 240 us ahead | 126.8 | 217.1 | 235.2 | 277.3 |
| transfers that no chip answers | 158.6 | 227.2 | 228.5 | 260.6 |

Every period in which a frame closes has 12 to 43 us of that in it as well. The
client makes 9 to 13 calls in a period and starts 2 or 3 transfers.

After a soft reset the BMP280 answered the first transfer, at once, in each of
100 tries, and a register that the reset clears was clear.

## Build

```sh
bash build.sh sdk /tmp/sensor-work     # Microkit SDK with an rsb3720 board
bash build.sh image /tmp/sensor-work   # the three images in /tmp/sensor-work/out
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
`cargo test -p sensor-imx-i2c -p sensor-i2c-queue -p sensor-imx-gpt -p sensor-imx-tmu -p sensor-deadlines -p sensor-framer -p sensor-wire`.
The controller driver is tested against a register model of the controller
with the fake bus's devices behind it, including the BMP280 driver end to end,
polled and interrupt-driven; the queue in every order of 8 steps that 3
clients can take; the timer's and the thermal unit's drivers against register
models; the deadlines in every order of 5 steps that 3 clients can take; the
frames at the edges of their rule and in every order of 6 steps.

## Run in QEMU

```sh
bash qemu.sh /tmp/sensor-work          # after build.sh image
```

Runs the images on QEMU's `imx8mp-evk`: `sensor.img` with I2C4 empty and with
a BMP280's registers on it, `two-sensors.img` with both sensors and with the
PCF8591 missing, and `three-sensors.img` with both. It checks what 25 frames in a row
held, slot by slot, and the counts of the controller domain's waits and the
drivers' sleeps. `qemu.sh` says where QEMU's machine differs from the board:
it needs a stub in place of the secure firmware's interrupt setup, its I2C
controller completes bytes at once and does not flag a refused address, its
timer runs at a different rate, and it has no thermal unit. So QEMU checks the
domains, the calls between them, the copy of every byte, the frames, two
clients sharing the bus, calls answered while a transfer waits, the timer
domain's timeouts and the drivers' sleeps on the timer.

For what needs a transfer to last, `build.sh image` also makes images for QEMU
alone, in `out/qemu-only`. Their `i2c_imx` has the feature `byte-time`: it
does not look at a byte's completion until 90 us have passed, and then lets
the controller's interrupt, still raised, wake it as on the board. Their `tmu`
has the feature `stand-in`: it runs over registers of its own in place of the
unit. One run puts all three sensors on such an image. Another has `flood` in
the PCF8591 driver's place, with that driver's channels, priority and budget:
a client that always has a hanging transfer waiting or on the bus, and calls
all three servers as fast as its budget allows, with requests good and bad.

### With a domain that goes wrong

```sh
bash build.sh faults /tmp/sensor-work  # after build.sh image
bash qemu.sh /tmp/sensor-work faults
```

Each image of `qemu/faults.txt` is `three-sensors.system` with one domain, or several,
that work for a while and then go wrong. It is that domain's own program with
a fault put in (`fault.rs` in `common`, a feature that no other image is built
with), or, for a driver that lies, a program in its place. The others are as
in the images above, and so are the budgets and channels, so what contains the
fault is what would contain it in use. 25 frames then read:

| Image | What goes wrong | BMP280 | PCF8591 | Thermal unit |
|---|---|---|---|---|
| `bmp280-stops`, `bmp280-spins` | after 10 samples the driver crashes, or never blocks again | 10 fresh, 4 stale, 11 missing | fresh | fresh |
| `pcf8591-leaves` | the driver crashes with a transfer under way | fresh | 10 fresh, 4 stale, 11 missing | fresh |
| `tmu-stops`, `tmu-spins` | as for `bmp280` | fresh | fresh | 10 fresh, 4 stale, 11 missing |
| `bmp280-floods` | for 1 s after 10 samples it only calls every server it can | 9 fresh, 11 refused, 5 fresh | fresh | fresh |
| `pcf8591-floods` | as for `bmp280` | fresh | 9 fresh, 11 refused, 5 fresh | fresh |
| `tmu-floods` | as for `bmp280` | fresh | fresh | 9 fresh, 11 refused, 5 fresh |
| `bmp280-transfers` | for 1 s after 10 samples it only submits the shortest transfer, again and again | 10 fresh, 4 stale, 6 missing, 5 fresh | fresh | fresh |
| `bmp280-hasty` | the same, with deadlines at every point of a transfer | the same | fresh | fresh |
| `two-flood` | `pcf8591` and `tmu` at once | fresh | 9 fresh, 11 refused, 5 fresh | the same |
| `two-on-bus-flood` | `bmp280` and `pcf8591` at once | 9 fresh, 11 refused, 5 fresh | the same | fresh |
| `three-flood`, `all-flood` | all drivers at once, then with `consumer` | 9 fresh, 11 refused, 5 fresh | the same | the same |
| `consumer-floods` | as the drivers | fresh | fresh | fresh |
| `pcf8591-lies` | 9 of 10 samples are wrong in length, identity, form or time | fresh | 1 fresh, then 9 refused, each for its reason | fresh |
| `i2c-stops`, `i2c-spins` | the domain crashes, or never blocks again, with a byte on the bus | 7 fresh, 4 stale, 14 missing | the same | fresh |
| `i2c-stuck` | the bus never turns busy again, as if a chip held it | 9 fresh, 4 stale, 12 missing | 10 fresh, 4 stale, 11 missing | fresh |
| `i2c-line` | the controller's interrupt line stays up from some byte on | fresh | fresh | fresh |
| `framer-stops`, `framer-spins` | the domain crashes, or never blocks again, as the 10th frame closes | 9 fresh | 9 fresh | 9 fresh |
| `consumer-sleeps` | it fetches nothing for 1 s | fresh in all it fetched | fresh | fresh |

Without `framer` there are no more frames after the ninth, and `consumer` says
so 500 ms later. In `consumer-sleeps` the numbers show 10 that closed while it
slept: `framer` keeps only the newest. In every other image of the table no
frame is left out, and each reaches `consumer` within 0.2 ms of its time, but
for the two in which `consumer` floods too: 0.9 ms alone, 2.0 ms with all
three drivers.

In `i2c-stuck` each try ends in an error (`no sample: Bus(Timeout)`), so both
drivers go on trying. Were the wait for the bus without a limit, `i2c_imx`
would spin within its budget for ever and never answer them again.

When `consumer` crashes or never blocks again (`consumer-stops`,
`consumer-spins`), the drivers go on and their pushes are taken. When `timer`
does (`timer-stops`, `timer-spins`), nothing is printed any more: every wait in
the system ends by it.

The budgets promise that whatever any one client does, the others' slots stay
fresh. For two or more at once they promise only that each domain gets its own
budget: a server may then run out and pause, and samples come later. That did not
happen in QEMU, nor on the board with all four at once.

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

`tmu` needs the thermal unit clocked, and is presumed to hang the chip if it is
not. The board's U-Boot 2020.04 leaves it clocked, enabled and calibrated. Its
clock gate is at the address below (from Linux's `clk-imx8mp.c`), and bit 7 of
the second register says whether the calibration was loaded:

```
u-boot=> md.l 0x30384620 1      # thermal unit's gate: 0x00000003, on
u-boot=> md.l 0x3026003c 1      # TRIM, only if the gate is on: 0x00000080
```

`build.sh board-faults` makes `three-sensors.img` with a domain that goes wrong,
as for QEMU but without its two features `byte-time` and `stand-in`: the images of
`board-faults.txt`, in `out/board-faults`. `build.sh meter` makes the images
that measure (What calls cost), in `out/meter`.

## Result on the board with frames (2026-12-22)

These runs were made at `98ad19a`, before the framer and its image had their
names, so the logs and the paths of that commit say otherwise. On 2026-12-23
`three-sensors.img` ran again under its new name, 3 boots of 3 good. In one of
them, as in one earlier boot, the PCF8591 filled its slot from the third frame on
and not from the second.

`three-sensors.img`, 3 boots of 3 good. Each reported 7 times 25 frames: all
three slots fresh in every one but the first, which closes before the drivers'
first samples, and none left out. `consumer` had each frame at most 39 us after its
time. The bus counts are those of QEMU, `transfers=355 irq=1841 expired=0`: the
interrupt ended the wait for each byte. The BMP280 read 22.9 C in the room, and
the thermal unit 34 to 36 C where the board's Linux had read 34 to 35 before.
`two-sensors.img` and `sensor.img` ran once each, for 150 frames, with the same result
for the drivers in them.

Over 1000 frames, with a `consumer` that only measures (`build.sh meter`), a
frame was there 25.1 us after its time at the least, 25.6 in the median, 26.5 for
99 % and 28.5 at the most. Every slot was fresh in each.

### On the board with a domain that goes wrong

`build.sh board-faults`, one run each if nothing else is said. Of the first 25 frames, the first is missing
in both sensors' slots for the reason above, and is not counted here. The faults begin as in
QEMU, but a second of nothing but transfers makes 2500 of them.

| Image | BMP280 | PCF8591 | Thermal unit | Latest frame |
|---|---|---|---|---|
| `bmp280-floods` | 9 fresh, 11 refused, then fresh | fresh | fresh | 83 us |
| `tmu-deadlines` | fresh | fresh | 10 fresh, 4 stale, 6 missing, then fresh | 128 us |
| `bmp280-transfers` | 10 fresh, 4 stale, 6 missing, then fresh | fresh | fresh | 39 us |
| `bmp280-hasty` | the same | fresh | fresh | 43 us |
| `pcf8591-hasty` | fresh | 10 fresh, 4 stale, 6 missing, then fresh | fresh | 36 us |
| `pcf8591-nobody`, whose chip is absent | fresh | missing | fresh | 77 us |
| `bmp280-spins` | 10 fresh, 4 stale, 10 missing | fresh | fresh | 37 us |
| `pcf8591-lies` | fresh | 1 fresh, then 9 refused, each for its reason | fresh | 33 us |
| `consumer-floods` | fresh | fresh | fresh | 0.7 ms |
| `all-flood` | 9 fresh, 11 refused, then fresh | the same | the same | 1.1 ms |
| `i2c-spins` | 7 fresh, 4 stale, 13 missing | the same | fresh | 31 us |

No frame is left out in these, and no transfer of another driver ends early.

**A crash costs one frame on this build.** In `bmp280-stops`, `pcf8591-leaves` and
`i2c-stops` the slots go as in QEMU, but every slot is stale once, one frame is
left out and the next is 4 to 11 ms late, the same in 3 runs of each. Microkit's monitor runs at the highest
priority and prints 1366 characters about the domain that crashed, which takes
over 100 ms at 115200 baud. It prints only where the kernel does, so a release build
is presumed not to have this. In QEMU a character takes no time.

After `framer-stops` there are no more frames, and `consumer` says so. After
`timer-stops` nothing is printed any more. `timer-line` and `timer-stuck` keep the
timer's own interrupt line up: its interrupt then comes before every call and uses
up its budget, so there are only a few frames, seconds apart, or none. No other
domain can put a limit on that one.

`bmp280-hasty` found a fault that QEMU does not have. A deadline used to end a
transfer that was under way. Cut off while its chip drove the data line low, it
left the line low for good, and every later transfer of both sensors failed. Now a
deadline only says until when a transfer may start.

## Result in QEMU with frames (2026-12-22)

`qemu.sh` passes. In each run below no frame is left out of the 25, and the
slots of drivers that are not there are missing in all of them. Each run ends
with every sleep of the drivers ended by the timer, none early.

| Run | BMP280's slot | Age of its samples | PCF8591's slot | Age of its samples |
|---|---|---|---|---|
| nothing on the bus | missing in all | | not in this image | |
| BMP280 alone | fresh in all | 51 to 54 ms | not in this image | |
| both sensors | fresh in all | 51 to 54 ms | fresh in all | 59 ms |
| PCF8591 missing | fresh in all | 41 to 44 ms | missing in all | |
| all three, bytes that take 90 us | fresh in all | 39 to 51 ms | fresh in all | 55 to 56 ms |
| `flood` in place of the PCF8591 driver | missing in the first, then fresh in 24 | 28 to 46 ms | refused in all | |

Every sample in them has the values that the host tests compute from the same
registers. A sample starts 60 ms before its frame, so the age says how long it
took to get to the reading: beside the missing PCF8591 the BMP280 waits 10 ms
for a transfer that hangs. Beside `flood` each of its transfers does, and its
first sample, which has the sensor's start-up before it, misses its frame. The
thermal unit's slot is fresh in all frames of the last two runs, 60 ms old,
where stand-in registers fill it. In `three-sensors.img` itself, which QEMU gives no
thermal unit, `tmu` says once `no sample: NotReady` and the other two slots
are fresh in all. With bytes that take 90 us,
`transfers=355 irq=1841 expired=0`: 1841 is the number of bytes on the bus, so
the controller's interrupt ended the wait for each.

## Results on the board and in QEMU before there were frames

In the results from here on, `bmp280` answered requests from the `consumer` of
that time inside the call, 5 of them 100 ms apart, and printed
`BMP280_SLEEPS`; `SENSOR_RESULT` was the consumer's summary.

### On the board, rate measured over 16 ms (2026-11-20)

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

### On the board with a BMP280 (2026-11-08)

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

### In QEMU, with the BMP280 domain's sleeps on the timer (2026-11-08)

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

### In QEMU (2026-10-22)

With I2C4 empty, each of the 5 requests ends in a timeout (`0x101`) after
50 to 51 ms, the BMP280 driver's deadline, signalled by the timer domain.
With a BMP280's registers on the bus, all 5 samples arrive with the values
the host tests compute from the same registers: 100526.390 Pa and
31.06 C.

### On the board with no sensor connected (2026-10-22)

Three runs of the same image. In each, the timer domain measures GPT1 at
2993877 to 2994876 Hz, the 24 MHz oscillator divided by 8, and each of the
5 requests fails with a NAK (`0x102`) after 175 to 189 us, as with the
polled version below (171 to 184 us). Each run ends with
`I2C_WAITS: transfers=5 irq=5 timer=0 polled=0`: every transfer waited for
its address byte and was woken by the controller's interrupt, which the
chip raises for a refused address. No wait was ended by the timer or fell
back to polling. So on the board the controller domain blocks on its own
interrupt, which QEMU never makes it do.

### On the board with no sensor connected (polled version, 2026-10-21)

The loader, the kernel and all three domains start. Each of the 5 requests
fails with a NAK (`0x102`, a bus error) after 171 to 184 us: about one
address byte at 100 kHz plus the controller's 50 us settling time. That
shows the controller's sequence and the calls between domains working on
the chip. It does not show the pads: an empty bus reads as a NAK whether or
not they are muxed. A sensor on the bus will.

## Not yet covered

- On the board: a sensor pulled out while frames run, and a data line held
  low. Nothing here frees a bus that a chip holds; that takes clock pulses made
  by hand on the clock pad, which no domain holds.
- Pins and clocks set by a component of the system rather than the boot
  loader.
- A release build of the kernel and domains, and a crash on one.
