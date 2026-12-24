#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Run the images from build.sh image WORK on QEMU's imx8mp-evk, with nothing,
# one sensor or both on I2C4, and check the frames that the consumer prints.
#
#   qemu.sh WORK          the images of build.sh image
#   qemu.sh WORK faults   the images of build.sh faults, in each of which one
#                         domain goes wrong
#
# Environment: DOCKER_WORKSPACE as for build.sh, and QEMU_JOBS, how many
# machines run at once.
#
# Where QEMU's imx8mp-evk differs from the RSB-3720 in ways that matter:
# - Its GIC has no security extensions and nothing plays the secure
#   firmware, so every interrupt resets to group 0, which seL4 leaves alone
#   on this platform. qemu/gic-shim.S puts them in group 1 and enters the
#   loader.
# - Its I2C controller completes a byte as soon as it is written and sets
#   no flag when an address is refused. An empty bus therefore ends each
#   transfer in the timer domain's timeout, not a NAK, and with a device the
#   controller domain never has to block for an interrupt. The images in
#   out/qemu-only have a build of that domain in which each byte takes its
#   90 us (i2c-imx/src/byte_time.rs), so it blocks as it does on the board.
# - Its GPT runs the oscillator source at 16 MHz and ignores the oscillator
#   prescaler; the timer domain measures the rate in any case.
# - It has no thermal unit: the page reads 0, so no result is ever ready. The
#   images in out/qemu-only have a build of the unit's domain over registers
#   that stand in for it (tmu/src/stand_in.rs).
# - Its GPT gains up to one count each time a compare is written or enabled
#   (imx_gpt_compute_next_timeout restarts it from a rounded count). A compare
#   set before the controller domain sets a deadline for every byte matches
#   some microseconds early, and the timer domain sets it again.
# - Its time is counted in instructions, 2 ns each (-icount), so a busy host
#   cannot make a transfer miss its deadline and two runs of one image print
#   the same. It says nothing about how fast the board is. Each run lasts 7 s
#   of that time, until a watchdog resets the machine.
# The sensors are QEMU's at24c EEPROM. As the BMP280 it holds a module's
# registers, the same as in sensor-imx-i2c's tests: it answers the driver's
# register reads and ignores conversions. As the PCF8591 it holds the codes of
# sensor-pcf8591's tests one byte up, because the driver writes the input's
# number, reads two bytes and keeps the second.
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=../../kernel_architecture/sel4/pins.sh
source "$script_dir/../../kernel_architecture/sel4/pins.sh"

[[ $# -eq 1 || $# -eq 2 && $2 == faults ]] || { echo "usage: $0 WORK [faults]" >&2; exit 2; }
work=$(cd -- "$1" && pwd)
suite=${2:-images}
docker_work=${DOCKER_WORKSPACE:-$work}

# image log sensor...
runs='
sensor.img empty.log
sensor.img bmp280.log bmp280
two-sensors.img two.log bmp280 pcf8591
two-sensors.img two-adc-missing.log bmp280
three-sensors.img three-no-unit.log bmp280 pcf8591
qemu-only/three-sensors.img three.log bmp280 pcf8591
qemu-only/flood.img flood.log bmp280
'
if [[ $suite == faults ]]; then
    runs=$(sed -n 's|^\([a-z][^ ]*\) .*|faults/\1.img \1.log bmp280 pcf8591|p' "$script_dir/qemu/faults.txt")
fi
while read -r image_file _; do
    [[ -z $image_file || -f $work/out/$image_file ]] || {
        echo "No $work/out/$image_file: run build.sh image, and for faults build.sh faults, first" >&2
        exit 1
    }
done <<<"$runs"

mkdir -p -- "$work/out/qemu"
cp -- "$script_dir"/qemu/* "$work/out/qemu/"
docker run --rm -i --user "$(id -u):$(id -g)" --mount "type=bind,src=$docker_work,dst=/work" \
    -w /work/out/qemu "$image" \
    sh -ec "sh prepare.sh; grep . | xargs -P ${QEMU_JOBS:-4} -L 1 sh run.sh" <<<"$runs"

check() { # log pattern what
    if grep -aq -- "$2" "$work/out/qemu/$1"; then
        echo "ok: $3"
    else
        echo "FAILED: $3 (see $work/out/qemu/$1)"
        status=1
    fi
}
absent() { # log pattern what
    if [[ ! -s $work/out/qemu/$1 ]] || grep -aq -- "$2" "$work/out/qemu/$1"; then
        echo "FAILED: $3 (see $work/out/qemu/$1)"
        status=1
    else
        echo "ok: $3"
    fi
}
status=0
# A slot over the 25 frames of a report: fresh in each, or missing. A sample
# starts 60 ms before its frame. Taking it, budgets and all, has to be done
# within 30, because a neighbour on the bus that hangs costs it 30 to 40 more
# and then it would miss its frame (the flood).
fresh='F\{25\} age [345]....\.\.[345].... us'
missing='-\{25\} age none us'
# What the host tests compute from the same registers and codes.
air='100526390\.\.100526390 e-3 Pa, 3106\.\.3106 e-2 C'
chip='37\.\.37 e0 C, 41\.\.41 e0 C'
volts='0\.\.0 e-3 V, 825\.\.825 e-3 V, 1650\.\.1650 e-3 V, 3287\.\.3287 e-3 V'

state() { # pattern
    case $1 in
    "$missing") echo 'missing in 25 frames in a row' ;;
    "$fresh"*) echo 'fresh in 25 frames in a row, with the right values' ;;
    *) echo "reads ${1%% *}" ;;
    esac
}
slots() { # log what bmp280-pattern pcf8591-pattern tmu-pattern
    check "$1" "FRAMES_SLOT bmp280: $3" "$2: the BMP280 $(state "$3")"
    check "$1" "FRAMES_SLOT pcf8591: $4" "$2: the PCF8591 $(state "$4")"
    check "$1" "FRAMES_SLOT tmu: $5" "$2: the thermal unit $(state "$5")"
}
frames() { # as slots
    slots "$@"
    check "$1" 'FRAMES_RESULT: frames=25 gaps=0 malformed=0 late=[0-9]\{1,4\} us' \
        "$2: no frame left out, and each less than 10 ms after its time"
}
# A sleep ended early is one that the timer's measured rate got wrong, and one
# that spun found the timer no help. Neither has been seen here. On the board 1
# sleep spun in each of 2 runs: presumably the driver's budget ran out between
# its look at the clock and its call, and the sleep's end passed meanwhile.
sleeps() { # log what driver number
    check "$1" "$3: samples=[0-9]* refused=0 timer=$4 early=0 spun=0" \
        "$2: every sleep of the $3 driver ended by the timer, and no push refused"
}

check_images() {
    frames empty.log 'empty bus' "$missing" "$missing" "$missing"
    sleeps empty.log 'empty bus' bmp280 41
    check empty.log 'bmp280: no sample: Bus(Timeout)' \
        'empty bus: every transfer ends in a timeout'
    check empty.log 'I2C_WAITS: transfers=50 irq=0 expired=50 early=0 polled=0 ' \
        'empty bus: the timer, not the controller, ended every wait, at its deadline'

    # A driver prints how its sleeps ended after 41, 44 or 47 samples, and the
    # BMP280's the counts of the bus after 50. The BMP280 takes 5 transfers to
    # start and 3 for each sample, a sleep for its start-up, and one for each
    # sample's time and one for its conversion.
    frames bmp280.log 'BMP280 alone' "$fresh, $air" "$missing" "$missing"
    sleeps bmp280.log 'BMP280 alone' bmp280 83
    check bmp280.log 'I2C_WAITS: transfers=155 irq=0 expired=0 early=0 polled=0 ' \
        'BMP280 alone: no byte was waited for'

    frames two.log 'both sensors' "$fresh, $air" "$fresh, $volts" "$missing"
    sleeps two.log 'both sensors' bmp280 83
    sleeps two.log 'both sensors' pcf8591 44
    check two.log 'I2C_WAITS: transfers=355 irq=0 expired=0 early=0 polled=0 ' \
        'both sensors: 155 and 200 transfers ran'

    frames two-adc-missing.log 'PCF8591 missing' "$fresh, $air" "$missing" "$missing"
    sleeps two-adc-missing.log 'PCF8591 missing' bmp280 83
    check two-adc-missing.log 'pcf8591: no sample: Bus(Timeout)' \
        'PCF8591 missing: its transfers end in timeouts'
    check two-adc-missing.log 'I2C_WAITS: transfers=205 irq=0 expired=50 early=0 polled=0 answered=[1-9]' \
        'PCF8591 missing: 155 transfers of the BMP280 ran, and calls were answered while the others hung'

    frames three-no-unit.log 'all three drivers' "$fresh, $air" "$fresh, $volts" "$missing"
    check three-no-unit.log 'tmu: no sample: NotReady' \
        'all three drivers: the thermal unit, which QEMU does not have, is never ready'

    # 41 bytes to start the BMP280, 16 for each of its samples and 20 for each of
    # the PCF8591's.
    three='all three sensors, bytes that take 90 us'
    frames three.log "$three" "$fresh, $air" "$fresh, $volts" "$fresh, $chip"
    sleeps three.log "$three" bmp280 83
    sleeps three.log "$three" pcf8591 44
    sleeps three.log "$three" tmu 47
    check three.log 'I2C_WAITS: transfers=355 irq=1841 expired=0 early=0 polled=0 answered=[1-9]' \
        "$three: the interrupt ended the wait for each, and calls were answered meanwhile"

    # The BMP280 driver's transfers each wait for one that hangs, so its first
    # sample, which has the start-up before it, misses its frame.
    frames flood.log 'PCF8591 driver flooding' "-F\{24\} age [2-5]....\.\.[2-5].... us, $air" \
        '[12]\{25\} age none us' "$fresh, $chip"
    check flood.log 'FLOOD_RESULT: calls=[1-9][0-9]\{3,\} transfers=[1-9][0-9]\+ wrong=0 ' \
        'PCF8591 driver flooding: over 1000 calls in 250 ms, each answered as promised'
}

# Each image of qemu/faults.txt, whose names these are.
check_faults() {
    local name ends
    # A slot whose driver gave 10 samples and then no more: fresh, stale until
    # the last is 5 periods old, missing.
    ends='F\{10\}S\{4\}-\{11\} age .* us'
    # What each driver prints once: it goes on, and framer answers its pushes.
    goes_on() { # log what driver
        check "$1" "$3: samples=4[147] refused=0 " "$2: the $3 driver goes on, and its pushes are taken"
    }

    # One driver goes wrong, and the other two notice nothing.
    for name in bmp280-stops bmp280-spins; do
        frames $name.log $name "$ends, $air" "$fresh, $volts" "$fresh, $chip"
    done
    frames pcf8591-leaves.log pcf8591-leaves "$fresh, $air" "$ends, $volts" "$fresh, $chip"
    for name in tmu-stops tmu-spins; do
        frames $name.log $name "$fresh, $air" "$fresh, $volts" "$ends, $chip"
    done
    # For a second one client, or several, does nothing but call every server it
    # can. Whoever does not is not disturbed, no frame is late, and the others'
    # slots are back as soon as it is over. The last push before it is good, but
    # refusals follow it before its frame closes.
    floods='F\{9\}5\{11\}F\{5\} age [345]....\.\.[345].... us'
    frames bmp280-floods.log bmp280-floods "$floods, $air" "$fresh, $volts" "$fresh, $chip"
    frames pcf8591-floods.log pcf8591-floods "$fresh, $air" "$floods, $volts" "$fresh, $chip"
    frames tmu-floods.log tmu-floods "$fresh, $air" "$fresh, $volts" "$floods, $chip"
    frames consumer-floods.log consumer-floods "$fresh, $air" "$fresh, $volts" "$fresh, $chip"
    frames two-flood.log two-flood "$fresh, $air" "$floods, $volts" "$floods, $chip"
    frames two-on-bus-flood.log two-on-bus-flood "$floods, $air" "$floods, $volts" "$fresh, $chip"
    for name in three-flood all-flood; do
        frames $name.log $name "$floods, $air" "$floods, $volts" "$floods, $chip"
    done

    # For a second a driver on the bus does nothing but transfers. In the second
    # image their deadlines fall at every point of a transfer, and none is cut
    # off: it ends as if the deadline were far, or it never starts.
    for name in bmp280-transfers bmp280-hasty; do
        frames $name.log $name "F\{10\}S\{4\}-\{6\}F\{5\} age .* us, $air" "$fresh, $volts" "$fresh, $chip"
        check $name.log 'I2C_WAITS: transfers=1[0-9]\{3\} irq=[0-9]* expired=0 ' \
            "$name: over 1000 transfers, and none ended before its last byte"
    done

    # Good, then 9 lies, each refused for its reason, in a circle.
    frames pcf8591-lies.log pcf8591-lies "$fresh, $air" \
        "F112233455F112233455F1122 age .* us$(printf ', 1650..1650 e-3 V%.0s' 1 2 3 4)" "$fresh, $chip"
    check pcf8591-lies.log 'LIAR_RESULT: pushes=25 wrong=0' \
        'pcf8591-lies: each push got the answer it should'

    # The bus's domain stops or spins, or a chip holds the bus low from some point on.
    # What is not on it goes on.
    for name in i2c-stops i2c-spins; do
        frames $name.log $name 'F\{7\}S\{4\}-\{14\} age .* us' \
            'F\{7\}S\{4\}-\{14\} age .* us' "$fresh, $chip"
    done
    frames i2c-stuck.log i2c-stuck 'F\{9\}S\{4\}-\{12\} age .* us' "$ends" "$fresh, $chip"
    # Each try ends in an error that its driver is told of, so it tries again.
    for name in bmp280 pcf8591; do
        check i2c-stuck.log "$name: no sample: Bus(Timeout)" "i2c-stuck: the $name driver is told"
        check i2c-stuck.log "$name: samples=4[147] refused=0 " "i2c-stuck: the $name driver goes on trying"
    done

    # The controller's interrupt line stays up. The bus does without it.
    frames i2c-line.log i2c-line "$fresh, $air" "$fresh, $volts" "$fresh, $chip"

    # Everything rests on timer: silence, and nothing worse.
    check timer-stops.log 'faulting PD: timer' 'timer-stops: the timer domain has stopped'
    check timer-spins.log 'timer: counts at [0-9]* Hz' 'timer-spins: the timer domain has started'
    absent timer-spins.log 'faulting PD' 'timer-spins: no domain has stopped'
    for name in timer-stops timer-spins; do
        absent $name.log 'FRAMES\|I2C_WAITS\|samples=' "$name: nothing is printed any more"
    done

    # Without framer there are no frames, and the consumer notices.
    for name in framer-stops framer-spins; do
        slots $name.log $name 'F\{9\}\.\{16\} age .* us' \
            'F\{9\}\.\{16\} age .* us' 'F\{9\}\.\{16\} age .* us'
        check $name.log 'FRAMES_STOPPED: none for 500 ms' "$name: the consumer says so"
    done

    # Nobody waits for the consumer.
    check consumer-stops.log 'faulting PD: consumer' 'consumer-stops: the consumer has stopped'
    for name in consumer-stops consumer-spins; do
        for driver in bmp280 pcf8591 tmu; do
            goes_on $name.log $name $driver
        done
    done
    slots consumer-sleeps.log consumer-sleeps "$fresh, $air" "$fresh, $volts" "$fresh, $chip"
    check consumer-sleeps.log 'FRAMES_RESULT: frames=25 gaps=10 malformed=0' \
        'consumer-sleeps: 10 frames closed while it slept, and were not kept for it'
}

"check_$suite"
exit $status
