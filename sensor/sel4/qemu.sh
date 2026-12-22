#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Run the images from build.sh image WORK on QEMU's imx8mp-evk, with nothing,
# one sensor or both on I2C4, and check the frames that the consumer prints.
#
#   qemu.sh WORK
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
#   the same. It says nothing about how fast the board is.
# The sensors are QEMU's at24c EEPROM. As the BMP280 it holds a module's
# registers, the same as in sensor-imx-i2c's tests: it answers the driver's
# register reads and ignores conversions. As the PCF8591 it holds the codes of
# sensor-pcf8591's tests one byte up, because the driver writes the input's
# number, reads two bytes and keeps the second.
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=../../kernel_architecture/sel4/pins.sh
source "$script_dir/../../kernel_architecture/sel4/pins.sh"

[[ $# -eq 1 ]] || { echo "usage: $0 WORK" >&2; exit 2; }
work=$(cd -- "$1" && pwd)
docker_work=${DOCKER_WORKSPACE:-$work}
for image_file in {sensor,two-sensors,matrix}.img qemu-only/{matrix,flood}.img; do
    [[ -f $work/out/$image_file ]] || {
        echo "No $work/out/$image_file: run build.sh image first" >&2
        exit 1
    }
done
mkdir -p -- "$work/out/qemu"
cp -- "$script_dir/qemu/gic-shim.S" "$script_dir/qemu/memory.dts" "$work/out/qemu/"

docker run --rm --user "$(id -u):$(id -g)" --mount "type=bind,src=$docker_work,dst=/work" \
    -w /work/out/qemu "$image" sh -ec '
    aarch64-linux-gnu-as -o gic-shim.o gic-shim.S
    aarch64-linux-gnu-ld -Ttext=0x40800000 -o gic-shim.elf gic-shim.o
    aarch64-linux-gnu-objcopy -O binary gic-shim.elf gic-shim.bin
    mkimage -q -A arm64 -O linux -T kernel -C none -a 0x40800000 -e 0x40800000 \
        -n gic-shim -d gic-shim.bin gic-shim.uimg >/dev/null
    dtc -q -I dts -O dtb -o memory.dtb memory.dts
    python3 - <<PY
# A model holds one 512-byte sector and takes one address byte. It shifts its
# last position up by 8 bits to make room for that byte (at24c_eeprom_send),
# so either half may answer: both hold the same 256 bytes.
regs = bytearray(256)
regs[0xD0] = 0x58      # chip ID
regs[0x88:0xA0] = bytes.fromhex("906d6e6332004d90c0d5d00b311bc8fff9ff8c3cf8c67017")
regs[0xF7:0xFD] = bytes.fromhex("551600868c00")
open("bmp280-regs.bin", "wb").write(regs * 2)
codes = bytearray(256)
codes[1:5] = bytes([0, 64, 128, 255])  # AIN0 to AIN3
open("pcf8591-codes.bin", "wb").write(codes * 2)
PY
    # Each run ends when every summary it prints is there to its last figure.
    # The limit is for one that never prints them. It is long because a run is
    # some 10^8 emulated instructions, whatever else the host is doing.
    run() { # image summaries log qemu-option...
        img=$1 summaries=$2 log=$3; shift 3
        : > "$log"
        timeout 300 qemu-system-aarch64 -M imx8mp-evk -m 6G -display none -monitor none \
            -icount shift=1,sleep=off -serial null -serial null -serial stdio \
            -kernel gic-shim.uimg -dtb memory.dtb \
            -device loader,file=/work/out/$img,addr=0x41000000,force-raw=on "$@" \
            >> "$log" 2>&1 &
        qemu=$!
        while kill -0 $qemu 2>/dev/null && [ $summaries -gt \
            "$(grep -acE "FLOOD_RESULT: .* in 250 ms|FRAMES_RESULT: .* malformed=" "$log")" ]; do
            sleep 0.2
        done
        { kill $qemu && wait $qemu; } 2>/dev/null || true
    }
    eeprom="at24c-eeprom,bus=i2c-bus.3,rom-size=512,address-size=1"
    bmp280="-drive if=none,id=bmp,file=bmp280-regs.bin,format=raw,snapshot=on
        -device $eeprom,address=0x76,drive=bmp"
    pcf8591="-drive if=none,id=pcf,file=pcf8591-codes.bin,format=raw,snapshot=on
        -device $eeprom,address=0x48,drive=pcf"
    run sensor.img 1 empty.log &
    run sensor.img 1 bmp280.log $bmp280 &
    run two-sensors.img 1 two.log $bmp280 $pcf8591 &
    run two-sensors.img 1 two-adc-missing.log $bmp280 &
    wait
    run matrix.img 1 three-no-unit.log $bmp280 $pcf8591 &
    run qemu-only/matrix.img 1 three.log $bmp280 $pcf8591 &
    run qemu-only/flood.img 2 flood.log $bmp280 &
    wait
'

check() { # log pattern what
    if grep -aq -- "$2" "$work/out/qemu/$1"; then
        echo "ok: $3"
    else
        echo "FAILED: $3 (see $work/out/qemu/$1)"
        status=1
    fi
}
status=0
# A slot over the 25 frames of a report: fresh in each, or missing. A sample
# starts 60 ms before its frame, so it is 40 to 60 ms old.
fresh='F\{25\} age [45]....\.\.[45].... us'
missing='-\{25\} age none us'
# What the host tests compute from the same registers and codes.
air='100526390\.\.100526390 e-3 Pa, 3106\.\.3106 e-2 C'
chip='37\.\.37 e0 C, 41\.\.41 e0 C'
volts='0\.\.0 e-3 V, 825\.\.825 e-3 V, 1650\.\.1650 e-3 V, 3287\.\.3287 e-3 V'

state() { # pattern
    case $1 in
    "$missing") echo 'missing in 25 frames in a row' ;;
    *) echo 'fresh in 25 frames in a row, with the right values' ;;
    esac
}
frames() { # log what bmp280-pattern pcf8591-pattern tmu-pattern [what the BMP280 is]
    check "$1" "FRAMES_SLOT bmp280: $3" "$2: the BMP280 ${6:-$(state "$3")}"
    check "$1" "FRAMES_SLOT pcf8591: $4" "$2: the PCF8591 $(state "$4")"
    check "$1" "FRAMES_SLOT tmu: $5" "$2: the thermal unit $(state "$5")"
    check "$1" 'FRAMES_RESULT: frames=25 gaps=0 malformed=0' "$2: no frame left out"
}
# A sleep ended early is one that the timer's measured rate got wrong, and one
# that spun found the timer no help. Neither has been seen in any run.
sleeps() { # log what driver number
    check "$1" "$3: after 25 samples: refused=0 sleeps: timer=$4 early=0 spun=0" \
        "$2: every sleep of the $3 driver ended by the timer, and no push refused"
}

frames empty.log 'empty bus' "$missing" "$missing" "$missing"
sleeps empty.log 'empty bus' bmp280 25
check empty.log 'bmp280: no sample: Bus(Timeout)' \
    'empty bus: every transfer ends in a timeout'
check empty.log 'I2C_WAITS: transfers=25 irq=0 expired=25 early=0 polled=0 ' \
    'empty bus: the timer, not the controller, ended every wait, at its deadline'

# 5 transfers to start the BMP280 and 3 for each sample, a sleep for its
# start-up, and one for each sample's time and one for its conversion.
frames bmp280.log 'BMP280 alone' "$fresh, $air" "$missing" "$missing"
sleeps bmp280.log 'BMP280 alone' bmp280 51
check bmp280.log 'I2C_WAITS: transfers=80 irq=0 expired=0 early=0 polled=0 ' \
    'BMP280 alone: no byte was waited for'

frames two.log 'both sensors' "$fresh, $air" "$fresh, $volts" "$missing"
sleeps two.log 'both sensors' bmp280 51
sleeps two.log 'both sensors' pcf8591 25
check two.log 'I2C_WAITS: transfers=180 irq=0 expired=0 early=0 polled=0 ' \
    'both sensors: 80 and 100 transfers ran'

frames two-adc-missing.log 'PCF8591 missing' "$fresh, $air" "$missing" "$missing"
sleeps two-adc-missing.log 'PCF8591 missing' bmp280 51
check two-adc-missing.log 'pcf8591: no sample: Bus(Timeout)' \
    'PCF8591 missing: its transfers end in timeouts'
check two-adc-missing.log 'I2C_WAITS: transfers=105 irq=0 expired=25 early=0 polled=0 answered=[1-9]' \
    'PCF8591 missing: 80 transfers of the BMP280 ran, and calls were answered while the others hung'

frames three-no-unit.log 'all three drivers' "$fresh, $air" "$fresh, $volts" "$missing"
check three-no-unit.log 'tmu: no sample: NotReady' \
    'all three drivers: the thermal unit, which QEMU does not have, is never ready'

# 41 bytes to start the BMP280, 16 for each of its samples and 20 for each of
# the PCF8591's.
three='all three sensors, bytes that take 90 us'
frames three.log "$three" "$fresh, $air" "$fresh, $volts" "$fresh, $chip"
sleeps three.log "$three" bmp280 51
sleeps three.log "$three" pcf8591 25
sleeps three.log "$three" tmu 25
check three.log 'I2C_WAITS: transfers=180 irq=941 expired=0 early=0 polled=0 answered=[1-9]' \
    "$three: the interrupt ended the wait for each, and calls were answered meanwhile"

# The BMP280 driver's transfers each wait for one that hangs, so its first
# sample, which has the start-up before it, misses its frame.
frames flood.log 'PCF8591 driver flooding' "-F\{24\} age [2-5]....\.\.[2-5].... us, $air" "$missing" "$missing" \
    'missing in the first frame, then fresh in 24, with the right values'
check flood.log 'FLOOD_RESULT: calls=[1-9][0-9]\{3,\} transfers=[1-9][0-9]\+ wrong=0 ' \
    'PCF8591 driver flooding: over 1000 calls, each answered as promised'
exit $status
