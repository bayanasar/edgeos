#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Run the images from build.sh image WORK on QEMU's imx8mp-evk, with nothing,
# one sensor or both on I2C4, and check the summaries they print.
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
for image_file in sensor.img two-sensors.img qemu-only/{two-sensors,flood}.img; do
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
            "$(grep -acE "(SENSOR|PCF8591|FLOOD)_RESULT: .* (of 5|of 30|in 250 ms)" "$log")" ]; do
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
    run two-sensors.img 2 two.log $bmp280 $pcf8591 &
    run two-sensors.img 2 two-adc-missing.log $bmp280 &
    wait
    run qemu-only/two-sensors.img 2 two-byte-time.log $bmp280 $pcf8591 &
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
# The early counts must be 0, as every run so far has shown. A tolerance would
# be no use: an early signal can only be early by the small error left in the
# timer's measured rate, so by the time the domain asks again the deadline has
# mostly passed, the timer answers so, and the wait polls (polled) or the
# sleep spins (spun), which the checks below refuse anyway.
check empty.log 'SENSOR_RESULT: samples=0 nak=0 timeout=5 other=0 of 5' \
    'empty bus: every transfer ends in the timer domain'"'"'s timeout'
check empty.log 'I2C_WAITS: transfers=5 irq=0 expired=5 ' \
    'empty bus: the timer, not the controller, ended every wait, at its deadline'
check empty.log 'I2C_WAITS: .* early=0 polled=0' \
    'empty bus: no early signal, and no wait fell back to polling'
check bmp280.log 'SENSOR_RESULT: samples=5 nak=0 timeout=0 other=0 of 5' \
    'BMP280 registers on the bus: 5 samples'
check bmp280.log 'pressure 100526390e-3 Pa temperature 3106e-2 C' \
    'the values the host tests compute from the same registers'
check bmp280.log 'I2C_WAITS: transfers=20 irq=0 expired=0 early=0 polled=0' \
    'BMP280 registers on the bus: no byte was waited for'
check bmp280.log 'BMP280_SLEEPS: timer=6 ' \
    'BMP280 registers on the bus: the start-up and 5 conversions each slept until the timer'"'"'s signal'
check bmp280.log 'BMP280_SLEEPS: .* early=0 spun=0' \
    'BMP280 registers on the bus: no early signal, and no sleep spun'
check empty.log 'BMP280_SLEEPS: timer=0 early=0 spun=0' \
    'empty bus: no sleep, since the chip never answers'
check two.log 'SENSOR_RESULT: samples=5 nak=0 timeout=0 other=0 of 5' \
    'both sensors: 5 samples of the BMP280'
check two.log 'PCF8591_RESULT: samples=30 nak=0 timeout=0 other=0 of 30' \
    'both sensors: 30 samples of the PCF8591 in the same time'
check two.log 'pressure 100526390e-3 Pa temperature 3106e-2 C' \
    'both sensors: the BMP280'"'"'s values are its own'
check two.log 'PCF8591_CODES: .*\[(0, 0), (64, 64), (128, 128), (255, 255)\]' \
    'both sensors: so are the PCF8591'"'"'s, in every sample'
check two.log 'I2C_WAITS: transfers=140 irq=0 expired=0 early=0 polled=0 ' \
    'both sensors: 20 and 120 transfers ran'
check two-adc-missing.log 'SENSOR_RESULT: samples=5 nak=0 timeout=0 other=0 of 5' \
    'PCF8591 missing: still 5 samples of the BMP280, though every read of the PCF8591 hangs'
check two-adc-missing.log 'PCF8591_RESULT: samples=0 nak=0 timeout=30 other=0 of 30' \
    'PCF8591 missing: its reads end in timeouts'
check two-adc-missing.log 'I2C_WAITS: .* answered=[1-9]' \
    'PCF8591 missing: calls were answered while its transfers hung'
check two-byte-time.log 'SENSOR_RESULT: samples=5 nak=0 timeout=0 other=0 of 5' \
    'both sensors, bytes that take 90 us: 5 samples of the BMP280'
check two-byte-time.log 'PCF8591_RESULT: samples=30 nak=0 timeout=0 other=0 of 30' \
    'both sensors, bytes that take 90 us: 30 samples of the PCF8591'
check two-byte-time.log 'PCF8591_CODES: .*\[(0, 0), (64, 64), (128, 128), (255, 255)\]' \
    'both sensors, bytes that take 90 us: the values are right'
# 41 bytes to start the BMP280, 16 for each of its samples, 20 for each of the
# PCF8591's.
check two-byte-time.log 'I2C_WAITS: transfers=140 irq=721 expired=0 ' \
    'both sensors, bytes that take 90 us: the controller'"'"'s interrupt ended the wait for every byte'
check two-byte-time.log 'I2C_WAITS: .* polled=0 answered=[1-9]' \
    'both sensors, bytes that take 90 us: calls were answered during transfers'
check two-byte-time.log 'PCF8591_SLEEPS: timer=30 early=0 spun=0' \
    'both sensors, bytes that take 90 us: no sleep of the PCF8591 driver ended early'
check flood.log 'SENSOR_RESULT: samples=5 nak=0 timeout=0 other=0 of 5' \
    'the other client flooding: still 5 samples of the BMP280'
check flood.log 'request 4: seq 4 pressure 100526390e-3 Pa temperature 3106e-2 C' \
    'the other client flooding: its writes to the BMP280 did not reach it'
check flood.log 'FLOOD_RESULT: calls=[1-9][0-9]\{3,\} transfers=[1-9][0-9]\+ wrong=0 ' \
    'the other client flooding: over 1000 calls, each answered as promised'
exit $status
