#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# In the build image, in WORK/out/qemu: runs one image until the watchdog that
# gic-shim.S starts resets the machine.
#
#   run.sh IMAGE LOG [bmp280|pcf8591]...
#
# IMAGE is relative to WORK/out; the rest are the sensors on I2C4.
set -eu
image=$1 log=$2
shift 2
devices=
for sensor in "$@"; do
    case $sensor in
    bmp280) file=bmp280-regs.bin address=0x76 ;;
    pcf8591) file=pcf8591-codes.bin address=0x48 ;;
    esac
    devices="$devices -drive if=none,id=$sensor,file=$file,format=raw,snapshot=on
        -device at24c-eeprom,bus=i2c-bus.3,rom-size=512,address-size=1,address=$address,drive=$sensor"
done
# The limit is for a machine that never gets there. It is long because a run is
# up to 3.5 * 10^9 emulated instructions, whatever else the host is doing.
# shellcheck disable=SC2086
timeout 600 qemu-system-aarch64 -M imx8mp-evk -m 6G -display none -monitor none \
    -icount shift=1,sleep=off -no-reboot -serial null -serial null -serial stdio \
    -kernel gic-shim.uimg -dtb memory.dtb \
    -device "loader,file=/work/out/$image,addr=0x41000000,force-raw=on" $devices \
    >"$log" 2>&1 </dev/null || {
    echo "$log: QEMU ended with status $?, not by the watchdog" >&2
    exit 1
}
