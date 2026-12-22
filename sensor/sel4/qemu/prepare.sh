#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# In the build image, in WORK/out/qemu: the files that run.sh needs.
set -eu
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
