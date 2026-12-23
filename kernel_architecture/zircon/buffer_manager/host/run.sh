#!/bin/bash
# SPDX-License-Identifier: BSD-3-Clause
# Boots the test's ZBI in QEMU, a number of times, and keeps the serial log of
# each boot. A boot passes only if the test says so itself and gives a summary.
#
#   run.sh <out dir> <zbi> <log dir> [boots] [arch] [more kernel command line]
#
# QEMU is the one in the checkout. x64 runs under KVM, arm64 is emulated (TCG).
set -eu
out=${1:?out dir} zbi=${2:?zbi} logs=${3:?log dir} boots=${4:-3} arch=${5:-x64} extra=${6:-}
root=$(cd "$(dirname "$0")/../../.." && pwd)
qemu=${QEMU_DIR:-$root/prebuilt/third_party/qemu/linux-x64/bin}
cpus=${CPUS:-4} limit=${LIMIT:-600}
mkdir -p "$logs"
line="kernel.halt-on-panic=true kernel.bypass-debuglog=true $extra"
case $arch in
x64)
  run=("$qemu/qemu-system-x86_64" -machine q35,smbios-entry-point-type=32
    -enable-kvm -cpu host,migratable=no,+invtsc
    -device isa-debug-exit,iobase=0xf4,iosize=0x04
    -device edu,dma_mask=0xffffffffffffffff
    -kernel "$out/kernel.phys32/linux-x86-boot-shim.bin")
  line+=" kernel.serial=legacy"
  ;;
arm64)
  run=("$qemu/qemu-system-aarch64" -machine virt,gic-version=3,virtualization=true -cpu max
    -accel tcg,thread=multi
    -kernel "$out/kernel.phys_arm64/linux-arm64-boot-shim.bin")
  ;;
esac
passed=0
for ((boot = 1; boot <= boots; boot++)); do
  log=$logs/boot-$(printf %02d "$boot").log
  start=$(date +%s)
  code=0
  mix=$(head -c 32 /dev/urandom | sha256sum | cut -d' ' -f1)
  timeout "$limit" "${run[@]}" -initrd "$zbi" -m 2048 -smp "$cpus" -nic none -vga none \
    -nographic -no-reboot -append "$line kernel.entropy-mixin=$mix" </dev/null >"$log" 2>&1 || code=$?
  summary=$(grep -a -o 'ZBUF-SUMMARY|.*' "$log" | tr -d '\r' || true)
  if [[ $summary == ZBUF-SUMMARY\|PASS* ]] && ! grep -aq 'ZBUF-PANIC' "$log"; then
    passed=$((passed + 1)) verdict=PASS
  else
    verdict=FAIL
  fi
  echo "boot $boot: $verdict, $(($(date +%s) - start)) s, qemu exit $code, ${summary:-no summary}"
done
echo "$passed of $boots boots passed"
[[ $passed == "$boots" ]]
