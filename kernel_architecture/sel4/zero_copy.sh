#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: $0 {build|test} WORKSPACE [qemu-riscv64|rsb3720]" >&2
    echo "WORKSPACE must be prepared by: sel4test.sh prepare WORKSPACE" >&2
    echo "Environment: CORES (1 to 4), KERNEL (pinned, smp-fixes or no-shootdown)," >&2
    echo "  TAKE_BACK=1 (step 5 on one core too), DOCKER_WORKSPACE, TEST_TIMEOUT," >&2
    echo "  BUILD_JOBS" >&2
    exit 2
}

[[ $# -ge 2 && $# -le 3 ]] || usage
action=$1
case "$action" in build|test) ;; *) usage ;; esac
workspace=$(realpath -m -- "$2")
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/pins.sh"
profile=${3:-qemu-riscv64}
cores=${CORES:-1}
[[ $cores == [1-4] ]] || usage
default_kernel=smp-fixes
[[ $cores != 1 ]] || default_kernel=pinned
kernel=${KERNEL:-$default_kernel}
case "$kernel" in pinned|smp-fixes|no-shootdown) ;; *) usage ;; esac

case "$profile" in
    qemu-riscv64)
        build=build-zero-copy
        config=(-DCROSS_COMPILER_PREFIX=riscv64-unknown-elf-)
        qemu=(qemu-system-riscv64 -machine virt -cpu rv64 -smp "$cores" -nographic -m size=3072
              -bios none -kernel images/zero_copy-image-riscv-qemu-riscv-virt)
        ;;
    rsb3720)
        # i.MX 8M Plus EVK platform with the board's overlay, staged with the sources.
        build=build-zero-copy-rsb3720
        config=(-DPLATFORM=imx8mp-evk -DCROSS_COMPILER_PREFIX=aarch64-linux-gnu-
                -DKernelCustomDTSOverlay=/work/sel4test/projects/zero_copy/rsb3720.dts)
        # QEMU's model of the EVK runs the file that the board loads. Started the way Linux is, at
        # EL2, it finds what the board's firmware leaves: PSCI to start the other 3 cores, and
        # every interrupt in the group that a non-secure kernel can use. The console is UART3.
        qemu=(qemu-system-aarch64 -machine imx8mp-evk -smp 4 -m size=6G -display none -monitor none
              -global arm-gicv3.has-security-extensions=on -dtb kernel/kernel.dtb
              -serial null -serial null -serial mon:stdio
              -kernel images/zero_copy-image-arm-imx8mp-evk)
        ;;
    *) usage ;;
esac
config+=("-DZC_CORES=$cores")
[[ $cores == 1 ]] || build+=-$cores-cores
if [[ $cores == 1 && ${TAKE_BACK:-0} == 1 ]]; then
    config+=(-DZC_TAKE_BACK=ON)
    build+=-take-back
fi
[[ $kernel == "$default_kernel" ]] || build+=-$kernel
[[ $kernel == pinned ]] || config+=("-DZC_KERNEL_DIR=/work/sel4test/kernel-$kernel")

actual=$(git -C "$workspace/sel4test/.repo/manifests" rev-parse HEAD 2>/dev/null || true)
[[ $actual == "$manifest" ]] || {
    echo "Manifest mismatch: run 'sel4test.sh prepare' in a fresh workspace" >&2; exit 1;
}
mkdir -p -- "$workspace/logs"
docker_workspace=${DOCKER_WORKSPACE:-$workspace}
container=(docker run --rm --user "$(id -u):$(id -g)" -e CCACHE_DIR=/work/.ccache
    -e "BUILD_JOBS=${BUILD_JOBS:-4}"
    --mount "type=bind,src=$docker_workspace,dst=/work"
    -w "/work/sel4test/$build")

# The pinned kernel with kernel_smp_fixes on top, in a clone of its own.
make_smp_fixes_kernel() {
    local pinned=$workspace/sel4test/kernel copy=$workspace/sel4test/kernel-smp-fixes commit
    [[ ! -e $copy/.zero-copy-ready ]] || return 0
    rm -rf -- "$copy"
    git -c advice.detachedHead=false clone --quiet --depth=1 "file://$pinned" "$copy"
    for commit in "${kernel_smp_fixes[@]}"; do
        git -C "$copy" fetch --quiet --depth=2 https://github.com/seL4/seL4.git "$commit"
        git -C "$copy" cherry-pick --no-commit "$commit"
    done
    touch "$copy/.zero-copy-ready"
}

# The same kernel, except that it unmaps a page without telling the other cores: only the core
# that revokes drops its translation. Step 5 has to fail on it.
make_no_shootdown_kernel() {
    local fixed=$workspace/sel4test/kernel-smp-fixes copy=$workspace/sel4test/kernel-no-shootdown
    make_smp_fixes_kernel
    rm -rf -- "$copy"
    cp -r -- "$fixed" "$copy"
    sed -i 's/SMP_COND_STATEMENT(doRemoteInvalidateTranslationSingle(.*));/(void)0;/' \
        "$copy/include/arch/arm/arch/machine/tlb.h"
    sed -i 's/^    sbi_remote_sfence_vma(mask, 0, 0);/    (void)mask;/' \
        "$copy/include/arch/riscv/arch/machine.h"
    [[ $(diff -r "$fixed" "$copy" | grep -c '^>') == 2 ]] || {
        echo "The no-shootdown kernel does not differ in exactly 2 lines" >&2; exit 1;
    }
}

if [[ $action == build ]]; then
    # The container sees only the workspace, so stage the sources into it.
    rm -rf -- "$workspace/sel4test/projects/zero_copy"
    cp -r -- "$script_dir/zero_copy" "$workspace/sel4test/projects/zero_copy"
    cp -- "$script_dir/boards/rsb3720.dts" "$workspace/sel4test/projects/zero_copy/"
    case "$kernel" in
        smp-fixes) make_smp_fixes_kernel ;;
        no-shootdown) make_no_shootdown_kernel ;;
    esac
    mkdir -p -- "$workspace/sel4test/$build"
    "${container[@]}" "$image" sh -c \
        'cmake -G Ninja "$@" -C ../projects/zero_copy/settings.cmake ../projects/zero_copy &&
         ninja -j"$BUILD_JOBS"' sh "${config[@]}" \
        2>&1 | tee "$workspace/logs/$build.log"
else
    [[ -d $workspace/sel4test/$build ]] || {
        echo "No build at $workspace/sel4test/$build: run '$0 build $2' first" >&2; exit 1;
    }
    cargo run --quiet --release --manifest-path "$script_dir/qemu-capture/Cargo.toml" -- \
        --log "$workspace/logs/$build-test.log" --timeout "${TEST_TIMEOUT:-120}" \
        --pass 'ZERO_COPY: PASS' --fail 'ZERO_COPY: FAIL' \
        --summary 'Zero copy: {passed}/{total} checks passed' --fail-line 'FAIL: ' \
        -- "${container[@]}" --init -i "$image" "${qemu[@]}"
fi
