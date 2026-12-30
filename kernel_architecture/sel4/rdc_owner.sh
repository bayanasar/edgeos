#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: $0 {host|build|test} WORKSPACE" >&2
    echo "  host   test the owner's logic on this machine" >&2
    echo "  build  the image for the RSB-3720" >&2
    echo "  test   that the owner refuses to start on QEMU, which has no RDC" >&2
    echo "WORKSPACE must be prepared by: sel4test.sh prepare WORKSPACE" >&2
    echo "Environment: WATCH=1 (the measurement of transfers in progress)," >&2
    echo "  BREAK (an owner that is broken on purpose: slot-29, dram-open, ports-open," >&2
    echo "  no-close, any-caller, page-too-long, any-right or driver-receives)," >&2
    echo "  DOCKER_WORKSPACE, TEST_TIMEOUT, BUILD_JOBS" >&2
    exit 2
}

[[ $# == 2 ]] || usage
action=$1
case "$action" in host|build|test) ;; *) usage ;; esac
workspace=$(realpath -m -- "$2")
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/pins.sh"
break=${BREAK:-}
staged=$workspace/sel4test/projects/rdc_owner

if [[ $action == host ]]; then
    mkdir -p -- "$workspace/host"
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
        -o "$workspace/host/rdc_test" "$script_dir"/rdc_owner/{tests/rdc_test.c,src/rdc.c}
    exec "$workspace/host/rdc_test"
fi

build=build-rdc-owner
config=(-DCROSS_COMPILER_PREFIX=aarch64-linux-gnu-
        -DKernelCustomDTSOverlay=/work/sel4test/projects/rdc_owner/rsb3720.dts)
if [[ ${WATCH:-0} == 1 ]]; then
    config+=(-DRDC_WATCH=ON)
    build+=-watch
fi
[[ -z $break ]] || build+=-$break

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

# Breaks the staged copy of the owner. The board's checks have to catch each.
# A slot or a close that is only not written would be caught by the owner's own
# read-back, so those two lose the read-back as well.
break_owner() {
    local rdc=$staged/src/rdc.c lines=1
    case "$break" in
        slot-29)
            sed -i -e 's/rdc_write(RDC_SLOT(s), CPU_ONLY);/rdc_write(RDC_SLOT(s), s == RDC_SLOT_RDC ? 0xFF : CPU_ONLY);/' \
                   -e 's/holds(RDC_SLOT(s), CPU_ONLY);/(s == RDC_SLOT_RDC || holds(RDC_SLOT(s), CPU_ONLY));/' "$rdc"
            lines=2 ;;
        dram-open) sed -i 's/^               RDC_CONTROL_ENABLE | CPU_ONLY);/               CPU_ONLY);/' "$rdc" ;;
        ports-open) sed -i 's/0xFFFFF000u, RDC_CONTROL_ENABLE | CPU_ONLY);/0xFFFFF000u, CPU_ONLY);/' "$rdc" ;;
        no-close)
            sed -i -e 's/^    rdc_write(RDC_CONTROL(r), 0);/    ;/' \
                   -e 's/return region_holds(r) ? RDC_OK : fail();/return RDC_OK;/' "$rdc"
            lines=2 ;;
        any-caller) sed -i 's/if (badge == OWNER_BADGE_MANAGER)/if (badge != 0)/' "$staged/src/owner.c" ;;
        page-too-long) sed -i 's/last = encode(start + length);/last = encode(start + length + RDC_PAGE);/' "$rdc" ;;
        any-right) sed -i 's/(uint32_t)rights << (2 \* domain);/3u << (2 * domain);/' "$rdc" ;;
        driver-receives)
            sed -i 's/(&driver.proc, owner_ep, CALL_ONLY,/(\&driver.proc, owner_ep, seL4_AllRights,/' "$staged/src/main.c" ;;
        *) usage ;;
    esac
    [[ $(diff -r "$script_dir/rdc_owner/src" "$staged/src" | grep -c '^>') == "$lines" ]] || {
        echo "The broken owner does not differ in exactly $lines line(s)" >&2; exit 1;
    }
}

if [[ $action == build ]]; then
    # The container sees only the workspace, so stage the sources into it.
    rm -rf -- "$staged"
    cp -r -- "$script_dir/rdc_owner" "$staged"
    cp -- "$script_dir/boards/rsb3720.dts" "$staged/"
    [[ -z $break ]] || break_owner
    mkdir -p -- "$workspace/sel4test/$build"
    "${container[@]}" "$image" sh -c \
        'cmake -G Ninja "$@" -C ../projects/rdc_owner/settings.cmake ../projects/rdc_owner &&
         ninja -j"$BUILD_JOBS"' sh "${config[@]}" \
        2>&1 | tee "$workspace/logs/$build.log"
else
    [[ -d $workspace/sel4test/$build ]] || {
        echo "No build at $workspace/sel4test/$build: run '$0 build $2' first" >&2; exit 1;
    }
    # QEMU's i.MX 8M Plus reads as zeros where the RDC should be. The owner has
    # to notice, and the root task then starts no driver. Started as Linux is,
    # at EL2, the image finds what the board's firmware leaves.
    cargo run --quiet --release --manifest-path "$script_dir/qemu-capture/Cargo.toml" -- \
        --log "$workspace/logs/$build-test.log" --timeout "${TEST_TIMEOUT:-120}" \
        --pass 'RDC_OWNER: REFUSED' --fail 'RDC_OWNER: FAIL' --fail-line 'FAIL: ' \
        -- "${container[@]}" --init -i "$image" \
        qemu-system-aarch64 -machine imx8mp-evk -smp 4 -m size=6G -display none -monitor none \
        -global arm-gicv3.has-security-extensions=on -dtb kernel/kernel.dtb \
        -serial null -serial null -serial mon:stdio \
        -kernel images/rdc_root-image-arm-imx8mp-evk
fi
