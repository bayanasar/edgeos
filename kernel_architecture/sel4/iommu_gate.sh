#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: $0 {qemu|build|test} WORKSPACE" >&2
    echo "WORKSPACE must be prepared by: sel4test.sh prepare WORKSPACE" >&2
    echo "Environment: DOCKER_WORKSPACE, TEST_TIMEOUT, BUILD_JOBS" >&2
    exit 2
}

[[ $# -eq 2 ]] || usage
action=$1
case "$action" in qemu|build|test) ;; *) usage ;; esac
workspace=$(realpath -m -- "$2")
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/pins.sh"
build=build-iommu-gate
# QEMU with the ATS probe device (qemu-ats-probe/), built from the release
# tarball, whose signature is by the QEMU release key CEACC9E1 5534EBAB
# B82D3FA0 3353C9CE F108B584 (the check is recorded in iommu_gate/README.md,
# Sources). It runs in the image above, which carries Debian's QEMU and so
# the libraries it needs. A tarball build does not turn warnings into
# errors by default; it does here, so the probe builds without a warning.
qemu_version=10.0.11
qemu_sha256=22e410fe784021c535756350a811ee78ae71356546ff90f5418493448a34b871
qemu_src=qemu-ats/qemu-$qemu_version
qemu_bin=$qemu_src/build/qemu-system-riscv64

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

if [[ $action == qemu ]]; then
    tarball=$workspace/qemu-ats/qemu-$qemu_version.tar.xz
    mkdir -p -- "$workspace/qemu-ats"
    if [[ ! -f $tarball ]]; then
        # Download beside it and keep it only once it matches the pin.
        curl -fL -o "$tarball.part" "https://download.qemu.org/qemu-$qemu_version.tar.xz"
        echo "$qemu_sha256  $tarball.part" | sha256sum -c --quiet || {
            echo "the download does not match the pinned SHA-256" >&2; rm -f -- "$tarball.part"; exit 1;
        }
        mv -- "$tarball.part" "$tarball"
    fi
    echo "$qemu_sha256  $tarball" | sha256sum -c --quiet || {
        echo "$tarball does not match the pinned SHA-256" >&2; exit 1;
    }
    rm -rf -- "${workspace:?}/$qemu_src"
    tar -xf "$tarball" -C "$workspace/qemu-ats"
    cp -- "$script_dir/qemu-ats-probe/ats-probe.c" "$workspace/$qemu_src/hw/misc/"
    echo "system_ss.add(files('ats-probe.c'))" >>"$workspace/$qemu_src/hw/misc/meson.build"
    # The image has no development headers; add them in a derived image.
    printf 'FROM %s\nRUN apt-get update && apt-get install -y --no-install-recommends %s && rm -rf /var/lib/apt/lists/*\n' \
        "$image" "libglib2.0-dev libpixman-1-dev pkg-config python3-venv flex bison" |
        docker build -q -t "iommu-gate-qemu-build:$qemu_version" - >/dev/null
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e "BUILD_JOBS=${BUILD_JOBS:-4}" \
        --mount "type=bind,src=$docker_workspace,dst=/work" -w "/work/$qemu_src" \
        "iommu-gate-qemu-build:$qemu_version" sh -c \
        'dpkg-query -W &&
         ./configure --target-list=riscv64-softmmu --disable-docs --disable-tools \
            --disable-user --enable-werror && make -j"$BUILD_JOBS"' \
        2>&1 | tee "$workspace/logs/qemu-ats.log" | tail -n 3
    [[ -x $workspace/$qemu_bin ]] || { echo "no $qemu_bin; see logs/qemu-ats.log" >&2; exit 1; }
elif [[ $action == build ]]; then
    # The container sees only the workspace, so stage the sources into it.
    rm -rf -- "$workspace/sel4test/projects/iommu_gate"
    cp -r -- "$script_dir/iommu_gate" "$workspace/sel4test/projects/iommu_gate"
    mkdir -p -- "$workspace/sel4test/$build"
    "${container[@]}" "$image" sh -c \
        'cmake -G Ninja -DCROSS_COMPILER_PREFIX=riscv64-unknown-elf- \
            -C ../projects/iommu_gate/settings.cmake ../projects/iommu_gate &&
         ninja -j"$BUILD_JOBS"' \
        2>&1 | tee "$workspace/logs/$build.log"
else
    [[ -d $workspace/sel4test/$build ]] || {
        echo "No build at $workspace/sel4test/$build: run '$0 build $2' first" >&2; exit 1;
    }
    [[ -x $workspace/$qemu_bin ]] || {
        echo "No QEMU at $workspace/$qemu_bin: run '$0 qemu $2' first" >&2; exit 1;
    }
    # Slot numbers are fixed: they are the requester IDs the root task expects.
    cargo run --quiet --release --manifest-path "$script_dir/qemu-capture/Cargo.toml" -- \
        --log "$workspace/logs/$build-test.log" --timeout "${TEST_TIMEOUT:-120}" \
        --pass 'IOMMU_GATE: PASS' --fail 'IOMMU_GATE: FAIL' \
        --summary 'IOMMU gate: {passed}/{total} checks passed' --fail-line 'FAIL: ' \
        -- "${container[@]}" --init -i "$image" \
        "/work/$qemu_bin" -machine virt -cpu rv64 -nographic -m size=3072 -bios none \
        -device riscv-iommu-pci,addr=01.0 \
        -device edu,addr=02.0,dma_mask=0xffffffffff \
        -device edu,addr=03.0,dma_mask=0xffffffffff \
        -device ats-probe,addr=04.0 \
        -kernel images/iommu_gate-image-riscv-qemu-riscv-virt
fi
