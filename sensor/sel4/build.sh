#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Build the sensor protection domains into Microkit images for the RSB-3720.
#
#   build.sh sdk   WORK   Microkit SDK for the RSB-3720, in WORK/microkit
#   build.sh image WORK   in WORK/out, sensor.img from rsb3720.system,
#                         two-sensors.img from two-sensors.system and
#                         three-sensors.img from three-sensors.system; in WORK/out/qemu-only,
#                         images for qemu.sh alone
#   build.sh faults WORK  after image, in WORK/out/faults, the images that
#                         qemu/faults.txt lists, for qemu.sh WORK faults
#   build.sh board-faults WORK
#                         after image, the images of board-faults.txt in
#                         WORK/out/board-faults, for the board
#   build.sh meter WORK   after image, in WORK/out/meter, images that measure on
#                         the board: costs.img from meter.system, load.img from
#                         load.system, and lateness.img and lateness-two.img,
#                         with a consumer that measures
#
# All steps run in the pinned seL4 build image. WORK holds the sources,
# a Rust toolchain of its own and the outputs; nothing is installed on the
# host. Environment: DOCKER_WORKSPACE (WORK as the Docker daemon sees it,
# if different), BUILD_JOBS.
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
sensor_dir=$(dirname -- "$script_dir")
# shellcheck source=../../kernel_architecture/sel4/pins.sh
source "$sensor_dir/../kernel_architecture/sel4/pins.sh"

microkit_rev=8780fab8699f5aeec109b21325ff37c741736b24 # Microkit 2.3.0
sel4_rev=6e7c3b733d296cfd88d5fbf635c96e447a882374     # seL4 16.0.0
toolchain=nightly-2026-08-21
board=rsb3720
config=debug
rust_sel4_rev=$(sed -n 's/^sel4 = .*rev = "\([0-9a-f]*\)".*/\1/p' "$script_dir/Cargo.toml")

usage() {
    echo "usage: $0 sdk|image|faults|board-faults|meter WORK" >&2
    exit 2
}
[[ $# -eq 2 ]] || usage
action=$1
mkdir -p -- "$2"
work=$(cd -- "$2" && pwd)
docker_work=${DOCKER_WORKSPACE:-$work}

# The container sees only WORK, at /work, so sources are staged into it.
container=(docker run --rm --user "$(id -u):$(id -g)"
    --mount "type=bind,src=$docker_work,dst=/work"
    -e HOME=/work/home -e RUSTUP_HOME=/work/toolchains/rustup -e CARGO_HOME=/work/toolchains/cargo
    -e PATH=/work/toolchains/cargo/bin:/usr/local/bin:/usr/bin:/bin
    -e RUSTUP_TOOLCHAIN=$toolchain -e "CARGO_BUILD_JOBS=${BUILD_JOBS:-4}")

fetch() { # url rev dir
    if [[ ! -d $work/$3/.git ]]; then
        git init -q "$work/$3"
        git -C "$work/$3" remote add origin "$1"
    fi
    git -C "$work/$3" fetch -q --depth 1 origin "$2"
    git -C "$work/$3" checkout -q --force --detach FETCH_HEAD
    git -C "$work/$3" clean -qfdx
}

sdk=/work/microkit/release/microkit-sdk-2.3.0

# Puts the sources where the container sees them.
stage() {
    [[ -x $work/microkit/release/microkit-sdk-2.3.0/bin/microkit ]] || {
        echo "No SDK in $work: run '$0 sdk $work' first" >&2
        exit 1
    }
    rm -rf -- "$work/src" && mkdir -p -- "$work/src" "$work/out"
    # -m: staged files are new, whatever their age. Cargo goes by time alone, so
    # after a change was undone it would keep the binary that still has it.
    tar -C "$(dirname -- "$sensor_dir")" --exclude=target -cf - sensor | tar -C "$work/src" -xmf -
}

# What the scripts in the container share.
helpers="
    RUST_SEL4_REV=${rust_sel4_rev:0:7}
    domains() { # artifact-dir cargo-option...
        dir=\$1; shift
        SEL4_INCLUDE_DIRS=$sdk/board/$board/$config/include \
            cargo build --release --locked --target-dir /work/target --artifact-dir \$dir \"\$@\"
    }
    pack() { # system-file image domain-dir...
        system=\$1 img=\$2; shift 2
        $sdk/bin/microkit \$system --search-path \"\$@\" --board $board --config $config \
            -r /work/out/\$img.txt -o /work/out/\$img.img
    }
"

# Images with a domain that goes wrong, or several: LIST names them, and the
# programs with the feature fault are in OUT/programs.
fault_images='
    # Two little-endian words, for PLAN in common/src/fault.rs.
    plan() { # fault event
        case $1 in
        none) n=0 ;; stop) n=1 ;; spin) n=2 ;; leave) n=3 ;; sleep) n=4 ;; flood) n=5 ;; stuck) n=6 ;; line) n=7 ;;
        close) n=8 ;; hasty) n=9 ;; transfers) n=10 ;;
        *) echo "no fault $1" >&2; exit 1 ;;
        esac
        python3 -c "import struct, sys
sys.stdout.buffer.write(struct.pack(\"<2I\", $n, $2))"
    }
    fault_images() { # list out domain-dir...
        list=$1 out=$2
        shift 2
        others="$*"
        grep "^[^#]" $list | while read -r name faults; do
            dir=/work/out/$out/$name programs=/work/out/$out/programs
            mkdir $dir
            [ ! -d $programs/$name ] || programs=$programs/$name
            set -- $faults
            while [ $# -gt 0 ]; do
                domain=$1 fault=$2 event=$3
                shift 3
                if [ $fault = liar ]; then
                    cp $programs/liar.elf $dir/$domain.elf
                    continue
                fi
                plan $fault $event >$dir/plan
                aarch64-linux-gnu-objcopy --update-section .fault=$dir/plan \
                    $programs/$domain.elf $dir/$domain.elf
            done
            pack three-sensors.system $out/$name $dir $others
        done
    }
'

case $action in
sdk)
    fetch https://github.com/seL4/microkit.git "$microkit_rev" microkit
    fetch https://github.com/seL4/seL4.git "$sel4_rev" seL4
    git -C "$work/microkit" apply "$script_dir/microkit-rsb3720.patch"
    cp -- "$sensor_dir/../kernel_architecture/sel4/boards/rsb3720.dts" \
        "$work/microkit/custom_dts/rsb3720.dts"
    mkdir -p -- "$work/home"
    "${container[@]}" -w /work/microkit "$image" sh -ec "
        if ! command -v rustup >/dev/null; then
            curl -sSf https://sh.rustup.rs -o /work/home/rustup-init.sh
            sh /work/home/rustup-init.sh -y --no-modify-path --profile minimal \
                --default-toolchain $toolchain
        fi
        rustup toolchain install $toolchain --profile minimal --component rust-src \
            --target aarch64-unknown-none --target x86_64-unknown-linux-musl
        python3 build_sdk.py --sel4 /work/seL4 --boards $board --configs $config \
            --skip-docs --skip-tar --gcc-toolchain-prefix-aarch64 aarch64-linux-gnu
    "
    ;;
image)
    stage
    "${container[@]}" -w /work/src/sensor/sel4 "$image" sh -ec "$helpers"'
        domains /work/out --workspace --exclude pd-flood --exclude pd-liar --exclude pd-meter
        domains /work/out/qemu-only -p pd-i2c-imx --features byte-time
        domains /work/out/qemu-only -p pd-tmu --features stand-in
        # In place of the PCF8591 driver, in a system file that ships.
        domains /work/out/qemu-only/flood -p pd-flood
        mv /work/out/qemu-only/flood/flood.elf /work/out/qemu-only/flood/pcf8591.elf
        # pd-common waits on the input endpoint by slot number, which neither
        # the SDK nor sel4-microkit exports: confirm each still uses slot 1.
        # A text match, so a rename upstream stops the build too. Once either
        # exports the constant, use it and drop its check. The text comes
        # first: a glob for the files can match more than one checkout in a
        # CARGO_HOME that persists across builds.
        confirm() { # text file...
            t=$1; shift
            grep -qsF "$t" "$@" || {
                echo "could not confirm the Microkit input endpoint is in slot 1 (checked $*):" \
                    "change INPUT in common/src/lib.rs if it has moved" >&2
                exit 1
            }
        }
        confirm "PD_INPUT_CAP_IDX: u64 = 1;" /work/microkit/tool/microkit/src/capdl/builder.rs
        confirm "INPUT_CAP: sel4::cap::Endpoint = sel4::Cap::from_bits(1);" \
            /work/toolchains/cargo/git/checkouts/rust-sel4-*/"$RUST_SEL4_REV"/crates/sel4-microkit/base/src/ipc.rs
        pack rsb3720.system sensor /work/out
        pack two-sensors.system two-sensors /work/out
        pack three-sensors.system three-sensors /work/out
        pack three-sensors.system qemu-only/three-sensors /work/out/qemu-only /work/out
        pack three-sensors.system qemu-only/flood \
            /work/out/qemu-only/flood /work/out/qemu-only /work/out
    '
    echo "Images: $work/out/"{sensor,two-sensors,three-sensors}.img
    ;;
faults)
    [[ -f $work/out/qemu-only/i2c-imx.elf ]] || {
        echo "No $work/out/qemu-only/i2c-imx.elf: run '$0 image $work' first" >&2
        exit 1
    }
    stage
    # A domain that goes wrong is built with the feature fault. All others in
    # its image are those of out/qemu-only/three-sensors.img.
    "${container[@]}" -w /work/src/sensor/sel4 "$image" sh -ec "$helpers$fault_images"'
        out=/work/out/faults
        rm -rf $out
        domains $out/programs --workspace --exclude pd-flood --exclude pd-meter \
            --features pd-common/fault,pd-i2c-imx/byte-time,pd-tmu/stand-in
        fault_images qemu/faults.txt faults /work/out/qemu-only /work/out
    '
    echo "Images: $work/out/faults"
    ;;
board-faults)
    [[ -f $work/out/timer.elf ]] || {
        echo "No $work/out/timer.elf: run '$0 image $work' first" >&2
        exit 1
    }
    stage
    # As faults, but the other domains are those of three-sensors.img, and nothing
    # stands in for a byte's time on the bus or for the thermal unit.
    "${container[@]}" -w /work/src/sensor/sel4 "$image" sh -ec "$helpers$fault_images"'
        out=/work/out/board-faults
        rm -rf $out
        domains $out/programs --workspace --exclude pd-flood --exclude pd-meter --features pd-common/fault
        domains $out/programs/pcf8591-nobody -p pd-i2c-imx -p pd-pcf8591 \
            --features pd-common/fault,pd-common/nobody
        fault_images board-faults.txt board-faults /work/out
    '
    echo "Images: $work/out/board-faults"
    ;;
meter)
    [[ -f $work/out/timer.elf ]] || {
        echo "No $work/out/timer.elf: run '$0 image $work' first" >&2
        exit 1
    }
    stage
    # Built apart, so that the feature meter reaches no program that ships.
    "${container[@]}" -w /work/src/sensor/sel4 "$image" sh -ec "$helpers"'
        out=/work/out/meter
        rm -rf $out
        domains $out/programs -p pd-timer -p pd-i2c-imx -p pd-framer -p pd-meter \
            --features pd-common/meter,pd-common/nobody
        mkdir $out/lateness $out/load
        mv $out/programs/hammer.elf $out/programs/observer.elf $out/load
        # As it ships but for one address.
        domains $out/load -p pd-i2c-imx --features pd-common/nobody
        mv $out/programs/lateness.elf $out/lateness/consumer.elf
        pack meter.system meter/costs $out/programs
        pack load.system meter/load $out/load /work/out
        pack three-sensors.system meter/lateness $out/lateness /work/out
        pack two-sensors.system meter/lateness-two $out/lateness /work/out
    '
    echo "Images: $work/out/meter"
    ;;
*) usage ;;
esac
