# A buffer manager for Zircon

Status: the manager and 10 attacks on it, run in QEMU with 4 CPUs on x64 (KVM) and arm64 (emulated); timing code written, no board timed · Updated: 2026-12-22

A process that lends buffers to client processes without copying them, and
takes them back from a client that does not cooperate. Zircon cannot revoke a
handle, so the manager never lets one out: a client gets an address in its own
address space, and no system call turns a mapping back into a handle to its
VMO.

The client is taken to be hostile. It can make any system call, runs several
threads, passes handles to a confederate, and has a thread inside a system call
on the buffer at the moment it is taken back.

## How it works

Once per client, the manager allocates a region of its own inside a free region
that the client sends (`zx_vmar_allocate`), and closes the client's handle. All
its mappings go in there. The client can still destroy that region as a whole,
which harms only itself.

- **Page move**, the default (`Manager::hand`). Each client has one window: a
  VMO of its own, mapped for good. The pages of a buffer are always in the
  window of its owner. A step is one `zx_vmo_transfer_data` from one window to
  the next. The last owner's mapping and its unfinished system calls all lead to
  a window that is now empty, so there is nothing to wait for.
  With `LateAccess::Zeros` a late read sees zeros and a late write is thrown
  away. With `LateAccess::Faults` the manager also unmaps the empty window, so
  that a bug shows: 3 system calls per step instead of 1.
- **Mapped grant**, for memory that cannot move: contiguous, physical, uncached
  or pinned (`Manager::lend`). Each grant maps a fresh slice of the buffer. The
  take-back unmaps it, and **that does not return the buffer**: a system call
  that looked the mapping up earlier still holds the slice and can finish
  later. The buffer is back when `ZX_VMO_ZERO_CHILDREN` says that the slice is
  gone. If that has not come by the grant's deadline, the buffer is set aside,
  the client gets nothing more and its job is killed, and the manager goes on
  waiting for the signal. So take a buffer back some time before the deadline
  (`Manager::take_back`): at the deadline itself, a system call or a page fault
  that is at work on the buffer right then costs the client its life.
  **A map call that fails does not mean that the buffer is free either.** The
  kernel puts the mapping in place first, and the call can fail after that, when
  the client destroys its region at that moment. A system call that found the
  mapping in between holds the slice. So `Manager::lend` takes a failed grant
  back like any other, and gives the buffer to nobody before the signal.
- **Every grant has a deadline.** `Manager::poll` takes back what is overdue
  without asking.
- **Devices.** The manager does not pin buffers for devices. `enforces` tells
  whether an IOMMU stands behind a BTI, and says no to a stub.

A caller must know these rules, because the library cannot check them:

- No handle to a buffer or to a client's window, and nothing made from one, may
  go to a client. `Manager::window` and `Manager::region` exist for the tests.
- The manager is a process of its own. Code in the same process as a client
  protects nothing from it.
- No client may drive a bus master that no enforcing IOMMU confines.

## Contents

| Path | What |
|---|---|
| `manager/` | the library `buffer_manager`, about 550 lines with comments |
| `cases/` | the test: starts the clients and runs the cases; also the timing code |
| `client/` | the client process, which does what it is told, hostile things included |
| `wire/` | the messages between the two |
| `host/` | `run.sh` boots it in QEMU, `tally.py` counts, `mutants.py` breaks the manager |

## Run

It builds inside a Fuchsia checkout. It uses the checkout's own small userboot
test support (`//src/bringup/bin/userboot/tests`), so there is no component
framework: the kernel's first process starts the test, and nothing else runs.
Built and run at `6bf8761d8d4` (2026-10-17).

    cp -r buffer_manager <checkout>/local/zircon-buffers
    cd <checkout>
    mkdir -p out/zircon-buffers
    cat >out/zircon-buffers/args.gn <<END
    import("//boards/x64.gni")
    import("//products/bringup.gni")
    build_info_board = "x64"
    build_info_product = "bringup"
    compilation_mode = "balanced"
    include_clippy = false
    rbe_mode = "off"
    target_labels = [ "//local/zircon-buffers" ]
    END
    scripts/fx --dir out/zircon-buffers gen
    scripts/fx --dir out/zircon-buffers build \
        kernel.phys32/linux-x86-boot-shim.bin \
        obj/local/zircon-buffers/zircon-buffers.eng.zbi
    local/zircon-buffers/host/run.sh out/zircon-buffers \
        out/zircon-buffers/obj/local/zircon-buffers/zircon-buffers.eng.zbi logs 3
    local/zircon-buffers/host/tally.py --checks logs/*.log

`run.sh` uses the checkout's QEMU with 4 CPUs, under KVM on x64. A boot takes
about a minute, most of it in case 4. For arm64, `arm64` takes the place of
`x64` in `args.gn`, the shim is `kernel.phys_arm64/linux-arm64-boot-shim.bin`,
and `run.sh` wants `arm64` as its fifth argument. A boot there takes about 20
minutes (`LIMIT=3600` lets it).

## The cases

Each runs for page moves with zeros, page moves with faults, and mapped grants,
where they apply. A control is the same attack on a manager that leaves out the
rule in question. It has to get through, or the case has shown nothing.

| Case | Must hold | Control |
|---|---|---|
| 1. The last owner reads and writes its old address | a fault, or zeros; the next owner's data stays | no take-back |
| 2. `zx_process_read_memory` on itself, stalled across the step on a page that its own pager withholds | it reads zeros; or the signal stays away until the call ends | mapped grant without the wait: it reads the next owner's data |
| 3. The same with `zx_process_write_memory` | the next owner's data stays | it overwrites them |
| 4. Threads call `ZX_VMAR_OP_ZERO` on the range through 100,000 steps | no step damaged | some damaged |
| Writer. As 4, with a thread that reads and writes the range all the time, through 20,000 steps | no word goes either way | no take-back |
| 5. A read-only grant is made writable, or written by `zx_process_write_memory` | refused | the grant is mapped from a handle that may write: the system call then writes at once, and the client can make the mapping writable if it has the region's handle |
| 6. The client places a mapping or a region of its own where grants go | refused | the manager maps straight into the client's region: its unmap then fails and unmaps nothing |
| 7. A confederate makes the stalled call, and the client is killed | as 2; the buffer is set aside at the deadline | the client's death is taken for the return |
| 8. The client destroys the grant region | the unmap fails, the buffer comes back, the manager goes on | |
| 9. The client has the handle of its window | | it makes every move fail, so no client may have it |
| 10. The BTI is a stub | the manager does not call the link enforced | |
| Deadline | a silent client loses the buffer on time; one that holds on to it is killed | |
| Failed map. The client destroys its region in the middle of the map call, while its other threads work on what is mapped there; and the same with a slice that the test holds in place of such a call | nobody else gets the buffer before the signal | the failure is taken for the return: the slice reads the next owner's data |
| No pager | a job policy keeps a client from making the pager for case 2 | |
| DMA (x64, with QEMU's `edu`) | | a device behind a stub BTI writes into a buffer after it was unpinned and granted to somebody else |

At this revision the second half of case 9 differs from later kernels: a page
move into an uncached window works. Upstream refuses it since `9442f49a249`
(2026-11-25), because stale cache lines could then stand in for the data. The
test prints `DIFFERS` for it and does not count it as passed.

`host/mutants.py` breaks the manager in 15 places, one at a time, and checks
that a case aimed at that rule fails.

## What was run

At `6bf8761d8d4`, each boot with all the cases and their controls:

| | Boots | Result |
|---|---|---|
| x64, KVM, 4 CPUs | 10 | all cases held, every control showed its fault, but for the uncached half of case 9 |
| arm64, emulated (TCG), 4 CPUs | 3 | the same; without the DMA case |
| x64, with the check of `9442f49a249` added to that kernel | 3 | all cases held, the uncached half of case 9 too |

The result counts for that kernel only: run the cases again on every other one.
Each of the 15 broken managers was caught, one boot each on x64.

The race of the failed map was hit 10 times in every boot, which is where the
check stops. With the 15th broken manager, which takes the failure for the
return, 20 grants went out while the attacker's system call still held the
buffer, and in 10 of them it wiped what the next owner had written.

The arm64 control of case 4 damaged only 3 to 11 of 100,000 steps, so that case
says less there than on x64.

QEMU says nothing about the time a step takes on a board, nor about its caches.
`cases/src/timing.rs` is for a board: with
`userboot.test.next=bin/zircon_buffers_cases+timing` on the kernel's command
line it times each step, the next owner's first touch and a copy, from 4 KiB to
4 MiB, instead of running the cases. `run.sh` calls such a boot failed, since it
gives no summary of the cases.

When a page move fails and nothing tells whose fault it was, the manager blames
the last owner, which may be unjust; 3 such failures bar a client
(`Manager::move_pages`).

Not in the manager: a grant to several readers at once, pinning for a device,
and removing a client or a buffer.
