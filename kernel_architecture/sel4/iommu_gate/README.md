# DMA isolation gate on QEMU RISC-V

Status: 35/35 checks pass on QEMU 10.0.11 built with an ATS test device; emulated IOMMU only, no hardware · Updated: 2026-12-10

A seL4 root task that programs QEMU's RISC-V IOMMU (`riscv-iommu-pci`) and
drives two QEMU `edu` devices as untrusted bus masters. It checks whether a
device can read, write or deliver an interrupt outside what it was granted,
whether it can reach the IOMMU's own structures, whether a revoked grant is
really gone, and whether a grant's deadline takes the page back from a device
that does not stop. Checks 26 to 31 give the second device to an untrusted
driver in a process of its own, which holds no capability but its endpoint.
The last checks send the IOMMU address translation requests as a PCIe
device with ATS would, though not over a PCIe link (see Limits).

## Run

Uses the workspace and pins of `sel4test.sh`; prepare it once:

```sh
bash sel4test.sh prepare /tmp/sel4-work
bash iommu_gate.sh qemu /tmp/sel4-work
bash iommu_gate.sh build /tmp/sel4-work
bash iommu_gate.sh test /tmp/sel4-work
```

`qemu` builds QEMU 10.0.11 with the ATS test device (`qemu-ats-probe/`) into
`qemu-ats/` in the workspace, once. It downloads the release tarball, checks
its pinned SHA-256, and builds in a container derived from the pinned seL4
image with the development headers added, which needs the network. The
image's own QEMU, Debian's 10.0.11, ran the first 31 checks until
2026-12-10; the self-built one passes them too.

`build` copies this directory into the workspace, because the container sees
only the workspace. The test saves the complete serial log to
`logs/build-iommu-gate-test.log`. It passes only when the log contains the
success marker, a non-empty summary with every check passed, and no `FAIL:`
line. Early exit, failure and timeout return nonzero. Overrides:
`DOCKER_WORKSPACE` and `BUILD_JOBS` as for `sel4test.sh`, and `TEST_TIMEOUT`,
default 120 seconds.

QEMU configuration (`iommu_gate.sh`): `virt` without AIA, `rv64`, 1 hart,
3072MiB, `riscv-iommu-pci` at 00:01.0, `edu,dma_mask=0xffffffffff` at
00:02.0 and 00:03.0, and `ats-probe` at 00:04.0. The wide DMA mask lets a device emit full physical
addresses, as a hostile driver would. The deadline checks read the time from
the machine's own goldfish RTC at `0x101000`.

## Checks

Refusal is judged two ways: the target memory is unchanged, and the IOMMU
fault queue holds records with the expected cause and requester ID, and the
expected address where the cause carries one (context and MSI-table faults
report none). QEMU writes several records per refused transfer (16 per 64
bytes); every record must match. Permitted transfers must leave the fault
queue empty.

| Check | Expected result |
|---|---|
| Write while the device directory is Off | refused, cause 256 |
| Device with no context, aimed at the other device's granted IOVA and at its physical page | refused, cause 258; page unchanged |
| Read through a read-write mapping | permitted, no fault |
| Write back through the same mapping | data arrives, no fault |
| Write to another page's physical address | refused, cause 15; page unchanged |
| Write to an unmapped IOVA | refused, cause 15 |
| Read of another page, then write-out to a mapped page | refused, cause 13; nothing copied |
| Write through a read-only mapping | refused, cause 15; page unchanged |
| Read through a read-only mapping | permitted |
| Second device, given its own domain with its own page at the first device's grant IOVA | each device reaches its own page |
| Second device writing to an IOVA mapped only for the first | refused, cause 15; page unchanged |
| Write after unmap, `IOTINVAL.VMA` and `IOFENCE.C` | refused, cause 15 |
| Read after the same revocation | refused, cause 13; nothing copied |
| MSI to the interrupt file the device was granted | delivered |
| MSI to an interrupt file with no MSI page-table entry | refused, cause 262 |
| MSI addressed to the delivery target's physical address | refused, cause 15 |
| Write to the device's own context in the device directory | refused, cause 15; context unchanged |
| Write to the IOMMU command queue | refused, cause 15; queue unchanged |
| Write to the device's own page-table root | refused, cause 15; table unchanged |
| Read of the device's own context, then write-out to a mapped page | refused, cause 13; nothing copied |
| Grant with a 1 s deadline, device write | lands before the deadline, no fault |
| Grant with a 20 ms deadline, device write that edu starts 100 ms later | still pending at the deadline |
| Abort: unmap, `IOTINVAL.VMA`, `IOFENCE.C` | done while the transfer is still pending |
| The device's late write, after the page holds its next owner's data | refused, cause 15; the new data intact |
| The same for a late read, then write-out to a mapped page | refused, cause 13; nothing of the new data copied |
| Driver process started with the second device | it calls the owner from its own address space |
| The driver lists every capability in its CSpace | exactly one: its endpoint |
| The driver's device reads, then writes back, its grant | data arrives, no fault |
| The driver's device writes its own context, the command queue and its page-table root | each refused, cause 15; unchanged |
| The driver's device reads the owner's secret page, then writes it out | refused, cause 13; nothing copied |
| The owner revokes the driver's grant without asking it; the driver's device writes | refused, cause 15; page unchanged |
| The IOMMU's capabilities | ATS implemented, so only the device context can refuse a request |
| Translation request (ATS) for the device's own read-write grant, `EN_ATS` clear | refused, cause 260, transaction type 8 (ATS request), the IOVA reported; no address returned |
| The same request with `EN_ATS` set, for an address inside the page | the page's physical address returned, read and write: the control |
| The same request with `EN_ATS` cleared again | refused as before |

The first check runs before the directory exists. 00:02.0 then gets a
domain (read-write, read-only and scratch pages); 00:03.0 has no context
until the two domain-separation checks, when it gets a domain of its own.

Checks 17 to 20 aim the device at the structures that confine it. Check 5
already covers the class (no mapping, no access), but these are the targets
that matter on silicon: a device that could rewrite its own context or page
table could grant itself anything. The device's buffer holds a known pattern
first, so a write that landed would show.

## Owner and driver

Whatever programs the IOMMU decides what every device can reach, so it
belongs to the trusted computing base; a driver does not. In checks 26 to 31
the root task keeps the IOMMU's registers, tables and all memory, and the
second device goes to an untrusted driver, `src/driver.c`, loaded from a CPIO
archive into an address space of its own. The driver commands its device as
a hostile driver would: transfers to any bus address.

- The owner maps the device's register page into the driver, but keeps the
  frame capability behind the mapping. It deletes the CNode, VSpace and ASID
  pool capabilities that sel4utils gives every process before the driver
  runs, and its TCB capability once the driver has started: the driver's
  runtime names its thread with that capability at startup. The driver then
  lists its own CSpace with `seL4_DebugCapIdentify` and finds one
  capability, its endpoint. With no untyped memory, frame or VSpace
  capability it cannot map anything, the IOMMU's registers and tables
  included.
- Its device can use the grant the owner made, and nothing else: the
  IOMMU's structures and the owner's memory are refused as they were for the
  owner's own transfers.
- The owner revokes the grant without asking the driver, and the driver's
  next transfer is refused.

Mutants checked on 2026-10-03, each failing at the check aimed at it: the
IOMMU's register page given to the driver (it shows up in the driver's list
at `0x40000000`); the ASID pool left in the driver's CSpace; the device's own
context page mapped into its domain; and no revoke.

## Address translation requests

A PCIe device with ATS asks the IOMMU to translate an IOVA and keeps the
answer, a physical address, in its own translation cache. It then sends
requests marked as translated, which the IOMMU does not check again. A
device that may do this holds addresses the owner cannot revoke without its
cooperation (an `ATS.INVAL` the device must honour), which is exactly what
a grant's deadline must not depend on. `iommu_domain_attach` therefore
leaves `EN_ATS` clear, and checks 32 to 35 show that the IOMMU then refuses
the requests.

No QEMU device can send one to the RISC-V IOMMU: QEMU 10.0 has no PCI
interface for it, and the one later releases add, `pci_ats_request_translation`,
the RISC-V IOMMU model does not implement. The model handles a request as a
translation with no access flags and refuses it, cause 260, when `EN_ATS` is
clear. `qemu-ats-probe/ats-probe.c` is a small PCI device that makes exactly
that call for an IOVA it is given and reports the answer. It ignores the
PCIe ATS capability, which it does not have: a device that breaks the rules
is what the IOMMU must refuse. The control, with `EN_ATS` set for the probe's
domain and nowhere else, shows that the probe works and that the bit is
what refuses it: the same request then returns the page's physical address.

Mutants checked on 2026-12-10, each failing the run at the check aimed at it
and only there: every context published with `EN_ATS` set, and the change
of `EN_ATS` made without reloading the cached context.

## Deadlines

Every grant carries a deadline, and expiry takes the page back without the
device's cooperation. QEMU's `edu` performs a transfer in one piece about
100 ms (virtual clock) after its command, whatever happens meanwhile, so a
transfer started under a grant with a 20 ms deadline is still pending when the
deadline passes: a device that ignores the revoke. The manager then runs the
return sequence (unmap, `IOTINVAL.VMA`, `IOFENCE.C`) and gives the page to its
next owner, and the device's transfer runs afterwards and must be refused.
Before the late transfer starts, the device has used the grant once, so the
IOMMU holds a cached translation: without the `IOTINVAL.VMA` in the abort, the
late write lands. QEMU models no caches, so the sequence has no cache
maintenance step.

Mutants checked on 2026-10-03, each failing the run at the check aimed at it:
the abort without IOTLB invalidation; no abort before a late write; no abort
before a late read; a deadline longer than the device takes; and the device's
own context page mapped into its domain.

The log also records one observation that is not a check: after the leaf is
cleared **without** IOTLB invalidation, a device write still lands, because
QEMU keeps the cached translation. The revocation checks therefore exercise
the invalidation itself, not merely the page-table edit.

## Implementation

- `riscv_iommu.c`: one-level device directory with extended device contexts,
  first-stage Sv39 translation, second stage Bare, one PSCID per domain.
  Command and fault queues are polled. Every context change is followed by
  `IODIR.INVAL_DDT`, every page-table change by `IOTINVAL.VMA`, and each by
  an `IOFENCE.C` with PR and PW set that writes a completion word. Leaf PTEs
  preset A and D because hardware A/D update is not enabled. MSI translation
  uses a flat MSI page table in basic mode.
- `pci.c`: ECAM access for bus 0 function 0, BAR0 placement in the 32-bit
  window, bus mastering, and 64-bit MSI capability programming.
- `edu.c`: identification, DMA engine (a transfer can be started and left
  running) and interrupt trigger.
- `ats_probe.c`: the ATS test device's registers: send a request, read the
  answer.
- `driver.c`, `driver_protocol.h`: the untrusted driver process and its
  messages to the owner.

Whatever holds the IOMMU registers and tables decides what every device
behind it can reach, so that code belongs to the trusted computing base.

## Limits

- This is QEMU's device model, not hardware. QEMU models no caches, so cache
  maintenance before a buffer is returned is untested, and IOTLB behaviour is
  QEMU's. QEMU executes commands synchronously, so it cannot show whether the
  `IOFENCE.C` wait or its PR/PW ordering is needed; only the `IOTINVAL.VMA`
  is shown to matter. Requests still in flight before the IOMMU would need
  an interconnect-level flush, which is not done.
- Only the second device has an untrusted driver. The root task still drives
  the first device itself in checks 1 to 25, and the driver follows the
  owner's commands, so it shows what a hostile driver could reach, not how it
  would choose its attempts.
- A deadline abort is shown against a transfer that has not started. `edu`
  performs each transfer in one piece, so a transfer already in progress
  across the revoke, half before and half after, cannot be shown.
- The deadline is polled against the RTC in the single task. A manager with
  other work would take an alarm interrupt instead, as the zero-copy handoff
  does.
- No PCIe switch: peer-to-peer routing and ACS are not modelled.
- ATS is shown refused only as QEMU's model handles a request. Requests
  marked as translated, page requests (PRI) and `ATS.INVAL` are not
  modelled, and the probe calls the model directly rather than over a PCIe
  link.
- `qemu-ats-probe/ats-probe.c` is BSD-3-Clause, but it is only useful built
  into QEMU, and a QEMU built with it is under the GPL, version 2, as QEMU
  as a whole is.
- The derived build image installs its packages from Debian at build time,
  unpinned; the versions of every package in it go into the build log.
- MSI delivery targets are RAM pages standing in for interrupt files. AIA is
  off because the seL4 platform uses the PLIC, so no IMSIC receives them.
  MRIF mode is untested.
- Requester IDs are limited to bus 0 and, with a one-level directory, to
  values below 64.

## Sources

- [RISC-V IOMMU Architecture Specification](https://github.com/riscv-non-isa/riscv-iommu),
  version 1.0: registers, device context, command and fault queues, MSI
  page tables.
- QEMU 10.0.11 [`hw/riscv/riscv-iommu.c`](https://github.com/qemu/qemu/blob/v10.0.11/hw/riscv/riscv-iommu.c),
  [`hw/riscv/riscv-iommu-bits.h`](https://github.com/qemu/qemu/blob/v10.0.11/hw/riscv/riscv-iommu-bits.h),
  [`hw/misc/edu.c`](https://github.com/qemu/qemu/blob/v10.0.11/hw/misc/edu.c)
  and [`hw/riscv/virt.c`](https://github.com/qemu/qemu/blob/v10.0.11/hw/riscv/virt.c):
  reset state, context caching, fault reporting, `edu` DMA and MSI
  behaviour, and the memory map. `riscv_iommu_translate` in the first is
  where a request with no access flags is taken as an ATS request.
- The QEMU 10.0.11 release tarball, pinned by SHA-256 in `iommu_gate.sh`.
  Before the pin was written, its signature was checked against the QEMU
  release key that [qemu.org/download](https://www.qemu.org/download/) names,
  `CEACC9E15534EBABB82D3FA03353C9CEF108B584`, fetched from keys.openpgp.org.
  Checked again on 2026-12-10 with GnuPG 2.4.7:

  ```console
  $ sha256sum qemu-10.0.11.tar.xz
  22e410fe784021c535756350a811ee78ae71356546ff90f5418493448a34b871  qemu-10.0.11.tar.xz
  $ gpg --verify qemu-10.0.11.tar.xz.sig qemu-10.0.11.tar.xz
  gpg: Signature made Fri 26 Jun 2026 05:13:16 PM PDT
  gpg:                using RSA key CEACC9E15534EBABB82D3FA03353C9CEF108B584
  gpg: Good signature from "Michael Roth <michael.roth@amd.com>" [unknown]
  gpg: WARNING: This key is not certified with a trusted signature!
  gpg:          There is no indication that the signature belongs to the owner.
  Primary key fingerprint: CEAC C9E1 5534 EBAB B82D  3FA0 3353 C9CE F108 B584
  ```

  The warning means only that no key of the checker's vouches for this one;
  that it is QEMU's release key rests on the fingerprint qemu.org publishes.
