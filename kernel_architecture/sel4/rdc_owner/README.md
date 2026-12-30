# An owner for the i.MX 8M Plus's RDC on seL4

Status: 41/41 checks on an RSB-3720 in each of 3 runs, and 8 systems broken on purpose all caught; no write seen after a close in 16,000 transfers cut short; on QEMU, which has no RDC, it refuses to start · Updated: 2026-12-30

The i.MX 8M Plus has no IOMMU, so a device that does DMA reaches all of
memory, and so does its driver. The chip does have a region filter, the RDC
(Resource Domain Controller). It can keep a device out of memory if someone
trusted owns it: whoever can write its registers can undo everything. This is
that owner, a small process that alone holds the RDC, and an untrusted SD card
driver to test it with.

## Run

Uses the workspace and pins of `sel4test.sh`; prepare it once:

```sh
bash sel4test.sh prepare /tmp/sel4-work
bash rdc_owner.sh host /tmp/sel4-work     # the logic, against a model of the registers
bash rdc_owner.sh build /tmp/sel4-work    # the image for the RSB-3720
bash rdc_owner.sh test /tmp/sel4-work     # on QEMU: the owner must refuse to start
WATCH=1 bash rdc_owner.sh build /tmp/sel4-work        # measures transfers in progress
BREAK=slot-29 bash rdc_owner.sh build /tmp/sel4-work  # an owner with a fault put in
```

QEMU 10.0.11 has no model of the RDC: its registers read as 0 there. The test on
QEMU shows only that the owner notices and that no driver is started. Everything
else needs the board.

The image is a raw binary whose first byte belongs at the elfloader's entry point
(`readelf -h build-rdc-owner/elfloader/elfloader`). The SD controller and the
card are used as U-Boot left them, so let U-Boot read the card first:

```text
mmc dev 1
mmc read 0x60000000 0xf500 8
loady <entry point>
go <entry point>
```

The card is only read. Two places on it matter: 128 blocks from `0xF500` on have
to hold data, and block `0x12000` has to hold zeros (`CARD_DATA` and
`CARD_ZEROS` in `src/root.h`). The root task stops if they do not.

The end is `RDC_OWNER: PASS`, `FAIL` or `REFUSED`. Kernel lines about a null cap,
an invalid slot or a failed retype come from the checks that try to name what
they do not hold, and are expected.

## Who holds what

| Process | Holds | Trusted |
|---|---|---|
| Root task | all other memory; the originals of the buffers and of the SD controller's page. It decides which memory a device gets, and it is the owner's manager | yes |
| Owner (`owner.c`, `rdc.c`) | the only capabilities to the RDC's page and to the CSU's, which decides who may reach the RDC; its endpoint | yes |
| Driver (`driver.c`) | the SD controller's page, a buffer, a page for its descriptor table, an endpoint to the owner, to call only | no |

The root task splits the untyped memory that covers the 2 pages down to them and
deletes each piece on the way, so that nobody can make a second capability.

**At start** the owner checks the RDC's version, and that no bus master is in a
domain where it should not be. It then closes to every domain but the CPU's: all
112 peripheral slots, the RDC's own among them; 11 memory ports; and all of DRAM.
It reads every register back. If one differs, it closes everything again and
grants nothing until the next reset. The root task asks for the result, puts the
SD controller into a device domain, and only then starts the driver.

**Calls** go to one endpoint, and the badge says who is calling (`owner_protocol.h`).
Only the owner may receive there. A driver that could would be handed the
manager's next call, and could answer that a buffer is closed when it is not:

| Call | Manager | A device's driver |
|---|---|---|
| Put a bus master into a device domain, for good | yes | no |
| Open a buffer: whole pages, inside the memory set aside for devices, not open already, to domain 2 or 3, for reading, writing or both | yes | no |
| Close a buffer | yes | no |
| Retire a domain: close its buffers and open no more to it | yes | no |
| Compare all registers with what they should be | yes | no |
| Read the violations | all of them, and may clear them | those of its own domain |

At most 7 buffers are open at a time, for all devices together. The RDC has 8
regions for DRAM, and one of them keeps the rest closed.

## Checks

A refused transfer looks like a good one to the SD controller. So a check looks
at memory and at the RDC's record of what it refused, and each refusal has a
counterpart that must land.

| Check | Expected |
|---|---|
| Transfer into a buffer before it is open, while open, and after the close | refused, lands, refused |
| The page behind it meanwhile, and once that is the open one | refused, lands |
| A transfer that runs over the buffer's end | lands up to the end and no further |
| 7 buffers at once, with a closed page behind each; an 8th | 7 land, 7 are refused; the 8th is not opened |
| A descriptor table (ADMA2) in an open page | the data arrives |
| A write to that page, open for reading only | refused |
| A descriptor that points to closed memory | the data is refused |
| The table in closed memory | the fetch is refused, and the open buffer gets nothing |
| The owner's code, the root task's memory, a page table of the kernel, the kernel's image | refused; the first 3 also looked at, and unchanged |
| On-chip RAM and 9 more memory ports | refused, each on record at the region that closes that port |
| Zeros aimed at the RDC's own registers, and at the CSU's | the controller reports an error, the registers are as before, closed memory is still closed |
| The driver makes the manager's 6 calls | all refused, without effect |
| It tries to receive at the owner's endpoint | a capability fault |
| It asks for violations | sees its own domain's; the other domain's driver would see none of them |
| A caller with no badge, or an unknown one | refused |
| 13 requests to open with a bad address, length, domain or right, and 8 other bad calls | refused, each with its own error |
| The driver reads the RDC's addresses | faults |
| Capabilities, counted slot by slot | 3 in the driver, none to the RDC; 4 in the owner |
| The root task asks for the RDC's page again | cannot be made |
| The CPU's cached view of a filled buffer | the device's data once it is invalidated. How much was stale before is printed, not checked: all 1,024 words in each run |
| The device is stopped in the middle of a transfer, its buffer still open | says it is idle, and writes no more |
| The device is taken from the driver | the driver faults at its registers |
| A domain is retired while its device runs on | the device finishes, and the rest of its data goes nowhere |

The host tests run `rdc.c` against a model of the registers: 23,512 checks, among
them registers that do not take a value, and 20,000 random calls after each of
which every page has exactly the rights that the accepted calls gave it.

**Broken systems.** `BREAK` puts one fault into the owner or, for the last, into
the root task that starts the driver, and some check has to fail:

| Fault | Caught on the board by | By the host tests |
|---|---|---|
| `slot-29`: the RDC's own slot left open | the device wipes the RDC's registers, and then reaches closed memory | yes |
| `dram-open`: the region that closes DRAM left off | 7 checks of closed memory; then the device writes over the owner's code, and the run goes silent | yes |
| `ports-open`: the other ports left open | on-chip RAM | yes |
| `no-close`: a close that only says it closed | the closed buffer, and the owner's own comparison | yes |
| `any-caller`: any badge is taken for the manager's | the driver's calls | no: not in `rdc.c` |
| `page-too-long`: a buffer opened one page too long | the page behind it | yes |
| `any-right`: a buffer always opened for writing | the descriptor table's page | yes |
| `driver-receives`: the driver's endpoint to the owner has every right | the try to receive | no: not in `rdc.c` |

## A transfer in progress

What happens to a transfer that is running when its buffer closes? The manual
does not say. The image built with `WATCH=1` measures it. The device fills 64
KiB, upwards, in bursts of 64 bytes. The owner follows it, closes the buffer at a
random moment, reads the register back, and keeps looking at the memory behind
the device's position for 5 ms, which is longer than the rest of the transfer
takes. Three runs:

| | Transfers | Seen |
|---|---|---|
| Control: not closed | 600 | data goes on arriving in all 600 |
| Closed on the way | 12,000 | all cut short. No write was seen after the first look at memory, which ended at most 2.4 µs after the read-back |
| Closed, then opened again 0.5 ms later | 600 | the old transfer went on into the buffer in all 600 |
| Device stopped first, buffer still open | 3,000 | no write was seen after the controller said that it was idle |

A fourth run, after the endpoint's rights were corrected, gave the same: 4,000 more
cut short, 542 of them with a burst as described below.

So the close took effect at once, in the middle of a transfer, and the device did
not notice. **That none was seen is not a promise that there is none.** It is one
device with short bursts, on an idle bus. And in 1,602 of the 12,000 a burst of 64
bytes arrived between the owner's last look before the close and its first look
after it, so it may have come just before the close or just after. Therefore:

**Taking a buffer back**, in this order:

1. Take the device's page away from the driver, by revoking its capability.
   Otherwise the driver can start the device again.
2. Stop the device: reset its command and data logic, stop the card.
3. See that it is idle.
4. Close the buffer. The owner reads the register back before it answers.
5. Invalidate the CPU's caches over the buffer.
6. Hand the memory on.

A close alone does not free the memory for the same domain: the device may still
be running, and would write into the next buffer that is opened there. The owner
cannot stop a device, since it holds none. **If the device does not become idle
in step 3, retire its domain.** The owner closes the domain's buffers and opens
none to it again before the next reset. The CPU can have the memory back by the
measurement above, without a promise; no device in that domain gets any.

## Costs

From the manager's call to its answer, on the 8 MHz counter, so in steps of
125 ns. 1,000 samples in each of 6 runs; the lowest and highest of the 6:

| Call | Median | 99% | Longest |
|---|---|---|---|
| One that does nothing | 0.75–0.88 µs | 3.1–3.4 µs | 3.5–3.8 µs |
| Open | 2.75 µs | 2.88 µs | 2.9–5.3 µs |
| Close | 2.1–2.3 µs | 2.25 µs | 2.4–4.6 µs |
| Compare all registers | 79.4 µs | 79.8 µs | 79.9–80.0 µs |

The size of a buffer does not matter to the RDC. Taking back 1 MiB in the middle
of a transfer, once in each run: 1.8 to 2.1 µs to take the device from the driver,
4.4 to 6.9 µs to stop it, 4.9 to 5.1 µs to close the buffer, and 247 to 249 µs to
invalidate the caches, which is nearly all of it.

## Not covered

- **Other bus masters.** Only the SD controller was tried here, and the owner
  agrees to assign only the 2 controllers for SD and eMMC. Every other master
  stays in the CPU's domain and reaches everything, so its driver has to be
  trusted. For another one, first find which slot is really its own, and measure
  how it behaves when its buffer closes.
- **2 domains for devices.** There are 4; the CPU has one and the firmware puts
  the Cortex-M7 into another. Devices in one domain can reach each other's
  buffers.
- **7 buffers**, whole pages, each in one piece.
- **The CPU.** All its cores are in one domain that reaches everything. There the
  kernel's page tables decide, and the RDC knows nothing of processes.
- **Interrupts.** The RDC does not filter them, and it raises none for a
  violation: the manager has to ask. A region keeps only its first violation
  until it is cleared, and a buffer's record may still be that of the buffer
  before it.
- **The audio block's memory**, 2 ports. Touching their registers while the block
  has no power stops the whole bus, so they are left alone, and as the firmware
  leaves them they are open to every device. While the block is off, a hostile
  driver that aims its device there can presumably stop the bus, and so the board;
  that was not tried. While it is on, the device reaches that memory. To close
  both holes the owner has to learn to power the block.
- **The port of the QSPI flash** is closed, but was not tried, since a flash chip
  is behind it.
- **Lock bits.** None is set. A lock would keep out whoever got hold of the page,
  and would not stop the owner's mistakes; which locks would be needed was not
  worked out.
- **The Cortex-M7.** Its domain is closed as well, but nothing ran on it.
- **A device that reads memory while its buffer closes.** In every measurement the
  device was writing. Its reads, of descriptors, were tried only at the start of a
  transfer.
- **Load.** The bus was idle but for the test. A driver can keep the owner busy
  with calls, since nothing limits their rate.
- **Firmware.** This works with the board's 2021 firmware, which leaves the RDC
  open to the normal world. Newer versions lock it away, so this cannot work
  there.
