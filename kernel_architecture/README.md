# Kernel architecture

seL4 tooling, in `sel4/`:

- a pinned seL4test build and QEMU runner ([instructions](sel4/sel4test_build_instructions.md));
- the [IOMMU gate](sel4/iommu_gate/README.md), a root task that tests DMA and
  MSI confinement through QEMU's RISC-V IOMMU;
- a [zero-copy buffer handoff](sel4/zero_copy/README.md): a buffer manager
  lends frames to clients and revokes them, with the cost per handoff
  counted by the kernel and revocation on a deadline;
- an [owner for the i.MX 8M Plus's RDC](sel4/rdc_owner/README.md), the chip's
  region filter: it keeps an untrusted driver's device inside its buffers, on
  a chip without an IOMMU;
- [`qemu-capture`](sel4/qemu-capture/README.md), which runs those tests in
  QEMU, keeps their output and decides their verdicts;
- device-tree overlays for boards in `sel4/boards/`.

Zircon code, in `zircon/`:

- a [buffer manager](zircon/buffer_manager/README.md): lends buffers to clients
  without copying them, and takes them back from a client that does not
  cooperate, with a test that attacks it.
