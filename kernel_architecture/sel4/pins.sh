# Upstream pins shared by the seL4 scripts in this directory.
manifest=ed9334e4f7f2b4eb2fe8fba0338e677ce35d8ec2
image=trustworthysystems/sel4@sha256:ec5e639ed64c3033e86d90188aebf16a41933fd801f772a3da35ff77c6885c5d
# seL4's own fixes to its multicore lock and interrupts, made after the kernel that the manifest
# pins, and only those that a kernel for several cores needs (see README.md). In this order.
kernel_smp_fixes=(
    75edb237e27be40ea8b2698485133b80e92b67a1  # RISC-V: a core can lose a wake-up
    75e882b21e212b8afdb3e07cf15d7854be322fe8  # the last one does not apply without it
    a95bf634d096814cb3df49d5999d1031fa965e00  # nor without this
    828de76c59d84ffb2ef06fbaec2834c644ae8a79  # a core can run in the kernel without its lock
)
