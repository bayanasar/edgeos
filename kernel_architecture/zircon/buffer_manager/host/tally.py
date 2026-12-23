#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Counts the checks in the logs of several boots, one row per case and construction.

    tally.py [--checks] <log>...

A case counts as held in a boot only if every one of its checks is there and passed, and every one
of its controls showed the fault. A check that is missing from a boot but not from all of them counts
against it. A boot that panicked, or that did not end with a good summary, holds no case. The `dma`
case is asked for on x64 only, since the other machine has no such device.
"""

import collections
import sys

GOOD = {"expect": "PASS", "control": "SHOWN"}
CASES = [
    (case, construction)
    for case, constructions in [
        ("1", ("move-zeros", "move-faults", "mapped")),
        ("2", ("move-zeros", "move-faults", "mapped")),
        ("3", ("move-zeros", "move-faults", "mapped")),
        ("4", ("move-zeros", "move-faults", "mapped")),
        ("writer", ("move-zeros", "move-faults", "mapped")),
        ("5", ("mapped", "mapped-scattered")),
        ("6", ("move-zeros", "move-faults", "mapped")),
        ("7", ("move-zeros", "move-faults", "mapped")),
        ("8", ("move-zeros", "move-faults", "mapped")),
        ("9", ("move-zeros", "move-faults")),
        ("10", ("device",)),
        ("deadline", ("move-zeros", "move-faults", "mapped")),
        ("failed-map", ("mapped", "mapped-race")),
        ("no-pager", ("mapped",)),
        ("dma", ("device",)),
    ]
    for construction in constructions
]


def read(path):
    """The checks of a boot, whether it ended well, and whether it was on x64."""
    checks = {}
    summary = panic = x64 = False
    with open(path, encoding="utf-8", errors="replace") as log:
        for line in log:
            summary |= "ZBUF-SUMMARY|PASS|" in line
            panic |= "ZBUF-PANIC" in line
            x64 |= "linux-x86-boot-shim" in line
            _, mark, rest = line.partition("ZBUF|")
            fields = rest.rstrip("\r\n").split("|")
            if mark and len(fields) >= 6:
                case, construction, role, verdict, what = fields[:5]
                checks[case, construction, role, what] = verdict, "|".join(fields[5:])
    return checks, summary and not panic, x64


def main():
    paths = [arg for arg in sys.argv[1:] if arg != "--checks"]
    logs = [read(path) for path in paths]
    boots = [checks for checks, _, _ in logs]
    ended = [well for _, well, _ in logs]
    x64 = any(on_x64 for _, _, on_x64 in logs)
    known = sorted({key for boot in boots for key in boot})
    held = True
    print(f"{len(boots)} boots, {sum(ended)} ended well")
    print(f"{'case':11}{'construction':18}{'held':>7}  {'checks':>7}  {'controls':>9}")
    for case, construction in CASES:
        if case == "dma" and not x64:
            continue
        keys = [key for key in known if key[:2] == (case, construction)]
        by_role = collections.Counter(key[2] for key in keys)
        good = differs = 0
        for boot, well in zip(boots, ended):
            verdicts = [(key[2], boot.get(key, ("MISSING",))[0]) for key in keys]
            differs += any(verdict == "DIFFERS" for _, verdict in verdicts)
            good += well and bool(verdicts) and all(
                verdict in (GOOD[role], "DIFFERS") for role, verdict in verdicts
            )
        note = f"  differs from the design in {differs}" if differs else ""
        held &= good == len(boots)
        print(
            f"{case:11}{construction:18}{good:4}/{len(boots)}  {by_role['expect']:7}"
            f"  {by_role['control']:9}{note}"
        )
    if "--checks" in sys.argv:
        print()
        for key in known:
            verdicts = collections.Counter(boot.get(key, ("MISSING",))[0] for boot in boots)
            counts = ", ".join(f"{verdict} {count}" for verdict, count in sorted(verdicts.items()))
            print("|".join(key) + f": {counts}")
            for boot in boots:
                if key in boot and (key[0] == "4" or boot[key][0] not in GOOD.values()):
                    print(f"    {boot[key][1]}")
    return 0 if boots and held else 1


if __name__ == "__main__":
    sys.exit(main())
