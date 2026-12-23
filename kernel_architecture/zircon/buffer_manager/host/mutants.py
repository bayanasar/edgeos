#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Breaks the manager in one place at a time, and checks that the cases aimed at it notice.

    mutants.py <build command> <run command> [name]...

Both are shell commands. The run command gets the environment variable LOGS, a new directory for the
logs of the boot. A mutant is caught if at least one of the cases named for it fails, or if the test
cannot go on in one of them. The source is put back after each.
"""

import os
import pathlib
import re
import subprocess
import sys

SOURCE = pathlib.Path(__file__).parent.parent / "manager/src"

# name: (file, text, replacement, cases that must notice)
MUTANTS = {
    # The return path of the mapped grant.
    "no-wait": (
        "lib.rs",
        "let returned = is_returned(vmo);",
        "let returned = is_returned(vmo) || true;",
        {"2", "3", "4", "7"},
    ),
    "unmap-status-is-the-return": (
        "lib.rs",
        "let _ = self.clients[to.0].region.unmap(buffer.offset, buffer.len);\n"
        "        let returned = is_returned(vmo);",
        "let _ = vmo;\n"
        "        let returned = self.clients[to.0].region.unmap(buffer.offset, buffer.len).is_ok();",
        {"2", "3", "4"},
    ),
    "death-is-the-return": (
        "lib.rs",
        "buffer.state = State::SetAside;",
        "let _ = State::SetAside;\n"
        "                    buffer.state = State::Idle;",
        {"7"},
    ),
    "grant-before-the-return": (
        "lib.rs",
        "if buffer.state != State::Idle {",
        "if matches!(buffer.state, State::Granted { .. }) {",
        {"2", "3", "7"},
    ),
    "keep-the-slice": (
        "lib.rs",
        "drop(slice);",
        "std::mem::forget(slice);",
        {"1", "2", "3"},
    ),
    "failed-map-is-the-return": (
        "lib.rs",
        "                self.take_back(id)?;\n"
        "                Err(Error::Unmappable(status))",
        "                self.buffers[id.0].state = State::Idle;\n"
        "                Err(Error::Unmappable(status))",
        {"failed-map"},
    ),
    "writable-slice": (
        "lib.rs",
        "Access::Read => VmoChildOptions::SLICE | VmoChildOptions::NO_WRITE,",
        "Access::Read => VmoChildOptions::SLICE,",
        {"5"},
    ),
    # The page move.
    "one-window-for-all": (
        "lib.rs",
        "let window = zx::Vmo::create(self.config.window as u64)?;",
        "let window = self.own_window.duplicate_handle(zx::Rights::SAME_RIGHTS)?;",
        {"1", "2", "3", "4"},
    ),
    "copy-and-leave": (
        "lib.rs",
        "let result = target.transfer_data(options, at, size, source, at);",
        "let _ = options;\n"
        "        let result = source.read_to_vec::<u8>(at, size).and_then(|b| target.write(&b, at));",
        {"1", "2", "6", "deadline"},
    ),
    "failed-move-passes": (
        "lib.rs",
        "let Err(status) = result else { return Ok(()) };",
        "let Err(status) = result else { return Ok(()) };\n"
        "        if to.is_some() {\n            return Ok(());\n        }",
        {"9"},
    ),
    "mapping-stays-after-the-move": (
        "lib.rs",
        "let _ = self.clients[owner].region.unmap(offset, len);",
        "let _ = owner;",
        {"1", "6", "deadline"},
    ),
    # Both.
    "client-keeps-the-region": (
        "region.rs",
        "        let (vmar, base) = offer.allocate(\n"
        "            0,\n"
        "            len,\n"
        "            VmarFlags::CAN_MAP_READ | VmarFlags::CAN_MAP_WRITE | VmarFlags::CAN_MAP_SPECIFIC,\n"
        "        )?;\n"
        "        Ok(Self { vmar, base })",
        "        let _ = len;\n"
        "        let base = offer.info()?.base;\n"
        "        Ok(Self { vmar: offer, base })",
        {"6"},
    ),
    "no-deadline": (
        "lib.rs",
        "                && deadline <= now\n            {",
        "                && deadline == MonotonicInstant::INFINITE_PAST\n            {",
        {"deadline"},
    ),
    "never-bar": (
        "lib.rs",
        "client.barred |= client.failed_moves >= MAX_FAILED_MOVES;",
        "",
        {"9"},
    ),
    "trust-every-bti": (
        "device.rs",
        "if info.minimum_contiguity == u64::MAX {",
        "if info.minimum_contiguity > 0 {",
        {"10"},
    ),
}


def noticed(logs):
    """The checks that failed, the case in which the test stopped if it did, and whether it ran."""
    text = "\n".join(p.read_text(errors="replace") for p in sorted(pathlib.Path(logs).glob("*.log")))
    lines = re.findall(r"ZBUF\|([^|\n]*)\|([^|\n]*)\|expect\|([^|\n]*)\|([^|\n]*)", text)
    failed = {(case, construction, what) for case, construction, verdict, what in lines if verdict == "FAIL"}
    stopped = re.search(r"ZBUF-PANIC\|([^|\n]*)\|([^\r\n]*)", text)
    return failed, stopped and stopped.groups(), "ZBUF-START" in text


def main():
    build, run, *names = sys.argv[1:]
    missed = []
    for name in names or MUTANTS:
        file, old, new, cases = MUTANTS[name]
        path = SOURCE / file
        source = path.read_text()
        if source.count(old) != 1:
            sys.exit(f"{name}: its text is not in {file} exactly once")
        logs = pathlib.Path(os.environ.get("LOGS", "mutants")) / name
        logs.mkdir(parents=True, exist_ok=True)
        for old_log in logs.glob("*.log"):
            old_log.unlink()
        try:
            path.write_text(source.replace(old, new))
            with open(logs / "build.txt", "w") as output:
                built = subprocess.run(build, shell=True, stdout=output, stderr=output)
            if built.returncode == 0:
                with open(logs / "run.txt", "w") as output:
                    subprocess.run(run, shell=True, stdout=output, env={**os.environ, "LOGS": str(logs)})
        finally:
            path.write_text(source)
        failed, stopped, ran = noticed(logs)
        by = {case for case, _, _ in failed} | ({stopped[0]} if stopped else set())
        caught = built.returncode == 0 and ran and bool(by & cases)
        print(f"{name}: {'caught' if caught else 'MISSED' if ran else 'DID NOT RUN'}", flush=True)
        for case, construction, what in sorted(failed):
            print(f"    case {case}, {construction}: {what}")
        if stopped:
            print(f"    stopped in case {stopped[0]}: {stopped[1][:160]}")
        if not caught:
            missed.append(name)
    return 1 if missed else 0


if __name__ == "__main__":
    sys.exit(main())
