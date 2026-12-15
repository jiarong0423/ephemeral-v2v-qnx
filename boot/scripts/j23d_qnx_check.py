#!/usr/bin/env python3
"""j23d_qnx_check.py guard <serial log> - live boot guard polled every few seconds by scripts/j23d_run_qemu.sh.

Exit codes (the runner's contract, see j23d_run_qemu.sh lines 6-9):
  0  "=== V2V MINI END ===" seen: the boot commands finished -> the runner stops QEMU and reports success
  6  BOOT-RESET before the end marker: "Startup complete" after "=== V2V MINI START ===" (the boot command shell ended) or a second
     "=== V2V MINI START ===" (a second boot) -> the runner stops QEMU at once
  1  still running (no marker yet)
  2  usage error or unreadable log
Carriage returns are ignored. Added 2026-12-14: the runner called this file but it was not in the repository, so every poll returned 2
and every boot ran to its time limit.
"""
import sys


def main() -> int:
    if len(sys.argv) != 3 or sys.argv[1] != "guard":
        print("usage: j23d_qnx_check.py guard <serial log>")
        return 2
    try:
        with open(sys.argv[2], "rb") as f:
            text = f.read().decode("utf-8", "replace").replace("\r", "")
    except OSError as e:
        print(f"ERROR guard cannot read the serial log: {e}")
        return 2
    starts = 0
    for n, raw in enumerate(text.split("\n"), 1):
        line = raw.strip()
        if line == "=== V2V MINI START ===":
            starts += 1
            if starts >= 2:
                print(f"FAIL BOOT-RESET second V2V MINI START at line {n} before the end marker")
                return 6
        elif line == "=== V2V MINI END ===":
            print(f"guard END seen at line {n}")
            return 0
        elif line == "Startup complete" and starts >= 1:
            print(f"FAIL BOOT-RESET 'Startup complete' at line {n} before the end marker (the boot command shell ended)")
            return 6
    print(f"guard running (V2V MINI START seen: {starts})")
    return 1


if __name__ == "__main__":
    sys.exit(main())
