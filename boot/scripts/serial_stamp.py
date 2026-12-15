#!/usr/bin/env python3
# Host wall-clock stamps for a QNX serial log while it is being written (added 2026-12-15, defect D2):
# the target prints no wall-clock time, so an over-limit trial could not be matched to a host-load peak.
# Usage: serial_stamp.py <serial.log> <out.log> <stop-file>
# Polls the serial log once a second and writes "<YYYY-mm-dd HH:MM:SS> <line>" for every section marker,
# [PROC] trial line and [ROW] line; stops when <stop-file> exists (after one last read).
import datetime
import os
import sys
import time

KEEP = ("=== [QNXRUN]", "[QNXRUN] ", "[PROC] ", "[ROW] ")


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: serial_stamp.py <serial.log> <out.log> <stop-file>", file=sys.stderr)
        return 2
    src, out, stop = sys.argv[1:]
    pos, buf = 0, b""
    with open(out, "w", buffering=1) as fo:  # fresh file per boot (Gemini review)
        while True:
            last = os.path.exists(stop)
            try:
                with open(src, "rb") as fi:
                    fi.seek(pos)
                    chunk = fi.read()
                    pos += len(chunk)
            except FileNotFoundError:
                chunk = b""
            if chunk:
                now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
                buf += chunk
                *done, buf = buf.split(b"\n")
                for raw in done:
                    line = raw.decode("utf-8", "replace").rstrip("\r")
                    if line.startswith(KEEP):
                        fo.write(f"{now} {line}\n")
            if last:
                return 0
            time.sleep(1)


if __name__ == "__main__":
    sys.exit(main())
