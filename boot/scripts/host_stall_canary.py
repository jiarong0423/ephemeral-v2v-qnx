#!/usr/bin/env python3
# host_stall_canary.py - ultra-lightweight host scheduler stall detector for QEMU TCG runs.
# Usage: host_stall_canary.py <out.log> <stop-file> [threshold_ms]
# Sleeps 10 ms per tick using CLOCK_MONOTONIC with ZERO disk I/O during normal operation.
# Logs a line ONLY when the host wall-clock interval exceeds threshold_ms (default 35 ms),
# plus a one-line summary on stop, so host OS preemptions can be separated from guest/QEMU stalls.
import datetime
import os
import sys
import time


def main() -> int:
    if len(sys.argv) < 3 or len(sys.argv) > 4:
        print("usage: host_stall_canary.py <out.log> <stop-file> [threshold_ms]", file=sys.stderr)
        return 2
    out, stop = sys.argv[1], sys.argv[2]
    thresh_ms = float(sys.argv[3]) if len(sys.argv) == 4 else 35.0
    ticks = 0
    stalls = 0
    max_ms = 0.0
    t_prev = time.monotonic()
    with open(out, "w", buffering=1) as fo:
        fo.write(f"# host_stall_canary start {datetime.datetime.now():%Y-%m-%d %H:%M:%S} thresh_ms={thresh_ms:.1f}\n")
        while not os.path.exists(stop):
            time.sleep(0.01)
            t_now = time.monotonic()
            dt_ms = (t_now - t_prev) * 1000.0
            t_prev = t_now
            ticks += 1
            if dt_ms > max_ms:
                max_ms = dt_ms
            if dt_ms > thresh_ms:
                stalls += 1
                fo.write(f"{datetime.datetime.now():%Y-%m-%d %H:%M:%S} HOST-STALL dt_ms={dt_ms:.1f}\n")
        fo.write(f"# host_stall_canary stop {datetime.datetime.now():%Y-%m-%d %H:%M:%S} ticks={ticks} stalls_over_{int(thresh_ms)}ms={stalls} max_ms={max_ms:.1f}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
