#!/usr/bin/env python3
"""D1 runner: the row gate_kill_traced, one tracelogger recording per trial, dumped through the serial log by kevdump.

Wraps run_brake.py without changing it: no security policy, fixes F1/F2 always applied, one image, BOOTS boots.
Per trial: tracelogger (BRAKE_TRACE_SECS, default 11 s) -> 1 s -> one trial of test_j23b_proc -> wait for tracelogger
-> kevdump (budget BRAKE_TRACE_MAX_BYTES, default 6 MB; a larger trace prints KEVDUMP SKIP and the trial is INCONCLUSIVE).
Judge with: python3 tools/trace_decode.py runs/<tag> --boots B --trials T
Usage: run_brake_trace.py --tag t_smoke --boots 1 --trials 2        run_brake_trace.py --selftest
Note: the serial log grows by up to about 8 MB per trial (base64); the runner re-reads it every 5 s.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_brake as rb

SECS = int(os.environ.get("BRAKE_TRACE_SECS", "11"))
MAXB = int(os.environ.get("BRAKE_TRACE_MAX_BYTES", str(6 * 1024 * 1024)))
rb.BINS = (rb.BINS + " kevdump").strip()
rb.ROWS = ("gate_kill_traced",)

COMMANDS = r"""J=/tmp/j23b
B=/system/bin
JT=__TRIALS__
rm -rf $J; mkdir -p $J
echo "[BRAKE] mode secpol=no"
echo "[TRACE] tracelogger=$(command -v tracelogger >/dev/null 2>&1 && echo present || echo ABSENT) kevdump=$([ -x $B/kevdump ] && echo present || echo ABSENT) secs=__SECS__ max_bytes=__MAXB__ trials=$JT"
export J23B_MODE=nopol
unset J23B_ON
k=0
while [ $k -lt $JT ]; do
  rm -f /dev/shmem/j24t.kev
  tracelogger -s __SECS__ -w -f /dev/shmem/j24t.kev > /dev/null 2>&1 &
  TP=$!
  sleep 1
  run gate_kill_traced_$k $B/test_j23b_proc $B $J/tr_$k --tag tr --trials 1 --first $k --only gate_kill_traced
  wait $TP
  echo "[TRACE] trial=$k tracelogger_rc=$? kev=$(ls -l /dev/shmem/j24t.kev 2>&1 | head -1)"
  $B/kevdump /dev/shmem/j24t.kev T$k __MAXB__
  rm -rf $J/tr_$k
  k=$((k+1))
done
rm -f /dev/shmem/j24t.kev
echo "[BRAKE] rows done"
"""


def render():
    return COMMANDS.replace("__SECS__", str(SECS)).replace("__MAXB__", str(MAXB))


_original_prepare = rb.prepare_tree


def prepare_tree(tree, trials, fix=False):
    rb.COMMANDS = render()
    _original_prepare(tree, trials, True)


rb.prepare_tree = prepare_tree


def shell_ok(text):
    with tempfile.NamedTemporaryFile("w", suffix=".sh", delete=False) as handle:
        handle.write('run() { n=$1; shift; "$@"; }\n' + text)
        name = handle.name
    try:
        return subprocess.run(["bash", "-n", name], capture_output=True).returncode == 0
    finally:
        os.unlink(name)


def selftest():
    text = render().replace("__TRIALS__", "2")
    good = "__" not in text and shell_ok(text) and "kevdump" in rb.BINS.split() and "T$k" in text
    print(f"case 1 commands render and parse (bash -n), no placeholder left: {'PASS' if good else 'FAIL'}")
    broken = text.replace("while [ $k -lt $JT ]; do", "while [ $k -lt $JT ]; then")
    caught = not shell_ok(broken)
    print(f"case 2 a broken command file is refused by the same check: {'PASS' if caught else 'FAIL'}")
    ok = good and caught
    print("RUN-BRAKE-TRACE SELFTEST ALL PASS (2 cases)" if ok else "RUN-BRAKE-TRACE SELFTEST FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    sys.exit(rb.main())
