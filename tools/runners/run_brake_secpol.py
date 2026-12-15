#!/usr/bin/env python3
"""Brake-injection boots WITH the QNX security policy (secpol), isolated; wraps run_brake.py without changing it.

What differs from run_brake.py (the 12-09 repeat, no policy):
  - the image is built with OPT_SECPOL='secure' and OPT_POLICY = the combined policy of the 11-25 secpol boots
    (boot/evidence/j24b/qnx/qnx_secpol.policy_combined.txt of the public tree, copied unchanged into the run tree);
  - the harness runs as "on -T j23b_test_t test_j23b_proc ..." with J23B_MODE=secpol, J23B_ON=1, so every role is started
    as "on -T <type> -u <uid>:<gid>" (the same mechanism as j24c_cmds.txt);
  - the two fixes F1 (kill-moment cycle) and F2 (ESRCH time stamp) of run_brake.py --fix are always applied;
  - /dev/v2v_ttl is NOT started here: the combined policy of 11-25 has no v2v_resmgr_t type, and gate_kill / gate_kill_expiry
    never open the device.  The result says nothing about /dev/v2v_ttl.
After every boot the serial log must show "mode secpol=secure" and "J23B-SECPOL-FILE present"; otherwise the boot is rejected
(summary.json removed, exit 5), so a boot without a loaded policy can never be counted as a secpol boot.

Usage: run_brake_secpol.py --tag s_smoke --boots 1 --trials 2
Results: runs/<tag>/boot<k>/{serial.log,trials.tsv,summary.json}, runs/<tag>/policy_check.txt
Exit: as run_brake.py (0 done, 2 setup missing, 3 compile failed, 4 image failed, 5 boot failed or policy not active, 6 low memory).
"""
import json
import os
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_brake as rb

POLICY_SRC = rb.PUBLIC / "boot/evidence/j24b/qnx/qnx_secpol.policy_combined.txt"
POLICY_REL = "policy/qnx_secpol.policy_combined.txt"
MAIN_ROWS = os.environ.get("BRAKE_ROWS", "gate_kill gate_kill_expiry gate_hang load_gate_kill load_gate_kill_expiry").split()
AUX_ROWS = os.environ.get("BRAKE_AUX_ROWS", "gate_stop gate_kill_nottl").split()
AUX_TRIALS = int(os.environ.get("BRAKE_AUX_TRIALS", "18"))
# round 3 (J24Y) rows, "row:trials_per_boot"; dev_* rows restart /dev/v2v_ttl before every trial
Y_DEFAULT = "dev_gate_kill:18 dev_resv_kill:18 commit_stall:24 commit_follow:8 hog_gate_kill:36 gate_flap:24"
Y_ROWS = [(s.split(":")[0], int(s.split(":")[1])) for s in os.environ.get("BRAKE_Y_ROWS", Y_DEFAULT).split()]
SECPOL_ON = os.environ.get("BRAKE_SECPOL", "secure") != "no"
ADDENDUM_REL = "qnx_target/secpol/j24y_resmgr_addendum.txt"
# round 8 rows, "row:trials_per_boot" (default none); one boot seed from the guest RNG, printed in the serial log
R8_ROWS = [(s.split(":")[0], int(s.split(":")[1])) for s in os.environ.get("BRAKE_R8_ROWS", "").split()]
if not MAIN_ROWS and not Y_ROWS and not R8_ROWS:
    raise SystemExit("ERROR BRAKE_ROWS and BRAKE_Y_ROWS are both empty")
rb.ROWS = tuple(MAIN_ROWS + AUX_ROWS + [r for r, _ in Y_ROWS] + [r for r, _ in R8_ROWS])

COMMANDS = r"""J=/tmp/j23b
B=/system/bin
JT=__TRIALS__
rm -rf $J; mkdir -p $J   # 12-12: /tmp is RAM, filled at ~212 trials (ENOSPC); each row dir is removed after its row (results go to the serial log only)
SECPOL=no
for f in /proc/boot/build/options /ifs/build/options; do
  if [ -f "$f" ]; then
    v=$(sed -n -E "s/^OPT_SECPOL=['\"]?([a-z]+)['\"]?$/\1/p" "$f" | head -1)
    if [ -n "$v" ]; then SECPOL=$v; break; fi
  fi
done
echo "[BRAKE] mode secpol=${SECPOL}"
if [ -e /proc/boot/secpol.bin ]; then echo "J23B-SECPOL-FILE present"; else echo "J23B-SECPOL-FILE absent"; fi
echo "[BRAKE] programs: $(ls $B 2>/dev/null | grep -c -E '^(v2v-j23b|test_j23b_proc)$') trials=$JT"
ont() { t=$1; shift; if [ "$SECPOL" = secure ]; then on -T "$t" "$@"; else "$@"; fi; }
if [ "$SECPOL" = secure ]; then export J23B_MODE=secpol; export J23B_ON=1; else export J23B_MODE=nopol; unset J23B_ON; fi
echo "[BRAKE] rows main='__ROWS__' aux='__AUX__' aux_trials=__AUXT__ nottl_bin=$([ -x $B/v2v-j23b-nottl ] && echo present || echo ABSENT)"
for r in __ROWS__; do if [ "$r" = _none_ ]; then continue; fi; run $r ont j23b_test_t $B/test_j23b_proc $B $J/$r --tag $r --trials $JT --only $r; rm -rf $J/$r; done
for r in __AUX__; do
  if [ "$r" = _none_ ]; then continue; fi
  if [ "$r" = gate_kill_nottl ]; then
    if [ -x $B/v2v-j23b-nottl ]; then
      export J23B_PROG=v2v-j23b-nottl
      run $r ont j23b_test_t $B/test_j23b_proc $B $J/$r --tag $r --trials __AUXT__ --only $r; rm -rf $J/$r
      unset J23B_PROG
    else echo "[BRAKE] SKIP gate_kill_nottl: $B/v2v-j23b-nottl absent"; fi
  else
    run $r ont j23b_test_t $B/test_j23b_proc $B $J/$r --tag $r --trials __AUXT__ --only $r; rm -rf $J/$r
  fi
done
echo "[BRAKE] yrows='__YROWS__' resmgr_bin=$([ -x $B/v2v-g10-resmgr-b4 ] && echo present || echo ABSENT)"
RP=""; RP_REAL=""
ystart_resmgr() {
  rm -f $J/resmgr.log
  if [ "$SECPOL" = secure ]; then
    on -T v2v_resmgr_t $B/v2v-g10-resmgr-b4 --server --car-uid 1310 --drop-uid 1310 --path /dev/v2v_ttl --allow-unsigned --quiet --resv-time-div 5 > $J/resmgr.log 2>&1 &
  else
    $B/v2v-g10-resmgr-b4 --server --car-uid 1310 --drop-uid 1310 --path /dev/v2v_ttl --allow-unsigned --quiet --resv-time-div 5 > $J/resmgr.log 2>&1 &
  fi
  RP=$!
  yi=0; while [ ! -e /dev/v2v_ttl ] && [ $yi -lt 10 ]; do sleep 1; yi=$((yi+1)); done
  RP_REAL=$(sed -n 's/.*resmgr_attach OK.*pid \([0-9][0-9]*\).*/\1/p' $J/resmgr.log 2>/dev/null | head -1)
  ysrc=log
  if [ -z "$RP_REAL" ]; then RP_REAL=$RP; ysrc=bg; fi
  export J24Y_RESMGR_PID=$RP_REAL
  echo "[BRAKE-Y] /dev/v2v_ttl $([ -e /dev/v2v_ttl ] && echo present || echo ABSENT) after ${yi}s pid=${RP_REAL} (from ${ysrc}) bg=${RP}"
  if [ ! -e /dev/v2v_ttl ]; then grep -v '^==' $J/resmgr.log 2>/dev/null | head -8; fi
}
ystop_resmgr() {
  kill -9 $RP_REAL $RP 2>/dev/null
  wait $RP 2>/dev/null
  yi=0; while [ -e /dev/v2v_ttl ] && [ $yi -lt 5 ]; do sleep 1; yi=$((yi+1)); done
  if [ -e /dev/v2v_ttl ]; then echo "[BRAKE-Y] WARN /dev/v2v_ttl still present after the kill"; fi
}
for ys in __YROWS__; do
  if [ "$ys" = _none_ ]; then continue; fi
  yr=${ys%%:*}; yn=${ys##*:}
  case "$yr" in
    dev_*)
      yk=0
      while [ $yk -lt $yn ]; do
        ystart_resmgr
        run ${yr}_$yk ont j23b_test_t $B/test_j23b_proc $B $J/${yr}_$yk --tag $yr --trials 1 --first $yk --only $yr; rm -rf $J/${yr}_$yk
        ystop_resmgr
        yk=$((yk+1))
      done ;;
    *)
      run $yr ont j23b_test_t $B/test_j23b_proc $B $J/$yr --tag $yr --trials $yn --only $yr; rm -rf $J/$yr ;;
  esac
done
unset J24Y_RESMGR_PID
R8SEED=0
if [ "__R8ROWS__" != _none_ ]; then
  R8SEED=$(ont j23b_test_t $B/test_j23b_proc --mkseed 2>/dev/null | head -1)
  if [ -z "$R8SEED" ]; then R8SEED=0; fi
  echo "[R8] boot_seed=$R8SEED rows='__R8ROWS__'"
fi
for r8s in __R8ROWS__; do
  if [ "$r8s" = _none_ ]; then continue; fi
  r8r=${r8s%%:*}; r8n=${r8s##*:}
  run $r8r ont j23b_test_t $B/test_j23b_proc $B $J/$r8r --tag $r8r --trials $r8n --only $r8r --seed $R8SEED; rm -rf $J/$r8r
done
echo "[BRAKE] rows done"
"""

_original_prepare = rb.prepare_tree
_original_boot = rb.boot


def prepare_tree(tree, trials, fix=False):
    rb.COMMANDS = (COMMANDS.replace("__ROWS__", " ".join(MAIN_ROWS) or "_none_")
                   .replace("__YROWS__", " ".join(f"{r}:{n}" for r, n in Y_ROWS) or "_none_")
                   .replace("__AUXT__", str(AUX_TRIALS))
                   .replace("__AUX__", " ".join(AUX_ROWS) or "_none_")
                   .replace("__R8ROWS__", " ".join(f"{r}:{n}" for r, n in R8_ROWS) or "_none_"))
    _original_prepare(tree, trials, True)
    policy_dir = Path(tree) / "policy"
    policy_dir.mkdir(parents=True, exist_ok=True)
    (policy_dir / Path(POLICY_REL).name).write_bytes(POLICY_SRC.read_bytes())
    options = Path(tree) / "qemu_image/local/options"
    if any(r.startswith("dev_") for r, _ in Y_ROWS):   # the /dev/v2v_ttl resource manager type: addendum appended to the COPIED policy
        addendum = Path(tree) / ADDENDUM_REL
        if not addendum.is_file():
            raise RuntimeError(f"policy addendum missing: {ADDENDUM_REL}")
        with open(policy_dir / Path(POLICY_REL).name, "ab") as out:
            out.write(b"\n" + addendum.read_bytes())
    if SECPOL_ON:
        options.write_text("OPT_SECPOL='secure'\nOPT_USB='no'\nOPT_POLICY='/workspace/" + POLICY_REL + "'\n", encoding="utf-8")
    else:   # BRAKE_SECPOL=no: fallback WITHOUT the policy; every text about such a run must say so
        options.write_text("OPT_SECPOL='no'\nOPT_USB='no'\n", encoding="utf-8")


def boot(run_dir, number, max_seconds):
    samples, halt = [], threading.Event()

    def _sample():
        while not halt.is_set():
            samples.append(round(os.getloadavg()[0], 2))
            halt.wait(5)

    sampler = threading.Thread(target=_sample, daemon=True)
    sampler.start()
    try:
        code = _original_boot(run_dir, number, max_seconds)
    finally:
        halt.set()
        sampler.join(timeout=10)
    load_file = Path(run_dir) / f"boot{number}" / "host_load.json"
    if len(samples) >= 3 and load_file.parent.is_dir():   # a skipped (already done) boot keeps its file
        load_file.write_text(json.dumps({"n": len(samples), "max_1min": max(samples), "median_1min": sorted(samples)[len(samples) // 2],
                                         "first": samples[0], "last": samples[-1]}), encoding="utf-8")
    serial = Path(run_dir) / f"boot{number}" / "serial.log"
    text = serial.read_text(encoding="utf-8", errors="replace") if serial.exists() else ""
    active = ("mode secpol=secure" in text and "J23B-SECPOL-FILE present" in text) if SECPOL_ON else "mode secpol=no" in text
    with open(Path(run_dir) / "policy_check.txt", "a", encoding="utf-8") as out:
        out.write(f"boot {number}: requested secpol {'secure' if SECPOL_ON else 'NO (BRAKE_SECPOL=no)'}; "
                  f"device trials with /dev/v2v_ttl present {text.count('[BRAKE-Y] /dev/v2v_ttl present')}, "
                  f"absent {text.count('[BRAKE-Y] /dev/v2v_ttl ABSENT')}\n")
    note = (f"boot {number}: mode secpol=secure {'yes' if 'mode secpol=secure' in text else 'NO'}; "
            f"J23B-SECPOL-FILE present {'yes' if 'J23B-SECPOL-FILE present' in text else 'NO'}; "
            f"J23B-SECPOL-FILE absent {'YES' if 'J23B-SECPOL-FILE absent' in text else 'no'}\n")
    with open(Path(run_dir) / "policy_check.txt", "a", encoding="utf-8") as out:
        out.write(note)
    rb.log.info(note.strip())
    if code == 0 and not active:
        rb.log.error("ERROR boot %d did not run under the security policy, boot rejected", number)
        (Path(run_dir) / f"boot{number}" / "summary.json").unlink(missing_ok=True)
        return 5
    return code


rb.prepare_tree = prepare_tree
rb.boot = boot

if __name__ == "__main__":
    sys.exit(rb.main())
