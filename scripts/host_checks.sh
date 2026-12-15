#!/usr/bin/env bash
# One command for every host-side check in this repository (no QNX, no QEMU, no network, no secrets).
# The GitHub Actions workflow runs exactly this script, so a laptop run and the CI run are the same run:
#     bash scripts/host_checks.sh            (about 10 seconds)
#     bash scripts/host_checks.sh --full     (adds the large host-simulation reruns; about 13 more minutes; never run by CI)
# Needs: cc, make, OpenSSL 3 (see qnx_target/Makefile, OPENSSL_PREFIX), cargo, node, python3. Verified on macOS arm64.
# Exit code: 0 if every check passed, otherwise the number of failed checks (2 if the script itself could not start).
# Logs: one file per check under $HOST_CHECKS_LOG_DIR (default: a new temp folder, printed at the start).
#
# Baselines this script compares against (so that a change in the DATA is caught, not only a crash): the hard-coded expected values
# in the tests, the published CSV (--full), the recorded QNX serial logs, and evidence/MANIFEST_SHA256.txt (SHA-256 of every tracked
# file under evidence/ and qnx_reg_20261118/, regenerated on 2026-12-14 to include the clean redo artifacts). If you change published evidence on purpose, regenerate the
# manifest in the same commit:  git ls-files evidence qnx_reg_20261118 | grep -v MANIFEST_SHA256 | sort | xargs shasum -a 256 > evidence/MANIFEST_SHA256.txt
# The manifest detects later changes; it does not prove how the original files were produced.
# scripts/check_claims.py checks the published summary JSON files and the two-VM verifier logs, and that README.md and DEVPOST_DESCRIPTION.md quote the headline numbers.
#
# What passing means: the C and Rust host tests, the clearance report, the audit of the RECORDED QNX secpol serial log
# and the ground-truth analyzer self-test all behave as the README says. It does not boot QNX and does not re-measure
# anything on QNX; the QNX results in this repository are the recorded logs.
#
# Clock guard: test_hardening T18 and T66 build certificates valid +-120 s around CLOCK_MONOTONIC (seconds since boot).
# On a machine booted less than about 2 minutes ago (a fresh CI virtual machine) they fail for that reason alone, so the
# script waits until CLOCK_MONOTONIC reaches HOST_CHECKS_MIN_MONOTONIC (default 180 s). On a laptop this wait is zero.
set -uo pipefail

FULL=0
case "${1:-}" in
  "") ;;
  --full) FULL=1 ;;
  *) echo "usage: bash scripts/host_checks.sh [--full]   (--full also reruns the large host simulations, about 13 more minutes)"; exit 2 ;;
esac
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || { echo "ERROR cannot resolve the repository root"; exit 2; }
cd "$ROOT" || exit 2
for tool in cc make cargo node python3; do
  command -v "$tool" >/dev/null 2>&1 || { echo "ERROR missing tool: $tool"; exit 2; }
done
LOGDIR="${HOST_CHECKS_LOG_DIR:-$(mktemp -d "${TMPDIR:-/tmp}/host_checks.XXXXXX")}"
mkdir -p "$LOGDIR" || { echo "ERROR cannot create $LOGDIR"; exit 2; }
export LOGDIR
MIN_MONO="${HOST_CHECKS_MIN_MONOTONIC:-180}"
ON_CI="${GITHUB_ACTIONS:-}"
fail=0
total=0

echo "host_checks: repo $ROOT"
echo "host_checks: logs  $LOGDIR"
{ cc --version | head -1; make --version | head -1; cargo --version; rustc --version; node --version; python3 --version; openssl version; } 2>&1 | sed 's/^/host_checks: tool  /'

mono() { python3 -c "import time; print(int(time.clock_gettime(time.CLOCK_MONOTONIC)))"; }
up="$(mono)"
echo "host_checks: CLOCK_MONOTONIC at start ${up} s (tests T18/T66 need >= ${MIN_MONO} s)"
[ -z "$ON_CI" ] || echo "::notice title=CLOCK_MONOTONIC at start::${up} s"
while [ "$up" -lt "$MIN_MONO" ]; do sleep 5; up="$(mono)"; done

step() { # step "name" "bash commands; $L is this step's log file"
  local name="$1" cmds="$2" t0=$SECONDS
  total=$((total + 1))
  L="$LOGDIR/$(printf '%s' "$name" | tr -c 'A-Za-z0-9' '_').log"
  export L
  if bash -c "set -eo pipefail; $cmds" >"$L" 2>&1; then
    echo "PASS  $name  ($((SECONDS - t0)) s)"
  else
    fail=$((fail + 1))
    echo "ERROR FAIL  $name  ($((SECONDS - t0)) s)  log: $L"
    tail -n 12 "$L" | cut -c1-240 | sed 's/^/        | /'
    if [ -n "$ON_CI" ]; then
      echo "::error title=${name}::$(grep -F '[FAIL]' "$L" | cut -c1-240 | head -6 | tr '\n' '~')$(tail -n 4 "$L" | cut -c1-200 | tr '\n' '~')"
    fi
  fi
}

step "C host tests" 'make -C qnx_target test; grep -F "ALL PASS (0 failed)" "$L" | grep -vF "SECMEM" >/dev/null; grep -F "SECMEM ALL PASS (0 failed)" "$L" >/dev/null'
step "Published evidence files unchanged (SHA-256, evidence/MANIFEST_SHA256.txt)" 'S="shasum -a 256"; command -v shasum >/dev/null 2>&1 || S=sha256sum; $S -c evidence/MANIFEST_SHA256.txt; (cd evidence/qnx_806/cpu_offline_20261201 && $S -c SHA256SUMS)'
step "README and Devpost headline numbers match the published summaries" 'python3 -I scripts/check_claims.py; grep -F "check_claims: ALL GATES PASS" "$L" >/dev/null'
step "Rust host tests" '(cd rust_port && cargo test); grep -F "16 passed; 0 failed" "$L" >/dev/null'
step "Clearance report" 'node visualizer/legal_gap_report.mjs; grep -F "RESULT: PASS" "$L" >/dev/null'
step "Recorded QNX secpol log audit (no QNX)" 'bash scripts/g23_qnx_check.sh evidence/qnx_806/logs/g23s_qnx_secpol.serial.clean.log secpol secure; grep -F "CHECK secpol ALL PASS" "$L" >/dev/null'
step "12-14 QNX rerun logs re-judged (no QNX): G23S, J24B, J24C" 'bash scripts/g23_qnx_check.sh evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_secpol.serial.clean.log secpol secure; python3 -I boot/scripts/j24b_qnx_check.py check evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24b/qnx_secpol.serial.clean.log secpol secure; J24C_INPUTS_DIR=evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s python3 -I j24c/scripts/j24c_qnx_check.py check evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24c/qnx_secpol.serial.clean.log secpol secure || test $? -eq 1; test "$(grep -c "^CHECK secpol ALL PASS" "$L")" -eq 2; grep -F "PASS secpol:GT-SW episodes=420" "$L" >/dev/null; test "$(grep -c "^FAIL secpol:" "$L")" -eq 1; grep -F "FAIL secpol:GC-BUDGET NOT-JUDGED" "$L" >/dev/null'
step "J24 control-matrix checker reproduces the 2026-11-24/25 verdicts (A1 A2 AS1 AS2 EV3H pass, EV3I fails)" 'for t in a1_nopol_qnx_nopol:no a2_nopol_qnx_nopol:no as1_qnx_secpol:secure as2_qnx_secpol:secure ev3h_qnx_secpol:secure; do python3 -I boot/scripts/j24a_qnx_check.py check evidence/qnx_806/logs/${t%%:*}.serial.clean.log ${t%%_*} ${t#*:}; done; if python3 -I boot/scripts/j24a_qnx_check.py check evidence/qnx_806/logs/ev3i_qnx_secpol.serial.clean.log ev3i secure; then echo "[FAIL] ev3i must fail"; exit 1; fi; grep -F "FAIL ev3i:CHECK-ALL" "$L" | grep -F "J24-LOOP" >/dev/null; if python3 -I boot/scripts/j24a_qnx_check.py check evidence/qnx_806/logs/a1_nopol_qnx_nopol.serial.clean.log a1x secure; then echo "[FAIL] a nopol log passed as secure"; exit 1; fi'
step "Ground-truth analyzer selftest" 'python3 -I j24c/scripts/j24c_gt_analyzer.py selftest; grep -F "CHECK GT ALL PASS total_episodes=210" "$L" >/dev/null'
step "Ablation table on the committed fixture (synthetic fixture, not evidence)" 'python3 -I tools/make_ablation_fixture.py "$LOGDIR/ablation_fixture.tsv"; cmp "$LOGDIR/ablation_fixture.tsv" tools/fixtures/ablation_fixture.tsv; python3 -I tools/ablation_table.py tools/fixtures/ablation_fixture.tsv --check tools/fixtures/ablation_fixture.expected.txt; python3 -I tools/ablation_table.py --selftest; grep -F "ABLATION CHECK PASS" "$L" >/dev/null; grep -F "ABLATION SELFTEST ALL PASS (4 cases)" "$L" >/dev/null'
step "Trace and two-VM tool selftests (host only, UDP on 127.0.0.1)" 'cc -Wall -Wextra -O2 j24c/qnx_target/tests/kevdump.c -o "$LOGDIR/kevdump"; "$LOGDIR/kevdump" --selftest; cc -Wall -Wextra -O2 j24c/qnx_target/src/v2v_netbridge.c -o "$LOGDIR/v2v-netbridge"; "$LOGDIR/v2v-netbridge" selftest; python3 -I tools/trace_decode.py --selftest; python3 -I tools/net_verify.py --selftest; python3 -I tools/runners/run_brake_net.py --selftest; python3 -I tools/runners/run_brake_trace.py --selftest; python3 -I tools/runners/run_onetake.py --selftest; grep -F "KEVDUMP SELFTEST ALL PASS (4 cases)" "$L" >/dev/null; grep -F "NETBRIDGE SELFTEST ALL PASS (4 cases)" "$L" >/dev/null; grep -F "TRACE-DECODE SELFTEST ALL PASS (6 cases)" "$L" >/dev/null; grep -F "NET-VERIFY SELFTEST ALL PASS (7 cases)" "$L" >/dev/null; grep -F "SELFTEST ALL PASS" "$L" >/dev/null'
step "Codelab page: its host commands still give the stated output" 'python3 -I tools/check_codelab.py docs/CODELAB.md; grep -F "CODELAB CHECK PASS (6 run, 1 skipped)" "$L" >/dev/null'
step "Round 8 randomized-schedule analyzer selftest and design check" 'python3 -I tools/r8_verify.py selftest; python3 -I tools/r8_verify.py design; grep -F "R8-SELFTEST OK" "$L" >/dev/null; grep -F "R8-DESIGN OK" "$L" >/dev/null'

if [ "$FULL" -eq 1 ]; then
  # Local data reproduction (host simulation only, one process at a time, about 210 MB each; about 13 minutes in all).
  # Not run by the CI workflow. Each rerun is compared with, or reported against, the published files in this repository.
  step "Attack-corpus replay (about 4 min)" 'bash tools/adversary/reproduce.sh; grep -F "REPRODUCE OK" "$L" >/dev/null'
  step "Two-AV handshake rerun (about 2 min)" 'OUT="$LOGDIR/out_twoav" bash b4m4_sim/reproduce.sh twoav; grep -F "DONE twoav" "$L" >/dev/null'
  step "Two-AV rerun, radio limited to 30 m (about 2 min)" 'V2V_2AV_MEET=2 OUT="$LOGDIR/out_twoav_30m" bash b4m4_sim/reproduce.sh twoav; grep -F "DONE twoav" "$L" >/dev/null'
  step "Headline rerun, 8,910 settings, compared with the published CSV (about 7 min)" 'OUT="$LOGDIR/out_headline" bash b4m4_sim/reproduce.sh headline; grep -F "results match the published CSV" "$L" >/dev/null'
fi

if [ "$fail" -eq 0 ]; then
  echo "HOST_CHECKS ALL PASS ($total checks)"
  exit 0
fi
echo "ERROR HOST_CHECKS $fail of $total checks failed; logs in $LOGDIR"
exit "$fail"
