#!/usr/bin/env bash
# qnx_rerun.sh - one command for the QNX 8.0.6 reruns of J24B (planner kill -> revoke -> park -> SLM restart -> resume), G23S (load
# processes refused by the security policy, fault-window gap) and J24C (420 HANDSHAKE <-> MAP <-> RETREAT switches), from this repository
# as it is. Added 2026-12-14; the evidence it produced is in evidence/qnx_806/logs_20261214/ (see README_RERUN.md there).
#
# Usage (OUTSIDE any sandbox: docker and qemu-system-aarch64 are needed):
#   QNX_SDP_DIR=<QNX SDP 8.0.6> QNX_USER_DIR=<licence directory or docker volume> bash scripts/qnx_rerun.sh <new work dir> [steps]
#   steps (default "stage learn j24b g23s j24c j24a summary"): any ordered subset; "stage" refuses an existing work dir.
# Optional: V2V_MKIMG_IMAGE (mkqnximage container image), QNX_SDP_MOUNT_OPTS (default :ro), RERUN_MIN_FREE_PCT (default 30: stop QEMU when
#   free memory falls below it; macOS memory_pressure only, skipped elsewhere).
#
# What it does: the repository holds the sources per experiment (j24c/qnx_target, g23/qnx_target), the boot scripts (boot/), and the
# runners; this script assembles one work tree per experiment outside the repository, then
#   learn  one secpol LEARNING boot (develop) of the J24 programs; it writes evidence/g17/qnx_learn.serial.clean.log, which the J24B and
#          J24C secpol rounds merge with their own rules (scripts/g17_secpol_tool.py merge). The learn log the 2026-11-24/25 runs merged is not in
#          the repository; this boot regenerates it. Learning runs every test row ONCE (the staged copy j24_cmds_learn.txt sets
#          J23B_TRIALS default 1; j24_cmds.txt keeps 5): learned rules follow code paths, not repetitions, and 5 trials exceed 20 min on TCG.
#   j24b   boot/scripts/j24b_qnx_all.sh (nopol + secpol)
#   g23s   g23/scripts/g23_qnx_all.sh (nopol + secpol; the repository base policy, no learn log)
#   j24c   j24c/scripts/j24c_qnx_all.sh (nopol + secpol) with the learn log and the G23S secpol stats of THIS run as inputs. GC-BUDGET
#          needs the J23D nopol baseline log, which is not in the repository: it is reported "FAIL ... NOT-JUDGED"; this script then
#          reports J24C as PASS-EXCEPT-NOT-JUDGED (every other check passed) and exits 0 for that step.
# One QEMU at a time: every runner takes /tmp/qnx_qemu.lock. G23S and J24C measure latencies: run them on a quiet machine.
# Times are emulator times (QEMU TCG): relative only. Simulation values only; nothing certified.
#   j24a   the J24 control matrix of 2026-11-24/25 (rows A1 A2 nopol, AS1 AS2 EV3H EV3I secpol): the full J24 suite of
#          scripts/j24_cmds.txt (5 trials per fault row), one boot per tag in J24A_TAGS (default "a1:no a2:no as1:secure as2:secure
#          as3:secure as4:secure"); secure boots merge the learn log with qnx_target/secpol/j24_policy.txt. Each boot is judged by
#          scripts/j24a_qnx_check.py (the target's own CHECK lines; negative controls must fail) and every boot is reported, pass or fail;
#          host load and free memory are logged every 30 s next to each serial log (<tag>_host_load.log).
# Exit: 0 all requested steps passed; 2 setup; 3 learn; 4 j24b; 5 g23s; 6 j24c; 7 stopped by the memory guard; 8 j24a.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
W_ARG="${1:?usage: qnx_rerun.sh <new work dir> [steps]}"
STEPS="${2:-stage learn j24b g23s j24c j24a summary}"
: "${QNX_SDP_DIR:?set QNX_SDP_DIR to the QNX SDP 8.0.6 directory}"
: "${QNX_USER_DIR:?set QNX_USER_DIR to the QNX licence directory or docker volume}"
export QNX_SDP_DIR QNX_USER_DIR
export QNX_SDP_MOUNT_OPTS="${QNX_SDP_MOUNT_OPTS:-:ro}"
[ -n "${V2V_MKIMG_IMAGE:-}" ] && export V2V_MKIMG_IMAGE
MINFREE="${RERUN_MIN_FREE_PCT:-30}"

case "${STEPS}" in *stage*) [ -e "${W_ARG}" ] && { echo "ERROR ${W_ARG} exists; give a new work dir (or leave out the stage step)"; exit 2; }; mkdir -p "${W_ARG}" ;; esac
[ -d "${W_ARG}" ] || { echo "ERROR no work dir ${W_ARG}"; exit 2; }
W="$(cd "${W_ARG}" && pwd)"
case "${W}/" in "${REPO}/"*) echo "ERROR the work dir must be outside the repository"; exit 2 ;; esac
mkdir -p "${W}/logs"
LOG="${W}/logs/qnx_rerun.log"
exec > >(tee -a "${LOG}") 2>&1
echo "=== qnx_rerun start $(date '+%Y-%m-%d %H:%M:%S') steps '${STEPS}' repo ${REPO##*/} work ${W##*/}"
command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1 || { echo "ERROR docker is not running"; exit 2; }
command -v qemu-system-aarch64 >/dev/null 2>&1 || [ -x /opt/homebrew/bin/qemu-system-aarch64 ] || { echo "ERROR qemu-system-aarch64 not found"; exit 2; }
[ -d "${QNX_SDP_DIR}" ] || { echo "ERROR no QNX_SDP_DIR"; exit 2; }

T24="${W}/j24"; TC="${W}/j24c"; TG="${W}/g23"
# all 11 J24 programs (j24_compile.sh); the B4MAP ones (v2v-g10-resmgr-b4, test_b4gate, test_b4gate_neg_noresv) run in sections b4gate*
J24_BINS="v2v-j23b v2v-j23b-nopi v2v-j23b-negb test_j23b test_j23b_neg_occ j23b_sim test_j23b_proc v2v-g10-resmgr-b4 test_b4gate test_b4gate_neg_noresv"
fp() {   # source fingerprint: sha256 over qnx_target (build dirs excluded), first 16 hex
  /usr/bin/env python3 -I - "$1" <<'PY'
import hashlib, pathlib, sys
t = pathlib.Path(sys.argv[1]); d = hashlib.sha256()
for p in sorted((t / "qnx_target").rglob("*")):
    if p.is_file() and "build" not in p.relative_to(t / "qnx_target").parts[0]:
        d.update(p.relative_to(t).as_posix().encode()); d.update(p.read_bytes())
print(d.hexdigest()[:16])
PY
}
WD_FLAG="${W}/logs/.memory_guard_tripped"
guard_on() {
  rm -f "${WD_FLAG}"
  command -v memory_pressure >/dev/null 2>&1 || { WD=""; return; }
  ( while sleep 20; do
      f="$(memory_pressure 2>/dev/null | sed -n -E 's/.*free percentage: ([0-9]+)%.*/\1/p')"
      if [ -n "${f}" ] && [ "${f}" -lt "${MINFREE}" ]; then echo "ERROR MEMORY-GUARD free ${f}% < ${MINFREE}% at $(date '+%H:%M:%S'): stopping QEMU"; touch "${WD_FLAG}"; pkill -x qemu-system-aarch64; fi
    done ) &
  WD=$!
}
guard_off() { [ -n "${WD:-}" ] && kill "${WD}" 2>/dev/null; WD=""; }
HL=""; hl_off() { [ -n "${HL}" ] && kill "${HL}" 2>/dev/null; HL=""; }   # single 60 s host-load + memory guard
CN=""; cn_off() { [ -n "${CN}" ] && kill "${CN}" 2>/dev/null; CN=""; }   # zero-I/O host stall canary (12-15)
trap 'guard_off; hl_off; cn_off' EXIT
trap 'echo "ERROR interrupted $(date '"'"'+%H:%M:%S'"'"')"; exit 130' INT TERM   # 12-15 (Gemini review): run the EXIT cleanup on a signal too
# 12-15 fix (D1): wait until the 1-minute load average is below J24A_QUIET_LOAD (default 2.5) three samples in a row
quiet_gate() {
  local need="${J24A_QUIET_LOAD:-2.5}" ok=0 waited=0 l=""
  while :; do
    l="$(sysctl -n vm.loadavg 2>/dev/null | tr -d '{}' | awk '{print $1}')"
    # an empty or non-numeric reading counts as busy (no fail-open; Gemini review)
    if printf '%s' "${l}" | grep -Eq '^[0-9]+([.][0-9]+)?$' && awk -v a="${l}" -v b="${need}" 'BEGIN{exit !(a+0 < b+0)}'; then ok=$((ok+1)); else ok=0; fi
    [ "${ok}" -ge 3 ] && break
    [ "${waited}" -ge "${J24A_QUIET_MAXWAIT:-1800}" ] && { echo "ERROR QUIET-GATE load ${l} >= ${need} for ${waited} s"; return 1; }
    sleep 20; waited=$((waited+20))
  done
  echo "QUIET-GATE ok load ${l} (< ${need}) after ${waited} s"
}
tripped() { [ -f "${WD_FLAG}" ] && { echo "ERROR stopped by the memory guard"; exit 7; }; }

step_stage() {
  echo "== stage"
  mkdir -p "${T24}/scripts" "${T24}/evidence/g17" "${T24}/evidence/j24b/qnx"
  rsync -a --exclude 'build_*/' "${REPO}/j24c/qnx_target/" "${T24}/qnx_target/"
  cp -p "${REPO}"/boot/scripts/* "${T24}/scripts/"
  cp -p "${REPO}/j24c/scripts/j24_cmds.txt" "${T24}/scripts/j24_cmds.txt"
  /usr/bin/env python3 -I - "${T24}/scripts/j24_cmds.txt" "${T24}/scripts/j24_cmds_learn.txt" <<'PY'
import sys
s = open(sys.argv[1]).read(); old = "JT=${J23B_TRIALS:-5}"
if s.count(old) != 1: sys.exit("ERROR j24_cmds.txt: trials line not found exactly once")
open(sys.argv[2], "w").write(s.replace(old, "JT=${J23B_TRIALS:-1}  # learn boot: one trial per row (scripts/qnx_rerun.sh)"))
PY
  [ $? -eq 0 ] || exit 2
  cp -p "${REPO}/boot/build_qnx_image.sh" "${T24}/build_qnx_image.sh"
  rsync -a --exclude 'output/' "${REPO}/boot/qemu_image/" "${T24}/qemu_image/"
  cp -p "${REPO}"/boot/evidence/j24b/qnx/j24b_slm_*.xml "${T24}/evidence/j24b/qnx/"

  mkdir -p "${TC}/evidence/g17" "${TC}/evidence/j24c_inputs" "${TC}/evidence/j24c/qnx"
  rsync -a --exclude 'build_*/' "${REPO}/j24c/qnx_target/" "${TC}/qnx_target/"
  rsync -a "${REPO}/j24c/scripts/" "${TC}/scripts/"
  cp -p "${REPO}/boot/build_qnx_image.sh" "${TC}/build_qnx_image.sh"
  rsync -a --exclude 'output/' "${REPO}/boot/qemu_image/" "${TC}/qemu_image/"

  mkdir -p "${TG}/evidence/g23"
  rsync -a --exclude 'build_*/' "${REPO}/g23/qnx_target/" "${TG}/qnx_target/"
  rsync -a "${REPO}/g23/scripts/" "${TG}/scripts/"
  cp -p "${REPO}/g23/build_qnx_image.sh" "${TG}/build_qnx_image.sh"
  rsync -a --exclude 'output/' "${REPO}/boot/qemu_image/" "${TG}/qemu_image/"
  for t in "${T24}" "${TC}" "${TG}"; do [ -f "${t}/qemu_image/local/options" ] || printf "OPT_SECPOL='no'\nOPT_USB='no'\n" > "${t}/qemu_image/local/options"; done
  echo "fingerprint j24 $(fp "${T24}")  j24c $(fp "${TC}")  g23 $(fp "${TG}")"
  echo "STAGE PASS"
}

step_learn() {
  echo "== learn $(date '+%H:%M:%S')"
  cd "${T24}" || exit 2
  local F; F="$(fp "${T24}")"
  cp qemu_image/local/options evidence/g17/bak_options
  /usr/bin/env python3 -I - qemu_image/local/options <<'PY'
import re, sys
p = sys.argv[1]; s = open(p).read().splitlines()
want = {"OPT_SECPOL": "'develop'", "OPT_USB": "'no'", "OPT_POLICY": "none"}
out = [l for l in s if not any(re.match("^" + k + "=", l) for k in want)] + [k + "=" + v for k, v in want.items()]
open(p, "w").write("\n".join(out) + "\n")
PY
  local rc=0
  if ! bash scripts/j24_compile.sh develop > "${W}/logs/learn.compile.log" 2>&1; then echo "ERROR learn compile failed (logs/learn.compile.log)"; rc=3; fi
  if [ "${rc}" -eq 0 ]; then
    local SRC="qnx_target/build_j24/develop"
    if ! V2V_VARIANT=c V2V_BOOT_CMDS=scripts/j24_cmds_learn.txt V2V_BOOT_BINDIR="${SRC}" \
         V2V_BOOT_BINS="${J24_BINS}" \
         V2V_RESMGR="${SRC}/v2v-ttl-resmgr-aarch64" V2V_SRC_REV="learn-${F}" bash build_qnx_image.sh > evidence/g17/qnx_develop.image.log 2>&1; then
      echo "ERROR learn image build failed (j24/evidence/g17/qnx_develop.image.log)"; rc=3
    fi
  fi
  if [ "${rc}" -eq 0 ]; then
    guard_on
    J23D_SERIAL_DIR="${T24}/evidence/g17" bash scripts/j23d_run_qemu.sh develop 3600; local b=$?
    guard_off; tripped
    if [ -f evidence/g17/qnx_develop.serial.log ]; then tr -d '\r' < evidence/g17/qnx_develop.serial.log > evidence/g17/qnx_learn.serial.clean.log; fi
    if [ "${b}" -ne 0 ]; then echo "ERROR learn boot rc=${b}"; rc=3
    elif ! grep -q "=== G17-POLICY-DUMP START ===" evidence/g17/qnx_learn.serial.clean.log || ! grep -q "=== G17-POLICY-DUMP END ===" evidence/g17/qnx_learn.serial.clean.log; then
      echo "ERROR no policy dump in the learn log"; rc=3
    fi
  fi
  cp evidence/g17/bak_options qemu_image/local/options
  [ "${rc}" -eq 0 ] || exit "${rc}"
  echo "learn dump lines $(awk '/G17-POLICY-DUMP START/{f=1;next}/G17-POLICY-DUMP END/{f=0}f' evidence/g17/qnx_learn.serial.clean.log | wc -l | tr -d ' ')"
  echo "LEARN PASS $(date '+%H:%M:%S')"
}

step_j24b() {
  echo "== j24b $(date '+%H:%M:%S')"
  [ -f "${T24}/evidence/g17/qnx_learn.serial.clean.log" ] || { echo "ERROR no learn log; run the learn step first"; exit 4; }
  cd "${T24}" || exit 2
  guard_on; J24B_MAXSEC="${J24B_MAXSEC:-2400}" bash scripts/j24b_qnx_all.sh; local r=$?; guard_off; tripped
  [ "${r}" -eq 0 ] || { echo "ERROR J24B rc=${r} (j24/evidence/j24b/qnx/qnx_all.log)"; exit 4; }
  echo "J24B PASS $(date '+%H:%M:%S')"
}

step_g23s() {
  echo "== g23s $(date '+%H:%M:%S') load $(uptime | sed 's/.*averages*: //')"
  cd "${TG}" || exit 2
  guard_on; bash scripts/g23_qnx_all.sh; local r=$?; guard_off; tripped
  [ "${r}" -eq 0 ] || { echo "ERROR G23S rc=${r} (g23/evidence/g23/qnx_all.log)"; exit 5; }
  echo "G23S PASS $(date '+%H:%M:%S')"
}

step_j24c() {
  echo "== j24c $(date '+%H:%M:%S') load $(uptime | sed 's/.*averages*: //')"
  [ -f "${T24}/evidence/g17/qnx_learn.serial.clean.log" ] || { echo "ERROR no learn log; run the learn step first"; exit 6; }
  [ -f "${TG}/evidence/g23/csv/g23_secpol_stats.csv" ] || { echo "ERROR no G23S secpol stats; run the g23s step first"; exit 6; }
  cp -p "${T24}/evidence/g17/qnx_learn.serial.clean.log" "${TC}/evidence/g17/qnx_learn.serial.clean.log"
  cp -p "${TG}/evidence/g23/csv/g23_secpol_stats.csv" "${TC}/evidence/j24c_inputs/g23_secpol_stats.csv"
  cd "${TC}" || exit 2
  guard_on; J24C_MAXSEC="${J24C_MAXSEC:-2400}" bash scripts/j24c_qnx_all.sh; local r=$?; guard_off; tripped
  local A="${TC}/evidence/j24c/qnx/qnx_all.log"
  local nf nb; nf=$(grep -cE "^FAIL " "${A}" 2>/dev/null); nb=$(grep -cE "^FAIL [a-z]+:GC-BUDGET NOT-JUDGED" "${A}" 2>/dev/null); nf=${nf:-0}; nb=${nb:-0}
  if [ "${r}" -eq 0 ]; then echo "J24C PASS $(date '+%H:%M:%S')"
  elif [ "${nf}" -ge 1 ] && [ "${nf}" = "${nb}" ] && [ "$(grep -cE '^PASS [a-z]+:GT-SW ' "${A}")" -ge 2 ]; then
    echo "J24C PASS-EXCEPT-NOT-JUDGED (only GC-BUDGET NOT-JUDGED failed: J23D baseline not in the repository; GT-SW passed in both rounds) $(date '+%H:%M:%S')"
  else echo "ERROR J24C rc=${r}, FAIL lines ${nf}, of which GC-BUDGET NOT-JUDGED ${nb} (j24c/evidence/j24c/qnx/qnx_all.log)"; exit 6; fi
}

set_opts() {   # set_opts <options file> <OPT_SECPOL> <OPT_POLICY>
  /usr/bin/env python3 -I - "$1" "$2" "$3" <<'PY'
import re, sys
p, sec, pol = sys.argv[1:4]; s = open(p).read().splitlines()
want = {"OPT_SECPOL": "'" + sec + "'", "OPT_USB": "'no'", "OPT_POLICY": pol if pol == "none" else "'" + pol + "'"}
out = [l for l in s if not any(re.match("^" + k + "=", l) for k in want)] + [k + "=" + v for k, v in want.items()]
open(p, "w").write("\n".join(out) + "\n")
PY
}

step_j24a() {
  echo "== j24a $(date '+%H:%M:%S') load $(uptime | sed 's/.*averages*: //')"
  cd "${T24}" || exit 2
  local E="evidence/j24a/qnx" F tags rc=0 built_no=0 built_secure=0 t tag m b
  mkdir -p "${E}"; F="$(fp "${T24}")"
  tags="${J24A_TAGS:-a1:no a2:no as1:secure as2:secure as3:secure as4:secure}"
  # 12-15 fix (D3): only secure boots need the learn log
  case " ${tags} " in *:secure*)
    [ -f "evidence/g17/qnx_learn.serial.clean.log" ] || { echo "ERROR no learn log; run the learn step first"; exit 8; } ;;
  esac
  cp qemu_image/local/options "${E}/bak_options"
  # 12-14 fix (Gemini review): J24B writes IFS snippets that start its own gate at boot; they must not reach a J24A image
  rm -f qemu_image/local/snippets/ifs_files.custom qemu_image/local/snippets/ifs_start.custom
  case " ${tags} " in *:secure*)
    python3 -I scripts/g17_secpol_tool.py merge evidence/g17/qnx_learn.serial.clean.log qnx_target/secpol/j24_policy.txt \
      "${E}/qnx_secpol.policy_combined.txt" "${E}/qnx_secpol.policy_dropped.txt" > "${W}/logs/j24a.merge.log" 2>&1 \
      || { echo "ERROR j24a policy merge failed (logs/j24a.merge.log)"; exit 8; }
    python3 -I scripts/j24_policy_tool.py check-j24 "${E}/qnx_secpol.policy_combined.txt" >> "${W}/logs/j24a.merge.log" 2>&1 \
      || { echo "ERROR j24a merged policy check failed (logs/j24a.merge.log)"; exit 8; } ;;
  esac
  for t in ${tags}; do
    tag="${t%%:*}"; m="${t#*:}"
    case "${m}" in no|secure) ;; *) echo "ERROR J24A_TAGS entry ${t}: mode must be no or secure"; exit 2 ;; esac
    local R="nopol"; [ "${m}" = secure ] && R="secpol"
    local need=0
    if [ "${m}" = no ]; then [ "${built_no}" -eq 0 ] && need=1; else [ "${built_secure}" -eq 0 ] && need=1; fi
    if [ "${need}" -eq 1 ]; then
      bash scripts/j24_compile.sh "${R}" > "${W}/logs/j24a.compile_${R}.log" 2>&1 || { echo "ERROR j24a compile ${R} failed (logs/j24a.compile_${R}.log)"; cp "${E}/bak_options" qemu_image/local/options; exit 8; }
      if [ "${m}" = no ]; then built_no=1; else built_secure=1; fi
    fi
    if [ "${m}" = secure ]; then set_opts qemu_image/local/options secure "/workspace/${E}/qnx_secpol.policy_combined.txt"
    else set_opts qemu_image/local/options no none; fi
    V2V_VARIANT=c V2V_BOOT_CMDS=scripts/j24_cmds.txt V2V_BOOT_BINDIR="qnx_target/build_j24/${R}" V2V_BOOT_BINS="${J24_BINS}" \
      V2V_RESMGR="qnx_target/build_j24/${R}/v2v-ttl-resmgr-aarch64" V2V_SRC_REV="j24a-${tag}-${F}" bash build_qnx_image.sh > "${E}/qnx_${tag}.image.log" 2>&1 \
      || { echo "ERROR j24a image ${tag} failed (j24/${E}/qnx_${tag}.image.log)"; cp "${E}/bak_options" qemu_image/local/options; exit 8; }
    # 12-15 fix (D1): list the scheduled jobs that fire during this boot and wait for a quiet host (before the load logger)
    python3 -I scripts/sched_window.py "${J24A_MAXSEC:-3600}" | tee "${E}/${tag}_sched.log" | grep -E "^SCHED-(OVERLAP|WINDOW)"
    quiet_gate || { cp "${E}/bak_options" qemu_image/local/options; exit 8; }
    # 12-15 jitter reduction: single 60 s lightweight monitor (vm_stat + sysctl, no 20 s memory_pressure or 1 s serial_stamp polling)
    # plus zero-I/O 10 ms host_stall_canary.py and J23D_POLL=15 under caffeinate -i.
    rm -f "${WD_FLAG}" "${E}/.canary_stop_${tag}" "${E}/${tag}_host_load.log" "${E}/${tag}_canary.log"
    ( while :; do
        l="$(sysctl -n vm.loadavg 2>/dev/null | tr -d '{}' | awk '{print $1, $2, $3}')"
        free_pct="$(memory_pressure 2>/dev/null | sed -n -E 's/.*free percentage: ([0-9]+)%.*/\1/p')"
        q="$(pgrep -x qemu-system-aarch64 >/dev/null && echo yes || echo no)"
        printf '%s load={ %s } free=%s%% qemu=%s\n' "$(date '+%Y-%m-%d %H:%M:%S')" "${l}" "${free_pct:-?}" "${q}"
        if [ -n "${free_pct}" ] && [ "${free_pct}" -lt "${MINFREE}" ]; then
          echo "ERROR MEMORY-GUARD free ${free_pct}% < ${MINFREE}% at $(date '+%H:%M:%S'): stopping QEMU"
          touch "${WD_FLAG}"; pkill -x qemu-system-aarch64
        fi
        sleep 60
      done ) > "${E}/${tag}_host_load.log" 2>&1 &
    HL=$!
    echo "-- j24a boot ${tag} (${m}) $(date '+%H:%M:%S')"
    python3 -I scripts/host_stall_canary.py "${E}/${tag}_canary.log" "${E}/.canary_stop_${tag}" 35 & CN=$!
    if command -v caffeinate >/dev/null 2>&1; then
      J23D_POLL="${J23D_POLL:-15}" J23D_SERIAL_DIR="${T24}/${E}" caffeinate -i bash scripts/j23d_run_qemu.sh "${tag}" "${J24A_MAXSEC:-3600}"; b=$?
    else
      J23D_POLL="${J23D_POLL:-15}" J23D_SERIAL_DIR="${T24}/${E}" bash scripts/j23d_run_qemu.sh "${tag}" "${J24A_MAXSEC:-3600}"; b=$?
    fi
    touch "${E}/.canary_stop_${tag}"; wait "${CN}" 2>/dev/null; CN=""; rm -f "${E}/.canary_stop_${tag}"
    hl_off; tripped
    [ -f "${E}/qnx_${tag}.serial.log" ] && tr -d '\r' < "${E}/qnx_${tag}.serial.log" > "${E}/qnx_${tag}.serial.clean.log"
    if [ "${b}" -ne 0 ]; then echo "ERROR j24a boot ${tag} rc=${b}"; rc=8; continue; fi
    if python3 -I scripts/j24a_qnx_check.py check-tiered "${E}/qnx_${tag}.serial.clean.log" "${tag}" "${m}" "${E}/${tag}_canary.log" > "${E}/qnx_${tag}.check.txt" 2>&1; then
      echo "J24A ${tag} PASS $(date '+%H:%M:%S')"
    else
      echo "J24A ${tag} FAIL $(date '+%H:%M:%S') ($(grep -E '^CHECK ' "${E}/qnx_${tag}.check.txt"))"; rc=8
    fi
    grep -E "^INFO " "${E}/qnx_${tag}.check.txt"
  done
  cp "${E}/bak_options" qemu_image/local/options
  [ "${rc}" -eq 0 ] || { echo "ERROR J24A: at least one boot failed (all boots are reported above)"; exit 8; }
  echo "J24A PASS $(date '+%H:%M:%S')"
}

step_summary() {
  echo "== summary"
  {
    echo "# qnx_rerun summary $(date '+%Y-%m-%d %H:%M:%S')"
    echo "fingerprint j24 $(fp "${T24}")  j24c $(fp "${TC}")  g23 $(fp "${TG}")"
    grep -hE "^(LEARN|J24B|G23S|J24C|J24A) " "${LOG}"
    for f in "${T24}/evidence/j24b/qnx/qnx_all.log" "${TG}/evidence/g23/qnx_all.log" "${TC}/evidence/j24c/qnx/qnx_all.log" "${T24}"/evidence/j24a/qnx/qnx_*.check.txt; do
      [ -f "${f}" ] && grep -hE "^(PASS|FAIL|INFO|CHECK) " "${f}"
    done
  } > "${W}/RERUN_SUMMARY.txt"
  echo "summary: ${W##*/}/RERUN_SUMMARY.txt"
}

for s in ${STEPS}; do
  case "${s}" in
    stage) step_stage ;; learn) step_learn ;; j24b) step_j24b ;; g23s) step_g23s ;; j24c) step_j24c ;; j24a) step_j24a ;; summary) step_summary ;;
    *) echo "ERROR unknown step ${s}"; exit 2 ;;
  esac
done
echo "=== qnx_rerun ALL REQUESTED STEPS DONE $(date '+%Y-%m-%d %H:%M:%S')"
exit 0
