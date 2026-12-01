#!/usr/bin/env bash
# PROBE_RUN_R.sh (2026-12-01): copy of PROBE_RUN.sh for the RUST variant of the official server (build phase only; boots use PROBE_RUN.sh).
# Differences: needs OFFICIAL_REPO; builds rust_port as the c_lib staticlib with the SDK rustc exactly as build_rust_qnx.sh does (edition 2021,
# crate v2v_core, staticlib, --cfg feature="c_lib", -C panic=abort -C opt-level=2, --target aarch64-unknown-nto-qnx800), then links the
# official v2v_ttl_resmgr.c with -DV2V_USE_RUST + src/v2v_rs_stub.c + the library, as qnx_target/Makefile target qnx-aarch64-rust.
# PROBE_RUN.sh v2 <805|806> <build|boot> - extension probe image / boot in an isolated work copy (2026-11-24; hardened after the external red-team round, see
# docs/redteam_api_20261124/REDTEAM_EXT_VERIFIED_20261124.md). Never touches a frozen tree or the exploration copy it stages from.
#   805 = SDK scratch/qnx-ephemeral-v2v/qnx800 (the submission floor), staged from qnx_x_ev2_20261124 (sources of an earlier SDK, no 8.0.6 build changes)
#   806 = SDK scratch/qnx806_side/sdp (exploration line), staged from qnx_x_806_20261124
#   build: refuse while a qemu runs; idle gate; clean stage (rsync --delete, old image removed); compile probe_ext + probe_ipc (+ the C resource manager the
#          image builder needs) in the container; build the nopol image (OPT_USB=no, options verified); check the boot line (LDQNX present for 806, absent for 805)
#          and the probe names in ifs.build; write build_ok_<sdk>.txt (image sha, time). NO QEMU.
#   boot : needs APPROVALS/boot_<sdk>.txt (the owner's word, written by the main line only after he says it), a build_ok marker whose image sha still matches,
#          no boot from 2026-12-01, idle gate and a re-check right before the start (no qemu, no lock, no running container), ONE QEMU boot with the hardened
#          j23d script, host load sampled every 30 s into the evidence, one line appended to BOOT_LEDGER.tsv.
# Exit: 0 ok; 2 refused / setup; 3 compile; 4 image / boot; 5 probe output incomplete; 7 image identity mismatch; 8 stopped; j23d codes 6 / 9 pass through.
# One global stop file for every QNX driver: scratch/STOP_QNX_JOBS (checked in the idle wait and between phases).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK="${1:?805|806}"; PHASE="${2:?build|boot}"
S="<local-scratch>"   # 12-01 rebuild: the 11-24 trees were deleted on 11-27
case "${SDK}" in
  806) SDP="${S}/qnx806_side2/sdp"; USR="${S}/qnx806_side2/dotqnx_run"; WANT=44f563a0; BASE_DEF="${S}/qnx_x_probe806_20261201/base" ;;
  805) SDP="${S}/qnx-ephemeral-v2v/qnx800"; USR="${S}/qnx-ephemeral-v2v/.qnx"; WANT=0bd1ac92; BASE_DEF="${S}/qnx_x_ev2_20261124" ;;
  *) echo "usage: $0 <805|806> <build|boot>"; exit 2 ;;
esac
BASE="${PROBE_BASE:-${BASE_DEF}}"
W="${HERE}/work_${SDK}"; E="${W}/evidence/probe"; mkdir -p "${E}"
LOG="${E}/probe_driver.log"
log() { echo "$(date '+%Y-%m-%d %H:%M:%S') $*" | tee -a "${LOG}"; }
stop_requested() { [ -e "${S}/STOP_QNX_JOBS" ] || [ -e "${HERE}/STOP_PROBE" ]; }
free_pct() { memory_pressure 2>/dev/null | awk -F': ' '/free percentage/{gsub(/%/,"",$2); print $2+0}'; }
load1() { sysctl -n vm.loadavg 2>/dev/null | awk '{gsub(/[{}]/,""); print $1}'; }
H=$(shasum -a 256 "${SDP}/target/qnx/aarch64le/boot/sys/procnto-smp-instr" 2>/dev/null | cut -c1-8)
[ "${H}" = "${WANT}" ] || { log "REFUSE: SDK procnto hash '${H}' is not the expected ${WANT} for ${SDK}"; exit 2; }
[ -d "${BASE}" ] || { log "REFUSE: base copy ${BASE} missing"; exit 2; }
busy_now() {   # prints a reason and returns 0 when something forbids a start now
  pgrep -x qemu-system-aarch64 >/dev/null && { echo "a qemu process exists"; return 0; }
  [ -e /tmp/qnx_qemu.lock ] && { echo "/tmp/qnx_qemu.lock exists"; return 0; }
  # only the containers of THIS work (compile / image build) forbid a start; the owner's long-running containers of other projects are left alone
  if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
    [ -n "$(docker ps -q --filter ancestor=ubuntu:22.04 --filter ancestor=r1b-mkqnx:local 2>/dev/null)" ] && { echo "a QNX build container is running"; return 0; }
  fi
  return 1
}
if r=$(busy_now); then log "REFUSE: ${r}"; exit 2; fi
if [ "${PHASE}" = boot ]; then
  # 12-01: the owner lifted the "no boot from 2026-12-01" rule (include Rust, run first); boots allowed until the 12-15 deadline
  [ -s "${HERE}/APPROVALS/boot_${SDK}.txt" ] || { log "REFUSE: no approval file APPROVALS/boot_${SDK}.txt (the owner's word is required for every boot)"; exit 2; }
fi
t0=$(date +%s); ok=0
while :; do
  stop_requested && { log "STOP file found, abort before start"; exit 8; }
  l=$(load1); f=$(free_pct)
  if [ -n "${l}" ] && [ -n "${f}" ] && awk -v l="${l}" 'BEGIN{exit !(l+0<3.0)}' && [ "${f}" -ge 40 ]; then ok=$((ok+1)); else ok=0; fi
  log "sample load1=${l:-?} free=${f:-?}% idle_streak=${ok}/5"
  [ "${ok}" -ge 5 ] && break
  [ $(( $(date +%s) - t0 )) -ge "${WAIT_MAX:-3600}" ] && { log "ERROR host not idle within ${WAIT_MAX:-3600}s"; exit 2; }
  sleep 60
done
if r=$(busy_now); then log "REFUSE after the idle wait: ${r}"; exit 2; fi
if [ "${PHASE}" = build ]; then
  docker info >/dev/null 2>&1 || { log "ERROR docker is not running"; exit 2; }
  rm -f "${E}/build_ok_${SDK}.txt"
  log "stage ${W} from ${BASE} (rsync --delete; old image removed)"
  rm -rf "${W}/qemu_image/output" "${W}/qnx_target/build_probe/${SDK}"
  rsync -a --delete --exclude evidence --exclude 'qemu_image/output' --exclude 'qnx_target/build_j24' --exclude 'qnx_target/build_probe' --exclude 'work_*' "${BASE}/" "${W}/" || { log "ERROR rsync"; exit 2; }
  cp "${HERE}/src/probe_ext.c" "${HERE}/src/probe_ipc.c" "${HERE}/src/probe_ext3.c" "${W}/qnx_target/src/"
  if [ -n "${OFFICIAL_REPO:-}" ]; then   # official-version stability test: the public server source, unchanged, plus the separate harness
    for f in src/v2v_ttl_resmgr.c include/v2v_ephemeral.h; do
      cp "${OFFICIAL_REPO}/qnx_target/${f}" "${W}/qnx_target/${f}" || { log "ERROR copy official ${f}"; exit 2; }
      a=$(shasum -a 256 "${OFFICIAL_REPO}/qnx_target/${f}" | cut -c1-16); b=$(shasum -a 256 "${W}/qnx_target/${f}" | cut -c1-16)
      [ "${a}" = "${b}" ] || { log "ERROR official ${f} differs after copy"; exit 2; }
      log "official ${f} sha256 ${a} (from $(git -C "${OFFICIAL_REPO}" rev-parse --short HEAD 2>/dev/null))"
    done
    cp "${HERE}/src/v2v_shed_harness.c" "${W}/qnx_target/src/"
    cp "${OFFICIAL_REPO}/qnx_target/src/v2v_rs_stub.c" "${W}/qnx_target/src/" || { log "ERROR copy official v2v_rs_stub.c"; exit 2; }
    rm -rf "${W}/rust_port_src" && cp -R "${OFFICIAL_REPO}/rust_port/src" "${W}/rust_port_src" || { log "ERROR copy official rust_port/src"; exit 2; }
    log "official rust_port/src tree sha256 $(cd "${W}/rust_port_src" && find . -type f | sort | xargs shasum -a 256 | shasum -a 256 | cut -c1-16)"
  fi
  cp "${HERE}/scripts/probe_cmds.txt" "${W}/scripts/probe_cmds.txt"
  cp "${HERE}/scripts/j23d_run_qemu_hard.sh" "${W}/scripts/j23d_run_qemu.sh"
  cp "${HERE}/scripts/j23d_qnx_check.py" "${W}/scripts/j23d_qnx_check.py"   # end-marker guard (missing in the v3 boots, 2026-12-01)
  O="${W}/qemu_image/local/options"
  [ -f "${O}" ] || { log "ERROR no ${O}"; exit 2; }
  sed -i '' -E "s/^OPT_SECPOL=.*/OPT_SECPOL='no'/; s/^OPT_USB=.*/OPT_USB='no'/; s/^OPT_POLICY=.*/OPT_POLICY='none'/" "${O}"
  for kv in "OPT_SECPOL='no'" "OPT_USB='no'" "OPT_POLICY='none'"; do
    grep -qx "${kv}" "${O}" || { log "ERROR option line ${kv} is not in ${O} after the edit"; exit 2; }
  done
  stop_requested && { log "STOP file found, abort before compile"; exit 8; }
  OUTD="qnx_target/build_probe/${SDK}"; mkdir -p "${W}/${OUTD}"
  Q="qcc -Vgcc_ntoaarch64le -Wall -Wextra -O2"
  [ -n "${OFFICIAL_REPO:-}" ] || { log "ERROR PROBE_RUN_R.sh needs OFFICIAL_REPO"; exit 2; }
  RCMD="cd /workspace && rustc --version && rustc --edition 2021 --crate-name v2v_core --crate-type staticlib --cfg feature=\\\"c_lib\\\" -C panic=abort -C opt-level=2 --target aarch64-unknown-nto-qnx800 rust_port_src/lib.rs -o /workspace/${OUTD}/libv2v_core-aarch64.a && ls -l /workspace/${OUTD}/libv2v_core-aarch64.a && "
  HCMD=""; [ -n "${OFFICIAL_REPO:-}" ] && HCMD="${Q} -Iinclude src/v2v_shed_harness.c -o /workspace/${OUTD}/v2v_shed_harness-aarch64 && "
  CMD="${RCMD}cd /workspace/qnx_target && ${HCMD}${Q} -Iinclude src/probe_ext.c -o /workspace/${OUTD}/probe_ext-aarch64 && ${Q} -Iinclude src/probe_ipc.c -o /workspace/${OUTD}/probe_ipc-aarch64 -lm && ${Q} -Iinclude src/probe_ext3.c -o /workspace/${OUTD}/probe_ext3-aarch64 && ${Q} -DV2V_USE_RUST -Iinclude src/v2v_ttl_resmgr.c src/v2v_rs_stub.c /workspace/${OUTD}/libv2v_core-aarch64.a -o /workspace/${OUTD}/v2v-ttl-resmgr-aarch64 -lcrypto -lm && ls -l /workspace/${OUTD}"
  log "compile with SDK ${SDK}"
  docker run --rm --platform linux/amd64 -v "${W}:/workspace" -v "${SDP}:/workspace/qnx800:ro" -v "${USR}:/root/.qnx" "${V2V_QCC_IMAGE:-ubuntu:22.04}" \
    bash -c "set -euo pipefail; source /workspace/qnx800/qnxsdp-env.sh; ${CMD}" > "${E}/compile_${SDK}.log" 2>&1 || { log "COMPILE FAILED (see ${E}/compile_${SDK}.log)"; tail -15 "${E}/compile_${SDK}.log"; exit 3; }
  cp "${SDP}/target/qnx/aarch64le/bin/kpipe" "${W}/${OUTD}/kpipe-aarch64" || { log "ERROR no kpipe in ${SDP}"; exit 3; }   # shipped kpipe manager for probe v4
  tail -4 "${E}/compile_${SDK}.log" | tee -a "${LOG}"
  ( cd "${W}" && shasum -a 256 "${OUTD}"/*-aarch64 > "${E}/binaries_${SDK}.sha256" )
  stop_requested && { log "STOP file found, abort before image"; exit 8; }
  log "image (nopol, OPT_USB=no)"
  ( cd "${W}" && QNX_SDP_DIR="${SDP}" QNX_USER_DIR="${USR}" QNX_SDP_MOUNT_OPTS=':ro' V2V_MKIMG_IMAGE=r1b-mkqnx:local V2V_VARIANT=c V2V_BOOT_CMDS=scripts/probe_cmds.txt \
      V2V_BOOT_BINDIR="${OUTD}" V2V_BOOT_BINS="probe_ext probe_ipc probe_ext3 kpipe${OFFICIAL_REPO:+ v2v_shed_harness}" V2V_RESMGR="${OUTD}/v2v-ttl-resmgr-aarch64" V2V_SRC_REV="probe-${SDK}" \
      bash build_qnx_image.sh > "${E}/image_${SDK}.log" 2>&1 ) || { log "IMAGE FAILED (see ${E}/image_${SDK}.log)"; tail -15 "${E}/image_${SDK}.log"; exit 4; }
  IB="${W}/qemu_image/output/build/ifs.build"
  [ -f "${W}/qemu_image/output/ifs.bin" ] && [ -f "${IB}" ] || { log "IMAGE FAILED: no ifs.bin / ifs.build"; exit 4; }
  SB="${W}/qemu_image/output/build/system.build"; PS="${W}/qemu_image/output/build/post_startup.sh"   # the programs live in the system partition list, not in ifs.build
  grep -q "bin/probe_ext=" "${SB}" && grep -q "bin/probe_ipc=" "${SB}" && grep -q "bin/probe_ext3=" "${SB}" && grep -q "bin/kpipe=" "${SB}" || { log "IMAGE FAILED: probe_ext / probe_ipc not in system.build"; exit 4; }
  if [ -n "${OFFICIAL_REPO:-}" ]; then grep -q "bin/v2v_shed_harness=" "${SB}" && grep -q "run vehicles" "${PS}" || { log "IMAGE FAILED: official test image lacks the harness or its run line"; exit 4; }
  elif [ -n "${CS_MATRIX:-}" ]; then grep -q "run cell_" "${PS}" || { log "IMAGE FAILED: matrix post_startup.sh runs no cell"; exit 4; }; else
  grep -q "run probe_ext" "${PS}" && grep -q "run probe_ipc" "${PS}" || { log "IMAGE FAILED: post_startup.sh does not run the probes"; exit 4; }
  fi
  if [ -n "${CS_EXPECT_NO_CLOCKIST:-}" ]; then grep "procnto-smp-instr" "${IB}" | grep -q -- "-C0,253" && { log "IMAGE FAILED: matrix image M3 must NOT have -C0,253"; exit 4; }
  else grep "procnto-smp-instr" "${IB}" | grep -q -- "-C0,253" || { log "IMAGE FAILED: procnto line has no -C0,253 (local opt_scripts/opt_clockist, probe v5)"; exit 4; }; fi
  if [ "${SDK}" = 806 ]; then grep -q "LDQNX=" "${IB}" || { log "IMAGE IDENTITY FAILED: no LDQNX in the 8.0.6 boot line"; exit 7; }
  else grep -q "LDQNX=" "${IB}" && { log "IMAGE IDENTITY FAILED: LDQNX in an image of an earlier SDK"; exit 7; }; fi
  SHA=$(shasum -a 256 "${W}/qemu_image/output/ifs.bin" | cut -c1-16)
  printf 'sdk=%s\nifs_sha=%s\nbuilt=%s\nbinaries=%s\n' "${SDK}" "${SHA}" "$(date '+%F %T')" "$(cut -c1-16 "${E}/binaries_${SDK}.sha256" | tr '\n' ' ')" > "${E}/build_ok_${SDK}.txt"
  log "BUILD_DONE rc=0 ifs.bin ${SHA} (no QEMU, no boot)"
  exit 0
fi
# ---- boot phase
M="${E}/build_ok_${SDK}.txt"
[ -f "${M}" ] && [ -f "${W}/qemu_image/output/ifs.bin" ] || { log "REFUSE: no build_ok marker or no image: run '$0 ${SDK} build' first"; exit 2; }
SHA=$(shasum -a 256 "${W}/qemu_image/output/ifs.bin" | cut -c1-16)
grep -qx "ifs_sha=${SHA}" "${M}" || { log "IMAGE IDENTITY FAILED: ifs.bin ${SHA} is not the image the build marker describes"; exit 7; }
stop_requested && { log "STOP file found, abort before boot"; exit 8; }
[ -f "${W}/scripts/j23d_qnx_check.py" ] || { log "REFUSE: no end-marker guard ${W}/scripts/j23d_qnx_check.py (the boot would run to its timeout)"; exit 2; }
LOADLOG="${E}/host_load_during_boot_${SDK}.log"; : > "${LOADLOG}"
( while :; do echo "$(date '+%F %T') load=$(sysctl -n vm.loadavg 2>/dev/null) free=$(memory_pressure 2>/dev/null | awk -F': ' '/free percentage/{print $2}') qemu=$(pgrep -x qemu-system-aarch64 >/dev/null && echo yes || echo no)" >> "${LOADLOG}"; sleep 30; done ) &
SAMP=$!
trap 'kill "${SAMP}" 2>/dev/null' EXIT
log "boot ${SDK} image ${SHA} (one QEMU, TCG, -smp 2 -m 1024); approval: $(head -c 160 "${HERE}/APPROVALS/boot_${SDK}.txt" | tr '\n' ' ')"
( cd "${W}" && J23D_SERIAL_DIR="${E}" J23D_LOCK_WAIT=600 bash scripts/j23d_run_qemu.sh "probe${SDK}" 2400 ) > "${E}/boot_${SDK}_stdout.log.new" 2>&1
rc=$?
cat "${E}/boot_${SDK}_stdout.log.new" >> "${E}/boot_${SDK}_stdout.log"; rm -f "${E}/boot_${SDK}_stdout.log.new"
log "j23d_run_qemu.sh finished rc=${rc}"
kill "${SAMP}" 2>/dev/null
tr -d '\r' < "${E}/qnx_probe${SDK}.serial.log" > "${E}/qnx_probe${SDK}.serial.clean.log"
grep -E '^\[(PROBE|P3|U2|U3|IPCPROBE|QNXRUN)\]' "${E}/qnx_probe${SDK}.serial.clean.log" | tee -a "${LOG}"
if [ "${rc}" -eq 0 ]; then
  if grep -q 'run vehicles' "${W}/qemu_image/output/build/post_startup.sh" 2>/dev/null; then   # official-version test image
    grep -q '^\[SHED-VEH\] end ' "${E}/qnx_probe${SDK}.serial.clean.log" && grep -q '^\[SHED-PM\] summary ' "${E}/qnx_probe${SDK}.serial.clean.log" || { log "ERROR official test output incomplete"; rc=5; }
  elif grep -q 'run cell_' "${W}/qemu_image/output/build/post_startup.sh" 2>/dev/null; then   # matrix image: every cell must print its result line
    nc=$(grep -c 'run cell_' "${W}/qemu_image/output/build/post_startup.sh"); nr=$(grep -c '^\[CPUSHED\] cell=.* result ' "${E}/qnx_probe${SDK}.serial.clean.log")
    [ "${nr}" -eq "${nc}" ] || { log "ERROR matrix output incomplete: ${nr} result lines for ${nc} cells"; rc=5; }
  else
  grep -q '^\[PROBE\] end' "${E}/qnx_probe${SDK}.serial.clean.log" && grep -q '^\[IPCPROBE\] end' "${E}/qnx_probe${SDK}.serial.clean.log" && grep -q '^\[P3\] end' "${E}/qnx_probe${SDK}.serial.clean.log" || { log "ERROR probe output incomplete (no [PROBE] end or [IPCPROBE] end)"; rc=5; }
  fi
fi
pgrep -x qemu-system-aarch64 >/dev/null && log "WARN qemu still running" || log "no qemu process left"
[ -e /tmp/qnx_qemu.lock ] && log "WARN /tmp/qnx_qemu.lock still present" || log "lock released"
MAXL=$(awk '{for(i=1;i<=NF;i++) if($i ~ /^load=/){v=$(i+1); gsub(/[{}]/,"",v); if(v+0>m)m=v+0}} END{print m+0}' "${LOADLOG}")
printf '%s\tprobe\t%s\timage=%s\trc=%s\tload_samples=%s\tmax_load1=%s\n' "$(date '+%F %T')" "${SDK}" "${SHA}" "${rc}" "$(wc -l < "${LOADLOG}" | tr -d ' ')" "${MAXL}" >> "${HERE}/BOOT_LEDGER.tsv"
log "PROBE_BOOT_DONE rc=${rc}"
exit "${rc}"
