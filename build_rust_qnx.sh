#!/usr/bin/env bash
# build_rust_qnx.sh - standalone QNX SDP 8.0.6 cross-build wrapper for rust_port/ (no_std, panic=abort, feature=c_lib).
# Extracted from the recorded M5 build in evidence/qnx_806/cpu_offline_20261201/PROBE_RUN_R.sh:94 and aligned with
# qnx_target/Makefile:106-115 (`make -C qnx_target qnx-aarch64-rust` / `qnx-x86_64-rust`).
# Packaged from the recorded command after local SDP cleanup; not re-executed separately in a live SDP container.
#
# Environment:
#   QNX_SDP_DIR        Path to QNX SDP 8.0.6 (default: ./qnx800)
#   QNX_USER_DIR       Path to QNX licence directory ~/.qnx (default: ./.qnx)
#   QNX_SDP_MOUNT_OPTS Docker mount suffix for SDP (default: :ro)
#   V2V_QCC_IMAGE      linux/amd64 container image (default: ubuntu:22.04)
#   OUT_DIR            Output directory (default: ./qnx_target/build)
#   RUST_TARGETS       "aarch64" (default), "x86_64", or "all"
#   RUST_FEATURES      Optional space-separated extra features (e.g. fix_n1 fix_equiv)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
QNX_SDP_DIR="${QNX_SDP_DIR:-${HERE}/qnx800}"
QNX_USER_DIR="${QNX_USER_DIR:-${HERE}/.qnx}"
MOUNT_OPTS="${QNX_SDP_MOUNT_OPTS:-:ro}"
V2V_QCC_IMAGE="${V2V_QCC_IMAGE:-ubuntu:22.04}"
OUT_DIR="${OUT_DIR:-${HERE}/qnx_target/build}"
RUST_TARGETS="${RUST_TARGETS:-aarch64}"

for req in "${QNX_SDP_DIR}/qnxsdp-env.sh" "${HERE}/rust_port/src/lib.rs"; do
  [ -e "${req}" ] || { echo "ERROR: missing ${req} (set QNX_SDP_DIR to your QNX SDP 8.0.6 root)" >&2; exit 2; }
done
command -v docker >/dev/null 2>&1 || { echo "ERROR: docker not found in PATH" >&2; exit 2; }

case "${RUST_TARGETS}" in
  aarch64) TARGET_PAIRS="aarch64:aarch64-unknown-nto-qnx800" ;;
  x86_64)  TARGET_PAIRS="x86_64:x86_64-pc-nto-qnx800" ;;
  all)     TARGET_PAIRS="aarch64:aarch64-unknown-nto-qnx800 x86_64:x86_64-pc-nto-qnx800" ;;
  *)       echo "ERROR: RUST_TARGETS must be aarch64, x86_64, or all (got '${RUST_TARGETS}')" >&2; exit 2 ;;
esac

EXTRA_CFG=""
for f in ${RUST_FEATURES:-}; do
  case "${f}" in
    *[!A-Za-z0-9_]*) echo "ERROR: invalid feature name '${f}'" >&2; exit 2 ;;
    *) EXTRA_CFG="${EXTRA_CFG} --cfg 'feature=\"${f}\"'" ;;
  esac
done

mkdir -p "${OUT_DIR}"
REL_OUT="$(python3 -c 'import os,sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "${OUT_DIR}" "${HERE}")"
case "${REL_OUT}" in
  ../*|..) echo "ERROR: OUT_DIR (${OUT_DIR}) must be inside ${HERE}" >&2; exit 2 ;;
esac

docker run --rm --platform linux/amd64 \
  -v "${HERE}:/workspace" \
  -v "${QNX_SDP_DIR}:/workspace/qnx800${MOUNT_OPTS}" \
  -v "${QNX_USER_DIR}:/root/.qnx" \
  "${V2V_QCC_IMAGE}" bash -c "
    set -euo pipefail
    source /workspace/qnx800/qnxsdp-env.sh
    rustc --version
    cd /workspace
    for pair in ${TARGET_PAIRS}; do
      arch=\${pair%%:*}
      triple=\${pair#*:}
      rustc --edition 2021 --crate-name v2v_core --crate-type staticlib \
        --cfg 'feature=\"c_lib\"'${EXTRA_CFG} \
        -C panic=abort -C opt-level=2 --target \"\${triple}\" \
        rust_port/src/lib.rs -o \"/workspace/${REL_OUT}/libv2v_core-\${arch}.a\"
      ls -l \"/workspace/${REL_OUT}/libv2v_core-\${arch}.a\"
    done
  "
