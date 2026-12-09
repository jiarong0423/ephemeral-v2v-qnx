#!/usr/bin/env bash
# build.sh - build the host adapter against the real C source and the Rust port of the repository (no QNX needed).
# Usage: REPO=<repo root> [OPENSSL_PREFIX=<dir>] [OUT=<dir>] bash build.sh      Exit: 0 ok, 2 missing input, 3 compile failed
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="${REPO:-$(cd "${HERE}/../.." && pwd)}"
OUT="${OUT:-${HERE}/out}"
SRC="${REPO}/j24c/qnx_target/src/v2v_ttl_resmgr.c"
INC="${REPO}/j24c/qnx_target/include"
[ -f "${SRC}" ] || { echo "ERROR source not found: ${SRC}" >&2; exit 2; }
OSSL="${OPENSSL_PREFIX:-}"
if [ -z "${OSSL}" ]; then
  for p in /opt/homebrew/opt/openssl@3 /usr/local/opt/openssl@3 /usr; do
    [ -f "${p}/include/openssl/evp.h" ] && { OSSL="${p}"; break; }
  done
fi
[ -n "${OSSL}" ] || { echo "ERROR OpenSSL 3 headers not found (set OPENSSL_PREFIX)" >&2; exit 2; }
mkdir -p "${OUT}"
# the Rust port of the reservation entry, built out of tree (the repository is not written): cargo features c_lib,resv_entry
if ! CARGO_TARGET_DIR="${OUT}/rust_target" cargo build --release --offline --features c_lib,resv_entry --manifest-path "${REPO}/rust_port/Cargo.toml" > "${OUT}/cargo.log" 2>&1; then
  echo "ERROR cargo build failed, see ${OUT}/cargo.log" >&2; tail -n 5 "${OUT}/cargo.log" >&2; exit 3
fi
if ! cc -O1 -std=gnu11 -w -DV2V_SPEC2 -DV2V_RESV_ENTRY "-DV2V_C_SOURCE=\"${SRC}\"" -I"${INC}" -I"$(dirname "${SRC}")" -I"${OSSL}/include" \
     "${HERE}/adv_host.c" "${OUT}/rust_target/release/libv2v_core.a" -L"${OSSL}/lib" -lssl -lcrypto -lm -o "${OUT}/adv_host" 2> "${OUT}/build.log"; then
  echo "ERROR compile failed, see ${OUT}/build.log" >&2; tail -n 5 "${OUT}/build.log" >&2; exit 3
fi
if ! cc -O1 -std=gnu11 -w -DV2V_SPEC2 -DV2V_RESV_ENTRY "-DV2V_C_SOURCE=\"${SRC}\"" -I"${INC}" -I"$(dirname "${SRC}")" -I"${OSSL}/include" \
     "${HERE}/adv_sig_host.c" "${OUT}/rust_target/release/libv2v_core.a" -L"${OSSL}/lib" -lssl -lcrypto -lm -o "${OUT}/adv_sig_host" 2> "${OUT}/build_sig.log"; then
  echo "ERROR compile failed (signature adapter), see ${OUT}/build_sig.log" >&2; tail -n 5 "${OUT}/build_sig.log" >&2; exit 3
fi
echo "OK ${OUT}/adv_sig_host"
echo "OK ${OUT}/adv_host"
