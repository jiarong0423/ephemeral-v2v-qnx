#!/usr/bin/env bash
# reproduce.sh - rebuild the B4M4 host simulator and rerun the published experiments. Host simulation only; no QNX needed.
#
#   bash b4m4_sim/reproduce.sh headline   # 8,910 settings x 200 trials, compared column by column with the published CSV
#   bash b4m4_sim/reproduce.sh twoav      # two self-driving cars, hand-shake vs none, on the same geometry (270,000 runs)
#
# Needs: a C compiler, OpenSSL 3 headers (set OPENSSL_PREFIX if not found), python3. One process, about 210 MB of memory;
# headline takes about 7 minutes and twoav about 2 minutes on an Apple Silicon laptop (verified there only).
# Environment: REPO (repository root, default: parent of this folder), OUT (output folder, default: <this folder>/out).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="${REPO:-$(cd "${HERE}/.." && pwd)}"
OUT="${OUT:-${HERE}/out}"
MODE="${1:-headline}"
REG="${REPO}/qnx_reg_20261118/b4m4_registry.tsv"
PUBLISHED="${REPO}/qnx_reg_20261118/abl_full/spec2_b4m4abl.csv"
TRIALS=200
SHARDS=40

die() { echo "ERROR $*" >&2; exit 1; }
case "${MODE}" in headline|twoav) ;; *) die "usage: reproduce.sh [headline|twoav]" ;; esac
[ -f "${REG}" ] || die "registry not found: ${REG}"
[ "${MODE}" = twoav ] || [ -f "${PUBLISHED}" ] || die "published CSV not found: ${PUBLISHED}"

OSSL="${OPENSSL_PREFIX:-}"
if [ -z "${OSSL}" ]; then
  for p in /opt/homebrew/opt/openssl@3 /usr/local/opt/openssl@3 /usr; do
    [ -f "${p}/include/openssl/evp.h" ] && { OSSL="${p}"; break; }
  done
fi
[ -n "${OSSL}" ] || die "OpenSSL headers not found; set OPENSSL_PREFIX"

mkdir -p "${OUT}/bin" "${OUT}/strata"
LOG="${OUT}/reproduce.log"
say() { echo "$(date '+%H:%M:%S') $*" | tee -a "${LOG}"; }

DEFS=(-DV2V_SPEC2 -DV2V_J20 -DV2V_J21 -DV2V_J21B -DV2V_J22 -DV2V_J22B -DV2V_EMERG -DV2V_B4MAP -DV2V_B4M3 -DV2V_B4M4)
SIM="${OUT}/bin/sim"
say "build (${MODE})"
(cd "${HERE}/qnx_target" && cc -Wall -Wextra -O2 -ffp-contract=off -Iinclude "${DEFS[@]}" -I"${OSSL}/include" -L"${OSSL}/lib" \
  -Wl,-rpath,"${OSSL}/lib" src/v2v_ttl_resmgr.c -o "${SIM}" -lcrypto -lm) >"${OUT}/build.log" 2>&1 || die "build failed, see ${OUT}/build.log"

say "geometry strata"
env V2V_SPEC2_B4M4STRATA=1 V2V_B4M4_REG="${REG}" "${SIM}" --spec2-sim 1 --spec2-out "${OUT}/strata" >"${OUT}/strata.log" 2>&1 \
  || die "strata failed, see ${OUT}/strata.log"
STRATA="${OUT}/strata/strata.csv"

if [ "${MODE}" = twoav ]; then
  mkdir -p "${OUT}/twoav"
  say "two-car run"
  env V2V_B4M4_2AV=1 V2V_SPEC2_B4M4ABL=1 V2V_B4M4_REG="${REG}" V2V_B4M4_STRATA="${STRATA}" \
    "${SIM}" --spec2-sim "${TRIALS}" --spec2-out "${OUT}/twoav" >"${OUT}/twoav/run.log" 2>&1 || die "run failed, see ${OUT}/twoav/run.log"
  python3 -I -B "${HERE}/analyze_2av.py" "${OUT}/twoav/twoav_runs.csv" | tee "${OUT}/twoav/report.txt"
  say "DONE twoav: ${OUT}/twoav/report.txt"
  exit 0
fi

for i in $(seq 0 $((SHARDS - 1))); do
  d="${OUT}/shard_${i}"
  if [ -f "${d}/DONE" ]; then continue; fi
  mkdir -p "${d}"
  env V2V_SPEC2_B4M4ABL=1 V2V_B4M4_REG="${REG}" V2V_B4M4_STRATA="${STRATA}" V2V_B4M4_SHARD="${i}/${SHARDS}" \
    "${SIM}" --spec2-sim "${TRIALS}" --spec2-out "${d}" >"${d}/run.log" 2>&1 || die "shard ${i} failed, see ${d}/run.log"
  grep -q "RESULT: PASS" "${d}/run.log" || die "shard ${i} did not report PASS"
  rm -f "${d}/spec2_b4m4abl_runs.csv"
  touch "${d}/DONE"
  say "shard ${i} done"
done

python3 -I -B - "${OUT}" "${PUBLISHED}" "${SHARDS}" <<'PY' | tee -a "${LOG}"
import csv, sys
out, published, shards = sys.argv[1], sys.argv[2], int(sys.argv[3])
pub = {r["setting"]: r for r in csv.DictReader(open(published, newline="", encoding="utf-8"))}
mine = {}
for i in range(shards):
    for r in csv.DictReader(open(f"{out}/shard_{i}/spec2_b4m4abl.csv", newline="", encoding="utf-8")):
        mine[r["setting"]] = r
differ = {}
for name, row in pub.items():
    for key, value in row.items():
        if name not in mine or mine[name].get(key) != value:
            differ[key] = differ.get(key, 0) + 1
print(f"published settings={len(pub)} rerun={len(mine)} differing columns={differ or 'none'}")
for arm in ("A00", "A01", "A11"):
    rows = [r for r in mine.values() if r["arm"] == arm and r["clr_cm"] == "50"]
    trials = sum(int(r["trials"]) for r in rows)
    takeovers = sum(int(r["takeovers"]) for r in rows)
    print(f"{arm} at 50 cm: {takeovers}/{trials} = {100 * takeovers / trials:.3f}% take-over")
sys.exit(0 if len(pub) == len(mine) and not (set(differ) - {"registry_hash"}) else 1)
PY
say "DONE headline: results match the published CSV"
