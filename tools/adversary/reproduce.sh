#!/usr/bin/env bash
# reproduce.sh - rebuild the host adapter (real C code + Rust port), run the seeded attack families, then prove the harness has teeth by
# running the 14 built-in broken variants of the entry. Host only, no QNX licence, no network, no model.
#   REPO=<repo root> [COUNT=20] [INTENSITY=2] [SEED=1] bash tools/adversary/reproduce.sh
# Exit non-zero if: the build fails, any attack scenario breaks a rule (the entry is wrong), or any built-in broken variant is NOT caught (the harness is blind).
# The chain hash printed at the end depends only on SEED, COUNT, INTENSITY and the built code: two runs must print the same hash.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export REPO="${REPO:-$(cd "${HERE}/../.." && pwd)}"
COUNT="${COUNT:-20}"; INTENSITY="${INTENSITY:-2}"; SEED="${SEED:-1}"
OUT="${OUT:-${HERE}/out}"; export OUT
die() { echo "ERROR $*" >&2; exit 1; }
command -v python3 >/dev/null || die "python3 not found"
command -v cargo >/dev/null || die "cargo not found (the Rust port is part of the check)"
bash "${HERE}/build.sh" || die "build failed"
echo "== attack families: seed ${SEED}, ${COUNT} scenarios per family, intensity ${INTENSITY}"
python3 -I "${HERE}/run_round.py" --seed "${SEED}" --count "${COUNT}" --intensity "${INTENSITY}" --out "${OUT}/reproduce_run" | tee "${OUT}/reproduce_run.txt" || die "an attack scenario broke a rule (or nothing ran): see ${OUT}/reproduce_run/results.jsonl and the repro_*.json files"
echo "== same seed again: the chain hash must be identical"
python3 -I "${HERE}/run_round.py" --seed "${SEED}" --count "${COUNT}" --intensity "${INTENSITY}" --out "${OUT}/reproduce_run2" > "${OUT}/reproduce_run2.txt" || die "second run failed"
H1="$(python3 -c "import json;print(json.load(open('${OUT}/reproduce_run/summary.json'))['chain_sha256'])")"
H2="$(python3 -c "import json;print(json.load(open('${OUT}/reproduce_run2/summary.json'))['chain_sha256'])")"
printf 'run1 %s\nrun2 %s\n' "${H1}" "${H2}" > "${OUT}/reproduce_chain.txt"
[ "${H1}" = "${H2}" ] || die "same seed gave different chain hashes: ${H1} ${H2}"
echo "== broken variants of the entry (each must be caught)"
python3 -I "${HERE}/run_mutants.py" --out "${OUT}/reproduce_mutants" | tee "${OUT}/reproduce_mutants.txt" || die "a broken variant was not caught"
echo "== the same broken bits given to C, Rust AND the model (what the pre-state invariants alone can see; informational)"
python3 -I "${HERE}/run_mutants.py" --shared --out "${OUT}/reproduce_mutants_shared" | tee "${OUT}/reproduce_mutants_shared.txt"
echo "== ECDSA layer: bit flips, replay, key mismatch, check-before-signature order (real P-256, C and Rust in lockstep)"
OUT="${OUT}" python3 -I "${HERE}/sig_inject.py" --trials 20 --out "${OUT}/sig_inject" | tee "${OUT}/sig_inject.txt" || die "signature-layer injection found a failure"
echo "== independent judge (written from the rule text only) against the entry on the 551 external-model scenarios: must agree; the poisoned-spec judge must NOT"
python3 -I "${HERE}/run_judge4.py" --judge "${HERE}/independent/judge4.py" --corpus-dir "${HERE}/corpus_ai_round1" --out "${OUT}/judge4_clean" | tee "${OUT}/judge4_clean.txt"
grep -q "disagreements 0 " "${OUT}/judge4_clean.txt" || die "the independent judge disagrees with the entry (see ${OUT}/judge4_clean/judge4.json)"
python3 -I "${HERE}/run_judge4.py" --judge "${HERE}/independent/evil_judge4.py" --corpus-dir "${HERE}/corpus_ai_round1" --out "${OUT}/judge4_evil" | tee "${OUT}/judge4_evil.txt"
grep -q "disagreements 0 " "${OUT}/judge4_evil.txt" && die "the poisoned-spec judge agrees with the entry: the comparison is blind"
echo "== finding F1 regression (findings/README.md): two near-half-ring clock jumps must no longer let a replay or a floored sender through"
python3 -I "${HERE}/run_round.py" --corpus-dir "${HERE}/findings" --out "${OUT}/finding_f1" > "${OUT}/finding_f1.txt" 2>&1 || die "F1 regression: $(tail -n 1 "${OUT}/finding_f1.txt")"
tail -n 1 "${OUT}/finding_f1.txt"
python3 -I "${HERE}/run_judge4.py" --judge "${HERE}/independent/judge4.py" --corpus-dir "${HERE}/findings" --out "${OUT}/finding_f1_judge" > "${OUT}/finding_f1_judge.txt" 2>&1 || die "F1 judge: $(tail -n 1 "${OUT}/finding_f1_judge.txt")"
grep -q "disagreements 0 " "${OUT}/finding_f1_judge.txt" || die "F1: independent judge disagrees: $(tail -n 1 "${OUT}/finding_f1_judge.txt")"
tail -n 1 "${OUT}/finding_f1_judge.txt"
echo "== known open limitation F2 (findings/README.md): both scenarios must STILL trip INV_REPLAY (informational: replay window is finite on a wrapping round)"
if python3 -I "${HERE}/run_round.py" --corpus-dir "${HERE}/findings_open" --out "${OUT}/finding_f2" > "${OUT}/finding_f2.txt" 2>&1; then echo "F2 no longer reproduces: the entry was changed"; else grep -q "INV_REPLAY" "${OUT}/finding_f2.txt" && tail -n 1 "${OUT}/finding_f2.txt" || die "F2 run failed for another reason: $(tail -n 1 "${OUT}/finding_f2.txt")"; fi
echo "chain ${H1}"
echo "REPRODUCE OK"
