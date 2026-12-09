#!/usr/bin/env bash
# run_indep_attacker.sh - scenarios from the independent attacker (independent/gen_indep.py, written from the rule text only) replayed against the entry
# (C, Rust, Python model, invariants) AND compared with the independent judge. Usage: SEED=2 N=30000 bash run_indep_attacker.sh   (needs out/adv_host from build.sh)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SEED="${SEED:-1}"; N="${N:-5000}"; OUT="${OUT:-${HERE}/out}"
D="${OUT}/indep_attacker_${SEED}"
rm -rf "${D}"; mkdir -p "${D}/corpus"
python3 -I - "${HERE}" "${SEED}" "${N}" "${D}/corpus" <<'PY'
import sys, json
here, seed, n, d = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
sys.path.insert(0, here); sys.path.insert(0, here + "/independent")
import schema, gen_indep
bad = 0
for i in range(n):
    s = gen_indep.generate(seed, i)
    if schema.validate(s):
        bad += 1; continue
    json.dump(s, open("%s/g%d_%06d.json" % (d, seed, i), "w"))
print("written %d rejected %d" % (n - bad, bad))
PY
python3 -I "${HERE}/run_round.py" --corpus-dir "${D}/corpus" --out "${D}/round" | tee "${D}/round.txt"
python3 -I "${HERE}/run_judge4.py" --judge "${HERE}/independent/judge4.py" --corpus-dir "${D}/corpus" --out "${D}/judge4" | tee "${D}/judge4.txt"
rm -rf "${D}/corpus"
echo "INDEP_DONE ${D}"
