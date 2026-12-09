#!/usr/bin/env python3
"""run_mutants.py - does the harness have teeth? The repository's own negative controls (the 14 V2V_RESV_ENTRY_NEG bits of
j24c/qnx_target/src/v2v_resv_entry.inc.c) are built-in broken variants of the entry: each one removes or loosens one rule. The adapter
runs C and Rust with such a bit set (the same bit in both), the judges (refmodel and invariants) run with the rules intact, and every
variant must be caught. A variant that is not caught is either equivalent (document it) or a hole in the harness.
Usage: run_mutants.py [--count N] [--intensity I] [--seed S] [--out DIR]     Exit: 0 all caught, 1 some not caught, 2/3 as run_round.py"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import refmodel as R  # noqa: E402

NAMES = {R.X_LEN: "longer buffers accepted", R.X_KIND: "any kind taken as request", R.X_NSEG: "segment only below table size", R.X_SELF: "own ID accepted",
         R.X_ROUND: "no hand-shake round window", R.X_SEGROUND: "no segment-round window", R.X_DIGEST: "no digest check", R.X_RELNH: "release by non-holder accepted",
         R.X_NOREPLAY: "no replay cache", R.X_WIN1: "window back to +-1", R.X_FUNB: "no upper limit F", R.X_ONEWIN: "one window for all senders",
         R.X_SHFLOOR: "one floor for all senders", R.X_NOCAP: "no limit against the receiver's clock"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--count", type=int, default=30)
    ap.add_argument("--intensity", type=int, default=2)
    ap.add_argument("--seed", default="mut1")
    ap.add_argument("--families", default="everything", help="all (ten core), extra (self_loop, table_state) or everything")
    ap.add_argument("--out", default=str(HERE / "out" / "mutants"))
    ap.add_argument("--shared", action="store_true", help="give the same broken bit to the C code, the Rust port AND the Python model (a misreading shared by all three): only the pre-state invariants can see it; informational, exit 0")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows, missed = [], 0
    for bit, name in NAMES.items():
        d = out / ("bit_%04x" % bit)
        p = subprocess.run([sys.executable, "-I", str(HERE / "run_round.py"), "--count", str(a.count), "--intensity", str(a.intensity), "--seed", a.seed, "--families", a.families,
                            "--impl-eneg", str(bit), "--shrink", "1", "--out", str(d)] + (["--ref-eneg", str(bit), "--inv-eneg", "0"] if a.shared else []), capture_output=True, text=True)
        if p.returncode not in (0, 1):
            print("ERROR run_round exit %d: %s" % (p.returncode, p.stderr.strip()[-300:]), file=sys.stderr)
            return p.returncode
        s = json.loads((d / "summary.json").read_text())
        # a variant counts as caught only by an oracle: C/Rust/model disagreement (DIFF_*), a broken pre-state invariant (INV_*) or availability (AVAIL); an ADAPTER failure is not detection
        oracle_kinds = {k: v for k, v in s["violation_kinds"].items() if k.startswith(("DIFF_", "INV_")) or k == "AVAIL"}
        caught = bool(oracle_kinds)
        missed += 0 if caught else 1
        first = next((json.loads(l) for l in open(d / "results.jsonl") if '"violation": {' in l), None)
        rows.append({"bit": "0x%x" % bit, "mutant": name, "caught": caught, "violations": s["violations"], "kinds": s["violation_kinds"],
                     "first": first["violation"]["kind"] if first else None, "repro_steps": first.get("repro_steps") if first else None})
        print("0x%04x %-40s %s %s" % (bit, name, "CAUGHT" if caught else "NOT CAUGHT", json.dumps(oracle_kinds, sort_keys=True)))
    (out / "mutants.json").write_text(json.dumps({"seed": a.seed, "count": a.count, "intensity": a.intensity, "mutants": rows, "not_caught": missed}, indent=1, sort_keys=True))
    if a.shared:
        print("shared-bug mode (C, Rust and model all broken the same way, invariants not told): pre-state invariants alone caught %d of %d" % (len(rows) - missed, len(rows)))
        return 0
    print("mutants %d not caught %d" % (len(rows), missed))
    return 1 if missed else 0


if __name__ == "__main__":
    sys.exit(main())
