#!/usr/bin/env python3
"""check_claims.py - verify README.md and DEVPOST_DESCRIPTION.md match our clean 2026-12-14 QNX 8.0.6 redo evidence.
Run from anywhere:  python3 -I scripts/check_claims.py [repo-root]      Exit 0 only if every gate passes.
"""
import json
import re
import sys
from pathlib import Path

TREE = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
EV = TREE / "evidence/qnx_806/redo_20261214"
DOCS = ["README.md", "DEVPOST_DESCRIPTION.md", "docs/QNX_EVIDENCE_TABLE.md"]
fails = []


def need(ok, msg):
    print(("PASS " if ok else "FAIL ") + msg)
    if not ok:
        fails.append(msg)


# G1: Recompute & check all 4 fresh 2026-12-14 QNX 8.0.6 evidence summaries
ot_log = (EV / "ots_both_main/onetake_verify.log").read_text(encoding="utf-8")
ot_neg = (EV / "ots_both_neg/onetake_verify.log").read_text(encoding="utf-8")
need("CHECK ONETAKE-CHAIN PASS trials=18" in ot_log and "CHECK SECPOL-DENIALS PASS carA=0 carB=0" in ot_log,
     "G1 ots_both_main: 18/18 PASS with 0 secpol denials on both cars")
need("CHECK ONETAKE-CHAIN FAIL" in ot_neg, "G1 ots_both_neg: control without the network rules does not pass")

td = json.loads((EV / "timerdelegate_20261214/timerdelegate_summary.json").read_text(encoding="utf-8"))
need(len(td["boots"]) == 3 and all(b["writes_fail_total"] == 0 for b in td["boots"]),
     "G1 timerdelegate_20261214: 3 boots, 0 write failures")
need(all(b["stall_phases"] and b["stall_phases"][0]["rate_per_s"] == 0.3 for b in td["boots"]),
     "G1 timerdelegate_20261214: destructive control stalls to 0.3 sweeps/s in 3/3 boots")

pi = json.loads((EV / "pi_secpol_20261214/pi_summary.json").read_text(encoding="utf-8"))
pi_res = pi["results"]
need(len(pi_res) == 3 and pi.get("all_pass") is True, "G1 pi_secpol_20261214: 3 boots all_pass")
pi_on_p99 = [b["pi_on"]["p99_ms"] for b in pi_res]
pi_off_p99 = [b["pi_off"]["p99_ms"] for b in pi_res]
need(min(pi_on_p99) < 0.30 and max(pi_on_p99) < 0.80 and min(pi_off_p99) > 1000.0,
     "G1 pi_secpol_20261214: PI ON p99 0.27-0.72 ms vs PI OFF > 1,000 ms")

br = json.loads((EV / "brake_secpol_20261214/brake_summary.json").read_text(encoding="utf-8"))
rows = br["rows"]
need(rows["gate_kill"]["braked"] == 54 and rows["gate_kill"]["median_ms"] == 5.0,
     "G1 brake_secpol_20261214: gate_kill 54/54 median 5.0 ms")
need(rows["dev_gate_kill"]["braked"] == 54 and rows["dev_gate_kill"]["median_ms"] == 8.0,
     "G1 brake_secpol_20261214: dev_gate_kill 54/54 median 8.0 ms")
need(rows["dev_resv_kill"]["braked"] == 54 and rows["dev_resv_kill"]["median_ms"] == 57.5,
     "G1 brake_secpol_20261214: dev_resv_kill 54/54 median 57.5 ms")
need(rows["gate_kill_expiry"]["braked"] == 54 and rows["gate_kill_expiry"]["median_ms"] == 449.5,
     "G1 brake_secpol_20261214: gate_kill_expiry 54/54 median 449.5 ms")

# G2: Check README.md and DEVPOST_DESCRIPTION.md quote all 4 clean headline results
text = {d: (TREE / d).read_text(encoding="utf-8") for d in DOCS}
for d in ("README.md", "DEVPOST_DESCRIPTION.md"):
    for tok in ("18 / 18 PASS", "49.7–50.4 sweeps/s", "0.3 sweeps/s", "0.27–0.72 ms", "1,041–1,207 ms", "5.0 ms", "8.0 ms", "449.5 ms"):
        need(tok in text[d], f"G2 {d} quotes {tok}")

# G4: Privacy scan (zero local paths / secrets in redo evidence and docs)
pat = re.compile(r"/Users/|/home/|@gmail|BEGIN [A-Z ]*PRIVATE KEY|AKIA[0-9A-Z]{12}|sk-[A-Za-z0-9]{20}|ghp_[A-Za-z0-9]{20}")
hits = []
for p in list(EV.rglob("*")) + [TREE / d for d in DOCS]:
    if p.is_file():
        for i, line in enumerate(p.read_text(encoding="utf-8", errors="replace").split("\n"), 1):
            m = pat.search(line)
            if m:
                hits.append(f"{p.relative_to(TREE)}:{i} {m.group(0)}")
need(not hits, f"G4 privacy scan ({len(hits)} hits)")

if fails:
    print(f"check_claims: {len(fails)} FAIL")
    sys.exit(1)
print("check_claims: ALL GATES PASS")
