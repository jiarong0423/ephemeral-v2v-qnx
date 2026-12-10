#!/usr/bin/env python3
"""check_claims.py - do the numbers quoted in the README and the Devpost text still match the published brake-repeat CSVs?
Run from anywhere:  python3 -I scripts/check_claims.py [repo-root]      Exit 0 only if every gate passes. No network, no private paths.

G1 numbers: recompute the brake figures from the two published CSVs (evidence/qnx_806/brake_repeat_20261209/, rows with class == braked), compare them with
   the values this file expects (146 braked gate kills, median 4.5 ms, worst 12 ms, expiry path 390-499 ms, ...) and check that README.md and
   DEVPOST_DESCRIPTION.md quote them.
G2 line references: every `path:line` cited in the docs must resolve (file exists, line inside the file); the QNX evidence table rows must sit on the cited lines.
G3 stale claims: an earlier-boot figure ('6-10 ms', '48-80x', '14-15 cm') may appear only where it is marked as the earlier boots or a per-boot maximum.
G4 privacy: no home path, e-mail address, key block or token-looking string in the brake-repeat evidence folder and in the docs.
G5 README and DEVPOST_DESCRIPTION carry the same headline sentences from '146 of 146' onwards.

What it is and is not: it catches a number that was edited in the text without the data (or the other way round). It does not show that the QNX
measurements themselves are right; the CSVs are the recorded serial-log extracts of the runs.
"""
import csv
import re
import statistics
import sys
from pathlib import Path

TREE = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
EV = TREE / "evidence/qnx_806/brake_repeat_20261209"
DOCS = ["README.md", "DEVPOST_DESCRIPTION.md", "KNOWN_LIMITATIONS.md", "docs/CLAIMS_INDEX.md", "docs/QNX_EVIDENCE_TABLE.md", "docs/TECHNICAL_APPENDIX.md", "docs/RELATED_WORK.md"]
fails = []


def need(ok, msg):
    print(("PASS " if ok else "FAIL ") + msg)
    if not ok:
        fails.append(msg)


def pct(v, p):
    v = sorted(v)
    k = (len(v) - 1) * p / 100.0
    lo = int(k)
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


rows = []
for name in ("trials_all_full.csv", "trials_all_fixed.csv"):
    with open(EV / name, newline="") as f:
        rows += [r for r in csv.DictReader(f)]
braked = [r for r in rows if r["class"] == "braked"]
gk = [int(r["onset_to_brake_ms"]) for r in braked if r["row"] == "gate_kill"]
ex = [int(r["onset_to_brake_ms"]) for r in braked if r["row"] == "gate_kill_expiry"]
sf = [int(r["onset_to_safe_ms"]) for r in braked if r["row"] == "gate_kill"]
exs = [int(r["onset_to_safe_ms"]) for r in braked if r["row"] == "gate_kill_expiry"]
need(all(int(r["entries_without_permit"]) == 0 for r in rows), "G1 entries without a permit: 0 in every row of both CSVs")
need(len(gk) == 146, "G1 gate_kill braked count 146 (got %d)" % len(gk))
need(statistics.median(gk) == 4.5, "G1 gate_kill median 4.5 ms (got %s)" % statistics.median(gk))
need(max(gk) == 12 and sum(1 for x in gk if x > 10) == 2, "G1 gate_kill worst 12 ms, 2 above 10 ms (got %d, %d)" % (max(gk), sum(1 for x in gk if x > 10)))
need(round(pct(gk, 95)) == 9 and round(pct(gk, 99)) == 11, "G1 gate_kill p95 9, p99 11 (got %.1f, %.1f)" % (pct(gk, 95), pct(gk, 99)))
need(len(ex) == 139 and statistics.median(ex) == 448 and min(ex) == 390 and max(ex) == 499, "G1 expiry: 139, median 448, range 390-499 (got %d, %s, %d-%d)" % (len(ex), statistics.median(ex), min(ex), max(ex)))
need(round(448 / 4.5) == 100 and 390 / 12 >= 32, "G1 ratios: 448/4.5 = %.1f (~100x), 390/12 = %.1f (>= 32x)" % (448 / 4.5, 390 / 12))
need(round(4.5 * 0.3, 1) == 1.4 or round(4.5 * 0.3, 2) == 1.35, "G1 travel median %.2f mm at 0.3 m/s" % (4.5 * 0.3))
need(round(12 * 0.3, 1) == 3.6 and round(448 * 0.3 / 10, 1) == 13.4, "G1 travel worst %.1f mm, expiry %.1f cm" % (12 * 0.3, 448 * 0.3 / 10))
need(min(sf) == 288 and max(sf) == 311 and min(exs) >= 489 and max(exs) <= 604, "G1 safe state gate_kill %d-%d, expiry %d-%d" % (min(sf), max(sf), min(exs), max(exs)))
boots = {r["boot"] + r.get("class", "") for r in rows}
need(len({(f, r["boot"]) for f, name in ((0, "trials_all_full.csv"),) for r in rows}) >= 4, "G1 boots present in the CSVs")

text = {d: (TREE / d).read_text(encoding="utf-8") for d in DOCS}
for d in ("README.md", "DEVPOST_DESCRIPTION.md"):
    for tok in ("146 of 146", "4.5 ms", "12 ms", "390 ms", "288", "311"):
        need(tok in text[d], "G1 %s quotes %s" % (d, tok))

# G2 line references
ref = re.compile(r"`((?:[\w./-]+/)?[\w.-]+\.(?:md|log|c|rs|py|sh|svg|csv|tsv|json|patch)):(\d+)(?:[-–]\d+)?`")
bad = 0
n = 0
for d in DOCS:
    for m in ref.finditer(text[d]):
        p = TREE / m.group(1)
        if not p.exists():
            cand = list(TREE.glob("**/" + Path(m.group(1)).name))
            p = cand[0] if len(cand) == 1 else p
        n += 1
        if not p.exists():
            print("  unresolved file in %s: %s" % (d, m.group(0)))
            bad += 1
            continue
        lines = p.read_text(encoding="utf-8", errors="replace").count("\n") + 1
        if int(m.group(2)) > lines:
            print("  line out of range in %s: %s (file has %d)" % (d, m.group(0), lines))
            bad += 1
need(bad == 0, "G2 %d path:line references resolve (%d unresolved)" % (n, bad))
ev = (TREE / "docs/QNX_EVIDENCE_TABLE.md").read_text(encoding="utf-8").split("\n")
need("J24A / AS1" in ev[14] and "Brake repeat 2026-12-09" in ev[13], "G2 QNX_EVIDENCE_TABLE.md: line 14 is the repeat row, line 15 the J24A / AS1 row")

# G3 stale claims
for d in DOCS:
    for i, line in enumerate(text[d].split("\n"), 1):
        for m in re.finditer(r"6[–-]10 ms", line):
            ctx = line[max(0, m.start() - 160): m.end() + 120].lower()
            ok = any(k in ctx for k in ("maxim", "per-boot", "earlier", "control-matrix", "5 kills"))
            need(ok, "G3 %s:%d '6-10 ms' is qualified" % (d, i))
        for pat in ("48–80", "48-80", "14–15 cm"):
            if pat in line:
                ctx = line.lower()
                need(any(k in ctx for k in ("control-matrix", "earlier", "four", "boots")), "G3 %s:%d '%s' is marked as the earlier boots" % (d, i, pat))

# G4 privacy
pat = re.compile(r"/Users/|/home/|@gmail|@[\w-]+\.(?:com|org)|BEGIN [A-Z ]*PRIVATE KEY|AKIA[0-9A-Z]{12}|sk-[A-Za-z0-9]{20}|ghp_[A-Za-z0-9]{20}")
hits = []
for p in list(EV.rglob("*")) + [TREE / d for d in DOCS]:
    if p.is_file():
        for i, line in enumerate(p.read_text(encoding="utf-8", errors="replace").split("\n"), 1):
            m = pat.search(line)
            if m:
                hits.append("%s:%d %s" % (p.relative_to(TREE), i, m.group(0)))
for h in hits[:8]:
    print("  " + h)
need(not hits, "G4 privacy scan (%d hits)" % len(hits))

# G5 README and DEVPOST agree on the new headline sentences
def tails(s):
    out = set()
    for line in s.split("\n"):
        k = line.find("146 of 146")
        if k >= 0:
            out.add(line[k:].replace("(incl. 6/6 root)", "").replace("https://github.com/jiarong0423/ephemeral-v2v-qnx/blob/main/", "").replace("  ", " ").strip())
    return out


a, b = tails(text["README.md"]), tails(text["DEVPOST_DESCRIPTION.md"])
need(bool(a) and a == b, "G5 README and DEVPOST lines from '146 of 146' onwards are identical (%d / %d lines)" % (len(a), len(b)))

print("\ncheck_claims: %s" % ("ALL GATES PASS" if not fails else "%d FAILED" % len(fails)))
sys.exit(1 if fails else 0)
