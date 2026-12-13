#!/usr/bin/env python3
"""ablation_table.py FILE.tsv [--check EXPECTED.txt] - one table: mechanism ON/OFF per row of the brake runs.

Input: comment lines (#), the header 'row<TAB>boot<TAB>trial<TAB>reason<TAB>onset_to_brake_ms<TAB>onset_to_safe_ms', one line per
trial (-1 = not braked). Arms (fixed): full = gate_kill; death watch off = gate_kill_expiry; permit mechanism off =
gate_kill_nottl (control: expected NOT to brake); silent gate = gate_hang; stopped gate = gate_stop.
Columns: n, braked, median / max / min of onset->brake (ms), worst/worst = fastest of the arm / slowest of 'full',
median/median = arm median / 'full' median, and status (coverage count only; fixed-grid rows never print a probability
bound). Rows are never pooled. The tool reports what the file says; it does not judge a run.
--check compares the printed table with a committed file and exits 1 on any difference.  --selftest: synthetic cases.
Exit: 0 ok, 1 table differs from --check, 2 bad input.
"""
import argparse
import statistics
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))   # python3 -I does not add the script directory

HEADER = "row\tboot\ttrial\treason\tonset_to_brake_ms\tonset_to_safe_ms"
ARMS = (  # label, row, death watch, permit TTL, gate fault, control (expected not to brake)
    ("full", "gate_kill", "ON", "ON", "killed", False),
    ("death watch off", "gate_kill_expiry", "OFF", "ON", "killed", False),
    ("permit mechanism off", "gate_kill_nottl", "OFF", "OFF", "killed", True),
    ("silent gate", "gate_hang", "ON", "ON", "alive, silent", False),
    ("stopped gate", "gate_stop", "ON", "ON", "SIGSTOP", False),
)
COLS = ("arm", "row", "death_watch", "permit_ttl", "gate_fault", "n", "braked", "median_ms", "max_ms", "min_ms",
        "worst_over_worst", "median_over_median", "status")


def load(text):
    lines = text.splitlines()
    fixture = bool(lines) and lines[0].startswith("# FIXTURE")
    body = [l for l in lines if l.strip() and not l.startswith("#")]
    if not body or body[0] != HEADER:
        raise ValueError(f"header must be {HEADER!r}")
    data, seen = {}, set()
    for line in body[1:]:
        f = line.split("\t")
        if len(f) != 6:
            raise ValueError(f"bad line {line!r}")
        key = (f[0], f[1], f[2])
        if key in seen:
            raise ValueError(f"duplicate trial {key}")
        seen.add(key)
        data.setdefault(f[0], []).append(int(f[4]))
    return fixture, data


def table(text):
    fixture, data = load(text)
    out = ["# ablation table: onset->brake after a gate fault, per mechanism arm (QEMU TCG, relative timings; rows are never pooled)",
           "# data: " + ("FIXTURE (synthetic, not evidence)" if fixture else "evidence file"),
           "# ratios: worst/worst = fastest of the arm / slowest of 'full'; median/median = arm median / 'full' median",
           " | ".join(COLS)]
    full = [v for v in data.get("gate_kill", []) if v >= 0]
    full_ok = bool(full) and len(full) == len(data.get("gate_kill", []))
    for label, row, dw, ttl, fault, control in ARMS:
        vals = data.get(row, [])
        hit = [v for v in vals if v >= 0]
        cells = [label, row, dw, ttl, fault, str(len(vals)), str(len(hit))]
        if not vals:
            cells += ["-"] * 5 + ["absent"]
        elif control:
            cells += ["-"] * 5 + ["control: expects 0 braked" if not hit else f"CONTROL BRAKED {len(hit)}"]
        elif not hit:
            cells += ["-"] * 5 + [f"MISSES {len(vals)}"]
        else:
            cells += [f"{statistics.median(hit):.1f}", str(max(hit)), str(min(hit))]
            if row == "gate_kill":
                cells += ["ref", "ref"]
            elif full_ok and len(hit) == len(vals):
                cells += [f"{min(hit) / max(max(full), 1):.1f}", f"{statistics.median(hit) / max(statistics.median(full), 0.5):.1f}"]
            else:
                cells += ["-", "-"]
            cells.append("all braked (coverage)" if len(hit) == len(vals) else f"MISSES {len(vals) - len(hit)}")
        out.append(" | ".join(cells))
    return "\n".join(out) + "\n"


def check(got, expected_path):
    want = Path(expected_path).read_text(encoding="utf-8")
    if got == want:
        print(f"ABLATION CHECK PASS (table equals {expected_path})")
        return 0
    g, w = got.splitlines(), want.splitlines()
    for i in range(max(len(g), len(w))):
        a, b = (g[i] if i < len(g) else "<none>"), (w[i] if i < len(w) else "<none>")
        if a != b:
            print(f"ABLATION CHECK FAIL line {i + 1}\n  got : {a}\n  want: {b}")
            break
    return 1


def selftest():
    import make_ablation_fixture as fx
    here = Path(__file__).resolve().parent
    expected = here / "fixtures" / "ablation_fixture.expected.txt"
    good = fx.text()
    bad = 0
    ok = table(good) == expected.read_text(encoding="utf-8")
    print(f"case 1 fixture table equals the committed expected table: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as handle:
        handle.write(expected.read_text(encoding="utf-8"))
        name = handle.name
    changed = good.replace("gate_kill\t2\t5\tgate_dead\t12\t312", "gate_kill\t2\t5\tgate_dead\t14\t314")
    ok = changed != good and table(changed) != table(good) and "| 14 |" in table(changed)
    print(f"case 2 one changed value changes the table (the CI comparison would fail): {'PASS' if ok else 'FAIL'}")
    bad += not ok
    Path(name).unlink()
    missed = good.replace("gate_kill\t1\t0\tgate_dead\t2\t302", "gate_kill\t1\t0\t-\t-1\t-1")
    ok = "MISSES 1" in table(missed) and "all braked" not in table(missed).splitlines()[4] and "%" not in table(good)
    print(f"case 3 a miss in 'full' shows MISSES 1, no probability bound and no ratios: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    try:
        table(good.replace("onset_to_brake_ms", "brake"))
        ok = False
    except ValueError:
        ok = True
    print(f"case 4 a wrong header is refused: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    print("ABLATION SELFTEST FAIL" if bad else "ABLATION SELFTEST ALL PASS (4 cases)")
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?")
    ap.add_argument("--check", metavar="EXPECTED")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.file:
        ap.error("input file missing")
    try:
        got = table(Path(a.file).read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        print(f"ERROR {error}")
        return 2
    sys.stdout.write(got)
    return check(got, a.check) if a.check else 0


if __name__ == "__main__":
    sys.exit(main())
