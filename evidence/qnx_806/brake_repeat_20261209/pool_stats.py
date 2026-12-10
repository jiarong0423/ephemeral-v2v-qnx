#!/usr/bin/env python3
"""Pool the effective gate-kill trials of the 12-09 repeat runs (full + fixed) and print the numbers used in the text.

Default: reads runs/<tag>/trials_all.csv, writes work/pool_stats.json.
Published layout: pool_stats.py --dir <evidence folder> --out stats.json reads <dir>/trials_all_<tag>.csv.
Exit: 0 ok, 2 missing input.
"""
import argparse
import csv
import json
import math
import statistics
import sys
from decimal import ROUND_HALF_UP, Decimal
from pathlib import Path

HERE = Path(__file__).resolve().parent
TAGS = ("full", "fixed")
SPEED = Decimal("0.3")   # m/s, the crawl speed used in the public text


def rank(values, q):
    return values[math.ceil(q * len(values)) - 1]


def one(value):
    return float(Decimal(str(value)).quantize(Decimal("0.1"), rounding=ROUND_HALF_UP))


def block(values):
    return {"n": len(values), "min": values[0], "median": statistics.median(values), "p95": rank(values, 0.95),
            "p99": rank(values, 0.99), "max": values[-1], "over_10ms": sum(v > 10 for v in values)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dir")
    parser.add_argument("--out")
    args = parser.parse_args()
    rows = []
    for tag in TAGS:
        path = Path(args.dir) / f"trials_all_{tag}.csv" if args.dir else HERE / "runs" / tag / "trials_all.csv"
        if not path.is_file():
            print(f"ERROR missing {path}", file=sys.stderr)
            return 2
        rows += [dict(r, tag=tag) for r in csv.DictReader(open(path, encoding="utf-8"))]
    out = {"boots": len({(r["tag"], r["boot"]) for r in rows}),
           "classes": {c: sum(r["class"] == c for r in rows) for c in ("braked", "after_exit", "left_before_act", "not_killed")}}
    for row in ("gate_kill", "gate_kill_expiry"):
        braked = [r for r in rows if r["row"] == row and r["class"] == "braked"]
        values = sorted(int(r["onset_to_brake_ms"]) for r in braked)
        per_boot = {}
        for r in braked:
            per_boot.setdefault(f"{r['tag']}_boot{r['boot']}", []).append(int(r["onset_to_brake_ms"]))
        safe = sorted(int(r["onset_to_safe_ms"]) for r in braked if int(r["onset_to_safe_ms"]) >= 0)
        out[row] = block(values)
        out[row].update({
            "per_boot_max": {k: max(v) for k, v in sorted(per_boot.items())},
            "travel_mm_median": one(SPEED * Decimal(str(statistics.median(values)))),
            "travel_mm_max": one(SPEED * values[-1]),
            "safe_min": safe[0], "safe_median": statistics.median(safe), "safe_max": safe[-1],
        })
        out[row]["by_path"] = {how: block(sorted(int(r["onset_to_brake_ms"]) for r in braked if r["death_how"] == how))
                               for how in sorted({r["death_how"] for r in braked})}
    kill, expiry = out["gate_kill"], out["gate_kill_expiry"]
    out["ratio_median"] = round(expiry["median"] / kill["median"], 1)
    out["ratio_worst_over_best"] = round(expiry["min"] / kill["max"], 1)
    out["entries_without_permit"] = sum(int(r["entries_without_permit"]) for r in rows)
    text = json.dumps(out, indent=1)
    target = Path(args.out) if args.out else HERE / "work/pool_stats.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
