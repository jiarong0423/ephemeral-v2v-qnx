#!/usr/bin/env python3
"""Analyse twoav_runs.csv exactly as PROTOCOL_2AV_20261208 states. Read-only on the input; prints a report.

Usage: analyze_2av.py <twoav_runs.csv>
Exit 0 on success, 2 on a malformed or incomplete input.
"""
import csv
import statistics as st
import sys
from collections import defaultdict

ARMS = ["H", "N_tie", "N_random", "N_always", "N_never"]
BREACH = ["coll", "own_gap", "own_subl", "blind_stop", "sl_nostop", "ent_occ"]


def main() -> int:
    if len(sys.argv) != 2:
        print("ERROR usage: analyze_2av.py <twoav_runs.csv>", file=sys.stderr)
        return 2
    data = defaultdict(dict)  # (clr, arm) -> {key: row}
    with open(sys.argv[1], newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            key = (r["scene"], r["geo"], r["occ_p"], r["variant"], r["v_open_cmps"], r["trial"])
            data[(r["clr_cm"], r["arm"])][key] = r
    clrs = sorted({c for c, _ in data}, key=float)
    sizes = {len(v) for v in data.values()}
    if len(sizes) != 1 or len(data) != len(clrs) * len(ARMS):
        print(f"ERROR incomplete input: groups={len(data)} sizes={sizes}", file=sys.stderr)
        return 2
    for clr in clrs:
        print(f"\n=== clearance {clr} cm (runs per arm: {sizes.copy().pop()})")
        print("arm       takeover%  both_done%  median_clear_s  mean_rev_cm  spot_stuck  breaches  min_lat_cm")
        for arm in ARMS:
            rows = list(data[(clr, arm)].values())
            n = len(rows)
            to = 100 * sum(int(r["takeover"]) for r in rows) / n
            done = 100 * sum(r["done0"] == "1" and r["done1"] == "1" for r in rows) / n
            clear = [float(r["clear_s"]) for r in rows if r["clear_censored"] == "0" and float(r["clear_s"]) > 0]
            rev = st.mean(float(r["rev_cm"]) for r in rows)
            stuck = sum(int(r["spot_stuck"]) for r in rows)
            breach = sum(int(r[k]) for r in rows for k in BREACH)
            # -1 is the simulator's sentinel for "the two cars were never side by side"; it is not a distance.
            lats = [float(r["min_lat_cm"]) for r in rows if float(r["min_lat_cm"]) >= 0.0]
            lat = min(lats) if lats else float("nan")
            med = st.median(clear) if clear else float("nan")
            print(f"{arm:9s} {to:9.3f}  {done:9.2f}  {med:13.1f}  {rev:11.1f}  {stuck:10d}  {breach:8d}  {lat:9.1f}")
        scene_names = sorted({k[0] for k in data[(clr, "H")]})
        for arm in ARMS:
            parts = [f"{s}:{st.mean(float(r['rev_cm']) for k, r in data[(clr, arm)].items() if k[0] == s):.1f}" for s in scene_names]
            print(f"  mean_rev_cm by scene {arm:8s}: {' '.join(parts)}")
        print("paired per trial, time until BOTH cars are through (negative = handshake faster):")
        h = data[(clr, "H")]
        for arm in ARMS[1:]:
            other = data[(clr, arm)]
            diffs, unpaired = [], 0
            per_scene = defaultdict(list)
            for key, a in h.items():
                b = other[key]
                if a["done0"] == a["done1"] == b["done0"] == b["done1"] == "1":
                    d = max(float(a["t0_s"]), float(a["t1_s"])) - max(float(b["t0_s"]), float(b["t1_s"]))
                    diffs.append(d)
                    per_scene[key[0]].append(d)
                else:
                    unpaired += 1
            if not diffs:
                print(f"  H - {arm:8s}: no paired trial (unpaired {unpaired})")
                continue
            n = len(diffs)
            fast = 100 * sum(d < 0 for d in diffs) / n
            slow = 100 * sum(d > 0 for d in diffs) / n
            scenes = " ".join(f"{s}:{st.median(v):+.1f}" for s, v in sorted(per_scene.items()))
            print(f"  H - {arm:8s}: median {st.median(diffs):+7.1f} s  mean {st.mean(diffs):+7.1f} s  H faster {fast:5.1f}%  slower {slow:5.1f}%  "
                  f"same {100 - fast - slow:5.1f}%  unpaired {unpaired}  by scene median {scenes}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
