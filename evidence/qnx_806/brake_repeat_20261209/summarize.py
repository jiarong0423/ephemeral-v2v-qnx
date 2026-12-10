#!/usr/bin/env python3
"""Classify every injected trial of one run and write trials_all.csv plus per-row statistics.

Classes:
  braked           the gate was killed while the vehicle was inside the segment and the actuation process fell back
  after_exit       the gate was killed after the vehicle had already left the segment (no brake needed)
  left_before_act  the vehicle still had a short way to go and left before the fallback could act
  not_killed       the planned kill time was past the 8 s trial window, so nothing was injected
Columns also hold the detection path (death_how: coiddeath = kernel pulse, esrch = send failed) and death_ms.

Usage: summarize.py [tag]                          reads runs/<tag>/boot*/serial.log, writes runs/<tag>/trials_all.csv
       summarize.py --evidence DIR --out OUT       reads DIR/<tag>_boot<k>.serial.log for tag full and fixed and writes
                                                   OUT/trials_all_<tag>.csv (DIR is the published evidence folder)
Exit: 0 ok, 2 no data, 3 a trial could not be classified.
"""
import argparse
import csv
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROWS = ("gate_kill", "gate_kill_expiry")


def field(line, pattern):
    found = re.search(pattern, line)
    if not found:
        raise ValueError(f"missing {pattern!r} in: {line[:80]}")
    return found.group(1)


def classify(serial, boot, patched=False):
    """patched=True: the kill schedule of fixes.patch (fix 1: (k % 2 ? 3500 : 1800) + ((k % 18) / 2) * 400); False: the unmodified schedule."""
    lines = serial.read_text(encoding="utf-8", errors="replace").splitlines()
    seen = {}
    for line in lines:
        found = re.match(r"\[DIAG\] (gate_kill(?:_expiry)?) (\d+) \[act\] t=(\d+) (ENTRY|EXIT) ", line)
        if found:
            seen.setdefault((found[1], int(found[2])), {})[found[4]] = int(found[3])
    for line in lines:
        if not line.startswith("[PROC] gate_kill"):
            continue
        row, trial = line.split()[1], int(field(line, r" trial (\d+)"))
        entry_ms = int(field(line, r"entry_ms (-?\d+)"))
        record = {
            "boot": boot, "row": row, "trial": trial,
            "planned_kill_ms": (1800 if trial % 2 == 0 else 3500) + ((trial % 18) // 2 if patched else trial // 2) * 400,
            "onset_to_brake_ms": int(field(line, r"onset->brake (-?\d+)")),
            "onset_to_safe_ms": int(field(line, r"onset->safe (-?\d+)")),
            "reason": field(line, r"fallback \d+ \(([^)]*)\)"),
            "death_how": field(line, r" death (\w+) death_ms"),
            "death_ms": int(field(line, r"death_ms (-?\d+)")),
            "entries_without_permit": int(field(line, r"wo\(act/oracle\) (\d+)/")),
        }
        if " fallback 1 " in line:
            record["class"] = "braked"
        elif field(line, r"gate_alive (\d)") == "1":
            record["class"] = "not_killed"
        else:
            events = seen.get((row, trial), {})
            if "ENTRY" not in events or "EXIT" not in events:
                raise ValueError(f"boot{boot} {row} trial {trial}: no ENTRY/EXIT lines")
            inside = events["EXIT"] - events["ENTRY"]
            record["class"] = "after_exit" if -entry_ms >= inside else "left_before_act"
        yield record


def write_csv(path, records):
    with open(path, "w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def report(records, boots):
    for row in ROWS:
        chosen = [r for r in records if r["row"] == row]
        counts = {c: sum(r["class"] == c for r in chosen) for c in ("braked", "after_exit", "left_before_act", "not_killed")}
        values = sorted(r["onset_to_brake_ms"] for r in chosen if r["class"] == "braked")
        print(f"{row}: planned={len(chosen)} {counts}")
        if values:
            rank = lambda q: values[math.ceil(q * len(values)) - 1]
            print(f"  onset->brake ms: n={len(values)} min={values[0]} median={statistics.median(values)} "
                  f"p95={rank(0.95)} p99={rank(0.99)} max={values[-1]} over_10ms={sum(v > 10 for v in values)}")
    print(f"entries_without_permit={sum(r['entries_without_permit'] for r in records)} boots={boots}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("tag", nargs="?", default="full")
    parser.add_argument("--evidence")
    parser.add_argument("--out")
    args = parser.parse_args()
    try:
        if args.evidence:
            if not args.out:
                print("ERROR --evidence needs --out", file=sys.stderr)
                return 2
            Path(args.out).mkdir(parents=True, exist_ok=True)
            for tag in ("full", "fixed"):
                serials = sorted(Path(args.evidence).glob(f"{tag}_boot*.serial.log"))
                if not serials:
                    print(f"ERROR no {tag}_boot*.serial.log in {args.evidence}", file=sys.stderr)
                    return 2
                records = [r for s in serials for r in classify(s, int(re.search(r"boot(\d+)", s.name).group(1)), patched=(tag == "fixed"))]
                write_csv(Path(args.out) / f"trials_all_{tag}.csv", records)
                print(f"[{tag}]")
                report(records, len(serials))
            return 0
        run_dir = HERE / "runs" / args.tag
        serials = sorted(run_dir.glob("boot*/serial.log"))
        if not serials:
            print(f"ERROR no serial logs under {run_dir}", file=sys.stderr)
            return 2
        records = [r for s in serials for r in classify(s, int(s.parent.name[4:]), patched=("fixed" in args.tag))]
        write_csv(run_dir / "trials_all.csv", records)
        report(records, len(serials))
        print(f"csv={run_dir / 'trials_all.csv'}")
        return 0
    except ValueError as error:
        print(f"ERROR {error}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
