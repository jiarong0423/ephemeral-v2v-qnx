#!/usr/bin/env python3
"""run_chunks.py - the big seeded run in resumable chunks, each chunk a fresh run_round.py process (bounded memory), several workers in parallel.

  run_chunks.py --tag mass1 --scenarios 1000000 --intensity 1 --workers 3 [--families a,b] [--per-family 200]
A chunk = per-family x number of families scenarios with its own seed. A finished chunk leaves summary.json and is skipped on a rerun.
Final report: <out>/<tag>/REPORT.json and REPORT.md (scenarios, messages, violations, hash chain over the chunk hashes in order).
Exit: 0 all chunks done and no violation, 1 a violation was found (see the repro files), 2 bad input or a chunk failed.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
NFAM = 10


def chunk_ok(d, seed, per_family, intensity, nfam):
    """a finished chunk is reused only if its summary is complete and matches what this run would produce"""
    try:
        s = json.loads((d / "summary.json").read_text())
        return (str(s["seed"]) == str(seed) and s["intensity"] == intensity and s["count_per_family"] == per_family and s["scenarios"] == per_family * nfam
                and isinstance(s["violations"], int) and len(s["chain_sha256"]) == 64 and s["impl_eneg"] == 0 and s["ref_eneg"] == 0)
    except (OSError, ValueError, KeyError, TypeError):
        return False


def run_chunk(tag_dir, idx, seed, per_family, intensity, families, nfam):
    d = tag_dir / ("chunk_%06d" % idx)
    if chunk_ok(d, seed, per_family, intensity, nfam):
        return idx, "skipped", None
    if d.exists():
        for f in d.iterdir():
            f.unlink()
    cmd = [sys.executable, "-I", str(HERE / "run_round.py"), "--seed", str(seed), "--count", str(per_family), "--intensity", str(intensity),
           "--out", str(d), "--shrink", "5"]
    if families:
        cmd += ["--families", families]
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode not in (0, 1) or not chunk_ok(d, seed, per_family, intensity, nfam):
        return idx, "failed", "exit %d %s" % (p.returncode, (p.stderr or p.stdout)[-300:])
    return idx, "done", p.returncode


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--scenarios", type=int, required=True)
    ap.add_argument("--intensity", type=int, default=1)
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--per-family", type=int, default=200)
    ap.add_argument("--families")
    ap.add_argument("--seed-base", type=int, default=100000)
    ap.add_argument("--out", default=str(HERE / "out" / "mass"))
    a = ap.parse_args()
    if not (1 <= a.workers <= 4 and a.scenarios > 0 and a.per_family > 0):
        print("ERROR bad arguments (workers 1..4)", file=sys.stderr)
        return 2
    sys.path.insert(0, str(HERE))
    import families as F
    nfam = len({"all": F.FAMILIES, "extra": F.EXTRA_FAMILIES, "everything": F.ALL_FAMILIES}.get(a.families or "all") or a.families.split(","))
    per_chunk = a.per_family * nfam
    nchunks = -(-a.scenarios // per_chunk)
    tag_dir = Path(a.out) / a.tag
    tag_dir.mkdir(parents=True, exist_ok=True)
    for stale in ("REPORT.json", "REPORT.md"):
        (tag_dir / stale).unlink(missing_ok=True)      # a stale report must never survive a failed run
    log = open(tag_dir / "run.log", "a", encoding="utf-8")
    t0 = time.time()
    failed = []
    with ThreadPoolExecutor(max_workers=a.workers) as pool:
        futs = [pool.submit(run_chunk, tag_dir, i, a.seed_base + i, a.per_family, a.intensity, a.families, nfam) for i in range(nchunks)]
        for n, f in enumerate(futs, 1):
            idx, st, extra = f.result()
            if st == "failed":
                failed.append(idx)
                print("ERROR chunk %d failed: %s" % (idx, extra), file=sys.stderr)
            log.write("%s chunk %d %s %s (%d/%d, %.0fs)\n" % (time.strftime("%H:%M:%S"), idx, st, extra, n, nchunks, time.time() - t0)); log.flush()
    chain = hashlib.sha256()
    tot = {"scenarios": 0, "messages": 0, "violations": 0, "entered": 0, "applied": 0, "refused": 0, "full": 0}
    kinds = {}
    for i in range(nchunks):
        sp = tag_dir / ("chunk_%06d" % i) / "summary.json"
        if not sp.is_file():
            continue
        s = json.loads(sp.read_text())
        chain.update((s.get("chain_sha256", "") + "\n").encode())
        tot["scenarios"] += s["scenarios"]; tot["messages"] += s["messages"]; tot["violations"] += s["violations"]
        for v in s["families"].values():
            tot["entered"] += v["entered"]; tot["applied"] += v["applied"]; tot["refused"] += sum(v["refused"].values()); tot["full"] += v["full"]
        for k, v in (s.get("violation_kinds") or {}).items():
            kinds[k] = kinds.get(k, 0) + v
    expected = per_chunk * nchunks
    if tot["scenarios"] != expected and not failed:
        failed.append("scenario count %d != expected %d" % (tot["scenarios"], expected))
    rep = {"tag": a.tag, "expected_scenarios": expected, "seed_base": a.seed_base, "per_family": a.per_family, "families": a.families or "all", "intensity": a.intensity, "chunks": nchunks, "failed_chunks": failed, **tot, "kinds": kinds, "chain_sha256": chain.hexdigest(),
           "seconds": round(time.time() - t0, 1), "workers": a.workers}
    (tag_dir / "REPORT.json").write_text(json.dumps(rep, indent=1, sort_keys=True))
    (tag_dir / "REPORT.md").write_text("# %s\n\n%s\n" % (a.tag, "\n".join("- %s: %s" % (k, v) for k, v in rep.items())))
    print(json.dumps(rep, sort_keys=True))
    if failed:
        return 2
    return 1 if tot["violations"] else 0


if __name__ == "__main__":
    sys.exit(main())
