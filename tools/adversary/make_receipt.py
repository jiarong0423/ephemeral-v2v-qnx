#!/usr/bin/env python3
"""make_receipt.py - hash chain receipt: input hashes -> tool hashes -> output hashes.

  python3 -I make_receipt.py write  --repo <public repo>   # replays corpus_ai_round1 and the seeded run, writes RECEIPT.json + RECEIPT.txt
  python3 -I make_receipt.py verify --repo <public repo>   # recomputes everything and compares with RECEIPT.json (exit 1 on any difference)

Chain: (1) corpus manifest hash (every scenario file), (2) tool manifest hash (harness sources, the repo's entry sources, git HEAD),
(3) output hashes (the replay's chain hash from run_round.py, which covers every message and every result, and the seeded run's chain hash).
Timing lines are never hashed. Nothing here calls a model or the network."""
import argparse, hashlib, json, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
TOOL_FILES = ["adv_sig_host.c", "sig_inject.py", "run_judge4.py", "independent/judge4.py", "independent/evil_judge4.py", "independent/SPEC.md", "independent/SPEC_POISONED.md", "independent/CLARIFICATIONS.md", "findings/README.md", "findings/two_jump_replay.json", "findings/floor_two_jump.json", "findings_open/full_ring_replay.json", "findings_open/antipode_replay.json", "adv_host.c", "refmodel.py", "run_round.py", "families.py", "schema.py", "run_mutants.py", "run_chunks.py", "build.sh", "reproduce.sh", "make_receipt.py"]
REPO_FILES = ["j24c/qnx_target/src/v2v_resv_entry.inc.c", "rust_port/src/resv_entry.rs"]
OUT_JSON = os.path.join(HERE, "RECEIPT.json")
OUT_TXT = os.path.join(HERE, "RECEIPT.txt")

def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()

def manifest(pairs):
    lines = ["%s  %s" % (d, n) for n, d in sorted(pairs)]
    return hashlib.sha256(("\n".join(lines) + "\n").encode()).hexdigest(), lines

def run_chain(args, tag):
    d = tempfile.mkdtemp(prefix="receipt_" + tag + "_")
    p = subprocess.run([sys.executable, "-I", os.path.join(HERE, "run_round.py")] + args + ["--out", d], capture_output=True, text=True, env=dict(os.environ))
    if p.returncode != 0:
        raise SystemExit("ERROR run_round failed (%s): %s" % (tag, p.stdout[-300:] + p.stderr[-300:]))
    s = json.load(open(os.path.join(d, "summary.json")))
    if s["violations"] != 0:
        raise SystemExit("ERROR %s: %d violations" % (tag, s["violations"]))
    return {"chain_sha256": s["chain_sha256"], "scenarios": s["scenarios"], "messages": s["messages"], "violations": s["violations"]}

def compute(repo):
    corpus_dir = os.path.join(HERE, "corpus_ai_round1")
    cpairs = [(f, sha(os.path.join(corpus_dir, f))) for f in os.listdir(corpus_dir) if f.endswith(".json")]
    c_hash, c_lines = manifest(cpairs)
    tpairs = [(f, sha(os.path.join(HERE, f))) for f in TOOL_FILES]
    tpairs += [("repo:" + f, sha(os.path.join(repo, f))) for f in REPO_FILES]
    head = subprocess.run(["git", "-C", repo, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    t_hash, t_lines = manifest(tpairs)
    corpus_run = run_chain(["--corpus-dir", corpus_dir], "corpus")
    seeded_run = run_chain(["--seed", "1", "--count", "20", "--intensity", "2"], "seeded")
    link = hashlib.sha256(("|".join([c_hash, t_hash, corpus_run["chain_sha256"], seeded_run["chain_sha256"]])).encode()).hexdigest()
    return {"corpus_files": len(cpairs), "corpus_manifest_sha256": c_hash, "tool_manifest_sha256": t_hash, "repo_head": head,
            "corpus_replay": corpus_run, "seeded_run": {"seed": 1, "count": 20, "intensity": 2, **seeded_run}, "receipt_sha256": link,
            "_corpus_lines": c_lines, "_tool_lines": t_lines}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["write", "verify"])
    ap.add_argument("--repo", required=True)
    a = ap.parse_args()
    r = compute(a.repo)
    pub = {k: v for k, v in r.items() if not k.startswith("_")}
    if a.mode == "write":
        json.dump(pub, open(OUT_JSON, "w"), indent=1, sort_keys=True)
        with open(OUT_TXT, "w") as f:
            f.write("tool manifest (sha256  file)\n" + "\n".join(r["_tool_lines"]) + "\n\ncorpus manifest: %d files, manifest sha256 %s\n(per-file list: python3 -I make_receipt.py write prints it below)\n" % (r["corpus_files"], r["corpus_manifest_sha256"]))
            f.write("\n".join(r["_corpus_lines"]) + "\n\nreceipt_sha256 %s\n" % r["receipt_sha256"])
        print("wrote RECEIPT.json RECEIPT.txt receipt_sha256 %s" % r["receipt_sha256"])
        return 0
    old = json.load(open(OUT_JSON))
    bad = [k for k in pub if k != "repo_head" and pub[k] != old.get(k)]   # repo_head is informational: the entry sources are pinned by file hash, so a new commit that leaves them alone keeps the receipt valid
    if bad:
        print("RECEIPT MISMATCH in: %s" % ", ".join(bad)); return 1
    print("RECEIPT OK receipt_sha256 %s" % pub["receipt_sha256"]); return 0

if __name__ == "__main__":
    sys.exit(main())
