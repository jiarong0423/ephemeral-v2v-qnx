#!/usr/bin/env python3
"""run_judge4.py - a fourth reading of the rules, written by a separate agent from the specification text only (it never saw the C code, the Rust port,
refmodel.py or the invariants), compared with the real C entry on the same message streams.
  --judge <judge4.py>       module that defines class Judge4 (interface of the specification)
  --corpus-dir <dir> | --gen <gen_indep.py> --n N --seed S | --families seeded --count C --intensity I
For every message it compares (rc, slot, record result, apply result) of the C entry with the judge's answer; at every state dump it compares the normalized state
(clock, counters, per-sender windows, floors, replay cache as a set, table). Disagreements are grouped by kind; the first ones are written out with a
reproduction (scenario, command index). A disagreement is either a bug in the entry, a bug in the judge, or a point the specification does not decide:
that has to be adjudicated by hand against the written rules (see JUDGE4_ADJUDICATION in AUDIT_REPORT.md).
  python3 -I run_judge4.py --judge J.py --corpus-dir corpus_ai_round1 --out out/judge4_corpus"""
import argparse, collections, importlib.util, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_round as RR
import schema

def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m

def fnv(b):
    h = 1469598103934665603
    for x in b:
        h ^= x; h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h

def parse_c_state(line):
    """'S <c state> ## <rust> EQ n' -> normalized dict of the C half (and EQ)"""
    body = line[2:]
    c, rest = body.split(" ## ")
    eq = int(rest.rsplit(" EQ ", 1)[1])
    tok = c.split()
    latest, n_evict, n_full = int(tok[0]), int(tok[1]), int(tok[2])
    i = tok.index("MW"); j = tok.index("FL"); k = tok.index("RC"); l = tok.index("TAB")
    mw = {int(a.split(":")[0]): int(a.split(":")[1]) for a in tok[i + 1:j] if a != "-"}
    fl = {int(a.split(":")[0]): int(a.split(":")[1]) for a in tok[j + 1:k] if a != "-"}
    rc = sorted((int(a.split(":")[0]), a.split(":")[1]) for a in tok[k + 1:l] if a != "-")
    tab = [tuple(int(x) for x in a.split(":")) for a in tok[l + 1:]]
    return {"latest": latest, "n_evict": n_evict, "n_full": n_full, "mw": mw, "fl": fl, "rc": rc, "tab": tab}, eq

def norm_judge_state(s):
    return {"latest": s["latest"], "n_evict": s["n_evict"], "n_full": s["n_full"], "mw": dict(s["mw"]), "fl": dict(s["fl"]),
            "rc": sorted((r, "%016x" % fnv(k)) for r, k in s["rc"]), "tab": [tuple(t) for t in s["tab"]]}

def compare_scenario(adapter, J, scn, kinds, examples, name):
    cmds, meta = RR.expand(scn, 0)
    resp = adapter.run(cmds)
    c = scn["ctx"]
    j = J.Judge4(c["self_id"], list(c["members"]), [(ce["id"], bytes.fromhex(ce["digest"])) for ce in c["certs"]], c["n_seg"], c["neg"], c["round"], c.get("n_tab", c["n_seg"]))
    for i, t in enumerate(c["table"]):
        j.set_seg(i, t["round"], t.get("pos", 0), t.get("neg", 0))
    nmsg = 0
    first = sum(v for k, v in kinds.items() if k in ("RC", "RECORD", "APPLY", "SLOT") or k.startswith("STATE_"))
    for idx, (line, mt) in enumerate(zip(resp, meta)):
        if sum(v for k, v in kinds.items() if k in ("RC", "RECORD", "APPLY", "SLOT") or k.startswith("STATE_")) > first:
            kinds["scenarios_with_disagreement"] += 1
            kinds["family:" + str(scn.get("family"))] += 1
            return
        kind = mt[0]
        if kind == "tick":
            j.tick(mt[1])
        elif kind == "msg":
            buf = mt[1]
            p = line.split()
            if p[0] != "M":
                kinds["ADAPTER"] += 1; continue
            crc, cslot, crr, cae = int(p[1]), int(p[2]), int(p[3]), int(p[4])
            nmsg += 1
            rc, slot, rr, ae = j.msg(buf if buf else None)
            crr_n = 0 if crr >= 0 else crr
            rr_n = 0 if rr is not None and rr >= 0 else rr
            what = None
            if rc != crc: what = "RC"
            elif rr_n != crr_n: what = "RECORD"
            elif ae != cae: what = "APPLY"
            elif rc == 0 and slot != cslot: what = "SLOT"      # the slot of a refused message is not defined by the specification
            kinds["messages"] += 1
            if what:
                kinds[what] += 1
                key = "%s:%d_vs_%d" % (what, crc, rc) if what == "RC" else what
                kinds["pair:" + key] += 1
                if len(examples[key]) < 3:
                    examples[key].append({"scenario": name, "command": idx, "msg_hex": (buf or b"").hex(), "entry": [crc, cslot, crr, cae], "judge": [rc, slot, rr, ae]})
        elif kind == "st":
            cs, eq = parse_c_state(line)
            js = norm_judge_state(j.state())
            kinds["states"] += 1
            for f in ("latest", "n_evict", "n_full", "mw", "fl", "rc", "tab"):
                if cs[f] != js[f]:
                    kinds["STATE_" + f] += 1
                    key = "STATE_" + f
                    if len(examples[key]) < 3:
                        examples[key].append({"scenario": name, "command": idx, "entry": str(cs[f])[:300], "judge": str(js[f])[:300]})
                    break
    if sum(v for k, v in kinds.items() if k in ("RC", "RECORD", "APPLY", "SLOT") or k.startswith("STATE_")) > first:    # the last command of the scenario disagreed
        kinds["scenarios_with_disagreement"] += 1
        kinds["family:" + str(scn.get("family"))] += 1

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--judge", required=True)
    ap.add_argument("--corpus-dir")
    ap.add_argument("--gen")
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--families", choices=["seeded"])
    ap.add_argument("--count", type=int, default=20)
    ap.add_argument("--intensity", type=int, default=2)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    exe = os.path.join(os.environ.get("OUT", os.path.join(HERE, "out")), "adv_host")
    if not os.path.exists(exe):
        print("ERROR adapter missing: %s (run build.sh)" % exe, file=sys.stderr); return 2
    J = load(a.judge, "judge4_mod")
    scns = []
    if a.corpus_dir:
        for f in sorted(os.listdir(a.corpus_dir)):
            if f.endswith(".json"):
                scns.append((f, json.load(open(os.path.join(a.corpus_dir, f)))))
    elif a.gen:
        G = load(a.gen, "gen_mod")
        bad = 0
        for i in range(a.n):
            s = G.generate(a.seed, i)
            errs = schema.validate(s)
            if errs:
                bad += 1
                if bad <= 3: print("SCHEMA", i, errs[:2], file=sys.stderr)
                continue
            scns.append(("gen_%d_%d" % (a.seed, i), s))
        print("generator: %d scenarios valid, %d rejected by the schema" % (len(scns), bad))
    elif a.families:
        import families
        for fam in families.ALL_FAMILIES:
            for i in range(a.count):
                scns.append(("%s_%d" % (fam, i), families.generate(fam, a.seed, i, a.intensity)))
    if not scns:
        print("ERROR no scenarios", file=sys.stderr); return 2
    kinds = collections.Counter(); examples = collections.defaultdict(list)
    ad = RR.Adapter(exe)
    try:
        for name, s in scns:
            compare_scenario(ad, J, s, kinds, examples, name)
    finally:
        ad.close()
    os.makedirs(a.out, exist_ok=True)
    dis = sum(v for k, v in kinds.items() if k in ("RC", "RECORD", "APPLY", "SLOT") or k.startswith("STATE_"))
    res = {"judge": os.path.basename(os.path.dirname(os.path.abspath(a.judge))), "scenarios": len(scns), "counters": dict(kinds), "disagreements": dis, "examples": examples}
    json.dump(res, open(os.path.join(a.out, "judge4.json"), "w"), indent=1, sort_keys=True, default=list)
    print("judge4: scenarios %d messages %d states %d disagreements %d %s" % (len(scns), kinds["messages"], kinds["states"], dis, {k: v for k, v in sorted(kinds.items()) if k not in ("messages", "states")}))
    return 0

if __name__ == "__main__":
    sys.exit(main())
