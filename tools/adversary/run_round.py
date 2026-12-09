#!/usr/bin/env python3
"""run_round.py - run attack scenarios against the reservation entry of the QNX-Ephemeral-V2V repository and judge them with fixed rules.

Three implementations answer every input in lockstep: the real C code, the Rust port, and refmodel.py (a third, Python, written from the rules).
Invariants (invariants in this file, checked on the pre-state, independent of what any implementation answers) are checked on every message.
No model is called while judging: scenarios come from seeded generators (families.py) or from JSON files (--corpus-dir, e.g. written by an AI
model; every file is validated by schema.py first). The same seeds and the same binary give the same results.jsonl and the same chain hash.

Violation kinds: DIFF_CR (C and Rust differ), DIFF_REF (C and the Python model differ), DIFF_STATE, INV_* (an invariant broke), AVAIL (a message that
had to pass the entry was refused).
Exit: 0 no violation, 1 at least one violation, 2 bad input or missing binary, 3 adapter failure.
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))   # our own modules; python -I does not add the script folder

import families  # noqa: E402
import refmodel as R  # noqa: E402
import schema  # noqa: E402
NEG_BITS = [R.X_LEN, R.X_KIND, R.X_NSEG, R.X_SELF, R.X_ROUND, R.X_SEGROUND, R.X_DIGEST, R.X_RELNH, R.X_NOREPLAY, R.X_WIN1, R.X_FUNB, R.X_ONEWIN,
            R.X_SHFLOOR, R.X_NOCAP]
STATE_EVERY = 64


class AdapterError(RuntimeError):
    pass


class Adapter:
    def __init__(self, exe):
        self.p = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def run(self, cmds):
        out = []
        for i in range(0, len(cmds), 200):
            chunk = cmds[i:i + 200]
            try:
                self.p.stdin.write("\n".join(chunk) + "\n")
                self.p.stdin.flush()
            except (BrokenPipeError, OSError) as e:
                raise AdapterError("adapter pipe closed: %s" % e)
            for _ in chunk:
                line = self.p.stdout.readline()
                if not line:
                    raise AdapterError("adapter died (no answer)")
                out.append(line.rstrip("\n"))
        return out

    def close(self):
        try:
            self.p.stdin.write("QUIT\n")
            self.p.stdin.flush()
        except (BrokenPipeError, OSError):
            pass
        try:
            self.p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.p.kill()


def expand(scn, impl_eneg):
    """scenario -> (commands, meta); meta[i] describes command i"""
    c = scn["ctx"]
    cmds = ["INIT %d 3 %d %d %d %d %d %d %d %d %d" % (c["self_id"], c["members"][0], c["members"][1], c["members"][2], len(c["certs"]), c["n_seg"], c["neg"], impl_eneg, c["round"],
                                                  c.get("n_tab", c["n_seg"]))]
    meta = [("init",)]
    for i, ce in enumerate(c["certs"]):
        cmds.append("CERT %d %d %s" % (i, ce["id"], ce["digest"])); meta.append(("cert",))
    for i, t in enumerate(c["table"]):
        cmds.append("SEG %d %d %d %d" % (i, t["round"], t.get("pos", 0), t.get("neg", 0))); meta.append(("seg",))
    nmsg = 0
    for si, s in enumerate(scn["steps"]):
        if s["op"] == "tick":
            cmds.append("TICK %d" % s["round"]); meta.append(("tick", s["round"], si))
            continue
        if s["op"] == "burst":
            # a flood: count distinct messages (the plan hash changes in every one, so the signed bytes differ); vary may also spread rounds or sender IDs
            base = dict(s["f"])
            for j in range(s["count"]):
                g = dict(base)
                g["plan"] = (base.get("plan", 0) + j) & families.M32
                g["sigseed"] = base.get("sigseed", 0) + j
                if s.get("vary") == "plan_round":
                    g["round"] = (base["round"] + (j % s.get("round_span", 1))) & families.M32
                elif s.get("vary") == "plan_id":
                    g["id"] = (base["id"] + (j % s.get("round_span", 1))) & families.M32
                cmds.append("MSG " + families.pack(g).hex()); meta.append(("msg", families.pack(g), None, si))
                nmsg += 1
                if nmsg % STATE_EVERY == 0:
                    cmds.append("ST"); meta.append(("st", si))
            continue
        buf = bytes.fromhex(s["hex"]) if "hex" in s else families.pack(s["f"])
        for _ in range(s.get("n", 1)):
            cmds.append("MSG " + buf.hex() if buf else "MSG"); meta.append(("msg", buf, s.get("expect"), si))
            nmsg += 1
            if nmsg % STATE_EVERY == 0:
                cmds.append("ST"); meta.append(("st", si))
    cmds.append("ST"); meta.append(("st", len(scn["steps"])))
    return cmds, meta


def decode_key(buf):
    return bytes(buf[:R.SIGNED])


def invariants(ctx, model, buf, c, impl_eneg, accepted):
    """checks on the pre-state; returns (kind, detail) or None. c = (check, slot, record, apply) of the C implementation"""
    rc, slot, rr, ae = c
    if rc not in R.KNOWN_RC or rr not in (0, 1, R.E_FULL, R.E_ARG, R.NOT_RUN) or ae not in (0, R.E_DIRCONF, R.E_NOTHELD, R.E_ARG, R.NOT_RUN):
        return "INV_RC", "return code outside the documented set: %s" % (c,)
    n = 0 if buf is None else len(buf)
    if n != R.LEN and not (impl_eneg & R.X_LEN) and rc == 0:
        return "INV_LEN", "a buffer of %d bytes passed the check" % n
    if n < R.LEN and rc == 0:
        return "INV_LEN", "a buffer shorter than 96 bytes passed the check"
    if rc != 0 or buf is None or n < R.LEN:
        return None
    m = R.decode(buf)
    neg, tab_n = ctx["neg"], len(ctx["table"])
    if m["magic"] != R.MAGIC or m["version"] != R.VERSION:
        return "INV_HDR", "passed with magic %#x version %d" % (m["magic"], m["version"])
    if m["hops"] != 0 and not (neg & R.N_FWD):
        return "INV_HOPS", "a relayed copy (hops %d) passed" % m["hops"]
    if m["dir"] not in (1, -1):
        return "INV_DIR", "direction %d passed" % m["dir"]
    if m["kind"] not in (R.REQ, R.REL) and not (impl_eneg & R.X_KIND):
        return "INV_KIND", "kind %d passed" % m["kind"]
    if m["seg"] >= min(ctx["n_seg"], tab_n) and not (impl_eneg & R.X_NSEG):
        return "INV_SEG", "segment %d beyond the map passed" % m["seg"]
    if m["id"] == ctx["self_id"] and not (impl_eneg & R.X_SELF):
        return "INV_SELF", "the receiver's own ID passed"
    if not (impl_eneg & R.X_SEGROUND):
        d_seg = R.sdist(m["seg_round"], model.tab[m["seg"]][2])
        if d_seg < -R.W or d_seg > R.F:
            return "INV_SEGROUND", "segment round %d at distance %d from the table round passed" % (m["seg_round"], d_seg)
    if not (neg & R.N_FWD) and m["id"] not in ctx["members"]:
        return "INV_MEMBER", "non-member %d passed" % m["id"]
    certs = {ce["id"]: ce["digest"] for ce in reversed(ctx["certs"][:R.MAX_CERT])}
    if m["id"] not in certs:
        return "INV_CERT", "sender %d without a certificate passed" % m["id"]
    if bytes.fromhex(certs[m["id"]]) != m["digest"] and not (impl_eneg & R.X_DIGEST):
        return "INV_DIGEST", "a wrong certificate digest passed"
    if not (impl_eneg & (R.X_ROUND | R.X_ONEWIN | R.X_WIN1 | R.X_FUNB | R.X_NOCAP)):
        d_ref = R.sdist(m["round"], model.ref(m["id"]))
        if d_ref < -R.W or d_ref > R.F:
            return "INV_ROUND", "round %d at distance %d from the sender's reference passed" % (m["round"], d_ref)
        if R.sdist(m["round"], model.latest) > R.F:
            return "INV_CAP", "round %d is %d ahead of the receiver's clock (limit %d)" % (m["round"], R.sdist(m["round"], model.latest), R.F)
    if rr >= 0 and not (impl_eneg & R.X_NOREPLAY) and decode_key(buf) in accepted:
        return "INV_REPLAY", "the same 32 signed bytes were accepted twice"
    if rr >= 0 and ae == 0 and m["kind"] == R.REL and not (impl_eneg & R.X_RELNH):
        t = model.tab[m["seg"]]
        if not ((t[0] | t[1]) & (1 << slot)):
            return "INV_RELEASE", "a release by a car that holds nothing was accepted"
    return None


def run_scenario(adapter, scn, impl_eneg=0, ref_eneg=0, inv_eneg=None):
    """returns a result dict; 'violation' holds the first violation (or None)"""
    cmds, meta = expand(scn, impl_eneg)
    resp = adapter.run(cmds)
    c = scn["ctx"]
    model = R.Model(c["self_id"], 3, c["members"], len(c["certs"]), c["n_seg"], c["neg"], ref_eneg, c["round"], c.get("n_tab", c["n_seg"]))
    for i, ce in enumerate(c["certs"]):
        model.set_cert(i, ce["id"], bytes.fromhex(ce["digest"]))
    for i, t in enumerate(c["table"]):
        model.set_seg(i, t["round"], t.get("pos", 0), t.get("neg", 0))
    # exclusivity is judged per segment: a segment whose START table already had holders in both directions is not the entry's doing, so it is not judged
    excl_segs = {i for i, tt in enumerate(c["table"]) if tt.get("pos", 0) and tt.get("neg", 0)}
    excl_exempt = bool(c["neg"] & R.N_BIDIR)
    accepted = set()
    hist = {"msgs": 0, "pass_check": 0, "entered": 0, "applied": 0, "refused": {}, "full": 0, "same_car_both": 0}
    chain = hashlib.sha256()
    viol = None
    prev_latest = model.latest
    ticks = []
    senders_in = set()      # sender ids that already had a message accepted in this scenario

    def clean_passes(buf):
        """would this message pass check and record on a fresh model (same context, same clock, nobody else has sent anything)?"""
        cm = R.Model(c["self_id"], 3, c["members"], len(c["certs"]), c["n_seg"], c["neg"], ref_eneg, c["round"], c.get("n_tab", c["n_seg"]))
        for i, ce in enumerate(c["certs"]):
            cm.set_cert(i, ce["id"], bytes.fromhex(ce["digest"]))
        for i, tt in enumerate(c["table"]):
            cm.set_seg(i, tt["round"], tt.get("pos", 0), tt.get("neg", 0))
        for r in ticks:
            cm.tick(r)
        res = cm.step_msg(buf)
        return res[0] == 0 and res[2] >= 0

    def fail(kind, idx, detail):
        return {"kind": kind, "command": idx, "step": meta[idx][-1] if meta[idx][0] in ("tick", "msg", "st") else None, "detail": detail}

    for idx, (line, mt) in enumerate(zip(resp, meta)):
        chain.update(line.encode() + b"\n")
        if mt[0] in ("init", "cert", "seg"):
            if line != "OK":
                return {"violation": fail("ADAPTER", idx, line), "hist": hist, "digest": chain.hexdigest()}
        elif mt[0] == "tick":
            parts = line.split()
            if parts[0] != "T" or len(parts) != 3:
                return {"violation": fail("ADAPTER", idx, line), "hist": hist, "digest": chain.hexdigest()}
            a, b = int(parts[1]), int(parts[2])
            if a != b:
                viol = fail("DIFF_CR", idx, "tick: C %d Rust %d" % (a, b))
            model.tick(mt[1])
            ticks.append(mt[1])
            if R.sdist(model.latest, prev_latest) < 0:
                viol = viol or fail("INV_CLOCK", idx, "the receiver's round moved backwards")
            prev_latest = model.latest
        elif mt[0] == "msg":
            parts = line.split()
            if parts[0] != "M" or len(parts) != 9:
                return {"violation": fail("ADAPTER", idx, line), "hist": hist, "digest": chain.hexdigest()}
            v = [int(x) for x in parts[1:]]
            cres, rres = tuple(v[:4]), tuple(v[4:])
            buf = mt[1] if mt[1] else None
            hist["msgs"] += 1
            bad = invariants(c, model, buf, cres, impl_eneg if inv_eneg is None else inv_eneg, accepted)
            avail_ok_clean = (mt[2] == "pass_entry" and buf is not None and len(buf) >= R.LEN and R.decode(buf)["id"] not in senders_in and clean_passes(buf))
            mres = model.step_msg(buf)
            if cres != rres:
                viol = viol or fail("DIFF_CR", idx, "C %s Rust %s" % (cres, rres))
            elif cres != mres:
                viol = viol or fail("DIFF_REF", idx, "C/Rust %s model %s" % (cres, mres))
            if bad and not viol:
                viol = fail(bad[0], idx, bad[1])
            if cres[0] == 0:
                hist["pass_check"] += 1
            else:
                hist["refused"][str(cres[0])] = hist["refused"].get(str(cres[0]), 0) + 1
            if cres[2] >= 0:
                hist["entered"] += 1
                accepted.add(decode_key(buf))
                senders_in.add(R.decode(buf)["id"])
            if cres[2] == R.E_FULL:
                hist["full"] += 1
            if cres[3] == 0:
                hist["applied"] += 1
            if not excl_exempt and not viol:
                t = model.tab[R.decode(buf)["seg"]] if buf is not None and len(buf) >= R.LEN and cres[0] == 0 and R.decode(buf)["seg"] < len(model.tab) else None
                if t is not None and t[0] and t[1] and R.decode(buf)["seg"] not in excl_segs:
                    seg = R.decode(buf)["seg"]
                    if t[0] == t[1] and bin(t[0]).count("1") == 1:
                        hist["same_car_both"] += 1    # observation, not a violation: one car holds both directions (a re-request in the other direction)
                    else:
                        viol = fail("INV_EXCLUSIVE", idx, "two different cars hold segment %d in opposite directions (pos %#x neg %#x)" % (seg, t[0], t[1]))
            if avail_ok_clean and cres[0] == R.E_RESYNC:
                hist["resync_after_other_traffic"] = hist.get("resync_after_other_traffic", 0) + 1   # by design: the shared segment round moved on, the sender must re-align
            elif avail_ok_clean and not viol and not (cres[0] == 0 and cres[2] >= 0) and cres[2] != R.E_FULL:
                # honest = it passes on a fresh receiver and its sender had nothing accepted before; refusal now means other traffic changed the outcome
                viol = fail("AVAIL", idx, "an honest message that passes on a fresh receiver was refused after other traffic: %s" % (cres,))
            elif mt[2] == "pass_entry" and not avail_ok_clean and not (cres[0] == 0 and cres[2] >= 0):
                hist["expect_not_honest"] = hist.get("expect_not_honest", 0) + 1    # the author's label was wrong (not a gate finding)
            if R.sdist(model.latest, prev_latest) < 0:
                viol = viol or fail("INV_CLOCK", idx, "the receiver's round moved backwards")
            prev_latest = model.latest
        else:   # state
            if not line.startswith("S ") or " ## " not in line or " EQ " not in line:
                return {"violation": fail("ADAPTER", idx, line[:80]), "hist": hist, "digest": chain.hexdigest()}
            body, eq = line[2:].rsplit(" EQ ", 1)
            cs, rs = body.split(" ## ")
            if cs != rs or eq.strip() != "1":
                viol = viol or fail("DIFF_STATE", idx, "C and Rust states differ (raw equal=%s)" % eq.strip())
            elif cs != model.canon():
                viol = viol or fail("DIFF_STATE", idx, "C/Rust state differs from the model's")
        if viol:
            break
    return {"violation": viol, "hist": hist, "digest": chain.hexdigest()}


def shrink(adapter, scn, kind, impl_eneg, ref_eneg, budget=150):
    """greedy removal of steps while the same kind of violation stays (ddmin-like); returns the smaller scenario"""
    steps = list(scn["steps"])
    runs = 0
    chunk = max(1, len(steps) // 2)
    while chunk >= 1 and runs < budget:
        i = 0
        progressed = False
        while i < len(steps) and runs < budget:
            cand = steps[:i] + steps[i + chunk:]
            if cand:
                trial = dict(scn); trial["steps"] = cand
                runs += 1
                v = run_scenario(adapter, trial, impl_eneg, ref_eneg)["violation"]
                if v and v["kind"] == kind:
                    steps, progressed = cand, True
                    continue
            i += chunk
        if not progressed:
            chunk //= 2
    small = dict(scn); small["steps"] = steps
    return small


def load_corpus(path):
    items, errors = [], []
    for f in sorted(Path(path).glob("*.json")):
        try:
            scn = json.loads(f.read_text(encoding="utf-8"))
        except (ValueError, OSError) as e:
            errors.append("%s: not JSON (%s)" % (f.name, e)); continue
        e = schema.validate(scn)
        if e:
            errors.append("%s: %s" % (f.name, "; ".join(e[:3]))); continue
        scn.setdefault("seed", "corpus"); scn.setdefault("index", len(items))
        scn["_file"] = f.name
        items.append(scn)
    return items, errors


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--exe", default=os.path.join(os.environ.get("OUT", str(HERE / "out")), "adv_host"))
    ap.add_argument("--families", default="all")
    ap.add_argument("--seed", default="1")
    ap.add_argument("--count", type=int, default=20, help="scenarios per family")
    ap.add_argument("--intensity", type=int, default=1, help="scales the number of steps per scenario (flood size, chaos length)")
    ap.add_argument("--corpus-dir", help="JSON scenarios (validated by schema.py)")
    ap.add_argument("--impl-eneg", type=int, default=0, help="negative-control bits given to the implementations (a built-in mutant)")
    ap.add_argument("--ref-eneg", type=int, default=0)
    ap.add_argument("--inv-eneg", type=int, default=None, help="negative-control bits the invariants are told about (default: the implementation's; 0 = invariants never skip a rule, used by run_mutants --shared)")
    ap.add_argument("--shrink", type=int, default=3, help="violations to shrink per run")
    ap.add_argument("--out", default=str(HERE / "out" / "run"))
    ap.add_argument("--keep-going", action="store_true", help="do not stop after the first violation (default: continue, only the report differs)")
    a = ap.parse_args()
    exe = Path(a.exe)
    if not exe.is_file():
        print("ERROR adapter not built: %s (run build.sh)" % exe, file=sys.stderr)
        return 2
    names = {"all": list(families.FAMILIES), "extra": list(families.EXTRA_FAMILIES), "everything": list(families.ALL_FAMILIES)}.get(a.families) or a.families.split(",")
    for n in names:
        if n not in families.ALL_FAMILIES:
            print("ERROR unknown family %s" % n, file=sys.stderr)
            return 2
    work, cerrs = [], []
    if a.corpus_dir:
        work, cerrs = load_corpus(a.corpus_dir)
        for e in cerrs:
            print("REJECTED %s" % e, file=sys.stderr)
    else:
        for n in names:
            for i in range(a.count):
                work.append(families.generate(n, a.seed, i, a.intensity))
    if not work:
        print("ERROR no scenario to run (empty corpus, every file rejected, or --count 0): refusing to report success", file=sys.stderr)
        return 2
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    adapter = Adapter(exe)
    chain = hashlib.sha256(b"adversary-chain-v1")
    per_family, kinds, shrunk = {}, {}, []
    total_msgs = 0
    t0 = time.time()
    try:
        with open(out / "results.jsonl", "w", encoding="utf-8") as fh:
            for scn in work:
                res = run_scenario(adapter, scn, a.impl_eneg, a.ref_eneg, a.inv_eneg)
                fam = per_family.setdefault(scn["family"], {"scenarios": 0, "messages": 0, "violations": 0, "pass_check": 0, "entered": 0, "applied": 0, "full": 0, "same_car_both": 0, "refused": {}})
                fam["scenarios"] += 1
                for k in ("messages", "pass_check", "entered", "applied", "full", "same_car_both"):
                    fam[k] += res["hist"].get("msgs" if k == "messages" else k, 0)
                for k in ("expect_not_honest", "resync_after_other_traffic"):
                    fam[k] = fam.get(k, 0) + res["hist"].get(k, 0)
                for rc, n in res["hist"]["refused"].items():
                    fam["refused"][rc] = fam["refused"].get(rc, 0) + n
                total_msgs += res["hist"]["msgs"]
                line = {"id": "%s:%s:%s" % (scn["family"], scn.get("seed"), scn.get("index")), "steps": len(scn["steps"]), "msgs": res["hist"]["msgs"],
                        "digest": res["digest"], "violation": res["violation"]}
                if res["violation"]:
                    fam["violations"] += 1
                    kinds[res["violation"]["kind"]] = kinds.get(res["violation"]["kind"], 0) + 1
                    if len(shrunk) < a.shrink:
                        small = shrink(adapter, scn, res["violation"]["kind"], a.impl_eneg, a.ref_eneg)
                        sp = out / ("repro_%d_%s.json" % (len(shrunk) + 1, res["violation"]["kind"]))
                        sp.write_text(json.dumps(small, sort_keys=True), encoding="utf-8")
                        line["repro"] = sp.name
                        line["repro_steps"] = len(small["steps"])
                        shrunk.append(sp.name)
                text = json.dumps(line, sort_keys=True)
                fh.write(text + "\n")
                chain.update(text.encode())
    except AdapterError as e:
        print("ERROR adapter failure: %s" % e, file=sys.stderr)
        return 3
    finally:
        adapter.close()
    nviol = sum(f["violations"] for f in per_family.values())
    summary = {"seed": a.seed, "count_per_family": a.count, "intensity": a.intensity, "impl_eneg": a.impl_eneg, "ref_eneg": a.ref_eneg,
               "scenarios": len(work), "rejected_by_schema": len(cerrs), "messages": total_msgs, "violations": nviol, "violation_kinds": kinds,
               "families": per_family, "chain_sha256": chain.hexdigest(), "repros": shrunk}
    tmp = out / "summary.json.tmp"
    tmp.write_text(json.dumps(summary, indent=1, sort_keys=True), encoding="utf-8")
    os.replace(tmp, out / "summary.json")      # atomic: a reader never sees a partial summary
    (out / "timing.txt").write_text("seconds %.1f\n" % (time.time() - t0), encoding="utf-8")
    print("scenarios %d messages %d violations %d kinds %s chain %s" % (len(work), total_msgs, nviol, json.dumps(kinds, sort_keys=True), chain.hexdigest()[:16]))
    return 1 if nviol else 0


if __name__ == "__main__":
    sys.exit(main())
