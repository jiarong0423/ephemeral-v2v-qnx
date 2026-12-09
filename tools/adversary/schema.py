#!/usr/bin/env python3
"""schema.py - strict validation of a scenario written by someone else (an AI model on the other end of an API, or a person).
The text that comes back from a model is untrusted data: it is parsed as JSON only, validated here against hard limits, and never
executed or treated as an instruction. validate(scn) returns a list of error strings (empty = valid)."""
import re

MAX_STEPS = 20000
MAX_REPEAT = 5000
MAX_TOTAL_MSGS = 200000      # one scenario may expand to at most this many messages (bounds memory and time)
MAX_HEX = 8192
MAX_SEG = 16
FIELDS = {"magic": (0, 0xFFFF), "version": (0, 255), "hops": (0, 255), "id": (0, 0xFFFFFFFF), "round": (0, 0xFFFFFFFF), "plan": (0, 0xFFFFFFFF),
          "dir": (-128, 255), "kind": (0, 255), "seg": (0, 0xFFFF), "seg_round": (0, 0xFFFFFFFF), "sigseed": (0, (1 << 63) - 1)}
HEX16 = re.compile(r"^[0-9a-fA-F]{16}$")
HEXANY = re.compile(r"^([0-9a-fA-F]{2})*$")


def _int(v, lo, hi):
    return isinstance(v, int) and not isinstance(v, bool) and lo <= v <= hi


def validate(scn):
    err = []
    if not isinstance(scn, dict):
        return ["scenario is not an object"]
    if not isinstance(scn.get("family"), str) or not re.match(r"^[A-Za-z0-9_\-]{1,40}$", scn.get("family", "")):
        err.append("family: 1-40 chars of [A-Za-z0-9_-]")
    ctx = scn.get("ctx")
    if not isinstance(ctx, dict):
        return err + ["ctx missing"]
    for k in ("self_id", "round", "neg"):
        if not _int(ctx.get(k), 0, 0xFFFFFFFF):
            err.append("ctx.%s: integer 0..2^32-1" % k)
    if not _int(ctx.get("n_seg"), 1, MAX_SEG):
        err.append("ctx.n_seg: 1..%d" % MAX_SEG)
    mem = ctx.get("members")
    if not (isinstance(mem, list) and len(mem) == 3 and all(_int(x, 0, 0xFFFFFFFF) for x in mem)):
        err.append("ctx.members: exactly 3 integers")
    certs = ctx.get("certs")
    if not (isinstance(certs, list) and len(certs) <= 32 and all(isinstance(c, dict) and _int(c.get("id"), 0, 0xFFFFFFFF) and isinstance(c.get("digest"), str)
                                                                and HEX16.match(c["digest"]) for c in certs)):
        err.append("ctx.certs: at most 32 of {id, digest(16 hex)}")
    nt = ctx.get("n_tab", ctx.get("n_seg"))
    if "n_tab" in ctx and not (_int(ctx["n_tab"], 1, MAX_SEG) and isinstance(ctx.get("n_seg"), int) and ctx["n_tab"] >= ctx["n_seg"]):
        err.append("ctx.n_tab: n_seg..%d" % MAX_SEG)
    tab = ctx.get("table")
    if not (isinstance(tab, list) and isinstance(nt, int) and len(tab) == nt
            and all(isinstance(t, dict) and _int(t.get("round"), 0, 0xFFFFFFFF) and _int(t.get("pos", 0), 0, 0xFFFFFFFF) and _int(t.get("neg", 0), 0, 0xFFFFFFFF) for t in tab)):
        err.append("ctx.table: n_tab (default n_seg) entries of {round, pos, neg}")
    steps = scn.get("steps")
    if not isinstance(steps, list) or not 1 <= len(steps) <= MAX_STEPS:
        return err + ["steps: 1..%d entries" % MAX_STEPS]
    for i, s in enumerate(steps):
        if not isinstance(s, dict):
            err.append("step %d not an object" % i); continue
        if s.get("op") == "tick":
            if not _int(s.get("round"), 0, 0xFFFFFFFF):
                err.append("step %d tick.round" % i)
        elif s.get("op") == "msg":
            has_hex, has_f = "hex" in s, "f" in s
            if has_hex == has_f:
                err.append("step %d: exactly one of hex / f" % i)
            elif has_hex:
                if not (isinstance(s["hex"], str) and len(s["hex"]) <= MAX_HEX and HEXANY.match(s["hex"])):
                    err.append("step %d hex" % i)
            else:
                f = s["f"]
                if not isinstance(f, dict) or "id" not in f or "round" not in f:
                    err.append("step %d f needs id and round" % i); continue
                for k, v in f.items():
                    if k == "digest":
                        if not (isinstance(v, str) and HEX16.match(v)):
                            err.append("step %d digest" % i)
                    elif k not in FIELDS or not _int(v, *FIELDS[k]):
                        err.append("step %d field %s" % (i, k))
            if "n" in s and not _int(s["n"], 1, MAX_REPEAT):
                err.append("step %d n" % i)
            if s.get("expect") not in (None, "pass_entry"):
                err.append("step %d expect" % i)
        elif s.get("op") == "burst":
            f = s.get("f")
            if not isinstance(f, dict) or "id" not in f or "round" not in f:
                err.append("step %d burst: f needs id and round" % i)
            else:
                for k, v in f.items():
                    if k == "digest":
                        if not (isinstance(v, str) and HEX16.match(v)):
                            err.append("step %d digest" % i)
                    elif k not in FIELDS or not _int(v, *FIELDS[k]):
                        err.append("step %d field %s" % (i, k))
            if not _int(s.get("count"), 1, MAX_REPEAT):
                err.append("step %d burst.count 1..%d" % (i, MAX_REPEAT))
            if s.get("vary", "plan") not in ("plan", "plan_round", "plan_id"):
                err.append("step %d burst.vary" % i)
            if not _int(s.get("round_span", 1), 1, 16):
                err.append("step %d burst.round_span 1..16" % i)
        else:
            err.append("step %d op must be tick, msg or burst" % i)
        if len(err) > 20:
            err.append("more errors")
            break
    extra = set(scn) - {"family", "ctx", "steps", "seed", "index", "note"}
    if extra:
        err.append("unknown keys: %s" % ",".join(sorted(extra)))
    total = sum((st.get("n", 1) if st.get("op") == "msg" else st.get("count", 0)) for st in steps if isinstance(st, dict) and isinstance(st.get("n", st.get("count", 1)), int))
    if total > MAX_TOTAL_MSGS:
        err.append("steps expand to %d messages (limit %d)" % (total, MAX_TOTAL_MSGS))
    return err
