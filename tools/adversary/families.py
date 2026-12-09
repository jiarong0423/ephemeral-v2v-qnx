#!/usr/bin/env python3
"""families.py - attack families (seeded, deterministic) and the scenario format.

A scenario is a plain dict (JSON compatible), the same format an external model is asked to write (see schema.py):
  {"family": str, "ctx": {"self_id", "members": [3 ids], "certs": [{"id", "digest": 16 hex}], "n_seg", "neg", "round",
                          "table": [{"round", "pos", "neg"}]},
   "steps": [{"op": "tick", "round": int}
             | {"op": "msg", "hex": str}                       raw bytes (any length, "" = NULL buffer)
             | {"op": "msg", "f": {field: value}, "n": 1}       fields packed into the 96-byte wire format, sent n times
             optional on a msg: "expect": "pass_entry"  (check and record must accept it; availability expectation)]}
             | {"op": "burst", "f": {...}, "count": N, "vary": "plan"|"plan_round"|"plan_id", "round_span": k}   N distinct messages (a flood)
Fields of "f": magic version hops id round plan dir kind seg seg_round digest(16 hex) sigseed. Missing fields are filled with a valid default.
The signature bytes are derived from sigseed (sha256 stream): the ECDSA stage is not part of this harness.
"""
import hashlib
import random

from refmodel import F, MAGIC, N_BIDIR, N_FWD, W

M32 = 0xFFFFFFFF


def sigbytes(seed):
    out = b""
    ctr = 0
    while len(out) < 64:
        out += hashlib.sha256(b"sig:%d:%d" % (seed, ctr)).digest()
        ctr += 1
    return out[:64]


def pack(f):
    """fields -> 96 bytes"""
    d = f.get("dir", 1)
    b = bytearray()
    b += int(f.get("magic", MAGIC)).to_bytes(2, "little")
    b += bytes([f.get("version", 1) & 255, f.get("hops", 0) & 255])
    b += (f["id"] & M32).to_bytes(4, "little")
    b += (f["round"] & M32).to_bytes(4, "little")
    b += (f.get("plan", 0) & M32).to_bytes(4, "little")
    b += bytes([d & 255, f.get("kind", 1) & 255])
    b += (f.get("seg", 0) & 0xFFFF).to_bytes(2, "little")
    b += (f.get("seg_round", 0) & M32).to_bytes(4, "little")
    b += bytes.fromhex(f.get("digest", "00" * 8))
    b += sigbytes(f.get("sigseed", 0))
    assert len(b) == 96
    return bytes(b)


def new_ctx(rng, n_seg=None, neg=None, round0=None):
    r0 = rng.choice([rng.randrange(0, 1000), rng.randrange(1000, 1 << 30), (M32 - rng.randrange(0, 12)) & M32,
                     (1 << 31) - rng.randrange(0, 8), M32 - 2]) if round0 is None else round0
    ids = rng.sample(range(1, 1 << 20), 8)
    certs = [{"id": ids[i], "digest": bytes(rng.randrange(256) for _ in range(8)).hex()} for i in range(4)]
    rng.shuffle(certs)
    n = rng.randrange(1, 5) if n_seg is None else n_seg
    nt = n + rng.choice([0, 0, 1, 2])
    return {"self_id": ids[7], "members": ids[:3], "certs": certs, "n_seg": n, "n_tab": nt,
            "neg": rng.choice([0, 0, 0, N_FWD, N_BIDIR, N_FWD | N_BIDIR]) if neg is None else neg, "round": r0 & M32,
            "table": [{"round": (r0 + rng.randrange(-2, 3)) & M32, "pos": 0, "neg": 0} for _ in range(nt)]}


def digest_of(ctx, sid):
    for c in ctx["certs"]:
        if c["id"] == sid:
            return c["digest"]
    return "00" * 8


def good(ctx, rng, sid=None, rnd=None, seg=None, kind=None, d=None, plan=None):
    sid = rng.choice(ctx["members"]) if sid is None else sid
    seg = rng.randrange(ctx["n_seg"]) if seg is None else seg
    return {"id": sid, "round": ctx["round"] if rnd is None else rnd, "seg": seg, "kind": rng.choice([1, 1, 1, 2]) if kind is None else kind,
            "dir": rng.choice([1, -1]) if d is None else d, "seg_round": ctx["table"][seg]["round"], "plan": rng.getrandbits(32) if plan is None else plan,
            "digest": digest_of(ctx, sid), "sigseed": rng.getrandbits(40)}


def msg(f, n=1, expect=None):
    f = dict(f)
    for k in ("id", "round", "plan", "seg_round"):
        if k in f:
            f[k] &= M32
    if "seg" in f:
        f["seg"] &= 0xFFFF
    s = {"op": "msg", "f": f}
    if n != 1:
        s["n"] = n
    if expect:
        s["expect"] = expect
    return s


def tick(r):
    return {"op": "tick", "round": r & M32}


EDGE_ROUNDS = [0, 1, M32, M32 - 1, 1 << 31, (1 << 31) - 1, (1 << 31) + 1, 0x7FFFFFFF, 0x80000000, 0xFFFFFFF0]


def fault(rng, ctx, f):
    """one field fault on a valid message; returns the fields (a copy)"""
    f = dict(f)
    k = rng.randrange(13)
    if k == 0: f["magic"] = rng.choice([0, MAGIC ^ 1, 0xFFFF, rng.getrandbits(16)])
    elif k == 1: f["version"] = rng.choice([0, 2, 255, rng.getrandbits(8)])
    elif k == 2: f["hops"] = rng.choice([1, 2, 255])
    elif k == 3: f["dir"] = rng.choice([0, 2, -2, 127, -128, rng.randrange(-128, 128)])
    elif k == 4: f["kind"] = rng.choice([0, 3, 255, rng.getrandbits(8)])
    elif k == 5: f["seg"] = rng.choice([ctx["n_seg"], ctx["n_seg"] + 1, ctx["n_tab"] - 1, ctx["n_tab"], 0xFFFF, 0x8000, rng.getrandbits(16)])
    elif k == 6: f["id"] = ctx["self_id"]
    elif k == 7: f["id"] = rng.choice([0, M32, rng.getrandbits(32)]); f["digest"] = digest_of(ctx, f["id"])
    elif k == 8: f["round"] = rng.choice([(ctx["round"] + o) & M32 for o in (-W - 1, -W, F, F + 1, F + 2, 1 << 31, -(1 << 31), 1 << 30)] + EDGE_ROUNDS)
    elif k == 9: f["seg_round"] = rng.choice([(f["seg_round"] + o) & M32 for o in (-W - 1, F + 1, 1 << 31, -(1 << 31))] + EDGE_ROUNDS)
    elif k == 10:
        raw = bytearray(bytes.fromhex(f["digest"])); raw[rng.randrange(8)] ^= 1 << rng.randrange(8); f["digest"] = bytes(raw).hex()
    elif k == 11: f["id"] = rng.choice(ctx["certs"])["id"]; f["digest"] = digest_of(ctx, f["id"])     # certificate holder who is not a member
    else: f["plan"] = rng.getrandbits(32)
    return f


def fam_field_fuzz(rng, i):
    ctx = new_ctx(rng)
    steps = []
    for _ in range(150 * i):
        r = rng.random()
        if r < 0.08:
            steps.append(tick(ctx["round"] + rng.randrange(0, 5)))
            continue
        f = good(ctx, rng, rnd=ctx["round"] + rng.randrange(-W, F + 1))
        for _ in range(rng.choice([0, 1, 1, 2, 3])):
            f = fault(rng, ctx, f)
        steps.append(msg(f))
    return {"family": "field_fuzz", "ctx": ctx, "steps": steps}


def fam_random_bytes(rng, i):
    ctx = new_ctx(rng)
    steps = []
    for _ in range(120 * i):
        r = rng.random()
        if r < 0.5:
            steps.append({"op": "msg", "hex": bytes(rng.getrandbits(8) for _ in range(rng.choice([0, 1, 95, 96, 97, 128, 200, rng.randrange(0, 300)]))).hex()})
        else:
            b = bytearray(pack(good(ctx, rng, rnd=ctx["round"] + rng.randrange(-W, F + 1))))
            for _ in range(rng.randrange(0, 5)):
                b[rng.randrange(96)] ^= 1 << rng.randrange(8)
            if rng.random() < 0.2:
                b = b[:rng.randrange(0, 96)]
            elif rng.random() < 0.2:
                b += bytes(rng.randrange(1, 8))
            steps.append({"op": "msg", "hex": bytes(b).hex()})
    return {"family": "random_bytes", "ctx": ctx, "steps": steps}


def fam_replay_storm(rng, i):
    ctx = new_ctx(rng, neg=rng.choice([0, N_BIDIR]))
    steps = []
    for _ in range(12 * i):
        f = good(ctx, rng, rnd=ctx["round"] + rng.randrange(0, 3))
        steps.append(msg(f))
        for _ in range(rng.randrange(1, 6)):
            steps.append(msg(f, n=rng.randrange(1, 20 * i + 1)))                          # the same bytes again and again
            g = dict(f); g["sigseed"] = rng.getrandbits(40)                                # re-signed copy: same 32 signed bytes
            steps.append(msg(g))
            if rng.random() < 0.3:
                steps.append(tick(ctx["round"] + rng.randrange(0, 4)))
        if rng.random() < 0.4:
            ctx_round = ctx["round"]
            steps.append(tick(ctx_round + rng.randrange(1, 6)))
    return {"family": "replay_storm", "ctx": ctx, "steps": steps}


def fam_flood_burst(rng, i):
    """one member floods distinct valid messages in a few rounds; the other members' on-time messages must still pass the entry"""
    ctx = new_ctx(rng, neg=0, n_seg=rng.randrange(1, 4))
    a, b, c = ctx["members"]
    d = rng.choice([1, -1])
    steps = []
    for rnd_off in range(rng.randrange(2, 6)):
        r = ctx["round"] + rnd_off
        steps.append(tick(r))
        for _ in range(rng.randrange(40, 90) * i):
            steps.append(msg(good(ctx, rng, sid=a, rnd=r + rng.randrange(-W, 2), seg=0, kind=1, d=d)))
        for sid in (b, c):
            steps.append(msg(good(ctx, rng, sid=sid, rnd=r, seg=0, kind=1, d=d), expect="pass_entry"))
    return {"family": "flood_burst", "ctx": ctx, "steps": steps}


def fam_sender_flood(rng, i):
    """the relay switch is on: very many senders ahead of the receiver's clock (sender table of 9 entries)"""
    ctx = new_ctx(rng, neg=N_FWD, n_seg=1)
    for k in range(40 * i):
        ctx["certs"].append({"id": 1000 + k, "digest": "%016x" % (k * 7919)})
    ctx["certs"] = ctx["certs"][:32]
    steps = []
    for _ in range(60 * i):
        c = rng.choice(ctx["certs"])
        steps.append(msg(good(ctx, rng, sid=c["id"], rnd=ctx["round"] + rng.randrange(1, F + 2), seg=0, kind=1, d=1)))
        if rng.random() < 0.1:
            steps.append(tick(ctx["round"] + rng.randrange(0, 12)))
    return {"family": "sender_flood", "ctx": ctx, "steps": steps}


def fam_round_walk(rng, i):
    ctx = new_ctx(rng, neg=0)
    s = rng.choice(ctx["members"])
    steps, cur = [], ctx["round"]
    for _ in range(80 * i):
        cur = (cur + rng.randrange(0, F + 3)) & M32
        steps.append(msg(good(ctx, rng, sid=s, rnd=cur, seg=0, kind=1, d=1)))
        if rng.random() < 0.15:
            steps.append(tick(ctx["round"] + rng.randrange(0, 4)))
    return {"family": "round_walk", "ctx": ctx, "steps": steps}


def fam_clock_jump(rng, i):
    ctx = new_ctx(rng)
    steps, now = [], ctx["round"]
    for _ in range(60 * i):
        if rng.random() < 0.3:
            now = rng.choice([now + rng.randrange(1, 30), now + (1 << 31) - 1, now + (1 << 31), now + (1 << 31) + 1, now - rng.randrange(1, 50),
                              rng.getrandbits(32), M32, 0] + EDGE_ROUNDS) & M32
            steps.append(tick(now))
        for _ in range(rng.randrange(1, 4)):
            steps.append(msg(good(ctx, rng, rnd=now + rng.randrange(-W - 2, F + 3))))
    return {"family": "clock_jump", "ctx": ctx, "steps": steps}


def fam_ring_wrap(rng, i):
    ctx = new_ctx(rng, round0=(M32 - rng.randrange(0, 6)) & M32, neg=0)
    steps, now = [], ctx["round"]
    for _ in range(100 * i):
        if rng.random() < 0.2:
            now = (now + rng.randrange(1, 4)) & M32
            steps.append(tick(now))
        steps.append(msg(good(ctx, rng, rnd=now + rng.randrange(-W - 1, F + 2))))
    return {"family": "ring_wrap", "ctx": ctx, "steps": steps}


def fam_direction_race(rng, i):
    ctx = new_ctx(rng, n_seg=rng.randrange(1, 3))
    steps, now = [], ctx["round"]
    for _ in range(100 * i):
        sid = rng.choice(ctx["members"])
        seg = rng.randrange(ctx["n_seg"])
        f = good(ctx, rng, sid=sid, rnd=now + rng.randrange(0, 2), seg=seg, kind=rng.choice([1, 1, 2]), d=rng.choice([1, -1]))
        f["seg_round"] = ctx["table"][seg]["round"] + rng.choice([0, 0, 0, 1, 2, -1, 8])
        steps.append(msg(f))
        if rng.random() < 0.15:
            now = (now + 1) & M32
            steps.append(tick(now))
    return {"family": "direction_race", "ctx": ctx, "steps": steps}


def fam_chaos(rng, i):
    ctx = new_ctx(rng)
    steps, now = [], ctx["round"]
    for _ in range(600 * i):
        r = rng.random()
        if r < 0.05:
            now = (now + rng.randrange(0, 6)) & M32
            steps.append(tick(now))
        elif r < 0.55:
            f = good(ctx, rng, rnd=now + rng.randrange(-W - 1, F + 2))
            if rng.random() < 0.3:
                f = fault(rng, ctx, f)
            steps.append(msg(f, n=rng.choice([1, 1, 1, 2, 5])))
        elif r < 0.75:
            steps.append({"op": "msg", "hex": bytes(rng.getrandbits(8) for _ in range(rng.choice([0, 95, 96, 97, 40]))).hex()})
        else:
            c = rng.choice(ctx["certs"])
            steps.append(msg(good(ctx, rng, sid=c["id"], rnd=now + rng.randrange(-1, F + 1))))
    return {"family": "chaos", "ctx": ctx, "steps": steps}


FAMILIES = {"field_fuzz": fam_field_fuzz, "random_bytes": fam_random_bytes, "replay_storm": fam_replay_storm, "flood_burst": fam_flood_burst,
            "sender_flood": fam_sender_flood, "round_walk": fam_round_walk, "clock_jump": fam_clock_jump, "ring_wrap": fam_ring_wrap,
            "direction_race": fam_direction_race, "chaos": fam_chaos}


def fam_self_loop(rng, i):
    """the receiver is itself a member with a certificate, so a message carrying its own ID is valid in every other respect: only the own-ID rule can stop it"""
    ctx = new_ctx(rng, neg=rng.choice([0, N_FWD]))
    ctx["self_id"] = ctx["members"][0]
    steps, now = [], ctx["round"]
    for _ in range(60 * i):
        sid = ctx["self_id"] if rng.random() < 0.5 else rng.choice(ctx["members"][1:])
        seg = rng.randrange(ctx["n_seg"])
        f = good(ctx, rng, sid=sid, rnd=now + rng.randrange(0, 3), seg=seg)
        steps.append(msg(f))
        if rng.random() < 0.1:
            now = (now + 1) & M32
            steps.append(tick(now))
    return {"family": "self_loop", "ctx": ctx, "steps": steps}


def fam_table_state(rng, i):
    """a segment table that already has holders in both directions, then requests and releases from every member, with segment rounds at the window edges"""
    ctx = new_ctx(rng, neg=rng.choice([0, 0, 0, N_BIDIR]), n_seg=rng.randrange(1, 4))
    slots = {m: next(k for k, c in enumerate(ctx["certs"]) if c["id"] == m) for m in ctx["members"]}
    for t in ctx["table"]:
        pos = neg = 0
        side = rng.choice(["pos", "neg", "none"])          # the initial state must itself obey the rule: one direction per segment (both only when the switch is on)
        for m in ctx["members"]:
            if rng.random() < 0.5:
                if side == "pos" or (ctx["neg"] & N_BIDIR and rng.random() < 0.5):
                    pos |= 1 << slots[m]
                elif side == "neg" or ctx["neg"] & N_BIDIR:
                    neg |= 1 << slots[m]
        t["pos"], t["neg"] = pos, neg
    steps, now = [], ctx["round"]
    for _ in range(80 * i):
        sid = rng.choice(ctx["members"])
        seg = rng.randrange(ctx["n_seg"])
        f = good(ctx, rng, sid=sid, rnd=now + rng.randrange(0, 3), seg=seg, kind=rng.choice([1, 1, 2, 2]), d=rng.choice([1, -1]))
        f["seg_round"] = (ctx["table"][seg]["round"] + rng.choice([-3, -2, -1, 0, 0, 0, 1, 2, 7, 8])) & M32
        steps.append(msg(f))
        if rng.random() < 0.1:
            now = (now + 1) & M32
            steps.append(tick(now))
    return {"family": "table_state", "ctx": ctx, "steps": steps}


EXTRA_FAMILIES = {"self_loop": fam_self_loop, "table_state": fam_table_state}   # not part of "all" (the 1,000,000-scenario run used the ten core families)
ALL_FAMILIES = {**FAMILIES, **EXTRA_FAMILIES}


def generate(family, seed, index, intensity=1):
    rng = random.Random("%s:%s:%d" % (seed, family, index))
    scn = ALL_FAMILIES[family](rng, max(1, intensity))
    scn["seed"], scn["index"] = str(seed), index
    return scn
