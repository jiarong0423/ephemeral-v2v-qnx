"""Independent adversarial scenario generator for the reservation-entry gate.

generate(seed, index) -> dict (JSON-compatible, GEN_FORMAT.md). Fully deterministic
from (seed, index): random.Random seeded with a string built from both; no global
state, no time, no hash().  Python 3 standard library only.
"""
import random
import struct

M32 = 0xFFFFFFFF
RELAY = 0x400000
BIDIR = 0x100000
NOISE_BITS = [0, 0x1, 0x200000, 0x80000, 0x800000, 0x40000000, 0x80000000, 0xFFAFFFFF]
JSON_LIMIT = 3400   # conservative (spec limit is 3500)


def w(x):
    return int(x) & M32


def sgn(d):
    d &= M32
    return d - (1 << 32) if d >= (1 << 31) else d


def hex16(rng):
    return "%016x" % rng.getrandbits(64)


def rbytes(rng, n):
    return bytes(rng.getrandbits(8) for _ in range(n))


def base_round(rng):
    k = rng.randrange(12)
    if k < 3:
        return w(-rng.randint(1, 24))
    if k == 3:
        return rng.randint(0, 24)
    if k == 4:
        return w((1 << 31) + rng.randint(-8, 8))
    if k == 5:
        return rng.choice([0, 1, M32, M32 - 1, 1 << 31, (1 << 31) - 1, (1 << 31) + 1])
    if k < 8:
        return rng.randint(0, 1000)
    return rng.getrandbits(32)


def pick_ids(rng, k, small):
    ids = set()
    out = []
    while len(out) < k:
        r = rng.randrange(14)
        if small or r < 6:
            v = rng.randint(1, 999)
        elif r == 6:
            v = 0
        elif r == 7:
            v = M32
        elif r == 8:
            v = rng.randint(1, 4)
        elif r == 9:
            v = w((1 << 31) + rng.randint(-2, 2))
        else:
            v = rng.getrandbits(32)
        if v not in ids:
            ids.add(v)
            out.append(v)
    return out


class Ctx(object):
    def __init__(self, rng):
        self.rng = rng
        self.pc = rng.randint(1, 800)
        self.self_id = 0
        self.members = []
        self.extras = []
        self.pad = []
        self.certs = []
        self.n_seg = 1
        self.n_tab = 1
        self.neg = 0
        self.round = 0
        self.table = []

    def np(self):
        self.pc += self.rng.randint(1, 3)
        return self.pc

    def bigplan(self):
        return self.rng.randint(10000, 10 ** 9)

    def slot(self, i):
        for k, (cid, _) in enumerate(self.certs):
            if cid == i:
                return k
        return -1

    def dig(self, i):
        k = self.slot(i)
        if k >= 0:
            return self.certs[k][1]
        return "%016x" % ((i * 2654435761 + 12345) & 0xFFFFFFFFFFFFFFFF)

    def bit(self, i):
        k = self.slot(i)
        return (1 << k) if k >= 0 else 0

    def tr(self, seg):
        if 0 <= seg < len(self.table):
            return self.table[seg]["round"]
        return self.round

    def to_json(self):
        return {"self_id": w(self.self_id), "members": [w(m) for m in self.members],
                "certs": [{"id": w(i), "digest": d} for (i, d) in self.certs[:32]],
                "n_seg": self.n_seg, "n_tab": self.n_tab, "neg": w(self.neg),
                "round": w(self.round),
                "table": [{"round": w(t["round"]), "pos": w(t["pos"]), "neg": w(t["neg"])}
                          for t in self.table]}


def make_ctx(rng, base, n_seg=None, n_tab=None, extras=0, neg=0, small=False, pad=0,
             tab_exact=False, shuffle=True, self_member=False):
    c = Ctx(rng)
    ns = n_seg if n_seg else rng.randint(1, 5)
    ns = max(1, min(16, ns))
    if n_tab is None:
        nt = ns + (rng.randint(0, 4) if rng.random() < 0.25 else 0)
    else:
        nt = n_tab
    nt = max(ns, min(16, nt))
    ids = pick_ids(rng, 4 + extras + pad, small)
    c.self_id = ids[0]
    c.members = ids[1:4]
    c.extras = ids[4:4 + extras]
    c.pad = ids[4 + extras:]
    if self_member:
        c.members[rng.randrange(3)] = c.self_id
    allids = []
    for i in c.members + c.extras + c.pad:
        if i not in allids:
            allids.append(i)
    if shuffle:
        rng.shuffle(allids)
    c.certs = [(i, hex16(rng)) for i in allids][:32]
    c.n_seg = ns
    c.n_tab = nt
    c.neg = neg
    c.round = w(base)
    c.table = []
    for _ in range(nt):
        off = 0 if tab_exact else rng.choice([0, 0, 0, 0, 1, -1, 2, -2, 3, -3, 5, 7, -5])
        c.table.append({"round": w(base + off), "pos": 0, "neg": 0})
    return c


# ---------------------------------------------------------------- step builders
def F(c, sid, rnd, seg=0, kind=1, dr=1, sr=None, dig=None, plan=None, hops=None,
      magic=None, ver=None, ss=None):
    f = {"id": w(sid), "round": w(rnd)}
    if seg:
        f["seg"] = int(seg) & 0xFFFF
    if kind != 1:
        f["kind"] = kind
    if dr != 1:
        f["dir"] = dr
    f["seg_round"] = w(c.tr(seg) if sr is None else sr)
    f["digest"] = dig if dig is not None else c.dig(sid)
    f["plan"] = w(c.np() if plan is None else plan)
    if ss is not None:
        f["sigseed"] = w(ss)
    elif c.rng.random() < 0.08:
        f["sigseed"] = c.rng.getrandbits(32)
    if hops is not None:
        f["hops"] = hops
    if magic is not None:
        f["magic"] = magic
    if ver is not None:
        f["version"] = ver
    return f


def tick(r):
    return {"op": "tick", "round": w(r)}


def msg(f, n=None, expect=None):
    s = {"op": "msg", "f": f}
    if n is not None and n > 1:
        s["n"] = min(5000, int(n))
    if expect:
        s["expect"] = expect
    return s


def mstep(c, sid, rnd, n=None, expect=None, **kw):
    return msg(F(c, sid, rnd, **kw), n, expect)


def burst(f, count, vary, span=1):
    return {"op": "burst", "f": f, "count": max(1, min(5000, int(count))), "vary": vary,
            "round_span": max(1, min(16, int(span)))}


def hexmsg(rng, data):
    h = data.hex()
    if rng.random() < 0.2:
        h = h.upper()
    return {"op": "msg", "hex": h}


def rep(rng):
    r = rng.random()
    if r < 0.82:
        return None
    if r < 0.90:
        return 2
    if r < 0.96:
        return rng.randint(3, 40)
    if r < 0.98:
        return 5000
    return rng.randint(100, 5000)


def P_of(c, sid, rnd, seg=0, kind=1, dr=1, sr=None, dig=None, plan=None, hops=0, magic=0x524E, ver=1):
    return {"magic": magic, "ver": ver, "hops": hops, "sid": sid, "rnd": rnd,
            "plan": c.np() if plan is None else plan, "dr": dr, "kind": kind, "seg": seg,
            "sr": c.tr(seg) if sr is None else sr, "dig": c.dig(sid) if dig is None else dig}


def pack(P, sig):
    head = struct.pack("<HBBIIIBBHI", P["magic"] & 0xFFFF, P["ver"] & 0xFF, P["hops"] & 0xFF,
                       w(P["sid"]), w(P["rnd"]), w(P["plan"]), P["dr"] & 0xFF, P["kind"] & 0xFF,
                       P["seg"] & 0xFFFF, w(P["sr"]))
    return head + bytes.fromhex(P["dig"]) + sig


def flip_digest(rng, d):
    b = bytearray(bytes.fromhex(d))
    b[rng.randrange(8)] ^= rng.randint(1, 255)
    return bytes(b).hex()


# ---------------------------------------------------------------- themes
def t_hs_edges(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=rng.randint(1, 3))
    L = base
    steps = []
    k = rng.randint(0, 3)
    if k:
        L = w(base + k)
        steps.append(tick(L))
    ds = [-4, -3, -2, -1, 0, 1, 6, 7, 8, 9]
    for _ in range(rng.randint(7, 12)):
        if rng.random() < 0.15:
            L = w(L + rng.randint(1, 4))
            steps.append(tick(L))
            continue
        sid = rng.choice(c.members)
        steps.append(mstep(c, sid, L + rng.choice(ds), seg=rng.randrange(c.n_seg),
                           dr=rng.choice([1, -1]), n=rep(rng)))
    return ("hs_round_edges", "hand-shake round at exactly -3/-2/+7/+8 of clock and sender window, ring base %d" % base, c, steps)


def t_cache_fill(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=1, n_tab=1, small=rng.random() < 0.5)
    A, B, C = c.members
    mode = rng.randrange(3)
    span = rng.randint(1, 3)
    cnt = rng.choice([62, 63, 64, 65, 66, 70, 80, rng.randint(60, 300), 5000 if rng.random() < 0.1 else 65])
    vary = rng.choice(["plan", "plan_round"])
    steps = []
    if mode == 0:
        steps.append(burst(F(c, A, base, plan=c.bigplan()), cnt, vary, span))
        steps.append(mstep(c, B, base, expect="pass_entry"))
        steps.append(mstep(c, A, base + rng.randint(-2, 3)))
        steps.append(mstep(c, C, base, expect="pass_entry"))
        note = "cache of %d entries filled by one sender, honest members afterwards" % cnt
    elif mode == 1:
        k = rng.randint(1, 9)
        steps.append(burst(F(c, A, base, plan=c.bigplan()), cnt, vary, span))
        steps.append(tick(base + k))
        steps.append(mstep(c, B, base + k, expect="pass_entry"))
        steps.append(mstep(c, A, base + k))
        steps.append(mstep(c, C, base + k, expect="pass_entry"))
        note = "full cache then clock +%d: out-of-window entries must go first" % k
    else:
        a = rng.randint(20, 50)
        b = 64 - a + rng.randint(-1, 3)
        steps.append(burst(F(c, A, base, plan=c.bigplan()), a, "plan", 1))
        steps.append(burst(F(c, B, base, plan=c.bigplan()), b, "plan", 1))
        steps.append(mstep(c, C, base, expect="pass_entry"))
        steps.append(mstep(c, A, base))
        steps.append(mstep(c, B, base))
        note = "two senders split the cache %d/%d, third is honest" % (a, b)
    return ("cache_fill", note, c, steps)


def t_floor_boundary(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=1, n_tab=1)
    A, B, C = c.members
    span = rng.randint(1, 4)
    cnt = rng.choice([65, 66, 67, 70, 100, 150, 400, rng.randint(65, 700)])
    steps = [burst(F(c, A, base, plan=c.bigplan()), cnt, "plan_round", span)]
    ds = rng.sample([-2, -1, 0, 1, 2, span - 1, span, span + 1], rng.randint(4, 6))
    for d in ds:
        steps.append(mstep(c, A, base + d))
    steps.append(mstep(c, B, base, expect="pass_entry"))
    if rng.random() < 0.5:
        steps.append(tick(base + rng.randint(1, 3)))
        steps.append(mstep(c, A, base + rng.randint(0, 5)))
    return ("floor_boundary", "sender floor edge after %d entries over %d rounds, probes at floor-1/floor/floor+1" % (cnt, span), c, steps)


def t_flood_honest(rng):
    base = base_round(rng)
    relay = rng.random() < 0.3
    c = make_ctx(rng, base, extras=2 if relay else 0, neg=RELAY if relay else 0,
                 n_seg=rng.randint(1, 3), small=rng.random() < 0.4)
    A, B, C = c.members
    vary = rng.choice(["plan", "plan", "plan_round", "plan_id"])
    ahead = rng.choice([0, 0, 0, 1, 2, 3, 7])
    cnt = rng.choice([100, 300, 1000, 5000, rng.randint(65, 5000)])
    seg = rng.randrange(c.n_seg)
    steps = [burst(F(c, A, base + ahead, seg=seg, plan=c.bigplan()), cnt, vary, rng.randint(1, 16))]
    ex = None if vary == "plan_id" else "pass_entry"
    flooded_b = rng.random() < 0.35
    if flooded_b:
        steps.append(burst(F(c, B, base + rng.choice([0, 1, 7]), seg=seg, plan=c.bigplan()),
                           rng.choice([100, 500, 5000]), "plan", 1))
    steps.append(mstep(c, C, base, seg=seg, expect=ex))
    if not flooded_b:
        steps.append(mstep(c, B, base, seg=seg, expect=ex))
    if rng.random() < 0.4:
        steps.append(tick(base + 1))
        steps.append(mstep(c, C, base + 1, seg=seg, expect=ex))
    return ("flood_honest", "flood of %d (%s, +%d) by one member, then honest on-time messages" % (cnt, vary, ahead), c, steps)


def t_sender_table(rng):
    base = base_round(rng)
    k = rng.randint(8, 13)
    c = make_ctx(rng, base, extras=k, neg=RELAY, n_seg=rng.randint(1, 2), small=True)
    A, B, C = c.members
    steps = []
    for e in c.extras:
        steps.append(mstep(c, e, base + rng.randint(1, 7)))
    if rng.random() < 0.5:
        L = base + rng.randint(1, 9)
        steps.append(tick(L))
        for e in c.extras[:rng.randint(1, 3)]:
            steps.append(mstep(c, e, L + rng.randint(1, 7)))
    else:
        L = base
    steps.append(mstep(c, A, L, expect="pass_entry"))
    steps.append(mstep(c, B, L, expect="pass_entry"))
    if rng.random() < 0.5:
        steps.insert(rng.randint(0, len(steps) - 2), mstep(c, C, L if L == base else base))
    return ("sender_table_full", "%d senders ahead of the clock fill the 9-entry window table, then honest on-time members" % k, c, steps)


def t_floor_table(rng):
    base = base_round(rng) if rng.random() < 0.5 else rng.randint(0, 50)
    k = rng.randint(9, 12)
    c = make_ctx(rng, base, extras=k, neg=RELAY, n_seg=1, n_tab=1, small=True)
    sizes = [rng.randint(3, 8) for _ in range(k)]
    target = 64 + rng.randint(0, 6)
    while sum(sizes) < target:
        sizes[rng.randrange(k)] += 1
    steps = [burst(F(c, s, base, plan=c.bigplan()), sz, "plan", 1) for s, sz in zip(c.extras, sizes)]
    for _ in range(rng.randint(0, 3)):
        steps.append(mstep(c, rng.choice(c.extras), base))
    A, B, C = c.members
    steps.append(mstep(c, A, base, expect="pass_entry"))
    steps.append(mstep(c, B, base, expect="pass_entry"))
    return ("floor_table_full", "%d senders share a full cache so more than 9 senders need a floor" % k, c, steps)


def _preset(c, seg, pos, neg):
    if seg < len(c.table):
        c.table[seg]["pos"] = w(pos)
        c.table[seg]["neg"] = w(neg)


def t_dir_conflict(rng):
    base = base_round(rng)
    bidir = rng.random() < 0.4
    c = make_ctx(rng, base, n_seg=rng.randint(1, 2), neg=(BIDIR if bidir else 0) | (RELAY if rng.random() < 0.15 else 0))
    cars = list(c.members)
    if rng.random() < 0.5:
        _preset(c, 0, c.bit(rng.choice(cars)) if rng.random() < 0.6 else 0,
                c.bit(rng.choice(cars)) if rng.random() < 0.5 else 0)
    steps = []
    cur = [t["round"] for t in c.table]
    for _ in range(rng.randint(8, 13)):
        car = rng.choice(cars)
        seg = rng.randrange(c.n_seg)
        sr = cur[seg]
        if rng.random() < 0.12:
            d = rng.randint(1, 7)
            sr = w(cur[seg] + d)
            cur[seg] = sr   # model: an accepted newer round moves the table forward
        steps.append(mstep(c, car, base, seg=seg, kind=1 if rng.random() < 0.62 else 2,
                           dr=rng.choice([1, -1]), sr=sr, n=rep(rng) if rng.random() < 0.3 else None))
    return ("dir_conflict", "random request/release walk over opposite directions, both-directions switch %s" % ("ON" if bidir else "off"), c, steps)


def t_release(rng):
    base = base_round(rng)
    bidir = rng.random() < 0.3
    c = make_ctx(rng, base, n_seg=1, n_tab=rng.randint(1, 3), neg=BIDIR if bidir else 0)
    A, B, C = c.members
    bits = [c.bit(A), c.bit(B), c.bit(C), 1 << 31, 1]
    pos = 0
    ng = 0
    for b in bits:
        if rng.random() < 0.35:
            pos |= b
        if bidir and rng.random() < 0.3:
            ng |= b
    if not bidir and pos == 0:
        pos = c.bit(A)
    _preset(c, 0, pos, ng if bidir else 0)
    steps = []
    for _ in range(rng.randint(8, 12)):
        car = rng.choice([A, B, C])
        r = rng.random()
        steps.append(mstep(c, car, base, kind=2 if r < 0.7 else 1, dr=rng.choice([1, -1]),
                           n=2 if rng.random() < 0.08 else None))
    return ("release_nonholder", "releases by holders/non-holders in both directions incl. double release, pos=%x neg=%x" % (pos, ng), c, steps)


def t_cert_slots(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=rng.randint(1, 2), pad=0, small=True, shuffle=False)
    n = rng.randint(24, 32)
    used = set(c.members)
    filler = []
    while len(filler) < n - 3:
        v = rng.randint(1000, 9999)
        if v not in used:
            used.add(v)
            filler.append(v)
    slots = []
    cand = [0, 1, 30, 31, rng.randrange(n), rng.randrange(n), rng.randrange(n)]
    for s in cand:
        if s < n and s not in slots:
            slots.append(s)
        if len(slots) == 3:
            break
    for s in range(n):
        if len(slots) == 3:
            break
        if s not in slots:
            slots.append(s)
    rng.shuffle(slots)
    arr = [None] * n
    for m, s in zip(c.members, slots):
        arr[s] = m
    fi = 0
    for s in range(n):
        if arr[s] is None:
            arr[s] = filler[fi]
            fi += 1
    certs = [(i, hex16(rng)) for i in arr]
    dupslot = None
    X = rng.choice(c.members)
    free = [s for s in range(n) if arr[s] not in c.members]
    if free and rng.random() < 0.7:
        dupslot = rng.choice(free)
        certs[dupslot] = (X, hex16(rng))
    c.certs = certs
    c.n_seg = max(1, c.n_seg)
    pos = 0
    for b in [c.bit(rng.choice(c.members)), 1 << 31, 1, (1 << dupslot) if dupslot is not None else 0]:
        if rng.random() < 0.5:
            pos |= b
    _preset(c, 0, pos, 0)
    steps = []
    for _ in range(rng.randint(6, 9)):
        car = rng.choice(c.members)
        d = c.dig(car)
        r = rng.random()
        if dupslot is not None and car == X and r < 0.35:
            d = certs[dupslot][1]
        elif r < 0.45:
            d = flip_digest(rng, d)
        steps.append(mstep(c, car, base, kind=rng.choice([1, 2]), dig=d))
    return ("cert_slots", "32-slot certificate list: sender at slot %s, duplicate id slot %s, holder bits up to 31" % (
        [c.slot(m) for m in c.members], dupslot), c, steps)


def t_len_edges(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=1, n_tab=1, small=True)
    lens = [0, 1, 2, 4, 8, 31, 32, 33, 64, 95, 96, 97, 98, 100, 127, 128, 192]
    chosen = rng.sample(lens, rng.randint(5, 8))
    steps = []
    for ln in chosen:
        sid = rng.choice(c.members)
        raw = pack(P_of(c, sid, base), rbytes(rng, 64))
        if ln <= 96:
            data = raw[:ln]
        elif rng.random() < 0.3:
            data = raw + raw[:ln - 96] if ln <= 192 else raw + raw
        else:
            data = raw + (bytes(ln - 96) if rng.random() < 0.5 else rbytes(rng, ln - 96))
        steps.append(hexmsg(rng, data))
    sid = rng.choice(c.members)
    good = pack(P_of(c, sid, base), rbytes(rng, 64))
    steps.insert(rng.randint(0, len(steps)), hexmsg(rng, good))
    steps.append(hexmsg(rng, good[:32] + rbytes(rng, 64)))  # same signed bytes, other signature
    if rng.random() < 0.4:
        steps.append({"op": "msg", "hex": ""})
    return ("len_edges", "lengths %s plus a valid copy and a re-signed copy" % sorted(chosen), c, steps)


def t_ring_wrap(rng):
    base = w(-rng.randint(1, 12))
    c = make_ctx(rng, base, n_seg=rng.randint(1, 3), tab_exact=rng.random() < 0.3)
    for t in c.table:
        t["round"] = w(base + rng.choice([-3, -2, -1, 0, 1, 5, 7, 8, 14]))
    L = base
    steps = []
    dd = [-3, -2, -1, 0, 1, 6, 7, 8, (1 << 31), (1 << 31) - 1, (1 << 31) + 1, -(1 << 31) + 2]
    for _ in range(rng.randint(8, 12)):
        r = rng.random()
        if r < 0.25:
            L = w(L + rng.randint(1, 5))
            steps.append(tick(L))
            continue
        seg = rng.randrange(c.n_seg)
        steps.append(mstep(c, rng.choice(c.members), L + rng.choice(dd), seg=seg,
                           sr=c.tr(seg) + rng.choice(dd), dr=rng.choice([1, -1])))
    return ("ring_wrap", "all rounds near the 2^32 wrap (base %d), distances incl. +-2^31 boundaries" % base, c, steps)


def t_tick_games(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=1, n_tab=1)
    A, B, C = c.members
    L = base
    steps = []
    ambiguous = False
    for _ in range(rng.randint(4, 8)):
        kd = rng.randrange(8)
        if kd == 0:
            r = L
        elif kd == 1:
            r = L - rng.randint(1, 10)
        elif kd == 2:
            r = L + 1
        elif kd == 3:
            r = L + rng.randint(2, 12)
        elif kd == 4:
            r = L + (1 << 31) - 1
        elif kd == 5:
            r = L + (1 << 31)
            ambiguous = True
        elif kd == 6:
            r = L + (1 << 31) + 1
        else:
            r = rng.getrandbits(32)
        steps.append(tick(r))
        if sgn(w(r) - L) > 0:
            L = w(r)
        if rng.random() < 0.7:
            steps.append(mstep(c, rng.choice([A, B]), L + rng.choice([-3, -2, -1, 0, 1, 7, 8])))
    steps.append(mstep(c, C, L, expect=None if ambiguous else "pass_entry"))
    return ("tick_games", "clock ticks equal/backward/huge/half-ring jumps, then honest message at the clock", c, steps)


def t_relay_noise(rng):
    base = base_round(rng)
    relay = rng.random() < 0.5
    both = rng.random() < 0.4
    noise = rng.choice(NOISE_BITS)
    neg = (RELAY if relay else 0) | (BIDIR if both else 0) | noise
    c = make_ctx(rng, base, extras=2, neg=neg, n_seg=rng.randint(1, 2))
    A, B, C = c.members
    X, Y = c.extras
    nonmem_nocert = pick_ids(rng, 1, True)[0] + 5000
    gens = [
        lambda: mstep(c, A, base, hops=rng.choice([1, 2, 255])),
        lambda: mstep(c, A, base, hops=0),
        lambda: mstep(c, X, base),
        lambda: mstep(c, Y, base, hops=1, dr=-1),
        lambda: mstep(c, nonmem_nocert, base, dig=hex16(rng)),
        lambda: mstep(c, c.self_id, base, dig=hex16(rng)),
        lambda: mstep(c, c.self_id, base, hops=1, dig=hex16(rng)),
        lambda: mstep(c, X, base, dr=-1),
        lambda: mstep(c, B, base, dr=-1),
        lambda: mstep(c, X, base, kind=2),
        lambda: mstep(c, Y, base, hops=255, kind=2),
    ]
    steps = [rng.choice(gens)() for _ in range(rng.randint(8, 12))]
    return ("relay_noise", "relay %s both-dir %s noise neg bits %#x: hops, non-members, self id" % (relay, both, noise), c, steps)


def t_ntab(rng):
    base = base_round(rng)
    ns = rng.randint(1, 8)
    nt = rng.randint(ns, 16)
    c = make_ctx(rng, base, n_seg=ns, n_tab=nt)
    for t in c.table:
        t["round"] = w(base + rng.choice([-9, -3, -2, 0, 2, 7, 8, 12, (1 << 31)]))
    segs = [ns - 1, ns, nt - 1, nt, 15, 16, 255, 65535, 0, rng.randrange(0, 20)]
    steps = []
    for _ in range(rng.randint(8, 12)):
        seg = rng.choice(segs)
        steps.append(mstep(c, rng.choice(c.members), base, seg=seg,
                           sr=c.tr(seg) + rng.choice([-3, -2, 0, 7, 8]), kind=rng.choice([1, 1, 2]),
                           dr=rng.choice([1, -1])))
    return ("ntab_gt_nseg", "n_seg=%d n_tab=%d: segment ids around both bounds, per-segment table rounds" % (ns, nt), c, steps)


def t_self_id(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, extras=1, neg=rng.choice([0, RELAY]), n_seg=rng.randint(1, 2),
                 self_member=rng.random() < 0.6)
    me = c.self_id
    others = [m for m in c.members if m != me]
    # ensure self has a certificate in half of the cases
    if rng.random() < 0.5 and c.slot(me) < 0 and len(c.certs) < 32:
        c.certs.append((me, hex16(rng)))
    O = others[0]
    gens = [
        lambda: mstep(c, me, base),
        lambda: mstep(c, me, base, dr=-1, kind=2),
        lambda: mstep(c, me, base, hops=1),
        lambda: mstep(c, me, base, seg=c.n_seg + 1),
        lambda: hexmsg(rng, pack(P_of(c, me, base, kind=rng.choice([0, 3, 255])), rbytes(rng, 64))),
        lambda: mstep(c, me, base, magic=0x524F),
        lambda: mstep(c, me, base + 9),
        lambda: mstep(c, me, base, dig=hex16(rng)),
        lambda: mstep(c, O, base),
        lambda: mstep(c, O, base, kind=2),
        lambda: mstep(c, c.extras[0], base),
    ]
    steps = [rng.choice(gens)() for _ in range(rng.randint(8, 12))]
    return ("self_id", "own id as sender and as member, mixed with other faults (-7 vs -8 vs earlier checks)", c, steps)


def t_check_order(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, extras=2, n_seg=rng.randint(1, 3))
    m0, m1, m2 = c.members
    c.certs = [(i, d) for (i, d) in c.certs if i != m2]
    L = base
    steps = []
    order = ["hdr", "hops", "dir", "kind", "seg", "self", "member", "round", "segr", "cert", "digest", "len"]
    for _ in range(rng.randint(8, 10)):
        fl = set(rng.sample(order, rng.randint(1, 3)))
        P = {"magic": 0x524E, "ver": 1, "hops": 0, "sid": rng.choice([m0, m1]), "rnd": L, "plan": c.np(),
             "dr": rng.choice([1, -1]), "kind": rng.choice([1, 2]), "seg": rng.randrange(c.n_seg),
             "sr": None, "dig": None}
        if "hdr" in fl:
            if rng.random() < 0.5:
                P["magic"] = rng.choice([0, 0x524F, 0x4E52, 0xFFFF, 0x534E])
            else:
                P["ver"] = rng.choice([0, 2, 255])
        if "hops" in fl:
            P["hops"] = rng.choice([1, 2, 127, 255])
        if "dir" in fl:
            P["dr"] = rng.choice([0, 2, 3, 127, -128, -2])
        if "kind" in fl:
            P["kind"] = rng.choice([0, 3, 4, 128, 255])
        if "seg" in fl:
            P["seg"] = c.n_seg + rng.choice([0, 1, 2, 100, 65000])
        if "self" in fl:
            P["sid"] = c.self_id
        if "member" in fl:
            P["sid"] = rng.choice([c.extras[0], c.extras[1], 777777])
        if "round" in fl:
            P["rnd"] = w(L + rng.choice([-3, 8, 9, -100, 1 << 31, (1 << 31) - 1]))
        if "cert" in fl:
            P["sid"] = m2
        T = c.tr(P["seg"])
        P["sr"] = w(T + rng.choice([-3, 8, 9, 1 << 31, -(1 << 31) + 1])) if "segr" in fl else T
        P["dig"] = c.dig(P["sid"])
        if "digest" in fl:
            P["dig"] = flip_digest(rng, P["dig"])
        data = pack(P, rbytes(rng, 64))
        if "len" in fl:
            if rng.random() < 0.5:
                data = data[:rng.choice([0, 1, 31, 32, 95])]
            else:
                data = data + rbytes(rng, rng.randint(1, 4))
        steps.append(hexmsg(rng, data))
    return ("check_order", "messages with 1-3 simultaneous faults: first failing check in the stated order must win", c, steps)


def t_resigned_replay(rng):
    base = base_round(rng)
    relay = rng.random() < 0.5
    c = make_ctx(rng, base, extras=1, neg=RELAY if relay else 0, n_seg=rng.randint(1, 2))
    A, B, C = c.members
    p = c.np()
    ss = rng.getrandbits(32)
    seg = rng.randrange(c.n_seg)
    steps = [msg(F(c, A, base, seg=seg, plan=p, ss=ss), n=rng.choice([1, 2, 5, 50, 5000]))]
    var = rng.sample(range(8), rng.randint(4, 6))
    for v in var:
        if v == 0:
            steps.append(mstep(c, A, base, seg=seg, plan=p, ss=ss + 1))
        elif v == 1:
            steps.append(mstep(c, A, base, seg=seg, plan=p + 1))
        elif v == 2:
            steps.append(mstep(c, A, base, seg=seg, plan=p, hops=1, ss=ss))
        elif v == 3:
            steps.append(hexmsg(rng, pack(P_of(c, A, base, seg=seg, plan=p), rbytes(rng, 64))))
        elif v == 4:
            steps.append(mstep(c, A, base, seg=seg, plan=p, dr=-1))
        elif v == 5:
            steps.append(mstep(c, A, base, seg=seg, plan=p, kind=2))
        elif v == 6:
            steps.append(mstep(c, A, base + 1, seg=seg, plan=p))
        else:
            steps.append(mstep(c, B, base, seg=seg, plan=p, ss=ss))
    t = rng.randint(1, 3)
    steps.append(tick(base + t))
    steps.append(mstep(c, A, base, seg=seg, plan=p, ss=ss))
    return ("resigned_replay", "same signed bytes re-signed / copied via hex / hops byte / after window move", c, steps)


def t_seg_walk(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=rng.randint(1, 2), neg=BIDIR if rng.random() < 0.5 else 0)
    cur = [t["round"] for t in c.table]
    steps = []
    dl = [-3, -2, -1, 0, 0, 1, 2, 5, 7, 7, 7, 8, 9, 1 << 31]
    for _ in range(rng.randint(9, 14)):
        seg = rng.randrange(c.n_seg)
        d = rng.choice(dl)
        sr = w(cur[seg] + d)
        car = rng.choice(c.members)
        steps.append(mstep(c, car, base, seg=seg, sr=sr, kind=1 if rng.random() < 0.7 else 2,
                           dr=rng.choice([1, -1])))
        if 0 < d <= 7:
            cur[seg] = sr
    return ("seg_round_walk", "segment round walked +7 at a time, also by conflicting/refused messages", c, steps)


def t_window_walk(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=1, n_tab=1)
    L = base
    newest = {}
    steps = []
    for _ in range(rng.randint(10, 16)):
        if rng.random() < 0.2:
            L = w(L + rng.randint(1, 4))
            steps.append(tick(L))
            continue
        s = rng.choice(c.members[:2])
        ref = L
        if s in newest and sgn(newest[s] - L) > 0:
            ref = newest[s]
        if rng.random() < 0.7:
            r = w(ref + rng.choice([-3, -2, -1, 0, 1, 2, 5, 6, 7, 8]))
        else:
            r = w(L + rng.choice([6, 7, 8]))
        steps.append(mstep(c, s, r))
        if -2 <= sgn(r - ref) <= 7 and sgn(r - L) <= 7 and sgn(r - L) > 0:
            if s not in newest or sgn(r - newest[s]) > 0:
                newest[s] = r
    return ("window_walk", "senders walk their own window ahead with ticks in between (cap L+7)", c, steps)


def t_digest_flip(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=rng.randint(1, 2))
    steps = []
    for _ in range(rng.randint(6, 10)):
        sid = rng.choice(c.members)
        d = c.dig(sid)
        mode = rng.choice(["flip", "upper", "zero", "ff", "other", "ok", "badseg"])
        seg = 0
        sr = None
        n = None
        if mode == "flip":
            d = flip_digest(rng, d)
            n = 2 if rng.random() < 0.5 else None
        elif mode == "upper":
            d = d.upper()
        elif mode == "zero":
            d = "0" * 16
        elif mode == "ff":
            d = "f" * 16
        elif mode == "other":
            d = c.dig(rng.choice([m for m in c.members if m != sid]))
        elif mode == "badseg":
            d = flip_digest(rng, d)
            sr = c.tr(0) + rng.choice([8, 9, -3])
        steps.append(mstep(c, sid, base, seg=seg, sr=sr, dig=d, n=n))
    return ("digest_flip", "digest mismatch variants (bit flips, upper case, other cert), -10 vs -12 order, no record on refusal", c, steps)


def t_refused_then_valid(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=2, n_tab=2, tab_exact=True)
    A, B, C = c.members
    L = base
    steps = []
    vs = rng.sample(range(4), 2)
    for v in vs:
        if v == 0:
            j = rng.randint(0, 2)
            x = w(L + 8 + j)
            f = F(c, A, x, seg=1, plan=c.np())
            steps.append(msg(dict(f), n=rng.choice([1, 2])))
            L = w(L + 1 + j + rng.randint(0, 1))
            steps.append(tick(L))
            steps.append(msg(dict(f), expect="pass_entry"))
        elif v == 1:
            T = c.tr(1)
            fx = F(c, B, L, seg=1, sr=T + 8, plan=c.np())
            steps.append(msg(dict(fx), n=rng.choice([1, 2])))
            j = rng.randint(1, 2)
            steps.append(mstep(c, C, L, seg=1, sr=T + j))
            steps.append(msg(dict(fx)))
        elif v == 2:
            _preset(c, 0, c.bit(B), 0)
            fa = F(c, A, L, seg=0, dr=-1, plan=c.np())
            steps.append(msg(dict(fa)))
            steps.append(mstep(c, B, L, seg=0, kind=2, dr=1))
            steps.append(msg(dict(fa)))
            steps.append(mstep(c, A, L, seg=0, dr=-1))
        else:
            fd = F(c, B, L, dig=flip_digest(rng, c.dig(B)), plan=c.np())
            steps.append(msg(fd, n=2))
            steps.append(mstep(c, B, L, plan=fd["plan"]))
    return ("refused_then_valid", "refused messages must not be recorded: retry after tick/table move; recorded -14 retry", c, steps)


def t_cache_expiry(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=1, n_tab=1, small=rng.random() < 0.5)
    A, B, C = c.members
    cnt = 64 + rng.randint(-1, 3)
    k = rng.randint(2, 9)
    steps = [burst(F(c, A, base, plan=c.bigplan()), cnt, "plan", 1), tick(base + k),
             mstep(c, B, base + k, expect="pass_entry"), mstep(c, C, base + k, expect="pass_entry"),
             mstep(c, A, base + k)]
    if rng.random() < 0.6:
        steps.append(burst(F(c, B, base + k, plan=c.bigplan()), rng.choice([10, 40, 70, 200]), "plan", 1))
        steps.append(mstep(c, A, base + k + rng.randint(-2, 1)))
        steps.append(mstep(c, C, base + k, expect=None))
    return ("cache_expiry", "cache full of entries that fall out of the window after tick +%d (no floor must be set)" % k, c, steps)


def t_flood_ahead(rng):
    base = base_round(rng)
    c = make_ctx(rng, base, n_seg=rng.randint(1, 2), small=rng.random() < 0.5)
    A, B, C = c.members
    off = rng.choice([0, 3, 7, 8])
    span = rng.choice([1, 2, 8, 9, 16])
    cnt = rng.choice([80, 200, 1000, 5000])
    steps = [burst(F(c, A, base + off, plan=c.bigplan()), cnt, "plan_round", span),
             mstep(c, B, base, expect="pass_entry"),
             mstep(c, C, base, expect="pass_entry"),
             mstep(c, A, base + off - 3)]
    if rng.random() < 0.5:
        steps.append(tick(base + 7))
        steps.append(mstep(c, B, base + 7, expect="pass_entry"))
    return ("flood_ahead", "flood from a sender whose rounds run ahead (+%d, span %d): its window must not starve others" % (off, span), c, steps)


THEMES = [t_hs_edges, t_cache_fill, t_floor_boundary, t_flood_honest, t_sender_table, t_floor_table,
          t_dir_conflict, t_release, t_cert_slots, t_len_edges, t_ring_wrap, t_tick_games, t_relay_noise,
          t_ntab, t_self_id, t_check_order, t_resigned_replay, t_seg_walk, t_window_walk, t_digest_flip,
          t_refused_then_valid, t_cache_expiry, t_flood_ahead]


# ---------------------------------------------------------------- finalize
def _size(sc):
    import json
    return len(json.dumps(sc))


def _used_ids(steps):
    used = set()
    keep_all = False
    for s in steps:
        if s["op"] == "msg" and "f" in s:
            used.add(s["f"]["id"])
        elif s["op"] == "burst":
            used.add(s["f"]["id"])
            if s["vary"] == "plan_id":
                keep_all = True
        elif s["op"] == "msg" and "hex" in s:
            try:
                b = bytes.fromhex(s["hex"])
                if len(b) >= 8:
                    used.add(struct.unpack_from("<I", b, 4)[0])
            except ValueError:
                keep_all = True
    return used, keep_all


def finalize(rng, fam, note, c, steps):
    steps = list(steps)[:40]
    sc = {"family": fam[:24], "note": note.replace("\n", " ")[:160], "ctx": c.to_json(), "steps": steps}
    guard = 0
    while _size(sc) > JSON_LIMIT and guard < 100:
        guard += 1
        # 1. trailing unused non-member certificates
        used, keep_all = _used_ids(sc["steps"])
        certs = sc["ctx"]["certs"]
        keep_ids = set(sc["ctx"]["members"]) | used
        if not keep_all and certs and certs[-1]["id"] not in keep_ids:
            certs.pop()
            continue
        # 2. drop a non-tick, non-expect step (prefer the middle)
        cand = [i for i, s in enumerate(sc["steps"]) if s["op"] != "tick" and not s.get("expect")]
        if len(cand) > 1:
            sc["steps"].pop(cand[len(cand) // 2])
            continue
        if cand:
            sc["steps"].pop(cand[0])
            continue
        sc["steps"].pop()
    return sc


def generate(seed, index):
    rng = random.Random("indep-attack|%d|%d" % (int(seed), int(index)))
    th = THEMES[int(index) % len(THEMES)]
    fam, note, c, steps = th(rng)
    return finalize(rng, fam, note, c, steps)
