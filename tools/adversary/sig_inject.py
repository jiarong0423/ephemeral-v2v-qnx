#!/usr/bin/env python3
"""sig_inject.py - negative fault injection at the ECDSA layer. Drives adv_sig_host (real P-256 keys, the repository's own sign/verify, C entry and Rust port in lockstep).

Factors (each run many times with seeded random content):
  A bit flip      every one of the 768 bit positions of a valid signed message (3 messages): must never be accepted; state must be byte-for-byte unchanged;
                  a flip in the signature part must give exactly -13 (SIG); the unflipped message must still be accepted afterwards (no half-state)
  B replay        the same bytes again; the same signed content re-signed (new ECDSA signature); after ticks inside and beyond the window; after the replay cache
                  overflowed (65+ distinct valid messages from one sender): never accepted twice
  C key mismatch  car 0's ID and digest signed by car 2's key (-13); car 0's ID with car 2's digest (-12); a certified non-member with a valid signature (-8);
                  car 2's ID with car 0's digest signed by car 0 (-12): never accepted, state unchanged
  D order/timing  a validly signed message whose segment round is out of window (-10) or whose round is stale (-9) gets that check code EVEN WITH A BROKEN SIGNATURE
                  (the check runs before the signature, so garbage signatures cost no ECDSA verify and cannot reach the state); after such refusals an honest message of
                  another member is still accepted; informational timing: a broken-signature message that reaches ECDSA vs one refused by the check
Every answer of C and Rust must be equal and their states must be equal (EQ 1). Exit 0 only if all checks hold.
  python3 -I sig_inject.py [--seed 1] [--trials 40] [--out out/sig_inject]"""
import argparse, json, os, random, struct, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
E_LEN, E_HDR, E_HOPS, E_DIR, E_KIND, E_SEG, E_SELF, E_MEMBER, E_ROUND, E_RESYNC, E_CERT, E_DIGEST, E_SIG, E_DIRCONF, E_NOTHELD, E_ARG, E_REPLAY, E_FULL = range(-1, -19, -1)

class Host:
    def __init__(self, exe):
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    def cmd(self, line):
        self.p.stdin.write(line + "\n"); self.p.stdin.flush()
        r = self.p.stdout.readline().rstrip("\n")
        if not r or r.startswith("E "):
            raise RuntimeError("adapter said %r to %r" % (r, line))
        return r
    def close(self):
        try:
            self.p.stdin.write("QUIT\n"); self.p.stdin.flush(); self.p.wait(timeout=10)
        except Exception:
            self.p.kill()

class Rig:
    """4 certified cars: slots 0,1,2 are the hand-shake members, slot 3 is certified but not a member; the receiver is slot 1"""
    def __init__(self, host):
        self.h = host
        host.cmd("KEYS 4")
        self.ids = [0x5100 + i for i in range(4)]
        self.dig = [bytes.fromhex(host.cmd("DIG %d" % i)[2:]) for i in range(4)]
        self.checks = 0
        self.fails = []
    def init(self, rnd=100, n_seg=2, neg=0):
        self.h.cmd("INIT 1 %d %d %d %d" % (n_seg, neg, rnd, n_seg))
        for s in range(n_seg):
            self.h.cmd("SEG %d 0 0 0" % s)
    def signed(self, who, rnd=100, seg=0, kind=1, d=1, seg_round=0, plan=0xABCD, id_as=None, dig_of=None, hops=0):
        pid = self.ids[who if id_as is None else id_as]
        dg = self.dig[who if dig_of is None else dig_of]
        return struct.pack("<HBBIIIbBHI", 0x524E, 1, hops, pid, rnd & 0xFFFFFFFF, plan & 0xFFFFFFFF, d, kind, seg, seg_round & 0xFFFFFFFF) + dg
    def sign(self, signer, b32):
        return bytes.fromhex(self.h.cmd("SIGN %d %s" % (signer, b32.hex()))[2:])
    def full(self, signer, **kw):
        b = self.signed(**kw) if "who" in kw else None
        return b + self.sign(signer, b)
    def state(self):
        return self.h.cmd("ST")
    def acc(self, b):
        r = self.h.cmd("ACC " + b.hex()).split()
        c, rr, eq = int(r[1]), int(r[2]), int(r[3])
        if c != rr or eq != 1:
            self.fails.append("C/Rust differ: rc %d vs %d, EQ %d" % (c, rr, eq))
        return c
    def need(self, ok, what):
        self.checks += 1
        if not ok:
            self.fails.append(what)

def factor_a(R, rnd):
    for m in range(3):
        R.init()
        who = (0, 2, 0)[m]
        b32 = R.signed(who=who, plan=rnd.getrandbits(32), seg=rnd.randrange(2), kind=1, d=rnd.choice((1, -1)))
        good = b32 + R.sign(who, b32)
        before = R.state()
        for bit in range(768):
            x = bytearray(good); x[bit // 8] ^= 1 << (bit % 8)
            rc = R.acc(bytes(x))
            R.need(rc != 0, "A: flipped bit %d accepted" % bit)
            if bit >= 256:
                R.need(rc == E_SIG, "A: flip in signature bit %d gave %d, not -13" % (bit, rc))
            R.need(R.state() == before, "A: state changed by refused flip at bit %d" % bit)
        R.need(R.acc(good) == 0, "A: the original message was not accepted after the flips (stuck)")

def factor_b(R, rnd):
    R.init()
    b32 = R.signed(who=0, plan=rnd.getrandbits(32))
    good = b32 + R.sign(0, b32)
    R.need(R.acc(good) == 0, "B: first copy not accepted")
    R.need(R.acc(good) == E_REPLAY, "B: identical replay not refused with -17")
    resigned = b32 + R.sign(0, b32)
    R.need(resigned != good, "B: re-signature identical (randomness?)")
    R.need(R.acc(resigned) == E_REPLAY, "B: re-signed copy of accepted content not refused with -17")
    for k in (1, 2, 3, 7):
        R.need(R.acc(good) in (E_REPLAY, E_ROUND), "B: replay accepted after tick +%d" % k) if R.h.cmd("TICK %d" % (100 + k)) else None
    R.h.cmd("TICK 400")
    R.need(R.acc(good) == E_ROUND, "B: stale replay after a long tick not refused with -9")
    # cache overflow: 70 distinct valid messages from one sender, then replay the first
    R.init()
    first = None
    acc = 0
    for i in range(70):
        s = R.signed(who=0, plan=i + 1, seg_round=0)
        m = s + R.sign(0, s)
        if first is None:
            first = m
        rc = R.acc(m)
        acc += rc == 0
        R.need(rc in (0, E_FULL, E_REPLAY, E_DIRCONF), "B: unexpected code %d in the flood" % rc)
    rc = R.acc(first)
    R.need(rc != 0, "B: first message accepted a second time after the cache overflowed")
    R.need(acc >= 1, "B: nothing accepted in the flood (harness check)")

def factor_c(R, rnd):
    R.init()
    base = dict(plan=rnd.getrandbits(32))
    cases = [
        ("car 0 id+digest, signed by car 2", dict(who=0, **base), 2, E_SIG),
        ("car 0 id, car 2 digest, signed by car 0", dict(who=0, dig_of=2, **base), 0, E_DIGEST),
        ("car 2 id, car 0 digest, signed by car 0", dict(who=0, id_as=2, **base), 0, E_DIGEST),
        ("car 0 id with car 2 digest, signed by car 2", dict(who=0, dig_of=2, **base), 2, E_DIGEST),
        ("certified non-member 3, valid signature", dict(who=3, **base), 3, E_MEMBER),
        ("non-member 3 claiming car 0 with its own digest (digest is judged before the signature)", dict(who=3, id_as=0, dig_of=3, **base), 3, E_DIGEST),
        ("non-member 3 key signing car 0's full claim", dict(who=0, **base), 3, E_SIG),
    ]
    before = R.state()
    for name, kw, signer, want in cases:
        b32 = R.signed(**kw)
        rc = R.acc(b32 + R.sign(signer, b32))
        R.need(rc == want, "C: %s gave %d, expected %d" % (name, rc, want))
        R.need(R.state() == before, "C: state changed by refused case '%s'" % name)
    b32 = R.signed(who=0, **base)
    R.need(R.acc(b32 + R.sign(0, b32)) == 0, "C: honest message not accepted after the mismatched ones")

def factor_d(R, rnd, timing):
    R.init()
    before = R.state()
    b32 = R.signed(who=0, seg_round=100, plan=rnd.getrandbits(32))            # segment round 100 vs table round 0: out of window
    ok = b32 + R.sign(0, b32)
    bad = b32 + bytes(rnd.getrandbits(8) for _ in range(64))                    # garbage signature
    R.need(R.acc(ok) == E_RESYNC, "D: valid signature, out-of-window segment round not -10")
    R.need(R.acc(bad) == E_RESYNC, "D: garbage signature on an out-of-window segment round did not give -10 (signature judged before the check?)")
    b32 = R.signed(who=2, rnd=90, plan=rnd.getrandbits(32))                     # round 90 vs latest 100: stale
    R.need(R.acc(b32 + R.sign(2, b32)) == E_ROUND, "D: valid signature, stale round not -9")
    R.need(R.acc(b32 + bytes(64)) == E_ROUND, "D: garbage signature on a stale round did not give -9")
    R.need(R.state() == before, "D: state changed by refusals before the signature")
    h = R.signed(who=2, plan=rnd.getrandbits(32))
    R.need(R.acc(h + R.sign(2, h)) == 0, "D: an honest message of another member was refused after the RESYNC / stale refusals")
    if timing:
        n = 300
        g = R.signed(who=0, plan=7); g_bad = g + bytes(64)
        s_ = R.signed(who=0, seg_round=100, plan=8); s_bad = s_ + bytes(64)
        t0 = time.perf_counter()
        for _ in range(n): R.acc(g_bad)
        t_sig = time.perf_counter() - t0
        t0 = time.perf_counter()
        for _ in range(n): R.acc(s_bad)
        t_chk = time.perf_counter() - t0
        timing.append((t_sig / n * 1e6, t_chk / n * 1e6))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--trials", type=int, default=40)
    ap.add_argument("--out", default=os.path.join(HERE, "out", "sig_inject"))
    a = ap.parse_args()
    exe = os.path.join(os.environ.get("OUT", os.path.join(HERE, "out")), "adv_sig_host")
    if not os.path.exists(exe):
        print("ERROR adapter missing: %s (run build.sh)" % exe, file=sys.stderr); return 2
    os.makedirs(a.out, exist_ok=True)
    host = Host(exe)
    try:
        R = Rig(host)
        rnd = random.Random("sig_inject:%d" % a.seed)
        timing = []
        per = {}
        for name, fn in (("A_bitflip", lambda: factor_a(R, rnd)), ("B_replay", lambda: factor_b(R, rnd)), ("C_key_mismatch", lambda: factor_c(R, rnd)), ("D_order", lambda: factor_d(R, rnd, timing))):
            c0, f0 = R.checks, len(R.fails)
            n = a.trials if name != "A_bitflip" else max(1, a.trials // 10)
            for _ in range(n):
                fn()
            per[name] = {"runs": n, "checks": R.checks - c0, "failures": len(R.fails) - f0}
        res = {"seed": a.seed, "factors": per, "checks": R.checks, "failures": len(R.fails), "first_failures": R.fails[:10]}
        if timing:
            res["timing_us_per_message"] = {"broken_signature_reaches_ecdsa": round(sum(t[0] for t in timing) / len(timing), 1), "refused_by_check_before_ecdsa": round(sum(t[1] for t in timing) / len(timing), 1)}
        json.dump(res, open(os.path.join(a.out, "sig_inject.json"), "w"), indent=1, sort_keys=True)
        print("sig_inject: %d checks, %d failures; %s" % (R.checks, len(R.fails), json.dumps(per, sort_keys=True)))
        if "timing_us_per_message" in res:
            print("timing (us/message): %s" % res["timing_us_per_message"])
        for f in R.fails[:10]:
            print("FAIL", f)
        return 0 if not R.fails else 1
    finally:
        host.close()

if __name__ == "__main__":
    sys.exit(main())
