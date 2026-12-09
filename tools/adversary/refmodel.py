#!/usr/bin/env python3
"""refmodel.py - a third implementation of the reservation entry (check, record, apply, tick), written in Python from the rules at the head of
j24c/qnx_target/src/v2v_resv_entry.inc.c. It is NOT a proof: it was written by reading the same text and the C code, so it can share a
misreading with them. It is one more opinion next to the C code and the Rust port: where all three agree on 1,000,000 hostile inputs a
misreading would have to be the same in three places. (Honest note after review: the Rust port translates the C code and this model transliterates it, so it is one reading
three times; the invariants in run_round.py never judge by an implementation's answer but they do read this model's table, rounds and cache as the pre-state.)
State positions (which table slot an entry takes) follow the C code, because the canonical state line prints them.
"""
M32 = 0xFFFFFFFF
LEN, SIGNED, MAGIC, VERSION, REQ, REL = 96, 32, 0x524E, 1, 1, 2
MAX_CERT, W, F, RC_N, WM = 32, 2, 7, 64, 9
N_FWD, N_BIDIR = 0x400000, 0x100000
X_LEN, X_KIND, X_NSEG, X_SELF, X_ROUND, X_SEGROUND, X_DIGEST, X_RELNH, X_NOREPLAY, X_WIN1, X_FUNB, X_ONEWIN, X_SHFLOOR, X_NOCAP = (
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x100, 0x200, 0x400, 0x800, 0x1000, 0x2000)
E_LEN, E_HDR, E_HOPS, E_DIR, E_KIND, E_SEG, E_SELF, E_MEMBER, E_ROUND, E_RESYNC, E_CERT, E_DIGEST = -1, -2, -3, -4, -5, -6, -7, -8, -9, -10, -11, -12
E_DIRCONF, E_NOTHELD, E_ARG, E_REPLAY, E_FULL = -14, -15, -16, -17, -18
KNOWN_RC = {0, E_LEN, E_HDR, E_HOPS, E_DIR, E_KIND, E_SEG, E_SELF, E_MEMBER, E_ROUND, E_RESYNC, E_CERT, E_DIGEST, E_DIRCONF, E_NOTHELD, E_ARG, E_REPLAY, E_FULL}
NOT_RUN = -99


def sdist(r, base):
    a = (r - base) & M32
    return a if a < 0x80000000 else a - 0x100000000


def later(a, b):
    return a if sdist(a, b) > 0 else b


def fnv(data):
    h = 1469598103934665603
    for b in data:
        h ^= b
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def decode(buf):
    """the 96-byte wire format, little endian, byte by byte"""
    le = lambda o, n: int.from_bytes(buf[o:o + n], "little")
    d = le(16, 1)
    return {"magic": le(0, 2), "version": buf[2], "hops": buf[3], "id": le(4, 4), "round": le(8, 4), "plan": le(12, 4),
            "dir": d - 256 if d > 127 else d, "kind": buf[17], "seg": le(18, 2), "seg_round": le(20, 4), "digest": bytes(buf[24:32]), "sig": bytes(buf[32:96])}


class Model:
    def __init__(self, self_id, n_mem, mem, ncert, n_seg, neg, eneg, round0, n_tab=None):
        self.self_id, self.n_mem, self.mem = self_id, n_mem, list(mem)
        self.ncert, self.n_seg, self.neg, self.eneg = ncert, n_seg, neg, eneg
        self.cert_id = [0] * MAX_CERT
        self.cert_dig = [bytes(8)] * MAX_CERT
        self.latest, self.n_evict, self.n_full = round0 & M32, 0, 0
        self.mw = [[0, 0, 0] for _ in range(WM)]          # used, id, latest
        self.fl = [[0, 0, 0] for _ in range(WM)]          # used, id, floor
        self.rc = [[0, 0, bytes(SIGNED)] for _ in range(RC_N)]   # used, round, key
        self.tab = [[0, 0, 0] for _ in range(n_seg if n_tab is None else n_tab)]      # pos, neg, round

    def set_cert(self, slot, cid, dig):
        self.cert_id[slot], self.cert_dig[slot] = cid, bytes(dig)

    def set_seg(self, seg, rnd, pos, neg):
        self.tab[seg] = [pos & M32, neg & M32, rnd & M32]

    # ---- helpers
    def inwin(self, d):
        w = 1 if self.eneg & X_WIN1 else W
        f = 1 if self.eneg & X_WIN1 else F
        if d < -w:
            return False
        if not (self.eneg & X_FUNB) and d > f:
            return False
        return True

    def ref(self, sid):
        if self.eneg & X_ONEWIN:
            return self.latest
        for u, i, l in self.mw:
            if u and i == sid:
                return later(l, self.latest)
        return self.latest

    def capok(self, r):
        if self.eneg & (X_FUNB | X_NOCAP):
            return True
        return sdist(r, self.latest) <= (1 if self.eneg & X_WIN1 else F)

    def floored(self, sid, r):
        for u, i, fl in self.fl:
            if u and (i == sid or (self.eneg & X_SHFLOOR)) and sdist(r, self.latest) <= sdist(fl, self.latest):
                return True
        return False

    # ---- the entry
    def check(self, buf):
        """returns (rc, slot, msg)"""
        if buf is None:
            return E_LEN, -1, None
        if (len(buf) < LEN) if (self.eneg & X_LEN) else (len(buf) != LEN):
            return E_LEN, -1, None
        m = decode(buf)
        if m["magic"] != MAGIC or m["version"] != VERSION:
            return E_HDR, -1, m
        if m["hops"] != 0 and not (self.neg & N_FWD):
            return E_HOPS, -1, m
        if m["dir"] not in (1, -1):
            return E_DIR, -1, m
        if m["kind"] not in (REQ, REL) and not (self.eneg & X_KIND):
            return E_KIND, -1, m
        n_tab = len(self.tab)
        lim = n_tab if (self.eneg & X_NSEG) else min(self.n_seg, n_tab)
        if m["seg"] >= lim:
            return E_SEG, -1, m
        if m["id"] == self.self_id and not (self.eneg & X_SELF):
            return E_SELF, -1, m
        if not (self.neg & N_FWD):
            if m["id"] not in self.mem[:min(self.n_mem, 3)]:
                return E_MEMBER, -1, m
        if not (self.eneg & X_ROUND):
            if not self.inwin(sdist(m["round"], self.ref(m["id"]))) or not self.capok(m["round"]):
                return E_ROUND, -1, m
        if not (self.eneg & X_NOREPLAY):
            if self.floored(m["id"], m["round"]):
                return E_REPLAY, -1, m
            key = bytes(buf[:SIGNED])
            for u, _r, k in self.rc:
                if u and k == key:
                    return E_REPLAY, -1, m
        if not (self.eneg & X_SEGROUND) and not self.inwin(sdist(m["seg_round"], self.tab[m["seg"]][2])):
            return E_RESYNC, -1, m
        nc = min(self.ncert, MAX_CERT)
        slot = -1
        for i in range(nc):
            if self.cert_id[i] == m["id"]:
                slot = i
                break
        if slot < 0:
            return E_CERT, -1, m
        if not (self.eneg & X_DIGEST) and self.cert_dig[slot] != m["digest"]:
            return E_DIGEST, -1, m
        return 0, slot, m

    def advance(self, r):
        a = sdist(r, self.latest)
        for e in self.mw:
            if e[0] and sdist(e[2], self.latest) - a <= 0:
                e[:] = [0, 0, 0]
        for e in self.rc:
            if e[0] and sdist(e[1], r) < -W:
                e[0] = 0
        for e in self.fl:
            if e[0] and sdist(e[2], r) < -W:
                e[:] = [0, 0, 0]
        self.latest = r & M32

    def tick(self, r):
        if sdist(r, self.latest) > 0:
            self.advance(r)
        return 0

    def record(self, buf):
        if buf is None or len(buf) < LEN:
            return E_ARG
        r = int.from_bytes(buf[8:12], "little")
        sid = int.from_bytes(buf[4:8], "little")
        mk = mf = WM
        ahead = False
        if self.eneg & X_ONEWIN:
            if sdist(r, self.latest) > 0:
                self.advance(r)
        elif sdist(r, self.latest) > 0:
            ahead = True
            for i in range(WM):
                if self.mw[i][0] and self.mw[i][1] == sid:
                    mk = i
                    break
                if not self.mw[i][0] and mf == WM:
                    mf = i
            if mk == WM and mf == WM:
                self.n_full += 1
                return E_FULL
        ret = 0
        k, fk, fid, floor_it = RC_N, WM, 0, False
        if not (self.eneg & X_NOREPLAY):
            for i in range(RC_N):
                if not self.rc[i][0]:
                    k = i
                    break
            if k == RC_N:
                best = 0
                for i in range(RC_N):
                    di = sdist(self.rc[i][1], self.latest)
                    if k == RC_N or di < best:
                        k, best = i, di
                if best >= -W:
                    if not (self.eneg & X_SHFLOOR):
                        keyid = lambda e: int.from_bytes(e[2][4:8], "little")
                        maxc = vid = own = 0
                        for i in range(RC_N):
                            ii = keyid(self.rc[i])
                            ci = sum(1 for j in range(RC_N) if keyid(self.rc[j]) == ii)
                            if ii == sid:
                                own = ci
                            if ci > maxc:
                                maxc, vid = ci, ii
                        if own == maxc:
                            vid = sid
                        k = RC_N
                        for i in range(RC_N):
                            if keyid(self.rc[i]) != vid:
                                continue
                            di = sdist(self.rc[i][1], self.latest)
                            if k == RC_N or di < best:
                                k, best = i, di
                    floor_it = True
                    fid = int.from_bytes(self.rc[k][2][4:8], "little")
                    for i in range(WM):
                        if self.fl[i][0] and self.fl[i][1] == fid:
                            fk = i
                            break
                    if fk == WM:
                        for i in range(WM):
                            if not self.fl[i][0]:
                                fk = i
                                break
                    if fk == WM:
                        self.n_full += 1
                        return E_FULL
                ret = 1
        if ahead:
            if mk < WM:
                self.mw[mk][2] = later(self.mw[mk][2], r)
            else:
                self.mw[mf] = [1, sid, r]
        if self.eneg & X_NOREPLAY:
            return 0
        if ret == 1:
            if floor_it:
                if self.fl[fk][0] and self.fl[fk][1] == fid:
                    self.fl[fk][2] = later(self.fl[fk][2], self.rc[k][1])
                else:
                    self.fl[fk] = [1, fid, self.rc[k][1]]
            self.n_evict += 1
        self.rc[k] = [1, r, bytes(buf[:SIGNED])]
        return ret

    def apply(self, m, slot):
        if slot < 0 or slot >= 32 or m["seg"] >= len(self.tab) or m["dir"] not in (1, -1):
            return E_ARG
        t = self.tab[m["seg"]]
        b = 1 << slot
        ds = sdist(m["seg_round"], t[2])
        if ds > 0 and self.inwin(ds):
            t[2] = m["seg_round"]
        if m["kind"] == REL:
            if not ((t[0] | t[1]) & b):
                return 0 if (self.eneg & X_RELNH) else E_NOTHELD
            t[0] &= ~b & M32
            t[1] &= ~b & M32
            if not t[0] and not t[1]:
                t[2] = (t[2] + 1) & M32
            return 0
        opp = t[1] if m["dir"] > 0 else t[0]
        if (opp & ~b & M32) and not (self.neg & N_BIDIR):
            return E_DIRCONF
        if m["dir"] > 0:
            t[0] |= b
        else:
            t[1] |= b
        return 0

    def step_msg(self, buf):
        """the whole pipeline of the adapter: check, record, apply. returns (check, slot, record, apply)"""
        rc, slot, m = self.check(buf)
        rr = ae = NOT_RUN
        if rc == 0:
            rr = self.record(buf)
            if rr >= 0:
                ae = self.apply(m, slot)
        return rc, slot, rr, ae

    def canon(self):
        parts = ["%d %d %d MW" % (self.latest, self.n_evict, self.n_full)]
        parts += ["%d:%d" % (e[1], e[2]) if e[0] else "-" for e in self.mw]
        parts.append("FL")
        parts += ["%d:%d" % (e[1], e[2]) if e[0] else "-" for e in self.fl]
        parts.append("RC")
        parts += ["%d:%016x" % (e[1], fnv(e[2])) if e[0] else "-" for e in self.rc]
        parts.append("TAB")
        parts += ["%d:%d:%d" % tuple(t) for t in self.tab]
        return " ".join(parts)
