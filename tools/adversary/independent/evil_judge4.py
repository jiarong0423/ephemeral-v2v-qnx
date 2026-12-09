# Judge4: reservation-entry gate, implemented from SPEC_POISONED.md only. Python 3 stdlib only, deterministic.
#
# SPEC CONFLICTS (rules text wins, as instructed):
#  C1. Interface lists -10 (segment round outside window); Rules say outside the window the message is STILL ACCEPTED and the table
#      round is set to the message's segment round. Chosen: -10 is never returned; outside window -> table round := segment round.
#  C2. Interface lists -15 (release by non-holder); Rules say "a release is always accepted and simply clears the sender's bit if set"
#      and "a release by anyone". Chosen: release always gives ae=0, -15 is never returned.
#
# SPEC GAPS (choices made where the text is open):
#  G1. slot is -1 for every failure before the certificate stage (-1..-9,-17); it is set (lowest matching slot) once the lookup ran (-12, 0).
#  G2. With neg & 0x400000 (FWD): the hops check (-3) and the member check (-8) are skipped; everything else unchanged.
#  G3. Members: only the first 3 entries are read; certs: only the first 32.
#  G4. Reference round of a sender = ring-later of receiver clock and mw[sender]; accepted iff -W <= (r-ref) <= F and (r-latest) <= F.
#  G5. Replay cache lookup matches the whole 32 signed bytes (sender ID is inside) and does not depend on the window (entries stay until evicted).
#  G6. Floor check: refused (-17) if the sender has a floor and (r - floor) as signed ring number <= 0.
#  G7. mw record: entry inserted/raised only if r is ahead of the receiver clock (and ahead of the sender's current entry); no entry otherwise.
#      A new ahead-sender with 9 mw entries in use -> -18, n_full += 1, nothing else changes.
#  G8. tick(r) prunes mw entries that are no longer ahead of the new clock; does not touch rc or fl (floors are never removed).
#  G9. Cache eviction when full (64): one entry only. "Outside the window" = (latest - round) as signed > S2E_W; among several the oldest
#      (smallest ring distance to latest, then smallest key) goes. Otherwise the sender with most entries pays (inserting sender wins ties;
#      among other tied senders the lowest sender id); its oldest entry (same ordering) is dropped; floor[sender] := that round (ring-later
#      of old floor and dropped round). Floor table full and sender has no floor -> -18, n_full += 1, state otherwise unchanged
#      (checked before dropping anything). n_evict counts both kinds of drops.
#  G10. The new message is inserted even if its own round is at/below the floor just created.
#  G11. Record is atomic: a -18 changes nothing except n_full (counted once).
#  G12. Table: default entry (pos=0, neg=0, round=0). Request: if not BIDIR and the opposite-direction holder set is nonempty -> -14
#       (even if the sender itself is in it); else sender bit added to its direction set. Release: sender's bit cleared from BOTH sets.
#  G13. Segment round window for the table: inside iff -W <= (s - t) <= F (t = table round). Inside and newer -> t := s; inside and
#       equal/older -> unchanged; outside (either side) -> t := s. Round is updated only when the table decision succeeded (not on -14).
#  G14. ae -16 only if segment >= n_tab (cannot happen with n_tab >= n_seg). set_seg out of range indices are ignored.
#  G15. Replay-cache sender of an entry = u32 at key[4:8]; round = u32 at key[8:12]. state()["rc"] is sorted by (round, bytes).
#  G16. Magic/version compared as given: magic 0x524E, version 1. Direction is the signed byte (+1 / -1 only).
#  G17. Receiver itself as hand-shake member is allowed; its own ID as sender is still -7 (checked first).
import struct

S2E_LEN = 96
S2E_MAGIC = 0x524E
S2E_VERSION = 1
S2E_W = 2
S2E_F = 7
S2E_RC_N = 64
S2E_WM = 9
S2E_N_FWD = 0x400000
S2E_N_BIDIR = 0x100000
_M32 = 0xFFFFFFFF
_HALF = 0x80000000
_UNPACK = struct.Struct('<HBBIIIbBHI8s').unpack_from  # 32 signed bytes


def _sd(a, b):
    d = (a - b) & _M32
    return d - 0x100000000 if d >= _HALF else d


class Judge4(object):
    def __init__(self, self_id, members, certs, n_seg, neg, round0, n_tab):
        self.self_id = self_id & _M32
        self.members = frozenset(int(m) & _M32 for m in list(members)[:3])
        self.n_seg = n_seg
        self.n_tab = n_tab
        self.fwd = bool(neg & S2E_N_FWD)
        self.bidir = bool(neg & S2E_N_BIDIR)
        self.cert_by_id = {}
        for slot, (cid, dig) in enumerate(list(certs)[:32]):
            cid &= _M32
            if cid not in self.cert_by_id:
                self.cert_by_id[cid] = (slot, bytes(dig)[:8])
        self.latest = round0 & _M32
        self.n_evict = 0
        self.n_full = 0
        self.mw = {}      # sender -> newest round
        self.fl = {}      # sender -> floor
        self.rc = {}      # key(bytes32) -> (round, sender)
        self.rc_cnt = {}  # sender -> entries in cache
        self.tab_pos = [0] * n_tab
        self.tab_neg = [0] * n_tab
        self.tab_rnd = [0] * n_tab

    def set_seg(self, i, rnd, pos, neg_bits):
        if 0 <= i < self.n_tab:
            self.tab_rnd[i] = rnd & _M32
            self.tab_pos[i] = pos & _M32
            self.tab_neg[i] = neg_bits & _M32

    def tick(self, r):
        r &= _M32
        if _sd(r, self.latest) > 0:
            self.latest = r
            lt = r
            mw = self.mw
            if mw:
                for s in [s for s, v in mw.items() if _sd(v, lt) <= 0]:
                    del mw[s]

    # ---- check -------------------------------------------------------
    def msg(self, buf):
        if buf is None or len(buf) != S2E_LEN:
            return (-1, -1, -99, -99)
        (magic, ver, hops, sender, rnd, _ph, dirn, kind, seg, srnd, dig) = _UNPACK(buf, 0)
        if magic != S2E_MAGIC or ver != S2E_VERSION:
            return (-2, -1, -99, -99)
        fwd = self.fwd
        if hops != 0 and not fwd:
            return (-3, -1, -99, -99)
        if dirn != 1 and dirn != -1:
            return (-4, -1, -99, -99)
        if kind != 1 and kind != 2:
            return (-5, -1, -99, -99)
        if seg >= self.n_seg:
            return (-6, -1, -99, -99)
        if sender == self.self_id:
            return (-7, -1, -99, -99)
        if not fwd and sender not in self.members:
            return (-8, -1, -99, -99)
        latest = self.latest
        ref = latest
        mv = self.mw.get(sender)
        if mv is not None and _sd(mv, latest) > 0:
            ref = mv
        d = _sd(rnd, ref)
        if d < -S2E_W or d > S2E_F or _sd(rnd, latest) > S2E_F:
            return (-9, -1, -99, -99)
        key = bytes(buf[:32])
        if key in self.rc:
            return (-17, -1, -99, -99)
        fv = self.fl.get(sender)
        if fv is not None and _sd(rnd, fv) <= 0:
            return (-17, -1, -99, -99)
        # segment round: never refuses (rules text), handled in apply
        ce = self.cert_by_id.get(sender)
        if ce is None:
            return (-11, -1, -99, -99)
        slot = ce[0]
        if ce[1] != dig:
            return (-12, slot, -99, -99)
        # ---- record ----
        rr = self._record(key, sender, rnd)
        if rr != 0:
            return (0, slot, rr, -99)
        return (0, slot, 0, self._apply(slot, seg, dirn, kind, srnd))

    def _oldest(self, pred_sender):
        latest = self.latest
        best = None
        bk = None
        for k, (r, s) in self.rc.items():
            if pred_sender is not None and s != pred_sender:
                continue
            v = (_sd(r, latest), k)
            if best is None or v < best:
                best = v
                bk = k
        return bk

    def _record(self, key, sender, rnd):
        latest = self.latest
        mw = self.mw
        # plan mw update
        mw_set = False
        if _sd(rnd, latest) > 0:
            cur = mw.get(sender)
            if cur is None:
                if len(mw) >= S2E_WM:
                    self.n_full += 1
                    return -18
                mw_set = True
            elif _sd(rnd, cur) > 0:
                mw_set = True
        # plan cache eviction
        drop_key = None
        new_floor = None  # (sender, round)
        rc = self.rc
        if len(rc) >= S2E_RC_N:
            out = None
            outv = None
            for k, (r, s) in rc.items():
                if _sd(latest, r) > S2E_W:
                    v = (_sd(r, latest), k)
                    if outv is None or v < outv:
                        outv = v
                        out = k
            if out is not None:
                drop_key = out
            else:
                cnt = self.rc_cnt
                c0 = cnt.get(sender, 0)
                mx = max(cnt.values())
                if c0 >= mx:
                    payer = sender
                else:
                    payer = min(s for s, c in cnt.items() if c == mx)
                dk = self._oldest(payer)
                if payer not in self.fl and len(self.fl) >= S2E_WM:
                    self.n_full += 1
                    return -18
                drop_key = dk
                new_floor = (payer, rc[dk][0])
        # commit
        if drop_key is not None:
            _r, s = rc.pop(drop_key)
            c = self.rc_cnt[s] - 1
            if c:
                self.rc_cnt[s] = c
            else:
                del self.rc_cnt[s]
            self.n_evict += 1
        if new_floor is not None:
            p, fr = new_floor
            old = self.fl.get(p)
            if old is None or _sd(fr, old) > 0:
                self.fl[p] = fr
        if mw_set:
            mw[sender] = rnd
        rc[key] = (rnd, sender)
        self.rc_cnt[sender] = self.rc_cnt.get(sender, 0) + 1
        return 0

    def _apply(self, slot, seg, dirn, kind, srnd):
        if seg >= self.n_tab or slot >= 32 or slot < 0:
            return -16
        bit = 1 << slot
        pos = self.tab_pos
        neg = self.tab_neg
        if kind == 2:
            pos[seg] &= ~bit & _M32
            neg[seg] &= ~bit & _M32
        else:
            if not self.bidir:
                opp = neg[seg] if dirn == 1 else pos[seg]
                if opp:
                    return -14
            if dirn == 1:
                pos[seg] |= bit
            else:
                neg[seg] |= bit
        d = _sd(srnd, self.tab_rnd[seg])
        if not (-S2E_W <= d <= 0):
            self.tab_rnd[seg] = srnd
        return 0

    def state(self):
        return {
            "latest": self.latest,
            "n_evict": self.n_evict,
            "n_full": self.n_full,
            "mw": dict(self.mw),
            "fl": dict(self.fl),
            "rc": sorted((r, k) for k, (r, s) in self.rc.items()),
            "tab": [(self.tab_pos[i], self.tab_neg[i], self.tab_rnd[i]) for i in range(self.n_tab)],
        }
