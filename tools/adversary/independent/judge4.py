# SPEC GAPS (lines marked CLARIFIED were fixed by later public comments; one line per gap: what was unclear -> what I chose)
# - Relay switch (0x400000): text says "relayed copies and non-members accepted" -> with it set, the hops check (-3) and the member check (-8) are skipped; the own-ID check (-7) still applies.
# - Slot: -1 whenever rc != 0 (CLARIFIED, was: found slot on -12).
# - Sender reference round -> later of receiver clock and the sender's mw entry, only if that entry is ahead (signed ring) of the clock; round refused if lag > W or lead > F relative to the reference, or lead > F relative to the clock.
# - Sender floor test -> refuse (-17) when signed(round - floor) <= 0 ("at or below").
# - CLARIFIED: cache is a 64-slot array; new entry -> lowest free slot; slots never compacted; state()['rc'] sorted (round, bytes).
# - CLARIFIED: cache is eager: only tick purges (entries and floors with signed(round - r) < -W removed, no n_evict); accepting a message never purges. Key match is by signed bytes alone.
# - CLARIFIED: full cache, oldest = furthest behind clock (lowest slot on ties); if outside the window it is replaced, no floor, n_evict +1, success.
# - CLARIFIED: full cache, all in window -> payer = sender with most entries (counts exclude new msg); inserting sender if its count equals max, else first tied sender scanning slots 0..63; its oldest entry (lowest slot on ties) is dropped, n_evict +1.
# - New floor of the payer = the dropped round; if the payer already has a floor entry, the later of old floor and dropped round (ring). If the floor table is full and the payer has no entry -> -18, n_full += 1, nothing dropped, nothing changed.
# - Recording is atomic: CLARIFIED sender-table refusal (-18) is decided before the cache step; then floor check; on -18 nothing changes except n_full (+1 once).
# - mw entries: created/advanced only when the accepted round is ahead of the receiver clock (and ahead of the entry); tick deletes entries no longer ahead of the new clock. CLARIFIED: floors expire on tick when older than r - W.
# - tick(r): latest moves only when r is ahead of latest on the ring; then mw entries not ahead of the new latest are removed.
# - Apply, one-direction rule: CLARIFIED: refused (-14) only if opposite-direction holders, ignoring the sender's own bit, are non-empty and BIDIR clear.
# - Apply, release: CLARIFIED: holder of either direction, clears the bit in both sets, direction unused; non-holder -> -15; if both sets then empty, table round += 1.
# - Apply, table round: CLARIFIED: moved to the segment round first (0 < d <= F), before the decision, even if it then refuses; holders stay.
# - Apply -16: slot outside 0..31 or segment >= table size (cannot arise from valid messages).
# - Unset table entries default to (pos=0, neg=0, round=0); set_seg values are masked to 32 bits; set_seg out of range is ignored.
# - Members: only the first 3 entries are read; certs: only the first 32; two certs with the same id -> lowest slot.
# - Hops/dir/kind: dir byte 1 -> +1, 255 -> -1, else -4; kind 1 -> request, 2 -> release, else -5.
# - Constructor round0 and all rounds are taken modulo 2^32; the state "rc" list is sorted by (round, bytes) as plain integers/bytes order.

import struct

_M = 0xFFFFFFFF
_H = 0x80000000
S2E_W = 2
S2E_F = 7
S2E_RC_N = 64
S2E_WM = 9
N_FWD = 0x400000
N_BIDIR = 0x100000
_UNP = struct.Struct('<HBBIIIbBHI8s').unpack_from


def _sd(a, b):
    d = (a - b) & _M
    return d - 0x100000000 if d >= _H else d


class Judge4:
    def __init__(self, self_id, members, certs, n_seg, neg, round0, n_tab):
        self.self_id = self_id & _M
        self.members = frozenset(int(m) & _M for m in list(members)[:3])
        self.cert_slot = {}
        self.cert_dig = []
        for i, (cid, dig) in enumerate(list(certs)[:32]):
            cid &= _M
            self.cert_dig.append(bytes(dig)[:8])
            if cid not in self.cert_slot:
                self.cert_slot[cid] = i
        self.n_seg = n_seg
        self.n_tab = n_tab
        self.fwd = bool(neg & N_FWD)
        self.bidir = bool(neg & N_BIDIR)
        self.latest = round0 & _M
        self.n_evict = 0
        self.n_full = 0
        self.mw = {}      # sender -> newest accepted round (ahead of clock)
        self.fl = {}      # sender -> floor
        self.slots = [None] * S2E_RC_N   # CLARIFIED: 64-slot array of (round, key) or None
        self.rc = {}      # key(bytes32) -> slot index (lookup index)
        self.cnt = {}     # sender -> entries in rc
        self.tab = [[0, 0, 0] for _ in range(n_tab)]

    def set_seg(self, i, rnd, pos, neg_bits):
        if 0 <= i < self.n_tab:
            self.tab[i] = [pos & _M, neg_bits & _M, rnd & _M]

    def tick(self, r):
        r &= _M
        if _sd(r, self.latest) > 0:
            self.latest = r
            # CLARIFIED: eager expiry on tick: cache entries and floors older than r - W are removed (no n_evict, no floor)
            slots = self.slots
            for i, e in enumerate(slots):
                if e is not None and _sd(e[0], r) < -S2E_W:
                    ek = e[1]
                    es = cnt_sender(ek)
                    slots[i] = None
                    del self.rc[ek]
                    c = self.cnt[es] - 1
                    if c:
                        self.cnt[es] = c
                    else:
                        del self.cnt[es]
            fl = self.fl
            if fl:
                for k in [k for k, v in fl.items() if _sd(v, r) < -S2E_W]:
                    del fl[k]
            mw = self.mw
            if mw:
                for k in [k for k, v in mw.items() if _sd(v, r) <= 0]:
                    del mw[k]

    def msg(self, buf):
        if buf is None or len(buf) != 96:
            return (-1, -1, -99, -99)
        buf = bytes(buf)
        magic, ver, hops, sender, rnd, _plan, d, kind, seg, srnd, dig = _UNP(buf)
        if magic != 0x524E or ver != 1:
            return (-2, -1, -99, -99)
        fwd = self.fwd
        if hops != 0 and not fwd:
            return (-3, -1, -99, -99)
        if d != 1 and d != -1:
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
        m = self.mw.get(sender)
        if m is not None and _sd(m, latest) > 0:
            ref = m
        dr = _sd(rnd, ref)
        if dr < -S2E_W or dr > S2E_F or _sd(rnd, latest) > S2E_F:
            return (-9, -1, -99, -99)
        key = buf[:32]
        if key in self.rc:
            return (-17, -1, -99, -99)
        f = self.fl.get(sender)
        if f is not None and _sd(rnd, f) <= 0:
            return (-17, -1, -99, -99)
        row = self.tab[seg]
        ds = _sd(srnd, row[2])
        if ds < -S2E_W or ds > S2E_F:
            return (-10, -1, -99, -99)
        slot = self.cert_slot.get(sender)
        if slot is None:
            return (-11, -1, -99, -99)
        if self.cert_dig[slot] != dig:
            return (-12, -1, -99, -99)   # CLARIFIED: slot -1 whenever rc != 0
        rr = self._record(sender, rnd, key, latest, m)
        if rr != 0:
            return (0, slot, rr, -99)
        return (0, slot, 0, self._apply(seg, slot, d, kind, srnd, ds, row))

    def _record(self, sender, rnd, key, latest, m):
        # CLARIFIED: sender-table refusal decided BEFORE the cache step
        new_mw = None
        if m is not None and _sd(m, latest) > 0:
            if _sd(rnd, m) > 0:
                new_mw = rnd
        elif _sd(rnd, latest) > 0:
            if len(self.mw) >= S2E_WM:
                self.n_full += 1
                return -18
            new_mw = rnd
        slots = self.slots
        rc = self.rc
        cnt = self.cnt
        drop = None       # slot to free / replace
        new_floor = None
        if len(rc) >= S2E_RC_N:
            # CLARIFIED: oldest = furthest behind clock, lowest slot on ties
            best = None
            for i, e in enumerate(slots):
                x = _sd(e[0], latest)
                if best is None or x < best:
                    best = x
                    drop = i
            if best >= -S2E_W:
                # all entries inside the window: a sender pays
                counts = {}
                for e in slots:
                    es = cnt_sender(e[1])
                    counts[es] = counts.get(es, 0) + 1
                mx = max(counts.values())
                if counts.get(sender, 0) == mx:
                    payer = sender
                else:
                    payer = None
                    for e in slots:          # first found scanning slots 0..63
                        es = cnt_sender(e[1])
                        if counts[es] == mx:
                            payer = es
                            break
                best = None
                for i, e in enumerate(slots):
                    if cnt_sender(e[1]) == payer:
                        x = _sd(e[0], latest)
                        if best is None or x < best:
                            best = x
                            drop = i
                dr = slots[drop][0]
                of = self.fl.get(payer)
                if of is None:
                    if len(self.fl) >= S2E_WM:
                        self.n_full += 1
                        return -18
                    new_floor = (payer, dr)
                else:
                    new_floor = (payer, dr if _sd(dr, of) > 0 else of)
        # commit
        if new_mw is not None:
            self.mw[sender] = new_mw
        if drop is not None:
            ek = slots[drop][1]
            es = cnt_sender(ek)
            slots[drop] = None
            del rc[ek]
            c = cnt[es] - 1
            if c:
                cnt[es] = c
            else:
                del cnt[es]
            self.n_evict += 1
        if new_floor is not None:
            self.fl[new_floor[0]] = new_floor[1]
        # CLARIFIED: lowest-numbered free slot
        free = slots.index(None)
        slots[free] = (rnd, key)
        rc[key] = free
        cnt[sender] = cnt.get(sender, 0) + 1
        return 0

    def _apply(self, seg, slot, d, kind, srnd, ds, row):
        if slot < 0 or slot > 31 or seg < 0 or seg >= self.n_tab:
            return -16
        bit = 1 << slot
        di = 0 if d == 1 else 1      # row[0] = going +, row[1] = going -
        if 0 < ds <= S2E_F:
            row[2] = srnd            # CLARIFIED: round moves first, even if the decision refuses
        if kind == 1:
            if not self.bidir and (row[1 - di] & ~bit) != 0:   # CLARIFIED: sender's own bit ignored
                return -14
            row[di] |= bit
        else:
            if not ((row[0] | row[1]) & bit):                  # CLARIFIED: holder of either direction
                return -15
            row[0] &= ~bit                                     # CLARIFIED: clear both sets
            row[1] &= ~bit
            if row[0] == 0 and row[1] == 0:
                row[2] = (row[2] + 1) & _M                     # CLARIFIED: nobody holds -> round + 1
        return 0

    def state(self):
        return {
            "latest": self.latest,
            "n_evict": self.n_evict,
            "n_full": self.n_full,
            "mw": dict(self.mw),
            "fl": dict(self.fl),
            "rc": sorted(e for e in self.slots if e is not None),
            "tab": [(r[0], r[1], r[2]) for r in self.tab],
        }


def cnt_sender(key):
    return int.from_bytes(key[4:8], 'little')
