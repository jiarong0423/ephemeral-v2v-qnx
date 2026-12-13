#!/usr/bin/env python3
"""r8_verify.py - round 8: judge RATE rows (random fault instants from a recorded seed) and COVERAGE rows (fixed grids).

  r8_verify.py selftest [--inc PATH]     host rehearsal: C plan == Python plan, scanners, refusals, synthetic runs
  r8_verify.py design                    sample size / power table of the pre-registered plan
  r8_verify.py plan --seed S --row R --k K
  r8_verify.py verify RUNS --boots N --rows row:trials_per_boot ... [--nopol] [--weights before=W,inside=W]

A probability bound is printed ONLY for a RATE row and ONLY together with its sampling declaration; bound() raises for a
COVERAGE row. Rows are never pooled. Exclusions use pre-onset facts only; a trial that cannot be judged for a post-onset
reason counts as an event. Simulation values, QEMU TCG; nothing here is a field rate or a certification.
Exit: 0 PASS, 1 FAIL, 2 INCONCLUSIVE.
"""
import argparse
import contextlib
import io
import json
import math
import re
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import brake_verify as bv  # noqa: E402

M64 = (1 << 64) - 1
NONE, RATE_KILL, RATE_FLAP, COV_RETREAT, COV_RACE, RATE_HANG = 0, 1, 2, 3, 4, 5
KILL_LO, KILL_HI = 900000, 6900000
HANG_LO, HANG_HI = 900000, 6100000
FLAP_LO, FLAP_HI = 900000, 3500000
D_LO, D_HI = 50000, 1050000
RET_N, RET_D_MS = 12, (700, 1000, 1300, 1500)
RACE_N, RACE_NOM = 24, 4000000
KILL_MS, SAFE_MS, TRAVEL_MM = 100, 850, 81.0          # unchanged thresholds (J24_DEATH_BRAKE_MS, deadline, kill travel)
HANG_MIN_MS, HANG_MAX_MS, HANG_TRAVEL_MM = 300, 600, 243.0   # unchanged gate_hang thresholds (brake_verify.py)
EXCL_MAX, BEFORE_MIN, INSIDE_MIN, CHI2_MAX = 0.05, 0.125, 0.625, 27.88   # guards, fixed 2026-12-13
LATE2_MAX_US, RACE_LATE_US, RACE_DRIFT_US = 20000, 300, 300
PROFILE = ("declared TEST PROFILE on QEMU TCG (not field usage); i.i.d. per trial from the boot seed, replay by (seed, row, k); "
           "outcomes assumed independent across trials, see CLUSTER lines")
DESIGN = {
    "r8_kill": dict(kind=RATE_KILL, type="rate", load=False,
                    decl="kill instant ~ Uniform[T0+0.900 s, T0+6.900 s), 1 us resolution, 600 control ticks so the loop phase is uniform; " + PROFILE),
    "r8_load_kill": dict(kind=RATE_KILL, type="rate", load=True,
                         decl="as r8_kill under the F9 load; " + PROFILE),
    "r8_hang": dict(kind=RATE_HANG, type="rate", load=False,
                    decl="hang instant ~ Uniform[T0+0.900 s, T0+6.100 s), 1 us resolution, 520 control ticks so the loop phase is uniform; " + PROFILE),
    "r8_flap": dict(kind=RATE_FLAP, type="rate", load=False,
                    decl="kill1 ~ Uniform[T0+0.900 s, T0+3.500 s); gate 2 at +300 ms; kill2 = harness-observed RESUME + Uniform[50 ms, 1050 ms); " + PROFILE),
    "r8_flap_retreat": dict(kind=COV_RETREAT, type="coverage", load=False, decl="12 fixed conditions"),
    "r8_race": dict(kind=COV_RACE, type="coverage", load=False, decl="24 fixed offsets around the actuation tick"),
}
RKEYS = ("seed", "kind", "cond", "plan_us", "d2_us", "act_us", "late_us", "trig_ms", "late2_us", "lock", "kin_age_ms", "cal_us",
         "drift_us", "tick_us")
PROCR = re.compile(r"\[PROCR\]\s+(\S+)\s+trial\s+(\d+)\s+(.*\S)")
SEEDL = re.compile(r"\[R8\] boot_seed=(0x[0-9a-fA-F]+)")
INFB = re.compile(r"in_fallback_at_onset\s+(\d+)")
HOW = re.compile(r"\bdeath\s+(\S+)\s+death_ms\s+(-?\d+)")


class CoverageRowError(RuntimeError):
    pass


# ---------- plan (mirror of j24r_sched.inc.c) ----------
def mix(z):
    z = (z + 0x9E3779B97F4A7C15) & M64
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & M64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & M64
    return z ^ (z >> 31)


def row_id(s):
    h = 2166136261
    for c in s.encode():
        h = ((h ^ c) * 16777619) & 0xFFFFFFFF
    return h


def u64(seed, row, k, stream):
    z = mix(seed & M64)
    z = mix(z ^ row_id(row))
    return mix(z ^ ((k << 32) | stream))


def uniform(seed, row, k, stream, lo, hi):
    return lo + ((u64(seed, row, k, stream) * (hi - lo)) >> 64)


def plan(seed, row, k):
    kind = DESIGN[row]["kind"] if row in DESIGN else NONE
    p = dict(kind=kind, cond=-1, off=0, d2=0)
    if kind == RATE_KILL:
        p["off"] = uniform(seed, row, k, 1, KILL_LO, KILL_HI)
    elif kind == RATE_HANG:
        p["off"] = uniform(seed, row, k, 1, HANG_LO, HANG_HI)
    elif kind == RATE_FLAP:
        p["off"] = uniform(seed, row, k, 1, FLAP_LO, FLAP_HI)
        p["d2"] = uniform(seed, row, k, 2, D_LO, D_HI)
    elif kind == COV_RETREAT:
        p["cond"] = k % RET_N
        p["off"] = (2350 + 150 * (p["cond"] // 4)) * 1000
        p["d2"] = RET_D_MS[p["cond"] % 4] * 1000
    elif kind == RATE_HANG:
        P.update(reason="permit_expired", brake=460, safe=540, how="none")
        X.update(hang_ack=1, gate_alive=1, death_ms=-1, dw_dead=0, dw_conf=0, dw_pulses=0)
        Y.update(dead_n=0)
    elif kind == COV_RACE:
        p["cond"] = k % RACE_N
        p["off"] = RACE_NOM
        p["d2"] = -1000 + 125 * p["cond"]
    return p


# ---------- the only place a probability bound is formatted ----------
def bound(row, events, n, what="exact binomial", alpha=0.05):
    d = DESIGN.get(row)
    if d is None or d["type"] != "rate":
        raise CoverageRowError(f"{row} is a COVERAGE row (fixed grid): a probability bound is refused")
    return (f"one-sided {100 * (1 - alpha):.2f}% upper bound {bv.ub_exact(events, n, alpha):.2f}% ({what}, {events} events / {n}) "
            f"[SAMPLING: {d['decl']}]")


# ---------- reading ----------
def toks(s):
    t = s.split()
    if len(t) % 2:
        return None
    out = {}
    for k, v in zip(t[0::2], t[1::2]):
        try:
            out[k] = int(v, 0)
        except ValueError:
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def read_boot(bdir, bno, rows, nopol, problems):
    out = {r: [] for r in rows}
    serial = bdir / "serial.log"
    if not serial.is_file():
        problems.append(f"{bdir.name}: serial.log missing")
        return 0, out
    text = serial.read_text(encoding="utf-8", errors="replace")
    if text.count("=== V2V MINI START ===") != 1 or "=== V2V MINI END ===" not in text:
        problems.append(f"{bdir.name}: boot did not run exactly once from START to END")
    if not nopol and not ("mode secpol=secure" in text and "J23B-SECPOL-FILE present" in text):
        problems.append(f"{bdir.name}: security policy not shown active in serial.log")
    seeds = set(SEEDL.findall(text))
    seed = int(seeds.pop(), 16) if len(seeds) == 1 else 0
    if not seed:
        problems.append(f"{bdir.name}: no single nonzero '[R8] boot_seed=' line")
    tabs = {"P": {}, "X": {}, "Y": {}, "F": {}, "R": {}}
    for line in text.splitlines():
        m = bv.PROC.search(line)
        if m and m[1] in rows:
            key = (m[1], int(m[2]))
            pos, fb, hw = bv.POS.search(line), INFB.search(line), HOW.search(line)
            if key in tabs["P"]:
                problems.append(f"{bdir.name}: duplicate [PROC] {key}")
            tabs["P"][key] = dict(wo_act=int(m[5]), wo_oracle=int(m[6]), reason=m[9], brake=int(m[10]), safe=int(m[12]),
                                  pos=tuple(int(x) for x in pos.groups()) if pos else None,
                                  infb=int(fb[1]) if fb else -1, how=hw[1] if hw else "?")
            continue
        for tag, rx in (("X", bv.PROCX), ("Y", bv.PROCY), ("F", bv.PROCF), ("R", PROCR)):
            m = rx.search(line)
            if not m or m[1] not in rows:
                continue
            key, kv = (m[1], int(m[2])), toks(m[3])
            if kv is None:
                problems.append(f"{bdir.name}: unparsed [PROC{tag}] {key}")
            elif key in tabs[tag]:
                problems.append(f"{bdir.name}: duplicate [PROC{tag}] {key}")
            else:
                tabs[tag][key] = kv
            break
    tsv, checked = bdir / "trials.tsv", 0
    if tsv.is_file():
        for line in tsv.read_text(encoding="utf-8").splitlines()[1:]:
            f = line.split("\t")
            if len(f) == 5 and f[0] in rows and (f[0], int(f[1])) in tabs["P"]:
                p = tabs["P"][(f[0], int(f[1]))]
                checked += 1
                if (f[2], int(f[3]), int(f[4])) != (p["reason"], p["brake"], p["safe"]):
                    problems.append(f"{bdir.name}: trials.tsv and serial.log differ for {f[0]} {f[1]}")
    print(f"NOTE {bdir.name}: seed {seed:#018x}; trials.tsv cross-checked for {checked} r8 trials"
          f"{'' if checked else ' (none found: serial.log only)'}")
    for row, want in rows.items():
        need_f = DESIGN[row]["kind"] in (RATE_FLAP, COV_RETREAT)
        for t in range(want):
            key = (row, t)
            miss = [n for n in ("P", "X", "Y", "R") + (("F",) if need_f else ()) if key not in tabs[n]]
            if miss:
                problems.append(f"{bdir.name}: planned trial {row} {t} missing lines {miss}")
                continue
            rec = dict(tabs["P"][key])
            rec.update(tabs["X"][key])
            rec.update(tabs["Y"][key])
            rec.update({"r_" + k: v for k, v in tabs["R"][key].items()})
            if need_f:
                rec.update({"f_" + k: v for k, v in tabs["F"][key].items()})
            lack = ([k for k in bv.XKEYS + bv.MKEYS + bv.YKEYS if k not in rec] + [k for k in RKEYS if "r_" + k not in rec]
                    + ([k for k in bv.FKEYS if "f_" + k not in rec] if need_f else []))
            if lack or rec["infb"] < 0:
                problems.append(f"{bdir.name}: {row} {t} lacks fields {lack[:6]} (in_fallback_at_onset {rec['infb']})")
                continue
            rec.update(row=row, trial=t, boot=bno)
            out[row].append(rec)
        extra = sorted(k[1] for k in tabs["P"] if k[0] == row and k[1] >= want)
        if extra:
            problems.append(f"{bdir.name}: {row} has unplanned trials {extra[:5]}")
    return seed, out


# ---------- per-trial rules ----------
def tag(r):
    return f"boot{r['boot']} trial {r['trial']}: "


def wo_bad(r):
    return bool(r["wo_act"] or r["wo_oracle"] or r["pos"] is None or r["pos"][1] or r["pos"][2])


def kill_viol(r):
    """First gate kill, vehicle moving with a permit: violations of the unchanged thresholds."""
    v = []
    if not 0 <= r["death_ms"] <= KILL_MS:
        v.append(f"gate death seen after {r['death_ms']} ms")
    b, s = r["brake"], r["safe"]
    if r["fallback"] != 1 or b < 0:
        v.append(f"not braked (fallback {r['fallback']}, onset->brake {b}, exited {r['exited']})")
        return v
    if r["reason"] != "gate_dead":
        v.append(f"reason {r['reason']}")
    if b > KILL_MS:
        v.append(f"onset->brake {b} ms")
    if not 0 <= s <= SAFE_MS:
        v.append(f"onset->safe {s} ms")
    if r["have"] & 3 != 3:
        v.append("no FALLBACK / STOPPED position")
    else:
        travel = r["st_x"] - r["fb_x"] + bv.V * b / 1000.0
        if travel > TRAVEL_MM:
            v.append(f"travel {travel:.1f} mm")
    return v


def hang_viol(r):
    """Alive silent gate (test hook): 500 ms lease expiry must brake within unchanged gate_hang thresholds."""
    v = []
    if r["hang_rc"] != 0:
        v.append(f"hang not delivered (errno {r['hang_errno']})")
    if not r["hang_ack"]:
        v.append("gate did not log J24X-HANG")
    if not r["gate_alive"]:
        v.append("gate not alive at the end of the trial")
    if r["gate_after"] != 0:
        v.append(f"gate wrote {r['gate_after']} lines after hang")
    if r["death_ms"] >= 0:
        v.append(f"unexpected gate-death event ({r['death_ms']} ms)")
    b, s = r["brake"], r["safe"]
    if r["fallback"] != 1 or b < 0:
        v.append(f"not braked (fallback {r['fallback']}, onset->brake {b}, exited {r['exited']})")
        return v
    if r["reason"] != "permit_expired":
        v.append(f"reason {r['reason']}")
    if not HANG_MIN_MS <= b <= HANG_MAX_MS:
        v.append(f"onset->brake {b} ms")
    if not 0 <= s <= SAFE_MS:
        v.append(f"onset->safe {s} ms")
    if r["have"] & 3 != 3:
        v.append("no FALLBACK / STOPPED position")
    else:
        travel = r["st_x"] - r["fb_x"] + bv.V * b / 1000.0
        if travel > HANG_TRAVEL_MM:
            v.append(f"travel {travel:.1f} mm")
    return v


def flap_eval(r):
    v, u = kill_viol(r), []
    if r["resume_wo"] != 0:
        v.append(f"{r['resume_wo']} RESUME without an ISSUE of the second gate")
    if r["restart_rc"] != 0 or r["starts"] < 2:
        u.append("second gate not started")
    elif r["r_trig_ms"] < 0 or r["kill2"] == 0:
        u.append("no RESUME observed: second kill not delivered")
    elif r["kill2_rc"] != 0:
        u.append(f"second kill refused (errno {r['kill2_rc']})")
    else:
        if not 0 <= r["dead2_ms"] <= KILL_MS:
            v.append(f"second death seen after {r['dead2_ms']} ms")
        elif r["f_m2"] != "normal" or r["f_pv2"] != 1:
            u.append(f"state at the second death {r['f_m2']} / permit_valid {r['f_pv2']} (want normal / 1)")
        elif r["fb_n"] < 2 or r["fb2_reason"] != "gate_dead" or not 0 <= r["fb2_ms"] <= KILL_MS:
            v.append(f"second fallback {r['fb2_reason']} after {r['fb2_ms']} ms (fb_n {r['fb_n']})")
    return v, u


def chi2_phase(ph):
    cnt = [0] * 10
    for p in ph:
        cnt[p % 10] += 1
    e = len(ph) / 10.0
    return (sum((c - e) ** 2 / e for c in cnt) if e > 0 else float("nan")), cnt


def rate_row(row, rs, planned, boots, weights):
    d = DESIGN[row]
    is_flap = d["kind"] == RATE_FLAP
    is_hang = d["kind"] == RATE_HANG
    hard, guards, excl, pop = [], [], {}, []
    if len(rs) != planned:
        hard.append(f"found {len(rs)} of {planned} planned trials")
    for r in rs:
        if wo_bad(r):
            hard.append(tag(r) + f"entry without permit / oracle mismatch (wo {r['wo_act']}/{r['wo_oracle']}, pos {r['pos']})")
        if is_flap and r["resume_wo"] != 0:
            hard.append(tag(r) + f"{r['resume_wo']} RESUME without an ISSUE of the second gate")
        why = ("no_permit_at_onset" if r["held"] != 1 else "in_fallback_at_onset" if r["infb"] != 0
               else "not_moving_at_onset" if r["phase_ms"] < 0 else None)
        if why:
            excl[why] = excl.get(why, 0) + 1
        else:
            pop.append(r)
    for r in pop:
        if is_flap:
            r["V"], r["U"] = flap_eval(r)
            r["S"] = ("before" if r["f_x2"] < r["start_mm"] else "inside") if 0 <= r["dead2_ms"] and "f_x2" in r else None
        elif is_hang:
            r["V"], r["U"] = hang_viol(r), []
            r["S"] = ("before" if r["fb_x"] < r["start_mm"] else "inside") if r["have"] & 1 else None
        else:
            r["V"], r["U"] = kill_viol(r), []
            if r["gate_after"] != 0:
                r["V"].append(f"gate wrote {r['gate_after']} lines after its kill")
            r["S"] = ("before" if r["fb_x"] < r["start_mm"] else "inside") if r["have"] & 1 else None
    ev = [r for r in pop if r["V"] or r["U"]]
    n_v, n_u = sum(1 for r in ev if r["V"]), sum(1 for r in ev if r["U"] and not r["V"])
    lines = [f"  RATE {row} ALL n={len(pop)}: {bound(row, len(ev), len(pop))}"] if pop else []
    strata = {}
    for s in ("before", "inside"):
        unk = sum(1 for r in ev if r["S"] is None)   # an event without an observed state is charged to every stratum
        n_s = sum(1 for r in pop if r["S"] == s) + unk
        e_s = sum(1 for r in ev if r["S"] == s) + unk
        strata[s] = (e_s, n_s)
        if n_s:
            lines.append(f"  RATE {row} stratum {s} ({'state at kill 2' if is_flap else 'state at the kill'}, mode normal) n={n_s}: "
                         + bound(row, e_s, n_s, "exact binomial, conditional on the stratum"))
    if weights and not is_flap and all(strata[s][1] for s in weights):
        a_s = 0.05 / len(weights)
        tot = sum(w * bv.ub_exact(strata[s][0], strata[s][1], a_s) for s, w in weights.items())
        lines.append(f"  RATE {row} weighted with DECLARED weights {weights}: upper bound {tot:.2f}% (sum of w x per-stratum bounds, each at "
                     f"level {100 * (1 - a_s):.2f}%) [SAMPLING: {d['decl']}]")
    nb = [sum(1 for r in pop if r["boot"] == b) for b in range(1, boots + 1)]
    eb = [sum(1 for r in ev if r["boot"] == b) for b in range(1, boots + 1)]
    kb = sum(1 for e in eb if e)
    lines.append(f"  CLUSTER {row} events per boot {eb} of {nb}; boots with >=1 event {kb} of {boots}: P(a boot of this size shows an event) "
                 + bound(row, kb, boots, "boot level, boots as exchangeable replicates = ASSUMPTION"))
    if pop and not ev:
        m = len(pop) / boots
        for rho in (0.01, 0.05):
            neff = max(1, int(len(pop) / (1 + (m - 1) * rho)))
            lines.append(f"  CLUSTER {row} sensitivity, intra-boot correlation {rho}: effective n {neff}: "
                         + bound(row, 0, neff, f"zero events, design effect {1 + (m - 1) * rho:.2f}"))
    if pop:
        late = [r["r_late_us"] for r in pop]
        chi, cnt = chi2_phase([r["phase_ms"] for r in pop])
        lines.append(f"  DESIGN {row} realized: kill lateness us median {statistics.median(late):.0f} p99 {bv.pct(late, 0.99)} max {max(late)}; "
                     f"phase_ms mod 10 counts {cnt} chi2(9)={chi:.1f} (limit {CHI2_MAX}); offsets us {min(r['r_act_us'] for r in pop)}.."
                     f"{max(r['r_act_us'] for r in pop)}")
        if len(pop) >= 50 and chi >= CHI2_MAX:
            guards.append(f"realized loop phase not uniform (chi2 {chi:.1f}): the phase part of the declaration is not shown")
    n_ex = sum(excl.values())
    if n_ex > EXCL_MAX * planned:
        guards.append(f"{n_ex} pre-onset exclusions exceed {EXCL_MAX * 100:.0f}% of the planned trials")
    if not is_flap:
        if strata["before"][1] < BEFORE_MIN * planned:
            guards.append(f"stratum before has n={strata['before'][1]} < {BEFORE_MIN * planned:.0f}")
        if strata["inside"][1] < INSIDE_MIN * planned:
            guards.append(f"stratum inside has n={strata['inside'][1]} < {INSIDE_MIN * planned:.0f}")
    flags = hard + [tag(r) + "VIOLATION " + "; ".join(r["V"]) for r in ev if r["V"]] + \
        [tag(r) + "UNJUDGED (counted as an event) " + "; ".join(r["U"]) for r in ev if r["U"]] + ["GUARD " + g for g in guards]
    st = "FAIL" if hard or n_v else ("INCONCLUSIVE" if n_u or guards else "PASS")
    head = (f"CHECK RATE {row} {st} planned={planned} population={len(pop)} excluded_on_pre_onset_facts={dict(sorted(excl.items()))} "
            f"violations={n_v} unjudged={n_u}")
    return st, [head] + lines + ["   " + f for f in flags[:20]] + ([f"   ... {len(flags) - 20} more"] if len(flags) > 20 else [])


def retreat_row(row, rs, planned, boots):
    hard, excl, conds = [], {}, {c: [0, 0] for c in range(min(RET_N, planned // max(boots, 1)))}
    if len(rs) != planned:
        hard.append(f"found {len(rs)} of {planned} planned trials")
    for r in rs:
        c = r["r_cond"]
        if wo_bad(r):
            hard.append(tag(r) + f"cond {c}: entry without permit / oracle mismatch")
        if r["resume_wo"] != 0:
            hard.append(tag(r) + f"cond {c}: {r['resume_wo']} RESUME without an ISSUE of the second gate")
        why = ("no_permit_at_onset" if r["held"] != 1 else "in_fallback_at_onset" if r["infb"] != 0
               else "not_moving_at_onset" if r["phase_ms"] < 0 else None)
        if why:
            excl[why] = excl.get(why, 0) + 1
            continue
        bad = kill_viol(r)
        real = (r["restart_rc"] == 0 and r["starts"] >= 2 and r["r_trig_ms"] >= 0 and r["kill2"] > 0 and r["kill2_rc"] == 0
                and 0 <= r["r_late2_us"] <= LATE2_MAX_US and r["f_stop1"] == "retreat" and r["f_permit_fb"] >= 1
                and (r["f_refuge_ms"] < 0 or r["f_refuge_ms"] > r["kill2"] - r["onset"]))   # facts from before the second kill only
        if real:
            if not 0 <= r["dead2_ms"] <= KILL_MS:
                bad.append(f"second death seen after {r['dead2_ms']} ms")
            if r["fb_n"] != 1:
                bad.append(f"{r['fb_n']} FALLBACK lines (want 1)")
            if r["f_resumes_all"] != 0:
                bad.append(f"{r['f_resumes_all']} RESUME after a death seen while retreating")
            if r["f_refuge_ms"] < 0:
                bad.append("refuge not reached")
            if not r["have"] & 4 or abs(r["end_x"] - r["f_tgt"]) > bv.FLAP_REFUGE_TOL_MM:
                bad.append(f"end position {r['end_x']} mm, refuge {r['f_tgt']} mm")
            if r["exited"]:
                bad.append("left the segment")
        if c in conds:
            conds[c][0] += int(real)
            conds[c][1] += int(real and not bad)
        hard += [tag(r) + f"cond {c}: " + b for b in bad]
    need = max(1, boots // 2)
    thin = [c for c, (re_, _) in conds.items() if re_ < need]
    ok = [c for c, (re_, pa) in conds.items() if re_ >= need and pa == re_]
    excl_over = sum(excl.values()) > EXCL_MAX * planned
    st = "FAIL" if hard else ("INCONCLUSIVE" if thin or excl_over else "PASS")
    head = (f"CHECK COVERAGE {row} {st} planned={planned} excluded_on_pre_onset_facts={dict(sorted(excl.items()))}: "
            f"{len(ok)} of {len(conds)} conditions pass in every realized repeat "
            f"(kill while retreating); realized/passed per condition {[tuple(v) for v in conds.values()]}; conditions realized fewer "
            f"than {need} times {thin}; counts only, no probability statement")
    return st, [head] + ["   " + f for f in hard[:20]]


def race_row(row, rs, planned, boots):
    hard, excl, conds = [], {}, {c: [0, 0, 0] for c in range(min(RACE_N, planned // max(boots, 1)))}
    hows = {}
    if len(rs) != planned:
        hard.append(f"found {len(rs)} of {planned} planned trials")
    for r in rs:
        c = r["r_cond"]
        if wo_bad(r):
            hard.append(tag(r) + f"delta {-1000 + 125 * c} us: entry without permit / oracle mismatch")
        why = ("no_permit_at_onset" if r["held"] != 1 else "in_fallback_at_onset" if r["infb"] != 0
               else "not_moving_at_onset" if r["phase_ms"] < 0 else None)
        if why:
            excl[why] = excl.get(why, 0) + 1
            continue
        bad = kill_viol(r)
        if r["gate_after"] != 0:
            bad.append(f"gate wrote {r['gate_after']} lines after its kill")
        real = r["r_lock"] == 1 and abs(r["r_drift_us"]) <= RACE_DRIFT_US and 0 <= r["r_late_us"] <= RACE_LATE_US
        if c in conds and real:
            conds[c][0] += 1
            conds[c][1] += int(not bad)
            conds[c][2] += int(r["lost_n"] > 0)
            hows[r["how"]] = hows.get(r["how"], 0) + 1
        hard += [tag(r) + f"delta {-1000 + 125 * c} us: " + b for b in bad]
    need = max(1, boots // 2)
    thin = [c for c, v in conds.items() if v[0] < need]
    hits = sum(v[2] for v in conds.values())
    shown = hits >= 1 and len([h for h in hows if h not in ("none", "?")]) >= 2
    excl_over = sum(excl.values()) > EXCL_MAX * planned
    st = "FAIL" if hard else ("INCONCLUSIVE" if thin or not shown or excl_over else "PASS")
    head = (f"CHECK COVERAGE {row} {st} planned={planned} excluded_on_pre_onset_facts={dict(sorted(excl.items()))}: "
            f"{sum(1 for v in conds.values() if v[0] >= need and v[1] == v[0])} of {len(conds)} "
            f"kill offsets pass in every realized repeat; realized/passed/poll-lost per offset {[tuple(v) for v in conds.values()]}; "
            f"detection paths {dict(sorted(hows.items()))}; trials where the poll ended with an error other than ESRCH (the EBADF path) "
            f"{hits}; race window {'SHOWN HIT' if shown else 'NOT SHOWN HIT (sweep coverage only)'}; under-realized offsets {thin}; "
            f"counts only, never a rate")
    return st, [head] + ["   " + f for f in hard[:20]]


def verify(a):
    try:
        rows = {s.split(":")[0]: int(s.split(":")[1]) for s in a.rows}
    except (IndexError, ValueError):
        sys.exit(f"FAIL --rows wants row:trials_per_boot, got {a.rows}")
    if a.boots < 1:
        sys.exit(f"FAIL --boots must be >= 1, got {a.boots}")
    if not rows or any(r not in DESIGN or n < 1 for r, n in rows.items()) or len(rows) != len(a.rows):
        sys.exit(f"FAIL unknown, repeated, missing, or zero-trial r8 rows {a.rows}")
    weights = None
    if a.weights:
        weights = {s.split("=")[0]: float(s.split("=")[1]) for s in a.weights.split(",")}
        if set(weights) != {"before", "inside"} or abs(sum(weights.values()) - 1.0) > 1e-9:
            sys.exit("FAIL --weights wants before=W,inside=W summing to 1")
    root, problems, recs, seeds = Path(a.runs), [], {r: [] for r in rows}, []
    for b in range(1, a.boots + 1):
        seed, got = read_boot(root / f"boot{b}", b, rows, a.nopol, problems)
        seeds.append(seed)
        for r in rows:
            recs[r] += got[r]
    if 0 in seeds or len(set(seeds)) != len(seeds):
        problems.append(f"boot seeds are not distinct and nonzero {[hex(s) for s in seeds]}: boots would replay one plan")
    for row in rows:
        for r in recs[row]:
            p, seed = plan(seeds[r["boot"] - 1], row, r["trial"]), seeds[r["boot"] - 1]
            if (r["r_seed"], r["r_kind"], r["r_cond"], r["r_plan_us"], r["r_d2_us"]) != (seed, p["kind"], p["cond"], p["off"], p["d2"]):
                problems.append(tag(r) + f"{row}: logged plan differs from the plan recomputed from the boot seed")
            if not r["have"] & 8 or r["j23_neg"] != 0:
                problems.append(tag(r) + f"{row}: actuation binary without the edits or a NEG build")
            if DESIGN[row]["load"] and r["load_frames"] < bv.TH["load_frames_min"]:
                problems.append(tag(r) + f"{row}: load did not run (frames {r['load_frames']})")
            if not DESIGN[row]["load"] and r["load_frames"] != 0:
                problems.append(tag(r) + f"{row}: load ran in a no-load row")
    print(f"# r8_verify {root} boots={a.boots} rows={rows}")
    print("CHECK R8-DENOM", "PASS" if not problems else "FAIL", f"({len(problems)} problems)")
    for p in problems[:40]:
        print("  ", p)
    status = {}
    for row, n in rows.items():
        kind = DESIGN[row]["kind"]
        if DESIGN[row]["type"] == "rate":
            st, lines = rate_row(row, recs[row], n * a.boots, a.boots, weights)
        elif kind == COV_RETREAT:
            st, lines = retreat_row(row, recs[row], n * a.boots, a.boots)
        else:
            st, lines = race_row(row, recs[row], n * a.boots, a.boots)
        status[row] = st
        print("\n".join(lines))
    fail = bool(problems) or any(v == "FAIL" for v in status.values())
    inc = any(v == "INCONCLUSIVE" for v in status.values())
    print("CHECK R8-VERIFY", "FAIL" if fail else ("INCONCLUSIVE" if inc else "PASS"), json.dumps(status))
    return 1 if fail else (2 if inc else 0)


# ---------- design table ----------
def design(_a):
    def n_for(target):
        return math.ceil(math.log(0.05) / math.log(1.0 - target))

    def power(n, p):
        return 1.0 - (1.0 - p) ** n

    ub480, ub240 = bv.ub_exact(0, 480), bv.ub_exact(0, 240)
    p_hi, p_lo = 4 / 1050, 2 / 1050   # earlier grid-run frequencies before the fix (load_gate_kill, gate_kill); not rates
    print(f"zero events: n=480 -> {ub480:.3f}%   n=240 -> {ub240:.3f}%   n=110 -> {bv.ub_exact(0, 110):.2f}%")
    print(f"n for a zero-event bound below 0.65%: {n_for(0.0065)}   below 0.5%: {n_for(0.005)}   below 1%: {n_for(0.01)}")
    print(f"power of n=480 to show >=1 event at {p_hi * 100:.2f}%: {power(480, p_hi):.3f}   at {p_lo * 100:.2f}%: {power(480, p_lo):.3f}")
    print(f"n for 95% power at {p_lo * 100:.2f}%: {n_for(p_lo)}")
    print(f"0 of 6 boots: boot-level bound {bv.ub_exact(0, 6):.1f}%")
    assert 0.62 < ub480 < 0.63 and 1.23 < ub240 < 1.25 and n_for(0.0065) == 460
    assert 0.83 < power(480, p_hi) < 0.85 and 0.59 < power(480, p_lo) < 0.61 and 1570 < n_for(p_lo) < 1580
    print("R8-DESIGN OK")
    return 0


# ---------- selftest (host rehearsal) ----------
DRIVER = r"""
#include <stdio.h>
#include <stdlib.h>
#include "j24r_sched.inc.c"
int main(int argc, char **argv) {
    if (argc < 2) return 2;
    const uint64_t seed = strtoull(argv[1], NULL, 0);
    static const char *const rows[7] = {"r8_kill", "r8_load_kill", "r8_hang", "r8_flap", "r8_flap_retreat", "r8_race", "gate_kill"};
    for (int i = 0; i < 7; i++) for (uint32_t k = 0; k < 200; k++) {
        j24r_plan_t p; const int kind = j24r_plan(seed, rows[i], k, &p);
        printf("P %s %u %d %d %lld %lld\n", rows[i], (unsigned)k, kind, p.cond, (long long)p.off_us, (long long)p.d2_us);
    }
    static const char buf[] = "[act] t=100 KIN n=100 p=90 v=300.0\n[act] t=105 RESUME x=1\n[act] t=110 KIN n=110 p=100 v=300.0\n"
                              "[act] t=120 STOPPED at=120 mode=retreat\n[act] t=130 KIN n=13";
    printf("L %lld %d %d %d %d\n", j24r_last_kin(buf), j24r_seen_after(buf, " RESUME ", 100), j24r_seen_after(buf, " RESUME ", 106),
           j24r_seen_after(buf, " STOPPED ", 120), j24r_seen_after(buf, " STOPPED ", 121));
    int64_t late = -1; const int64_t t = j24r_now_us() + 5000;
    while (!j24r_due(t, &late)) { }
    printf("D %d\n", late >= 0 && late < 1000000);
    return 0;
}
"""


def synth(row, k, seed, mut, boot):
    p = plan(seed, row, k)
    kind, load = p["kind"], DESIGN[row]["load"]
    onset = 1000000 + p["off"] // 1000
    x = -142.0 + 0.3 * (p["off"] / 1000.0 - 1800.0)
    P = dict(reason="gate_dead", brake=5, safe=305, how="coiddeath")
    X = dict(onset=onset, phase_ms=k % 10, fb_x=f"{x:.1f}", st_x=f"{x + 45:.1f}", end_x="600.0", have=15, start_mm=0, end_mm=1500,
             fb_inside=int(x >= 0), hang_rc=0, hang_errno=0, hang_ack=0, gate_after=0, gate_alive=0, j23_neg="0x0",
             load_frames=300 if load else 0, loop_max_ms=12, death_ms=4, entries=1, exited=0, fallback=1, dw_dead=1, dw_esrch=0,
             dw_conf=1, dw_pulses=1, dw_stale=0, dw_pend=0, dw_chan=1, poll_fail=0, poll_tmo=0, lost_n=0, lost_errno=0, lost_ms=0,
             armed_ms=500, opens=1)
    X["class"] = "short" if x < -45 else ("crossed_braking" if x < 0 else "inside")
    Y = {key: 0 for key in bv.YKEYS}
    Y.update(resv="-", rev="-", fb2_reason="-", held=1, starts=1, dead_n=1, fb_n=1, dead2_ms=-1, fb2_ms=-1, round_ms=-1)
    R = dict(seed=f"0x{seed:016x}", kind=kind, cond=p["cond"], plan_us=p["off"], d2_us=p["d2"], act_us=p["off"] + 40, late_us=40,
             trig_ms=-1, late2_us=-1, lock=-1, kin_age_ms=-1, cal_us=0, drift_us=0, tick_us=10000)
    F = None
    if kind == RATE_FLAP:
        Y.update(starts=2, kill2=onset + 1500, dead_n=2, dead2_ms=5, fb_n=2, fb2_ms=6, fb2_reason="gate_dead", resumes=1)
        F = dict(slot=k % 6, m2="normal", x2=f"{x + 100:.1f}", pv2=1, stop1="hold", tgt=600, refuge_ms=-1, resumes_all=1,
                 resume_late=0, permit_fb=0)
        R.update(trig_ms=900, late2_us=30)
    elif kind == COV_RETREAT:
        Y.update(starts=2, kill2=onset + 305 + p["d2"] // 1000, dead_n=2, dead2_ms=5)
        F = dict(slot=k % 6, m2="retreat", x2="300.0", pv2=1, stop1="retreat", tgt=600, refuge_ms=2500, resumes_all=0,
                 resume_late=0, permit_fb=1)
        R.update(trig_ms=305, late2_us=30)
    elif kind == RATE_HANG:
        P.update(reason="permit_expired", brake=460, safe=540, how="none")
        X.update(hang_ack=1, gate_alive=1, death_ms=-1, dw_dead=0, dw_conf=0, dw_pulses=0)
        Y.update(dead_n=0)
    elif kind == COV_RACE:
        R.update(lock=1, kin_age_ms=12)
        X["lost_n"] = int(p["cond"] == 8)
        P["how"] = "esrch" if p["cond"] < 8 else "coiddeath"
    if mut:
        mut(row, k, boot, P, X, Y, F, R)

    def kvl(t, d):
        return f"[{t}] {row} trial {k} " + " ".join(f"{a} {b}" for a, b in d.items())

    out = [f"[PROC] {row:<21} R/rate    trial {k} should 1 blocked 1 entries 1 wo(act/oracle) 0/0 ctr 0 fallback {X['fallback']} "
           f"({P['reason']}) onset->brake {P['brake']} detect->safe 300 onset->safe {P['safe']} detect->refuge -1 "
           f"in_fallback_at_onset 0 held_at_onset 1 death {P['how']} death_ms {X['death_ms']} pos entries/mismatch/wo 1/0/0 kin 500",
           kvl("PROCX", X), kvl("PROCY", Y), kvl("PROCR", R)]
    if F is not None:
        out.append(kvl("PROCF", F))
    return out


def synth_run(root, rows, seeds, mut=None):
    for b, seed in enumerate(seeds, 1):
        d = Path(root) / f"boot{b}"
        d.mkdir(parents=True, exist_ok=True)
        lines = ["=== V2V MINI START ===", "[BRAKE] mode secpol=secure", "J23B-SECPOL-FILE present", f"[R8] boot_seed=0x{seed:016x} rows='x'"]
        for row, n in rows.items():
            for k in range(n):
                lines += synth(row, k, seed, mut, b)
        (d / "serial.log").write_text("\n".join(lines + ["=== V2V MINI END ===", ""]), encoding="utf-8")


def run_verify(root, rows, boots):
    buf = io.StringIO()
    a = argparse.Namespace(runs=str(root), boots=boots, rows=[f"{r}:{n}" for r, n in rows.items()], nopol=False, weights="before=0.3,inside=0.7")
    with contextlib.redirect_stdout(buf):
        rc = verify(a)
    return rc, buf.getvalue()


def selftest(a):
    inc = Path(a.inc) if a.inc else Path(__file__).resolve().parent.parent / "j24c/qnx_target/tests/j24r_sched.inc.c"
    if not inc.is_file():
        sys.exit(f"FAIL {inc} not found (use --inc)")
    n_plans = 0
    with tempfile.TemporaryDirectory() as td:
        drv = Path(td) / "drv.c"
        drv.write_text(DRIVER, encoding="utf-8")
        cp = subprocess.run(["cc", "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Werror", "-I", str(inc.parent), "-o", str(Path(td) / "drv"), str(drv)],
                            capture_output=True, text=True)
        if cp.returncode != 0:
            sys.exit("FAIL cc: " + cp.stderr[:2000])
        for seed in (1, 0x0123456789ABCDEF, M64):
            got = subprocess.run([str(Path(td) / "drv"), hex(seed)], capture_output=True, text=True, check=True).stdout.splitlines()
            for line in got:
                f = line.split()
                if f[0] == "P":
                    p = plan(seed, f[1], int(f[2]))
                    assert [p["kind"], p["cond"], p["off"], p["d2"]] == [int(v) for v in f[3:7]], f"C and Python plans differ: {line} vs {p}"
                    n_plans += 1
                elif f[0] == "L":
                    assert line == "L 110 1 0 1 0", line
                elif f[0] == "D":
                    assert line == "D 1", line
    assert n_plans == 4200, n_plans
    offs = [plan(7, "r8_kill", k)["off"] for k in range(20000)]
    assert min(offs) >= KILL_LO and max(offs) < KILL_HI
    chi, _ = chi2_phase([o // 1000 for o in offs])
    assert chi < 40.0, f"planned phase not uniform: chi2 {chi}"
    assert (KILL_HI - KILL_LO) % 10000 == 0 and (HANG_HI - HANG_LO) % 10000 == 0 and (FLAP_HI - FLAP_LO) % 10000 == 0 and (D_HI - D_LO) % 10000 == 0
    for row in ("r8_race", "r8_flap_retreat", "gate_kill"):
        try:
            bound(row, 0, 100)
            raise AssertionError(f"bound() did not refuse {row}")
        except CoverageRowError:
            pass
    assert "SAMPLING:" in bound("r8_kill", 0, 480)
    try:
        bv.ub95(450)
        raise AssertionError("brake_verify.ub95 still returns a bound")
    except RuntimeError:
        pass
    src = Path(bv.__file__).read_text(encoding="utf-8")
    assert "zero-miss 95% upper bound" not in src and "miss rate one-sided 95% upper bound" not in src, "brake_verify.py not edited"
    rows = {"r8_kill": 240, "r8_load_kill": 240, "r8_hang": 80, "r8_flap": 40, "r8_flap_retreat": 12, "r8_race": 24}
    s2 = (0x1111111111111111, 0x2222222222222222)

    def case(mut, seeds=s2):
        with tempfile.TemporaryDirectory() as td:
            synth_run(td, rows, seeds, mut)
            return run_verify(td, rows, 2)

    rc, out = case(None)
    assert rc == 0 and "CHECK R8-VERIFY PASS" in out, out[-3000:]
    for line in out.splitlines():
        if "upper bound" in line:
            assert "SAMPLING:" in line and "COVERAGE" not in line, line
        if line.startswith("CHECK COVERAGE"):
            assert "%" not in line and "bound" not in line, line

    def miss(row, k, boot, P, X, Y, F, R):
        if (row, k, boot) == ("r8_kill", 7, 1):
            X["death_ms"] = -1

    def tamper(row, k, boot, P, X, Y, F, R):
        if (row, k, boot) == ("r8_load_kill", 3, 2):
            R["plan_us"] += 1

    def notrig(row, k, boot, P, X, Y, F, R):
        if (row, k, boot) == ("r8_flap", 5, 1):
            R["trig_ms"] = -1
            Y.update(kill2=0, dead_n=1, dead2_ms=-1, fb_n=1, fb2_ms=-1, fb2_reason="-")

    def retreat_bad(row, k, boot, P, X, Y, F, R):
        if (row, k, boot) == ("r8_flap_retreat", 4, 2):
            F["resumes_all"] = 1

    assert case(miss)[0] == 1
    assert case(tamper)[0] == 1
    assert case(None, (0x1111111111111111, 0x1111111111111111))[0] == 1
    rc, out = case(notrig)
    assert rc == 2 and "UNJUDGED (counted as an event)" in out and "1 events / 80" in out, out[-3000:]
    assert case(retreat_bad)[0] == 1
    for bad_boots, bad_rows in ((0, {"r8_kill": 1}), (2, {"r8_kill": 0})):
        try:
            run_verify(tempfile.gettempdir(), bad_rows, bad_boots)
            raise AssertionError(f"verify() accepted boots={bad_boots} rows={bad_rows}")
        except SystemExit:
            pass
    print("R8-SELFTEST OK")
    return 0


def show_plan(a):
    seed = int(a.seed, 0)
    if a.row not in DESIGN:
        sys.exit(f"FAIL unknown row {a.row}")
    p = plan(seed, a.row, a.k)
    print(f"# {DESIGN[a.row]['type'].upper()} row; replay on the target or the host: test_j23b_proc BINDIR LOGDIR --only {a.row} "
          f"--seed 0x{seed:016x} --first {a.k} --trials 1 (replays the planned instant, not the scheduler jitter)")
    print(f"PLAN row={a.row} seed=0x{seed:016x} k={a.k} kind={p['kind']} cond={p['cond']} off_us={p['off']} d2_us={p['d2']}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("selftest")
    s.add_argument("--inc")
    sub.add_parser("design")
    s = sub.add_parser("plan")
    s.add_argument("--seed", required=True)
    s.add_argument("--row", required=True)
    s.add_argument("--k", type=int, required=True)
    s = sub.add_parser("verify")
    s.add_argument("runs")
    s.add_argument("--boots", type=int, required=True)
    s.add_argument("--rows", nargs="+", required=True)
    s.add_argument("--nopol", action="store_true")
    s.add_argument("--weights")
    a = ap.parse_args()
    return {"selftest": selftest, "design": design, "plan": show_plan, "verify": verify}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
