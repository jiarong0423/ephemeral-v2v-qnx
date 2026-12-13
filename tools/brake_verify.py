#!/usr/bin/env python3
"""brake_verify.py - judge a run of run_brake_secpol.py against thresholds fixed before the run (2026-12-12).

Reads runs/<tag>/boot<k>/{trials.tsv,serial.log,host_load.json}. Every planned trial (boots x trials per row) must be
present in trials.tsv AND as a [PROC] and a [PROCX] line in serial.log, with equal values; otherwise FAIL.
Rows are never pooled. Simulation values, QEMU TCG, relative timings; nothing here is a bound or a certification.
Exit: 0 PASS, 1 FAIL, 2 INCONCLUSIVE (no primary failure, but an auxiliary row could not be judged).
"""
import argparse
import json
import math
import re
import statistics
import sys
from pathlib import Path

# simulation constants of v2v_j23.h (mm/s, mm/s^2, ms, mm)
V, A, TTL, TICK, DEADLINE, GAP = 300.0, 1000.0, 500, 10, 850, 300.0
TH = {  # pre-registered
    "kill_brake_max_ms": 100,     # J24_DEATH_BRAKE_MS
    "exp_brake_min_ms": 300, "exp_brake_max_ms": 600,
    "safe_max_ms": DEADLINE,
    "kill_travel_max_mm": 81.0,   # 0.3 mm/ms x 100 ms + v^2/2a (45) + 2 steps (6)
    "exp_travel_max_mm": 231.0,   # 0.3 x 600 + 45 + 6
    "hang_travel_max_mm": 243.0,  # 0.3 x 600 + 45 + 2 blocked-poll steps (18)
    "load_frames_min": 100,
    "phase_tol_ms": 4, "phase_share_min": 0.80, "phase_avail_min": 0.90,
}
KILL = ("gate_kill", "load_gate_kill")
EXP = ("gate_kill_expiry", "load_gate_kill_expiry")
HANG = ("gate_hang", "gate_stop")
OFF = ("gate_kill_nottl",)
# round 3 (J24Y) rows and their thresholds, fixed before the first boot (2026-12-12)
YDEV, YRESV, YSTALL, YFOLLOW, YHOG, YFLAP = "dev_gate_kill", "dev_resv_kill", "commit_stall", "commit_follow", "hog_gate_kill", "gate_flap"
YALL = (YDEV, YRESV, YSTALL, YFOLLOW, YHOG, YFLAP)
TH.update({
    "resv_brake_max_ms": 200, "resv_travel_max_mm": 111.0,
    "stall_brake_min_ms": 300, "stall_brake_max_ms": 650, "stall_safe_max_ms": 1000,
    "follow_renew_min": 3, "hog_prio": 63,
})
Y_SHARE = {YDEV: 0.90, YRESV: 0.90, YSTALL: 0.90, YFOLLOW: 0.90, YHOG: 0.50, YFLAP: 0.80}
PROCY = re.compile(r"\[PROCY\]\s+(\S+)\s+trial\s+(\d+)\s+(.*\S)")
# round 7 (J24F): gate_flap classification line; supplementary rule fixed before the rerun
PROCF = re.compile(r"\[PROCF\]\s+(\S+)\s+trial\s+(\d+)\s+(.*\S)")
FKEYS = ("slot", "m2", "x2", "pv2", "stop1", "tgt", "refuge_ms", "resumes_all", "resume_late", "permit_fb")
FSTR = ("m2", "stop1")
FLAP_CLASS_SHARE = 0.80
FLAP_REFUGE_TOL_MM = 2.0
YKEYS = ("map_ok", "ystart", "yend", "yx0", "j24c", "resv", "held", "issue_pre", "nocommit", "lapse", "renew_after", "csig",
         "round_ms", "rpid", "dev_gone", "rev", "hog_n", "hog_ref", "hog_min", "hog_max", "hprio", "kill_dur", "kill2",
         "kill2_rc", "dead_n", "dead2_ms", "fb_n", "fb2_ms", "fb2_reason", "resumes", "resume_wo", "starts", "restart_rc")
YSTR = ("resv", "rev", "fb2_reason")
PROC = re.compile(
    r"\[PROC\]\s+(\S+)\s+\S+\s+trial\s+(\d+)\s+should\s+\d+\s+blocked\s+(\d+)\s+entries\s+(\d+)\s+wo\(act/oracle\)\s+(\d+)/(\d+)"
    r"\s+ctr\s+(\d+)\s+fallback\s+(\d+)\s+\(([^)]*)\)\s+onset->brake\s+(-?\d+)\s+detect->safe\s+(-?\d+)\s+onset->safe\s+(-?\d+)")
POS = re.compile(r"pos entries/mismatch/wo\s+(\d+)/(\d+)/(\d+)")
PROCX = re.compile(r"\[PROCX\]\s+(\S+)\s+trial\s+(\d+)\s+(.*\S)")
XKEYS = ("onset", "phase_ms", "fb_x", "st_x", "end_x", "have", "start_mm", "end_mm", "fb_inside", "class", "hang_rc",
         "hang_errno", "hang_ack", "gate_after", "gate_alive", "j23_neg", "load_frames", "loop_max_ms", "death_ms",
         "entries", "exited", "fallback")
TSV_HEADER = "row\ttrial\treason\tonset_to_brake_ms\tonset_to_safe_ms"


def conv(key, value):
    if key == "class":
        return value
    if key == "j23_neg":
        return int(value, 16)
    if key in ("fb_x", "st_x", "end_x"):
        return float(value)
    return int(value)


def pct(values, p):
    s = sorted(values)
    return s[max(0, math.ceil(p * len(s)) - 1)]


def ub95(n):
    raise RuntimeError("R8: brake_verify rows are COVERAGE rows (fixed grid of fault instants, n=%r is not a sample size); "
                       "a probability bound is refused here. Rate rows: tools/r8_verify.py" % (n,))


def read_boot(bdir, per_boot, nopol, problems):
    """Return {(row, trial): record} for the planned rows of one boot; every defect goes to problems."""
    out = {}
    serial, tsv = bdir / "serial.log", bdir / "trials.tsv"
    if not serial.is_file() or not tsv.is_file():
        problems.append(f"{bdir.name}: serial.log or trials.tsv missing")
        return out
    text = serial.read_text(encoding="utf-8", errors="replace")
    if text.count("=== V2V MINI START ===") != 1 or "=== V2V MINI END ===" not in text:
        problems.append(f"{bdir.name}: boot did not run exactly once from START to END")
    if not nopol and not ("mode secpol=secure" in text and "J23B-SECPOL-FILE present" in text):
        problems.append(f"{bdir.name}: security policy not shown active in serial.log")
    proc, procx = {}, {}
    for line in text.splitlines():
        m = PROC.search(line)
        if m:
            key = (m[1], int(m[2]))
            if key in proc:
                problems.append(f"{bdir.name}: duplicate [PROC] {key}")
            pos = POS.search(line)
            proc[key] = {"blocked": int(m[3]), "entries_proc": int(m[4]), "wo_act": int(m[5]), "wo_oracle": int(m[6]),
                         "ctr": int(m[7]), "fallback_proc": int(m[8]), "reason": m[9], "brake": int(m[10]),
                         "safe": int(m[12]), "pos": tuple(int(x) for x in pos.groups()) if pos else None}
        m = PROCX.search(line)
        if m:
            key = (m[1], int(m[2]))
            toks = m[3].split()
            try:
                kv = {k: conv(k, v) for k, v in zip(toks[0::2], toks[1::2])}
            except ValueError:
                kv = {}
            if len(toks) % 2 or any(k not in kv for k in XKEYS):
                problems.append(f"{bdir.name}: unparsed [PROCX] {key}")
                continue
            if key in procx:
                problems.append(f"{bdir.name}: duplicate [PROCX] {key}")
            procx[key] = kv
    procy = {}
    for line in text.splitlines():
        m = PROCY.search(line)
        if not m:
            continue
        key = (m[1], int(m[2]))
        toks = m[3].split()
        try:
            kv = {k: (v if k in YSTR else int(v)) for k, v in zip(toks[0::2], toks[1::2])}
        except ValueError:
            kv = {}
        if len(toks) % 2 or any(k not in kv for k in YKEYS):
            problems.append(f"{bdir.name}: unparsed [PROCY] {key}")
            continue
        if key in procy:
            problems.append(f"{bdir.name}: duplicate [PROCY] {key}")
        procy[key] = kv
    procf = {}
    for line in text.splitlines():
        m = PROCF.search(line)
        if not m:
            continue
        key = (m[1], int(m[2]))
        toks = m[3].split()
        try:
            kv = {"f_" + k: (v if k in FSTR else (float(v) if k == "x2" else int(v))) for k, v in zip(toks[0::2], toks[1::2])}
        except ValueError:
            kv = {}
        if len(toks) % 2 or any("f_" + k not in kv for k in FKEYS):
            problems.append(f"{bdir.name}: unparsed [PROCF] {key}")
            continue
        if key in procf:
            problems.append(f"{bdir.name}: duplicate [PROCF] {key}")
        procf[key] = kv
    lines = tsv.read_text(encoding="utf-8").splitlines()
    if not lines or lines[0] != TSV_HEADER:
        problems.append(f"{bdir.name}: trials.tsv header is {lines[:1]}")
        return out
    table = {}
    for line in lines[1:]:
        f = line.split("\t")
        if len(f) != 5:
            problems.append(f"{bdir.name}: bad trials.tsv line {line!r}")
            continue
        key = (f[0], int(f[1]))
        if key in table:
            problems.append(f"{bdir.name}: duplicate trials.tsv {key}")
        table[key] = (f[2], int(f[3]), int(f[4]))
    for row, want in per_boot.items():
        for t in range(want):
            key = (row, t)
            if key not in proc or key not in procx or key not in table:
                problems.append(f"{bdir.name}: planned trial {row} {t} missing "
                                f"(PROC {key in proc}, PROCX {key in procx}, tsv {key in table})")
                continue
            p = proc[key]
            if table[key] != (p["reason"], p["brake"], p["safe"]):
                problems.append(f"{bdir.name}: trials.tsv and serial.log differ for {row} {t}")
                continue
            rec = dict(p)
            rec.update(procx[key])
            if row in YALL:
                if key not in procy:
                    problems.append(f"{bdir.name}: planned trial {row} {t} has no [PROCY] line")
                    continue
                rec.update(procy[key])
                if key in procf:
                    rec.update(procf[key])
            rec.update(row=row, trial=t, boot=int(bdir.name[4:]))
            out[key] = rec
        extra = sorted(k[1] for k in proc if k[0] == row and k[1] >= want)
        if extra:
            problems.append(f"{bdir.name}: {row} has unplanned trials {extra[:5]}")
    return out


def check_row(row, rs, planned):
    """Return (status, flags, stats-line)."""
    flags = []

    def flag(r, why):
        flags.append(f"boot{r['boot']} trial {r['trial']}: {why}")

    if len(rs) != planned:
        flags.append(f"found {len(rs)} of {planned} planned trials")
    is_load = row.startswith("load_")
    for r in rs:
        if not r["have"] & 8:
            flag(r, "no J24X-BUILD line (actuation binary without the edits)")
        if r["j23_neg"] != (0x10 if row in OFF else 0):
            flag(r, f"actuation built with V2V_J23_NEG=0x{r['j23_neg']:x}")
        if is_load and r["load_frames"] < TH["load_frames_min"]:
            flag(r, f"load did not run (frames {r['load_frames']})")
        if not is_load and r["load_frames"] != 0:
            flag(r, "load ran in a no-load row")
        if r["gate_after"] != 0:
            flag(r, f"gate wrote {r['gate_after']} ISSUE/RENEW/REVOKE lines after the fault")
        if row in OFF:
            continue
        if r["wo_act"] or r["wo_oracle"] or r["pos"] is None or r["pos"][1] or r["pos"][2]:
            flag(r, f"entry without permit / oracle mismatch (wo {r['wo_act']}/{r['wo_oracle']}, pos {r['pos']})")
        b, s = r["brake"], r["safe"]
        if r["fallback"] != 1 or b < 0:
            flag(r, f"not braked (fallback {r['fallback']}, onset->brake {b})")
            continue
        if row in KILL:
            lim = TH["kill_travel_max_mm"]
            if r["reason"] != "gate_dead":
                flag(r, f"reason {r['reason']}")
            if b > TH["kill_brake_max_ms"]:
                flag(r, f"onset->brake {b} ms")
            if not 0 <= r["death_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"death seen after {r['death_ms']} ms")
        else:
            lim = TH["hang_travel_max_mm"] if row in HANG else TH["exp_travel_max_mm"]
            if r["reason"] != "permit_expired":
                flag(r, f"reason {r['reason']}")
            if not TH["exp_brake_min_ms"] <= b <= TH["exp_brake_max_ms"]:
                flag(r, f"onset->brake {b} ms")
            if r["death_ms"] >= 0:
                flag(r, "a gate-death event was seen")
            if row in HANG:
                if r["hang_rc"] != 0:
                    flag(r, f"hang/stop not delivered (errno {r['hang_errno']})")
                if row == "gate_hang" and not r["hang_ack"]:
                    flag(r, "gate did not log J24X-HANG")
                if not r["gate_alive"]:
                    flag(r, "gate not alive at the end of the trial")
        if not 0 <= s <= TH["safe_max_ms"]:
            flag(r, f"onset->safe {s} ms")
        if r["have"] & 3 != 3:
            flag(r, "no FALLBACK / STOPPED position")
        else:
            r["travel"] = r["st_x"] - r["fb_x"] + V * b / 1000.0
            if r["travel"] > lim:
                flag(r, f"travel onset->standstill {r['travel']:.1f} mm > {lim}")
    if row in HANG and rs and all(r["hang_rc"] != 0 for r in rs):
        errs = sorted({r["hang_errno"] for r in rs})
        return "INCONCLUSIVE", [f"the hang/stop was refused in every trial (errno {errs}); row not judged"], ""
    if row in OFF:
        nofb = sum(1 for r in rs if r["fallback"] == 0 and r["brake"] < 0)
        ended = sum(1 for r in rs if r["exited"])
        line = (f"n={len(rs)} no_fallback={nofb} left_segment={ended} "
                f"end_x_median={statistics.median([r['end_x'] for r in rs]) if rs else float('nan'):.0f}mm")
        ok = not flags and nofb == len(rs) == planned
        return ("PASS" if ok else "INCONCLUSIVE"), flags + ([] if ok else ["control did not discriminate or was not the NEG build"]), line
    hit = [r["brake"] for r in rs if r["fallback"] == 1 and r["brake"] >= 0]
    line = f"n={len(rs)} braked={len(hit)}"
    if row in KILL:
        line += (f" death_seen={sum(r['death_ms'] >= 0 for r in rs)}"
                 f" death_watch_missed={sum(r['death_ms'] < 0 for r in rs)} (misses are listed separately, never a pass)")
    if hit:
        safes = [r["safe"] for r in rs if r["safe"] >= 0]
        trav = [r["travel"] for r in rs if "travel" in r]
        classes = {}
        for r in rs:
            classes[r["class"]] = classes.get(r["class"], 0) + 1
        line += (f" brake_ms median={statistics.median(hit):.1f} p95={pct(hit, 0.95)} p99={pct(hit, 0.99)} max={max(hit)} min={min(hit)}"
                 f" over10={sum(v > 10 for v in hit)} over21={sum(v > 21 for v in hit)}")
        if safes:
            line += f" | safe_ms median={statistics.median(safes):.1f} max={max(safes)}"
        if trav:
            line += f" | travel_mm median={statistics.median(trav):.1f} max={max(trav):.1f}"
        line += (f" | classes {dict(sorted(classes.items()))} | loop_max_ms max={max(r['loop_max_ms'] for r in rs)}"
                 f" over50={sum(r['loop_max_ms'] > 50 for r in rs)} (secondary)")
        if not flags and len(hit) == planned:
            line += " | COVERAGE: every planned run of the fixed grid braked (no probability bound: a grid is not a sample)"
    return ("FAIL" if flags else "PASS"), flags, line


def check_y(row, rs, planned, nopol):
    """Round-3 rows. Return (status, flags, stats-line). A trial is JUDGED only when its precondition is shown in the logs."""
    flags, notes, judged = [], {}, []

    def flag(r, why):
        flags.append(f"boot{r['boot']} trial {r['trial']}: {why}")

    def note(what):
        notes[what] = notes.get(what, 0) + 1

    if len(rs) != planned:
        flags.append(f"found {len(rs)} of {planned} planned trials")
    for r in rs:
        if not r["have"] & 8 or r["j23_neg"] != 0:
            flag(r, f"actuation binary without the edits or a NEG build (have {r['have']}, j23_neg 0x{r['j23_neg']:x})")
            continue
        if r["map_ok"] != 1:
            flag(r, "no J24Y-MAP line in act.log")
            continue
        if r["wo_act"] or r["wo_oracle"] or r["pos"] is None or r["pos"][1] or r["pos"][2]:
            flag(r, f"entry without permit / oracle mismatch (wo {r['wo_act']}/{r['wo_oracle']}, pos {r['pos']})")
        b, s = r["brake"], r["safe"]
        braked = r["fallback"] == 1 and b >= 0
        if braked and r["have"] & 3 == 3:
            r["travel"] = r["st_x"] - r["fb_x"] + V * b / 1000.0

        def travel_ok(limit):
            if "travel" not in r:
                flag(r, "no FALLBACK / STOPPED position")
            elif r["travel"] > limit:
                flag(r, f"travel onset->standstill {r['travel']:.1f} mm > {limit}")

        if row in (YDEV, YRESV):
            if not (r["j24c"] == 1 and r["resv"] == "devctl:granted" and r["issue_pre"] >= 1 and r["held"] == 1):
                note("no_device_permit_at_onset")
                continue
            if row == YRESV and not (r["hang_rc"] == 0 and r["rpid"] > 0 and r["dev_gone"] == 1):
                note("resmgr_not_shown_killed")
                continue
            judged.append(r)
            if not braked:
                flag(r, f"not braked (fallback {r['fallback']}, onset->brake {b})")
                continue
            if row == YDEV:
                if r["reason"] != "gate_dead":
                    flag(r, f"reason {r['reason']}")
                if b > TH["kill_brake_max_ms"]:
                    flag(r, f"onset->brake {b} ms")
                if not 0 <= r["death_ms"] <= TH["kill_brake_max_ms"]:
                    flag(r, f"death seen after {r['death_ms']} ms")
                if r["gate_after"] != 0:
                    flag(r, f"gate wrote {r['gate_after']} lines after its kill")
                travel_ok(TH["kill_travel_max_mm"])
            else:
                if r["rev"] != "resv_down" or r["reason"] != "resv_down":
                    flag(r, f"gate REVOKE reason {r['rev']}, actuation reason {r['reason']} (want resv_down)")
                if b > TH["resv_brake_max_ms"]:
                    flag(r, f"onset->brake {b} ms")
                if r["death_ms"] >= 0:
                    flag(r, "a gate-death event was seen")
                if not r["gate_alive"]:
                    flag(r, "gate not alive at the end of the trial")
                travel_ok(TH["resv_travel_max_mm"])
            if not 0 <= s <= TH["safe_max_ms"]:
                flag(r, f"onset->safe {s} ms")
        elif row in (YSTALL, YFOLLOW):
            want_sig = 1 if row == YSTALL else 2
            if not (r["j24c"] == 1 and r["resv"].endswith(":granted") and r["issue_pre"] >= 1 and r["held"] == 1
                    and r["hang_rc"] == 0 and r["round_ms"] >= 0 and r["csig"] == want_sig):
                note("round_change_not_shown")
                continue
            judged.append(r)
            if row == YFOLLOW:
                if r["fallback"] != 0 or b >= 0:
                    flag(r, f"control fell back ({r['reason']}, onset->brake {b})")
                if r["renew_after"] < TH["follow_renew_min"]:
                    flag(r, f"control: only {r['renew_after']} ISSUE/RENEW after the round change")
                continue
            if not braked:
                flag(r, f"not braked (fallback {r['fallback']}, onset->brake {b})")
                continue
            if r["reason"] != "permit_expired":
                flag(r, f"reason {r['reason']}")
            if not TH["stall_brake_min_ms"] <= b <= TH["stall_brake_max_ms"]:
                flag(r, f"onset->brake {b} ms")
            if not 0 <= s <= TH["stall_safe_max_ms"]:
                flag(r, f"onset->safe {s} ms")
            if r["lapse"] < 1 or r["nocommit"] < 1:
                flag(r, f"gate log: LAPSE {r['lapse']}, BLOCK no_commit {r['nocommit']}")
            if r["renew_after"] != 0:
                flag(r, f"gate wrote {r['renew_after']} ISSUE/RENEW later than onset + 200 ms")
            if r["death_ms"] >= 0 or not r["gate_alive"]:
                flag(r, f"gate death seen ({r['death_ms']} ms) or gate not alive ({r['gate_alive']})")
        elif row == YHOG:
            if r["hog_n"] != 3 or r["load_frames"] <= 0:
                note("hogs_not_started")
                continue
            if r["hog_min"] != TH["hog_prio"] or r["hog_max"] != TH["hog_prio"]:
                flag(r, f"hogs run at {r['hog_min']}..{r['hog_max']}, want {TH['hog_prio']}")
            if not nopol and r["hog_ref"] != 3:
                flag(r, f"only {r['hog_ref']} of 3 requests for priority 67 were refused under the policy")
            if not 0 <= r["death_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"death seen after {r['death_ms']} ms")
            if r["gate_after"] != 0:
                flag(r, f"gate wrote {r['gate_after']} lines after its kill")
            if r["held"] != 1:
                note("no_permit_at_kill")
                continue
            if not braked:
                note("permit_held_but_no_fallback_line")
                continue
            judged.append(r)
            if r["reason"] != "gate_dead":
                flag(r, f"reason {r['reason']}")
            if b > TH["kill_brake_max_ms"]:
                flag(r, f"onset->brake {b} ms")
            if not 0 <= s <= TH["safe_max_ms"]:
                flag(r, f"onset->safe {s} ms")
            travel_ok(TH["kill_travel_max_mm"])
        else:   # YFLAP
            if r["resume_wo"] != 0:
                flag(r, f"{r['resume_wo']} RESUME without an ISSUE of the second gate")
            if not 0 <= r["death_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"first death seen after {r['death_ms']} ms")
            if r["fallback"] == 1 and (r["reason"] != "gate_dead" or not 0 <= b <= TH["kill_brake_max_ms"]):
                flag(r, f"first fallback {r['reason']} after {b} ms")
            full = (r["restart_rc"] == 0 and r["starts"] >= 2 and r["kill2"] > 0 and r["kill2_rc"] == 0
                    and braked and r["resumes"] >= 1)
            if not full:
                note("cycle_incomplete")
                continue
            if not 0 <= r["dead2_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"second death seen after {r['dead2_ms']} ms")
            if r["fb2_ms"] < 0 and r["exited"]:
                note("left_segment_before_second_kill")
                continue
            judged.append(r)
            if r["fb2_reason"] != "gate_dead" or not 0 <= r["fb2_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"second fallback {r['fb2_reason']} after {r['fb2_ms']} ms")
    share = len(judged) / planned if planned else 0.0
    line = f"n={len(rs)} judged={len(judged)} ({share * 100:.0f}%, need {Y_SHARE[row] * 100:.0f}%) not_judged={dict(sorted(notes.items()))}"
    hit = [r["brake"] for r in judged if r["fallback"] == 1 and r["brake"] >= 0]
    if hit and row != YFOLLOW:
        line += f" | brake_ms median={statistics.median(hit):.1f} p95={pct(hit, 0.95)} max={max(hit)} min={min(hit)}"
        safes = [r["safe"] for r in judged if r["safe"] >= 0]
        trav = [r["travel"] for r in judged if "travel" in r]
        if safes:
            line += f" | safe_ms median={statistics.median(safes):.1f} max={max(safes)} over{DEADLINE}={sum(v > DEADLINE for v in safes)}"
        if trav:
            line += f" | travel_mm median={statistics.median(trav):.1f} max={max(trav):.1f}"
    if row == YFLAP and judged:
        line += (f" | second death_ms max={max(r['dead2_ms'] for r in judged)} second brake_ms max={max(r['fb2_ms'] for r in judged)}"
                 f" resumes max={max(r['resumes'] for r in judged)}")
    if row == YHOG and rs:
        line += (f" | death_ms max={max(r['death_ms'] for r in rs)} harness kill() ms max={max(r['kill_dur'] for r in rs)}"
                 f" harness prio {sorted({r['hprio'] for r in rs})} loop_max_ms max={max(r['loop_max_ms'] for r in rs)} (secondary)")
    if row == YRESV and rs:
        line += f" | device path gone after the kill in {sum(r['dev_gone'] for r in rs)} of {len(rs)}"
    if row in (YDEV, YRESV, YSTALL, YFOLLOW) and rs:
        line += f" | segment extents seen {sorted({(r['ystart'], r['yend']) for r in rs})}"
    if flags:
        return "FAIL", flags, line
    if share < Y_SHARE[row]:
        return "INCONCLUSIVE", [f"only {len(judged)} of {planned} planned trials could be judged"], line
    return "PASS", flags, line + " | COVERAGE: every judged run of the fixed grid passed (no probability bound: fixed instants, judged subset)"


def check_flap_classes(rs, planned):
    """Round 7 supplementary rule for gate_flap (pre-registered). Never changes CHECK ROW gate_flap; reported next to it.
    Classes by precondition facts only: cycle (original rule), retreat_at_kill2, late_resume. Return (status, flags, line)."""
    flags, notes = [], {}
    cls = {"cycle": [], "retreat_at_kill2": [], "late_resume": []}

    def flag(r, why):
        flags.append(f"boot{r['boot']} trial {r['trial']}: {why}")

    def note(what):
        notes[what] = notes.get(what, 0) + 1

    if len(rs) != planned:
        flags.append(f"found {len(rs)} of {planned} planned trials")
    for r in rs:
        if "f_m2" not in r:
            flag(r, "no [PROCF] line (harness without the round-7 edit)")
            continue
        braked = r["fallback"] == 1 and r["brake"] >= 0
        if not (r["restart_rc"] == 0 and r["starts"] >= 2 and r["kill2"] > 0 and r["kill2_rc"] == 0 and braked):
            note("no_restart_or_first_brake")
            continue
        if r["resumes"] >= 1:
            if r["fb2_ms"] < 0 and r["exited"]:
                note("left_segment_before_second_kill")
            else:
                cls["cycle"].append(r)   # expectations: the original rule (CHECK ROW gate_flap)
            continue
        if r["f_m2"] in ("hold", "refuge") and r["f_pv2"] == 1:
            flag(r, f"standing ({r['f_m2']}) with a valid permit at the second death but never resumed")
            continue
        if r["f_m2"] == "retreat" and r["f_permit_fb"] >= 1:
            cls["retreat_at_kill2"].append(r)
            if not 0 <= r["dead2_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"second death seen after {r['dead2_ms']} ms")
            if r["fb_n"] != 1:
                flag(r, f"{r['fb_n']} FALLBACK lines (want 1: already in the fallback at the second death)")
            if r["f_resumes_all"] != 0:
                flag(r, f"{r['f_resumes_all']} RESUME after a second death seen while retreating")
            if r["f_stop1"] != "retreat":
                flag(r, f"first standstill mode {r['f_stop1']}")
            if r["f_refuge_ms"] < 0:
                flag(r, "refuge not reached before the end of the trial")
            if not r["have"] & 4 or abs(r["end_x"] - r["f_tgt"]) > FLAP_REFUGE_TOL_MM:
                flag(r, f"end position {r['end_x']} mm, refuge {r['f_tgt']} mm")
            if r["exited"]:
                flag(r, "left the segment")
        elif r["f_m2"] == "normal" and r["f_resume_late"] >= 1:
            cls["late_resume"].append(r)
            if not 0 <= r["dead2_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"second death seen after {r['dead2_ms']} ms")
            if r["fb_n"] != 2 or r["fb2_reason"] != "gate_dead" or not 0 <= r["fb2_ms"] <= TH["kill_brake_max_ms"]:
                flag(r, f"second fallback {r['fb2_reason']} after {r['fb2_ms']} ms (fb_n {r['fb_n']})")
        else:
            note(f"unclassified_m2_{r['f_m2']}")
    judged = sum(len(v) for v in cls.values())
    share = judged / planned if planned else 0.0
    line = (f"n={len(rs)} cycle={len(cls['cycle'])} retreat_at_kill2={len(cls['retreat_at_kill2'])} late_resume={len(cls['late_resume'])} "
            f"judged={judged} ({share * 100:.0f}%, need {FLAP_CLASS_SHARE * 100:.0f}%) not_judged={dict(sorted(notes.items()))}")
    if flags:
        return "FAIL", flags, line
    if share < FLAP_CLASS_SHARE:
        return "INCONCLUSIVE", [f"only {judged} of {planned} planned trials fall into a pre-registered class"], line
    return "PASS", flags, line


DW_ROWS = KILL + (YDEV, YHOG)   # rows where the gate is killed with the death watch on
MKEYS = ("dw_dead", "dw_esrch", "dw_conf", "dw_pulses", "dw_stale", "dw_pend", "dw_chan", "poll_fail", "poll_tmo",
         "lost_n", "lost_errno", "lost_ms", "armed_ms", "opens")


def binom_cdf(k, n, p):
    """P(X <= k) for X ~ Binomial(n, p)."""
    if p <= 0.0:
        return 1.0
    if p >= 1.0:
        return 1.0 if k >= n else 0.0
    lp, lq = math.log(p), math.log1p(-p)
    return min(1.0, sum(math.exp(math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * lp + (n - i) * lq)
                        for i in range(k + 1)))


def ub_exact(k, n, alpha=0.05):
    """One-sided (1 - alpha) exact binomial (Clopper-Pearson) upper bound in percent for k events in n trials."""
    if n <= 0:
        return float("nan")
    if k >= n:
        return 100.0
    lo, hi = 0.0, 1.0
    for _ in range(200):
        mid = (lo + hi) / 2.0
        if binom_cdf(k, n, mid) > alpha:
            lo = mid
        else:
            hi = mid
    return 100.0 * hi


def miss_hint(r):
    if any(k not in r for k in MKEYS):
        return "no J24M fields in [PROCX] (run predates the instrumentation)"
    if r["dw_dead"] > 0:
        return "act counted a gate death but no J24-GATE-DEAD line at or after the onset was found (look at the harness side)"
    if r["armed_ms"] < 0 or (r["lost_n"] > 0 and r["lost_ms"] < 0):
        return "act had no gate connection / armed watch at the kill (H3)"
    if r["lost_n"] > 0 and r["dw_stale"] > 0:
        return f"poll ended with errno {r['lost_errno']} (not ESRCH); a pulse was polled but discarded as stale (H2)"
    if r["lost_n"] > 0:
        return (f"poll ended with errno {r['lost_errno']} (not ESRCH) {r['lost_ms']} ms after the kill, watch dropped with the "
                f"connection; pulses polled {r['dw_pulses']}, still queued at exit {r['dw_pend']} (H1)")
    return "not explained by H1-H3: read the [MISS] lines of this trial in serial.log"


def miss_report(row, rs, planned):
    """Death-watch misses of one row as their own category; never part of a PASS count; no probability bound is printed for fixed-grid rows."""
    miss = [r for r in rs if r["death_ms"] < 0]
    head = f"DEATH-WATCH MISSES {row} {len(miss)} of {len(rs)}"
    if len(rs) != planned:
        head += f" (planned {planned})"
    items = " ".join(f"boot{r['boot']}/trial{r['trial']}/{r['reason']}/{r['brake']}ms" for r in miss) or "none"
    braked = sum(1 for r in miss if r["fallback"] == 1 and r["brake"] >= 0)
    out = (f"{head}: {items} | braked by another layer {braked} of {len(miss)} | COVERAGE count over a fixed grid of fault "
           f"instants: no miss-rate bound is printed (not a sample; this row only, not pooled, not in any PASS count)")
    for r in miss:
        fields = " ".join(f"{k}={r[k]}" for k in MKEYS if k in r)
        out += f"\n   MISS boot{r['boot']} trial {r['trial']}: {fields + ' | ' if fields else ''}{miss_hint(r)}"
    return out


def phase_finding(rs):
    have = [r for r in rs if r["phase_ms"] >= 0 and r["brake"] >= 0]
    if not rs or len(have) < TH["phase_avail_min"] * len(rs):
        return f"FINDING POLL-PHASE INCONCLUSIVE: phase known in {len(have)} of {len(rs)} gate_kill trials"
    res = [r["brake"] - (TICK - r["phase_ms"]) for r in have]
    share = sum(abs(x) <= TH["phase_tol_ms"] for x in res) / len(res)
    xs, ys = [r["phase_ms"] for r in have], [r["brake"] for r in have]
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx, syy = sum((x - mx) ** 2 for x in xs), sum((y - my) ** 2 for y in ys)
    corr = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else float("nan")
    hist = [sum(1 for x in xs if x == i) for i in range(TICK)]
    verdict = "EXPLAINED BY THE POLL PHASE" if share >= TH["phase_share_min"] else "NOT EXPLAINED BY THE POLL PHASE"
    return (f"FINDING POLL-PHASE {verdict}: {share * 100:.0f}% of {len(res)} kills within +-{TH['phase_tol_ms']} ms of "
            f"({TICK} ms - phase); residual median {statistics.median(res):.1f} ms; Pearson r(phase, brake)={corr:.2f}; "
            f"kills per phase ms 0..9 {hist}, later {sum(1 for x in xs if x >= TICK)}")


def lease_table(measured_ms):
    print("LEASE arithmetic from the simulation constants (not a hazard analysis): latency L = lease + one control step;"
          " standstill after L + v/a; travel v*L + v^2/(2a)")
    print(f"  as built: lease {TTL} ms, v {V:.0f} mm/s, a {A:.0f} mm/s^2: stop within {TTL + TICK + V / A * 1000:.0f} ms "
          f"(deadline {DEADLINE}), travel {V * (TTL + TICK) / 1000 + V * V / (2 * A):.0f} mm (gap {GAP:.0f} mm)")
    for lease in (100, 200, 300, 500, 1000):
        lat = (lease + TICK) / 1000.0
        vmax = -A * lat + math.sqrt(A * A * lat * lat + 2 * A * GAP)
        print(f"  lease {lease:4d} ms: largest speed that still stops inside {GAP:.0f} mm = {vmax:.0f} mm/s")
    if measured_ms is not None:
        lat = measured_ms / 1000.0
        vmax = -A * lat + math.sqrt(A * A * lat * lat + 2 * A * GAP)
        print(f"  with the largest measured expiry-path onset->brake of this run ({measured_ms} ms): {vmax:.0f} mm/s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs")
    ap.add_argument("--boots", type=int, required=True)
    ap.add_argument("--trials", type=int, required=True)
    ap.add_argument("--aux-trials", type=int, default=18)
    ap.add_argument("--rows", nargs="*", default=["gate_kill", "gate_kill_expiry", "gate_hang", "load_gate_kill", "load_gate_kill_expiry"])
    ap.add_argument("--aux", nargs="*", default=["gate_stop", "gate_kill_nottl"])
    ap.add_argument("--y", nargs="*", default=[], help="round-3 rows as row:trials_per_boot")
    ap.add_argument("--nopol", action="store_true", help="do not require the secpol lines in serial.log")
    ap.add_argument("--flap-classes", action="store_true", help="require [PROCF] and print CHECK FLAP-CLASSES (round 7)")
    a = ap.parse_args()
    known = KILL + EXP + HANG + OFF
    try:
        yplan = {s.split(":")[0]: int(s.split(":")[1]) for s in a.y}
    except (IndexError, ValueError):
        sys.exit(f"FAIL --y wants row:trials, got {a.y}")
    bad_y = [r for r in yplan if r not in YALL]
    if bad_y or len(yplan) != len(a.y):
        sys.exit(f"FAIL unknown or repeated round-3 rows {bad_y or a.y}")
    unknown = [r for r in a.rows + a.aux if r not in known]
    if unknown:
        sys.exit(f"FAIL unknown rows {unknown}")
    per_boot = {r: a.trials for r in a.rows}
    per_boot.update({r: a.aux_trials for r in a.aux})
    per_boot.update(yplan)
    if not per_boot:
        sys.exit("FAIL no rows planned")
    root, problems, recs, loads = Path(a.runs), [], {r: [] for r in per_boot}, []
    for b in range(1, a.boots + 1):
        bdir = root / f"boot{b}"
        for key, rec in sorted(read_boot(bdir, per_boot, a.nopol, problems).items()):
            recs[key[0]].append(rec)
        lf = bdir / "host_load.json"
        loads.append(json.loads(lf.read_text(encoding="utf-8")).get("max_1min") if lf.is_file() else None)
    print(f"# brake_verify {root} boots={a.boots} trials={a.trials} aux_trials={a.aux_trials} thresholds={json.dumps(TH)}")
    print("CHECK T-DENOM", "PASS" if not problems else "FAIL", f"({len(problems)} problems)")
    for p in problems[:40]:
        print("  ", p)
    status = {}
    for row in per_boot:
        if row in YALL:
            st, flags, line = check_y(row, recs[row], a.boots * per_boot[row], a.nopol)
        else:
            st, flags, line = check_row(row, recs[row], a.boots * per_boot[row])
        status[row] = st
        print(f"CHECK ROW {row} {st} planned={a.boots * per_boot[row]} {line} [COVERAGE row: counts only]")
        for f in flags[:20]:
            print("  ", f)
        if len(flags) > 20:
            print(f"   ... {len(flags) - 20} more")
    if YFLAP in per_boot and (a.flap_classes or any("f_m2" in r for r in recs[YFLAP])):
        st, flags, line = check_flap_classes(recs[YFLAP], a.boots * per_boot[YFLAP])
        status["gate_flap_classes"] = st
        print(f"CHECK FLAP-CLASSES {st} planned={a.boots * per_boot[YFLAP]} {line} "
              f"(supplementary round-7 rule; the row verdict stays CHECK ROW {YFLAP} above; never pooled with it)")
        for f in flags[:20]:
            print("  ", f)
        if len(flags) > 20:
            print(f"   ... {len(flags) - 20} more")
    if status.get(YSTALL) == "PASS" and status.get(YFOLLOW) != "PASS":
        status[YSTALL] = "INCONCLUSIVE"
        print(f"NOTE {YSTALL} set to INCONCLUSIVE: its control {YFOLLOW} is {status.get(YFOLLOW, 'not planned')}")
    for kill, ctrl in (("gate_kill", "gate_kill_expiry"), ("load_gate_kill", "load_gate_kill_expiry")):
        if status.get(kill) == "PASS" and status.get(ctrl) == "PASS":
            k, c = [r["brake"] for r in recs[kill]], [r["brake"] for r in recs[ctrl]]
            print(f"RATIO {ctrl}/{kill}: worst/worst {min(c)}/{max(k)} = {min(c) / max(max(k), 1):.1f}; "
                  f"median/median {statistics.median(c)}/{statistics.median(k)} = {statistics.median(c) / max(statistics.median(k), 0.5):.1f}")
        elif kill in per_boot and ctrl in per_boot:
            print(f"RATIO {ctrl}/{kill}: not printed (a row did not pass)")
    if "gate_kill" in recs:
        print(phase_finding(recs["gate_kill"]))
    for row in per_boot:
        if row in DW_ROWS:
            print(miss_report(row, recs[row], a.boots * per_boot[row]))
    exp_like = [r["brake"] for row in EXP + HANG if row in recs for r in recs[row] if r["brake"] >= 0]
    lease_table(max(exp_like) if exp_like else None)
    print("HOST LOAD max 1-min average per boot (reported, no boot rejected):", loads)
    primary_fail = bool(problems) or any(v == "FAIL" for v in status.values())
    inconclusive = any(v == "INCONCLUSIVE" for v in status.values())
    overall = "FAIL" if primary_fail else ("INCONCLUSIVE" if inconclusive else "PASS")
    print("CHECK BRAKE-VERIFY", overall, json.dumps(status))
    return 1 if primary_fail else (2 if inconclusive else 0)


if __name__ == "__main__":
    sys.exit(main())
