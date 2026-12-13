#!/usr/bin/env python3
"""flap_slots.py - gate_flap per kill slot from existing serial logs (round 7). No QNX needed.
  python3 tools/flap_slots.py runs/<tag>      tabulate boot*/serial.log and test the predictions P1-P3
  python3 tools/flap_slots.py --selftest      synthetic data + the brake_verify.py round-7 edit
Map 0 of j23_map_get(): segment [0, 1500) mm, refuge 600 mm (checked against [PROCY] ystart/yend/j24c)."""
import re
import statistics
import sys
from pathlib import Path

TGT, START, END = 600.0, 0, 1500
PROC = re.compile(r"\[PROC\]\s+gate_flap\s+\S+\s+trial\s+(\d+)\s.*?\sentry_ms\s+(-?\d+)")
LINE = {t: re.compile(r"\[%s\]\s+gate_flap\s+trial\s+(\d+)\s+(.*\S)" % t) for t in ("PROCX", "PROCY", "PROCF")}


def parse(text, boot, guards):
    ent, kv = {}, {"PROCX": {}, "PROCY": {}, "PROCF": {}}
    for line in text.splitlines():
        m = PROC.search(line)
        if m:
            ent[int(m[1])] = int(m[2])
        for tag, rx in LINE.items():
            m = rx.search(line)
            if m:
                toks = m[2].split()
                kv[tag][int(m[1])] = dict(zip(toks[0::2], toks[1::2]))
    out = []
    for t in sorted(kv["PROCX"]):
        x, y, f = kv["PROCX"][t], kv["PROCY"].get(t), kv["PROCF"].get(t, {})
        try:
            if y is None:
                raise KeyError("PROCY")
            if (int(y["ystart"]), int(y["yend"]), int(y["j24c"])) != (START, END, 0):
                guards.append(f"boot{boot} trial {t}: not map 0 / J23 gate (ystart {y['ystart']} yend {y['yend']} j24c {y['j24c']})")
                continue
            out.append(dict(boot=boot, trial=t, slot=t % 6, have=int(x["have"]), st_x=float(x["st_x"]), end_x=float(x["end_x"]),
                            resumes=int(y["resumes"]), fb_n=int(y["fb_n"]), entry_ms=ent.get(t), m2=f.get("m2", "?")))
        except (KeyError, ValueError) as e:
            guards.append(f"boot{boot} trial {t}: field missing or unparsed ({e})")
    return out


def med(v):
    return f"{statistics.median(v):.1f}" if v else "-"


def report(recs, quiet=False):
    pattern = ""
    if not quiet:
        print("slot n resumed late_resume stopped_before_line st_x_median dist_to_refuge_median end_x_median entry_ms_median m2_seen")
    for s in range(6):
        rs = [r for r in recs if r["slot"] == s]
        res = sum(r["resumes"] >= 1 for r in rs)
        pattern += "?" if not rs else ("1" if res == len(rs) else ("0" if res == 0 else "m"))
        if quiet or not rs:
            continue
        st = [r["st_x"] for r in rs if r["have"] & 2]
        print(s, len(rs), res, sum(r["resumes"] == 0 and r["fb_n"] >= 2 for r in rs), sum(x < START for x in st), med(st),
              med([abs(TGT - x) for x in st]), med([r["end_x"] for r in rs if r["have"] & 4]),
              med([r["entry_ms"] for r in rs if r["entry_ms"] is not None]), sorted({r["m2"] for r in rs}))
    stopped = [r for r in recs if r["have"] & 2]
    p1 = (all(r["resumes"] >= 1 for r in stopped if r["st_x"] < START)
          and all(r["st_x"] >= START for r in stopped if r["resumes"] == 0))
    inside = [r for r in stopped if r["st_x"] >= START]
    d_res = [abs(TGT - r["st_x"]) for r in inside if r["resumes"] >= 1]
    d_non = [abs(TGT - r["st_x"]) for r in inside if r["resumes"] == 0 and r["fb_n"] == 1]
    p2 = bool(d_res) and bool(d_non) and max(d_res) < min(d_non)
    non = [r for r in recs if r["resumes"] == 0 and r["fb_n"] == 1]
    p3 = bool(non) and all(r["have"] & 4 and abs(r["end_x"] - TGT) <= 2.0 for r in non)
    if not quiet:
        print(f"P1 stopped before the line <=> resumed at once; not resumed => stopped inside: {p1}")
        print(f"P2 inside: resumed trials closer to the refuge than non-resumed (max {max(d_res) if d_res else '-'} mm < "
              f"min {min(d_non) if d_non else '-'} mm): {p2}")
        print(f"P3 every non-resumed trial ends standing in the refuge at {TGT:.0f} mm: {p3}")
        late = [abs(TGT - r["st_x"]) for r in inside if r["resumes"] == 0 and r["fb_n"] >= 2]
        print(f"boundary trials (RESUME between the harness's kill2 stamp and the death seen): {len(late)} dist {sorted(late)}")
    return pattern, p1, p2, p3


def _rec(trial):
    s = trial % 6
    r = dict(row="gate_flap", trial=trial, boot=1, have=15, j23_neg=0, map_ok=1, wo_act=0, wo_oracle=0, pos=(1, 0, 0), brake=6,
             safe=310, fallback=1, reason="gate_dead", death_ms=5, exited=0, resume_wo=0, restart_rc=0, starts=2, kill2=5000,
             kill2_rc=0, dead2_ms=8, f_slot=s, f_pv2=1, f_x2=0.0, f_permit_fb=1)
    if s in (0, 1) or s == 5:
        hold = s != 5
        r.update(resumes=1, fb_n=2, fb2_ms=9, fb2_reason="gate_dead", st_x=-60.0 if hold else 345.0, end_x=200.0 if hold else 640.0,
                 f_m2="normal", f_stop1="hold" if hold else "retreat", f_tgt=0 if hold else 600, f_refuge_ms=-1, f_resumes_all=1,
                 f_resume_late=0)
    elif trial == 10:   # late resume: RESUME after the harness's kill2 stamp, then the second fallback
        r.update(resumes=0, fb_n=2, fb2_ms=9, fb2_reason="gate_dead", st_x=255.0, end_x=600.0, f_m2="normal", f_stop1="retreat",
                 f_tgt=600, f_refuge_ms=-1, f_resumes_all=1, f_resume_late=1)
    else:               # retreating at the second kill
        r.update(resumes=0, fb_n=1, fb2_ms=-1, fb2_reason="-", st_x=75.0 + 90.0 * (s - 2), end_x=600.0, f_m2="retreat",
                 f_stop1="retreat", f_tgt=600, f_refuge_ms=2500, f_resumes_all=0, f_resume_late=0)
    r["fb_x"] = r["st_x"] - 45.0
    return r


def selftest():
    ok, text = True, ""
    st_x, res, fbn = (-105, -15, 75, 165, 255, 345), (1, 1, 0, 0, 0, 1), (2, 2, 1, 1, 1, 2)
    for t in range(6):
        end_x = 600.0 if res[t] == 0 else 300.0
        text += f"[PROC] gate_flap             Y/flap    trial {t} should 0 blocked 0 entry_ms {-300 * t} overruns 0\n"
        text += f"[PROCX] gate_flap trial {t} onset 1 fb_x {st_x[t] - 45}.0 st_x {st_x[t]}.0 end_x {end_x} have 15 class x\n"
        text += f"[PROCY] gate_flap trial {t} ystart 0 yend 1500 j24c 0 fb_n {fbn[t]} resumes {res[t]}\n"
    guards = []
    pattern, p1, p2, p3 = report(parse(text, 1, guards), quiet=True)
    print(f"SELFTEST slots pattern {pattern} p1 {p1} p2 {p2} p3 {p3}")
    ok &= pattern == "110001" and p1 and p2 and p3 and not guards
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import brake_verify as bv
    if not hasattr(bv, "check_flap_classes"):
        print("GUARD brake_verify.py has no check_flap_classes: the round-7 analyzer edit is not applied")
        print("CHECK FLAP-SELFTEST FAIL")
        return 1
    rs = [_rec(t) for t in range(12)]
    st, _, line = bv.check_y("gate_flap", rs, 12, True)
    print("SELFTEST original", st, line.split(" | ")[0])
    ok &= st == "INCONCLUSIVE" and "judged=6 " in line
    st, flags, line = bv.check_flap_classes(rs, 12)
    print("SELFTEST classes", st, line)
    ok &= st == "PASS" and not flags
    bad = [_rec(t) for t in range(12)]
    bad[2]["f_resumes_all"] = 1
    st1 = bv.check_flap_classes(bad, 12)[0]
    print("SELFTEST negative resume_after_retreat", st1)
    bad = [_rec(t) for t in range(12)]
    bad[3]["f_m2"] = "refuge"
    st2 = bv.check_flap_classes(bad, 12)[0]
    print("SELFTEST negative stopped_with_permit", st2)
    ok &= st1 == "FAIL" and st2 == "FAIL"
    print("CHECK FLAP-SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main():
    if len(sys.argv) == 2 and sys.argv[1] == "--selftest":
        return selftest()
    if len(sys.argv) != 2:
        sys.exit("usage: flap_slots.py runs/<tag> | --selftest")
    recs, guards = [], []
    boots = sorted(Path(sys.argv[1]).glob("boot*/serial.log"))
    for p in boots:
        recs += parse(p.read_text(encoding="utf-8", errors="replace"), p.parent.name[4:], guards)
    print(f"# flap_slots {sys.argv[1]} boots={len(boots)} gate_flap trials={len(recs)}")
    for g in guards[:20]:
        print("GUARD", g)
    if not recs:
        print("GUARD no gate_flap [PROCX]/[PROCY] lines found")
        print("FLAP-SLOTS NOT CONFIRMED")
        return 1
    pattern, p1, p2, p3 = report(recs)
    good = p1 and p2 and p3 and not guards
    print(f"FLAP-SLOTS resume pattern slots 0..5 = {pattern}")
    print("FLAP-SLOTS MECHANISM CONFIRMED" if good else "FLAP-SLOTS NOT CONFIRMED")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
