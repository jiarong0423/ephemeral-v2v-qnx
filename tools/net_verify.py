#!/usr/bin/env python3
"""net_verify.py - D2: judge a run of run_brake_net.py (two QNX VMs) against thresholds fixed before any boot (2026-12-12).

Reads runs/<tag>/pair<k>/{a.serial.log,b.serial.log}.
Row net_echo (per pair): car B sent 500 datagrams to car A over io-sock UDP: lost <= 5, duplicates 0, the server saw FIN.
Row net_peer_stale (per trial): car A's gate is SIGKILLed in VM A; car B must fall back with reason peer_stale, with
  est = (B brake - B receive time of its last beacon) - (A kill time - A send time of that beacon)   in [380, 650] ms
  (each bracket is taken on ONE car's clock; the network delay of that beacon is not included),
  B's last beacon sent no later than 100 ms after the kill, A's own count of beacons after the kill ending <= 100 ms,
  no fallback before the onset, no entry without a permit. A trial is JUDGED only when the logs show the precondition
  (kill request delivered, >= 5 beacons before the onset, A's kill line with rc 0); >= 80 % of the planned trials must be judged.
What this does not show: radio, shared clocks, the 138 B frames or votes, secpol, car A's real position.
Exit: 0 PASS, 1 FAIL, 2 INCONCLUSIVE.
  net_verify.py runs/<tag> --pairs 4 --trials 18        net_verify.py --selftest
"""
import argparse
import json
import re
import statistics
import sys
import tempfile
from pathlib import Path

TH = {"echo_sent": 500, "echo_lost_max": 5, "est_min_ms": 380, "est_max_ms": 650, "stop_after_kill_max_ms": 100,
      "nrx_pre_min": 5, "judged_share_min": 0.80}
PROC = re.compile(r"\[PROC\]\s+(?:dev_)?net_peer_stale\s+\S+\s+trial\s+(\d+)\s.*?wo\(act/oracle\)\s+(\d+)/(\d+).*?"
                  r"fallback\s+(\d+)\s+\(([^)]*)\)\s+onset->brake\s+(-?\d+)\s+detect->safe\s+(-?\d+)\s+onset->safe\s+(-?\d+)")
POS = re.compile(r"pos entries/mismatch/wo\s+(\d+)/(\d+)/(\d+)")
PROCN = re.compile(r"\[PROCN\]\s+(?:dev_)?net_peer_stale\s+trial\s+(\d+)\s+(.*\S)")
KV = re.compile(r"(\w+)=(\S+)")
NKEYS = ("onset", "fb_at", "reason", "last_seq", "last_ts", "last_rx", "nrx_pre", "killreq", "sig_rc", "peer_ok",
         "peer_late", "peer_dup", "pre_fallback", "fallback")
START, END = "=== V2V MINI START ===", "=== V2V MINI END ==="


def kvs(line):
    return dict(KV.findall(line))


def read_pair(pdir, host):
    """Return a dict with everything the judge needs, plus 'problems'."""
    d = {"problems": [], "proc": {}, "procn": {}, "kill": {}, "post": {}, "echo": None, "srv": None, "iface": {},
         "imp_first": None}
    fa, fb = pdir / "a.serial.log", pdir / "b.serial.log"
    if not fa.is_file() or not fb.is_file():
        d["problems"].append(f"{pdir.name}: a.serial.log or b.serial.log missing")
        return d
    ta, tb = (f.read_text(encoding="utf-8", errors="replace") for f in (fa, fb))
    if not host:
        for name, text in (("A", ta), ("B", tb)):
            if text.count(START) != 1:
                d["problems"].append(f"{pdir.name}: car {name} did not boot exactly once")
        if END not in tb:
            d["problems"].append(f"{pdir.name}: car B has no end marker")
    for car, text in (("A", ta), ("B", tb)):
        m = re.search(r"\[NET\] car=" + car + r" car_if=(\S+)", text)
        d["iface"][car] = m[1] if m else None
    for line in ta.splitlines():
        if "NTX-KILL " in line:
            k = kvs(line)
            d["kill"][int(k["trial"])] = {x: int(k[x]) for x in ("at", "rc", "last_seq", "last_ts")}
        elif "NTX-POST " in line:
            k = kvs(line)
            d["post"][int(k["trial"])] = {"n": int(k["sent_after_kill"]), "last": int(k["last_after_ms"])}
        elif "NET-ECHO-SRV rx=" in line:
            d["srv"] = {x: int(v) for x, v in kvs(line).items()}
    for line in tb.splitlines():
        if "NET-ECHO sent=" in line:
            k = kvs(line)
            d["echo"] = {x: int(k[x]) for x in ("sent", "rcvd", "lost", "dup", "fin_ack")}
        m = re.search(r"\[NET\] rows impaired first=(\d+)", line)
        if m:
            d["imp_first"] = int(m[1])
        m = PROC.search(line)
        if m:
            pos = POS.search(line)
            d["proc"][int(m[1])] = {"wo": int(m[2]) + int(m[3]), "fallback": int(m[4]), "reason": m[5], "brake": int(m[6]),
                                    "safe": int(m[8]), "pos_bad": (int(pos[2]) + int(pos[3])) if pos else 0}
        m = PROCN.search(line)
        if m:
            toks = m[2].split()
            rec = dict(zip(toks[0::2], toks[1::2]))
            if len(toks) % 2 or any(k not in rec for k in NKEYS):
                d["problems"].append(f"{pdir.name}: unparsed [PROCN] trial {m[1]}")
                continue
            d["procn"][int(m[1])] = {k: (v if k == "reason" else int(v)) for k, v in rec.items()}
    return d


def judge_echo(d, host):
    if host:
        return "SKIPPED", "host rehearsal"
    if d["iface"].get("A") in (None, "ABSENT") or d["iface"].get("B") in (None, "ABSENT"):
        return "INCONCLUSIVE", f"car interface A={d['iface'].get('A')} B={d['iface'].get('B')}"
    e, s = d["echo"], d["srv"]
    if e is None:
        return "INCONCLUSIVE", "no NET-ECHO line"
    line = f"sent={e['sent']} rcvd={e['rcvd']} lost={e['lost']} dup={e['dup']} fin_ack={e['fin_ack']} server_fin={s['fin'] if s else '?'}"
    ok = (e["sent"] == TH["echo_sent"] and e["lost"] <= TH["echo_lost_max"] and e["dup"] == 0 and e["fin_ack"] == 1
          and s is not None and s.get("fin") == 1)
    return ("PASS" if ok else "FAIL"), line


def judge_trial(t, d):
    """Return (state, text): state in judged-ok / flag / not-judged / missing."""
    p, n = d["proc"].get(t), d["procn"].get(t)
    if p is None or n is None:
        return "missing", "no [PROC] / [PROCN] line"
    k = d["kill"].get(t)
    if n["sig_rc"] != 0 or n["killreq"] < 1:
        return "not-judged", "kill request not sent"
    if k is None or k["rc"] != 0:
        return "not-judged", "car A shows no successful kill for this trial"
    if n["nrx_pre"] < TH["nrx_pre_min"]:
        return "not-judged", f"only {n['nrx_pre']} beacons before the onset"
    flags = []
    if n["pre_fallback"] != 0:
        flags.append(f"{n['pre_fallback']} fallback(s) before the onset")
    if p["wo"] or p["pos_bad"]:
        flags.append("entry without permit / oracle mismatch")
    if p["fallback"] != 1 or p["brake"] < 0:
        flags.append(f"not braked (fallback {p['fallback']}, onset->brake {p['brake']})")
        return "flag", "; ".join(flags)
    if p["reason"] != "peer_stale":
        flags.append(f"reason {p['reason']}")
    if n["last_rx"] < 0 or n["fb_at"] <= 0:
        flags.append("no last beacon / brake stamp")
        return "flag", "; ".join(flags)
    est = (n["fb_at"] - n["last_rx"]) - (k["at"] - n["last_ts"])
    if not TH["est_min_ms"] <= est <= TH["est_max_ms"]:
        flags.append(f"est {est} ms outside [{TH['est_min_ms']}, {TH['est_max_ms']}]")
    if n["last_ts"] - k["at"] > TH["stop_after_kill_max_ms"]:
        flags.append(f"B's last beacon was sent {n['last_ts'] - k['at']} ms after the kill")
    post = d["post"].get(t)
    if post is not None and post["last"] > TH["stop_after_kill_max_ms"]:
        flags.append(f"car A kept beaconing {post['last']} ms after the kill ({post['n']} beacons)")
    if flags:
        return "flag", "; ".join(flags)
    return "judged-ok", est


def run(a, out=print):
    root, host = Path(a.runs), a.host_rehearsal
    planned = a.pairs * a.trials
    problems, echo, flags, notes, ests, brakes = [], [], [], {}, [], []
    missing = dup_imp = imp_trials = late = 0
    out(f"# net_verify {root} pairs={a.pairs} trials={a.trials} host_rehearsal={host} thresholds={json.dumps(TH)}")
    for k in range(1, a.pairs + 1):
        d = read_pair(root / f"pair{k}", host)
        problems += d["problems"]
        st, line = judge_echo(d, host)
        echo.append(st)
        out(f"CHECK ROW net_echo pair{k} {st} {line}")
        runnable = st in ("PASS", "SKIPPED")
        for t in range(a.trials):
            state, text = judge_trial(t, d)
            if state == "missing":
                if runnable and not d["problems"]:
                    missing += 1
                    problems.append(f"pair{k}: planned trial {t} missing ({text})")
                else:
                    notes["row_not_run"] = notes.get("row_not_run", 0) + 1
                continue
            n = d["procn"][t]
            late += max(n["peer_late"], 0)
            if d["imp_first"] is not None and t >= d["imp_first"]:
                imp_trials += 1
                dup_imp += n["peer_dup"]
            if state == "not-judged":
                notes[text] = notes.get(text, 0) + 1
            elif state == "flag":
                flags.append(f"pair{k} trial {t}: {text}")
            else:
                ests.append(text)
                brakes.append(d["proc"][t]["brake"])
    judged = len(ests) + len(flags)
    line = (f"planned={planned} judged={judged} ({100 * judged / planned if planned else 0:.0f}%, need "
            f"{TH['judged_share_min'] * 100:.0f}%) ok={len(ests)} flagged={len(flags)} not_judged={dict(sorted(notes.items()))}")
    if ests:
        line += (f" | est_ms median={statistics.median(ests):.0f} min={min(ests)} max={max(ests)}"
                 f" | harness onset->brake ms median={statistics.median(brakes):.0f} max={max(brakes)} (includes the request's way to car A)")
    if flags or missing:
        stale = "FAIL"
    elif planned and judged >= TH["judged_share_min"] * planned:
        stale = "PASS"
    else:
        stale = "INCONCLUSIVE"
    out(f"CHECK T-DENOM {'PASS' if not problems else 'FAIL'} ({len(problems)} problems)")
    for p in problems[:20]:
        out("   " + p)
    out(f"CHECK ROW net_peer_stale {stale} {line}")
    for f in flags[:20]:
        out("   " + f)
    if imp_trials:
        out(f"FINDING NET-REPLAY {'EXERCISED' if dup_imp > 0 else 'NOT EXERCISED'}: car B's gate refused {dup_imp} duplicated or "
            f"reordered frames as 'dup' in {imp_trials} impaired trials (injected in B's receiver, after the real network); "
            f"frames refused as late over all trials: {late}")
    echo_fail = any(s == "FAIL" for s in echo)
    echo_inc = any(s == "INCONCLUSIVE" for s in echo)
    if problems or echo_fail or stale == "FAIL":
        status = "FAIL"
    elif echo_inc or stale == "INCONCLUSIVE":
        status = "INCONCLUSIVE"
    else:
        status = "PASS"
    out(f"CHECK NET-VERIFY {status} " + json.dumps({"net_echo": echo, "net_peer_stale": stale}))
    return {"PASS": 0, "FAIL": 1, "INCONCLUSIVE": 2}[status]


# ---------------------------------------------------------------- selftest (synthetic logs only)
def synth_pair(root, trials, mods=None, iface="vtnet1", lost=0):
    mods = mods or {}
    a = [START, f"[NET] car=A car_if={iface} ip=10.77.0.1 addr_lines=1 programs=3"]
    b = [START, f"[NET] car=B car_if={iface} ip=10.77.0.2 addr_lines=1 programs=3"]
    if iface != "ABSENT":
        a.append("NET-ECHO-SRV rx=500 hello=2 bad=0 fin=1")
        b.append(f"NET-ECHO sent=500 rcvd={500 - lost} lost={lost} dup=0 bad=0 fin_ack=1 rtt_ms_max=3 hello=1")
        b.append(f"[NET] rows impaired first={trials // 2} n={trials - trials // 2} drop=10 dup=10 reorder=10")
        for t in range(trials):
            m = mods.get(t, {})
            kill, fb = 100000 + 9000 * t, 5520 + 9000 * t + m.get("extra", 0)
            reason = m.get("reason", "peer_stale")
            if not m.get("no_kill"):
                a.append(f"[neta] t={kill} NTX-KILL trial={t} at={kill} rc=0 errno=0 last_seq=50 last_ts={kill - 10} gate_pid=77")
                a.append(f"[neta] t={kill + 1500} NTX-POST trial={t} sent_after_kill={1 if m.get('late') else 0} "
                         f"last_after_ms={m.get('late', -1)}")
            b.append(f"[PROC] net_peer_stale        N/stale   trial {t} should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 "
                     f"fallback 1 ({reason}) onset->brake {fb - 5000 - 9000 * t} detect->safe 300 onset->safe 830 accepted 20 "
                     f"pos entries/mismatch/wo 1/0/0 kin 400")
            b.append(f"[PROCN] net_peer_stale trial {t} onset {5000 + 9000 * t} fb_at {fb} reason {reason} last_seq 50 "
                     f"last_ts {kill - 10} last_rx {5005 + 9000 * t} nrx_pre 80 killreq {0 if m.get('no_kill') else 1} sig_rc 0 "
                     f"peer_ok 80 peer_late 0 peer_dup {3 if t >= trials // 2 else 0} pre_fallback 0 fallback 1")
    a += ["[NET] A done", END]
    b += ["[NET] B done", END]
    pdir = Path(root) / "pair1"
    pdir.mkdir(parents=True)
    (pdir / "a.serial.log").write_text("\n".join(a) + "\n", encoding="utf-8")
    (pdir / "b.serial.log").write_text("\n".join(b) + "\n", encoding="utf-8")


def selftest():
    cases = [
        ("good", {}, 0, "CHECK NET-VERIFY PASS"),
        ("wrong_reason", {"mods": {3: {"reason": "permit_expired"}}}, 1, "reason permit_expired"),
        ("est_too_long", {"mods": {2: {"extra": 400}}}, 1, "est 905 ms"),
        ("a_kept_beaconing", {"mods": {1: {"late": 400}}}, 1, "kept beaconing 400 ms"),
        ("interface_absent", {"iface": "ABSENT"}, 2, "CHECK NET-VERIFY INCONCLUSIVE"),
        ("echo_loss", {"lost": 40}, 1, "CHECK ROW net_echo pair1 FAIL"),
        ("half_not_judged", {"mods": {t: {"no_kill": True} for t in range(4)}}, 2, "CHECK ROW net_peer_stale INCONCLUSIVE"),
    ]
    bad = 0
    for name, kw, want, needle in cases:
        with tempfile.TemporaryDirectory() as tmp:
            synth_pair(tmp, 8, **kw)
            got = []
            code = run(argparse.Namespace(runs=tmp, pairs=1, trials=8, host_rehearsal=False), got.append)
            found = any(needle in line for line in got)
            ok = code == want and found
            print(f"case {name}: exit {code} (want {want}), needle {'found' if found else 'MISSING'}: {'PASS' if ok else 'FAIL'}")
            bad += not ok
    print("NET-VERIFY SELFTEST FAIL" if bad else f"NET-VERIFY SELFTEST ALL PASS ({len(cases)} cases)")
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="?")
    ap.add_argument("--pairs", type=int, default=1)
    ap.add_argument("--trials", type=int, default=4)
    ap.add_argument("--host-rehearsal", action="store_true", help="logs of scripts/j24_round4_host_rehearsal.sh: no boot marks, no echo row")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.runs:
        ap.error("runs directory missing")
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
