#!/usr/bin/env python3
"""trace_decode.py - D1: judge the row gate_kill_traced of run_brake_trace.py (thresholds fixed 2026-12-12, before any boot).

Per boot it reads runs/<tag>/boot<k>/serial.log: the [PROC] and [PROCT] lines of every planned trial and the kernel trace
of that trial as dumped by kevdump (tag T<trial>). Each dump is checked (CRC-32 per line and per file), written to
boot<k>/trace/T<n>.kev and decoded by the SDK's traceprinter inside the linux/amd64 container (--printer docker), then
the kernel timestamps of the user markers J24TKILL (harness, before kill()), J24TDEAD (actuation saw the death) and
J24TBRAK (the control step that started the brake) and of the gate's death events are compared with the harness value.
A trial whose trace is missing, over budget, corrupt, not decodable, without the markers, without buffer sequence lines
or with a gap in them is INCONCLUSIVE and never counts as agreement.
The traceprinter text format is an ASSUMPTION (see parse_trace); --probe prints sample lines of the first decoded trace.
Exit: 0 PASS, 1 FAIL, 2 INCONCLUSIVE.   QEMU TCG, relative timings; not a bound, not a certification.

  trace_decode.py runs/<tag> --boots 3 --trials 18 [--probe]
  trace_decode.py --extract-check DUMP.txt TAG ORIGINAL      (kevdump.c <-> this decoder, host only)
  trace_decode.py --selftest
"""
import argparse
import base64
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

TH = {"agree_ms": 3.0, "agree_share": 0.90, "mismatch_share": 0.10, "harness_brake_max_ms": 100,
      "pollwait_ratio": 0.50, "pollwait_min_n": 10}
ROW = "gate_kill_traced"
MARK = {"KILL": ("J24TKILL", 771), "KDON": ("J24TKDON", 774), "DEAD": ("J24TDEAD", 772), "BRAK": ("J24TBRAK", 773)}
HOME = Path.home()
DEFAULT_SDP = Path(os.environ.get("QNX_SDP", "/opt/qnx800"))

BEGIN = re.compile(r"^KEVDUMP BEGIN tag=(\S+) size=(\d+) raw=(\d+)")
KD = re.compile(r"^KD (\S+) (\d+) ([0-9a-f]{8}) ([A-Za-z0-9+/=]+)$")
END = re.compile(r"^KEVDUMP END tag=(\S+) size=(\d+) lines=(\d+) crc32=([0-9a-f]{8})")
SKIP = re.compile(r"^KEVDUMP SKIP tag=(\S+) size=(-?\d+) max=(\d+) reason=(\S+)")
PROC = re.compile(r"\[PROC\]\s+" + ROW + r"\s+\S+\s+trial\s+(\d+)\s.*?fallback\s+(\d+)\s+\(([^)]*)\)\s+onset->brake\s+(-?\d+)")
PROCT = re.compile(r"\[PROCT\]\s+" + ROW + r"\s+trial\s+(\d+)\s+(.*\S)")
EV = re.compile(r"^t:0x([0-9a-fA-F]+)\s+CPU:(\d+)\s+(.*)$")


def py_dump(tag, data, raw=57):
    """The kevdump.c format, written by Python (selftest and cross-check)."""
    lines = [f"KEVDUMP BEGIN tag={tag} size={len(data)} raw={raw}"]
    for i in range(0, len(data), raw):
        chunk = data[i:i + raw]
        lines.append(f"KD {tag} {i // raw} {zlib.crc32(chunk):08x} {base64.b64encode(chunk).decode()}")
    lines.append(f"KEVDUMP END tag={tag} size={len(data)} lines={len(lines) - 1} crc32={zlib.crc32(data):08x}")
    return "\n".join(lines) + "\n"


def scan_lines(lines):
    """One pass over a serial log. Returns (dumps {tag: (bytes|None, reason)}, proc {trial: dict}, proct {trial: dict})."""
    dumps, proc, proct, cur = {}, {}, {}, None
    for line in lines:
        line = line.strip()
        if line.startswith("KD "):
            if cur is None:
                continue
            m = KD.match(line)
            if not m:
                if line.startswith(f"KD {cur['tag']} "):
                    cur["bad"] = cur["bad"] or "dump_line_corrupt"
                continue
            if m[1] != cur["tag"] or cur["bad"]:
                continue
            if int(m[2]) != len(cur["parts"]):
                cur["bad"] = "dump_line_missing"
                continue
            try:
                raw = base64.b64decode(m[4], validate=True)
            except ValueError:
                cur["bad"] = "dump_line_corrupt"
                continue
            if f"{zlib.crc32(raw):08x}" != m[3]:
                cur["bad"] = "dump_line_corrupt"
                continue
            cur["parts"].append(raw)
            cur["crc"] = zlib.crc32(raw, cur["crc"])
            continue
        if line.startswith("KEVDUMP "):
            m = SKIP.match(line)
            if m:
                dumps[m[1]] = (None, f"dump_skipped_{m[4]}_size_{m[2]}")
                continue
            m = BEGIN.match(line)
            if m:
                cur = {"tag": m[1], "size": int(m[2]), "parts": [], "crc": 0, "bad": None}
                dumps[m[1]] = (None, "dump_truncated")
                continue
            m = END.match(line)
            if m and cur is not None and m[1] == cur["tag"]:
                data = b"".join(cur["parts"])
                if cur["bad"]:
                    dumps[cur["tag"]] = (None, cur["bad"])
                elif (len(data) != cur["size"] or int(m[2]) != len(data) or int(m[3]) != len(cur["parts"])
                      or f"{cur['crc']:08x}" != m[4]):
                    dumps[cur["tag"]] = (None, "dump_checksum")
                else:
                    dumps[cur["tag"]] = (data, "ok")
                cur = None
            continue
        if "[PROC" not in line:
            continue
        m = PROC.search(line)
        if m:
            proc[int(m[1])] = {"fallback": int(m[2]), "reason": m[3], "brake": int(m[4])}
            continue
        m = PROCT.search(line)
        if m:
            toks = m[2].split()
            proct[int(m[1])] = dict(zip(toks[0::2], toks[1::2]))
    return dumps, proc, proct


def scan_serial(path):
    with open(path, encoding="utf-8", errors="replace") as handle:
        return scan_lines(handle)


def parse_trace(text):
    """ASSUMED traceprinter text: header 'CYCLES_PER_SEC:: N', event lines 't:0x<hex> CPU:nn <class>:<event> ...',
    continuation lines without 't:', 'CONTROL: BUFFER sequence = N', 'CONTROL :TIME msb:0x<hex>'.
    Returns (cycles_per_sec|None, [(timestamp, text)], [buffer sequence numbers])."""
    cps, events, seqs, msb, last = None, [], [], 0, None
    for raw in text.splitlines():
        m = EV.match(raw.strip())
        if not m:
            c = re.search(r"CYCLES_PER_SEC::\s*(\d+)", raw)
            if c:
                cps = int(c[1])
            elif events and raw.strip():
                events[-1][1] += " " + raw.strip()
            continue
        body = m[3]
        if len(m[1]) > 8:                       # a full 64-bit stamp
            stamp = int(m[1], 16)
        else:
            lsb = int(m[1], 16)
            tm = re.search(r"msb:0x([0-9a-fA-F]+)", body)
            use = msb
            if "TIME" in body and tm:
                msb = use = int(tm[1], 16)
            elif last is not None and lsb + (1 << 31) < last:
                msb += 1                        # the 32-bit part wrapped between two TIME events
                use = msb
            elif last is not None and lsb > last + (1 << 31):
                use = msb - 1                   # a late event of the period before the wrap
            if use == msb:
                last = lsb
            stamp = (use << 32) | lsb
        s = re.search(r"BUFFER\s+sequence\s*=\s*(\d+)", body)
        if s:
            seqs.append(int(s[1]))
        events.append([stamp, body])
    return cps, events, seqs


def marker_times(events, name):
    text, code = MARK[name]
    code_re = re.compile(rf"EVENT:{code}\b")
    return sorted(t for t, b in events if "USREVENT" in b and (text in b or code_re.search(b)))


def first_after(times, t0):
    for t in times:
        if t >= t0:
            return t
    return None


def analyse(text, x):
    """Return {'why': reason} (inconclusive) or the decomposition in ms."""
    cps, events, seqs = parse_trace(text)
    if not events:
        return {"why": "no_event_lines"}
    if not seqs:
        return {"why": "no_buffer_sequence_lines"}
    if len(set(seqs)) != max(seqs) - min(seqs) + 1:
        return {"why": "trace_overflow_buffer_gap"}
    try:
        proct_cps = int(x.get("cps", "0"))
        gate, act = int(x.get("gate_pid", "0")), int(x.get("act_pid", "0"))
    except ValueError:
        return {"why": "bad_PROCT_fields"}
    cps_note = ""
    if cps is None:
        cps, cps_note = proct_cps, "cps_from_PROCT"
    elif proct_cps and proct_cps != cps:
        cps_note = f"cps_header_{cps}_PROCT_{proct_cps}"
    if not cps:
        return {"why": "no_cycles_per_sec"}
    kills = marker_times(events, "KILL")
    if not kills:
        return {"why": f"no_kill_marker(mark_rc={x.get('mark_rc', '?')},errno={x.get('mark_errno', '?')})"}
    if len(kills) > 1:
        return {"why": "several_kill_markers"}
    t_kill = kills[0]
    t_brak = first_after(marker_times(events, "BRAK"), t_kill)
    if t_brak is None:
        return {"why": f"no_brake_marker(act_mark_failed={x.get('act_mark_failed', '?')})"}
    t_dead = first_after(marker_times(events, "DEAD"), t_kill)
    if t_dead is not None and t_dead > t_brak:
        return {"why": "marker_order"}
    gate_re, act_re = re.compile(rf"pid:{gate}\b"), re.compile(rf"pid:{act}\b")
    gone = sorted(t for t, b in events if t >= t_kill and gate_re.search(b)
                  and any(k in b for k in ("THDEAD", "THDESTROY", "PROCDESTROY")))
    pulses = sorted((t, b.split()[1] if len(b.split()) > 1 else "?") for t, b in events
                    if t >= t_kill and "PULSE" in b and (act_re.search(b) or gate_re.search(b)))

    def ms(a, b):
        return None if a is None or b is None else (b - a) * 1000.0 / cps

    t_gone = gone[0] if gone else None
    return {"kill_to_brake": ms(t_kill, t_brak), "kill_to_gone": ms(t_kill, t_gone),
            "gone_to_seen": ms(t_gone, t_dead), "seen_to_brake": ms(t_dead, t_brak),
            "kill_to_pulse": ms(t_kill, pulses[0][0]) if pulses else None,
            "pulse_name": pulses[0][1] if pulses else "-", "events": len(events), "cps": cps, "cps_note": cps_note}


def run_printer(tdir, a):
    """Decode every *.kev of tdir to *.txt. Returns None or an error string."""
    kevs = sorted(tdir.glob("*.kev"))
    if not kevs:
        return None
    if a.printer == "cat":                       # selftest: the dumped bytes already are traceprinter text
        for kev in kevs:
            shutil.copyfile(kev, kev.with_suffix(".txt"))
        return None
    if not Path(a.sdp, "qnxsdp-env.sh").is_file():
        return f"SDP not found at {a.sdp}"
    script = ("source /workspace/qnx800/qnxsdp-env.sh >/dev/null 2>&1; "
              "command -v traceprinter >/dev/null 2>&1 || { echo NO_TRACEPRINTER; exit 9; }; cd /w; "
              "for f in *.kev; do traceprinter -f \"$f\" > \"${f%.kev}.txt\" 2> \"${f%.kev}.err\" || echo \"PRINTER_RC $f $?\"; done")
    cmd = ["docker", "run", "--rm", "--platform", "linux/amd64", "-v", f"{a.sdp}:/workspace/qnx800:ro",
           "-v", f"{a.licence_volume}:/root/.qnx", "-v", f"{tdir.resolve()}:/w", a.image, "bash", "-c", script]
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
    except (OSError, subprocess.TimeoutExpired) as error:
        return f"docker: {error}"
    if done.returncode != 0:
        return f"container rc={done.returncode} {(done.stdout + done.stderr).strip()[:160]}"
    return None


def fmt(v):
    return "-" if v is None else f"{v:.2f}"


def probe(tdir, out):
    txts = sorted(tdir.glob("*.txt"))
    if not txts:
        out("PROBE no decoded trace text found")
        return
    lines = txts[0].read_text(encoding="utf-8", errors="replace").splitlines()
    out(f"PROBE {txts[0]} lines={len(lines)}")
    for title, test, limit in (("head", lambda l: True, 12), ("CYCLES", lambda l: "CYCLES" in l, 2),
                               ("USREVENT", lambda l: "USREVENT" in l, 6), ("BUFFER", lambda l: "BUFFER" in l, 3),
                               ("PULSE", lambda l: "PULSE" in l, 6),
                               ("death", lambda l: "THDEAD" in l or "DESTROY" in l, 4)):
        hits = [l for l in lines if test(l)][:limit]
        out(f"PROBE {title}: {len(hits)} shown")
        for l in hits:
            out("   | " + l[:200])


def run(a, out=print):
    root, planned = Path(a.runs), a.boots * a.trials
    recs, problems = [], []
    out(f"# trace_decode {root} boots={a.boots} trials={a.trials} printer={a.printer} thresholds={TH}")
    for b in range(1, a.boots + 1):
        bdir = root / f"boot{b}"
        serial = bdir / "serial.log"
        if not serial.is_file():
            problems.append(f"boot{b}: serial.log missing")
            continue
        dumps, proc, proct = scan_serial(serial)
        tdir = bdir / "trace"
        tdir.mkdir(exist_ok=True)
        for old in list(tdir.glob("T*.kev")) + list(tdir.glob("T*.txt")) + list(tdir.glob("T*.err")):
            old.unlink()
        for t in range(a.trials):
            d = dumps.get(f"T{t}")
            if d is not None and d[0] is not None:
                (tdir / f"T{t}.kev").write_bytes(d[0])
        perr = run_printer(tdir, a)
        if perr:
            out(f"NOTE boot{b}: trace printer failed: {perr}")
        if a.probe and b == 1:
            probe(tdir, out)
        for t in range(a.trials):
            if t not in proc or t not in proct:
                problems.append(f"boot{b}: planned trial {t} has no [PROC] / [PROCT] line")
                continue
            p, x = proc[t], proct[t]
            rec = {"boot": b, "trial": t, "harness_ms": p["brake"], "how": x.get("how", "?"),
                   "harness_ok": p["fallback"] == 1 and p["reason"] == "gate_dead"
                   and 0 <= p["brake"] <= TH["harness_brake_max_ms"], "reason": p["reason"]}
            d = dumps.get(f"T{t}")
            txt = tdir / f"T{t}.txt"
            if d is None:
                res = {"why": "no_dump"}
            elif d[0] is None:
                res = {"why": d[1]}
            elif perr or not txt.is_file() or txt.stat().st_size == 0:
                res = {"why": "not_decoded"}
            else:
                res = analyse(txt.read_text(encoding="utf-8", errors="replace"), x)
            rec.update(res)
            recs.append(rec)
    agree = mismatch = 0
    reasons = {}
    for r in recs:
        tag = f"TRACE boot{r['boot']} trial {r['trial']} how={r['how']} harness_ms={r['harness_ms']}"
        if not r["harness_ok"]:
            tag += f" HARNESS-MISS(reason={r['reason']})"
        if "why" in r:
            reasons[r["why"]] = reasons.get(r["why"], 0) + 1
            out(f"{tag} INCONCLUSIVE {r['why']}")
            continue
        delta = r["kill_to_brake"] - r["harness_ms"]
        r["delta"] = delta
        ok = abs(delta) <= TH["agree_ms"]
        agree += ok
        mismatch += not ok
        out(f"{tag} kill_to_gone_ms={fmt(r['kill_to_gone'])} gone_to_seen_ms={fmt(r['gone_to_seen'])} "
            f"seen_to_brake_ms={fmt(r['seen_to_brake'])} kill_to_brake_ms={fmt(r['kill_to_brake'])} "
            f"first_pulse={r['pulse_name']}@{fmt(r['kill_to_pulse'])} delta_ms={delta:+.2f} "
            f"{'AGREE' if ok else 'MISMATCH'} {r['cps_note']}".rstrip())
    miss = sum(1 for r in recs if not r["harness_ok"])
    out(f"CHECK T-DENOM {'PASS' if not problems else 'FAIL'} ({len(problems)} problems)")
    for p in problems[:20]:
        out("   " + p)
    conc = [r for r in recs if "why" not in r]
    if conc:
        kb = [r["kill_to_brake"] for r in conc]
        out(f"KERNEL kill->brake ms over {len(conc)} conclusive trials: median={statistics.median(kb):.2f} "
            f"max={max(kb):.2f} min={min(kb):.2f}; harness median={statistics.median([r['harness_ms'] for r in conc]):.1f}; "
            f"|delta| max={max(abs(r['delta']) for r in conc):.2f}")
    ratios = [r["gone_to_seen"] / r["kill_to_brake"] for r in conc
              if r["how"] == "coiddeath" and r["gone_to_seen"] is not None and r["kill_to_brake"] > 0]
    if len(ratios) < TH["pollwait_min_n"]:
        out(f"FINDING POLL-WAIT INCONCLUSIVE: only {len(ratios)} coiddeath trials with a gate-death event and both markers")
    else:
        med = statistics.median(ratios)
        verdict = "DOMINATES" if med >= TH["pollwait_ratio"] else "DOES NOT DOMINATE"
        out(f"FINDING POLL-WAIT {verdict}: median share of (gate gone -> death seen by act) in (kill -> brake) = "
            f"{med * 100:.0f}% over {len(ratios)} coiddeath trials (threshold {TH['pollwait_ratio'] * 100:.0f}%)")
    if problems or miss or mismatch > TH["mismatch_share"] * planned:
        status = "FAIL"
    elif agree >= TH["agree_share"] * planned:
        status = "PASS"
    else:
        status = "INCONCLUSIVE"
    out(f"CHECK ROW {ROW} {status} planned={planned} agree={agree} mismatch={mismatch} "
        f"inconclusive={len(recs) - len(conc)} harness_miss={miss} missing={planned - len(recs)} "
        f"reasons={dict(sorted(reasons.items()))}")
    out(f"CHECK TRACE-DECODE {status}")
    return {"PASS": 0, "FAIL": 1, "INCONCLUSIVE": 2}[status]


# ---------------------------------------------------------------- selftest (synthetic data only)
def synth_trace(kill_to_brake_ms, gate, act, gap=False, cps=62500000):
    def at(ms):
        return f"t:0x{0x1000 + int(ms * cps / 1000):08x}"
    return "\n".join([
        "TRACEPRINTER version 1.02", " -- HEADER FILE INFORMATION -- ", f"        CYCLES_PER_SEC:: {cps}",
        " -- KERNEL EVENTS -- ",
        "t:0x00001000 CPU:00 CONTROL: BUFFER sequence = 1, num_events = 714",
        "t:0x00001000 CPU:00 CONTROL :TIME msb:0x00000001 lsb(offset):0x00001000",
        f"{at(100.0)} CPU:01 USREVENT:EVENT:771, str:J24TKILL",
        f"{at(100.3)} CPU:00 THREAD  :THDEAD        pid:{gate} tid:1",
        f"{at(100.4)} CPU:00 COMM    :SND_PULSE_DEA scoid:0x40000002 pid:{act}",
        f"{at(100.5)} CPU:01 USREVENT:EVENT:774, str:J24TKDON",
        f"{at(100.0 + kill_to_brake_ms - 0.1)} CPU:01 USREVENT:EVENT:772, str:J24TDEAD",
        f"{at(100.0 + kill_to_brake_ms)} CPU:01 USREVENT:EVENT:773, str:J24TBRAK",
        f"{at(300.0)} CPU:00 CONTROL: BUFFER sequence = {4 if gap else 2}, num_events = 714", ""])


def synth_run(root, trials, mods):
    """mods: {trial: dict(trace_ms=, gap=, corrupt=, reason=, brake=, no_proct=)}"""
    lines = ["=== V2V MINI START ==="]
    for t in range(trials):
        m = mods.get(t, {})
        brake, reason = m.get("brake", 5), m.get("reason", "gate_dead")
        lines.append(f"[PROC] {ROW}      X/traced  trial {t} should 0 blocked 0 entries 1 wo(act/oracle) 0/0 ctr 0 "
                     f"fallback 1 ({reason}) onset->brake {brake} detect->safe 300 onset->safe {300 + brake} accepted 9")
        if not m.get("no_proct"):
            lines.append(f"[PROCT] {ROW} trial {t} gate_pid 4101 act_pid 4102 harness_pid 4000 cps 62500000 onset 9000 "
                         f"brake_ms {brake} death_ms {brake} how coiddeath mark_rc 0 mark_errno 0 act_mark_failed 0")
        dump = py_dump(f"T{t}", synth_trace(m.get("trace_ms", 5.0), 4101, 4102, m.get("gap", False)).encode())
        if m.get("corrupt"):
            rows = dump.splitlines()
            rows[3] = rows[3][:-6] + ("B" if rows[3][-6] == "A" else "A") + rows[3][-5:]
            dump = "\n".join(rows) + "\n"
        lines.append(dump.rstrip("\n"))
    lines.append("=== V2V MINI END ===")
    bdir = Path(root) / "boot1"
    bdir.mkdir(parents=True)
    (bdir / "serial.log").write_text("\n".join(lines) + "\n", encoding="utf-8")


def selftest():
    cases = [
        ("all_agree", {}, 0, "CHECK TRACE-DECODE PASS"),
        ("five_mismatch", {t: {"trace_ms": 12.0} for t in range(5)}, 1, "mismatch=5"),
        ("overflow_everywhere", {t: {"gap": True} for t in range(20)}, 2, "trace_overflow_buffer_gap"),
        ("three_corrupt_dumps", {t: {"corrupt": True} for t in range(3)}, 2, "'dump_line_corrupt': 3"),
        ("harness_miss", {7: {"reason": "permit_expired", "brake": 480, "trace_ms": 480.0}}, 1, "harness_miss=1"),
        ("missing_planned_trial", {4: {"no_proct": True}}, 1, "CHECK T-DENOM FAIL"),
    ]
    bad = 0
    for name, mods, want, needle in cases:
        with tempfile.TemporaryDirectory() as tmp:
            synth_run(tmp, 20, mods)
            got = []
            a = argparse.Namespace(runs=tmp, boots=1, trials=20, printer="cat", probe=False, sdp="", image="",
                                   licence_volume="")
            code = run(a, got.append)
            ok = code == want and any(needle in line for line in got)
            if name == "all_agree":
                ok = ok and any("FINDING POLL-WAIT DOMINATES" in line for line in got)
            print(f"case {name}: exit {code} (want {want}), needle {'found' if any(needle in l for l in got) else 'MISSING'}: "
                  f"{'PASS' if ok else 'FAIL'}")
            bad += not ok
    print("TRACE-DECODE SELFTEST FAIL" if bad else f"TRACE-DECODE SELFTEST ALL PASS ({len(cases)} cases)")
    return 1 if bad else 0


def extract_check(dump_path, tag, original):
    dumps, _, _ = scan_serial(dump_path)
    data, why = dumps.get(tag, (None, "tag_not_found"))
    want = Path(original).read_bytes()
    if data is None or data != want:
        print(f"EXTRACT FAIL tag={tag} reason={why if data is None else 'bytes differ'}")
        return 1
    print(f"EXTRACT OK tag={tag} bytes={len(data)}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="?")
    ap.add_argument("--boots", type=int, default=1)
    ap.add_argument("--trials", type=int, default=18)
    ap.add_argument("--printer", choices=("docker", "cat"), default="docker")
    ap.add_argument("--sdp", default=str(DEFAULT_SDP))
    ap.add_argument("--image", default="r1b-mkqnx:local")
    ap.add_argument("--licence-volume", default="qnxlic_brake")
    ap.add_argument("--probe", action="store_true", help="print sample lines of the first decoded trace")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--extract-check", nargs=3, metavar=("DUMP", "TAG", "ORIGINAL"))
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.extract_check:
        return extract_check(*a.extract_check)
    if not a.runs:
        ap.error("runs directory missing")
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
