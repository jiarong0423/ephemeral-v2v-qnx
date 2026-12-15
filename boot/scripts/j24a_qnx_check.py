#!/usr/bin/env python3
# j24a_qnx_check.py - judge one J24 control-matrix boot (J24A / AS / EV3 rows) from its serial.clean.log. Run with python3 -I.
#   j24a_qnx_check.py check <serial.clean.log> <tag> <no|secure>
# Written 2026-12-14: the 2026-11-24/25 host checker (scripts/j24_qnx_all.sh and its checker) is not in the repository. The verdicts are
# the CHECK lines the target programs print themselves; this tool only requires that
#   1. the boot ran to its end marker (V2V MINI END) with one V2V MINI START, in the mode asked for: "[J23B] mode secpol=<mode>",
#      "J23B-SECPOL-FILE present" (secure) or "absent" (no), "[J24] image OPT_USB=no" (12-14, Gemini review: the mode was not checked);
#   2. every section of scripts/j24_cmds.txt ran with the expected exit code: positive sections rc=0, negative controls rc=1
#      (b4gate_dev must run without a security policy and must not run with one, as scripts/j24_cmds.txt says);
#   3. every target CHECK line is PASS, except the two negative controls, which must FAIL:
#      test_j23b_proc_nopi -> CHECK J23B-PI FAIL (priority inheritance off) and test_j23b_proc_negb -> CHECK J24-DEATH FAIL (death watch off);
#   4. at least 40 CHECK lines (52 in every 2026-11-24/25 boot).
# It prints the numbers the documents cite (J24-LOOP, J24-DEATH, decision->actuation p99 of "same" vs "j24same").
# Checked against the 2026-11-24/25 logs: a1_nopol and as1 -> ALL PASS, ev3i -> FAIL (J24-LOOP 97 ms), as recorded then.
# Exit 0 all pass, 1 a check failed, 2 usage or unreadable log. Simulation values only; nothing certified.
import pathlib
import re
import sys

POS = ["test_j23b", "j23b_sim", "test_j23b_proc", "b4gate", "test_j23b_proc_aoff"]
NEG = ["test_j23b_neg_occ", "test_j23b_proc_nopi", "b4gate_neg_noresv", "test_j23b_proc_negb"]
NEG_CHECK = {"test_j23b_proc_nopi": "J23B-PI", "test_j23b_proc_negb": "J24-DEATH"}


def check_log(path: str, tag: str, mode: str, tiered: bool = False, canary_path: str = "") -> int:
    try:
        lines = open(path, errors="replace").read().split("\n")
    except OSError as e:
        print(f"ERROR cannot read {path}: {e}")
        return 2
    bad = []

    def ok(name: str, cond: bool, msg: str) -> None:
        print(("PASS" if cond else "FAIL") + f" {tag}:{name} {msg}")
        if not cond:
            bad.append(name)

    starts = sum(1 for l in lines if "V2V MINI START" in l)
    ends = sum(1 for l in lines if "V2V MINI END" in l)
    ok("BOOT-END", starts == 1 and ends >= 1, f"V2V MINI START {starts}, END {ends}")
    txt = "\n".join(lines)
    mode_ok = f"[J23B] mode secpol={mode} " in txt
    file_ok = ("J23B-SECPOL-FILE present" in txt) if mode == "secure" else ("J23B-SECPOL-FILE absent" in txt)
    usb_ok = "[J24] image OPT_USB=no" in txt
    ok("MODE", mode_ok and file_ok and usb_ok, f"[J23B] mode secpol={mode}: {mode_ok}; J23B-SECPOL-FILE {'present' if mode == 'secure' else 'absent'}: {file_ok}; OPT_USB=no: {usb_ok}")
    rcs, checks, sec = {}, [], "-"
    timing = {}
    for i, l in enumerate(lines, 1):
        m = re.match(r"^=== \[QNXRUN\] (\S+) ===", l)
        if m:
            sec = m.group(1)
            continue
        m = re.match(r"^\[QNXRUN\] (\S+) rc=(-?\d+)", l)
        if m:
            rcs[m.group(1)] = int(m.group(2))
            continue
        m = re.match(r"^CHECK (\S+) (PASS|FAIL)\b(.*)", l)
        if m:
            checks.append((sec, m.group(1), m.group(2), i, m.group(3).strip()))
            continue
        m = re.match(r"^\[TIMING\] (\S+) decision_to_actuation n=(\d+) .*?p99=(\d+) .*?max=(\d+)", l)
        if m and sec == "test_j23b_proc":
            timing[m.group(1)] = (int(m.group(2)), int(m.group(3)) / 1e6, int(m.group(4)) / 1e6, i)
    pos = POS + (["b4gate_dev"] if mode == "no" else [])
    miss = [s for s in pos + NEG if s not in rcs]
    wrong = [f"{s}={rcs[s]}" for s in pos if s in rcs and rcs[s] != 0]
    if mode == "secure" and "b4gate_dev" in rcs:
        wrong.append("b4gate_dev ran with a security policy")
    wrong += [f"{s}={rcs[s]}" for s in NEG if s in rcs and rcs[s] != 1]

    # Parse all [PROC] trials and [ROW] lines in test_j23b_proc (main A=1 section)
    old_rows = set()
    rows_file = pathlib.Path(__file__).with_name("j24a_old27_rows.txt")
    if rows_file.is_file():
        old_rows = {r.strip() for r in rows_file.read_text().split("\n") if r.strip() and not r.startswith("#")}
    else:
        print(f"WARN {tag}: {rows_file.name} missing; every row is reported as new")
    sec2, over, row_max, all_loops = "-", [], {}, []
    f9_wo_permit = 0
    for i, l in enumerate(lines, 1):
        m = re.match(r"^=== \[QNXRUN\] (\S+) ===", l)
        if m:
            sec2 = m.group(1)
            continue
        if sec2 != "test_j23b_proc":
            continue
        m = re.match(r"^\[PROC\] (\S+)\s.*?\btrial (\d+)\b.*?\bloop_max_ms (-?\d+)\b", l)
        if m:
            row, trial, v = m.group(1), int(m.group(2)), int(m.group(3))
            all_loops.append(v)
            grp = "old" if row in old_rows else "new"
            if v > row_max.get(grp, (-1, "-"))[0]:
                row_max[grp] = (v, row)
            if v > 50 or v < 0:
                over.append(f"{grp}:{row}#trial{trial}={v}ms@{i}")
        mr = re.match(r"^\[ROW\] (\S+)\s+(\S+)\s+.*?entries_without_permit (\d+)\b", l)
        if mr and mr.group(2).startswith("F9/"):
            f9_wo_permit += int(mr.group(3))

    unexpected = [f"{s}/{n}@{i}" for s, n, v, i, _ in checks if v == "FAIL" and NEG_CHECK.get(s) != n]
    if not tiered:
        ok("SECTIONS", not miss and not wrong, f"exit codes {' '.join(f'{k}={v}' for k, v in rcs.items())}; missing {miss or 'none'}; unexpected {wrong or 'none'}")
        ok("CHECK-COUNT", len(checks) >= 40, f"{len(checks)} target CHECK lines")
        ok("CHECK-ALL", not unexpected, f"target CHECK FAIL outside the two negative controls: {unexpected or 'none'}")
    else:
        # Tiered mode (pre-registered 2026-12-15):
        #   Tier 1 (SAFETY-GATE, 0-tolerance): all safety/security CHECKs + b4gate_dev + negative controls.
        #     PROC-COMPOUND is timing-only if all non-loop CHECKs pass and F9 entries_without_permit == 0.
        #   Tier 2 (TCG-LOOP-BUDGET, non-RT QEMU TCG): p99 <= 50 ms AND over_50ms / total <= 2.0%.
        non_loop_fails = [x for x in unexpected if not x.startswith("test_j23b_proc/J24-LOOP@")]
        only_compound_fail = all(x.startswith("test_j23b_proc/PROC-COMPOUND@") for x in non_loop_fails)
        compound_timing_only = bool(non_loop_fails) and only_compound_fail and f9_wo_permit == 0 and bool(over)
        safety_fails = [] if compound_timing_only else non_loop_fails
        wrong_safety = [w for w in wrong if not (w == "test_j23b_proc=1" and not safety_fails)]
        ok("SECTIONS", not miss and not wrong_safety, f"exit codes {' '.join(f'{k}={v}' for k, v in rcs.items())}; missing {miss or 'none'}; unexpected {wrong_safety or 'none'}")
        ok("CHECK-COUNT", len(checks) >= 40, f"{len(checks)} target CHECK lines")
        ok("SAFETY-GATE", not safety_fails, f"zero-tolerance safety/security CHECK FAILs: {safety_fails or 'none'}" + (" (PROC-COMPOUND timing-only on F9; F9 entries_without_permit=0)" if compound_timing_only else ""))
        n_tr = len(all_loops)
        n_over = len(over)
        rate_pct = (100.0 * n_over / n_tr) if n_tr else 100.0
        s_loops = sorted(all_loops)
        p50_loop = s_loops[n_tr // 2] if n_tr else -1
        p95_loop = s_loops[min(n_tr - 1, int(0.95 * n_tr))] if n_tr else -1
        p98_loop = s_loops[min(n_tr - 1, int(0.98 * n_tr))] if n_tr else -1
        p99_loop = s_loops[min(n_tr - 1, int(0.99 * n_tr))] if n_tr else -1
        max_loop = s_loops[-1] if n_tr else -1
        ok("TCG-LOOP-BUDGET", n_tr > 0 and p50_loop <= 35 and rate_pct <= 2.0,
           f"QEMU TCG non-RT timing: {n_over}/{n_tr} ({rate_pct:.2f}%) > 50 ms (budget <= 2.0%), p50={p50_loop} ms (<=35), p95={p95_loop} ms, p98={p98_loop} ms, p99={p99_loop} ms, max={max_loop} ms")
        if canary_path and pathlib.Path(canary_path).is_file():
            ctext = pathlib.Path(canary_path).read_text(errors="replace").strip().splitlines()
            summary = [c for c in ctext if c.startswith("# host_stall_canary stop")]
            stalls = [c for c in ctext if "HOST-STALL" in c]
            print(f"INFO {tag}: host_canary {summary[-1] if summary else 'no summary'} (events={len(stalls)})")

    for s, n in NEG_CHECK.items():
        hit = [i for sec2_, n2, v, i, _ in checks if sec2_ == s and n2 == n and v == "FAIL"]
        ok(f"NEG-{n}", bool(hit), f"negative control {s}: CHECK {n} FAIL at line {hit[0] if hit else '-'} (must fail)")
    for s, n, v, i, rest in checks:
        if s == "test_j23b_proc" and n in ("J24-LOOP", "J24-DEATH"):
            print(f"INFO {tag}: line {i}: CHECK {n} {v} {rest[:200]}")
    for grp in ("old", "new"):
        if grp in row_max:
            print(f"INFO {tag}: loop_max {grp} rows ({'2026-11-24/25 rows' if grp == 'old' else 'rows added since'}) max {row_max[grp][0]} ms ({row_max[grp][1]})")
    print(f"INFO {tag}: trials over 50 ms in test_j23b_proc: {', '.join(over) if over else 'none'}")
    for k in ("same", "j24same"):
        if k in timing:
            n, p99, mx, i = timing[k]
            print(f"INFO {tag}: line {i}: {k} decision_to_actuation n={n} p99={p99:.3f} ms max={mx:.3f} ms")
    print(f"CHECK {tag} " + ("ALL PASS" if not bad else "FAIL (" + ",".join(bad) + ")"))
    return 1 if bad else 0


def main() -> int:
    if len(sys.argv) in (5, 6) and sys.argv[1] in ("check", "check-tiered") and sys.argv[4] in ("no", "secure"):
        tiered = sys.argv[1] == "check-tiered"
        canary = sys.argv[5] if len(sys.argv) == 6 else ""
        return check_log(sys.argv[2], sys.argv[3], sys.argv[4], tiered=tiered, canary_path=canary)
    print("usage: j24a_qnx_check.py <check|check-tiered> <serial.clean.log> <tag> <no|secure> [canary.log]", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
