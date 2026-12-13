#!/usr/bin/env python3
"""check_codelab.py docs/CODELAB.md [--slow] - run the codelab's host commands and compare their output with the page.

Page format per step: a heading '## Step N: ...', one ```bash block with ONE command line, then the lines
'Expect-regex: `...`', 'Expect-count: N' (at least N output lines must match), 'Kind: host|slow|boot' and 'What this shows: ...'.
Rules checked before anything runs: exactly 7 steps numbered 1..7, every field present, the regex compiles, and every
command appears verbatim in README.md or scripts/host_checks.sh (the page may not introduce a command of its own).
host steps run; slow steps run only with --slow; boot steps never run here. Exit 0 only if every run step matched.
--selftest: synthetic pages (a passing step, a non-matching step, a failing command, a malformed page).
"""
import argparse
import re
import subprocess
import sys
from pathlib import Path

STEP = re.compile(r"^## Step (\d+): (.*)$")
FIELD = re.compile(r"^(Expect-regex|Expect-count|Kind|What this shows): (.*)$")


def parse(text):
    """Return (steps, errors). Each step: dict(n, title, cmd, regex, count, kind, shows)."""
    steps, errors, cur, in_code = [], [], None, False
    for line in text.splitlines():
        m = STEP.match(line)
        if m and not in_code:
            cur = {"n": int(m[1]), "title": m[2], "cmds": []}
            steps.append(cur)
            continue
        if cur is None:
            continue
        if line.startswith("## ") and not in_code:
            cur = None
            continue
        if line.strip().startswith("```"):
            in_code = not in_code
            continue
        if in_code:
            if line.strip():
                cur["cmds"].append(line.strip())
            continue
        f = FIELD.match(line)
        if f:
            cur[f[1]] = f[2].strip()
    for s in steps:
        tag = f"step {s['n']}"
        if len(s["cmds"]) != 1:
            errors.append(f"{tag}: needs exactly one command line, has {len(s['cmds'])}")
        for key in ("Expect-regex", "Expect-count", "Kind", "What this shows"):
            if key not in s:
                errors.append(f"{tag}: missing '{key}:'")
        rx = s.get("Expect-regex", "")
        if not (len(rx) >= 3 and rx.startswith("`") and rx.endswith("`")):
            errors.append(f"{tag}: Expect-regex must be in backticks")
        else:
            try:
                s["regex"] = re.compile(rx[1:-1])
            except re.error as error:
                errors.append(f"{tag}: regex does not compile: {error}")
        if not s.get("Expect-count", "").isdigit() or int(s.get("Expect-count", "0")) < 1:
            errors.append(f"{tag}: Expect-count must be a number >= 1")
        if s.get("Kind") not in ("host", "slow", "boot"):
            errors.append(f"{tag}: Kind must be host, slow or boot")
    return steps, errors


def run_steps(steps, cwd, slow, timeout=1800, out=print):
    ran = skipped = failed = 0
    for s in steps:
        kind = s["Kind"]
        if kind == "boot" or (kind == "slow" and not slow):
            skipped += 1
            out(f"STEP {s['n']} SKIP ({kind}) {s['cmds'][0]}")
            continue
        ran += 1
        try:
            done = subprocess.run(["bash", "-c", s["cmds"][0]], cwd=cwd, capture_output=True, text=True, timeout=timeout)
            text, code = done.stdout + done.stderr, done.returncode
        except subprocess.TimeoutExpired:
            text, code = "", 124
        hits = sum(1 for line in text.splitlines() if s["regex"].search(line))
        ok = code == 0 and hits >= int(s["Expect-count"])
        failed += not ok
        out(f"STEP {s['n']} {'PASS' if ok else 'FAIL'} exit={code} matching_lines={hits} (need {s['Expect-count']}) {s['cmds'][0]}")
        if not ok:
            for line in text.splitlines()[-6:]:
                out("   | " + line[:200])
    return ran, skipped, failed


def check_page(page, root, slow, out=print):
    steps, errors = parse(Path(page).read_text(encoding="utf-8"))
    if [s["n"] for s in steps] != list(range(1, 8)):
        errors.append(f"the page must have steps 1..7, found {[s['n'] for s in steps]}")
    known = ""
    for name in ("README.md", "scripts/host_checks.sh"):
        path = Path(root) / name
        known += path.read_text(encoding="utf-8") if path.is_file() else ""
    for s in steps:
        if len(s["cmds"]) == 1 and s["cmds"][0] not in known:
            errors.append(f"step {s['n']}: command not found verbatim in README.md or scripts/host_checks.sh: {s['cmds'][0]}")
    if errors:
        for e in errors:
            out("PAGE ERROR " + e)
        out("CODELAB CHECK FAIL (page format)")
        return 1
    ran, skipped, failed = run_steps(steps, root, slow, out=out)
    if failed:
        out(f"CODELAB CHECK FAIL ({failed} of {ran} run steps failed, {skipped} skipped)")
        return 1
    out(f"CODELAB CHECK PASS ({ran} run, {skipped} skipped)")
    return 0


def selftest():
    def page(cmd, regex, kind="host", drop=None):
        lines = ["## Step 1: synthetic", "", "```bash", cmd, "```", "", f"Expect-regex: `{regex}`", "Expect-count: 1",
                 f"Kind: {kind}", "What this shows: nothing, a synthetic step."]
        return "\n".join(l for l in lines if drop is None or not l.startswith(drop)) + "\n"

    bad = 0
    quiet = lambda *_: None
    steps, errors = parse(page("printf 'hello 42\\n'", r"hello \d+"))
    ok = not errors and run_steps(steps, ".", False, out=quiet) == (1, 0, 0)
    print(f"case 1 a matching step passes: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    steps, errors = parse(page("printf 'hello 42\\n'", r"goodbye \d+"))
    ok = not errors and run_steps(steps, ".", False, out=quiet) == (1, 0, 1)
    print(f"case 2 output that does not match the page fails: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    steps, errors = parse(page("printf 'hello 42\\n'; exit 3", r"hello \d+"))
    ok = not errors and run_steps(steps, ".", False, out=quiet) == (1, 0, 1)
    print(f"case 3 a command that exits non-zero fails even when the text matches: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    _, errors = parse(page("true", r"x", drop="Expect-regex"))
    ok = any("missing 'Expect-regex:'" in e for e in errors)
    steps, errors2 = parse(page("true", r"x", kind="slow"))
    ok = ok and not errors2 and run_steps(steps, ".", False, out=quiet) == (0, 1, 0)
    print(f"case 4 a malformed page is refused and a slow step is skipped: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    print("CODELAB SELFTEST FAIL" if bad else "CODELAB SELFTEST ALL PASS (4 cases)")
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("page", nargs="?")
    ap.add_argument("--slow", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.page:
        ap.error("page missing")
    root = Path(a.page).resolve().parent.parent
    return check_page(a.page, root, a.slow)


if __name__ == "__main__":
    sys.exit(main())
