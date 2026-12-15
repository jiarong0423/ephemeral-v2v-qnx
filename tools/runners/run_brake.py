#!/usr/bin/env python3
"""Brake-injection boots: kill the gate N times per boot on QNX 8.0.6 under QEMU and time the fallback brake.

One image is built per run (current public source and its own J24C recipe, no security policy), then booted BOOTS times.
The resource manager is started first, as in the public j24c_cmds.txt.
Each boot runs the rows gate_kill (death watch on) and gate_kill_expiry (death watch off) of test_j23b_proc.
Results: runs/<tag>/boot<k>/{serial.log,trials.tsv,summary.json}; a finished boot is skipped on rerun.
The QNX licence state stays inside Docker (named volume copied from the SDK container); it is never read here.

Usage: run_brake.py --tag trial --boots 1 --trials 2
       run_brake.py --cleanup            (remove the licence volume when all work is done)
Exit: 0 done, 2 setup missing, 3 compile failed, 4 image failed, 5 boot failed, 6 stopped (low memory).
"""
import argparse
import hashlib
import json
import logging
import math
import os
import re
import shutil
import statistics
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
HOME = Path.home()
PUBLIC = Path(os.environ.get("BRAKE_PUBLIC", str(HERE.parent.parent)))
SDP = Path(os.environ.get("QNX_SDP_DIR", "")) if os.environ.get("QNX_SDP_DIR") else Path("<set-QNX_SDP_DIR>")
SDK_CONTAINER = "qsc806"
LICENCE_VOLUME = "qnxlic_brake"
MKIMG_IMAGE = "r1b-mkqnx:local"
QEMU = shutil.which("qemu-system-aarch64") or "/opt/homebrew/bin/qemu-system-aarch64"
BINS = ("v2v-j23b v2v-g10-resmgr-b4 test_j23b_proc " + os.environ.get("BRAKE_EXTRA_BINS", "")).strip()
ROWS = ("gate_kill", "gate_kill_expiry")
END_MARK = "=== V2V MINI END ==="
START_MARK = "=== V2V MINI START ==="
PROC_LINE = re.compile(
    r"\[PROC\]\s+(\S+)\s+\S+\s+trial\s+(\d+)\s.*?"
    r"fallback\s+(\d+)\s+\(([^)]*)\)\s+onset->brake\s+(-?\d+)\s+detect->safe\s+(-?\d+)\s+onset->safe\s+(-?\d+)"
)

COMMANDS = """J=/tmp/j23b
B=/system/bin
JT=__TRIALS__
rm -rf $J; mkdir -p $J
echo "[BRAKE] programs: $(ls $B 2>/dev/null | grep -c -E '^(v2v-j23b|test_j23b_proc)$') trials=$JT"
export J23B_MODE=nopol
unset J23B_ON
$B/v2v-g10-resmgr-b4 --server --car-uid 1310 --drop-uid 1310 --path /dev/v2v_ttl --allow-unsigned --quiet --resv-time-div 5 > $J/resmgr.log 2>&1 &
i=0; while [ ! -e /dev/v2v_ttl ] && [ $i -lt 20 ]; do sleep 1; i=$((i+1)); done
echo "[BRAKE] /dev/v2v_ttl $([ -e /dev/v2v_ttl ] && echo present || echo ABSENT) after ${i}s"
run gate_kill $B/test_j23b_proc $B $J/gk --tag gk --trials $JT --only gate_kill
run gate_kill_expiry $B/test_j23b_proc $B $J/ex --tag ex --trials $JT --only gate_kill_expiry
"""

# --fix: two fixes applied to the isolated copy only (the public repository is not touched).
FIXES = (
    # F1 test schedule: the kill moment moved 400 ms later every two trials without limit, so from trial 18 on it fell
    # after the vehicle had left the segment or after the 8 s window. Cycle the 18 in-segment moments instead
    # (trials 0-17 are unchanged, so every earlier 5-trial run keeps its schedule).
    ("qnx_target/tests/test_j23b_proc.c",
     "uint64_t t_f = (k % 2 == 0 ? 1800U : 3500U) + (uint64_t)(k / 2) * 400U;",
     "uint64_t t_f = (k % 2 == 0 ? 1800U : 3500U) + (uint64_t)((k % 18) / 2) * 400U;   /* brake run F1: cycle the 18 in-segment kill moments */"),
    # F2 detection time stamp: on ESRCH the actuation process stamped the gate death with the time taken at the start
    # of the control step, before the blocking poll, so the stamp could be earlier than the kill itself.
    ("qnx_target/src/v2v_j23b.c",
     "j24_gate_dead(&a, now, J24_DEATH_ESRCH, &j24_dead);",
     "j24_gate_dead(&a, j23_now_ms(), J24_DEATH_ESRCH, &j24_dead);   /* brake run F2: stamp when ESRCH returns */"),
)

log = logging.getLogger("brake")


def run(cmd, logfile, env=None, cwd=None, timeout=1800):
    """Run one command, append its output to logfile, return the exit code."""
    with open(logfile, "a", encoding="utf-8") as out:
        out.write(f"\n$ {' '.join(cmd)}\n")
        out.flush()
        try:
            return subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT, env=env, cwd=cwd,
                                  timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            out.write(f"ERROR timeout after {timeout} s\n")
            return 124


def free_percent():
    try:
        text = subprocess.run(["/usr/bin/memory_pressure"], capture_output=True, text=True, timeout=30).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    found = re.search(r"free percentage:\s*(\d+)%", text)
    return int(found.group(1)) if found else None


def ensure_licence_volume(logfile):
    probe = subprocess.run(["docker", "volume", "inspect", LICENCE_VOLUME], capture_output=True)
    if probe.returncode == 0:
        return True
    if run(["docker", "volume", "create", LICENCE_VOLUME], logfile) != 0:
        return False
    source = subprocess.Popen(["docker", "cp", f"{SDK_CONTAINER}:/root/.qnx/.", "-"], stdout=subprocess.PIPE)
    sink = subprocess.run(["docker", "run", "-i", "--rm", "-v", f"{LICENCE_VOLUME}:/dst", "ubuntu:22.04",
                           "tar", "-x", "-C", "/dst"], stdin=source.stdout, capture_output=True, timeout=600)
    source.stdout.close()
    if source.wait(timeout=120) != 0 or sink.returncode != 0:
        subprocess.run(["docker", "volume", "rm", "-f", LICENCE_VOLUME], capture_output=True)
        return False
    return True


def apply_fixes(tree):
    for relative, old, new in FIXES:
        path = tree / relative
        text = path.read_text(encoding="utf-8")
        if text.count(old) == 0 and text.count(new.split("   /*")[0]) == 1:
            log.info("fix already in the sources, skipped: %s", relative)
            continue
        if text.count(old) != 1:
            raise RuntimeError(f"fix does not apply to {relative}: found {text.count(old)} times")
        path.write_text(text.replace(old, new), encoding="utf-8")


def prepare_tree(tree, trials, fix=False):
    """Copy the public sources and scripts into an isolated work tree."""
    if tree.exists():
        shutil.rmtree(tree)
    shutil.copytree(PUBLIC / "j24c/qnx_target", tree / "qnx_target")
    (tree / "scripts").mkdir(parents=True)
    shutil.copy2(PUBLIC / "j24c/scripts/j24c_compile.sh", tree / "scripts/j24c_compile.sh")
    shutil.copy2(PUBLIC / "boot/build_qnx_image.sh", tree / "build_qnx_image.sh")
    shutil.copytree(PUBLIC / "boot/qemu_image/local", tree / "qemu_image/local")
    options = tree / "qemu_image/local/options"
    if not options.exists():
        options.write_text("OPT_SECPOL='no'\nOPT_USB='no'\n", encoding="utf-8")
    if fix:
        apply_fixes(tree)
    (tree / "scripts/brake_cmds.txt").write_text(COMMANDS.replace("__TRIALS__", str(trials)), encoding="utf-8")


def source_fingerprint(tree):
    digest = hashlib.sha256()
    for path in sorted((tree / "qnx_target").rglob("*")):
        if path.is_file() and "build" not in path.relative_to(tree / "qnx_target").parts[0]:
            digest.update(path.relative_to(tree).as_posix().encode())
            digest.update(path.read_bytes())
    return digest.hexdigest()[:16]


def build_image(run_dir, trials, fix=False):
    tree = run_dir / "tree"
    marker = run_dir / "image.ok"
    if marker.exists() and (tree / "qemu_image/output/ifs.bin").exists():
        log.info("image already built, reusing")
        return 0
    try:
        prepare_tree(tree, trials, fix)
    except RuntimeError as error:
        log.error("ERROR %s", error)
        return 3
    revision = source_fingerprint(tree)
    env = dict(os.environ, QNX_SDP_DIR=str(SDP), QNX_USER_DIR=LICENCE_VOLUME, QNX_SDP_MOUNT_OPTS=":ro")
    log.info("compiling (source fingerprint %s)", revision)
    if run(["bash", str(tree / "scripts/j24c_compile.sh"), "brake"], run_dir / "compile.log", env=env, cwd=tree) != 0:
        log.error("ERROR compile failed, see %s", run_dir / "compile.log")
        return 3
    bindir = "qnx_target/build_j24c/brake"
    image_env = dict(env, V2V_VARIANT="c", V2V_BOOT_CMDS="scripts/brake_cmds.txt", V2V_BOOT_BINDIR=bindir,
                     V2V_BOOT_BINS=BINS, V2V_RESMGR=f"{bindir}/v2v-ttl-resmgr-aarch64",
                     V2V_SRC_REV=f"brake-{revision}", V2V_MKIMG_IMAGE=MKIMG_IMAGE)
    log.info("building the boot image")
    if run(["bash", "build_qnx_image.sh"], run_dir / "image.log", env=image_env, cwd=tree) != 0:
        log.error("ERROR image build failed, see %s", run_dir / "image.log")
        return 4
    marker.write_text(f"brake-{revision}\n", encoding="utf-8")
    return 0


def boot(run_dir, number, max_seconds):
    out = run_dir / f"boot{number}"
    if (out / "summary.json").exists():
        log.info("boot %d already done, skipping", number)
        return 0
    out.mkdir(parents=True, exist_ok=True)
    if subprocess.run(["/usr/bin/pgrep", "-x", "qemu-system-aarch64"], capture_output=True).returncode == 0:
        log.error("ERROR another QEMU is running, not starting a second one")
        return 5
    serial = out / "serial.log"
    serial.write_text("", encoding="utf-8")
    command = [QEMU, "-machine", "virt-7.2,gic-version=3", "-accel", "tcg", "-cpu", "cortex-a76", "-smp", "2",
               "-m", "1024", "-kernel", "ifs.bin", "-drive", "file=disk-qemu.vmdk,if=none,id=drv0,snapshot=on",
               "-device", "virtio-blk-device,drive=drv0", "-netdev", "user,id=net0",
               "-device", "virtio-net-device,netdev=net0", "-object", "rng-random,filename=/dev/urandom,id=rng0",
               "-device", "virtio-rng-device,rng=rng0", "-display", "none", "-monitor", "none",
               "-serial", f"file:{serial}"]
    started = time.time()
    process = subprocess.Popen(command, cwd=run_dir / "tree/qemu_image/output",
                               stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    status, last_report, text, peak_kb = "timeout", started, "", 0
    try:
        while time.time() - started < max_seconds:
            time.sleep(5)
            rss = subprocess.run(["/bin/ps", "-o", "rss=", "-p", str(process.pid)], capture_output=True, text=True)
            peak_kb = max(peak_kb, int(rss.stdout.strip() or 0))
            text = serial.read_text(encoding="utf-8", errors="replace")
            if END_MARK in text:
                status = "end"
                break
            if text.count(START_MARK) > 1:
                status = "reset"
                break
            if process.poll() is not None:
                status = "qemu-exited"
                break
            if time.time() - last_report >= 60:
                last_report = time.time()
                free = free_percent()
                log.info("boot %d running %.0f s, %d trial lines, memory free %s%%", number,
                         last_report - started, len(PROC_LINE.findall(text)), free)
                if free is not None and free < 20:
                    status = "low-memory"
                    break
    finally:
        process.kill()
        process.wait(timeout=60)
    seconds = round(time.time() - started)
    trials = [{"row": m[0], "trial": int(m[1]), "reason": m[3], "onset_to_brake_ms": int(m[4]),
               "onset_to_safe_ms": int(m[6])} for m in PROC_LINE.findall(text)]
    (out / "trials.tsv").write_text(
        "row\ttrial\treason\tonset_to_brake_ms\tonset_to_safe_ms\n"
        + "".join(f"{t['row']}\t{t['trial']}\t{t['reason']}\t{t['onset_to_brake_ms']}\t{t['onset_to_safe_ms']}\n"
                  for t in trials), encoding="utf-8")
    if status != "end" or not trials:
        log.error("ERROR boot %d status=%s trials=%d after %d s, see %s", number, status, len(trials), seconds, serial)
        return 6 if status == "low-memory" else 5
    summary = {"boot": number, "seconds": seconds, "qemu_peak_rss_mb": round(peak_kb / 1024), "rows": {row: stats([t for t in trials if t["row"] == row])
                                                          for row in ROWS}}
    (out / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    log.info("boot %d done in %d s, QEMU peak %d MB: %s", number, seconds, summary["qemu_peak_rss_mb"], json.dumps(summary["rows"]))
    return 0


def stats(trials):
    values = sorted(t["onset_to_brake_ms"] for t in trials if t["onset_to_brake_ms"] >= 0)
    if not values:
        return {"n": len(trials), "braked": 0}
    p99 = values[math.ceil(0.99 * len(values)) - 1]
    return {"n": len(trials), "braked": len(values), "median_ms": statistics.median(values), "p99_ms": p99,
            "max_ms": values[-1], "over_10ms": sum(v > 10 for v in values),
            "reasons": sorted({t["reason"] for t in trials})}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tag", default="trial")
    parser.add_argument("--boots", type=int, default=1)
    parser.add_argument("--trials", type=int, default=2)
    parser.add_argument("--max-seconds", type=int, default=3600)
    parser.add_argument("--cleanup", action="store_true")
    parser.add_argument("--fix", action="store_true", help="apply FIXES F1 and F2 to the isolated copy")
    args = parser.parse_args()
    if args.cleanup:
        code = subprocess.run(["docker", "volume", "rm", "-f", LICENCE_VOLUME]).returncode
        print("OK licence volume removed" if code == 0 else "ERROR could not remove the licence volume")
        return code
    if not re.fullmatch(r"[A-Za-z0-9_]+", args.tag):
        print("ERROR tag must be letters, digits or _", file=sys.stderr)
        return 2
    run_dir = HERE / "runs" / args.tag
    run_dir.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(run_dir / "run.log"), logging.StreamHandler(sys.stdout)])
    missing = [str(p) for p in (PUBLIC / "j24c/qnx_target", SDP / "qnxsdp-env.sh", Path(QEMU)) if not p.exists()]
    if missing:
        log.error("ERROR missing: %s", ", ".join(missing))
        return 2
    if subprocess.run(["docker", "info"], capture_output=True).returncode != 0:
        log.error("ERROR Docker is not running")
        return 2
    if not ensure_licence_volume(run_dir / "setup.log"):
        log.error("ERROR could not prepare the licence volume, see %s", run_dir / "setup.log")
        return 2
    code = build_image(run_dir, args.trials, args.fix)
    if code:
        return code
    for number in range(1, args.boots + 1):
        code = boot(run_dir, number, args.max_seconds)
        if code:
            return code
    every = []
    for number in range(1, args.boots + 1):
        lines = (run_dir / f"boot{number}/trials.tsv").read_text(encoding="utf-8").splitlines()[1:]
        every += [dict(zip(("row", "trial", "reason", "brake", "safe"), line.split("\t"))) for line in lines]
    total = {row: stats([{"onset_to_brake_ms": int(t["brake"]), "reason": t["reason"]}
                         for t in every if t["row"] == row]) for row in ROWS}
    (run_dir / "total.json").write_text(json.dumps(total, indent=1), encoding="utf-8")
    log.info("DONE %d boot(s): %s", args.boots, json.dumps(total))
    return 0


if __name__ == "__main__":
    sys.exit(main())
