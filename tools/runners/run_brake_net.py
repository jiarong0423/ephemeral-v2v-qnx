#!/usr/bin/env python3
"""D2 runner: two cars as two QEMU VMs (car A, car B) joined by a QEMU netdev; rows net_echo and net_peer_stale.

Two images are built with run_brake.build_image (same sources, different boot commands; no security policy; F1/F2 applied).
Per pair both QEMUs run at once (about 350 MB each): car A runs the echo server, then "v2v-j23b nettx" (its gate + beacon);
car B runs the echo client, then net_peer_stale: the first half of the trials clean, the second half with drop / duplicate /
reorder injected in B's receiving process (QEMU's netdev has no loss option that I could verify).
Link: -netdev dgram (unicast UDP on 127.0.0.1, no start order) when this QEMU lists it, else -netdev socket listen/connect.
The car interface is found in the guest by its MAC address (52:54:00:77:00:0a / 0b), not by name.
Guards: no other qemu-system-aarch64 may be running; free memory >= 30 % at the start and >= 20 % during the run; combined
QEMU RSS limit; per-pair timeout; a second boot banner stops the pair.
Results: runs/<tag>/pair<k>/{a.serial.log,b.serial.log,trials.tsv,summary.json}. Judge: python3 tools/net_verify.py runs/<tag> --pairs P --trials T
Usage: run_brake_net.py --tag n_smoke --pairs 1 --trials 4      run_brake_net.py --selftest
Exit: 0 done, 2 setup, 3 compile, 4 image, 5 pair failed, 6 stopped (memory).
"""
import argparse
import json
import logging
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_brake as rb

MAC = {"A": "52:54:00:77:00:0a", "B": "52:54:00:77:00:0b"}
IP = {"A": "10.77.0.1", "B": "10.77.0.2"}
PROCN = re.compile(r"\[PROCN\]\s+net_peer_stale\s+trial\s+(\d+)\s")

NETUP = r"""J=/tmp/j23b
B=/system/bin
JT=__TRIALS__
rm -rf $J; mkdir -p $J
echo "[BRAKE] mode secpol=no"
export J23B_MODE=nopol
unset J23B_ON
CARIF=ABSENT
i=0
while [ $i -lt 20 ]; do
  for n in $(ifconfig -l 2>/dev/null); do
    if ifconfig $n 2>/dev/null | grep -i -q "__MAC__"; then CARIF=$n; fi
  done
  if [ "$CARIF" != ABSENT ]; then break; fi
  sleep 1; i=$((i+1))
done
if [ "$CARIF" = ABSENT ]; then
  echo "[NET] car=__CAR__ car_if=ABSENT mac=__MAC__ waited=${i}s"
  echo "[NET-DIAG] ifconfig -l: $(ifconfig -l 2>&1)"
  ifconfig -a 2>&1 | head -30 | sed 's/^/[NET-DIAG] /'
  pidin -p io-sock 2>&1 | head -4 | sed 's/^/[NET-DIAG] /'
else
  ifconfig $CARIF inet __IP__ netmask 255.255.255.0 alias 2>&1 | sed 's/^/[NET-DIAG] /'
  ifconfig $CARIF up 2>&1 | sed 's/^/[NET-DIAG] /'
  echo "[NET] car=__CAR__ car_if=$CARIF ip=__IP__ addr_lines=$(ifconfig $CARIF 2>/dev/null | grep -c '__IP__') programs=$(ls $B 2>/dev/null | grep -c -E '^(v2v-j23b|v2v-netbridge|test_j23b_proc)$')"
fi
"""

COMMANDS_A = NETUP + r"""mkdir -p $J/a
$B/v2v-j23b provision $J/a
if [ "$CARIF" != ABSENT ]; then
  run net_echo_srv $B/v2v-netbridge echo-server --port 47000 --wait-s __WAIT__
  run nettx $B/v2v-j23b nettx --dir $J/a --bin $B/v2v-j23b --bind-port 47001 --x 8000 --max-s __MAXS__
else
  echo "[NET] SKIP car A: no car interface"
fi
echo "[NET] A done"
"""

COMMANDS_B = NETUP + r"""if [ "$CARIF" != ABSENT ]; then
  run net_echo $B/v2v-netbridge echo-client --dst __PEER__ --port 47000 --n 500 --gap-ms 10 --wait-s __WAIT__
  export J24N_PEER_IP=__PEER__
  export J24N_PEER_PORT=47001
  export J24N_BIND_PORT=47002
  H=$((JT/2))
  export J24N_DROP=0
  export J24N_DUP=0
  export J24N_REORDER=0
  echo "[NET] rows clean first=0 n=$H"
  run net_peer_stale_clean $B/test_j23b_proc $B $J/nc --tag nc --trials $H --first 0 --only net_peer_stale
  export J24N_DROP=__DROP__
  export J24N_DUP=__DUP__
  export J24N_REORDER=__REORD__
  echo "[NET] rows impaired first=$H n=$((JT-H)) drop=__DROP__ dup=__DUP__ reorder=__REORD__ (injected in car B's receiver)"
  run net_peer_stale_imp $B/test_j23b_proc $B $J/ni --tag ni --trials $((JT-H)) --first $H --only net_peer_stale
  $B/v2v-netbridge ctl --dst __PEER__ --port 47001 --kind bye
else
  echo "[NET] SKIP rows: no car interface"
fi
echo "[NET] B done"
"""


def render(car, a):
    text = COMMANDS_A if car == "A" else COMMANDS_B
    peer = "B" if car == "A" else "A"
    for key, value in (("__MAC__", MAC[car]), ("__CAR__", car), ("__IP__", IP[car]), ("__PEER__", IP[peer]),
                       ("__WAIT__", str(a.wait_s)), ("__MAXS__", str(a.max_seconds)), ("__DROP__", str(a.drop)),
                       ("__DUP__", str(a.dup)), ("__REORD__", str(a.reorder))):
        text = text.replace(key, value)
    return text


def leftover(text):
    return sorted(set(re.findall(r"__[A-Z]+__", text)) - {"__TRIALS__"})


def link_args(car, mode, base):
    """The -netdev argument of the car link. mode: dgram | socket."""
    pa, pb = base, base + 1
    if mode == "dgram":
        local, remote = (pa, pb) if car == "A" else (pb, pa)
        return (f"dgram,id=car0,local.type=inet,local.host=127.0.0.1,local.port={local},"
                f"remote.type=inet,remote.host=127.0.0.1,remote.port={remote}")
    return f"socket,id=car0,listen=127.0.0.1:{pa}" if car == "A" else f"socket,id=car0,connect=127.0.0.1:{pa}"


def qemu_cmd(car, serial, mode, base, single_nic):
    cmd = [rb.QEMU, "-machine", "virt-7.2,gic-version=3", "-accel", "tcg", "-cpu", "cortex-a76", "-smp", "2",
           "-m", "1024", "-kernel", "ifs.bin", "-drive", "file=disk-qemu.vmdk,if=none,id=drv0,snapshot=on",
           "-device", "virtio-blk-device,drive=drv0"]
    if not single_nic:
        cmd += ["-netdev", "user,id=net0", "-device", "virtio-net-device,netdev=net0"]
    cmd += ["-netdev", link_args(car, mode, base), "-device", f"virtio-net-device,netdev=car0,mac={MAC[car]}",
            "-object", "rng-random,filename=/dev/urandom,id=rng0", "-device", "virtio-rng-device,rng=rng0",
            "-display", "none", "-monitor", "none", "-serial", f"file:{serial}"]
    return cmd


def link_mode(requested):
    if requested != "auto":
        return requested
    try:
        done = subprocess.run([rb.QEMU, "-netdev", "help"], capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.TimeoutExpired):
        return "socket"
    return "dgram" if "dgram" in (done.stdout + done.stderr) else "socket"


def rss_kb(pid):
    out = subprocess.run(["/bin/ps", "-o", "rss=", "-p", str(pid)], capture_output=True, text=True).stdout.strip()
    return int(out or 0)


def run_pair(run_dir, number, a, mode):
    out = run_dir / f"pair{number}"
    if (out / "summary.json").exists():
        rb.log.info("pair %d already done, skipping", number)
        return 0
    out.mkdir(parents=True, exist_ok=True)
    if subprocess.run(["/usr/bin/pgrep", "-x", "qemu-system-aarch64"], capture_output=True).returncode == 0:
        rb.log.error("ERROR another QEMU is running; the two-VM pair is not started")
        return 5
    free = rb.free_percent()
    if free is not None and free < 30:
        rb.log.error("ERROR memory free %s%% < 30%% before the pair", free)
        return 6
    serial = {c: out / f"{c.lower()}.serial.log" for c in "AB"}
    procs, started = {}, time.time()
    status, peak, text, b_end = "timeout", {"A": 0, "B": 0}, {"A": "", "B": ""}, None
    try:
        for car in "AB":
            serial[car].write_text("", encoding="utf-8")
            procs[car] = subprocess.Popen(qemu_cmd(car, serial[car], mode, a.port_base + 2 * number, a.single_nic),
                                          cwd=run_dir / f"car{car}" / "tree/qemu_image/output",
                                          stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            time.sleep(2)
        last_report = started
        while time.time() - started < a.max_seconds + 120:
            time.sleep(5)
            for car in "AB":
                peak[car] = max(peak[car], rss_kb(procs[car].pid))
                text[car] = serial[car].read_text(encoding="utf-8", errors="replace")
            ended = {c: rb.END_MARK in text[c] for c in "AB"}
            if ended["A"] and ended["B"]:
                status = "end"
                break
            if ended["B"]:
                b_end = b_end or time.time()
                if time.time() - b_end > 60:
                    status = "a-no-end"
                    break
            if any(text[c].count(rb.START_MARK) > 1 for c in "AB"):
                status = "reset"
                break
            if any(procs[c].poll() is not None for c in "AB"):
                status = "qemu-exited"
                break
            if (peak["A"] + peak["B"]) / 1024 > a.rss_limit_mb:
                status = "rss-limit"
                break
            if time.time() - last_report >= 60:
                last_report = time.time()
                free = rb.free_percent()
                rb.log.info("pair %d running %.0f s, %d trial lines, RSS A/B %d/%d MB, memory free %s%%", number,
                            last_report - started, len(PROCN.findall(text["B"])), peak["A"] // 1024, peak["B"] // 1024, free)
                if free is not None and free < 20:
                    status = "low-memory"
                    break
    finally:
        for proc in procs.values():
            proc.kill()
            proc.wait(timeout=60)
    for car in "AB":
        text[car] = serial[car].read_text(encoding="utf-8", errors="replace")
    seconds = round(time.time() - started)
    trials = [{"row": m[0], "trial": int(m[1]), "reason": m[3], "brake": int(m[4]), "safe": int(m[6])}
              for m in rb.PROC_LINE.findall(text["B"])]
    (out / "trials.tsv").write_text(
        "row\ttrial\treason\tonset_to_brake_ms\tonset_to_safe_ms\n"
        + "".join(f"{t['row']}\t{t['trial']}\t{t['reason']}\t{t['brake']}\t{t['safe']}\n" for t in trials), encoding="utf-8")
    info = {"pair": number, "status": status, "seconds": seconds, "link": mode, "single_nic": a.single_nic,
            "qemu_peak_rss_mb": {c: round(peak[c] / 1024) for c in "AB"}, "trial_lines": len(trials),
            "procn_lines": len(PROCN.findall(text["B"]))}
    if status in ("low-memory", "rss-limit"):
        rb.log.error("ERROR pair %d stopped: %s", number, json.dumps(info))
        return 6
    if status not in ("end", "a-no-end"):
        rb.log.error("ERROR pair %d: %s (logs kept in %s)", number, json.dumps(info), out)
        return 5
    (out / "summary.json").write_text(json.dumps(info, indent=1), encoding="utf-8")
    rb.log.info("pair %d done: %s", number, json.dumps(info))
    return 0


def shell_ok(text):
    with tempfile.NamedTemporaryFile("w", suffix=".sh", delete=False) as handle:
        handle.write('run() { n=$1; shift; "$@"; }\n' + text)
        name = handle.name
    try:
        return subprocess.run(["bash", "-n", name], capture_output=True).returncode == 0
    finally:
        os.unlink(name)


def selftest():
    a = argparse.Namespace(wait_s=300, max_seconds=1500, drop=10, dup=10, reorder=10)
    bad = 0
    for car in "AB":
        text = render(car, a).replace("__TRIALS__", "4")
        ok = not leftover(text) and shell_ok(text) and MAC[car] in text and IP[car] in text
        print(f"case commands car {car}: rendered, no placeholder left, bash -n: {'PASS' if ok else 'FAIL'}")
        bad += not ok
    da, db = link_args("A", "dgram", 47100), link_args("B", "dgram", 47100)
    ok = "local.port=47100" in da and "remote.port=47101" in da and "local.port=47101" in db and "remote.port=47100" in db
    print(f"case dgram link is symmetric: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    ok = "listen=127.0.0.1:47100" in link_args("A", "socket", 47100) and "connect=127.0.0.1:47100" in link_args("B", "socket", 47100)
    print(f"case socket fallback listen/connect: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    two, one = qemu_cmd("A", "s.log", "dgram", 47100, False), qemu_cmd("A", "s.log", "dgram", 47100, True)
    ok = two.count("-netdev") == 2 and one.count("-netdev") == 1 and f"virtio-net-device,netdev=car0,mac={MAC['A']}" in one
    print(f"case QEMU arguments, two NICs and --single-nic: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    ok = leftover(COMMANDS_B) != [] and not shell_ok(render("B", a).replace("\nfi\n", "\n", 1))
    print(f"case negative: an unrendered file and a broken file are both caught: {'PASS' if ok else 'FAIL'}")
    bad += not ok
    print("RUN-BRAKE-NET SELFTEST FAIL" if bad else "RUN-BRAKE-NET SELFTEST ALL PASS (6 cases)")
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", default="n_smoke")
    ap.add_argument("--pairs", type=int, default=1)
    ap.add_argument("--trials", type=int, default=4, help="per pair, even: first half clean, second half impaired")
    ap.add_argument("--max-seconds", type=int, default=1500)
    ap.add_argument("--wait-s", type=int, default=300, help="how long each side waits for the other at the echo row")
    ap.add_argument("--drop", type=int, default=10)
    ap.add_argument("--dup", type=int, default=10)
    ap.add_argument("--reorder", type=int, default=10)
    ap.add_argument("--link", choices=("auto", "dgram", "socket"), default="auto")
    ap.add_argument("--single-nic", action="store_true", help="no -netdev user: the car link is the only NIC")
    ap.add_argument("--port-base", type=int, default=47100)
    ap.add_argument("--rss-limit-mb", type=int, default=1800)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not re.fullmatch(r"[A-Za-z0-9_]+", a.tag) or a.trials < 2 or a.trials % 2:
        print("ERROR tag must be letters, digits or _; --trials must be even and >= 2", file=sys.stderr)
        return 2
    run_dir = rb.HERE / "runs" / a.tag
    run_dir.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(run_dir / "run.log"), logging.StreamHandler(sys.stdout)])
    missing = [str(p) for p in (rb.PUBLIC / "j24c/qnx_target", rb.SDP / "qnxsdp-env.sh", Path(rb.QEMU)) if not p.exists()]
    if missing:
        rb.log.error("ERROR missing: %s", ", ".join(missing))
        return 2
    if subprocess.run(["docker", "info"], capture_output=True).returncode != 0:
        rb.log.error("ERROR Docker is not running")
        return 2
    if not rb.ensure_licence_volume(run_dir / "setup.log"):
        rb.log.error("ERROR could not prepare the licence volume")
        return 2
    rb.BINS = (rb.BINS + " v2v-netbridge").strip()
    rb.ROWS = ("net_peer_stale",)
    for car in "AB":
        rb.COMMANDS = render(car, a)
        if leftover(rb.COMMANDS):
            rb.log.error("ERROR placeholders left in the car %s commands: %s", car, leftover(rb.COMMANDS))
            return 2
        (run_dir / f"car{car}").mkdir(exist_ok=True)
        code = rb.build_image(run_dir / f"car{car}", a.trials, True)
        if code:
            return code
    mode = link_mode(a.link)
    rb.log.info("car link: -netdev %s (%s)", mode, "listed by this QEMU" if mode == "dgram" else "dgram not listed or forced")
    for number in range(1, a.pairs + 1):
        code = run_pair(run_dir, number, a, mode)
        if code:
            return code
    rb.log.info("DONE %d pair(s); judge with: python3 tools/net_verify.py %s --pairs %d --trials %d", a.pairs, run_dir, a.pairs, a.trials)
    return 0


if __name__ == "__main__":
    sys.exit(main())
