#!/usr/bin/env python3
"""One-take runner: in ONE boot of each car (two QEMU VMs), the full chain
   car A beacons over the car link -> car B's J24C gate holds a permit through /dev/v2v_ttl -> car A's gate is SIGKILLed
   -> car A's beacon stops -> car B's gate revokes (peer_stale) -> car B's actuation brakes.

Supports optional QNX security policy (secpol) on car B (--secpol-b), car A (--secpol-a), or both (--secpol-both),
plus --no-net-rules for the negative control proving secpol blocks UDP when the network addendum is omitted.

Usage:  python3 run_onetake.py --tag ots_try1 --trials 2 --secpol-b
        python3 run_onetake.py --tag ots_both_try1 --trials 2 --secpol-both
        python3 run_onetake.py --tag ots_neg --trials 2 --secpol-both --no-net-rules
        python3 run_onetake.py --tag ots_main --trials 18 --secpol-both
        python3 run_onetake.py --selftest                          (no QEMU, no Docker)
Results: runs/<tag>/pair1/{a.serial.log,b.serial.log,trials.tsv,summary.json},
         runs/<tag>/policy_check.txt, runs/<tag>/onetake_verify.log, runs/<tag>/run.log
Exit: 0 PASS, 1 judged FAIL or INCONCLUSIVE, 2 setup, 3 compile, 4 image, 5 pair/secpol failed, 6 stopped (memory).
Guards (from run_brake_net): no other qemu-system-aarch64 may run; memory free >= 30 % at start, >= 20 % during the run.
"""
import argparse
import logging
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
os.environ.setdefault("BRAKE_PUBLIC", str(HERE.parent.parent))

import run_brake as rb  # noqa: E402
import run_brake_net as rn  # noqa: E402

ROW = "dev_net_peer_stale"
POLICY_REL = "policy/qnx_secpol.policy_combined.txt"
POLICY_SRC_REL = "boot/evidence/j24b/qnx/qnx_secpol.policy_combined.txt"
RESMGR_ADD_REL = "j24c/qnx_target/secpol/j24y_resmgr_addendum.txt"
NET_ADD_REL = "j24c/qnx_target/secpol/onetake_net_addendum.txt"

NETUP_SECPOL = r"""J=/tmp/j23b
B=/system/bin
JT=__TRIALS__
rm -rf $J; mkdir -p $J
SECPOL=no
for f in /proc/boot/build/options /ifs/build/options; do
  if [ -f "$f" ]; then
    v=$(sed -n -E "s/^OPT_SECPOL=['\"]?([a-z]+)['\"]?$/\1/p" "$f" | head -1)
    if [ -n "$v" ]; then SECPOL=$v; break; fi
  fi
done
echo "[BRAKE] mode secpol=${SECPOL}"
if [ -e /proc/boot/secpol.bin ]; then echo "J23B-SECPOL-FILE present"; else echo "J23B-SECPOL-FILE absent"; fi
ont() { t=$1; shift; if [ "$SECPOL" = secure ]; then on -T "$t" "$@"; else "$@"; fi; }
if [ "$SECPOL" = secure ]; then export J23B_MODE=secpol; export J23B_ON=1; else export J23B_MODE=nopol; unset J23B_ON; fi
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

COMMANDS_A = NETUP_SECPOL + r"""mkdir -p $J/a
$B/v2v-j23b provision $J/a
if [ "$SECPOL" = secure ]; then chown 1310:1310 $J/a $J/a/* 2>/dev/null || true; fi
if [ "$CARIF" != ABSENT ]; then
  run net_echo_srv $B/v2v-netbridge echo-server --port 47000 --wait-s __WAIT__
  run nettx ont j23b_test_t $B/v2v-j23b nettx --dir $J/a --bin $B/v2v-j23b --bind-port 47001 --x 8000 --max-s __MAXS__ --ident uid
else
  echo "[NET] SKIP car A: no car interface"
fi
echo "[SECPOL-SLOG] start"; slog2info 2>/dev/null | grep -iE "denied|ability|secpol" | tail -n 25; echo "[SECPOL-SLOG] end"
echo "[NET] A done"
"""

RESMGR = r"""
ystart_resmgr() {
  rm -f $J/resmgr.log
  if [ "$SECPOL" = secure ]; then
    on -T v2v_resmgr_t $B/v2v-g10-resmgr-b4 --server --car-uid 1310 --drop-uid 1310 --path /dev/v2v_ttl --allow-unsigned --quiet --resv-time-div 5 > $J/resmgr.log 2>&1 &
  else
    $B/v2v-g10-resmgr-b4 --server --car-uid 1310 --drop-uid 1310 --path /dev/v2v_ttl --allow-unsigned --quiet --resv-time-div 5 > $J/resmgr.log 2>&1 &
  fi
  RP=$!
  yi=0; while [ ! -e /dev/v2v_ttl ] && [ $yi -lt 10 ]; do sleep 1; yi=$((yi+1)); done
  RP_REAL=$(sed -n 's/.*resmgr_attach OK.*pid \([0-9][0-9]*\).*/\1/p' $J/resmgr.log 2>/dev/null | head -1)
  if [ -z "$RP_REAL" ]; then RP_REAL=$RP; fi
  export J24Y_RESMGR_PID=$RP_REAL
  echo "[ONETAKE] trial=$1 /dev/v2v_ttl $([ -e /dev/v2v_ttl ] && echo present || echo ABSENT) after ${yi}s pid=${RP_REAL}"
  if [ ! -e /dev/v2v_ttl ]; then grep -v '^==' $J/resmgr.log 2>/dev/null | head -8; fi
}
ystop_resmgr() {
  kill -9 $RP_REAL $RP 2>/dev/null
  wait $RP 2>/dev/null
  yi=0; while [ -e /dev/v2v_ttl ] && [ $yi -lt 5 ]; do sleep 1; yi=$((yi+1)); done
}
otrows() {
  k=$1
  while [ $k -lt $2 ]; do
    ystart_resmgr $k
    run ot_$k ont j23b_test_t $B/test_j23b_proc $B $J/ot_$k --tag ot --trials 1 --first $k --only dev_net_peer_stale; rm -rf $J/ot_$k
    ystop_resmgr
    k=$((k+1))
  done
}
"""

COMMANDS_B = NETUP_SECPOL + RESMGR + r"""echo "[ONETAKE] car B: one boot, row dev_net_peer_stale, resmgr=$([ -x $B/v2v-g10-resmgr-b4 ] && echo present || echo ABSENT)"
if [ "$CARIF" != ABSENT ]; then
  run net_echo $B/v2v-netbridge echo-client --dst __PEER__ --port 47000 --n 500 --gap-ms 10 --wait-s __WAIT__
  export J24N_PEER_IP=__PEER__
  export J24N_PEER_PORT=47001
  export J24N_BIND_PORT=47002
  H=$((JT/2))
  export J24N_DROP=0
  export J24N_DUP=0
  export J24N_REORDER=0
  echo "[NET] rows clean first=0 n=$H"
  otrows 0 $H
  export J24N_DROP=__DROP__
  export J24N_DUP=__DUP__
  export J24N_REORDER=__REORD__
  echo "[NET] rows impaired first=$H n=$((JT-H)) drop=__DROP__ dup=__DUP__ reorder=__REORD__ (injected in car B's receiver)"
  otrows $H $JT
  $B/v2v-netbridge ctl --dst __PEER__ --port 47001 --kind bye
else
  echo "[NET] SKIP rows: no car interface"
fi
echo "[SECPOL-SLOG] start"; slog2info 2>/dev/null | grep -iE "denied|ability|secpol" | tail -n 25; echo "[SECPOL-SLOG] end"
echo "[NET] B done"
"""

DEV_LINE = re.compile(r"\[ONETAKE\] trial=(\d+) /dev/v2v_ttl (present|ABSENT)")
PROC_ENTRIES = re.compile(r"\[PROC\]\s+dev_net_peer_stale\s+\S+\s+trial\s+(\d+)\s.*?\bentries\s+(\d+)")
PROCY_LINE = re.compile(
    r"\[PROCY\]\s+dev_net_peer_stale\s+trial\s+(\d+)\s.*?\bj24c\s+(\d+)\s+resv\s+(\S+)\s+held\s+(\d+)\s.*?\brev\s+(\S+)"
)
# Any permission refusal seen on the serial console counts: the slog2info line, a libc message, or a role that
# reports errno 1 (EPERM) or 13 (EACCES) (12-14 negative control: "[neta] NTX-ERROR socket/bind port=47001 errno=1" was missed).
# Other errno values are not permission refusals (brake_secpol boot1 has 6 normal "GATE_OPEN failed errno=2" start/stop races).
DENIAL_RE = re.compile(r"(failed to use ability|Operation not permitted|Permission denied|\bEPERM\b|\bEACCES\b|\berrno=(?:1|13)\b)", re.IGNORECASE)


def assemble_policy(public_dir, include_net_rules=True):
    """Build combined policy text from base + resmgr addendum (+ optional net addendum). Raises FileNotFoundError if missing."""
    base_p = Path(public_dir) / POLICY_SRC_REL
    resmgr_p = Path(public_dir) / RESMGR_ADD_REL
    net_p = Path(public_dir) / NET_ADD_REL
    required = [base_p, resmgr_p] + ([net_p] if include_net_rules else [])
    for p in required:
        if not p.is_file():
            raise FileNotFoundError(f"missing policy file: {p}")
    parts = [base_p.read_text(encoding="utf-8").rstrip(), resmgr_p.read_text(encoding="utf-8").rstrip()]
    if include_net_rules:
        parts.append(net_p.read_text(encoding="utf-8").rstrip())
    return "\n\n".join(parts) + "\n"


def make_prepare_tree(secpol_on, include_net_rules):
    orig_prepare = rb.prepare_tree

    def _prepare(tree, trials, fix=False):
        orig_prepare(tree, trials, fix)
        options = Path(tree) / "qemu_image/local/options"
        if secpol_on:
            policy_text = assemble_policy(rb.PUBLIC, include_net_rules=include_net_rules)
            policy_dir = Path(tree) / "policy"
            policy_dir.mkdir(parents=True, exist_ok=True)
            (policy_dir / Path(POLICY_REL).name).write_text(policy_text, encoding="utf-8")
            options.write_text(f"OPT_SECPOL='secure'\nOPT_USB='no'\nOPT_POLICY='/workspace/{POLICY_REL}'\n", encoding="utf-8")
        else:
            options.write_text("OPT_SECPOL='no'\nOPT_USB='no'\n", encoding="utf-8")

    return _prepare


def check_car_secpol(car, serial_path, expected_secpol):
    """Verify secpol activation markers and check for policy denials. Returns (active_ok, denial_lines, report_lines)."""
    text = serial_path.read_text(encoding="utf-8", errors="replace") if serial_path.exists() else ""
    has_secure = "mode secpol=secure" in text
    has_file = "J23B-SECPOL-FILE present" in text
    has_no = "mode secpol=no" in text
    denials = [ln.strip() for ln in text.splitlines() if DENIAL_RE.search(ln)]
    if expected_secpol:
        active_ok = has_secure and has_file
    else:
        active_ok = has_no
    report = [
        f"car {car}: requested secpol={'secure' if expected_secpol else 'no'} | "
        f"mode secpol=secure {'yes' if has_secure else 'NO'} | "
        f"J23B-SECPOL-FILE present {'yes' if has_file else 'NO'} | denials={len(denials)}"
    ]
    for d in denials[:10]:
        report.append(f"  car {car} DENIAL: {d}")
    return active_ok, denials, report


def own_checks(b_serial, trials):
    """/dev/v2v_ttl present, car B entered with permit, and PROCY confirms j24c+devctl:granted+held+peer_stale."""
    text = b_serial.read_text(encoding="utf-8", errors="replace") if b_serial.exists() else ""
    dev = {int(m[0]): m[1] for m in DEV_LINE.findall(text)}
    ent = {int(m[0]): int(m[1]) for m in PROC_ENTRIES.findall(text)}
    py = {int(m[0]): (int(m[1]), m[2], int(m[3]), m[4]) for m in PROCY_LINE.findall(text)}
    lines, ok = [], True
    for k in range(trials):
        d, e, p = dev.get(k, "missing"), ent.get(k), py.get(k)
        p_ok = p is not None and p[0] == 1 and p[1] == "devctl:granted" and p[2] == 1 and p[3] == "peer_stale"
        good = d == "present" and e is not None and e >= 1 and p_ok
        ok &= good
        p_desc = f"j24c={p[0]},resv={p[1]},held={p[2]},rev={p[3]}" if p is not None else "procy=missing"
        lines.append(f"CHECK ONETAKE trial {k} {'PASS' if good else 'FAIL'} dev_v2v_ttl={d} entries={e if e is not None else 'missing'} {p_desc}")
    lines.append(f"CHECK ONETAKE-CHAIN {'PASS' if ok else 'FAIL'} trials={trials} dev_present={sum(v == 'present' for v in dev.values())} "
                 f"entered={sum(1 for v in ent.values() if v >= 1)} procy_ok={sum(1 for p in py.values() if p[0]==1 and p[1]=='devctl:granted' and p[2]==1 and p[3]=='peer_stale')}")
    return ok, lines


def render_a(a):
    text = COMMANDS_A
    for key, value in (("__MAC__", rn.MAC["A"]), ("__CAR__", "A"), ("__IP__", rn.IP["A"]), ("__PEER__", rn.IP["B"]),
                       ("__WAIT__", str(a.wait_s)), ("__MAXS__", str(a.max_seconds))):
        text = text.replace(key, value)
    return text


def render_b(a):
    text = COMMANDS_B
    for key, value in (("__MAC__", rn.MAC["B"]), ("__CAR__", "B"), ("__IP__", rn.IP["B"]), ("__PEER__", rn.IP["A"]),
                       ("__WAIT__", str(a.wait_s)), ("__DROP__", str(a.drop)), ("__DUP__", str(a.dup)),
                       ("__REORD__", str(a.reorder))):
        text = text.replace(key, value)
    return text


def selftest():
    class A:
        wait_s, max_seconds, drop, dup, reorder = 300, 1500, 10, 10, 10
    ca = render_a(A)
    cb = render_b(A)
    results = [
        ("no placeholders left in car A", rn.leftover(ca) == []),
        ("no placeholders left in car B", rn.leftover(cb) == []),
        ("car A shell syntax", rn.shell_ok(ca)),
        ("car B shell syntax", rn.shell_ok(cb)),
        ("car B runs the one-take row", "--only dev_net_peer_stale" in cb and "ystart_resmgr" in cb),
        ("secpol command rendering (A & B)", "on -T v2v_resmgr_t" in cb and "ont j23b_test_t" in cb and "ont j23b_test_t" in ca and "J23B-SECPOL-FILE present" in cb),
        ("public tree has the row", ROW in (rb.PUBLIC / "j24c/qnx_target/tests/test_j23b_proc.c").read_text()),
    ]
    pol_full = assemble_policy(rb.PUBLIC, include_net_rules=True)
    pol_nonet = assemble_policy(rb.PUBLIC, include_net_rules=False)
    results.append(("3-part policy has base + resmgr + net rules",
                    "type j23b_gate_t;" in pol_full and "v2v_resmgr_t" in pol_full and "allow j23b_radio_t io_sock_t:channel connect;" in pol_full))
    results.append(("no-net-rules policy omits net addendum",
                    "v2v_resmgr_t" in pol_nonet and "allow j23b_radio_t io_sock_t:channel connect;" not in pol_nonet))
    missing_rejected = False
    try:
        assemble_policy(Path("/nonexistent_dir_for_selftest"), include_net_rules=True)
    except FileNotFoundError:
        missing_rejected = True
    results.append(("missing policy file refuses to run", missing_rejected))

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td) / "onetake_selftest_b.log"
        good = ("mode secpol=secure\nJ23B-SECPOL-FILE present\n"
                "[ONETAKE] trial=0 /dev/v2v_ttl present after 1s pid=7\n"
                "[PROC] dev_net_peer_stale   N/dev+stale trial 0 should 0 blocked 0 entries 1 wo(act/oracle) 0/0\n"
                "[PROCY] dev_net_peer_stale trial 0 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 1 resv devctl:granted held 1 issue_pre 1 rev peer_stale\n"
                "[ONETAKE] trial=1 /dev/v2v_ttl present after 1s pid=8\n"
                "[PROC] dev_net_peer_stale   N/dev+stale trial 1 should 0 blocked 0 entries 1 wo(act/oracle) 0/0\n"
                "[PROCY] dev_net_peer_stale trial 1 map_ok 1 ystart 0 yend 1500 yx0 -600 j24c 1 resv devctl:granted held 1 issue_pre 1 rev peer_stale\n")
        tmp.write_text(good, encoding="utf-8")
        results.append(("own checks pass on a good log", own_checks(tmp, 2)[0]))
        act_ok, dens, _ = check_car_secpol("B", tmp, True)
        results.append(("secpol check passes with secure + file + 0 denials", act_ok and len(dens) == 0))
        tmp.write_text(good.replace("trial=1 /dev/v2v_ttl present", "trial=1 /dev/v2v_ttl ABSENT"), encoding="utf-8")
        results.append(("own checks fail when /dev/v2v_ttl is absent", not own_checks(tmp, 2)[0]))
        tmp.write_text(good.replace("trial 1 should 0 blocked 0 entries 1", "trial 1 should 0 blocked 1 entries 0"), encoding="utf-8")
        results.append(("own checks fail when car B never entered", not own_checks(tmp, 2)[0]))
        tmp.write_text(good + "failed to use ability channel_connect\n", encoding="utf-8")
        _, dens2, _ = check_car_secpol("B", tmp, True)
        results.append(("secpol check catches policy denial", len(dens2) == 1))
        tmp.write_text(good + "[neta] t=15729 NTX-ERROR socket/bind port=47001 errno=1\n", encoding="utf-8")
        _, dens3, _ = check_car_secpol("A", tmp, True)
        results.append(("secpol check catches a role errno=1 refusal", len(dens3) == 1))
        tmp.write_text(good + "[neta] NTX-KILL trial=0 rc=0 errno=0 hang_errno 0\n", encoding="utf-8")
        _, dens4, _ = check_car_secpol("A", tmp, True)
        results.append(("errno=0 is not a denial", len(dens4) == 0))
        tmp.write_text(good + "[act] t=91 GATE_OPEN failed errno=2\n", encoding="utf-8")
        _, dens5, _ = check_car_secpol("A", tmp, True)
        results.append(("errno=2 (ENOENT race) is not a denial", len(dens5) == 0))

    for name, ok in results:
        print(f"case {name}: {'PASS' if ok else 'FAIL'}")
    bad = sum(not ok for _, ok in results)
    print("SELFTEST " + ("ALL PASS" if not bad else f"FAIL ({bad})"))
    return 0 if not bad else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", default="ot_smoke")
    ap.add_argument("--trials", type=int, default=2, help="even: first half clean, second half impaired")
    ap.add_argument("--max-seconds", type=int, default=1500)
    ap.add_argument("--wait-s", type=int, default=300)
    ap.add_argument("--drop", type=int, default=10)
    ap.add_argument("--dup", type=int, default=10)
    ap.add_argument("--reorder", type=int, default=10)
    ap.add_argument("--link", choices=("auto", "dgram", "socket"), default="auto")
    ap.add_argument("--single-nic", action=argparse.BooleanOptionalAction, default=True,
                    help="default True: single virtio-net keeps virtio-rng at 0xa003a00 for startup.sh")
    ap.add_argument("--secpol-a", action="store_true", help="enable QNX secpol on car A")
    ap.add_argument("--secpol-b", action="store_true", help="enable QNX secpol on car B")
    ap.add_argument("--secpol-both", action="store_true", help="enable QNX secpol on BOTH car A and car B")
    ap.add_argument("--no-net-rules", action="store_true", help="negative control: omit onetake_net_addendum.txt")
    ap.add_argument("--port-base", type=int, default=47100)
    ap.add_argument("--rss-limit-mb", type=int, default=1800)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.secpol_both:
        a.secpol_a = True
        a.secpol_b = True
    if not re.fullmatch(r"[A-Za-z0-9_]+", a.tag) or a.trials < 2 or a.trials % 2:
        print("ERROR tag must be letters, digits or _; --trials must be even and >= 2", file=sys.stderr)
        return 2
    run_dir = rb.HERE / "runs" / a.tag
    run_dir.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(run_dir / "run.log"), logging.StreamHandler(sys.stdout)])
    rb.log.info("public tree %s | secpol A=%s B=%s net_rules=%s", rb.PUBLIC, a.secpol_a, a.secpol_b, not a.no_net_rules)
    missing = [str(p) for p in (rb.PUBLIC / "j24c/qnx_target", rb.SDP / "qnxsdp-env.sh", Path(rb.QEMU)) if not p.exists()]
    if missing:
        rb.log.error("ERROR missing: %s", ", ".join(missing))
        return 2
    if ROW not in (rb.PUBLIC / "j24c/qnx_target/tests/test_j23b_proc.c").read_text():
        rb.log.error("ERROR the public tree has no row %s (wrong BRAKE_PUBLIC?)", ROW)
        return 2
    if a.secpol_a or a.secpol_b:
        try:
            assemble_policy(rb.PUBLIC, include_net_rules=not a.no_net_rules)
        except FileNotFoundError as exc:
            rb.log.error("ERROR %s", exc)
            return 2
    if subprocess.run(["docker", "info"], capture_output=True).returncode != 0:
        rb.log.error("ERROR Docker is not running")
        return 2
    if not rb.ensure_licence_volume(run_dir / "setup.log"):
        rb.log.error("ERROR could not prepare the licence volume")
        return 2
    rb.BINS = (rb.BINS + " v2v-netbridge").strip()
    rb.ROWS = (ROW,)
    rn.PROCN = re.compile(r"\[PROCN\]\s+dev_net_peer_stale\s+trial\s+(\d+)\s")
    orig_prepare = rb.prepare_tree
    try:
        for car in "AB":
            secpol_car = a.secpol_a if car == "A" else a.secpol_b
            rb.COMMANDS = render_a(a) if car == "A" else render_b(a)
            if rn.leftover(rb.COMMANDS):
                rb.log.error("ERROR placeholders left in the car %s commands: %s", car, rn.leftover(rb.COMMANDS))
                return 2
            (run_dir / f"car{car}").mkdir(exist_ok=True)
            rb.prepare_tree = make_prepare_tree(secpol_car, include_net_rules=not a.no_net_rules)
            code = rb.build_image(run_dir / f"car{car}", a.trials, True)
            if code:
                return code
    finally:
        rb.prepare_tree = orig_prepare

    mode = rn.link_mode(a.link)
    rb.log.info("car link: -netdev %s", mode)
    code = rn.run_pair(run_dir, 1, a, mode)
    if code:
        return code

    a_serial = run_dir / "pair1" / "a.serial.log"
    b_serial = run_dir / "pair1" / "b.serial.log"
    a_act, a_den, a_rep = check_car_secpol("A", a_serial, a.secpol_a)
    b_act, b_den, b_rep = check_car_secpol("B", b_serial, a.secpol_b)
    (run_dir / "policy_check.txt").write_text("\n".join(a_rep + b_rep) + "\n", encoding="utf-8")
    for ln in a_rep + b_rep:
        rb.log.info("%s", ln)
    if not a_act or not b_act:
        rb.log.error("ERROR secpol activation check failed (A=%s B=%s), boot rejected", a_act, b_act)
        return 5

    verify_log = run_dir / "onetake_verify.log"
    judge = subprocess.run([sys.executable, "-I", str(HERE.parent / "net_verify.py"), str(run_dir), "--pairs", "1",
                            "--trials", str(a.trials)], capture_output=True, text=True)
    ok, lines = own_checks(b_serial, a.trials)
    denial_ok = (len(a_den) == 0 if a.secpol_a else True) and (len(b_den) == 0 if a.secpol_b else True)
    pol_line = f"CHECK SECPOL-DENIALS {'PASS' if denial_ok else 'FAIL'} carA={len(a_den)} carB={len(b_den)}"
    verify_log.write_text(judge.stdout + judge.stderr + "\n".join(lines + [pol_line]) + "\n", encoding="utf-8")
    for line in (judge.stdout + "\n".join(lines + [pol_line])).splitlines():
        if line.startswith("CHECK"):
            rb.log.info("%s", line[:300])
    net_pass = "CHECK NET-VERIFY PASS" in judge.stdout
    if net_pass and ok and denial_ok:
        rb.log.info("ONETAKE PASS: %s", verify_log)
        return 0
    rb.log.error("ERROR ONETAKE FAIL (net_verify=%s own=%s denials=%s): %s",
                 "PASS" if net_pass else "not PASS", "PASS" if ok else "FAIL", "PASS" if denial_ok else "FAIL", verify_log)
    return 1


if __name__ == "__main__":
    sys.exit(main())
