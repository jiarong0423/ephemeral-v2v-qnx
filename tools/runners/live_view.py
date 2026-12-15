#!/usr/bin/env python3
"""Live two-column console for the one-take two-VM run (for screen recording).

Tails the run's host log and both QEMU serial consoles while run_onetake.py runs, and prints each key event the moment
it appears: left column car A, right column car B. Every event line shows the real serial token it was parsed from.
No host paths, user names or host names are printed (they are scrubbed if they ever appear in a token).

Usage: python3 tools/live_view.py --tag TAG [--timeout 600]
Exit: 0 the run ended with ONETAKE PASS, 1 the run ended with FAIL, 2 setup error, 3 timed out.
"""
import argparse
import logging
import os
import re
import shutil
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNS = HERE / "runs"

RST, DIM, BOLD = "\033[0m", "\033[2m", "\033[1m"
GRN, RED, YEL, CYN, WHT = "\033[38;5;84m", "\033[38;5;203m", "\033[38;5;221m", "\033[38;5;117m", "\033[38;5;255m"

PATH_RE = re.compile(r"(/Users|/home|/private|/var/folders)/[^\s'\"]*")
USER_RE = re.compile(re.escape(os.environ.get("USER", "nobody-user")), re.IGNORECASE) if os.environ.get("USER") else None

# (source, regex, column, colour, label builder). Source: host | A | B.
RULES = [
    ("host", re.compile(r"compiling \(source fingerprint ([0-9a-f]+)\)"), "H", DIM, lambda m: f"compiling QNX target code (source {m.group(1)[:8]})"),
    ("host", re.compile(r"building the boot image"), "H", DIM, lambda m: "building QNX 8.0.6 boot image"),
    ("host", re.compile(r"car link: (.*)"), "H", CYN, lambda m: "booting two QEMU VMs, linked by a virtual network"),
    ("A", re.compile(r"\[BRAKE\] mode secpol=(\w+)"), "A", GRN, lambda m: f"security policy: {m.group(1)}"),
    ("B", re.compile(r"\[BRAKE\] mode secpol=(\w+)"), "B", GRN, lambda m: f"security policy: {m.group(1)}"),
    ("A", re.compile(r"NET-ECHO-SRV rx=(\d+)"), "A", WHT, lambda m: f"network check: received {m.group(1)}"),
    ("B", re.compile(r"NET-ECHO sent=(\d+) rcvd=(\d+) lost=(\d+)"), "B", WHT, lambda m: f"network check: {m.group(2)}/{m.group(1)} back, lost {m.group(3)}"),
    ("B", re.compile(r"\[ONETAKE\] trial=(\d+) /dev/v2v_ttl (present|ABSENT)"), "B", CYN, lambda m: f"trial {m.group(1)}: /dev/v2v_ttl {m.group(2)}"),
    ("A", re.compile(r"NTX-HELLO trial=(\d+)"), "A", CYN, lambda m: f"trial {m.group(1)}: gate up, beaconing to car B"),
    ("A", re.compile(r"NTX-KILL trial=(\d+) .*?rc=(-?\d+)"), "A", RED, lambda m: f"trial {m.group(1)}: GATE PROCESS KILLED (rc={m.group(2)})"),
    ("A", re.compile(r"NTX-ERROR (.*)"), "A", RED, lambda m: f"REFUSED: {m.group(1)}"),
    ("B", re.compile(r"\[PROC\] dev_net_peer_stale .*?trial (\d+) .*?entries (\d+) .*?\(peer_stale\) onset->brake (-?\d+)"), "B", GRN,
     lambda m: f"trial {m.group(1)}: car A silent -> BRAKE after {m.group(3)} ms"),
    ("B", re.compile(r"\[PROCY\] dev_net_peer_stale trial (\d+) .*?resv (\S+) held (\d+)"), "B", WHT,
     lambda m: f"trial {m.group(1)}: permit from /dev/v2v_ttl {m.group(2).replace('devctl:', '')}"),
    ("B", re.compile(r"\[PROCN\] dev_net_peer_stale trial (\d+) .*?peer_dup (\d+)"), "B", YEL,
     lambda m: f"trial {m.group(1)}: {m.group(2)} duplicate frames refused" if m.group(2) != "0" else None),
    ("host", re.compile(r"CHECK ONETAKE trial (\d+) (PASS|FAIL)"), "H", GRN, lambda m: f"CHECK trial {m.group(1)}: {m.group(2)}"),
    ("host", re.compile(r"CHECK ONETAKE-CHAIN (PASS|FAIL) trials=(\d+)"), "H", GRN, lambda m: f"CHECK ONETAKE-CHAIN {m.group(1)} ({m.group(2)} trials)"),
    ("host", re.compile(r"ONETAKE (PASS|FAIL)"), "H", BOLD, lambda m: f"ONETAKE {m.group(1)}"),
]


def scrub(s):
    s = PATH_RE.sub("<path>", s)
    if USER_RE:
        s = USER_RE.sub("<user>", s)
    return s


class Tail:
    def __init__(self, path):
        self.path, self.pos, self.buf = path, 0, ""

    def lines(self):
        if not self.path.exists():
            return []
        with self.path.open("r", errors="replace") as f:
            f.seek(self.pos)
            data = f.read()
            self.pos = f.tell()
        self.buf += data.replace("\r", "")
        *done, self.buf = self.buf.split("\n")
        return done


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--timeout", type=int, default=600)
    a = ap.parse_args()
    run = RUNS / a.tag
    logging.basicConfig(filename=str(HERE / "runs" / f"live_view_{a.tag}.log"), level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    width = max(100, min(shutil.get_terminal_size((140, 40)).columns, 180))
    col = (width - 3) // 2
    tails = {"host": Tail(run / "run.log"), "A": Tail(run / "pair1" / "a.serial.log"), "B": Tail(run / "pair1" / "b.serial.log")}
    t0 = time.monotonic()
    print(f"{BOLD}{'CAR A  (QEMU VM 1, QNX 8.0.6)':<{col}} | CAR B  (QEMU VM 2, QNX 8.0.6){RST}")
    print("-" * width)
    verdict = None
    while verdict is None:
        if time.monotonic() - t0 > a.timeout:
            logging.error("ERROR timed out after %ss", a.timeout)
            print(f"{RED}ERROR live view timed out{RST}")
            return 3
        any_new = False
        for src, tail in tails.items():
            for ln in tail.lines():
                for rsrc, rx, where, colour, label in RULES:
                    if rsrc != src:
                        continue
                    m = rx.search(ln)
                    if not m:
                        continue
                    text = label(m)
                    if text is None:
                        continue
                    any_new = True
                    stamp = f"{time.monotonic() - t0:6.1f}s"
                    token = scrub(m.group(0))[: col - 10]
                    logging.info("%s %s %s | %s", stamp, where, text, token)
                    if where == "H":
                        print(f"{DIM}{stamp}{RST}  {colour}{text}{RST}")
                    else:
                        head = f"{DIM}{stamp}{RST} {colour}{text[: col - 9]}{RST}"
                        sub = f"{DIM}        {token}{RST}"
                        pad = " " * (col + 3) if where == "B" else ""
                        print(pad + head)
                        print(pad + sub)
                    if src == "host" and rx.pattern.startswith("ONETAKE"):
                        verdict = m.group(1)
                    break
        if not any_new:
            time.sleep(0.2)
    print("-" * width)
    print(f"{BOLD}{GRN if verdict == 'PASS' else RED}ONETAKE {verdict}{RST}")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(1)
