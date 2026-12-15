#!/usr/bin/env python3
"""Re-judge secpol denials on finished one-take runs with run_onetake.check_car_secpol (no QEMU).
Writes <run>/policy_recheck.txt. Exit 0 if every run matches its expectation, 1 otherwise, 2 on setup error.
Expectation: tags given after --expect-denials must show >= 1 denial; all others must show 0.
Usage: recheck_denials.py TAG [TAG...] [--expect-denials NEGTAG [NEGTAG...]]"""
import sys, logging
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run_onetake as ro  # noqa: E402

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                    handlers=[logging.StreamHandler()])

def main(argv):
    neg = set()
    if "--expect-denials" in argv:
        i = argv.index("--expect-denials")
        neg = set(argv[i + 1:])
        argv = argv[:i] + argv[i + 1:]
    tags = argv
    if not tags:
        print("usage: recheck_denials.py TAG [TAG...]"); return 2
    bad = 0
    for tag in tags:
        run = HERE / "runs" / tag
        lines, total, ok_act = [], 0, True
        for car in ("a", "b"):
            sp = run / "pair1" / f"{car}.serial.log"
            if not sp.exists():
                logging.error("ERROR missing %s", sp); return 2
            act, dens, rep = ro.check_car_secpol(car.upper(), sp, True)
            ok_act &= act; total += len(dens); lines += rep
        expect_neg = tag in neg
        ok = ok_act and ((total >= 1) if expect_neg else (total == 0))
        verdict = "PASS" if ok else "FAIL"
        lines.append(f"RECHECK {tag} denials_total={total} expected={'>=1' if expect_neg else '0'} secpol_active={ok_act} -> {verdict}")
        (run / "policy_recheck.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        for ln in lines: logging.info(ln) if ok else logging.error("ERROR " + ln)
        bad += not ok
    return 1 if bad else 0

if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
