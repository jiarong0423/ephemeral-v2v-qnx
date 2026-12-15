# Reproduce: three levels, what each needs, and how we got here

## 1. Pick a level

| Level | Command | You need | Time on our Mac (arm64) | What it proves |
|---|---|---|---|---|
| 1. Host checks | `bash scripts/host_checks.sh` | C compiler, Rust (cargo), Python 3, Node | ~20 s | C and Rust unit tests; the headline numbers quoted in README and Devpost checked against the published summaries and logs; every published evidence file unchanged (SHA-256); the recorded QNX logs re-judged by the same checkers we used after the boots |
| 2. Host checks, full | `bash scripts/host_checks.sh --full` | as level 1 | ~13 min | level 1 plus the host-side adversarial replay and multi-car simulations |
| 3. QNX rerun | `QNX_SDP_DIR=<SDP 8.0.6> QNX_USER_DIR=<licence dir or docker volume> bash scripts/qnx_rerun.sh <new work dir> "stage learn j24b g23s j24c summary"` | QNX SDP 8.0.6 with a licence (free non-commercial licence from a QNX account), Docker (`linux/amd64`), `qemu-system-aarch64`, Python 3 | ~25 min (learn ~11 min, J24B ~2 min, G23S ~5 min, J24C ~5 min) | the policy learning boot, J24B, G23S and J24C compiled and booted on QNX 8.0.6, judged, and summarised in `<work dir>/RERUN_SUMMARY.txt` |

Level 3 runs one QEMU at a time, stops QEMU when free memory falls below 30 % (`RERUN_MIN_FREE_PCT`), and refuses a work dir inside
the repository. Exit codes: `2` setup, `3` learn, `4` J24B, `5` G23S, `6` J24C, `7` memory guard. Steps can be run alone:
`bash scripts/qnx_rerun.sh <work dir> "stage learn"` and later `... "j24b g23s j24c summary"` on the same work dir.
Our run of level 3: `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/README_RERUN.md`.

## 2. What you have to learn first (and what you do not)

| To do | You need to know | You do not need to know |
|---|---|---|
| Level 1 | how to run one bash command | QNX, `secpol`, QEMU |
| Read one result | the `PASS` / `FAIL` line names in `docs/CLAIMS_INDEX.md` (each row gives the claim, the file and the line) | how the checker works inside |
| Level 3 | where your SDP and licence are; that times are QEMU TCG emulator times (relative only) | how to write a `secpol` policy: the `learn` step boots `secpol` in learning mode, dumps the rules the programs used, and the later secure rounds merge that dump automatically |
| Change the code | C on QNX (`qcc`), resource managers, pulses, `secpol` types; the checker for your suite (`boot/scripts/j24b_qnx_check.py`, `scripts/g23_summary.py`, `j24c/scripts/j24c_qnx_check.py`) | Rust (the Rust port is a parity copy, not the brake path) |

## 3. How the security policy is learned (the `learn` step)
1. Build the J24 programs and boot with `secpol` in `develop` mode: nothing is refused, every permission the programs use is recorded.
2. The boot prints the rules between `=== G17-POLICY-DUMP START ===` and `=== G17-POLICY-DUMP END ===` (508 lines in our 2026-12-14 run).
3. J24B and J24C merge that dump with their own addendum (`*_policy_combined.txt`; rules not needed are listed in `*_policy_dropped.txt`) and boot in `secure` mode, where anything not in the policy is refused.
4. In the learning boot four checks are expected to fail and are not errors: `J23B-ISO` and `J23B-SIGNAL` (nothing is refused in learning mode), `J23B-PI` (the `nopi` negative control) and `J24-DEATH` (the `negb` negative control).
G23S does not learn: it uses the fixed base policy `g23/qnx_target/secpol/g23_base_g17f_combined.txt` plus `g23_addendum.txt`.

## 4. What we sped up or made checkable (measured 2026-12-14)

| Change | Before | After |
|---|---|---|
| Boot guard (`boot/scripts/j23d_qnx_check.py`, new) | missing: every boot ran to its time limit (learning boot `3,634 s`) | stops at the end marker (learning boot `646 s`) and reports a QEMU reset |
| QNX rerun | steps assembled by hand from several folders | `scripts/qnx_rerun.sh`, one command, ~25 min |
| Re-judging the 2026-12-14 QNX logs | needed a QNX boot | host check step, `1 s` (`J24C_INPUTS_DIR` lets the J24C checker read published inputs) |
| Tampered logs | not tested | one refusal changed to "allowed" fails G23S `CHK-DENY`; the resume lines removed fail `J24B-SLM-LOOP` and `J24B-RESUME`; the switchover marker broken fails `GT-SW` |

## 5. How we got here (dates are the dates of the evidence)

| Date | Step | What we learned | Evidence |
|---|---|---|---|
| 2026-11-17 | Fairer baselines on the host simulator | a waiting car given our map, and cars that yield by habit, as baselines | `evidence/fair_baseline_20261117/` |
| 2026-11-18 | Clearance sweep (host simulation) | the rule needs passing space wider than the other car plus the clearance; `50 cm` kept | `docs/TECHNICAL_APPENDIX.md` section 2 |
| 2026-11-24/25 | J24B, J24C, G23S, RC1 on QNX 8.0.6 | `slm` restart loop, mode switchover and the security policy work on the target; the pre-registered budget premise (stale requests longer than the TTL) failed | `evidence/qnx_806/logs/` |
| 2026-12-01 | CPU offlining (`TimerDelegate`) | the TTL sweep keeps running while a CPU goes offline | `evidence/qnx_806/cpu_offline_20261201/` |
| 2026-12-08 | Two self-driving cars, hand-shake vs none (host simulation, `270,000` runs; a rerun made after the headline result) | the pre-registered two-car stratum, run with the locked comparison | `evidence/twoav_20261208/RESULTS.md` |
| 2026-12-09 | Brake repeat (6 boots, `146` gate kills) | brake onset after a gate kill, at crawl speed | `evidence/qnx_806/brake_repeat_20261209/` |
| 2026-12-13 | Round 8 (`secpol`, 6 boots) | randomized kill schedule, `480/480` braked | `docs/TECHNICAL_APPENDIX.md` section 4 |
| 2026-12-14 | Four suites, each with a control run | both-car one-take `18/18`, `TimerDelegate`, priority inheritance, same-batch brake | `docs/QNX_EVIDENCE_TABLE.md` |
| 2026-12-14 | Rerun of J24B, G23S, J24C from a repository snapshot of that day | one command now reruns the three suites; eight fixes made that possible, listed with before and after | `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/README_RERUN.md` |
