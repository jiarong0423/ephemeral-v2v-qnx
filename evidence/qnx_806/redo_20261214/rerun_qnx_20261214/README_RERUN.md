# QNX 8.0.6 rerun of J24B, G23S and J24C (2026-12-14)

One command, from this repository as it is (after the 2026-12-14 fixes listed below), on QNX SDP 8.0.6 under QEMU `virt-7.2` TCG:

```bash
QNX_SDP_DIR=<QNX SDP 8.0.6> QNX_USER_DIR=<licence dir or docker volume> bash scripts/qnx_rerun.sh <new work dir>
```

Run 2026-12-14 21:22–21:45 (local time), macOS arm64 host, host load 1.4–2.7 at the start of each step, one QEMU at a time.
Source fingerprints (sha256 over `qnx_target`, build dirs excluded, first 16 hex): J24 / J24C tree `d1bd11f2f4bce60b`, G23 tree `a83375ee5621ac83`.
Local path prefixes in the runner logs were replaced by `<local-scratch>/` (see `docs/REDACTIONS.md`); the serial logs needed no change.

## Results

| Step | Verdict | Key lines |
|---|---|---|
| learn (secpol learning boot, develop) | PASS | policy dump 508 lines; `rej_format=0` in every actuation summary; boot 646 s (`learn/qnx_learn.serial.clean.log`) |
| J24B nopol | ALL PASS | kill `9505` → revoke `10065` → act stopped `10157` → new planner `10608` → new permit `10616` → resume `12328` (emulator ms) |
| J24B secpol | ALL PASS | kill `7303` → revoke `7845` (`542 ms`) → act stopped `7946` → new planner `8390` → new permit `8394` → resume `10126` (`j24b/qnx_all.log:60-64`) |
| G23S nopol | ALL PASS | root allowed `6/6`; post-drop `3,729/3,729` refused with `EACCES`; fault-window gap `21.560 / 41.025 ms` (`0.53×`) |
| G23S secpol | ALL PASS | `6/6` refused with `EPERM` as started, `4,075/4,075` after the uid drop, `0` allowed; gap `12.290 / 40.688 ms` (`0.30×`, limit `2×`); `n = 20,000` per condition (`g23s/qnx_summary.txt:48-51`) |
| J24C nopol | PASS except GC-BUDGET | `GT-SW` `420` episodes; `HANDSHAKE → MAP` `p99 12 ms`, max `14 ms`; `MAP → RETREAT` `p99 12 ms`, max `13 ms`; `0` moves without a permit |
| J24C secpol | PASS except GC-BUDGET | `GT-SW` `420` episodes; `HANDSHAKE → MAP` `p99 13 ms`, max `13 ms`; `MAP → RETREAT` `p99 12 ms`, max `14 ms` (budget `120 ms`); `0` moves without a permit (`j24c/qnx_all.log:69-74`) |

`GC-BUDGET` is reported `FAIL ... NOT-JUDGED`: it compares the run against a J23D baseline log that is not in this repository. Its
pre-registered premise (stale requests longer than the `500 ms` TTL) already failed on QNX 8.0.6 in five earlier boots
(`docs/TECHNICAL_APPENDIX.md`, "Pre-registered v1 budget premise"); the learn boot here shows the same (`load_act_p40` max `141.4 ms`).

Re-judge these logs on any host without QNX: `bash scripts/host_checks.sh` (step "12-14 QNX rerun logs re-judged").

## How this run differs from the 2026-11-24/25 records (kept unchanged in `evidence/qnx_806/logs/`)
- The secpol rounds of J24B and J24C merge a learn log. The learn log the 2026-11-24/25 runs merged (`evidence/g17/qnx_learn.serial.clean.log` of the work tree) is not in the repository, so the `learn` step
  regenerates it from the J24 programs, one trial per row (`scripts/j24_cmds_learn.txt` is written into the work tree; `j24c/scripts/j24_cmds.txt` keeps 5).
- G23S uses the repository base policy (`g23/qnx_target/secpol/g23_base_g17f_combined.txt`) and needs no learn log.
- J24C reads the G23S secpol stats of the same run (`g23s/g23_secpol_stats.csv`).

## Fixes made on 2026-12-14 so that the repository reruns as it is
| Fix | File | Before | After |
|---|---|---|---|
| Non-J24C builds sent an uninitialised permit | `j24c/qnx_target/src/v2v_j23b.c` (`#else` of `#ifdef V2V_J24C`) | J24B: actuation refused every permit (`rej_format=72`, `accepted=0`), both rounds FAIL | permits built; J24B ALL PASS, `rej_format=0` |
| Boot guard missing | `boot/scripts/j23d_qnx_check.py`, `j24c/scripts/j23d_qnx_check.py` (new) | every boot ran to its time limit (learn boot `3,634 s` for `~640 s` of work) | boot stops at the end marker; reset detection |
| libsocket missing | `boot/scripts/j24_compile.sh` | link error `setsockopt@@libsocket.so.4` | links |
| policy tool missing | `boot/scripts/j23b_policy_tool.py` (copy of the `j24c/scripts` file) | J24B preflight `ModuleNotFoundError` | preflight PASS |
| image options not tracked | `boot/scripts/j24b_qnx_all.sh`, `j24c/scripts/j24c_qnx_all.sh` | `ERROR no qemu_image/local/options` | defaults written, then set per round |
| J23D baseline missing | `j24c/scripts/j24c_gc_tool.py`, `j24c_qnx_all.sh`, `j24c_qnx_check.py` | self-test crashed (`FileNotFoundError`) | `GC-BUDGET` NOT-JUDGED; preflight tolerates only that; `J24C_INPUTS_DIR` for host re-judging |
| licence as docker volume | `g23/scripts/g23_qnx_all.sh` | `ERROR no QNX_USER_DIR` | directory or docker volume |
| no QNX rerun command | `scripts/qnx_rerun.sh` (new) | steps assembled by hand | one command, `stage learn j24b g23s j24c summary` |

Times are emulator times (QEMU TCG): relative only. Simulation values only; nothing certified.
