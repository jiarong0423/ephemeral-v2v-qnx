# Claims Index: Number → File:Line

The headline numbers of the Devpost page (`DEVPOST_DESCRIPTION.md`) and the numbers of earlier records, with the repository file they come from. Log paths are under `evidence/qnx_806/logs/` unless a directory is given. "Run" means a check you can repeat on the host without QNX.

## Headline QNX numbers of 2026-12-14

| Number | Meaning | Source |
|---|---|---|
| `18 / 18`; `508 ms`, `521 ms`; `199`; `500/500`; `0` | two-VM trials passed; median (`508.5`, printed without the decimal) and max from Car A's gate kill to Car B's brake; duplicated or reordered frames refused; echo packets returned; entries without a permit | `evidence/qnx_806/redo_20261214/ots_both_main/onetake_verify.log`, `trials.tsv` |
| `0 / 2`, `errno=1` | control without the network rules: trials judged; Car A's sender refused at bind | `evidence/qnx_806/redo_20261214/ots_both_neg/onetake_verify.log`, `a.serial.log` |
| `49.7–50.4` vs `0.3` sweeps/s, `~150×` | expiry sweep with `TimerDelegate` vs the timer's CPU offline without it | `evidence/qnx_806/redo_20261214/timerdelegate_20261214/timerdelegate_summary.json` |
| `0.27–0.72 ms` vs `1,041–1,207 ms`; max `479.6 ms` vs `1,414–1,821 ms`; `900/900`; `1,572×–4,470×` | p99 and slowest request of the priority-40 test client, inheritance on vs off; requests served at priority 40; ratio of the p99 values boot by boot | `evidence/qnx_806/redo_20261214/pi_secpol_20261214/pi_summary.json`; the `2` failed requests with inheritance off: `boot1_serial.log:40` |
| `5.0` / `8.0` / `57.5` / `449.5 ms`; max `11` / `12` / `113` / `499 ms`; `216/216`; `56×–90×` | median and max brake time: `gate_kill`, `dev_gate_kill`, `dev_resv_kill`, `gate_kill_expiry`; trials braked (`108` through `/dev/v2v_ttl`); ratio of the medians | `evidence/qnx_806/redo_20261214/brake_secpol_20261214/brake_summary.json` |
| `801 ms` (`782–820`); `301` / `306` / `546 ms` | median time from the kill to a full stop: Car B after Car A's gate kill; `gate_kill`, `dev_gate_kill`, `gate_kill_expiry` | `evidence/qnx_806/redo_20261214/ots_both_main/trials.tsv`, `evidence/qnx_806/redo_20261214/brake_secpol_20261214/brake_trials.csv`, column `onset_to_safe_ms` |
| `51 ms` | largest loop interval, boot 1 `dev_gate_kill` trial `15` (limit `50 ms`) | `evidence/qnx_806/redo_20261214/brake_secpol_20261214/boot1_serial.log` |

## Host simulation: two self-driving cars

| Number | Meaning | Source |
|---|---|---|
| `5.41 m` vs. `9.09 m` (`40%` less) | reversing, both cars, mean, handshake vs. two cars that always yield (`9–11 m` over the three yielding baselines), `50 cm`, radio within `30 m` | `evidence/twoav_20261208/report_radio30.txt`; run: `V2V_2AV_MEET=2 bash b4m4_sim/reproduce.sh twoav` |
| `1–23 s` (mean `29–42 s`); `16–84 s` in `M1` / `M3`; `0.0 s` in `M2` | per-trial time saved, radio within `30 m` | `evidence/twoav_20261208/report_radio30.txt` |
| `1.1 m`; `39–68 s` (`38.8–67.7`); `88–90 s` in `M2` | the same with no radio range limit | `evidence/twoav_20261208/report_main.txt`; run: `bash b4m4_sim/reproduce.sh twoav` |
| `0.1–2.0 s`; `3.5–12.7 s` | the two time savings at `100 cm` | `report_radio30.txt`; `report_main.txt` |
| `8,910` settings identical | headline rerun from source | run: `bash b4m4_sim/reproduce.sh headline` |

## Host simulation (take-over requests: our car meeting a simulated human driver)

| Number | Meaning | Source |
|---|---|---|
| `32.05%` / `32.047%` | waiting baseline `A00`, all scenes, `50 cm` | `qnx_reg_20261118/effects_by_clr.txt:4,19` |
| `0.061%` | our give-way rule `A01`, `50 cm` | `qnx_reg_20261118/effects_by_clr.txt:4,19` |
| `0.077%` | rule + borrow-cell map `A11`, `50 cm` | `qnx_reg_20261118/effects_by_clr.txt:4,19` |
| `−31.99 pp`, CI `29.55–34.40` | rule effect at `50 cm`, `990` pairs (seed-cluster bootstrap over the unpublished per-run CSV) | `qnx_reg_20261118/effects_by_clr.txt:19` |
| `594,000`, `198,000`, three arms | `2,970` settings × `200` trials at `50 cm`; `990` settings per arm | `qnx_reg_20261118/NOTES_594000.md` (steps 4–5); run: the `awk` line there on `qnx_reg_20261118/abl_full/spec2_b4m4abl.csv` |
| `1,782,000` | all three clearances | `qnx_reg_20261118/abl_full/run.log:44`; `qnx_reg_20261118/effects_by_clr.py:6` |
| `45 s` | baseline take-over request time | `j24c/qnx_target/src/v2v_spec2_sim.inc.c:4876` |
| `50 cm` | preregistered clearance | `docs/prereg/B4M4_PREREG_20261118.md` section 5; `qnx_reg_20261118/effects_by_clr.txt:19` (`clr50`); `g23/qnx_target/src/v2v_ttl_resmgr.c:205` (half-metre meeting gap) |
| `M1` `50.67% → 0.000%` | per scene, `50 cm` | `qnx_reg_20261118/effects_by_clr.txt:10` |
| `M2` `38.22% → 0.005%` | per scene, `50 cm` | `qnx_reg_20261118/effects_by_clr.txt:13` |
| `M3` `14.39% → 0.161%` | per scene, `50 cm` | `qnx_reg_20261118/effects_by_clr.txt:16` |
| `32.895% → 1.578%` | all scenes, `70 cm` | `qnx_reg_20261118/effects_by_clr.txt:5` |
| `33.312% → 17.740%` | all scenes, `100 cm` | `qnx_reg_20261118/effects_by_clr.txt:6` |
| `40.521% → 40.521%` | `M2`, `100 cm` | `qnx_reg_20261118/effects_by_clr.txt:15` |
| `310 cm`, `260 cm`, `286 cm`, `237.9 cm` | need at `100` / `50 cm`; top end and stop box remaining width in `M2` | `qnx_reg_20261118/strata_new/strata.csv:66,71,74`; `qnx_reg_20261118/REGISTRY_NOTES.md:9` |
| `380 cm`, `305 cm`, `17.1%`, `450 cm` | scene geometry and labels | `qnx_reg_20261118/b4m4_registry.tsv:10` (`380`), `:71` (`305`, `PHOTO_ESTIMATE`), `:39` (`17.1%`), `:38` (`450`, `MEASURED_UNCONFIRMED`); `qnx_reg_20261118/REGISTRY_NOTES.md:5,7` |
| `31.096%` (with and without map) | waiting car given the map (`A10` = `A00`), earlier run | `evidence/fair_baseline_20261117/NOTES.md` section 1; run: its `awk` line on `spec2_b4abl.csv` |
| `0.00%` (always / random yield) | yielding baselines, earlier car-meets-car block `P` | `evidence/fair_baseline_20261117/NOTES.md` section 2; run: its `awk` line on `spec2_j22b.csv` |
| `0.3 m/s` | crawl speed (`30 cm/s`) | `j24c/qnx_target/src/v2v_spec2_sim.inc.c:2625` |
| `3` vehicles | cars A, B, C in the scenario | `evidence/qnx_806/logs/f806_qnx_full.serial.clean.log:23` (scenario line) |

## QNX 8.0.6 boots (QEMU TCG relative timings)

| Number | Meaning | Source |
|---|---|---|
| `6/6`, `4,075/4,075`, `0` allowed | `EPERM` refusals as started / after the uid drop (`G23S`, 2026-12-14 rerun; the 2026-11-24/25 record: `4,218/4,218`, `g23s_qnx_summary.txt:13`) | `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_summary.txt:49`; run: `bash scripts/g23_qnx_check.sh evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_secpol.serial.clean.log secpol secure` |
| `6/6` allowed, `3,729/3,729` `EACCES` | `G23` `nopol` control: root allowed `6/6`; post-drop refused by file permissions (`EACCES`) (2026-12-14 rerun; 2026-11-24/25 record: `3,844/3,844`, `g23_nopol_qnx_summary.txt:13,35`) | `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_summary.txt:13`; `post_eacces` column of `redo_20261214/rerun_qnx_20261214/g23s/g23_nopol_denials.csv` |
| `0.30×`, `12.290 ms`, `40.688 ms`, limit `2×` | fault-window gap vs normal max (`G23S`, 2026-12-14 rerun; 2026-11-24/25 record: `0.35×`, `15.120 ms` / `43.465 ms`, `g23s_qnx_summary.txt:12`) | `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_summary.txt:48` |
| `n = 20,000` | samples per condition (`G23S`) | `g23s_qnx_summary.txt:20-25` (table rows) |
| `66/65` | `SCHED_FIFO` priorities of `gate` / `act` (timer pulse `66`) | `as1_qnx_secpol.serial.clean.log:909` |
| `29,986–35,974 µs` (`30.0–36.0 ms`) | decision-to-actuation `p99` under load, priority guarantee off | `a1_nopol_qnx_nopol.serial.clean.log:928`, `a2_nopol_qnx_nopol.serial.clean.log:928`, `as1_qnx_secpol.serial.clean.log:929`, `as2_qnx_secpol.serial.clean.log:929`; `evidence/qnx_806/DATA806_KEY_METRICS_20261125.csv:20-27` |
| `11,882–12,010 µs` (`11.9–12.0 ms`) | the same with the priority guarantee on | same logs, lines `934` (`a1`, `a2`) and `935` (`as1`, `as2`) |
| `5–10 ms` (`12 ms` in separate `EV3H`) | gate death seen, max per boot (`5`, `7`, `10`, `8` in `J24A`; `12 ms` in `EV3H`) | `a1_nopol_qnx_nopol.serial.clean.log:911`, `a2_nopol_qnx_nopol.serial.clean.log:911`, `as1_qnx_secpol.serial.clean.log:912`, `as2_qnx_secpol.serial.clean.log:912`, `ev3h_qnx_secpol.serial.clean.log:912` |
| `6–10 ms` | onset-to-brake, same four boots (5 kills each; per-boot maximum) | same four lines |
| `146 / 146` braked; median `4.5 ms`, p95 `9 ms`, max `12 ms` in that run (not a worst-case bound) | onset-to-brake of the gate kills made inside the planned segment window (146 of 250 planned; 16 of them before the vehicle crossed the entry line), 6 boots, 2026-12-09 repeat, no security policy (4 boots on public commit `1929e06`: `96 / 96`, median `5 ms`, worst `11 ms`; 2 with two measurement fixes: `50 / 50`, median `4 ms`, worst `12 ms`) | `evidence/qnx_806/brake_repeat_20261209/trials_all_full.csv`, `evidence/qnx_806/brake_repeat_20261209/trials_all_fixed.csv` (`class` = `braked`, `row` = `gate_kill`); `evidence/qnx_806/brake_repeat_20261209/pool_stats.json` |
| median `6 ms` / worst `12 ms` (`114` kills); median `2 ms` / worst `4 ms` (`32` kills) | the same kills split by detection path: kernel disconnect pulse (`death_how` = `coiddeath`) vs failed poll (`esrch`) | same two files, column `death_how`; `evidence/qnx_806/brake_repeat_20261209/pool_stats.json` `by_path` |
| `448 ms` median (`390–499 ms`); `489–604 ms` to safe state | permit-expiry path onset-to-brake and onset-to-safe, `139` kills, same repeat (gate-death path: `288–311 ms` to safe state) | same two files (`row` = `gate_kill_expiry`, column `onset_to_safe_ms`) |
| `≥32×`; `~100×` | fastest expiry brake ÷ slowest gate-death brake (`390 / 12`); median expiry ÷ median gate-death brake (`448 / 4.5`) | `evidence/qnx_806/brake_repeat_20261209/pool_stats.json` `ratio_worst_over_best`, `ratio_median` |
| `~1.4 mm` median, `3.6 mm` max in that run | distance travelled until the brake starts: `0.3 m/s × 4.5 ms`, `0.3 m/s × 12 ms` | `evidence/qnx_806/brake_repeat_20261209/pool_stats.json` (median, worst), speed from the stated `0.3 m/s` |
| `~13 cm` expiry; `~9 cm` vs `~16 cm` to the safe state | `0.3 m/s × 448 ms` (median expiry brake); `0.3 m/s × 302 ms` and `0.3 m/s × 542 ms` (median onset-to-safe of the 146 gate kills and the 139 expiry kills) | `evidence/qnx_806/brake_repeat_20261209/trials_all_full.csv`, `trials_all_fixed.csv`, column `onset_to_safe_ms` |
| `~75×` | median expiry ÷ median brake on the kernel-pulse path (`448 / 6`) | `evidence/qnx_806/brake_repeat_20261209/pool_stats.json` |
| `250 − 146 = 104` | `88` planned kills after the 8 s window (never made), `16` after the vehicle had left (`after_exit`) | `evidence/qnx_806/brake_repeat_20261209/trials_all_full.csv`, `trials_all_fixed.csv`, column `class` |
| `130` and `16` of the `146` | gate kills made after the vehicle had crossed the entry line, and before it crossed (`8` stopped short, `8` crossed it while braking; all `146` braked) | `[PROC] gate_kill` lines of the six `*.serial.log` files, fields `entries`, `ctr`, `entry_ms`; table at the end of `BRAKE_REPEAT_20261209.md` |
| `0` entries without a permit in all `500` trials | sum of `entries_without_permit` over both CSV files (includes the `250` expiry-row trials, `139` of them counted as braked and `162` with a kill made; the counter is defined in `BRAKE_REPEAT_20261209.md`) | `evidence/qnx_806/brake_repeat_20261209/trials_all_full.csv`, `trials_all_fixed.csv` |
| `304–306 ms` | onset-to-safe, same four boots | same four lines |
| `476–494 ms`; `572–593 ms` | permit-expiry path, onset-to-brake and onset-to-safe, four control-matrix boots (`0.3 m/s` × `476–494 ms` = `14.3–14.8 cm`) | `a1_nopol_qnx_nopol.serial.clean.log:911`, `a2_nopol_qnx_nopol.serial.clean.log:911`, `as1_qnx_secpol.serial.clean.log:912`, `as2_qnx_secpol.serial.clean.log:912` |
| `10 ms` → `3 mm`; `477 ms` → `14.3 cm` | gate-death braking vs expiry path with the death watch off, at `0.3 m/s` (`0.3 × 0.010 = 0.003 m`; `0.3 × 0.477 = 0.1431 m`) | `as1_qnx_secpol.serial.clean.log:912` |
| `135` trials/boot | `27` fault rows × `5` trials | `docs/TECHNICAL_APPENDIX.md:41`; per-check trial counts in the logs above |
| `45`, `48`, `44 ms` (pass); `97 ms` (miss) | largest actuation-loop interval of the four `secpol` boots `EV3H`, `AS1`, `AS2`, `EV3I`; limit `50 ms` | `ev3h_qnx_secpol.serial.clean.log:911`, `as1_qnx_secpol.serial.clean.log:911`, `as2_qnx_secpol.serial.clean.log:911`, `ev3i_qnx_secpol.serial.clean.log:930` |
| `1` of `135` | trials over the limit in `EV3I` | `ev3i_qnx_secpol.serial.clean.log:930` (`trials over: 1`) |
| `4.58` | host load peak during `EV3I` | `ev3i_host_load.log` (last line) |
| `420`, `13 / 12 ms`, `13 / 14 ms`, `120 ms`, `0` | `HANDSHAKE → MAP` / `MAP → RETREAT` episodes, `p99`, max, budget, lane entries without a permit (`J24C`, `secpol`, 2026-12-14 rerun; `nopol` `p99 12 / 12 ms`, max `14 / 13 ms`; the 2026-11-24/25 record: `p99 12 ms`, max `14 / 20 ms`, `j24c_secpol_qnx_all.log:49-51`). `GC-BUDGET` is NOT-JUDGED in the rerun: its J23D baseline log is not in the repository | `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24c/qnx_all.log:69-74`; `nopol`: `:27-32` |
| `slm` revoke → restart → resume; `542 ms` kill → revoke | `J24B`, `secpol`, 2026-12-14 rerun: kill `t=7303`, revoke `7845`, act stopped `7946`, new planner `8390`, new permit `8394`, resume `10126` (emulator ms; the 2026-11-24/25 record: `j24b_qnx_secpol.serial.clean.log:22,26,56,367,369,379,951,58,612`) | `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24b/qnx_secpol.serial.clean.log:26,57,380,393,962,59,619`; checker `redo_20261214/rerun_qnx_20261214/j24b/qnx_all.log:60-64` |
| `0` differences, `5` harnesses, `100,000`, `5,000` | C vs Rust on target (`RC1`, the 2026-11-24/25 recording; not re-run on 2026-12-14: the repository has no RC1 runner, see `build_rust_qnx.sh` header; the host Rust tests were re-run on 2026-12-14 and pass) | `rc1_qnx_nopol.serial.clean.log:99-117` |
| `908,164`, `2,066` | `tracelogger` trace lines and `SEC` events | `e806_qnx_secpol.serial.clean.log:69`; commands `probes/scripts/e806_j24_cmds.txt:46-59` |
| `138 B`, `106 B` | signed frame and vote sizes | `qnx_target/include/v2v_ephemeral.h:105,168` |
| `procnto` `44f563a0` | QNX SDP 8.0.6 SDK `procnto-smp-instr` SHA-256 prefix | `probes/PROBE_RUN.sh:19,30`; `evidence/qnx_806/cpu_offline_20261201/PROBE_RUN_R.sh:23,34` |
| `rustc 1.85.1-dev`, `[rust] backend active` | QNX Rust package compiler used for the 8.0.6 build & on-target Rust-variant server banner (3/3 boots) | `evidence/qnx_806/cpu_offline_20261201/compile_806.log:4`; `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:24` |
| `cpu1=4/4 cpu0=4/4` (main), `cpu1=50/50 cpu0=50/50` (soak), `3 of 3` boots | Delegated offline/online cycles (`TimerDelegate` + `SchedCtl`), unmodified Rust-variant `/dev/v2v_ttl` | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:52-59,62,87` |
| `49.7–50.2/s` (`49.8–50.1/s` offline-only) | Sweep rate across the 8 delegated offline/online cycles (`phase=1..16`, 48 readings; odd offline phases `phase=1,3,...,15`, 24 readings; CPU 1 holds ~50/s even without delegation in `phase=17`, so CPU 0 `phase=3,7,11,15` vs `phase=19` is the discriminating comparison) | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:28-44` (`:28,30,32,34,36,38,40,42` offline; `:44` CPU 1 non-delegated) |
| `≥ 47.9/s` (`48.3–48.4/s` offline, `47.9–48.0/s` other) | Minimum per-phase sweep rate across 100-cycle 0.5 s soak (201 phases/boot) | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:77` |
| `0.3/s` (`sweeps=1`) | Non-delegated control when taking the timer's CPU (`CPU 0`) offline (`phase=19`, 3/3 boots) | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:46` |
| `≤ 28.6 ms` (`25570` / `26587` / `28577 µs` main; `28274` / `27980` / `28577 µs` cumulative through soak) | Non-discriminating auxiliary counter: server-lifetime worst eviction lateness on sweep-evicted frames only (unchanged during the 3 s `phase=19` stall because 26–27 expired slots were overwritten before sweep; see `KNOWN_LIMITATIONS.md:5`) | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:45-49,78`; `rust_port/src/state.rs:315-340,373-384` |
| `0` failed writes (`writes_fail=0`, `writes_refused=0`) | Non-discriminating auxiliary counter: unsigned frame writes (`--allow-unsigned`) during main test and 100-cycle soak (also `0` during the `phase=19` stall) | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:46,48-49,77-78` |
| `530–531 ms` | 100-cycle soak offline half-cycle `first10_avg_ms` vs `last10_avg_ms` (`531/531`, `530/530`, `530/531`) | `evidence/qnx_806/cpu_offline_20261201/m5_boot{1,2,3}_qnx_probe806.serial.clean.log:87` |

## QNX 8.0.6 Round 8 (2026-12-13), Kernel Trace (`rc_t2`), Two-VM (`rc_n`), and `/dev/v2v_ttl` Confirmation

| Number | Meaning | File and line |
|---|---|---|
| `480/480` idle (`5.0 / 12 ms`), `480/480` loaded (`6.0 / 12 ms`), `95% UB 0.62%` | Randomized `secpol` gate-kill (`r8_kill`, `r8_load_kill`, 6 boots, distinct guest RNG seeds; boot-level `0/6` `≤ 39.3%`) | `evidence/qnx_806/round8_20261213/r8_main_verify.log:9-24`, `r8_main_latencies.tsv:2-3` |
| `240/240` (`6.0 / 22 ms`, `95% UB 1.24%`); `72/72` (`12/12 × 6`) | Randomized `r8_flap` and retreat coverage `r8_flap_retreat` | `evidence/qnx_806/round8_20261213/r8_main_verify.log:34-42`, `r8_main_latencies.tsv:5-6` |
| `144` planned / `137` phase-locked, `0` viol; EBADF `3/3` (`SHOWN HIT`) | Targeted phase-locked race sweep (`r8_race`, `coiddeath=108, esrch=29`) | `evidence/qnx_806/round8_20261213/r8_main_verify.log:43`, `r8_main_latencies.tsv:7` |
| `0/240` viol (`462.5 / 525 ms`), **INCONCLUSIVE** (`chi2(9)=36.6 > 27.88`) | Randomized alive silent gate (`r8_hang`, kept `INCONCLUSIVE` on phase guard) | `evidence/qnx_806/round8_20261213/r8_main_verify.log:25-33`, `r8_main_latencies.tsv:4` |
| `54/54` agree, `\|delta\| ≤ 0.87 ms`, `79%` poll wait | Kernel trace (`rc_t2`, `nopol`, 3 boots × 18; kernel median `6.87 ms` vs harness `7.0 ms`) | `evidence/qnx_806/round8_20261213/rc_t2_decode.log:57-59` |
| `4 × 500/500` echo (`0` lost), `72/72` `net_peer_stale` (`496 / 516 ms`) | Two-VM real network (`rc_n`, 4 VM pairs; `876` dup/reordered frames refused) | `evidence/qnx_806/round8_20261213/rc_n_verify.log:2-9` |
| `108/108` `dev_gate_kill`, `108/108` `dev_resv_kill`, `108/108` `gate_kill_nottl` | `secpol` `/dev/v2v_ttl` coverage & negative control (counts only, no probability bound) | `evidence/qnx_806/round8_20261213/rc_y_coverage_verify.log:3-4`, `rc_x_coverage_verify.log:10` |

## Host checks named on the page (run them)

| Number | Command | Output line |
|---|---|---|
| `0 failed` | `make -C qnx_target test` | `ALL PASS (0 failed)`, `SECMEM ALL PASS (0 failed)` |
| `16 passed` | `(cd rust_port && cargo test)` | `test result: ok. 16 passed; 0 failed` |
| `>= 50 cm` | `node visualizer/legal_gap_report.mjs` | `RESULT: PASS` |
| `210` | `python3 -I j24c/scripts/j24c_gt_analyzer.py selftest` | `CHECK GT ALL PASS total_episodes=210` |
| `13 checks` | `bash scripts/host_checks.sh` | `HOST_CHECKS ALL PASS (13 checks)` |

## Attack-corpus replay (host only; optional SPEC-2 reservation-entry module)

| Number | Meaning | Source |
|---|---|---|
| `551` scenarios, `224058` messages, `0` violations | external AI corpus (round 1, six external models) | `tools/adversary/RECEIPT.json:2,6-8` (`corpus_files`, `corpus_replay`); `tools/adversary/AUDIT_REPORT.md:16` (Section 2) |
| `30000` / `30,000` scenarios | independent attacker (`23` themes, seeded generator) | `tools/adversary/AUDIT_REPORT.md:123` (Section 3c(ii)) |
| `9660353` messages | total messages in the `30000` independent-attacker scenarios | `tools/adversary/AUDIT_REPORT.md:123` (Section 3c(ii)) |
| `14334` checks, `0` failures | P-256 ECDSA fault-injection checks (`768` bit positions, replay, key mismatch, order; `14,334` in `KNOWN_LIMITATIONS.md:104`) | `tools/adversary/AUDIT_REPORT.md:125` (Section 3c(iii)) |
| `1000000` + `20000` + `100000` (`1.12M`), `0` violations | own seeded regression (`mass1` `224627348`, `heavy8` `76199901`, `extra1` `14000000` msgs) | `tools/adversary/AUDIT_REPORT.md:13-15` (Section 2) |
| `all 14` (`14/14`); `12 of 14` | planted bugs caught: broken code vs intact model (`14`); shared bug in C, Rust & model (`12`, misses `0x200`, `0x800`) | `tools/adversary/AUDIT_REPORT.md:78,97,109,111` (Section 3a–b) |
| `95 of 551` → `0 disagreements`; `267 of the 551`; `146` → `0` | independent judge on `551` external scenarios (after clarifying four points; poisoned copy `267`); `30,000` attacker state diffs before/after F1 fix | `tools/adversary/AUDIT_REPORT.md:121,123` (Section 3c(i)–(ii)) |

## External public records (cited inline, no copy in this repository)

| Number | Source as cited |
|---|---|
| `20.7%`, `294,081 m`, `1,421,942 m` (no longer printed in the README or the Devpost text) | `data.gov.tw` dataset `132587`, end of 2025 |
| `55` written reports (no longer printed in the README or the Devpost text) | CPUC filing `A.23-09-015`, through `2023-08-07` |
| `0 of 7` operators (no longer printed in the README or the Devpost text) | Sen. Edward J. Markey, "Remote Backseat Operators", `2026-03-31` |

## Derived figures (supporting and earlier records)

| Number | How it is derived | Source |
|---|---|---|
| `48–80×` (earlier control-matrix boots only) | expiry-path brake max ÷ gate-death brake max, per boot: `478/6`, `476/8`, `477/10`, `494/8` | `a1_nopol_qnx_nopol.serial.clean.log:911`, `a2_nopol_qnx_nopol.serial.clean.log:911`, `as1_qnx_secpol.serial.clean.log:912`, `as2_qnx_secpol.serial.clean.log:912` |
| `~2.5–3×` | `p99` without ÷ with the priority guarantee: `29,986/12,010` to `35,974/11,882` | the two `p99` rows above |
| `0 / 4,224` (2026-11-24/25); `0 / 4,081` (2026-12-14 rerun) | `6` refused as started + `4,218` (2026-11-24/25) / `4,075` (2026-12-14) refused after the uid drop | `g23s_qnx_summary.txt:13`; `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_summary.txt:49` |
| `320,000` case comparisons | `3 × 100,000` (CRC, frame check, agreement) + `4 × 5,000` (state, gateway, votes, silent) | `rc1_qnx_nopol.serial.clean.log:99-117` |
| `117,431` | messages through `gw_admit` | `rc1_qnx_nopol.serial.clean.log:108` |
| `38.6% → 0%` | take-over, neither car gives way vs. hand-shake; same under all three radio assumptions | `evidence/twoav_20261208/report_main.txt`, `report_radio30.txt`, `report_sight.txt` |
| `40–52%` less reversing | `541.4 cm` against `908.5–1116.8 cm`, radio within `30 m` | `evidence/twoav_20261208/report_radio30.txt` |
| `15–85 s` | per-trial median in `M1` and `M3`, both radio assumptions | `evidence/twoav_20261208/report_main.txt`, `report_radio30.txt` |
| `>500×` fewer (derived only; no longer printed in the README) | `63,453 / 120 = 528.8` | `qnx_reg_20261118/NOTES_594000.md:26-27` |
