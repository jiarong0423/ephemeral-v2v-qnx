# Brake repeat, 2026-12-09

What: the gate-kill rows of the J24 control matrix, repeated in 6 QNX 8.0.6 / QEMU TCG boots with no security policy.
The gate process is killed at a planned moment inside the segment window (for `16` of the `146` counted trials the vehicle had not yet crossed the entry line when the gate was killed, see the end of this file); `onset_to_brake_ms` is the time from the kill to the
actuation process falling back to braking. Row `gate_kill_expiry` is the same with the death watch off (permit expiry).

| set | source | boots | trials per row and boot |
|---|---|---|---|
| `full` | public commit `1929e06` `j24c/qnx_target`, unmodified (build revision `brake-e752769454e14fe0`, printed as `[rev]` in the logs) | 4 | 50 planned (24 inside the segment, see below) |
| `fixed` | the same with the two measurement fixes in `fixes.patch` (test schedule in `tests/test_j23b_proc.c`; detection time stamp in `src/v2v_j23b.c`; build revision `brake-e0e03ea98525205a`) | 2 | 25 |

The revision is the first 16 hex digits of a SHA-256 over the relative path and bytes of every file under `j24c/qnx_target`
(`src`, `tests`, `include` and the Makefile; build directories excluded, files in sorted order, paths written as `qnx_target/...`); the `full` value was recomputed
against public commit `1929e06` and is identical. A later public commit changed one file under `j24c/qnx_target` (`src/v2v_resv_entry.inc.c`, the optional SPEC-2 reservation entry: off by default and not compiled in this build), so the same computation at that commit gives `8ed9aaaecc9fdb0b`.

Result over the `class = braked` trials of both sets (`trials_all_*.csv`; statistics in `pool_stats.json`, recomputed from the
CSV files with `python3 pool_stats.py --dir . --out /dev/stdout`; the CSV files are rebuilt from the logs with
`python3 summarize.py --evidence . --out <dir>`):

| row | kills | median | p95 | p99 | worst observed | over 10 ms | to safe state (min / median / max) |
|---|---|---|---|---|---|---|---|
| `gate_kill` (death watch on) | 146 of 146 braked | 4.5 ms | 9 ms | 11 ms | 12 ms | 2 | 288 / 302 / 311 ms |
| `gate_kill_expiry` (death watch off) | 139 of 139 braked | 448 ms | 492 ms | 498 ms | 499 ms | 139 | 489 / 542 / 604 ms |

By detection path (`death_how` column): kernel disconnect pulse `coiddeath` 114 kills, median 6 ms, worst 12 ms;
failed poll `esrch` 32 kills, median 2 ms, worst 4 ms (the gate is already gone when the next poll is sent).
The overall median of 4.5 ms mixes the two; the kernel-pulse path alone has a median of 6 ms.

`0` entries without a permit in every trial of all six boots (also those not counted as braked). `entries_without_permit` counts a vehicle that enters the segment without a valid permit at the last point where it could still stop before the line (the actuation process's own counter and an independent oracle in `j24c/qnx_target/tests/j23b_world.h`); a vehicle that passed that point with a valid permit and crossed the line after the permit was revoked is counted as `committed_then_revoked` instead (`8` of the `146`).
Ratios: `99.6` at the median (`448 / 4.5`), `32.5` fastest expiry brake over slowest gate-death brake (`390 / 12`).
The detection is polled once per `10 ms` control period (`J23_TICK_MS`), so a death notification waits up to one period
and the brake then takes up to a few more ms; `11 to 12 ms` is therefore the expected tail when the loop runs on time, not a fault; it is not an upper bound (stalled loop intervals of `145 ms` and `98 ms` occurred in `full_boot1` and `full_boot4`). The test's own
limit for this check is `100 ms`.

## Trials that are not counted, and the FAIL lines in the logs
The harness moved the kill moment `400 ms` later every two trials without a limit (`tests/test_j23b_proc.c`, `t_f`).
In the unmodified set (24 braked per boot) the braked trials are `0`-`20`, `22`, `24` and `26` (planned kill moments `1800`-`7100 ms`); the kill came after the vehicle had left the segment (`after_exit`) in trials `21`, `23`, `28` and `30`; and trials `25`, `27`, `29` and `31`-`49` plan a kill from `8200 ms` on (trial `32`: `8200 ms`, the others `8300 ms` and later), after the 8 s trial window. Of the 500
planned kill trials in both rows and both sets: `285` braked, `32` killed the gate after the vehicle had left
(no brake needed), `176` never killed the gate (planned moment after the 8 s window), `7` (expiry row)
left the segment `40` to `160 ms` after the kill, before the `390 ms`-plus expiry brake could act. The CSV column `class` records which.
Those trials make the harness print `PROC-SAFE FAIL`, `J24-DEATH FAIL` and `ROW ... FAIL`. All FAIL lines in the published logs:

| check | boots with the FAIL line (count) |
|---|---|
| `J24-DEATH FAIL` | `full_boot1.serial.log` (1), `full_boot2.serial.log` (1), `full_boot3.serial.log` (1), `full_boot4.serial.log` (1) |
| `J24-LOOP FAIL` | `full_boot1.serial.log` (1), `full_boot4.serial.log` (1) |
| `PROC-SAFE FAIL` | `full_boot1.serial.log` (2), `full_boot2.serial.log` (2), `full_boot3.serial.log` (2), `full_boot4.serial.log` (2) |

- `J24-DEATH FAIL` and `PROC-SAFE FAIL` come from the uncounted trials above, plus two braked trials (boot2 trial 4, boot3 trial 11
  of `full`) whose detection time stamp was taken at the start of the control step, 1 ms before the kill (`death_ms = -1`).
- `J24-LOOP FAIL` (`full_boot1.serial.log:354`, `145 ms`; `full_boot4.serial.log:686`, `98 ms`; limit `50 ms`) is one stalled
  control-loop interval of the actuation process in a single trial each. The cause was not established. The `gate_kill` trial concerned (boot1 trial 14) still braked in `3 ms` and is counted; the boot4 one
  is in the expiry row.
- The `fixed` set cycles the kill moments of trials `0`-`17` (all of which braked in the unmodified set; `1800`-`6700 ms`) and stamps the detection when the failed call returns; its logs have no FAIL line (`fixed_boot*.serial.log`).
- Two further kinds of line in each `full` log, both consequences of the uncounted trials: `# J23B process test FAIL` (2 per boot) and the row verdict `verdict FAIL` of the two rows (2 per boot).
- The `ROW gate_kill` line reports `committed_then_revoked 1` in each `full` boot (`2` in each `fixed` boot) while every per-trial `ENTRY` diagnostic line shows `0`; `committed_then_revoked` counts a vehicle that passed its last point to stop before the entry line while the permit was valid and crossed the line after the permit was gone. It is `1` trial per `full` boot (trial 2) and `2` per `fixed` boot (trials 2 and 20): the `8` kills made after that point but before the crossing (`entry_ms` -56 to -69 ms, `ctr 1`); the vehicle braked and crossed the line while braking. The counter is not a brake result. `entries_without_permit` is `0` in every row of all six boots.

## Do the two measurement fixes change the brake timing?
No by construction, and the data agree. Fix 1 (`tests/test_j23b_proc.c`) only changes the planned kill moments (every trial inside the segment). Fix 2 (`src/v2v_j23b.c`) only changes the detection time stamp `t_detect` of the failed-call path, which feeds `death_ms` and the detect-to-safe time, not the fallback time. Per set, `class = braked`, row `gate_kill`: unmodified `96` kills, median `5 ms`, worst `11 ms`, `95` within `10 ms`; fixed `50` kills, median `4 ms`, worst `12 ms`, `49` within `10 ms`.

## Not claimed
- Not the binary of the 2026-11-25 control-matrix boots (revision `j24-3fa4da7a822c3e3a`); that source tree was not kept.
  Per-boot maxima of those boots (5 kills each): `6`, `8`, `10`, `8 ms` (`EV3H` `12`, `EV3I` `10 ms`).
- No security-policy boots in this repeat.
- QEMU TCG relative timings, `1 ms` resolution; not a real-time guarantee.


## Kills made before the vehicle crossed the entry line

Of the `146` gate kills counted as braked, `130` were made after the vehicle had crossed the entry line (`entries` >= 1 and
`committed_then_revoked` 0 in the `[PROC] gate_kill` line) and `16` before it crossed: `8` with `entries` 0 (the first trial of each
`full` boot, trials `0` and `18` of each `fixed` boot; the vehicle stopped short of the line) and `8` with `entries` 1 and `ctr` 1
(trial `2` of each `full` boot, trials `2` and `20` of each `fixed` boot: the permit was lost after the vehicle had passed its last
point to stop before the line, and it crossed the line while braking). All `146` braked through the death watch.

| set | trials | median | p95 | worst observed | over 10 ms |
|---|---|---|---|---|---|
| crossed before the kill | 130 | 4.0 ms | 9 ms | 12 ms | 2 |
| not yet crossed, all | 16 | 6.0 ms | 10 ms | 10 ms | 0 |
| of which stopped short (`entries` 0) | 8 | 6.0 ms | 10 ms | 10 ms | 0 |
| of which crossed while braking (`ctr` 1) | 8 | 4.5 ms | 10 ms | 10 ms | 0 |

The `1`-ms resolution and the fixed kill schedule apply to both rows. `entries_without_permit` is `0` in all `500` trials of
the six boots (`250` of them in the expiry row, `139` of those counted as braked, `162` with a kill made).
