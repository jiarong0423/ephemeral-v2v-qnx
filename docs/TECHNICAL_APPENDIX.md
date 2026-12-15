# Technical Appendix: Detailed Provenance, Controls & Build Recipe

This appendix holds the full per-scene tables, clearance-sweep geometry analysis, fairer-baseline ablations, QNX 8.0.6 breadth probes, prototype UI walkthrough, and QNX SDP 8.0.6 build-and-boot recipe moved out of the top-level [`README.md`](../README.md) for readability.

For claim-by-claim file:line pointers, see [`CLAIMS_INDEX.md`](CLAIMS_INDEX.md) and [`QNX_EVIDENCE_TABLE.md`](QNX_EVIDENCE_TABLE.md). For engineering limits, see [`KNOWN_LIMITATIONS.md`](../KNOWN_LIMITATIONS.md).

---

## 1. Per-Scene Simulation Breakdown (`50 cm` Preregistered Clearance)

Host C simulator: our car meeting one simulated human driver (assumption informed by published studies, see `docs/RELATED_WORK.md`; not calibrated on narrow alleys; preliminary; no hand-shake, no QNX; rerun with `bash b4m4_sim/reproduce.sh headline`). Figures: (`qnx_reg_20261118/effects_by_clr.txt:4,10,13,16,19`, `2026-11-18`; `198,000` runs per arm; `594,000` = three arms × `198,000` at `50 cm`, `qnx_reg_20261118/NOTES_594000.md`; `1,782,000` runs across `50`, `70`, and `100 cm`). Baseline (`A00`): car waits in place, never yields on its own, and requests a take-over after `45 s` (`b4m4_sim/qnx_target/src/v2v_spec2_sim.inc.c:5163`). Rule + borrow-cell map (`A11`): `0.077%`.

| Scene | Take-Overs: Waiting Baseline → Give-Way Rule | Geometry Provenance (`qnx_reg_20261118/b4m4_registry.tsv`) |
|---|---|---|
| **All scenes (`50 cm`)** | **32.05% → 0.061%** (`−31.99 pp`, 95% CI `29.55–34.40`) | `effects_by_clr.txt:4,19` |
| `M1` red-line lane (`380 cm`) | **50.67% → 0.000%** | `380 cm MEASURED`; recess `ASSUMED` |
| `M2` blind-corner parking alley (`305 cm`) | **38.22% → 0.005%** | `305 cm` lane, `210 cm` bay, `590 cm` junction `PHOTO_ESTIMATE` |
| `M3` `17.1%` slope fence lane | **14.39% → 0.161%** | `17.1%` slope `MEASURED`; `450 cm` `MEASURED_UNCONFIRMED`; bay `ASSUMED` |

---

## 2. Clearance Sweep: Design Conclusion (Host Simulation, 2026-11-18)

- **The rule needs passing space wider than the other car plus the clearance.** Across all scenes, our rule (`A01`) cuts take-overs from `32.895%` to `1.578%` at `70 cm` and from `33.312%` to `17.740%` at `100 cm` (waiting baseline `A00` first; `qnx_reg_20261118/effects_by_clr.txt:5-6`). Per scene (`effects_by_clr.txt:14-18`): `M2` gives `39.567% → 3.481%` at `70 cm` and does not improve at `100 cm` (`40.521% → 40.521%`), while `M3` stays at `0.161%` with the rule at `70` and `100 cm`.
- **Why `M2` stops improving at `100 cm` (geometry table, no simulation):** at `100 cm` the other car needs `310 cm` of free width; in `M2` the space at the top end leaves `286 cm`, enough for the `260 cm` needed at `50 cm` but not for `310 cm` (`qnx_reg_20261118/strata_new/strata.csv:66,74`), and the in-alley stop box leaves `237.9 cm` (`:71`), so only the junction remains usable, which is not a passing bay (`qnx_reg_20261118/REGISTRY_NOTES.md:9`).
- **Design conclusion:** we keep `50 cm` as the clearance (the half-metre meeting gap cited in `g23/qnx_target/src/v2v_ttl_resmgr.c:205`) and treat a larger clearance as a map question: a narrow street only benefits if its map holds a passing space at least as wide as the other car plus the clearance.

---

## 3. Fairer Baselines (Earlier Host-Simulator Tree, 2026-11-17; No QNX Boot)

- **Waiting car given our map:** in the earlier `B4M2` ablation (`evidence/fair_baseline_20261117/spec2_b4abl.csv`, block `AB`, `1,080` settings × `200` trials per arm and clearance), the waiting car with our borrow-cell map (`A10`) had exactly the take-over rate of the waiting car without it (`31.096%` at `50 cm`, also equal at `70` and `100 cm`), against `0.107%` for our rule.
- **Cars that yield by habit:** in the earlier car-meets-car policy block `P` (`evidence/fair_baseline_20261117/spec2_j22b.csv`, `432` settings × `200` trials at `50` / `100 cm`), a first car that always yields (`J2B_ALWAYS`) or yields at random (`J2B_RANDOM`) had `0.00%` take-overs, the same as our rule; take-overs appeared only when the first car never yields (`59.42%` against a car that never yields, `23.92–24.25%` otherwise). `32.05% → 0.061%` is measured against a waiting car that never yields on its own. For two self-driving cars, against a pair that always yields, the gain is less reversing (`5.41 m` vs `9.09 m` mean at `50 cm`, `30 m` radio, 2026-12-08): `evidence/twoav_20261208/RESULTS.md`. Departures from the pre-registration (`docs/prereg/B4M4_PREREG_20261118.md`): the two-car stratum was not run with the headline; it was registered as a hand-shake at the moment of meeting, while the main rerun connects from the start (the `30 m` variant is the closer reading); and the registered time from meeting to decision is not reported. In the same block, two cars that both never yield hit the `45 s` deadlock in `684` of `2,400` trials, while two cars that both use any yielding policy (always, random or our rule) had `0` (columns `deadlocks45`, `finished`). Method, hashes and the two `awk` lines: `evidence/fair_baseline_20261117/NOTES.md`.

---

## 4. Detailed QNX 8.0.6 Measurements, Probes & Measured Limits

The current headline results (2026-12-14: two-car braking, kernel death notice, priority inheritance, `TimerDelegate`) are in [`QNX_EVIDENCE_TABLE.md`](QNX_EVIDENCE_TABLE.md). This section holds the supporting and earlier runs, each with its date.

- **Round 8 (2026-12-13, `secpol`, 6 boots):** brake start after the gate kill: `r8_kill` `480/480` (median `5 ms`, max `12 ms`), `r8_load_kill` `480/480` (median `6 ms`, max `12 ms`); 1-sided 95% UB `0.62%` on the declared profile ([`r8_main_verify.log`](../evidence/qnx_806/round8_20261213/r8_main_verify.log)).
- **Potential impact at crawl speed (`0.3 m/s`):** in the 2026-12-09 repeat (6 boots, `146` gate kills, no security policy), onset-to-brake measured median `4.5 ms`, p95 `9 ms`, max `12 ms` in that run (not a worst-case bound) (about `1.4` to `3.6 mm` of travel until the brake starts at `0.3 m/s`) against a median `448 ms` (`~13 cm`) on the permit-expiry path (to the safe state: median `302 ms`, about `9 cm`, against `542 ms`, about `16 cm`); the death notification is checked once per `10 ms` control period, so a tail of up to one period plus processing is expected (`12 ms` observed). In the earlier `AS1` boot (maximum of 5 kills), the gate-death path braked within `10 ms` of the fault (onset→brake max, `evidence/qnx_806/logs/as1_qnx_secpol.serial.clean.log:912`), about `3 mm` of travel, versus `477 ms` on the permit-expiry path with the death watch off (same line), about `14.3 cm` (distance = `0.3 m/s` × time; QEMU TCG relative timings). Over the four control-matrix boots the expiry path brakes in `476–494 ms` and reaches the safe state in `572–593 ms`, against `304–306 ms` on the gate-death path.
- **Control matrix (`J24A` / `AS1`, `2 nopol + 2 secpol` boots `A1`, `A2`, `AS1`, `AS2`):** `27` fault rows × `5` trials = `135` trials/boot; actuation-loop max `45 / 47 ms` (`nopol`) and `48 / 44 ms` (`secpol`) against the `50 ms` limit; gate-death detection max `5–10 ms` in these four boots (`12 ms` in the separate `EV3H` run, `ev3h_qnx_secpol.serial.clean.log:912`), onset-to-brake `6–10 ms`, onset-to-safe `304–306 ms` (per-boot maxima of 5 kills each); `111` entries / `0` mismatches against a position oracle; decision-to-actuation `p99` under load reduced from `29,986–35,974 µs` to `11,882–12,010 µs` (`p99` only). Negative control with death-watch off fails as required (`-1 ms`).
- **Actuation-interval runs with a security policy (the four control-matrix `secpol` runs):** `EV3H` `45 ms` (`ev3h_qnx_secpol.serial.clean.log:911`), `AS1` `48 ms` (`as1_qnx_secpol.serial.clean.log:911`), `AS2` `44 ms` (`as2_qnx_secpol.serial.clean.log:911`), and `EV3I` missed at `97 ms` (`1` of `135` trials over the limit, `ev3i_qnx_secpol.serial.clean.log:930`, while host load peaked at `4.58`, `ev3i_host_load.log`). Both runs whose policy was learned directly on QNX 8.0.6 passed (`AS1` `48` and `AS2` `44 ms`; rounds `learn secpol`, `as1_qnx_all.log:1`).
- **Security policy & fault-window gap (`G23S`, 2026-12-14 rerun with `scripts/qnx_rerun.sh`):** `6/6` root opens refused with `EPERM` (the policy's own effect) + `4,075/4,075` post-drop refused (`0` allowed; without the policy, boot `G23` allowed `6/6` as root and refused `3,729/3,729` post-drop with `EACCES`). Largest hand-over gap during injected faults stayed at `0.30×` normal max (`12.290 ms` vs `40.688 ms`, limit `2×`; `n = 20,000` samples/condition). Evidence `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/`; the 2026-11-24/25 record (`4,218/4,218`, `3,844/3,844`, `0.35×`) stays in `evidence/qnx_806/logs/g23s_*`.
- **Hand-over priority separation & tail:** `p99` priority separation of `15.8×` in `nopol` (`784 µs` low-priority vs `12,406 µs` same-priority) and `8.9×` in `secpol` (`1,554 µs` low vs `13,802 µs` same). Under the original separation rule (`same-priority p99.9 > low-priority p99.9`), both QNX 8.0.6 runs pass (`30,864 > 30,543 µs` `nopol`; `30,648 > 20,412 µs` `secpol`); a separate copy of the checker with an inverted sign reports `FAIL`.
- **Mode switchover (`J24C`) & `slm` supervision (`J24B`), 2026-12-14 rerun with `scripts/qnx_rerun.sh`:** across `420` episodes/boot (`1 nopol + 1 secpol`), `secpol` `HANDSHAKE → MAP` `p99 13 ms / max 13 ms` and `MAP → RETREAT` `p99 12 ms / max 14 ms` (`nopol` `12 / 14` and `12 / 13 ms`; budget `120 ms`; `0` lane entries without a permit); actuation control-loop `p99 12–14 ms` in the four `secpol` GT runs. `GC-BUDGET` is NOT-JUDGED: it compares against a J23D baseline log that is not in the repository (the 2026-11-24/25 record judged it: control `p99 14.0 / 13.0 ms`, `max 30.0 ms`, `j24c_secpol_qnx_all.log:48`). Under `slm`, killing `planner` revokes the permit (`542 ms` after the kill, `secpol`), stops `act`, starts a new `planner`, and resumes traffic. Evidence `evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24b/`, `redo_20261214/rerun_qnx_20261214/j24c/`.
- **On-target C-vs-Rust parity (`RC1`, `nopol`) & trace (`W2`, `nopol`):** `0` differences across `5` differential harnesses on QNX 8.0.6 (`100,000` stage-1 cases; `5,000` cases each for state, gateway, votes, and silent-member paths; attack-table phase `failures=0`, `rc1_qnx_nopol.serial.clean.log:99-117,272`). Separately, our C trace program produced output hash `6D3B1D1EA40C1BA4` matching the host value-by-value over `9,753` lines once using QNX errno numbers (`w2_qnx_probew2806.serial.clean.log:9776`).
- **Additional QNX 8.0.6 probes & breadth (`F806`, `E806`):** `16` breadth-suite programs passed in a single QNX 8.0.6 boot (`f806_qnx_full.serial.clean.log`; HAM and APS skipped as not in image, `:505-506`). Probes (`probes/qnx_target/src/probe_ext.c`, `probe_ipc.c`) measured CPU affinity (`runmask` `1.92×` / `1.85×`), `SCHED_SPORADIC` (`0.752` / `0.749` share vs `0.000` FIFO control), event-blocking wait (`0.48` / `0.61 ms` median vs `6.79` / `6.72 ms` polling), and `tracelogger` Security-class traces (`908,164` lines, `2,066` `SEC` events; `e806_qnx_secpol.serial.clean.log:69`).
- **Pre-registered v1 budget premise (`FAIL`):** The v1 premise required stale-request tails `> 500 ms` TTL, which did not occur in any of our five QNX 8.0.6 boots (stale `p40` max `46.1–243.0 ms`). Flood maxima (`781.4–1,050.7 ms`) exceeded `500 ms` while `330.0–447.0 ms` TTL headroom held at `p99` only.
- **Test-only time divisor & SDK identity:** In our QNX 8.0.6 device-path reservation harness, `/dev/v2v_ttl` runs with `--resv-time-div 5` (`5×` scaled lease timers for emulated runs; default in production/code is `1`). Raw unmodified serial logs preserve the kernel's `uname` string verbatim; QNX SDP 8.0.6 is confirmed by our SDK `procnto` hash prefix (`44f563a0`, `evidence/qnx_806/RUN_REGISTRY_806.tsv`), `LDQNX` in `boot/qemu_image/output/build/ifs.build:22`, and the `2026/10/30` build date.
- **Related standard:** SAE J3186 (first edition `2023-03`, [SAE Mobilus](https://saemobilus.sae.org/content/J3186_202303)) specifies an application protocol and message sets for connected vehicles to coordinate maneuvers over V2X. Our program addresses a complementary question: once a give-way outcome is agreed, a QNX 8.0.6 gate enforces it, and the planner cannot overrule it.

---

## 5. Build and Boot on QNX 8.0.6 (QEMU `aarch64le`)

These are the steps for the **C-only** `G23S` boot (`g23/`), the **`no_std` Rust `staticlib`** cross-build (`build_rust_qnx.sh`), and the **`M5` CPU-offlining (`TimerDelegate`)** QEMU boot (`evidence/qnx_806/cpu_offline_20261201/`). `G23S` was rerun from this repository on 2026-12-14 with one command, `scripts/qnx_rerun.sh` (see [`REPRODUCE.md`](REPRODUCE.md), level 3). The `M5` steps are packaged from its recorded 2026-12-01 run, which built public `commit 73c1641`.

**External tools required (cannot be redistributed):** QNX SDP 8.0.6, your QNX licence directory (`~/.qnx`), a `linux/amd64` Docker image (`ubuntu:22.04` installs `fakeroot` on first use), `qemu-system-aarch64`, and `python3`. The standalone `build_rust_qnx.sh` and `evidence/qnx_806/cpu_offline_20261201/m5_repro_cmds.txt` helpers were packaged directly from `PROBE_RUN_R.sh:94,105-115` and `m5_boot1_qnx_probe806.serial.clean.log:17-90` so all build/boot instructions are self-contained (not re-executed separately in a container after local SDP cleanup). Legacy internal-only helpers (`compile_qnx.sh`, host-guard `opt_clockist`) are replaced by the standalone commands below.

### 5A. C-only `G23S` (`secpol` + QEMU)

0. **Bootstrap `g23/qemu_image/local/options` (fresh clone only):** `scripts/qnx_rerun.sh` writes this file for you; the manual one-line form below is for running the steps by hand and was not part of the 2026-12-14 rerun. `g23/scripts/g23_qnx_all.sh:77` requires `g23/qemu_image/local/options` to exist before running. On a fresh clone, initialize it once with `mkqnximage` inside your SDP container (using a `linux/amd64` image with `fakeroot` and the `mkqnximage` prerequisites as configured in `g23/build_qnx_image.sh:174-187`; `V2V_MKIMG_IMAGE` defaults to `ubuntu:22.04`, and do not call `g23/build_qnx_image.sh` without `V2V_BOOT_CMDS`/`V2V_BOOT_BINDIR` because its fallback checks for the legacy `compile_qnx.sh`):
   ```bash
   # One-line fresh-clone form (container must include fakeroot & mkqnximage prerequisites):
   mkdir -p g23/qemu_image && docker run --rm --platform linux/amd64 -v "$QNX_SDP_DIR:/opt/qnx800:ro" -v "$QNX_USER_DIR:/root/.qnx" -v "$PWD/g23:/workspace" -w /workspace/qemu_image "${V2V_MKIMG_IMAGE:-ubuntu:22.04}" bash -lc 'source /opt/qnx800/qnxsdp-env.sh && mkqnximage --type=qemu --arch=aarch64le --aarch64-version=8.2 --build --force'
   ```
1. **Compile (C programs):** `bash g23/scripts/g23_compile.sh secpol` cross-compiles the `4` C programs with `qcc` inside the container into `g23/qnx_target/build_g23/secpol/` (environment `QNX_SDP_DIR`, `QNX_USER_DIR`, `QNX_SDP_MOUNT_OPTS=':ro'`; our log: `g23/evidence/g23/qnx_secpol.compile.log`).
2. **Policy:** the recipe merges `g23/qnx_target/secpol/g23_base_g17f_combined.txt` with `g23_addendum.txt` (`python3 -I g23/scripts/g23_secpol_tool.py --merge g23/qnx_target/secpol/g23_base_g17f_combined.txt g23/qnx_target/secpol/g23_addendum.txt /tmp/qnx_secpol.policy.txt`) and compiles the result with `secpolcompile` before any image is built (our merged policy: `g23/evidence/g23/qnx_secpol.policy.txt`).
3. **Image:** `g23/scripts/g23_qnx_all.sh` invokes `g23/build_qnx_image.sh` with `V2V_BOOT_CMDS=scripts/g23_cmds.txt` and `V2V_BOOT_BINDIR=qnx_target/build_g23/<mode>` to run `mkqnximage --type=qemu --arch=aarch64le --aarch64-version=8.2 --build --force` (`g23/build_qnx_image.sh:186-187`). The image build file of our `J24B` image (`boot/qemu_image/output/build/ifs.build`, `LDQNX` at line `22`) and its `slm` configurations (`boot/evidence/j24b/qnx/j24b_slm_*.xml`, generated by `boot/scripts/j24b_slm_gen.py`) are published as examples.
4. **QEMU boot:** `bash g23/scripts/g23_run_qemu.sh secpol` boots the image under TCG (`-cpu cortex-a76 -smp 2 -m 1024`, `g23/scripts/g23_run_qemu.sh:28`; `142 s` in our recorded `G23S` boot, `g23/evidence/g23/qnx_summary.txt:16`) and stops at `V2V MINI END`.
5. **Host check:** `bash scripts/g23_qnx_check.sh evidence/qnx_806/logs/g23s_qnx_secpol.serial.clean.log secpol secure` (the published log; for your own boot, pass your serial log).

All in one (after Step 0 bootstrap), as we ran it:
```bash
cd g23 && QNX_SDP_DIR=<your SDP 8.0.6> QNX_USER_DIR=<your licence dir> QNX_SDP_MOUNT_OPTS=':ro' V2V_MKIMG_IMAGE=<your image> bash scripts/g23_qnx_all.sh
```

### 5B. Rust `staticlib` (`no_std`) + Parity Harnesses (`qnx_target/Makefile`)

1. **Cross-build `libv2v_core-aarch64.a`** (packaged from `evidence/qnx_806/cpu_offline_20261201/PROBE_RUN_R.sh:94` using QNX SDP 8.0.6 `rustc`):
   ```bash
   QNX_SDP_DIR=<your SDP 8.0.6> QNX_USER_DIR=<your licence dir> bash ./build_rust_qnx.sh
   ```
2. **Link the Rust-backed server and parity binaries with `qcc`** inside your SDP container:
   ```bash
   docker run --rm --platform linux/amd64 -v "$QNX_SDP_DIR:/opt/qnx800:ro" -v "$PWD:/workspace" -w /workspace/qnx_target "${V2V_QCC_IMAGE:-ubuntu:22.04}" bash -lc 'source /opt/qnx800/qnxsdp-env.sh && make qnx-aarch64 qnx-aarch64-rust'
   ```

### 5C. `M5` CPU-Offlining & `TimerDelegate` (`evidence/qnx_806/cpu_offline_20261201/`)

1. **Cross-compile `v2v_shed_harness` and stage binaries under `boot/`** (per `PROBE_RUN_R.sh:94-100`; `boot/build_qnx_image.sh` mounts `boot/` as `/workspace`, so staged files must live under `boot/`):
   ```bash
   mkdir -p boot/qnx_target/build/m5 boot/scripts
   cp qnx_target/build/rust/v2v-ttl-resmgr-aarch64 boot/qnx_target/build/m5/
   cp "$QNX_SDP_DIR/target/qnx/aarch64le/bin/kpipe" boot/qnx_target/build/m5/kpipe-aarch64
   cp evidence/qnx_806/cpu_offline_20261201/m5_repro_cmds.txt boot/scripts/m5_repro_cmds.txt
   docker run --rm --platform linux/amd64 -v "$QNX_SDP_DIR:/opt/qnx800:ro" -v "$PWD:/workspace" -w /workspace/evidence/qnx_806/cpu_offline_20261201 "${V2V_QCC_IMAGE:-ubuntu:22.04}" bash -lc 'source /opt/qnx800/qnxsdp-env.sh && qcc -Vgcc_ntoaarch64le -Wall -Wextra -O2 -I../../../qnx_target/include v2v_shed_harness.c -o ../../../boot/qnx_target/build/m5/v2v_shed_harness-aarch64'
   ```
2. **Ensure `boot/qemu_image/local/options` sets `OPT_SECPOL='no'`, `OPT_USB='no'`, `OPT_POLICY='none'`, and add `-C0,253` to `procnto-smp-instr`** in the `mkqnximage` boot options (`PROBE_RUN_R.sh:117`; required for `SCHED_OFFLINING` priority 254). Then pack the minimal image and boot with QEMU TCG (`-machine virt -cpu cortex-a76 -smp 2 -m 1024`):
   ```bash
   (cd boot && QNX_SDP_DIR=<your SDP 8.0.6> QNX_USER_DIR=<your licence dir> QNX_SDP_MOUNT_OPTS=':ro' V2V_VARIANT=rust V2V_BOOT_CMDS=scripts/m5_repro_cmds.txt V2V_BOOT_BINDIR=qnx_target/build/m5 V2V_BOOT_BINS="v2v_shed_harness kpipe" V2V_RESMGR=qnx_target/build/m5/v2v-ttl-resmgr-aarch64 bash build_qnx_image.sh)
   ```

---

## 6. How It Feels to Use (Prototype UI in Our Visualizer)

What follows is the prototype UI in `visualizer/handshake_demo.html` (an animation script, not a product screen) and our QNX 8.0.6 log:

1. **In the car:** the occupant's car stops and waits (`stopped: waiting for the plan`, `stopped: collecting votes`, `handshake_demo.html:1132,1135`), then shows its own step of the agreed route (`agreed: about to back off`, `step 1: backing off 7 m`, `agreed: waits for …`, `:1138,1143`) with hazards while it holds and the turn signal or white reverse lamps when it moves (`:1073`); the street ends with `Session closed: street clear, route R-4F39 done` (`:892`).
2. **For a remote-assist operator:** the *Operator view* table lists, per car, certificate, last frame, own plan hash, votes received and what it is doing now (`handshake_demo.html:56-59`; follows the animation clock, no real fleet backend). If the votes do not match, every car shows `HOLD: retry next round (300 ms)` (`:1136`).
3. **On a fault (QNX 8.0.6 log):** when the planner is killed (`evidence/qnx_806/logs/j24b_qnx_secpol.serial.clean.log:26`), the gate revokes the permit (`:56`), the actuation accepts the revoke, falls back and stops (`:367,369,379`), `slm` starts a new planner (`:951`), a new permit is issued (`:58`) and the car resumes (`:612`).
