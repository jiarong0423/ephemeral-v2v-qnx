# QNX-Ephemeral-V2V

Two self-driving cars meet in a one-car narrow lane. On **QNX SDP 8.0.6 (`procnto-smp-instr`, `aarch64le`)**, an isolated `gate` process issues a signed **500 ms** entry permit only after our QNX resource manager (`/dev/v2v_ttl`) grants the lane reservation — and any planner, AI or not, can only ask.
If the other car goes silent, the permit holder brakes in about **0.5 s** (full stop **801 ms** from a simulated **0.3 m/s** crawl); if its own `gate` dies, QNX notifies the brake in **5.0 ms / 8.0 ms** median (full stop **301 / 306 ms**).
First target operators: **warehouse robots and campus shuttles** *(proposed, not piloted; simulated and verified on QNX 8.0.6 QEMU TCG)*.

**Where AI fits:** an AI can be the planner; it holds no permit key, so it has to ask the gate. Six external AI models wrote **551** attack scenarios against our optional reservation module (host only, off in QNX builds): **0** violations.

**[▶ Interactive Operator Cockpit](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html)** · **[▶ Demo Video](https://youtu.be/UlckO78Rtd8)** *(live take = `ots_live_142723`, 4/4; separate from the 18/18 batch)* · **[Known Limitations](KNOWN_LIMITATIONS.md)** · **[Evidence Table](docs/QNX_EVIDENCE_TABLE.md)**

```bash
# Re-judge the G23S/J24B/J24C QNX logs, run C/Rust host tests, check headline numbers & SHA-256 manifest (~20 s, no QNX license):
bash scripts/host_checks.sh
```

![One Story, Three Measured QNX 8.0.6 Results](visualizer/story.svg)

## Five Measured Results (QNX SDP 8.0.6, 2026-12-14)

1. **Two-car silent-peer braking (`18 / 18 PASS` vs `0 / 2`):** Both QNX VMs `secpol=secure` (`0` audited permission refusals); killing Car A's gate brakes Car B in **508 ms** median (full stop **801 ms**), refusing **199 injected** duplicated or reordered frames (`0` entries without permit). Removing UDP policy rules refuses Car A's socket (`errno=1`).
2. **Three-way TTL & death-notice comparison:** Death notice ON brakes **54/54** in **5.0 ms** median, full stop **301 ms** (`dev_gate_kill`: **8.0 ms**, full stop **306 ms**); death notice OFF (500 ms TTL only) still brakes **54/54** in **449.5 ms** median (full stop **546 ms**); both OFF = the safety brake never fired in **108/108**, so the 449.5 ms brake comes from the permit *(2026-12-13 no-TTL build, [`rc_x_coverage_verify.log:10`](evidence/qnx_806/round8_20261213/rc_x_coverage_verify.log))*.
3. **Priority inheritance under flood (`0.27–0.72 ms` vs `1,041–1,207 ms`):** with it, 99 of 100 calls from an urgent test client to the gate finish in under 1 ms (slowest single call `479.6 ms`); without it, the slowest 1% take over a second, longer than the 500 ms permit (3 boots, `secpol=secure`).
4. **Root confinement & planner isolation (`g23s`, `j24b`):** Policy ON refuses **6/6** root opens of `/dev/v2v_ttl` + **4,075/4,075** post-drop (OFF lets **6/6** root in). Killing the planner revokes the permit at **542 ms**, stops the car at **643 ms**, and QNX `slm` restarts only the planner.
5. **Expiry clock survives a CPU going offline (`TimerDelegate`):** **49.7–50.4 sweeps/s** with it, **0.3 sweeps/s** without it when the timer's CPU goes offline (3/3 boots each; separate suite).

<details>
<summary>Full 2026-12-14 QNX 8.0.6 Benchmark Table, TimerDelegate, Mode Switches & Simulation Details</summary>

| QNX 8.0.6 Mechanism | Protection **ON** (2026-12-14) | Control Run | Impact & Scope | Evidence |
|---|---|---|---|---|
| **1. Both-Car `secpol` Two-VM One-Take** (`/dev/v2v_ttl` lane resv + `gate` 500 ms permit + `io-sock` UDP) | **18 / 18 PASS** · both VMs `secpol=secure`, `0` audited permission refusals in main run, `net_echo` `500/500`, `199` injected dup/reordered frames refused, median brake `508 ms` (max `521 ms`, full stop `801 ms`), `0` entries without permit | **0 / 2 judged** (`ONETAKE FAIL`) when UDP policy rules are removed (`--no-net-rules`, `errno=1` EPERM) | Full two-VM causal chain (`ots_live_142723` is a separate 4/4 live video take); in the control the echo test still passes, because it runs without a role type | [ots_both_main](evidence/qnx_806/redo_20261214/ots_both_main/onetake_verify.log), [ots_both_neg](evidence/qnx_806/redo_20261214/ots_both_neg/onetake_verify.log) |
| **2. `TimerDelegate` CPU-Offline Survival** (`procnto-smp-instr -C0,253`, 20 ms expiry sweep) | **49.7–50.4 sweeps/s** across 8 alternating CPU 0/1 offline cycles (**3/3 boots**, `0` write failures, `active_after_600ms=0`) | **0.3 sweeps/s** (`1` sweep in 3 s) when the timer's CPU goes offline without `TimerDelegate` (**3/3 boots**) | Prevents ~150× sweep stall during CPU offlining (separate suite, no secpol, experimental QNX 8.0 feature, brakes no car) | [timerdelegate_summary.json](evidence/qnx_806/redo_20261214/timerdelegate_20261214/timerdelegate_summary.json) |
| **3. Channel Priority Inheritance Under Flood** (`secpol=secure`, prio-40 client calling prio-10 gate, `n=300`/boot) | **p99 = 0.27–0.72 ms** (`900/900` requests at prio 40 across **3/3 boots**; single-sample TCG max `479.6 ms` < `500 ms` permit) | **p99 = 1,041–1,207 ms** (`max 1,414–1,821 ms`, `2` failed requests in boot 1) with `_NTO_CHF_FIXED_PRIORITY` | Keeps p99 below 1 ms vs >1 s OFF (1,572×–4,470× p99 ratio under flood) | [pi_summary.json](evidence/qnx_806/redo_20261214/pi_secpol_20261214/pi_summary.json) |
| **4. Braking When the Car's Own Gate Dies** (`COIDDEATH` / `ESRCH` vs 500 ms permit expiry, **108/108** gate deaths (`96` kernel disconnect pulse, `12` failed message) + **54/54** reservation-device losses + **54/54** expiry = **216/216** braked, 3 boots) | `gate_kill`: **5.0 ms** median (`max 11 ms`, stop `301 ms`) · `dev_gate_kill` (`/dev/v2v_ttl`): **8.0 ms** median (`max 12 ms`, stop `306 ms`) · `dev_resv_kill`: **57.5 ms** median (`max 113 ms`) | `gate_kill_expiry` (same batch): **449.5 ms** median (`405–499 ms`, stop `546 ms`); 12-13 `gate_kill_nottl`: safety brake never fired in `108/108` | 56×–90× faster brake start (1.8× faster full stop) than permit expiry, `0` entries without permit | [brake_summary.json](evidence/qnx_806/redo_20261214/brake_secpol_20261214/brake_summary.json) |

### Additional Verified Evidence
- **Mode switches (`j24c`, 2026-12-14):** **420** `HANDSHAKE → MAP → RETREAT` mode switches, **0** moves without a permit ([`qnx_all.log`](evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24c/qnx_all.log)).
- **Two-AV host simulation (2026-12-08, not QNX):** Compared with two cars that both always yield (`0%` take-overs either way), our handshake cuts mean reversing by **40%** (**5.41 m** vs **9.09 m** at `50 cm` clearance, `30 m` ideal radio sharing pull-off occupancy; [`evidence/twoav_20261208/report_radio30.txt`](evidence/twoav_20261208/report_radio30.txt)).
- **Separate give-way-rule simulation (2026-11-18, `b4m4_sim`, not QNX):** one simulated human driver, no handshake, `50 cm` clearance: take-overs drop from `32.05%` (our car only waits) to `0.061%` (our rule).
- **Randomized gate kills (2026-12-13):** **960/960** randomized kills braked (`480` idle + `480` loaded, max `12 ms`; [`round8_20261213/r8_main_verify.log`](evidence/qnx_806/round8_20261213/r8_main_verify.log); same batch `r8_hang` `INCONCLUSIVE`). A separate loaded batch the same day braked `300/300`, median `14 ms`, max `38 ms` ([`rc_x_coverage_verify.log:7`](evidence/qnx_806/round8_20261213/rc_x_coverage_verify.log)).
- **Adversarial AI corpus (`tools/adversary/RECEIPT.json`, host only):** Six external models wrote **551** attack scenarios replayed against C & Rust with **0** violations *(no AI runs in the safety path)*.
- **What the policy itself adds (`g23s`):** With policy OFF, post-drop opens are still blocked by file permissions (`3,729` `EACCES`); `6/6` root refusal is the security policy's own effect.

![2026-12-14 Results Summary](visualizer/results_summary.svg)

</details>

## Evidence Provenance & Scope
Each 2026-12-14 suite ran from its own recorded source snapshot:
- **Two-layer permit vs reservation architecture:** The isolated `gate` process (`j23b_gate_t`) issues and renews the signed **500 ms** entry permit (`j24c/qnx_target/include/v2v_j23.h:40`, `v2v_j23_gate.inc.c:162`); `/dev/v2v_ttl` (`v2v_resmgr_t`) holds the narrow-lane reservation (`v2v_g10_resv.inc.c:16`, 40 m = `204.5 s`, scaled by `--resv-time-div 5` in tests) that `gate` checks via `devctl` (`v2v_b4gate.inc.c:86`) before issuing permits, plus a `300 ms` frame cache.
- **Distinct suite snapshots & `F1`/`F2` measurement patches:**
  - `ots_both_main` / `ots_both_neg` and `brake_secpol_20261214` ran via [`tools/runners/`](tools/runners/) with documented measurement-only patches (`F1`: 18 kill moments; `F2`: time stamped when the failed send returns), now merged into `j24c/`.
  - The runner scripts of `pi_secpol_20261214` and `timerdelegate_20261214` are not in this repository; their serial logs and summaries are.
  - `timerdelegate_20261214` ran from the CPU-offline harness snapshot (`td-20261214`, no `secpol` recorded; the stall is phase 19, CPU 0 offline, in boots 1–2 and phase 17, CPU 1 offline, in boot 3).
  - `rerun_qnx_20261214` (`J24B`, `G23S`, `J24C`) ran directly from this repository via [`scripts/qnx_rerun.sh`](scripts/qnx_rerun.sh) (`j24c d1bd11f2f4bce60b`, `g23 a83375ee5621ac83`); `GC-BUDGET` is `NOT-JUDGED` because the external J23D baseline log is absent.
  - `j24c/qnx_target/tests/test_b4gate.c` `--devctl` inter-check cleanup (`dev_clean`) was reconstructed from the 2026-11-25 serial logs (`B19`).
- **Disclosed boundary items:**
  - In the two-VM run, Car A's liveness beacons are plain UDP with a fixed position, sent only while its gate answers; Car B's receiver signs them on arrival (test scaffold). A peer never heard does not block entry. Frame signing is tested in separate suites.
  - In the two-VM and brake suites, `/dev/v2v_ttl` ran with test options `--allow-unsigned` and `--resv-time-div 5`.
  - In `brake_secpol_20261214` (`216/216` braked, `0` entries without permit), 1 trial (`boot 1`, `dev_gate_kill` trial `15`) recorded `loop_max_ms = 51 ms`, exceeding the `50 ms` loop check.
  - The 2026-12-13 batch that holds the no-TTL control reports an overall FAIL: its `gate_hang` row braked `299/300`.
  - QNX `uname` reports `QNX noname 8.0.0 ...`, the legacy OS string inside QNX SDP 8.0.6 (`procnto` hash `44f563a0`).
  - All QNX runs execute under QEMU `virt-7.2` TCG software emulation on macOS `arm64`, not physical automotive hardware; no hard real-time hardware bound is claimed.

## Architecture & Operator Cockpit
![Microkernel Architecture](visualizer/architecture_layers.svg)

- **Role-isolated processes under QNX `secpol`** (`v2v_resmgr_t`, `j23b_gate_t`, `j23b_act_t`, `j23b_comm_t`, `j23b_radio_t`, `j23b_test_t`): our network rules give the radio and test roles UDP socket access, with no `privport`, `rawsocket`, or network admin abilities.
- **Interactive Operator Cockpit:** open [`visualizer/before_after.html`](visualizer/before_after.html) in any browser to inspect the narrow-lane standoff playback alongside recorded QNX serial logs loaded from [`visualizer/data/qnx_redo_20261214.json`](visualizer/data/qnx_redo_20261214.json).

## Reproduce & Verify (No QNX License Needed for Host Checks)
```bash
# Run all host-side C, Rust, claim-consistency, and SHA-256 manifest checks (~20 s):
bash scripts/host_checks.sh

# Optional: include host-side adversarial replay & multi-AV simulations (~13 min):
bash scripts/host_checks.sh --full

# With QNX SDP 8.0.6: learning boot + J24B + G23S + J24C in one command (~25 min):
QNX_SDP_DIR=<SDP 8.0.6> QNX_USER_DIR=<licence> bash scripts/qnx_rerun.sh <new work dir> "stage learn j24b g23s j24c summary"
```
Levels, prerequisites, and policy learning: [docs/REPRODUCE.md](docs/REPRODUCE.md).
See [KNOWN_LIMITATIONS.md](KNOWN_LIMITATIONS.md), [docs/QNX_EVIDENCE_TABLE.md](docs/QNX_EVIDENCE_TABLE.md), and [evidence/MANIFEST_SHA256.txt](evidence/MANIFEST_SHA256.txt) for the full record.
