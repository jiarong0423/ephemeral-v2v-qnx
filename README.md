# QNX-Ephemeral-V2V

Two self-driving cars meet in a one-car narrow lane. On **QNX SDP 8.0.6**, an isolated `gate` process issues a signed **500 ms** entry permit only after our QNX resource manager (`/dev/v2v_ttl`) grants the lane reservation. Any planner, AI or not, can only ask.
If the other car goes silent, the permit holder brakes in about **0.5 s** (full stop **801 ms** from a simulated **0.3 m/s** crawl); if its own `gate` dies, the brake starts in **5.0 ms / 8.0 ms** median (without / with the lane device; full stop **301 / 306 ms**).
First target operators: **warehouse robots and campus shuttles** *(proposed, not piloted; simulated and verified on QNX 8.0.6 QEMU TCG)*.

**Where AI fits:** an AI can be the planner; it holds no permit key, so it has to ask the gate. Six external AI models wrote **551** attack scenarios against our optional reservation module (host only, off in QNX builds): **0** violations.

**[▶ Interactive Operator Cockpit](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html)** · **[▶ Demo Video](https://youtu.be/UlckO78Rtd8)** · **[Known Limitations](KNOWN_LIMITATIONS.md)** · **[Evidence Table](docs/QNX_EVIDENCE_TABLE.md)**

```bash
# Re-judge the recorded policy, planner-crash and mode-switch logs, check the other headline numbers against their summaries, run the C/Rust tests, verify file hashes (~20 s, no QNX license):
bash scripts/host_checks.sh
```

![One Story, Three Measured QNX 8.0.6 Results](visualizer/story.svg)

## How It Works
The car's planner asks. The `gate` checks the lane reservation and issues a permit that lasts 500 ms. The brake process lets the car enter the lane only on a valid permit. If the permit ends inside the lane, the car brakes to a full stop. After the full stop it creeps toward the nearest passing bay without a permit. Each part is its own QNX process with its own security type.

![Microkernel Architecture](visualizer/architecture_layers.svg)

## Five Measured Results (QNX SDP 8.0.6 in QEMU, 2026-12-14)
Results 2, 3 and 5, and the root test in 4, have a control run with the QNX feature switched off. The control for result 1 removes the network permission instead; the control for the planner test turns off the restart.

1. **The other car goes silent (`18 / 18 PASS`; control `0 / 2`):** two QNX virtual machines, one per car, both with the security policy on. We kill Car A's gate; Car B brakes in **508 ms** median (full stop **801 ms**). Car B's gate also refused **199** duplicated or reordered frames injected in Car B's receiver, with `0` entries without a permit. In the control, with the network rules removed, QNX refuses Car A's socket, so no kill takes place and there is no braking to score in either trial. Car B never heard Car A, so it entered on its own permit and kept driving (2 of 2): a peer never heard does not block entry. The video shows a separate live take (4 of 4).
2. **The car's own gate dies:** with the QNX death notice, the brake starts in **5.0 ms** median, full stop **301 ms** (**8.0 ms** and **306 ms** with the lane device attached), **54/54** each. With the notice off, the expiring permit still brakes the car, **54/54** in **449.5 ms** median (full stop **546 ms**). With both off, the safety brake never fired in **108/108** runs *(2026-12-13 build, [`rc_x_coverage_verify.log:10`](evidence/qnx_806/round8_20261213/rc_x_coverage_verify.log))*.
3. **The gate is flooded with requests (`0.27–0.72 ms` vs `1,041–1,207 ms`):** with QNX priority inheritance, 99 of 100 calls from an urgent test client finish in under 1 ms (slowest single call `479.6 ms`). Without it, the slowest 1% take over a second, longer than the 500 ms permit (3 boots). This test runs the gate at priority 10; in the braking runs the gate already runs at 66, so inheritance is a second line of defence there.
4. **A program tries to bypass the gate, or the planner dies:** the security policy refuses **6/6** attempts to open the lane device as root, and **4,075/4,075** after the program drops root; with the policy off, **6/6** root attempts get in. When we kill the planner (one recorded kill), the permit is revoked after **542 ms**, the car stops after **643 ms**, and QNX `slm` restarts only the planner.
5. **A CPU goes offline:** with QNX `TimerDelegate` (experimental), the lane device's expiry sweep keeps running at **49.7–50.4 sweeps/s**. Without it, when the CPU that holds the timer goes offline, it drops to **0.3 sweeps/s** (3/3 boots each; separate suite with 300 ms messages, no reservation and no car).

<details>
<summary>Full benchmark table, host simulations and evidence links</summary>

| QNX 8.0.6 Mechanism | Protection **ON** (2026-12-14) | Control Run | Impact & Scope | Evidence |
|---|---|---|---|---|
| **1. Both-Car `secpol` Two-VM One-Take** (`/dev/v2v_ttl` lane resv + `gate` 500 ms permit + `io-sock` UDP) | **18 / 18 PASS** · both VMs `secpol=secure`, `0` audited permission refusals in main run, `net_echo` `500/500`, `199` injected dup/reordered frames refused, median brake `508 ms` (max `521 ms`, full stop `801 ms`), `0` entries without permit | **0 / 2 judged** (`ONETAKE FAIL`; no kill took place, Car B entered without braking) when UDP policy rules are removed (`--no-net-rules`, `errno=1` EPERM) | Full two-VM causal chain (`ots_live_142723` is a separate 4/4 live video take). The control removes the network rules for role types only, so the role-less echo test still passes | [ots_both_main](evidence/qnx_806/redo_20261214/ots_both_main/onetake_verify.log), [ots_both_neg](evidence/qnx_806/redo_20261214/ots_both_neg/onetake_verify.log) |
| **2. `TimerDelegate` CPU-Offline Survival** (`procnto-smp-instr -C0,253`, 20 ms expiry sweep) | **49.7–50.4 sweeps/s** across 8 alternating CPU 0/1 offline cycles (**3/3 boots**, `0` write failures, `active_after_600ms=0`) | **0.3 sweeps/s** (`1` sweep in 3 s) when the timer's CPU goes offline without `TimerDelegate` (**3/3 boots**) | Prevents ~150× sweep stall during CPU offlining (separate suite, no secpol, experimental QNX 8.0 feature, brakes no car) | [timerdelegate_summary.json](evidence/qnx_806/redo_20261214/timerdelegate_20261214/timerdelegate_summary.json) |
| **3. Channel Priority Inheritance Under Flood** (`secpol=secure`, prio-40 client calling prio-10 gate, `n=300`/boot) | **p99 = 0.27–0.72 ms** (`900/900` requests at prio 40 across **3/3 boots**; single-sample TCG max `479.6 ms` < `500 ms` permit) | **p99 = 1,041–1,207 ms** (`max 1,414–1,821 ms`, `2` failed requests in boot 1) with `_NTO_CHF_FIXED_PRIORITY` | Keeps p99 below 1 ms vs >1 s OFF (1,572×–4,470× p99 ratio under flood) | [pi_summary.json](evidence/qnx_806/redo_20261214/pi_secpol_20261214/pi_summary.json) |
| **4. Braking When the Car's Own Gate Dies** (`COIDDEATH` / `ESRCH` vs 500 ms permit expiry, **108/108** gate deaths (`96` kernel disconnect pulse, `12` failed message) + **54/54** reservation-device losses + **54/54** expiry = **216/216** braked, 3 boots) | `gate_kill`: **5.0 ms** median (`max 11 ms`, stop `301 ms`) · `dev_gate_kill` (`/dev/v2v_ttl`): **8.0 ms** median (`max 12 ms`, stop `306 ms`) · `dev_resv_kill`: **57.5 ms** median (`max 113 ms`) | `gate_kill_expiry` (same batch): **449.5 ms** median (`405–499 ms`, stop `546 ms`); 12-13 `gate_kill_nottl`: safety brake never fired in `108/108` | 56×–90× faster brake start (1.8× faster full stop) than permit expiry, `0` entries without permit | [brake_summary.json](evidence/qnx_806/redo_20261214/brake_secpol_20261214/brake_summary.json) |

### Additional Verified Evidence
- **Mode switches (`j24c`, 2026-12-14):** **420** `HANDSHAKE → MAP → RETREAT` mode switches, **0** lane entries without a permit ([`qnx_all.log`](evidence/qnx_806/redo_20261214/rerun_qnx_20261214/j24c/qnx_all.log)).
- **Two-AV host simulation (2026-12-08, not QNX):** Compared with two cars that both always yield (`0%` take-overs either way), our handshake cuts mean reversing by **40%** (**5.41 m** vs **9.09 m** at `50 cm` clearance, `30 m` ideal radio sharing pull-off occupancy; [`evidence/twoav_20261208/report_radio30.txt`](evidence/twoav_20261208/report_radio30.txt)).
- **Separate give-way-rule simulation (2026-11-18, `b4m4_sim`, not QNX):** one simulated human driver, no handshake, `50 cm` clearance: take-overs drop from `32.05%` (our car only waits) to `0.061%` (our rule).
- **Randomized gate kills (2026-12-13):** **960/960** randomized kills braked (`480` idle + `480` loaded, max `12 ms`; [`round8_20261213/r8_main_verify.log`](evidence/qnx_806/round8_20261213/r8_main_verify.log); same batch `r8_hang` `INCONCLUSIVE`). A separate loaded batch the same day braked `300/300`, median `14 ms`, max `38 ms`; `42` of those trials exceeded the `50 ms` loop check ([`rc_x_coverage_verify.log:7`](evidence/qnx_806/round8_20261213/rc_x_coverage_verify.log)).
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
  - `rerun_qnx_20261214` (`J24B`, `G23S`, `J24C`) ran from a snapshot of this repository via [`scripts/qnx_rerun.sh`](scripts/qnx_rerun.sh) (`j24c d1bd11f2f4bce60b`, `g23 a83375ee5621ac83`). `g23/` still has that hash; `j24c/` was edited after the runs and now hashes to a different value, so the hashes in the logs identify the run snapshots; `GC-BUDGET` is `NOT-JUDGED` because the external J23D baseline log is absent.
  - `j24c/qnx_target/tests/test_b4gate.c` `--devctl` inter-check cleanup (`dev_clean`) was reconstructed from the 2026-11-25 serial logs (`B19`).
- **Disclosed boundary items:**
  - In the two-VM run, Car A's liveness beacons are plain UDP with a fixed position, sent only while its gate answers; Car B's receiver signs them on arrival (test scaffold). A peer never heard does not block entry. Frame signing is tested in separate suites.
  - After a full stop inside the lane, the car creeps toward the nearest passing bay without a permit (`j24c/qnx_target/src/v2v_j23_gate.inc.c`). "Entries without a permit" counts crossings of the lane entry line, not this move.
  - The planner-crash test and two of the four braking rows (`gate_kill`, `gate_kill_expiry`) ran without the `/dev/v2v_ttl` reservation.
  - In the two-VM and brake suites, `/dev/v2v_ttl` ran with test options `--allow-unsigned` and `--resv-time-div 5`.
  - In `brake_secpol_20261214` (`216/216` braked, `0` entries without permit), 1 trial (`boot 1`, `dev_gate_kill` trial `15`) recorded `loop_max_ms = 51 ms`, exceeding the `50 ms` loop check.
  - The 2026-12-13 batch that holds the no-TTL control reports an overall FAIL: its `gate_hang` row braked `299/300`.
  - QNX `uname` reports `QNX noname 8.0.0 ...`, the legacy OS string inside QNX SDP 8.0.6 (`procnto` hash `44f563a0`).
  - All QNX runs execute under QEMU `virt-7.2` TCG software emulation on macOS `arm64`, not physical automotive hardware; no hard real-time hardware bound is claimed.

## Process Roles & Operator Cockpit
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
