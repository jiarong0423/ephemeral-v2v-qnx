# QNX-Ephemeral-V2V

Two self-driving cars meet in a one-car narrow lane. On **QNX SDP 8.0.6**, an isolated `gate` process issues a signed **500 ms** entry permit only after our QNX resource manager (`/dev/v2v_ttl`) grants the lane reservation. Any planner, AI or not, can only ask.
If the other car goes silent, the permit holder brakes in about **0.5 s** (full stop **801 ms** from a simulated **0.3 m/s** crawl); if its own `gate` dies, the brake starts in **5.0 ms / 8.0 ms** median (without / with the lane device; full stop **301 / 306 ms**).
First target operators: **warehouse robots and campus shuttles** on single-lane routes *(proposed, not piloted; simulated and verified on QNX 8.0.6 QEMU TCG)*.

**Category:** Automotive & Mobility · **Also entering:** Best use of QNX-specific Technologies

**Why QNX:** we measured three kernel features: the death notice that tells the brake, priority inheritance that keeps urgent calls fast under load, and `TimerDelegate` that keeps the expiry sweep running when a CPU goes offline (the last two in separate tests without a car).

**Where AI fits:** an AI can be the planner; it holds no permit key, so it has to ask the gate. Six external AI models wrote **551** attack scenarios against our optional reservation module (host only, off in QNX builds): **0** violations.

**[▶ Interactive Operator Cockpit](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html)** · **[▶ Demo Video](https://youtu.be/UlckO78Rtd8)** · **[GitHub Repository](https://github.com/jiarong0423/ephemeral-v2v-qnx)** · **Recheck without QNX license:** `bash scripts/host_checks.sh`

## Inspiration
Autonomous vehicles meeting nose-to-nose in a narrow lane can freeze in a standoff because neither car knows who should reverse or pass first. Solving that standoff with V2V coordination only works if the execution boundary is **fail-closed**: if the other car disappears, a safety process crashes, a CPU core goes offline, or background load floods the system, the vehicle must not keep driving on a stale permission.

## What It Does
Three layers do the work: a shared map, a signed handshake in which both cars vote on the same plan, and a QNX safety gate. The give-way rule and handshake are measured in host simulation; the gate is measured on **QNX SDP 8.0.6**:
- Our QNX resource manager (`/dev/v2v_ttl`) manages the narrow-lane reservation (`v2v_g10_resv.inc.c`) and 300 ms frame cache.
- An isolated `gate` process (`j23b_gate_t`) checks `/dev/v2v_ttl` via `devctl` and issues a signed **500 ms** entry permit (`v2v_j23.h:40`) to `actuation` (`j23b_act_t`). The planner holds no permit key and can only ask.
- In the two-VM run, each car is its own QNX virtual machine. Car B reserves the lane, gets its permit and enters; when we kill Car A's gate, Car B hears silence and brakes to a full stop on its own (4 of 4 in the filmed take, 18 of 18 in the full batch). After the full stop it creeps toward the nearest passing bay without a permit.
- An interactive operator cockpit (`visualizer/before_after.html`) dynamically loads the recorded QNX 8.0.6 serial logs.

## Measured Results (QNX SDP 8.0.6, 2026-12-14)
Results 2, 3 and 4, and the root test in 5, have a control run with the QNX feature switched off. The control for result 1 removes the network permission instead; the control for the planner test turns off the restart. The two-VM and braking suites used two documented measurement-only patches:

1. **The other car goes silent (`18 / 18 PASS`; control `0 / 2`)**
   - Car A and Car B are two QNX virtual machines, both with the security policy on (`0` audited permission refusals in the main run).
   - Single-boot chain: `net_echo` `500/500` → Car B's gate reserves the lane via `/dev/v2v_ttl` and issues a 500 ms permit → Car A's gate is `SIGKILL`ed → Car B detects `peer_stale` and brakes (`508 ms` median, `521 ms` max; full safe stop `801 ms` median, `782–820 ms`), refusing `199` duplicated/reordered frames injected in Car B's receiver, with `0` entries without a permit.
   - Control (`--no-net-rules`): removing the UDP policy rules makes QNX refuse Car A's socket at bind (`errno=1`, `EPERM`), so no kill takes place and neither trial is judged (`0 / 2`, `ONETAKE FAIL`). Car B never heard Car A, so it entered on its own permit and kept driving.
2. **The car's own gate dies (`5.0 ms` / `8.0 ms` with the QNX death notice, `449.5 ms` on permit expiry alone, no safety brake with both off)**
   - **Kernel death notice ON + 500 ms TTL (2026-12-14, `brake_secpol_20261214`, 108/108 gate deaths braked (`96` on the kernel's disconnect pulse, `12` when the next message to the dead gate failed), 54/54 reservation-device losses braked on `resv_down`; 216/216 total with the expiry row below, 3 boots):** `gate_kill` brakes in **5.0 ms** median (`max 11 ms`, full stop `301 ms`); `dev_gate_kill` (gate wired to `/dev/v2v_ttl`) in **8.0 ms** median (`max 12 ms`, full stop `306 ms`); `dev_resv_kill` in **57.5 ms** median (`max 113 ms`).
   - **Death notice OFF, 500 ms TTL only (same 2026-12-14 batch):** `gate_kill_expiry` brakes **54/54** on `permit_expired` in **449.5 ms** median (`405–499 ms`, full stop `546 ms`), `0` entries without a permit.
   - **Both death notice & TTL OFF (2026-12-13 dedicated `-DV2V_J23_NEG=0x10` build):** the safety brake never fired in **108/108** `gate_kill_nottl` runs, so the 449.5 ms brake comes from the permit (`rc_x_coverage_verify.log:10`; same 12-13 batch reports overall `BRAKE-VERIFY FAIL` due to `gate_hang` `299/300`).
3. **The gate is flooded with requests: QNX priority inheritance (`0.27–0.72 ms` vs `1,041–1,207 ms`)**
   - Under CPU + planner flood with `secpol=secure`, priority inheritance keeps a priority-40 client calling the gate (base priority 10) at **0.27–0.72 ms** p99 (`900/900` requests across 3 boots; slowest single sample `479.6 ms` < `500 ms` permit).
   - Disabling inheritance (`_NTO_CHF_FIXED_PRIORITY`) pushes p99 to **1,041–1,207 ms** (`max 1,414–1,821 ms`, `2` failed requests in boot 1) — **longer than the 500 ms permit**. In the braking runs the gate already runs at priority 66, so inheritance is a second line of defence there.
4. **A CPU goes offline: QNX `TimerDelegate` (`49.7–50.4 sweeps/s` vs `0.3 sweeps/s`)**
   - With `procnto-smp-instr -C0,253` and `TimerDelegate`, `/dev/v2v_ttl`'s 20 ms expiry sweep holds at **49.7–50.4 sweeps/s** across 8 alternating CPU 0/1 offline cycles (**3/3 boots**, `0` write failures, `active_after_600ms=0`).
   - Without `TimerDelegate`, taking the timer's CPU offline stalls sweeps to **0.3 sweeps/s** (`1` sweep in 3 s) in **3/3 boots** *(separate suite, no secpol, experimental QNX 8.0 feature, brakes no car)*.
5. **Security policy, planner restart, mode switches and host simulation**
   - **Root confinement (`g23s`, 2026-12-14):** Policy OFF allows **6/6** root opens of `/dev/v2v_ttl` *(post-drop still blocked by file permissions)*; policy ON refuses **6/6** root opens (`EPERM`) plus **4,075/4,075** post-drop attempts.
   - **Planner crash (`j24b`, 2026-12-14):** Killing the planner (one recorded kill) revokes the permit in **542 ms**, stops the car at **643 ms**, and QNX `slm` restarts only the planner.
   - **Mode switches (`j24c`, 2026-12-14):** **420** mode switches, **0** lane entries without a permit (one separate latency check was not judged: its baseline log is not in the repository).
   - **Give-way rule (host simulation, not QNX):** With cars kept `50 cm` apart, a car that only waits needed a human in `32.05%` of runs; with our rule, `0.061%` (one simulated human driver, no handshake).
   - **Two-car handshake (`twoav_20261208`, host simulation, not QNX):** Compared with two cars that both always yield (`0%` take-overs either way), our handshake cuts mean reversing by **40%** (**5.41 m** vs **9.09 m** at `50 cm` clearance, `30 m` ideal radio sharing pull-off occupancy).
   - **Adversarial AI replay (`tools/adversary/RECEIPT.json`, host only):** Six external AI models wrote **551** attack scenarios replayed against C & Rust with **0** violations *(no AI runs in the safety path)*.

## How We Built It & Verification
- **QNX 8.0.6 core in C, plus a Rust port of the state logic checked against it**: `/dev/v2v_ttl` resource manager (`v2v-ttl-resmgr`, `v2v-g10-resmgr-b4`), role-separated gate/actuation processes (`v2v-j23b`), QNX `secpol` policies (`qnx_secpol.policy_combined.txt`, `j24y_resmgr_addendum.txt`, `onetake_net_addendum.txt`), `slm` supervision, and `v2v_shed_harness` for `TimerDelegate`.
- **Reproducible verification**: `bash scripts/host_checks.sh` (13 checks, about 20 s) re-judges the recorded policy, planner-crash and mode-switch logs, checks the other results against their summaries, runs the C/Rust host tests, verifies the SHA-256 evidence manifest, and checks that headline numbers in `README.md` and `DEVPOST_DESCRIPTION.md` match the published summaries.

## Challenges & Limitations
- All QNX 8.0.6 measurements ran on QEMU `virt-7.2` TCG (`aarch64le`), not physical automotive hardware; `/dev/v2v_ttl` in the two-VM and brake suites used the test options `--allow-unsigned` and `--resv-time-div 5`.
- In the two-VM run, Car A's beacons are plain UDP that Car B's receiver signs on arrival (test scaffold; votes and frame signing are tested in separate suites). A peer never heard does not block entry.
- One braking trial of 216 had a `51 ms` control loop against the `50 ms` check. Full scope, snapshot provenance, and limits are documented in `KNOWN_LIMITATIONS.md` and `docs/CLAIMS_INDEX.md`.
