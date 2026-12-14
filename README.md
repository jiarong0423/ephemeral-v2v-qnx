# QNX-Ephemeral-V2V: Fail-Closed Narrow-Lane Give-Way on QNX 8.0.6

![QNX-Ephemeral-V2V: Fail-Closed Narrow-Lane Give-Way on QNX 8.0.6](visualizer/hero_banner.png)

**Two driverless cars meet in a one-lane street, and one has to give way. On QNX 8.0.6, a vehicle may enter only while holding a short-lived kernel permit—and the moment the process guarding that permit dies, the car brakes.**

Designed as a **fail-closed local right-of-way fallback for private-site autonomous fleets** (warehouse AGVs, campus shuttles, yard vehicles) when central dispatch drops, on the cooperation path opened by SAE J3216 / J3186.

```mermaid
flowchart LR
  D["/dev/v2v_ttl (road-entry permit)"] --> G["gate (holds permit)"] --> A["actuation (car enters)"]
  K(("kill gate")) -.-> G
  A --> B["brake starts (median 5-7 ms)"]
```

- **Fault braking on QNX 8.0.6 (`secpol`, QEMU):** **108/108** `dev_gate_kill` (median **8 ms**, max **12 ms**) & **108/108** `dev_resv_kill` (median **51.5 ms**, max **110 ms**) through `/dev/v2v_ttl` built from this repo's `j24c/` tree with the runner's two F1/F2 measurement edits (same logic as `fixes.patch`; [`pub_dev_secpol_verify.log`](evidence/qnx_806/round8_20261213/pub_dev_secpol_verify.log), `CHECK BRAKE-VERIFY PASS`) · **480/480** idle (median **5 ms**, max **12 ms**) & **480/480** under CPU load (median **6 ms**, max **12 ms**) in randomized direct `gate` + `act` runs · **54/54** `tracelogger` kernel-trace agreement (`abs(delta) ≤ 0.87 ms`) · **72/72** two-VM stale-peer braking.
- **Kernel policy confinement (`secpol`):** **0 / 4,224** unauthorized `/dev/v2v_ttl` opens allowed (**6/6** root refused with `EPERM`, vs **6/6** root allowed without policy).
- **CPU-offline timer survival (`TimerDelegate`):** **~50/s** permit-expiry sweeps maintained across 8 CPU offline/online cycles, vs **0.3/s** without delegation (3/3 boots).

**[▶ 30-Sec Interactive QNX Cockpit (3 Fault Replays)](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html)** · **[▶ 2.5-Min Demo Video](https://youtu.be/kTXVamNxZDU)** · **[Claims & Log Lines](docs/CLAIMS_INDEX.md)** · **[QNX 8.0.6 Evidence](docs/QNX_EVIDENCE_TABLE.md)**

> **Category:** Automotive & Mobility · **Also entering:** Best use of QNX-specific Technologies · **Stack:** QNX 8.0.6 (`aarch64le` QEMU TCG), C + `no_std` Rust `staticlib` (`0` diffs in `320,000` on-target comparisons).  
> **Scope:** Low-speed simulation prototype (`<= 0.3 m/s`, not certified). QEMU timings are relative; the two-car handshake is simulated separately in host C (rows 5 & 7 below). Full verification record, statistical bounds, and limitations are at the bottom of this page and in [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md).

---

## 1. The Problem & Why It Needs QNX 8.0.6

When two automated vehicles meet head-on in a single-car street, someone has to give way. A car that never gives way can end in a human take-over; in our simulation, cars that give way without agreeing first reverse farther and get through later; and without a fail-closed commitment gate, a planner crash or stale message can leave a car moving on an expired decision.

* **Where it fits first:** a narrow shared way where one operator runs every vehicle (warehouse carts, campus shuttles), as a local fallback when the dispatch link drops. *(Proposed, not tried with any operator yet; the prototype uses its own frames, not J3186 messages.)*
* **What it offers:** vehicles that move only on a permit brake at a median **5 ms** idle / **6 ms** under CPU load (max **12 ms** across 480 randomized `secpol` kills each; earlier 146-kill `nopol` repeat: median **4.5 ms**, max **12 ms** in that run, not a worst-case bound; to the safe state `301–303 ms` in Round 8; same-build comparison: `302 ms` death watch on vs `545 ms` off under `secpol` (`rc_x`), `302 ms` vs `542 ms` in 2026-12-09 `nopol`) after their supervisor (`gate`) is killed, limited to the measured scope (QEMU TCG, relative timings; see Scope).
* **Wider context (secondary):** **20.7%** of Taipei City's listed road length (`294,081 m` of `1,421,942 m`; `data.gov.tw 132587`, end of 2025) is under `6 m` wide—instant one-lane bottlenecks once curbs are parked.

**Why QNX 8.0.6 is the right foundation:** A road-entry permit is only trustworthy if the OS revokes it the moment something fails. On QNX 8.0.6, our custom resource manager (`/dev/v2v_ttl`), security policy (`secpol`), real-time scheduling (`SCHED_FIFO 66/65`), kernel disconnect pulses (`_PULSE_CODE_COIDDEATH`), `slm` supervision, and QNX 8.0.6 `TimerDelegate` are the mechanisms; the bullets below are separate measurements, each on its own path (the earlier 2026-12-09 brake repeat ran without `/dev/v2v_ttl` and without `secpol`; the 2026-12-13 Round 8 suite ran under `secpol`, alongside `secpol` `/dev/v2v_ttl` confirmation `dev_gate_kill` `108/108` & `dev_resv_kill` `108/108`):
* With the `secpol` policy loaded, processes outside it cannot open `/dev/v2v_ttl`, even as `root` (**0 / 4,224** opens allowed; the no-policy control let root in 6/6, while the no-policy control refused all `3,844` post-drop opens by file permissions alone (`EACCES`), so `6/6` is the policy's own effect), and the planner cannot signal the gate.
* Killing the gate braked **146 of 146** kills (**146 of 250 planned**), median **4.5 ms** to brake start (to the safe state `302 ms` with the death watch on, `542 ms` off), max **12 ms** in that fixed-schedule `nopol` run (`24` distinct kill moments; not a worst-case bound), and **480/480 idle + 480/480 loaded** (`≤ 12 ms`) in the 2026-12-13 randomized `secpol` Round 8 suite; full tables and earlier EBADF miss history are under *Scope, Limits & Full Engineering Record*.
* Killing the planner causes the gate to revoke the permit, the car to stop, and `slm` to respawn a clean planner without rebooting the gate or actuator.
* Taking CPUs offline keeps the 20 ms expiry sweep running at **~50/s** via `TimerDelegate`, versus **0.3/s** when the timer's own CPU goes offline without delegation (`3/3` boots, QEMU 2-CPU `nopol`).

**Where it could start:** SAE J3216 (2020) and SAE J3186 (2023) already define cooperative driving and maneuver coordination, and researchers list open challenges to answer before such maneuvers can be deployed ([Häfner, Ott, Schmitt, 2023](https://arxiv.org/abs/2311.18430)); as of 2022, standardization efforts did not yet include misbehavior specifications for maneuver coordination ([Monteuuis et al., 2022](https://arxiv.org/abs/2211.02579)). An analyst summary puts China's C-V2X vehicle penetration at about 4% in 2025 ([TechInsights, 2026-03](https://www.techinsights.com/ko/node/61168)). This prototype therefore starts from the smallest piece that can be checked in simulation and on a QNX image, without a fleet or a road trial: a road-entry permit that expires on its own and a brake that fires when its supervisor dies, measured on QNX 8.0.6 in QEMU with control runs beside the braking results. Our protocol asks each OEM to share almost nothing—only a **138 B** signed frame and a **106 B** plan-hash vote per round (plus a one-time `283 B` join; no video, point clouds, or brand identity). Until adoption is wide, the first target is a narrow shared way where one operator runs every vehicle (warehouse carts, campus shuttles), as a local fallback when the dispatch link drops. *(Proposed, not tried with any operator yet; the prototype uses its own frames, not J3186 messages.)*

---

## 2. Three-Layer Architecture on QNX 8.0.6

![Three-Layer Architecture and QNX Commitment Boundary](visualizer/architecture_layers.svg)

**QNX-Ephemeral-V2V** treats physical road entry like a microkernel capability with a bounded lease:

1. **Layer 1 — Shared Narrow-Segment Map:** Encodes passable width, passing bays, and uphill/downhill priority across three real-street models (`M1` `380 cm` measured, `M2` `305 cm` photo estimate, `M3` `17.1%` slope / `450 cm` unconfirmed).
2. **Layer 2 — Ephemeral Handshake via `/dev/v2v_ttl`:** Custom QNX 8.0.6 resource manager (`devctl`, `ionotify`, `ConnectClientInfo`, `ClockCycles`, `procmgr_ability`) enforcing per-segment mutual exclusion and bounded leases over signed `138 B` frames and `106 B` plan-hash votes. All admitted vehicles must match the exact plan hash—or the car holds (under radio loss some cars may hold while others move; see `KNOWN_LIMITATIONS.md`). *(On QNX, `/dev/v2v_ttl` verifies frames and relays votes; radio is simulated.)*
3. **Layer 3 — QNX 8.0.6 Commitment Boundary:** `secpolcompile` confines `/dev/v2v_ttl` and blocks planner-to-gate signals even as root; `gate` and `act` run at `SCHED_FIFO 66/65` with `_NTO_CHF_COID_DISCONNECT` / `_PULSE_CODE_COIDDEATH` fault braking, a custom `mkqnximage` IFS and `slm` supervision (`slog2`, `tracelogger`, `/sysram`).

**Memory-Safe Hybrid Core (C + `no_std` Rust `staticlib`):** C owns the QNX resource-manager shell (`resmgr_attach`, `dispatch_*`, `iofunc_*`), while `rust_port/` compiles the pure state-machine, CRC, gateway, and vote logic as a `no_std` Rust `staticlib` (`aarch64-unknown-nto-qnx800`, QNX Rust package `rustc 1.85.1-dev`, zero `unsafe` in `gateway.rs`/`votes.rs`/`silent.rs`). Linked on QNX 8.0.6, it produced **0 differences** against C in `320,000` case comparisons (`120,000` distinct cases) across 5 differential harnesses (`100,000` each for CRC, frame check and agreement; `5,000` each for state, gateway, votes and silent-member operations; `117,431` gateway messages).

### QNX 8.0.6 Feature Map

| QNX 8.0.6 Mechanism | Code Location | Measured Effect (with Control Run) |
|---|---|---|
| Custom resource manager (`/dev/v2v_ttl`, `devctl`, `ionotify`, `ConnectClientInfo`) | `j24c/qnx_target/src/v2v_ttl_resmgr.c` (`G23S`/`M5`: `g23/.../v2v_ttl_resmgr.c`) | Enforces bounded road-entry leases; **108/108** `dev_gate_kill` (`8/12 ms`) & **108/108** `dev_resv_kill` (`51.5/110 ms`) under `secpol` (`ALL PASS`, `j24c/` + runner F1/F2: [`pub_dev_secpol_verify.log`](evidence/qnx_806/round8_20261213/pub_dev_secpol_verify.log)) |
| Security policy (`secpolcompile`, `procmgr_ability`) | `g23/qnx_target/secpol/`, `j24c/qnx_target/secpol/` | **0 / 4,224** unauthorized opens allowed (**6/6** root `EPERM` vs **6/6** root allowed without policy) |
| `_PULSE_CODE_COIDDEATH` + `ConnectServerInfo` race guard | `j24c/qnx_target/src/v2v_j23b.c` | **480/480** idle (`5/12 ms`) & **480/480** loaded (`6/12 ms`) vs `448 ms` lease expiry; EBADF race **3/3** handled |
| `TimerDelegate` + `SchedCtl` (QNX 8.0.6 CPU offlining) | `g23/qnx_target/src/v2v_ttl_resmgr.c` | **~50/s** permit-expiry sweeps across 8 CPU offline cycles vs **0.3/s** without delegation (`3/3` boots) |
| `SCHED_FIFO 66/65`, `slm` supervision & `tracelogger` | `j24c/qnx_target/src/v2v_j23b.c`, `tools/trace_decode.py` | Decision-to-actuation `p99` **30–36 → 11.9–12.0 ms**; `slm` respawns killed planner; **54/54** kernel-trace agree (`abs(delta) ≤ 0.87 ms`) |
| `no_std` Rust `staticlib` (`aarch64-unknown-nto-qnx800`) | `rust_port/src/{gateway,votes,silent}.rs` | **0 differences** in `320,000` on-target case comparisons against C on QNX 8.0.6 |

```c
/* Minimal integration pattern: acquire bounded permit + arm COIDDEATH brake */
int fd = open("/dev/v2v_ttl", O_RDWR);                       /* confined by QNX secpol (EPERM outside policy) */
devctl(fd, DCMD_V2V_RESERVE, &req, sizeof(req), NULL);       /* time-bounded 500 ms road-entry lease */
int chid = ChannelCreate(_NTO_CHF_COID_DISCONNECT);          /* kernel delivers _PULSE_CODE_COIDDEATH on gate exit */
if (pulse.code == _PULSE_CODE_COIDDEATH || lease_expired())  /* fail-closed: brake on death OR expiry */
    actuate_brake_to_safe_state();
```

---

## 3. Measured Results

| Capability | Measured Result | Verified Scope & Conditions |
|---|---|---|
| **1. Fault-to-brake isolation (`COIDDEATH`)** | **Round 8 (2026-12-13, secpol, 6 boots): 480/480 idle (median 5 ms, max 12 ms) and 480/480 under CPU load (median 6 ms, max 12 ms) gate kills braked.** Earlier 2026-12-09 nopol repeat: **146 of 146 gate kills braked** (of 250 planned, `130` with the vehicle already past the entry line and `16` before it crossed it (`8` stopped short of the line, `8` crossed it while braking); **median 4.5 ms, max 12 ms in that run (not a worst-case bound)**, **≥32×** faster than the fastest `390 ms` permit expiry (baseline: death watch off), **~100×** at the median over all kills (brake start; to the safe state `302 ms` with the death watch on vs `542 ms` off, `1.8×`), **~75×** on the kernel-pulse path alone (median `6 ms`, `114` kills; `2 ms` when the next poll already fails, `32` kills)); **`~1.4 mm` median, `3.6 mm` at that run's `12 ms` max** (computed as `0.3 m/s` × onset-to-brake time) travelled before the brake starts vs **`~13 cm`** on the permit-expiry path (death watch off); to the safe state **`288–311 ms`** (`~9 cm`) vs `489–604 ms` (`~16 cm`; median time × `0.3 m/s`, an upper bound) | QNX 8.0.6 QEMU TCG. Round 8: 6 boots, secpol. 2026-12-09 repeat: 6 boots, no security policy, `gate` and `act` processes directly (not `/dev/v2v_ttl`), `0.3 m/s` relative timings; earlier control-matrix boots (`A1`, `A2`, `AS1`, `AS2`, 5 kills each): per-boot maxima `6–10 ms` brake, `304–306 ms` safe state (`EV3H` `12 ms`, `EV3I` `10 ms`) |
| **2. Kernel policy confinement (`secpol`)** | **0 / 4,224** unauthorized `/dev/v2v_ttl` opens allowed (**6/6 root** + **4,218/4,218 post-drop** `EPERM`) | QNX 8.0.6 `G23S` policy-enforced boot (`6/6` root is policy's own effect; planner-to-gate signals also blocked) |
| **3. CPU-offline timer survival (`TimerDelegate`)** | **~50/s** permit-expiry sweeps held across 8 CPU offline/online cycles (the 4 timer-CPU cycles are the discriminating ones; unsigned-frame path) vs **0.3/s** when the timer's own CPU goes offline without delegation (**3/3 boots**) | QNX 8.0.6 `TimerDelegate` + `SchedCtl`, unmodified Rust-variant `/dev/v2v_ttl`, QEMU 2-CPU (`nopol`); experimental feature in QNX 8.0 |
| **4. Priority isolation (`SCHED_FIFO 66/65`)** | **`p99` 30.0–36.0 → 11.9–12.0 ms** under competing load (**~2.5–3×** faster) | QNX 8.0.6 decision-to-actuation `p99`, 4 boots (`2 nopol + 2 secpol`) |
| **5. Two-AV handshake (host sim)** | **38.6% → 0%** take-overs when neither car would give way (all 3 radio modes). Against cars that give way without talking: **40–52%** less reversing (`5.4 m` vs `9–11 m`, 30 m radio) and **15–85 s** sooner in the open alleys (both radio assumptions; `16–84 s` with the 30 m radio) (`M1`/`M3`). **0** collisions or breaches | Host C sim (`2026-12-08` rerun, `50 cm`, `18,000` runs/arm, no QNX). Any yielding habit already gives `0%` take-overs; unlimited-range radio cuts reversing to `1.1 m` and saves `39–68 s` overall (`88–90 s` at blind junction `M2`) |
| **6. Mode switchover, `slm` recovery & C/Rust parity** | **`p99` 12 ms** (max `20 ms` on `MAP → RETREAT`; `420` switches, `0` unpermitted moves; lease timers scaled `5×` by the test-only `--resv-time-div 5`) · `slm` respawns a killed planner while the gate keeps running · **0 differences in 320,000 case comparisons** across 5 on-target harnesses (`117,431` gateway msgs) | QNX 8.0.6 `HANDSHAKE → MAP → RETREAT` (`secpol`) + `no_std` Rust `staticlib` (`nopol`) |
| **7. Give-way rule vs. human driver (host sim)\*** | **32.05% → 0.061%** take-overs against a car that never yields on its own (`63,453 → 120` per `198,000` runs; `−31.99 pp`) | Host C sim (`50 cm`, `198,000` runs/arm vs. never-yielding `45 s` baseline; 3rd arm rule+map `A11` = `0.077%`; no handshake, no QNX) |

\* *Row 7 only:* all of it is simulation; the human-driver model is an assumption informed by published studies (see `docs/RELATED_WORK.md`) and not calibrated on narrow alleys; the numbers are preliminary. Full provenance, `70/100 cm` sweeps, and per-scene tables: [**CLAIMS_INDEX.md**](docs/CLAIMS_INDEX.md) · [**QNX_EVIDENCE_TABLE.md**](docs/QNX_EVIDENCE_TABLE.md) · [**TECHNICAL_APPENDIX.md**](docs/TECHNICAL_APPENDIX.md).

![Quantified Simulation and QNX 8.0.6 Results](visualizer/results_summary.svg)

---

## 4. Quick Verification (30 s in a browser; 1-7 min on a host)

| Tier | Environment & Time | What You Verify |
|---|---|---|
| **Tier 1: Zero-install browser demo** | Any browser (`~30 s`) | [Before & After](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html) · [Interactive Handshake Demo](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/handshake_demo.html) · [GIF Portal](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/portal.html) |
| **Tier 2: Offline host & QNX log audit** | macOS / Linux, no QNX licence (`~1–7 min`) | Re-run C/Rust tests, QNX 8.0.6 `secpol` log checker, and full host simulation from source (commands below; verified on macOS arm64) |
| **Tier 3: QNX 8.0.6 cross-build & QEMU boot** | QNX SDP 8.0.6 + QEMU `aarch64le` (`142 s` recorded for the `G23S` QEMU boot; the recipe was not re-run on this redacted public tree, see `docs/TECHNICAL_APPENDIX.md` §5) | Cross-compile the C `G23S` binaries with `qcc`, cross-compile the `no_std` Rust `staticlib` (`build_rust_qnx.sh`), compile `secpol`, pack IFS with `mkqnximage`, boot QEMU including `M5` CPU-offlining ([full C, Rust & M5 recipe](docs/TECHNICAL_APPENDIX.md#5-build-and-boot-on-qnx-806-qemu-aarch64le)) |

```bash
# Run from repo root (no QNX licence needed). All checks below in one go (plus an evidence-checksum check): bash scripts/host_checks.sh  (--full adds the big reruns)
make -C qnx_target test                  # ALL PASS (0 failed) & SECMEM ALL PASS (0 failed)
(cd rust_port && cargo test)             # 16 passed; 0 failed
node visualizer/legal_gap_report.mjs     # RESULT: PASS (>= 50 cm moving-vehicle clearance)
bash scripts/g23_qnx_check.sh evidence/qnx_806/logs/g23s_qnx_secpol.serial.clean.log secpol secure
# Expected: PASS CHK-DENY (6/6 + 4,218/4,218 EPERM) & CHECK secpol ALL PASS
bash tools/adversary/reproduce.sh        # not the 30-second path (about 4 min), needs cargo, OpenSSL 3, python3, cc; seeded run twice, 14/14 planted bugs caught against the intact model, 12/14 when the same bug is in C, Rust and the model, ECDSA-layer injection, independent judge; ends REPRODUCE OK
bash b4m4_sim/reproduce.sh twoav         # Two-AV handshake rerun (~2 min; 270,000 runs)
V2V_2AV_MEET=2 bash b4m4_sim/reproduce.sh twoav   # same, radio limited to 30 m (the 5.4 m vs 9-11 m in row 5 of the Measured Results table)
bash b4m4_sim/reproduce.sh headline      # Reproduces all 8,910 published settings (~7 min)
python3 -I j24c/scripts/j24c_gt_analyzer.py selftest   # CHECK GT ALL PASS total_episodes=210
```

---

## 5. How AI Built and Verified It (No AI in the Runtime Decision Path)

Safety-critical automotive software demands a strict line between **where AI accelerates engineering** and **where execution must stay deterministic**:

* **AI-built memory-safe parity core:** AI coding agents ported the trust core to `no_std` Rust and authored 5 on-target differential harnesses comparing Rust against C on QNX 8.0.6 (**0 differences in 320,000 case comparisons**: the stage-1 harness checks `100,000` cases 3 ways (CRC, frame check, agreement) and 4 more harnesses run `5,000` each; this includes `117,431` gateway messages across `5,000` gateway operations).
* **Multi-round memoryless AI red-teaming:** Multiple rounds of context-free AI reviewers independently attacked the protocol, raw QNX serial logs, and CSVs from tail to head. What we fixed is covered by `make -C qnx_target test` (including quota limits, expired-slot reuse and summary truncation); what is still open is listed in `KNOWN_LIMITATIONS.md`.
* **Attack-corpus replay (host only; optional reservation-entry module of `SPEC-2`, our own project rule set and not a standard (it checks the sender, round window, replay cache and certificate of a received reservation message); off in default/QNX builds, the QNX boots build the separate `G10` reservation module of `/dev/v2v_ttl` instead):** C and Rust replayed `551` external-model and `30,000` independent-attacker scenarios (`9.66M` msgs), `14,334` P-256 fault checks, and `1.12M` own seeded regression scenarios: `0` violations under the harness's own invariants (the two hand-built `F2` repros do trip `INV_REPLAY`), `0` C/Rust differences (**1 defect fixed, 1 open limitation (F2)**: [`tools/adversary/findings/README.md`](tools/adversary/findings/README.md)). An independent judge written from the rule text agreed on all `551` external scenarios after 4 clarified points (`95` of `551` disagreed at first; on those 4 points agreement is not independent, see [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md)); a deliberately altered one did not. Evidence, not proof (same model family); details and open limitation F2 stay in [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md) and [`tools/adversary/AUDIT_REPORT.md`](tools/adversary/AUDIT_REPORT.md).
* **Deliberately 0% AI at runtime:** No LLM or neural model touches the give-way decision or QNX gate. Every verdict comes from deterministic C and Rust code (the same input gives the same output in the replays described here); on QNX the Rust and C cores gave identical outputs in `320,000` case comparisons (`120,000` distinct cases; matching output shows C/Rust parity, not correctness; QEMU timings still vary from boot to boot).
* **Media disclosure:** The demo video's opening street footage is an AI-generated illustration and its music is AI-generated; the narration is local Kokoro TTS; scene geometry in the simulator was scaled from one video frame with Meta SAM ViT-B. None of it runs in the decision path.

---

## 6. Scope, Limits & Full Engineering Record

**Brake repeat detail** (2026-12-09 repeat; QEMU TCG, no `secpol`, `gate` and `act` run directly):

| Item | Value |
|---|---|
| Kills braked, by class | **146 of 250 planned**: `130` made after the vehicle crossed the entry line, `16` before it crossed (`8` stopped short of the line, `8` crossed it while braking) |
| Multiples (baseline: permit-expiry path, death watch off) | **≥32×** faster than the fastest `390 ms` permit expiry, **~100×** at the median (`4.5 ms` vs `448 ms` to brake start; to the safe state the median is `302 ms` with the death watch on vs `542 ms` off, `1.8×`), **~75×** on the kernel-pulse path, median `6 ms` |
| Earlier boots | The earlier 5-kill boots peaked at `6–12 ms` per boot (the video's gate-kill scene from about 1:01 shows one of them, `AS1`: `10 ms` vs `477 ms`); the repeat's per-boot maxima over about 25 kills are `9–12 ms`. |
| Sub-runs | `96/96` on public commit `1929e06` (median `5 ms`, worst `11 ms`) and `50/50` with two measurement fixes (median `4 ms`, worst `12 ms`) |
| Planned kills not counted | The other `104` planned kills (`88` past the 8 s window, `16` after the car had left) made the harness print `FAIL` (the unmodified schedule moved the kill past the 8 s window; the repeat counts only kills made inside it) |
| All trials | All `500` trials (`285` braked, `32` killed after the vehicle had left, `7` left before the permit expired, `176` never killed; `250` trials per arm, and `139` of the `285` braked are in the death-watch-off arm, which also shows `0`) show `0` entries without a permit (`entries_without_permit` counts a vehicle that enters the segment without a valid permit at the last point where it could still stop before the line; the `8` kills made after that point are counted separately: those vehicles braked and crossed the line while braking) |
| Kill schedule | The kill moments are a fixed schedule within each set (`24` distinct kill moments, repeated across the six boots) ([`BRAKE_REPEAT_20261209.md`](evidence/qnx_806/brake_repeat_20261209/BRAKE_REPEAT_20261209.md)) |

**2026-12-13 Round 8 (`secpol` randomized rate & coverage), Kernel Trace (`rc_t2`), and Two-VM Network (`rc_n`)** (QEMU TCG, relative timings, not field rates or certification):

| Suite / Row | Type | Verdict | n (viol / excl) | Brake med / p95 / max (ms) | Safe med / max (ms) | Bound / Guard / Evidence |
|---|---|---|---|---|---|---|
| `r8_kill` (`secpol`) | RATE | **PASS** | 480 (0 / 0) | 5.0 / 10 / 12 | 303.0 / 317 | 1-sided 95% UB **0.62%** (before `n=105`: 2.81%; inside `n=375`: 0.80%; boot-level `0/6`: 39.3%); `chi2(9)=12.3` ([`r8_main_verify.log`](evidence/qnx_806/round8_20261213/r8_main_verify.log), [`r8_main_latencies.tsv`](evidence/qnx_806/round8_20261213/r8_main_latencies.tsv)) |
| `r8_load_kill` (`secpol`, F9 load) | RATE | **PASS** | 480 (0 / 0) | 6.0 / 10 / 12 | 301.0 / 311 | 1-sided 95% UB **0.62%** (before `n=110`: 2.69%; inside `n=370`: 0.81%; boot-level `0/6`: 39.3%); `chi2(9)=10.8` |
| `r8_flap` (`secpol`, kill→restart→kill2) | RATE | **PASS** | 240 (0 / 0) | 6.0 / 11 / 22 | 303.0 / 313 | 1-sided 95% UB **1.24%** (before `n=86`: 3.42%; inside `n=154`: 1.93%); `chi2(9)=14.9`; 100% resumed & braked on kill 2 |
| `r8_flap_retreat` (`secpol`) | COVERAGE | **PASS** | 72 (0 / 0) | 5.0 / 11 / 11 | 302.0 / 309 | 12/12 retreat conditions × 6/6 repeats passed (counts only; no probability bound) |
| `r8_race` (`secpol`, phase-locked) | COVERAGE | **PASS** | 144 (137 locked; 0 / 0) | 9.0 / 11 / 13 | 301.0 / 313 | 24/24 offsets passed; `coiddeath=108, esrch=29`; **EBADF window hit & handled 3/3 (`SHOWN HIT`)** |
| `r8_hang` (`secpol`, alive silent gate) | RATE | **INCONCLUSIVE** | 240 (0 / 0) | 462.5 / 503 / 525 | 532.5 / 601 | **0/240 violations**; kept `INCONCLUSIVE` because pre-registered phase guard tripped (`chi2(9)=36.6 > 27.88`) |
| `gate_kill_traced` (`rc_t2`, `nopol`) | TRACE | **PASS** | 54 / 54 agree | kernel 6.87 / — / 12.72 | — | `abs(delta) max = 0.87 ms` vs harness; **79%** median share is actuation `10 ms` poll wait ([`rc_t2_decode.log`](evidence/qnx_806/round8_20261213/rc_t2_decode.log)) |
| Two-VM `net_echo` & `net_peer_stale` (`rc_n`) | COVERAGE | **PASS** | 4×500 & 72/72 | est 496 / — / 516 | — | 0 packet loss across 2,000 echo frames; 876 injected dup/reordered frames refused ([`rc_n_verify.log`](evidence/qnx_806/round8_20261213/rc_n_verify.log)) |

* **EBADF death-watch history & statistical scope:** Earlier unpatched builds on the same death-watch path missed the death watch in 6 trials across three separate fixed-schedule runs—one logged with root cause `EBADF` rather than `ESRCH` (closing `coid` without declaring gate death)—and still braked via the 500 ms lease expiry (`389–470 ms`). After adding a `ConnectServerInfo` confirmation check (`J24R` in `j24c/qnx_target/src/v2v_j23b.c`), the `r8_race` sweep hit the `EBADF` window 3 times and handled all 3. All Round 8 RATE upper bounds apply strictly to the declared uniform-time QEMU TCG test profile (6 boots on one host, distinct guest RNG seeds, replayable by `(seed, row, k)`); power of `n=480` against the earlier `0.19%` unpatched grid frequency (`2/1050`) is ~`60%`, so clean Round 8 runs verify the handling mechanism rather than proving zero field miss rate. Fixed-grid rows (including 2026-12-09 `146/146` and `/dev/v2v_ttl` `108/108`) are coverage counts only and never print probability bounds. The Round 8 runner applies the same F1/F2 harness patches as `evidence/qnx_806/brake_repeat_20261209/fixes.patch` (F1 is unused by `r8_*` rows; F2 stamps `ESRCH` at send-return time).

* **Separate QNX boots:** The QNX numbers come from separate recorded QNX 8.0.6 boots (`procnto` hash `44f563a0`, `rustc 1.85.1-dev`; the serial logs print `uname` `8.0.0` in every boot and one inherited banner string, so the SDK identity rests on the `procnto` hash and the compiler, see `KNOWN_LIMITATIONS.md` line 5). Fault-isolation boots (`AS1`, `J24B`, the 2026-12-09 `nopol` brake repeat, and the 2026-12-13 Round 8 `secpol` main/trace boots) exercise `gate` and `act` directly without `/dev/v2v_ttl`; `/dev/v2v_ttl` is exercised in `G23S`, `J24C`, `M5`, and the `secpol` confirmation rows `dev_gate_kill` (`108/108`) and `dev_resv_kill` (`108/108`) ([`rc_y_coverage_verify.log`](evidence/qnx_806/round8_20261213/rc_y_coverage_verify.log); negative control `gate_kill_nottl` `108/108` in [`rc_x_coverage_verify.log`](evidence/qnx_806/round8_20261213/rc_x_coverage_verify.log); both files end `BRAKE-VERIFY FAIL` on other rows, see `KNOWN_LIMITATIONS.md`). On QNX the three car processes are forked from one client (frames, certificates and the member list come from its memory, and only the device verifies frame signatures) and clocks are not shared between cars; see `KNOWN_LIMITATIONS.md`.
* **Measured misses & controls:** The 2026-12-09 repeat (6 boots: 4 on public commit `1929e06`, 2 with two measurement fixes; no security policy; 146 gate kills of 250 planned (`130` with the vehicle already past the entry line, `16` before it crossed it: `8` stopped short of the line, `8` crossed it while braking), fixed kill schedule within each set: [`BRAKE_REPEAT_20261209.md`](evidence/qnx_806/brake_repeat_20261209/BRAKE_REPEAT_20261209.md)) measured onset-to-brake median `4.5 ms`, p95 `9 ms`, max `12 ms` in that run (not a worst-case bound): median `6 ms` (max `12 ms`) when the kernel disconnect pulse is the trigger (`114` kills) and median `2 ms` (worst `4 ms`) when the next poll already fails (`32` kills); `full_boot1` and `full_boot4` each had one stalled actuation-loop interval (`145 ms`, `98 ms`, cause not established). The actuation process checks for the gate's death once per `10 ms` control period, so a tail of up to one period plus processing is expected when the loop runs on time (`12 ms` observed; not an upper bound, the stalled intervals above were `145 ms` and `98 ms`); the check's own limit is `100 ms`. Earlier 5-kill boots measured gate-death detection `5–10 ms` (onset-to-brake per-boot maxima `6–10 ms`) in the four control-matrix boots (`A1`, `A2`, `AS1`, `AS2`), and onset-to-brake maxima of `12 ms` in `EV3H` and `10 ms` in `EV3I`. Across a separate 4-boot `secpol` actuation-loop set (`EV3H`, `AS1`, `AS2`, `EV3I`), 3 passed (`44–48 ms` vs `50 ms` limit) and `EV3I` missed at `97 ms` (`1` of `135` trials) while host load peaked at `4.58`. Under `secpol`, all `4,224` refusals are `EPERM`: the `6/6` root refusals are the policy's own effect, and the no-policy control shows that file permissions alone also refuse the post-drop opens (`3,844/3,844`, `EACCES`). Boot codes: `A1`, `A2`, `AS1`, `AS2`, `EV3H`, `EV3I` are the six 2026-11-25 QNX boots (5 gate kills each).
* **Simulation caveats:** Two-AV results ([`RESULTS.md`](evidence/twoav_20261208/RESULTS.md)) are a `2026-12-08` rerun of a pre-registered stratum ([pre-registration](docs/prereg/B4M4_PREREG_20261118.md), locked `2026-11-18`) using the J22B handshake model; at `100 cm` clearance, time gains narrow to `0.1–2.0 s` (`30 m` radio) and `3.5–12.7 s` (unlimited range).
* **Full record:** [**TECHNICAL_APPENDIX.md**](docs/TECHNICAL_APPENDIX.md) · [**KNOWN_LIMITATIONS.md**](KNOWN_LIMITATIONS.md) · [**REDACTIONS.md**](docs/REDACTIONS.md)

<details>
<summary><strong>Judging Criteria Matrix, Detailed Scope &amp; License Notes (click to expand)</strong></summary>

| QNX 8.0.6 Fault Braking | QNX 8.0.6 `secpol` | QNX 8.0.6 `TimerDelegate` |
|---|---|---|
| **QNX 8.0.6, QEMU TCG (`secpol` Round 8 + 2026-12-09 repeat; timings are relative).** Randomized `secpol` suite (6 boots, distinct guest RNG seeds): **480/480 idle** (median `5 ms`, max `12 ms`) & **480/480 under CPU load** (median `6 ms`, max `12 ms`; 1-sided 95% UB `0.62%` on declared profile), EBADF race **3/3 handled**; plus kernel trace **54/54 agree** (`abs(delta) ≤ 0.87 ms`, `nopol`, 3 boots) and two-VM **72/72** (4 VM pairs). Earlier 2026-12-09 `nopol` fixed-schedule repeat: **146 of 146 gate kills braked** (of 250 planned; `24` distinct kill moments): **median 4.5 ms to brake start, max 12 ms in that run (not a worst-case bound)** | **0 / 4,224** unauthorized opens allowed under `secpol` (6/6 root refused; no-policy control: root allowed 6/6; the other 4,218 opens are refused by file permissions too, 3,844/3,844 in the no-policy control) | **~50/s** permit sweeps through CPU offlining, vs **0.3/s** when the timer's CPU drops without delegation (3/3 boots) |

| Judging Criterion | Evidence (QEMU / simulation labelled) |
|---|---|
| **Technological Implementation** | Road entry is a time-bounded kernel permit that expires on its own (custom `/dev/v2v_ttl` resource manager, exercised in `G23S`, `J24C`, `M5`, and `secpol` confirmation `dev_gate_kill` 108/108 & `dev_resv_kill` 108/108: [`rc_y_coverage_verify.log`](evidence/qnx_806/round8_20261213/rc_y_coverage_verify.log)). **2026-12-13 Round 8 (`secpol`, 6 boots, 1,656 randomized & targeted trials, 0 violations):** `r8_kill` **480/480** (median `5 ms`, max `12 ms`, 95% UB `0.62%` on declared profile), `r8_load_kill` **480/480** (`6 / 12 ms`, 95% UB `0.62%`), `r8_flap` **240/240** (`6 / 22 ms`, 95% UB `1.24%`), `r8_race` **144 planned / 137 phase-locked, 0 viol** (EBADF window hit & handled **3/3** via `ConnectServerInfo`), `r8_hang` `0/240` violations (**INCONCLUSIVE** on phase guard), plus **54/54** kernel-trace agreement (`abs(delta) ≤ 0.87 ms`, `nopol`) and **two-VM** `net_peer_stale` **72/72**. Earlier 2026-12-09 `nopol` repeat: **146/146** gate kills braked (146 of 250 planned), median **4.5 ms** to brake start. With `secpol` loaded, root outside the policy was refused 6/6 (no-policy control: root allowed 6/6). Also `SCHED_FIFO 66/65`, `_PULSE_CODE_COIDDEATH`, `slm` supervision, `TimerDelegate` CPU offlining ([QNX Evidence Table](docs/QNX_EVIDENCE_TABLE.md)) |
| **Design** | Three-layer fail-closed architecture + 30-second browser walkthrough + host re-checks you can run yourself (`make`, `cargo`, `scripts/host_checks.sh` 11/11 PASS) |
| **Potential Impact** | Vehicles that move only on a permit: when the supervisor (`gate`) is killed they brake at a median `5 ms` idle / `6 ms` loaded under `secpol` (max `12 ms` across 480 randomized kills each; earlier `nopol` 146-kill repeat: median `4.5 ms`, max `12 ms` in that run, not a worst-case bound; to the safe state `301–303 ms` in Round 8; same-build comparison: `302 ms` death watch on vs `545 ms` off under `secpol` (`rc_x`), `302 ms` vs `542 ms` in 2026-12-09 `nopol`), limited to the measured scope (QEMU TCG, relative timings). First target: one operator running every vehicle (warehouse carts, campus shuttles), proposed and not tried with any operator yet; the messages are `138 B` / `106 B`, brand-agnostic and our own, on the cooperation path SAE J3216 / J3186 opened |
| **Innovation & AI Creativity** | **Expiring leases are not new; our addition is switched-off control runs beside the braking, security-policy and TimerDelegate claims, plus kernel-trace attribution (`54/54` agree, `abs(delta) ≤ 0.87 ms`) showing `79%` of death-to-brake time is the `10 ms` actuation poll wait** (no-policy control: root allowed `6/6`; `0.3/s` without delegation; `gate_kill_nottl` `108/108` negative control). AI agents built the Rust parity port (`0` differences in `320,000` on-target case comparisons) and audited raw logs, while runtime decisions come from deterministic C and Rust code, with no AI in the loop |

> **License:** MIT (see [`LICENSE`](LICENSE)); files produced by QNX tools (serial logs, `ifs.build`, `slm` configurations, `secpol` base policy text) are evidence only and remain subject to the QNX licence terms.  
> **Stack:** QNX Neutrino RTOS 8.0.6 (`aarch64le` QEMU TCG, `qcc`, `mkqnximage`, `secpolcompile`, `slm`, `TimerDelegate`), C + `no_std` Rust `staticlib` (`rustc 1.85.1-dev`).  
> **Scope detail:** Low-speed simulation prototype (`<= 0.3 m/s` conflict zone, up to 3 vehicles), not certified. QEMU timings are relative, not hardware real-time bounds: the evidence is the comparison with a control arm in the same repeat (median `4.5 ms` to brake start against a `448 ms` median permit expiry with the death watch off, which is our own lease timer; transfer to hardware is untested; CSVs included). The demo video's gate-kill scene shows an earlier boot (`AS1`, `10 ms`), not the 2026-12-09 repeat or 2026-12-13 Round 8 suite (see the note below). Built in the submission period; work started Nov 3, 2026. Public history begins 2026-11-26 as a redacted export of a private repository started 2026-11-03.

</details>

> *Demo video note:* Line numbers shown in the demo video (`README.md:3–136`) point to commit [`fd47ccd`](https://github.com/jiarong0423/ephemeral-v2v-qnx/blob/fd47ccd/README.md). Footnotes that name a section instead of a line number refer to the current `README.md`. The video's gate-kill scene (from about 1:01) shows the 2026-11-25 boot `AS1` (maximum of 5 kills: `10 ms`, against `477 ms` with the death watch off); the 2026-12-13 Round 8 `secpol` figures (with kernel trace `rc_t2` and two-VM `rc_n`) appear in the closing summary and end card; the recorded QNX footage in the video predates those runs. The source tree of the 2026-11-25 boots (including `AS1`) was not kept; only their logs are published. The `G23S` boot shown in the video is a separate recording (`4,093/4,093` post-drop refusals, not the `4,218` quoted above): [`RECORDED_BOOT_20261126.md`](evidence/qnx_806/RECORDED_BOOT_20261126.md).
