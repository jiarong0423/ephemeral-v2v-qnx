# QNX-Ephemeral-V2V: Deterministic Narrow-Lane Give-Way Logic on QNX 8.0.6

**Two cars meet in a lane only one can use. Each computes the same give-way plan from the same frames (or all hold), and QNX refuses road entry without a short, unexpired permit.**

**[▶ Demo video](https://youtu.be/sArngh9tWm4)** · **[▶ Live walkthrough](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html)** (simulation, in your browser) · [Claims and log lines](docs/CLAIMS_INDEX.md) · [QNX evidence table](docs/QNX_EVIDENCE_TABLE.md) · [Known limitations](KNOWN_LIMITATIONS.md)

> Crawl-speed simulation prototype (`<= 0.3 m/s`, up to 3 vehicles) on QNX 8.0.6 in QEMU. Not certified; QEMU timings are relative, not hardware real-time bounds.

**Category:** Automotive & Mobility · **Bonus Track:** Best Use of QNX-Specific Technologies  
**Target & Toolchain:** QNX Neutrino RTOS 8.0.6 (`aarch64le` QEMU TCG) · QNX SDP 8.0.6 (`qcc`, `mkqnximage`, `secpolcompile`), C & Rust (`staticlib`)  
**Built during:** the QNX Global Hackathon Submission Period (Nov 2 – Dec 15, 2026); work started Nov 3, 2026  

| Judging criterion | Where it is answered |
|---|---|
| Technological Implementation | [Commitment boundary](#2-three-layer-architecture): resource manager `/dev/v2v_ttl`, `secpol`, `SCHED_FIFO 66/65`, `_PULSE_CODE_COIDDEATH`, `slm`; [QNX evidence table](docs/QNX_EVIDENCE_TABLE.md); [measured results](#3-headline-results) |
| Design | [30-second judge path](#4-quick-verification-30-second-judge-path): browser walkthroughs with no install; [three-layer architecture](#2-three-layer-architecture) |
| Potential Impact | [The problem](#1-the-problem): narrow streets and fire-response interference; where it could start; why QNX |
| Innovation & AI Creativity | A road-entry permit that expires, decided by deterministic C and Rust; [how AI agents built and audited it](#5-role-of-ai-scope--honest-disclosures) |

**Why 8.0.6:** built and run on QNX SDP 8.0.6 (each probe image build checks the 8.0.6 `procnto` hash `44f563a0` and `LDQNX` boot line), with the Rust trust core compiled by QNX's Rust package (`rustc 1.85.1-dev`) and linked as a `staticlib` (`evidence/qnx_806/cpu_offline_20261201/compile_806.log:4`; M5 logs: `evidence/qnx_806/cpu_offline_20261201/`). **In our runs, timer delegation kept the expiry sweep alive while CPUs went offline:** with QNX's documented `TimerDelegate` flow, sweeps held ~50/s through 8 CPU 1/0 offline/online cycles in 3 of 3 boots, versus 0.3/s when CPU 0 (the timer's CPU) went offline without delegation (QEMU TCG, 2 CPUs, `nopol`; full scope in [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md)). Numbers and log lines: [`docs/CLAIMS_INDEX.md`](docs/CLAIMS_INDEX.md).

> **Demo video line references:** Line numbers shown in the demo video (`README.md:3–136`) point to `README.md` at commit [`fd47ccd`](https://github.com/jiarong0423/ephemeral-v2v-qnx/blob/fd47ccd/README.md). Footnotes that name a section instead of a line number refer to the current `README.md`.

---

## 1. The Problem

When two automated vehicles meet head-on in a single-car street without a shared give-way rule or a fail-closed commitment gate, both stall until a human intervenes:

- **Urban geometry bottleneck:** **20.7%** of Taipei City's listed road length (`294,081 m` of `1,421,942 m`; `data.gov.tw 132587`, end of 2025) is under `6 m` wide, turning into one-lane squeezes once curbs are occupied.
- **Emergency response interference:** San Francisco's rehearing filing (`CPUC A.23-09-015`, through `2023-08-07`) cited **55 written reports** of driverless vehicles interfering with fire response.
- **Remote-assist opacity:** **0 of 7** autonomous-vehicle operators surveyed by a U.S. Senate oversight inquiry (`Sen. Edward J. Markey, "Remote Backseat Operators", 2026-03-31`) disclosed how often remote human operators intervene.

**Where it could start (proposed, not tried with any operator).** Like USB-C, a common rule spreads only when makers agree to give something up. The groundwork exists: SAE J3216 (2020) defines cooperative driving automation, including agreement seeking, and SAE J3186 (2023) specifies message sets for connected vehicles to coordinate manoeuvres. So we ask each maker to share little: no raw video, point clouds or brand, only short signed frames (138 B) and plan-hash votes (106 B), with short-lived certificates. A car that sends none is seen, but the plan cannot ask it to move. Until adoption is wide, the first setting we would target is a narrow shared way where one operator runs every vehicle, such as warehouse carts or campus shuttles. Such sites may already have central dispatch; we see this as a local fallback where its link does not reach or drops, which we have not tested. We have not surveyed or piloted such a site, and our prototype uses its own frames, not J3186 messages.

**Why this needs QNX.** A permit to enter a one-car road is only useful if it is withdrawn on time when something fails. On QNX 8.0.6, our resource manager `/dev/v2v_ttl` and gate hold that decision, `secpol` blocks the planner from signalling the gate even as root, `gate` and `act` run at `SCHED_FIFO 66/65`, and a channel-death pulse tells the actuator that the gate is gone. In our QEMU runs the actuator saw gate death within 5–10 ms (12 ms in a separate run); with that watch switched off, braking waited for permit expiry, 477 ms. Under load, p99 decision-to-actuation was 11.9–12.0 ms with the priority settings and 30.0–36.0 ms without. When the planner was killed, the gate revoked the permit, the car stopped, and `slm` started a new planner. These are relative QEMU TCG timings, not hardware real-time bounds.

---

## 2. Three-Layer Architecture

![Three-Layer Architecture and QNX Commitment Boundary](visualizer/architecture_layers.svg)

QNX-Ephemeral-V2V treats physical road entry like a microkernel capability with a bounded lease, without sharing raw video, point clouds, or vehicle brands:

1. **Shared Narrow-Segment Map:** Encodes passable width, passing bays, and uphill/downhill priority across three real-street scenes (`M1` `380 cm`, `M2` `305 cm`, `M3` `17.1%` slope).
2. **Ephemeral Handshake via `/dev/v2v_ttl`:** Our custom QNX 8.0.6 resource manager (`devctl`, `ionotify`, `ConnectClientInfo`, `ClockCycles`, `procmgr_ability`) enforces per-segment mutual exclusion and bounded leases over signed `138 B` frames and `106 B` plan-hash votes. On QNX the device checks the frames and relays only the votes; the radio link is simulated ([`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md)).
3. **QNX 8.0.6 Commitment Boundary:** `secpolcompile` confines `/dev/v2v_ttl` and blocks planner-to-gate signals even as root; `gate` and `act` run at `SCHED_FIFO 66/65` with `_PULSE_CODE_COIDDEATH` disconnect detection and `slm` supervision.

---

## 3. Headline Results

| Metric | Measured Result | Scope |
|---|---|---|
| **Take-over requests** | **32.05% → 0.061%** (`−31.99 pp`) | `50 cm` clearance, `198,000` runs/arm vs. waiting baseline (`45 s`) |
| **Policy isolation (`secpol`)** | **6/6 root** + **4,218/4,218 post-drop** `EPERM` (`0` allowed) | Unauthorized `/dev/v2v_ttl` opens on QNX 8.0.6 |
| **Fault disconnect & braking** | **5–10 ms** detection, **6–10 ms** brake (`~3 mm` vs. `477 ms` expiry) | `_PULSE_CODE_COIDDEATH`, 4 control-matrix boots (`0.3 m/s`) |
| **Priority isolation (`SCHED_FIFO 66/65`)** | **`p99` 30.0–36.0 → 11.9–12.0 ms** under load | Decision-to-actuation `p99`, 4 boots (`2 nopol + 2 secpol`) |
| **Mode switchover & C/Rust parity** | **`p99` 12 ms** (`420` eps) · **0 differences** across 5 harnesses | `HANDSHAKE → MAP` / `MAP → RETREAT`; Rust `staticlib` (`nopol`) |

> *Full provenance, log line mappings, per-scene breakdown (`M1`/`M2`/`M3`), clearance sweep (`50/70/100 cm`), and baseline controls:*  
> **[`docs/CLAIMS_INDEX.md`](docs/CLAIMS_INDEX.md)** · **[`docs/QNX_EVIDENCE_TABLE.md`](docs/QNX_EVIDENCE_TABLE.md)** · **[`docs/TECHNICAL_APPENDIX.md`](docs/TECHNICAL_APPENDIX.md)**

![Quantified Simulation and QNX 8.0.6 Results](visualizer/results_summary.svg)

---

## 4. Quick Verification (30-Second Judge Path)

1. **Zero-install interactive walkthrough (browser):** Open [Before & After](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html), [Interactive Handshake Demo](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/handshake_demo.html), or [GIF Portal](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/portal.html) directly in your browser.
2. **Host verification & recorded QNX 8.0.6 log check (no QNX licence needed):**

   ```bash
   make -C qnx_target test                  # ALL PASS (0 failed) & SECMEM ALL PASS (0 failed)
   cd rust_port && cargo test               # 16 passed; 0 failed
   node visualizer/legal_gap_report.mjs     # RESULT: PASS (>= 50 cm moving-vehicle clearance)
   bash scripts/g23_qnx_check.sh evidence/qnx_806/logs/g23s_qnx_secpol.serial.clean.log secpol secure
   # Expected: PASS CHK-DENY (6/6 + 4,218/4,218 EPERM) & CHECK secpol ALL PASS
   ```

3. **Python 3.10+ & full QNX 8.0.6 build/boot recipe:** Run `python3 -I j24c/scripts/j24c_gt_analyzer.py selftest` (`CHECK GT ALL PASS total_episodes=210`). Full `qcc` / `secpolcompile` / `mkqnximage` / QEMU boot steps are in [`docs/TECHNICAL_APPENDIX.md`](docs/TECHNICAL_APPENDIX.md#5-build-and-boot-on-qnx-806-qemu-aarch64le).

---

## 5. Role of AI, Scope & Honest Disclosures

- **Role of AI:** The runtime commitment gate is **100% deterministic C & Rust**—never an LLM—so every verdict replays bit-identically. AI coding agents built the Rust trust-core parity port and differential harnesses, and multi-round memoryless AI reviewers audited raw logs from tail to head (a first round of five independent reviewers, plus a second round adding quota, expired-slot reuse, and summary-truncation checks).
- **Prototype scope & timing:** Crawl-speed simulation prototype (`<= 0.3 m/s`, up to 3 vehicles), not certified for road hardware or safety-critical deployment; all QNX 8.0.6 timings of our program are QEMU TCG relative timings, not hardware real-time bounds.
- **Key qualifiers & measured misses:**
  - `32.05% → 0.061%` compares our give-way rule (`A01`) against a baseline car that never yields on its own (`45 s` timeout; `594,000` = three arms × `198,000` runs at `50 cm`). Against a first car that always or randomly yields, take-overs are `0.00%` with or without our rule.
  - Under `secpol`, the `6/6` root refusals are the policy's own effect; `4,218/4,218` post-drop opens would also be refused by file permissions alone (`EACCES`: `G23` `3,844/3,844`).
  - `5–10 ms` gate-death detection is across the four control-matrix boots (`A1`, `A2`, `AS1`, `AS2`; `12 ms` in the separate `EV3H` run). Across a separate set of four `secpol` actuation-loop runs (`EV3H`, `AS1`, `AS2`, `EV3I`), three passed (`44–48 ms` vs `50 ms` limit) and `EV3I` missed at `97 ms` (`1` of `135` trials over the limit) while host load peaked at `4.58`.
- **Full engineering record:** [`docs/TECHNICAL_APPENDIX.md`](docs/TECHNICAL_APPENDIX.md) · [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md) · [`docs/REDACTIONS.md`](docs/REDACTIONS.md).
