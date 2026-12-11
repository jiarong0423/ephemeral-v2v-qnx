# QNX-Ephemeral-V2V: Fail-Closed Narrow-Lane Give-Way on QNX 8.0.6

**Two driverless cars meet in a one-lane street. They compute the same give-way plan over 138 B frames and 106 B votes—and our QNX 8.0.6 commitment gate refuses road entry without a live, unexpired permit.**

| QNX 8.0.6 Fault Braking | Two-AV Handshake (Sim) | QNX 8.0.6 `TimerDelegate` + `secpol` |
|---|---|---|
| **146 of 146 gate kills braked** (of 250 planned, `130` with the vehicle already past the entry line and `16` before it crossed it (`8` stopped short of the line, `8` crossed it while braking); **median 4.5 ms, worst observed 12 ms**; six earlier 5-kill boots: per-boot max `6–12 ms`, the video's `AS1` scene shows `10 ms`; **≥32×** faster than the fastest `390 ms` permit expiry; `~1.4 mm` median (`3.6 mm` worst; computed as `0.3 m/s` × time) travelled before the brake starts vs `~13 cm` on the permit-expiry path with the death watch off; to the safe state `~9 cm` vs `~16 cm`) | **38.6% → 0%** take-overs when neither car would give way (any yielding habit also reaches 0%) · **40–52% less reversing** than cars that give way without talking (`5.4 m` vs `9–11 m`, 30 m radio) | **~50/s** permit sweeps through CPU offlining, vs **0.3/s** when the timer's CPU drops without delegation (3/3 boots); **0 / 4,224** unauthorized opens allowed under `secpol` (6/6 root refused; no-policy control: root allowed 6/6) |

**[▶ 2.5-Min Demo Video](https://youtu.be/4mmoNgTegEo)** · **[▶ Zero-Install Browser Walkthrough](https://jiarong0423.github.io/ephemeral-v2v-qnx/visualizer/before_after.html)** · **[Claims & Log Lines](docs/CLAIMS_INDEX.md)** · **[QNX 8.0.6 Evidence](docs/QNX_EVIDENCE_TABLE.md)**

> **Category:** Automotive & Mobility · **Also entering:** Best use of QNX-specific Technologies prize  
> **License:** MIT (see [`LICENSE`](LICENSE)); files produced by QNX tools (serial logs, `ifs.build`, `slm` configurations, `secpol` base policy text) are evidence only and remain subject to the QNX licence terms  
> **Stack:** QNX Neutrino RTOS 8.0.6 (`aarch64le` QEMU TCG, `qcc`, `mkqnximage`, `secpolcompile`, `slm`, `TimerDelegate`), C + `no_std` Rust `staticlib` (`rustc 1.85.1-dev`)  
> **Scope:** Low-speed simulation prototype (`<= 0.3 m/s` conflict zone, up to 3 vehicles), not certified; QEMU timings are relative, not hardware real-time bounds ([limits](KNOWN_LIMITATIONS.md)). Built in the submission period; work started Nov 3, 2026. Public history begins 2026-11-26 as a redacted export of a private repository started 2026-11-03.

| Judging Criterion | Direct Proof |
|---|---|
| **Technological Implementation** | Road entry is a time-bounded kernel permit that expires on its own (custom `/dev/v2v_ttl` resource manager): **146/146** gate kills braked (146 of 250 planned), median **4.5 ms**, in QEMU; with `secpol` loaded, root outside the policy was refused 6/6 (no-policy control: root allowed 6/6). Also `SCHED_FIFO 66/65`, `_PULSE_CODE_COIDDEATH`, `slm` supervision, `TimerDelegate` CPU offlining ([QNX Evidence Table](docs/QNX_EVIDENCE_TABLE.md)) |
| **Design** | Three-layer fail-closed architecture + 30-second browser walkthrough + host re-checks you can run yourself (`make`, `cargo`, `reproduce.sh`) |
| **Potential Impact** | Targets urban single-lane squeezes (`20.7%` of Taipei roads `< 6 m`) with `138 B` / `106 B` brand-agnostic messages of our own, on the cooperation path SAE J3216 / J3186 opened |
| **Innovation & AI Creativity** | Road entry as a time-bounded microkernel capability; AI agents built the Rust parity port (`0` differences in `320,000` on-target case comparisons) and audited raw logs, while runtime decisions stay `100%` deterministic C & Rust |

---

## 1. The Problem & Why It Needs QNX 8.0.6

When two automated vehicles meet head-on in a single-car street, someone has to give way. A car that never gives way can end in a human take-over; in our simulation, cars that give way without agreeing first reverse farther and get through later; and without a fail-closed commitment gate, a planner crash or stale message can leave a car moving on an expired decision.

* **Real-world scale:** **20.7%** of Taipei City's listed road length (`294,081 m` of `1,421,942 m`; `data.gov.tw 132587`, end of 2025) is under `6 m` wide—instant one-lane bottlenecks once curbs are parked.
* **Operational risk:** San Francisco's rehearing filing (`CPUC A.23-09-015`, through `2023-08-07`) cited **55 written reports** of driverless vehicles interfering with fire response.
* **Remote-assist blind spot:** **0 of 7** AV operators surveyed by a U.S. Senate oversight inquiry (`Sen. Edward J. Markey, "Remote Backseat Operators", 2026-03-31`) disclosed how often remote humans intervene—underscoring why local, deterministic give-way matters.

**Why QNX 8.0.6 is the right foundation:** A road-entry permit is only trustworthy if the OS revokes it the moment something fails. On QNX 8.0.6, our custom resource manager (`/dev/v2v_ttl`), security policy (`secpol`), real-time scheduling (`SCHED_FIFO 66/65`), kernel disconnect pulses (`_PULSE_CODE_COIDDEATH`), `slm` supervision, and QNX 8.0.6 `TimerDelegate` work together so that:
* With the `secpol` policy loaded, processes outside it cannot open `/dev/v2v_ttl`, even as `root` (**0 / 4,224** opens allowed; the no-policy control let root in 6/6, while the `4,218` post-drop opens are refused by file permissions even without a policy, so `6/6` is the policy's own effect), and the planner cannot signal the gate.
* Killing the gate braked **146 of 146** kills (**146 of 250 planned**: `130` made after the vehicle crossed the entry line, `16` before it crossed (`8` stopped short of the line, `8` crossed it while braking); median **4.5 ms**, worst observed **12 ms**, **≥32×** faster than the fastest `390 ms` permit expiry, **~100×** at the median (brake start; to the safe state the median is `302` vs `542 ms`, `1.8×`), **~75×** on the kernel-pulse path, median `6 ms`). The earlier 5-kill boots peaked at `6–12 ms` per boot (the video's gate-kill scene from about 1:01 shows one of them, `AS1`: `10 ms` vs `477 ms`); the repeat's per-boot maxima over about 25 kills are `9–12 ms`. `96/96` on public commit `1929e06` (median `5 ms`, worst `11 ms`) and `50/50` with two measurement fixes (median `4 ms`, worst `12 ms`). The other `104` planned kills (`88` past the 8 s window, `16` after the car had left) made the harness print `FAIL` (the unmodified schedule moved the kill past the 8 s window; the repeat counts only kills made inside it); all `500` trials (`285` braked, `32` killed after the vehicle had left, `7` left before the permit expired, `176` never killed) show `0` entries without a permit (`entries_without_permit` counts a vehicle that enters the segment without a valid permit at the last point where it could still stop before the line; the `8` kills made after that point are counted separately: those vehicles braked and crossed the line while braking); the kill moments are a fixed schedule within each set (`24` distinct kill moments, repeated across the six boots) ([`BRAKE_REPEAT_20261209.md`](evidence/qnx_806/brake_repeat_20261209/BRAKE_REPEAT_20261209.md)).
* Killing the planner causes the gate to revoke the permit, the car to stop, and `slm` to respawn a clean planner without rebooting the gate or actuator.
* Taking CPUs offline keeps the 20 ms expiry sweep running at **~50/s** via `TimerDelegate`, versus **0.3/s** when the timer's own CPU goes offline without delegation (`3/3` boots, QEMU 2-CPU `nopol`).

**Where it could start:** SAE J3216 (2020) and SAE J3186 (2023) already define cooperative driving and maneuver coordination. Our protocol asks each OEM to share almost nothing—only a **138 B** signed frame and a **106 B** plan-hash vote per round (plus a one-time `283 B` join; no video, point clouds, or brand identity). Until adoption is wide, the first target is a narrow shared way where one operator runs every vehicle (warehouse carts, campus shuttles), as a local fallback when the dispatch link drops. *(Proposed, not tried with any operator yet; the prototype uses its own frames, not J3186 messages.)*

---

## 2. Three-Layer Architecture on QNX 8.0.6

![Three-Layer Architecture and QNX Commitment Boundary](visualizer/architecture_layers.svg)

**QNX-Ephemeral-V2V** treats physical road entry like a microkernel capability with a bounded lease:

1. **Layer 1 — Shared Narrow-Segment Map:** Encodes passable width, passing bays, and uphill/downhill priority across three real-street models (`M1` `380 cm` measured, `M2` `305 cm` photo estimate, `M3` `17.1%` slope / `450 cm` unconfirmed).
2. **Layer 2 — Ephemeral Handshake via `/dev/v2v_ttl`:** Custom QNX 8.0.6 resource manager (`devctl`, `ionotify`, `ConnectClientInfo`, `ClockCycles`, `procmgr_ability`) enforcing per-segment mutual exclusion and bounded leases over signed `138 B` frames and `106 B` plan-hash votes. All admitted vehicles must match the exact plan hash—or the car holds (under radio loss some cars may hold while others move; see `KNOWN_LIMITATIONS.md`). *(On QNX, `/dev/v2v_ttl` verifies frames and relays votes; radio is simulated.)*
3. **Layer 3 — QNX 8.0.6 Commitment Boundary:** `secpolcompile` confines `/dev/v2v_ttl` and blocks planner-to-gate signals even as root; `gate` and `act` run at `SCHED_FIFO 66/65` with `_NTO_CHF_COID_DISCONNECT` / `_PULSE_CODE_COIDDEATH` fault braking, a custom `mkqnximage` IFS and `slm` supervision (`slog2`, `tracelogger`, `/sysram`).

**Memory-Safe Hybrid Core (C + `no_std` Rust `staticlib`):** C owns the QNX resource-manager shell (`resmgr_attach`, `dispatch_*`, `iofunc_*`), while `rust_port/` compiles the pure state-machine, CRC, gateway, and vote logic as a `no_std` Rust `staticlib` (`aarch64-unknown-nto-qnx800`, QNX Rust package `rustc 1.85.1-dev`, zero `unsafe` in `gateway.rs`/`votes.rs`/`silent.rs`). Linked on QNX 8.0.6, it produced **0 differences** against C in `320,000` case comparisons across 5 differential harnesses (`100,000` each for CRC, frame check and agreement; `5,000` each for state, gateway, votes and silent-member operations; `117,431` gateway messages).

---

## 3. Measured Results

| Capability | Measured Result | Verified Scope & Conditions |
|---|---|---|
| **1. Fault-to-brake isolation (`COIDDEATH`)** | **146 of 146 gate kills braked** (of 250 planned, `130` with the vehicle already past the entry line and `16` before it crossed it (`8` stopped short of the line, `8` crossed it while braking); **median 4.5 ms, worst observed 12 ms**, **≥32×** faster than the fastest `390 ms` permit expiry, **~100×** at the median over all kills (brake start; to the safe state `302` vs `542 ms`, `1.8×`), **~75×** on the kernel-pulse path alone (median `6 ms`, `114` kills; `2 ms` when the next poll already fails, `32` kills)); **`~1.4 mm` median, `3.6 mm` worst** (computed as `0.3 m/s` × onset-to-brake time) travelled before the brake starts vs **`~13 cm`** on the permit-expiry path (death watch off); to the safe state **`288–311 ms`** (`~9 cm`) vs `489–604 ms` (`~16 cm`; median time × `0.3 m/s`, an upper bound) | QNX 8.0.6 QEMU TCG, 2026-12-09 repeat: 6 boots, no security policy, `gate` and `act` processes directly (not `/dev/v2v_ttl`), `0.3 m/s` relative timings; earlier control-matrix boots (`A1`, `A2`, `AS1`, `AS2`, 5 kills each): per-boot maxima `6–10 ms` brake, `304–306 ms` safe state (`EV3H` `12 ms`, `EV3I` `10 ms`) |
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
V2V_2AV_MEET=2 bash b4m4_sim/reproduce.sh twoav   # same, radio limited to 30 m (the first-screen 5.4 m vs 9-11 m)
bash b4m4_sim/reproduce.sh headline      # Reproduces all 8,910 published settings (~7 min)
python3 -I j24c/scripts/j24c_gt_analyzer.py selftest   # CHECK GT ALL PASS total_episodes=210
```

---

## 5. How AI Built and Verified It (Zero AI in the Safety Gate)

Safety-critical automotive software demands a strict line between **where AI accelerates engineering** and **where execution must stay deterministic**:

* **AI-built memory-safe parity core:** AI coding agents ported the trust core to `no_std` Rust and authored 5 on-target differential harnesses comparing Rust against C on QNX 8.0.6 (**0 differences in 320,000 case comparisons**: the stage-1 harness checks `100,000` cases 3 ways (CRC, frame check, agreement) and 4 more harnesses run `5,000` each; this includes `117,431` gateway messages across `5,000` gateway operations).
* **Multi-round memoryless AI red-teaming:** Multiple rounds of context-free AI reviewers independently attacked the protocol, raw QNX serial logs, and CSVs from tail to head. What we fixed is covered by `make -C qnx_target test` (including quota limits, expired-slot reuse and summary truncation); what is still open is listed in `KNOWN_LIMITATIONS.md`.
* **Attack-corpus replay (host only; optional reservation-entry module of `SPEC-2`, our own project rule set and not a standard (it checks the sender, round window, replay cache and certificate of a received reservation message); off in default/QNX builds, the QNX boots build the separate `G10` reservation module of `/dev/v2v_ttl` instead):** C and Rust replayed `551` external-model and `30,000` independent-attacker scenarios (`9.66M` msgs), `14,334` P-256 fault checks, and `1.12M` own seeded regression scenarios: `0` violations under the harness's own invariants (the two hand-built `F2` repros do trip `INV_REPLAY`), `0` C/Rust differences (**1 defect fixed, 1 open limitation (F2)**: [`tools/adversary/findings/README.md`](tools/adversary/findings/README.md)). An independent judge written from the rule text agreed on all `551` external scenarios after 4 clarified points (`95` of `551` disagreed at first; on those 4 points agreement is not independent, see [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md)); a deliberately altered one did not. Evidence, not proof (same model family); details and open limitation F2 stay in [`KNOWN_LIMITATIONS.md`](KNOWN_LIMITATIONS.md) and [`tools/adversary/AUDIT_REPORT.md`](tools/adversary/AUDIT_REPORT.md).
* **Deliberately 0% AI at runtime:** No LLM or neural model touches the give-way decision or QNX gate. Every verdict is **100% deterministic C & Rust**; on QNX the Rust and C cores gave identical outputs on `320,000` compared cases (QEMU timings still vary from boot to boot).
* **Media disclosure:** The demo video's opening street footage is an AI-generated illustration and its music is AI-generated; the narration is local Kokoro TTS; scene geometry in the simulator was scaled from one video frame with Meta SAM ViT-B. None of it runs in the decision path.

---

## 6. Scope, Limits & Full Engineering Record

* **Separate QNX boots:** The QNX numbers come from separate recorded QNX 8.0.6 boots (`procnto` hash `44f563a0`, `rustc 1.85.1-dev`; the serial logs print `uname` `8.0.0` in every boot and one inherited banner string, so the SDK identity rests on the `procnto` hash and the compiler, see `KNOWN_LIMITATIONS.md` line 5). Fault-isolation boots (`AS1`, `J24B`, and the 2026-12-09 brake repeat) exercise `gate` and `act` directly without `/dev/v2v_ttl`; `/dev/v2v_ttl` is exercised in `G23S`, `J24C`, and `M5`.
* **Measured misses & controls:** The 2026-12-09 repeat (6 boots: 4 on public commit `1929e06`, 2 with two measurement fixes; no security policy; 146 gate kills of 250 planned (`130` with the vehicle already past the entry line, `16` before it crossed it: `8` stopped short of the line, `8` crossed it while braking), fixed kill schedule within each set: [`BRAKE_REPEAT_20261209.md`](evidence/qnx_806/brake_repeat_20261209/BRAKE_REPEAT_20261209.md)) measured onset-to-brake median `4.5 ms`, p95 `9 ms`, worst observed `12 ms`: median `6 ms` (worst `12 ms`) when the kernel disconnect pulse is the trigger (`114` kills) and median `2 ms` (worst `4 ms`) when the next poll already fails (`32` kills); `full_boot1` and `full_boot4` each had one stalled actuation-loop interval (`145 ms`, `98 ms`, cause not established). The actuation process checks for the gate's death once per `10 ms` control period, so a tail of up to one period plus processing is expected when the loop runs on time (`12 ms` observed; not an upper bound, the stalled intervals above were `145 ms` and `98 ms`); the check's own limit is `100 ms`. Earlier 5-kill boots measured gate-death detection `5–10 ms` (onset-to-brake per-boot maxima `6–10 ms`) in the four control-matrix boots (`A1`, `A2`, `AS1`, `AS2`), and onset-to-brake maxima of `12 ms` in `EV3H` and `10 ms` in `EV3I`. Across a separate 4-boot `secpol` actuation-loop set (`EV3H`, `AS1`, `AS2`, `EV3I`), 3 passed (`44–48 ms` vs `50 ms` limit) and `EV3I` missed at `97 ms` (`1` of `135` trials) while host load peaked at `4.58`. Under `secpol`, all `4,224` refusals are `EPERM`: the `6/6` root refusals are the policy's own effect, and the no-policy control shows that file permissions alone also refuse the post-drop opens (`3,844/3,844`, `EACCES`). Boot codes: `A1`, `A2`, `AS1`, `AS2`, `EV3H`, `EV3I` are the six 2026-11-25 QNX boots (5 gate kills each).
* **Simulation caveats:** Two-AV results ([`RESULTS.md`](evidence/twoav_20261208/RESULTS.md)) are a `2026-12-08` rerun of a pre-registered stratum ([pre-registration](docs/prereg/B4M4_PREREG_20261118.md), locked `2026-11-18`) using the J22B handshake model; at `100 cm` clearance, time gains narrow to `0.1–2.0 s` (`30 m` radio) and `3.5–12.7 s` (unlimited range).
* **Full record:** [**TECHNICAL_APPENDIX.md**](docs/TECHNICAL_APPENDIX.md) · [**KNOWN_LIMITATIONS.md**](KNOWN_LIMITATIONS.md) · [**REDACTIONS.md**](docs/REDACTIONS.md)

> *Demo video note:* Line numbers shown in the demo video (`README.md:3–136`) point to commit [`fd47ccd`](https://github.com/jiarong0423/ephemeral-v2v-qnx/blob/fd47ccd/README.md). Footnotes that name a section instead of a line number refer to the current `README.md`. The video's gate-kill scene (from about 1:01) shows the 2026-11-25 boot `AS1` (maximum of 5 kills: `10 ms`, against `477 ms` with the death watch off); the 2026-12-09 repeat above is not in the video and is the current headline. The source tree of the 2026-11-25 boots (including `AS1`) was not kept; only their logs are published. The `G23S` boot shown in the video is a separate recording (`4,093/4,093` post-drop refusals, not the `4,218` quoted above): [`RECORDED_BOOT_20261126.md`](evidence/qnx_806/RECORDED_BOOT_20261126.md).
