# Codelab: check the published claims on your own machine (7 steps, no QNX licence)

Run every command from the repository root on macOS or Linux (needs `cc`, `make`, OpenSSL 3, `cargo`, `node`, `python3`).
Each step has one command, one expected result that a script can check, and one line on what it shows.
`python3 tools/check_codelab.py docs/CODELAB.md` runs the steps marked `host` and compares the output; `--slow` adds the slow one. For the full 13-check host suite (including Round 8, kernel-trace, and two-VM selftests), run `bash scripts/host_checks.sh`.
Nothing here boots QNX: the QNX results in this repository are recorded logs, and these steps re-check the logs and the host code.

## Step 1: C host tests

```bash
make -C qnx_target test
```

Expect-regex: `SECMEM ALL PASS \(0 failed\)`
Expect-count: 1
Kind: host
What this shows: the C host tests of the resource-manager code run and report no failure on this machine.

## Step 2: Rust host tests

```bash
(cd rust_port && cargo test)
```

Expect-regex: `16 passed; 0 failed`
Expect-count: 1
Kind: host
What this shows: the 16 host tests of the Rust port pass on this machine.

## Step 3: clearance report

```bash
node visualizer/legal_gap_report.mjs
```

Expect-regex: `RESULT: PASS`
Expect-count: 1
Kind: host
What this shows: the clearance report of the animation's planned manoeuvre ends with PASS.

## Step 4: audit of the recorded QNX secpol log

```bash
bash scripts/g23_qnx_check.sh evidence/qnx_806/redo_20261214/rerun_qnx_20261214/g23s/qnx_secpol.serial.clean.log secpol secure
```

Expect-regex: `CHECK secpol ALL PASS`
Expect-count: 1
Kind: host
What this shows: the checker accepts the recorded serial log of the policy-enforced boot; it does not boot QNX.

## Step 5: README and Devpost headline numbers against the published summaries

```bash
python3 -I scripts/check_claims.py
```

Expect-regex: `check_claims: ALL GATES PASS`
Expect-count: 1
Kind: host
What this shows: the 2026-12-14 summaries and two-VM logs hold the headline values, and the README and the Devpost text quote them.

## Step 6: ground-truth analyzer selftest

```bash
python3 -I j24c/scripts/j24c_gt_analyzer.py selftest
```

Expect-regex: `CHECK GT ALL PASS total_episodes=210`
Expect-count: 1
Kind: host
What this shows: the analyzer of the switchover logs passes its own selftest on 210 episodes.

## Step 7: two-AV handshake rerun (about 2 minutes)

```bash
bash b4m4_sim/reproduce.sh twoav
```

Expect-regex: `DONE twoav`
Expect-count: 1
Kind: slow
What this shows: the host simulation of the two-AV handshake reruns to the end on this machine.

## What is shown and what is not

| Shown by these steps | Not shown |
|---|---|
| The host C and Rust tests pass here | Any behaviour on QNX: no step boots QNX |
| The recorded QNX logs pass their checkers | A new QNX boot (`docs/REPRODUCE.md`, level 3): QEMU timings vary from boot to boot, so a rerun gives its own numbers |
| The README's headline numbers match the published summaries | Any timing on hardware: every QNX measurement is QEMU TCG, relative timings only |
| The host simulation reruns | Safety certification, a real-time bound, real sensors, a radio link |
