# B4M4 host simulator

The source behind the take-over comparison (`qnx_reg_20261118/`) and the two-car rerun (`evidence/twoav_20261208/`). Host simulation in C; no QNX licence needed.

```bash
bash b4m4_sim/reproduce.sh headline
```

```bash
bash b4m4_sim/reproduce.sh twoav
```

- `headline` rebuilds, reruns 8,910 settings x 200 trials and compares every column with `qnx_reg_20261118/abl_full/spec2_b4m4abl.csv`. It exits non-zero on any difference.
- `twoav` runs two self-driving cars with and without the hand-shake and prints the tables.
- Needs a C compiler, OpenSSL 3 headers (`OPENSSL_PREFIX`) and `python3`. One process, about 210 MB. Verified on macOS arm64 only.

## What this tree is
- The pre-registration lock (`docs/prereg/B4M4_PREREG_LOCK_20261118.md`) names a frozen tree that was not kept. This is an earlier verification copy of the same B4M4 code. Its claim to be the same simulator is the column-by-column reproduction above.
- Comments were translated and internal wording replaced, line for line (`docs/REDACTIONS.md`). The two-car runner at the end of `src/v2v_b4m4_run.inc.c` was added on 2026-12-08 and is selected only by `V2V_B4M4_2AV=1`.
- Exploratory switches of the two-car runner, edited into existing lines so that line numbers do not move: `V2V_2AV_MEET=1` (hand-shake starts on sight), `V2V_2AV_MEET=2` (starts within 30 m), `V2V_2AV_XRAY=1` (cars see through the blind junction), plus `V2V_2AV_SENSE` and `V2V_2AV_LOSS`. Unset, the two-car output is byte-identical to the run without them.
- Only the files needed to compile this simulator are included; it is not the QNX target tree.
