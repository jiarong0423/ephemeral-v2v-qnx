# B4M4 pre-registration lock record (2026-11-18 23:19)
Locked before the first real run (full three-arm comparison). These four files are not changed afterwards; a change means a new version with an explanation.
- b0a90a24a7d485fee573436e5fed1e2b70e9cf85cd44e2d0e00e27e153dba52a  <local-scratch>/qnx-ephemeral-v2v/docs/B4M4_PREREG_DRAFT_20261118.md
- 708d3cbe7ae62e10d97255f8e0664f53ab930ccff40ce1008e912d7fb4bf9c89  <local-scratch>/qnx_reg_20261118/b4m4_registry.tsv
- b77ac8776bbc593e47fab8ec41baba9267cf28bbb2a6c92c04600eb4090a882c  <local-scratch>/qnx_reg_20261118/strata_new/strata.csv
- 9a06021e46d7619c851567fa5418d9662e92fc5379143f806486cca900c52238  <local-scratch>/qnx_reg_20261118/run_abl_full.sh
- Simulator source: frozen tree qnx_api_b4m5b (SHA256SUMS prefix a368f0e28c65e2c6), compiled with the B4M4 flags (without B4M5); internal registry hash 5f9356bb.
- Settings: 8910 settings x 200 trials each, 40 shards, 4 processes; metrics and reading rules as in sections 4 and 6 of the pre-registration draft.

## Note added 2026-12-08
- The English file `B4M4_PREREG_20261118.md` is a line-by-line translation; the first hash above is of the Chinese original, which is not published.
- The frozen tree named above was not kept. `b4m4_sim/` holds the source of an earlier verification copy of the same B4M4 code (tree `qnx_v_b4m4a_r1`), comments translated. Rebuilt with the same flags it reproduces all 8,910 published settings column by column (`bash b4m4_sim/reproduce.sh headline`).
- The stratum "two self-driving cars" of section 2 was not run with the locked comparison. It was rerun on 2026-12-08: `evidence/twoav_20261208/`.
