# tools/adversary - replayable attack corpus, independent judge and signature-layer injection for the reservation entry

What it does: replays hostile-message scenarios against the repository's real C reservation entry (`j24c/qnx_target/src/v2v_resv_entry.inc.c`, the optional SPEC-2 module, off in the default and QNX on-target builds) and its Rust port, next to a Python model and fixed rule checks. No model runs at test time.

```bash
# prerequisites: cargo (rust 1.85), OpenSSL 3 headers, python3, cc
bash tools/adversary/reproduce.sh      # about 4 min: build, seeded run twice (same hash), 14 deliberately broken variants must be caught,
                                       # ECDSA-layer fault injection, independent judge must agree and the poisoned-spec judge must not; ends REPRODUCE OK
python3 -I tools/adversary/make_receipt.py verify --repo .     # replays the 551 external-model scenarios; input hash -> tool hash -> output hash (RECEIPT.json)
SEED=3 N=5000 bash tools/adversary/run_indep_attacker.sh        # scenarios from the independent attacker (independent/gen_indep.py) against the entry and the independent judge
```

Read `AUDIT_REPORT.md` first (section 3c: what is independent and what is not; section 7: what this does not cover). Result: no rule violation and no C/Rust difference; that is evidence, not a proof. `independent/` holds the rule text given to the independent writers (`SPEC.md`) and everything we told them afterwards (`CLARIFICATIONS.md`).
