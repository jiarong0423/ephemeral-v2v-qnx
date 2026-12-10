# Adversarial scenario audit (host reservation entry) - generated report

Code under test: the reservation entry of the public j24c gate (`s2e_check`, `s2e_record`, `s2e_apply`, `s2e_win_tick`), public repository HEAD `9879a9e77737eee4b09246d63b5ad987effb3953` (receipt verified on a clean clone of this commit: RECEIPT OK), working tree clean, **source unchanged** (the harness includes the repository's own C source and the Rust port `libv2v_core.a`).

## 1. Method
Scenarios (JSON, validated by a hard schema) are replayed in lockstep against the real C code, the Rust port and a Python reference model. A message that makes any two disagree, or that breaks a rule judged by the invariants, is a violation; it is shrunk to a minimal repro and written to disk. No model runs at test time and none is part of the safety path: model-written scenarios are replayed by fixed oracles.

How independent is this? **Less than three separate checks.** The Rust port is a translation of the C code and the Python model was written from the same rules (and the repository's own constants W, F, RC_N, which the repository marks as assumed), so the three executions are one specification read three times. The invariants never judge by what an implementation answered; they judge from the pre-state (the scenario context and the model's table, rounds and cache) and the message. They therefore are not independent of the model's state or of the constants.

## 2. Results
| run | what | scenarios | messages | violations | seconds | chain sha256 |
|---|---|---:|---:|---:|---:|---|
| mass1 | ten core generator families, intensity 1, seeds 100000+ (generator code, not model-written) | 1000000 | 224627348 | 0 | 3128.4 | `04de39c694e3996d87231eb8ac17204a7d51437397e0e7b624487a523414185e` |
| heavy8 | longer variants (intensity 8) of four of those families, seeds 700000+; the seed string does not contain the intensity, so the same seed at two intensities would share contexts | 20000 | 76199901 | 0 | 337.1 | `74ed70623c188fbc9f5399d270dfc15f7378e450af4d44bc6affa6eb588a1304` |
| extra1 | two added families (`self_loop`: the receiver is itself a member; `table_state`: non-empty initial table, requests and releases, segment rounds at the window edges), intensity 2, seeds 900000+ | 100000 | 14000000 | 0 | 85.6 | `c58a3612f0db074d9fef03a2dd11a2986179d65b8e1a1d72fa804139c93215c2` |
| external AI corpus | written by six external models (round 1) | 551 | 224058 | 0 | - | `5905c23b150398103be7cc9dd49407ea8ed535eaa71fc7fb432522da1e717e5a` |

Determinism: reproduce.sh runs the same seed twice and compares: run1 `d9ec21748915c1ebd28d42355a59bbbc972dba0a836afaba74c6ce730049c649`, run2 `d9ec21748915c1ebd28d42355a59bbbc972dba0a836afaba74c6ce730049c649` (equal). **The three large runs were executed again on 2026-12-10 against the entry as fixed for finding F1 (section 10), with the final tool code.** Against the earlier runs of the unfixed entry: `extra1` and the 551 external scenarios have identical chain hashes; `mass1` has the same scenarios and the same message counts but every chunk hash differs, because the `clock_jump` family contains jumps near half the ring and the state of the replay cache differs there (on a checked sample chunk: 57 of 2,000 scenarios differ, all `clock_jump`; the independent judge finds 56 state differences on the unfixed entry and 0 on the fixed one, and no message answer differed); `heavy8` also has fewer messages than the earlier run (76,199,901 instead of 164,359,715) because the per-scenario message cap (`MAX_TOTAL_MSGS = 200000` in `schema.py`) was added after the earlier run. The earlier results are kept under `out/prefix_20261210/` in the working folder (not shipped).

### 2.1 What the messages did (mass1)
entered the replay cache: 46452915; applied by the table: 36199027; refused at the table (direction conflict or not held): 10253888; refused before the cache: 177772986; cache full events: 401447. 'Entered' is not 'accepted': 10253888 messages were refused by the table afterwards.

| refusal code | meaning | count |
|---|---|---:|
| -9 | round window | 87498427 |
| -17 | replay or floor | 28563768 |
| -10 | segment re-align | 18732205 |
| -1 | length | 17005109 |
| -2 | magic/version | 8867087 |
| -8 | not a member | 4434399 |
| -4 | direction | 2561931 |
| -5 | kind | 2464304 |
| -6 | segment id | 2268225 |
| -7 | own id | 2139483 |
| -3 | hops | 1763703 |
| -12 | digest | 924880 |
| -11 | no certificate | 549465 |

Coverage limits of the seeded families: `round_walk`, `flood_burst` and `sender_flood` send only requests in one direction, so they never exercise the table rules; the initial table is empty in the ten core families (the added `table_state` family covers non-empty tables); the receiver is never a member in the core families (the added `self_loop` family covers that).

### 2.2 Per family (mass1)
| family | scenarios | messages | entered cache | applied (table accepted) | cache full | same car, both directions |
|---|---:|---:|---:|---:|---:|---:|
| chaos | 100000 | 87010646 | 13906238 | 9391412 | 0 | 2131507 |
| clock_jump | 100000 | 11998854 | 3570306 | 2375445 | 0 | 532780 |
| direction_race | 100000 | 10000000 | 2463500 | 1584241 | 0 | 343335 |
| field_fuzz | 100000 | 13802163 | 1727655 | 1160396 | 0 | 187501 |
| flood_burst | 100000 | 23235580 | 15361624 | 15361624 | 0 | 0 |
| random_bytes | 100000 | 12000000 | 1242497 | 839459 | 0 | 117081 |
| replay_storm | 100000 | 42580105 | 528800 | 385617 | 0 | 26195 |
| ring_wrap | 100000 | 10000000 | 5463053 | 2911591 | 0 | 1360644 |
| round_walk | 100000 | 8000000 | 138418 | 138418 | 0 | 0 |
| sender_flood | 100000 | 6000000 | 2050824 | 2050824 | 401447 | 0 |

### 2.3 Per family (heavy8)
| family | scenarios | messages | entered cache | applied (table accepted) | cache full | same car, both directions |
|---|---:|---:|---:|---:|---:|---:|
| chaos | 2000 | 13919822 | 718359 | 554621 | 0 | 69153 |
| clock_jump | 2000 | 1919823 | 374239 | 261655 | 0 | 61984 |
| direction_race | 2000 | 1600000 | 172571 | 115349 | 0 | 26449 |
| field_fuzz | 2000 | 2208166 | 124122 | 82906 | 0 | 18751 |
| flood_burst | 2000 | 3652726 | 565493 | 565493 | 0 | 0 |
| random_bytes | 2000 | 1920000 | 113848 | 75135 | 0 | 19051 |
| replay_storm | 2000 | 47139364 | 14564 | 10608 | 0 | 950 |
| ring_wrap | 2000 | 1600000 | 348344 | 178475 | 0 | 102443 |
| round_walk | 2000 | 1280000 | 2845 | 2845 | 0 | 0 |
| sender_flood | 2000 | 960000 | 66440 | 66440 | 9264 | 0 |

### 2.4 Per family (extra1)
| family | scenarios | messages | entered cache | applied (table accepted) | cache full | same car, both directions |
|---|---:|---:|---:|---:|---:|---:|
| self_loop | 50000 | 6000000 | 2510315 | 1559164 | 0 | 888240 |
| table_state | 50000 | 8000000 | 1777113 | 1013603 | 0 | 198550 |

## 3. Does the harness have teeth?
The repository carries 14 negative-control switches (each breaks one rule on purpose). Two different tests:

**(a) Broken code against the intact model** (all twelve families, `count 30 per family, intensity 2`): all 14 are detected, every time as a disagreement with the model (DIFF_REF / DIFF_STATE); this is detection by the author's own model, not by an independent rule.

```
0x1     longer buffers accepted                    CAUGHT {"DIFF_REF": 60}
0x2     any kind taken as request                  CAUGHT {"DIFF_REF": 82}
0x4     segment only below table size              CAUGHT {"DIFF_REF": 27}
0x8     own ID accepted                            CAUGHT {"DIFF_REF": 90}
0x10    no hand-shake round window                 CAUGHT {"DIFF_REF": 270}
0x20    no segment-round window                    CAUGHT {"DIFF_REF": 191}
0x40    no digest check                            CAUGHT {"DIFF_REF": 86}
0x80    release by non-holder accepted             CAUGHT {"DIFF_REF": 254}
0x100   no replay cache                            CAUGHT {"DIFF_REF": 59, "DIFF_STATE": 281}
0x200   window back to +-1                         CAUGHT {"DIFF_REF": 350}
0x400   no upper limit F                           CAUGHT {"DIFF_REF": 225}
0x800   one window for all senders                 CAUGHT {"DIFF_REF": 194, "DIFF_STATE": 140}
0x1000  one floor for all senders                  CAUGHT {"DIFF_REF": 22, "DIFF_STATE": 8}
0x2000  no limit against the receiver's clock      CAUGHT {"DIFF_REF": 119}
```

**(b) The same broken bit in C, Rust and the model at once** (a misreading shared by all three; the invariants are not told about it): only the pre-state invariants can see it. They catch **12 of 14**. The misses are `0x200` (window back to +-1) and `0x800` (one window for all senders): both only make the entry refuse more, and an invariant on passing messages cannot see over-refusal (only the availability check, which judges the first message per sender with an `expect` label, would).

```
0x1     longer buffers accepted                    CAUGHT {"INV_LEN": 29}
0x2     any kind taken as request                  CAUGHT {"INV_KIND": 68}
0x4     segment only below table size              CAUGHT {"INV_SEG": 21}
0x8     own ID accepted                            CAUGHT {"INV_SELF": 30}
0x10    no hand-shake round window                 CAUGHT {"INV_CAP": 33, "INV_ROUND": 237}
0x20    no segment-round window                    CAUGHT {"INV_SEGROUND": 189}
0x40    no digest check                            CAUGHT {"INV_DIGEST": 86}
0x80    release by non-holder accepted             CAUGHT {"INV_RELEASE": 254}
0x100   no replay cache                            CAUGHT {"INV_REPLAY": 60}
0x200   window back to +-1                         NOT CAUGHT {}
0x400   no upper limit F                           CAUGHT {"INV_CAP": 63, "INV_ROUND": 114, "INV_SEGROUND": 46}
0x800   one window for all senders                 NOT CAUGHT {}
0x1000  one floor for all senders                  CAUGHT {"AVAIL": 14}
0x2000  no limit against the receiver's clock      CAUGHT {"INV_CAP": 115}
```

How (b) came to be: the first version of this test caught only 2 of 14, because the invariants skipped a rule whenever they were told it was mutated; with the skips removed 10 of 14; after adding the invariant `INV_SEGROUND` and the two added families, 12 of 14. A message carrying the receiver's own ID could not even be generated before `self_loop` (the receiver was never a member), so mutant `0x08` had not been reachable by the core families.

## 3c. Checks that do not come from the author of the entry or of this harness (added 2026-12-10)
The remark above (three executions = one specification read three times) is what these address. Each piece below was written by a separate agent session that was given `independent/SPEC.md` (the head comment of `v2v_resv_entry.inc.c`, its constants, return codes and state comments, plus an interface description: wire layout, the order of the checks, the shape of the state to compare) and, for the judge, three rounds of clarification afterwards (`independent/CLARIFICATIONS.md`, taken from the source's own comments: the second and third are close to a transcription of the cache-eviction and expiry code); none of them saw the C code, the Rust port, `refmodel.py` or the invariants. They are sessions of the same model family, so they are independent in code and context, not in training.

**(i) An independent judge** (`independent/judge4.py`) was compared with the C entry message by message and state by state on the 551 external-model scenarios: 224058 messages, 3912 state dumps, **0 disagreements**. It took three rounds of clarification to get there (`independent/CLARIFICATIONS.md`): the header text does not say whether the table round moves when the decision refuses, what a release by the holder of the other direction does, how ties in the full replay cache are broken, or that floors expire; the first comparison disagreed in 95 of 551 scenarios. Those are gaps of the header, not found bugs; but the judge now encodes the entry's answers on those four points, so its agreement there is not independent evidence. A judge written from a poisoned copy of the text (a release by a non-holder accepted, a segment round outside the window accepted) disagreed with the entry in 267 of the 551 scenarios, so the comparison can tell a different rule set apart.

**(ii) An independent attacker** (`independent/gen_indep.py`, 23 themes of its own design, written by a third session from the same text) is a seeded generator, so its 30000 scenarios (9660353 messages) are generator output with an independent author, not hand-written scenarios. Against the entry, the model and the invariants: **0 violations**. Against the independent judge (the comparison of a scenario stops at its first disagreement): **0 message-level and 0 state-level disagreements** (0 scenarios with a disagreement). **The table above is the run after the fix for finding F1 (section 10).** The same 30,000 scenarios run against the entry before the fix gave 146 state-level disagreements, all in `tick_games` and no message-level one before the first state difference: they hid a real defect (the entry expired replay-cache entries and sender floors by subtracting two signed distances without wrapping, so after two jumps of almost half the ring it accepted a replay the header says it must refuse; no invariant tripped). We first judged those differences harmless; a later memoryless reviewer disproved that. After the fix the same run has 0 state-level disagreements. The fix removes a violation of the header (an entry that is still ahead of the clock on the ring was dropped); it does not remove the underlying limit of a finite replay window on a wrapping round (finding F2, section 10: after about 2^32 rounds of cumulative forward clock movement an expired message is acceptable again; the judge shares that behaviour, so only the harness's replay invariant shows it, and none of the 30,000 scenarios combined two such jumps).

**(iii) The ECDSA stage** (`adv_sig_host.c`, `sig_inject.py`: real P-256 keys and certificates made with the repository's own helpers, check, record and apply of C and Rust in lockstep; the ECDSA verify itself is one OpenSSL call shared by both) with four fault factors: bit flips (every one of the 768 bit positions of valid signed messages, on 2 base message sets of 3 messages each: none accepted; a flip in the signature part gives exactly `-13`; state byte-for-byte unchanged), replay (identical bytes, re-signed copies, after ticks, after the replay cache overflowed), key mismatch (car 0's identity signed by car 2's key, wrong digest, certified non-member) and order (check-before-signature order: a validly signed message with an out-of-window segment round or a stale round gets that check code even with a garbage signature). **14334 checks, 0 failures.** Run at this size, not at the scale of the large runs.

## 4. External AI attack corpus (Nebius Token Factory), round 1
Each call asked one model for one scenario (themes: replay cache, floods, sender table, 32-bit ring wrap, round walk, direction races, segment re-align, certificates, table larger than map, malformed headers, mixed). Replies are untrusted text: parsed as JSON only, schema-checked, never executed.

| model | API calls | HTTP 200 | usable scenarios | cost USD |
|---|---:|---:|---:|---:|
| openai/gpt-oss-120b | 300 | 300 | 281 | 0.482 |
| deepseek-ai/DeepSeek-V4.1-Flash-1017 | 101 | 100 | 87 | 1.610 |
| Qwen/Qwen3-30B-A3B-Instruct-2507 | 200 | 200 | 139 | 0.147 |
| Qwen/Qwen3.8-27B (stopped early) | 49 | 49 | 10 | 1.668 |
| nvidia/Nemotron-3-Ultra-550b-a55b (probe) | 8 | 8 | 8 | 0.199 |
| MiniMaxAI/MiniMax-M3 (probe) | 8 | 8 | 6 | 0.123 |
| openai/gpt-oss-120b (probe) | 8 | 8 | 8 | 0.013 |
| Qwen3-30B (prompt trial) | 20 | 20 | 12 | 0.013 |

Listed runs cost about US$4.26; in total about US$5.49 was spent (the rest went to GLM-5.3, GLM-5.4 and a Qwen3.8 run that produced almost nothing usable: reasoning consumed the output budget, gateway timeouts, HTTP 529). Hard budget guard in code; the key is read inside the process only. In this corpus 1398 messages carried an `expect` label and were refused anyway and excused (the author's label was wrong or the refusal was a re-align or cache-full), 4 were re-aligns after other traffic.

## 5. Open questions (not violations, not closed)
- **One car in both directions.** The repository header says one direction per segment; the apply rule lets the same car hold both directions of one segment (a re-request in the other direction). The invariant treats only two *different* cars in opposite directions as a violation. 4699043 message-states in mass1 had one car in both directions. This is a specification question for the gate's author, not a clean pass.
- **A member can force others to re-align.** By design a newer segment round inside the window moves the shared table round forward first, so a lagging sender gets `segment re-align` (-10) and has to resend; 18732205 refusals in mass1 were of this kind. The availability check excuses them; whether that is acceptable is a design question.

## 6. Harness changes made along the way (all in the harness; the gate source was never touched)
- Scenario schema: separate table size (`n_tab` >= `n_seg`) and a `burst` step for floods; this made the variant `0x0004` (segment bound) catchable.
- Honest-message rule (AVAIL): now 'passes on a fresh receiver but is refused after other traffic'; only the first message per sender is judged; re-align and cache-full are excused. It is a weak check and is reported as such.
- Digest comparison now compares bytes (hex case no longer matters).
- After an independent review: zero scenarios or an all-rejected corpus now exits 2 (before, it printed success); summaries are written atomically; finished chunks are reused only if their seed, intensity, scenario count and hash fit; the chunk runner checks the exit code and the right key for violation kinds; the broken-variant test counts only oracle kinds (an adapter failure is not detection); `reproduce.sh` really runs the same seed twice; invariant `INV_SEGROUND` and the families `self_loop` and `table_state` were added.

## 7. Scope (read before quoting numbers)
- Covered: the reservation entry as listed, on the host, with the repository's real C source and its Rust port.
- **Not covered:** the ECDSA signature stage at scale (the large runs do not run it: a message that passes the check counts as correctly signed, so the applied counts assume valid signatures; the stage is exercised only by the injection in section 3c); the segment-round and sender-floor rules have no independent oracle beyond `INV_SEGROUND` and the model; concurrency (check, record and apply run atomically, nothing interleaves across the signature gap); the context initializer `s2e_ctx_init` (the adapter fills the context directly); the hand-shake classifier `s2e_hs_classify`; memory safety (the adapter is built with -O1 and no sanitizers, Rust in release mode); more than 3 members; QNX scheduling, the radio, the HMI and the QEMU boot path.
- The rules judged are the repository's own, including constants it marks as assumed (W, F, RC_N); a wrong assumption there is shared by all three executions.
- Of the scenarios, `551` were written by external models, `30000` are output of a generator written by an independent session (section 3c) and the rest by generators written by the harness author: the latter are regression volume, not independent evidence. The `12 of 14` of section 3b counts what the invariants catch without the model; one of the 12 (`0x1000`) is caught only by the weak availability check.
- 0 violations means: for these inputs the entry did not break these rules. It is evidence, not a proof.

## 8. Reproduce
```
REPO=<repo root> bash reproduce.sh                      # build, seeded families, same-seed twice, 14 broken variants (both modes)
python3 -I run_chunks.py --tag mass1 --scenarios 1000000 --intensity 1 --workers 3
python3 -I run_chunks.py --tag heavy8 --scenarios 20000 --intensity 8 --workers 3 --per-family 100 --families flood_burst,replay_storm,sender_flood,chaos --seed-base 700000
python3 -I run_chunks.py --tag extra1 --scenarios 100000 --intensity 2 --workers 3 --per-family 200 --families extra --seed-base 900000
python3 -I run_round.py --corpus-dir corpus_ai_round1 --out out/x   # replay the external corpus
```

## 9. Tool files (sha256)
| file | sha256 |
|---|---|
| adv_host.c | `0b97ee4e35bc4207c67caf63103af19befb458aff1f9d91481dd20d3afbb31c9` |
| adv_sig_host.c | `ec27212ddc76a52a0e5dca8279c73d88f8bdf1ebaee636ba05924474d3f989d9` |
| refmodel.py | `ac57db402e66203d0e96d44b408b8ac3b85477034cf3f5c63cc48e94493e8661` |
| families.py | `01e560a8dd97fcf5ed33624edbb9078e5a2c606b7ef85652a5f05f8416c8e5c3` |
| schema.py | `55a1272eb18b4c221996fb7dcc9ad96f01f24144425ec321ea8f38b5cb45d84b` |
| run_round.py | `e5a46a235a4a50ec592c6c17409e027e46e8cea9ac050dff00c50fb09ac6443d` |
| run_mutants.py | `258dde26e12930fa7ee6452f95c471d05402f93f7cd1d49d09e4c3483447af83` |
| run_chunks.py | `9ef69a6df6059c8bf4a7d7da477ecf225ea857a80480119225aa795dd9f2dcc3` |
| run_judge4.py | `595f2e3094e273a3cda75b30526d78eae25ed0469431b219dc68431e899cd9d7` |
| sig_inject.py | `ae46ac0ba0f4a47a5dea9d6257582addc82fbe93fed00ba50cefafc9bcbc53ce` |
| build.sh | `63d02bd757e3cbf50115a8ec9abc5676768355702d17f1f2cc79c95ab1724b26` |
| reproduce.sh | `7819f9ca74493f4c0354072efe127b1e73500c6cb3560be78fce5fca8c07bf89` |
| run_indep_attacker.sh | `a7fe1eacc700f92c1e3bf5183e907a7e7db1c1f6491f701cf122a5d5eefd6cc8` |
| prompts.py | `d8ff0f2a58a46a7ed22b663007439164a9d618016d1a9a7a0955f2e7db03b32b` |
| make_receipt.py | `29bd3359b2700c2980a7bfb08af12d4b03590d48eb8c95d75a930fbb35bce29c` |
| make_audit.py | `c5d3c58b27bd0d348b41ae1c030fb5fdab701b9c0cdad818e68205da0629d4bf` |
| independent/judge4.py | `fedb4fd543a4d67de0de1ada92d17c60b98d09690c569fa9d8f7b8355e12d811` |
| independent/evil_judge4.py | `7951c76436264962da626ef0d1f200066275d267f562cad16d87cc30e5aef7e2` |
| independent/gen_indep.py | `e958a60c7d9f342d212721c49d3e54b21836520294e82afa08687ef0ba4ea3cb` |
| independent/SPEC.md | `c981eced739a30c19deb29acb0a15fce2c3b8e5b3a48f490f2877471e9592c99` |
| independent/SPEC_POISONED.md | `c54d0f313788dcdb0af45a2781824e7512c0af9f390ca8ce211c4217333ff304` |
| independent/GEN_FORMAT.md | `bc24e2c3016a62852030ab419179d603ec7fed3c60a411e314522805cddad31c` |
| independent/CLARIFICATIONS.md | `ab9a99725328b1d4a58dc688176b52de8457e23be3ac29570d5c3315477cf7ee` |
| findings/README.md | `df6cb6bba54a553bf62da826012bb9c74c06cb85db7629647c6d85da2efd6a28` |
| findings/two_jump_replay.json | `899e9a63330e0d9b00ea68d6da329844479a45808a9b400dcfbcebd034f7e93e` |
| findings/floor_two_jump.json | `a70b8771b967d531999ff55cc8a7de46f1137da709c480bd9b8eba6f8883af1c` |
| findings_open/full_ring_replay.json | `78fcf7d0716c6ff6a05578573c425ba05ea4987a52edd22374ce851c217a41d7` |
| findings_open/antipode_replay.json | `b015d1f6d07e1723d75da74fe424561046e7048b2fa345a810c9004877ca3ad5` |

Not shipped: tf_client.py, attack_round.py (the client that called the external models and read a key file; the 551 scenarios it produced are shipped, so the corpus cannot be regenerated from this folder, only replayed).
## 10. Findings

## F1 - replay cache and sender floors expired wrongly after two near-half-ring clock jumps (FIXED: a violation of the header; the limit F2 below remains)
`two_jump_replay.json` (replay cache): the entry accepted a message at round 998 (two rounds behind its clock 1000); the receiver's clock was then ticked forward by 2^31-1 rounds twice (back to round 998 on the 32-bit ring) and the identical 32 signed bytes were sent again. The C entry and the Rust port both accepted it (`rc 0`); the header says the cache keeps every entry not older than `latest - W` and a replay is refused (`-17`), which the independent judge does.
`floor_two_jump.json` (sender floor): 65 messages of one sender fill the cache and give that sender a floor at round 998; after the same two jumps a new message of that sender at round 998 was accepted (`rc 0`), the judge refuses it (`-17`).
Cause (`v2v_resv_entry.inc.c` `s2e_advance`, the cache line and the floor line; same in `resv_entry.rs` and the Python model): entries were expired when `sdist(round, old_latest) - sdist(new, old_latest) < -W`, a difference of two signed 32-bit distances computed in 64-bit without wrapping. For a first jump of exactly 2^31-1 an entry at distance -2 gave -2^31-1 and was dropped, although on the ring it is +2^31-1 ahead of the new clock; so it was missing when the clock came back to its round after the second jump. The sender-window line (`mw`) cannot wrap this way (its distance is 1..7), so no answer was affected there.
How it was found: the independent judge showed 146 cache-content differences in the 30,000-scenario independent-attacker run (all in clock-jump scenarios, no invariant tripped); we first judged them harmless; a later memoryless reviewer built the two-jump case and the floor case. The rule checks (`INV_REPLAY`) caught the cache case once it was hand-built; they do not cover floors, and the Python model shared the flaw, so the model comparison could not see it.
Reach: the receiver's own clock had to move forward by 2^31-1 rounds (first jump exactly that, the entry exactly at the window edge) and then by a second jump in [2^31-8, 2^31-1] (a corrupted or adversarially set local clock), in the optional SPEC-2 module that is off in the default and QNX on-target builds. Fail-open for replay when it happened.
Fix: cache entries and floors are now judged by their wrapped distance to the new clock, `sdist(round, new_latest) < -W`, in C, Rust and the Python model (two lines each). With the fix the two scenarios give `-17` in C, Rust and the judge, the 30,000-scenario independent-attacker run shows 0 state differences, and the 14 broken variants are still all caught. Consequence of the stricter semantic for floors: a sender whose floor was set before a near-half-ring jump stays refused until the clock has advanced about 2^31 more rounds; this is the behaviour the header and the independent judge describe.

## F2 - a finite replay window on a wrapping 32-bit round: about 2^32 rounds of cumulative forward clock movement make an expired message acceptable again (OPEN, a limitation of the design, not fixed)
Found by the fourth memoryless review after the F1 fix, and reproduced with `findings_open/`:
`full_ring_replay.json`: the entry accepts a message at round 1000 (clock 1000); the receiver's clock is ticked forward by 2^31-1 rounds and then by about 2^31 again (back to round 998 on the ring); the first tick legitimately expires the entry (it is then far behind the window), and after the second tick round 1000 is inside the window again, the cache is empty and the identical bytes are accepted (`rc 0`).
`antipode_replay.json`: the same with an entry exactly 2^31 behind the new clock (`sdist = -2^31`, expired by the usual convention) and a wrap back.
Both are accepted by the entry before and after the F1 fix, and the independent judge agrees with the entry, so the judge's agreement is no evidence here; only the harness's own replay invariant (`INV_REPLAY`: the same 32 signed bytes accepted twice) trips on them. F1 was a boundary case of this class (the entry at distance -2 was dropped too early, while on the ring it was still ahead of the clock, which the header says must be kept); F2 is the class itself.
Reach: the receiver's own clock must be moved forward by about 2^32 rounds in total (two ticks of nearly half the ring; about 41 years of 300 ms rounds, but a corrupted or adversarially set local clock can do it with two ticks), in the optional SPEC-2 module that is off in the default and QNX on-target builds. Fail-open for replay of an old, already expired message when it happens.
Status: not fixed in the submitted source. Options not taken: refuse or cap forward clock jumps in the tick function, or state the limit (done here, in `KNOWN_LIMITATIONS.md`). `reproduce.sh` runs both scenarios and requires that they still trip `INV_REPLAY`, so the limitation stays visible.


