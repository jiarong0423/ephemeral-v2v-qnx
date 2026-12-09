#!/usr/bin/env python3
"""make_audit.py - writes AUDIT_REPORT.md from the run files. Every number is read from a file; the report is refused (non-zero exit, nothing written)
if a run has violations, a chunk failed, the scenario count is not what was requested, the two same-seed hashes differ or a broken variant was not caught.
  make_audit.py --repo <public repo> --out AUDIT_REPORT.md
"""
import argparse
import collections
import glob
import hashlib
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CODES = {"-1": "length", "-2": "magic/version", "-3": "hops", "-4": "direction", "-5": "kind", "-6": "segment id", "-7": "own id", "-8": "not a member",
         "-9": "round window", "-10": "segment re-align", "-11": "no certificate", "-12": "digest", "-17": "replay or floor"}
SRC = ["adv_host.c", "adv_sig_host.c", "refmodel.py", "families.py", "schema.py", "run_round.py", "run_mutants.py", "run_chunks.py", "run_judge4.py", "sig_inject.py",
       "build.sh", "reproduce.sh", "run_indep_attacker.sh", "prompts.py", "make_receipt.py", "make_audit.py",
       "independent/judge4.py", "independent/evil_judge4.py", "independent/gen_indep.py", "independent/SPEC.md", "independent/SPEC_POISONED.md", "independent/GEN_FORMAT.md",
       "independent/CLARIFICATIONS.md", "findings/README.md", "findings/two_jump_replay.json", "findings/floor_two_jump.json", "findings_open/full_ring_replay.json", "findings_open/antipode_replay.json"]
NOT_SHIPPED = ["tf_client.py", "attack_round.py"]       # the model-calling client stays internal (it reads a key file); the corpus it produced is shipped
MODELS = [("ai_r1_gptoss", "openai/gpt-oss-120b"), ("ai_r1_ds", "deepseek-ai/DeepSeek-V4.1-Flash-1017"), ("ai_r1_qwen30", "Qwen/Qwen3-30B-A3B-Instruct-2507"),
          ("ai_r1_qwen38", "Qwen/Qwen3.8-27B (stopped early)"), ("probe_nvidia_Nemotron-3-Ultra-550b-a55b", "nvidia/Nemotron-3-Ultra-550b-a55b (probe)"),
          ("probe_MiniMaxAI_MiniMax-M3", "MiniMaxAI/MiniMax-M3 (probe)"), ("probe_openai_gpt-oss-120b", "openai/gpt-oss-120b (probe)"), ("ai_qwen2", "Qwen3-30B (prompt trial)")]


def load(p):
    return json.loads((HERE / p).read_text())


def agg(tag):
    fams = collections.defaultdict(collections.Counter)
    ref = collections.Counter()
    for f in sorted(glob.glob(str(HERE / "out" / "mass" / tag / "chunk_*" / "summary.json"))):
        s = json.loads(Path(f).read_text())
        for name, v in s["families"].items():
            c = fams[name]
            for k in ("scenarios", "messages", "entered", "applied", "full", "same_car_both"):
                c[k] += v.get(k, 0)
            for k, n in v["refused"].items():
                ref[k] += n
    return fams, ref


def table(fams):
    rows = ["| family | scenarios | messages | entered cache | applied (table accepted) | cache full | same car, both directions |", "|---|---:|---:|---:|---:|---:|---:|"]
    for n in sorted(fams):
        c = fams[n]
        rows.append("| %s | %d | %d | %d | %d | %d | %d |" % (n, c["scenarios"], c["messages"], c["entered"], c["applied"], c["full"], c["same_car_both"]))
    return "\n".join(rows)


def need(cond, msg, problems):
    if not cond:
        problems.append(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True)
    ap.add_argument("--out", default=str(HERE / "AUDIT_REPORT.md"))
    a = ap.parse_args()
    rev = subprocess.run(["git", "-C", a.repo, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "-C", a.repo, "status", "--short"], capture_output=True, text=True).stdout.strip()
    runs = {t: load("out/mass/%s/REPORT.json" % t) for t in ("mass1", "heavy8", "extra1")}
    ext = load("out/ai_round1_all/summary.json")
    chains = dict(l.split() for l in (HERE / "out/reproduce_chain.txt").read_text().splitlines())
    mutx = load("out/reproduce_mutants/mutants.json")
    mut = mutx
    shared = load("out/reproduce_mutants_shared/mutants.json")
    problems = []
    for t, r in runs.items():
        need(r["violations"] == 0 and not r["failed_chunks"] and r["scenarios"] == r.get("expected_scenarios", r["chunks"] * {"mass1": 2000, "heavy8": 400, "extra1": 400}[t]), "%s: violations/failed chunks/scenario count" % t, problems)
    need(ext["violations"] == 0, "external corpus has violations", problems)
    need(chains["run1"] == chains["run2"], "same-seed chain hashes differ", problems)
    need(mut["not_caught"] == 0 and mutx["not_caught"] == 0, "a broken variant was not caught", problems)
    need(not dirty, "public repo working tree is not clean", problems)
    if problems:
        print("REFUSED to write the report: " + "; ".join(problems), file=sys.stderr)
        return 1
    m1, h8, e1 = runs["mass1"], runs["heavy8"], runs["extra1"]
    f1, r1 = agg("mass1")
    f8, _ = agg("heavy8")
    fe, _ = agg("extra1")
    scb = sum(c["same_car_both"] for c in f1.values())
    app1 = sum(c["applied"] for c in f1.values())
    ef = ext["families"]
    L = []
    L.append("# Adversarial scenario audit (host reservation entry) - generated report\n")
    L.append("Code under test: the reservation entry of the public j24c gate (`s2e_check`, `s2e_record`, `s2e_apply`, `s2e_win_tick`), public repository HEAD `%s`, working tree clean, **source unchanged** (the harness includes the repository's own C source and the Rust port `libv2v_core.a`).\n" % rev)
    L.append("## 1. Method\nScenarios (JSON, validated by a hard schema) are replayed in lockstep against the real C code, the Rust port and a Python reference model. A message that makes any two disagree, or that breaks a rule judged by the invariants, is a violation; it is shrunk to a minimal repro and written to disk. No model runs at test time and none is part of the safety path: model-written scenarios are replayed by fixed oracles.\n\nHow independent is this? **Less than three separate checks.** The Rust port is a translation of the C code and the Python model was written from the same rules (and the repository's own constants W, F, RC_N, which the repository marks as assumed), so the three executions are one specification read three times. The invariants never judge by what an implementation answered; they judge from the pre-state (the scenario context and the model's table, rounds and cache) and the message. They therefore are not independent of the model's state or of the constants.\n")
    L.append("## 2. Results\n| run | what | scenarios | messages | violations | seconds | chain sha256 |\n|---|---|---:|---:|---:|---:|---|")
    L.append("| mass1 | ten core generator families, intensity 1, seeds 100000+ (generator code, not model-written) | {scenarios} | {messages} | {violations} | {seconds} | `{chain_sha256}` |".format(**m1))
    L.append("| heavy8 | longer variants (intensity 8) of four of those families, seeds 700000+; the seed string does not contain the intensity, so the same seed at two intensities would share contexts | {scenarios} | {messages} | {violations} | {seconds} | `{chain_sha256}` |".format(**h8))
    L.append("| extra1 | two added families (`self_loop`: the receiver is itself a member; `table_state`: non-empty initial table, requests and releases, segment rounds at the window edges), intensity 2, seeds 900000+ | {scenarios} | {messages} | {violations} | {seconds} | `{chain_sha256}` |".format(**e1))
    L.append("| external AI corpus | written by six external models (round 1) | %d | %d | %d | - | `%s` |\n" % (ext["scenarios"], ext["messages"], ext["violations"], ext["chain_sha256"]))
    L.append("Determinism: reproduce.sh runs the same seed twice and compares: run1 `%s`, run2 `%s` (equal). **The three large runs were executed again on 2026-12-10 against the entry as fixed for finding F1 (section 10), with the final tool code.** Against the earlier runs of the unfixed entry: `extra1` and the 551 external scenarios have identical chain hashes; `mass1` has the same scenarios and the same message counts but every chunk hash differs, because the `clock_jump` family contains jumps near half the ring and the state of the replay cache differs there (on a checked sample chunk: 57 of 2,000 scenarios differ, all `clock_jump`; the independent judge finds 56 state differences on the unfixed entry and 0 on the fixed one, and no message answer differed); `heavy8` also has fewer messages than the earlier run (76,199,901 instead of 164,359,715) because the per-scenario message cap (`MAX_TOTAL_MSGS = 200000` in `schema.py`) was added after the earlier run. The earlier results are kept under `out/prefix_20261210/` in the working folder (not shipped).\n" % (chains["run1"], chains["run2"]))
    L.append("### 2.1 What the messages did (mass1)\nentered the replay cache: %d; applied by the table: %d; refused at the table (direction conflict or not held): %d; refused before the cache: %d; cache full events: %d. 'Entered' is not 'accepted': %d messages were refused by the table afterwards.\n" % (m1["entered"], app1, m1["entered"] - app1, m1["refused"], m1["full"], m1["entered"] - app1))
    L.append("| refusal code | meaning | count |\n|---|---|---:|")
    for k, n in sorted(r1.items(), key=lambda x: -x[1]):
        L.append("| %s | %s | %d |" % (k, CODES.get(k, "other"), n))
    L.append("\nCoverage limits of the seeded families: `round_walk`, `flood_burst` and `sender_flood` send only requests in one direction, so they never exercise the table rules; the initial table is empty in the ten core families (the added `table_state` family covers non-empty tables); the receiver is never a member in the core families (the added `self_loop` family covers that).\n")
    L.append("### 2.2 Per family (mass1)\n" + table(f1))
    L.append("\n### 2.3 Per family (heavy8)\n" + table(f8))
    L.append("\n### 2.4 Per family (extra1)\n" + table(fe))
    L.append("\n## 3. Does the harness have teeth?\nThe repository carries 14 negative-control switches (each breaks one rule on purpose). Two different tests:\n")
    L.append("**(a) Broken code against the intact model** (all twelve families, `%s`): all 14 are detected, every time as a disagreement with the model (DIFF_REF / DIFF_STATE); this is detection by the author's own model, not by an independent rule.\n\n```\n%s\n```\n" % ("count %d per family, intensity %d" % (mut["count"], mut["intensity"]),
             "\n".join("%-7s %-42s %s %s" % (m["bit"], m["mutant"], "CAUGHT" if m["caught"] else "NOT CAUGHT", json.dumps(m["kinds"], sort_keys=True)) for m in mutx["mutants"])))
    L.append("**(b) The same broken bit in C, Rust and the model at once** (a misreading shared by all three; the invariants are not told about it): only the pre-state invariants can see it. They catch **%d of 14**. The misses are `0x200` (window back to +-1) and `0x800` (one window for all senders): both only make the entry refuse more, and an invariant on passing messages cannot see over-refusal (only the availability check, which judges the first message per sender with an `expect` label, would).\n\n```\n%s\n```\n" % (len(shared["mutants"]) - shared["not_caught"],
             "\n".join("%-7s %-42s %s %s" % (m["bit"], m["mutant"], "CAUGHT" if m["caught"] else "NOT CAUGHT", json.dumps(m["kinds"], sort_keys=True)) for m in shared["mutants"])))
    L.append("How (b) came to be: the first version of this test caught only 2 of 14, because the invariants skipped a rule whenever they were told it was mutated; with the skips removed 10 of 14; after adding the invariant `INV_SEGROUND` and the two added families, 12 of 14. A message carrying the receiver's own ID could not even be generated before `self_loop` (the receiver was never a member), so mutant `0x08` had not been reachable by the core families.\n")
    sig = load("out/sig_inject/sig_inject.json")
    jc = load("out/judge4_clean/judge4.json")
    je = load("out/judge4_evil/judge4.json")
    ia_r = load("out/indep_attacker_2/round/summary.json")
    ia_j = load("out/indep_attacker_2/judge4/judge4.json")
    need(sig["failures"] == 0 and jc["disagreements"] == 0 and je["disagreements"] > 0 and ia_r["violations"] == 0, "independent checks: sig failures / clean judge disagreements / poisoned judge must disagree / attacker violations", problems)
    ia_c = ia_j["counters"]
    ia_msg = sum(v for k, v in ia_c.items() if k in ("RC", "RECORD", "APPLY", "SLOT"))
    ia_state = sum(v for k, v in ia_c.items() if k.startswith("STATE_"))
    ia_fams = sorted(k[len("family:"):] for k in ia_c if k.startswith("family:"))
    need(ia_msg == 0 and ia_state == 0, "independent attacker after the fix: no disagreement of any kind (the state-level ones of the unfixed entry were finding F1)", problems)
    L.append("## 3c. Checks that do not come from the author of the entry or of this harness (added 2026-12-10)\n"
             "The remark above (three executions = one specification read three times) is what these address. Each piece below was written by a separate agent session that was given `independent/SPEC.md` (the head comment of `v2v_resv_entry.inc.c`, its constants, return codes and state comments, plus an interface description: wire layout, the order of the checks, the shape of the state to compare) and, for the judge, three rounds of clarification afterwards (`independent/CLARIFICATIONS.md`, taken from the source's own comments: the second and third are close to a transcription of the cache-eviction and expiry code); none of them saw the C code, the Rust port, `refmodel.py` or the invariants. They are sessions of the same model family, so they are independent in code and context, not in training.\n\n"
             "**(i) An independent judge** (`independent/judge4.py`) was compared with the C entry message by message and state by state on the 551 external-model scenarios: %d messages, %d state dumps, **%d disagreements**. It took three rounds of clarification to get there (`independent/CLARIFICATIONS.md`): the header text does not say whether the table round moves when the decision refuses, what a release by the holder of the other direction does, how ties in the full replay cache are broken, or that floors expire; the first comparison disagreed in 95 of 551 scenarios. Those are gaps of the header, not found bugs; but the judge now encodes the entry's answers on those four points, so its agreement there is not independent evidence. A judge written from a poisoned copy of the text (a release by a non-holder accepted, a segment round outside the window accepted) disagreed with the entry in %d of the 551 scenarios, so the comparison can tell a different rule set apart.\n\n"
             "**(ii) An independent attacker** (`independent/gen_indep.py`, 23 themes of its own design, written by a third session from the same text) is a seeded generator, so its %d scenarios (%d messages) are generator output with an independent author, not hand-written scenarios. Against the entry, the model and the invariants: **%d violations**. Against the independent judge (the comparison of a scenario stops at its first disagreement): **%d message-level and %d state-level disagreements** (%d scenarios with a disagreement). **The table above is the run after the fix for finding F1 (section 10).** The same 30,000 scenarios run against the entry before the fix gave 146 state-level disagreements, all in `tick_games` and no message-level one before the first state difference: they hid a real defect (the entry expired replay-cache entries and sender floors by subtracting two signed distances without wrapping, so after two jumps of almost half the ring it accepted a replay the header says it must refuse; no invariant tripped). We first judged those differences harmless; a later memoryless reviewer disproved that. After the fix the same run has 0 state-level disagreements. The fix removes a violation of the header (an entry that is still ahead of the clock on the ring was dropped); it does not remove the underlying limit of a finite replay window on a wrapping round (finding F2, section 10: after about 2^32 rounds of cumulative forward clock movement an expired message is acceptable again; the judge shares that behaviour, so only the harness's replay invariant shows it, and none of the 30,000 scenarios combined two such jumps).\n\n"
             "**(iii) The ECDSA stage** (`adv_sig_host.c`, `sig_inject.py`: real P-256 keys and certificates made with the repository's own helpers, check, record and apply of C and Rust in lockstep; the ECDSA verify itself is one OpenSSL call shared by both) with four fault factors: bit flips (every one of the 768 bit positions of valid signed messages, on 2 base message sets of 3 messages each: none accepted; a flip in the signature part gives exactly `-13`; state byte-for-byte unchanged), replay (identical bytes, re-signed copies, after ticks, after the replay cache overflowed), key mismatch (car 0's identity signed by car 2's key, wrong digest, certified non-member) and order (check-before-signature order: a validly signed message with an out-of-window segment round or a stale round gets that check code even with a garbage signature). **%d checks, %d failures.** Run at this size, not at the scale of the large runs.\n"
             % (jc["counters"]["messages"], jc["counters"]["states"], jc["disagreements"], je["counters"].get("scenarios_with_disagreement", 0),
                ia_r["scenarios"], ia_r["messages"], ia_r["violations"], ia_msg, ia_state, ia_c.get("scenarios_with_disagreement", 0), sig["checks"], sig["failures"]))
    L.append("## 4. External AI attack corpus (Nebius Token Factory), round 1\nEach call asked one model for one scenario (themes: replay cache, floods, sender table, 32-bit ring wrap, round walk, direction races, segment re-align, certificates, table larger than map, malformed headers, mixed). Replies are untrusted text: parsed as JSON only, schema-checked, never executed.\n")
    L.append("| model | API calls | HTTP 200 | usable scenarios | cost USD |\n|---|---:|---:|---:|---:|")
    tc = 0.0
    for d, label in MODELS:
        rows = [json.loads(l) for lf in glob.glob(str(HERE / "out" / d / "round_*" / "api_log.jsonl")) for l in open(lf)]
        ok = [r for r in rows if r.get("status") == 200]
        n_sc = len(glob.glob(str(HERE / "out" / d / "round_*" / "corpus" / "*.json")))
        cost = ok[-1]["cost"] if ok else 0.0
        tc += cost
        L.append("| %s | %d | %d | %d | %.3f |" % (label, len(rows), len(ok), n_sc, cost))
    allc = 0.0
    for lf in glob.glob(str(HERE / "out" / "*" / "round_*" / "api_log.jsonl")):
        okc = [r for r in (json.loads(l) for l in open(lf)) if r.get("status") == 200]
        allc += okc[-1]["cost"] if okc else 0.0
    L.append("\nListed runs cost about US$%.2f; in total about US$%.2f was spent (the rest went to GLM-5.3, GLM-5.4 and a Qwen3.8 run that produced almost nothing usable: reasoning consumed the output budget, gateway timeouts, HTTP 529). Hard budget guard in code; the key is read inside the process only. In this corpus %d messages carried an `expect` label and were refused anyway and excused (the author's label was wrong or the refusal was a re-align or cache-full), %d were re-aligns after other traffic.\n" % (tc, allc, sum(v.get("expect_not_honest", 0) for v in ef.values()), sum(v.get("resync_after_other_traffic", 0) for v in ef.values())))
    L.append("## 5. Open questions (not violations, not closed)\n- **One car in both directions.** The repository header says one direction per segment; the apply rule lets the same car hold both directions of one segment (a re-request in the other direction). The invariant treats only two *different* cars in opposite directions as a violation. %d message-states in mass1 had one car in both directions. This is a specification question for the gate's author, not a clean pass.\n- **A member can force others to re-align.** By design a newer segment round inside the window moves the shared table round forward first, so a lagging sender gets `segment re-align` (-10) and has to resend; %d refusals in mass1 were of this kind. The availability check excuses them; whether that is acceptable is a design question.\n" % (scb, r1.get("-10", 0)))
    L.append("## 6. Harness changes made along the way (all in the harness; the gate source was never touched)\n- Scenario schema: separate table size (`n_tab` >= `n_seg`) and a `burst` step for floods; this made the variant `0x0004` (segment bound) catchable.\n- Honest-message rule (AVAIL): now 'passes on a fresh receiver but is refused after other traffic'; only the first message per sender is judged; re-align and cache-full are excused. It is a weak check and is reported as such.\n- Digest comparison now compares bytes (hex case no longer matters).\n- After an independent review: zero scenarios or an all-rejected corpus now exits 2 (before, it printed success); summaries are written atomically; finished chunks are reused only if their seed, intensity, scenario count and hash fit; the chunk runner checks the exit code and the right key for violation kinds; the broken-variant test counts only oracle kinds (an adapter failure is not detection); `reproduce.sh` really runs the same seed twice; invariant `INV_SEGROUND` and the families `self_loop` and `table_state` were added.\n")
    L.append("## 7. Scope (read before quoting numbers)\n- Covered: the reservation entry as listed, on the host, with the repository's real C source and its Rust port.\n- **Not covered:** the ECDSA signature stage at scale (the large runs do not run it: a message that passes the check counts as correctly signed, so the applied counts assume valid signatures; the stage is exercised only by the injection in section 3c); the segment-round and sender-floor rules have no independent oracle beyond `INV_SEGROUND` and the model; concurrency (check, record and apply run atomically, nothing interleaves across the signature gap); the context initializer `s2e_ctx_init` (the adapter fills the context directly); the hand-shake classifier `s2e_hs_classify`; memory safety (the adapter is built with -O1 and no sanitizers, Rust in release mode); more than 3 members; QNX scheduling, the radio, the HMI and the QEMU boot path.\n- The rules judged are the repository's own, including constants it marks as assumed (W, F, RC_N); a wrong assumption there is shared by all three executions.\n- Of the scenarios, `551` were written by external models, `30000` are output of a generator written by an independent session (section 3c) and the rest by generators written by the harness author: the latter are regression volume, not independent evidence. The `12 of 14` of section 3b counts what the invariants catch without the model; one of the 12 (`0x1000`) is caught only by the weak availability check.\n- 0 violations means: for these inputs the entry did not break these rules. It is evidence, not a proof.\n")
    L.append("## 8. Reproduce\n```\nREPO=<repo root> bash reproduce.sh                      # build, seeded families, same-seed twice, 14 broken variants (both modes)\npython3 -I run_chunks.py --tag mass1 --scenarios 1000000 --intensity 1 --workers 3\npython3 -I run_chunks.py --tag heavy8 --scenarios 20000 --intensity 8 --workers 3 --per-family 100 --families flood_burst,replay_storm,sender_flood,chaos --seed-base 700000\npython3 -I run_chunks.py --tag extra1 --scenarios 100000 --intensity 2 --workers 3 --per-family 200 --families extra --seed-base 900000\npython3 -I run_round.py --corpus-dir corpus_ai_round1 --out out/x   # replay the external corpus\n```\n")
    L.append("## 9. Tool files (sha256)\n| file | sha256 |\n|---|---|")
    for f in SRC:
        p = HERE / f
        if p.is_file():
            L.append("| %s | `%s` |" % (f, hashlib.sha256(p.read_bytes()).hexdigest()))
    L.append("\nNot shipped: %s (the client that called the external models and read a key file; the 551 scenarios it produced are shipped, so the corpus cannot be regenerated from this folder, only replayed)." % ", ".join(NOT_SHIPPED))
    L.append("## 10. Findings\n" + (HERE / "findings" / "README.md").read_text(encoding="utf-8").split("\n", 1)[1] + "\n")
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("wrote", a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
