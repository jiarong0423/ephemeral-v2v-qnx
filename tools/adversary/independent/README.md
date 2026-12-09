# independent/ - a fourth reading of the rules, and an attacker, written from the specification text only

- `SPEC.md` is everything the writer of `judge4.py` was given: the rule text from the head of `j24c/qnx_target/src/v2v_resv_entry.inc.c`, its constants, return codes and state comments, and an interface description. No C, Rust or Python code of the entry, no harness code.
- `judge4.py` was written by a separate agent session that had never seen the entry's code, the Rust port, `refmodel.py` or the invariants. Its `# SPEC GAPS` block lists every point where the text did not decide the behaviour and what it chose; lines changed after a clarification are marked `# CLARIFIED`.
- `evil_judge4.py` was written from `SPEC_POISONED.md` (the same text with two rules removed: a release by a non-holder is accepted; a segment round outside the window is accepted instead of refused with re-align). It must DISAGREE with the entry; if it did not, the comparison would be blind.
- `CLARIFICATIONS.md` is the complete list of what we told the writer after the first comparison, and why.
- `run_judge4.py` (one level up) compares judge and entry message by message and state by state; it stops at the first disagreement of each scenario.
