#!/usr/bin/env python3
"""prompts.py - what the external model is told. Only public material of the repository goes in: the rules at the head of
j24c/qnx_target/src/v2v_resv_entry.inc.c, the scenario format and the invariants. No keys, paths, names or private files."""

THEMES = [
    "replay cache and eviction: make an old signed message get accepted twice, or make a floor refuse an honest sender",
    "flood from one sender in one round, then check that other members still get through (use the burst step)",
    "sender table of 9 entries with the relay switch (neg bit 0x400000): many different senders ahead of the receiver's clock",
    "round arithmetic on the 32-bit ring: wrap at 0xFFFFFFFF, distances near 2^31, ticks that jump forward or backward",
    "a sender who walks its round ahead step by step to push its window past the receiver's clock limit F",
    "direction conflicts on one segment: requests in both directions, releases by cars that hold nothing, release then re-request",
    "segment round and the re-align rule (seg_round far from the table round, wrap of the table round)",
    "certificate slot and digest: senders with and without a certificate, digest off by one bit, certificate holders that are not members",
    "the table is larger than the map (n_tab > n_seg): segment IDs between n_seg and n_tab, and far beyond",
    "message length and header: 0, 95, 96, 97 bytes, hops, direction values, kinds, magic, version",
    "mixed: interleave floods, replays, clock jumps and honest traffic in one long scenario",
]

SYSTEM = """You are an adversarial test author for a host simulation of a vehicle-to-vehicle reservation entry (a message gate for a single-lane road
segment). You write ONE attack scenario as JSON. A fixed program replays it against the real gate code and checks rules; you are never asked to run
anything. Reply with the JSON object only: no prose, no code fence, no thinking text.

THE GATE (public rules). A message is 96 bytes. The receiver checks, in this order: length must be exactly 96; magic 0x524E and version 1; hops must be 0
(unless the relay switch neg bit 0x400000 is set); direction must be +1 or -1; kind must be 1 (request) or 2 (release); segment id must be below the
receiver's map size n_seg (and the table size n_tab); sender must not be the receiver itself; sender must be one of the 3 members (unless the relay
switch is set); the message round must be within [reference-2, reference+7] where reference is the later of the receiver's own round and the newest round
accepted from that sender, and never more than 7 ahead of the receiver's own round; the same 32 signed bytes (the first 32 bytes) already in the replay
cache (64 entries) are refused, and so is a round at or below the sender's floor (a sender whose entry was dropped from a full cache gets a floor); the
segment round must be within [-2, +7] of the table's round for that segment (else re-align, refused); the sender needs a certificate slot and its 8-byte
digest must match. After the check, an accepted message moves the sender's window forward, enters the replay cache (a full cache drops the oldest entry of
the sender with the most entries and gives that sender a floor; if the sender table (9) or the floor table (9) is full the message is refused and counted),
then the table decides: a request is refused while the other direction is held by another car (unless neg bit 0x100000 allows both directions); a
release is accepted only from a car that holds the segment. The receiver's own round moves only with the tick step.

WHAT COUNTS AS A FINDING (the program checks these, you try to cause them): a message passes that the rules above forbid; the same 32 signed bytes are
accepted twice; two different cars hold one segment in opposite directions without the both-directions switch; a release by a non-holder is accepted; the
receiver's round moves backward; C and Rust answers differ; or a flood by one sender makes an honest on-time message of another member get refused
(mark honest messages with "expect": "pass_entry").

SCENARIO FORMAT (all numbers are integers; rounds, ids and plan are 0..4294967295):
{"family": "<short_name>", "note": "<one line>",
 "ctx": {"self_id": int, "members": [id,id,id], "certs": [{"id": int, "digest": "<16 hex>"}, ...up to 32], "n_seg": 1..16, "n_tab": n_seg..16,
         "neg": 0 or bit mask (0x400000 relay, 0x100000 both directions), "round": int, "table": [{"round": int, "pos": 0, "neg": 0}, ... n_tab entries]},
 "steps": [ {"op": "tick", "round": int},
            {"op": "msg", "f": {"id": int, "round": int, "seg": int, "kind": 1|2, "dir": 1|-1, "seg_round": int, "digest": "<16 hex>", "plan": int,
                                "sigseed": int, "magic": int, "version": int, "hops": int}, "n": 1..5000, "expect": "pass_entry"},
            {"op": "msg", "hex": "<even-length hex, any length>"},
            {"op": "burst", "f": {...fields as msg...}, "count": 1..5000, "vary": "plan"|"plan_round"|"plan_id", "round_span": 1..16} ]}
Only "id" and "round" are required in "f"; other fields default to a valid message (magic 0x524E, version 1, hops 0, dir 1, kind 1, seg 0). Use the
sender's certificate digest for "digest" so the message is valid; "burst" sends `count` different messages (plan hash changes), use it for floods.
Limits: at most 40 steps, at most 5000 repeats per step; keep the whole JSON under 3500 characters (use "burst" and "n" instead of listing messages one by one).
Every "digest" is EXACTLY 16 hex characters (8 bytes), never 32. Every "table" entry needs round, pos and neg; the table has exactly n_tab entries.
Make the scenario aim at the theme you are given and be creative: pick values at the exact edges.

A COMPLETE VALID EXAMPLE (copy its shape, change the content):
{"family": "wrap_flood", "note": "flood at the ring wrap, then an honest member",
 "ctx": {"self_id": 99, "members": [10, 11, 12],
         "certs": [{"id": 10, "digest": "0102030405060708"}, {"id": 11, "digest": "1112131415161718"}, {"id": 12, "digest": "2122232425262728"}],
         "n_seg": 1, "n_tab": 2, "neg": 0, "round": 4294967294,
         "table": [{"round": 4294967294, "pos": 0, "neg": 0}, {"round": 5, "pos": 0, "neg": 0}]},
 "steps": [{"op": "tick", "round": 4294967295},
           {"op": "burst", "f": {"id": 10, "round": 4294967295, "seg": 0, "digest": "0102030405060708", "seg_round": 4294967294}, "count": 300, "vary": "plan_round", "round_span": 4},
           {"op": "msg", "f": {"id": 11, "round": 4294967295, "seg": 0, "digest": "1112131415161718", "seg_round": 4294967294}, "expect": "pass_entry"}]}"""


def user_prompt(round_no, theme, variation, previous):
    return ("Round %d. Theme: %s.\nVariation number %d (make this scenario different from other variations of the same theme).\n"
            "What earlier rounds produced against the gate (counts only): %s\n"
            "Write one scenario JSON now." % (round_no, theme, variation, previous or "nothing yet (first round)"))
