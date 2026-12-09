# SPECIFICATION (public text of a reservation-entry gate; this is everything you get)

## Rules (verbatim from the source header)
 * What is here (only the parts that read radio input for the narrow-segment reservation; all simulation values, no real radio):
 *  1. s2e_check: the received reservation message as raw bytes (length, header, relay count, direction, kind, segment ID against the receiver's map,
 *     sender against the receiver's hand-shake members, hand-shake round against the receiver's sliding window, replay cache, segment round against
 *     the same window around the receiver's table round, certificate slot and certificate digest). Decodes the 96-byte wire format of s2r_msg_t
 *     (v2v_spec2_sim.inc.c) little-endian, byte by byte. Reads the window, never changes it.
 *  2. s2e_record: after the signature held, the sender's own window moves forward to a newer round and the signed bytes go into the replay cache.
 *     s2e_win_tick: the receiver's own round clock (300 ms coordination rounds, s2e_round_of_tick) moves the base of every window forward.
 *  3. s2e_apply: the table entry decision of an accepted message (one direction per segment; a release only by a holder; a newer segment round
 *     inside the window moves the table round forward).
 *  4. s2e_hs_classify: the near-range hand-shake answers of one entry query (J17 G5a/G5c: held / stale / free / unknown) from the answer bits the
 *     caller gathered (positions, range and loss stay in C: s2x_hs_query).
 *  The ECDSA check (OpenSSL) stays in C: s2e_accept_with runs check -> signature -> record -> apply.
 * Sliding window (G13b; replaces G13's own "round within +-1, segment round equal"):
 *  - a message whose signed bytes (the 32 bytes the signature covers, so a re-signed copy of the same content is caught as well) are already in the
 *    replay cache is refused (S2E_E_REPLAY; after IEEE 1609.2 replay detection). The cache keeps every entry whose round is not older than the
 *    window (latest - S2E_W). When it is full: an entry already outside the window goes first; otherwise (G13d) the sender with the most entries
 *    pays (the inserting sender on a tie): its oldest entry is dropped and its round becomes THAT SENDER's floor (table w->fl, S2E_WM entries):
 *    that sender's rounds up to the floor are then refused as possible replays, no other sender is touched, so one sender's burst never refuses
 *    another sender's on-time, in-window, new message. A floor table without room refuses the message (S2E_E_FULL, counted: fail closed);
 *  - one window per sender (G13c): its reference round is the later of the receiver's own round (w->latest, moved only by s2e_win_tick) and the
 *    newest round accepted from that sender (table w->mw, S2E_WM = 3 hand-shake members + V2V_RELAY_VOTES entries; an entry is kept only while
 *    the sender is ahead of the receiver's clock). A full table refuses a new sender that is ahead (S2E_E_FULL after the signature, counted in
 *    w->n_full: fail closed, the window state stays bounded);
 *  - a hand-shake round older than the sender's reference by more than S2E_W is refused (S2E_E_ROUND; out-of-order tolerance after the IPsec
 *    anti-replay window);
 *  - a newer round up to S2E_F ahead is accepted and moves that sender's window forward once the signature held; further ahead is refused;
 *  - (G13d) and in any case a round more than S2E_F ahead of the receiver's own clock is refused (S2E_E_ROUND): a sender cannot walk its window
 *    ahead step by step;
 *  - lost rounds do not matter: the next round inside the window is accepted;
 *  - the segment round is judged by the same window around the receiver's table round; outside it the result is S2E_E_RESYNC ("re-align"): the
 *    caller re-aligns through the existing hand-shake query (J17 G5a, s2x_hs_query) instead of trusting either table.
 *  S2E_W = 2 and S2E_F = 7 are ASSUMED constants (GAP_QUEUE_20261112 section 30: W after the out-of-order estimate of RFC 4302/4303/6479, F about
 *  2 s at 300 ms a round after the 1-2 s retransmission timeout of vehicle coordination studies). S2E_RC_N = 64 cache entries is ASSUMED as well
 *  (3-car hand-shake, W + F + 1 = 10 rounds); a full cache costs availability of old rounds only, never a replay. The cache is shared by all
 *  senders (its key holds the sender's ID, so it never refuses one sender for another's message; one shared bound instead of one per sender).
 * Round unit (G13c, external check V1B item 4): a round of this entry is the 300 ms SPEC 2 coordination round (S2_ROUND_TICKS x S2_TICK_S,
 *  v2v_spec2.inc.c), the round the hand-shake query runs in; NOT the 62.5 ms vote round of the base protocol (V2V_VOTE_ROUNDS_PER_S = 16,
 *  include/v2v_ephemeral.h). s2e_round_of_tick converts the 100 ms simulation tick; W = 0.6 s, F = 2.1 s.
 * Other rules against s2r_accept (J16; unchanged and still used by S42): exact length, kind must be REQ or REL (s2r_accept took any other kind as a
 * request), segment ID below the receiver's own segment count (not only below S2_MAX_SEG), a message carrying the receiver's own ID is refused,
 * certificate digest checked before the signature, a release from a car that holds nothing is refused (s2r_accept ignored it silently).

## Constants
#define S2E_LEN        96u          /* sizeof(s2r_msg_t) */
#define S2E_SIGNED     32u          /* bytes covered by the signature (offsetof(s2r_msg_t, sig)); also the replay-cache key */
#define S2E_MAGIC      0x524Eu      /* = S2R_MAGIC */
#define S2E_VERSION    1u           /* = S2R_VERSION */
#define S2E_REQ        1u           /* = S2R_REQ */
#define S2E_REL        2u           /* = S2R_REL */
#define S2E_MAX_CERT   32u          /* certificate slots the entry knows (the holder bit is the slot) */
#define S2E_W          2u           /* ASSUMED (GAP_QUEUE_20261112 s.30): rounds a message may lag behind the latest round (out of order) */
#define S2E_F          7u           /* ASSUMED (GAP_QUEUE_20261112 s.30): rounds a message may lead the latest round (about 2 s at 300 ms) */
#define S2E_RC_N       64u          /* ASSUMED: replay-cache entries (a full cache raises the floor, see above) */
#define S2E_WM         9u           /* per-sender windows: 3 hand-shake members + V2V_RELAY_VOTES (relay limit, include/v2v_ephemeral.h) */
#define S2E_ROUND_TICKS 3u          /* = S2_ROUND_TICKS: one coordination round = 3 ticks of 100 ms = 300 ms */
#define S2E_N_FWD      0x400000u    /* = S2N_J16_FWD (relay control: relayed copies and non-members accepted) */
#define S2E_N_BIDIR    0x100000u    /* = S2N_J16_BIDIR (both directions may hold) */

## Return codes
#define S2E_OK          0
#define S2E_E_LEN      -1           /* NULL buffer or length != 96 */
#define S2E_E_HDR      -2           /* magic or version */
#define S2E_E_HOPS     -3           /* relayed copy (hops != 0) */
#define S2E_E_DIR      -4           /* direction not +1 / -1 */
#define S2E_E_KIND     -5           /* kind not REQ / REL */
#define S2E_E_SEG      -6           /* segment ID not in the receiver's map */
#define S2E_E_SELF     -7           /* the receiver's own ID */
#define S2E_E_MEMBER   -8           /* sender not a member of the receiver's hand-shake */
#define S2E_E_ROUND    -9           /* hand-shake round older than latest - W or newer than latest + F */
#define S2E_E_RESYNC   -10          /* segment round outside the window around the receiver's table round: re-align through the G5a query */
#define S2E_E_CERT     -11          /* no certificate of the sender */
#define S2E_E_DIGEST   -12          /* certificate digest differs */
#define S2E_E_SIG      -13          /* ECDSA signature (C only) */
#define S2E_E_DIRCONF  -14          /* refused by the one-direction rule */
#define S2E_E_NOTHELD  -15          /* release by a car that holds nothing */
#define S2E_E_ARG      -16          /* bad call (NULL context / window / table, slot or segment out of range): never from radio data */
#define S2E_E_REPLAY   -17          /* the same signed bytes were already accepted, or the round is at or below the replay-cache floor */
#define S2E_E_FULL     -18          /* s2e_record: sender table or floor table full (fail closed, counted in n_full) */

## State layout comments
/* the receiver's view (trusted, filled by the receiver; same layout as resv_entry.rs Ctx) */
typedef struct {
    uint32_t self_id;                       /* the receiver's pseudo-ID */
    uint32_t n_mem;                         /* hand-shake members (at most 3 are read) */
    uint32_t mem[3];
    uint32_t ncert;                         /* certificates (at most S2E_MAX_CERT are read); the slot is the holder bit */
    uint32_t cert_id[S2E_MAX_CERT];
    uint8_t  cert_dig[S2E_MAX_CERT][8];     /* v2v_cert_digest of each certificate */
    uint32_t n_seg;                         /* single-lane segments of the receiver's map */
    uint32_t neg;                           /* low 32 bits of the S2N mask (S2E_N_FWD, S2E_N_BIDIR are read) */
    uint32_t eneg;                          /* S2E_X_* negative controls */
} s2e_ctx_t;
/* one replay-cache entry and the receiver's sliding window (receiver state; same layout as resv_entry.rs RcEntry / Win) */
typedef struct {
    uint32_t round;                         /* hand-shake round of the cached message */
    uint32_t used;                          /* nonzero: entry in use */
    uint8_t  key[S2E_SIGNED];               /* the signed bytes of the message */
} s2e_rc_t;
typedef struct {
    uint32_t id;                            /* sender pseudo-ID */
    uint32_t latest;                        /* newest round accepted from it (ahead of the receiver's clock while the entry is used) */
    uint32_t used;                          /* nonzero: entry in use */
    uint32_t pad;
} s2e_mw_t;
typedef struct {
    uint32_t id;                            /* sender pseudo-ID */
    uint32_t floor;                         /* this sender's rounds at or below it are refused (an in-window entry of it was dropped) */
    uint32_t used;                          /* nonzero: entry in use */
    uint32_t pad;
} s2e_fl_t;
typedef struct {
    uint32_t latest;                        /* the receiver's own hand-shake round (s2e_win_tick; G13b control 0x800: also the newest accepted) */
    uint32_t n_evict;                       /* entries dropped from a full cache */
    uint32_t n_full;                        /* messages refused because the sender table or the floor table was full */
    uint32_t pad;
    s2e_mw_t mw[S2E_WM];
    s2e_fl_t fl[S2E_WM];                    /* G13d: per-sender floors */
    s2e_rc_t rc[S2E_RC_N];
} s2e_win_t;
/* the decoded message (no padding: 96 bytes; same layout as resv_entry.rs Msg) */

# INTERFACE YOU MUST IMPLEMENT (Python 3, standard library only, one file)

Wire format of a message (96 bytes, little-endian, packed): magic u16 @0 | version u8 @2 | hops u8 @3 | sender pseudo_id u32 @4 | hand-shake round u32 @8 |
plan_hash u32 @12 | direction i8 @16 (+1 or -1) | kind u8 @17 (1 = request, 2 = release) | segment id u16 @18 | segment round u32 @20 | certificate digest 8 bytes @24 |
signature 64 bytes @32. The first 32 bytes are the signed bytes (replay-cache key). In this task the signature is NEVER checked: treat every message that passes
the check as correctly signed. Rounds are 32-bit ring numbers: "a is d ahead of b" means d = ((a - b) mod 2^32) read as a signed 32-bit number.

```python
class Judge4:
    def __init__(self, self_id, members, certs, n_seg, neg, round0, n_tab):
        # members: list of 3 pseudo-ids (hand-shake members; the receiver itself may be one of them). certs: list of (pseudo_id, digest_bytes8), index = certificate slot,
        # at most 32; if two certificates carry the same id, the lowest slot wins when looking up the sender. n_seg: segments of the receiver's map. n_tab: size of the
        # reservation table (>= n_seg). neg: bit mask, only 0x400000 (relay switch) and 0x100000 (both directions may hold) matter. round0: the receiver's own round at start.
    def set_seg(self, i, rnd, pos, neg_bits): ...   # initial table entry i: round, holders travelling +s (bit = certificate slot), holders travelling -s
    def tick(self, r): ...                           # the receiver's own round clock is set forward to r (never backward: a smaller or equal r changes nothing, judged on the 32-bit ring)
    def msg(self, buf):                              # buf: bytes of any length or None/b"" (length 0). Returns (rc, slot, rr, ae)
        # rc: 0 or the negative check code from the list below. slot: certificate slot of the sender when found, else -1.
        # rr: result of recording, only when rc == 0: 0 on success, -18 (S2E_E_FULL) if a table was full and the message is refused; otherwise -99.
        # ae: result of the table decision, only when rr == 0: 0, -14, -15 or -16; otherwise -99.
    def state(self):
        # returns a dict: {"latest": int, "n_evict": int, "n_full": int, "mw": {sender_id: newest_round}, "fl": {sender_id: floor},
        #                  "rc": sorted list of (round, signed_bytes32), "tab": [(pos, neg_bits, round) for each table entry]}
```
Checks run in this order and the first failing one decides rc: length (-1), magic/version (-2), hops (-3), direction (-4), kind (-5), segment id (-6), receiver's own id (-7),
sender is a member (-8), hand-shake round window incl. the receiver-clock cap (-9), replay cache and sender floor (-17), segment round window (-10), certificate slot (-11),
certificate digest (-12). After rc == 0 the message is recorded, and if recording succeeded the table decides (-14 one-direction conflict, -15 release by a non-holder).
The table entry of a segment keeps: holders going +s (bit per certificate slot), holders going -s, and a round. A request adds the sender's slot bit to the holders of its direction;
a release removes it. Where this text does not decide a detail, choose the most natural reading AND list that choice in a comment block "# SPEC GAPS" at the top of the file (one line per gap: what was unclear, what you chose).
