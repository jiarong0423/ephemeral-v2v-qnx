/* adv_sig_host.c - host adapter that DRIVES THE ECDSA STAGE (the one adv_host.c leaves out).
 * It runs s2e_accept_with = check -> ECDSA verify (OpenSSL) -> record -> apply, with real P-256 keys and certificates made by the repository's own helpers
 * (v2v_key_generate, v2v_cert_issue, v2v_sign_raw), once with the C entry functions and once with the Rust port's functions, in lockstep.
 *   KEYS n                      make a fleet CA and n vehicle keys + certificates (n <= 8); slot k has pseudo-ID 0x5100 + k; the first three are the hand-shake members
 *   INIT self_slot n_seg neg round n_tab    reset windows and tables (keys stay); receiver = certificate slot self_slot
 *   DIG slot                    -> "D <16 hex>" certificate digest
 *   SIGN slot hex32             -> "G <128 hex>" signature of the 32 bytes by the key of that slot
 *   TICK round                  -> "T"
 *   SEG seg round pos neg       set a table entry (both copies)
 *   ACC hex                     -> "A c_rc r_rc EQ" run the whole entry on the bytes (any length); EQ = 1 if C and Rust state are byte-equal
 *   ST                          -> "S <fnv of C window+table>" so a caller can see "state unchanged"
 *   QUIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#ifndef V2V_C_SOURCE
#error "compile with -DV2V_C_SOURCE='\"<repo>/j24c/qnx_target/src/v2v_ttl_resmgr.c\"'"
#endif
#define main v2v_orig_main
#include V2V_C_SOURCE
#undef main
#ifndef V2V_RESV_ENTRY
#error "build with -DV2V_SPEC2 -DV2V_RESV_ENTRY"
#endif
#define MAX_SEG 16
#define MAX_VEH 8
static s2e_ctx_t g_ctx;
static s2e_win_t g_win[2];
static s2k_resv_t g_tab[2][MAX_SEG];
static uint32_t g_ntab = 0;
static EVP_PKEY *g_ca, *g_key[MAX_VEH];
static v2v_cert_t g_cert[MAX_VEH];
static int g_nveh = 0;

void rust_eh_personality(void) {}
extern int v2v_rs_s2e_check(const s2e_ctx_t *, const s2e_win_t *, const s2k_resv_t *, uint32_t, const uint8_t *, size_t, s2e_msg_t *, int32_t *);
extern int v2v_rs_s2e_record(const s2e_ctx_t *, s2e_win_t *, const uint8_t *, size_t);
extern int v2v_rs_s2e_win_tick(s2e_win_t *, uint32_t);
extern int v2v_rs_s2e_apply(const s2e_ctx_t *, s2k_resv_t *, uint32_t, const s2e_msg_t *, int32_t);

static int hexval(int c) { if (c >= '0' && c <= '9') return c - '0'; if (c >= 'a' && c <= 'f') return c - 'a' + 10; if (c >= 'A' && c <= 'F') return c - 'A' + 10; return -1; }
static long unhex(const char *s, uint8_t *out, size_t cap) {
    size_t n = strlen(s);
    if (n % 2u != 0u || n / 2u > cap) return -1;
    for (size_t i = 0; i < n / 2u; ++i) { int a = hexval(s[2 * i]), b = hexval(s[2 * i + 1]); if (a < 0 || b < 0) return -1; out[i] = (uint8_t)(a * 16 + b); }
    return (long)(n / 2u);
}
static uint64_t fnv(const uint8_t *p, size_t n) { uint64_t h = 1469598103934665603ULL; for (size_t i = 0; i < n; ++i) { h ^= p[i]; h *= 1099511628211ULL; } return h; }

int main(void) {
    static char line[1 << 16];
    memset(&g_ctx, 0, sizeof(g_ctx)); memset(g_win, 0, sizeof(g_win)); memset(g_tab, 0, sizeof(g_tab));
    while (fgets(line, sizeof(line), stdin) != NULL) {
        char *save = NULL;
        char *cmd = strtok_r(line, " \t\r\n", &save);
        if (cmd == NULL) { printf("E empty\n"); fflush(stdout); continue; }
        if (strcmp(cmd, "QUIT") == 0) break;
        if (strcmp(cmd, "KEYS") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save);
            long n = a ? strtol(a, NULL, 10) : 0;
            if (n < 3 || n > MAX_VEH) { printf("E keys\n"); fflush(stdout); continue; }
            for (int i = 0; i < g_nveh; ++i) EVP_PKEY_free(g_key[i]);
            EVP_PKEY_free(g_ca);
            g_nveh = 0;
            uint32_t now_s = v2v_trust_clock_s();
            g_ca = v2v_key_generate();
            int ok = g_ca != NULL;
            for (int v = 0; v < n && ok; ++v) {
                g_key[v] = v2v_key_generate();
                ok = g_key[v] != NULL && v2v_cert_issue(g_ca, g_key[v], 0x5100u + (uint32_t)v, V2V_VEH_ACKERMANN_SUV, now_s - 1, now_s + 3600, &g_cert[v]) == 0;
                if (ok) g_nveh = v + 1;
            }
            printf(ok ? "OK\n" : "E keys\n");
        } else if (strcmp(cmd, "INIT") == 0) {
            char *t[5]; int ok = g_nveh >= 3;
            for (int i = 0; i < 5; ++i) { t[i] = strtok_r(NULL, " \t\r\n", &save); if (!t[i]) ok = 0; }
            if (!ok) { printf("E init\n"); fflush(stdout); continue; }
            unsigned self = (unsigned)strtoul(t[0], NULL, 10), n_seg = (unsigned)strtoul(t[1], NULL, 10);
            uint32_t neg = (uint32_t)strtoul(t[2], NULL, 10), round = (uint32_t)strtoul(t[3], NULL, 10), nt = (unsigned)strtoul(t[4], NULL, 10);
            if (self >= (unsigned)g_nveh || nt > MAX_SEG || n_seg > nt) { printf("E init\n"); fflush(stdout); continue; }
            uint32_t mem[3] = {g_cert[0].pseudo_id, g_cert[1].pseudo_id, g_cert[2].pseudo_id};
            memset(&g_ctx, 0, sizeof(g_ctx)); memset(g_tab, 0, sizeof(g_tab));
            s2e_ctx_init(&g_ctx, g_cert[self].pseudo_id, mem, 3, g_cert, (uint32_t)g_nveh, n_seg, neg);
            g_ntab = nt;
            s2e_win_init(&g_win[0], round); s2e_win_init(&g_win[1], round);
            printf("OK\n");
        } else if (strcmp(cmd, "DIG") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save);
            unsigned s = a ? (unsigned)strtoul(a, NULL, 10) : 99;
            if (s >= (unsigned)g_nveh) { printf("E dig\n"); fflush(stdout); continue; }
            uint8_t d[8]; v2v_cert_digest(&g_cert[s], d);
            printf("D"); printf(" "); for (int i = 0; i < 8; ++i) printf("%02x", d[i]); printf("\n");
        } else if (strcmp(cmd, "SIGN") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save), *b = strtok_r(NULL, " \t\r\n", &save);
            uint8_t m[32], sig[64];
            unsigned s = a ? (unsigned)strtoul(a, NULL, 10) : 99;
            if (!b || s >= (unsigned)g_nveh || unhex(b, m, 32) != 32 || v2v_sign_raw(g_key[s], m, 32, sig) != 0) { printf("E sign\n"); fflush(stdout); continue; }
            printf("G "); for (int i = 0; i < 64; ++i) printf("%02x", sig[i]); printf("\n");
        } else if (strcmp(cmd, "TICK") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save);
            if (!a) { printf("E tick\n"); fflush(stdout); continue; }
            uint32_t r = (uint32_t)strtoul(a, NULL, 10);
            s2e_win_tick(&g_win[0], r); v2v_rs_s2e_win_tick(&g_win[1], r);
            printf("T\n");
        } else if (strcmp(cmd, "SEG") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save), *b = strtok_r(NULL, " \t\r\n", &save), *c = strtok_r(NULL, " \t\r\n", &save), *d = strtok_r(NULL, " \t\r\n", &save);
            if (!a || !b || !c || !d || strtoul(a, NULL, 10) >= g_ntab) { printf("E seg\n"); fflush(stdout); continue; }
            unsigned s = (unsigned)strtoul(a, NULL, 10);
            for (int k = 0; k < 2; ++k) { g_tab[k][s].round = (uint32_t)strtoul(b, NULL, 10); g_tab[k][s].pos = (uint32_t)strtoul(c, NULL, 10); g_tab[k][s].neg_ = (uint32_t)strtoul(d, NULL, 10); }
            printf("OK\n");
        } else if (strcmp(cmd, "ACC") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save);
            static uint8_t buf[4096];
            long n = a ? unhex(a, buf, sizeof(buf)) : 0;
            if (n < 0) { printf("E msg\n"); fflush(stdout); continue; }
            const uint8_t *b = n == 0 ? NULL : buf;
            int acc0 = 0, ref0 = 0, acc1 = 0, ref1 = 0;
            int c = s2e_accept_with(s2e_check, s2e_record, s2e_apply, &g_ctx, &g_win[0], g_tab[0], g_ntab, g_cert, g_nveh, b, (size_t)n, &acc0, &ref0);
            int r = s2e_accept_with(v2v_rs_s2e_check, v2v_rs_s2e_record, v2v_rs_s2e_apply, &g_ctx, &g_win[1], g_tab[1], g_ntab, g_cert, g_nveh, b, (size_t)n, &acc1, &ref1);
            printf("A %d %d %d\n", c, r, memcmp(&g_win[0], &g_win[1], sizeof(g_win[0])) == 0 && memcmp(g_tab[0], g_tab[1], sizeof(g_tab[0])) == 0);
        } else if (strcmp(cmd, "ST") == 0) {
            uint64_t h = fnv((const uint8_t *)&g_win[0], sizeof(g_win[0])) ^ (fnv((const uint8_t *)g_tab[0], sizeof(g_tab[0])) * 31u);
            printf("S %016llx\n", (unsigned long long)h);
        } else {
            printf("E unknown\n");
        }
        fflush(stdout);
    }
    return 0;
}
