/* adv_host.c - host adapter for the adversary harness (QNX-Ephemeral-V2V reservation entry).
 * Includes the real C source of the repository (v2v_ttl_resmgr.c, main renamed, built with -DV2V_SPEC2 -DV2V_RESV_ENTRY, exactly as
 * rust_port/tests/diff_harness_resv.c does) and drives s2e_check -> s2e_record -> s2e_apply from a line protocol on stdin.
 * The ECDSA stage (OpenSSL, between check and record in s2e_accept_with) is NOT driven: a message that passed the check counts as
 * "signature held". Every command answers with exactly one line. Two implementations run in lockstep on the same input: the C one (slot 0)
 * and the Rust port of rust_port/src/resv_entry.rs (slot 1, linked as a static library, cargo features c_lib,resv_entry).
 *   INIT self n_mem m0 m1 m2 ncert n_seg neg eneg round n_tab   reset context, window and table (n_seg <= n_tab <= 16); eneg = negative-control bits;
 *                                                        n_tab = entries of the reservation table (the receiver's map has n_seg of them)
 *   CERT slot id digest16hex                              certificate slot (slot < 32)
 *   SEG seg round pos neg                                 set one table entry
 *   TICK round                                            s2e_win_tick                                  -> "T c_rc r_rc"
 *   MSG hex                                               any length (0 = NULL buffer)                  -> "M c_check c_slot c_record c_apply r_check r_slot r_record r_apply"
 *   ST                                                    canonical state of C, then of Rust            -> "S <c state> ## <rust state> EQ <1 if the raw bytes are equal>"
 *   QUIT
 * record / apply are not run when the check refused; a record that refused skips apply (as s2e_accept_with). Not run = -99. */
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
static s2e_ctx_t g_ctx;
static s2e_win_t g_win[2];
static s2k_resv_t g_tab[2][MAX_SEG];
static uint32_t g_ntab = 0;

/* the precompiled Rust core library refers to an unwinding hook the abort-on-panic build never calls */
void rust_eh_personality(void) {}
extern int v2v_rs_s2e_check(const s2e_ctx_t *, const s2e_win_t *, const s2k_resv_t *, uint32_t, const uint8_t *, size_t, s2e_msg_t *, int32_t *);
extern int v2v_rs_s2e_record(const s2e_ctx_t *, s2e_win_t *, const uint8_t *, size_t);
extern int v2v_rs_s2e_win_tick(s2e_win_t *, uint32_t);
extern int v2v_rs_s2e_apply(const s2e_ctx_t *, s2k_resv_t *, uint32_t, const s2e_msg_t *, int32_t);
extern void v2v_rs_s2e_layout(uint64_t *out);

static int hexval(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
/* returns the byte count, or -1 on a bad hex string */
static long unhex(const char *s, uint8_t *out, size_t cap) {
    size_t n = strlen(s);
    if (n % 2u != 0u || n / 2u > cap) return -1;
    for (size_t i = 0; i < n / 2u; ++i) {
        int a = hexval(s[2 * i]), b = hexval(s[2 * i + 1]);
        if (a < 0 || b < 0) return -1;
        out[i] = (uint8_t)(a * 16 + b);
    }
    return (long)(n / 2u);
}
static uint64_t fnv(const uint8_t *p, size_t n) {
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < n; ++i) { h ^= p[i]; h *= 1099511628211ULL; }
    return h;
}
static void print_state_one(const s2e_win_t *w, const s2k_resv_t *tab) {
    printf("%u %u %u MW", w->latest, w->n_evict, w->n_full);
    for (int i = 0; i < (int)S2E_WM; ++i) {
        if (w->mw[i].used) printf(" %u:%u", w->mw[i].id, w->mw[i].latest); else printf(" -");
    }
    printf(" FL");
    for (int i = 0; i < (int)S2E_WM; ++i) {
        if (w->fl[i].used) printf(" %u:%u", w->fl[i].id, w->fl[i].floor); else printf(" -");
    }
    printf(" RC");
    for (int i = 0; i < (int)S2E_RC_N; ++i) {
        if (w->rc[i].used) printf(" %u:%016llx", w->rc[i].round, (unsigned long long)fnv(w->rc[i].key, S2E_SIGNED)); else printf(" -");
    }
    printf(" TAB");
    for (uint32_t i = 0; i < g_ntab; ++i) printf(" %u:%u:%u", tab[i].pos, tab[i].neg_, tab[i].round);
}
static void print_state(void) {
    printf("S ");
    print_state_one(&g_win[0], g_tab[0]);
    printf(" ## ");
    print_state_one(&g_win[1], g_tab[1]);
    printf(" EQ %d\n", memcmp(&g_win[0], &g_win[1], sizeof(g_win[0])) == 0 && memcmp(g_tab[0], g_tab[1], sizeof(g_tab[0])) == 0);
}

int main(void) {
    static char line[1 << 16];
    memset(&g_ctx, 0, sizeof(g_ctx)); memset(g_win, 0, sizeof(g_win)); memset(g_tab, 0, sizeof(g_tab));
    while (fgets(line, sizeof(line), stdin) != NULL) {
        char *save = NULL;
        char *cmd = strtok_r(line, " \t\r\n", &save);
        if (cmd == NULL) { printf("E empty\n"); fflush(stdout); continue; }
        if (strcmp(cmd, "QUIT") == 0) break;
        if (strcmp(cmd, "INIT") == 0) {
            unsigned long v[11]; int ok = 1;
            for (int i = 0; i < 11; ++i) { char *t = strtok_r(NULL, " \t\r\n", &save); if (t == NULL) { ok = 0; break; } v[i] = strtoul(t, NULL, 10); }
            if (!ok || v[10] > MAX_SEG || v[6] > v[10]) { printf("E init\n"); fflush(stdout); continue; }
            memset(&g_ctx, 0, sizeof(g_ctx)); memset(g_tab, 0, sizeof(g_tab));
            g_ctx.self_id = (uint32_t)v[0]; g_ctx.n_mem = (uint32_t)v[1];
            g_ctx.mem[0] = (uint32_t)v[2]; g_ctx.mem[1] = (uint32_t)v[3]; g_ctx.mem[2] = (uint32_t)v[4];
            g_ctx.ncert = (uint32_t)v[5]; g_ctx.n_seg = (uint32_t)v[6]; g_ctx.neg = (uint32_t)v[7]; g_ctx.eneg = (uint32_t)v[8];
            g_ntab = (uint32_t)v[10];
            s2e_win_init(&g_win[0], (uint32_t)v[9]); s2e_win_init(&g_win[1], (uint32_t)v[9]);
            printf("OK\n");
        } else if (strcmp(cmd, "CERT") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save), *b = strtok_r(NULL, " \t\r\n", &save), *c = strtok_r(NULL, " \t\r\n", &save);
            uint8_t dg[8];
            if (!a || !b || !c || strtoul(a, NULL, 10) >= S2E_MAX_CERT || unhex(c, dg, 8) != 8) { printf("E cert\n"); fflush(stdout); continue; }
            unsigned slot = (unsigned)strtoul(a, NULL, 10);
            g_ctx.cert_id[slot] = (uint32_t)strtoul(b, NULL, 10); memcpy(g_ctx.cert_dig[slot], dg, 8);
            printf("OK\n");
        } else if (strcmp(cmd, "SEG") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save), *b = strtok_r(NULL, " \t\r\n", &save), *c = strtok_r(NULL, " \t\r\n", &save), *d = strtok_r(NULL, " \t\r\n", &save);
            if (!a || !b || !c || !d || strtoul(a, NULL, 10) >= g_ntab) { printf("E seg\n"); fflush(stdout); continue; }
            unsigned s = (unsigned)strtoul(a, NULL, 10);
            for (int k = 0; k < 2; ++k) { g_tab[k][s].round = (uint32_t)strtoul(b, NULL, 10); g_tab[k][s].pos = (uint32_t)strtoul(c, NULL, 10); g_tab[k][s].neg_ = (uint32_t)strtoul(d, NULL, 10); }
            printf("OK\n");
        } else if (strcmp(cmd, "TICK") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save);
            if (!a) { printf("E tick\n"); fflush(stdout); continue; }
            uint32_t r = (uint32_t)strtoul(a, NULL, 10);
            int c = s2e_win_tick(&g_win[0], r), rs = v2v_rs_s2e_win_tick(&g_win[1], r);
            printf("T %d %d\n", c, rs);
        } else if (strcmp(cmd, "MSG") == 0) {
            char *a = strtok_r(NULL, " \t\r\n", &save);
            static uint8_t buf[4096];
            long n = a ? unhex(a, buf, sizeof(buf)) : 0;
            if (n < 0) { printf("E msg\n"); fflush(stdout); continue; }
            int out[2][4];
            for (int k = 0; k < 2; ++k) {
                s2e_msg_t m; int32_t slot = -1; int rr = -99, ae = -99;
                const uint8_t *b = n == 0 ? NULL : buf;
                int rc = k == 0 ? s2e_check(&g_ctx, &g_win[0], g_tab[0], g_ntab, b, (size_t)n, &m, &slot)
                                : v2v_rs_s2e_check(&g_ctx, &g_win[1], g_tab[1], g_ntab, b, (size_t)n, &m, &slot);
                if (rc == S2E_OK) {
                    rr = k == 0 ? s2e_record(&g_ctx, &g_win[0], buf, (size_t)n) : v2v_rs_s2e_record(&g_ctx, &g_win[1], buf, (size_t)n);
                    if (rr >= 0) ae = k == 0 ? s2e_apply(&g_ctx, g_tab[0], g_ntab, &m, slot) : v2v_rs_s2e_apply(&g_ctx, g_tab[1], g_ntab, &m, slot);
                }
                out[k][0] = rc; out[k][1] = (int)slot; out[k][2] = rr; out[k][3] = ae;
            }
            printf("M %d %d %d %d %d %d %d %d\n", out[0][0], out[0][1], out[0][2], out[0][3], out[1][0], out[1][1], out[1][2], out[1][3]);
        } else if (strcmp(cmd, "ST") == 0) {
            print_state();
        } else {
            printf("E unknown\n");
        }
        fflush(stdout);
    }
    return 0;
}
