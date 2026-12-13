/*
 * flap_model.c - round 7: deterministic host model of the gate_flap timeline (no processes, no IPC, no QNX).
 * Drives the REAL j23_act_step / j23_act_on_gate / j23_gate_build of src/v2v_j23_gate.inc.c with the constants of
 * include/v2v_j23.h. Harness timeline of tests/test_j23b_proc.c: first kill at T0 + 1800 + slot * 300 ms, second gate
 * killed 1800 ms later, trial end at T0 + 8000 ms. Two unknowns are swept:
 *   g1 = T0 minus the first permit / speed command reaching the actuation (ms)
 *   g2 = first permit of the second gate after the first kill (ms)
 * Simplifications: 10 ms steps without jitter; gate death seen in the step of the kill; speed command fresh exactly
 * while a gate is alive; map 0, x0 = -600 mm, vehicle 1. A model, not a measurement.
 * Build: cc -std=c11 -DV2V_J23 -I<include> -I<src> flap_model.c -lcrypto -lm
 */
#ifndef V2V_J23
#error "build with -DV2V_J23"
#endif
#define _POSIX_C_SOURCE 200809L
#define _DARWIN_C_SOURCE
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#include "v2v_j23.h"
#include "../src/v2v_j23_gate.inc.c"

typedef struct { int resumes, late, fb_n, mode_k2, rej; long long entry_rel; double st_x, end_x; } fres_t;

static void give_permit(j23_gate_t *g, j23_act_t *a, uint64_t now, const uint8_t *key, int *rej) {
    j23_dec_t d = {1, J23_RS_NONE};
    j23_msg_t m;
    g->seq++;
    j23_gate_build(g, &d, now, key, 32, &m);
    if (j23_act_on_gate(a, &m, now, key, 32) != J23_P_OK) (*rej)++;
}

static void sim(int slot, int g1, int g2, fres_t *R) {
    static const uint8_t key[32] = {0x4a, 0x32, 0x34, 0x46};
    const uint64_t FP = 1000U;                                  /* first permit + command (never 0: 0 means "none" in the code) */
    const uint64_t T0 = (uint64_t)((int64_t)FP + g1);
    const uint64_t K = T0 + 1800U + (uint64_t)slot * 300U, K2 = K + 1800U, END = T0 + 8000U;
    j23_map_t mp; j23_map_get(0, &mp);
    j23_act_t a; j23_act_init(&a, 1, &mp, -600.0);
    j23_gate_t ga, gb; j23_gate_init(&ga, 1, 1, &mp, 0); j23_gate_init(&gb, 1, 2, &mp, 0);
    uint64_t last_a = 0, last_b = 0;
    int dead1 = 0, dead2 = 0, stopped = 0;
    memset(R, 0, sizeof(*R)); R->entry_rel = -1; R->mode_k2 = -1; R->st_x = 0.0;
    for (uint64_t now = FP; now < END; now += J23_TICK_MS) {
        const int alive1 = now < K, alive2 = now >= K + (uint64_t)g2 && now < K2;
        if (!dead1 && now >= K) { dead1 = 1; a.revoked = 1; }                                 /* j24_gate_dead() */
        if (!dead2 && now >= K2) { dead2 = 1; R->mode_k2 = a.mode; a.revoked = 1; }
        if (alive1 || alive2) { a.cmd_v = (double)J23_V_CRAWL_MMPS; a.cmd_ms = now; }
        if (alive1 && (last_a == 0 || now - last_a >= J23_RENEW_MS)) { give_permit(&ga, &a, now, key, &R->rej); last_a = now; }
        if (alive2 && (last_b == 0 || now - last_b >= J23_RENEW_MS)) { give_permit(&gb, &a, now, key, &R->rej); last_b = now; }
        const int pm = a.mode;
        if (j23_act_step(&a, now, J23_TICK_MS) && R->entry_rel < 0) R->entry_rel = (long long)now - (long long)T0;
        if (!stopped && dead1 && (a.mode == J23_M_RETREAT || a.mode == J23_M_HOLD) && pm == J23_M_FALLBACK) { stopped = 1; R->st_x = a.x; }
        if (pm != J23_M_NORMAL && a.mode == J23_M_NORMAL && now >= K) { if (now < K2) R->resumes++; else R->late++; }
    }
    R->fb_n = (int)a.fallbacks; R->end_x = a.x;
}

int main(void) {
    int combos = 0, match = 0, rej = 0;
    printf("# flap_model v %d mm/s brake %d mm/s^2 accel %d mm/s^2 ttl %u ms renew %u ms tick %u ms retreat %d mm/s\n",
           (int)J23_V_CRAWL_MMPS, (int)J23_A_BRAKE_MMPS2, (int)J23_A_ACCEL_MMPS2, (unsigned)J23_PERMIT_TTL_MS,
           (unsigned)J23_RENEW_MS, (unsigned)J23_TICK_MS, (int)J23_V_RETREAT_MMPS);
    printf("g1 g2 entry_minus_T0 resumes fb_n mode_at_kill2 st_x(slot0..5)\n");
    for (int g1 = -100; g1 <= 300; g1 += 20) for (int g2 = 350; g2 <= 700; g2 += 50) {
        char pat[7] = "", fbp[7] = "", mk[7] = ""; char sx[96] = ""; long long e = -1;
        for (int s = 0; s < 6; s++) {
            fres_t R; sim(s, g1, g2, &R);
            pat[s] = R.resumes >= 1 ? '1' : '0'; fbp[s] = (char)('0' + (R.fb_n > 9 ? 9 : R.fb_n));
            mk[s] = (R.mode_k2 >= 0 && R.mode_k2 <= 9) ? (char)('0' + R.mode_k2) : '?';
            pat[s + 1] = fbp[s + 1] = mk[s + 1] = 0;
            char t[16]; snprintf(t, sizeof(t), " %.0f", R.st_x); strncat(sx, t, sizeof(sx) - strlen(sx) - 1);
            if (s == 0) e = R.entry_rel;
            rej += R.rej;
        }
        combos++;
        const int ok = !strcmp(pat, "110001");
        match += ok;
        printf("%4d %3d %5lld %s %s %s%s%s\n", g1, g2, e, pat, fbp, mk, sx, ok ? " MATCH" : "");
    }
    printf("mode numbers: normal %d fallback %d retreat %d hold %d refuge %d\n", J23_M_NORMAL, J23_M_FALLBACK, J23_M_RETREAT, J23_M_HOLD, J23_M_REFUGE);
    if (rej) printf("GUARD %d model permits were refused by j23_act_on_gate: the model is not valid\n", rej);
    printf("FLAP-MODEL combos %d matching 110001: %d\n", combos, match);
    printf(match > 0 && !rej ? "FLAP-MODEL REPRODUCED (split 110001 follows from the act state machine for some g1/g2)\n"
                             : "FLAP-MODEL NOT REPRODUCED\n");
    return match > 0 && !rej ? 0 : 1;
}
