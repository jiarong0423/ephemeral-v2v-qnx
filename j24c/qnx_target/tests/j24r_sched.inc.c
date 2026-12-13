/*
 * j24r_sched.inc.c - J24R (round 8): fault-instant plans as a pure function of (boot seed, row, trial), a microsecond wait, and two
 * scanners of the actuation log. No QNX call, no global. Mirrored bit for bit by tools/r8_verify.py (selftest compares both).
 * RATE rows: instants i.i.d. uniform over a declared window (a TEST PROFILE, not field usage). COVERAGE rows: fixed grids.
 */
#ifndef J24R_SCHED_INC
#define J24R_SCHED_INC
#include <stdint.h>
#include <string.h>
#include <time.h>
#define J24R_FN static __attribute__((unused))
enum { J24R_NONE = 0, J24R_RATE_KILL, J24R_RATE_FLAP, J24R_COV_RETREAT, J24R_COV_RACE, J24R_RATE_HANG };
#define J24R_TICK_US 10000LL
#define J24R_KILL_LO_US 900000LL     /* kill rows: uniform over [T0 + 0.9 s, T0 + 6.9 s) = 600 control ticks */
#define J24R_KILL_HI_US 6900000LL
#define J24R_HANG_LO_US 900000LL     /* hang row: uniform over [T0 + 0.9 s, T0 + 6.1 s) = 520 ticks (leaves >=1.2 s before exit for 500 ms TTL + brake) */
#define J24R_HANG_HI_US 6100000LL
#define J24R_FLAP_LO_US 900000LL     /* flap: first kill uniform over [T0 + 0.9 s, T0 + 3.5 s) = 260 ticks */
#define J24R_FLAP_HI_US 3500000LL
#define J24R_FLAP_D_LO_US 50000LL    /* flap: second kill = observed RESUME + uniform [50 ms, 1050 ms) = 100 ticks */
#define J24R_FLAP_D_HI_US 1050000LL
#define J24R_RET_N 12                /* retreat coverage: 3 first-kill instants x 4 delays after the observed STOPPED */
#define J24R_RACE_N 24               /* race coverage: delta = -1000 .. +1875 us around the actuation tick, 125 us steps */
#define J24R_RACE_NOM_US 4000000LL
typedef struct { int kind, cond; int64_t off_us, d2_us; } j24r_plan_t;

J24R_FN uint64_t j24r_mix(uint64_t z) {   /* splitmix64 output function */
    z += 0x9E3779B97F4A7C15ULL;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}
J24R_FN uint32_t j24r_row_id(const char *s) {   /* FNV-1a */
    uint32_t h = 2166136261U;
    while (*s) { h ^= (uint8_t)*s++; h *= 16777619U; }
    return h;
}
J24R_FN uint64_t j24r_u64(uint64_t seed, const char *row, uint32_t k, uint32_t stream) {
    uint64_t z = j24r_mix(seed);
    z = j24r_mix(z ^ (uint64_t)j24r_row_id(row));
    return j24r_mix(z ^ (((uint64_t)k << 32) | (uint64_t)stream));
}
/* uniform integer in [lo, hi) (multiply-high; bias below (hi - lo) / 2^64) */
J24R_FN int64_t j24r_uniform(uint64_t seed, const char *row, uint32_t k, uint32_t stream, int64_t lo, int64_t hi) {
    const uint64_t u = j24r_u64(seed, row, k, stream);
    return lo + (int64_t)(((unsigned __int128)u * (uint64_t)(hi - lo)) >> 64);
}
J24R_FN int j24r_kind(const char *row) {
    if (!strcmp(row, "r8_kill") || !strcmp(row, "r8_load_kill")) return J24R_RATE_KILL;
    if (!strcmp(row, "r8_hang")) return J24R_RATE_HANG;
    if (!strcmp(row, "r8_flap")) return J24R_RATE_FLAP;
    if (!strcmp(row, "r8_flap_retreat")) return J24R_COV_RETREAT;
    if (!strcmp(row, "r8_race")) return J24R_COV_RACE;
    return J24R_NONE;
}
J24R_FN const char *j24r_decl(int kind) {
    switch (kind) {
    case J24R_RATE_KILL: return "RATE: kill ~ Uniform[T0+900000us, T0+6900000us) i.i.d. per trial, 1 us resolution (declared test profile)";
    case J24R_RATE_HANG: return "RATE: hang ~ Uniform[T0+900000us, T0+6100000us) i.i.d. per trial, 1 us resolution (declared test profile)";
    case J24R_RATE_FLAP: return "RATE: kill1 ~ Uniform[T0+900000us, T0+3500000us), kill2 = observed RESUME + Uniform[50000us, 1050000us), i.i.d.";
    case J24R_COV_RETREAT: return "COVERAGE: 12 fixed conditions (kill1 T0+2350/2500/2650 ms x kill2 = observed STOPPED + 700/1000/1300/1500 ms); no probability";
    case J24R_COV_RACE: return "COVERAGE: 24 fixed kill offsets -1000..+1875 us around the actuation tick near T0+4 s; no probability";
    default: return "-";
    }
}
J24R_FN int j24r_plan(uint64_t seed, const char *row, uint32_t k, j24r_plan_t *p) {
    static const int ret_d_ms[4] = {700, 1000, 1300, 1500};
    p->kind = j24r_kind(row); p->cond = -1; p->off_us = 0; p->d2_us = 0;
    switch (p->kind) {
    case J24R_RATE_KILL:
        p->off_us = j24r_uniform(seed, row, k, 1U, J24R_KILL_LO_US, J24R_KILL_HI_US); break;
    case J24R_RATE_HANG:
        p->off_us = j24r_uniform(seed, row, k, 1U, J24R_HANG_LO_US, J24R_HANG_HI_US); break;
    case J24R_RATE_FLAP:
        p->off_us = j24r_uniform(seed, row, k, 1U, J24R_FLAP_LO_US, J24R_FLAP_HI_US);
        p->d2_us = j24r_uniform(seed, row, k, 2U, J24R_FLAP_D_LO_US, J24R_FLAP_D_HI_US); break;
    case J24R_COV_RETREAT:
        p->cond = (int)(k % J24R_RET_N);
        p->off_us = (int64_t)(2350 + 150 * (p->cond / 4)) * 1000;
        p->d2_us = (int64_t)ret_d_ms[p->cond % 4] * 1000; break;
    case J24R_COV_RACE:
        p->cond = (int)(k % J24R_RACE_N);
        p->off_us = J24R_RACE_NOM_US;
        p->d2_us = -1000 + 125 * (int64_t)p->cond; break;
    default: break;
    }
    return p->kind;
}
J24R_FN int64_t j24r_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + (int64_t)(ts.tv_nsec / 1000);
}
/* 0 while the target is more than 12 ms away; otherwise sleeps to 3 ms before it, spins to it, reports the lateness and returns 1 */
J24R_FN int j24r_due(int64_t target_us, int64_t *late_us) {
    int64_t now = j24r_now_us();
    if (now < target_us - 12000) return 0;
    while ((now = j24r_now_us()) < target_us - 3000) {
        struct timespec ts;
        ts.tv_sec = 0; ts.tv_nsec = (long)((target_us - 3000 - now) * 1000);
        nanosleep(&ts, NULL);
    }
    while ((now = j24r_now_us()) < target_us) { }
    *late_us = now - target_us;
    return 1;
}
J24R_FN const char *j24r_find(const char *s, const char *e, const char *tok) {
    const size_t n = strlen(tok);
    for (; s + n <= e; s++) if (!memcmp(s, tok, n)) return s;
    return NULL;
}
J24R_FN long long j24r_num(const char *p, const char *e) {
    long long v = 0; int any = 0;
    for (; p < e && *p >= '0' && *p <= '9'; p++) { v = v * 10 + (*p - '0'); any = 1; }
    return any ? v : -1;
}
/* " n=<ms>" of the last COMPLETE KIN line (-1: none); a line still being written is ignored */
J24R_FN long long j24r_last_kin(const char *buf) {
    long long r = -1;
    for (const char *s = buf, *e; (e = strchr(s, '\n')) != NULL; s = e + 1) {
        if (j24r_find(s, e, " KIN ") != NULL) {
            const char *q = j24r_find(s, e, " n=");
            if (q != NULL) { const long long v = j24r_num(q + 3, e); if (v >= 0) r = v; }
        }
    }
    return r;
}
/* 1 when a complete line with tok has its "] t=<ms>" stamp at or after onset_ms */
J24R_FN int j24r_seen_after(const char *buf, const char *tok, long long onset_ms) {
    for (const char *s = buf, *e; (e = strchr(s, '\n')) != NULL; s = e + 1) {
        if (j24r_find(s, e, tok) != NULL) {
            const char *q = j24r_find(s, e, "] t=");
            if (q != NULL && j24r_num(q + 4, e) >= onset_ms) return 1;
        }
    }
    return 0;
}
#endif
