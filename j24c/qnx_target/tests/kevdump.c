/*
 * kevdump.c - J24T: print a (tracelogger) file on stdout as checked text so it can leave the VM through the serial log.
 *   kevdump FILE TAG [MAX_BYTES]     (default budget 6 MB; a larger file prints one KEVDUMP SKIP line and nothing else)
 *   kevdump --selftest               (host and target: round trip, corrupted line, missing line, over budget)
 * Format (decoded by tools/trace_decode.py):
 *   KEVDUMP BEGIN tag=<tag> size=<bytes> raw=57
 *   KD <tag> <index> <crc32 of the raw chunk, 8 hex> <base64 of at most 57 raw bytes>
 *   KEVDUMP END tag=<tag> size=<bytes> lines=<n> crc32=<crc32 of the whole file, 8 hex>
 *   KEVDUMP SKIP tag=<tag> size=<bytes> max=<bytes> reason=<too_big|empty|open_errno_N>
 * CRC-32 is the IEEE one (same value as zlib.crc32). No QNX API; compiles with cc -Wall -Wextra on a host.
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define KD_RAW 57
#define KD_DEFAULT_MAX (6L * 1024L * 1024L)
static const char KD_B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static uint32_t kd_crc(uint32_t crc, const uint8_t *p, size_t n) {
    static uint32_t tab[256];
    static int have = 0;
    if (!have) {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) c = (c & 1U) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
            tab[i] = c;
        }
        have = 1;
    }
    crc = ~crc;
    for (size_t i = 0; i < n; i++) crc = tab[(crc ^ p[i]) & 0xFFU] ^ (crc >> 8);
    return ~crc;
}

static void kd_enc(const uint8_t *in, size_t n, char *out) {
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        const uint32_t v = ((uint32_t)in[i] << 16) | ((i + 1 < n ? (uint32_t)in[i + 1] : 0U) << 8) | (i + 2 < n ? (uint32_t)in[i + 2] : 0U);
        out[o++] = KD_B64[(v >> 18) & 63U];
        out[o++] = KD_B64[(v >> 12) & 63U];
        out[o++] = (i + 1 < n) ? KD_B64[(v >> 6) & 63U] : '=';
        out[o++] = (i + 2 < n) ? KD_B64[v & 63U] : '=';
    }
    out[o] = 0;
}

static int kd_val(int c) {
    const char *p = c ? strchr(KD_B64, c) : NULL;
    return p ? (int)(p - KD_B64) : -1;
}

/* returns the number of decoded bytes, -1 on any format error */
static long kd_dec(const char *in, uint8_t *out, size_t cap) {
    const size_t len = strlen(in);
    size_t o = 0;
    if (len == 0 || len % 4) return -1;
    for (size_t i = 0; i < len; i += 4) {
        int v[4], pad = 0;
        for (int k = 0; k < 4; k++) {
            if (in[i + (size_t)k] == '=') {
                if (i + 4 != len || k < 2) return -1;
                v[k] = 0; pad++;
            } else {
                if (pad) return -1;
                v[k] = kd_val(in[i + (size_t)k]);
                if (v[k] < 0) return -1;
            }
        }
        const uint32_t x = ((uint32_t)v[0] << 18) | ((uint32_t)v[1] << 12) | ((uint32_t)v[2] << 6) | (uint32_t)v[3];
        if (o >= cap) return -1;
        out[o++] = (uint8_t)(x >> 16);
        if (pad < 2) { if (o >= cap) return -1; out[o++] = (uint8_t)((x >> 8) & 0xFFU); }
        if (pad < 1) { if (o >= cap) return -1; out[o++] = (uint8_t)(x & 0xFFU); }
    }
    return (long)o;
}

static int kd_dump(const char *path, const char *tag, long max, FILE *o) {
    FILE *f = fopen(path, "rb");
    if (f == NULL) { fprintf(o, "KEVDUMP SKIP tag=%s size=-1 max=%ld reason=open_errno_%d\n", tag, max, errno); fflush(o); return 3; }
    long size = -1;
    if (fseek(f, 0, SEEK_END) == 0) size = ftell(f);
    rewind(f);
    if (size > max) { fprintf(o, "KEVDUMP SKIP tag=%s size=%ld max=%ld reason=too_big\n", tag, size, max); fflush(o); fclose(f); return 4; }
    if (size <= 0) { fprintf(o, "KEVDUMP SKIP tag=%s size=%ld max=%ld reason=empty\n", tag, size, max); fflush(o); fclose(f); return 5; }
    fprintf(o, "KEVDUMP BEGIN tag=%s size=%ld raw=%d\n", tag, size, KD_RAW);
    uint8_t buf[KD_RAW];
    char b64[KD_RAW * 2];
    uint32_t all = 0;
    long idx = 0, total = 0;
    size_t n;
    while ((n = fread(buf, 1, KD_RAW, f)) > 0) {
        all = kd_crc(all, buf, n);
        kd_enc(buf, n, b64);
        fprintf(o, "KD %s %ld %08x %s\n", tag, idx++, (unsigned)kd_crc(0, buf, n), b64);
        total += (long)n;
    }
    fprintf(o, "KEVDUMP END tag=%s size=%ld lines=%ld crc32=%08x\n", tag, total, idx, (unsigned)all);
    fflush(o);
    fclose(f);
    return total == size ? 0 : 6;
}

/* parse a dump stream; 0 = complete and every check passed, otherwise the number of the failed check */
static int kd_verify(FILE *in, const char *tag, uint8_t *out, long cap, long *got) {
    char line[512], t[64], b64[160];
    long size = -1, next = 0, total = 0;
    uint32_t all = 0;
    int open = 0;
    while (fgets(line, sizeof(line), in) != NULL) {
        long idx = 0, sz = 0, lines = 0;
        unsigned c = 0;
        int raw = 0;
        line[strcspn(line, "\r\n")] = 0;
        if (sscanf(line, "KEVDUMP BEGIN tag=%63s size=%ld raw=%d", t, &sz, &raw) == 3 && !strcmp(t, tag)) {
            if (open) return 10;
            open = 1; size = sz;
            continue;
        }
        if (sscanf(line, "KD %63s %ld %x %159s", t, &idx, &c, b64) == 4 && !strcmp(t, tag)) {
            uint8_t rawb[64];
            if (!open || idx != next) return 11;
            const long n = kd_dec(b64, rawb, sizeof(rawb));
            if (n <= 0 || kd_crc(0, rawb, (size_t)n) != (uint32_t)c) return 12;
            if (total + n > cap) return 13;
            memcpy(out + total, rawb, (size_t)n);
            all = kd_crc(all, rawb, (size_t)n);
            total += n; next++;
            continue;
        }
        if (sscanf(line, "KEVDUMP END tag=%63s size=%ld lines=%ld crc32=%x", t, &sz, &lines, &c) == 4 && !strcmp(t, tag)) {
            if (!open || sz != size || sz != total || lines != next || (uint32_t)c != all) return 14;
            *got = total;
            return 0;
        }
    }
    return 15;
}

static FILE *kd_mem(const char *buf, size_t n) {
    FILE *f = tmpfile();
    if (f != NULL) { if (n && fwrite(buf, 1, n, f) != n) { fclose(f); return NULL; } rewind(f); }
    return f;
}

static char *kd_nth_line(char *text, int nth) {   /* start of the nth "KD " line (0-based), NULL if none */
    char *p = text;
    int k = 0;
    while ((p = strstr(p, "\nKD ")) != NULL) { p++; if (k++ == nth) return p; }
    return NULL;
}

static int kd_selftest(void) {
    enum { N = 10007 };
    static uint8_t src[N], back[N + 64];
    char path[] = "/tmp/kevdump_selftest.XXXXXX";
    int bad = 0;
    uint32_t s = 0x4A24U;
    for (int i = 0; i < N; i++) { s = s * 1664525U + 1013904223U; src[i] = (uint8_t)(s >> 24); }
    const int fd = mkstemp(path);
    if (fd < 0 || write(fd, src, N) != (ssize_t)N) { printf("KEVDUMP SELFTEST FAIL cannot write %s errno=%d\n", path, errno); return 1; }
    close(fd);
    FILE *d = tmpfile();
    if (d == NULL) { printf("KEVDUMP SELFTEST FAIL tmpfile errno=%d\n", errno); unlink(path); return 1; }
    const int rc = kd_dump(path, "S0", KD_DEFAULT_MAX, d);
    const long dn = ftell(d);
    char *text = calloc((size_t)dn + 1, 1), *work = calloc((size_t)dn + 1, 1);
    rewind(d);
    if (text == NULL || work == NULL || fread(text, 1, (size_t)dn, d) != (size_t)dn) { printf("KEVDUMP SELFTEST FAIL read back\n"); unlink(path); return 1; }
    rewind(d);
    /* case 1: round trip */
    long got = -1;
    int v = kd_verify(d, "S0", back, (long)sizeof(back), &got);
    int ok = rc == 0 && v == 0 && got == N && memcmp(src, back, N) == 0;
    printf("case 1 round_trip: dump_rc=%d verify=%d bytes=%ld %s\n", rc, v, got, ok ? "PASS" : "FAIL");
    bad |= !ok;
    fclose(d);
    /* case 2: one corrupted character in line 5 must be detected */
    memcpy(work, text, (size_t)dn + 1);
    char *l5 = kd_nth_line(work, 5);
    char *e5 = l5 != NULL ? strchr(l5, '\n') : NULL;
    if (e5 != NULL) e5[-10] = (e5[-10] == 'A') ? 'B' : 'A';
    FILE *m = kd_mem(work, (size_t)dn);
    v = (m != NULL && e5 != NULL) ? kd_verify(m, "S0", back, (long)sizeof(back), &got) : 0;
    ok = v == 12;
    printf("case 2 corrupted_line: verify=%d (want 12, a refusal) %s\n", v, ok ? "PASS" : "FAIL");
    bad |= !ok;
    if (m != NULL) fclose(m);
    /* case 3: one missing line must be detected */
    memcpy(work, text, (size_t)dn + 1);
    char *l7 = kd_nth_line(work, 7);
    char *e7 = l7 != NULL ? strchr(l7, '\n') : NULL;
    size_t wn = (size_t)dn;
    if (e7 != NULL) { const size_t cut = (size_t)(e7 + 1 - l7); memmove(l7, e7 + 1, strlen(e7 + 1) + 1); wn -= cut; }
    m = kd_mem(work, wn);
    v = (m != NULL && e7 != NULL) ? kd_verify(m, "S0", back, (long)sizeof(back), &got) : 0;
    ok = v == 11;
    printf("case 3 missing_line: verify=%d (want 11, a refusal) %s\n", v, ok ? "PASS" : "FAIL");
    bad |= !ok;
    if (m != NULL) fclose(m);
    /* case 4: over the size budget: one SKIP line, no data */
    d = tmpfile();
    const int rc4 = d != NULL ? kd_dump(path, "S0", 100, d) : -1;
    char first[200] = "";
    if (d != NULL) { rewind(d); if (fgets(first, sizeof(first), d) == NULL) first[0] = 0; fclose(d); }
    ok = rc4 == 4 && strstr(first, "KEVDUMP SKIP tag=S0 size=10007 max=100 reason=too_big") != NULL;
    printf("case 4 over_budget: dump_rc=%d %s\n", rc4, ok ? "PASS" : "FAIL");
    bad |= !ok;
    free(text); free(work);
    unlink(path);
    printf(bad ? "KEVDUMP SELFTEST FAIL\n" : "KEVDUMP SELFTEST ALL PASS (4 cases)\n");
    return bad;
}

int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "--selftest")) return kd_selftest();
    if (argc < 3) { fprintf(stderr, "usage: kevdump FILE TAG [MAX_BYTES] | kevdump --selftest\n"); return 2; }
    const long max = argc > 3 ? atol(argv[3]) : KD_DEFAULT_MAX;
    return kd_dump(argv[1], argv[2], max > 0 ? max : KD_DEFAULT_MAX, stdout);
}
