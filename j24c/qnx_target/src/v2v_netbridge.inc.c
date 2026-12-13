/*
 * v2v_netbridge.inc.c - J24N: UDP transport between two cars that run in two QNX VMs (plain POSIX sockets; io-sock on QNX).
 * Shared by src/v2v_netbridge.c (echo row, host loopback selftest) and src/v2v_j23b.c (roles nettx / netrx).
 * One datagram = nb_hdr_t (44 bytes) + payload (at most 96 bytes; the J23 peer frame j23_msg_t is 88). Integers are in
 * host byte order: both ends are the same architecture (aarch64le); a wrong magic or checksum is refused.
 * The impairment injector (drop / duplicate / reorder, percentages, seeded) runs at the RECEIVER, after the real network:
 * it is test scaffolding, not a property of QEMU or of the link. Simulation values only; nothing certified.
 */
#ifndef V2V_NETBRIDGE_INC_C
#define V2V_NETBRIDGE_INC_C
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define NB_FN static __attribute__((unused))
#define NB_MAGIC 0x4E423234U
#define NB_PAY_MAX 96
enum { NB_ECHO = 1, NB_ECHOREP, NB_FIN, NB_FINACK, NB_HELLO, NB_HELLOACK, NB_BEACON, NB_KILLREQ, NB_KILLACK, NB_BYE, NB_DATA };

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  kind, pad;
    uint16_t len;              /* payload bytes */
    uint32_t seq;
    uint32_t trial;
    uint64_t ts_ms;            /* sender's CLOCK_MONOTONIC, ms */
    int64_t  a, b;             /* kind-specific */
    uint32_t sum;              /* FNV-1a 32 over the header before this field and the payload */
} nb_hdr_t;
typedef struct __attribute__((packed)) { nb_hdr_t h; uint8_t pay[NB_PAY_MAX]; } nb_pkt_t;
typedef char nb_assert_hdr[(sizeof(nb_hdr_t) == 44) ? 1 : -1];
typedef char nb_assert_pkt[(sizeof(nb_pkt_t) == 140) ? 1 : -1];

NB_FN uint64_t nb_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000U + (uint64_t)ts.tv_nsec / 1000000U;
}
NB_FN void nb_sleep_us(long us) {
    struct timespec ts = {(time_t)(us / 1000000L), (us % 1000000L) * 1000L};
    (void)nanosleep(&ts, NULL);
}
NB_FN int nb_env_i(const char *k, int def) {
    const char *v = getenv(k);
    return (v != NULL && *v) ? atoi(v) : def;
}
NB_FN uint32_t nb_fnv(uint32_t h, const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 16777619U; }
    return h;
}
NB_FN uint32_t nb_sum(const nb_pkt_t *p) {
    uint32_t h = nb_fnv(2166136261U, (const uint8_t *)&p->h, offsetof(nb_hdr_t, sum));
    return nb_fnv(h, p->pay, p->h.len <= NB_PAY_MAX ? p->h.len : 0U);
}
/* build a datagram; returns its length in bytes */
NB_FN size_t nb_build(nb_pkt_t *p, int kind, uint32_t seq, uint32_t trial, uint64_t ts, int64_t a, int64_t b, const void *pay, size_t len) {
    memset(p, 0, sizeof(*p));
    if (len > NB_PAY_MAX) len = NB_PAY_MAX;
    p->h.magic = NB_MAGIC; p->h.kind = (uint8_t)kind; p->h.len = (uint16_t)len;
    p->h.seq = seq; p->h.trial = trial; p->h.ts_ms = ts; p->h.a = a; p->h.b = b;
    if (len && pay != NULL) memcpy(p->pay, pay, len);
    p->h.sum = nb_sum(p);
    return sizeof(nb_hdr_t) + len;
}
/* 0 ok, 1 short, 2 magic, 3 length, 4 checksum */
NB_FN int nb_check(const nb_pkt_t *p, ssize_t n) {
    if (n < (ssize_t)sizeof(nb_hdr_t)) return 1;
    if (p->h.magic != NB_MAGIC) return 2;
    if (p->h.len > NB_PAY_MAX || (size_t)n != sizeof(nb_hdr_t) + p->h.len) return 3;
    if (p->h.sum != nb_sum(p)) return 4;
    return 0;
}
/* a UDP socket bound to INADDR_ANY:port (0 = any free port); -1 on error */
NB_FN int nb_udp(int port) {
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int one = 1, rb = 262144;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rb, sizeof(rb));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET; sa.sin_addr.s_addr = htonl(INADDR_ANY); sa.sin_port = htons((uint16_t)port);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) { close(fd); return -1; }
    return fd;
}
NB_FN int nb_port(int fd) {
    struct sockaddr_in sa;
    socklen_t sl = sizeof(sa);
    memset(&sa, 0, sizeof(sa));
    if (getsockname(fd, (struct sockaddr *)&sa, &sl) != 0) return -1;
    return (int)ntohs(sa.sin_port);
}
NB_FN int nb_addr(struct sockaddr_in *sa, const char *ip, int port) {
    memset(sa, 0, sizeof(*sa));
    sa->sin_family = AF_INET; sa->sin_port = htons((uint16_t)port);
    return inet_pton(AF_INET, ip, &sa->sin_addr) == 1 ? 0 : -1;
}
NB_FN int nb_send(int fd, const struct sockaddr_in *to, const nb_pkt_t *p, size_t n) {
    return sendto(fd, p, n, 0, (const struct sockaddr *)to, sizeof(*to)) == (ssize_t)n ? 0 : -1;
}
/* 1 = a valid datagram in *p, 0 = nothing within timeout_ms, < 0 = a refused datagram (-nb_check code) */
NB_FN int nb_recv(int fd, nb_pkt_t *p, struct sockaddr_in *from, int timeout_ms) {
    struct pollfd pf = {fd, POLLIN, 0};
    if (poll(&pf, 1, timeout_ms) <= 0) return 0;
    socklen_t sl = sizeof(*from);
    memset(p, 0, sizeof(*p));
    memset(from, 0, sizeof(*from));
    const ssize_t n = recvfrom(fd, p, sizeof(*p), 0, (struct sockaddr *)from, &sl);
    if (n < 0) return 0;
    const int c = nb_check(p, n);
    return c == 0 ? 1 : -c;
}

/* ---- receiver-side impairment injector ---- */
typedef struct {
    unsigned drop, dup, reorder;   /* percent */
    uint32_t rng;
    int held;                      /* 1: one datagram is held back and comes out after the next one */
    nb_pkt_t hp;
    unsigned n_in, n_drop, n_dup, n_reord, n_out;
} nb_imp_t;
NB_FN void nb_imp_init(nb_imp_t *m, unsigned drop, unsigned dup, unsigned reorder, uint32_t seed) {
    memset(m, 0, sizeof(*m));
    m->drop = drop; m->dup = dup; m->reorder = reorder; m->rng = seed ? seed : 1U;
}
NB_FN unsigned nb_imp_rnd(nb_imp_t *m) { m->rng = m->rng * 1664525U + 1013904223U; return (m->rng >> 8) % 100U; }
/* feed one received datagram; returns how many (0..3) to deliver now, in out[] */
NB_FN int nb_imp_push(nb_imp_t *m, const nb_pkt_t *in, nb_pkt_t out[3]) {
    int n = 0;
    m->n_in++;
    if (nb_imp_rnd(m) < m->drop) { m->n_drop++; return 0; }
    if (!m->held && nb_imp_rnd(m) < m->reorder) { m->hp = *in; m->held = 1; m->n_reord++; return 0; }
    out[n++] = *in;
    if (m->held) { out[n++] = m->hp; m->held = 0; }
    if (nb_imp_rnd(m) < m->dup) { out[n++] = *in; m->n_dup++; }
    m->n_out += (unsigned)n;
    return n;
}
#endif /* V2V_NETBRIDGE_INC_C */
