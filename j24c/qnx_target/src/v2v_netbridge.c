/*
 * v2v_netbridge.c - J24N: small UDP program for the two-VM rows (plain POSIX sockets; io-sock on QNX, any host otherwise).
 *   v2v-netbridge echo-server --port P [--wait-s S]                 answers HELLO / ECHO / FIN; exits after FIN (rc 0) or S seconds (rc 1)
 *   v2v-netbridge echo-client --dst IP --port P [--n 500] [--gap-ms 10] [--wait-s 300]
 *        waits for the server (HELLO), sends N numbered datagrams of 88 payload bytes, counts replies, losses and duplicates:
 *        "NET-ECHO sent=.. rcvd=.. lost=.. dup=.. bad=.. fin_ack=.. rtt_ms_max=.."   rc 0 iff lost <= 5, dup == 0 and the server saw FIN
 *   v2v-netbridge ctl --dst IP --port P --kind bye                  tells car A's nettx to end
 *   v2v-netbridge selftest                                          two processes on 127.0.0.1: clean, impaired (drop / duplicate /
 *        reorder injected at the receiver) with the strictly-newer rule, corrupted datagrams, and a negative control without the rule
 * The frames carried in the brake row are built in src/v2v_j23b.c (roles nettx / netrx) on the same transport
 * (src/v2v_netbridge.inc.c). Simulation values only; nothing certified.
 */
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#define _DARWIN_C_SOURCE
#define _QNX_SOURCE
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include "v2v_netbridge.inc.c"

static const char *arg_s(int c, char **v, const char *k, const char *d) {
    for (int i = 2; i + 1 < c; i++) if (!strcmp(v[i], k)) return v[i + 1];
    return d;
}
static int arg_i(int c, char **v, const char *k, int d) { const char *s = arg_s(c, v, k, NULL); return s != NULL ? atoi(s) : d; }

static int echo_server(int port, int wait_s) {
    const int fd = nb_udp(port);
    if (fd < 0) { printf("NET-ECHO-SRV ERROR socket/bind port=%d errno=%d\n", port, errno); return 2; }
    unsigned rx = 0, hello = 0, bad = 0;
    int fin = 0;
    uint64_t end = nb_now_ms() + (uint64_t)wait_s * 1000U;
    while (nb_now_ms() < end) {
        nb_pkt_t p, r;
        struct sockaddr_in from;
        const int g = nb_recv(fd, &p, &from, 100);
        int rk = 0;
        if (g == 0) continue;
        if (g < 0) { bad++; continue; }
        if (p.h.kind == NB_HELLO) { hello++; rk = NB_HELLOACK; }
        else if (p.h.kind == NB_ECHO) { rx++; rk = NB_ECHOREP; }
        else if (p.h.kind == NB_FIN) { if (!fin) { fin = 1; end = nb_now_ms() + 500U; } rk = NB_FINACK; }
        if (rk) {
            const size_t n = nb_build(&r, rk, p.h.seq, p.h.trial, p.h.ts_ms, (int64_t)rx, 0, p.pay, p.h.len);
            (void)nb_send(fd, &from, &r, n);
        }
    }
    printf("NET-ECHO-SRV rx=%u hello=%u bad=%u fin=%d\n", rx, hello, bad, fin);
    fflush(stdout);
    close(fd);
    return fin ? 0 : 1;
}

static int echo_client(const char *dst, int port, int n, int gap_ms, int wait_s) {
    struct sockaddr_in to, from;
    const int fd = nb_udp(0);
    if (fd < 0 || dst == NULL || nb_addr(&to, dst, port) != 0) { printf("NET-ECHO ERROR socket or address errno=%d\n", errno); return 2; }
    if (n < 1) n = 1;
    uint8_t *seen = calloc((size_t)n + 1, 1);
    if (seen == NULL) return 2;
    nb_pkt_t p, r;
    int hello = 0, rcvd = 0, dup = 0, bad = 0, fin_ack = 0;
    uint64_t rtt_max = 0;
    const uint64_t hend = nb_now_ms() + (uint64_t)wait_s * 1000U;
    while (!hello && nb_now_ms() < hend) {
        const size_t len = nb_build(&p, NB_HELLO, 0, 0, nb_now_ms(), 0, 0, NULL, 0);
        (void)nb_send(fd, &to, &p, len);
        const uint64_t until = nb_now_ms() + 500U;
        while (!hello && nb_now_ms() < until) { const int g = nb_recv(fd, &r, &from, 50); if (g == 1 && r.h.kind == NB_HELLOACK) hello = 1; }
    }
    if (!hello) {
        printf("NET-ECHO sent=0 rcvd=0 lost=%d dup=0 bad=0 fin_ack=0 rtt_ms_max=0 hello=0 (no answer from %s:%d in %d s)\n", n, dst, port, wait_s);
        free(seen); close(fd);
        return 1;
    }
    for (int s = 1; s <= n + 1; s++) {              /* the last round only drains (1 s) */
        uint64_t until;
        if (s <= n) {
            uint8_t pay[88];
            for (unsigned b = 0; b < sizeof(pay); b++) pay[b] = (uint8_t)((unsigned)s * 7U + b);
            const size_t len = nb_build(&p, NB_ECHO, (uint32_t)s, 0, nb_now_ms(), 0, 0, pay, sizeof(pay));
            (void)nb_send(fd, &to, &p, len);
            until = nb_now_ms() + (uint64_t)gap_ms;
        } else until = nb_now_ms() + 1000U;
        for (;;) {
            const uint64_t now = nb_now_ms();
            if (now >= until) break;
            const int g = nb_recv(fd, &r, &from, (int)(until - now));
            if (g < 0) { bad++; continue; }
            if (g == 0 || r.h.kind != NB_ECHOREP) continue;
            if (r.h.seq < 1 || r.h.seq > (uint32_t)n || r.h.len != 88) { bad++; continue; }
            if (seen[r.h.seq]) { dup++; continue; }
            seen[r.h.seq] = 1; rcvd++;
            const uint64_t t = nb_now_ms();
            if (t >= r.h.ts_ms && t - r.h.ts_ms > rtt_max) rtt_max = t - r.h.ts_ms;
        }
    }
    for (int k = 0; k < 10 && !fin_ack; k++) {
        const size_t len = nb_build(&p, NB_FIN, 0, 0, nb_now_ms(), 0, 0, NULL, 0);
        (void)nb_send(fd, &to, &p, len);
        const uint64_t until = nb_now_ms() + 200U;
        while (!fin_ack && nb_now_ms() < until) { const int g = nb_recv(fd, &r, &from, 50); if (g == 1 && r.h.kind == NB_FINACK) fin_ack = 1; }
    }
    const int lost = n - rcvd;
    printf("NET-ECHO sent=%d rcvd=%d lost=%d dup=%d bad=%d fin_ack=%d rtt_ms_max=%llu hello=1\n", n, rcvd, lost, dup, bad, fin_ack,
           (unsigned long long)rtt_max);
    fflush(stdout);
    free(seen); close(fd);
    return (lost <= 5 && dup == 0 && fin_ack) ? 0 : 1;
}

static int ctl(const char *dst, int port, const char *kind) {
    struct sockaddr_in to;
    const int fd = nb_udp(0);
    if (fd < 0 || dst == NULL || nb_addr(&to, dst, port) != 0 || strcmp(kind, "bye")) { printf("NET-CTL ERROR (socket, address or kind)\n"); return 2; }
    nb_pkt_t p;
    for (int k = 0; k < 5; k++) {
        const size_t len = nb_build(&p, NB_BYE, (uint32_t)k, 0, nb_now_ms(), 0, 0, NULL, 0);
        (void)nb_send(fd, &to, &p, len);
        nb_sleep_us(50000);
    }
    printf("NET-CTL bye sent to %s:%d\n", dst, port);
    close(fd);
    return 0;
}

/* ---------------- selftest: two processes on 127.0.0.1 ---------------- */
typedef struct { unsigned rx, bad, delivered, accepted, rej_old, nonmono, fin, n_drop, n_dup, n_reord, pending, paybad; } st_res_t;

static void st_receiver(int fd, int wfd, unsigned drop, unsigned dup, unsigned reord, int strict) {
    st_res_t r;
    nb_imp_t imp;
    uint32_t last = 0;
    memset(&r, 0, sizeof(r));
    nb_imp_init(&imp, drop, dup, reord, 12345U);
    for (;;) {
        nb_pkt_t p, out[3];
        struct sockaddr_in from;
        const int g = nb_recv(fd, &p, &from, 2000);
        if (g == 0) break;
        if (g < 0) { r.bad++; continue; }
        if (p.h.kind == NB_FIN) { r.fin = 1; break; }
        if (p.h.kind != NB_DATA) continue;
        r.rx++;
        const int n = nb_imp_push(&imp, &p, out);
        for (int i = 0; i < n; i++) {
            r.delivered++;
            for (unsigned b = 0; b < out[i].h.len; b++) if (out[i].pay[b] != (uint8_t)(out[i].h.seq * 7U + b)) { r.paybad++; break; }
            if (out[i].h.seq > last) { r.accepted++; last = out[i].h.seq; }      /* strictly newer: the J23 replay rule */
            else if (strict) r.rej_old++;
            else { r.accepted++; r.nonmono++; last = out[i].h.seq; }             /* negative control: rule off */
        }
    }
    r.n_drop = imp.n_drop; r.n_dup = imp.n_dup; r.n_reord = imp.n_reord; r.pending = (unsigned)imp.held;
    if (write(wfd, &r, sizeof(r)) != (ssize_t)sizeof(r)) _exit(3);
}

static int st_case(unsigned n, unsigned drop, unsigned dup, unsigned reord, int strict, int corrupt, st_res_t *r) {
    int pf[2];
    const int rfd = nb_udp(0);
    if (rfd < 0 || pipe(pf) != 0) return -1;
    const int port = nb_port(rfd);
    fflush(stdout);
    const pid_t c = fork();
    if (c < 0) return -1;
    if (c == 0) { close(pf[0]); st_receiver(rfd, pf[1], drop, dup, reord, strict); _exit(0); }
    close(pf[1]); close(rfd);
    struct sockaddr_in to;
    const int sfd = nb_udp(0);
    if (sfd < 0 || nb_addr(&to, "127.0.0.1", port) != 0) return -1;
    nb_pkt_t p;
    for (uint32_t s = 1; s <= n; s++) {
        uint8_t pay[88];
        for (unsigned b = 0; b < sizeof(pay); b++) pay[b] = (uint8_t)(s * 7U + b);
        const size_t len = nb_build(&p, NB_DATA, s, 0, nb_now_ms(), 0, 0, pay, sizeof(pay));
        if (corrupt && s == n / 2) {             /* this frame arrives twice, both times damaged: payload bit, then magic */
            p.pay[3] ^= 0x40; (void)nb_send(sfd, &to, &p, len);
            p.pay[3] ^= 0x40; p.h.magic ^= 1U;
        }
        (void)nb_send(sfd, &to, &p, len);
        nb_sleep_us(300);
    }
    for (int k = 0; k < 5; k++) {
        const size_t len = nb_build(&p, NB_FIN, 0, 0, nb_now_ms(), 0, 0, NULL, 0);
        (void)nb_send(sfd, &to, &p, len);
        nb_sleep_us(20000);
    }
    close(sfd);
    const int got = read(pf[0], r, sizeof(*r)) == (ssize_t)sizeof(*r);
    close(pf[0]);
    int st = 0;
    waitpid(c, &st, 0);
    return got ? 0 : -1;
}

static int selftest(void) {
    st_res_t r;
    int bad = 0, ok;
    if (st_case(200, 0, 0, 0, 1, 0, &r) != 0) { printf("NETBRIDGE SELFTEST FAIL (case 1 did not run, errno=%d)\n", errno); return 1; }
    ok = r.rx == 200 && r.bad == 0 && r.delivered == 200 && r.accepted == 200 && r.rej_old == 0 && r.paybad == 0 && r.fin == 1;
    printf("case 1 clean: rx=%u bad=%u delivered=%u accepted=%u rejected_old=%u fin=%u %s\n", r.rx, r.bad, r.delivered, r.accepted, r.rej_old, r.fin, ok ? "PASS" : "FAIL");
    bad |= !ok;
    if (st_case(400, 20, 20, 20, 1, 0, &r) != 0) { printf("NETBRIDGE SELFTEST FAIL (case 2 did not run)\n"); return 1; }
    ok = r.rx == 400 && r.n_drop > 0 && r.n_dup > 0 && r.n_reord > 0 && r.delivered == r.rx - r.n_drop - r.pending + r.n_dup &&
         r.accepted + r.rej_old == r.delivered && r.rej_old > 0 && r.nonmono == 0 && r.accepted < r.rx && r.paybad == 0;
    printf("case 2 dropped/duplicated/reordered at the receiver, strictly-newer rule on: rx=%u dropped=%u duplicated=%u reordered=%u pending=%u "
           "delivered=%u accepted=%u rejected_old=%u %s\n", r.rx, r.n_drop, r.n_dup, r.n_reord, r.pending, r.delivered, r.accepted, r.rej_old, ok ? "PASS" : "FAIL");
    bad |= !ok;
    if (st_case(200, 0, 0, 0, 1, 1, &r) != 0) { printf("NETBRIDGE SELFTEST FAIL (case 3 did not run)\n"); return 1; }
    ok = r.bad == 2 && r.rx == 199 && r.accepted == 199 && r.paybad == 0;
    printf("case 3 corrupted datagrams (payload bit, magic) refused: bad=%u rx=%u accepted=%u %s\n", r.bad, r.rx, r.accepted, ok ? "PASS" : "FAIL");
    bad |= !ok;
    if (st_case(400, 20, 20, 20, 0, 0, &r) != 0) { printf("NETBRIDGE SELFTEST FAIL (case 4 did not run)\n"); return 1; }
    ok = r.nonmono > 0;
    printf("case 4 negative control, rule OFF: %u old or repeated frames accepted -> the check sees it: %s\n", r.nonmono, ok ? "PASS" : "FAIL");
    bad |= !ok;
    printf(bad ? "NETBRIDGE SELFTEST FAIL\n" : "NETBRIDGE SELFTEST ALL PASS (4 cases)\n");
    return bad;
}

int main(int argc, char **argv) {
    signal(SIGPIPE, SIG_IGN);
    if (argc < 2) { fprintf(stderr, "usage: v2v-netbridge echo-server|echo-client|ctl|selftest ...\n"); return 2; }
    if (!strcmp(argv[1], "selftest")) return selftest();
    if (!strcmp(argv[1], "echo-server")) return echo_server(arg_i(argc, argv, "--port", 47000), arg_i(argc, argv, "--wait-s", 900));
    if (!strcmp(argv[1], "echo-client"))
        return echo_client(arg_s(argc, argv, "--dst", NULL), arg_i(argc, argv, "--port", 47000), arg_i(argc, argv, "--n", 500),
                           arg_i(argc, argv, "--gap-ms", 10), arg_i(argc, argv, "--wait-s", 300));
    if (!strcmp(argv[1], "ctl")) return ctl(arg_s(argc, argv, "--dst", NULL), arg_i(argc, argv, "--port", 47001), arg_s(argc, argv, "--kind", "bye"));
    fprintf(stderr, "unknown mode %s\n", argv[1]);
    return 2;
}
