/*
 * v2v_shed_harness.c - stability test of the OFFICIAL TTL service (public repo commit 73c1641, qnx_target/src/v2v_ttl_resmgr.c built
 * unchanged) while CPUs are taken offline and brought back with the QNX 8.0.6 CPU offlining feature (2026-12-01).
 * Separate program: the official server is not modified. Uses only the public header qnx_target/include/v2v_ephemeral.h.
 *
 *   --power-manager HOLD_MS   runs the pre-registered plan (PREREG_OFFICIAL_20261201.md):
 *                               cycles 0..7: target CPU 1,0,1,0,1,0,1,0 with TimerDelegate (official procedure);
 *                               cycles 8, 9: target CPU 1, then 0, WITHOUT TimerDelegate (destructive control: shows on which CPU the
 *                               server's sweep timer lives, because only that CPU's offline stops the sweep).
 *                             Per cycle a fresh worker thread pinned to the target CPU sets SCHED_OFFLINING priority 254
 *                             (procnto -C0,253), delegates the target CPU's timers to the other CPU, SchedCtl(OFFLINE), spins without any
 *                             blocking call, then reclaims and SchedCtl(ONLINE). The main thread runs on the other CPU, triggers
 *                             PROCMGR_EVENT_CPU_OFFLINE / _ONLINE (procmgr_event_trigger) and holds each state HOLD_MS.
 *   --vehicles SECONDS [--dev P] writes one unsigned 56-byte frame (new pseudo id, TTL 300 ms) every 100 ms to the official
 *                             /dev/v2v_ttl (server started with --allow-unsigned), subscribes to the CPU offline/online events to number
 *                             the phases, and reads DCMD_V2V_GET_STATS every 100 ms. Per phase it prints the sweep rate, the most frames
 *                             held at once, write failures and the worst eviction lateness so far; at the end it stops writing, waits
 *                             600 ms and checks that no frame is left (no ghost).
 * Emulator times (QEMU TCG): relative only. Nothing here is certified or a guarantee.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <devctl.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/syspage.h>
#include "../include/v2v_ephemeral.h"

#ifndef SCHED_OFFLINING
#define SCHED_OFFLINING 9
#endif
#define H_MAP_SEG_ID 7U          /* MAP_SEG_ID of the official server (v2v_ttl_resmgr.c:81) */
#define H_NCYC       10

static uint64_t now_us(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000ull; }
static void sleep_ms(unsigned ms) { struct timespec ts = { (time_t)(ms / 1000U), (long)(ms % 1000U) * 1000000L }; nanosleep(&ts, NULL); }

/* ------------------------------------------------------------------ power manager */
struct wk { int target, other, delegate; int pin, pol, deleg, off, recl, on; uint32_t online_off; volatile int off_done, go, done; };

static void status(uint32_t *online) {
    struct _sched_processors_status st;
    memset(&st, 0, sizeof st);
    *online = SchedCtl_r(SCHED_PROCESSORS_STATUS, &st, sizeof st) < 0 ? 0 : st.num_processors_online;
}

static int tdel(unsigned action, int to) {
    int rc = -EBUSY;
    for (int i = 0; i < 1000000 && rc == -EBUSY; ++i) rc = TimerDelegate_r(action, -1, to);
    return rc;
}

static void *worker(void *arg) {
    struct wk *w = arg;
    w->pin = ThreadCtl_r(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)(1u << w->target));
    struct sched_param sp; memset(&sp, 0, sizeof sp); sp.sched_priority = 254;
    w->pol = pthread_setschedparam(pthread_self(), SCHED_OFFLINING, &sp);
    w->deleg = w->off = w->recl = w->on = -999;
    if (w->pin < 0 || w->pol != 0 || (int)SchedGetCpuNum() != w->target) { w->off_done = 1; w->done = 1; return NULL; }
    /* ---- no blocking call from here until the RECLAIM ---- */
    w->deleg = w->delegate ? tdel(_NTO_TIMER_DELEGATE, w->other) : -1000;     /* -1000 = skipped on purpose */
    if (w->deleg == 0 || !w->delegate) { w->off = SchedCtl_r(SCHED_PROCESSOR_OFFLINE, NULL, 0); status(&w->online_off); }
    w->off_done = 1;
    if (w->off == 0 || w->deleg == 0) {
        uint64_t t0 = ClockCycles(), lim = SYSPAGE_ENTRY(qtime)->cycles_per_sec * 60ull;
        while (!w->go && ClockCycles() - t0 < lim) { /* spin */ }
        w->recl = w->deleg == 0 ? tdel(_NTO_TIMER_RECLAIM, w->other) : -1000;
        if (w->off == 0) w->on = SchedCtl_r(SCHED_PROCESSOR_ONLINE, NULL, 0);
    }
    w->done = 1;
    return NULL;
}

static int waitf(volatile int *f, unsigned s) { for (unsigned i = 0; i < s * 100U && !*f; ++i) sleep_ms(10); return *f; }

static int run_pm(unsigned hold_ms, int soak) {   /* soak > 0: that many cycles, CPU 1 and 0 alternating, all with TimerDelegate */
    static const int target_p[H_NCYC]   = { 1, 0, 1, 0, 1, 0, 1, 0, 1, 0 };
    static const int delegate_p[H_NCYC] = { 1, 1, 1, 1, 1, 1, 1, 1, 0, 0 };
    int ncyc = soak > 0 ? soak : H_NCYC;
    uint64_t first10 = 0, last10 = 0;
    unsigned ok_d[2] = { 0, 0 }, n_d[2] = { 0, 0 };
    if (soak > 0) printf("[SHED-PM] start soak: %d cycles, CPU 1 and 0 alternating, all with TimerDelegate, hold %u ms\n", ncyc, hold_ms);
    else printf("[SHED-PM] start: %d cycles (8 with TimerDelegate, 2 without), hold %u ms\n", H_NCYC, hold_ms);
    fflush(stdout);
    sleep_ms(hold_ms);                                          /* baseline phase for the vehicles client */
    for (int c = 0; c < ncyc; ++c) {
        static struct wk w;
        memset((void *)&w, 0, sizeof w);
        w.target = soak > 0 ? (c % 2 == 0 ? 1 : 0) : target_p[c]; w.other = 1 - w.target; w.delegate = soak > 0 ? 1 : delegate_p[c];
        uint64_t tc0 = now_us();
        ThreadCtl_r(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)(1u << w.other));    /* the main thread stays on the CPU that stays */
        pthread_t th;
        int cr = pthread_create(&th, NULL, worker, (void *)&w);
        int offd = cr == 0 && waitf(&w.off_done, 10);
        int trig_off = -999, trig_on = -999;
        if (w.off == 0) { trig_off = procmgr_event_trigger(PROCMGR_EVENT_CPU_OFFLINE); sleep_ms(hold_ms); }
        w.go = 1;
        int done = cr == 0 && waitf(&w.done, 70);
        uint32_t onl_after = 0; status(&onl_after);
        if (w.on == 0) trig_on = procmgr_event_trigger(PROCMGR_EVENT_CPU_ONLINE);
        if (done) pthread_join(th, NULL);
        int ok = offd && done && w.off == 0 && w.on == 0 && w.online_off == 1 && onl_after == 2 && (w.delegate ? w.recl == 0 : 1);
        if (w.delegate) { n_d[w.target]++; ok_d[w.target] += ok ? 1u : 0u; }
        uint64_t tcyc = now_us() - tc0;
        if (c < 10) first10 += tcyc;
        if (c >= ncyc - 10) last10 += tcyc;
        if (soak == 0 || !ok || c < 4 || c >= ncyc - 2) printf("[SHED-PM] cycle=%d cpu=%d delegate=%d pin=%d policy=%d delegate_rc=%d offline_rc=%d online_while_off=%u reclaim_rc=%d "
               "online_rc=%d online_after=%u trigger_off=%d trigger_on=%d done=%d result=%s\n", c, w.target, w.delegate, w.pin, w.pol,
               w.deleg, w.off, w.online_off, w.recl, w.on, onl_after, trig_off, trig_on, done,
               !done ? "WORKER_HUNG" : ok ? "CYCLE_DONE" : w.off != 0 ? "OFFLINE_REFUSED" : "CYCLE_FAILED");
        fflush(stdout);
        if (!done) break;
        sleep_ms(hold_ms);
    }
    ThreadCtl_r(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)~0u);
    printf("[SHED-PM] summary%s delegated cycles ok: cpu1=%u/%u cpu0=%u/%u first10_avg_ms=%llu last10_avg_ms=%llu\n", soak > 0 ? " soak" : "",
           ok_d[1], n_d[1], ok_d[0], n_d[0], (unsigned long long)(first10 / 10000ull), (unsigned long long)(last10 / 10000ull));
    fflush(stdout);
    return 0;
}

/* ------------------------------------------------------------------ vehicles client */
#define H_MAXPH 256
typedef struct { uint64_t t0, t1; uint32_t sweeps0, sweeps1, writes_ok, writes_fail, max_active, late_at_end, ev_code; } phase_t;

static int run_vehicles(unsigned seconds, const char *dev) {
    int fd = open(dev, O_RDWR);
    if (fd < 0) { printf("[SHED-VEH] ERROR open %s: %s\n", dev, strerror(errno)); return 1; }
    int chid = ChannelCreate(0);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, SIGEV_PULSE_PRIO_INHERIT, _PULSE_CODE_MINAVAIL + 3, 0);
    int reg = MsgRegisterEvent(&ev, SYSMGR_COID);
    int nh = reg == -1 ? -1 : procmgr_event_notify_add(PROCMGR_EVENT_CPU_OFFLINE | PROCMGR_EVENT_CPU_ONLINE, &ev);
    printf("[SHED-VEH] start: %u s, one frame every 100 ms, TTL 300 ms, device %s, event subscription handle=%d\n", seconds, dev, nh);
    fflush(stdout);
    static phase_t ph[H_MAXPH];
    int np = 0;
    v2v_stats_t st;
    memset(&st, 0, sizeof st);
    devctl(fd, DCMD_V2V_GET_STATS, &st, sizeof st, NULL);
    ph[0].t0 = now_us(); ph[0].sweeps0 = st.sweeps;
    uint32_t id = 0;
    uint64_t end = now_us() + (uint64_t)seconds * 1000000ull;
    while (now_us() < end) {
        v2v_ephemeral_frame_t f;
        memset(&f, 0, sizeof f);
        f.magic = V2V_FRAME_MAGIC; f.protocol_ver = V2V_PROTOCOL_VERSION; f.vehicle_type = V2V_VEH_COMPACT_COUPE;
        f.pseudo_id = 0x9000U + id++; f.ttl_ms = 300; f.t_ms = (uint16_t)((now_us() / 1000ull) & 0xFFFFu);
        f.seg_id = (uint8_t)H_MAP_SEG_ID; f.line_count = 0; f.s_cm = (int16_t)(-1200 + (int)(id % 20) * 100); f.d_cm = 0;
        f.heading_cdeg = 0; f.len_dm = 45; f.wid_dm = 18;
        /* CRC-16/CCITT over the first 54 bytes, as v2v_compute_crc16() in the official server */
        const uint8_t *b = (const uint8_t *)&f; uint16_t crc = 0xFFFFu;
        for (size_t i = 0; i < sizeof f - 2; ++i) { crc ^= (uint16_t)b[i] << 8; for (int k = 0; k < 8; ++k) crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1); }
        f.crc16 = crc;
        ssize_t w = write(fd, &f, sizeof f);
        if (w == (ssize_t)sizeof f) ph[np].writes_ok++; else ph[np].writes_fail++;
        uint64_t until = now_us() + 100000ull;
        while (now_us() < until) {                               /* collect CPU events and stats during the 100 ms */
            struct _pulse p;
            uint64_t to = 20000000ull;                           /* 20 ms */
            TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &to, NULL);
            int r = MsgReceivePulse(chid, &p, sizeof p, NULL);
            memset(&st, 0, sizeof st);
            devctl(fd, DCMD_V2V_GET_STATS, &st, sizeof st, NULL);
            if (st.active_nodes > ph[np].max_active) ph[np].max_active = st.active_nodes;
            if (r != -1 && np + 1 < H_MAXPH) {                   /* a CPU event: close this phase, open the next */
                ph[np].t1 = now_us(); ph[np].sweeps1 = st.sweeps; ph[np].late_at_end = st.max_evict_lateness_us;
                ++np;
                ph[np].t0 = now_us(); ph[np].sweeps0 = st.sweeps; ph[np].ev_code = (uint32_t)np;
            }
        }
    }
    memset(&st, 0, sizeof st);
    devctl(fd, DCMD_V2V_GET_STATS, &st, sizeof st, NULL);
    ph[np].t1 = now_us(); ph[np].sweeps1 = st.sweeps; ph[np].late_at_end = st.max_evict_lateness_us;
    sleep_ms(600);
    memset(&st, 0, sizeof st);
    devctl(fd, DCMD_V2V_GET_STATS, &st, sizeof st, NULL);
    double min_rate_off = 1e9, min_rate_on = 1e9; uint32_t max_act_all = 0, fails = 0;
    for (int k = 0; k <= np; ++k) {
        double dur = (double)(ph[k].t1 - ph[k].t0) / 1e6;
        double rate = dur > 0 ? (double)(ph[k].sweeps1 - ph[k].sweeps0) / dur : 0;
        if (dur >= 0.2) { if (k % 2 == 1) { if (rate < min_rate_off) min_rate_off = rate; } else if (rate < min_rate_on) min_rate_on = rate; }
        if (ph[k].max_active > max_act_all) max_act_all = ph[k].max_active;
        fails += ph[k].writes_fail;
        if (np < 30 || k < 8 || k > np - 4) printf("[SHED-VEH] phase=%d dur_ms=%.0f sweeps=%u sweep_rate_per_s=%.1f writes_ok=%u writes_fail=%u max_active=%u "
               "max_late_so_far_us=%u\n", k, dur * 1000.0, ph[k].sweeps1 - ph[k].sweeps0, rate, ph[k].writes_ok, ph[k].writes_fail,
               ph[k].max_active, ph[k].late_at_end);
    }
    printf("[SHED-VEH] summary phases=%d min_sweep_rate_offline_phases=%.1f min_sweep_rate_other_phases=%.1f max_active=%u writes_fail=%u\n",
           np + 1, min_rate_off, min_rate_on, max_act_all, fails);
    printf("[SHED-VEH] end active_after_600ms=%u total_evicted=%u max_evict_lateness_us=%u sweeps=%u writes_ok=%u writes_refused=%u phases=%d\n",
           st.active_nodes, st.total_evicted, st.max_evict_lateness_us, st.sweeps, st.writes_ok, st.writes_refused, np + 1);
    fflush(stdout);
    if (nh != -1) procmgr_event_notify_delete(nh);
    close(fd);
    return 0;
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const char *dev = "/dev/v2v_ttl";
    for (int i = 1; i < argc; ++i) if (strcmp(argv[i], "--dev") == 0 && i + 1 < argc) dev = argv[i + 1];
    if (argc >= 3 && strcmp(argv[1], "--power-manager") == 0) return run_pm((unsigned)atoi(argv[2]), argc >= 4 ? atoi(argv[3]) : 0);
    if (argc >= 3 && strcmp(argv[1], "--vehicles") == 0) return run_vehicles((unsigned)atoi(argv[2]), dev);
    fprintf(stderr, "usage: %s --power-manager HOLD_MS | --vehicles SECONDS [--dev P]\n", argv[0]);
    return 2;
}
