/*
 * v2v_b4m4_eng.inc.c - B4M4A D1 fix (macro V2V_B4M4, default OFF; active per run when j2b_prm_t.b4m4 = 1). Included by src/v2v_spec2_sim.inc.c
 * before j2b_opts. SIMULATION values only; low speed; local centimetres; one-dimensional engine along the route (x), the swept lattice of B4M3 in
 * the space's local frame.
 *
 * D1 (positive control 2026-11-18, evidence/b4m4a_inputs/POSITIVE_CONTROL_REPORT.md section 0):
 *  (a) the stop point inside a borrow space was fixed at the space midpoint (j2b_stand). Now: the reachable tuck PROFILE along the space: the
 *      B4M3 multi-point lattice (same states, same bins, same feasibility test) records for every reachable pose the along-space position of the
 *      footprint centre (10 cm bins) and its remaining width, per number of direction changes 0..3. The stop point is the bin nearest to our car
 *      (in its direction of travel for a first forward motion; behind it for a first reverse motion) whose remaining width reaches the need;
 *      the remaining width and the fewest direction changes AT that point are the option's values. The footprint centre of the stop point lies
 *      within the space's length (0 <= u <= length). max over the whole profile == s2m3 mp[e][3] (S186).
 *  (b) reachability was the static distance at decision time ((b->x - st) * dir < hl + keep). Now (our car, first forward motion): the oncoming car
 *      approaches at its nominal speed (human: vh; our-type car: open speed) unless it is itself yielding into a space; our car needs
 *      t = time to reach the stop point (open speed while the cars are > J2B_NEAR apart, crawl after, + 2 ticks); the option is kept only if the
 *      oncoming car's front is then still >= hl + J22_KEEP from the stop point. Otherwise our car does not pick that space (next option).
 * Negative bits (src/v2v_b4m4_geo.inc.c): B4M4N_MIDSTOP -> (a) off (midpoint, best remaining width of the whole space), B4M4N_STATIC -> (b) off.
 */
#define B4M4_BU 10.0   /* profile bin along the space (cm) */
typedef struct {
    double L, w, lw, slen, dep, rho, u0;
    int nb;
    double *pr;        /* pr[((e - 1) * 4 + k) * nb + b]: best remaining width with <= k direction changes, footprint centre in bin b (u0 + b * BU ..); -1 none */
    double mp[3][4];   /* the s2m3_multipoint layers recomputed alongside (identity check) */
} b4m4_prof_t;
static b4m4_prof_t g_b4m4_pf[256];
static int g_b4m4_npf = 0;
/* the B4M3 lattice (s2m3_multipoint, same constants) with the along-space profile of the footprint centre */
static void b4m4_lattice(double L, double w, double roh, double rho, double lw, double slen, double dep, int d0, double best[4], double *pr, double u0, int nb) {
    for (int k = 0; k < 4; ++k) best[k] = -1.0;
    for (int b = 0; b < 4 * nb; ++b) pr[b] = -1.0;
    if (dep <= 0.0 || rho <= 0.0 || B4M3N(B4M3N_NOMULTI)) return;
    const int maxchg = S2M3_MAXCHG;
    const double cofs = L / 2.0 - roh, ds = rho * S2M3_DH, xmin = -L - 100.0, xmax = slen + L + 100.0, ymin = -10.0, ymax = lw + dep + 10.0;
    const int nx = (int)ceil((xmax - xmin) / S2M3_BX) + 2, ny = (int)ceil((ymax - ymin) / S2M3_BY) + 2;
    const size_t nbin = (size_t)nx * (size_t)ny * (size_t)S2M3_NH * 2u;
    uint8_t *vis = (uint8_t *)calloc(nbin, 1);
    size_t cap = 65536, nq = 0, nn = 0, cap2 = 65536;
    s2m3_st_t *Q = (s2m3_st_t *)malloc(cap * sizeof *Q), *N = (s2m3_st_t *)malloc(cap2 * sizeof *N);
    if (!vis || !Q || !N) { free(vis); free(Q); free(N); return; }
#define B4M4_BIN(x_, y_, hi_, d_) ((((size_t)lround(((x_) - xmin) / S2M3_BX) * (size_t)ny + (size_t)lround(((y_) - ymin) / S2M3_BY)) * S2M3_NH + (size_t)(hi_)) * 2u + ((d_) > 0 ? 1u : 0u))
#define B4M4_IN(x_, y_) ((x_) >= xmin && (x_) <= xmax && (y_) >= ymin && (y_) <= ymax)
#define B4M4_PUSH(A_, n_, c_, s_) do { if ((n_) == (c_)) { size_t c2_ = 2 * (c_); s2m3_st_t *q_ = (s2m3_st_t *)realloc((A_), c2_ * sizeof *(A_)); if (!q_) goto oom; (A_) = q_; (c_) = c2_; } (A_)[(n_)++] = (s_); } while (0)
#define B4M4_REC(k_, x_, h_, r_) do { int b_ = (int)floor(((x_) + cofs * cos(h_) - u0) / B4M4_BU); if (b_ >= 0 && b_ < nb && (r_) > pr[(k_) * nb + b_]) pr[(k_) * nb + b_] = (r_); } while (0)
    for (double x = xmin; x <= xmax + 1e-9; x += S2M3_BX)
        for (double y = w / 2.0; y <= lw - w / 2.0 + 1e-9; y += S2M3_BY) {
            if (!s2jb_fp_ok(L, w, cofs, x, y, 0.0, lw, slen, dep)) continue;
            size_t b = B4M4_BIN(x, y, 0, d0);
            if (vis[b]) continue;
            vis[b] = 1;
            s2m3_st_t s = {x, y, 0, d0};
            B4M4_PUSH(Q, nq, cap, s);
            double r = s2m3_miny(L, w, cofs, x, y, 0.0);
            if (r > best[0]) best[0] = r;
            B4M4_REC(0, x, 0.0, r);
        }
    for (int k = 0; k <= maxchg; ++k) {
        if (k > 0 && best[k - 1] > best[k]) best[k] = best[k - 1];
        for (size_t qi = 0; qi < nq; ++qi) {
            s2m3_st_t s = Q[qi];
            double h = (double)s.hi * S2M3_DH;
            for (int turn = -1; turn <= 1; ++turn) {
                int hi2 = s.hi + s.d * turn;
                double h2 = (double)hi2 * S2M3_DH, x2, y2, xm, ym, hm = 0.5 * (h + h2);
                if (turn == 0) { x2 = s.x + s.d * ds * cos(h); y2 = s.y + s.d * ds * sin(h); xm = 0.5 * (s.x + x2); ym = 0.5 * (s.y + y2); }
                else {
                    double kap = (double)turn / rho;
                    x2 = s.x + (sin(h2) - sin(h)) / kap; y2 = s.y - (cos(h2) - cos(h)) / kap;
                    xm = s.x + (sin(hm) - sin(h)) / kap; ym = s.y - (cos(hm) - cos(h)) / kap;
                }
                int hb = ((hi2 % S2M3_NH) + S2M3_NH) % S2M3_NH;
                if (hi2 > S2M3_NH / 2 || hi2 < -S2M3_NH / 2) continue;
                if (!B4M4_IN(x2, y2)) continue;
                size_t b = B4M4_BIN(x2, y2, hb, s.d);
                if (vis[b]) continue;
                if (!s2jb_fp_ok(L, w, cofs, xm, ym, hm, lw, slen, dep) || !s2jb_fp_ok(L, w, cofs, x2, y2, h2, lw, slen, dep)) continue;
                vis[b] = (uint8_t)(k + 1);
                s2m3_st_t s2 = {x2, y2, hi2, s.d};
                B4M4_PUSH(Q, nq, cap, s2);
                double r = s2m3_miny(L, w, cofs, x2, y2, h2);
                if (r > best[k] + 1e-9) best[k] = r;
                B4M4_REC(k, x2, h2, r);
            }
        }
        if (k == maxchg) break;
        nn = 0;
        for (size_t qi = 0; qi < nq; ++qi) {
            s2m3_st_t s = Q[qi];
            s.d = -s.d;
            size_t b = B4M4_BIN(s.x, s.y, ((s.hi % S2M3_NH) + S2M3_NH) % S2M3_NH, s.d);
            if (vis[b]) continue;
            vis[b] = (uint8_t)(k + 2);
            B4M4_PUSH(N, nn, cap2, s);
        }
        s2m3_st_t *t = Q; Q = N; N = t; size_t tc = cap; cap = cap2; cap2 = tc; nq = nn;
    }
    free(vis); free(Q); free(N);
    for (int k = 1; k < 4; ++k) for (int b = 0; b < nb; ++b) if (pr[(k - 1) * nb + b] > pr[k * nb + b]) pr[k * nb + b] = pr[(k - 1) * nb + b];
    return;
oom:
    free(vis); free(Q); free(N);
    for (int k = 0; k < 4; ++k) best[k] = -1.0;
    for (int b = 0; b < 4 * nb; ++b) pr[b] = -1.0;
#undef B4M4_BIN
#undef B4M4_IN
#undef B4M4_PUSH
#undef B4M4_REC
}
/* the cached profile of a space for a car (length L, width w), both first motions */
static const b4m4_prof_t *b4m4_prof(double L, double w, double lw, double slen, double dep, double rho) {
    for (int i = 0; i < g_b4m4_npf; ++i) {
        const b4m4_prof_t *e = &g_b4m4_pf[i];
        if (e->L == L && e->w == w && e->lw == lw && e->slen == slen && e->dep == dep && e->rho == rho) return e;
    }
    static b4m4_prof_t tmp;
    b4m4_prof_t *e = g_b4m4_npf < 256 ? &g_b4m4_pf[g_b4m4_npf] : &tmp;
    if (e == &tmp) free(tmp.pr);
    memset(e, 0, sizeof *e);
    e->L = L; e->w = w; e->lw = lw; e->slen = slen; e->dep = dep; e->rho = rho;
    const double cofs = L / 2.0 - J2B_ROH;
    e->u0 = -L - 100.0 - fabs(cofs) - B4M4_BU;
    e->nb = (int)ceil((slen + 2.0 * L + 200.0 + 2.0 * fabs(cofs) + 2.0 * B4M4_BU) / B4M4_BU) + 1;
    e->pr = (double *)malloc((size_t)(8 * e->nb) * sizeof(double));
    if (!e->pr) { e->nb = 0; return e; }
    for (int en = 1; en <= 2; ++en) b4m4_lattice(L, w, J2B_ROH, rho, lw, slen, dep, en == 1 ? 1 : -1, e->mp[en], e->pr + (size_t)((en - 1) * 4) * (size_t)e->nb, e->u0, e->nb);
    if (e != &tmp) g_b4m4_npf++;
    return e;
}
static double b4m4_pr(const b4m4_prof_t *f, int e, int k, int b) { return f->pr[(size_t)(((e - 1) * 4 + k) * f->nb + b)]; }
/* engine x of a space-local u for a car of direction dir (u grows in the car's direction of travel; 0 = the end it meets first going forward) */
static double b4m4_x(const j22_sp_t *p, int dir, double u) { return dir > 0 ? p->x0 + u : p->x1 - u; }
static double b4m4_u(const j22_sp_t *p, int dir, double x) { return dir > 0 ? x - p->x0 : p->x1 - x; }
/* D1(a): stop point of a car (x, dir, length L, width wd) in borrow space p for a need (cm). Returns 1 with *xs, *rem (remaining width at the
 * stop point), *kc (fewest direction changes there) and *fwd (first motion forward); 0 if no point reaches the need from this side; -1 if the
 * space is a wide area / has no depth (legacy j2b_stand applies). B4M4N_MIDSTOP: midpoint and the space's best remaining width (pre-fix). */
static int b4m4_stop_geo(double L, double wd, double rho, const j22_sp_t *p, double x, int dir, double need, double *xs, double *rem, int *kc, int *fwd) {
    if (p->wide || p->dep <= 0.0) return -1;
    const b4m4_prof_t *f = b4m4_prof(L, wd, p->lw, p->x1 - p->x0, p->dep, rho);
    if (f->nb <= 0) return -1;
    const double uc = b4m4_u(p, dir, x);
    if (B4M4N(B4M4N_MIDSTOP)) {
        double m = 0.5 * (p->x0 + p->x1);
        int e = (m - x) * dir >= -0.5 ? 1 : 2, k = -1;
        double best = f->mp[e][3];
        for (int q = 0; q <= 3; ++q) if (f->mp[e][q] >= need - S2_TOL_CM) { k = q; break; }
        *xs = m; *rem = best; *kc = k < 0 ? 0 : k; *fwd = e == 1;
        return best >= need - S2_TOL_CM;
    }
    for (int b = 0; b < f->nb; ++b) {   /* forward: nearest bin at or ahead of the car */
        double u = f->u0 + ((double)b + 0.5) * B4M4_BU;
        if (u < uc - 0.5 || u < 0.0 || u > f->slen) continue;   /* the footprint centre stays alongside the space */
        if (b4m4_pr(f, 1, 3, b) >= need - S2_TOL_CM) {
            int k = 0;
            while (k < 3 && b4m4_pr(f, 1, k, b) < need - S2_TOL_CM) k++;
            *xs = b4m4_x(p, dir, u); *rem = b4m4_pr(f, 1, 3, b); *kc = k; *fwd = 1;
            return 1;
        }
    }
    for (int b = f->nb - 1; b >= 0; --b) {   /* reverse: nearest bin behind the car */
        double u = f->u0 + ((double)b + 0.5) * B4M4_BU;
        if (u >= uc - 0.5 || u < 0.0 || u > f->slen) continue;
        if (b4m4_pr(f, 2, 3, b) >= need - S2_TOL_CM) {
            int k = 0;
            while (k < 3 && b4m4_pr(f, 2, k, b) < need - S2_TOL_CM) k++;
            *xs = b4m4_x(p, dir, u); *rem = b4m4_pr(f, 2, 3, b); *kc = k; *fwd = 0;
            return 1;
        }
    }
    return 0;
}
/* remaining width of a car standing at x in space p (profile bin of x, best over both first motions; legacy value if the profile has none) */
static double b4m4_rem_at(double L, double wd, double rho, const j22_sp_t *p, double x, int dir, int ent) {
    const b4m4_prof_t *f = b4m4_prof(L, wd, p->lw, p->x1 - p->x0, p->dep, rho);
    if (f->nb <= 0) return -1.0;
    int b = (int)floor((b4m4_u(p, dir, x) - f->u0) / B4M4_BU);
    if (b < 0 || b >= f->nb) return -1.0;
    double r = b4m4_pr(f, ent == 2 ? 2 : 1, 3, b);
    return r;
}
/* D1(b): can our car i reach stop point st (first forward motion) before the oncoming car closes in? */
static int b4m4_race_ok(const j2b_w_t *w, int i, double st) {
    const j2b_car_t *a = &w->c[i], *b = &w->c[1 - i];
    if (!j2b_act(b) || j2b_passed(w)) return 1;
    double room = (b->x - st) * a->dir - j2b_hl(w) - J22_KEEP;   /* how far the oncoming car may still come before it blocks the stop point */
    if (room < 0.0) return 0;                                    /* = the pre-fix static test */
    if (B4M4N(B4M4N_STATIC)) return 1;
    double d = (st - a->x) * a->dir;
    if (d <= 0.0) return 1;
    int byl = b->st == J22_TOSP || b->st == J22_ENT || b->st == J22_INSP;
    double vo = byl ? 0.0 : (b->av ? (w->p.vopen > J22_AV_V ? w->p.vopen : J22_AV_V) : b->vh);
    double v1 = j2b_v(w, i, 1) / S2_TICK_S, vc = J22_AV_V, D0 = j2b_dist(w), ta;
    if (v1 > vc + 1e-9 && D0 > J2B_NEAR) {   /* open speed until the cars are J2B_NEAR apart, crawl after */
        double t1 = (D0 - J2B_NEAR) / (v1 + vo), d1 = v1 * t1;
        ta = d1 >= d ? d / v1 : t1 + (d - d1) / vc;
    } else ta = d / vc;
    ta += 2.0 * S2_TICK_S;
    return vo * ta <= room;
}
