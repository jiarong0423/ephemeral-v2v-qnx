/*
 * v2v_b4m4_run.inc.c - B4M4A runners (macro V2V_B4M4, default OFF; included at the end of the B4M3 block of src/v2v_spec2_sim.inc.c).
 * SIMULATION values only; low speed; at most three cars; human model from the literature, not calibrated; no conclusion is computed here.
 *   V2V_SPEC2_B4M4STRATA=1  geometry strata BEFORE any simulation: for every scene x geometry arm x clearance, every space of the planner scene:
 *                           our car's best remaining width (swept lattice, <= 3 direction changes, partial tuck allowed), tuck depth, fewest
 *                           direction changes, the nearest feasible stop point of the reachable tuck profile, usable (remaining >= need);
 *                           class A = at least one borrow space usable, B = none. strata.csv (header line carries the registry hash).
 *   V2V_SPEC2_B4M4ABL=1     three-arm runner A00 / A01 / A11 (B4M4_PREREG_DRAFT_20261118 section 2; no A10): humans may use borrow spaces in
 *                           every arm, our car's borrow-cell map is the only difference between A01 and A11; the D1 fix is on in every arm.
 *                           Needs V2V_B4M4_STRATA=<strata.csv> of the SAME registry (hash checked); tags every row A / B.
 *                           spec2_b4m4abl.csv (one row per setting, the B4M3 columns incl. the take-over mask + stratum + secondary metric
 *                           means) and spec2_b4m4abl_runs.csv (one row per run: take-over, reverse distance, conflict clearance time,
 *                           oncoming-car blocked time). Sharding V2V_B4M4_SHARD="i/n"; blocks V2V_B4M4_BLOCKS="MB" / "MS" (default both).
 *   V2V_SPEC2_B4M4PC=1      positive control rerun with the D1 fix off / on: M2 main geometry, typical human, the 36 MB settings, A01 vs A11,
 *                           (0) no extra space: our picks vs entries of stop_box / left_band; (1) exaggerated space (x0 V2V_PC_X0 or 2500 cm,
 *                           1500 x 400 cm) for our car only; (2) the same space usable by the human too. pc4_summary.txt, pc4_rows.csv.
 * Registry: data/b4m4_registry.tsv (env V2V_B4M4_REG); every runner loads and validates it first and exits 2 on a violation.
 */
typedef struct { const char *name; int base; const char *hwkey; } b4m4_geo_t;
static const b4m4_geo_t B4M4_GEO[7] = {{"main", V2V_GEO_MAIN, NULL}, {"hw200", V2V_GEO_MAIN, "b4m4:hw_narrow"}, {"hw220", V2V_GEO_HW220, NULL},
                                       {"r600", V2V_GEO_R600, NULL}, {"lane330", V2V_GEO_LANE330, NULL}, {"slope56", V2V_GEO_SLOPE56, NULL},
                                       {"recocc", V2V_GEO_RECOCC, NULL}};
static const int B4M4_SGEO[3][6] = {{0, 1, 2, 3, 6, -1}, {0, 1, 2, 3, 4, 5}, {0, 1, 2, 3, -1, -1}};
static const double B4M4_CLR[3] = {50.0, 70.0, 100.0};
static const int B4M4_ARMS[3] = {0, 2, 3};   /* A00, A01, A11 (B4A_ARM indices; A10 not run) */
static int b4m4_reg_need(void) {
    if (g_b4reg_n >= 0) return 0;
    if (b4m4_reg_load(NULL) != 0) { fprintf(stderr, "ERROR %s\n", g_b4reg_err); return 2; }
    return 0;
}
static void b4m4_prm(j2b_prm_t *p, int sc, int gi) {
    *p = j2b_def(sc);
    b4m3_prm_geo(p, B4M4_GEO[gi].base);
    if (B4M4_GEO[gi].hwkey) p->hw = b4m4_reg_v(B4M4_GEO[gi].hwkey);
    p->b4m4 = 1; p->b4reg = 1;
}
/* provenance label of a space field from the registry (placeholder rows first, then cell:<row>.<field>, then cell:<row>.*) */
static const char *b4m4_sp_label(int scene, const char *sp, const char *field) {
    static char out[4][48]; static int ro = 0;
    char *o = out[ro++ & 3];
    const char *ph = NULL;
    if (scene == 2 && !strcmp(sp, "stop_box")) ph = !strcmp(field, "dep") ? "b4m4:m2_bay_dep" : (!strcmp(field, "len") ? "b4m4:m2_bay_len" : "b4m4:m2_drivable_w");
    if (scene == 2 && !strcmp(sp, "left_band") && !strcmp(field, "lw")) ph = "b4m4:m2_drivable_w";
    if (scene == 1 && !strcmp(sp, "recess") && strcmp(field, "lw")) ph = !strcmp(field, "dep") ? "b4m4:m1_recess_dep" : "b4m4:m1_recess_len";
    if (scene == 3 && !strcmp(sp, "pocket") && strcmp(field, "lw")) ph = !strcmp(field, "dep") ? "b4m4:m3_pocket_dep" : "b4m4:m3_pocket_len";
    if (ph) { const b4m4_reg_row_t *r = b4m4_reg_row(ph); snprintf(o, 48, "%s%s", r ? b4m4_reg_lab(r) : "NONE", r && r->pending ? "(PENDING)" : ""); return o; }
    const char *fk = !strcmp(field, "len") ? "x1" : field;
    for (unsigned i = 0; i < V2V_MAP_NCELL; ++i) {
        const v2v_map_cell_t *q = &V2V_MAP_CELL[i];
        if (q->name == NULL || q->scene != scene || strcmp(q->name, sp) != 0) continue;
        char k1[48], k2[48];
        snprintf(k1, sizeof k1, "cell:%u.%s", i, fk); snprintf(k2, sizeof k2, "cell:%u.*", i);
        const b4m4_reg_row_t *r = b4m4_reg_row(k1);
        if (!r) r = b4m4_reg_row(k2);
        snprintf(o, 48, "%s", r ? b4m4_reg_lab(r) : "NONE");
        return o;
    }
    snprintf(o, 48, "%s", "SCENARIO");
    return o;
}
static int run_b4m4_strata(void) {
    if (b4m4_reg_need()) return 2;
    char path[700];
    snprintf(path, sizeof path, "%s/strata.csv", g_s2_outdir);
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "ERROR cannot write %s\n", path); return 2; }
    int npend = 0;
    for (int q = 0; q < 8; ++q) { const b4m4_reg_row_t *r = b4m4_reg_row(B4M4_PH[q]); npend += r && r->pending; }
    fprintf(f, "# b4m4_strata registry=%s registry_hash=%08x pending_placeholders=%d; SIMULATION geometry only (no run); our car %.0f x %.0f cm; need = other car mirror width + "
               "vehicle clearance of the setting; class A = >= 1 borrow space usable, B = none; class_prereg uses need = other car + legal gap (prereg section 3)\n",
            g_b4reg_path, g_b4reg_hash, npend, J2B_L, v2v_map_pv("b4m3:av_w"));
    fprintf(f, "scene,geo,clr_cm,need_cm,need_prereg_cm,space,kind,x0_cm,x1_cm,len_cm,dep_cm,lane_w_cm,entry_fwd,entry_rev,rem_fwd_cm,rem_rev_cm,best_rem_cm,tuck_cm,"
               "kmin_fwd,kmin_rev,stop_u_fwd_cm,rem_stop_fwd_cm,stop_u_rev_cm,rem_stop_rev_cm,tuck_stop_cm,occupied,usable,usable_prereg,n_usable_borrow,class,class_prereg,"
               "len_label,dep_label,lane_w_label\n");
    int nrow = 0, nkey = 0;
    for (int sc = 1; sc <= 3; ++sc) for (int g = 0; g < 6; ++g) {
        int gi = B4M4_SGEO[sc - 1][g];
        if (gi < 0) continue;
        for (int ci = 0; ci < 3; ++ci) {
            j2b_prm_t p;
            b4m4_prm(&p, sc, gi);
            p.clr = B4M4_CLR[ci];
            j22_sc_t s;
            j2b_scene(&p, &s);
            v2v_geo_t gg; v2v_map_geo(p.b4geo, &gg);
            const double rho = s2jb_rra(p.rmin, J2B_WB, J2B_TW), need = p.hw + s2jb_vclr(p.clr, p.legal, p.neg), needp = p.hw + gg.gap;
            int us[J22_NSP], up[J22_NSP], occ[J22_NSP], nu = 0, nup = 0;
            double rf[J22_NSP], rr[J22_NSP], uf[J22_NSP], ur[J22_NSP], mf[J22_NSP], mr[J22_NSP]; int kf[J22_NSP], kr[J22_NSP];
            for (int k = 0; k < s.nsp; ++k) {
                const j22_sp_t *q = &s.sp[k];
                const s2m3_rem_t *R = b4m3_remset(J2B_L, p.avw, q, rho);
                rf[k] = s2m3_best(R, 1, NULL); rr[k] = s2m3_best(R, 2, NULL);
                kf[k] = s2m3_kmin(R, 1, need, S2_TOL_CM); kr[k] = s2m3_kmin(R, 2, need, S2_TOL_CM);
                occ[k] = gg.m1_recess_occ && !strcmp(q->name, "recess");
                us[k] = !occ[k] && (kf[k] >= 0 || kr[k] >= 0);
                up[k] = !occ[k] && (s2m3_kmin(R, 1, needp, S2_TOL_CM) >= 0 || s2m3_kmin(R, 2, needp, S2_TOL_CM) >= 0);
                uf[k] = ur[k] = mf[k] = mr[k] = -1e9;
                if (!q->wide && q->dep > 0.0) {   /* the engine's rule: a stop point of the reachable tuck profile (footprint centre within the space) reaching the need */
                    double xs, rm; int kc, fw, okp = 0;
                    if (b4m4_stop_geo(J2B_L, p.avw, rho, q, q->x0 - 5000.0, 1, need, &xs, &rm, &kc, &fw) > 0 && fw) { uf[k] = xs - q->x0; mf[k] = rm; }
                    if (b4m4_stop_geo(J2B_L, p.avw, rho, q, q->x1 + 5000.0, 1, need, &xs, &rm, &kc, &fw) > 0 && !fw) { ur[k] = xs - q->x0; mr[k] = rm; }
                    if (b4m4_stop_geo(J2B_L, p.avw, rho, q, q->x0 - 5000.0, 1, needp, &xs, &rm, &kc, &fw) > 0 && fw) okp = 1;
                    if (b4m4_stop_geo(J2B_L, p.avw, rho, q, q->x1 + 5000.0, 1, needp, &xs, &rm, &kc, &fw) > 0 && !fw) okp = 1;
                    us[k] = !occ[k] && (uf[k] > -1e8 || ur[k] > -1e8);
                    up[k] = !occ[k] && okp;
                }
                if (!q->wide) { nu += us[k]; nup += up[k]; }
            }
            nkey++;
            for (int k = 0; k < s.nsp; ++k) {
                const j22_sp_t *q = &s.sp[k];
                double best = rf[k] > rr[k] ? rf[k] : rr[k], tuck = q->wide ? 0.0 : best - (q->lw - p.avw);
                char su[32], sr[32], mu[32], mv[32], ts[32];
                double ms = mf[k] > mr[k] ? mf[k] : mr[k];
                if (uf[k] > -1e8) { snprintf(su, sizeof su, "%.0f", uf[k]); snprintf(mu, sizeof mu, "%.1f", mf[k]); } else { snprintf(su, sizeof su, "-"); snprintf(mu, sizeof mu, "-"); }
                if (ur[k] > -1e8) { snprintf(sr, sizeof sr, "%.0f", ur[k]); snprintf(mv, sizeof mv, "%.1f", mr[k]); } else { snprintf(sr, sizeof sr, "-"); snprintf(mv, sizeof mv, "-"); }
                if (ms > -1e8) snprintf(ts, sizeof ts, "%.1f", ms - (q->lw - p.avw)); else snprintf(ts, sizeof ts, "-");
                fprintf(f, "M%d,%s,%.0f,%.0f,%.0f,%s,%s,%.0f,%.0f,%.0f,%.0f,%.0f,%d,%d,%.1f,%.1f,%.1f,%.1f,%d,%d,%s,%s,%s,%s,%s,%d,%d,%d,%d,%c,%c,%s,%s,%s\n", sc, B4M4_GEO[gi].name,
                        p.clr, need, needp, q->name, q->wide ? "wide" : "borrow", q->x0, q->x1, q->x1 - q->x0, q->dep, q->lw, (q->entry & S2J_E_FWD) != 0, (q->entry & S2J_E_REV) != 0,
                        rf[k], rr[k], best, tuck, kf[k], kr[k], su, mu, sr, mv, ts, occ[k], us[k], up[k], nu, nu > 0 ? 'A' : 'B', nup > 0 ? 'A' : 'B', b4m4_sp_label(sc, q->name, "len"),
                        b4m4_sp_label(sc, q->name, "dep"), b4m4_sp_label(sc, q->name, "lw"));
                nrow++;
            }
        }
    }
    fclose(f);
    printf("[spec2-b4m4strata] %d keys (scene x geometry x clearance), %d rows; registry hash %08x (%d placeholders pending); CSV %s; RESULT: PASS\n", nkey, nrow, g_b4reg_hash, npend, path);
    return 0;
}
/* ---- strata reader (the runner refuses a strata file of another registry or with a missing key) */
typedef struct { char scene[4], geo[16]; double clr; char cls; int nu; } b4m4_sk_t;
static b4m4_sk_t g_b4sk[256];
static int g_b4nsk = 0;
static int b4m4_strata_load(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "ERROR cannot read strata %s (run V2V_SPEC2_B4M4STRATA first)\n", path); return 2; }
    char buf[2048];
    unsigned hh = 0; int gothash = 0, line = 0, ic[6] = {-1, -1, -1, -1, -1, -1};
    g_b4nsk = 0;
    while (fgets(buf, sizeof buf, f)) {
        line++;
        if (buf[0] == '#') { const char *h = strstr(buf, "registry_hash="); if (h && sscanf(h, "registry_hash=%8x", &hh) == 1) gothash = 1; continue; }
        char *col[40]; int nc = 0; char *p = buf;
        buf[strcspn(buf, "\r\n")] = '\0';
        while (nc < 40) { col[nc++] = p; char *t = strchr(p, ','); if (!t) break; *t = '\0'; p = t + 1; }
        if (ic[0] < 0) {
            static const char *H[6] = {"scene", "geo", "clr_cm", "kind", "class", "n_usable_borrow"};
            for (int j = 0; j < 6; ++j) for (int c = 0; c < nc; ++c) if (!strcmp(col[c], H[j])) ic[j] = c;
            for (int j = 0; j < 6; ++j) if (ic[j] < 0) { fclose(f); fprintf(stderr, "ERROR strata %s: column %s missing\n", path, H[j]); return 2; }
            continue;
        }
        int need = 0; for (int j = 0; j < 6; ++j) if (ic[j] >= nc) need = 1;
        if (need) { fclose(f); fprintf(stderr, "ERROR strata %s line %d: short row\n", path, line); return 2; }
        double clr = atof(col[ic[2]]);
        int found = 0;
        for (int q = 0; q < g_b4nsk; ++q) if (!strcmp(g_b4sk[q].scene, col[ic[0]]) && !strcmp(g_b4sk[q].geo, col[ic[1]]) && g_b4sk[q].clr == clr) {
            found = 1;
            if (g_b4sk[q].cls != col[ic[4]][0]) { fclose(f); fprintf(stderr, "ERROR strata %s line %d: class differs within a key\n", path, line); return 2; }
        }
        if (!found) {
            if (g_b4nsk >= 256) { fclose(f); return 2; }
            b4m4_sk_t *e = &g_b4sk[g_b4nsk++];
            snprintf(e->scene, sizeof e->scene, "%s", col[ic[0]]); snprintf(e->geo, sizeof e->geo, "%s", col[ic[1]]); e->clr = clr; e->cls = col[ic[4]][0]; e->nu = atoi(col[ic[5]]);
            if (e->cls != 'A' && e->cls != 'B') { fclose(f); fprintf(stderr, "ERROR strata %s line %d: class %c\n", path, line, e->cls); return 2; }
        }
    }
    fclose(f);
    if (!gothash) { fprintf(stderr, "ERROR strata %s: no registry_hash in the header\n", path); return 2; }
    if (hh != g_b4reg_hash && !B4M4N(B4M4N_NOHASH)) { fprintf(stderr, "ERROR strata %s was computed from registry %08x, this registry is %08x: recompute the strata first\n", path, hh, g_b4reg_hash); return 2; }
    return 0;
}
static const b4m4_sk_t *b4m4_strata_key(int scene, const char *geo, double clr) {
    char sc[4]; snprintf(sc, sizeof sc, "M%d", scene);
    for (int q = 0; q < g_b4nsk; ++q) if (!strcmp(g_b4sk[q].scene, sc) && !strcmp(g_b4sk[q].geo, geo) && fabs(g_b4sk[q].clr - clr) < 1e-9) return &g_b4sk[q];
    return NULL;
}
typedef struct { j2b_prm_t p; char name[200]; char blk[4]; int arm, var, gi; } b4m4_set_t;
static int b4m4_settings(b4m4_set_t *S, int max) {
    static const double OCC[2] = {0.0, 0.3}, VO[3] = {30.0, 100.0, 150.0};
    int n = 0;
    for (int blk = 0; blk < 2; ++blk) for (int var = (blk ? 1 : 0); var <= (blk ? 6 : 0); ++var)
        for (int sc = 1; sc <= 3; ++sc) for (int g = 0; g < (blk ? 1 : 6); ++g) {
            int gi = B4M4_SGEO[sc - 1][g];
            if (gi < 0) continue;
            for (int ai = 0; ai < 3; ++ai) for (int pr = 0; pr < 3; ++pr) for (int ci = 0; ci < 3; ++ci) for (int oi = 0; oi < 2; ++oi)
                for (int va = (sc == 1 ? 1 : 0); va < 2; ++va) for (int vi = 0; vi < 3; ++vi) {
                    if (n >= max) return n;
                    b4m4_set_t *e = &S[n++];
                    memset(e, 0, sizeof *e);
                    b4m4_prm(&e->p, sc, gi);
                    e->p.hum = 1; e->p.prof = pr; e->p.clr = B4M4_CLR[ci]; e->p.occ = OCC[oi]; e->p.var = va; e->p.vopen = VO[vi];
                    b4a_arm(&e->p, B4M4_ARMS[ai]); b4a_var(&e->p, var);
                    e->arm = B4M4_ARMS[ai]; e->var = var; e->gi = gi; snprintf(e->blk, sizeof e->blk, "%s", blk ? "MS" : "MB");
                    snprintf(e->name, sizeof e->name, "%s_%s_M%d_%s_%s_%s_c%.0f_o%.0f_v%c_s%.0f", e->blk, B4A_ARM[e->arm], sc, J22_PRN[pr], B4M3_VAR[var], B4M4_GEO[gi].name,
                             e->p.clr, e->p.occ * 10.0, va ? 'b' : 'a', e->p.vopen);
                }
        }
    return n;
}
static int b4m4_bsp(const j22_sc_t *s, int k) { return k < s->nsp && !s->sp[k].wide; }

/* ---- 2026-12-08: two driverless cars on the registry geometry, handshake vs no handshake (PROTOCOL_2AV_20261208). Settings only; no rule changed. */
static int run_b4m4_2av(int trials) {
    static const char *ARM[5] = {"H", "N_tie", "N_random", "N_always", "N_never"};
    static const int POL[5] = {J2B_PROJ, J2B_PROJ, J2B_RANDOM, J2B_ALWAYS, J2B_NEVER};
    static const int GEOS[3][4] = {{0, 3, 6, -1}, {0, 3, 4, 5}, {0, 3, -1, -1}};
    static const double OCC[2] = {0.0, 0.3}, VO[3] = {30.0, 100.0, 150.0};
    if (b4m4_reg_need()) return 2;
    char path[700];
    snprintf(path, sizeof path, "%s/twoav_runs.csv", g_s2_outdir);
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "ERROR cannot write %s\n", path); return 2; }
    fprintf(f, "arm,scene,geo,clr_cm,occ_p,variant,v_open_cmps,trial,takeover,deadlock,timeout,livelock,done0,done1,t0_s,t1_s,clear_s,clear_censored,"
               "rev_cm,spot_stuck,coll,own_gap,own_subl,blind_stop,sl_nostop,ent_occ,min_lat_cm,hash\n");
    long runs = 0;
    for (int arm = 0; arm < 5; ++arm) {
        for (int sc = 1; sc <= 3; ++sc) for (int g = 0; g < 4; ++g) {
            const int gi = GEOS[sc - 1][g];
            if (gi < 0) continue;
            for (int ci = 0; ci < 3; ++ci) for (int oi = 0; oi < 2; ++oi) for (int va = (sc == 1 ? 1 : 0); va < 2; ++va) for (int vi = 0; vi < 3; ++vi) {
                j2b_prm_t p;
                b4m4_prm(&p, sc, gi);
                p.hum = 0; p.hs = arm == 0; p.pol[0] = p.pol[1] = POL[arm]; p.b4nomap = 0; p.b4today = 0;
                p.clr = B4M4_CLR[ci]; p.occ = OCC[oi]; p.var = va; p.vopen = VO[vi];
                if (getenv("V2V_2AV_SENSE")) p.sense = atof(getenv("V2V_2AV_SENSE"));   /* exploratory sensitivity, all arms */
                if (getenv("V2V_2AV_LOSS")) p.loss = atof(getenv("V2V_2AV_LOSS")); j2b_x_xray = getenv("V2V_2AV_XRAY") != NULL; j2b_x_meet = getenv("V2V_2AV_MEET") ? atoi(getenv("V2V_2AV_MEET")) : 0;      /* exploratory sensitivity, hand-shake messages only */
                for (int t = 0; t < trials; ++t) {
                    j2b_res_t r;
                    j2b_run(&p, t, &r, -1, NULL);
                    fprintf(f, "%s,M%d,%s,%.0f,%.1f,%c,%.0f,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%.1f,%d,%.1f,%d,%d,%d,%d,%d,%d,%d,%.1f,%08x\n",
                            ARM[arm], sc, B4M4_GEO[gi].name, p.clr, p.occ, va ? 'b' : 'a', p.vopen, t, (int)r.takeover, (int)r.deadlock, (int)r.timeout, (int)r.livelock,
                            (int)r.done[0], (int)r.done[1], r.done[0] ? r.tdone[0] * S2_TICK_S : -1.0, r.done[1] ? r.tdone[1] * S2_TICK_S : -1.0, r.b4clr, (int)r.b4clr_cens,
                            r.b4rev, (int)r.b4stuck, (int)r.coll, (int)r.own_gap, (int)r.own_subl, (int)r.blind_stop, (int)r.sl_nostop, (int)r.ent_occ, r.min_lat, r.hash);
                    runs++;
                }
            }
        }
        printf("[b4m4-2av] arm %s done (%ld runs so far)\n", ARM[arm], runs);
        fflush(stdout);
    }
    fclose(f);
    printf("[b4m4-2av] %ld runs; CSV %s; RESULT: DONE\n", runs, path);
    return 0;
}
static int run_b4m4_abl(int trials) {
    if (getenv("V2V_B4M4_2AV")) return run_b4m4_2av(trials);
    if (b4m4_reg_need()) return 2;
    const char *sp = getenv("V2V_B4M4_STRATA");
    if (!sp || !*sp) { fprintf(stderr, "ERROR V2V_B4M4_STRATA=<strata.csv> is required (geometry strata are computed before any simulation)\n"); return 2; }
    if (b4m4_strata_load(sp)) return 2;
    static b4m4_set_t S[20000];
    int ns = b4m4_settings(S, 20000), si = 0, sn = 1, bad = 0;
    const char *sh = getenv("V2V_B4M4_SHARD");
    if (sh && sscanf(sh, "%d/%d", &si, &sn) != 2) { fprintf(stderr, "ERROR bad V2V_B4M4_SHARD %s\n", sh); return 2; }
    if (sn < 1 || si < 0 || si >= sn || ns >= 20000 || trials > 1024) { fprintf(stderr, "ERROR bad shard / settings / trials\n"); return 2; }
    const char *only = getenv("V2V_B4M4_BLOCKS");
    if (only) { int k = 0; for (int q = 0; q < ns; ++q) if (strstr(only, S[q].blk) != NULL) S[k++] = S[q]; ns = k; }
    for (int q = 0; q < ns; ++q) if (!b4m4_strata_key(S[q].p.scene, B4M4_GEO[S[q].gi].name, S[q].p.clr)) { fprintf(stderr, "ERROR strata has no key for %s\n", S[q].name); return 2; }
    int a = (int)((long)ns * si / sn), b = (int)((long)ns * (si + 1) / sn);
    char path[700], rpath[700];
    printf("[spec2-b4m4abl] B4M4 three-arm runner A00 / A01 / A11 (D1 fix on; humans may use borrow spaces in every arm; SIMULATION values only). registry %08x, strata %s; "
           "%d settings, this shard %d..%d, %d trials per setting\n", g_b4reg_hash, sp, ns, a, b - 1, trials);
    snprintf(path, sizeof path, "%s/spec2_b4m4abl.csv", g_s2_outdir); snprintf(rpath, sizeof rpath, "%s/spec2_b4m4abl_runs.csv", g_s2_outdir);
    FILE *csv = fopen(path, "w"), *rc = fopen(rpath, "w");
    if (!csv || !rc) { fprintf(stderr, "ERROR cannot write %s / %s\n", path, rpath); if (csv) fclose(csv); if (rc) fclose(rc); return 2; }
    fprintf(csv, "block,setting,arm,geo,scene,profile,var,hw_cm,avw_cm,rmin_cm,clr_cm,need_cm,occ_p,variant,v_open_cmps,hrt_s,hdp,hpat_s,stratum,usable_borrow_spaces,registry_hash,"
                 "trials,takeovers,deadlocks45,timeouts,livelocks,reroutes,coll,own_gap,own_subl,blind_stop,sl_nostop,ent_occ,illsq_runs,hyields,borrow_entries,av_borrow_entries,"
                 "multi_entries,av_borrow_picks,av_borrow_stuck,av_borrow_stuck_side,av_rev_cm_mean,clear_s_mean,clear_censored,oncoming_blocked_s_mean,hash,mask\n");
    fprintf(rc, "setting,arm,scene,geo,clr_cm,need_cm,trial,stratum,takeover,deadlock,timeout,av_borrow_picks,av_borrow_entries,av_borrow_stuck,av_borrow_stuck_side,av_rev_cm,"
                "conflict_clear_s,clear_censored,oncoming_blocked_s,av_done,av_done_s,hash\n");
    long runs = 0;
    for (int q = a; q < b; ++q) {
        const b4m4_set_t *e = &S[q];
        const j2b_prm_t *p = &e->p;
        const b4m4_sk_t *sk = b4m4_strata_key(p->scene, B4M4_GEO[e->gi].name, p->clr);
        const double need = p->hw + s2jb_vclr(p->clr, p->legal, p->neg);
        j22_sc_t scn; j2b_scene(p, &scn);
        long to = 0, dl = 0, tm = 0, ll = 0, rr = 0, co = 0, og = 0, os = 0, bs = 0, sl = 0, eo = 0, isq = 0, hy = 0, be = 0, ab = 0, mu = 0, pk = 0, stk = 0, sts = 0, cen = 0;
        double rv = 0.0, cl = 0.0, bl = 0.0;
        uint32_t ch = 2166136261u;
        uint8_t m[128]; memset(m, 0, sizeof m);
        for (int t = 0; t < trials; ++t) {
            j2b_res_t r;
            j2b_run(p, t, &r, -1, NULL);
            int av = (t & 1) ? 0 : 1, rpk = 0, ren = 0;   /* j2b_init: car (trial & 1) is the human */
            for (int k = 0; k < scn.nsp; ++k) if (b4m4_bsp(&scn, k)) { rpk += r.b4pick[k]; ren += r.b4ent[k]; }
            to += r.takeover; dl += r.deadlock; tm += r.timeout; ll += r.livelock; rr += r.reroutes; co += r.coll; og += r.own_gap; os += r.own_subl; bs += r.blind_stop;
            sl += r.sl_nostop; eo += r.ent_occ; isq += r.illsq > 0; hy += r.hyields; be += r.b4borrow; ab += r.b4av_borrow; mu += r.b4multi; pk += rpk; stk += r.b4stuck; sts += r.b4stuck_side;
            rv += r.b4rev; cl += r.b4clr; bl += r.b4blk; cen += r.b4clr_cens;
            if (r.takeover) m[t >> 3] |= (uint8_t)(1u << (t & 7));
            s2_hash_d(&ch, (double)r.hash);
            fprintf(rc, "%s,%s,M%d,%s,%.0f,%.0f,%d,%c,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%d,%.1f,%d,%.1f,%08x\n", e->name, B4A_ARM[e->arm], p->scene, B4M4_GEO[e->gi].name, p->clr, need, t,
                    sk->cls, r.takeover, r.deadlock, r.timeout, rpk, ren, r.b4stuck, r.b4stuck_side, r.b4rev, r.b4clr, r.b4clr_cens, r.b4blk, r.done[av], r.done[av] ? r.tdone[av] * S2_TICK_S : -1.0, r.hash);
            runs++;
        }
        fprintf(csv, "%s,%s,%s,%s,M%d,%s,%s,%.0f,%.0f,%.0f,%.0f,%.0f,%.1f,%c,%.0f,%.1f,%.2f,%.0f,%c,%d,%08x,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,"
                     "%.1f,%.2f,%ld,%.2f,%08x,", e->blk, e->name, B4A_ARM[e->arm], B4M4_GEO[e->gi].name, p->scene, J22_PRN[p->prof], B4M3_VAR[e->var], p->hw, p->avw, p->rmin, p->clr, need,
                p->occ, p->var ? 'b' : 'a', p->vopen, p->hrt, p->hdp, p->hpat, sk->cls, sk->nu, g_b4reg_hash, trials, to, dl, tm, ll, rr, co, og, os, bs, sl, eo, isq, hy, be, ab, mu, pk, stk, sts,
                rv / trials, cl / trials, cen, bl / trials, ch);
        for (int k = 0; k < (trials + 7) / 8; ++k) fprintf(csv, "%02x", m[k]);
        fprintf(csv, "\n");
        if (co || og || bs || sl || eo || os) { bad = 1; printf("[spec2-b4m4abl] RULE BREACH %s: coll %ld own_gap %ld blind_stop %ld sl_nostop %ld ent_occ %ld own_sublegal %ld\n", e->name, co, og, bs, sl, eo, os); }
        if ((q - a) % 500 == 499 || q == b - 1) { printf("[spec2-b4m4abl] setting %d done (%ld runs so far)\n", q, runs); fflush(stdout); }
    }
    fclose(csv); fclose(rc);
    printf("[spec2-b4m4abl] %ld runs; CSV %s and %s\n", runs, path, rpath);
    printf("[spec2-b4m4abl] RESULT: %s\n", bad ? "FAIL (rule breach, see above)" : "PASS (no collision, no own approach inside the vehicle clearance, no AV motion beside a vehicle below 0.5 m, no wait inside a blind cell, full stop before every creep, no entry into an occupied space)");
    return bad ? 1 : 0;
}
/* ---- positive control rerun with the fix off / on (B4M4-native exaggerated space "pc_b4m4"; the V2V_PC runner is the original diagnosis) */
static int run_b4m4_pc(int trials) {
    if (b4m4_reg_need()) return 2;
    if (trials > 1024) { fprintf(stderr, "ERROR trials > 1024\n"); return 2; }
    static b4a_set_t S[20000];
    int ns = b4m3_settings(S, 20000), nset = 0, idx[2][64];
    double x0 = 2500.0;
    const char *xe = getenv("V2V_PC_X0");
    if (xe && *xe) x0 = atof(xe);
    for (int q = 0; q < ns && nset < 64; ++q) {
        const b4a_set_t *e = &S[q];
        if (strcmp(e->blk, "MB") || e->p.scene != 2 || e->p.b4geo != V2V_GEO_MAIN || e->p.prof != 1 || e->var != 0 || e->arm != 2) continue;
        idx[0][nset] = q; idx[1][nset] = -1;
        for (int r2 = 0; r2 < ns; ++r2) if (S[r2].arm == 3 && !strcmp(S[r2].blk, "MB") && !strcmp(S[r2].name + 7, e->name + 7)) { idx[1][nset] = r2; break; }
        if (idx[1][nset] < 0) return 2;
        nset++;
    }
    char path[700];
    snprintf(path, sizeof path, "%s/pc4_rows.csv", g_s2_outdir);
    FILE *f = fopen(path, "w");
    snprintf(path, sizeof path, "%s/pc4_summary.txt", g_s2_outdir);
    FILE *sm = fopen(path, "w");
    if (!f || !sm) { if (f) fclose(f); if (sm) fclose(sm); fprintf(stderr, "ERROR cannot write %s\n", path); return 2; }
    fprintf(sm, "# B4M4 positive control rerun (SIMULATION). M2 main geometry (registry %08x), typical human, %d MB settings x %d trials, A01 vs A11; fix off = B4M3 engine "
                "(+ the PC space), fix on = D1(a) stop point from the reachable tuck profile + D1(b) approach race. PC space x %.0f..%.0f, depth 400 cm.\n", g_b4reg_hash, nset, trials, x0, x0 + 1500.0);
    fprintf(f, "config,fix,arm,runs,takeovers,deadlocks,av_picks_stop_box,av_entries_stop_box,av_picks_left_band,av_entries_left_band,av_picks_pc,av_entries_pc,av_borrow_stuck,av_borrow_stuck_side,"
               "race_reject_ticks,av_rev_cm_mean,clear_s_mean,oncoming_blocked_s_mean,coll,own_gap\n");
    static const char *CN[3] = {"plain_m2_436", "pc_avonly", "pc_both"};
    static unsigned char TO[3][2][2][64][1024];
    for (int cfg = 0; cfg < 3; ++cfg) for (int fx = 0; fx < 2; ++fx) for (int am = 0; am < 2; ++am) {
        long n = 0, to = 0, dl = 0, pks = 0, ens = 0, pkl = 0, enl = 0, pkp = 0, enp = 0, stk = 0, sts = 0, rce = 0, co = 0, og = 0;
        double rv = 0.0, cl = 0.0, bl = 0.0;
        for (int si = 0; si < nset; ++si) {
            j2b_prm_t p = S[idx[am][si]].p;
            p.b4m4 = fx; p.b4reg = fx;
            if (cfg > 0) { p.pcx0 = x0; p.pclen = 1500.0; p.pcdep = 400.0; p.pcav = cfg == 1; }
            j22_sc_t scn; j2b_scene(&p, &scn);
            int ks = -1, kl = -1, kp = -1;
            for (int k = 0; k < scn.nsp; ++k) { if (!strcmp(scn.sp[k].name, "stop_box")) ks = k; if (!strcmp(scn.sp[k].name, "left_band")) kl = k; if (!strcmp(scn.sp[k].name, "pc_b4m4")) kp = k; }
            for (int t = 0; t < trials; ++t) {
                j2b_res_t r;
                j2b_run(&p, t, &r, -1, NULL);
                n++; to += r.takeover; dl += r.deadlock; stk += r.b4stuck; sts += r.b4stuck_side; rce += r.b4race; co += r.coll; og += r.own_gap;
                if (ks >= 0) { pks += r.b4pick[ks]; ens += r.b4ent[ks]; }
                if (kl >= 0) { pkl += r.b4pick[kl]; enl += r.b4ent[kl]; }
                if (kp >= 0) { pkp += r.b4pick[kp]; enp += r.b4ent[kp]; }
                rv += r.b4rev; cl += r.b4clr; bl += r.b4blk;
                TO[cfg][fx][am][si][t] = (unsigned char)r.takeover;
            }
        }
        fprintf(f, "%s,%s,%s,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%.1f,%.2f,%.2f,%ld,%ld\n", CN[cfg], fx ? "on" : "off", am ? "A11" : "A01", n, to, dl, pks, ens, pkl, enl, pkp, enp, stk, sts, rce,
                n ? rv / n : 0.0, n ? cl / n : 0.0, n ? bl / n : 0.0, co, og);
        fprintf(sm, "%-13s fix %-3s %s: runs %ld take-overs %ld | our picks / entries: stop_box %ld / %ld, left_band %ld / %ld, PC space %ld / %ld | borrow trips abandoned "
                    "(1 s blocked by the car ahead) %ld, (otherwise) %ld | race rejections (ticks) %ld | mean reverse %.0f cm, conflict clearance %.1f s, oncoming blocked %.1f s | coll %ld own_gap %ld\n",
                CN[cfg], fx ? "on" : "off", am ? "A11" : "A01", n, to, pks, ens, pkl, enl, pkp, enp, stk, sts, rce, n ? rv / n : 0.0, n ? cl / n : 0.0, n ? bl / n : 0.0, co, og);
    }
    for (int cfg = 0; cfg < 3; ++cfg) for (int fx = 0; fx < 2; ++fx) {
        long d = 0, a01 = 0, a11 = 0, both = 0;
        for (int si = 0; si < nset; ++si) for (int t = 0; t < trials; ++t) {
            int x = TO[cfg][fx][0][si][t], y = TO[cfg][fx][1][si][t];
            d += x != y; a01 += x && !y; a11 += !x && y; both += x && y;
        }
        fprintf(sm, "A01 vs A11 %-13s fix %-3s: take-over differs in %ld paired runs (A01 only %ld, A11 only %ld, both %ld)\n", CN[cfg], fx ? "on" : "off", d, a01, a11, both);
    }
    fclose(f); fclose(sm);
    printf("[spec2-b4m4pc] %d settings x %d trials x 2 arms x 2 fix x 3 configs; %s/pc4_summary.txt; RESULT: PASS\n", nset, trials, g_s2_outdir);
    return 0;
}
