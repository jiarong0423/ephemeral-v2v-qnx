/*
 * v2v_b4m4_geo.inc.c - B4M4A (task B4M4A deliverable 1; macro V2V_B4M4 on top of V2V_B4M3, default OFF): the geometry parameter registry.
 * Included by src/v2v_spec2_sim.inc.c right after b4m3_scene_apply. SIMULATION values only; low speed; at most three cars; host only.
 *
 * Registry (data file, default qnx_target/data/b4m4_registry.tsv, env V2V_B4M4_REG overrides; tab separated, '#' comment lines):
 *   key  kind  status  value  unit  label  source  endpoints  target  fallback_value  fallback_label  fallback_source
 * kind  site (a geometric input of the alley) or vehicle (a vehicle / clearance value);
 * status FIXED (an inherited input of the B4M3 tables; checked against include/v2v_map.h V2V_MAP_PROV by test S188),
 *        PENDING (a 2026-11-18 tape placeholder: the engine uses the fallback columns), FILLED (the tape value is in value / label / source / endpoints);
 * label  site rows: MEASURED (tape / level with a record line AND both endpoints), MEASURED_UNCONFIRMED (tape reading whose endpoints are not
 *        confirmed), PHOTO_ESTIMATE, MAP_DERIVED (open map), ASSUMED; vehicle rows may also carry SPEC (official spec sheets).
 * The main line fills a placeholder by editing ONE line of the data file (status FILLED, value, label, source, endpoints); no code change; the
 * strata tool and the B4M4 runner print the registry hash and refuse a strata file computed from another registry.
 * B4M4N_NOLABEL (negative control): the fallback label of b4m4:m2_bay_dep is dropped while loading -> validation fails -> test S188 fails.
 */
#if !defined(V2V_B4M3)
#error "V2V_B4M4 needs V2V_B4M3 (and so V2V_J22B and V2V_B4MAP)"
#endif
#ifndef V2V_B4M4_NEG
#define V2V_B4M4_NEG 0u
#endif
#define B4M4N_MIDSTOP 0x01u  /* D1(a) off: the stop point inside a borrow space is the space midpoint again          -> S186 (test_spec2) */
#define B4M4N_STATIC  0x02u  /* D1(b) off: reachability is the static distance at decision time (no approach race)    -> S187 (test_spec2) */
#define B4M4N_NOLABEL 0x04u  /* registry: the fallback label of b4m4:m2_bay_dep is dropped while loading               -> S188 (test_spec2) */
#define B4M4N_NOHASH  0x08u  /* the runner accepts a strata file computed from another registry                     -> host check H7 */
#define B4M4N(b) ((((uint32_t)(V2V_B4M4_NEG)) & (b)) != 0u)

#define B4M4_REG_MAX 192
typedef struct {
    char key[64], kind[16], status[16], unit[8], label[32], source[320], endpoints[160], target[96], fb_label[32], fb_source[320];
    double value, fb_value;
    int filled, pending, has_value;
} b4m4_reg_row_t;
static b4m4_reg_row_t g_b4reg[B4M4_REG_MAX];
static int g_b4reg_n = -1;                 /* -1: not loaded */
static char g_b4reg_err[400] = "";
static char g_b4reg_path[600] = "";
static uint32_t g_b4reg_hash = 0u;
/* the eight 2026-11-18 tape placeholders (key, what it overrides in the B4M4 planner geometry) */
static const char *const B4M4_PH[8] = {"b4m4:m2_drivable_w", "b4m4:m2_bay_len", "b4m4:m2_bay_dep", "b4m4:m2_alley_slope",
                                       "b4m4:m1_recess_dep", "b4m4:m1_recess_len", "b4m4:m3_pocket_len", "b4m4:m3_pocket_dep"};
static const char *const B4M4_SITE_LABELS[5] = {"MEASURED", "MEASURED_UNCONFIRMED", "PHOTO_ESTIMATE", "MAP_DERIVED", "ASSUMED"};
static int b4m4_site_label(const char *l) { for (int i = 0; i < 5; ++i) if (strcmp(l, B4M4_SITE_LABELS[i]) == 0) return 1; return 0; }
static int b4m4_num(const char *s, double *v) {
    char *e = NULL;
    if (s == NULL || *s == '\0' || strcmp(s, "-") == 0) return 0;
    double x = strtod(s, &e);
    if (e == s || *e != '\0' || !isfinite(x)) return 0;
    *v = x;
    return 1;
}
static void b4m4_cpy(char *d, size_t n, const char *s) { snprintf(d, n, "%s", (s && strcmp(s, "-") != 0) ? s : ""); }
static const b4m4_reg_row_t *b4m4_reg_row(const char *key) {
    for (int i = 0; i < g_b4reg_n; ++i) if (strcmp(g_b4reg[i].key, key) == 0) return &g_b4reg[i];
    return NULL;
}
/* effective value / label: FILLED -> the tape value; PENDING -> the fallback; FIXED -> the inherited value */
static double b4m4_reg_eff(const b4m4_reg_row_t *r) { return r->pending ? r->fb_value : r->value; }
static const char *b4m4_reg_lab(const b4m4_reg_row_t *r) { return r->pending ? r->fb_label : r->label; }
static int b4m4_reg_bad(int line, const char *key, const char *why) {
    snprintf(g_b4reg_err, sizeof g_b4reg_err, "registry %s line %d (%s): %s", g_b4reg_path, line, key, why);
    g_b4reg_n = -1;
    return -1;
}
/* load and validate; 0 ok, -1 (g_b4reg_err) on any violation */
static int b4m4_reg_load(const char *path) {
    if (path == NULL || *path == '\0') { const char *e = getenv("V2V_B4M4_REG"); path = (e && *e) ? e : "data/b4m4_registry.tsv"; }
    snprintf(g_b4reg_path, sizeof g_b4reg_path, "%s", path);
    g_b4reg_n = -1; g_b4reg_err[0] = '\0';
    FILE *f = fopen(path, "r");
    if (!f) { snprintf(g_b4reg_err, sizeof g_b4reg_err, "registry %s: cannot open", path); return -1; }
    char buf[4096];
    int n = 0, line = 0, hdr = 0;
    uint32_t h = 2166136261u;
    while (fgets(buf, sizeof buf, f)) {
        line++;
        size_t L = strlen(buf);
        while (L && (buf[L - 1] == '\n' || buf[L - 1] == '\r')) buf[--L] = '\0';
        if (L == 0 || buf[0] == '#') continue;
        char *col[12]; int nc = 0; char *p = buf;
        while (nc < 12) { col[nc++] = p; char *t = strchr(p, '\t'); if (!t) break; *t = '\0'; p = t + 1; }
        if (!hdr) { hdr = 1; if (nc != 12 || strcmp(col[0], "key") != 0) { fclose(f); return b4m4_reg_bad(line, "header", "want 12 columns starting with key"); } continue; }
        if (nc != 12) { fclose(f); return b4m4_reg_bad(line, col[0], "want 12 tab-separated columns"); }
        if (n >= B4M4_REG_MAX) { fclose(f); return b4m4_reg_bad(line, col[0], "too many rows"); }
        b4m4_reg_row_t *r = &g_b4reg[n];
        memset(r, 0, sizeof *r);
        b4m4_cpy(r->key, sizeof r->key, col[0]); b4m4_cpy(r->kind, sizeof r->kind, col[1]); b4m4_cpy(r->status, sizeof r->status, col[2]);
        b4m4_cpy(r->unit, sizeof r->unit, col[4]); b4m4_cpy(r->label, sizeof r->label, col[5]); b4m4_cpy(r->source, sizeof r->source, col[6]);
        b4m4_cpy(r->endpoints, sizeof r->endpoints, col[7]); b4m4_cpy(r->target, sizeof r->target, col[8]); b4m4_cpy(r->fb_label, sizeof r->fb_label, col[10]);
        b4m4_cpy(r->fb_source, sizeof r->fb_source, col[11]);
        r->has_value = b4m4_num(col[3], &r->value);
        int hfb = b4m4_num(col[9], &r->fb_value);
        if (B4M4N(B4M4N_NOLABEL) && strcmp(r->key, "b4m4:m2_bay_dep") == 0) r->fb_label[0] = '\0';
        if (r->key[0] == '\0') { fclose(f); return b4m4_reg_bad(line, "?", "empty key"); }
        for (int q = 0; q < n; ++q) if (strcmp(g_b4reg[q].key, r->key) == 0) { fclose(f); return b4m4_reg_bad(line, r->key, "duplicate key"); }
        int site = strcmp(r->kind, "site") == 0, veh = strcmp(r->kind, "vehicle") == 0;
        if (!site && !veh) { fclose(f); return b4m4_reg_bad(line, r->key, "kind must be site or vehicle"); }
        r->filled = strcmp(r->status, "FILLED") == 0; r->pending = strcmp(r->status, "PENDING") == 0;
        if (!r->filled && !r->pending && strcmp(r->status, "FIXED") != 0) { fclose(f); return b4m4_reg_bad(line, r->key, "status must be FIXED, PENDING or FILLED"); }
        int ph = 0;
        for (int q = 0; q < 8; ++q) if (strcmp(r->key, B4M4_PH[q]) == 0) ph = 1;
        if (ph && strcmp(r->status, "FIXED") == 0) { fclose(f); return b4m4_reg_bad(line, r->key, "a 2026-11-18 placeholder must be PENDING or FILLED"); }
        if (!ph && strcmp(r->status, "FIXED") != 0) { fclose(f); return b4m4_reg_bad(line, r->key, "only the eight placeholders may be PENDING / FILLED"); }
        if (r->pending) {
            if (!hfb) { fclose(f); return b4m4_reg_bad(line, r->key, "PENDING needs a numeric fallback_value"); }
            if (!(b4m4_site_label(r->fb_label) || (veh && strcmp(r->fb_label, "SPEC") == 0))) { fclose(f); return b4m4_reg_bad(line, r->key, "PENDING fallback_label missing or not one of the five labels"); }
            if (r->fb_source[0] == '\0') { fclose(f); return b4m4_reg_bad(line, r->key, "PENDING needs a fallback_source"); }
        } else {
            const char *lab = r->label;
            if (!(b4m4_site_label(lab) || (veh && strcmp(lab, "SPEC") == 0))) { fclose(f); return b4m4_reg_bad(line, r->key, "label missing or not one of MEASURED / MEASURED_UNCONFIRMED / PHOTO_ESTIMATE / MAP_DERIVED / ASSUMED (vehicle: + SPEC)"); }
            if (r->source[0] == '\0') { fclose(f); return b4m4_reg_bad(line, r->key, "source missing"); }
            if (strcmp(lab, "MEASURED") == 0 && r->endpoints[0] == '\0') { fclose(f); return b4m4_reg_bad(line, r->key, "MEASURED needs both endpoints (else MEASURED_UNCONFIRMED)"); }
            if (r->filled) {
                if (!r->has_value) { fclose(f); return b4m4_reg_bad(line, r->key, "FILLED needs a numeric value"); }
                if (strcmp(lab, "MEASURED") != 0 && strcmp(lab, "MEASURED_UNCONFIRMED") != 0) { fclose(f); return b4m4_reg_bad(line, r->key, "FILLED (2026-11-18 tape) must be MEASURED or MEASURED_UNCONFIRMED"); }
                if (r->value < 0.0 || r->value > 5000.0) { fclose(f); return b4m4_reg_bad(line, r->key, "FILLED value out of range 0..5000"); }
            }
        }
        char tmp[200];
        snprintf(tmp, sizeof tmp, "%s|%s|%.4f|%s", r->key, r->status, (r->pending || r->has_value) ? b4m4_reg_eff(r) : -1.0, b4m4_reg_lab(r));
        for (const char *c = tmp; *c; ++c) { h ^= (uint8_t)*c; h *= 16777619u; }
        n++;
    }
    fclose(f);
    if (!hdr) return b4m4_reg_bad(line, "header", "no header line");
    g_b4reg_n = n;
    for (int q = 0; q < 8; ++q) if (b4m4_reg_row(B4M4_PH[q]) == NULL) return b4m4_reg_bad(0, B4M4_PH[q], "placeholder row missing");
    g_b4reg_hash = h;
    return 0;
}
/* the effective value of a placeholder or vehicle row (the registry must be loaded) */
static double b4m4_reg_v(const char *key) {
    const b4m4_reg_row_t *r = b4m4_reg_row(key);
    return r ? b4m4_reg_eff(r) : -1e9;
}

/* B4M4 geometry: the B4M3 geometry arm with the registry placeholders applied (PENDING = the B4M3 value, checked by S188). The sensitivity arms
 * keep their own value: lane330 keeps the photo lane, slope56 keeps 5.6 % in the M2 alley. M2: drivable width -> alley segment + borrow cell lane
 * width; bay -> stop_box (the author's "empty bay" (temporary stopping bay), READINGS) length (x1 = x0 + len) and depth; alley slope. M1 recess, M3 pocket: length and depth. */
static void b4m4_scene_apply(const j2b_prm_t *p, j22_sc_t *s) {
    int id = p->scene, arm = p->b4geo;
    if (arm <= V2V_GEO_B4M2) return;
    if (g_b4reg_n < 0) return;
    for (int j = 0; j < s->nsp; ++j) {
        j22_sp_t *q = &s->sp[j];
        if (id == 1 && strcmp(q->name, "recess") == 0) { q->dep = b4m4_reg_v("b4m4:m1_recess_dep"); q->x1 = q->x0 + b4m4_reg_v("b4m4:m1_recess_len"); }
        if (id == 3 && strcmp(q->name, "pocket") == 0) { q->dep = b4m4_reg_v("b4m4:m3_pocket_dep"); q->x1 = q->x0 + b4m4_reg_v("b4m4:m3_pocket_len"); }
    }
    if (id != 2) return;
    v2v_geo_t g;
    v2v_map_geo(arm, &g);
    if (arm != V2V_GEO_LANE330) g.m2_lane_w = b4m4_reg_v("b4m4:m2_drivable_w");
    if (arm != V2V_GEO_SLOPE56) g.m2_alley_slope = b4m4_reg_v("b4m4:m2_alley_slope");
    g.m2_box_dep = b4m4_reg_v("b4m4:m2_bay_dep");
    int k = 0;
    for (unsigned i = 0; i < V2V_MAP_NSEG && k < s->nseg; ++i) {
        if (V2V_MAP_SEG[i].scene != id) continue;
        j22_seg_t *q = &s->seg[k++];
        if (i == 13u) q->slope = g.m2_junc_slope;
        if (i == 14u) { q->w = g.m2_lane_w; q->slope = g.m2_alley_slope; }
    }
    for (int j = 0; j < s->nsp; ++j) {
        j22_sp_t *q = &s->sp[j];
        if (strcmp(q->name, "stop_box") == 0) { q->lw = g.m2_lane_w; q->dep = g.m2_box_dep; q->slope = g.m2_alley_slope; q->x1 = q->x0 + b4m4_reg_v("b4m4:m2_bay_len"); }
        if (strcmp(q->name, "left_band") == 0) { q->lw = g.m2_lane_w; q->slope = g.m2_alley_slope; }
    }
    const double j0 = v2v_mx(V2V_MAP_SEG[13].x0, 0.0, 0.0), j1 = v2v_mx(V2V_MAP_SEG[13].x1, 0.0, 0.0), a0 = v2v_mx(V2V_MAP_SEG[14].x0, 0.0, 0.0),
                 a1 = v2v_mx(V2V_MAP_SEG[14].x1, 0.0, 0.0);
    if (g.m2_junc_slope > 0.0 && g.m2_alley_slope > 0.0) { s->sl0 = j0; s->sl1 = a1; s->slope = g.m2_junc_slope > g.m2_alley_slope ? g.m2_junc_slope : g.m2_alley_slope; }
    else if (g.m2_junc_slope > 0.0) { s->sl0 = j0; s->sl1 = j1; s->slope = g.m2_junc_slope; }
    else if (g.m2_alley_slope > 0.0) { s->sl0 = a0; s->sl1 = a1; s->slope = g.m2_alley_slope; }
    else { s->sl0 = s->sl1 = 0.0; s->slope = 0.0; }
}
/* the positive-control space of B4M4 (prm pclen > 0): an exaggerated borrow space beside the M2 alley lane (as V2V_PC's pc_big) */
static void b4m4_scene_pc(const j2b_prm_t *p, j22_sc_t *s) {
    if (p->pclen <= 0.0 || p->scene != 2 || s->nsp >= J22_NSP) return;
    double lw = 0.0, sl = 0.0;
    for (int k = 0; k < s->nseg; ++k) if (s->seg[k].x0 <= p->pcx0 && s->seg[k].x1 > p->pcx0) { lw = s->seg[k].w; sl = s->seg[k].slope; }
    j22_sp(s, "pc_b4m4", p->pcx0, p->pcx0 + p->pclen, p->pcdep, lw, sl, S2J_E_FWD | S2J_E_REV, 0, 1, 1);
}
