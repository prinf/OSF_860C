// SPDX-License-Identifier: GPL-3.0-only
// glue_image1_main.h - glue_image1.h's measurements (included by glue_m47.h after its run and its checks)
typedef struct { const char *name; int wave, effort, catch_up; } i1_var_t;
static const i1_var_t i1_vars[] = { { "G2, constant push", 0, 0, 0 }, { "the catch-up, constant push", 0, 0, 1 }, { "G2, strokes", 1, 0, 0 },
                                    { "the effort, strokes", 1, 1, 0 }, { "both, strokes", 1, 1, 1 } };
static void i1_set(const i1_var_t *v) { m47w_on = v->wave; i1_effort = v->effort; i1_catch = v->catch_up; }

// the kerb: level 50, four pushes, at 70 moments from 1.5 to 2.4 s, 13 cycle phases, both lags, the three plants
static int i1_light;                    // 1: 15 to 40 Nm, the pushes of riding
static void i1_kerbs(uint32_t from, uint32_t moments)
{
    static const double pushes[2][4] = { { 40, 46, 53, 60 }, { 15, 23, 32, 40 } };
    const double *nms = pushes[i1_light];
    static uint8_t hit[5][24000];          // which kerbs trip: run against run, what each part adds and what it spares
    static const int against[5] = { -1, 0, -1, 2, 3 };
    for (unsigned v = 0; v < sizeof i1_vars / sizeof i1_vars[0]; v++) {
        i1_set(&i1_vars[v]);
        long n = 0, trips = 0; double sum = 0, hi = 0;
        for (uint32_t k = 0; k < moments; k++) for (int ni = 0; ni < 4; ni++) for (unsigned p = 0; p < M47_NPLANT; p++)
            for (uint32_t ph = 0; ph < 25u; ph += 2u) for (uint32_t lag = 1; lag <= 2u; lag++) {
                m47_event_ms = from + k * 13u;
                m47_run(&m47_tr[BM3], BM3, SC_KERB, 50u, nms[ni], &m47_plants[p], ph, lag);
                double q = m47_tr[BM3].peak_event;
                hit[v][n] = q >= 1400.0;
                n++; sum += q; trips += q >= 1400.0; if (q > hi) hi = q;
            }
        printf("  kerb, %-28s %6ld of %ld at 1,400 counts; the peak %4.0f on average, %4.0f at most\n", i1_vars[v].name, trips, n, sum / n, hi);
        long more = 0, less = 0;
        if (against[v] >= 0) {
            for (long i = 0; i < n; i++) { more += hit[v][i] && !hit[against[v]][i]; less += !hit[v][i] && hit[against[v]][i]; }
            printf("        against %s: %ld trip that did not, %ld do not that did\n", i1_vars[against[v]].name, more, less);
        }
        fflush(stdout);
    }
    m47_event_ms = M47_EVENT_DEFAULT;
}
static void i1_kerb(void) { i1_kerbs(1500u, 70u); }
static void i1_early(void) { i1_kmh = 12.0; i1_kerbs(50u, 73u); i1_kmh = -1.0; }

typedef struct { double n, mean, hi, low, none; } i1_row_t;
static void i1_add(i1_row_t *r, double x) { r->n++; r->mean += x; if (x > r->hi) r->hi = x; }
static double i1_peak100(const m47_trace_t *o)          // the highest mean of 100 ms
{
    double s = 0, hi = 0;
    for (uint32_t t = 0; t < o->n; t++) { s += o->q[t]; if (t >= 100u) s -= o->q[t - 100u]; if (t >= 99u && s / 100.0 > hi) hi = s / 100.0; }
    return hi;
}
static const uint32_t i1_lvs[4] = { 10, 35, 50, 70 };
static const double i1_nms[4] = { 10, 20, 40, 54 };
#define I1_RUNS for (int ni = 0; ni < 4; ni++) for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 25u; ph += 6u) for (uint32_t lag = 1; lag <= 2u; lag++)

static void i1_rest(void)
{
    // the start: the cranks to 60 rpm in 1.4 s as recorded (28 rpm after 0.65 s), the wheel's reading 12 km/h from before the
    // stop and the last pulse fresh: the worst the two wheel guards let in
    static const struct { const char *name; int sc; double kmh; int pulse, steep; } cases[] = {
        { "a start", SC_START, -1, 1, 1 }, { "a start, the wheel still reads 12", SC_START, 12, 1, 1 }, { "the same, no pulse", SC_START, 12, 0, 1 },
        { "a held wheel", SC_HELD, -1, 1, 0 }, { "a held wheel reading 6", SC_HELD, 6, 1, 0 }, { "a held wheel reading 12", SC_HELD, 12, 1, 0 },
        { "after a pause, 12 km/h", SC_REPUSH12, -1, 1, 0 }, { "after a pause, 25 km/h", SC_REPUSH25, -1, 1, 0 } };
    for (unsigned c = 0; c < sizeof cases / sizeof cases[0]; c++) for (int li = 0; li < 4; li++) {
        printf("  %-34s L%-2u", cases[c].name, i1_lvs[li]);
        i1_kmh = cases[c].kmh; i1_pulse = cases[c].pulse; m47_steep = cases[c].steep;
        for (unsigned v = 0; v < sizeof i1_vars / sizeof i1_vars[0]; v++) {
            i1_set(&i1_vars[v]);
            i1_row_t pk = { 0 }, p100 = { 0 }, h = { 0 }; int none = 0;
            I1_RUNS {
                m47_run(&m47_tr[BM3], BM3, cases[c].sc, i1_lvs[li], i1_nms[ni], &m47_plants[p], ph, lag);
                i1_add(&pk, m47_tr[BM3].peak); i1_add(&p100, i1_peak100(&m47_tr[BM3]));
                if (m47_tr[BM3].t_half >= 0) i1_add(&h, m47_tr[BM3].t_half); else none++;
            }
            printf(" | %4.0f /%5.0f, 0.1 s %4.0f, half %4.0f /%4.0f ms%s", pk.mean / pk.n, pk.hi, p100.hi, h.n ? h.mean / h.n : -1.0, h.hi, none ? "*" : "");
        }
        printf("\n"); fflush(stdout);
    }
    i1_kmh = -1; i1_pulse = 1; m47_steep = 0;
    // jerks: short pushes with the cranks going to and fro at slow pedalling (the two cases of glue_m47w.h)
    static const int cs[2] = { WC_HALF, WC_RATCHET };
    for (int c = 0; c < 2; c++) for (int li = 0; li < 4; li++) {
        printf("  %-34s L%-2u", m47w_case_name[cs[c]], i1_lvs[li]);
        m47w_case = cs[c]; m47w_rpm = m47_cad_rp = 30.0; m47_kmh_steady = 6.0;
        for (unsigned v = 2; v < sizeof i1_vars / sizeof i1_vars[0]; v++) {
            i1_set(&i1_vars[v]);
            i1_row_t pk = { 0 }, p100 = { 0 };
            for (int ni = 0; ni < 3; ni++) for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 25u; ph += 12u) {
                m47_run(&m47_tr[BM3], BM3, SC_STEADY, i1_lvs[li], i1_nms[ni], &m47_plants[p], ph, 1u);
                m47_trace_t *o = &m47_tr[BM3]; o->n = 14000u;
                double top = 0; for (uint32_t t = M47W_EV_MS; t < 14000u; t++) if (o->q[t] > top) top = o->q[t];
                i1_add(&pk, top); i1_add(&p100, i1_peak100(o));
            }
            printf(" | %4.0f /%5.0f, 0.1 s %4.0f /%4.0f", pk.mean / pk.n, pk.hi, p100.mean / p100.n, p100.hi);
        }
        printf("\n"); fflush(stdout);
    }
    m47w_case = WC_NONE; m47_cad_rp = 56.0; m47_kmh_steady = 12.0;
}

// the first current and half the demand behind 373 as it rode (no part of image 1): the most, ms (M47's guard: 60)
static void i1_lag(void)
{
    static const int scs[4] = { SC_START, SC_REPUSH12, SC_REPUSH25, SC_KERB };
    for (unsigned v = 0; v < sizeof i1_vars / sizeof i1_vars[0]; v++) for (int c = 0; c < 4; c++) {
        int first = 0, half = 0, over = 0, n = 0;
        for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++) for (unsigned p = 0; p < M47_NPLANT; p++)
            for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++) {
                m47w_on = i1_vars[v].wave; i1_effort = i1_catch = 0;
                m47_run(&m47_tr[B373], B373, scs[c], m47_levels[li], m47_nms[ni], &m47_plants[p], ph * 5u, lag);
                i1_set(&i1_vars[v]);
                m47_run(&m47_tr[BM3], BM3, scs[c], m47_levels[li], m47_nms[ni], &m47_plants[p], ph * 5u, lag);
                const m47_trace_t *a = &m47_tr[B373], *b = &m47_tr[BM3];
                n++; over += b->t_half >= 0 && a->t_half >= 0 && b->t_half - a->t_half > 60;
                if (b->t_first >= 0 && a->t_first >= 0 && b->t_first - a->t_first > first) first = b->t_first - a->t_first;
                if (b->t_half >= 0 && a->t_half >= 0 && b->t_half - a->t_half > half) half = b->t_half - a->t_half;
            }
        printf("  behind 373, %-28s %-20s the first current %4d ms, half the demand %4d ms at most; %d of %d over 60 ms\n", i1_vars[v].name, m47_sc_name[scs[c]], first, half, over, n);
    }
}

// `slip [RPM]` (56): the chain slips: off for 150 to 700 ms at 25 km/h, the cranks turning and the sensor at no force, then it bites; 42 moments of a
// stroke. How often the bite reaches the trip, and the mean peak. (525, the image without the drop: 83 % at level 20, 40 Nm, 150 ms)
static void i1_slip(void)
{
    static const uint32_t lvs[4] = { 10, 20, 35, 50 }, len[4] = { 150, 300, 500, 700 };
    static const double nms[5] = { 10, 20, 30, 40, 54 };
    for (int s = 0; s < 4; s++) for (int li = 0; li < 4; li++) for (int ni = 0; ni < 5; ni++) {
        printf("  %u ms off, level %u, %2.0f Nm", len[s], lvs[li], nms[ni]); m47_slip_ms = len[s];
        for (unsigned v = 2; v < 5; v++) {
            double n = 0, trips = 0, peak = 0;
            i1_set(&i1_vars[v]);
            for (uint32_t k = 0; k < 42u; k++) for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 25u; ph += 5u) for (uint32_t lag = 1; lag <= 2u; lag++) {
                m47_event_ms = 1500u + (uint32_t) (k * 728u / m47_cad_rp);
                m47_run(&m47_tr[BM3], BM3, SC_REGRIP, lvs[li], nms[ni], &m47_plants[p], ph, lag);
                n++; trips += m47_tr[BM3].peak_event >= 1400.0; peak += m47_tr[BM3].peak_event;
            }
            printf(" | %s: %5.1f %%, peak %4.0f", i1_vars[v].name, 100 * trips / n, peak / n);
        }
        printf("\n"); fflush(stdout);
    }
    m47_event_ms = M47_EVENT_DEFAULT; m47_slip_ms = 150;
}
