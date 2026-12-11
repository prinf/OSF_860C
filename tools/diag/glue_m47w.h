// SPDX-License-Identifier: GPL-3.0-only
// glue_m47w.h - M47 Part A (the hub, 2026-12-09): the pedal torque as a WAVE through 433's own torque code, into the
// glue's closed loop (glue_m47.h). Included by glue_m47.h when GLUE_M47W is set; `glue_rel_m47w* wave` runs it.
//
// THE FIRMWARE CODE, extracted verbatim at build time (the Makefile's *_extract rules, like frame_extract.inc):
//   ebike_app.c  "// torque sensor" ... ui8_hybrid_torque_parameter   the torque statics (offsets, range, delta)
//   ebike_app.c  expou() ... "#endif // get_pedal_torque"              expo, new_torque_sample, the linearisation,
//                                                                       get_pedal_torque (USE_SPIDER_LOGIC 3, main.h)
//   common.c     map_ui16(), filter()
//   systick.c    the torque ADC's filter (3 x old + 1 x new) / 4, run once a ms as SysTick_Handler does
// THE MODEL [estimates]: the crank angle from the scenario's cadence; the push a rectified sine twice a turn with dead
// spots (zero within +-M47W_DEAD degrees of the dead centres, so under 10 % of the peak within about +-24 degrees),
// scaled to the mean push (Nm over the turn), optionally a random factor per stroke (+-share). Nm -> kg (17 cm crank)
// -> the linear map's norm (kg x 167 / 67) -> the ADC counts above the boot zero by the inverse of torque_lin_delta /
// torque_lin_norm; his settings (the 2026-12-07 dump): offset_set 205, range 280, boot zero 233, range_adj 20 (expo
// neutral). PAS: 20 reference edges a turn (one per 18 degrees, the sample), a forward edge every 4.5 degrees (the stop
// timeout's refresh); after a stop the first reference edge only initialises (no sample), the next quarter sets the
// 7 rpm start reading, the next reference edge the first period (rpm = 3000 / ms) and the first sample; the stop
// timeout from ebike_app.c's map (224 ms at 4 km/h ... 17 ms at 40 km/h) resets the buffer (0x80).
#include "m47w_statics_extract.inc"
#include "m47w_common_extract.inc"
#include "m47w_torque_extract.inc"
static void m47w_adc_ms(uint16_t ui16_adc_torque_raw)
{
#include "m47w_adcf_extract.inc"
}

#define M47W_OFFSET_SET   205u
#define M47W_RANGE        280u
#define M47W_BOOT         233.0
#define M47W_DEAD         20.0
#define M47W_EDGE_DEG     18.0
#define M47W_Q_DEG        4.5
static int m47w_on = 0;
static double m47w_var = 0.0;           // the stroke-to-stroke factor's +- share (0: equal strokes)
static double m47w_pas_phase = 9.0;     // degrees of the first reference edge after the dead centre
static double m47w_theta0 = 45.0;       // the crank angle at t = 0 (degrees from top dead centre)
static double m47w_mean_f;              // the wave shape's mean over a turn (computed)

enum { WC_NONE, WC_STEP, WC_ROOT, WC_HALF, WC_STOPPUSH, WC_STOP, WC_BRAKE, WC_RATCHET, WC_N };
static const char *const m47w_case_name[WC_N] = { "steady", "step x2", "root", "half+pause", "stop pushing", "stop pedalling", "brake", "ratchet" };
#define M47W_EV_MS      8000u
#define M47W_PAUSE_MS   1000u
#define M47W_RAT_RPM    40.0
static int m47w_case = WC_NONE;
static double m47w_rpm;                 // the run's cadence (the case's base)
typedef struct { uint32_t t_ev, t_root_end, t_resume, resets_rev; int on, phase; double th_ev, th_mark; uint32_t t_mark; } m47w_ev_t;
static m47w_ev_t m47w_e;
static double m47w_max_edge;            // the furthest forward edge passed since the last reset (a re-crossing is no new code)
static uint32_t m47w_rev_cnt;

typedef struct {
    double theta, nm_peak, last_edge_deg, ref_next, q_next;
    uint32_t last_fwd_ms, last_ref_ms, edges, stroke;
    double stroke_k;
    uint32_t cad_read;
    uint32_t rng;
} m47w_state_t;
static m47w_state_t m47w;

static double m47w_shape(double th)
{
    double s0 = sin(M47W_DEAD * M_PI / 180.0), s = fabs(sin(th * M_PI / 180.0));
    return (s > s0) ? (s - s0) / (1.0 - s0) : 0.0;
}
static double m47w_unif(void) { m47w.rng = m47w.rng * 1103515245u + 12345u; return ((m47w.rng >> 8) & 0xFFFFu) / 32767.5 - 1.0; }

// Nm at the crank -> the raw 10-bit ADC (the inverse of the firmware's linear map, his offsets)
static uint16_t m47w_raw(double nm)
{
    static const double dl[] = { 0, 9, 25, 45, 69, 137, 213, 224, 225 }, nl[] = { 0, 5, 12, 20, 27, 45, 80, 132, 160 };
    double lin = nm / (9.81 * 0.17) * 167.0 / 67.0, d = 226.0;
    if (lin <= 0.0) d = 0.0;
    else for (int i = 1; i < 9; i++) if (lin <= nl[i]) { d = dl[i - 1] + (lin - nl[i - 1]) * (dl[i] - dl[i - 1]) / (nl[i] - nl[i - 1]); break; }
    return (uint16_t) (M47W_BOOT + d + 0.5);
}

// the boot: 3 s at rest (offset_init from the live ADC, as get_pedal_torque does), once a process
static void m47w_boot(void)
{
    ui16_adc_pedal_torque_offset_set = M47W_OFFSET_SET; ui16_adc_pedal_torque_range = M47W_RANGE;
    ui8_adc_pedal_torque_range_adj = 20; ui16_adc_torque_filtered = 0;
    for (int ms = 0; ms < 3200; ms++) { m47w_adc_ms(m47w_raw(0.0)); if ((ms % 25) == 24) get_pedal_torque(); }
    double sum = 0.0; for (int i = 0; i < 3600; i++) sum += m47w_shape(i / 10.0); m47w_mean_f = sum / 3600.0;
}

// a run's start: the pedals at rest a while (the buffer reset, the filters settled at rest), the crank at theta0
static void m47w_begin(double mean_nm, uint32_t seed)
{
    memset(&m47w, 0, sizeof m47w);
    m47w.theta = m47w_theta0; m47w.nm_peak = mean_nm / m47w_mean_f; m47w.rng = seed; m47w.stroke_k = 1.0;
    m47w.stroke = (uint32_t) floor(m47w_theta0 / 180.0);
    m47w.ref_next = m47w_pas_phase; while (m47w.ref_next <= m47w.theta) m47w.ref_next += M47W_EDGE_DEG;
    m47w.q_next = m47w.ref_next - M47W_EDGE_DEG; while (m47w.q_next <= m47w.theta) m47w.q_next += M47W_Q_DEG;
    memset(&m47w_e, 0, sizeof m47w_e); m47w_max_edge = -1e9; m47w_rev_cnt = 0;
    ui8_pas_new_transition = 0x80; new_torque_sample();
    for (int ms = 0; ms < 500; ms++) { m47w_adc_ms(m47w_raw(0.0)); if ((ms % 25) == 24) get_pedal_torque(); }
}

// THE CASES (Part A's addition, 2026-12-09): steady pedalling at the run's cadence, then at the event (the first dead
// centre after M47W_EV_MS) one of: STEP the push doubled from then on; ROOT one stroke at twice the push; HALF half a
// stroke, the cranks still 1 s (no force), then pedalling again; STOPPUSH spinning on with no force; STOP the cranks
// still, no force; BRAKE the same and the brake lever (ui8_brake_state, and the app's reset each cycle: ebike_app.c
// :729-739); RATCHET 4 x (90 degrees forward with the wave's force, 90 degrees back with none, both at M47W_RAT_RPM),
// then pedalling again. The bike's speed (the chainring's, the plant's) stays the steady one throughout [estimate].

// one ms: the crank, the push, the ADC, the PAS edges and the cadence reading, the main loop's new_torque_sample
static void m47w_ms(m47_in_t *s, uint32_t t)
{
    double rpm = s->cad, k_case = 1.0;
    int brake = 0;
    if (m47w_case != WC_NONE) {
        rpm = m47w_rpm;
        if (!m47w_e.on && t >= M47W_EV_MS && fmod(m47w.theta, 180.0) < m47w_rpm * 6.0 * 0.001 + 1e-9) {
            m47w_e.on = 1; m47w_e.t_ev = t; m47w_e.th_ev = m47w.theta;
        }
        if (m47w_e.on) {
            double d = m47w.theta - m47w_e.th_ev;
            switch (m47w_case) {
            case WC_STEP: k_case = 2.0; break;
            case WC_ROOT: if (d < 180.0) k_case = 2.0; else if (!m47w_e.t_root_end) m47w_e.t_root_end = t; break;
            case WC_HALF:
                if (m47w_e.phase == 0 && d >= 90.0) { m47w_e.phase = 1; m47w_e.t_mark = t; }
                if (m47w_e.phase == 1) { rpm = 0.0; k_case = 0.0; if (t - m47w_e.t_mark >= M47W_PAUSE_MS) { m47w_e.phase = 2; m47w_e.t_resume = t; } }
                break;
            case WC_STOPPUSH: k_case = 0.0; break;
            case WC_STOP: rpm = 0.0; k_case = 0.0; break;
            case WC_BRAKE: rpm = 0.0; k_case = 0.0; brake = 1; break;
            case WC_RATCHET:
                if (m47w_e.phase < 8) {
                    int fwd = !(m47w_e.phase & 1);
                    rpm = fwd ? M47W_RAT_RPM : -M47W_RAT_RPM; k_case = fwd ? 1.0 : 0.0;
                    if (m47w_e.th_mark == 0.0) m47w_e.th_mark = m47w.theta;
                    if (fabs(m47w.theta - m47w_e.th_mark) >= 90.0) { m47w_e.phase++; m47w_e.th_mark = m47w.theta; }
                    if (m47w_e.phase == 8) m47w_e.t_resume = t;
                }
                break;
            }
        }
    }
    s->cad = rpm;
    ui8_brake_state = (uint8_t) brake;
    m47w.theta += rpm * 6.0 * 0.001;                    // rpm -> degrees a ms (negative: back-pedalling)
    uint32_t st = (uint32_t) floor(m47w.theta / 180.0);
    if (st != m47w.stroke) { m47w.stroke = st; m47w.stroke_k = 1.0 + m47w_var * m47w_unif(); }
    double nm = (rpm > 0.0 || s->nm > 0.0) ? m47w.nm_peak * m47w.stroke_k * k_case * m47w_shape(m47w.theta) : 0.0;
    if (s->nm <= 0.0 || rpm < 0.0 || k_case == 0.0) nm = 0.0;   // the scenario's own "no force" (regrip) stays
    s->nm = nm;
    m47w_adc_ms(m47w_raw(nm));
    while (m47w.q_next <= m47w.theta) {                 // a forward edge (every 4.5 degrees)
        if (m47w.q_next <= m47w_max_edge && m47w.edges) { m47w.q_next += M47W_Q_DEG; continue; }   // a code seen again: ignored
        m47w_rev_cnt = 0;
        int ref = fabs(fmod(m47w.q_next - m47w_pas_phase, M47W_EDGE_DEG)) < 1e-6;
        if (ref) {
            if (m47w.edges == 0) { m47w.edges = 1; m47w.last_ref_ms = t; }
            else {
                uint32_t p = t - m47w.last_ref_ms; if (p == 0u) p = 1u;
                m47w.cad_read = (3000u / p > 120u) ? 120u : 3000u / p;
                m47w.last_ref_ms = t; m47w.edges++;
                ui8_pas_new_transition = 1;
            }
        } else if (m47w.edges && m47w.cad_read == 0u) m47w.cad_read = 7u;   // CADENCE_TICKS_STARTUP
        m47w.last_fwd_ms = t + 1u;
        m47w_max_edge = m47w.q_next;
        m47w.q_next += M47W_Q_DEG;
    }
    while (m47w.theta < m47w.q_next - M47W_Q_DEG - 1e-9) {   // a reverse edge: 3 in a row = backward (systick.c:181)
        m47w.q_next -= M47W_Q_DEG;
        if (++m47w_rev_cnt >= 3u) {         // (systick.c sets 0x80 again at every further reverse code; counted once)
            if (m47w_rev_cnt == 3u) m47w_e.resets_rev++;
            m47w.cad_read = 0; m47w.edges = 0; m47w.last_fwd_ms = 0; ui8_pas_new_transition = 0x80;
            m47w_max_edge = -1e9;
        }
    }
    // the stop timeout (systick.c), ebike_app.c's map of the wheel speed
    uint16_t to = map_ui16((uint16_t) (s->kmh * 10.0), 40, 400, CADENCE_SENSOR_CALC_COUNTER_MIN / 19, CADENCE_SENSOR_TICKS_COUNTER_MIN_AT_SPEED / 19);
    if (m47w.last_fwd_ms && (t + 1u - m47w.last_fwd_ms) > to) {
        m47w.cad_read = 0; m47w.edges = 0; m47w.last_fwd_ms = 0; ui8_pas_new_transition = 0x80;
        m47w_max_edge = -1e9;
    }
    if (ui8_pas_new_transition) new_torque_sample();
}
// after the app cycle: the brake's reset of the targets and the ramps (ebike_app.c:729-739), each cycle it is on
static int m47w_post_cycle(void)
{
    if (!ui8_brake_state) return 0;
    ui8_controller_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
    ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
    ui8_controller_adc_battery_current_target = 0; ui8_controller_duty_cycle_target = 0;
    return 1;
}

// the app cycle: get_pedal_torque as ebike_app.c calls it; did the >= 100 branch take this cycle?
static uint32_t m47w_branch_n;
static uint32_t m47w_cycle(uint32_t *cad)
{
    get_pedal_torque();
    if (ui8_TSamplesNum == 20 && ui16_adc_pedal_torque_filtered_noExpo != ui16_TSum / 20u) m47w_branch_n++;
    *cad = m47w.cad_read;
#ifdef GLUE_IMAGE1
    ui8_pedal_cadence_RPM = (uint8_t) m47w.cad_read;
    ui32_last_cadence_ms = m47w.last_fwd_ms ? 100000u + m47w.last_fwd_ms - 1u : 0u;
    if (i1_effort) return ui16_adc_pedal_torque_delta = power_effort();
#endif
    return ui16_adc_pedal_torque_delta;
}

// ---- the observation, a ms at a time, per build (after the plant's step in m47_run)
typedef struct {
    int32_t turn[M47_MS];
    uint16_t lev[M47_MS], dem[M47_MS], tgt[M47_MS], delta[M47_MS];
    uint32_t down[M47_MS], ff[M47_MS], br[M47_MS];
    uint8_t forced[M47_MS], coupled[M47_MS], half[M47_MS];
} m47w_obs_t;
static m47w_obs_t m47w_o[B_N];
static void m47w_obs(int b, uint32_t t, uint32_t tgt, int coupled)
{
    m47w_obs_t *w = &m47w_o[b];
    w->turn[t] = (int32_t) floor((m47w.theta - m47w_theta0) / 360.0);
    w->half[t] = (uint8_t) (((int32_t) floor((m47w.theta - m47w_theta0) / 180.0)) & 1);
    w->lev[t] = tq_lim.level_used; w->forced[t] = (tq_lim.flags & TQ_LIM_F_IN_FORCE) ? 1u : 0u;
    w->dem[t] = tq_ped_dem; w->tgt[t] = (uint16_t) tgt; w->delta[t] = (uint16_t) ui16_adc_pedal_torque_delta;
    w->down[t] = tq_lim.down; w->ff[t] = tq_lim.ff_passes; w->br[t] = m47w_branch_n; w->coupled[t] = (uint8_t) coupled;
}

// one line per crank turn: W|build|sc|cad|level|Nm|var|plant|phase|turn|t0|t1|dem lo hi|ceiling lo hi (in force)|
// q lo hi mean|down|ff|branch|target lo hi|delta lo hi|coupled ms|t_first|t_half|q mean of the two strokes|q over 20 ms lo hi
static void m47w_turns(const char *bn, int b, int sc, double cad, uint32_t lv, double nm, const m47_plant_t *pl, uint32_t ph)
{
    const m47w_obs_t *w = &m47w_o[b]; const m47_trace_t *o = &m47_tr[b];
    uint32_t n = o->n, t0 = 0;
    while (t0 < n) {
        uint32_t t1 = t0; while (t1 < n && w->turn[t1] == w->turn[t0]) t1++;
        if (t1 < n || w->turn[t0] >= 0) {
            int dl = 99999, dh = -1, ll = 99999, lh = -1, ql = 99999, qh = -99999, tl = 99999, th = -1, xl = 99999, xh = -1;
            double qs = 0, hs[2] = { 0, 0 }, sl = 1e9, sh = -1e9; uint32_t cp = 0, hn[2] = { 0, 0 };
            for (uint32_t t = t0; t < t1; t++) {
#define M47W_LH(v, lo, hi) do { if ((v) < (lo)) (lo) = (v); if ((v) > (hi)) (hi) = (v); } while (0)
                M47W_LH(w->dem[t], dl, dh);
                if (w->forced[t]) M47W_LH(w->lev[t], ll, lh);
                M47W_LH(o->q[t], ql, qh); qs += o->q[t];
                M47W_LH(w->tgt[t], tl, th);
                M47W_LH(w->delta[t], xl, xh);
                cp += w->coupled[t]; hs[w->half[t]] += o->q[t]; hn[w->half[t]]++;
                if (t >= 19u) { double m = 0; for (uint32_t u = t - 19u; u <= t; u++) m += o->q[u]; m /= 20.0; if (m < sl) sl = m; if (m > sh) sh = m; }
            }
            uint32_t a = t0 ? t0 - 1u : 0u, e = t1 - 1u;
            printf("W|%s|%d|%.0f|%u|%.0f|%.2f|%s|%u|%d|%u|%u|%d|%d|%d|%d|%d|%d|%.1f|%u|%u|%u|%d|%d|%d|%d|%u|%d|%d|%.1f|%.1f|%.1f|%.1f\n",
                   bn, sc, cad, lv, nm, m47w_var, pl->name, ph, w->turn[t0], t0, t1, dl, dh, ll, lh, ql, qh, qs / (t1 - t0),
                   w->down[e] - (t0 ? w->down[a] : 0u), (uint32_t) (w->ff[e] - (t0 ? w->ff[a] : 0u)), w->br[e] - (t0 ? w->br[a] : 0u),
                   tl, th, xl, xh, cp, o->t_first, o->t_half,
                   hn[0] ? hs[0] / hn[0] : 0.0, hn[1] ? hs[1] / hn[1] : 0.0, sl, sh);
        }
        t0 = t1;
    }
}

static void m47_run(m47_trace_t *o, int b, int sc, uint32_t level_v, double nm, const m47_plant_t *pl, uint32_t phase, uint32_t lag);
static void m47w_wave(double var_only)
{
#if TQ_LIM_EXCESS
    static char bn[16]; snprintf(bn, sizeof bn, "c3m%u", (unsigned) TQ_LIM_EXCESS_MARGIN);
#else
    const char *bn = "433";
#endif
    m47w_on = 1; m47w_boot();
    static const int scs[3] = { SC_STEADY, SC_START, SC_REPUSH12 };
    static const double cads[2] = { 60.0, 90.0 }, kmhs[2] = { 12.0, 20.0 }, vars[2] = { 0.0, 0.15 };   // `wave` both, `wave 0` equal strokes
    static const uint32_t phs[2] = { 0u, 2u };
    static const uint32_t lvs[3] = { 10u, 35u, 50u };
    static const double nms[3] = { 10.0, 20.0, 40.0 };
    for (int k = 0; k < 3; k++) for (int ci = 0; ci < 2; ci++) for (int vi = 0; vi < 2; vi++) {
        if (scs[k] == SC_START && ci) continue;          // the start's cadence is its own (0 -> 60 rpm in 4 s)
        if (vi && scs[k] != SC_STEADY) continue;         // the stroke-to-stroke case: steady only
        if (var_only > 0.0 && vi == 0) continue;         // `wave VAR`: the stroke-to-stroke case at that share only
        if (var_only == 0.0 && vi) continue;
        if (var_only > 0.0) { m47w_var = var_only; } else m47w_var = vars[vi];
        m47_cad_rp = cads[ci]; m47_kmh_steady = kmhs[ci];
        for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++) for (unsigned p = 0; p < M47_NPLANT; p++) for (int pi = 0; pi < 2; pi++)
            for (int b = B373; b < B_N; b++) {
                m47w_branch_n = 0;
                m47_run(&m47_tr[b], b, scs[k], lvs[li], nms[ni], &m47_plants[p], phs[pi], 1u);
                m47w_turns((b == B373) ? "373" : bn, b, scs[k], (scs[k] == SC_START) ? 60.0 : cads[ci], lvs[li], nms[ni], &m47_plants[p], phs[pi]);
            }
    }
}

// ---- the cases: one line per run and build (C|...), key = value; plus a 25 ms trace (T|...) for plant H17, phase 0,
// 20 Nm. Times in ms from the event (the dead centre where the case begins). q100 / q25: the current averaged over the
// last 100 / 25 ms (the model's own current cycle is about 30 ms).
static double m47w_qavg(const m47_trace_t *o, uint32_t t, uint32_t w)
{
    double s = 0; uint32_t n = 0;
    for (uint32_t u = (t >= w - 1u) ? t - (w - 1u) : 0u; u <= t; u++) { s += o->q[u]; n++; }
    return s / n;
}
static double m47w_mean16(const uint16_t *a, uint32_t t0, uint32_t t1) { double s = 0; for (uint32_t t = t0; t < t1; t++) s += a[t]; return s / (t1 - t0); }
static double m47w_meanq(const m47_trace_t *o, uint32_t t0, uint32_t t1) { double s = 0; for (uint32_t t = t0; t < t1; t++) s += o->q[t]; return s / (t1 - t0); }
static void m47w_case_line(const char *bn, int b, uint32_t lv, double nm, const m47_plant_t *pl, uint32_t ph)
{
    const m47w_obs_t *w = &m47w_o[b]; const m47_trace_t *o = &m47_tr[b]; const m47w_ev_t *e = &m47w_e;
    uint32_t n = o->n, te = e->t_ev;
    if (!e->on || te < 2000u) { printf("C|%s|%s|%.0f|%u|%.0f|%s|%u|no-event\n", m47w_case_name[m47w_case], bn, m47w_rpm, lv, nm, pl->name, ph); return; }
    double pq = m47w_meanq(o, te - 2000u, te), pd = m47w_mean16(w->dem, te - 2000u, te), pt = m47w_mean16(w->tgt, te - 2000u, te);
    double dt24 = 24.0 / (m47w_rpm * 6.0 * 0.001);  // ms of +-24 degrees (the dead spot to 10 %)
    printf("C|%s|%s|%.0f|%u|%.0f|%s|%u|pre_q=%.1f|pre_dem=%.1f|pre_tgt=%.1f", m47w_case_name[m47w_case], bn, m47w_rpm, lv, nm, pl->name, ph, pq, pd, pt);
    int32_t t_dem10 = -1, t_tgt0 = -1, t_q10 = -1, t_d90 = -1, t_q90 = -1;
    switch (m47w_case) {
    case WC_STEP: {
        double fd = m47w_mean16(w->dem, te + 6000u, te + 8000u), fq = m47w_meanq(o, te + 6000u, te + 8000u);
        for (uint32_t t = te; t < n; t++) {
            if (t_d90 < 0 && w->dem[t] >= pd + 0.9 * (fd - pd)) t_d90 = (int32_t) (t - te);
            if (t_q90 < 0 && m47w_qavg(o, t, 100u) >= pq + 0.9 * (fq - pq)) t_q90 = (int32_t) (t - te);
        }
        printf("|fin_dem=%.1f|fin_q=%.1f|t_dem90=%d|t_q90=%d", fd, fq, t_d90, t_q90);
        break; }
    case WC_ROOT: {
        uint32_t tr = e->t_root_end; double dpk = 0, qpk = 0; uint32_t tdp = 0, tqp = 0;
        for (uint32_t t = te; t < te + 5000u && t < n; t++) {
            if (w->dem[t] > dpk) { dpk = w->dem[t]; tdp = t; }
            double q1 = m47w_qavg(o, t, 100u); if (q1 > qpk) { qpk = q1; tqp = t; }
        }
        int32_t t_d50 = -1, t_q50 = -1, ov_d = -1, ov_q = -1;
        for (uint32_t t = te; t < n; t++) {
            if (t_d50 < 0 && w->dem[t] >= pd + 0.5 * (dpk - pd)) t_d50 = (int32_t) (t - te);
            if (t_q50 < 0 && m47w_qavg(o, t, 100u) >= pq + 0.5 * (qpk - pq)) t_q50 = (int32_t) (t - te);
        }
        for (uint32_t t = tr; t < n; t++) if (w->dem[t] > pd * 1.1 + 2.0) ov_d = (int32_t) (t - tr);
        {   // the current's overhang: from the root's end until q100 is back under pre + a quarter of the rise for a half turn
            uint32_t half = (uint32_t) (30000.0 / m47w_rpm), run = 0; double line = pq + 0.25 * (qpk - pq);
            for (uint32_t t = (tqp > tr) ? tqp : tr; t < n; t++) {
                if (m47w_qavg(o, t, 100u) <= line) { if (++run >= half) { ov_q = (int32_t) (t + 1u - half - tr); break; } } else run = 0;
            }
        }
        double dds = 1e9; for (uint32_t t = tr - (uint32_t) dt24; t < tr + (uint32_t) dt24 && t < n; t++) if (w->dem[t] < dds) dds = w->dem[t];
        printf("|root_ms=%u|dem_peak=%.0f|t_dem_peak=%d|q100_peak=%.1f|t_q_peak=%d|t_dem50=%d|t_q50=%d|over_dem=%d|over_q=%d|dem_deadspot_after=%.0f",
               tr - te, dpk, (int32_t) (tdp - te), qpk, (int32_t) (tqp - te), t_d50, t_q50, ov_d, ov_q, dds);
        break; }
    case WC_HALF: {
        uint32_t tm = e->t_mark, tr = e->t_resume;
        double dp = m47w_mean16(w->dem, tm, tr), dmin = 1e9, dmax = 0; int32_t t_q50 = -1, t_d0 = -1;
        for (uint32_t t = tm; t < tr; t++) if (t_d0 < 0 && w->dem[t] == 0u) t_d0 = (int32_t) (t - tm);
        uint32_t turn = (uint32_t) (60000.0 / m47w_rpm);
        for (uint32_t t = tr; t < tr + turn && t < n; t++) { if (w->dem[t] < dmin) dmin = w->dem[t]; if (w->dem[t] > dmax) dmax = w->dem[t]; }
        for (uint32_t t = tr; t < n; t++) if (t_q50 < 0 && m47w_qavg(o, t, 100u) >= 0.5 * pq) t_q50 = (int32_t) (t - tr);
        printf("|pause_dem_mean=%.0f|pause_dem_to0=%d|q100_at_pause_end=%.1f|first_turn_dem=%.0f-%.0f|t_q50_after_resume=%d", dp, t_d0, m47w_qavg(o, tr - 1u, 100u), dmin, dmax, t_q50);
        break; }
    case WC_STOPPUSH: case WC_STOP: case WC_BRAKE: {
        for (uint32_t t = te; t < n; t++) {
            if (t_dem10 < 0 && w->dem[t] < 0.1 * pd) t_dem10 = (int32_t) (t - te);
            if (t_tgt0 < 0 && w->tgt[t] == 0u) t_tgt0 = (int32_t) (t - te);
        }
        {   // q (25 ms) under 10 % of its level (at least 8 counts: the release floor leaves 0-5) and staying there 500 ms
            double line = (0.1 * pq > 8.0) ? 0.1 * pq : 8.0; uint32_t run = 0;
            for (uint32_t t = te; t < n; t++) { if (m47w_qavg(o, t, 25u) < line) { if (++run >= 500u) { t_q10 = (int32_t) (t + 1u - 500u - te); break; } } else run = 0; }
        }
        printf("|t_dem10=%d|t_tgt0=%d|t_q10=%d|dt24=%.0f", t_dem10, t_tgt0, t_q10, dt24);
        break; }
    case WC_RATCHET: {
        double dmax = 0, qmax = 0; int32_t t_q50 = -1;
        for (uint32_t t = te; t < e->t_resume; t++) { if (w->dem[t] > dmax) dmax = w->dem[t]; double q1 = m47w_qavg(o, t, 100u); if (q1 > qmax) qmax = q1; }
        double qr = m47w_meanq(o, te, e->t_resume);
        for (uint32_t t = e->t_resume; t < n; t++) if (t_q50 < 0 && m47w_qavg(o, t, 100u) >= 0.5 * pq) t_q50 = (int32_t) (t - e->t_resume);
        printf("|ratchet_ms=%u|resets=%u|dem_max=%.0f|q_mean=%.1f|q100_max=%.1f|t_q50_after=%d", e->t_resume - te, e->resets_rev, dmax, qr, qmax, t_q50);
        break; }
    }
    uint32_t brn = 0; (void) brn;
    printf("\n");
}
static uint32_t m47w_br_ev;
static void m47w_trace(const char *bn, int b, uint32_t lv, double nm)
{
    const m47w_obs_t *w = &m47w_o[b]; const m47_trace_t *o = &m47_tr[b];
    if (!m47w_e.on) return;
    uint32_t te = m47w_e.t_ev;
    for (uint32_t t = te - 500u; t < te + 5000u && t < o->n; t += 25u)
        printf("T|%s|%s|%.0f|%u|%.0f|%d|%u|%u|%.0f|%u\n", m47w_case_name[m47w_case], bn, m47w_rpm, lv, nm, (int32_t) (t - te), w->dem[t], w->tgt[t], m47w_qavg(o, t, 25u), w->delta[t]);
}
static unsigned m47w_tr_p = 1u; static int m47w_tr_pi = 0, m47w_tr_ni = 1;   // the trace's plant (H17), phase (0), Nm (20)
static void m47w_cases(void)
{
    const char *tr = getenv("M47W_TRACE");      // "PLANT PHASE_INDEX NM_INDEX" to trace another run
    if (tr) sscanf(tr, "%u %d %d", &m47w_tr_p, &m47w_tr_pi, &m47w_tr_ni);
#if TQ_LIM_EXCESS
    static char bn[16]; snprintf(bn, sizeof bn, "c3m%u", (unsigned) TQ_LIM_EXCESS_MARGIN);
#else
    const char *bn = "433";
#endif
    m47w_on = 1; m47w_boot(); m47w_var = 0.0;
    static const double cads[4] = { 30.0, 40.0, 60.0, 90.0 }, kmhs[4] = { 6.0, 8.0, 12.0, 20.0 };
    static const uint32_t lvs[3] = { 10u, 35u, 50u }, phs[2] = { 0u, 2u };
    static const double nms[3] = { 10.0, 20.0, 40.0 };
    for (int c = WC_STEP; c < WC_N; c++) for (int ci = 0; ci < 4; ci++) {
        m47w_case = c; m47w_rpm = cads[ci]; m47_cad_rp = cads[ci]; m47_kmh_steady = kmhs[ci];
        for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++) for (unsigned p = 0; p < M47_NPLANT; p++) for (int pi = 0; pi < 2; pi++)
            for (int b = B373; b < B_N; b++) {
                m47w_branch_n = 0;
                m47_run(&m47_tr[b], b, SC_STEADY, lvs[li], nms[ni], &m47_plants[p], phs[pi], 1u);
                const char *name = (b == B373) ? "373" : bn;
                m47w_case_line(name, b, lvs[li], nms[ni], &m47_plants[p], phs[pi]);
                printf("B|%s|%s|%.0f|%u|%.0f|%s|%u|%u\n", m47w_case_name[c], name, cads[ci], lvs[li], nms[ni], m47_plants[p].name, phs[pi], m47w_branch_n);
                if (p == m47w_tr_p && pi == m47w_tr_pi && ni == m47w_tr_ni) m47w_trace(name, b, lvs[li], nms[ni]);
            }
    }
    m47w_case = WC_NONE;
}
