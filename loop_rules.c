// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_rules.c - the loop's rules at 1 kHz (loop.h: its borders and units). The SAME file is built into the firmware
 * and into the desk model (tools/foc_host/drive.c), so the model's runs are the firmware's arithmetic.
 *
 * The rules (3-real-foc.md sections 2-3, as row 6 left them):
 *   governor  the reference is the larger of the follower (the mean of the last six hall readings, up at most up_q8 a ms,
 *             down at once) and the cranks' reading (rate-limited the same way, from their first reading); the factor
 *             (reference + 20 - speed) / 10 in 0..1, and (cap - speed) / 10 in 0..1, the smaller; back up over 50 ms
 *   cap       the loop's usable volts (0.92 x the reach - the dead time's fundamental - R x 10 A) over (flux - L x the
 *             Id budget), never over the bus line's 57 V for an open bridge; from the bus through 5 ms, each ms (the
 *             hub's ruling 2026-12-12: a cap on the bus's ripple would chatter at the fade)
 *   fall      the Iq command falls no faster than 0.8 x speed x flux / L (this motor's constants), never under 0; it rises
 *             at once; the fast pass applies it a cycle at a time (loop_iq_step)
 *   bus term  the bus through 5 ms; 1 A a volt over the pack's reading + 1.5 V, at most 2 A; 0 under 30 erps
 *   stop      nothing asked, the command at 0, under 30 erps for hold_ms: LOOP_SHORT (the timers may stop)
 *   Id        an integrator on the voltage asked over 0.95 of the reach, gain 2 pi 40 Hz / (speed x L), in -budget .. 0,
 *             at the fast rate (loop_id_step; row 6's design 2): the gain and the line are set here each ms. At 1 kHz
 *             it cost B2 / B3 on the desk (2026-12-12): its lag lets Id run deeper. The shadow does not call it
 */
#include "loop.h"
#include "loop_motor.h"

#define Q8(x)   ((int32_t) ((x) * 256))

static inline int32_t sat32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int32_t min32(int32_t a, int32_t b) { return a < b ? a : b; }
static inline int32_t max32(int32_t a, int32_t b) { return a > b ? a : b; }

static int32_t loop_cap(const loop_par_t *p, int32_t vbus_mv);

// the derived fields, each ONE expression for loop_par_init (a motor of the desk's, at run time) and for
// loop_par_nominal_k (this motor, folded by the compiler: the image carries no 64-bit arithmetic; 557', the count of
// 2026-12-12 #1). loop_rules_test holds loop_par_nominal_k equal to loop_par_init on its own base fields
// the fall a fast cycle, mA = 0.8 x 2 pi x erps x psi / L (mA a ms) x fast_q16 / 65536 = (erps_q8 >> 2) x k_fstep >> 14
//   (k_fstep = 0.8 x 2 pi x psi / L x fast_q16 / 256: 9,650 at the nominal motor, 14,460 at L 168 / psi 18)
#define LP_K_FSTEP(fall_x10, psi_uwb, fast_q16, l_uh) \
    ((int32_t) (((int64_t) (fall_x10) * 2 * 31416 * (psi_uwb) * (fast_q16) / 256 / 10 / 10000 + (l_uh) / 2) / (l_uh)))
#define LP_K_VM(vpd_q24)                ((int32_t) (((int64_t) (vpd_q24) * 255 * 97 / 100) >> 8))
#define LP_CAP_DEN(psi_uwb, l_uh, budget_ma)    ((psi_uwb) - (int32_t) ((int64_t) (l_uh) * (budget_ma) / 1000))
// the open bridge's line voltage is sqrt(3) x 2 pi x erps x flux: erps = line / (10.883 x flux)
#define LP_CAP_BUS(bus_line_mv, psi_uwb)    ((int32_t) ((int64_t) (bus_line_mv) * 256 * 1000000 / ((int64_t) 10883 * (psi_uwb))))
// the fast part's: an erps adds 65536 x t of a turn; e_q8 x k >> 16 = e x 256 x t x 65536 / 65536 ... (t in ns)
#define LP_K_TS                         ((int32_t) (((int64_t) LOOP_SAMPLE_NS * 65536 / 256 * 65536 + 500000000) / 1000000000))
#define LP_K_LAG                        ((int32_t) (((int64_t) 78750 * 65536 / 256 * 65536 + 500000000) / 1000000000))   // 1.5 x 52.5 us
// w L, mV a mA = 2 pi x erps x L_uH x 1e-6; x 65536, from e_q8 >> 1: x 2 pi x 65536 x 2 / 256 / 1e6 x 32768
#define LP_K_WL(l_uh)                   ((int32_t) (((int64_t) (l_uh) * 2 * 314159 * 65536 * 2 / 256 * 32768 / 100000 + 500000) / 1000000))
// w psi, mV = 2 pi x erps x psi_uWb / 1000; from e_q8 >> 2: x 2 pi x 4 / 256 / 1000 x 16384
#define LP_K_WPSI(psi_uwb)              ((int32_t) (((int64_t) (psi_uwb) * 2 * 314159 * 4 * 16384 / 256 / 1000 + 50000) / 100000))
#define LP_VDT1(vdt_mv)                 ((vdt_mv) * 40000 / 31416)
#define LP_K_R(r_mohm)                  (((r_mohm) * 65536 + 500) / 1000)

void loop_par_init(loop_par_t *p)
{
    p->k_fstep = LP_K_FSTEP(p->fall_x10, p->psi_uwb, p->fast_q16, p->l_uh);
    p->k_vm = LP_K_VM(p->vpd_q24);
    p->cap_den_uwb = LP_CAP_DEN(p->psi_uwb, p->l_uh, p->budget_ma);
    p->cap_bus_q8 = LP_CAP_BUS(p->bus_line_mv, p->psi_uwb);
    p->k_ts = LP_K_TS;
    p->k_lag = LP_K_LAG;
    p->k_wl = LP_K_WL(p->l_uh);
    p->k_wpsi = LP_K_WPSI(p->psi_uwb);
    p->vdt1_mv = LP_VDT1(p->vdt_mv);
    p->k_r = LP_K_R(p->r_mohm);
}

// loop_motor.h's motor and the rules' numbers, the derived fields with them
#define LN_FALL_X10     8
#define LN_FAST_Q16     6881
#define LN_BUS_LINE_MV  57000
const loop_par_t loop_par_nominal_k = {
    .r_mohm = LOOP_R_MOHM, .l_uh = LOOP_L_UH, .psi_uwb = LOOP_PSI_UWB, .vdt_mv = LOOP_VDT_MV,
    .budget_ma = LOOP_ID_BUDGET_MA, .vpd_q24 = LOOP_VPD_Q24,
    .gov_over_q8 = Q8(20), .gov_width_q8 = Q8(10), .up_q8 = 51, .crank_up_q8 = 51, .back_q12 = 82,
    .stop_q8 = Q8(30), .hold_ms = 50, .line_mv = 1500, .floor_max_ma = 2000, .fall_x10 = LN_FALL_X10,
    .bus_line_mv = LN_BUS_LINE_MV, .fast_q16 = LN_FAST_Q16,
    .k_fstep = LP_K_FSTEP(LN_FALL_X10, LOOP_PSI_UWB, LN_FAST_Q16, LOOP_L_UH), .k_vm = LP_K_VM(LOOP_VPD_Q24),
    .cap_den_uwb = LP_CAP_DEN(LOOP_PSI_UWB, LOOP_L_UH, LOOP_ID_BUDGET_MA), .cap_bus_q8 = LP_CAP_BUS(LN_BUS_LINE_MV, LOOP_PSI_UWB),
    .frame_q16 = LOOP_FRAME_Q16, .k_ts = LP_K_TS, .k_lag = LP_K_LAG, .k_wl = LP_K_WL(LOOP_L_UH), .k_wpsi = LP_K_WPSI(LOOP_PSI_UWB),
    .vdt1_mv = LP_VDT1(LOOP_VDT_MV), .k_r = LP_K_R(LOOP_R_MOHM), .clarke2_duty = LOOP_CLARKE2_DUTY,
};

void loop_par_nominal(loop_par_t *p)
{
    *p = loop_par_nominal_k;
}

void loop_start(loop_t *s, const loop_par_t *p, int32_t e_q8, int32_t vbus_mv)
{
    s->ref_q8 = e_q8; s->crank_q8 = 0; s->crank_on = 0; s->k_q12 = 4096; s->cap_q8 = loop_cap(p, vbus_mv);
    s->iq_set_ma = 0; s->fall_step_ma = 0; s->floor_ma = 0; s->id_ref_ma = 0; s->id_gain_q16 = 0; s->v95_mv = 0; s->id_q8 = 0;
    s->vbf_mv8 = vbus_mv * 8; s->under_ms = 0; s->state = LOOP_RUN;
}

void loop_turn_push(loop_turn_t *t, int32_t erps_q8)
{
    t->sum += erps_q8 - (t->n == 6 ? t->rd[t->i] : 0);
    t->rd[t->i] = erps_q8;
    t->i = (uint8_t) (t->i == 5 ? 0 : t->i + 1);
    if (t->n < 6) t->n++;
}

int32_t loop_turn_mean(const loop_turn_t *t, int32_t fallback_q8)
{
    return t->n ? t->sum / t->n : fallback_q8;
}

// the cap from the bus now, erps_q8
static int32_t loop_cap(const loop_par_t *p, int32_t vbus_mv)
{
    int32_t vm_mv = ((vbus_mv >> 1) * p->k_vm) >> 15;      // the reach at duty 255 x 0.97
    int32_t vlim = vm_mv * 92 / 100 - p->vdt_mv * 4 * 10000 / 31416 - p->r_mohm * 10;          // R x 10 A: mOhm x 10 = mV
    if (vlim <= 0 || p->cap_den_uwb <= 0) return 0;
    int32_t cap = vlim * 40744 / p->cap_den_uwb;            // vlim / (2 pi x den): 256 x 1000 / 2 pi = 40744
    return min32(cap, p->cap_bus_q8);
}

void loop_ms(loop_t *s, const loop_par_t *p, const loop_in_t *in, int32_t turn_q8)
{
    const int32_t e = in->e_q8;
    // the governor's reference
    s->ref_q8 = (turn_q8 < s->ref_q8) ? turn_q8 : min32(turn_q8, s->ref_q8 + p->up_q8);
    if (in->crank_new && !s->crank_on) { s->crank_on = 1; s->crank_q8 = in->crank_q8; }
    else if (s->crank_on) s->crank_q8 = (in->crank_q8 < s->crank_q8) ? in->crank_q8 : min32(in->crank_q8, s->crank_q8 + p->crank_up_q8);
    int32_t ref = max32(s->ref_q8, s->crank_q8);
    // the bus through 5 ms: the bus term, the cap and the weakening's line read it
    s->vbf_mv8 += (in->vbus_mv * 8 - s->vbf_mv8) / 5;
    const int32_t vbf = s->vbf_mv8 / 8;
    // the factor: the fade over the reference, the fade under the cap, back up over 50 ms
    s->cap_q8 = loop_cap(p, vbf);
    int32_t k = sat32((ref + p->gov_over_q8 - e) * 4096 / p->gov_width_q8, 0, 4096);
    k = min32(k, sat32((s->cap_q8 - e) * 4096 / p->gov_width_q8, 0, 4096));
    s->k_q12 = min32(k, s->k_q12 + p->back_q12);
    // the Iq command and its fall rate
    s->iq_set_ma = (max32(in->demand_ma, 0) * s->k_q12) >> 12;     // (demand under 500 A)
    s->fall_step_ma = max32(((e >> 2) * p->k_fstep) >> 14, 1);   // (e under 1,000 erps, k_fstep under 30,000: 32 bits)
    // the bus term
    s->floor_ma = (e < p->stop_q8) ? 0 : sat32((vbf - in->vbus0_mv - p->line_mv), 0, p->floor_max_ma);
    // the weakening's gain and line for the fast cycles of the next ms: d(Id) = 2 pi 40 Hz x Ts / (2 pi erps L) x dv
    //   = 40000 / (erps x L_uH) x dv a ms (mV, mA); a fast cycle's share fast_q16; the speed at least stop_q8
    s->v95_mv = (((vbf >> 1) * p->k_vm) >> 15) * 95 / 100;
    s->id_gain_q16 = ((40000 * p->fast_q16 / p->l_uh) << 8) / max32(e, p->stop_q8);   // (L over 65 uH: 32 bits)
    // the stop
    s->under_ms = (e < p->stop_q8) ? s->under_ms + 1 : 0;
    if (s->state == LOOP_SHORT) {
        if (in->demand_ma > 0) s->state = LOOP_RUN;         // (the caller restarts: loop_start)
    } else if (in->demand_ma > 0) {
        s->state = LOOP_RUN;
    } else if (in->iq_now_ma <= 10 && e < p->stop_q8 && s->under_ms >= p->hold_ms) {
        s->state = LOOP_SHORT;
    } else {
        s->state = (s->under_ms > 0 && in->iq_now_ma <= 10) ? LOOP_HOLD : LOOP_FALL;
    }
}

void loop_id_step(loop_t *s, const loop_par_t *p, int32_t v_ask_mv)
{
    // kept in mA x 256: whole mA a cycle would carry up to 1 mA of the shift's floor each cycle (5 A/s)
    int32_t d = (sat32(v_ask_mv - s->v95_mv, -30000, 30000) * s->id_gain_q16) >> 8;    // (30 V x a gain under 60,000: 32 bits)
    s->id_q8 = sat32(s->id_q8 - d, -p->budget_ma * 256, 0);
    s->id_ref_ma = s->id_q8 / 256;
}

int32_t loop_iq_step(const loop_t *s, int32_t *iq_now_ma)
{
    int32_t now = *iq_now_ma;
    now = (s->iq_set_ma >= now) ? s->iq_set_ma : max32(s->iq_set_ma, now - s->fall_step_ma);
    *iq_now_ma = max32(now, 0);
    return max32(*iq_now_ma, s->floor_ma);
}
