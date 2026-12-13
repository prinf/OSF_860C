// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_act.c - the acting current loop's pass (loop_act.h: the conventions, the borders). ONE file for the firmware (ISR0,
 * in RAM) and the desk (tools/foc_host, LOOP_HOST: the CORDIC is a model there).
 *
 * The pass, in order:
 *   1. the switch (hysteresis on the latch's duty), Clarke (loop_fast.c's, to the bit), the sum check's reading
 *   2. Park at the sample's angle (loop_fast.c's turn_back, to the bit)
 *   3. the feed-forward: w psi once the speed is valid; at its first pass the q integrator takes it back (x_q -= w psi), so the
 *      sum is bumpless (10c M4b)
 *   4. two PI with anti-windup (an integrator moves while the length was not limited, or toward 0), each within +-xlim
 *   5. the decoupling: vd = PI_d - w L iq, vq = PI_q + w L id + w psi (v = R i + j w L i + j w psi)
 *   6. the CORDIC's vectoring (x = 0 nudged to 1); the length under LOOP_ACT_LEN_MIN gives 0; over vmax it is limited and
 *      the next pass holds the integrators
 *   7. the hand-over: duty q8.8 = length x k_duty, at most 0xFF7F (ISR0 rounds (d + 0x80) >> 8: never 256); lead = the
 *      angle + dth + speed x k_lag
 *
 * The numbers the 1 kHz part writes and the pass reads (10c M6d), each one aligned word: kp, ki, xlim, the two references,
 * vmax, k_duty, dth, k_lag, k_ts, frame, k_wl, k_wpsi, the switch's two bytes. A pass that reads some of one ms and some
 * of the next sees two neighbours of a slow number (the bus through 5 ms, the reference stepped at most once a ms).
 */
#include "loop_act.h"
#include "loop_motor.h"           // LOOP_IDX_TO_V_Q16 (the set's frame - a third of a turn)

static inline int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

// x + j y turned by -theta (q16 turns): loop_fast.c's, the same arithmetic
static void turn_back(int32_t x, int32_t y, uint32_t theta_q16, int32_t *d, int32_t *q)
{
    uint32_t idx = ((theta_q16 + 128) >> 8) & 255;
    int32_t s = sin_table[idx], c = sin_table[(idx + 64) & 255];
    if (x > 65535) x = 65535; else if (x < -65535) x = -65535;
    if (y > 65535) y = 65535; else if (y < -65535) y = -65535;
    *d = ((x * c) >> 15) + ((y * s) >> 15);
    *q = ((y * c) >> 15) - ((x * s) >> 15);
}

// motor.c's ui8_LUT_SECTOR_CASE (1: U V, 2: U W, 3: V W): loop_fast.c's stretches
static uint8_t clarke_case(uint8_t idx)
{
    if (idx >= 43 && idx < 128) return 3;
    if (idx >= 128 && idx < 214) return 1;
    return 2;
}

void loop_act_set_init(loop_act_set_t *k, const loop_par_t *p)
{
    *k = (loop_act_set_t) { 0 };
    k->kp_q12 = LOOP_ACT_KP_Q12; k->ki_q12 = LOOP_ACT_KI_Q12; k->xlim_q12 = LOOP_ACT_XLIM_MV << 12;
    k->k_lag = p->k_lag; k->k_ts = p->k_ts; k->k_wl = p->k_wl; k->k_wpsi = p->k_wpsi;
    k->clarke2_on = 180u; k->clarke2_off = 176u;
    k->frame_q16 = (uint32_t) p->frame_q16; k->dth_q16 = k->frame_q16 - LOOP_IDX_TO_V_Q16;
}

void loop_act_set_ms(loop_act_set_t *k, uint32_t frame_q16, int32_t id_ma, int32_t iq_ma, uint8_t cap_erps,
                     uint8_t at_rest_step, int32_t e_q8, int32_t vbus_mv)
{
    if (vbus_mv < 1000) vbus_mv = 1000;                 // (no pack reading yet: the duty factor stays finite)
    int32_t kd = (LOOP_ACT_KDUTY_C + vbus_mv / 2) / vbus_mv;
    uint32_t steps = at_rest_step ? 32u : 255u;
    uint32_t vmax = (steps * 256u * 4096u) / (uint32_t) kd;
    int32_t kc = (int32_t) cap_erps * 256 - e_q8;       // the stand's cap: 1 at cap - 10 erps, 0 at the cap
    kc = (kc < 0) ? 0 : (kc > LOOP_ACT_FADE_Q8) ? LOOP_ACT_FADE_Q8 : kc;
    // each field one aligned word, one store (10c M6d); the pass may read a mixed set: each moves slowly
    k->k_duty_q12 = kd;
    k->vmax_cnt = vmax;
    k->frame_q16 = frame_q16;
    k->dth_q16 = frame_q16 - LOOP_IDX_TO_V_Q16;
    k->iq_ref_ma = (iq_ma * kc) / LOOP_ACT_FADE_Q8;      // |Iq| <= 10,000 mA (the build check), kc <= 2,560: 32 bits
    // (three divides with the two above: SysTick's, once a ms)
    k->id_ref_ma = id_ma;
}

void loop_act_start(loop_act_state_t *s)
{
    s->xd = 0; s->xq = 0; s->wpsi_mv = 0; s->hold = 0; s->clarke2 = 0; s->ff_on = 0; s->spare = 0;
}

void loop_act_pass(loop_act_state_t *s, const loop_act_set_t *k, const loop_act_in_t *in, loop_act_out_t *out)
{
    int32_t u = in->iu, v = in->iv, w = in->iw;
    // 1. the switch, Clarke, the sum
    if (s->clarke2) { if (in->duty < k->clarke2_off) s->clarke2 = 0; }
    else if (in->duty > k->clarke2_on) s->clarke2 = 1;
    out->clarke = 0;
    out->big_cnt = iabs(u) > iabs(v) ? iabs(u) : iabs(v);
    if (iabs(w) > out->big_cnt) out->big_cnt = iabs(w);
    if (s->clarke2) {
        out->sum_cnt = -1;
        out->clarke = clarke_case((uint8_t) ((uint16_t) (in->ang_q16 + in->lead_q16) >> 8));
        if (out->clarke == 3) u = -v - w;
        else if (out->clarke == 1) w = -u - v;
        else v = -u - w;
    } else {
        out->sum_cnt = iabs(u + v + w);
    }
    int32_t a = -((2 * u - v - w) * 6827 >> 12), b = -((v - w) * 11824 >> 12);
    // 2. Park
    const int32_t e = in->e_q8;
    uint32_t th = (uint32_t) in->ang_q16 + k->frame_q16 + (uint32_t) ((e * k->k_ts) >> 16);
    int32_t id, iq;
    turn_back(a, b, th, &id, &iq);
    out->id_ma = id; out->iq_ma = iq;
    // 3. the feed-forward, bumpless at its start
    int32_t wl = ((e >> 1) * k->k_wl) >> 15;
    int32_t wpsi = 0;
    int32_t xd = s->xd, xq = s->xq;
    if (in->e_valid) {
        wpsi = ((e >> 2) * k->k_wpsi) >> 14;
        if (!s->ff_on) { s->ff_on = 1; xq -= wpsi << 12; }
    }
    s->wpsi_mv = wpsi;
    // 4. the PI
    int32_t ed = k->id_ref_ma - id, eq = k->iq_ref_ma - iq;
    if (!s->hold || ((ed ^ xd) < 0)) xd += k->ki_q12 * ed;
    if (!s->hold || ((eq ^ xq) < 0)) xq += k->ki_q12 * eq;
    if (xd > k->xlim_q12) xd = k->xlim_q12; else if (xd < -k->xlim_q12) xd = -k->xlim_q12;
    if (xq > k->xlim_q12) xq = k->xlim_q12; else if (xq < -k->xlim_q12) xq = -k->xlim_q12;
    s->xd = xd; s->xq = xq;
    // 5. the decoupling
    int32_t vd = ((k->kp_q12 * ed + xd) >> 12) - ((wl * (iq >> 1)) >> 15);
    int32_t vq = ((k->kp_q12 * eq + xq) >> 12) + ((wl * (id >> 1)) >> 15) + wpsi;
    out->vd_mv = vd; out->vq_mv = vq;
    // 6. the CORDIC
    uint32_t len, ang;
    out->vec_err = (uint8_t) loop_act_vec(vd ? vd : 1, vq, &len, &ang);
    if (out->vec_err) return;           // the caller keeps ISR0's last duty and lead
    if (len < LOOP_ACT_LEN_MIN) { len = 0u; s->hold = 0; }
    else if (len > k->vmax_cnt) { len = k->vmax_cnt; s->hold = 1; }
    else s->hold = 0;
    out->len_cnt = len;
    // 7. the hand-over
    uint32_t d = (len * (uint32_t) k->k_duty_q12) >> 12;
    out->duty_q8_8 = (uint16_t) (d > 0xFF7Fu ? 0xFF7Fu : d);
    out->lead_q16 = (uint16_t) (ang + k->dth_q16 + (uint32_t) ((e * k->k_lag) >> 16));
}

#ifndef LOOP_HOST
#include <xmc_math.h>             // (as z_cordic_st.c)
#define LOOP_ACT_CON    0x62u           // circular vectoring, X unsigned, MPS 2 (rm.txt Table 7-4; the self-test's CST_CON)
#define LOOP_ACT_TURNS  64u             // the wait's bound (the self-test's: the chip answered in 2)
uint32_t loop_act_vec(int32_t x, int32_t y, uint32_t *len, uint32_t *ang_q16)
{
    MATH->CON = LOOP_ACT_CON;
    MATH->CORDZ = 0u;
    MATH->CORDY = (uint32_t) (y << 8);
    MATH->CORDX = (uint32_t) (x << 8);              // starts the calculation
    uint32_t n = 0u;
    while ((MATH->STATC & MATH_STATC_BSY_Msk) && (n < LOOP_ACT_TURNS)) n++;
    if (MATH->STATC & MATH_STATC_BSY_Msk) return 1u; // (a read while busy would wait on the unit)
    *len = MATH->CORRX >> 8;
    *ang_q16 = MATH->CORRZ >> 16;
    return 0u;
}
#endif
