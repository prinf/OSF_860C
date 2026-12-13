// SPDX-License-Identifier: GPL-3.0-only
// loop_guard.c - the voltage check and the two stages (loop_guard.h: the rules)
#include "loop_guard.h"

static inline int32_t iabs(int32_t v) { return v < 0 ? -v : v; }
static inline int32_t mag_est(int32_t a, int32_t b)    // |(a, b)| within 3 %: loop_fast.c's estimate
{
    int32_t x = iabs(a), y = iabs(b), mx = x > y ? x : y, mn = x > y ? y : x;
    int32_t m = (mx * 7 >> 3) + (mn >> 1);
    return m < mx ? mx : m;
}

void vcheck_start(vcheck_t *v) { *v = (vcheck_t) { 0 }; }

uint8_t vcheck_ms(vcheck_t *v, const loop_par_t *p, int32_t e_q8, const loop_act_out_t *o, uint8_t hold)
{
    if (v->fired) return 1;
    if (e_q8 < VCHECK_MIN_Q8 || hold) { v->over_ms = 0; return 0; }
    const int32_t id = o->id_ma, iq = o->iq_ma;
    // the motor's own (loop_fast.c's terms: k_r under 10,000 x 65 A; wl under 65,536 x 32.8 A: 32 bits)
    int32_t wl = ((e_q8 >> 1) * p->k_wl) >> 15;
    int32_t wpsi = ((e_q8 >> 2) * p->k_wpsi) >> 14;
    int32_t md = ((p->k_r * id) >> 16) - ((wl * (iq >> 1)) >> 15);
    int32_t mq = ((p->k_r * iq) >> 16) + ((wl * (id >> 1)) >> 15) + wpsi;
    int32_t mag = mag_est(id, iq);
    if (mag > 1000) {
        int32_t k = (p->vdt1_mv << 12) / mag;          // (one divide a ms)
        md += (k * id) >> 12; mq += (k * iq) >> 12;
    }
    int32_t r = mag_est(o->vd_mv - md, o->vq_mv - mq), lim = wpsi * 2 / 5;
    v->res_mv = r; v->lim_mv = lim;
    if (r > v->res_max_mv) v->res_max_mv = r;
    if (r > lim) { if (++v->over_ms >= VCHECK_MS) v->fired = 1; }
    else v->over_ms = 0;
    return v->fired;
}

void stage_start(stage_t *s, int32_t e_q8)
{
    s->on = 1; s->off = 0; s->bad_ms = 0; s->e_low_q8 = e_q8; s->ms = 0;
}

uint8_t stage_ms(stage_t *s, int32_t i_max_ma, int32_t e_q8, uint8_t at_rest)
{
    if (!s->on || s->off) return s->off;
    if (s->ms < 0xFFFFu) s->ms++;
    int bad = i_max_ma > STAGE2_MA || e_q8 > s->e_low_q8 + STAGE2_RISE_Q8;
    s->bad_ms = bad ? (uint16_t) (s->bad_ms + 1) : 0;
    if (e_q8 < s->e_low_q8) s->e_low_q8 = e_q8;
    if (s->bad_ms >= STAGE2_MS || at_rest) s->off = 1;
    return s->off;
}
