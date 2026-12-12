// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_fast.c - the loop's fast part (L1; loop.h: its borders and units). The SAME file is built into the firmware and
 * into the desk's tests (tools/foc_host/loop_fast_test.c holds it to the doubles of tools/foc_host/replay.c).
 *
 * The shadow's pass (every 16th cycle, from ISR1): no state, no integrator; it acts on nothing.
 *   Clarke    three phases: alpha = (2u - v - w) / 3, beta = (v - w) / sqrt 3 (the mean cancels: the currents come with
 *             it). Over clarke2_duty, two: the phase motor.c's ui8_LUT_SECTOR_CASE leaves out at the SVM index
 *             (the lead's angle; its shortest low-side time) is rebuilt from the other two
 *   currents  -5 mA a 15-bit count (25 12-bit counts an amp, the S2 fit's polarity)
 *   Park      at ISR0's angle + the frame + speed x 26.25 us (the sample), on motor.c's sin_table, the index rounded
 *             (0.7 deg at most)
 *   voltage   duty x the bus x LOOP_VPD at the SVM index's angle + a third of a turn, in the frame of the Park
 *             lagged 1.5 cycles: lead + 120 deg - frame - speed x 78.75 us (ISR0's angle cancels)
 *   residual  the voltage - (R + j w L) i - j w psi - 4 / pi x vdt x i / |i| (|i| over 1 A; |i| as
 *             the larger of max and max x 7/8 + min / 2: within 3 %)
 */
#include "loop.h"
#include "loop_motor.h"

static inline int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

// x + j y turned by -theta (q16 turns): sin_table[i] = sin(i / 256 turn), the index rounded
static void turn_back(int32_t x, int32_t y, uint32_t theta_q16, int32_t *d, int32_t *q)
{
    uint32_t idx = ((theta_q16 + 128) >> 8) & 255;
    int32_t s = sin_table[idx], c = sin_table[(idx + 64) & 255];
    if (x > 65535) x = 65535; else if (x < -65535) x = -65535;     // (each product then fits 32 bits)
    if (y > 65535) y = 65535; else if (y < -65535) y = -65535;
    *d = ((x * c) >> 15) + ((y * s) >> 15);
    *q = ((y * c) >> 15) - ((x * s) >> 15);
}

// motor.c's ui8_LUT_SECTOR_CASE (1: U V, 2: U W, 3: V W) as its three stretches; loop_fast_test checks it entry by entry
static uint8_t clarke_case(uint8_t idx)
{
    if (idx >= 43 && idx < 128) return 3;
    if (idx >= 128 && idx < 214) return 1;
    return 2;
}

void loop_fast_shadow(const loop_par_t *p, const loop_fast_in_t *in, loop_fast_out_t *out)
{
    int32_t u = in->iu, v = in->iv, w = in->iw;
    out->clarke = 0;
    if (in->duty > p->clarke2_duty) {
        out->clarke = clarke_case((uint8_t) ((uint16_t) (in->ang_q16 + in->lead_q16) >> 8));
        if (out->clarke == 3) u = -v - w;
        else if (out->clarke == 1) w = -u - v;
        else v = -u - w;
    }
    // alpha, beta in mA: -5 mA a count; 5 / 3 = 6827 / 4096, 5 / sqrt 3 = 11824 / 4096
    int32_t a = -((2 * u - v - w) * 6827 >> 12), b = -((v - w) * 11824 >> 12);
    const int32_t e = in->e_q8;
    uint32_t th = (uint32_t) in->ang_q16 + (uint32_t) p->frame_q16 + (uint32_t) ((e * p->k_ts) >> 16);
    int32_t id, iq;
    turn_back(a, b, th, &id, &iq);
    out->id_ma = id; out->iq_ma = iq;
    // the voltage applied: length duty x bus x vpd (mV = (duty x bus >> 10) x vpd_q24 >> 14), at chi in the Park's frame
    int32_t vm = (int32_t) ((((uint32_t) in->duty * (uint32_t) in->vbus_mv) >> 10) * (uint32_t) p->vpd_q24 >> 14);
    uint32_t chi = (uint32_t) in->lead_q16 + LOOP_IDX_TO_V_Q16 - (uint32_t) p->frame_q16 - (uint32_t) ((e * p->k_lag) >> 16);
    int32_t vd, vq;
    turn_back(vm, 0, (uint32_t) 0 - chi, &vd, &vq);       // vm at +chi: turned back by -chi
    out->vd_mv = vd; out->vq_mv = vq;
    // the motor's own: R i + j w L i + j w psi + the dead time
    int32_t wl = ((e >> 1) * p->k_wl) >> 15;                 // mV a mA x 65536 (signed with the speed)
    int32_t wpsi = ((e >> 2) * p->k_wpsi) >> 14;
    // (k_r under 10,000 x 65 A; wl under 65,536 (600 erps at 250 uH) x 32.8 A: 32 bits)
    int32_t md = ((p->k_r * id) >> 16) - ((wl * (iq >> 1)) >> 15);
    int32_t mq = ((p->k_r * iq) >> 16) + ((wl * (id >> 1)) >> 15) + wpsi;
    int32_t ad = iabs(id), aq = iabs(iq), mx = ad > aq ? ad : aq, mn = ad > aq ? aq : ad;
    int32_t mag = (mx * 7 >> 3) + (mn >> 1);
    if (mag < mx) mag = mx;
    if (mag > 1000) {
        int32_t k = (p->vdt1_mv << 12) / mag;                // mV a mA x 4096 (one divide a pass)
        md += (k * id) >> 12; mq += (k * iq) >> 12;
    }
    out->rd_mv = vd - md; out->rq_mv = vq - mq;
}
