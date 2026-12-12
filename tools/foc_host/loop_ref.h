// SPDX-License-Identifier: GPL-3.0-only
// loop_ref.h - the loop's 1 kHz rules (loop_rules.c) written again in doubles from their text (3-real-foc.md sections
// 2-3; ebike-docs research/row6-desk-drive-2026-12-12.md section 6): the reference the integers are held to, by
// loop_rules_test.c (open inputs) and by drive.c with DRIVE_REF=1 (the closed loop: the same inputs each ms).
// The reference reads the integers' rounded parameters (L, R, flux, the rise and the return a ms): their rounding is
// the parameters', not the port's.
#ifndef LOOP_REF_H_
#define LOOP_REF_H_
#include <math.h>
#include "loop.h"

#define PWM_EVERY_S (1e-3 * 6881 / 65536)   // a fast cycle (9.52 kHz)

static int g_control;           // 1: the reference's fade reads 10-30 (loop_rules_test's control)
static double g_up, g_back;     // the rise a ms and the factor's return a ms, as the integers' parameters hold them

static double satd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

typedef struct { double ref, crank, k, cap, iq_set, fall_step, floor, vbf, id_gain, v95, id; int under, state, crank_on; } ref_t;

// the reference: the rules as the page states them, in volts, amps, erps, seconds; Ts = 1 ms
static void ref_ms(ref_t *s, double R, double L, double psi, double budget, int hold_ms, double demand, double e, double crank,
                   int crank_new, double vbus, double vbus0, double iq_now, double turn)
{
    s->ref = turn < s->ref ? turn : fmin(turn, s->ref + g_up);
    if (crank_new && !s->crank_on) { s->crank_on = 1; s->crank = crank; }
    else if (s->crank_on) s->crank = crank < s->crank ? crank : fmin(crank, s->crank + g_up);
    double ref = fmax(s->ref, s->crank);
    s->vbf += (vbus - s->vbf) * 0.2;
    double vm = s->vbf * 0.0021477 * 255 * 0.97;                    // the reach from the bus through 5 ms
    double vlim = 0.92 * vm - 4.0 / M_PI * 1.76 - R * 10.0;
    double c = vlim / (psi - L * budget) / (2 * M_PI), cb = 57.0 / (sqrt(3.0) * 2 * M_PI * psi);
    s->cap = vlim > 0 ? fmin(c, cb) : 0;
    double k = satd((ref + (g_control ? 30 : 20) - e) / 10, 0, 1);
    k = fmin(k, satd((s->cap - e) / 10, 0, 1));
    s->k = fmin(k, s->k + g_back);
    s->iq_set = fmax(demand, 0) * s->k;
    double fall = 0.8 * 2 * M_PI * e * psi / L;                     // A/s
    s->fall_step = fmax(fall * PWM_EVERY_S, 1e-3);
    s->floor = e < 30 ? 0 : satd(s->vbf - vbus0 - 1.5, 0, 2.0);
    s->v95 = 0.95 * vm;
    s->id_gain = 2 * M_PI * 40 * PWM_EVERY_S / (2 * M_PI * fmax(e, 30) * L);     // A of Id a volt, a fast cycle
    s->under = e < 30 ? s->under + 1 : 0;
    if (s->state == LOOP_SHORT) { if (demand > 0) s->state = LOOP_RUN; }
    else if (demand > 0) s->state = LOOP_RUN;
    else if (iq_now <= 0.010 && e < 30 && s->under >= hold_ms) s->state = LOOP_SHORT;
    else s->state = (s->under > 0 && iq_now <= 0.010) ? LOOP_HOLD : LOOP_FALL;
}

// the weakening's Id a fast cycle (loop_id_step's rule): down by the gain x the volts over the line (at most 30 V either
// way), in -budget .. 0. The line is an input: the integers' (its own error is checked apart; an integrator would
// turn its 4 mV into a drift)
static void ref_id_step(ref_t *s, double budget, double v_ask, double line)
{
    s->id = satd(s->id - s->id_gain * satd(v_ask - line, -30, 30), -budget, 0);
}

#endif
