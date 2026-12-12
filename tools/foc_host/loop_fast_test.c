// SPDX-License-Identifier: GPL-3.0-only
// loop_fast_test - the loop's shadow pass in integers (loop_fast.c, the firmware's file) against the same arithmetic in
// doubles, as tools/foc_host/replay.c does it, with the sample at 26.25 us (the decisions page, D3) and motor.c's own
// tables (out/motor_tables.inc, extracted from ../../motor.c by the Makefile).
//   1. the two-phase choice: out.clarke against motor.c's ui8_LUT_SECTOR_CASE, all 256 indices;
//   2. 2,000,000 random cycles (27 motors; -50 .. 450 erps; currents up to 45 A an axis with a common offset and noise;
//      any angle, lead -60 .. +60 deg, duty 0 .. 255, bus 40 .. 58 V): Id, Iq, the voltage and the residual within what
//      the table's rounded index (0.7 deg) and |i|'s estimate (3 %) allow (the residual not held within 3.5 % of the
//      dead time's switch at 1 A, a step of 2.2 V that the estimate moves);
//   3. the currents past the ADC's range (alpha 109 A): the output keeps its sign (no 32-bit wrap);
//   4. a CONTROL: the reference with its frame 22.5 deg off must fail 2.
// Exit 1 on any failure.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "loop.h"
#include "loop_motor.h"
#include "out/motor_tables.inc"     // const int16_t sin_table[256]; static const uint8_t lut_case[256]

static unsigned long long g_rng = 4242;
static double urand(void) { g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; return ((g_rng >> 11) + 0.5) / 9007199254740992.0; }

typedef struct { double id, iq, vd, vq, rd, rq; } fref_t;

// the reference: replay.c's arithmetic (Clarke, the Park in the loop's frame, chi, the motor's own voltage)
static void ref_fast(const loop_par_t *p, const loop_fast_in_t *in, int ctl_offset, fref_t *o)
{
    const double T = 52.5e-6, TS = LOOP_SAMPLE_NS * 1e-9;
    double u = in->iu, v = in->iv, w = in->iw;
    if (in->duty > p->clarke2_duty) {
        int c = lut_case[(uint8_t) ((uint16_t) (in->ang_q16 + in->lead_q16) >> 8)];
        if (c == 3) u = -v - w; else if (c == 1) w = -u - v; else v = -u - w;
    }
    double a = -(2 * u - v - w) / 3 / 200.0, b = -(v - w) / sqrt(3.0) / 200.0;       // amps (200 15-bit counts an amp)
    double e = in->e_q8 / 256.0, om = 2 * M_PI * e;
    double th = 2 * M_PI * (in->ang_q16 + p->frame_q16) / 65536.0 + om * TS + (ctl_offset ? 22.5 * M_PI / 180 : 0);
    o->id = a * cos(th) + b * sin(th); o->iq = b * cos(th) - a * sin(th);
    double chi = 2 * M_PI * ((in->lead_q16 + LOOP_IDX_TO_V_Q16 - p->frame_q16) / 65536.0) - om * 1.5 * T;
    double vm = in->duty * (p->vpd_q24 / 16777216.0) * (in->vbus_mv * 1e-3);
    o->vd = vm * cos(chi); o->vq = vm * sin(chi);
    double R = p->r_mohm * 1e-3, L = p->l_uh * 1e-6, psi = p->psi_uwb * 1e-6, mag = hypot(o->id, o->iq);
    double md = R * o->id - om * L * o->iq, mq = R * o->iq + om * L * o->id + om * psi;
    if (mag > 1.0) { md += 4.0 / M_PI * p->vdt_mv * 1e-3 * o->id / mag; mq += 4.0 / M_PI * p->vdt_mv * 1e-3 * o->iq / mag; }
    o->rd = o->vd - md; o->rq = o->vq - mq;
}

int main(void)
{
    int fail = 0;
    // 1. the two-phase choice
    {
        loop_par_t p; loop_par_nominal(&p);
        int bad = 0;
        for (int k = 0; k < 256; k++) {
            loop_fast_in_t in = { 100, -50, -50, (uint16_t) (k << 8), 0, 255, 0, 48000 };
            loop_fast_out_t o; loop_fast_shadow(&p, &in, &o);
            if (o.clarke != lut_case[k]) { if (bad < 3) printf("  index %d: case %d, motor.c's %d\n", k, o.clarke, lut_case[k]); bad++; }
            in.duty = p.clarke2_duty; loop_fast_shadow(&p, &in, &o);
            if (o.clarke != 0) bad++;
        }
        printf("loop_fast_test: 1. the two-phase choice against motor.c's table, 256 indices: %d differ%s\n", bad, bad ? "  <- FAIL" : "");
        fail |= bad != 0;
    }
    // 2. random cycles (and 4: the control on the same inputs)
    double w_i = 0, w_v = 0, w_r = 0, w_rr = 0; long nnear = 0, n = 0, nbad = 0, nctl = 0, n2 = 0;
    for (int mi = 0; mi < 27; mi++) {
        loop_par_t p; loop_par_nominal(&p);
        p.l_uh = (int32_t) lround(210 * (0.8 + 0.2 * (mi % 3))); p.r_mohm = (int32_t) lround(68 * (0.8 + 0.2 * ((mi / 3) % 3)));
        p.psi_uwb = (int32_t) lround(15000 * (0.8 + 0.2 * (mi / 9)));
        loop_par_init(&p);
        for (int k = 0; k < 2000000 / 27; k++) {
            double e = -50 + 500 * urand(), ia = (urand() - 0.5) * 90, ib = (urand() - 0.5) * 90, cm = (urand() - 0.5) * 2;
            double cu = -200 * ia, cv = -200 * (-ia / 2 + ib * sqrt(3.0) / 2), cw = -200 * (-ia / 2 - ib * sqrt(3.0) / 2);
            loop_fast_in_t in;
            in.iu = (int32_t) lround(cu + 200 * cm + (urand() - 0.5) * 8);
            in.iv = (int32_t) lround(cv + 200 * cm + (urand() - 0.5) * 8);
            in.iw = (int32_t) lround(cw + 200 * cm + (urand() - 0.5) * 8);
            in.ang_q16 = (uint16_t) (urand() * 65536); in.lead_q16 = (uint16_t) (int32_t) lround((urand() - 0.5) * 2 * 10923);
            in.duty = (uint8_t) (urand() * 256); in.e_q8 = (int32_t) lround(e * 256); in.vbus_mv = (int32_t) lround(40000 + 18000 * urand());
            loop_fast_out_t o; loop_fast_shadow(&p, &in, &o);
            fref_t r, rc; ref_fast(&p, &in, 0, &r); ref_fast(&p, &in, 1, &rc);
            n2 += o.clarke != 0;
            double mag = hypot(r.id, r.iq), vm = hypot(r.vd, r.vq), om = 2 * M_PI * fabs(e);
            double qa = 2 * M_PI * 0.5 / 256 + 1e-4;            // the rounded index: half a step, in radians
            double bi = mag * qa * 1.05 + 0.012;                // A
            double bv = vm * qa * 1.05 + 0.006;                 // V
            double br = bv + (p.r_mohm * 1e-3 + om * p.l_uh * 1e-6) * bi * 1.42 + 0.04 * 4.0 / M_PI * p.vdt_mv * 1e-3 + 0.01;
            double di = fmax(fabs(o.id_ma * 1e-3 - r.id), fabs(o.iq_ma * 1e-3 - r.iq));
            double dv = fmax(fabs(o.vd_mv * 1e-3 - r.vd), fabs(o.vq_mv * 1e-3 - r.vq));
            double dr = fmax(fabs(o.rd_mv * 1e-3 - r.rd), fabs(o.rq_mv * 1e-3 - r.rq));
            int near = fabs(mag - 1.0) < 0.035;             // the dead time's switch at 1 A within |i|'s estimate (3 %)
            nnear += near;
            if (di > bi || dv > bv || (!near && dr > br)) {
                if (nbad < 5) printf("  motor %d: erps %.1f duty %d case %d: id %.3f/%.3f iq %.3f/%.3f vd %.3f/%.3f vq %.3f/%.3f rd %.3f/%.3f rq %.3f/%.3f\n",
                                     mi, e, in.duty, o.clarke, o.id_ma * 1e-3, r.id, o.iq_ma * 1e-3, r.iq, o.vd_mv * 1e-3, r.vd, o.vq_mv * 1e-3, r.vq,
                                     o.rd_mv * 1e-3, r.rd, o.rq_mv * 1e-3, r.rq);
                nbad++;
            }
            w_i = fmax(w_i, di); w_v = fmax(w_v, dv); if (!near) { w_r = fmax(w_r, dr); w_rr = fmax(w_rr, dr / br); }
            if (fabs(o.id_ma * 1e-3 - rc.id) > bi || fabs(o.iq_ma * 1e-3 - rc.iq) > bi) nctl++;
            n++;
        }
    }
    printf("loop_fast_test: 2. %ld cycles (%ld on the two-phase Clarke), %ld beyond the bounds; worst: currents %.4f A, voltage %.4f V, "
           "residual %.4f V (%.2f of its bound; %ld cycles within 3.5 %% of the dead time's 1 A switch: their residual not held)%s\n", n, n2, nbad, w_i, w_v, w_r, w_rr, nnear, nbad ? "  <- FAIL" : "");
    fail |= nbad != 0;
    printf("loop_fast_test: 4. CONTROL (the reference's frame 22.5 deg off): %ld cycles differ%s\n", nctl,
           nctl > n / 2 ? "" : "  <- FAIL: the test cannot see a frame fault");
    fail |= nctl <= n / 2;
    // 3. past the ADC's range: alpha +109 A at a Park angle of 0: Id stays positive
    {
        loop_par_t p; loop_par_nominal(&p);
        uint16_t ang = (uint16_t) (0 - p.frame_q16);
        loop_fast_in_t in = { -16384, 16384, 16384, ang, 0, 0, 0, 48000 };
        loop_fast_out_t o; loop_fast_shadow(&p, &in, &o);
        int ok = o.id_ma > 60000 && o.iq_ma > -3000 && o.iq_ma < 3000;
        printf("loop_fast_test: 3. alpha 109 A: Id %.3f A, Iq %.3f A (held at 65.5 A, its sign kept)%s\n", o.id_ma * 1e-3, o.iq_ma * 1e-3, ok ? "" : "  <- FAIL");
        fail |= !ok;
    }
    printf("loop_fast_test: %s\n", fail ? "FAIL" : "ALL OK");
    return fail;
}
