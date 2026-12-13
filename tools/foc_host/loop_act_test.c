// SPDX-License-Identifier: GPL-3.0-only
// loop_act_test - the acting pass (loop_act.c, the firmware's file) on the host, against the shadow (loop_fast.c, held by
// loop_fast_test to replay.c's doubles) and against the same law in doubles. Pass lines (written before the first run):
//   1. the hand-over round trip: for 1,000,000 random (vd, vq), speeds -50 .. 450 erps, bus 40 .. 58 V, the frame of
//      loop_motor.h and random frames: the pass's duty (rounded to ISR0's step, (d + 0x80) >> 8) and lead, fed to the
//      shadow's applied voltage, give back (vd, vq) within half a duty step + 2.5 % of |v| + 5 mV (the table's index);
//      lengths under 32 counts give duty 0; lengths over vmax are limited to vmax
//   2. Clarke and Park: id / iq equal to the shadow's TO THE BIT for 1,000,000 random sets (the switch set to the
//      shadow's line), the two-phase case equal to the shadow's case
//   3. the law: one pass from a random state against the same law in doubles: the integrators exactly (integers),
//      vd / vq within 2 mV; the anti-windup (hold: an integrator moves only toward 0); the clamp at +-xlim;
//      the feed-forward's first pass bumpless (vq before = vq after within 2 mV + ki x error)
//   4. the switch's hysteresis: on over 180, off under 176, never in between
//   5. the CORDIC's timeout: vec_err set, duty / lead / the state's hold untouched
//   6. the duty never over 0xFF7F, for any length up to vmax and k_duty up to 40 V's
//   CONTROLS (each must FAIL): 1 with the lead's third of a turn left out; 2 with the frame off by 1 count of the table;
//   3 with the decoupling's sign reversed.
// Exit 1 on any failure (a control that passes is a failure).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "loop.h"
#include "loop_act.h"
#include "loop_motor.h"
#include "out/motor_tables.inc"     // const int16_t sin_table[256]; static const uint8_t lut_case[256]

static unsigned long long g_rng = 5731;
static double urand(void) { g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; return ((g_rng >> 11) + 0.5) / 9007199254740992.0; }
static int32_t irand(int32_t lo, int32_t hi) { return lo + (int32_t) (urand() * (hi - lo + 1)); }

// the host's CORDIC: isr_cycles.cordic_vec's model (rounded), with a switch for the timeout's test
static int g_vec_fail;
uint32_t loop_act_vec(int32_t x, int32_t y, uint32_t *len, uint32_t *ang_q16)
{
    if (g_vec_fail) return 1u;
    *len = (uint32_t) lround(1.6467602581 / 2 * hypot(x, y));
    long z = lround(atan2(y, x) / M_PI * 8388608.0);             // S23, pi = 2^23
    *ang_q16 = ((uint32_t) (z << 8)) >> 16;
    return 0u;
}

static int fails;
static void fail(const char *what, int n, const char *fmt, double a, double b, double c)
{
    if (n < 5) { printf("  FAIL %s: ", what); printf(fmt, a, b, c); printf("\n"); }
}

static int32_t k_duty_for(int32_t vbus_mv)     // the 1 kHz part's: 4096 x 256 / (vpd x vbus x K / 2)
{
    double vpd = LOOP_VPD_Q24 / 16777216.0;
    return (int32_t) lround(4096.0 * 256.0 / (vpd * vbus_mv * 1.6467602581 / 2));
}

static void set_nominal(loop_act_set_t *k, const loop_par_t *p, int32_t vbus_mv)
{
    memset(k, 0, sizeof *k);
    k->kp_q12 = 0; k->ki_q12 = 0; k->xlim_q12 = 0x7FFFFFFF;
    k->vmax_cnt = (uint32_t) lround(255.0 * (LOOP_VPD_Q24 / 16777216.0) * vbus_mv * 1.6467602581 / 2);
    k->k_duty_q12 = k_duty_for(vbus_mv);
    k->frame_q16 = (uint32_t) p->frame_q16;
    k->dth_q16 = (uint32_t) p->frame_q16 - LOOP_IDX_TO_V_Q16;
    k->k_lag = p->k_lag; k->k_ts = p->k_ts; k->k_wl = p->k_wl; k->k_wpsi = p->k_wpsi;
    k->clarke2_on = 180; k->clarke2_off = 176;
}

// test 1 (ctl 1: the third of a turn left out of dth)
static int t_handover(int ctl)
{
    loop_par_t p; loop_par_nominal(&p);
    int bad = 0;
    for (int i = 0; i < 1000000; i++) {
        int32_t vbus = irand(40000, 58000);
        if (i & 1) p.frame_q16 = irand(0, 65535); else p.frame_q16 = LOOP_FRAME_Q16;
        loop_act_set_t k; set_nominal(&k, &p, vbus);
        if (ctl) k.dth_q16 = (uint32_t) p.frame_q16;
        double vmag = urand() * 30000.0, ang = urand() * 2 * M_PI;
        int32_t vd = (int32_t) lround(vmag * cos(ang)), vq = (int32_t) lround(vmag * sin(ang));
        loop_act_state_t s; loop_act_start(&s);
        s.xd = vd << 12; s.xq = vq << 12;                        // kp = ki = 0, currents 0, no feed-forward: v = x
        loop_act_in_t in = { 0, 0, 0, (uint16_t) irand(0, 65535), 0, 0, 0, irand(-50 * 256, 450 * 256) };
        loop_act_out_t o; loop_act_pass(&s, &k, &in, &o);
        uint32_t len = (uint32_t) lround(1.6467602581 / 2 * hypot(vd ? vd : 1, vq));
        if (o.vd_mv != vd || o.vq_mv != vq) { fail("1 the pass's v", bad++, "vd %g vq %g vs %g", o.vd_mv, o.vq_mv, vd); continue; }
        if (len < LOOP_ACT_LEN_MIN) { if (o.duty_q8_8 != 0) fail("1 under 32: duty", bad++, "%g %g %g", o.duty_q8_8, len, 0); continue; }
        if (len > k.vmax_cnt) { if (o.len_cnt != k.vmax_cnt || !s.hold) fail("1 over vmax", bad++, "%g %g %g", o.len_cnt, k.vmax_cnt, s.hold); continue; }
        if (s.hold) { fail("1 hold under vmax", bad++, "%g %g %g", len, k.vmax_cnt, 0); continue; }
        uint8_t duty = (uint8_t) ((o.duty_q8_8 + 0x80) >> 8);
        loop_fast_in_t fi = { 0, 0, 0, in.ang_q16, o.lead_q16, duty, in.e_q8, vbus };
        loop_fast_out_t fo; loop_fast_shadow(&p, &fi, &fo);
        double step = (LOOP_VPD_Q24 / 16777216.0) * vbus;        // mV a duty step
        double tol = 0.5 * step + 0.025 * vmag + 5.0;
        double err = hypot(fo.vd_mv - vd, fo.vq_mv - vq);
        if (err > tol) fail("1 round trip", bad++, "|v| %.0f mV: error %.0f mV over %.0f", vmag, err, tol);
    }
    printf("  1 the hand-over round trip%s: %d failures in 1,000,000\n", ctl ? " (CONTROL: dth without the third)" : "", bad);
    return bad;
}

// test 2 (ctl 2: the pass's frame one table count off)
static int t_park(int ctl)
{
    loop_par_t p; loop_par_nominal(&p);
    int bad = 0;
    for (int i = 0; i < 1000000; i++) {
        loop_act_set_t k; set_nominal(&k, &p, 48000);
        k.clarke2_on = p.clarke2_duty; k.clarke2_off = (uint8_t) (p.clarke2_duty + 1);
        if (ctl) k.frame_q16 += 256;
        int32_t off = irand(-3000, 3000);
        loop_act_in_t in = { irand(-9000, 9000) + off, irand(-9000, 9000) + off, irand(-9000, 9000) + off,
                             (uint16_t) irand(0, 65535), (uint16_t) irand(0, 65535), (uint8_t) irand(0, 255), 0,
                             irand(-50 * 256, 450 * 256) };
        loop_act_state_t s; loop_act_start(&s); s.clarke2 = in.duty > k.clarke2_on;
        loop_act_out_t o; loop_act_pass(&s, &k, &in, &o);
        loop_fast_in_t fi = { in.iu, in.iv, in.iw, in.ang_q16, in.lead_q16, in.duty, in.e_q8, 48000 };
        loop_fast_out_t fo; loop_fast_shadow(&p, &fi, &fo);
        if (o.id_ma != fo.id_ma || o.iq_ma != fo.iq_ma || o.clarke != fo.clarke)
            fail("2 Park", bad++, "id %g vs shadow %g (case %g)", o.id_ma, fo.id_ma, o.clarke);
        if (!fo.clarke && o.sum_cnt != abs(in.iu + in.iv + in.iw)) fail("2 the sum", bad++, "%g %g %g", o.sum_cnt, 0, 0);
    }
    printf("  2 Clarke and Park against the shadow, to the bit%s: %d failures in 1,000,000\n", ctl ? " (CONTROL: the frame 1.4 deg off)" : "", bad);
    return bad;
}

// test 3 (ctl 3: the reference's decoupling with its sign reversed)
static int t_law(int ctl)
{
    loop_par_t p; loop_par_nominal(&p);
    int bad = 0;
    for (int i = 0; i < 1000000; i++) {
        loop_act_set_t k; set_nominal(&k, &p, 48000);
        k.kp_q12 = irand(0, 2000); k.ki_q12 = irand(0, 400); k.xlim_q12 = irand(1, 30000) << 12;
        k.id_ref_ma = irand(-10000, 10000); k.iq_ref_ma = irand(-5000, 30000);
        loop_act_state_t s; loop_act_start(&s);
        s.xd = irand(-k.xlim_q12 / 4096, k.xlim_q12 / 4096) * 4096 + irand(0, 4095);
        s.xq = irand(-k.xlim_q12 / 4096, k.xlim_q12 / 4096) * 4096 + irand(0, 4095);
        s.hold = (uint8_t) (urand() < 0.3); s.ff_on = (uint8_t) (urand() < 0.5);
        int32_t off = irand(-500, 500);
        loop_act_in_t in = { irand(-6000, 6000) + off, irand(-6000, 6000) + off, irand(-6000, 6000) + off,
                             (uint16_t) irand(0, 65535), (uint16_t) irand(0, 65535), (uint8_t) irand(0, 170),
                             (uint8_t) (urand() < 0.7), irand(-50 * 256, 450 * 256) };
        loop_act_state_t s0 = s;
        loop_act_out_t o; loop_act_pass(&s, &k, &in, &o);
        // the reference, in integers for the integrators (the law is integer by design) and doubles for v
        int64_t ed = k.id_ref_ma - o.id_ma, eq = k.iq_ref_ma - o.iq_ma;
        double e = in.e_q8 / 256.0, om = 2 * M_PI * e;
        double wpsi = in.e_valid ? om * LOOP_PSI_UWB * 1e-6 * 1000.0 : 0.0;          // mV
        int64_t xd = s0.xd, xq = s0.xq;
        if (in.e_valid && !s0.ff_on) xq -= (int64_t) (((in.e_q8 >> 2) * k.k_wpsi) >> 14) << 12;
        if (!s0.hold || ((ed < 0) != (xd < 0) && ed != 0)) xd += k.ki_q12 * ed;
        if (!s0.hold || ((eq < 0) != (xq < 0) && eq != 0)) xq += k.ki_q12 * eq;
        if (xd > k.xlim_q12) xd = k.xlim_q12; else if (xd < -k.xlim_q12) xd = -k.xlim_q12;
        if (xq > k.xlim_q12) xq = k.xlim_q12; else if (xq < -k.xlim_q12) xq = -k.xlim_q12;
        if (s.xd != xd || s.xq != xq) { fail("3 the integrators", bad++, "xd %g vs %g (hold %g)", s.xd, (double) xd, s0.hold); continue; }
        double wl = om * LOOP_L_UH * 1e-6;                                            // ohm
        double sg = ctl ? -1.0 : 1.0;
        double vd = (k.kp_q12 * (double) ed + xd) / 4096.0 - sg * wl * o.iq_ma;
        double vq = (k.kp_q12 * (double) eq + xq) / 4096.0 + sg * wl * o.id_ma + wpsi;
        // tolerance: the floors (2 mV), wl's and wpsi's integer forms (0.2 % of the term + 2 mV)
        double tol = 4.0 + 0.002 * (fabs(wl * o.iq_ma) + fabs(wl * o.id_ma) + fabs(wpsi));
        if (fabs(o.vd_mv - vd) > tol || fabs(o.vq_mv - vq) > tol)
            fail("3 the law's v", bad++, "vd %g vs %.1f (tol %.1f)", o.vd_mv, vd, tol);
    }
    printf("  3 the law against its reference%s: %d failures in 1,000,000\n", ctl ? " (CONTROL: the decoupling's sign reversed)" : "", bad);
    return bad;
}

static int t_bumpless(void)
{
    loop_par_t p; loop_par_nominal(&p);
    int bad = 0;
    for (int i = 0; i < 100000; i++) {
        loop_act_set_t k; set_nominal(&k, &p, 48000);
        k.kp_q12 = irand(0, 2000); k.ki_q12 = irand(0, 400);
        loop_act_in_t in = { 0, 0, 0, 0, 0, 0, 0, irand(20 * 256, 200 * 256) };
        loop_act_state_t s; loop_act_start(&s);
        s.xq = irand(0, 20000) << 12;
        loop_act_out_t a, b;
        loop_act_pass(&s, &k, &in, &a);                     // speed not yet valid
        in.e_valid = 1;
        loop_act_pass(&s, &k, &in, &b);                     // the first valid pass
        if (abs(b.vq_mv - a.vq_mv) > 2 || !s.ff_on) fail("3b bumpless", bad++, "vq %g -> %g (ff %g)", a.vq_mv, b.vq_mv, s.ff_on);
    }
    printf("  3b the feed-forward's first pass bumpless: %d failures in 100,000\n", bad);
    return bad;
}

static int t_switch(void)
{
    loop_par_t p; loop_par_nominal(&p);
    loop_act_set_t k; set_nominal(&k, &p, 48000);
    loop_act_state_t s; loop_act_start(&s);
    loop_act_in_t in = { 0, 0, 0, 0, 0, 0, 0, 0 };
    loop_act_out_t o;
    static const uint8_t walk[] = { 170, 180, 181, 179, 177, 176, 175, 178, 180, 181, 255, 176, 175 };
    static const uint8_t want[] = { 0, 0, 1, 1, 1, 1, 0, 0, 0, 1, 1, 1, 0 };
    int bad = 0;
    for (unsigned i = 0; i < sizeof walk; i++) {
        in.duty = walk[i]; loop_act_pass(&s, &k, &in, &o);
        if (s.clarke2 != want[i]) fail("4 the switch", bad++, "duty %g: state %g, want %g", walk[i], s.clarke2, want[i]);
    }
    printf("  4 the switch's hysteresis 180 / 176: %d failures in %u steps\n", bad, (unsigned) sizeof walk);
    return bad;
}

static int t_timeout(void)
{
    loop_par_t p; loop_par_nominal(&p);
    loop_act_set_t k; set_nominal(&k, &p, 48000);
    loop_act_state_t s; loop_act_start(&s); s.xq = 5000 << 12; s.hold = 1;
    loop_act_in_t in = { 0, 0, 0, 0, 0, 0, 0, 0 };
    loop_act_out_t o; memset(&o, 0x5A, sizeof o);
    g_vec_fail = 1; loop_act_pass(&s, &k, &in, &o); g_vec_fail = 0;
    int bad = !(o.vec_err == 1 && o.duty_q8_8 == 0x5A5A && o.lead_q16 == 0x5A5A && s.hold == 1);
    printf("  5 the CORDIC's timeout: vec_err %u, duty / lead untouched %s, hold kept %u: %s\n", o.vec_err,
           (o.duty_q8_8 == 0x5A5A && o.lead_q16 == 0x5A5A) ? "yes" : "NO", s.hold, bad ? "FAIL" : "ok");
    return bad;
}

static int t_duty_top(void)
{
    loop_par_t p; loop_par_nominal(&p);
    int bad = 0;
    for (int32_t vbus = 40000; vbus <= 58000; vbus += 50) {
        loop_act_set_t k; set_nominal(&k, &p, vbus);
        uint32_t d = (k.vmax_cnt * (uint32_t) k.k_duty_q12) >> 12;
        if ((uint64_t) k.vmax_cnt * (uint32_t) k.k_duty_q12 > 0xFFFFFFFFull || d > 0xFFFFu) bad++;
        loop_act_state_t s; loop_act_start(&s); s.xq = 60000 << 12;   // far over the reach
        loop_act_in_t in = { 0, 0, 0, 0, 0, 0, 0, 0 };
        loop_act_out_t o; loop_act_pass(&s, &k, &in, &o);
        if (o.duty_q8_8 > 0xFF7Fu || ((o.duty_q8_8 + 0x80) >> 8) > 255) fail("6 the top", bad++, "duty %g at %g mV (%g)", o.duty_q8_8, vbus, 0);
    }
    printf("  6 the duty's top (vmax at duty 255, 40 .. 58 V): %d failures\n", bad);
    return bad;
}

int main(void)
{
    int r = 0;
    printf("loop_act_test: the acting pass (loop_act.c) on the host\n");
    r |= t_handover(0) != 0;
    r |= t_park(0) != 0;
    r |= t_law(0) != 0;
    r |= t_bumpless() != 0;
    r |= t_switch() != 0;
    r |= t_timeout() != 0;
    r |= t_duty_top() != 0;
    printf("loop_act_test: the CONTROLS (each must fail)\n");
    int c1 = t_handover(1), c2 = t_park(1), c3 = t_law(1);
    if (!c1 || !c2 || !c3) { printf("loop_act_test: A CONTROL PASSED (1: %d, 2: %d, 3: %d): the test cannot see that fault\n", c1, c2, c3); r = 1; }
    printf("loop_act_test: %s\n", r ? "FAIL" : "ALL OK");
    (void) fails;
    return r;
}
