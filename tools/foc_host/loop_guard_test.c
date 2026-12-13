// SPDX-License-Identifier: GPL-3.0-only
// loop_guard_test - the voltage check and the two stages (loop_guard.c, the firmware's file) on the host. Pass lines
// (written before the first run):
//   1. the motor's own voltage (doubles: R i + j w L i + j w psi + 4 / pi x vdt along i), speeds 50 .. 450 erps, currents
//      2 .. 30 A at any angle, 200,000 cases: the check never fires in 30 ms of each
//   2. the same voltage turned by 40 deg (a wrong frame): it fires at exactly the 20th ms, in every case at 80 erps and
//      over; turned by 20 deg: it never fires (2 sin 10 deg = 0.35 < 0.4)
//      REWRITTEN after its first run (both halves failed: 40 deg caught 19,647 of 20,000; 20 deg 5,826): the residual of a
//      turn by theta is 2 sin(theta / 2) |v|, and |v| is not w psi (R i, w L i, the dead time; a negative Iq makes it
//      smaller). Line 2 now: for 10, 20, 40, 90 deg, 20,000 cases each, the check fires exactly where 2 sin(theta / 2) |v|
//      is over 0.4 w psi (exact, in doubles), outside a band of +-6 % around the line (its 3 % estimate); at the 20th ms
//   3. under 50 erps, and while the length is held: never, whatever the residual; a run of 19 ms over the line then one
//      under: no fire (the count restarts)
//   4. the stages: 2.1 A for 19 ms then 1.9 A: no; 20 ms: off; the speed 1 erps + 1 over its lowest for 20 ms: off; a
//      falling speed: never; at rest: off at once
//   CONTROLS (each must FAIL): pass line 1 with the dead time left out of the voltage (the check then fires at low speed
//   and high current); pass line 2 with the line at 0.8 x w psi (40 deg then not caught).
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "loop_guard.h"
#include "loop_motor.h"

static unsigned long long g_rng = 1414;
static double urand(void) { g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; return ((g_rng >> 11) + 0.5) / 9007199254740992.0; }
static int bad;
#define CHECK(c, ...) do { if (!(c)) { if (bad < 20) { printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } bad++; } } while (0)

// the true voltage in the loop's frame for (id, iq) at e erps, turned by rot (rad); dt: with the dead time
static void motor_v(double e, double id, double iq, double rot, int dt, int32_t *vd, int32_t *vq)
{
    double w = 2 * M_PI * e, R = LOOP_R_MOHM * 1e-3, L = LOOP_L_UH * 1e-6, psi = LOOP_PSI_UWB * 1e-6;
    double d = R * id - w * L * iq, q = R * iq + w * L * id + w * psi, m = hypot(id, iq);
    if (dt && m > 0) { double k = 4 / M_PI * LOOP_VDT_MV * 1e-3 / m; d += k * id; q += k * iq; }
    double c = cos(rot), s = sin(rot);
    *vd = (int32_t) lround((d * c - q * s) * 1e3); *vq = (int32_t) lround((d * s + q * c) * 1e3);
}

// one case: 30 ms at constant inputs; returns the ms it fired at (0: never)
static int run_case(const loop_par_t *p, double e, double id, double iq, double rot, int dt, uint8_t hold)
{
    vcheck_t v; vcheck_start(&v);
    loop_act_out_t o; memset(&o, 0, sizeof o);
    o.id_ma = (int32_t) lround(id * 1e3); o.iq_ma = (int32_t) lround(iq * 1e3);
    motor_v(e, id, iq, rot, dt, &o.vd_mv, &o.vq_mv);
    for (int ms = 1; ms <= 30; ms++) if (vcheck_ms(&v, p, (int32_t) lround(e * 256), &o, hold)) return ms;
    return 0;
}

static int line1(const loop_par_t *p, int dt)
{
    int fires = 0;
    for (int i = 0; i < 200000; i++) {
        double e = 50.5 + urand() * 399.5, m = 2 + urand() * 28, a = urand() * 2 * M_PI;
        if (run_case(p, e, m * cos(a), m * sin(a), 0, dt, 0)) fires++;
    }
    return fires;
}

static int line2(const loop_par_t *p, double deg, int *late)
{
    int wrong = 0; *late = 0;
    for (int i = 0; i < 20000; i++) {
        double e = 80 + urand() * 370, m = 2 + urand() * 28, a = urand() * 2 * M_PI, id = m * cos(a), iq = m * sin(a);
        int32_t vd, vq; motor_v(e, id, iq, 0, 1, &vd, &vq);
        double res = 2 * sin(deg * M_PI / 360) * hypot(vd, vq), lim = 0.4 * 2 * M_PI * e * LOOP_PSI_UWB * 1e-3;
        int f = run_case(p, e, id, iq, deg * M_PI / 180, 1, 0);
        if (res > 1.06 * lim && f != 20) wrong++;
        if (res < 0.94 * lim && f) wrong++;
        if (f && f != 20) (*late)++;
    }
    return wrong;
}

int main(void)
{
    loop_par_t p; loop_par_nominal(&p);
    printf("loop_guard_test: the voltage check and the two stages (loop_guard.c)\n");
    int f1 = line1(&p, 1);
    CHECK(f1 == 0, "1: the motor's own voltage fired %d times", f1);
    printf("  1 the motor's own voltage, 200,000 cases: %d fires\n", f1);
    static const double degs[] = { 10, 20, 40, 90 };
    for (int j = 0; j < 4; j++) {
        int late, w = line2(&p, degs[j], &late);
        CHECK(w == 0 && late == 0, "2: %.0f deg: %d against the geometry, %d late", degs[j], w, late);
        printf("  2 a frame %.0f deg off: %d of 20,000 against the geometry (outside +-6 %%), %d late\n", degs[j], w, late);
    }
    CHECK(run_case(&p, 49.9, 10, 10, 90 * M_PI / 180, 1, 0) == 0, "3: under 50 erps it fired");
    CHECK(run_case(&p, 200, 10, 10, 90 * M_PI / 180, 1, 1) == 0, "3: while held it fired");
    {
        vcheck_t v; vcheck_start(&v); loop_act_out_t o; memset(&o, 0, sizeof o);
        o.id_ma = 0; o.iq_ma = 5000; motor_v(200, 0, 5, 90 * M_PI / 180, 1, &o.vd_mv, &o.vq_mv);
        loop_act_out_t good = o; motor_v(200, 0, 5, 0, 1, &good.vd_mv, &good.vq_mv);
        for (int ms = 0; ms < 19; ms++) vcheck_ms(&v, &p, 200 * 256, &o, 0);
        vcheck_ms(&v, &p, 200 * 256, &good, 0);
        for (int ms = 0; ms < 19; ms++) vcheck_ms(&v, &p, 200 * 256, &o, 0);
        CHECK(!v.fired, "3: 19 + 19 ms over with one under between fired");
    }
    printf("  3 under 50 erps, while held, and a broken run of 19 ms: no fire\n");
    {
        stage_t s; int r19 = 0, r20 = 0;
        stage_start(&s, 100 * 256); for (int i = 0; i < 19; i++) r19 |= stage_ms(&s, 2100, 100 * 256, 0); r19 |= stage_ms(&s, 1900, 100 * 256, 0);
        for (int i = 0; i < 19; i++) r19 |= stage_ms(&s, 2100, 100 * 256, 0);
        stage_start(&s, 100 * 256); for (int i = 0; i < 20; i++) r20 = stage_ms(&s, 2100, 100 * 256, 0);
        CHECK(!r19 && r20, "4: 2 A: 19 ms -> %d, 20 ms -> %d", r19, r20);
        int rise = 0; stage_start(&s, 100 * 256); for (int i = 0; i < 20; i++) rise = stage_ms(&s, 0, 101 * 256 + 1, 0);
        int fall = 0; stage_start(&s, 100 * 256); for (int i = 0; i < 2000; i++) fall |= stage_ms(&s, 0, (100 - i / 25) * 256, 0);
        int rest = 0; stage_start(&s, 100 * 256); rest = stage_ms(&s, 0, 0, 1);
        CHECK(rise && !fall && rest, "4: rise %d fall %d rest %d", rise, fall, rest);
        printf("  4 the stages: 2 A at 20 ms not 19, a rising speed, never on a falling one, at rest at once\n");
    }
    int ctl1 = line1(&p, 0);
    loop_par_t p8 = p; int ctl2;
    {   // the line at 0.8 x w psi: a copy of the check with the line doubled, by scaling w psi's share of the residual
        // (the check's own constant is 2 / 5; this control asks the reference whether 40 deg would pass a line of 0.8)
        int caught = 0;
        for (int i = 0; i < 2000; i++) {
            double e = 80 + urand() * 370, m = 2 + urand() * 28, a = urand() * 2 * M_PI;
            loop_act_out_t o; memset(&o, 0, sizeof o);
            o.id_ma = (int32_t) lround(m * cos(a) * 1e3); o.iq_ma = (int32_t) lround(m * sin(a) * 1e3);
            motor_v(e, m * cos(a), m * sin(a), 40 * M_PI / 180, 1, &o.vd_mv, &o.vq_mv);
            vcheck_t v; vcheck_start(&v); vcheck_ms(&v, &p8, (int32_t) lround(e * 256), &o, 0);
            if (v.res_mv > v.lim_mv * 2) caught++;
        }
        ctl2 = caught == 2000;
    }
    printf("  CONTROLS: the dead time left out: %d fires (must be > 0); 40 deg against a line of 0.8 w psi: %s (must be not all)\n",
           ctl1, ctl2 ? "all caught" : "not all caught");
    CHECK(ctl1 > 0 && !ctl2, "A CONTROL PASSED");
    printf("loop_guard_test: %s (%d failures)\n", bad ? "FAIL" : "ALL OK", bad);
    return bad != 0;
}
