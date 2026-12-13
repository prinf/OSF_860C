// SPDX-License-Identifier: GPL-3.0-only
// loop_rules_test - the loop's 1 kHz rules in integers (loop_rules.c, the firmware's file) against a reference in
// doubles (loop_ref.h), on the SAME inputs, ms for ms: the port's own error, apart from the rate (both run at 1 kHz here).
// Inputs: random walks of speed, demand, cranks and bus, with stops, slips (speed jumps) and noise; 27 motors.
// Bounds: what the integers' units allow (erps x 256, mA, x 4096; the cap's 0.06 erps through the fade; the fall's 2 mA: its floor
// division and the speed's lowest two bits, which matter under 1 erps only). Exit 1 on any excess. A CONTROL first: the reference
// with one rule changed (the fade 10-20 read as 10-30) must fail, or the test cannot see a port fault.
//     cc -O2 -I ../.. loop_rules_test.c ../../loop_rules.c -lm && ./a.out
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "loop.h"
#include "loop_ref.h"

static unsigned long long g_rng = 12345;
static double urand(void) { g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL; return ((g_rng >> 11) + 0.5) / 9007199254740992.0; }

int main(void)
{
    int worst_fail = 0; double wid = 0, wk = 0, wiq = 0, wcap = 0, wfl = 0, wfs = 0, wref = 0, wg = 0, wv = 0; long nstate = 0, nms = 0;
    {   // the image's constants (loop_par_nominal_k, folded by the compiler) against loop_par_init on their own base fields;
        // the derived fields wiped first. CONTROL: the base's L one uH more must change a derived field
        loop_par_t q = loop_par_nominal_k, c;
        q.k_fstep = q.k_vm = q.cap_den_uwb = q.cap_bus_q8 = q.k_ts = q.k_lag = q.k_wl = q.k_wpsi = q.vdt1_mv = q.k_r = -1;
        loop_par_init(&q);
        c = loop_par_nominal_k; c.l_uh++; loop_par_init(&c); c.l_uh--;
        int same = !memcmp(&q, &loop_par_nominal_k, sizeof q), ctl_same = !memcmp(&c, &loop_par_nominal_k, sizeof c);
        printf("loop_rules_test: the image's loop_par_nominal_k %s loop_par_init's (k_fstep %d, k_vm %d, cap_den %d, cap_bus %d, "
               "k_ts %d, k_lag %d, k_wl %d, k_wpsi %d, vdt1 %d, k_r %d); CONTROL (L + 1 uH): %s\n", same ? "equals" : "DIFFERS FROM  <- FAIL:",
               q.k_fstep, q.k_vm, q.cap_den_uwb, q.cap_bus_q8, q.k_ts, q.k_lag, q.k_wl, q.k_wpsi, q.vdt1_mv, q.k_r,
               ctl_same ? "equal  <- FAIL: the check cannot see a derived field" : "differs, as it must");
        if (!same || ctl_same) worst_fail = 1;
    }
    for (int ctl = 1; ctl >= 0; ctl--) {
        g_control = ctl;
        int fails = 0;
        for (int mi = 0; mi < 27; mi++) {
            double L = 210e-6 * (0.8 + 0.2 * (mi % 3)), R = 0.068 * (0.8 + 0.2 * ((mi / 3) % 3)), psi = 0.015 * (0.8 + 0.2 * (mi / 9));
            loop_par_t p; loop_par_nominal(&p);
            p.l_uh = (int32_t) lround(L * 1e6); p.r_mohm = (int32_t) lround(R * 1e3); p.psi_uwb = (int32_t) lround(psi * 1e6);
            loop_par_init(&p);
            g_up = p.up_q8 / 256.0; g_back = p.back_q12 / 4096.0;
            double Lq = p.l_uh * 1e-6, Rq = p.r_mohm * 1e-3, psiq = p.psi_uwb * 1e-6;   // the reference on the same rounded constants
            loop_t s; loop_turn_t turn; memset(&turn, 0, sizeof turn);
            double e = 150, demand = 15, crank = 140, vbus = 49, vbus0 = 49, iq_now = 15;
            loop_start(&s, &p, (int32_t) lround(e * 256), (int32_t) lround(vbus * 1e3));
            ref_t r; memset(&r, 0, sizeof r); r.ref = s.ref_q8 / 256.0; r.k = 1; r.vbf = s.vbf_mv8 / 8000.0;
            int32_t iq_now_ma = (int32_t) lround(iq_now * 1e3);
            double vask = 0, did = 0;
            for (int ms = 0; ms < 60000; ms++) {
                // the inputs: walks with events
                double u = urand();
                if (u < 0.002) demand = (demand > 0) ? 0 : 5 + 20 * urand();               // stops and starts
                if (u > 0.998) e += 20 + 40 * urand();                                       // a slip: the speed jumps
                e += (urand() - 0.5) * 4 + (demand > 0 ? 0.05 : -0.3);
                e = satd(e, 0, 420);
                vbus += (urand() - 0.5) * 0.2 + (49 - vbus) * 0.01 + (demand == 0 && e > 100 ? 0.02 : 0);
                int crank_new = (ms % 25 == 0);
                if (crank_new) crank = satd(e * (0.8 + 0.3 * urand()), 0, 400);
                double noise = (urand() - 0.5) * 15;
                loop_turn_push(&turn, (int32_t) lround((e + noise) * 256));
                int32_t turn_q8 = loop_turn_mean(&turn, 0);
                loop_in_t in = { (int32_t) lround(demand * 1e3), (int32_t) lround(e * 256), (int32_t) lround(crank * 256),
                                 (int32_t) lround(vbus * 1e3), (int32_t) lround(vbus0 * 1e3), iq_now_ma, (uint8_t) crank_new };
                loop_ms(&s, &p, &in, turn_q8);
                ref_ms(&r, Rq, Lq, psiq, p.budget_ma * 1e-3, p.hold_ms, in.demand_ma * 1e-3, in.e_q8 / 256.0, in.crank_q8 / 256.0, crank_new,
                       in.vbus_mv * 1e-3, in.vbus0_mv * 1e-3, iq_now_ma * 1e-3, turn_q8 / 256.0);
                // the fast cycles of this ms (the integers' own), so iq_now follows the rules
                // ... and the weakening: the voltage asked walks about the line (within a few volts), so Id wanders inside its range
                for (int c = 0; c < 10; c++) {
                    loop_iq_step(&s, &iq_now_ma);
                    vask += (urand() - 0.5) * 0.2 - vask * 0.0005;            // (V over the line: a walk about 0)
                    int32_t va = (int32_t) lround((s.v95_mv * 1e-3 + vask) * 1e3);
                    loop_id_step(&s, &p, va); ref_id_step(&r, p.budget_ma * 1e-3, va * 1e-3, s.v95_mv * 1e-3);
                    did = fmax(did, fabs(s.id_ref_ma * 1e-3 - r.id));
                }
                // the comparison
                double dk = fabs(s.k_q12 / 4096.0 - r.k), diq = fabs(s.iq_set_ma * 1e-3 - r.iq_set), dcap = fabs(s.cap_q8 / 256.0 - r.cap);
                double dfl = fabs(s.floor_ma * 1e-3 - r.floor), dfs = fabs(s.fall_step_ma * 1e-3 - r.fall_step) / fmax(r.fall_step, 1e-3);
                double dref = fabs(s.ref_q8 / 256.0 - r.ref), dg = fabs(s.id_gain_q16 / 65536.0 * 1e-3 / 1e-3 - r.id_gain) / fmax(r.id_gain, 1e-9);
                double dv = fabs(s.v95_mv * 1e-3 - r.v95);
                if (!ctl) wid = fmax(wid, did);
                double kb = 3.0 / 4096 + 0.006;   // (3 LSB + the cap's resolution, 0.06 erps, through the 10 erps fade; a climb carries it)
                int bad = dk > kb || diq > 0.002 + demand * kb || dcap > 0.6 || dfl > 0.003 || dfs > 0.01 + 2.0 / fmax(r.fall_step * 1e3, 1)
                          || dref > 0.02 || dg > 0.002 || dv > 0.005 || did > 0.020 || s.state != r.state;
                if (!ctl) {
                    wk = fmax(wk, dk); wiq = fmax(wiq, diq); wcap = fmax(wcap, dcap); wfl = fmax(wfl, dfl); wfs = fmax(wfs, dfs);
                    wref = fmax(wref, dref); wg = fmax(wg, dg); wv = fmax(wv, dv); nstate += s.state != r.state; nms++;
                }
                if (bad) {
                    if (!ctl && fails < 5)
                        printf("  motor %d ms %d: k %.4f/%.4f iq %.3f/%.3f cap %.2f/%.2f floor %.3f/%.3f fall %.4f/%.4f ref %.2f/%.2f gain %.5f/%.5f v95 %.3f/%.3f state %d/%d\n",
                               mi, ms, s.k_q12 / 4096.0, r.k, s.iq_set_ma * 1e-3, r.iq_set, s.cap_q8 / 256.0, r.cap, s.floor_ma * 1e-3, r.floor,
                               s.fall_step_ma * 1e-3, r.fall_step, s.ref_q8 / 256.0, r.ref, s.id_gain_q16 / 65536.0, r.id_gain, s.v95_mv * 1e-3, r.v95, s.state, r.state);
                    fails++;
                }
            }
        }
        if (ctl) {
            printf("loop_rules_test: CONTROL (the reference's fade read as 10-30): %d ms differ%s\n", fails, fails ? "" : "  <- FAIL: the test cannot see a port fault");
            if (!fails) worst_fail = 1;
        } else {
            printf("loop_rules_test: %ld ms over 27 motors, %d beyond the bounds; worst: factor %.5f, Iq command %.4f A, cap %.3f erps, floor %.4f A, "
                   "fall step %.4f (rel), reference %.4f erps, Id gain %.5f (rel), 0.95 reach %.4f V, Id %.4f A, state differs %ld ms\n",
                   nms, fails, wk, wiq, wcap, wfl, wfs, wref, wg, wv, wid, nstate);
            if (fails) worst_fail = 1;
        }
    }
    printf("loop_rules_test: %s\n", worst_fail ? "FAIL" : "ALL OK");
    return worst_fail;
}
