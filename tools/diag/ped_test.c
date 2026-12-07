/* M34 commit 1: ebike_app.c's Power mode (apply_power_assist) of the working tree against the commit before M34
 * (2923f95, from git), both compiled on the host (ped_tu.c) over a grid of every input it reads:
 *   - the battery target, the duty target, the startup-assist target, the cadence (its "assist without rotation"
 *     substitute), the pedal torque (the boost), the ramp call: identical in every case (today's Power mode untouched);
 *   - the pedals' demand tq_ped_dem written in every call: min(900, level value x pedal torque unit x 330 >> 11) when
 *     the cadence gate lets the pedals assist (cadence, after the substitute, or the startup-assist target), else 0 -
 *     so no demand without the cranks turning (the gate at ebike_app.c's "if ((ui8_pedal_cadence_RPM)||..." kept).
 */
#include <stdio.h>
#include <string.h>
#include "ped_world.h"

static int failures;
#define CHECK(c, ...) do { if (!(c)) { if (failures++ < 20) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } } } while (0)

int main(void)
{
    static const uint8_t params[] = { 0, 1, 10, 35, 50, 75, 100, 255 };
    static const uint8_t cads[] = { 0, 1, 5, 7, 12, 30, 60, 67, 68, 79, 80, 81, 120, 255 };
    static const uint16_t volts[] = { 30000, 42000, 48000, 54600, 58000, 65535 };
    static const uint8_t bmax[] = { 0, 20, 149, 255 };
    long n = 0, gated = 0, demand = 0, clamped = 0;
    for (unsigned pi = 0; pi < sizeof params; pi++)
     for (unsigned ci = 0; ci < sizeof cads; ci++)
      for (unsigned d = 0; d < 1024u; d += 11u)
       for (unsigned vi = 0; vi < sizeof volts / sizeof volts[0]; vi++)
        for (unsigned bi = 0; bi < sizeof bmax; bi++)
         for (unsigned f = 0; f < 32u; f++) {
            ped_world_t w, r, x;
            memset(&w, 0, sizeof w);
            w.param = params[pi]; w.cadence = cads[ci]; w.delta = (uint16_t) d; w.v_x1000 = volts[vi]; w.batt_max = bmax[bi];
            w.awpr = f & 1u; w.awpr_thr = (uint8_t) ((f & 2u) ? 20u : 100u); w.boost = (f >> 2) & 1u;
            w.sa_flag = (f >> 3) & 1u; w.sa_target = (uint8_t) ((f & 16u) ? 30u : 0u);
            w.per_step = (uint8_t) ((d % 3u) ? 67u : 50u); w.duty_max = 254;
            r = w; x = w;
            ref_run(&r); new_run(&x);
            n++;
            CHECK(r.o_target == x.o_target && r.o_duty == x.o_duty && r.o_sa_target == x.o_sa_target && r.o_cadence == x.o_cadence
                  && r.o_delta == x.o_delta && r.o_ramp == x.o_ramp && r.o_boost == x.o_boost,
                  "Power mode changed: param %u cadence %u delta %u V %u max %u f %u: target %u / %u", w.param, w.cadence, d, w.v_x1000,
                  w.batt_max, f, r.o_target, x.o_target);
            CHECK(r.o_ped == 0xBEEFu, "the reference wrote tq_ped_dem");
            uint32_t want = 0;
            if (x.o_cadence || w.sa_target) {
                gated++;
                want = ((uint32_t) w.param * x.o_delta * 330u) >> 11;
                if (want > 900u) { want = 900u; clamped++; }
            }
            demand += (want != 0u);
            CHECK(x.o_ped == want, "the pedals' demand %u (want %u): param %u cadence %u (out %u) delta %u", x.o_ped, want, w.param,
                  w.cadence, x.o_cadence, x.o_delta);
            if (!x.o_cadence && !w.sa_target) CHECK(x.o_ped == 0u, "a demand without the cranks turning");
        }
    // a worked case: Ivan's level value 50, 20 Nm (30 units of 0.67 Nm) -> 50 x 30 x 330 >> 11 = 241 counts
    {
        ped_world_t w; memset(&w, 0, sizeof w);
        w.param = 50; w.cadence = 60; w.delta = 30; w.v_x1000 = 48000; w.batt_max = 149; w.per_step = 67; w.duty_max = 254;
        new_run(&w);
        CHECK(w.o_ped == 241u, "level value 50, 30 units: %u (want 241)", w.o_ped);
    }
    printf("ped_test: Power mode of the working tree against 2923f95 (before M34), %ld cases (level value, cadence, pedal torque,\n"
           "  pack voltage, battery maximum, assist without rotation, boost, startup assist): battery / duty / startup targets,\n"
           "  cadence substitute, boost, ramp identical; the pedals' demand written in every call, min(900, level x torque x\n"
           "  330 >> 11) in the %ld cases the cadence gate opens (%ld nonzero, %ld at 900), 0 in every other\n", n, gated, demand, clamped);
    if (failures) { printf("ped_test: %d failures\n", failures); return 1; }
    printf("ped_test: ALL OK (0 failures)\n");
    return 0;
}
