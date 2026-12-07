/* M34 commit 1: ebike_app.c's Power mode (apply_power_assist) of the working tree against the commit before M34
 * (2923f95, from git), both compiled on the host (ped_tu.c) over a grid of every input it reads:
 *   - the battery target, the duty target, the startup-assist target, the cadence (its "assist without rotation"
 *     substitute), the pedal torque (the boost), the ramp call: identical in every case (today's Power mode untouched);
 *   - the pedals' demand tq_ped_dem written in every call: min(900, level value x pedal torque unit x 330 >> 11) when
 *     the cadence gate lets the pedals assist (cadence, after the substitute, or the startup-assist target), else 0 -
 *     so no demand without the cranks turning (the gate at ebike_app.c's "if ((ui8_pedal_cadence_RPM)||..." kept).
 * M34 commit 2 (form B): the raised target - today's formula with the cadence in the product taken as min(c + 12, 80)
 * below 80 rpm (the startup assist's target when it is on), computed here with the firmware's own 32-bit arithmetic -
 * and apply_ped_raise: the target becomes max(today's, raised) exactly when the gate holds (the setting, mode byte 3,
 * not latched, below the edge, R out, a pedal demand this cycle), else today's target cell for cell. The gate inputs
 * vary with every case (random, mode byte 3 in half of them); the cadence variable is never written by the raise.
 */
#include <stdio.h>
#include <string.h>
#include "ped_world.h"

static int failures;
static uint32_t rs = 12345u;
static uint32_t rnd(void) { rs = rs * 1664525u + 1013904223u; return rs >> 8; }
#define CHECK(c, ...) do { if (!(c)) { if (failures++ < 20) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } } } while (0)

int main(void)
{
    static const uint8_t params[] = { 0, 1, 10, 35, 50, 75, 100, 255 };
    static const uint8_t cads[] = { 0, 1, 5, 7, 12, 30, 60, 67, 68, 79, 80, 81, 120, 255 };
    static const uint16_t volts[] = { 30000, 42000, 48000, 54600, 58000, 65535 };
    static const uint8_t bmax[] = { 0, 20, 149, 255 };
    long n = 0, gated = 0, demand = 0, clamped = 0, edge_eq = 0, today_eq = 0, raised_n = 0, latched_n = 0, from_zero = 0, stale_n = 0;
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
            w.setting = (uint8_t) ((rnd() % 4u) ? 1u + rnd() % 255u : 0u);
            w.mode = (uint8_t) ((rnd() & 1u) ? 3u : rnd());
            w.flags = (uint8_t) ((rnd() % 4u) ? (0x08u | (rnd() & 0xF7u)) : (rnd() & 0xF7u));
            w.latch = (uint8_t) ((rnd() % 4u) ? 0u : 1u + rnd() % 2u);
            w.rel = (uint8_t) ((rnd() % 4u) ? (rnd() & 0xFCu) : rnd());
            r = w; x = w;
            ref_run(&r); new_run(&x);
            n++;
            CHECK(r.o_target == x.o_target_pa && r.o_duty == x.o_duty_pa && r.o_sa_target == x.o_sa_target && r.o_cadence == x.o_cadence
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
            // commit 2: the target the lever is judged against is today's; the raised target by its rule
            CHECK(x.o_target_pa == r.o_target, "the unraised target differs from today's");
            uint32_t want_r = 0;
            if (x.o_cadence || w.sa_target) {
                if (w.sa_flag) want_r = x.o_target_pa;
                else {
                    uint32_t c = x.o_cadence;
                    if (c < 80u) { c += 12u; if (c > 80u) c = 80u; }
                    uint32_t p = ((uint32_t) (c * w.param) * ((uint32_t) x.o_delta * w.per_step)) >> 8;
                    uint32_t t = (p * 1000u) / w.v_x1000;
                    uint16_t a = (uint16_t) ((uint16_t) t / 16u);
                    want_r = (a > w.batt_max) ? w.batt_max : a;
                }
                if (x.o_cadence >= 80u) { edge_eq++; CHECK(want_r == x.o_target_pa, "at %u rpm the raised target %u is not today's %u", x.o_cadence, want_r, x.o_target_pa); }
            }
            CHECK(x.o_raised == want_r, "raised %u (want %u): cadence %u param %u delta %u V %u", x.o_raised, want_r, x.o_cadence, w.param, x.o_delta, w.v_x1000);
            CHECK(x.o_cadence == r.o_cadence, "the cadence written");
            int gate = (w.setting != 0u) && (w.mode == 3u) && (w.latch == 0u) && (w.flags & 0x08u) && !(w.rel & 3u) && (x.o_ped != 0u);
            uint32_t want_t = (gate && x.o_raised > x.o_target_pa) ? x.o_raised : x.o_target_pa;
            CHECK(x.o_target == want_t, "after the raise %u (want %u): gate %d", x.o_target, want_t, gate);
            CHECK(x.o_duty == ((want_t != x.o_target_pa) ? 254u : x.o_duty_pa), "the duty target after the raise %u", x.o_duty);
            if (want_t != x.o_target_pa && x.o_target_pa == 0u) from_zero++;
            if (!gate) { today_eq++; CHECK(x.o_target == r.o_target, "gate closed but the target is not today's"); }
            else if (x.o_target > r.o_target) raised_n++;
            if (w.latch && w.mode == 3u && w.setting) latched_n++;
            // a following cycle without Power mode: the stale raised target must not be used
            if (x.o_raised) { stale_n++; CHECK(new_other(&w, 0u) == 0u, "the raised target %u used in a cycle without Power mode", x.o_raised); }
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
    printf("  commit 2 (form B): the raised target by its rule in every case, equal to today's at 80 rpm and up (%ld cases);\n"
           "  the target after the raise = max(today's, raised) exactly when the gate holds, else today's cell for cell (%ld cases,\n"
           "  %ld of them latched in mode 3 with the setting on); raised above today in %ld cases (%ld from 0: the duty target\n"
           "  then at its top, as Power mode sets it for any target); the cadence never written; in a following cycle without\n"
           "  Power mode (demand 0, the gate otherwise open) the last raised target never used (%ld cases)\n",
           edge_eq, today_eq, latched_n, raised_n, from_zero, stale_n);
    if (failures) { printf("ped_test: %d failures\n", failures); return 1; }
    printf("ped_test: ALL OK (0 failures)\n");
    return 0;
}
