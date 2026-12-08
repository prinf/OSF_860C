// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the battery-current scale (hub task M10, 2026-12-04): firmware file
 * battery_scale.h unchanged. The lines of ebike_app.c that use it are re-typed here; the
 * Makefile fails if their text, or the definition of a limit that must not move, differs.
 * usage: scale_test           exit 0 = every check passed
 */
#include <stdio.h>
#include <math.h>
#include "battery_scale.h"

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (fails < 20) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } fails++; } } while (0)

#define REAL_A_PER_STEP (0.16 * 25.0 / 27.0)
#define PHASE_MAX 187u      // ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX
#define EXTRA 50u           // ADC_10_BIT_BATTERY_EXTRACURRENT

// the limit block of ebike_app.c (configuration frame), old and new
static void limits_old(unsigned amps, unsigned power_div25, unsigned mv, unsigned *cap, unsigned *phase)
{
    unsigned t1 = (amps * 100u) / 16u;
    if (t1 > 143u) t1 = 143u;
    unsigned t2 = ((power_div25 * 2500000u) / mv) / 16u;
    if (t2 > 143u) t2 = 143u;
    *cap = t1 < t2 ? t1 : t2;
    *phase = (*cap * PHASE_MAX) / 143u;
    if (*phase > PHASE_MAX) *phase = PHASE_MAX;
}
static void limits_new(unsigned amps, unsigned power_div25, unsigned mv, unsigned *cap, unsigned *phase)
{
    uint32_t a_x100 = (uint32_t) amps * 100u;
    uint32_t t1 = battery_amps_x100_to_steps(a_x100);
    if (t1 > BATTERY_CURRENT_MAX_STEPS) t1 = BATTERY_CURRENT_MAX_STEPS;
    uint32_t n1 = battery_amps_x100_to_steps_nominal(a_x100);
    if (n1 > BATTERY_CURRENT_MAX_STEPS_NOMINAL) n1 = BATTERY_CURRENT_MAX_STEPS_NOMINAL;
    uint32_t p_x100 = ((uint32_t) power_div25 * 2500000u) / mv;
    uint32_t t2 = battery_amps_x100_to_steps(p_x100);
    if (t2 > BATTERY_CURRENT_MAX_STEPS) t2 = BATTERY_CURRENT_MAX_STEPS;
    uint32_t n2 = battery_amps_x100_to_steps_nominal(p_x100);
    if (n2 > BATTERY_CURRENT_MAX_STEPS_NOMINAL) n2 = BATTERY_CURRENT_MAX_STEPS_NOMINAL;
    *cap = (unsigned) (t1 < t2 ? t1 : t2);
    *phase = (unsigned) (((n1 < n2 ? n1 : n2) * PHASE_MAX) / 143u);
    if (*phase > PHASE_MAX) *phase = PHASE_MAX;
}

int main(void)
{
    printf("battery-current scale host test - firmware file battery_scale.h (real amps = steps x 0.16 x %u / %u)\n", BATTERY_SCALE_NUM, BATTERY_SCALE_DEN);
    CHECK(BATTERY_SCALE_DEN * 100u == BATTERY_SCALE_NUM * 108u, "the ratio is not 1.08");

    // amps -> steps: a limit of N real amps never acts above N, and at most one step below
    double worst = 0;
    for (uint32_t a = 0; a <= 6000; a++) {
        uint32_t s = battery_amps_x100_to_steps(a), old = battery_amps_x100_to_steps_nominal(a);
        double real = s * REAL_A_PER_STEP;
        CHECK(real <= a / 100.0 + 1e-9 && real > a / 100.0 - REAL_A_PER_STEP - 1e-9, "%u.%02u A -> %u steps = %.3f A real", a / 100, a % 100, s, real);
        CHECK(s >= old && fabs(s - old * 1.08) <= 1.08, "%u: %u steps against %u before - not the ratio", a, s, old);
        if (a / 100.0 - real > worst) worst = a / 100.0 - real;
    }
    // steps -> display (0.2 A units): the real current, rounded down
    for (uint32_t s = 0; s <= 255; s++) {
        uint32_t x5 = battery_steps_to_amps_x5(s), old = (s * 16u) / 20u;
        double real = s * REAL_A_PER_STEP;
        CHECK(x5 / 5.0 <= real + 1e-9 && x5 / 5.0 > real - 0.2 - 1e-9, "%u steps shown as %.1f A, real %.3f", s, x5 / 5.0, real);
        CHECK(x5 <= old && x5 <= 255, "%u steps: display value rose", s);
    }
    // ceiling (hub ruling): 149 steps = 22.0 A real, shown as 22.0 A; below the old ceiling scaled in full (154)
    CHECK(BATTERY_CURRENT_MAX_STEPS == 149u && battery_steps_to_amps_x5(BATTERY_CURRENT_MAX_STEPS) == 110
          && BATTERY_CURRENT_MAX_STEPS <= (143u * BATTERY_SCALE_DEN) / BATTERY_SCALE_NUM, "ceiling %u, shown %u",
          BATTERY_CURRENT_MAX_STEPS, (unsigned) battery_steps_to_amps_x5(BATTERY_CURRENT_MAX_STEPS));
    // E07 threshold: limit + 50 steps as before, never above 193 (its value at the old ceiling)
    for (uint32_t lim = 0; lim <= 255; lim++) {
        uint32_t thr = battery_overcurrent_steps(lim, EXTRA);
        CHECK(thr <= 193u && thr <= 255u && (lim + EXTRA > 193u ? thr == 193u : thr == lim + EXTRA), "limit %u: E07 threshold %u", (unsigned) lim, (unsigned) thr);
    }
    CHECK(battery_overcurrent_steps(BATTERY_CURRENT_MAX_STEPS, EXTRA) == 193u && 162u - BATTERY_CURRENT_MAX_STEPS == 13u, "ceiling: E07 threshold / margin to the slow derate");
    printf("conversion: a limit of N real amps acts between N - %.2f and N; the display shows the real current rounded down to 0.2 A;\n"
           "  ceiling %u steps = %.1f A real (was 143 steps = %.1f A real), shown as %.1f A; E07 threshold = limit + 50 steps, never above 193 (%.1f A real)\n",
           worst, BATTERY_CURRENT_MAX_STEPS, BATTERY_CURRENT_MAX_STEPS * REAL_A_PER_STEP, 143 * REAL_A_PER_STEP,
           battery_steps_to_amps_x5(BATTERY_CURRENT_MAX_STEPS) / 5.0, 193 * REAL_A_PER_STEP);

    // E04 "motor blocked" (M12): acts from the same step count as before M10 (20), not from 22
    {
        int first_old = -1, first_now = -1, first_scaled = -1;
        for (uint32_t s = 0; s <= 255; s++) {
            if (first_old < 0 && (s * 16u) / 20u > 15u) first_old = (int) s;                                // before M10
            if (first_now < 0 && battery_steps_to_amps_x5_nominal(s) > 15u) first_now = (int) s;            // ebike_app.c now
            if (first_scaled < 0 && battery_steps_to_amps_x5(s) > 15u) first_scaled = (int) s;              // builds 51-66
            CHECK(battery_steps_to_amps_x5_nominal(s) == (s * 16u) / 20u, "old conversion of %u steps", (unsigned) s);
        }
        CHECK(first_old == 20 && first_now == 20 && first_scaled == 22, "E04 acts from %d steps (before M10 %d, builds 51-66 %d)", first_now, first_old, first_scaled);
        printf("E04 (motor blocked): acts from %d steps = %.2f A real, as before M10 (builds 51-66: from %d steps = %.2f A real)\n",
               first_now, first_now * REAL_A_PER_STEP, first_scaled, first_scaled * REAL_A_PER_STEP);
    }

    // every limit the display can set, every power limit, pack voltages 30-60 V
    long n = 0, phase_moved = 0, cap_wrong = 0;
    for (unsigned amps = 0; amps <= 60; amps++) for (unsigned p = 0; p <= 255; p += 3) for (unsigned mv = 30000; mv <= 60000; mv += 1500, n++) {
        unsigned co, po, cn, pn;
        limits_old(amps, p, mv, &co, &po);
        limits_new(amps, p, mv, &cn, &pn);
        if (pn != po) phase_moved++;
        // the battery cap: the old one times 1.08, within the rounding of both
        double want = co * 1.08;
        if (want > BATTERY_CURRENT_MAX_STEPS) want = BATTERY_CURRENT_MAX_STEPS;      // the ceiling binds first
        if (cn < co || fabs(cn - want) > 1.2 || cn > BATTERY_CURRENT_MAX_STEPS) cap_wrong++;
    }
    CHECK(phase_moved == 0, "the phase-current limit moved in %ld of %ld configurations", phase_moved, n);
    CHECK(cap_wrong == 0, "the battery cap is not the old one x 1.08 in %ld of %ld configurations", cap_wrong, n);
    printf("limits from the display: %ld configurations (0-60 A, 0-6375 W, 30-60 V): the battery cap in steps is the old one x 1.08, up to the ceiling;\n"
           "  the phase-current limit of the start-up limiter is the same number as before in every one\n", n);
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
