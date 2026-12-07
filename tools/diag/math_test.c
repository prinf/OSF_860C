// M35 part 3: diag_math.c (the MATH unit's self-check) on the host, against a model of the unit.
// 1. A correct unit (exact division; the CORDIC as K x the exact rotation / magnitude, rounded): no mismatches - the
//    thresholds do not fire on the table Park's own error or the isqrt's rounding - and the largest differences shown.
// 2. A faulty unit, one fault at a time: each is found (mismatch count, first bad group).
// 3. The protocol: req cleared at the start, 16 polls to DONE, refused when not at standstill (at the start or during
//    the run), runs counted, interrupts masked and restored in pairs, the same cases every run.
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "diag_math.h"

diag_math_t z_zmath;
static int failures;
#define CHECK(c, ...) do { if (!(c)) { failures++; if (failures <= 20) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static const double K = 1.646760258121;
static int fault;                   // 0 none; 1 udiv off by one at a large dividend; 2 sdiv rounds toward -inf;
                                    // 3 rotation the other way; 4 vectoring without the gain; 5 rotation gain 1 % low
static uint32_t clock_v = 1000000u;
static int irq_depth, irq_bad;

uint32_t dm_now(void) { clock_v -= 37u; return clock_v; }
uint32_t dm_elapsed(uint32_t t0, uint32_t t1) { return t0 - t1; }
uint32_t dm_irq_off(void) { irq_depth++; return 0u; }
void dm_irq_restore(uint32_t s) { (void) s; if (--irq_depth != 0) irq_bad++; }
uint32_t dm_hw_udiv(uint32_t a, uint32_t b)
{
    uint32_t q = a / b;
    return ((fault == 1 || fault == 6) && a > 0xF0000000u && b > 1u) ? q + 1u : q;
}
int32_t dm_hw_sdiv(int32_t a, int32_t b)
{
    int32_t q = a / b;
    if (fault == 2 && (a % b) != 0 && ((a < 0) != (b < 0))) q -= 1;     // floor instead of truncation
    return q;
}
void dm_hw_rot(int32_t al, int32_t be, uint16_t angle, int32_t *x, int32_t *y)
{
    double t = angle * (2.0 * M_PI / 65536.0);
    if (fault == 3 || fault == 6) t = -t;
    double g = (fault == 5) ? K * 0.99 : K;
    *x = (int32_t) lround(g * (be * cos(t) - al * sin(t)));
    *y = (int32_t) lround(g * (al * cos(t) + be * sin(t)));
}
int32_t dm_hw_vec(int32_t x, int32_t y)
{
    double m = sqrt((double) x * x + (double) y * y);
    return (int32_t) lround((fault == 4) ? m : K * m);
}

static void run_one(void)
{
    z_zmath.req = 1;
    diag_math_poll(1u);
    for (int i = 0; i < 40 && z_zmath.state == DM_RUNNING; i++) diag_math_poll(1u);
}

int main(void)
{
    // 1. a correct unit
    run_one();
    diag_math_t a = z_zmath;
    CHECK(a.state == DM_DONE && a.runs == 1u && a.req == 0u, "state %u runs %u req %u", a.state, a.runs, a.req);
    for (unsigned g = 0; g < DM_GROUPS; g++) {
        CHECK(a.n[g] == 256u, "group %u: %u cases", g, a.n[g]);
        CHECK(a.bad[g] == 0u, "group %u: %u mismatches on a correct unit (first: g %u a %08x b %08x)", g, a.bad[g], a.bad_g, a.bad_a, a.bad_b);
    }
    CHECK(a.bad_g == 255u, "bad_g %u", a.bad_g);
    for (unsigned k = 0; k < DM_T_KINDS; k++) CHECK(a.t_min[k] > 0u && a.t_min[k] <= a.t_max[k] && a.t_max[k] < 65535u, "timing %u: %u ... %u", k, a.t_min[k], a.t_max[k]);
    CHECK(irq_bad == 0 && irq_depth == 0, "interrupt mask not paired (%d, %d)", irq_bad, irq_depth);
    printf("math_test: a correct unit - 4 x 256 cases, no mismatch; the largest |CORDIC - table Park| %u counts (the table's\n"
           "  1.41 deg step), |CORDIC - isqrt| %u counts\n", a.rot_dmax, a.vec_dmax);
    // the same cases every run
    run_one();
    CHECK(z_zmath.runs == 2u && z_zmath.rot_dmax == a.rot_dmax && z_zmath.vec_dmax == a.vec_dmax, "a second run differs");
    // 2. faults
    static const struct { int f; unsigned g; const char *what; } fl[] = {
        { 1, DM_G_UDIV, "unsigned division off by one" }, { 2, DM_G_SDIV, "signed division rounding down" },
        { 3, DM_G_ROT, "rotation the other way" }, { 4, DM_G_VEC, "vectoring without the gain" },
        { 5, DM_G_ROT, "rotation gain 1 % low" } };
    for (unsigned i = 0; i < sizeof(fl) / sizeof(fl[0]); i++) {
        fault = fl[i].f; run_one(); fault = 0;
        CHECK(z_zmath.state == DM_DONE && z_zmath.bad[fl[i].g] > 0u && z_zmath.bad_g == fl[i].g,
              "%s not found: bad %u, first group %u", fl[i].what, z_zmath.bad[fl[i].g], z_zmath.bad_g);
        for (unsigned g = 0; g < DM_GROUPS; g++) if (g != fl[i].g) CHECK(z_zmath.bad[g] == 0u, "%s: group %u blamed", fl[i].what, g);
        printf("  fault \"%s\": found, %u of 256 cases\n", fl[i].what, z_zmath.bad[fl[i].g]);
    }
    // two faults (unsigned division and rotation): the first mismatch is kept - the division's first edge case that
    // fails (0xFFFFFFFF / 0xFFFFFFFF), not a later one or the rotation's
    fault = 6; run_one(); fault = 0;
    CHECK(z_zmath.bad[DM_G_UDIV] > 0u && z_zmath.bad[DM_G_ROT] > 0u && z_zmath.bad_g == DM_G_UDIV
          && z_zmath.bad_a == 0xFFFFFFFFu && z_zmath.bad_b == 0xFFFFFFFFu,
          "two faults: first mismatch group %u inputs %08x / %08x", z_zmath.bad_g, z_zmath.bad_a, z_zmath.bad_b);
    printf("  two faults (division and rotation): both counted, the first mismatch kept (0xFFFFFFFF / 0xFFFFFFFF)\n");
    // 3. the protocol
    z_zmath.req = 1; diag_math_poll(0u);
    CHECK(z_zmath.state == DM_REFUSED && z_zmath.req == 0u, "not refused at the start (state %u)", z_zmath.state);
    uint8_t runs = z_zmath.runs;
    z_zmath.req = 1; diag_math_poll(1u); diag_math_poll(1u); diag_math_poll(0u);
    CHECK(z_zmath.state == DM_REFUSED && z_zmath.runs == runs, "not refused during the run (state %u)", z_zmath.state);
    diag_math_poll(1u);
    CHECK(z_zmath.state == DM_REFUSED, "a refused run restarted by itself");
    z_zmath.req = 1; int polls = 0;
    while (z_zmath.state != DM_DONE && polls < 40) { diag_math_poll(1u); polls++; }
    CHECK(polls == 17, "%d polls to DONE (want 1 + 16)", polls);
    CHECK(irq_bad == 0 && irq_depth == 0, "interrupt mask not paired (%d, %d)", irq_bad, irq_depth);
    printf("  protocol: req cleared at the start, 16 steps of 64 cases, refused when not at standstill at the start or during\n"
           "  the run, interrupts masked and restored in pairs, the same cases every run\n");
    if (failures) { printf("math_test: %d failures\n", failures); return 1; }
    printf("math_test: ALL OK (0 failures)\n");
    return 0;
}
