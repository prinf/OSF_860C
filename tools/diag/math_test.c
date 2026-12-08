// SPDX-License-Identifier: GPL-3.0-only
// M35 part 3: diag_math.c (the MATH unit's self-check) on the host, against a model of the unit.
// 1. A correct unit (exact division; the CORDIC as K x the exact rotation / magnitude, rounded): no mismatches - the
//    thresholds do not fire on the table Park's own error or the isqrt's rounding - and the largest differences shown.
// 2. A faulty unit, one fault at a time: each is found (mismatch count, first bad group).
// 3. The protocol: req cleared at the start, 16 polls to DONE, refused when not at standstill (at the start or during
//    the run), runs counted, interrupts masked and restored in pairs, the same cases every run; a stray step byte is
//    refused (review M35 r3).
// 4. Review M35 M1: the main loop's passes with a Save interleaved - the controller's 100 ms slot (the check's step)
//    and diag_task (one Save page per pass, 52 ms apart) in one pass, as main.c orders them, with the real
//    diag_math_poll / diag_math_page_ok and a model of the Save and of each part's time: never a step and a page in
//    one pass, every run and every Save finished; the longest pass printed.
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "diag_math.h"

diag_math_t z_zmath;
static int failures;
#define CHECK(c, ...) do { if (!(c)) { failures++; if (failures <= 20) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static const double K = 1.646760258121;
static int fault;                   // 0 none; 1 udiv off by one at a large dividend; 2 sdiv rounds toward -inf;
                                    // 3 rotation the other way; 4 vectoring without the gain; 5 rotation gain 1 % low
static uint32_t clock_v = 1000000u;
static int irq_depth, irq_bad;
static uint32_t save_phase;         // the Save model's phase (diag.c's diag_sv.phase)
uint32_t diag_save_running(void) { return save_phase != 0u; }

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
    // 3. the protocol (one: a stray step byte while running - refused, nothing counted)
    {
        diag_math_t keep = z_zmath;
        z_zmath.state = DM_RUNNING; z_zmath.step = 40u; z_zmath.req = 0; z_zmath.ran = 0;
        diag_math_poll(1u);
        CHECK(z_zmath.state == DM_REFUSED && z_zmath.runs == keep.runs && z_zmath.ran == 0u, "a stray step byte not refused (state %u)", z_zmath.state);
        for (unsigned g = 0; g < DM_GROUPS; g++) CHECK(z_zmath.n[g] == keep.n[g] && z_zmath.bad[g] == keep.bad[g], "a stray step counted in group %u", g);
        z_zmath.state = DM_DONE;
    }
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
    // the dormant path: no run, no request - diag_math_run not reached (nothing changes, no interrupt masked)
    {
        diag_math_t keep = z_zmath; int d0 = irq_depth; uint32_t c0 = clock_v;
        for (int i = 0; i < 10; i++) { diag_math_poll(1u); diag_math_poll(0u); }
        CHECK(memcmp(&keep, &z_zmath, sizeof keep) == 0 && irq_depth == d0 && clock_v == c0, "the dormant poll changed something");
    }
    // 4. review M35 M1: passes with a Save interleaved
    {
        // times in us: a pass without either 300; a step 4,500 (64 cases, PWM interrupts included, the reviewer's upper
        // estimate); a page 10,500 (the longest gap measured on the bike); the watchdog 15,260
        const uint32_t T_BASE = 300u, T_STEP = 4500u, T_PAGE = 10500u, T_WDT = 15260u, GAP_US = 52000u;
        uint32_t worst = 0, both = 0, waited = 0, pages_held = 0, runs_done = 0, saves_done = 0, scen = 0;
        uint32_t rs = 12345u;
        for (scen = 0; scen < 4000u; scen++) {
            uint64_t now = 0, last_ctl = 0, last_page = 0; uint8_t ctr = (uint8_t) (scen & 3u);
            uint32_t pages_left = 0, save_at, req_at, runs0 = z_zmath.runs;
            rs = rs * 1103515245u + 12345u; save_at = (rs >> 8) % 3000000u;           // a Save starts within 3 s
            rs = rs * 1103515245u + 12345u; req_at = (rs >> 8) % 3000000u;            // the hub writes req within 3 s
            uint32_t npages = 2u + (scen % 5u);                                         // 2 ... 6 pages
            int req_done = 0, save_started = 0, saved = 0;
            save_phase = 0; z_zmath.state = DM_IDLE; z_zmath.ran = 0;
            while (now < 8000000u) {
                uint32_t t = T_BASE, stepped = 0, paged = 0;
                if (!req_done && now >= req_at) { z_zmath.req = 1; req_done = 1; }
                // the controller every 25 ms; its slot 1 runs the check (ebike_app.c)
                if (now - last_ctl > 25000u) {
                    last_ctl = now;
                    if ((ctr++ & 3u) == 1u) {
                        uint8_t st0 = z_zmath.step, s0 = z_zmath.state;
                        diag_math_poll(1u);
                        if (z_zmath.ran) { stepped = 1; t += T_STEP; }
                        else if (s0 == DM_RUNNING && z_zmath.state == DM_RUNNING && z_zmath.step == st0) waited++;
                    }
                }
                // a Save starts at its time, between the controller and diag_task (the worst place: a pressed Save is
                // started from the frame in the controller, possibly in the pass of a step), its first page due at once
                if (!save_started && now >= save_at) { save_started = 1; save_phase = 1; pages_left = npages; last_page = now - GAP_US; }
                // diag_task: the gate, then a page every 52 ms while the Save runs
                if (!diag_math_page_ok()) { if (save_phase) pages_held++; }
                else if (save_phase) {
                    if (now - last_page >= GAP_US) { last_page = now; paged = 1; t += T_PAGE; if (--pages_left == 0u) { save_phase = 0; saved = 1; } }
                }
                if (stepped && paged) both++;
                if (t > worst) worst = t;
                now += t;
            }
            if (z_zmath.state == DM_DONE && z_zmath.runs != runs0) runs_done++;
            if (saved) saves_done++;
        }
        CHECK(both == 0u, "a check step and a Save page in one pass %u times", both);
        CHECK(worst < T_WDT, "the longest pass %u us against the watchdog's %u", worst, T_WDT);
        CHECK(runs_done == scen && saves_done == scen, "not finished: %u runs, %u Saves of %u", runs_done, saves_done, scen);
        CHECK(waited > 0u && pages_held > 0u, "the interleaving never happened (%u steps waited, %u pages held)", waited, pages_held);
        printf("  review M35 M1: %u scenarios of a Save (2 - 6 pages) and a run started at random times within 3 s: never a\n"
               "  step and a page in one pass; %u steps waited for a Save, %u Save passes held after a step; every run and\n"
               "  Save finished; the longest pass %u us (a page alone; a step 4,500 + a page 10,500 would be %u) against\n"
               "  the watchdog's %u\n", scen, waited, pages_held, worst, T_BASE + T_STEP + T_PAGE, T_WDT);
    }
    if (failures) { printf("math_test: %d failures\n", failures); return 1; }
    printf("math_test: ALL OK (0 failures)\n");
    return 0;
}
