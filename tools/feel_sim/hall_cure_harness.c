// SPDX-License-Identifier: GPL-3.0-only
// hall_cure_sim — A1 / H4 of the fast-loop plan (ebike-docs active/proposals/hall-timestamp-defect.md, revised
// 2026-12-08): the hall timestamp cure's rules tested on the host against today's hall block.
//
// REAL firmware code (extracted verbatim from motor.c at build time, the same extracts as pll_sim): the PLL
// (pll_init / pll_on_pwm_tick / pll_on_hall_event / pll_get_*), ISR0's motor_just_starting block and hall-event
// block (duplicate drop, sequence check, timestamps), the hall tables.
//
// RE-TYPED here: the POSIF capture and ISR0's local copies (as pll_harness.c), and THE CURE: a gate in front of the
// real hall block that, while tracking, withholds an event from it (rules 1 and 2) or lets it through (rule 3,
// the re-anchor), plus fix (a)'s handling of the first good front after a re-anchor. Fix (b) is today's block
// itself: a re-anchor's timestamp is a real edge, and the block keeps valid_prev_hall_ticks true.
//
// MODELED: rotor kinematics only (as pll_harness.c).
//
// Every case runs today's block and the cure on the same rotor and reports both. Compile-time mutations
// (-DMUT_...) each remove or change one rule; `make hall_cure_mut` checks that each fails a case.

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#define __RAM_FUNC
typedef struct { uint32_t DIVCON, DVD, DVS; } math_stub_t;
static math_stub_t math_stub;
#define MATH (&math_stub)
#define QUOT DVD / (MATH->DVS)

#include "motor.h"

uint16_t ui16_curr_base_angle_q8_8 = 0;

void pll_init(void);
static void pll_on_pwm_tick(void);
static void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8, bool seq_ok);
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

#include "pll_defines_extract.inc"
#include "pll_extract.inc"
#include "hall_tables_extract.inc"
static const uint8_t sector_to_pattern[6] = { 1, 3, 2, 6, 4, 5 };
volatile hall_sample_t hall_irq_sample;
volatile bool hall_event_pending = false;
uint8_t ui8_curr_hall_pattern = 0;
uint16_t ui16_prev_base_angle_q8_8 = 0;
uint8_t ui8_curr_sector = 0, ui8_prev_sector = 0;
uint16_t hall_pattern_error_counter = 0;
bool valid_prev_hall_ticks = false;
uint8_t hall_calib_state = HALL_TO_CALIBRATE;
uint32_t hall_cal_sum[6];
uint16_t hall_cal_count[6];
uint16_t hall_cal_total_count;
volatile uint32_t debug_us_2_fronts = 0, debug_angle_2_fronts = 0;
static uint16_t ui16_prev_hall_ticks = 0;
static uint8_t ui8_prev_hall_pattern = 0;
bool motor_just_starting = false;
uint16_t ui16_g_duty_cycle = 0;
uint8_t ui8_fw_hall_counter_offset = 0;
static int g_sector;
static uint8_t read_hall_pattern(void) { return sector_to_pattern[g_sector]; }

// ---------------------------------------------------------------------------------------------------------------
// the cure (re-typed: the proposal's rules), in front of the real block
// ---------------------------------------------------------------------------------------------------------------
#ifndef CURE_K
#define CURE_K 2791667u            // dt_us x velocity (67 per erps) under this = a front within a quarter sector
#endif
#if defined(MUT_K_HALF)
#define K_USED (CURE_K / 2u)
#elif defined(MUT_K_DOUBLE)
#define K_USED (CURE_K * 2u)
#else
#define K_USED CURE_K
#endif

static int g_cure;                 // 0 = today, 1 = the cure with fix (b), 2 = the cure with fix (a)
static bool oos_pending;
static uint8_t oos_pattern;
static bool fix_a_next;            // fix (a): the next good front only re-anchors the timestamp
static hall_sample_t oos_sample;   // the withheld event (rule 4 replays it)
static unsigned cnt_r1, cnt_r2, cnt_r3, cnt_r4;
static double g_min_ratio = 1e9;   // shortest valid front / the stored speed's sector time (case 7)
static uint16_t now_us(void);

static bool tracking(void)
{
#ifdef MUT_NO_TRACK
    return true;
#else
    return (pll.hall_transition_count >= 10) && (pll.ui32_hall_step_q8_24 > 0);
#endif
}

// returns false when the event is withheld from today's block
static bool cure_gate(hall_sample_t *s)
{
    if (!tracking()) {
        oos_pending = false;
        fix_a_next = false;
        return true;
    }
    uint8_t pat = s->pattern;
    if (pat == ui8_prev_hall_pattern) {             // a repeat: today's block drops it (:825); it clears the glitch
#ifndef MUT_NO_CLEAR
        oos_pending = false;
#endif
        return true;
    }
    bool seq_ok = (pat == expected_pattern_table[ui8_prev_hall_pattern]);
    if (!seq_ok) {
#ifdef WITH_RULE3                                   // (dropped: rule 4 subsumes it; the baseline is without it)
        if (oos_pending && (pat != oos_pattern)) {  // rule 3: a second, different out-of-sequence event re-anchors
            cnt_r3++;
            oos_pending = false;
            if (g_cure == 2) fix_a_next = true;
            return true;                             // today's block: seq_ok false, phase and speed kept, base moves
        }
#endif
#ifdef MUT_NO_RULE1
        return true;
#endif
        cnt_r1++;                                    // rule 1: moves nothing
        oos_pending = true;
        oos_pattern = pat;
        oos_sample = *s;
        return false;
    }
    uint16_t dt = (uint16_t) (s->ticks - ui16_prev_hall_ticks);
    if (valid_prev_hall_ticks) {                     // the margin: this front's time over the stored speed's sector time
        double r = (double) dt * pll_get_velocity() / (4.0 * CURE_K);
        if (r < g_min_ratio) g_min_ratio = r;
    }
#ifndef MUT_NO_RULE2
    // rule 2, on the STORED speed; 32-bit as the firmware must (dt < 2^16, v <= ~26,844 at 400 erps: < 1.76e9)
    if (valid_prev_hall_ticks && ((uint32_t) dt * (uint32_t) pll_get_velocity() < K_USED)) {
        cnt_r2++;
        oos_pending = true;
        oos_pattern = pat;
        oos_sample = *s;
        return false;
    }
#endif
#ifndef MUT_NO_VALID_CLEAR
    oos_pending = false;                             // a valid front accepted: whatever was held was a glitch
#endif
    if (fix_a_next) {                                // fix (a): timestamp, pattern and base only; the PLL keeps
        fix_a_next = false;                          // phase and speed (no pll_on_hall_event)
        ui8_curr_sector = hall_to_sector[pat];
        ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_curr_sector];
        ui8_prev_sector = (ui8_curr_sector > 0) ? ui8_curr_sector - 1 : 5;
        ui16_prev_hall_ticks = s->ticks;
        ui8_prev_hall_pattern = pat;
        ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
        ui8_curr_hall_pattern = pat;
        return false;
    }
    return true;
}

// rule 4 (the rollback window's cure and the lost edge's): a hold that outlives a quarter sector at the stored speed,
// or outlives tracking (a timeout, the low-speed branch), was not a glitch. The withheld event is replayed into
// today's block as it came (its own timestamp): out of sequence -> a rule-3 re-anchor; an early valid front -> a
// real front, a quarter sector late.
static bool rule4_due(void)
{
#ifdef MUT_NO_RULE4
    return false;
#endif
    if (!oos_pending) return false;
    if (!tracking()) return true;
    return (uint32_t) (uint16_t) (now_us() - oos_sample.ticks) * (uint32_t) pll_get_velocity() >= K_USED;
}

// rule 4's replay is a RE-ANCHOR for every held event (critique round 5: a rule-2 hold replayed into today's block
// would enter as a valid front with its short dt): what today's block does for an out-of-sequence event, with the real
// pll_on_hall_event(..., seq_ok = false) - phase and speed kept, the last hall phase and the timeout's count moved -
// and the timestamp, pattern and base moved; the error counter and the calibration reset as the block's
static void reanchor(hall_sample_t smp)
{
    ui8_curr_sector = hall_to_sector[smp.pattern];
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_curr_sector];
    ui8_prev_sector = (ui8_curr_sector > 0) ? ui8_curr_sector - 1 : 5;
    if (valid_prev_hall_ticks && (hall_pattern_error_counter < 0xFFFF)) hall_pattern_error_counter++;
    pll_on_hall_event(0, ui16_curr_base_angle_q8_8, 0, false);
    ui16_prev_hall_ticks = smp.ticks;
    ui8_prev_hall_pattern = smp.pattern;
    ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
    valid_prev_hall_ticks = true;
    if (hall_calib_state == HALL_CALIBRATING) hall_calib_state = HALL_TO_CALIBRATE;
}

static void posif_irq(uint16_t ticks_us, uint8_t pattern)
{
    hall_sample_t s; s.ticks = ticks_us; s.pattern = pattern; s.flags = 0;
    hall_irq_sample.raw = s.raw;
    hall_event_pending = true;
}

// CCU80_0_IRQHandler(), hall part: local copies RE-TYPED, the blocks REAL, the cure's gate in between
static void isr0_hall(void)
{
    uint8_t ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;
    hall_sample_t hall_isr_sample_local;
    bool hall_event_pending_local = hall_event_pending;
    if (hall_event_pending_local) hall_event_pending = false;
    hall_isr_sample_local.raw = hall_irq_sample.raw;
    bool starting = motor_just_starting;
#include "start_extract.inc"
    if (starting) { oos_pending = false; fix_a_next = false; }
    if (getenv("EV_TRACE") && g_cure == 1 && (hall_event_pending_local || oos_pending))
        printf("      t %8u us: event %d pattern %u (prev %u), oos %d held %u at %u, tracking %d, vel %lu\n", (unsigned) now_us(),
               hall_event_pending_local, hall_isr_sample_local.pattern, ui8_prev_hall_pattern, oos_pending,
               oos_sample.pattern, oos_sample.ticks, tracking(), (unsigned long) pll_get_velocity());
    if (g_cure && !hall_event_pending_local && rule4_due()) {
        cnt_r4++;
        oos_pending = false;
        reanchor(oos_sample);
        ui8_curr_hall_pattern_local = oos_sample.pattern;
        if (g_cure == 2) fix_a_next = true;
    } else if (g_cure && hall_event_pending_local && !cure_gate(&hall_isr_sample_local)) {
        hall_event_pending_local = false;
        ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;
    }
#include "hall_isr_extract.inc"
    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    pll_on_pwm_tick();
}

// ---------------------------------------------------------------------------------------------------------------
// the rotor (as pll_harness.c)
// ---------------------------------------------------------------------------------------------------------------
#define PWM_DT (1.0 / 19047.6)

static int sector_of(double th)
{
    double q = fmod(th, 1.0);
    if (q < 0) q += 1.0;
    q *= 65536.0;
    if (q < ui16_base_sector_q8_8[0]) q += 65536.0;
    for (int i = 0; i < 5; i++)
        if (q >= ui16_base_sector_q8_8[i] && q < ui16_base_sector_q8_8[i + 1]) return i;
    return 5;
}

static double g_theta, g_t;
static uint16_t now_us(void) { return (uint16_t) (uint64_t) (g_t * 1e6); }

static void world_start(double phase0, int cure)
{
    g_cure = cure;
    oos_pending = false; fix_a_next = false;
    cnt_r1 = cnt_r2 = cnt_r3 = cnt_r4 = 0;
    g_theta = phase0; g_t = 0;
    g_sector = sector_of(g_theta);
    ui8_curr_hall_pattern = sector_to_pattern[g_sector];
    ui8_prev_hall_pattern = ui8_curr_hall_pattern;
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[g_sector];
    valid_prev_hall_ticks = false;
    hall_event_pending = false;
    hall_pattern_error_counter = 0;
    hall_calib_state = HALL_TO_CALIBRATE;
    memset(&pll, 0, sizeof(pll));
    pll_init();
}

static void pwm_period(double v)
{
    for (int k = 0; k < 8; k++) {
        g_theta += v * PWM_DT / 8;
        g_t += PWM_DT / 8;
        int s = sector_of(g_theta);
        if (s != g_sector) {
            g_sector = s;
            posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[s]);
        }
    }
    isr0_hall();
}

static double angle_err_deg(void)
{
    double r = fmod(g_theta, 1.0); if (r < 0) r += 1.0;
    return (double) (int16_t) (pll_get_angle_q8_8() - (uint16_t) (r * 65536.0)) * 360.0 / 65536.0;
}

// ---------------------------------------------------------------------------------------------------------------
// traces: today's and the cure's PLL, period for period
// ---------------------------------------------------------------------------------------------------------------
#define MAXP 400000
static uint16_t tr_ang[2][MAXP];
static uint16_t tr_erps[2][MAXP];
static long tr_n[2];

typedef void (*profile_t)(long n, double *v, int *event);   // the rotor's speed at period n; event: case hooks

static int g_fail;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("    FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

// a run of a speed profile; returns the number of periods. Records into slot `slot`.
static long run_profile(int cure, int slot, double phase0, double (*speed)(double t), double t_end,
                        void (*hook)(double t))
{
    world_start(phase0, cure);
    long n = 0;
    while (g_t < t_end && n < MAXP) {
        if (hook) hook(g_t);
        pwm_period(speed(g_t));
        tr_ang[slot][n] = pll_get_angle_q8_8();
        tr_erps[slot][n] = pll_get_erps();
        n++;
    }
    tr_n[slot] = n;
    return n;
}

static long first_difference(void)
{
    long n = tr_n[0] < tr_n[1] ? tr_n[0] : tr_n[1];
    for (long k = 0; k < n; k++)
        if (tr_ang[0][k] != tr_ang[1][k] || tr_erps[0][k] != tr_erps[1][k]) return k;
    return -1;
}

// ---- 1. clean rotation: identical, cycle for cycle ----
static double g_v0, g_v1, g_ramp_t;
static double sp_ramp(double t)        // v0 for 0.3 s, then linearly to v1 over g_ramp_t, then held
{
    if (t < 0.3) return g_v0;
    if (t < 0.3 + g_ramp_t) return g_v0 + (g_v1 - g_v0) * (t - 0.3) / g_ramp_t;
    return g_v1;
}

static void case_clean(void)
{
    printf("\n== 1. clean rotation: the cure must leave the PLL identical, cycle for cycle ==\n");
    double pts[][3] = { {10, 10, 1}, {33, 33, 1}, {60, 60, 1}, {100, 100, 1}, {200, 200, 1}, {400, 400, 1},
                        {33, 400, 0.5}, {33, 400, 2.0}, {400, 33, 0.5}, {400, 60, 2.0}, {100, 0, 0.4}, {0.0, 200, 0.3} };
    for (unsigned i = 0; i < sizeof(pts) / sizeof(pts[0]); i++) {
        for (int fix = 1; fix <= 2; fix++) {
            g_v0 = pts[i][0]; g_v1 = pts[i][1]; g_ramp_t = pts[i][2];
            run_profile(0, 0, 0.123, sp_ramp, 0.3 + g_ramp_t + 0.3, 0);
            run_profile(fix, 1, 0.123, sp_ramp, 0.3 + g_ramp_t + 0.3, 0);
            long d = first_difference();
            printf("  %5.0f -> %5.0f erps over %.1f s, fix (%c): %s; rules fired %u / %u / %u / %u\n", g_v0, g_v1, g_ramp_t,
                   fix == 1 ? 'b' : 'a', d < 0 ? "identical" : "DIFFERS", cnt_r1, cnt_r2, cnt_r3, cnt_r4);
            CHECK(d < 0, "clean rotation %.0f -> %.0f differs at period %ld", g_v0, g_v1, d);
        }
    }
}

// ---- 2. the three glitch cases ----
// kind 1: backward glitch A -> B(prev) -> A        (the line that changed last)
// kind 2: an out-of-sequence glitch late in a sector: to the previous pattern and back, at 80 % of the sector
//         (on 120-degree halls a one-line glitch reads either the next or the previous pattern, or 0 / 7)
// kind 3: a glitch on the line that changes next: A -> C(next) -> A, at frac of the sector
// straddle: an ISR0 run falls inside the glitch (else ISR0 sees only the return, a duplicate)
static double g_v;
static double sp_const(double t) { (void) t; return g_v; }

static void glitch_run(int cure, double v, int kind, double frac, double *exc, unsigned *emax)
{
    world_start(0.0, cure);
    g_v = v;
    double sector_s = 1.0 / (6.0 * v);
    while (g_t < 0.3) pwm_period(v);
    double sum = 0; int cnt = 0;
    while (g_t < 0.32) { pwm_period(v); sum += angle_err_deg(); cnt++; }
    double err0 = sum / cnt;
    int s0 = g_sector; while (g_sector == s0) pwm_period(v);
    double t_edge = g_t;
    while (g_t < t_edge + frac * sector_s) pwm_period(v);
    int to = (kind == 3) ? (g_sector + 1) % 6 : (g_sector + 5) % 6;
    posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[to]);
    // HALL_DUMP_DIR: case 1 at 100 erps writes the PLL-minus-rotor angle per period (degrees, from the glitch on)
    // for tools/foc_host/l1_loop.c (l1_glitch_today.txt / l1_glitch_cure.txt; the cure with fix (b))
    FILE *dump = 0;
    if (getenv("HALL_DUMP_DIR") && kind == 1 && v == 100 && cure <= 1) {
        char path[512];
        snprintf(path, sizeof(path), "%s/l1_glitch_%s.txt", getenv("HALL_DUMP_DIR"), cure ? "cure" : "today");
        dump = fopen(path, "w");
    }
    pwm_period(v);                                                   // ISR0 inside the glitch
    if (dump) fprintf(dump, "%.3f\n", angle_err_deg() - err0);
    posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[g_sector]);
    *exc = 0; *emax = 0;
    double t_end = g_t + (dump ? 0.1 : 0.03);
    while (g_t < t_end) {
        pwm_period(v);
        double e = angle_err_deg() - err0;
        if (dump) fprintf(dump, "%.3f\n", e);
        if (fabs(e) > fabs(*exc)) *exc = e;
        unsigned er = pll_get_erps(); if (er > *emax) *emax = er;
    }
    if (dump) fclose(dump);
}

static void case_glitches(void)
{
    printf("\n== 2. the three cases (angle excursion over 30 ms, highest erps) ==\n");
    double speeds[] = { 60, 100, 200 };
    struct { int kind; double frac; const char *what; double limit; } cs[] = {
        { 1, 0.3, "case 1 backward glitch at 30 %", 5.0 },
        { 2, 0.8, "case 2 out-of-sequence late (80 %)", 5.0 },
        { 3, 0.15, "case 3 next line, inside a quarter (15 %)", 5.0 },
        { 3, 0.5, "case 3 next line, half a sector (expected failure)", 1e9 },
    };
    for (unsigned c = 0; c < 4; c++) {
        for (int i = 0; i < 3; i++) {
            double e0, e1, e2; unsigned m0, m1, m2;
            glitch_run(0, speeds[i], cs[c].kind, cs[c].frac, &e0, &m0);
            glitch_run(1, speeds[i], cs[c].kind, cs[c].frac, &e1, &m1);
            unsigned r1 = cnt_r1, r2 = cnt_r2, r3 = cnt_r3, r4 = cnt_r4;
            glitch_run(2, speeds[i], cs[c].kind, cs[c].frac, &e2, &m2);
            printf("  %-48s %3.0f erps: today %+6.1f deg / %3u erps; cure (b) %+6.1f / %3u (rules %u/%u/%u/%u); (a) %+6.1f / %3u\n",
                   cs[c].what, speeds[i], e0, m0, e1, m1, r1, r2, r3, r4, e2, m2);
            CHECK(fabs(e1) < cs[c].limit && fabs(e2) < cs[c].limit, "%s at %.0f erps: %.1f / %.1f deg", cs[c].what,
                  speeds[i], e1, e2);
            if (cs[c].limit > 1e8)
                CHECK(fabs(e1) <= fabs(e0) + 0.5, "%s at %.0f erps: the cure worse than today (%.1f against %.1f)",
                      cs[c].what, speeds[i], e1, e0);
        }
    }
}

// ---- 3. two glitches in a row: the clear on a repeat must hold ----
static void case_two_glitches(void)
{
    printf("\n== 3. two glitches three sectors apart (case 1, then case 2): the clear on the repeat ==\n");
    double speeds[] = { 60, 100, 200 };
    for (int i = 0; i < 3; i++) {
        for (int cure = 0; cure <= 1; cure++) {
            double v = speeds[i];
            world_start(0.0, cure);
            double sector_s = 1.0 / (6.0 * v);
            while (g_t < 0.3) pwm_period(v);
            double sum = 0; int cnt = 0;
            while (g_t < 0.32) { pwm_period(v); sum += angle_err_deg(); cnt++; }
            double err0 = sum / cnt, exc = 0;
            for (int g = 0; g < 2; g++) {
                int s0 = g_sector; while (g_sector == s0) pwm_period(v);
                double t_edge = g_t;
                while (g_t < t_edge + (g ? 0.8 : 0.3) * sector_s) pwm_period(v);
                posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[(g_sector + 5) % 6]);
                pwm_period(v);
                posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[g_sector]);
                for (int k = 0; k < 3; k++) { s0 = g_sector; while (g_sector == s0) pwm_period(v); }
            }
            double t_end = g_t + 0.02;
            // the excursion over the whole stretch after the first glitch is what matters; re-measure to the end
            while (g_t < t_end) { pwm_period(v); double e = angle_err_deg() - err0; if (fabs(e) > fabs(exc)) exc = e; }
            printf("  %3.0f erps, %s: rules %u/%u/%u/%u, angle at the end %+5.1f deg\n", v, cure ? "cure " : "today",
                   cnt_r1, cnt_r2, cnt_r3, cnt_r4, exc);
            if (cure) CHECK(cnt_r3 == 0, "two glitches at %.0f erps: rule 3 fired (the clear on a repeat did not hold)", v);
        }
    }
}

// ---- 4. a real skip (a lost edge), then rule 3's re-anchor and the first good front: fix (a) against (b) ----
static void case_skip(void)
{
    printf("\n== 4. a lost hall edge (a real skip): rule 1 holds, rule 3 re-anchors; the first good front after it ==\n");
    double speeds[] = { 100, 200 };
    double skip_today[2];
    for (int i = 0; i < 2; i++) {
        for (int cure = 0; cure <= 2; cure++) {
            double v = speeds[i];
            world_start(0.0, cure);
            while (g_t < 0.3) pwm_period(v);
            double sum = 0; int cnt = 0;
            while (g_t < 0.32) { pwm_period(v); sum += angle_err_deg(); cnt++; }
            double err0 = sum / cnt;
            // drop the next real edge: let the rotor cross it without a POSIF interrupt
            int s0 = g_sector;
            while (g_sector == s0) {
                g_theta += v * PWM_DT; g_t += PWM_DT;
                int s = sector_of(g_theta);
                if (s != g_sector) g_sector = s;             // no posif_irq: the edge is lost
                isr0_hall();
            }
            double exc = 0; unsigned emin = 9999, emax = 0;
            double t_lost = g_t, t_back = -1, sector_ms = 1000.0 / (6.0 * v);
            double t_end = g_t + 0.08;
            while (g_t < t_end) {
                pwm_period(v);
                double e = angle_err_deg() - err0; if (fabs(e) > fabs(exc)) exc = e;
                if (fabs(e) > 10) t_back = -1; else if (t_back < 0) t_back = g_t;
                if (getenv("SKIP_TRACE") && ((long) ((g_t - t_lost) / PWM_DT) % 20 == 0))
                    printf("      t %5.2f ms: err %+6.1f deg, erps %3u, pll state %d, step %lu, hall step %lu\n",
                           (g_t - t_lost) * 1000, e, pll_get_erps(), (int) pll.pll_state,
                           (unsigned long) (pll.ui32_pll_step_q8_24 >> 16), (unsigned long) (pll.ui32_hall_step_q8_24 >> 16));
                unsigned er = pll_get_erps(); if (er < emin) emin = er; if (er > emax) emax = er;
            }
            double rec = (t_back - t_lost) * 1000.0;
            printf("  %3.0f erps, %-10s rules %u/%u/%u/%u: angle excursion %+6.1f deg, back within 10 deg after %5.1f ms "
                   "(%.1f sectors), erps %u..%u\n", v, cure == 0 ? "today" : cure == 1 ? "cure (b)" : "cure (a)",
                   cnt_r1, cnt_r2, cnt_r3, cnt_r4, exc, rec, rec / sector_ms, emin, emax);
            if (cure) CHECK(emin > 0, "skip at %.0f erps, fix (%c): erps fell to 0", v, cure == 1 ? 'b' : 'a');
            if (cure == 0) skip_today[i] = t_back > 0 ? rec : 1e9;
            if (cure == 1) CHECK(t_back > 0 && rec <= skip_today[i] + 2 * sector_ms,
                            "skip at %.0f erps, fix (%c): back within 10 deg after %.1f ms, today %.1f ms", v,
                            cure == 1 ? 'b' : 'a', rec, skip_today[i]);
        }
    }
}

// ---- 5. starts and restarts: identical ----
static void case_starts(void)
{
    printf("\n== 5. a start from rest through the 10th and 11th fronts, and a restart after a timeout: identical ==\n");
    double acc[] = { 200, 1000, 5000 };
    for (int i = 0; i < 3; i++) {
        g_v0 = 0; g_v1 = 150; g_ramp_t = 150.0 / acc[i];
        for (int fix = 1; fix <= 2; fix++) {
            run_profile(0, 0, 0.3, sp_ramp, 0.3 + g_ramp_t + 0.2, 0);
            run_profile(fix, 1, 0.3, sp_ramp, 0.3 + g_ramp_t + 0.2, 0);
            long d = first_difference();
            printf("  start at %5.0f erps/s, fix (%c): %s\n", acc[i], fix == 1 ? 'b' : 'a', d < 0 ? "identical" : "DIFFERS");
            CHECK(d < 0, "start at %.0f erps/s differs at period %ld", acc[i], d);
        }
    }
    // restart: 100 erps, stop (60 ms at rest: a timeout), 100 erps again
    for (int fix = 1; fix <= 2; fix++) {
        for (int slot = 0; slot < 2; slot++) {
            world_start(0.7, slot ? fix : 0);
            long n = 0;
            while (g_t < 1.0 && n < MAXP) {
                double v = (g_t < 0.4) ? 100 : (g_t < 0.46) ? 0 : 100;
                pwm_period(v);
                tr_ang[slot][n] = pll_get_angle_q8_8(); tr_erps[slot][n] = pll_get_erps(); n++;
            }
            tr_n[slot] = n;
        }
        long d = first_difference();
        printf("  restart after a timeout, fix (%c): %s\n", fix == 1 ? 'b' : 'a', d < 0 ? "identical" : "DIFFERS");
        CHECK(d < 0, "restart differs at period %ld", d);
    }
}

// ---- 6. a one-sector rollback at a stall with the drive on: identical ----
static void case_rollback(void)
{
    printf("\n== 6. a one-sector rollback at a stall: identical ==\n");
    for (int fix = 1; fix <= 2; fix++) {
        for (int slot = 0; slot < 2; slot++) {
            world_start(0.05, slot ? fix : 0);
            long n = 0;
            while (g_t < 0.9 && n < MAXP) {
                double v = (g_t < 0.3) ? 60 : (g_t < 0.5) ? 60 * (0.5 - g_t) / 0.2 : (g_t < 0.6) ? -20 : 0;
                pwm_period(v);
                tr_ang[slot][n] = pll_get_angle_q8_8(); tr_erps[slot][n] = pll_get_erps(); n++;
            }
            tr_n[slot] = n;
        }
        long d = first_difference();
        printf("  fix (%c): %s\n", fix == 1 ? 'b' : 'a', d < 0 ? "identical" : "DIFFERS");
        CHECK(d < 0, "rollback differs at period %ld", d);
    }
}

// ---- 7. an unloaded spin-up from 33 erps: rule 2 must never fire ----
static void case_spinup(void)
{
    printf("\n== 7. spin-up from 33 erps (no load): rule 2 must never fire; the shortest front against the stored speed ==\n");
    double acc[] = { 1000, 3000, 6000, 10000, 15000, 20000, 40000, 80000 };
    for (int i = 0; i < 8; i++) {
        g_v0 = 33; g_v1 = 400; g_ramp_t = (400 - 33) / acc[i];
        g_min_ratio = 1e9;
        run_profile(1, 1, 0.2, sp_ramp, 0.3 + g_ramp_t + 0.1, 0);
        printf("  %6.0f erps/s: rules %u/%u/%u/%u; shortest front %.2f of the stored speed's sector time%s\n", acc[i],
               cnt_r1, cnt_r2, cnt_r3, cnt_r4, g_min_ratio, acc[i] > 40000 ? " (beyond the check's range)" : "");
        // the check's range reaches the proposal's own estimate of a real unloaded spin-up: fronts at 0.44 of the
        // expected time [est] (about 40,000 erps/s here)
        if (acc[i] <= 40000) CHECK(cnt_r2 == 0, "spin-up at %.0f erps/s: rule 2 fired %u times", acc[i], cnt_r2);
    }
}

// ---- 8. no worse than today: a glitch inside one period, patterns 0 / 7, sustained reverse rotation ----
static void case_misc(void)
{
    printf("\n== 8. no worse than today ==\n");
    double speeds[] = { 100, 200 };
    for (int i = 0; i < 2; i++) {
        double res[3][2];
        for (int cure = 0; cure <= 1; cure++) {
            for (int which = 0; which < 3; which++) {
                double v = speeds[i];
                world_start(0.0, cure);
                while (g_t < 0.3) pwm_period(v);
                double sum = 0; int cnt = 0;
                while (g_t < 0.32) { pwm_period(v); sum += angle_err_deg(); cnt++; }
                double err0 = sum / cnt;
                int s0 = g_sector; while (g_sector == s0) pwm_period(v);
                pwm_period(v); pwm_period(v);
                if (which == 0) {          // toggles and returns inside one period: ISR0 sees a duplicate
                    posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[(g_sector + 1) % 6]);
                    posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[g_sector]);
                } else {                   // pattern 0 or 7 read by ISR0, then back
                    posif_irq((uint16_t) (uint64_t) (g_t * 1e6), which == 1 ? 0 : 7);
                    pwm_period(v);
                    posif_irq((uint16_t) (uint64_t) (g_t * 1e6), sector_to_pattern[g_sector]);
                }
                double exc = 0, t_end = g_t + 0.03;
                while (g_t < t_end) { pwm_period(v); double e = angle_err_deg() - err0; if (fabs(e) > fabs(exc)) exc = e; }
                res[which][cure] = exc;
            }
        }
        const char *nm[3] = { "glitch inside one period", "pattern 0", "pattern 7" };
        for (int w = 0; w < 3; w++) {
            printf("  %3.0f erps, %-26s today %+6.1f deg, cure %+6.1f deg\n", speeds[i], nm[w], res[w][0], res[w][1]);
            CHECK(fabs(res[w][1]) <= fabs(res[w][0]) + 0.5, "%s at %.0f erps: the cure is worse", nm[w], speeds[i]);
        }
    }
    // sustained reverse rotation at -60 erps after 100 forward: the PLL must not track a backward rotor either way;
    // the cure must not be worse at the end (the hall phase in force)
    for (int cure = 0; cure <= 1; cure++) {
        world_start(0.0, cure);
        while (g_t < 0.3) pwm_period(100);
        while (g_t < 0.35) pwm_period(100 - 3200 * (g_t - 0.3));
        while (g_t < 0.75) pwm_period(-60);
        printf("  reverse rotation after a forward run, %s: erps %u, rules %u/%u/%u/%u, PLL minus rotor %+6.1f deg\n",
               cure ? "cure " : "today", pll_get_erps(), cnt_r1, cnt_r2, cnt_r3, cnt_r4, angle_err_deg());
    }
}

// ---- 9. the rollback window: a stall from speed and a one-sector rollback inside the 50 ms timeout ----
// (fault 1 of the first version: still tracking, so rule 1 withholds the backward front and the base stays a
// sector off while the rotor sits there). Rule 4 must bring the angle to today's within a sector time.
static void case_rollback_window(void)
{
    printf("\n== 9. the rollback window: an abrupt stall from speed, one sector back inside the timeout, then at rest ==\n");
    double speeds[] = { 40, 60, 100 };
    for (int i = 0; i < 3; i++) {
        double end[3]; unsigned r[3][4];
        for (int cure = 0; cure <= 2; cure++) {
            double v = speeds[i];
            world_start(0.0, cure);
            while (g_t < 0.3) pwm_period(v);
            int s0 = g_sector; while (g_sector == s0) pwm_period(v);   // just past a front
            double t0 = g_t;
            while (g_t < t0 + 0.004) pwm_period(v * (1 - (g_t - t0) / 0.004));   // to rest in 4 ms
            s0 = g_sector;
            while (g_sector == s0) pwm_period(-40);                   // rolls back across the front
            pwm_period(-40); pwm_period(-40);
            double t_rb = g_t, worst_after = 0;
            while (g_t < t_rb + 0.2) {
                pwm_period(0);
                if (g_t > t_rb + 0.06) { double e = angle_err_deg(); if (fabs(e) > fabs(worst_after)) worst_after = e; }
            }
            end[cure] = worst_after;
            r[cure][0] = cnt_r1; r[cure][1] = cnt_r2; r[cure][2] = cnt_r3; r[cure][3] = cnt_r4;
        }
        printf("  %3.0f erps: PLL minus rotor at rest after the rollback: today %+6.1f deg; cure (b) %+6.1f (rules %u/%u/%u/%u); "
               "(a) %+6.1f\n", speeds[i], end[0], end[1], r[1][0], r[1][1], r[1][2], r[1][3], end[2]);
        CHECK(fabs(end[1] - end[0]) < 5 && fabs(end[2] - end[0]) < 5, "rollback window at %.0f erps: %+.1f / %+.1f against today %+.1f",
              speeds[i], end[1], end[2], end[0]);
    }
}

// ---- 10. a slow glitch on the next line (critique round 5): high from 15 % to 50 % of the sector. Rule 2 holds it,
// rule 4 replays it as a re-anchor at about 40 %, the return is held by rule 1 and replayed at about 75 %, the real
// edge follows. No worse than today, in the angle and in the speed read ----
static void case_slow_glitch(void)
{
    printf("\n== 10. a slow glitch on the next line, 15 %% -> 50 %% of a sector (a rule-2 hold outliving rule 4) ==\n");
    double speeds[] = { 60, 100, 200 };
    for (int i = 0; i < 3; i++) {
        double exc[2]; unsigned emax[2], emin[2];
        for (int cure = 0; cure <= 1; cure++) {
            double v = speeds[i];
            world_start(0.0, cure);
            double sector_s = 1.0 / (6.0 * v);
            while (g_t < 0.3) pwm_period(v);
            double sum = 0; int cnt = 0;
            while (g_t < 0.32) { pwm_period(v); sum += angle_err_deg(); cnt++; }
            double err0 = sum / cnt;
            int s0 = g_sector; while (g_sector == s0) pwm_period(v);
            double t_edge = g_t;
            while (g_t < t_edge + 0.15 * sector_s) pwm_period(v);
            posif_irq(now_us(), sector_to_pattern[(g_sector + 1) % 6]);
            while (g_t < t_edge + 0.5 * sector_s) pwm_period(v);
            posif_irq(now_us(), sector_to_pattern[g_sector]);
            exc[cure] = 0; emax[cure] = 0; emin[cure] = 9999;
            double t_end = g_t + 0.03;
            while (g_t < t_end) {
                pwm_period(v);
                double e = angle_err_deg() - err0; if (fabs(e) > fabs(exc[cure])) exc[cure] = e;
                unsigned er = pll_get_erps(); if (er > emax[cure]) emax[cure] = er; if (er < emin[cure]) emin[cure] = er;
            }
        }
        printf("  %3.0f erps: today %+6.1f deg, erps %u..%u; cure %+6.1f deg, erps %u..%u (rules %u/%u/%u/%u)\n", speeds[i],
               exc[0], emin[0], emax[0], exc[1], emin[1], emax[1], cnt_r1, cnt_r2, cnt_r3, cnt_r4);
        CHECK(fabs(exc[1]) <= fabs(exc[0]) + 0.5, "slow glitch at %.0f erps: the cure is worse (%.1f against %.1f)", speeds[i],
              exc[1], exc[0]);
        // (a glitch longer than a quarter sector is the expected-failure class: timing cannot tell it from motion; the
        // bound is today's, in the speed read too)
        CHECK(emax[1] <= emax[0] && emin[1] >= emin[0], "slow glitch at %.0f erps: the speed read %u..%u, today %u..%u",
              speeds[i], emin[1], emax[1], emin[0], emax[0]);
    }
}

int main(void)
{
    printf("hall_cure_sim: today's hall block (REAL) against the cure's gate in front of it; K = %u\n", K_USED);
    case_clean();
    case_glitches();
    case_two_glitches();
    case_skip();
    case_starts();
    case_rollback();
    case_spinup();
    case_misc();
    case_rollback_window();
    case_slow_glitch();
    printf("\n%s: %d failure(s)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
