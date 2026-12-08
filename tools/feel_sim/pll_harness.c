// SPDX-License-Identifier: GPL-3.0-only
// pll_sim — the hall PLL of motor.c around a rotor stop and around a hall glitch
// (2026-10-04 rider-feel bug hunt, findings 11 "erps latches after a fast stop" and
// 15 "rejected hall event still moves the timestamp"; re-run for the 2026-10-06 fixes)
//
// REAL firmware code under test (extracted verbatim from motor.c at build time):
// the PLL defines and pll_init() / pll_on_pwm_tick() / pll_on_hall_event() /
// pll_get_erps() / pll_get_velocity(), the hall-event part of CCU80_0_IRQHandler()
// (from the duplicate-drop comment to the end of the "new hall front" block:
// duplicate drop, sequence check, timestamps, calibration bookkeeping), and the hall tables (expected_pattern_table,
// hall_to_sector, ui16_base_sector_q8_8, hall_sample_t). HALL_* states from motor.h.
//
// RE-TYPED here: the POSIF hall interrupt (timestamp + pattern + pending flag, 3 lines)
// and the ISR0 lines around the extracted block (local copies, pll_on_pwm_tick()).
//
// MODELED: rotor kinematics only — a rotor turning at a steady speed, then
// decelerating to rest either at a constant rate (the rotor tracking the duty
// ramp-down under regenerative braking) or exponentially (duty already 0, the
// windings shorted through the zero vector). No electrical model.

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#define __RAM_FUNC
// MATH divider: the firmware loads DVD/DVS and later reads QUOT
typedef struct { uint32_t DIVCON, DVD, DVS; } math_stub_t;
static math_stub_t math_stub;
#define MATH (&math_stub)
#define QUOT DVD / (MATH->DVS)

#include "motor.h"

uint16_t ui16_curr_base_angle_q8_8 = 0;

void pll_init(void);
static void pll_on_pwm_tick(void);        // static in motor.c since M6 (2026-12-04)
static void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8, bool seq_ok);
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

#include "pll_defines_extract.inc"
#include "pll_extract.inc"

// hall tables and the sample type, extracted from motor.c (base angles: defaults, before hall calibration)
#include "hall_tables_extract.inc"
static const uint8_t sector_to_pattern[6] = { 1, 3, 2, 6, 4, 5 };   // sequence 1,3,2,6,4,5 for sectors 0..5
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
static uint16_t ui16_prev_hall_ticks = 0;   // statics of CCU80_0_IRQHandler()
static uint8_t ui8_prev_hall_pattern = 0;
// motor_just_starting block (extracted, 2026-11-04): its globals and the GPIO hall read
bool motor_just_starting = false;
uint16_t ui16_g_duty_cycle = 0;
uint8_t ui8_fw_hall_counter_offset = 0;
static int g_sector;
static uint8_t read_hall_pattern(void) { return sector_to_pattern[g_sector]; }
static int g_unseed = -1;   // >= 0: put this stale pattern back after the block (models 0d5d7ba, no reseed)

// POSIF0_0_IRQHandler(), RE-TYPED (motor.c): timestamp + pattern, then the pending flag
static void posif_irq(uint16_t ticks_us, uint8_t pattern)
{
    hall_sample_t s; s.ticks = ticks_us; s.pattern = pattern; s.flags = 0;
    hall_irq_sample.raw = s.raw;
    hall_event_pending = true;
}

// CCU80_0_IRQHandler(), hall part: local copies RE-TYPED, the block itself REAL
static void isr0_hall(void)
{
    uint8_t ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;
    hall_sample_t hall_isr_sample_local;
    bool hall_event_pending_local = hall_event_pending;
    if (hall_event_pending_local) hall_event_pending = false;
    hall_isr_sample_local.raw = hall_irq_sample.raw;
#include "start_extract.inc"
    if (g_unseed >= 0) { ui8_prev_hall_pattern = (uint8_t)g_unseed; g_unseed = -1; }
#include "hall_isr_extract.inc"
    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    pll_on_pwm_tick();
}

#define PWM_DT (1.0 / 19047.6)

// sector of an angle (fraction of an electrical revolution), default sector edges
static int sector_of(double th)
{
    double q = fmod(th, 1.0) * 65536.0;
    if (q < ui16_base_sector_q8_8[0]) q += 65536.0;
    for (int i = 0; i < 5; i++)
        if (q >= ui16_base_sector_q8_8[i] && q < ui16_base_sector_q8_8[i + 1]) return i;
    return 5;
}

static double g_theta, g_t;

static void world_start(double phase0)
{
    g_theta = phase0; g_t = 0;
    g_sector = sector_of(g_theta);
    // motor_just_starting branch of ISR0: base angle of the current sector, pll_init()
    ui8_curr_hall_pattern = sector_to_pattern[g_sector];
    ui8_prev_hall_pattern = ui8_curr_hall_pattern;   // hall events are tracked while PWM is off too
    ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[g_sector];
    valid_prev_hall_ticks = false;
    hall_event_pending = false;
    hall_pattern_error_counter = 0;
    hall_calib_state = HALL_TO_CALIBRATE;   // hall_calibrate() is not run: base angles stay at the defaults
    pll_init();
}

// optional per-edge hook, called after the edge's POSIF interrupt (slow_case: contact bounce)
static void (*g_edge_hook)(uint16_t us, int from, int to) = 0;

// rotor motion over one PWM period (sub-stepped for the edge time), then ISR0
static void pwm_period(double v)
{
    for (int k = 0; k < 8; k++) {
        g_theta += v * PWM_DT / 8;
        g_t += PWM_DT / 8;
        int s = sector_of(g_theta);
        if (s != g_sector) {
            int from = g_sector;
            g_sector = s;
            uint16_t us = (uint16_t)(uint64_t)(g_t * 1e6);
            posif_irq(us, sector_to_pattern[s]);
            if (g_edge_hook) g_edge_hook(us, from, s);
        }
    }
    isr0_hall();
}

// PLL angle minus true rotor angle, q16 of an electrical turn (wrap-safe)
static double angle_err_q16(void)
{
    return (double)(int16_t)(pll_get_angle_q8_8() - (uint16_t)(fmod(g_theta, 1.0) * 65536.0));
}

// One stop: steady v0 erps for 0.4 s, then decelerate. mode 0 = constant decel
// (erps/s), mode 1 = exponential (tau seconds) with a small friction term.
static unsigned run_stop(double v0, int mode, double param, double phase0)
{
    double v = v0, t_stop = -1;
    world_start(phase0);
    for (long n = 0; n < 200000; n++) {
        if (g_t > 0.4 && v > 0) {
            if (mode == 0) v -= param * PWM_DT;
            else           v -= (v / param + 30.0) * PWM_DT;
            if (v < 0) v = 0;
        }
        pwm_period(v);
        if (v == 0 && t_stop < 0) t_stop = g_t;
        if (t_stop > 0 && g_t > t_stop + 0.5) break;   // 0.5 s at rest: 10 hall timeouts
    }
    return pll_get_erps();
}

static void sweep(const char *label, double v0, int mode, double param)
{
    int n = 240, latched = 0; unsigned lo = 9999, hi = 0;
    for (int i = 0; i < n; i++) {
        unsigned e = run_stop(v0, mode, param, (double)i / n);
        if (e != 0) { latched++; if (e < lo) lo = e; if (e > hi) hi = e; }
    }
    if (latched)
        printf("  %-46s latched %3d/%d (%3.0f%%), stuck reading %u..%u erps\n", label, latched, n, 100.0 * latched / n, lo, hi);
    else
        printf("  %-46s latched   0/%d (  0%%)\n", label, n);
}

// One glitch on the hall line that switches next, frac_of_sector into a sector, at steady speed.
// straddle = 0: the line toggles and returns between two ISR0 runs, so the POSIF interrupt fires twice
//   and ISR0 sees one event holding the pattern already processed (a duplicate event).
// straddle = 1: an ISR0 run falls inside the glitch, so ISR0 sees the next pattern (a valid-looking
//   front) and then the return to the current one (an out-of-sequence front) - not covered by the fix.
// Reports the highest erps and the largest angle excursion (PLL angle minus true rotor angle, relative
// to its steady value before the glitch) in the 30 ms after it.
static void glitch_case(double v, double frac_of_sector, int straddle)
{
    world_start(0.0);
    double sector_s = 1.0 / (6.0 * v);
    while (g_t < 0.3) pwm_period(v);                           // settle
    // steady angle error before the glitch (mean over 20 ms)
    double sum = 0; int cnt = 0;
    while (g_t < 0.32) {
        pwm_period(v);
        double err = angle_err_q16();
        sum += err; cnt++;
    }
    double err0 = sum / cnt;
    // wait for a sector edge, then frac_of_sector into the sector
    int s0 = g_sector; while (g_sector == s0) pwm_period(v);
    double t_edge = g_t;
    while (g_t < t_edge + frac_of_sector * sector_s) pwm_period(v);
    unsigned err_before = hall_pattern_error_counter;
    if (straddle) {
        posif_irq((uint16_t)(uint64_t)(g_t * 1e6), sector_to_pattern[(g_sector + 1) % 6]);   // line toggles
        pwm_period(v);                                                                      // ISR0 inside the glitch
    }
    posif_irq((uint16_t)(uint64_t)(g_t * 1e6), sector_to_pattern[g_sector]);   // line back: duplicate event
    unsigned erps_max = 0; double exc_max = 0;
    double t_end = g_t + 0.03;
    while (g_t < t_end) {
        pwm_period(v);
        unsigned e = pll_get_erps(); if (e > erps_max) erps_max = e;
        double err = angle_err_q16() - err0;
        if (fabs(err) > fabs(exc_max)) exc_max = err;
    }
    printf("  %3.0f erps, %s %.0f%% into a sector: erps up to %3u, angle excursion %+5.1f deg, error counter +%u\n",
           v, straddle ? "glitch spanning an ISR0 run," : "duplicate event,            ", 100 * frac_of_sector,
           erps_max, exc_max * 360.0 / 65536.0, hall_pattern_error_counter - err_before);
}

// Rotor at rest, one hall line chattering (vibration on a sector edge): a front every edge_ms,
// alternating next pattern (in sequence) / current pattern (out of sequence). Reports the erps read
// at the end of 1 s of chatter and 0.1 s after it stops.
static void chatter_case(double edge_ms)
{
    world_start(0.0);
    while (g_t < 0.1) pwm_period(0);
    int s0 = g_sector, toggled = 0;
    double next = g_t;
    while (g_t < 1.1) {
        if (g_t >= next) {
            toggled = !toggled;
            posif_irq((uint16_t)(uint64_t)(g_t * 1e6), sector_to_pattern[toggled ? (s0 + 1) % 6 : s0]);
            next += edge_ms / 1000.0;
        }
        pwm_period(0);
    }
    unsigned during = pll_get_erps();
    while (g_t < 1.2) pwm_period(0);
    printf("  hall line chattering at rest, a front every %4.1f ms: erps reads %3u during, %u 0.1 s after\n",
           edge_ms, during, pll_get_erps());
}

// Pre-flash pass 2026-11-04 (M-11 + M-15 at low erps): a rotor turning slowly for 3 s - speed
// v erps with a pedal-frequency ripple of +-ripple (cadence ripple, 1.2 Hz), and optionally a
// contact bounce on every real edge: the line toggles next/current/next within one PWM period
// (three POSIF interrupts, ISR0 sees one event holding the final pattern), or (bounce 2) back to the
// current pattern before an ISR0 run and to the next one only after it: ISR0 drops a duplicate event and
// takes the edge one PWM period late, timestamped at the settle. Reports, after the
// first 0.3 s: real edges, edges the ISR0 state failed to follow (the processed pattern differs
// from the rotor's at the end of a PWM period for more than one period - a dropped edge), the
// error counter (duplicate drops + sequence errors), the share of PWM periods with erps == 0, and
// the erps range against the true speed.
static int g_bounce, g_late;
static long g_edges;
static void bounce_hook(uint16_t us, int from, int to)
{
    if (g_bounce) {
        posif_irq(us + 2, sector_to_pattern[from]);
        if (g_bounce == 2) g_late = to;   // settles only after the next ISR0: ISR0 sees a duplicate, then the edge
        else posif_irq(us + 4, sector_to_pattern[to]);
    }
    if (g_t > 0.3) g_edges++;
}

static void slow_case(double v, double ripple, int bounce)
{
    world_start(0.0);
    long lost = 0, zero = 0, periods = 0; int behind = 0;
    unsigned e_lo = 9999, e_hi = 0; unsigned err0 = 0;
    g_bounce = bounce; g_late = -1; g_edges = 0; g_edge_hook = bounce_hook;
    while (g_t < 3.3) {
        if (g_late >= 0) { posif_irq((uint16_t)(uint64_t)(g_t * 1e6), sector_to_pattern[g_late]); g_late = -1; }
        pwm_period(v * (1.0 + ripple * sin(2 * M_PI * 1.2 * g_t)));
        if (g_t > 0.3) {
            if (periods == 0) err0 = hall_pattern_error_counter;
            periods++;
            if (ui8_prev_hall_pattern != sector_to_pattern[g_sector]) { if (++behind == 2) lost++; } else behind = 0;
            unsigned e = pll_get_erps();
            if (e == 0) zero++;
            if (e < e_lo) e_lo = e;
            if (e > e_hi) e_hi = e;
        }
    }
    printf("  %3.0f erps +-%2.0f%%%s: %5ld edges, %ld not followed, error counter +%u, erps 0 in %5.1f%% of periods, reads %u..%u\n",
           v, 100 * ripple, bounce == 2 ? ", bounce past an ISR0 " : bounce ? ", every edge bouncing" : ",                    ", g_edges, lost,
           hall_pattern_error_counter - err0, 100.0 * zero / periods, e_lo, e_hi);
    g_edge_hook = 0;
}

// Pre-flash pass 2026-11-04, review finding 7 (M-15 + motor start): ui8_prev_hall_pattern is one
// sector AHEAD of the rotor when the motor is enabled (a misread on a backward edge while PWM was
// off), then the rotor turns forward at v erps. The real motor_just_starting block runs; reseed = 0
// puts the stale pattern back after it (0d5d7ba). Reports whether the first real front is followed
// and the worst PLL-minus-rotor angle in the first 150 ms.
static void stale_start_case(double v, int reseed)
{
    world_start(0.0);
    while (g_t < 0.05) pwm_period(0);       // rotor at rest, PWM off
    int s0 = g_sector;
    int stale = sector_to_pattern[(s0 + 1) % 6];
    ui8_prev_hall_pattern = (uint8_t)stale;
    motor_just_starting = true;
    if (!reseed) g_unseed = stale;
    double worst = 0, t0 = g_t, t_edge = -1; int dropped = -1;
    while (g_t < t0 + 0.15) {
        pwm_period(v);
        if (t_edge < 0 && g_sector != s0) t_edge = g_t;
        if (dropped < 0 && t_edge > 0 && g_t > t_edge + 2 * PWM_DT)
            dropped = (ui8_curr_hall_pattern != sector_to_pattern[g_sector]);
        double err = angle_err_q16() * 360.0 / 65536.0;
        if (fabs(err) > fabs(worst)) worst = err;
    }
    int edge_ms = (int)((t_edge - t0) * 1000);
    printf("  %3.0f erps, %s: first real front (%3d ms after enable) %s, worst PLL-minus-rotor angle %+6.1f deg\n",
           v, reseed ? "reseeded at start (fix)" : "stale prev (0d5d7ba)   ", edge_ms,
           dropped < 0 ? "not reached" : dropped ? "DROPPED as a duplicate" : "processed             ", worst);
}

int main(void)
{
    printf("== pll_sim: speed estimate 0.5 s after the rotor has stopped ==\n");
    printf("(real motor.c PLL + ISR0 hall block; 240 start phases per case; rotor steady at 120 erps, then stops)\n\n");
    printf("constant deceleration (rotor tracking the duty ramp-down; 1 duty count/s ~ 1.05 erps/s at 48 V):\n");
    sweep("273 erps/s   (ramp-down inverse step 73, default)", 120, 0, 273);
    sweep("500 erps/s   (inverse step ~40)", 120, 0, 500);
    sweep("830 erps/s   (inverse step 24)", 120, 0, 830);
    sweep("1200 erps/s  (inverse step ~17)", 120, 0, 1200);
    sweep("2217 erps/s  (inverse step 9, the minimum)", 120, 0, 2217);
    printf("\nexponential decay (duty already 0, windings shorted; tau = J*R/(1.5*p^2*Psi^2)):\n");
    sweep("tau 3 ms  (J ~ 3e-4 kg m^2)", 120, 1, 0.003);
    sweep("tau 10 ms (J ~ 1e-3 kg m^2, lead_sim's value)", 120, 1, 0.010);
    sweep("tau 40 ms (friction-like coast, PWM off)", 120, 1, 0.040);
    sweep("tau 300 ms (free coast)", 120, 1, 0.300);

    printf("\n== pll_sim: one glitch on a hall line ==\n");
    printf("(steady rotor; a glitch-free run reads the true erps and an excursion of a few degrees at most)\n");
    double fr[] = { 0.3, 0.5, 0.6, 0.7 };
    for (int st = 0; st < 2; st++) {
        for (int i = 0; i < 4; i++) glitch_case(200, fr[i], st);
        for (int i = 0; i < 4; i++) glitch_case(120, fr[i], st);
    }

    printf("\n== pll_sim: a hall edge chattering with the rotor at rest ==\n");
    double cp[] = { 1, 2, 4, 6, 8, 10 };
    for (int i = 0; i < 6; i++) chatter_case(cp[i]);

    printf("\n== pll_sim: slow steady rotation (launch / walk / chain-lube ~30 erps), M-11 + M-15 ==\n");
    printf("(the PLL reads 0 below 20 erps by design: RPM_LOW_SPEED 300 rpm; 50 ms hall timeout = 3.3 erps)\n");
    double sv[] = { 5, 12, 25, 30, 40, 80 };
    for (int b = 0; b < 3; b++)
        for (int i = 0; i < 6; i++) slow_case(sv[i], 0.10, b);
    slow_case(30, 0.30, 0);
    slow_case(30, 0.30, 1);

    printf("\n== pll_sim: stale previous pattern at motor enable (review finding 7, fixed 2026-11-04) ==\n");
    double st[] = { 3, 10, 25 };
    for (int r = 0; r < 2; r++)
        for (int i = 0; i < 3; i++) stale_start_case(st[i], r);
    return 0;
}
