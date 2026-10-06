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
void pll_on_pwm_tick(void);
void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8, bool seq_ok);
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
static int g_sector;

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

// rotor motion over one PWM period (sub-stepped for the edge time), then ISR0
static void pwm_period(double v)
{
    for (int k = 0; k < 8; k++) {
        g_theta += v * PWM_DT / 8;
        g_t += PWM_DT / 8;
        int s = sector_of(g_theta);
        if (s != g_sector) {
            g_sector = s;
            posif_irq((uint16_t)(uint64_t)(g_t * 1e6), sector_to_pattern[s]);
        }
    }
    isr0_hall();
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
        double err = (double)(int16_t)(pll_get_angle_q8_8() - (uint16_t)(fmod(g_theta, 1.0) * 65536.0));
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
        double err = (double)(int16_t)(pll_get_angle_q8_8() - (uint16_t)(fmod(g_theta, 1.0) * 65536.0)) - err0;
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
    return 0;
}
