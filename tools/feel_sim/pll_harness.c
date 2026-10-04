// pll_sim — does the motor-speed estimate return to 0 when the rotor stops?
// (2026-10-04 rider-feel bug hunt, finding "erps latches after a fast stop")
//
// REAL firmware code under test (extracted verbatim from motor.c at build time):
// the PLL defines and pll_init() / pll_on_pwm_tick() / pll_on_hall_event() /
// pll_get_erps() / pll_get_velocity().
//
// RE-TYPED here (marked below): the ~10 lines of CCU80_0_IRQHandler() that turn a
// hall edge into a pll_on_hall_event() call (motor.c:705-734), and the default
// sector base angles (motor.c:198-205).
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

// RE-TYPED from motor.c:198-205 (defaults, before hall calibration)
static const uint16_t base_sector_q8_8[6] = { 24 << 8, 66 << 8, 107 << 8, 152 << 8, 195 << 8, 235 << 8 };

#define PWM_DT (1.0 / 19047.6)

typedef struct { double erps_at_stop_cmd; int latched; unsigned erps_after; } result_t;

// One run: steady v0 erps for 0.4 s, then decelerate. mode 0 = constant decel
// (erps/s), mode 1 = exponential (tau seconds) with a 2 erps/s^... friction floor.
static unsigned run(double v0, int mode, double param, double phase0)
{
    double theta = phase0;        // electrical revolutions
    double v = v0;                // erps
    double t = 0;
    int sector = -1, prev_sector = -1;
    bool valid_prev = false, pending = false;
    uint16_t pend_ticks = 0; int pend_sector = 0;
    uint16_t prev_hall_ticks = 0, prev_base = 0;

    // sector of an angle (fraction of an electrical revolution)
    #define SECTOR_OF(th, out) do { \
        double q = fmod((th), 1.0) * 65536.0; int s_ = 5; \
        for (int i_ = 0; i_ < 6; i_++) { \
            double lo = base_sector_q8_8[i_], hi = (i_ < 5) ? base_sector_q8_8[i_ + 1] : base_sector_q8_8[0] + 65536.0; \
            double qq = (q < base_sector_q8_8[0]) ? q + 65536.0 : q; \
            if (qq >= lo && qq < hi) { s_ = i_; break; } } \
        (out) = s_; } while (0)

    SECTOR_OF(theta, sector);
    ui16_curr_base_angle_q8_8 = base_sector_q8_8[sector];
    pll_init();
    prev_sector = sector;

    double t_stop = -1;
    for (long n = 0; n < 200000; n++) {
        // --- rotor motion over one PWM period, sub-stepped for the edge time ---
        for (int k = 0; k < 8; k++) {
            double dt = PWM_DT / 8;
            if (t > 0.4 && v > 0) {
                if (mode == 0) v -= param * dt;
                else           v -= (v / param + 30.0) * dt;   // + small friction term
                if (v < 0) v = 0;
            }
            theta += v * dt;
            t += dt;
            int s; SECTOR_OF(theta, s);
            if (s != sector) {
                sector = s;
                pending = true;                       // POSIF0_0_IRQHandler: timestamp + pattern
                pend_ticks = (uint16_t)(uint64_t)(t * 1e6);
                pend_sector = s;
            }
        }
        if (v == 0 && t_stop < 0) t_stop = t;

        // --- CCU80_0_IRQHandler, hall part — RE-TYPED from motor.c:705-734 ---
        if (pending) {
            pending = false;
            uint16_t curr_base = base_sector_q8_8[pend_sector];
            ui16_curr_base_angle_q8_8 = curr_base;
            bool seq_ok = (pend_sector == (prev_sector + 1) % 6);
            uint16_t us = 0, ang = 0;
            if (valid_prev && seq_ok) {
                us = pend_ticks - prev_hall_ticks;
                if (us == 0) us = 1;
                ang = curr_base - prev_base;
            }
            pll_on_hall_event(us, curr_base, ang, seq_ok);
            prev_hall_ticks = pend_ticks;
            prev_sector = pend_sector;
            prev_base = curr_base;
            valid_prev = true;
        }
        pll_on_pwm_tick();

        if (t_stop > 0 && t > t_stop + 0.5) break;   // 0.5 s at rest: 10 hall timeouts
    }
    return pll_get_erps();
}

static void sweep(const char *label, double v0, int mode, double param)
{
    int n = 240, latched = 0; unsigned lo = 9999, hi = 0;
    for (int i = 0; i < n; i++) {
        unsigned e = run(v0, mode, param, (double)i / n);
        if (e != 0) { latched++; if (e < lo) lo = e; if (e > hi) hi = e; }
    }
    if (latched)
        printf("  %-46s latched %3d/%d (%3.0f%%), stuck reading %u..%u erps\n", label, latched, n, 100.0 * latched / n, lo, hi);
    else
        printf("  %-46s latched   0/%d (  0%%)\n", label, n);
}

int main(void)
{
    printf("== pll_sim: speed estimate 0.5 s after the rotor has stopped ==\n");
    printf("(real motor.c PLL; 240 start phases per case; rotor steady at 120 erps, then stops)\n\n");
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
    return 0;
}
