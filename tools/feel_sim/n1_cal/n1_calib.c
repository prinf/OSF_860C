// N1: once-per-boot hall calibration armed during a launch from rest.
//
// REAL firmware code (extracted verbatim from motor.c at HEAD by run.sh):
//   - PLL defines + pll_init/pll_on_pwm_tick/pll_on_hall_event/pll_get_angle_q8_8  (pll_*.inc)
//   - ISR0 hall-event block incl. duplicate drop, seq check, calibration bookkeeping (hall_isr_extract.inc)
//   - hall tables + hall_sample_t (hall_tables_extract.inc)
//   - hall_calibrate()  (hall_cal_extract.inc)
// RE-TYPED: POSIF capture (timestamp+pattern+pending), the ISR0 prologue (local copies, flag clear
//   before sample copy, motor_just_starting init) and pll_on_pwm_tick() call after the block.
// MODELLED: rotor kinematics only (erps profile per case); 1 us 16-bit hall timer (CCU40_CC41,
//   64 MHz / prescaler 64, period 0xFFFF -> wraps every 65.536 ms); ISR0 at 19 kHz; hall edges
//   exact (no jitter); TRUE hall positions = the default table (so a perfect calibration returns
//   exactly the defaults); no electrical model. Angle error = PLL-published angle minus true
//   electrical angle, measured at steady 200 erps AFTER calibration, minus the same run with the
//   perfect (default) table (removes the PLL's own lag).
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
void pll_on_pwm_tick(void);
void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t a, bool seq_ok);
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

#include "pll_defines_extract.inc"
#include "pll_extract.inc"
#include "hall_tables_extract.inc"
uint16_t ui16_sector_angle_q8_8[NB_SECTORS];
static uint16_t TRUE_EDGE[6];
static const uint8_t sector_to_pattern[6] = { 1, 3, 2, 6, 4, 5 };
volatile hall_sample_t hall_irq_sample;
volatile bool hall_event_pending = false;
uint8_t ui8_curr_hall_pattern = 0;
uint16_t ui16_prev_base_angle_q8_8 = 0;
uint8_t ui8_curr_sector = 0, ui8_prev_sector = 0;
uint16_t hall_pattern_error_counter = 0;
bool valid_prev_hall_ticks = false;
bool motor_just_starting = true;
uint8_t hall_calib_state = HALL_TO_CALIBRATE;
uint32_t hall_cal_sum[6];
uint16_t hall_cal_count[6];
uint16_t hall_cal_total_count;
volatile uint32_t debug_us_2_fronts = 0, debug_angle_2_fronts = 0;
uint16_t base_angle_0, base_angle_1, base_angle_2, base_angle_3, base_angle_4, base_angle_5;
uint16_t sector_angle_0, sector_angle_1, sector_angle_2, sector_angle_3, sector_angle_4, sector_angle_5;
static uint16_t ui16_prev_hall_ticks = 0;
static uint8_t ui8_prev_hall_pattern = 0;
#include "hall_cal_extract.inc"
#ifndef VARIANT
#define VARIANT 0
#endif
// fix variants (sim only): arm test replaced by n1_arm(dt)
//  1: require a measured interval (dt != 0)
//  2: dt != 0, gate 100 erps (1667 us), 12 consecutive qualifying fronts (2 elec revs)
static int n1_cnt;
static bool n1_arm(uint16_t dt)
{
#if VARIANT == 1
    return dt != 0 && dt < DT_US_TO_CALIBRATE;
#else
    if (dt != 0 && dt < 1667) { if (++n1_cnt >= 12) return true; } else n1_cnt = 0;
    return false;
#endif
}

// ---------------- rotor model ----------------
static double g_theta, g_t, g_v;   // elec revs, seconds, erps
static int g_sector;
static int sector_of(double th)
{
    double q = fmod(th, 1.0) * 65536.0;
    if (q < TRUE_EDGE[0]) q += 65536.0;
    for (int i = 0; i < 5; i++) if (q >= TRUE_EDGE[i] && q < TRUE_EDGE[i + 1]) return i;
    return 5;
}
static void posif_irq(uint16_t ticks_us, uint8_t pattern)
{
    hall_sample_t s; s.ticks = ticks_us; s.pattern = pattern; s.flags = 0;
    hall_irq_sample.raw = s.raw; hall_event_pending = true;
}
static double v_at_arm, t_at_arm; static unsigned arm_us;
static void isr0(void)
{
    uint8_t ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;
    hall_sample_t hall_isr_sample_local;
    bool hall_event_pending_local = hall_event_pending;
    if (hall_event_pending_local) hall_event_pending = false;
    hall_isr_sample_local.raw = hall_irq_sample.raw;
    if (motor_just_starting) {
        motor_just_starting = false;
        valid_prev_hall_ticks = false;
        ui8_curr_hall_pattern_local = sector_to_pattern[g_sector];
        ui8_curr_sector = hall_to_sector[ui8_curr_hall_pattern_local];
        ui16_curr_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_curr_sector];
        ui8_prev_sector = (ui8_curr_sector > 0) ? ui8_curr_sector - 1 : 5;
        pll_init();
    }
    uint8_t st_before = hall_calib_state;
#if VARIANT == 0
#include "hall_isr_extract.inc"
#else
#include "hall_isr_variant.inc"
#endif
    if (st_before == HALL_TO_CALIBRATE && hall_calib_state == HALL_CALIBRATING) { v_at_arm = g_v; t_at_arm = g_t; arm_us = debug_us_2_fronts; }
    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    pll_on_pwm_tick();
}
#define PWM_DT (1.0 / 19000.0)
static double t_timer0;   // random 16-bit timer phase
static void pwm_period(void)
{
    for (int k = 0; k < 16; k++) {
        g_theta += g_v * PWM_DT / 16; g_t += PWM_DT / 16;
        int s = sector_of(g_theta);
        if (s != g_sector) { g_sector = s; posif_irq((uint16_t)(uint64_t)((g_t + t_timer0) * 1e6), sector_to_pattern[s]); }
    }
    isr0();
}

// ---------------- profiles (erps vs time since motor enable) ----------------
typedef struct {
    const char *name;
    double crawl_erps, crawl_s;   // optional slow crawl first
    double alpha, vmax;           // erps/s ramp then hold
    double ripple;                // relative speed ripple at 2x crank freq (crank rps = erps/152)
    double stop_at;               // >0: rider stops pedalling at this t: rotor coasts (tau 0.4 s)
    double pause_s; int disable;  // stop duration; disable=1 -> motor_enable_pwm() on restart
} prof_t;
static double crank_phase, stop_restart_t;
static int stopped_phase;
static double prof_v(const prof_t *p, double t, double vprev)
{
    if (p->stop_at > 0 && t >= p->stop_at) {
        double ts = t - p->stop_at;
        double coast = vprev * exp(-PWM_DT / 0.4);
        if (coast < 0.5) coast = 0;            // stiction: rotor stops
        if (stopped_phase == 0) { if (coast == 0) { stopped_phase = 1; stop_restart_t = t + p->pause_s; } return coast; }
        if (stopped_phase == 1) { if (t < stop_restart_t) return 0;
            stopped_phase = 2; if (p->disable) motor_just_starting = true; }
        double v = p->alpha * (t - stop_restart_t); (void)ts;
        return v > p->vmax ? p->vmax : v;
    }
    double v;
    if (t < p->crawl_s) v = p->crawl_erps;
    else { v = p->alpha > 0 ? p->crawl_erps + p->alpha * (t - p->crawl_s) : p->vmax; if (v > p->vmax) v = p->vmax; }
    if (p->ripple > 0) { crank_phase += 2.0 * 2 * M_PI * (v / 152.0) * PWM_DT; v *= 1.0 + p->ripple * sin(crank_phase); }
    return v;
}

// ---------------- steady-run angle error with a given table ----------------
typedef struct { double mean, rms, pp, cosloss, tripple; } aerr_t;
static aerr_t angle_err_run(const uint16_t *tab, double erps)
{
    for (int i = 0; i < 6; i++) ui16_base_sector_q8_8[i] = tab[i];
    uint8_t save = hall_calib_state; hall_calib_state = HALL_CALIBRATED;
    g_v = erps; motor_just_starting = true;
    for (long n = 0; n < 19000L / 4; n++) pwm_period();         // settle 0.25 s
    // accumulate error per 1/64 electrical rev bin to get torque ripple
    double bins[64] = {0}; int bn[64] = {0}; double s = 0, s2 = 0, mn = 1e9, mx = -1e9, cs = 0; long n_ = 0;
    for (long n = 0; n < 19000L / 2; n++) {
        pwm_period();
        double tru = fmod(g_theta, 1.0) * 65536.0;
        double e = (double)(int16_t)(uint16_t)(pll_get_angle_q8_8() - (uint16_t)tru) * 360.0 / 65536.0;
        int b = (int)(fmod(g_theta, 1.0) * 64); bins[b] += e; bn[b]++;
        s += e; s2 += e * e; n_++;
    }
    hall_calib_state = save;
    aerr_t r; r.mean = s / n_; r.rms = sqrt(s2 / n_ - r.mean * r.mean);
    for (int b = 0; b < 64; b++) if (bn[b]) { double m = bins[b] / bn[b]; if (m < mn) mn = m; if (m > mx) mx = m; cs += cos(m * M_PI / 180); }
    r.pp = mx - mn; r.cosloss = 0; r.tripple = 0; (void)cs;
    return r;
}
static aerr_t ref_err;   // PLL's own error with the perfect table
static aerr_t rel_torque(const uint16_t *tab)
{
    // torque factor per bin = cos(e_bin - e_ref_bin); here simplified: compute both runs' per-bin means
    aerr_t a = angle_err_run(tab, 200);
    return a;
}

// per-bin difference version (calibrated vs perfect) for cos loss + ripple
static void bin_errors(const uint16_t *tab, double *out64)
{
    for (int i = 0; i < 6; i++) ui16_base_sector_q8_8[i] = tab[i];
    uint8_t save = hall_calib_state; hall_calib_state = HALL_CALIBRATED;
    g_v = 200; motor_just_starting = true;
    for (long n = 0; n < 19000L / 4; n++) pwm_period();
    double bins[64] = {0}; int bn[64] = {0};
    for (long n = 0; n < 19000L / 2; n++) {
        pwm_period();
        double tru = fmod(g_theta, 1.0) * 65536.0;
        double e = (double)(int16_t)(uint16_t)(pll_get_angle_q8_8() - (uint16_t)tru) * 360.0 / 65536.0;
        int b = (int)(fmod(g_theta, 1.0) * 64); bins[b] += e; bn[b]++;
    }
    for (int b = 0; b < 64; b++) out64[b] = bn[b] ? bins[b] / bn[b] : 0;
    hall_calib_state = save;
}
static double ref64[64];

typedef struct { int ok; double v_arm, t_arm, t_done; unsigned arm_us; double e[6]; double mean, worst, pp;
                 double amean, app, cosloss, tripple; int wrapped; } res_t;

static double urand(void) { return rand() / (RAND_MAX + 1.0); }

static res_t run(const prof_t *p, int boot)
{
    res_t r; memset(&r, 0, sizeof r);
    for (int i = 0; i < 6; i++) ui16_base_sector_q8_8[i] = TRUE_EDGE[i];
    hall_calib_state = HALL_TO_CALIBRATE; v_at_arm = -1; arm_us = 99999; n1_cnt = 0;
    g_theta = 10.0 + urand(); g_t = 0; t_timer0 = urand() * 0.065536; crank_phase = urand() * 2 * M_PI;
    stopped_phase = 0;
    g_sector = sector_of(g_theta);
    ui8_curr_hall_pattern = sector_to_pattern[g_sector];
    ui8_prev_hall_pattern = boot ? 0 : ui8_curr_hall_pattern;   // boot: ISR0 static, no front seen since reset
    ui16_prev_hall_ticks = boot ? 0 : (uint16_t)(urand() * 65536);
    valid_prev_hall_ticks = false;
    hall_event_pending = false;
    motor_just_starting = true;
    g_v = p->crawl_s > 0 ? p->crawl_erps : (p->alpha > 0 ? 0 : p->vmax);
    for (long n = 0; n < 19000L * 30; n++) {
        g_v = prof_v(p, g_t, g_v);
        pwm_period();
        if (hall_calib_state == HALL_MEASURED) {
            for (int i = 0; i < 6; i++) if (hall_cal_count[i] && hall_cal_sum[i] / hall_cal_count[i] > 0) {}
            hall_calibrate(); break;
        }
    }
    if (hall_calib_state != HALL_CALIBRATED) return r;
    r.ok = 1; r.v_arm = v_at_arm; r.t_arm = t_at_arm; r.t_done = g_t; r.arm_us = arm_us;
    double mn = 1e9, mx = -1e9, s = 0;
    for (int i = 0; i < 6; i++) {
        r.e[i] = (double)(int16_t)(ui16_base_sector_q8_8[i] - TRUE_EDGE[i]) * 360.0 / 65536.0;
        s += r.e[i]; if (r.e[i] < mn) mn = r.e[i]; if (r.e[i] > mx) mx = r.e[i];
        if (fabs(r.e[i]) > fabs(r.worst)) r.worst = r.e[i];
    }
    r.mean = s / 6; r.pp = mx - mn;
    // published-angle error at steady 200 erps with this table, relative to perfect table
    uint16_t tab[6]; for (int i = 0; i < 6; i++) tab[i] = ui16_base_sector_q8_8[i];
    double b64[64]; bin_errors(tab, b64);
    double am = 0, amn = 1e9, amx = -1e9, cs = 0, cmn = 1e9, cmx = -1e9;
    for (int b = 0; b < 64; b++) {
        double d = b64[b] - ref64[b]; am += d; if (d < amn) amn = d; if (d > amx) amx = d;
        double c = cos(d * M_PI / 180); cs += c; if (c < cmn) cmn = c; if (c > cmx) cmx = c;
    }
    r.amean = am / 64; r.app = amx - amn; r.cosloss = 1 - cs / 64; r.tripple = cmx - cmn;
    return r;
}

static void sweep(const prof_t *p, int boot, int N)
{
    int ok = 0, z = 0, wa = 0, over7 = 0; double vlo = 1e9, vhi = -1, sm = 0, sw = 0, worst = 0, wpp = 0, smean = 0, wmean = 0;
    double tdone = 0, scl = 0, wcl = 0, str = 0, wtr = 0, sapp = 0, wapp = 0, samean = 0, wamean = 0;
    for (int i = 0; i < N; i++) {
        res_t r = run(p, boot);
        if (!r.ok) continue;
        ok++; if (r.arm_us == 0) z++; else if (r.v_arm < 25) wa++;
        if (r.v_arm < vlo) vlo = r.v_arm;
        if (r.v_arm > vhi) vhi = r.v_arm;
        sw += fabs(r.worst); if (fabs(r.worst) > fabs(worst)) worst = r.worst; if (fabs(r.worst) > 7) over7++;
        smean += fabs(r.mean); if (fabs(r.mean) > fabs(wmean)) wmean = r.mean;
        if (r.pp > wpp) wpp = r.pp;
        tdone += r.t_done;
        scl += r.cosloss; if (r.cosloss > wcl) wcl = r.cosloss;
        str += r.tripple; if (r.tripple > wtr) wtr = r.tripple;
        sapp += r.app; if (r.app > wapp) wapp = r.app;
        samean += fabs(r.amean); if (fabs(r.amean) > fabs(wamean)) wamean = r.amean;
    }
    (void)sm;
    if (!ok) { printf("%-34s %-7s never calibrated in 30 s\n", p->name, boot ? "boot" : "restart"); return; }
    printf("%-34s %-7s %3d/%d arm@%5.1f..%5.1f erps dt0:%3d wrap<25erps:%2d done@%4.1fs | base err |worst| mean %4.1f max %+6.1f >7deg:%3d | offs mean %4.1f max %+5.1f | pp max %5.1f || pub-angle pp mean %4.1f max %5.1f | cosloss mean %5.2f%% max %5.2f%% | Tripple mean %5.2f%% max %5.2f%%\n",
           p->name, boot ? "boot" : "restart", ok, N, vlo, vhi, z, wa, tdone / ok, sw / ok, worst, over7, smean / ok, wmean, wpp,
           sapp / ok, wapp, 100 * scl / ok, 100 * wcl, 100 * str / ok, 100 * wtr);
}

int main(int argc, char **argv)
{
    int N = argc > 1 ? atoi(argv[1]) : 60;
    srand(12345);
    for (int i = 0; i < 6; i++) TRUE_EDGE[i] = ui16_base_sector_q8_8[i];
    printf("VARIANT %d\n", VARIANT);
    printf("DT_US_TO_CALIBRATE = %u us (sector-level gate = %.1f erps for a 60 deg sector)\n",
           (unsigned)DT_US_TO_CALIBRATE, 1e6 / (6.0 * DT_US_TO_CALIBRATE));
    hall_calib_state = HALL_CALIBRATED; g_theta = 0.3; g_sector = sector_of(g_theta);
    ui8_prev_hall_pattern = sector_to_pattern[g_sector];
    bin_errors(TRUE_EDGE, ref64);
    // G: erps per m/s of bike speed. cruise gear: 200 erps @ 25 km/h = 28.8; mid 40; low 57.6
    const prof_t P[] = {
        { "baseline steady 200 erps",       0, 0, 0, 200, 0, 0, 0, 0 },
        { "launch low gear 0.5 m/s2",       0, 0, 28.8, 200, 0, 0, 0, 0 },
        { "launch low gear 1 m/s2",         0, 0, 57.6, 200, 0, 0, 0, 0 },
        { "launch low gear 2 m/s2",         0, 0, 115, 220, 0, 0, 0, 0 },
        { "launch mid gear 0.5 m/s2",       0, 0, 20, 150, 0, 0, 0, 0 },
        { "launch mid gear 1 m/s2",         0, 0, 40, 200, 0, 0, 0, 0 },
        { "launch mid gear 2 m/s2",         0, 0, 80, 250, 0, 0, 0, 0 },
        { "launch low 1 m/s2 +15% crank rip",0, 0, 57.6, 200, 0.15, 0, 0, 0 },
        { "heavy: crawl 8 erps 1 s, 60/s",  8, 1.0, 60, 200, 0, 0, 0, 0 },
        { "heavy: crawl 3 erps 1.5 s, 60/s",3, 1.5, 60, 200, 0, 0, 0, 0 },
        { "heavy: crawl 1 erps 2 s, 60/s",  1, 2.0, 60, 200, 0, 0, 0, 0 },
        { "stall crawl 1.5 erps 4 s, 60/s", 1.5, 4.0, 60, 200, 0, 0, 0, 0 },
        { "rolling on: 0->150 in 0.1 s",    0, 0, 1500, 150, 0, 0, 0, 0 },
        { "rolling on: 0->150 in 0.5 s",    0, 0, 300, 150, 0, 0, 0, 0 },
        { "mid 1m/s2, stop@2s, 0.3s, no dis",0, 0, 40, 200, 0, 2.0, 0.3, 0 },
        { "mid 1m/s2, stop@2s, 1s, disable",0, 0, 40, 200, 0, 2.0, 1.0, 1 },
        { "mid 1m/s2, stop@3.5s, 1s, disable",0, 0, 40, 200, 0, 3.5, 1.0, 1 },
    };
    printf("Columns: arm speed range; dt0 = runs armed by the first front (us==0); done = time of HALL_MEASURED;\n"
           "base err = calibrated base angle - true (deg el, sector 0 always 0 by the anchor); offs = mean over 6 sectors;\n"
           "pp = max-min over sectors; pub-angle = PLL published angle error at 200 erps vs perfect table (64 bins/rev);\n"
           "cosloss = 1-mean cos(err) (torque/amp loss); Tripple = max-min of cos(err) over the rev (6-step ripple, fraction of torque)\n");
    for (unsigned i = 0; i < sizeof P / sizeof P[0]; i++) {
        sweep(&P[i], 1, N);
        if (i > 0) sweep(&P[i], 0, N);
    }
    // examples
    printf("\nExample tables (deg el error per sector 0..5), launch low 1 m/s2, restart mode:\n");
    for (int k = 0; k < 4; k++) { res_t r = run(&P[2], 0); printf("  arm %5.1f erps:", r.v_arm); for (int i = 0; i < 6; i++) printf(" %+5.1f", r.e[i]); printf("\n"); }
    printf("Example tables, heavy crawl 3 erps, restart mode:\n");
    for (int k = 0; k < 4; k++) { res_t r = run(&P[9], 0); printf("  arm %5.1f erps:", r.v_arm); for (int i = 0; i < 6; i++) printf(" %+5.1f", r.e[i]); printf("  base_angle_k (debug units, 256=360):"); for (int i = 0; i < 6; i++) printf(" %u", (ui16_base_sector_q8_8[i] + 128) >> 8); printf("\n"); }
    (void)rel_torque; (void)ref_err;
    return 0;
}
