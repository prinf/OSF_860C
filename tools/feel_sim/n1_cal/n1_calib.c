// SPDX-License-Identifier: GPL-3.0-only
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
//   64 MHz / prescaler 64, period 0xFFFF -> wraps every 65.536 ms); ISR0 at 19 kHz; hall edge times
//   computed exactly (crossing time inside the PWM period), then optionally delayed: rising/falling
//   asymmetry (N1_ASYM_US) and POSIF-ISR entry latency jitter (N1_JIT_US, uniform 0..J); TRUE hall
//   positions = the default table (or the default table + N1_TRUE_PERTURB, deg el per sector);
//   no electrical model. Angle error = PLL-published angle minus true electrical angle, measured at
//   steady 200 erps AFTER calibration, minus the same run with the perfect (true) table.
//
// GATES (2026-10-07 "N1 gate design check"). The extracted block is used verbatim for gate A. For
// every other gate run.sh seds the arm condition into n1_arm(dt) and inserts ONE hook call
// n1_front(dt, completed_sector, seq_ok) right after the debug_us_2_fronts line (before the
// calibration if-chain), giving hall_isr_variant.inc. Everything else (sums, counts, 1200 fronts,
// hall_calibrate) stays the real code. The gate/abort logic below is a MODEL OF A CANDIDATE FIRMWARE
// CHANGE, not firmware:
//   gate 0 = A: today's code (arm when the sector dt < DT_US_TO_CALIBRATE = 5000 us, incl. dt == 0)
//   gate 1 = Part B fix (a): dt != 0
//   gate 2 = Part B fix (b): dt != 0, dt < 1667 us, 12 consecutive qualifying fronts
//   gate 3 = B: gate 2 + cancel CALIBRATING on motor disable + no arming while disabled
//   gate 4 = C: steadiness gate (see n1_front / n1_arm), floor, drift abort, 2x reject, cancel on disable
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
static void pll_on_pwm_tick(void);        // static in motor.c since M6 (2026-12-04)
static void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t a, bool seq_ok);
uint16_t pll_get_angle_q8_8(void);
uint16_t pll_get_erps(void);
uint32_t pll_get_velocity(void);
uint32_t pll_get_rpm(void);

#include "pll_defines_extract.inc"
#include "pll_extract.inc"
#include "hall_tables_extract.inc"
uint16_t ui16_sector_angle_q8_8[NB_SECTORS];
static uint16_t DEFAULT_TAB[6];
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

// ======================= MODEL OF CANDIDATE FIRMWARE GATES (not firmware) =======================
static int g_gate = VARIANT;
static bool g_motor_on = true;            // models ui8_motor_enabled / PWM running
// gate C parameters (env-overridable for the sensitivity runs)
static double C_X = 0.03;                 // like-for-like tolerance: |dt_k - dt_k(one elec rev earlier)| <= x
static int    C_NSTEADY = 48;             // consecutive steady fronts = 8 elec revs = 2 rotor turns (4 pole pairs)
static double C_FLOOR_ERPS = 25;          // floor: one electrical rev <= 1e6/25 = 40000 us
static double C_Y = 0.25;                 // drift abort: |EMA(rev) - ref| > y * ref
static int    C_EMA_SH = 5;               // EMA of rev duration, alpha = 1/32 per elec rev
static int n1_cnt;                        // gate 2/3: consecutive qualifying fronts
static uint16_t c_last[6];                // gate 4: last dt per completed sector (one elec rev of history)
static uint8_t  c_have;                   // gate 4: bitmask of valid c_last entries
static int      c_steady;                 // gate 4: consecutive like-for-like-steady fronts
static uint32_t c_ref, c_ema;             // gate 4: rev duration reference (at arm) and running EMA (us)
static int      c_fronts_since_arm;
static unsigned c_aborts;
static uint32_t c_rev_us(void) { uint32_t s = 0; for (int i = 0; i < 6; i++) s += c_last[i]; return s; }
static uint32_t c_floor_rev_us(void) { return (uint32_t)(1e6 / C_FLOOR_ERPS); }
static void c_abort(void) { hall_calib_state = HALL_TO_CALIBRATE; c_steady = 0; c_aborts++; }

// called for every processed front (variant ISR), before the calibration if-chain
static void n1_front(uint16_t dt, uint8_t sec, bool seq_ok)
{
    if (g_gate != 4) return;
    if (dt == 0 || !seq_ok) { c_have = 0; c_steady = 0; return; }
    if (c_have & (1u << sec)) {
        uint16_t old = c_last[sec];
        uint16_t d = dt > old ? dt - old : old - dt;
        if (d <= (uint16_t)(C_X * old)) c_steady++; else c_steady = 0;
    }
    c_last[sec] = dt; c_have |= 1u << sec;
    if (hall_calib_state == HALL_CALIBRATING) {
        if (!g_motor_on || dt > 2 * c_floor_rev_us() / 6) { c_abort(); return; }    // 2x the gate sector time
        if (++c_fronts_since_arm % 6 == 0) {                                          // once per elec rev
            uint32_t rev = c_rev_us();
            c_ema = c_ema + (int32_t)(rev - c_ema) / (1 << C_EMA_SH);
            uint32_t dev = c_ema > c_ref ? c_ema - c_ref : c_ref - c_ema;
            if (dev > (uint32_t)(C_Y * c_ref)) c_abort();
        }
    }
}
// replaces "(ui16_us_between_2_hall_fronts < DT_US_TO_CALIBRATE)"; only evaluated in HALL_TO_CALIBRATE with seq_ok
static bool n1_arm(uint16_t dt)
{
    switch (g_gate) {
    case 1: return dt != 0 && dt < DT_US_TO_CALIBRATE;
    case 2: case 3:
        if (g_gate == 3 && !g_motor_on) { n1_cnt = 0; return false; }
        if (dt != 0 && dt < 1667) { if (++n1_cnt >= 12) return true; } else n1_cnt = 0;
        return false;
    case 4:
        if (!g_motor_on || c_have != 0x3F || c_steady < C_NSTEADY) return false;
        if (c_rev_us() > c_floor_rev_us()) return false;
        c_ref = c_ema = c_rev_us(); c_fronts_since_arm = 0;
        return true;
    }
    return dt < DT_US_TO_CALIBRATE;
}
// models a call in motor_disable_pwm() (gates 3, 4)
static void n1_on_disable(void)
{
    g_motor_on = false;
    if ((g_gate == 3 || g_gate == 4) && hall_calib_state == HALL_CALIBRATING) {
        hall_calib_state = HALL_TO_CALIBRATE; if (g_gate == 4) c_aborts++;
    }
    c_steady = 0; n1_cnt = 0;
}
static void n1_reset(void) { n1_cnt = 0; c_have = 0; c_steady = 0; c_aborts = 0; c_ref = c_ema = 0; g_motor_on = true; }

// ---------------- rotor model ----------------
static double g_theta, g_t, g_v;   // elec revs, seconds, erps
static int g_sector;
static double g_next_edge;         // absolute theta of the next boundary (forward rotation only)
static double ASYM_US = 0, JIT_US = 0;
static double urand(void) { return rand() / (RAND_MAX + 1.0); }
static int sector_of(double th)
{
    double q = fmod(th, 1.0) * 65536.0;
    if (q < TRUE_EDGE[0]) q += 65536.0;
    for (int i = 0; i < 5; i++) if (q >= TRUE_EDGE[i] && q < TRUE_EDGE[i + 1]) return i;
    return 5;
}
static double next_edge_after(double th, int s)
{
    double e = TRUE_EDGE[(s + 1) % 6] / 65536.0, x = floor(th) + e;
    while (x <= th) x += 1.0;
    while (x - th > 1.0) x -= 1.0;
    return x;
}
static void set_rotor(double th) { g_theta = th; g_sector = sector_of(th); g_next_edge = next_edge_after(th, g_sector); }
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
    if (g_gate == 0) {
#include "hall_isr_extract.inc"
    } else {
#include "hall_isr_variant.inc"
    }
    if (st_before == HALL_TO_CALIBRATE && hall_calib_state == HALL_CALIBRATING) { v_at_arm = g_v; t_at_arm = g_t; arm_us = debug_us_2_fronts; }
    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    pll_on_pwm_tick();
}
#define PWM_DT (1.0 / 19000.0)
static double t_timer0;   // random 16-bit timer phase
static void pwm_period(void)
{
    double th1 = g_theta + g_v * PWM_DT;
    while (g_v > 0 && g_next_edge <= th1) {
        double te = g_t + (g_next_edge - g_theta) / g_v;
        g_sector = (g_sector + 1) % 6;
        // entering sectors 1,3,5 = a hall line rises (1->3, 2->6, 4->5); 2,4,0 = a line falls
        double d_us = ((g_sector & 1) ? ASYM_US : 0) + (JIT_US > 0 ? urand() * JIT_US : 0);
        posif_irq((uint16_t)(uint64_t)floor((te + t_timer0) * 1e6 + d_us), sector_to_pattern[g_sector]);
        g_next_edge += (g_sector == 5) ? (TRUE_EDGE[0] + 65536.0 - TRUE_EDGE[5]) / 65536.0
                                       : (TRUE_EDGE[g_sector + 1] - TRUE_EDGE[g_sector]) / 65536.0;
    }
    g_theta = th1; g_t += PWM_DT;
    isr0();
}

// ---------------- profiles (erps vs time since motor enable) ----------------
typedef struct {
    const char *name;
    double crawl_erps, crawl_s;   // optional slow crawl first
    double alpha, vmax;           // erps/s ramp then hold
    double ripple;                // relative speed ripple at 2x crank freq (crank rps = erps/152: 38:1 gear x 4 pole pairs)
    double stop_at;               // >0: rider stops pedalling at this t: rotor coasts (tau 0.4 s)
    double pause_s; int disable;  // stop duration; disable=1 -> motor disabled at stop_at, re-enabled on restart
    double r_alpha, r_vmax;       // restart ramp (0 = same as alpha/vmax)
    double t_end;                 // ride length simulated (0 = 30 s)
} prof_t;
static double crank_phase, stop_restart_t;
static int stopped_phase;
static double prof_v(const prof_t *p, double t, double vprev)
{
    double v;
    if (p->stop_at > 0 && t >= p->stop_at) {
        if (stopped_phase == 0) {
            if (p->disable && g_motor_on) n1_on_disable();
            double coast = vprev * exp(-PWM_DT / 0.4);
            if (coast < 0.5) coast = 0;            // stiction: rotor stops
            if (coast == 0) { stopped_phase = 1; stop_restart_t = t + p->pause_s; }
            return coast;
        }
        if (stopped_phase == 1) { if (t < stop_restart_t) return 0;
            stopped_phase = 2; if (p->disable) { motor_just_starting = true; g_motor_on = true; } }
        double a = p->r_alpha > 0 ? p->r_alpha : p->alpha, vm = p->r_vmax > 0 ? p->r_vmax : p->vmax;
        v = a * (t - stop_restart_t);
        if (v > vm) v = vm;
    } else if (t < p->crawl_s) v = p->crawl_erps;
    else { v = p->alpha > 0 ? p->crawl_erps + p->alpha * (t - p->crawl_s) : p->vmax; if (v > p->vmax) v = p->vmax; }
    if (p->ripple > 0) { crank_phase += 2.0 * 2 * M_PI * (v / 152.0) * PWM_DT; v *= 1.0 + p->ripple * sin(crank_phase); }
    return v;
}

// per-bin PLL angle error at steady 200 erps with a given table (calibrated vs perfect)
static void bin_errors(const uint16_t *tab, double *out64)
{
    for (int i = 0; i < 6; i++) ui16_base_sector_q8_8[i] = tab[i];
    uint8_t save = hall_calib_state; hall_calib_state = HALL_CALIBRATED;
    double sa = ASYM_US, sj = JIT_US; ASYM_US = JIT_US = 0;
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
    hall_calib_state = save; ASYM_US = sa; JIT_US = sj;
}
static double ref64[64];

typedef struct { int ok; double v_arm, t_arm, t_done; unsigned arm_us; double e[6]; double mean, worst, pp;
                 double amean, app, cosloss, tripple; unsigned aborts; } res_t;

static int g_measure_pub = 1;
static res_t run(const prof_t *p, int boot)
{
    res_t r; memset(&r, 0, sizeof r);
    for (int i = 0; i < 6; i++) ui16_base_sector_q8_8[i] = DEFAULT_TAB[i];
    hall_calib_state = HALL_TO_CALIBRATE; v_at_arm = -1; arm_us = 99999; n1_reset();
    g_t = 0; t_timer0 = urand() * 0.065536; crank_phase = urand() * 2 * M_PI;
    stopped_phase = 0;
    set_rotor(10.0 + urand());
    ui8_curr_hall_pattern = sector_to_pattern[g_sector];
    ui8_prev_hall_pattern = boot ? 0 : ui8_curr_hall_pattern;   // boot: ISR0 static, no front seen since reset
    ui16_prev_hall_ticks = boot ? 0 : (uint16_t)(urand() * 65536);
    valid_prev_hall_ticks = false;
    hall_event_pending = false;
    motor_just_starting = true;
    g_v = p->crawl_s > 0 ? p->crawl_erps : (p->alpha > 0 ? 0 : p->vmax);
    long nmax = (long)(19000.0 * (p->t_end > 0 ? p->t_end : 30.0));
    for (long n = 0; n < nmax; n++) {
        g_v = prof_v(p, g_t, g_v);
        pwm_period();
        if (hall_calib_state == HALL_MEASURED) { hall_calibrate(); break; }  // main loop calls it every 100 ms; immediate here
    }
    r.aborts = c_aborts;
    if (hall_calib_state != HALL_CALIBRATED) return r;
    r.ok = 1; r.v_arm = v_at_arm; r.t_arm = t_at_arm; r.t_done = g_t; r.arm_us = arm_us;
    double mn = 1e9, mx = -1e9, s = 0;
    for (int i = 0; i < 6; i++) {
        r.e[i] = (double)(int16_t)(ui16_base_sector_q8_8[i] - TRUE_EDGE[i]) * 360.0 / 65536.0;
        s += r.e[i]; if (r.e[i] < mn) mn = r.e[i]; if (r.e[i] > mx) mx = r.e[i];
        if (fabs(r.e[i]) > fabs(r.worst)) r.worst = r.e[i];
    }
    r.mean = s / 6; r.pp = mx - mn;
    if (!g_measure_pub) return r;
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
    int ok = 0, z = 0, wa = 0, over7 = 0; double vlo = 1e9, vhi = -1, sw = 0, worst = 0, wpp = 0, smean = 0, wmean = 0;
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
    if (!ok) { printf("%-34s %-7s never calibrated in 30 s\n", p->name, boot ? "boot" : "restart"); return; }
    printf("%-34s %-7s %3d/%d arm@%5.1f..%5.1f erps dt0:%3d wrap<25erps:%2d done@%4.1fs | base err |worst| mean %4.1f max %+6.1f >7deg:%3d | offs mean %4.1f max %+5.1f | pp max %5.1f || pub-angle pp mean %4.1f max %5.1f | cosloss mean %5.2f%% max %5.2f%% | Tripple mean %5.2f%% max %5.2f%%\n",
           p->name, boot ? "boot" : "restart", ok, N, vlo, vhi, z, wa, tdone / ok, sw / ok, worst, over7, smean / ok, wmean, wpp,
           sapp / ok, wapp, 100 * scl / ok, 100 * wcl, 100 * str / ok, 100 * wtr);
}

// G: erps per m/s of bike speed. cruise gear: 200 erps @ 25 km/h = 28.8; mid 40; low 57.6
static const prof_t P[] = {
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
#define NP ((int)(sizeof P / sizeof P[0]))
// slow / special cases for the gate check. Steady rides: ramp 20 erps/s to the mean, mean = cap/1.1 so the
// +/-10 % ripple peak never exceeds the cap (cadence = erps/152*60: 54.5/72.7/90.9 erps = 21.5/28.7/35.9 rpm)
static const prof_t S[] = {
    { "slow ride <=60 erps, rip10%",    0, 0, 20, 54.5, 0.10, 0, 0, 0, 0, 0, 60 },
    { "slow ride <=80 erps, rip10%",    0, 0, 20, 72.7, 0.10, 0, 0, 0, 0, 0, 60 },
    { "slow ride <=100 erps, rip10%",   0, 0, 20, 90.9, 0.10, 0, 0, 0, 0, 0, 60 },
    { "slow ride <=100 erps, rip20%",   0, 0, 20, 83.3, 0.20, 0, 0, 0, 0, 0, 60 },
    { "hop 3s (->60) off 5s, launch",   0, 0, 20, 60, 0.10, 3.0, 5.0, 1, 40, 200, 30 },
    { "hop 3s (->120) off 5s, launch",  0, 0, 40, 120, 0.10, 3.0, 5.0, 1, 40, 200, 30 },
    { "crawl 15 erps 10s, then cruise", 15, 10, 40, 200, 0.10, 0, 0, 0, 0, 0, 30 },
    { "crawl 35 erps 10s, then cruise", 35, 10, 40, 200, 0.10, 0, 0, 0, 0, 0, 30 },
    { "chain-lube steady 30 erps",      0, 0, 60, 30, 0, 0, 0, 0, 0, 0, 60 },
    { "bench wheel-lifted 150 erps",    0, 0, 300, 150, 0, 0, 0, 0, 0, 0, 30 },
    { "bench wheel-lifted 60 erps",     0, 0, 120, 60, 0, 0, 0, 0, 0, 0, 60 },
};
#define NS ((int)(sizeof S / sizeof S[0]))

static void env_params(void)
{
    const char *e;
    if ((e = getenv("N1_X"))) C_X = atof(e);
    if ((e = getenv("N1_Y"))) C_Y = atof(e);
    if ((e = getenv("N1_FLOOR"))) C_FLOOR_ERPS = atof(e);
    if ((e = getenv("N1_NSTEADY"))) C_NSTEADY = atoi(e);
    if ((e = getenv("N1_EMA_SH"))) C_EMA_SH = atoi(e);
    if ((e = getenv("N1_ASYM_US"))) ASYM_US = atof(e);
    if ((e = getenv("N1_JIT_US"))) JIT_US = atof(e);
    for (int i = 0; i < 6; i++) TRUE_EDGE[i] = DEFAULT_TAB[i];
    if ((e = getenv("N1_TRUE_PERTURB"))) {   // "d0,d1,..,d5" deg el added to the true edge positions
        double d[6] = {0}; sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf", &d[0], &d[1], &d[2], &d[3], &d[4], &d[5]);
        for (int i = 0; i < 6; i++) TRUE_EDGE[i] = (uint16_t)lround(DEFAULT_TAB[i] + d[i] * 65536.0 / 360.0);
    }
}
static double default_table_err(void)   // worst |default - true| (deg el): what an uncalibrated ride uses
{
    double w = 0;
    for (int i = 0; i < 6; i++) { double e = fabs((double)(int16_t)(DEFAULT_TAB[i] - TRUE_EDGE[i]) * 360.0 / 65536.0); if (e > w) w = e; }
    return w;
}

// one gate x case cell: completion, time to complete, worst sector error, mean offset
typedef struct { int ok, n; double tmean, tmax, wmax, wmean, omax; double aborts; } cell_t;
static cell_t cell(const prof_t *p, int boot, int gate, int N)
{
    cell_t c; memset(&c, 0, sizeof c); c.n = N; g_gate = gate;
    for (int i = 0; i < N; i++) {
        res_t r = run(p, boot);
        c.aborts += r.aborts;
        if (!r.ok) continue;
        c.ok++; c.tmean += r.t_done; if (r.t_done > c.tmax) c.tmax = r.t_done;
        c.wmean += fabs(r.worst); if (fabs(r.worst) > c.wmax) c.wmax = fabs(r.worst);
        if (fabs(r.mean) > c.omax) c.omax = fabs(r.mean);
    }
    if (c.ok) { c.tmean /= c.ok; c.wmean /= c.ok; }
    c.aborts /= N;
    return c;
}
static void print_cell(const cell_t *c, const prof_t *p)
{
    if (!c->ok) { printf(" | never %2.0fs: default %3.1f   ", p->t_end > 0 ? p->t_end : 30.0, default_table_err()); return; }
    printf(" | %3d%% %4.1f/%4.1fs %4.1f/%4.1f %3.1f", 100 * c->ok / c->n, c->tmean, c->tmax, c->wmean, c->wmax, c->omax);
}
static void gates_table(int N)
{
    int G[3] = { 0, 3, 4 }, NG = 3;
    const char *ge = getenv("N1_GATES");   // e.g. "4": print only gate C (sensitivity runs)
    if (ge) { NG = 0; for (const char *q = ge; *q && NG < 3; q++) G[NG++] = *q - '0'; }
    static const char *GN[5] = { "A today", "fix (a) dt!=0", "fix (b) no cancel", "B 100erps+12+cancel", "C steadiness" };
    g_measure_pub = 0;
    printf("Gates: A = today; B = 100 erps (sector dt < 1667 us) + 12 consecutive fronts + cancel on disable;\n"
           "C = like-for-like steadiness |dt_k - dt_k(prev rev)| <= %.0f%% for %d consecutive fronts (%d elec revs = %.1f rotor turns),\n"
           "    floor elec rev <= %.0f us (%.0f erps), drift abort |EMA_1/%d(rev) - rev_at_arm| > %.0f%%, sample > 2x gate sector (%.0f us) aborts,\n"
           "    cancel on disable, no arming while disabled.  Timing model: asym %.1f us, ISR jitter 0..%.1f us; true table = default%s.\n",
           100 * C_X, C_NSTEADY, C_NSTEADY / 6, C_NSTEADY / 6.0 / MOTOR_POLE_PAIRS, (double)c_floor_rev_us(), C_FLOOR_ERPS,
           1 << C_EMA_SH, 100 * C_Y, 2.0 * c_floor_rev_us() / 6, ASYM_US, JIT_US, getenv("N1_TRUE_PERTURB") ? " + perturbation" : "");
    printf("Default-table error vs truth used here (what a never-calibrated ride runs on): %.1f deg el worst\n", default_table_err());
    printf("Cell: completed%% t_done mean/max (s since first enable) | worst sector |err| mean/max over runs (deg el) | max |mean offset|.  C aborts/run in [].\n");
    printf("%-34s %-7s", "case", "mode"); for (int g = 0; g < NG; g++) printf(" | %-31s", GN[G[g]]); printf("\n");
    for (int pass = 0; pass < 2; pass++) {
        const prof_t *L = pass ? S : P; int n = pass ? NS : NP;
        for (int i = 0; i < n; i++)
            for (int boot = 1; boot >= 0; boot--) {
                if (pass == 0 && i == 0 && !boot) continue;
                if (pass == 1 && !boot) continue;          // slow cases: the first assist after power-on only
                printf("%-34s %-7s", L[i].name, boot ? "boot" : "restart");
                cell_t cc[3];
                for (int g = 0; g < NG; g++) { cc[g] = cell(&L[i], boot, G[g], N); print_cell(&cc[g], &L[i]); }
                if (G[NG - 1] == 4) printf(" [%.1f]", cc[NG - 1].aborts);
                printf("\n");
            }
    }
    g_measure_pub = 1;
}
// Q3: steady-speed measurement error vs speed, timing effects and ripple (gate C, which arms on all of these)
static void speed_table(int N)
{
    const double V[3] = { 30, 100, 300 };
    struct { const char *name; double asym, jit, rip; } T[] = {
        { "ideal edges (1 us timer only)", 0, 0, 0 },
        { "ISR entry jitter 0..1.5 us",    0, 1.5, 0 },
        { "rise/fall asym 5 us",           5, 0, 0 },
        { "cadence ripple +/-10 %",        0, 0, 0.10 },
        { "cadence ripple +/-20 %",        0, 0, 0.20 },
        { "jitter 1.5 + asym 5 + rip 10%", 5, 1.5, 0.10 },
    };
    g_measure_pub = 0;
    printf("\nQ3: steady speed, gate C, worst sector |err| mean/max over %d runs (deg el); completion%%; C aborts/run\n", N);
    printf("%-32s", "effect"); for (int k = 0; k < 3; k++) printf(" | %3.0f erps                 ", V[k]); printf("\n");
    for (unsigned j = 0; j < sizeof T / sizeof T[0]; j++) {
        printf("%-32s", T[j].name);
        for (int k = 0; k < 3; k++) {
            prof_t p = { "q3", 0, 0, 0, V[k], T[j].rip, 0, 0, 0, 0, 0, 60 };
            ASYM_US = T[j].asym; JIT_US = T[j].jit;
            cell_t c = cell(&p, 0, 4, N);
            if (c.ok) printf(" | %4.2f/%4.2f %3d%% ab %4.1f   ", c.wmean, c.wmax, 100 * c.ok / c.n, c.aborts);
            else printf(" | never                    ");
        }
        printf("\n");
    }
    ASYM_US = JIT_US = 0;
    g_measure_pub = 1;
}

int main(int argc, char **argv)
{
    int N = argc > 1 ? atoi(argv[1]) : 60;
    const char *mode = argc > 2 ? argv[2] : "partb";
    srand(12345);
    for (int i = 0; i < 6; i++) DEFAULT_TAB[i] = ui16_base_sector_q8_8[i];
    env_params();
    hall_calib_state = HALL_CALIBRATED; set_rotor(0.3);
    ui8_prev_hall_pattern = sector_to_pattern[g_sector];
    bin_errors(TRUE_EDGE, ref64);
    if (!strcmp(mode, "gates")) { gates_table(N); return 0; }
    if (!strcmp(mode, "speed")) { speed_table(N); return 0; }
    printf("VARIANT %d\n", VARIANT);
    printf("DT_US_TO_CALIBRATE = %u us (sector-level gate = %.1f erps for a 60 deg sector)\n",
           (unsigned)DT_US_TO_CALIBRATE, 1e6 / (6.0 * DT_US_TO_CALIBRATE));
    printf("Columns: arm speed range; dt0 = runs armed by the first front (us==0); done = time of HALL_MEASURED;\n"
           "base err = calibrated base angle - true (deg el, sector 0 always 0 by the anchor); offs = mean over 6 sectors;\n"
           "pp = max-min over sectors; pub-angle = PLL published angle error at 200 erps vs perfect table (64 bins/rev);\n"
           "cosloss = 1-mean cos(err) (torque/amp loss); Tripple = max-min of cos(err) over the rev (6-step ripple, fraction of torque)\n");
    for (int i = 0; i < NP; i++) {
        sweep(&P[i], 1, N);
        if (i > 0) sweep(&P[i], 0, N);
    }
    printf("\nExample tables (deg el error per sector 0..5), launch low 1 m/s2, restart mode:\n");
    for (int k = 0; k < 4; k++) { res_t r = run(&P[2], 0); printf("  arm %5.1f erps:", r.v_arm); for (int i = 0; i < 6; i++) printf(" %+5.1f", r.e[i]); printf("\n"); }
    printf("Example tables, heavy crawl 3 erps, restart mode:\n");
    for (int k = 0; k < 4; k++) { res_t r = run(&P[9], 0); printf("  arm %5.1f erps:", r.v_arm); for (int i = 0; i < 6; i++) printf(" %+5.1f", r.e[i]); printf("  base_angle_k (debug units, 256=360):"); for (int i = 0; i < 6; i++) printf(" %u", (ui16_base_sector_q8_8[i] + 128) >> 8); printf("\n"); }
    return 0;
}
