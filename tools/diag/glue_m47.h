// SPDX-License-Identifier: GPL-3.0-only
// glue_m47.h - M47 step 1 (the hub's ruling of 2026-12-09 on research/foc/pedal-start-delay-433-2026-12-09.md, cure 3:
// "the law limits only the excess"). Included by glue_rel_test.c under GLUE_M47: systick.c's update_duty_cycle and
// tq_lim_pass EXECUTED (nothing re-typed), in a closed loop with a plant, through the real order of glue_rel_test's T9
// (ebike_app.c's 25 ms cycle: the enable, then the targets one cycle later; the pass every 5th ms before
// update_duty_cycle; the current's mean one or two passes late).
//
// Three builds per binary, each from the same state and the same inputs:
//   369 = mode 0;  373 = mode 2 at level 900 (path 2, start2 30);  "M3" = mode 3 with the pedals' demand, start3 18 -
// which is cure 3 in glue_rel_m47 (-DTQ_LIM_EXCESS=1) and 433 in glue_rel_m47_433 (TQ_LIM_EXCESS 0; that binary writes
// its numbers to m47_433.txt, read by glue_rel_m47 for the table, and must FAIL the differential: the control).
//
// THE DIFFERENTIAL (glue_rel_m47): "below the demand" = every pass so far in this run with q (raw, counts x 8) under
// 8 x the law's level (the CEILING: the pedals' demand + TQ_LIM_EXCESS_MARGIN, critique Round 15; capped at 500 + 7 x erps). In those passes the law's step is >= 0 (with
// cure 3 that is no limit on the rise), the feed-forward is not armed (band 0), and the law has not ramped down, so the
// start value is today's 30: the duty must equal 369's IN EVERY MS BEFORE the first pass with q >= 8 x level (the
// boundary pass). In the boundary pass itself the feed-forward may take duty (q at or over the demand and the filtered
// speed falling) and from 25 raw (3 counts) over the demand the step is < 0 and the law ramps down; from that pass on
// the duty may differ. Against 373 the same equality holds before the first pass in which 373's own law binds (its step
// under today's up-step, seen as its `acted` counting in update_duty_cycle) or feeds forward, whichever is earlier.
// Also: every assist run (from the battery target's 0 -> > 0) starts at duty 30 or more (the start value); after the law
// has ramped down in an assist run no ms raises the duty by more than today's up-step (no throw-back, no saw-tooth); at a
// held wheel the excess is cut (q from 500 ms on at most the demand + M47_HELD_OVER); above the law's edge all three
// builds are the same ms by ms.
//
// THE PLANT [estimates, stated in the report]: q (counts) first order 4 ms to G x (duty - D0 - 0.866 x motor erps);
// plants S1 (G 17.2, D0 0: research/m27-s1-replay-2026-12-06), H17 / H12 (G 41, D0 17 / 12: the held-wheel line and
// the dead time of review m1). The motor drives the chainring through a one-way clutch: coupled (motor erps = the
// chainring's) while it would push; free (q down to -60, motor erps from m47_free_a erps/s per count above m47_fric
// counts of friction) while it is slower. The battery reading = q x duty / 1016 in 0.16 A steps (25 counts per amp), first order
// 8 ms; the phase reading q / 4. 48 V. The chainring = 2.6 erps per rpm, +-4 % at twice the cadence (the pedal stroke).
// Power mode's battery target, demand and ramps by ebike_app.c's formulas (apply_power_assist, set_motor_ramp; his
// settings: ramp inverse 186 / 70, 0.67 Nm per torque unit). The cadence reading and the torque are the scenario's.
#include <math.h>
#define M47_MS          32000   // (the steady scenario: 32 s)
// THE ROTOR'S WEIGHT, corrected 2026-12-11 (it was 60 and 5 counts, a guess): 12 erps/s per count (8-16) above 6 counts of
// friction, from the first two recorded spin-ups of the bike's motor (ebike-docs research/recordings/2026-12-11_s32_i1_Start:
// 117 erps/s at 15.3 counts, _s32_i2_Steady at 3.9 s: about 450 at 36-48, that current taken from the battery's); the slip
// model's own estimate (feel_sim/slip_harness.c, J_ROT 1.5e-4 kg m2) is 15. M47_FREE_A=8 / 16 in the environment: the spread,
// by hand before an image is offered
static double m47_free_a = 12.0, m47_fric = 6.0;
#define M47_HELD_OVER   60      // counts
#define M47_RUNS_MAX    2000

typedef struct { double G, D0; const char *name; } m47_plant_t;
static const m47_plant_t m47_plants[] = { { 17.2, 0.0, "S1" }, { 41.0, 17.0, "H17" }, { 41.0, 12.0, "H12" } };
#define M47_NPLANT (sizeof(m47_plants) / sizeof(m47_plants[0]))

static uint32_t m47_slip_ms = 150;     // the regrip: how long the chain is off
enum { SC_START, SC_HELD, SC_REPUSH12, SC_REPUSH25, SC_KERB, SC_REGRIP, SC_ABOVE, SC_TWICE, SC_N };
static const char *const m47_sc_name[SC_N] = { "start from rest", "held start (8a)", "re-push 12 km/h", "re-push 25 km/h",
                                               "kerb at 12 km/h", "regrip at 25 km/h", "above 220 erps", "held, 75 ms off, held" };
static const uint32_t m47_sc_len[SC_N] = { 4000, 3000, 3000, 3000, 3000, 3000, 2500, 3000 };
// Round 15 (the margin): SC_STEADY, outside the sweep - steady first-level pedalling, 32 s at m47_cad_rp rpm and
// m47_kmh_steady km/h from a re-push; the law's counts (down, feed-forward passes) over the last 30 s
#define SC_STEADY       SC_N
#define M47_STEADY_MS   32000u
#define M47_STEADY_T0   2000u
static double m47_cad_rp = 56.0;        // the re-push scenarios' cadence (rpm); the floor runs 45 / 56 / 71
static double m47_kmh_steady = 12.0;
static double m47_noise = 0.0;          // +- counts of uniform noise on the law's pass mean (H3: 8-56 counts pass to pass)
static uint32_t m47_rng = 1u;
static uint32_t m47_level_set = TQ_LIM_LEVEL_MAX;      // the law's level setting (300 ... 900; 373's and the runs': 900)
static double m47_over_line = (double) TQ_LIM_EXCESS_MARGIN;  // `over [LINE]`: the line above the demand the overshoot is measured from
static double m47_unif(void) { m47_rng = m47_rng * 1103515245u + 12345u; return ((m47_rng >> 8) & 0xFFFFu) / 32767.5 - 1.0; }
#define M47_EVENT_DEFAULT 2000u   // kerb / regrip: the event; above: the torque step at 1000
static uint32_t m47_event_ms = M47_EVENT_DEFAULT;
#define M47_EVENT_MS    m47_event_ms

// the scenario at ms t: the cadence reading (rpm, 0 = none), the torque (Nm), the wheel (km/h), the chainring (erps; -1:
// the chain is off - no constraint), held
typedef struct { double cad, nm, kmh, c; int slip; } m47_in_t;
#ifdef GLUE_M47W
static int m47w_on;                     // (glue_m47w.h)
#endif
static int m47_steep;                  // SC_START's cranks as the first recorded start's: 60 rpm in 1.4 s, not 4
static double m47_ripple = 0.04;        // the chainring's speed ripple at twice the cadence (+-, a share)
static m47_in_t m47_scene(int sc, uint32_t t, double nm)
{
    m47_in_t s = { 0, nm, 0, 0, 0 };
    double ripple = 1.0;
    if (sc == SC_STEADY) {
        s.cad = m47_cad_rp; s.kmh = m47_kmh_steady;
        s.c = m47_cad_rp * 2.6 * (1.0 + m47_ripple * sin(2.0 * M_PI * (2.0 * m47_cad_rp / 60.0) * t / 1000.0));
        return s;
    }
    switch (sc) {
    case SC_START: {                                    // 0 -> 60 rpm and 0 -> 20 km/h in 4 s; the reading 7 rpm first
        double cad = 60.0 * t / 4000.0;
        if (m47_steep) { cad = 43.0 * t / 1000.0; if (cad > 60.0) cad = 60.0; }
        s.cad = (cad < 7.0) ? 7.0 : cad; s.kmh = 20.0 * t / 4000.0; s.c = cad * 2.6;
        ripple = 1.0 + m47_ripple * sin(2.0 * M_PI * (2.0 * cad / 60.0) * t / 1000.0);
        s.c *= ripple;
        break; }
    case SC_HELD:                                       // smoke 8a: the wheel held, a creeping crank read at 15 rpm
        s.cad = 15.0; s.kmh = 0.0; s.c = 0.0; break;
    case SC_TWICE:                                      // held 1.5 s, released 75 ms (the target 0 for three cycles; the
        s.cad = (t >= 1500u && t < 1575u) ? 0.0 : 15.0; s.kmh = 0.0; s.c = 0.0; break;     // motor still on), held again
    case SC_REPUSH12: case SC_REPUSH25: case SC_KERB: case SC_REGRIP:
        s.cad = m47_cad_rp; s.kmh = (sc == SC_REPUSH25 || sc == SC_REGRIP) ? 25.0 : 12.0;
        s.c = m47_cad_rp * 2.6 * (1.0 + m47_ripple * sin(2.0 * M_PI * (2.0 * m47_cad_rp / 60.0) * t / 1000.0));
        if (sc == SC_KERB && t >= M47_EVENT_MS) {       // the wheel stops in 100 ms; the cranks with it; the reading
            double k = (t - M47_EVENT_MS) / 100.0;       // times out 224 ms after the last edge
            s.c = (k >= 1.0) ? 0.0 : s.c * (1.0 - k);
            s.kmh = (k >= 1.0) ? 0.0 : 12.0 * (1.0 - k);
            s.cad = (t >= M47_EVENT_MS + 100u + 224u) ? 0.0 : m47_cad_rp;
#ifdef GLUE_M47W
            if (m47w_on) s.cad = (k >= 1.0) ? 0.0 : m47_cad_rp * (1.0 - k);     // (the crank itself: the reading times out in m47w_ms)
#endif
        }
        if (sc == SC_REGRIP && t >= M47_EVENT_MS && t < M47_EVENT_MS + m47_slip_ms) {   // the chain off
            s.slip = 1;
            if (t >= M47_EVENT_MS + 25u) s.nm = 0.0;    // the torque sensor reads no force
        }
        break;
    case SC_ABOVE:                                      // 90 rpm (234 erps), 30 km/h, 10 Nm then the push
        s.cad = 90.0; s.kmh = 30.0; s.c = 90.0 * 2.6; s.nm = (t < 1000u) ? 10.0 : nm; break;
    }
    return s;
}

// ebike_app.c's set_motor_ramp and map_ui8 (common.c), his defaults 186 / 70
static uint8_t m47_map(uint8_t in, uint8_t in_min, uint8_t in_max, uint8_t out_min, uint8_t out_max)
{
    if (in <= in_min) return out_min;
    if (in >= in_max) return out_max;
    if (out_max < out_min) return out_min - (uint8_t) (((uint8_t) (in - in_min) * (uint8_t) (out_min - out_max)) / (uint8_t) (in_max - in_min));
    return out_min + (uint8_t) (((uint8_t) (in - in_min) * (uint8_t) (out_max - out_min)) / (uint8_t) (in_max - in_min));
}
static void m47_ramps(double kmh, uint8_t cad, uint8_t *up, uint8_t *down)
{
    uint16_t w = (uint16_t) (kmh * 10.0);
    if (w >= 200) { *up = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN; *down = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN; return; }
    uint8_t a = m47_map((uint8_t) (w >> 2), 10, 50, 186, PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
    uint8_t b = m47_map(cad, 20, 70, 186, PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
    *up = (b < a) ? b : a;
    a = m47_map((uint8_t) (w >> 2), 10, 50, 70, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
    b = m47_map(cad, 20, 70, 70, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
    *down = (b < a) ? b : a;
}

enum { B369, B373, BM3, B_N };
static const char *const m47_bname[B_N] = { "369", "373", "M3" };

typedef struct {
    uint16_t duty[M47_MS];
    int16_t  q[M47_MS];             // counts
    int16_t  m[M47_MS];             // the motor's erps (the plant)
    uint8_t  pass_below[M47_MS];    // M3: every pass so far below the demand; 373: its law has not limited a ms so far (acted / feed-forward)
    uint8_t  passed[M47_MS];        // 1: the boundary has been passed at or before this ms
    uint8_t  down_seen[M47_MS];     // M3: the law ramped down in this assist run (as of this ms, before its update)
    uint8_t  run_start[M47_MS];     // the first ms of an assist run (battery target 0 -> > 0)
    uint16_t up[M47_MS];            // today's up-step this ms
    uint32_t n;
    uint32_t dem_max;               // the largest level used (counts)
    // the metrics
    int32_t t_first, t_half, t_catch, t_dem;
    double peak, peak_event, mean_tail, lo_tail, hi_tail, over_ms;
    double stall_per_s;             // the stall sum's growth, counts^2 x ticks a second, held scenarios
    uint32_t e04_s;                 // the stall rule's E04 time (s), 0 = not within 600 s at this rate
    uint32_t ff_n, down_n, acted_n; // SC_STEADY: the law's feed-forward passes, ramp-down passes, acted ms over the last 30 s
    double over_ceil_ms;            // ms with q above the demand + m47_over_line (default: the margin)
    double ev_ms, ev_peak;          // the FIRST stretch of ms above that line: its length and its largest q above the line
    int ev_state;                   // 0 not yet, 1 in it, 2 over
    double over_ceil;               // the largest q above the demand + m47_over_line (the same line for all builds)
} m47_trace_t;

static m47_trace_t m47_tr[B_N];
#ifdef GLUE_M47W
#ifdef GLUE_IMAGE1
#include "glue_image1.h"    // image 1: the effort and the catch-up
#endif
#include "glue_m47w.h"      // Part A: the torque wave through 433's torque code
#endif

static uint32_t m47_ped_dem(uint32_t level, uint32_t delta)
{
    uint32_t d = (level * delta * TQ_LIM_PED_K) >> 11;
    return (d > TQ_LIM_LEVEL_MAX) ? TQ_LIM_LEVEL_MAX : d;
}
static uint8_t m47_batt_target(uint32_t level, uint32_t delta, uint32_t cad)
{
    uint32_t tq_x100 = delta * 67u;
    uint32_t p = ((cad * level) * tq_x100) >> 8;
    uint32_t t = (p * 1000u) / 48000u;
    uint16_t a = (uint16_t) t / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
    return (a > 143u) ? 143u : (uint8_t) a;
}

// one run: build b, scenario sc, level value, Nm, plant, cycle phase (0 ... 4), lag (1, 2)
#if TQ_LIM_EXCESS
// M47 F1 / F4 (the review of 461): per pass of the cure's build, in the passes where the excess law acts -
//   (c) the feed-forward's arming, positively: at or over the ceiling with a fall, the pass takes duty (ff_due > 0);
//   373 (TQ_LIM_EXCESS_373 only): the kept 373-step equals 373's law at the level setting on the same q, and wherever
//   373's band arms the feed-forward (q >= the level setting - its band, a fall) the pass takes duty too; and per ms,
//   a rise of the duty is never more than that 373-step (from duty 30 on: the start value is today's)
_Static_assert(TQ_LIM_EXCESS_MARGIN == 60u, "M47: the margin is 60 by the hub's ruling of 2026-12-09");
// M47 F1 (the hub's bound (2), 2026-12-09): +0 wherever 373's own peak is 1,000 counts or more (near the trip): every such
// run counted, the ones above 373 listed; the runs found listed for the package
static long m47_hi_n, m47_hi_bad;
static FILE *m47_near;      // every such run, one line (m47_373_near.txt)
static void m47_hi(const char *sc, uint32_t lv, double nm, const char *pl, uint32_t ph, uint32_t lag, double p373, double pm3, int quiet)
{
    if (p373 < 1000.0) return;
    m47_hi_n++;
    if (pm3 > p373) m47_hi_bad++;
    if (m47_near)
        fprintf(m47_near, "%s|%u|%.0f|%s|%u|%u|373 %.0f|this %.0f|%+.0f%s\n", sc, lv, nm, pl, ph, lag, p373, pm3, pm3 - p373, quiet ? "|kerb at demand 900" : "");
    (void) quiet;
    if (pm3 > p373)
        printf("    373 at 1,000 or more: %s, level %u, %.0f Nm, %s, phase %u, lag %u: 373 %.0f, this build %.0f (%+.0f)%s\n",
               sc, lv, nm, pl, ph, lag, p373, pm3, pm3 - p373, (pm3 > p373) ? "  ABOVE" : "");
}
static long m47_ffc_n, m47_ffc_bad, m47_s373_n, m47_s373_bad, m47_ff373_n, m47_ff373_bad, m47_up373_n, m47_up373_bad;
static void m47_pass_check(uint32_t sp0)
{
    if (!(tq_lim.flags & TQ_LIM_F_ACT) || !tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem)) return;
    uint32_t spd = tq_lim_spd_prev;                     // (the pass's own speed, clamped, as it stored it)
    uint32_t fall = (sp0 > spd) ? sp0 - spd : 0u;
    int32_t q = tq_lim.q;
    uint32_t ff_on = fall && tq_lim_ff_k(&tq_lim) && tq_lim_ff_max(&tq_lim) && (tq_lim_path(&tq_lim) == TQ_LIM_PATH_FF);
    if (ff_on && q >= (int32_t) (tq_lim.level_used * 8u)) { m47_ffc_n++; if (!tq_lim.ff_due) m47_ffc_bad++; }
#if TQ_LIM_EXCESS_373
    int32_t L = (int32_t) tq_lim_level(&tq_lim);
    int32_t s3 = ((L * 8 - q) * (int32_t) tq_lim_gain(&tq_lim)) / 512;
    if (s3 > TQ_LIM_NO_LIMIT) s3 = TQ_LIM_NO_LIMIT;
    if (s3 < -TQ_LIM_NO_LIMIT) s3 = -TQ_LIM_NO_LIMIT;
    m47_s373_n++; if (tq_lim_step373 != s3) m47_s373_bad++;
    int32_t band = ((L >> 1) < (int32_t) TQ_LIM_FF_BAND) ? (L >> 1) : (int32_t) TQ_LIM_FF_BAND;
    if (ff_on && q >= (L - band) * 8) { m47_ff373_n++; if (!tq_lim.ff_due) m47_ff373_bad++; }
#endif
}
#endif
#ifdef GLUE_M49
// M49 (469's delta review: G1 and D4 (c); the hub's dispatch of 2026-12-10). Hooks of m47_run, used by m49_main only:
//   m49_latch_at - the ms from which z_tq_grade.tq_latch is 1 (the latched law in every pass from then on);
//   m49_nonfresh - passes that are NOT fresh: the first pass after every enable, and every 3rd pass;
// and per pass the SHADOW of 373's own kept step (tq_lim_step's s->step in mode 2: NO_LIMIT out of force and in mode 0,
// kept in a pass that is not fresh, the formula at the level setting in a fresh pass in force), compared with
// tq_lim_step373 after every pass; with the latch on, the mode in force after every pass
static uint32_t m49_latch_at = 0xFFFFFFFFu;
static int m49_nonfresh;
static uint32_t m49_off_from = 0xFFFFFFFFu, m49_off_to;    // the link writes mode 0 in [from, to), then mode 3 again
static long m49_s_n, m49_s_bad, m49_stale_n, m49_mode_n, m49_mode_bad;
static int32_t m49_shadow;
#endif
static void m47_run(m47_trace_t *o, int b, int sc, uint32_t level_v, double nm, const m47_plant_t *pl, uint32_t phase, uint32_t lag)
{
    memset(o, 0, sizeof(*o));
    tq_on();
    m47_rng = 1u + phase * 7u + lag;
    memset(&z_tq_grade, 0, sizeof(z_tq_grade)); memset(&z_tq_stall, 0, sizeof(z_tq_stall));
#ifdef GLUE_M49
    tq_lim_step373 = (int16_t) TQ_LIM_NO_LIMIT; m49_shadow = TQ_LIM_NO_LIMIT;  // (the power-on value)
    uint32_t m49_k = 0, m49_was_on = 0;
#endif
    tq_lim.mode = (b == B369) ? TQ_LIM_MODE_OFF : ((b == B373) ? TQ_LIM_MODE_ACT : TQ_LIM_MODE_ACT_SCALED);
#ifdef GLUE_IMAGE1
    ui8_target_cycles = 0; ui16_controller_catch_up_erps = 0; catch_up_on = 0; g_erps = 0; catch_up_pass(); i1_erps = i1_fronts = 0; i1_turned = i1_front_at = 0;
#endif
    tq_lim.path = TQ_LIM_PATH_FF; tq_lim.level = (b == BM3) ? m47_level_set : TQ_LIM_LEVEL_MAX; tq_lim.start2 = TQ_LIM_START_TODAY;
    z_tq_start3 = 18; tq_lim_thr_cmd = 0; tq_ped_dem = 0; ui16_adc_throttle = 0;
#if TQ_LIM_EXCESS
    tq_excess_down = 0;
#endif
    g_riding_mode = 1; ui8_test_mode_flag = 0; foc_rel.flags = 0; phase_trip.count = 0; ui8_brake_state = 0;
    ui8_motor_enabled = 0; ui8_controller_duty_cycle_target = 0; ui8_controller_adc_battery_current_target = 0;
    ui16_g_duty_cycle = 0; ui16_motor_speed_erps = 0; i32_pll_velocity_filt_q8_8X1024 = 0; tq_lim_spd_prev = 0;
    ui8_controller_duty_cycle_ramp_up_inverse_step_prev = 0; ui8_controller_duty_cycle_ramp_down_inverse_step_prev = 0;
    ui16_adc_voltage = 700; ui16_adc_voltage_cut_off = 500; ui16_adc_motor_phase_current_max = 187;
    ui8_adc_battery_current_max = 143; ui8_overshoot_ref_cap = 143; ui32_adc_battery_current_15b = 0;
    ui8_adc_battery_current_filtered = 0; ui16_adc_motor_phase_current = 0;
    duty_limit_active = false; fault_phase_current_peak = false; fault_idc_fast = false;
    double q = 0.0, m = 0.0, batt = 0.0, erps_f = 0.0, win = 0.0, mean[3] = { 0, 0, 0 };
    int coupled = 0, below = 1, was_released = 1, in_run = 0, down_run = 0;
    uint32_t target_next = 0;
    uint32_t len = (sc == SC_STEADY) ? M47_STEADY_MS : m47_sc_len[sc];
    uint32_t ff0s = 0, down0s = 0, acted0s = 0;
    uint32_t delta_last = 0, dem_now = 0;
    o->t_first = o->t_half = o->t_catch = o->t_dem = -1;
    o->lo_tail = 1e9; o->hi_tail = -1e9;
    double tail_sum = 0.0; uint32_t tail_n = 0;
    uint32_t t_on = 0xFFFFFFFFu;                        // the app's first cycle with a battery target above 0
    if (sc == SC_ABOVE) {                               // already riding above the edge: coupled, enabled, at the duty
        m = 90.0 * 2.6; coupled = 1; erps_f = m;       // for about 30 counts
        ui16_g_duty_cycle = (uint16_t) ((0.866 * m + pl->D0 + 30.0 / pl->G) * 256.0);
        ui8_motor_enabled = 1; ui16_motor_speed_erps = (uint16_t) m; tq_lim_spd_prev = 234;
        q = 30.0; mean[0] = mean[1] = mean[2] = 30.0;
        ui8_controller_adc_battery_current_target = m47_batt_target(level_v, 15u, 90u);    // the targets of 10 Nm already
        ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max;
    }
    double stall_first = -1.0; uint32_t stall_t0 = 0;
#ifdef GLUE_M47W
    if (m47w_on) m47w_begin(nm, 7u + phase);
#endif
    for (uint32_t t = 0; t < len; t++) {
        m47_in_t s = m47_scene(sc, t, nm);
#ifdef GLUE_IMAGE1
        ui32_ms_counter = 100000u + t;
#endif
#ifdef GLUE_M47W
        if (m47w_on) m47w_ms(&s, t);
#endif
        if (((t + phase) % 25u) == 0u) {                // ebike_app.c's cycle
            uint32_t cad = (uint32_t) (s.cad + 0.5);
            uint32_t delta = (uint32_t) (s.nm / 0.67 + 0.5);
            if (delta > 80u) delta = 80u;
#ifdef GLUE_M47W
            if (m47w_on) delta = m47w_cycle(&cad);
#endif
            uint32_t tgt = cad ? m47_batt_target(level_v, delta, cad) : 0u;
#ifdef GLUE_IMAGE1
            i1_cycle(cad, s.kmh, ui8_controller_adc_battery_current_target, tgt);
#endif
            uint32_t dem = cad ? m47_ped_dem(level_v, delta) : 0u;
            uint8_t up, down; m47_ramps(s.kmh, (uint8_t) cad, &up, &down);
            ui8_controller_duty_cycle_ramp_up_inverse_step = up; ui8_controller_duty_cycle_ramp_down_inverse_step = down;
            tq_ped_dem = (uint16_t) dem; dem_now = dem; delta_last = delta;
            if (ui8_motor_enabled) {
                ui8_controller_adc_battery_current_target = (uint8_t) tgt;
                ui8_controller_duty_cycle_target = tgt ? ui8_pwm_duty_cycle_max : 0u;
            }
            if (!ui8_motor_enabled && tgt) ui8_motor_enabled = 1;          // the enable, last in the cycle
            else if (ui8_motor_enabled && !tgt && (ui16_motor_speed_erps == 0u) && (ui16_g_duty_cycle == 0u)) {
                ui8_motor_enabled = 0; ui8_controller_adc_battery_current_target = 0; ui8_controller_duty_cycle_target = 0;
            }
#ifdef GLUE_M47W
            if (m47w_on && m47w_post_cycle()) tgt = 0u;
#endif
            target_next = tgt;
            if (tgt && t_on == 0xFFFFFFFFu) t_on = t;  // t = 0 of the timings: the app's first cycle with a target
        }
        (void) delta_last; (void) target_next;
        uint32_t tgt_now = ui8_controller_adc_battery_current_target;
        if (!tgt_now || !ui8_motor_enabled) { was_released = 1; in_run = 0; down_run = 0; }
        else if (was_released) { was_released = 0; in_run = 1; o->run_start[t] = 1; }
        t_ramp_up_delay = 0;
#ifdef GLUE_IMAGE1
        i1_hall(m, t);
#endif
        if ((t % 5u) == 0u) {                           // the pass
            mean[2] = mean[1]; mean[1] = mean[0]; mean[0] = win / 5.0; win = 0.0;
            double mq = mean[lag - 1u] + ((m47_noise > 0.0) ? m47_noise * m47_unif() : 0.0);
            lead_trim_obs.iq_corr = (int16_t) (mq * 8.0); lead_trim_obs.id_corr = 0;
#ifdef GLUE_IMAGE1
            g_erps = i1_erps;
#endif
            ui16_motor_speed_erps = (uint16_t) (m + 0.5);
#if TQ_LIM_EXCESS
            uint32_t sp0 = tq_lim_spd_prev;
#endif
#ifdef GLUE_M49
            uint32_t fr = 1u, back = 0u;
            if (b == BM3 && t >= m49_off_from) {
                if (t < m49_off_to) tq_lim.mode = TQ_LIM_MODE_OFF;
                else if (tq_lim.mode == TQ_LIM_MODE_OFF) { tq_lim.mode = TQ_LIM_MODE_ACT_SCALED; back = 1u; }
            }
            if (m49_nonfresh) fr = !(((m49_k % 3u) == 1u) || (ui8_motor_enabled && !m49_was_on) || back);
            m49_was_on = ui8_motor_enabled; m49_k++;
            if (t >= m49_latch_at) z_tq_grade.tq_latch = 1u;
            tq_pass(fr, (uint32_t) (erps_f + 0.5));
            if (b == BM3) {
                if (!(tq_lim.flags & TQ_LIM_F_IN_FORCE) || (tq_lim_mode(&tq_lim) == TQ_LIM_MODE_OFF)) m49_shadow = TQ_LIM_NO_LIMIT;
                else if (fr) {
                    int32_t L = (int32_t) tq_lim_level(&tq_lim);
                    int32_t s3 = ((L * 8 - tq_lim.q) * (int32_t) tq_lim_gain(&tq_lim)) / 512;
                    m49_shadow = (s3 > TQ_LIM_NO_LIMIT) ? TQ_LIM_NO_LIMIT : ((s3 < -TQ_LIM_NO_LIMIT) ? -TQ_LIM_NO_LIMIT : s3);
                } else m49_stale_n++;
                m49_s_n++; if (tq_lim_step373 != m49_shadow) m49_s_bad++;
                if (z_tq_grade.tq_latch) { m49_mode_n++; if (tq_lim.mode != TQ_LIM_MODE_ACT) m49_mode_bad++; }
            }
            if (!m49_nonfresh && (m49_latch_at == 0xFFFFFFFFu) && (b == BM3)) m47_pass_check(sp0);
#else
            tq_pass(1, (uint32_t) (erps_f + 0.5));
#if TQ_LIM_EXCESS
            if (b == BM3) m47_pass_check(sp0);
#endif
#endif
            uint32_t lev = tq_lim.level_used;
            if (lev > o->dem_max) o->dem_max = lev;
            if (b == BM3 && (tq_lim.flags & TQ_LIM_F_IN_FORCE) && (int32_t) tq_lim.q >= (int32_t) (8u * lev)) below = 0;
            if ((tq_lim.flags & TQ_LIM_F_ACT) && tq_lim.step < 0 && in_run) down_run = 1;
            if (sc == SC_STEADY && t == M47_STEADY_T0) { ff0s = tq_lim.ff_passes; down0s = tq_lim.down; acted0s = tq_lim.acted; }
        }
        o->down_seen[t] = (uint8_t) down_run;
        o->pass_below[t] = (uint8_t) below;
        o->up[t] = duty_up_step();
        // the readings for this ms
        batt += ((q > 0 ? q * (ui16_g_duty_cycle / 256.0) / 1016.0 : 0.0) - batt) / 8.0;
        ui8_adc_battery_current_filtered = (uint8_t) ((batt > 255.0) ? 255.0 : batt);
        ui32_adc_battery_current_15b = (uint32_t) (batt * 32.0);
        ui16_adc_motor_phase_current = (uint16_t) ((q > 0) ? q / 4.0 : 0.0);
        uint32_t acted0 = tq_lim.acted, ff0 = tq_lim.ff_due;
#if TQ_LIM_EXCESS_373
        uint32_t d0 = ui16_g_duty_cycle;
        int32_t s3now = tq_lim_step373;
        uint32_t ex = (b == BM3) && (tq_lim.flags & TQ_LIM_F_ACT) && tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem);
#endif
        update_duty_cycle();
#if TQ_LIM_EXCESS_373
        if (ex && (d0 >= (30u << 8)) && (ui16_g_duty_cycle > d0)) {
            m47_up373_n++;
            if ((int32_t) (ui16_g_duty_cycle - d0) > ((s3now > 0) ? s3now : 0)) m47_up373_bad++;
        }
#endif
        o->up[t] = duty_up_step();
        if (b == B373 && ((tq_lim.acted != acted0) || ff0)) { below = 0; o->pass_below[t] = 0; }   // 373's law limited in this ms
        // the plant
        double v = ui16_g_duty_cycle / 256.0 - pl->D0; if (v < 0.0) v = 0.0;
        if (!s.slip && (coupled || m >= s.c)) { coupled = 1; m = s.c; }     // coupled: the chainring's speed
        double qt = pl->G * (v - 0.866 * m);
        if (coupled && !s.slip && qt < 0.0) coupled = 0;
        if (s.slip) coupled = 0;
        if (!coupled && qt < -60.0) qt = -60.0;
        q += (qt - q) / 4.0;
        if (!coupled) {
            m += m47_free_a * (q - ((m > 0.5) ? m47_fric : 0.0)) * 0.001;
            if (m < 0.0) m = 0.0;
            if (!s.slip && m >= s.c) { coupled = 1; m = s.c; }
        }
        erps_f += (m - erps_f) / 8.0;
        win += q;
        o->duty[t] = ui16_g_duty_cycle; o->q[t] = (int16_t) q; o->m[t] = (int16_t) m; o->n = t + 1;
#ifdef GLUE_M47W
        if (m47w_on) m47w_obs(b, t, tgt_now, coupled);
#endif
        // the metrics (t from the first battery target above 0)
        if (t_on != 0xFFFFFFFFu) {
            int32_t tt = (int32_t) (t - t_on);
            if (coupled && o->t_catch < 0) o->t_catch = tt;
            if (coupled && q >= 10.0 && o->t_first < 0) o->t_first = tt;
            if (dem_now && coupled && q >= dem_now / 2.0 && o->t_half < 0) o->t_half = tt;
            if (dem_now && coupled && q >= dem_now && o->t_dem < 0) o->t_dem = tt;
        }
        if (q > o->peak) o->peak = q;
        if ((sc == SC_KERB || sc == SC_REGRIP) && t >= M47_EVENT_MS && t < M47_EVENT_MS + ((sc == SC_REGRIP) ? m47_slip_ms + 550u : 700u) && q > o->peak_event) o->peak_event = q;
        if (dem_now && q > dem_now + 40.0) o->over_ms += 1.0;
        if (dem_now && q > dem_now + m47_over_line) o->over_ceil_ms += 1.0;
        if (dem_now && o->ev_state < 2) {
            double x = q - (dem_now + m47_over_line);
            if (x > 0.0) { o->ev_state = 1; o->ev_ms += 1.0; if (x > o->ev_peak) o->ev_peak = x; }
            else if (o->ev_state == 1) o->ev_state = 2;
        }
        if (dem_now && q - (dem_now + m47_over_line) > o->over_ceil) o->over_ceil = q - (dem_now + m47_over_line);
        uint32_t tail0 = (sc == SC_KERB || sc == SC_REGRIP) ? 1000u : ((sc == SC_ABOVE || sc == SC_STEADY) ? 2000u : len - 1000u);
        uint32_t tail1 = (sc == SC_KERB || sc == SC_REGRIP) ? 2000u : len;
        if (sc == SC_TWICE) { tail0 = 2000u; tail1 = len; }
        if (t >= tail0 && t < tail1) {
            tail_sum += q; tail_n++;
            if (q < o->lo_tail) o->lo_tail = q;
            if (q > o->hi_tail) o->hi_tail = q;
        }
        // the stall rule (tq_lim.h, executed) every 100 ms in the held scenarios: the sum's growth over the run's last 2 s
        if ((sc == SC_HELD) && (t % 100u) == 0u) {
            tq_stall_tick(&z_tq_stall, 0u, 1u, 0, (int32_t) (q * 8.0), TQ_LIM_STALL_DEFAULT, tgt_now == 0u, !ui8_motor_enabled);
            if (t == 1000u) { stall_first = z_tq_stall.sum; stall_t0 = t; }
        }
    }
    o->mean_tail = tail_n ? tail_sum / tail_n : 0.0;
    if (sc == SC_STEADY) { o->ff_n = tq_lim.ff_passes - ff0s; o->down_n = tq_lim.down - down0s; o->acted_n = tq_lim.acted - acted0s; }
    if (sc == SC_HELD && stall_first >= 0.0) {
        o->stall_per_s = (z_tq_stall.sum - stall_first) * 1000.0 / (double) (len - 100u - stall_t0);
        double budget = (double) TQ_LIM_STALL_DEFAULT * TQ_STALL_TICKS_S * TQ_STALL_RATE;
        o->e04_s = (o->stall_per_s > 0.0) ? (uint32_t) (budget / o->stall_per_s + 0.5) : 0u;
        if (o->e04_s > 600u) o->e04_s = 0u;
    }
}

// ---- the checks of one (scenario, level, Nm, plant, phase, lag): the three builds' traces in m47_tr
static long m47_d1_bad, m47_d1_runs, m47_d2_bad, m47_d3_bad, m47_d3_runs, m47_d4_bad, m47_d5_bad, m47_d6_bad, m47_div_after_sum;
static long m47_d1_none;    // runs that never reached the boundary
static int m47_quiet;       // the control (433): its broken checks are expected - counted, not shown
// the pairs (cure 3 against 373 in the same run): the response's lag, the steady assist, the peak, the time over the demand
static int32_t m47_lag_first[SC_N], m47_lag_half[SC_N], m47_never[SC_N];
static double m47_mean_ratio[SC_N] = { 9, 9, 9, 9, 9, 9, 9, 9 }, m47_mean_diff[SC_N], m47_peak_diff[SC_N], m47_over_ms[SC_N], m47_over_ms373[SC_N];
static int m47_pairs_set;
static char m47_lag_who[SC_N][96];
static int m47_report_bad(const char *what, int sc, uint32_t lv, double nm, const m47_plant_t *pl, uint32_t ph, uint32_t lag, long ms)
{
    static int shown;
    if (!m47_quiet && shown++ < 6) printf("  M47 %s: %s, level %u, %.0f Nm, plant %s, phase %u, lag %u: ms %ld\n", what, m47_sc_name[sc], lv, nm, pl->name, ph, lag, ms);
    return 1;
}
static void m47_check(int sc, uint32_t lv, double nm, const m47_plant_t *pl, uint32_t ph, uint32_t lag)
{
    const m47_trace_t *z = &m47_tr[B369], *a = &m47_tr[B373], *c = &m47_tr[BM3];
    uint32_t n = c->n;
    if (!m47_pairs_set) { for (int k = 0; k < SC_N; k++) { m47_lag_first[k] = m47_lag_half[k] = -100000; m47_peak_diff[k] = -1e9; } m47_pairs_set = 1; }
    if (c->t_first >= 0 && a->t_first >= 0 && c->t_first - a->t_first > m47_lag_first[sc]) {
        m47_lag_first[sc] = c->t_first - a->t_first;
        snprintf(m47_lag_who[sc], sizeof m47_lag_who[sc], "level %u, %.0f Nm, %s, phase %u, lag %u: %d / %d ms", lv, nm, pl->name, ph, lag, c->t_first, a->t_first);
    }
    if (c->t_half >= 0 && a->t_half >= 0 && c->t_half - a->t_half > m47_lag_half[sc]) m47_lag_half[sc] = c->t_half - a->t_half;
    if ((c->t_first < 0) != (a->t_first < 0)) m47_never[sc]++;
    if (a->mean_tail > 5.0 && c->mean_tail / a->mean_tail < m47_mean_ratio[sc]) { m47_mean_ratio[sc] = c->mean_tail / a->mean_tail; m47_mean_diff[sc] = c->mean_tail - a->mean_tail; }
    if (c->peak - a->peak > m47_peak_diff[sc]) m47_peak_diff[sc] = c->peak - a->peak;
#if TQ_LIM_EXCESS_373
    m47_hi(m47_sc_name[sc], lv, nm, pl->name, ph, lag, a->peak, c->peak, 0);
#endif
    if (c->over_ms > m47_over_ms[sc]) m47_over_ms[sc] = c->over_ms;
    if (a->over_ms > m47_over_ms373[sc]) m47_over_ms373[sc] = a->over_ms;
    // D1: = 369 before the boundary pass (M47 F1, TQ_LIM_EXCESS_373: = 373 - the old D1 is retired for that build: 373's
    // own law now acts below the ceiling, by the hub's ruling)
#if TQ_LIM_EXCESS_373
    const m47_trace_t *d1ref = a;
#else
    const m47_trace_t *d1ref = z;
#endif
    long first_div = -1, boundary = -1;
    for (uint32_t t = 0; t < n; t++) {
        if (boundary < 0 && !c->pass_below[t]) boundary = t;
        if (first_div < 0 && c->duty[t] != d1ref->duty[t]) first_div = t;
    }
    m47_d1_runs++;
    if (boundary < 0) m47_d1_none++;
    if (first_div >= 0 && (boundary < 0 || first_div < boundary)) { m47_d1_bad++; m47_report_bad(TQ_LIM_EXCESS_373 ? "D1 (= 373 under the ceiling) broken" : "D1 (= 369 under the demand) broken", sc, lv, nm, pl, ph, lag, first_div); }
    if (first_div >= 0 && boundary >= 0 && first_div >= boundary) m47_div_after_sum += first_div - boundary;
    // D2: = 373 before the earlier of the boundary and 373's own binding / feed-forward
    long b2 = boundary, first2 = -1;
    for (uint32_t t = 0; t < n; t++) if (!a->pass_below[t]) { if (b2 < 0 || (long) t < b2) b2 = t; break; }
    for (uint32_t t = 0; t < n; t++) if (c->duty[t] != a->duty[t]) { first2 = t; break; }
    if (first2 >= 0 && (b2 < 0 || first2 < b2)) { m47_d2_bad++; m47_report_bad("D2 (= 373 under the demand) broken", sc, lv, nm, pl, ph, lag, first2); }
    // D3: every assist run starts at 30 or more (its first ms with the duty rising, from 0 or from where a short pause
    // left it: the start value as 369's)
    for (uint32_t t = 0; t < n; t++) {
        if (!c->run_start[t]) continue;
        for (uint32_t u = t; u < n; u++) {
            uint16_t prev = u ? c->duty[u - 1] : 0;
            if (c->duty[u] > prev) {
                m47_d3_runs++;
                if (c->duty[u] < (30u << 8)) { m47_d3_bad++; m47_report_bad("D3 (start value 30) broken", sc, lv, nm, pl, ph, lag, u); }
                break;
            }
        }
    }
    // D4: after the law ramped down in an assist run, no ms raises the duty by more than today's up-step
    for (uint32_t t = 1; t < n; t++)
        if (c->down_seen[t] && c->duty[t] > c->duty[t - 1] + c->up[t]) { m47_d4_bad++; m47_report_bad("D4 (no throw-back) broken", sc, lv, nm, pl, ph, lag, t); break; }
    // D5: at a held wheel the excess is cut: from 500 ms on q at most the ceiling (the demand + the margin) + M47_HELD_OVER
    if (sc == SC_HELD && c->dem_max) {
        int32_t dem = (int32_t) m47_ped_dem(lv, (uint32_t) (nm / 0.67 + 0.5)) + (int32_t) TQ_LIM_EXCESS_MARGIN;
        if (dem > (int32_t) TQ_LIM_CAP_BASE) dem = TQ_LIM_CAP_BASE;
        for (uint32_t t = 500; t < n; t++)
            if (c->q[t] > dem + M47_HELD_OVER) { m47_d5_bad++; m47_report_bad("D5 (the excess cut at a held wheel) broken", sc, lv, nm, pl, ph, lag, t); break; }
    }
    // D6: above the edge all three the same
    if (sc == SC_ABOVE)
        for (uint32_t t = 0; t < n; t++)
            if (c->duty[t] != z->duty[t] || a->duty[t] != z->duty[t]) { m47_d6_bad++; m47_report_bad("D6 (above the edge, all equal) broken", sc, lv, nm, pl, ph, lag, t); break; }
}

// ---- the numbers: per (scenario, level, Nm, build) the range over plants, phases and lags
typedef struct { double lo, hi; int n; } m47_rng_t;
static void rng_add(m47_rng_t *r, double v) { if (!r->n || v < r->lo) r->lo = v; if (!r->n || v > r->hi) r->hi = v; r->n++; }
typedef struct { m47_rng_t t_first, t_half, t_catch, peak, peak_event, over, mean, pp, over_ms, e04; int never_first, never_half; uint32_t dem; } m47_row_t;
static m47_row_t m47_rows[SC_N][3][3][B_N];
static const uint32_t m47_levels[3] = { 10, 35, 50 };
static const double m47_nms[3] = { 10, 20, 40 };

static void m47_collect(int sc, int li, int ni, int b, const m47_trace_t *o)
{
    m47_row_t *r = &m47_rows[sc][li][ni][b];
    uint32_t dem = m47_ped_dem(m47_levels[li], (uint32_t) (m47_nms[ni] / 0.67 + 0.5));
    r->dem = dem;
    if (o->t_first >= 0) rng_add(&r->t_first, o->t_first); else r->never_first++;
    if (o->t_half >= 0) rng_add(&r->t_half, o->t_half); else r->never_half++;
    if (o->t_catch >= 0) rng_add(&r->t_catch, o->t_catch);
    rng_add(&r->peak, o->peak);
    rng_add(&r->peak_event, o->peak_event);
    rng_add(&r->over, o->peak - (double) ((dem > 500u && sc == SC_HELD) ? 500u : dem));
    rng_add(&r->mean, o->mean_tail);
    rng_add(&r->pp, o->hi_tail - o->lo_tail);
    rng_add(&r->over_ms, o->over_ms);
    if (sc == SC_HELD) rng_add(&r->e04, o->e04_s);
}

static void m47_sweep(int check)
{
    for (int sc = 0; sc < SC_N; sc++)
        for (int li = 0; li < 3; li++)
            for (int ni = 0; ni < 3; ni++)
                for (unsigned p = 0; p < M47_NPLANT; p++)
                    for (uint32_t ph = 0; ph < 5u; ph++)
                        for (uint32_t lag = 1; lag <= 2u; lag++) {
                            for (int b = 0; b < B_N; b++) {
                                m47_run(&m47_tr[b], b, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
                                m47_collect(sc, li, ni, b, &m47_tr[b]);
                            }
                            if (check) m47_check(sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
                        }
}

static void m47_fmt(char *s, size_t n, const m47_rng_t *r, double scale, int never)
{
    if (!r->n) { snprintf(s, n, "never"); return; }
    if ((int) (r->lo * scale + 0.5) == (int) (r->hi * scale + 0.5)) snprintf(s, n, "%d%s", (int) (r->lo * scale + 0.5), never ? "*" : "");
    else snprintf(s, n, "%d-%d%s", (int) (r->lo * scale + 0.5), (int) (r->hi * scale + 0.5), never ? "*" : "");
}

// the numbers file: one line per (scenario, level, Nm, build) with the ranges
static void m47_write(FILE *f, const char *tag)
{
    for (int sc = 0; sc < SC_N; sc++)
        for (int li = 0; li < 3; li++)
            for (int ni = 0; ni < 3; ni++)
                for (int b = 0; b < B_N; b++) {
                    const m47_row_t *r = &m47_rows[sc][li][ni][b];
                    char tf[32], th[32], tc[32], pk[32], pe[32], ov[32], mn[32], pp[32], om[32], e4[32];
                    m47_fmt(tf, sizeof tf, &r->t_first, 1, r->never_first); m47_fmt(th, sizeof th, &r->t_half, 1, r->never_half);
                    m47_fmt(tc, sizeof tc, &r->t_catch, 1, 0); m47_fmt(pk, sizeof pk, &r->peak, 1, 0); m47_fmt(pe, sizeof pe, &r->peak_event, 1, 0);
                    m47_fmt(ov, sizeof ov, &r->over, 1, 0); m47_fmt(mn, sizeof mn, &r->mean, 1, 0); m47_fmt(pp, sizeof pp, &r->pp, 1, 0);
                    m47_fmt(om, sizeof om, &r->over_ms, 1, 0); m47_fmt(e4, sizeof e4, &r->e04, 1, 0);
                    fprintf(f, "%s|%d|%u|%.0f|%s|%u|first %s|half %s|catch %s|peak %s|event %s|over %s|mean %s|pp %s|over40ms %s|e04 %s\n",
                            tag, sc, m47_levels[li], m47_nms[ni], (b == BM3) ? tag : m47_bname[b], r->dem, tf, th, tc, pk, pe, ov, mn, pp, om, e4);
                }
}

// the table: 373 / 433 / cure 3 side by side, 433's rows from its file (glue_rel_m47_433)
static void m47_table(const char *path433)
{
    static char l433[SC_N][3][3][400];
    FILE *f = fopen(path433, "r");
    if (!f) { printf("glue_rel_m47: no %s - the table without 433\n", path433); }
    char line[512];
    while (f && fgets(line, sizeof line, f)) {
        int sc; unsigned lv; double nm; char bn[16];
        if (sscanf(line, "433|%d|%u|%lf|%15[^|]|", &sc, &lv, &nm, bn) != 4 || strcmp(bn, "433")) continue;
        int li = (lv == 10) ? 0 : ((lv == 35) ? 1 : 2), ni = (nm < 15) ? 0 : ((nm < 30) ? 1 : 2);
        if (sc >= 0 && sc < SC_N) { char *p = strchr(line, '\n'); if (p) *p = 0; snprintf(l433[sc][li][ni], 400, "%s", line); }
    }
    if (f) fclose(f);
    printf("glue_rel_m47: THE TABLE (ms from the first battery target above 0; counts; ranges over plants, phases, lags; * = some runs never)\n");
    for (int sc = 0; sc < SC_N; sc++)
        for (int li = 0; li < 3; li++)
            for (int ni = 0; ni < 3; ni++) {
                printf("== %s, level %u, %.0f Nm\n", m47_sc_name[sc], m47_levels[li], m47_nms[ni]);
                for (int b = 0; b < B_N; b++) {
                    if (b == BM3 && l433[sc][li][ni][0]) printf("   %s\n", l433[sc][li][ni]);
                    FILE *o = stdout; (void) o;
                }
                char buf[4096]; FILE *mem = fmemopen(buf, sizeof buf, "w");
                if (mem) {
                    for (int b = 0; b < B_N; b++) {
                        const m47_row_t *r = &m47_rows[sc][li][ni][b];
                        char tf[32], th[32], tc[32], pk[32], pe[32], ov[32], mn[32], pp[32], om[32], e4[32];
                        m47_fmt(tf, sizeof tf, &r->t_first, 1, r->never_first); m47_fmt(th, sizeof th, &r->t_half, 1, r->never_half);
                        m47_fmt(tc, sizeof tc, &r->t_catch, 1, 0); m47_fmt(pk, sizeof pk, &r->peak, 1, 0); m47_fmt(pe, sizeof pe, &r->peak_event, 1, 0);
                        m47_fmt(ov, sizeof ov, &r->over, 1, 0); m47_fmt(mn, sizeof mn, &r->mean, 1, 0); m47_fmt(pp, sizeof pp, &r->pp, 1, 0);
                        m47_fmt(om, sizeof om, &r->over_ms, 1, 0); m47_fmt(e4, sizeof e4, &r->e04, 1, 0);
                        fprintf(mem, "   %s|%d|%u|%.0f|%s|%u|first %s|half %s|catch %s|peak %s|event %s|over %s|mean %s|pp %s|over40ms %s|e04 %s\n",
                                (b == BM3) ? "cure3" : "", sc, m47_levels[li], m47_nms[ni], (b == BM3) ? "cure3" : m47_bname[b], r->dem, tf, th, tc, pk, pe, ov, mn, pp, om, e4);
                    }
                    fclose(mem); fputs(buf, stdout);
                }
            }
}

// ---- Round 15's numbers (not in make test's verdict): the steady counts, the floor, the overshoot by margin
static void m47_steady(double noise)
{
    static const double kmhs[2] = { 12.0, 20.0 };
    m47_noise = noise;
    printf("steady first-level pedalling (level 10, %.0f rpm, 32 s, the counts over the last 30 s; ripple +-%.0f %%, pass-mean noise +-%.0f counts),"
           " ceiling margin %u: ranges over plants S1 / H17 / H12, 5 phases, lag 1 / 2\n", m47_cad_rp, m47_ripple * 100.0, noise, (unsigned) TQ_LIM_EXCESS_MARGIN);
    for (int k = 0; k < 2; k++)
        for (int ni = 0; ni < 3; ni++) {
            m47_kmh_steady = kmhs[k];
            m47_rng_t ff[B_N] = { { 0 } }, dn[B_N] = { { 0 } }, ac[B_N] = { { 0 } }, mn[B_N] = { { 0 } }, ratio = { 0 };
            long runs_ff = 0, runs = 0; uint32_t dn_pl[M47_NPLANT] = { 0 }; m47_rng_t pp373 = { 0 };
            for (unsigned p = 0; p < M47_NPLANT; p++)
                for (uint32_t ph = 0; ph < 5u; ph++)
                    for (uint32_t lag = 1; lag <= 2u; lag++) {
                        for (int b = B373; b < B_N; b++) {
                            m47_run(&m47_tr[b], b, SC_STEADY, 10u, m47_nms[ni], &m47_plants[p], ph, lag);
                            rng_add(&ff[b], m47_tr[b].ff_n); rng_add(&dn[b], m47_tr[b].down_n); rng_add(&ac[b], m47_tr[b].acted_n);
                            rng_add(&mn[b], m47_tr[b].mean_tail);
                        }
                        runs++; if (m47_tr[BM3].ff_n || m47_tr[BM3].down_n) runs_ff++;
                        if (m47_tr[BM3].down_n + m47_tr[BM3].ff_n > dn_pl[p]) dn_pl[p] = m47_tr[BM3].down_n + m47_tr[BM3].ff_n;
                        rng_add(&pp373, m47_tr[B373].hi_tail - m47_tr[B373].lo_tail);
                        if (m47_tr[B373].mean_tail > 1.0) rng_add(&ratio, m47_tr[BM3].mean_tail / m47_tr[B373].mean_tail);
                    }
            printf("  %2.0f km/h %2.0f Nm (demand %3u): M3 ff passes %4.0f-%-4.0f down %5.0f-%-5.0f (%ld of %ld runs any) mean %3.0f-%-3.0f |"
                   " 373 ff %2.0f-%-2.0f acted %5.0f-%-5.0f mean %3.0f-%-3.0f p-p %3.0f-%-3.0f | M3 / 373 mean x %.2f-%.2f | M3 down + ff by plant S1 %u H17 %u H12 %u\n",
                   kmhs[k], m47_nms[ni], m47_ped_dem(10u, (uint32_t) (m47_nms[ni] / 0.67 + 0.5)), ff[BM3].lo, ff[BM3].hi, dn[BM3].lo, dn[BM3].hi,
                   runs_ff, runs, mn[BM3].lo, mn[BM3].hi, ff[B373].lo, ff[B373].hi, ac[B373].lo, ac[B373].hi, mn[B373].lo, mn[B373].hi, pp373.lo, pp373.hi, ratio.lo, ratio.hi, dn_pl[0], dn_pl[1], dn_pl[2]);
        }
    m47_noise = 0.0;
}

// the re-push at 45 / 56 / 71 rpm: the motor at the chainring (the catch) and the first current, by build; with the
// duty-ramp arithmetic beside it (from the start value 30 to the back-EMF line 0.866 x erps + D0 at today's up-step)
static void m47_floor(void)
{
    static const double cads[3] = { 45.0, 56.0, 71.0 };
    printf("the floor (re-push after a coast, the motor stopped; ms from the first battery target, the app's 25 ms enable"
           " cycle included; ranges over levels 10 / 35 / 50, 10 / 20 / 40 Nm, plants, phases, lags)\n");
    for (int sc = SC_REPUSH12; sc <= SC_REPUSH25; sc++)
        for (int ci = 0; ci < 3; ci++) {
            m47_cad_rp = cads[ci];
            m47_rng_t catch_[B_N] = { { 0 } }, first[B_N] = { { 0 } };
            int never[B_N] = { 0 };
            for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++)
                for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++)
                    for (int b = B373; b < B_N; b++) {
                        m47_run(&m47_tr[b], b, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
                        if (m47_tr[b].t_catch >= 0) rng_add(&catch_[b], m47_tr[b].t_catch); else never[b]++;
                        if (m47_tr[b].t_first >= 0) rng_add(&first[b], m47_tr[b].t_first);
                    }
            double kmh = (sc == SC_REPUSH25) ? 25.0 : 12.0;
            uint8_t up, down; m47_ramps(kmh, (uint8_t) (cads[ci] + 0.5), &up, &down);
            double step = (double) (4864u / up) / 256.0;          // duty steps a ms (systick.c: 4864 / the inverse step)
            double c = cads[ci] * 2.6, r0 = (0.866 * c + 0.0 - 30.0) / step, r1 = (0.866 * c + 17.0 - 30.0) / step;
            printf("  %s %2.0f rpm (%3.0f erps; inverse %3u, %.2f duty steps a ms): ramp alone %3.0f-%3.0f ms | catch 373 %4.0f-%-4.0f %s %4.0f-%-4.0f%s"
                   " | first current 373 %4.0f-%-4.0f %s %4.0f-%-4.0f\n", m47_sc_name[sc], cads[ci], c, up, step, r0, r1,
                   catch_[B373].lo, catch_[B373].hi, TQ_LIM_EXCESS ? "cure3" : "433", catch_[BM3].lo, catch_[BM3].hi, never[BM3] ? " (some never)" : "",
                   first[B373].lo, first[B373].hi, TQ_LIM_EXCESS ? "cure3" : "433", first[BM3].lo, first[BM3].hi);
        }
    m47_cad_rp = 56.0;
}

// the overshoot over the ceiling (q above the demand + the margin) per scenario and level: the largest and the ms
static void m47_over(void)
{
    printf("the overshoot over the ceiling (q above the demand + %.0f counts; the build's margin %u): the FIRST stretch above it (its largest counts over"
           " the line, its ms), then any (the largest, the ms in all); ranges over Nm 10 / 20 / 40, plants, phases, lags;"
           " M3 | 373 (373 against the same line)\n", m47_over_line, (unsigned) TQ_LIM_EXCESS_MARGIN);
    static const int scs[6] = { SC_START, SC_HELD, SC_REPUSH12, SC_REPUSH25, SC_KERB, SC_REGRIP };
    for (int k = 0; k < 6; k++)
        for (int li = 0; li < 3; li++) {
            m47_rng_t oc[B_N] = { { 0 } }, om[B_N] = { { 0 } }, pk[B_N] = { { 0 } }, em[B_N] = { { 0 } }, ep[B_N] = { { 0 } };
            for (int ni = 0; ni < 3; ni++) for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++)
                for (int b = B373; b < B_N; b++) {
                    m47_run(&m47_tr[b], b, scs[k], m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
                    rng_add(&oc[b], m47_tr[b].over_ceil); rng_add(&om[b], m47_tr[b].over_ceil_ms); rng_add(&pk[b], m47_tr[b].peak);
                    rng_add(&em[b], m47_tr[b].ev_ms); rng_add(&ep[b], m47_tr[b].ev_peak);
                }
            printf("  %-18s level %2u: M3 first %4.0f-%-4.0f over for %4.0f-%-4.0f ms; any %4.0f-%-4.0f, %4.0f-%-4.0f ms in all; peak %4.0f-%-4.0f |"
                   " 373 first %4.0f-%-4.0f for %4.0f-%-4.0f ms; any %4.0f-%-4.0f, %4.0f-%-4.0f ms; peak %4.0f-%-4.0f\n",
                   m47_sc_name[scs[k]], m47_levels[li], ep[BM3].lo, ep[BM3].hi, em[BM3].lo, em[BM3].hi, oc[BM3].lo, oc[BM3].hi, om[BM3].lo, om[BM3].hi,
                   pk[BM3].lo, pk[BM3].hi, ep[B373].lo, ep[B373].hi, em[B373].lo, em[B373].hi, oc[B373].lo, oc[B373].hi, om[B373].lo, om[B373].hi,
                   pk[B373].lo, pk[B373].hi);
        }
}

#ifdef GLUE_M49
// M49's checks. With DIAG_LATCH373 1 (477's code) each must hold; with 0 (469's code: the control) each must BREAK.
//   L1 the latched law = 373's law ms by ms: the composition with tq_latch 1 from power-on against mode 2 at the level
//      setting, the same state and inputs - every scenario, level, Nm, plant, phase, lag of the M47 sweep;
//   L2 the latch's own path (systick.c, tq_lim_latch): the second trip within 250 ms of a binding pass, mode 3 -> the
//      mode written is 373's (2), tq_latch 1; and every pass after a latch mid-ride runs in mode 2;
//   G1 the kept 373-step equals 373's own kept step after every pass, with passes that are not fresh (the first after
//      every enable and every 3rd) - over the sweep's scenarios.
static int m49_main(void)
{
    long l1_runs = 0, l1_bad = 0, l1_ms = 0;
    for (int sc = 0; sc < SC_N; sc++) for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++)
        for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++) {
            m49_latch_at = 0xFFFFFFFFu;
            m47_run(&m47_tr[B373], B373, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
            m49_latch_at = 0u;
            m47_run(&m47_tr[BM3], BM3, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
            m49_latch_at = 0xFFFFFFFFu;
            l1_runs++;
            for (uint32_t t = 0; t < m47_tr[BM3].n; t++) {
                l1_ms++;
                if (m47_tr[BM3].duty[t] != m47_tr[B373].duty[t]) { l1_bad++; break; }
            }
        }
    printf("  L1 the latched law = 373's (mode 2 at the level setting) ms by ms: %ld runs, %ld ms, %ld runs differ\n",
           l1_runs, l1_ms, l1_bad);
    // L2: the latch's path. One pass in mode 3 after a binding pass with one trip counted already: the second trip latches
    tq_on(); memset(&z_tq_grade, 0, sizeof(z_tq_grade));
    tq_lim.mode = TQ_LIM_MODE_ACT_SCALED; tq_lim.since_bind = 0; tq_lim.trips_bind = 1; phase_trip.count++;
    tq_pass(1, 120);
    uint32_t l2_latch = z_tq_grade.tq_latch, l2_mode = tq_lim.mode;
    printf("  L2 the second trip after a binding pass, mode 3: tq_latch %u, the mode written %u (373's: 2)\n", l2_latch, l2_mode);
    long l2b_runs = 0;
    m49_mode_n = m49_mode_bad = 0;
    for (int sc = 0; sc < SC_N; sc++) for (unsigned p = 0; p < M47_NPLANT; p++) {
        m49_latch_at = 1500u;              // mid-ride
        m47_run(&m47_tr[BM3], BM3, sc, 35u, 40.0, &m47_plants[p], 0u, 1u);
        l2b_runs++;
    }
    m49_latch_at = 0xFFFFFFFFu;
    printf("  L2 a latch mid-ride (at 1.5 s; %ld runs): %ld passes latched, %ld not in mode 2\n", l2b_runs, m49_mode_n, m49_mode_bad);
    // G1: passes that are not fresh
    m49_nonfresh = 1; m49_s_n = m49_s_bad = m49_stale_n = 0;
    long g1_runs = 0;
    for (int sc = 0; sc < SC_N; sc++) for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++)
        for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 5u; ph += 2u) {
            m47_run(&m47_tr[BM3], BM3, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, 1u);
            g1_runs++;
            m49_off_from = 1000u + 5u * ph; m49_off_to = m49_off_from + 200u;     // the link: mode 0 for 200 ms, then 3
            m47_run(&m47_tr[BM3], BM3, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, 1u);
            m49_off_from = 0xFFFFFFFFu;
            g1_runs++;
        }
    m49_nonfresh = 0;
    printf("  G1 the kept 373-step against 373's own kept step, passes not fresh (the first after each enable or after the link's mode 0, every 3rd): "
           "%ld runs, %ld passes (%ld not fresh), %ld unequal\n", g1_runs, m49_s_n, m49_stale_n, m49_s_bad);
#if DIAG_LATCH373
    CHECK(l1_runs > 1000 && l1_bad == 0, "M49 L1: the latched law differs from 373's in %ld of %ld runs", l1_bad, l1_runs);
    CHECK(l2_latch == 1u && l2_mode == TQ_LIM_MODE_ACT, "M49 L2: the latch wrote mode %u (want 2), tq_latch %u", l2_mode, l2_latch);
    CHECK(m49_mode_n > 1000 && m49_mode_bad == 0, "M49 L2: %ld of %ld latched passes not in mode 2", m49_mode_bad, m49_mode_n);
    CHECK(m49_s_n > 10000 && m49_stale_n > 1000 && m49_s_bad == 0, "M49 G1: the kept 373-step unequal in %ld of %ld passes (%ld stale)",
          m49_s_bad, m49_s_n, m49_stale_n);
    printf("glue_rel_m49 (477's latch and 373-step, DIAG_LATCH373 1): %s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
#else
    int shows = (l1_bad > 100) && (l2_mode == TQ_LIM_MODE_OFF) && (m49_mode_bad > 0) && (m49_s_bad > 0);
    printf("glue_rel_m49_469 (the control, 469's code): L1 broken in %ld runs, the latch writes mode %u, G1 unequal in %ld passes: %s\n",
           l1_bad, l2_mode, m49_s_bad, shows ? "every check BREAKS, as it must" : "A CHECK DID NOT BREAK");
    return shows ? 0 : 1;
#endif
}
#endif
#if defined(GLUE_L1X) || (defined(GLUE_M49) && DIAG_LATCH373)
// The review of 477 (2026-12-10, section 3.5): L1 across two COMPILES. `l1dump` prints one line per run of L1's sweep -
// a hash of duty, q and erps in every ms. In 477's compile (GLUE_M49, DIAG_LATCH373 1) the law latched from power-on
// (mode 3, tq_latch 1); in 437's own compile (GLUE_L1X: DIAG_TQ_BOOT 2, no excess, no latch switch) 373's mode 2 at
// the level setting. make glue_rel_l1x compares the two outputs line by line.
static int l1_dump(void)
{
    long runs = 0;
    for (int sc = 0; sc < SC_N; sc++) for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++)
        for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++) {
#ifdef GLUE_L1X
            m47_run(&m47_tr[B373], B373, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
            const m47_trace_t *o = &m47_tr[B373];
#else
            m49_latch_at = getenv("L1X_NOLATCH") ? 0xFFFFFFFFu : 0u;     // L1X_NOLATCH: the control (mode 3, not latched)
            m47_run(&m47_tr[BM3], BM3, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
            m49_latch_at = 0xFFFFFFFFu;
            const m47_trace_t *o = &m47_tr[BM3];
#endif
            uint64_t h = 1469598103934665603ull;
            for (uint32_t t = 0; t < o->n; t++) {
                uint16_t v[3] = { o->duty[t], (uint16_t) o->q[t], (uint16_t) o->m[t] };
                for (int i = 0; i < 6; i++) { h ^= ((const uint8_t *) v)[i]; h *= 1099511628211ull; }
            }
            printf("run %ld sc %d level %u nm %.0f plant %u phase %u lag %u: %u ms %016llx\n", runs++, sc, m47_levels[li],
                   m47_nms[ni], p, ph, lag, o->n, (unsigned long long) h);
        }
    return 0;
}
#endif
#ifdef GLUE_IMAGE1
#include "glue_image1_main.h"
#endif
static int m47_main(int argc, char **argv)
{
    if (getenv("M47_FREE_A")) m47_free_a = atof(getenv("M47_FREE_A"));
#ifdef GLUE_IMAGE1
    m47w_boot(); m47w_on = 1;
    if (argc >= 2 && !strcmp(argv[1], "kerb")) { i1_kerb(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "slip")) { if (argc >= 3) m47_cad_rp = atof(argv[2]); i1_slip(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "rest")) { i1_rest(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "light")) { i1_light = 1; i1_kerb(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "early")) { i1_early(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "lag")) { i1_lag(); return 0; }
    if (argc >= 3 && !strcmp(argv[1], "sweep")) { i1_set(&i1_vars[atoi(argv[2]) % 5]); argv += 2; argc -= 2; }
#endif
#if defined(GLUE_L1X) || (defined(GLUE_M49) && DIAG_LATCH373)
    if (argc >= 2 && !strcmp(argv[1], "l1dump")) return l1_dump();
#endif
#ifdef GLUE_M47W
    if (argc >= 2 && !strcmp(argv[1], "cases")) { if (argc > 2) m47_ripple = atof(argv[2]); m47w_cases(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "wave")) { if (argc > 3) m47_ripple = atof(argv[3]); if (argc > 4) m47w_theta0 = atof(argv[4]); m47w_wave((argc > 2) ? atof(argv[2]) : -1.0); return 0; }
#endif
    // `glue_rel_m47 steady [NOISE]` / `floor` / `over`: Round 15's numbers (the margin is the build's TQ_LIM_EXCESS_MARGIN)
    if (argc >= 2 && !strcmp(argv[1], "steady")) { m47_steady((argc > 2) ? atof(argv[2]) : 0.0); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "floor")) { m47_floor(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "over")) { if (argc > 2) m47_over_line = atof(argv[2]); m47_over(); return 0; }
    // `glue_rel_m47 dump SC LEVEL NM PLANT [STEP_MS [PHASE [LAG [RIPPLE]]]]`: one run of each build, every STEP_MS ms (duty steps, q counts)
    if (argc >= 6 && !strcmp(argv[1], "dump")) {
        int sc = atoi(argv[2]), pl = atoi(argv[5]), st = (argc > 6) ? atoi(argv[6]) : 25;
        uint32_t ph = (argc > 7) ? (uint32_t) atoi(argv[7]) : 0u, lg = (argc > 8) ? (uint32_t) atoi(argv[8]) : 1u;
        if (argc > 9) m47_ripple = atof(argv[9]);
        for (int b = 0; b < B_N; b++) m47_run(&m47_tr[b], b, sc, (uint32_t) atoi(argv[3]), atof(argv[4]), &m47_plants[pl], ph, lg);
        printf("%s, level %s, %s Nm, plant %s: ms  duty q erps: 369 | 373 | M3\n", m47_sc_name[sc], argv[3], argv[4], m47_plants[pl].name);
        for (uint32_t t = 0; t < m47_tr[0].n; t += (uint32_t) st)
            printf("%5u  %6.1f %5d %4d | %6.1f %5d %4d | %6.1f %5d %4d\n", t, m47_tr[0].duty[t] / 256.0, m47_tr[0].q[t], m47_tr[0].m[t],
                   m47_tr[1].duty[t] / 256.0, m47_tr[1].q[t], m47_tr[1].m[t], m47_tr[2].duty[t] / 256.0, m47_tr[2].q[t], m47_tr[2].m[t]);
        return 0;
    }
#ifdef GLUE_M49
    if (argc >= 2 && !strcmp(argv[1], "m49")) return m49_main();       // M49's checks alone
#if !DIAG_LATCH373
    return m49_main();                                                  // the control: M49's checks only
#endif
    if (m49_main()) return 1;                                           // 477: M49's checks, then 469's whole sweep
#endif
#if TQ_LIM_EXCESS
#if TQ_LIM_EXCESS_373
    m47_near = fopen("m47_373_near.txt", "w");
#endif
    m47_sweep(1);
    printf("%s: %ld runs (8 scenarios x level 10 / 35 / 50 x 10 / 20 / 40 Nm x plants S1 / H17 / H12 x 5 cycle phases"
           " x lag 1 / 2), %s against 369 (mode 0) and 373 (mode 2 at 900) from the same state:\n",
           TQ_LIM_EXCESS_373 ? "glue_rel_m47_373" : "glue_rel_m47", m47_d1_runs,
           TQ_LIM_EXCESS_373 ? "469's composition (mode 3, TQ_LIM_EXCESS 1, TQ_LIM_EXCESS_373 1)" : "cure 3 (mode 3, TQ_LIM_EXCESS 1)");
    printf("  D1 = %s ms by ms before the boundary pass (q >= the ceiling, the demand + %u): %ld broken (%ld runs never reached it: equal throughout);"
           " after it the first difference came %.1f ms later on average\n", TQ_LIM_EXCESS_373 ? "373" : "369", (unsigned) TQ_LIM_EXCESS_MARGIN, m47_d1_bad, m47_d1_none, m47_d1_runs - m47_d1_none ? (double) m47_div_after_sum / (m47_d1_runs - m47_d1_none) : 0.0);
    printf("  D2 = 373 ms by ms before the earlier of the boundary and 373's own binding / feed-forward: %ld broken\n", m47_d2_bad);
    printf("  D3 every assist run starts at duty 30 or more: %ld of %ld broken\n", m47_d3_bad, m47_d3_runs);
    printf("  D4 after a ramp-down of the law, no rise above today's up-step in a ms: %ld broken\n", m47_d4_bad);
    printf("  D5 held wheel, from 500 ms: q at most the ceiling (the demand + the margin %u) + %d: %ld broken\n", (unsigned) TQ_LIM_EXCESS_MARGIN, M47_HELD_OVER, m47_d5_bad);
    printf("  D6 above 220 erps all three builds equal: %ld broken\n", m47_d6_bad);
    printf("  cure 3 against 373, run by run (the same plant, phase, lag), per scenario: the largest lag of the first current"
           " (q >= 10 counts, the motor at the chainring) / of half the demand, ms; runs where only one reached it; the lowest"
           " ratio of the steady mean (the run's last second; 373 above 5 counts) and its difference in counts; the largest peak"
           " above 373's; the most ms over the demand + 40 counts, cure 3 / 373:\n");
    for (int k = 0; k < SC_N; k++)
        printf("    %-20s lag %5d / %5d ms, %d runs one-sided, steady x %.2f (%+.0f counts), peak %+.0f, over demand + 40: %.0f / %.0f ms\n",
               m47_sc_name[k], m47_lag_first[k], m47_lag_half[k], m47_never[k], m47_mean_ratio[k] > 8 ? 1.0 : m47_mean_ratio[k],
               m47_mean_diff[k], m47_peak_diff[k], m47_over_ms[k], m47_over_ms373[k]);
    for (int k = 0; k < SC_N; k++) if (m47_lag_first[k] > 0) printf("    (%s: the largest lag at %s)\n", m47_sc_name[k], m47_lag_who[k]);
    // a regression guard on the response, NOT the hub's rule (never slower than 373): the measured worst lag of the
    // first current behind 373 is 11 ms with the margin 40 (55 ms without it: a start from rest at level 10, 10 Nm - the
    // start kick at a free or slow rotor is over a demand of 24 counts and the law ramps it down; 373 throws the duty
    // back to 30). The bound was 20 ms with the rotor 4-8 times too light (m47_free_a 60); with 12 - an estimate from two
    // recordings, 8 to 16 - the worst is 53 ms, so it is 60 from 2026-12-11 (the hub's ruling). At 8: 306 ms, and 1.1 s in
    // one kerb case, both at level 10: a known weakness of M47, not a danger
    for (int k = 0; k < SC_N; k++)
        CHECK(m47_lag_first[k] <= 60 && m47_lag_half[k] <= 60, "M47: %s - the first current %d ms / half the demand %d ms behind 373",
              m47_sc_name[k], m47_lag_first[k], m47_lag_half[k]);
    CHECK(m47_d1_bad == 0 && m47_d2_bad == 0 && m47_d3_bad == 0 && m47_d4_bad == 0 && m47_d5_bad == 0 && m47_d6_bad == 0, "M47: the differential failed");
    CHECK(m47_d1_runs - m47_d1_none > 100, "M47: the boundary was reached in only %ld runs - the test does not see the law", m47_d1_runs - m47_d1_none);
    // F4 (c): the feed-forward's arming, positively (in the sweep's passes at or over the ceiling with a fall)
    printf("  FF at the ceiling: %ld passes at or over the ceiling with a fall, %ld took no duty\n", m47_ffc_n, m47_ffc_bad);
    CHECK(m47_ffc_n > 100 && m47_ffc_bad == 0, "M47: the feed-forward at the ceiling (%ld passes, %ld without duty)", m47_ffc_n, m47_ffc_bad);
#if TQ_LIM_EXCESS_373
    {   // M47 F1: never above 373 - the law per pass and per ms, then the peaks in closed loop up to the level setting
        long n0 = 0; double worst = -1e9, kerb = -1e9; const char *who = "";
        static char whob[128];
        static const uint32_t lvs[2] = { 50, 70 };
        static const double nms[4] = { 40, 48, 54, 60 };
        for (int sc = 0; sc < SC_N; sc++) {
            if (sc == SC_HELD || sc == SC_STEADY || sc == SC_ABOVE) continue;
            for (int li = 0; li < 2; li++) for (int ni = 0; ni < 4; ni++) for (unsigned p = 0; p < M47_NPLANT; p++)
                for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++) {
                    m47_run(&m47_tr[B373], B373, sc, lvs[li], nms[ni], &m47_plants[p], ph, lag);
                    m47_run(&m47_tr[BM3], BM3, sc, lvs[li], nms[ni], &m47_plants[p], ph, lag);
                    double d = m47_tr[BM3].peak - m47_tr[B373].peak;
                    n0++;
                    if (d > worst) { worst = d; snprintf(whob, sizeof whob, "%s, level %u, %.0f Nm, %s, phase %u, lag %u", m47_sc_name[sc], lvs[li], nms[ni], m47_plants[p].name, ph, lag); who = whob; }
                    if (sc == SC_KERB && lvs[li] == 70u && nms[ni] == 60.0 && d > kerb) kerb = d;
                    m47_hi(m47_sc_name[sc], lvs[li], nms[ni], m47_plants[p].name, ph, lag, m47_tr[B373].peak, m47_tr[BM3].peak,
                           sc == SC_KERB && lvs[li] == 70u && nms[ni] == 60.0);   // (the demand-900 kerb: counted, not listed)
                }
        }
        printf("  373-step per pass: %ld passes, %ld unequal to 373's law at the level setting; 373's band armed: %ld passes, %ld took no duty;"
               " a rise in a ms above the 373-step: %ld of %ld\n", m47_s373_n, m47_s373_bad, m47_ff373_n, m47_ff373_bad, m47_up373_bad, m47_up373_n);
        printf("  never above 373 (%ld runs: start, re-push, kerb, regrip, twice x level 50 / 70 x 40 / 48 / 54 / 60 Nm, up to the level"
               " setting): the peak at most %+.0f counts above 373's (%s); the kerb at demand 900 (level 70, 60 Nm, 30 runs) %+.0f\n",
               n0, worst, who, kerb);
        CHECK(m47_s373_n > 1000 && m47_s373_bad == 0, "M47 F1: the 373-step differs from 373's law (%ld of %ld)", m47_s373_bad, m47_s373_n);
        CHECK(m47_ff373_n > 100 && m47_ff373_bad == 0, "M47 F1: 373's band armed without duty taken (%ld of %ld)", m47_ff373_bad, m47_ff373_n);
        CHECK(m47_up373_n > 1000 && m47_up373_bad == 0, "M47 F1: a rise above the 373-step (%ld of %ld)", m47_up373_bad, m47_up373_n);
        // the bound: closed-loop drift, not a law step (the law is checked exactly above): measured worst +15 here and +17
        // in the sweep (re-push 25 km/h) - the composition held lower earlier by the ceiling's feed-forward, then 373's
        // battery-current ramp-down starting first. +20 PROVISIONAL, pending the hub (2026-12-09)
        CHECK(worst <= 20.0, "M47 F1: a peak %+.0f counts above 373's (bound +20): %s", worst, who);
        CHECK(m47_peak_diff[SC_REPUSH25] <= 20.0 && m47_peak_diff[SC_REGRIP] <= 20.0 && m47_peak_diff[SC_START] <= 20.0,
              "M47 F1: the sweep's peak above 373's over +20 (re-push 25 %+.0f, regrip %+.0f, start %+.0f)",
              m47_peak_diff[SC_REPUSH25], m47_peak_diff[SC_REGRIP], m47_peak_diff[SC_START]);
        CHECK(kerb <= 0.0, "M47 F1: the kerb at demand 900 above 373's by %+.0f counts", kerb);
        printf("  near the trip (373's peak 1,000 counts or more; the standard sweep, the sweep up to the level setting, the kerb at"
               " demand 900): %ld runs, %ld above 373's peak\n", m47_hi_n, m47_hi_bad);
        if (m47_near) { fclose(m47_near); m47_near = NULL; }
        // the sign guard (systick.c: a 373-step under 0 is no up-step): not reached in closed loop (where the excess law acts
        // and its own step is >= 0, q is under the ceiling <= the level setting, so the 373-step is >= 0); set here directly
        // on one ms of update_duty_cycle, after a ride left the state mid-assist: 3 -> the duty rises 3; -5 -> it stays
        static const int16_t s3s[2] = { 3, -5 };
        uint32_t rose[2];
        for (int k = 0; k < 2; k++) {
            m47_run(&m47_tr[BM3], BM3, SC_REPUSH25, 50u, 40.0, &m47_plants[1], 0u, 1u);
            ui8_motor_enabled = 1; ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max;
            ui8_controller_adc_battery_current_target = 200; ui8_adc_battery_current_filtered = 0; ui32_adc_battery_current_15b = 0;
            ui16_adc_motor_phase_current = 0; ui16_g_duty_cycle = 100u << 8; t_ramp_up_delay = 0; foc_rel.flags = 0;
            z_tq_grade.tq_latch = 0; tq_lim.mode = TQ_LIM_MODE_ACT_SCALED; tq_lim_thr_cmd = 0; tq_ped_dem = 300;
            tq_lim.flags = TQ_LIM_F_ACT | TQ_LIM_F_IN_FORCE; tq_lim.step = 5; tq_lim.ff_due = 0; tq_lim_step373 = s3s[k];
            update_duty_cycle();
            rose[k] = (uint32_t) ((int32_t) ui16_g_duty_cycle - (int32_t) (100u << 8));    // (a fall shows as a huge number)
        }
        printf("  the sign guard, one ms set directly: a 373-step of 3 raises the duty by %u, of -5 by %u\n", rose[0], rose[1]);
        CHECK(rose[0] == 3u && rose[1] == 0u, "M47 F1: the sign guard (a 373-step 3: +%u, want 3; -5: +%u, want 0)", rose[0], rose[1]);
        CHECK(m47_hi_n > 0 && m47_hi_bad == 0, "M47 F1 (bound 2): %ld of %ld runs near the trip above 373's peak", m47_hi_bad, m47_hi_n);
    }
#endif
    // the steady assist against 373 with less pedal-stroke ripple (re-push 12 / 25 km/h, the last second): the ratio's
    // lowest and its mean over all levels, pushes, plants, phases, lags
    for (int ri = 0; ri < 3; ri++) {
        static const double rips[3] = { 0.0, 0.02, 0.04 };
        m47_ripple = rips[ri];
        double lo = 9.0, sum = 0.0; long n = 0;
        for (int sc = SC_REPUSH12; sc <= SC_REPUSH25; sc++)
            for (int li = 0; li < 3; li++) for (int ni = 0; ni < 3; ni++) for (unsigned p = 0; p < M47_NPLANT; p++)
                for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++) {
                    m47_run(&m47_tr[B373], B373, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
                    m47_run(&m47_tr[BM3], BM3, sc, m47_levels[li], m47_nms[ni], &m47_plants[p], ph, lag);
                    if (m47_tr[B373].mean_tail > 5.0) {
                        double r = m47_tr[BM3].mean_tail / m47_tr[B373].mean_tail;
                        if (r < lo) lo = r;
                        sum += r; n++;
                    }
                }
        printf("  steady assist (re-push 12 / 25 km/h, the last second) with the pedal-stroke ripple +-%.0f %%: cure 3 / 373 at"
               " least x %.2f, on average x %.3f (%ld runs)\n", rips[ri] * 100.0, lo, n ? sum / n : 0.0, n);
    }
    m47_ripple = 0.04;
    // Round 15's change 1 (the margin), the stand's last check on the host: steady first-level pedalling, 30 s, the law's
    // ramp-down and feed-forward counts 0 where the model's 373 current stays inside the margin (level 10, 10 / 20 Nm at
    // 12 km/h, 10 Nm at 20 km/h; no pass-mean noise). Where 373's own current swings past demand + 40 in this plant (40 Nm,
    // 20 Nm at 20 km/h) the counts are printed by `glue_rel_m47 steady`, not judged here
    {
        static const double ks[3] = { 12.0, 12.0, 20.0 }, ns[3] = { 10.0, 20.0, 10.0 };
        uint32_t worst = 0;
        for (int k = 0; k < 3; k++) {
            m47_kmh_steady = ks[k];
            for (unsigned p = 0; p < M47_NPLANT; p++) for (uint32_t ph = 0; ph < 5u; ph++) for (uint32_t lag = 1; lag <= 2u; lag++) {
                m47_run(&m47_tr[BM3], BM3, SC_STEADY, 10u, ns[k], &m47_plants[p], ph, lag);
                if (m47_tr[BM3].down_n + m47_tr[BM3].ff_n > worst) worst = m47_tr[BM3].down_n + m47_tr[BM3].ff_n;
            }
        }
        m47_kmh_steady = 12.0;
        printf("  steady first level, 30 s (10 / 20 Nm at 12 km/h, 10 Nm at 20 km/h; 90 runs): the law's ramp-down + feed-forward passes at most %u\n", worst);
        CHECK(worst == 0, "M47: the law takes duty in steady first-level pedalling (%u passes in 30 s) - the margin is not there", worst);
    }
    // the margin stays under the level setting (tq_lim.h: the ceiling = the demand + the margin, at most the level): a
    // held start at level 50, 40 Nm (demand 483) with the level setting 300 - the law's level never above 300
    {
        uint32_t worst = 0;
        m47_level_set = 300u;
        for (unsigned p = 0; p < M47_NPLANT; p++) {
            m47_run(&m47_tr[BM3], BM3, SC_HELD, 50u, 40.0, &m47_plants[p], 0u, 1u);
            if (m47_tr[BM3].dem_max > worst) worst = m47_tr[BM3].dem_max;
        }
        m47_level_set = TQ_LIM_LEVEL_MAX;
        printf("  the level setting 300, a held start at level 50, 40 Nm: the law's level at most %u\n", worst);
        CHECK(worst == 300u, "M47: the ceiling with the margin %u is not bounded by the level setting 300 (%u)", (unsigned) TQ_LIM_EXCESS_MARGIN, worst);
    }
    FILE *f = fopen((argc > 1) ? argv[1] : "m47_cure3.txt", "w");
    if (f) { m47_write(f, "cure3"); fclose(f); }
    if (argc > 3 && !strcmp(argv[3], "table")) m47_table(argv[2]);
#else
    // 433 (TQ_LIM_EXCESS 0): the control - the same differential must see the delay; the numbers for the table
    m47_quiet = 1;
    m47_sweep(1);
    printf("glue_rel_m47_433 (the control, 433's law): D1 broken in %ld of %ld runs, D3 in %ld of %ld, D4 in %ld, D5 in %ld\n",
           m47_d1_bad, m47_d1_runs, m47_d3_bad, m47_d3_runs, m47_d4_bad, m47_d5_bad);
    CHECK(m47_d1_bad > 100 && m47_d3_bad > 100, "M47 control: 433's law passed the differential (D1 %ld, D3 %ld) - the test does not see the delay", m47_d1_bad, m47_d3_bad);
    FILE *f = fopen((argc > 1) ? argv[1] : "m47_433.txt", "w");
    if (f) { m47_write(f, "433"); fclose(f); }
#endif
    printf("%s: %s\n", TQ_LIM_EXCESS_373 ? "glue_rel_m47_373" : (TQ_LIM_EXCESS ? "glue_rel_m47" : "glue_rel_m47_433"), fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
