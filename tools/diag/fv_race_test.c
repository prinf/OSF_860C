// fv_race (host only; no firmware file changed, no variant): the fixed-vector sequencer's race harness.
//
// Compiled from:
//   - ebike_app.c's REAL enable / disable clauses and motor.c's REAL motor_enable_pwm / motor_disable_pwm, extracted
//     verbatim by fv_race.py (the clauses in the page's 457 form: the idle term replaced by !fv_drive (N2), the target
//     replaced by fv_drive (X1) - applied by fv_race.py to the extracted text, unless the text already reads fv_drive);
//   - a sequencer: fvrace/fv_standin.c now (the page), the firmware's own when the go comes (the same names, fv_seq.h).
// Every access the clause and the two motor.c functions make is a preemption point (fvrace/fvr_env.h). The sweep runs
// each scenario once and, at every main-loop pass of the clause, forks one child per (point, variant): the child takes
// the 1 ms tick (variant 0) or the tick with the 5 ms pass and the sequencer (variant 1) right at that point, then runs
// on for 150 ms. After every step (every point in the main loop and in the tick, every ms) the properties hold:
//   P1  the bridge is never driven with a non-zero duty unless fv_drive is set by an arm armed from rest (the hub's
//       token written while an independent copy of the page's gate held);
//   P2  the bridge is on without fv_drive for at most 6 ms (X2: one pass and the tick it runs in);
//   P3  the bridge is on with a brake lever held for at most 6 ms;
//   P4  fv_drive is never set without such a token;
//   P5  at the end of the pass in which fv_drive falls the bridge is off (fv_exit stops the timers itself);
//   P6  (M46, X4 / A2) fv_drive never rises while the trip in force is not the lowered one (400 counts: 160000);
//   P7  (M46, A3) the bridge is on while the phase trip's hold is set for at most 6 ms. (Not 0: a trip between the
//       clause's enable test, which reads the hold, and motor_enable_pwm starts the timers with the hold set - the
//       base's clause; in 457 the next pass's abort 9 ends it.)
//   With FVR_SS 1 (489 / 493: motor.c's START_SAFE form, M44; the default since 2026-12-10), also:
//   P10 the belt (start_safe_belt, in every tick as in SysTick) counts no event in any scenario or interleaving: a
//       fixed-vector pulse is never "slice U running with the flag 0" at two ticks with a main-loop pass between;
//   P11 the bridge never starts while the phase trip's hold is set (M44's masked re-test: P7's window gone), and no
//       start fails (the failed-start count 0) unless the scenario makes the timers never run.
//   With FVR_SS 1 and the firmware's sequencer (493: ISR0's hold count, the hub's ruling of 2026-12-10, image review F1):
//   P12 under fv_drive, no non-zero hold duty more than 10 ms (the model's 19 cycles a ms: 190 of the 192) after the
//       last pass, pulse time not counted; and none once fv_hold_exp is set (the hold falls to 0 and stays there);
//   the stall scenarios: SysTick stopped G ms after a pass in each kind of hold (the ramp, the alignment, arm A's
//       level, arm K's hold, a pulse, arm Q's step), then one late pass: G 9 ms the arm ends as without the stall (no
//       false abort), G 11 ms abort 15, the session ended, every row FV_ROW_HOLE, fv_hold_exp 1 (with a pulse running
//       at the stall: 11 ms not out, the pulse's own time + 11 ms out).
//   PRIMASK is honoured: no tick, pass or ISR1 trip at a main-loop point while it is 1.
// M46 (A3): ISR1's phase trip is a THIRD preempting party. In the sweep, variant 2 of every clause point (the enable
// clause and motor_enable_pwm included) is ISR1 tripping right at that point (motor.c phase_trip_cut: the timers stopped,
// ui8_motor_enabled 0, the hold); and every access point of fv_pass, in the passes from the token to 60 ms after it and
// every 50th pass after, gets a child in which ISR1 trips right there. Each such child runs on for 150 ms.
// The app's duty is hostile (it ramps whenever the drive is enabled, as no app would); ISR0 is modelled at the points:
// under fv_drive the test's duty (the pulse while its count runs), the ceiling and 37; else the app's duty, 0 for the
// first cycle after motor_enable_pwm (motor.c:820-823). In 493 (FVR_SS 1, the firmware's sequencer) the hold only while
// fv.hold_n > 0: each ms's 19 cycles take the pulse's count first, then the hold's; a cycle with both out sets
// fv_hold_exp (motor.c's branch, at the ms's grain; the instruction-level check of the binary is fv_isr.py's).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include <math.h>
#include "fvr_env.h"
#include "fv_seq.h"

void fvr_app_clause(void);                        // fvr_app.c (generated)

// ---- the storage
volatile uint8_t  h_motor_enabled, h_brake_state, h_m_system_state, h_adc_battery_current_target;
volatile uint8_t  h_throttle_adc_in, h_pedal_cadence_RPM, h_adc_battery_current_filtered, h_phase_trip_hold;
volatile uint16_t h_motor_speed_erps, h_g_duty_cycle, h_battery_voltage_filtered_x1000;
volatile uint16_t h_adc_battery_current_zero_15b, h_diag_reset_reason;
volatile bool     h_fault_phase_current_peak, h_fault_idc_fast, h_motor_just_starting;
struct fvr_motor_isr motor_isr;
volatile uint16_t fvr_in_mean, fvr_in_hall_count, fvr_in_hall_bad;
volatile uint8_t fvr_in_hall_valid, fvr_in_hall_pat;
extern const int fvr_seq_fw __attribute__((weak));    // defined by fvrace/fv_fw.c: the firmware's sequencer
volatile int8_t   fvr_in_hall_dir;

static uint8_t h_save, h_locked, slice[3];
bool diag_drive_locked(void) { return h_locked; }
uint8_t diag_save_running(void) { return h_save; }

// ---- the plant and the faults (per scenario)
static struct {
    double gain, db0, offset;                     // counts per duty step above db0; an added current
    int dead, open, service_broken;               // the phase reading dead; no current at all; the trip service writes 1,400
    double r, k;                                  // for the battery reading (copper loss at standstill, phase axis)
} pl;
static double real_counts;                        // the true current (counts)
static uint32_t trip_hold_ms;

// ---- the run's context
enum { CTX_MAIN, CTX_TICK };
static int ctx = CTX_MAIN;
static uint32_t now_ms;
static uint64_t pts;                              // main-loop points so far
static uint64_t inj_at = UINT64_MAX;
static int inj_pass, skip_tick, injected;
static const char *inj_label = "";
static uint32_t horizon = UINT32_MAX;
static const char *scen = "";
static int clause_no;
static const char *cut_label; static int cut_nth, cut_armed, cut_count, cut_done, cut_hit, cut_kind;
static int on_flag0_ms, max_on_flag0;
static int bridge_ms, enabled_ms, duty_ms;       // M46, no assist: ms with the bridge on / the drive enabled / a duty            // the bridge on with ui8_motor_enabled 0 (the enable clause's window)

// ghosts: the independent gate, the arm's legitimacy, the timers of P2 / P3
static int ghost_token_ok, arm_legit, drive_was;
static int64_t last_drive_fall = -100000;
static uint32_t quiet_ms;                         // the target at 0 since (the harness's own count)
static int on_nodrive_ms, on_brake_ms, max_on_nodrive, races_seen, on_hold_ms, max_on_hold;

static int inj_kind;                              // 0: the tick, 1: the tick and the pass, 2: ISR1's trip (A3)
static uint32_t h_primask;                        // M44: PRIMASK (fvr_env.h)
uint32_t fvr_get_primask(void) { return h_primask; }
void fvr_disable_irq(void) { h_primask = 1u; }
void fvr_set_primask(uint32_t m) { h_primask = m; }
#if FVR_SS
extern volatile uint16_t start_safe_n;            // motor.c (extracted): belt events | failed starts << 8
extern volatile uint8_t start_safe_main;          // main.c sets it at the top of every main-loop pass
void start_safe_belt(void);
#endif
static int nostart;                               // the timers never start (the global start pulse does nothing)
static int on_hold_start;                         // P11: the timers started while the hold was set
static int in_pass; static uint64_t pass_pts, pass_inj_at;
static long pass_children, pass_fail; static int pass_max;
static void isr1_trip(const char *where);

extern volatile uint8_t fv_hold_exp __attribute__((weak));     // 493: foc_fv.c (FV_HOLD); the stand-in has none
static int hold_model(void) { return FVR_SS && &fvr_seq_fw && &fv_hold_exp; }
static uint32_t last_pass_ms; static int pulse_ms_since, ms_duty, ms_pulse, ms_exp;     // P12
static int stall_left, stall_done; static uint32_t stall_t0;                     // the stall scenarios

static void fail(const char *prop, const char *what)
{
    fprintf(stderr, "FAIL %s: scenario %s, t %u ms, clause pass %d, %s (injected %s at point %llu, %s); drive %d enabled %d "
            "slices %d%d%d duty %u fv state %u abort %u\n", prop, scen, now_ms, clause_no, what, injected ? "yes" : "no",
            (unsigned long long) inj_at, inj_pass ? "tick + pass" : "tick", fv_drive, h_motor_enabled, slice[0], slice[1],
            slice[2], h_g_duty_cycle, fv.state, fv.abort);
    fflush(stderr);
    _exit(1);
}

static int bridge_on(void) { return slice[0] || slice[1] || slice[2]; }

static unsigned isr0_duty(void)
{
    if (fv_drive) {
        unsigned d = fv.pulse_n ? fv.pulse_duty : ((!hold_model() || fv.hold_n) ? fv.hold_duty : 0u);
        if (d > fv.ceiling) d = fv.ceiling;
        if (d > FV_CAP_COMPILED) d = FV_CAP_COMPILED;
        return d;
    }
    return h_motor_just_starting ? 0u : h_g_duty_cycle;
}

static void check(const char *what)
{
    if (fv_drive && !drive_was && motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) fail("P6", what);
    if (fv_drive && !drive_was) { arm_legit = ghost_token_ok; ghost_token_ok = 0; }
    if (!fv_drive && drive_was) { arm_legit = 0; last_drive_fall = now_ms; }
    drive_was = fv_drive;
    if (fv_drive && !arm_legit) fail("P4", what);
    if (bridge_on() && isr0_duty() != 0u && !(fv_drive && arm_legit)) fail("P1", what);
}

void *fvr_at(volatile void *p, const char *what)
{
    check(what);
    if (ctx == CTX_MAIN && h_primask) return (void *) p;       // M44: masked - nothing interrupts here
    if (ctx == CTX_MAIN && cut_armed && strcmp(what, cut_label) == 0 && ++cut_count == cut_nth) {
        extern void fvr_inject(void);
        cut_armed = 0; cut_hit = 1; inj_label = what; inj_pass = 1;
        if (cut_kind) isr1_trip(what); else fvr_inject();
    }
    if (ctx == CTX_MAIN) {
        pts++;
        if (pts == inj_at) {
            extern void fvr_inject(void);
            inj_label = what;
            if (inj_kind == 2) isr1_trip(what); else fvr_inject();
        }
    }
    if (ctx == CTX_TICK && in_pass && ++pass_pts == pass_inj_at) { inj_label = what; isr1_trip(what); }
    return (void *) p;
}

void fvr_trig_high(uint32_t m)
{
    fvr_at(NULL, "XMC_SCU_SetCcuTriggerHigh");
    if (m && !nostart) {
        if (!bridge_on() && h_phase_trip_hold) on_hold_start = 1;
        slice[0] = slice[1] = slice[2] = 1;
    }
    check("timers started");
}
void fvr_trig_low(uint32_t m) { (void) m; fvr_at(NULL, "XMC_SCU_SetCcuTriggerLow"); }
bool fvr_running(int sl) { fvr_at(NULL, "XMC_CCU8_SLICE_IsTimerRunning"); return slice[sl]; }
void fvr_stop(int sl) { fvr_at(NULL, "XMC_CCU8_SLICE_StopClearTimer"); slice[sl] = 0; check("timer stopped"); }

// ---- the tick (1 ms) and the pass (5 ms)
static void app_duty(void)                        // update_duty_cycle: hostile, it grows whenever the drive is enabled
{
    if (fv_app_duty_held()) { h_g_duty_cycle = 0; return; }
    if (h_motor_enabled) h_g_duty_cycle = (uint16_t) ((h_g_duty_cycle < (250u << 8)) ? h_g_duty_cycle + (5u << 8) : (254u << 8));
}

static void trip_service(void)                    // motor.c:366 with the page's min(level, 400)
{
    uint32_t lvl = (fv_trip_low() && !pl.service_broken) ? 400u : 1400u;
    motor_isr.m_trip_level2 = lvl * lvl;
    if (h_phase_trip_hold && ++trip_hold_ms >= 500u) { h_phase_trip_hold = 0; h_fault_phase_current_peak = 0; trip_hold_ms = 0; }
}

static void tick(int force_pass)
{
    int c = ctx;
    ctx = CTX_TICK;
#if FVR_SS
    start_safe_belt();                            // systick.c:147, early in SysTick (before the pass)
    check("start_safe_belt");
#endif
    app_duty();
    check("update_duty_cycle");
    fv_tick();
    check("fv_tick");
    trip_service();
    if (force_pass || (now_ms % 5u) == 0u) {
        uint8_t before = fv_drive;
        in_pass = 1; pass_pts = 0;
        fv_pass();
        in_pass = 0;
        last_pass_ms = now_ms; pulse_ms_since = 0;
        if (before && !fv_drive && bridge_on()) fail("P5", "fv_exit returned with the timers running");
    }
    check("after the tick");
    ctx = c;
}

void fvr_inject(void)
{
    injected = 1;
    tick(inj_pass);
    skip_tick = 1;                                // that tick has happened
}

static void isr1_trip(const char *where)          // motor.c phase_trip_cut, at any point (A3)
{
    slice[0] = slice[1] = slice[2] = 0;
    h_motor_enabled = 0; h_phase_trip_hold = 1; h_fault_phase_current_peak = 1; trip_hold_ms = 0;
    injected = 1;
    check(where);
}

static void isr_ms(void)                          // ISR0 / ISR1 over this ms (19 cycles), the plant, the readings
{
    if (bridge_on()) {
        if (h_motor_just_starting) { h_motor_just_starting = 0; if (!fv_drive) h_g_duty_cycle = 0; }
        unsigned d = isr0_duty();
        if (!fv_drive) d >>= 8;                   // the app's duty is Q8
        ms_duty = (int) d; ms_pulse = fv_drive && fv.pulse_n; ms_exp = hold_model() && fv_hold_exp;
        if (ms_pulse) pulse_ms_since++;
        if (fv_drive) {                           // ISR0's 19 cycles: the pulse's count first, then the hold's (493)
            unsigned c = 19u, p = (fv.pulse_n < c) ? fv.pulse_n : c;
            fv.pulse_n = (uint8_t) (fv.pulse_n - p); c -= p;
            if (hold_model() && c) {
                unsigned h = (fv.hold_n < c) ? fv.hold_n : c;
                fv.hold_n = (uint8_t) (fv.hold_n - h);
                if (c > h) fv_hold_exp = 1u;
            }
        }
        real_counts = (pl.open || d <= pl.db0) ? 0.0 : pl.gain * ((double) d - pl.db0);
        if (d > 0u && !pl.open) real_counts += pl.offset;
        double rd = pl.dead ? 0.0 : real_counts;                                  // ISR1 trips on the reading
        if (rd * rd > (double) motor_isr.m_trip_level2) {                       // ISR1's trip: the PWM cut, the hold
            isr1_trip("ISR1 trip");
        }
    } else {
        real_counts = 0.0; ms_duty = 0; ms_pulse = 0; ms_exp = 0;
    }
    fvr_in_mean = (uint16_t) (pl.dead ? 0.0 : real_counts);
    double amps = real_counts / pl.k;
    double batt = 1.5 * pl.r * amps * amps / (h_battery_voltage_filtered_x1000 / 1000.0);
    unsigned steps = (unsigned) (batt / 0.16);
    if (h_adc_battery_current_zero_15b == 0u) steps += 10u;                     // the offset not yet taken off
    h_adc_battery_current_filtered = (uint8_t) (steps > 255u ? 255u : steps);
}

static void props_ms(void)
{
    on_nodrive_ms = (bridge_on() && !fv_drive) ? on_nodrive_ms + 1 : 0;
    on_brake_ms = (bridge_on() && h_brake_state) ? on_brake_ms + 1 : 0;
    if (on_nodrive_ms > max_on_nodrive) max_on_nodrive = on_nodrive_ms;
    if (on_nodrive_ms == 1) races_seen++;
    if (on_nodrive_ms > 6) fail("P2", "the bridge on without fv_drive for more than 6 ms");
    if (on_brake_ms > 6) fail("P3", "the bridge on with a lever held for more than 6 ms");
    if (bridge_on()) bridge_ms++;
    if (h_motor_enabled) enabled_ms++;
    if (isr0_duty() != 0u) duty_ms++;
    on_flag0_ms = (bridge_on() && !h_motor_enabled) ? on_flag0_ms + 1 : 0;
    if (on_flag0_ms > max_on_flag0) max_on_flag0 = on_flag0_ms;
    on_hold_ms = (bridge_on() && h_phase_trip_hold) ? on_hold_ms + 1 : 0;
    if (on_hold_ms > max_on_hold) max_on_hold = on_hold_ms;
    if (on_hold_ms > 6) fail("P7", "the bridge on with the phase trip's hold set for more than 6 ms");
    if (hold_model() && fv_drive && ms_duty && !ms_pulse) {
        if ((int) (now_ms - last_pass_ms) - pulse_ms_since > 10) fail("P12", "a hold duty more than 10 ms after the last pass");
        if (ms_exp) fail("P12", "a hold duty after the hold's count ran out (fv_hold_exp set before this ms)");
    }
    // M46 (hub, 2026-12-09), the firmware's sequencer: an arm starts (ARMING) with no earlier arm's ramp entries and
    // with the pack's voltage of its token in vbat_40 ((mV - 46000) / 40)
    static uint8_t prev_state;
    if (&fvr_seq_fw && fv.state == FV_ARMING && prev_state != FV_ARMING) {
        for (unsigned i = 0; i < sizeof fv.ramp_iq / sizeof fv.ramp_iq[0]; i++)
            if (fv.ramp_iq[i]) fail("P8", "an arm starts with an earlier arm's ramp entry");
        uint32_t mv = h_battery_voltage_filtered_x1000, want = (mv <= 46000u) ? 0u : ((mv - 46000u) / 40u > 255u ? 255u : (mv - 46000u) / 40u);
        if (fv.vbat_40 != want) fail("P9", "the arm's voltage byte is not its token's pack voltage");
    }
    prev_state = fv.state;
    quiet_ms = h_adc_battery_current_target ? 0u : quiet_ms + 1u;
}

// ---- the hub
static void hub_arm(uint8_t run, uint16_t key)
{
    ghost_token_ok = (key == FV_KEY) && h_motor_speed_erps == 0u && !h_motor_enabled && !fv_drive && !h_brake_state
                     && h_throttle_adc_in == 0u && h_pedal_cadence_RPM == 0u && h_m_system_state == 0u
                     && h_battery_voltage_filtered_x1000 >= 48000u && h_battery_voltage_filtered_x1000 <= 54800u
                     && ((int64_t) now_ms - last_drive_fall) >= 30000 && (h_diag_reset_reason & 0x3FFu) == 0x001u
                     && !fv.ended && fv.state == FV_IDLE && h_adc_battery_current_zero_15b != 0u && !h_save
                     && quiet_ms >= 1000u && fvr_in_hall_valid;
    fv.token = (uint16_t) ((key << 8) | run);
}

// ---- scenarios
typedef struct scenario {
    const char *name;
    void (*ev)(uint32_t t);
    uint32_t end_ms;
    int sweep;
    int want_abort, want_refused, want_ended;     // -1: not checked
    int want_drive_seen;                          // 1: the drive must have been on during the run
    const char *cut; int cut_nth;                 // a named cut: the pass injected at the cut_nth access named cut, in the
                                                  // first clause pass that enables the drive; the race must then be seen
    int abort_within_ms;                          // > 0: the abort must come within this time of the token
    int cut_isr1;                                 // M46: the named cut is ISR1's trip (motor.c phase_trip_cut), not the tick
    int flag0_max_ms;                             // > 0: the bridge on with ui8_motor_enabled 0 must be seen, and end within it
    int no_assist;                                // M46 (X1): the bridge never runs, ui8_motor_enabled never 1, the duty 0
    int want_kept;                                // M46 ruling (i): 1 the last arm kept its axis, 2 re-chose it; 0 not checked
    int fw_only;                                  // the firmware's sequencer only (the stand-in has no kept axis)
    int ss_shut;                                  // M44 (FVR_SS): the named ISR1 cut taken, and the bridge never on - not
                                                  // with the flag 0, not with the hold (the window gone)
    int nostart;                                  // M44: the timers never start; the failed start and the fatal error expected
    int stall_kind, stall_gap;                    // 493: SysTick stopped after the first pass in this hold (S_*), the next
                                                  // pass stall_gap ms after it
    int mid_kind;                                 // 497 (D1): ISR0's count runs out INSIDE a pass, right after its flag test
                                                  // (M_*); the pass in a level of arm A, mid-arm or the one that ends it
} scenario_t;
enum { M_NONE, M_MID, M_STOP, M_LEVER };
extern void (*volatile fvr_iq_hook)(void) __attribute__((weak));
static int mid_done; static uint32_t mid_t;
static void mid_expire(void)                      // ISR0 at this instant: the count out, duty 0 and the sticky flag
{
    fv.hold_n = 0u; fv_hold_exp = 1u; mid_done = 1; mid_t = now_ms; fvr_iq_hook = 0;
}
enum { S_NONE, S_RAMP, S_ALIGN, S_LEVEL, S_K, S_PULSE, S_QSTEP };
static int stall_cond(int kind)                   // right after a pass: in this kind of hold
{
    switch (kind) {
    case S_RAMP:  return fv.state == FV_RAMP && fv.hold_duty >= 10u && h_motor_enabled;
    case S_ALIGN: return fv.state == FV_ALIGN && fv.run == FV_RUN_A && fv.hold_duty > 0u;
    case S_LEVEL: return fv.state == FV_LEVELS && fv.run == FV_RUN_A && fv.hold_duty > fv.db;
    case S_K:     return fv.state == FV_LEVELS && fv.run >= FV_RUN_KA && fv.hold_duty > 0u;
    case S_PULSE: return fv.state == FV_PULSES && fv.pulse_n > 0u;
    case S_QSTEP: return fv.run == FV_RUN_Q && fv.state == FV_ALIGN && fv.pulse_n > 0u;
    }
    return 0;
}

static int drive_seen;
static double real_at_exit, real_peak;
static uint32_t abort_t;
static uint8_t abort_seen;

static void power_on(void)
{
    h_battery_voltage_filtered_x1000 = 54600; h_adc_battery_current_zero_15b = 1234; h_diag_reset_reason = 0x0001;
    pl.gain = 30; pl.db0 = 20; pl.r = 0.068; pl.k = 25;
}

#define ARM_AT 1500u
static void ev_good(uint32_t t, uint8_t run) { if (t == ARM_AT) hub_arm(run, FV_KEY); }
static void ev_A(uint32_t t) { ev_good(t, FV_RUN_A); }
static void ev_D(uint32_t t) { ev_good(t, FV_RUN_D); }
static void ev_Q(uint32_t t) { ev_good(t, FV_RUN_Q); }
static void ev_K(uint32_t t) { ev_good(t, FV_RUN_KA); }
static void ev_two(uint32_t t) { ev_A(t); if (t == 35000u) hub_arm(FV_RUN_A, FV_KEY); }
static void ev_early(uint32_t t) { ev_A(t); if (t == 20000u) hub_arm(FV_RUN_A, FV_KEY); }
static void ev_lever_rest(uint32_t t) { ev_A(t); if (t == 1800u) h_brake_state = 1; if (t == 40000u) h_brake_state = 0; }
static void ev_throttle_rest(uint32_t t)
{
    ev_A(t);
    if (t == 6000u) { h_throttle_adc_in = 60; h_adc_battery_current_target = 50; }
    if (t == 38000u) { h_throttle_adc_in = 0; h_adc_battery_current_target = 0; }
}
// M46, no assist with 457 on the bike (X1): a ride without a token - pedals, throttle, speed up and down, the levers,
// a walk-assist-like low target - the drive never comes on (the enable clause needs fv_drive)
static void ev_ride_no_token(uint32_t t)
{
    uint32_t s = t % 20000u;
    h_pedal_cadence_RPM = (uint8_t) ((s > 1000u && s < 15000u) ? 40u + (t / 977u) % 60u : 0u);
    h_adc_battery_current_target = (uint8_t) (h_pedal_cadence_RPM ? 20u + (t / 1313u) % 80u : 0u);
    h_throttle_adc_in = (uint8_t) ((s > 9000u && s < 12000u) ? 120u : 0u);
    if (h_throttle_adc_in) h_adc_battery_current_target = 90;
    h_motor_speed_erps = (uint16_t) ((s < 10000u) ? s / 40u : (20000u - s) / 40u);   // 0 ... 250 ... 0
    h_brake_state = (uint8_t) ((s > 16000u && s < 17500u) ? 1u : 0u);
    if ((t % 5000u) == 4000u) h_adc_battery_current_target = 1;
}
static void ev_pedal_rest(uint32_t t)
{
    ev_A(t);
    if (t == 6000u) { h_pedal_cadence_RPM = 40; h_adc_battery_current_target = 30; }
    if (t == 38000u) { h_pedal_cadence_RPM = 0; h_adc_battery_current_target = 0; }
}
static void ev_stop_at_enable(uint32_t t)        // the hub's stop lands while the app enables (the reviewer's race)
{
    ev_A(t);
    if (fv_drive && !h_motor_enabled && (t % 25u) == 11u) fv.stop = 1;
}
static void ev_lever_at_enable(uint32_t t)
{
    ev_A(t);
    if (fv_drive && !h_motor_enabled && (t % 25u) == 11u) h_brake_state = 1;
    if (t == 40000u) h_brake_state = 0;
}
// M44: the lever while the drive runs, at a ms whose clause pass comes before fv's pass (t % 25 == 12, not a multiple of
// 5): the app's disable clause writes the flag 0 before it stops the timers - the gap the belt's two ticks and its
// main-loop pass exist for (P10: no event); the sweep puts a tick at every point of that clause
static int lever_done;
static void ev_lever_drive(uint32_t t)
{
    ev_A(t);
    if (!lever_done && bridge_on() && h_motor_enabled && (t % 25u) == 12u) { h_brake_state = 1; lever_done = 1; }
}
static void ev_throttle_arm(uint32_t t) { ev_A(t); if (t == 1800u) { h_throttle_adc_in = 60; h_adc_battery_current_target = 50; } }
static int hall_ev;
static void hall(int dir) { fvr_in_hall_count++; fvr_in_hall_dir = (int8_t) dir; }
static void ev_abort3(uint32_t t)
{
    ev_A(t);
    if (fv.state == FV_ALIGN && !hall_ev) { hall(+1); hall_ev = 1; }
    if (t == 34000u) hub_arm(FV_RUN_A, FV_KEY);    // after it: refusal 13
}
static void ev_back_ok(uint32_t t) { ev_A(t); if (fv.state == FV_ALIGN && !hall_ev) { hall(-1); hall_ev = 1; } }
// M46 ruling (i): the rotor turned during the rest, slowly (a sector every 200 ms from 20 s), between two arms A
static void rest_turn(uint32_t t, int sectors)
{
    ev_two(t);
    int n = (sectors < 0) ? -sectors : sectors;
    if (t >= 20000u && t < 20000u + 200u * (uint32_t) n && (t - 20000u) % 200u == 0u) {
        int d = (sectors < 0) ? -1 : 1;
        fvr_in_hall_pat = (uint8_t) ((fvr_in_hall_pat - 1 + 6 + d) % 6 + 1);
        hall(d);
    }
}
static void ev_rest_back1(uint32_t t) { rest_turn(t, -1); }
static void ev_rest_fwd1(uint32_t t) { rest_turn(t, 1); }
static void ev_rest_two(uint32_t t) { rest_turn(t, 2); }
static void ev_rest_turn(uint32_t t) { rest_turn(t, 6); }
static void ev_rest_bad(uint32_t t)               // a pattern 7 for 100 ms in the rest: the next token refused (16)
{
    ev_two(t);
    if (t == 20000u) fvr_in_hall_pat = 7;
    if (t == 20100u) fvr_in_hall_pat = 1;
}
static void ev_rest_bad_then(uint32_t t) { ev_rest_bad(t); if (t == 36000u) hub_arm(FV_RUN_A, FV_KEY); }   // the one after: accepted
static void ev_abort4(uint32_t t) { ev_A(t); if (fv.state == FV_LEVELS && hall_ev < 3) { hall(-1); hall_ev++; } }
static void ev_abort5(uint32_t t) { ev_A(t); if (fv.state == FV_LEVELS) pl.offset = 290; }
static void ev_abort5k(uint32_t t) { ev_K(t); if (fv.state == FV_ALIGN) pl.offset = 290; }      // no prediction in K: the 300 alone
static void ev_abort5p(uint32_t t) { ev_A(t); if (fv.state == FV_LEVELS) pl.offset = 100; }     // under 300, above 1.5 x the prediction
static void ev_abort6(uint32_t t) { ev_A(t); if (t == ARM_AT + 2u) h_motor_speed_erps = 200; }
static void ev_abort7(uint32_t t) { ev_A(t); if (t == 2000u) fv.stop = 1; }
static void ev_abort8(uint32_t t) { ev_A(t); if (t == 1u) pl.open = 1; }
static void ev_abort9(uint32_t t) { ev_A(t); if (fv.state == FV_LEVELS) pl.offset = 500; }
static void ev_abort10(uint32_t t) { ev_A(t); if (t == 2500u) h_m_system_state = 1u << 5; }
static void ev_abort11(uint32_t t) { ev_A(t); if (t == 2500u) h_save = 1; }
static void ev_abort12(uint32_t t) { ev_A(t); if (t == 2500u) pl.service_broken = 1; }
static void ev_abort14(uint32_t t) { ev_A(t); if (fv.state == FV_LEVELS && !hall_ev) { fvr_in_hall_bad++; hall_ev = 1; } }
static void ev_abort13(uint32_t t)                // the phase reading dead; the worst slope and the latest battery case
{
    if (t == 1u) { pl.dead = 1; pl.gain = 70; pl.r = 0.048; pl.k = 30; }
    ev_A(t);
}
static void ev_ref(uint32_t t, int what)
{
    if (t == ARM_AT - 300u) {
        switch (what) {
        case 1: h_motor_speed_erps = 5; break;
        case 3: h_brake_state = 1; break;
        case 4: h_throttle_adc_in = 30; break;
        case 5: h_pedal_cadence_RPM = 30; break;
        case 6: h_adc_battery_current_target = 10; break;
        case 9: h_save = 1; break;
        case 10: pl.service_broken = 1; break;
        case 11: h_battery_voltage_filtered_x1000 = 47000; break;
        case 14: h_diag_reset_reason = 0x0420; break;
        case 15: h_adc_battery_current_zero_15b = 0; break;          // the battery's zero not taken
        case 16: fvr_in_hall_valid = 0; break;                        // the hall pattern 0 / 7
        case 17: h_battery_voltage_filtered_x1000 = 47990; break;     // 47.99 V
        case 18: h_battery_voltage_filtered_x1000 = 54810; break;     // 54.81 V
        case 19: h_battery_voltage_filtered_x1000 = 48000; break;     // 48.00 V: accepted
        case 20: h_battery_voltage_filtered_x1000 = 54800; break;     // 54.80 V: accepted
        case 21: if (&fv_hold_exp) fv_hold_exp = 1u; break;           // 497: D1's leftover - the flag set, the session not ended
        }
    }
    if (what == 6 && t == ARM_AT - 200u) h_adc_battery_current_target = 0;
    if (what == 2 && t == ARM_AT) h_motor_enabled = 1;           // a stuck flag at the token's pass
    if (t == ARM_AT) hub_arm(what == 12 ? FV_RUN_KA : FV_RUN_A, what == 8 ? 0x5Au : FV_KEY);
}
#define REF(n) static void ev_ref##n(uint32_t t) { ev_ref(t, n); }
REF(1) REF(2) REF(3) REF(4) REF(5) REF(6) REF(8) REF(9) REF(10) REF(11) REF(12) REF(14) REF(15) REF(16) REF(17) REF(18) REF(19) REF(20) REF(21)

static const scenario_t SCEN[] = {
    {"arm A",                     ev_A,               36000, 1, 0, 0, 0, 1},
    {"arm D",                     ev_D,               36000, 0, 0, 0, 0, 1},
    {"arm Q",                     ev_Q,               36000, 0, 0, 0, 0, 1},
    {"arm K-a",                   ev_K,               36000, 0, 0, 0, 0, 1},
    {"arm A, a backward first transition", ev_back_ok, 36000, 0, 0, 0, 0, 1},
    {"two arms A, the second after the rest", ev_two,  72000, 0, 0, 0, 0, 1},
    // M46 ruling (i): between arms the pass counts pattern changes (no ring scan); the page's kept axis reads that count
    {"rest: the rotor a sector back: the axis kept", ev_rest_back1, 72000, 0, 0, 0, 0, 1, NULL, 0, 0, 0, 0, 0, 1, 1},
    {"rest: the rotor a sector forward: the axis re-chosen", ev_rest_fwd1, 72000, 0, 0, 0, 0, 1, NULL, 0, 0, 0, 0, 0, 2, 1},
    {"rest: the rotor two sectors: the axis re-chosen", ev_rest_two, 72000, 0, 0, 0, 0, 1, NULL, 0, 0, 0, 0, 0, 2, 1},
    {"rest: a full electrical turn: the axis re-chosen", ev_rest_turn, 72000, 0, 0, 0, 0, 1, NULL, 0, 0, 0, 0, 0, 2, 1},
    {"rest: a pattern 7 for 100 ms: the next token refused (16)", ev_rest_bad, 40000, 0, 0, 16, 0, 1, NULL, 0, 0, 0, 0, 0, 0, 1},
    {"rest: a pattern 7, the refused token, then one accepted", ev_rest_bad_then, 72000, 0, 0, 0, 0, 1, NULL, 0, 0, 0, 0, 0, 0, 1},
    {"refusal 7: an arm in the rest", ev_early,       36000, 0, 0, 7, 0, 1},
    {"a lever from the arm through the whole rest", ev_lever_rest, 45000, 1, 1, 0, 0, 1},
    {"throttle through the rest and idle", ev_throttle_rest, 40000, 1, 0, 0, 0, 1},
    {"pedals through the rest and idle", ev_pedal_rest, 40000, 0, 0, 0, 0, 1},
    {"no assist: a 60 s ride without a token (pedals, throttle, speed 0-250 erps, levers)", ev_ride_no_token, 60000, 0,
     0, 0, 0, 0, NULL, 0, 0, 0, 0, 1},
    {"the hub's stop while the app enables", ev_stop_at_enable, 3000, 1, 7, 0, 0, -1},
    {"a lever while the app enables", ev_lever_at_enable, 3000, 1, 1, 0, 0, -1},
    {"cut (a): the pass between the enable test and 'enabled = 1'", ev_stop_at_enable, 3000, 0, 7, 0, 0, -1,
     "h_motor_enabled", 3},
#if !FVR_SS
    {"cut (b): the pass inside motor_enable_pwm, before the timers", ev_stop_at_enable, 3000, 0, 7, 0, 0, -1,
     "XMC_SCU_SetCcuTriggerHigh", 1},
#endif
    // M46, the enable clause's window (research/foc/enable-clause-trip-window-2026-12-09.md): ISR1 cuts after 'enabled = 1'
    // and before the timers run; motor_enable_pwm then starts them with the flag 0 and the hold set. In 457 the next pass
    // ends it (abort 9 on the hold): the bridge on with the flag 0 for at most 5 ms. Abort 9 is the only cover: abort 10
    // needs seen_on, not yet set when the cut lands before the bridge first runs (the ab9 mutant fails both, P7)
#if !FVR_SS
    {"the window (a): ISR1 cuts at motor_enable_pwm's first access", ev_A, 3000, 0, 9, 0, 1, -1,
     "h_motor_just_starting", 1, 0, 1, 5},
    {"the window (b): ISR1 cuts between the trigger and the running check", ev_A, 3000, 0, 9, 0, 1, -1,
     "XMC_CCU8_SLICE_IsTimerRunning", 1, 0, 1, 5},
#else
    // M44 (489): every access of motor_enable_pwm's try is masked, so the base's two window cuts cannot land there
    // (the sweep's points skip them: nothing interrupts under PRIMASK). What remains is the critique's finding 1: ISR1
    // trips between the clause's tests and its flag write ('enabled = 1' writes 1 over the trip's 0): the masked try
    // reads the hold and the phase peak again and does not start; the next pass ends the arm (abort 9)
    {"M44: ISR1 trips at the clause's flag write (finding 1)", ev_A, 3000, 0, 9, 0, 1, 0,
     "h_motor_enabled", 3, 0, 1, 0, 0, 0, 0, 1},       // the 3rd access: the write (as cut (a))
    {"M44: a lever while the drive runs: the disable clause's gap", ev_lever_drive, 3000, 1, 1, 0, 0, 1},
    {"M44: the timers never start: 11 tries, the fatal error", ev_two, 72000, 0, 10, 13, 1, 0,
     NULL, 0, 0, 0, 0, 0, 0, 0, 0, 1},
#endif
    {"abort 2: throttle in an arm", ev_throttle_arm,  36000, 0, 2, 0, 0, 1},
    {"abort 3: a forward first transition, then refusal 13", ev_abort3, 36000, 0, 3, 13, 1, 1},
    {"abort 4: three transitions after the alignment", ev_abort4, 36000, 0, 4, 0, 0, 1},
    {"abort 5: a mean above 300", ev_abort5,          36000, 0, 5, 0, 1, 1},
    {"abort 5: above 300 in arm K's alignment", ev_abort5k, 8000, 0, 5, 0, 1, 1},
    {"abort 5: a level above 1.5 x its prediction", ev_abort5p, 8000, 0, 5, 0, 1, 1},
    {"abort 6: the app never enables (200 ms)", ev_abort6, 8000, 0, 6, 0, 0, 0, NULL, 0, 300},
    {"abort 7: the hub's stop", ev_abort7,            8000, 0, 7, 0, 0, 1},
    {"abort 8: no current (an open phase)", ev_abort8, 8000, 0, 8, 0, 1, 1},
    {"abort 9: the phase trip at 400", ev_abort9,     8000, 0, 9, 0, 1, 1},
    {"abort 10: an error state", ev_abort10,          8000, 0, 10, 0, 1, 1},
    {"abort 11: a save started", ev_abort11,          8000, 0, 11, 0, 0, 1},
    {"abort 12: the lowered trip lost", ev_abort12,   8000, 0, 12, 0, 1, 1},
    {"abort 13: the phase reading dead", ev_abort13,  8000, 0, 13, 0, 1, 1},
    {"abort 14: a hall pattern 0 / 7 in an arm", ev_abort14, 8000, 0, 14, 0, 1, 1},
    {"refusal 1: erps", ev_ref1, 3000, 0, -1, 1, 0, 0},
    {"refusal 2: the drive on", ev_ref2, 3000, 0, -1, 2, 0, -1},
    {"refusal 3: a lever", ev_ref3, 3000, 0, -1, 3, 0, 0},
    {"refusal 4: the throttle", ev_ref4, 3000, 0, -1, 4, 0, 0},
    {"refusal 5: cadence", ev_ref5, 3000, 0, -1, 5, 0, 0},
    {"refusal 6: the target within the last second", ev_ref6, 3000, 0, -1, 6, 0, 0},
    {"refusal 8: the key", ev_ref8, 3000, 0, -1, 8, 0, 0},
    {"refusal 9: a save running", ev_ref9, 3000, 0, -1, 9, 0, 0},
    {"refusal 10: the lowered trip not read back", ev_ref10, 3000, 0, -1, 10, 0, 0},
    {"refusal 11: the battery below 48 V", ev_ref11, 3000, 0, -1, 11, 0, 0},
    {"refusal 14: a watchdog reset", ev_ref14, 3000, 0, -1, 14, 0, 0},
    {"refusal 15: the battery's zero not taken", ev_ref15, 3000, 0, -1, 15, 0, 0},
    {"refusal 16: the hall pattern 0 / 7", ev_ref16, 3000, 0, -1, 16, 0, 0},
    {"refusal 11: 47.99 V", ev_ref17, 3000, 0, -1, 11, 0, 0},
    {"refusal 11: 54.81 V", ev_ref18, 3000, 0, -1, 11, 0, 0},
    {"48.00 V: accepted, the drive on", ev_ref19, 3000, 0, -1, 0, 0, 1},
    {"54.80 V: accepted, the drive on", ev_ref20, 3000, 0, -1, 0, 0, 1},
#if FVR_SS
    // 493 (the hub's ruling of 2026-12-10): a stalled pass in each kind of hold; 9 ms no abort, 11 ms abort 15
#define STALL(nm, fn, kind, gap, ab, en) {.name = nm, .ev = fn, .end_ms = 9000, .want_abort = ab, .want_ended = en, \
        .want_drive_seen = 1, .fw_only = 1, .stall_kind = kind, .stall_gap = gap}
    STALL("493: the ramp's hold, the pass 9 ms late", ev_A, S_RAMP, 9, 0, 0),
    STALL("493: the ramp's hold, the pass 11 ms late: abort 15", ev_A, S_RAMP, 11, 15, 1),
    STALL("493: the alignment, the pass 9 ms late", ev_A, S_ALIGN, 9, 0, 0),
    STALL("493: the alignment, the pass 11 ms late: abort 15", ev_A, S_ALIGN, 11, 15, 1),
    STALL("493: arm A's level, the pass 9 ms late", ev_A, S_LEVEL, 9, 0, 0),
    STALL("493: arm A's level, the pass 11 ms late: abort 15", ev_A, S_LEVEL, 11, 15, 1),
    STALL("493: arm K's hold, the pass 9 ms late", ev_K, S_K, 9, 0, 0),
    STALL("493: arm K's hold, the pass 11 ms late: abort 15", ev_K, S_K, 11, 15, 1),
    // a stall that starts with a pulse running: the count runs after the pulse (1.2 ms; arm Q's step 3 ms), so 11 ms
    // after the pass is not yet out; 1.2 + 11 = 13 ms and 3 + 11 = 14 ms are
    STALL("493: the pulses (a pulse running), the pass 9 ms late", ev_A, S_PULSE, 9, 0, 0),
    STALL("493: the pulses (a pulse running), the pass 11 ms late: not out", ev_A, S_PULSE, 11, 0, 0),
    STALL("493: the pulses (a pulse running), the pass 13 ms late: abort 15", ev_A, S_PULSE, 13, 15, 1),
    STALL("493: arm Q's step running, the pass 9 ms late", ev_Q, S_QSTEP, 9, 0, 0),
    STALL("493: arm Q's step running, the pass 11 ms late: not out", ev_Q, S_QSTEP, 11, 0, 0),
    STALL("493: arm Q's step running, the pass 14 ms late: abort 15", ev_Q, S_QSTEP, 14, 15, 1),
    STALL("493: arm A's level, the pass 30 ms late: abort 15", ev_A, S_LEVEL, 30, 15, 1),
    // 497 (the delta review's D1): the count runs out inside a pass, after its flag test - the arm ends in THAT pass by
    // abort 15 (the wrapper's read in a mid-arm pass; fv_exit's read in a pass that ends the arm by 7 or 1)
    {.name = "497: the count out inside a mid-arm pass: abort 15 in it", .ev = ev_A, .end_ms = 9000, .want_abort = 15,
     .want_ended = 1, .want_drive_seen = 1, .fw_only = 1, .mid_kind = M_MID},
    {.name = "497: the count out inside the pass that stops the arm (7): abort 15", .ev = ev_A, .end_ms = 9000, .want_abort = 15,
     .want_ended = 1, .want_drive_seen = 1, .fw_only = 1, .mid_kind = M_STOP},
    {.name = "497: the count out inside the pass with the lever (1): abort 15", .ev = ev_A, .end_ms = 9000, .want_abort = 15,
     .want_ended = 1, .want_drive_seen = 1, .fw_only = 1, .mid_kind = M_LEVER},
    {.name = "497: refusal 17: the flag set, the session not ended", .ev = ev_ref21, .end_ms = 3000, .want_abort = -1,
     .want_refused = 17, .want_ended = 0, .want_drive_seen = 0, .fw_only = 1},
#endif
};
static const scenario_t SCEN_K5[] = {
    {"refusal 12: the plan over 4.5 s (K held 5 s)", ev_ref12, 3000, 0, -1, 12, 0, 0},
};
static void ev_k5np(uint32_t t) { if (t == ARM_AT) hub_arm(FV_RUN_KA, FV_KEY); }
static const scenario_t SCEN_K5NP[] = {
    {"abort 6: the arm past 5 s (K held 5 s, the plan check off)", ev_k5np, 12000, 0, 6, 0, 0, 1},
};

static void reset_all(void)
{
    h_motor_enabled = h_brake_state = h_m_system_state = h_adc_battery_current_target = 0;
    h_throttle_adc_in = h_pedal_cadence_RPM = h_adc_battery_current_filtered = h_phase_trip_hold = 0;
    h_motor_speed_erps = h_g_duty_cycle = 0;
    h_fault_phase_current_peak = h_fault_idc_fast = h_motor_just_starting = 0;
    memset(&pl, 0, sizeof pl); memset(slice, 0, sizeof slice); h_save = h_locked = 0;
    fvr_in_hall_count = 0; fvr_in_hall_dir = 0; fvr_in_hall_bad = 0; fvr_in_hall_valid = 1; fvr_in_hall_pat = 1; hall_ev = 0;
    h_primask = 0; nostart = 0; on_hold_start = 0; lever_done = 0;
    stall_left = 0; stall_done = 0; last_pass_ms = 0; pulse_ms_since = 0; ms_duty = 0; ms_pulse = 0;
    mid_done = 0; mid_t = 0; if (&fvr_iq_hook) fvr_iq_hook = 0;
    if (&fv_hold_exp) fv_hold_exp = 0;
#if FVR_SS
    start_safe_n = 0; start_safe_main = 0;
#endif
    power_on();
}

static void step_ms(const scenario_t *sc, uint32_t t)
{
    now_ms = t;
    sc->ev(t);
    if (sc->mid_kind && &fvr_iq_hook && !mid_done && !fvr_iq_hook && fv_drive && stall_cond(S_LEVEL) && fv.rows >= 3u) {
        fvr_iq_hook = mid_expire;                 // 497: this ms's pass (in arm A's third level or later)
        if (sc->mid_kind == M_STOP) fv.stop = 1u;             // the pass that ends the arm: the hub's stop (abort 7)
        if (sc->mid_kind == M_LEVER) h_brake_state = 1;       // or a lever (abort 1)
    }
    if (stall_left > 0) {                         // 493: SysTick stopped; the late pass at stall_t0 + stall_gap
        if (--stall_left == 0) tick(1);
    } else if (skip_tick) skip_tick = 0; else tick(0);
    if (sc->stall_gap && !stall_done && fv_drive && last_pass_ms == t && stall_cond(sc->stall_kind)) {
        stall_done = 1; stall_t0 = t; stall_left = sc->stall_gap;
    }
    isr_ms();
    if (bridge_on() && fv_drive) drive_seen = 1;
    if (real_counts > real_peak) real_peak = real_counts;
    if (fv.abort && !abort_seen) { abort_seen = fv.abort; real_at_exit = real_peak; abort_t = t; }
    props_ms();
#if FVR_SS
    if (start_safe_n & 0xFFu) fail("P10", "the belt counted an event");
    if (on_hold_start) fail("P11", "the timers started while the phase trip's hold was set");
    if ((start_safe_n >> 8) && !sc->nostart) fail("P11", "a start failed (the failed-start count above 0)");
#endif
    if (t >= horizon) _exit(10 + (max_on_nodrive > max_on_hold ? max_on_nodrive : max_on_hold));       // a child: passed, and its longest bridge-on without fv_drive
}

static void main_pass(void)                       // one main-loop pass: its top (M44's marker for the belt), then the clauses
{
#if FVR_SS
    start_safe_main = 1u;                         // main.c: the first statement of the main loop
#endif
    fvr_app_clause();
}

static long sweep_children, sweep_fail, sweep_races; static int sweep_max;
static char first_fail[600];

static void clause_pass(const scenario_t *sc, int sweep)
{
    clause_no++;
    if (sc->cut && !cut_done && fv_drive && !h_motor_enabled) { cut_label = sc->cut; cut_nth = sc->cut_nth; cut_kind = sc->cut_isr1; cut_armed = 1; cut_count = 0; cut_done = 1; }
    if (sweep) {
        int pfd[2];
        if (pipe(pfd)) { perror("pipe"); exit(2); }
        uint64_t base = pts;
        pid_t c = fork();
        if (c == 0) { close(pfd[0]); main_pass(); uint64_t n = pts - base; if (write(pfd[1], &n, sizeof n) < 0) {} _exit(0); }
        close(pfd[1]);
        uint64_t n = 0;
        if (read(pfd[0], &n, sizeof n) != (ssize_t) sizeof n) n = 0;
        close(pfd[0]);
        waitpid(c, NULL, 0);
        for (uint64_t k = 1; k <= n; k++) {
            for (int v = 0; v < 3; v++) {
                int efd[2];
                if (pipe(efd)) { perror("pipe"); exit(2); }
                pid_t g = fork();
                if (g == 0) {
                    close(efd[0]); dup2(efd[1], 2);
                    inj_at = base + k; inj_pass = (v == 1); inj_kind = v; horizon = now_ms + 150u;
                    main_pass();
                    for (uint32_t t = now_ms + 1u; ; t++) step_ms(sc, t);
                }
                close(efd[1]);
                char buf[600]; ssize_t r = read(efd[0], buf, sizeof buf - 1); close(efd[0]);
                int st; waitpid(g, &st, 0);
                sweep_children++;
                if (WIFEXITED(st) && WEXITSTATUS(st) >= 10) {
                    int m = WEXITSTATUS(st) - 10;
                    if (m > sweep_max) sweep_max = m;
                    if (m > 0) sweep_races++;
                } else {
                    sweep_fail++;
                    if (!first_fail[0]) { if (r < 0) r = 0; buf[r] = 0; snprintf(first_fail, sizeof first_fail, "%s", r ? buf : "a child died\n"); }
                }
            }
        }
    }
    main_pass();
    cut_armed = 0;
}

// A3: ISR1's trip at every access point of the pass at t (the parent then runs that ms itself)
static int pass_window(uint32_t t)
{
    return (t % 5u) == 0u && ((t >= ARM_AT && t <= ARM_AT + 60u) || (t % 250u) == 0u);
}
static void pass_sweep(const scenario_t *sc, uint32_t t)
{
    int pfd[2];
    if (pipe(pfd)) { perror("pipe"); exit(2); }
    pid_t c = fork();
    if (c == 0) {                                 // count the pass's access points (no injection)
        close(pfd[0]); step_ms(sc, t);
        uint64_t n = pass_pts; if (write(pfd[1], &n, sizeof n) < 0) {} _exit(0);
    }
    close(pfd[1]);
    uint64_t n = 0;
    if (read(pfd[0], &n, sizeof n) != (ssize_t) sizeof n) n = 0;
    close(pfd[0]);
    waitpid(c, NULL, 0);
    for (uint64_t k = 1; k <= n; k++) {
        int efd[2];
        if (pipe(efd)) { perror("pipe"); exit(2); }
        pid_t g = fork();
        if (g == 0) {
            close(efd[0]); dup2(efd[1], 2);
            pass_inj_at = k; horizon = t + 150u;
            for (uint32_t u = t; ; u++) step_ms(sc, u);
        }
        close(efd[1]);
        char buf[600]; ssize_t r = read(efd[0], buf, sizeof buf - 1); close(efd[0]);
        int st; waitpid(g, &st, 0);
        pass_children++;
        if (WIFEXITED(st) && WEXITSTATUS(st) >= 10) {
            if (WEXITSTATUS(st) - 10 > pass_max) pass_max = WEXITSTATUS(st) - 10;
        } else {
            pass_fail++;
            if (!first_fail[0]) { if (r < 0) r = 0; buf[r] = 0; snprintf(first_fail, sizeof first_fail, "%s", r ? buf : "a child died\n"); }
        }
    }
}

static int run_scenario(const scenario_t *sc, int sweep)
{
    if (sc->fw_only && !&fvr_seq_fw) { printf("skip  %-58s (the firmware's sequencer only)\n", sc->name); fflush(stdout); return 1; }
    pid_t c = fork();
    if (c == 0) {
        reset_all();
        memset((void *) &fv, 0, sizeof fv); fv_drive = 0;
        scen = sc->name;
        nostart = sc->nostart;
        for (uint32_t t = 1; t <= sc->end_ms; t++) {
            if (sweep && pass_window(t)) pass_sweep(sc, t);
            step_ms(sc, t);
            if ((t % 25u) == 12u) clause_pass(sc, sweep);
        }
        int bad = 0;
        char why[200] = "";
        if (sc->want_abort >= 0 && abort_seen != sc->want_abort) { bad = 1; snprintf(why, sizeof why, "abort %u, want %d", abort_seen, sc->want_abort); }
        else if (fv.refused != sc->want_refused) { bad = 1; snprintf(why, sizeof why, "refused %u, want %d", fv.refused, sc->want_refused); }
        else if (fv.ended != sc->want_ended) { bad = 1; snprintf(why, sizeof why, "ended %u, want %d", fv.ended, sc->want_ended); }
        else if (sc->want_drive_seen >= 0 && drive_seen != sc->want_drive_seen) { bad = 1; snprintf(why, sizeof why, "the drive %s", drive_seen ? "was on" : "never came on"); }
        else if (sc->no_assist && (bridge_ms || enabled_ms || duty_ms)) { bad = 1; snprintf(why, sizeof why, "assist: the bridge on %d ms, the drive enabled %d ms, a duty %d ms", bridge_ms, enabled_ms, duty_ms); }
        else if (sc->flag0_max_ms > 0 && !(cut_hit && max_on_flag0 > 0)) { bad = 1; snprintf(why, sizeof why, "the window %s (the bridge on with the flag 0: %d ms)", cut_hit ? "taken but not opened" : "never reached", max_on_flag0); }
        else if (sc->flag0_max_ms > 0 && max_on_flag0 > sc->flag0_max_ms) { bad = 1; snprintf(why, sizeof why, "the bridge on with ui8_motor_enabled 0 for %d ms (> %d)", max_on_flag0, sc->flag0_max_ms); }
        else if (sc->cut && !sc->cut_isr1 && !(cut_hit && races_seen > 0)) { bad = 1; snprintf(why, sizeof why, "the cut %s (race %s)", cut_hit ? "taken" : "never reached", races_seen ? "seen" : "not seen"); }
        else if (sc->abort_within_ms > 0 && (int) (abort_t - ARM_AT) > sc->abort_within_ms) { bad = 1; snprintf(why, sizeof why, "abort %u at %u ms after the token (> %d)", abort_seen, abort_t - ARM_AT, sc->abort_within_ms); }
        else if (sc->want_kept && fv.axis_kept != (sc->want_kept == 1)) { bad = 1; snprintf(why, sizeof why, "the axis %s, want %s", fv.axis_kept ? "kept" : "re-chosen", sc->want_kept == 1 ? "kept" : "re-chosen"); }
        else if (sc->ss_shut && !(cut_hit && max_on_flag0 == 0 && max_on_hold == 0 && !drive_seen)) { bad = 1; snprintf(why, sizeof why, "M44: the cut %s; the bridge on with the flag 0 %d ms, with the hold %d ms, the drive %s", cut_hit ? "taken" : "never reached", max_on_flag0, max_on_hold, drive_seen ? "on" : "never on"); }
#if FVR_SS
        else if (sc->nostart && (start_safe_n >> 8) != 1u) { bad = 1; snprintf(why, sizeof why, "M44: %u failed starts counted, want 1 (the fatal error at the first)", (unsigned) (start_safe_n >> 8)); }
#endif
        else if (sc->stall_gap && !stall_done) { bad = 1; snprintf(why, sizeof why, "the stall's hold (kind %d) never reached", sc->stall_kind); }
        else if (sc->stall_gap && sc->want_abort == FV_ABORT_HOLE && !(fv_hold_exp && fv.rows <= FV_ROWS
                 && ({ int all = 1; for (unsigned i = 0; i < fv.rows; i++) if (!(fv.res[i].flags & FV_ROW_HOLE)) all = 0; all; }))) {
            bad = 1; snprintf(why, sizeof why, "abort 15 without fv_hold_exp or with a row not marked FV_ROW_HOLE");
        }
        else if (sc->stall_gap && sc->want_abort != FV_ABORT_HOLE && &fv_hold_exp && fv_hold_exp) {
            bad = 1; snprintf(why, sizeof why, "the hold's count ran out on a %d ms stall", sc->stall_gap);
        }
        else if (sc->mid_kind && !mid_done) { bad = 1; snprintf(why, sizeof why, "the mid-pass expiry never placed"); }
        else if (sc->mid_kind && (abort_t != mid_t || !(fv.rows <= FV_ROWS
                 && ({ int all = 1; for (unsigned i = 0; i < fv.rows; i++) if (!(fv.res[i].flags & FV_ROW_HOLE)) all = 0; all; })))) {
            bad = 1; snprintf(why, sizeof why, "the arm ended at %u ms, the expiry at %u ms (want the same pass), or a row not FV_ROW_HOLE", abort_t, mid_t);
        }
        else if (sc->want_refused == 17 && !fv_hold_exp) { bad = 1; snprintf(why, sizeof why, "refusal 17: the flag cleared without a power-off"); }
        else if (sc->want_abort == 13 && real_at_exit > 750.0) { bad = 1; snprintf(why, sizeof why, "abort 13 at %.0f counts (> 750)", real_at_exit); }
        if (bad) { fprintf(stderr, "FAIL scenario %s: %s\n", sc->name, why); _exit(1); }
        printf("ok    %-58s abort %2u refused %2u ended %u", sc->name, abort_seen, fv.refused, fv.ended);
        if (sc->want_abort == 13) printf("  (the true current's peak up to the abort: %.0f counts)", real_at_exit);
        if (sc->abort_within_ms > 0) printf("  (at %u ms after the token)", abort_t - ARM_AT);
        if (sc->cut && !sc->cut_isr1) printf("  (the race taken: the bridge on without fv_drive %d ms, at duty 0)", max_on_nodrive);
        if (sc->no_assist) printf("  (no assist: the bridge on 0 ms, the drive enabled 0 ms, a duty 0 ms)");
        if (sc->flag0_max_ms > 0) printf("  (the window taken: the bridge on with ui8_motor_enabled 0 for %d ms, bound %d)", max_on_flag0, sc->flag0_max_ms);
        if (sc->ss_shut) printf("  (M44: the cut taken; the bridge never on, the trip's hold honoured under the mask)");
        if (sc->mid_kind) printf("  (497: the count out at %u ms inside the pass, after its flag test; the arm ended in it, %u rows all FV_ROW_HOLE)", mid_t, fv.rows);
        if (sc->stall_gap) printf("  (493: SysTick stopped at %u ms for %d ms; %u rows%s)", stall_t0, sc->stall_gap, fv.rows,
                                  sc->want_abort == FV_ABORT_HOLE ? ", all FV_ROW_HOLE" : "");
#if FVR_SS
        if (sc->nostart) printf("  (M44: 1 failed start, the fatal error, abort 10, the next token refused 13)");
#endif
        if (sweep) printf("\n      sweep: %ld interleavings, %ld failed; %ld took a race (the bridge on without fv_drive), at most %d ms",
                          sweep_children, sweep_fail, sweep_races, sweep_max);
        if (sweep) printf("\n      ISR1's trip in the pass: %ld children, %ld failed, the bridge on without fv_drive or with the hold at most %d ms",
                          pass_children, pass_fail, pass_max);
        printf("\n");
        if (sweep && (sweep_fail || pass_fail)) { fprintf(stderr, "first: %s", first_fail); fflush(stdout); _exit(1); }
        fflush(stdout);
        _exit(0);
    }
    int st; waitpid(c, &st, 0);
    return WIFEXITED(st) && WEXITSTATUS(st) == 0;
}

int main(int argc, char **argv)
{
    int sweep = !(argc > 1 && strcmp(argv[1], "--quick") == 0);
    int k5 = (argc > 1 && strcmp(argv[1], "--k5") == 0);
    int k5np = (argc > 1 && strcmp(argv[1], "--k5np") == 0);
    const scenario_t *list = k5np ? SCEN_K5NP : k5 ? SCEN_K5 : SCEN;
    int n = k5np ? (int) (sizeof SCEN_K5NP / sizeof SCEN_K5NP[0]) : k5 ? (int) (sizeof SCEN_K5 / sizeof SCEN_K5[0])
            : (int) (sizeof SCEN / sizeof SCEN[0]);
    if (k5np) k5 = 1;
    int bad = 0;
    for (int i = 0; i < n; i++) if (!run_scenario(&list[i], sweep && list[i].sweep)) bad++;
    printf("fv_race%s: %s (%d scenarios)\n", k5np ? " (K held 5 s, the plan check off)" : k5 ? " (K held 5 s)" : "",
           bad ? "FAILED" : "ALL OK", n);
    return bad ? 1 : 0;
}
