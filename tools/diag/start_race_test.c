// SPDX-License-Identifier: GPL-3.0-only
// start_race_test.c - M44's race harness for the start path (start_race.py builds it with the generated sr_app.c:
// ebike_app.c's clauses and motor.c's start-path functions, verbatim). Host only.
//
// The parties: the MAIN LOOP (the clauses, motor_enable_pwm / motor_disable_pwm), every access of which is a point;
// ISR1's phase trip (two consecutive cycles above the level: phase_trip_above with the gap 1), ISR1's fast battery
// trip, the VADC overcurrent interrupt, and the 1 ms tick (the belt in START_SAFE). One interrupt is injected at one
// point per run; if the main loop has masked interrupts it is pending and runs at the unmask. After the pass, three
// ticks (and ISR1 cycles below the level, which change nothing).
//
// The checks (START_SAFE; SR_SS 1):
//   W  never "slice U running with the flag 0" after the pass and two ticks (the window) - at every point, every party
//   C  "the flag 1" only with slice U running, after the pass
//   B  no belt event in any run in which the state was consistent before the pass (no false belt event)
//   R  the retry: a start after 1 ... 11 triggers drives; never (or after 12): drive off, the fatal error, one count;
//      bounded (no hang)
//   T  the belt: the stuck state stopped at the 2nd tick and counted; the 3rd event: the next enable refused, fatal
//   S  the counts stop at 255
// The control (--base, the base's code): the window must SHOW for the trip parties and the hang for a timer that never
// starts; exit 0 only if both show.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "sr_env.h"

#ifndef SR_SS
#define SR_SS 1
#endif

volatile uint8_t  h_motor_enabled, h_brake_state, h_m_system_state, h_adc_battery_current_target, h_phase_trip_hold;
volatile uint16_t h_motor_speed_erps, h_g_duty_cycle, h_start_safe_n;
volatile uint8_t  h_start_safe_main;
volatile bool     h_fault_phase_current_peak, h_fault_idc_fast, h_motor_just_starting;
volatile uint32_t h_pwm_ticks, h_adc_battery_current_15b;
volatile int16_t  h_phase_trip_sample[2][3];
struct sr_motor_isr motor_isr;
void sr_isr1_trip(int32_t i);
extern const uint8_t sr_error_fatal;
#define ERROR_FATAL sr_error_fatal
extern const uint8_t sr_error_ovc;
#define ERROR_BATTERY_OVERCURRENT sr_error_ovc

enum { E_NONE = 0, E_CUT = 1, E_IDC = 2, E_VADC = 4, E_TICK = 8, E_TICK2 = 16 };
static const char *ename(int e) { return e == E_CUT ? "ISR1 phase trip" : e == E_IDC ? "ISR1 fast battery trip"
                                       : e == E_VADC ? "VADC overcurrent" : e == E_TICK ? "1 ms tick"
                                       : e == E_TICK2 ? "2 ticks back to back" : "none"; }
static int in_isr, primask, pending;
static long point, target;
static int evt;
static int running[3];
static int trig_hi, trig_n, start_after;       // start_after: the trigger pulse that starts the timers (0 = never)
static int vw_only;                             // V and W start at every pulse, U never (the task: "not ruled out")
static jmp_buf hang_jmp;
static int fired_masked;
static int entry_mask;                          // the review's F1: PRIMASK on entry to the pass (1: entered masked)

bool diag_drive_locked(void) { return false; }

static void run_isr(int e)
{
    in_isr++;
    if (e == E_CUT) {                           // two consecutive cycles above the level: the second one here
        h_pwm_ticks++;
        motor_isr.m_trip_tick = h_pwm_ticks - 1u;
        sr_isr1_trip(20000);
    } else if (e == E_IDC) {
        h_adc_battery_current_15b = 40000u;
        sr_isr1_idc();
        h_adc_battery_current_15b = 0u;
    } else if (e == E_VADC) {
        VADC0_G0_0_IRQHandler();
    } else if (e == E_TICK) {
#if SR_SS
        start_safe_belt();
#endif
    } else if (e == E_TICK2) {                  // a SysTick over 1 ms, the next one tail-chained: no main-loop pass between
#if SR_SS
        start_safe_belt();
        start_safe_belt();
#endif
    }
    in_isr--;
}
static void fire(void)
{
    if (primask) { pending |= evt; fired_masked = 1; }
    else run_isr(evt);
}
void *sr_at(volatile void *p, const char *what)
{
    (void) what;
    if (!in_isr) {
        if (point == target) fire();
        point++;
    }
    return (void *) p;
}
uint32_t sr_get_primask(void) { sr_at(&primask, "primask"); return (uint32_t) primask; }
void sr_set_primask(uint32_t m)
{
    if (in_isr) return;
    if (m && !primask) sr_at(&primask, "primask");  // the review's F2: the instruction BEFORE the mask is a point too
    primask = (int) m;
    if (!m && pending) { int p = pending; pending = 0; for (int b = 1; b <= 16; b <<= 1) if (p & b) run_isr(b); }
    sr_at(&primask, "primask");                 // the instruction after: a point
}
void sr_trig_high(uint32_t m) { (void) m; sr_at(&trig_hi, "trig"); trig_hi = 1; }
void sr_trig_low(uint32_t m)
{
    (void) m;
    sr_at(&trig_hi, "trig");
    if (trig_hi) {
        trig_hi = 0;
        trig_n++;
        if (trig_n > 100000) longjmp(hang_jmp, 1);
        if (start_after && trig_n >= start_after) running[0] = running[1] = running[2] = 1;
        if (vw_only) running[1] = running[2] = 1;
    }
}
bool sr_running(int s) { sr_at(&running[s], "running"); return running[s] != 0; }
void sr_stop(int s) { sr_at(&running[s], "stop"); running[s] = 0; }

typedef struct {
    const char *name;
    int pre_enabled, pre_running, brake;    // the state before the pass
    int start_after;
    int masked_entry;                       // the review's F1: the pass entered with PRIMASK 1 (no caller does)
} scen_t;

static void reset(const scen_t *sc)
{
    h_motor_enabled = (uint8_t) sc->pre_enabled; h_brake_state = (uint8_t) sc->brake; h_m_system_state = 0;
    h_adc_battery_current_target = 10; h_phase_trip_hold = 0; h_motor_speed_erps = 0; h_g_duty_cycle = 0;
    h_start_safe_n = 0; h_start_safe_main = 1 /* the main loop has passed its top */; h_fault_phase_current_peak = false; h_fault_idc_fast = false; h_motor_just_starting = false;
    h_pwm_ticks = 1000u; h_adc_battery_current_15b = 0u; memset((void *) h_phase_trip_sample, 0, sizeof h_phase_trip_sample);
    motor_isr.m_trip_tick = 0x80000000u;
    entry_mask = sc->masked_entry;
    in_isr = 0; primask = entry_mask; pending = 0; point = 0; target = -1; evt = E_NONE; fired_masked = 0;
    running[0] = running[1] = running[2] = sc->pre_running;
    trig_hi = 0; trig_n = 0; start_after = sc->start_after; vw_only = 0;
}

typedef struct { int hang, window, flag_no_run, belt, fatal, fails, on, masked, unhonoured, pm_bad, starting; } res_t;

static res_t one_run(const scen_t *sc, int e, long k, long *npoints)
{
    res_t r = {0};
    reset(sc);
    evt = e; target = k;
    if (setjmp(hang_jmp)) { r.hang = 1; in_isr = 0; primask = 0; return r; }
    sr_app_clause();
    if (npoints) *npoints = point;
    // the review's F1: PRIMASK after the pass is what it was on entry; entered masked, an interrupt that fired is still
    // pending (not delivered by the pass)
    r.pm_bad = (primask != entry_mask) || (entry_mask && fired_masked && !pending);
    r.starting = h_motor_just_starting;         // the review's F5 (read before ISR1 could consume it)
    primask = 0;
    if (pending) { int p = pending; pending = 0; for (int b = 1; b <= 16; b <<= 1) if (p & b) run_isr(b); }   // the caller unmasks
    target = -1;                                // after the pass: three ticks, nothing else injected
    for (int t = 0; t < 3; t++) {
        if (t == 2) r.window = running[0] && !h_motor_enabled;      // after two ticks
        h_start_safe_main = 1;                  // the main loop passed its top since the last tick
        run_isr(E_TICK);
    }
    r.flag_no_run = h_motor_enabled && !running[0];
    r.belt = h_start_safe_n & 0xFF;
    r.fails = h_start_safe_n >> 8;
    r.fatal = (h_m_system_state & ERROR_FATAL) != 0;
    r.on = h_motor_enabled && running[0];
    // the critique's finding 1: a trip that FIRED (ISR1's fast Idc trip, the VADC overcurrent, ISR1's phase cut) must be
    // honoured - the drive not on after the pass (the clause's own tests can be passed before the trip lands)
    r.unhonoured = r.on && (h_fault_idc_fast || h_fault_phase_current_peak || (h_m_system_state & ERROR_BATTERY_OVERCURRENT)
                            || h_phase_trip_hold);
    r.masked = fired_masked;
    return r;
}

static int bad;
static char first[400];
static void fail(const char *fmt, const char *a, const char *b, long k)
{
    bad++;
    if (!first[0]) snprintf(first, sizeof first, fmt, a, b, k);
}
// the review's F1: every other pass (entered with PRIMASK 0) leaves it 0
static void pm_check(void) { if (SR_SS && primask) fail("a pass left PRIMASK %s%s (%ld)", "1", "", 0); }

int main(int argc, char **argv)
{
    int base = (argc > 1) && !strcmp(argv[1], "--base");
    (void) base;
    const scen_t sweeps[] = {
        {"enable (a start from rest, the timers start at once)", 0, 0, 0, 1},
        {"enable, the timers start at the 5th pulse (inside the retry)", 0, 0, 0, 5},
        {"enable, the timers start at the 11th pulse (the last try)", 0, 0, 0, 11},
        {"disable (the brake, the drive on)", 1, 1, 1, 1},
        {"enable ENTERED MASKED (PRIMASK 1 kept; nothing delivered in the pass)", 0, 0, 0, 1, 1},
    };
    const int evts[] = {E_CUT, E_IDC, E_VADC, E_TICK, E_TICK2};
    long runs = 0, windows = 0, masked = 0, hangs = 0, unhon = 0;
    printf("start_race (%s code): every party at every point of the pass\n", SR_SS ? "START_SAFE" : "the BASE's");
    for (unsigned s = 0; s < sizeof sweeps / sizeof sweeps[0]; s++) {
        const scen_t *sc = &sweeps[s];
        long n = 0;
        res_t r0 = one_run(sc, E_NONE, -1, &n);
        long sw = 0, sm = 0;
        if (SR_SS) {
            if (sc->pre_enabled == 0 && !r0.on) fail("%s: no interrupt: the drive did not start%s (%ld)", sc->name, "", 0);
            // the review's F5: a start begins from duty 0 - motor_just_starting set by the try that started the timers
            if (sc->pre_enabled == 0 && r0.on && !r0.starting) fail("%s: no interrupt: started without motor_just_starting%s (%ld)", sc->name, "", 0);
            if (sc->pre_enabled == 1 && (running[0] || h_motor_enabled)) fail("%s: no interrupt: not stopped%s (%ld)", sc->name, "", 0);
        }
        for (unsigned ei = 0; ei < 5; ei++) {
            long w = 0;
            for (long k = 0; k <= n; k++) {
                res_t r = one_run(sc, evts[ei], k, NULL);
                runs++;
                if (r.masked) sm++;
                if (r.hang) { hangs++; if (SR_SS) fail("%s / %s at point %ld: HANG", sc->name, ename(evts[ei]), k); continue; }
                if (SR_SS && r.pm_bad) fail("%s / %s at point %ld: PRIMASK after the pass is not its entry value (or a pending interrupt was delivered masked)", sc->name, ename(evts[ei]), k);
                if (SR_SS && r.on && !r.starting) fail("%s / %s at point %ld: the drive on without motor_just_starting", sc->name, ename(evts[ei]), k);
                if (r.window) {
                    w++;
                    if (SR_SS) fail("%s / %s at point %ld: the WINDOW (slice U running, the flag 0)", sc->name, ename(evts[ei]), k);
                }
                if (r.unhonoured) {
                    unhon++;
                    if (SR_SS) fail("%s / %s at point %ld: a trip that fired NOT HONOURED (the drive on after it)", sc->name, ename(evts[ei]), k);
                }
                if (SR_SS && r.flag_no_run) fail("%s / %s at point %ld: the flag 1 with the timers stopped", sc->name, ename(evts[ei]), k);
                if (SR_SS && r.belt) fail("%s / %s at point %ld: a FALSE belt event", sc->name, ename(evts[ei]), k);
                if (SR_SS && r.fatal) fail("%s / %s at point %ld: the fatal error without a failed start", sc->name, ename(evts[ei]), k);
                if (SR_SS && (evts[ei] != E_TICK) && (evts[ei] != E_TICK2) && sc->pre_enabled == 1 && r.on)
                    fail("%s / %s at point %ld: still driving after the brake and the cut", sc->name, ename(evts[ei]), k);
            }
            sw += w;
            printf("  %-62s %-22s %3ld points: the window in %ld\n", sc->name, ename(evts[ei]), n + 1, w);
        }
        windows += sw; masked += sm;
        printf("     (%ld runs had the interrupt land in the masked section: pending, run at the unmask)\n", sm);
    }
    // R: the retry, the timers never starting (and starting only at the 12th pulse: one too late)
    const scen_t never = {"enable, the timers NEVER start", 0, 0, 0, 0};
    const scen_t late = {"enable, the timers start at the 12th pulse", 0, 0, 0, 12};
    for (int i = 0; i < 2; i++) {
        const scen_t *sc = i ? &late : &never;
        long n = 0;
        res_t r = one_run(sc, E_NONE, -1, &n);
        if (r.hang) {
            hangs++;
            printf("  %-62s HANG (the main loop spins: the watchdog's reset loop)\n", sc->name);
            if (SR_SS) fail("%s: HANG%s (%ld)", sc->name, "", 0);
        } else {
            printf("  %-62s %ld pulses; drive %s, the flag %d, fatal %d, failed starts %d\n", sc->name, (long) trig_n,
                   r.on ? "ON" : "off", h_motor_enabled, r.fatal, r.fails);
            if (SR_SS && (r.on || h_motor_enabled || running[0] || !r.fatal || r.fails != 1 || trig_n != 11 || r.pm_bad))
                fail("%s: not ended as ruled (11 pulses, the drive off, fatal, 1 count)%s (%ld)", sc->name, "", trig_n);
        }
        if (SR_SS) {                            // the trips inside the retry loop: pending till the unmask, then they cut
            for (unsigned ei = 0; ei < 3; ei++) for (long k = 0; k <= n; k++) {
                res_t q = one_run(sc, evts[ei], k, NULL);
                if (q.hang || q.window || q.on || q.flag_no_run || q.pm_bad) fail("%s / %s at point %ld: hang, window, drive on or PRIMASK", sc->name, ename(evts[ei]), k);
            }
        }
    }
#if SR_SS
    // R2: V and W start, U never: the retry ends, and every slice is stopped (the failed start's motor_disable_pwm)
    {
        const scen_t sc = {"enable, V and W start, U never", 0, 0, 0, 0};
        reset(&sc); vw_only = 1;
        if (setjmp(hang_jmp)) { fail("%s: HANG%s (%ld)", sc.name, "", 0); }
        else {
            sr_app_clause(); pm_check();
            printf("  %-62s %d pulses; U %d V %d W %d, the flag %d, fatal %d\n", sc.name, trig_n, running[0], running[1],
                   running[2], h_motor_enabled, (h_m_system_state & ERROR_FATAL) != 0);
            if (running[0] || running[1] || running[2] || h_motor_enabled || !(h_m_system_state & ERROR_FATAL))
                fail("%s: a slice left running or not fatal%s (%ld)", sc.name, "", 0);
        }
    }
    // T: the belt. The stuck state forced (slice U running, the flag 0) - stopped at the 2nd tick, counted
    {
        const scen_t st = {"stuck", 0, 1, 0, 1};
        reset(&st);
        h_adc_battery_current_target = 0;       // (no enable in the clause passes below)
        run_isr(E_TICK);
        int still = running[0];
        run_isr(E_TICK);                        // no main-loop pass between (a tail-chained tick): not counted
        int still2 = running[0], n_tail = h_start_safe_n & 0xFF;
        h_start_safe_main = 1;                  // the main loop passed its top
        run_isr(E_TICK);
        printf("  belt: a 2nd tick before the main loop ran again: %s, count %d\n", still2 ? "running (not counted)" : "STOPPED", n_tail);
        if (!still2 || n_tail) fail("belt: %s%s (%ld)", "counted on a tick before the main loop ran again", "", n_tail);
        printf("  belt: the stuck state after one tick %s, after the main loop and a tick %s; count %d\n", still ? "running" : "STOPPED",
               running[0] ? "RUNNING" : "stopped", h_start_safe_n & 0xFF);
        if (!still || running[0] || (h_start_safe_n & 0xFF) != 1) fail("belt: %s%s (%ld)", "not stopped at the 2nd tick / count", "", 0);
        for (int ev = 2; ev <= 3; ev++) {       // the 2nd and the 3rd event
            running[0] = running[1] = running[2] = 1;
            run_isr(E_TICK); h_start_safe_main = 1; run_isr(E_TICK);
        }
        int n3 = h_start_safe_n & 0xFF, fatal_before = (h_m_system_state & ERROR_FATAL) != 0;
        h_adc_battery_current_target = 10;      // the rider asks: the enable clause
        sr_app_clause(); pm_check();
        printf("  belt: 3 events (count %d, fatal before the next enable %d); the next enable: drive %s, the flag %d, fatal %d\n",
               n3, fatal_before, running[0] ? "ON" : "off", h_motor_enabled, (h_m_system_state & ERROR_FATAL) != 0);
        if (n3 != 3 || running[0] || h_motor_enabled || !(h_m_system_state & ERROR_FATAL))
            fail("belt: %s%s (%ld)", "the 3rd event did not end in the fatal error", "", n3);
        // after 2 events the enable is still allowed
        reset(&st); h_adc_battery_current_target = 0;
        for (int ev = 1; ev <= 2; ev++) { running[0] = running[1] = running[2] = 1; run_isr(E_TICK); h_start_safe_main = 1; run_isr(E_TICK); }
        h_adc_battery_current_target = 10;
        sr_app_clause(); pm_check();
        printf("  belt: 2 events; the next enable: drive %s, fatal %d\n", (running[0] && h_motor_enabled) ? "ON" : "off",
               (h_m_system_state & ERROR_FATAL) != 0);
        if (!(running[0] && h_motor_enabled) || (h_m_system_state & ERROR_FATAL)) fail("belt: %s%s (%ld)", "2 events refused the drive", "", 0);
    }
    // Z: the zero learning's "drive off" (motor.c, capture_3_phase_current_offset): the flag 0 AND slice U stopped
    {
        extern uint8_t sr_drive_off(void);
        int z[4];
        for (int k = 0; k < 4; k++) {
            h_motor_enabled = (uint8_t) (k & 1); running[0] = (k >> 1) & 1; in_isr = 1;
            z[k] = sr_drive_off();
            in_isr = 0;
        }
        printf("  zero learning: the flag 0 / timers stopped %d; flag 1 / stopped %d; flag 0 / RUNNING (the window's state) %d;"
               " flag 1 / running %d\n", z[0], z[1], z[2], z[3]);
        if (!(z[0] == 1 && z[1] == 0 && z[2] == 0 && z[3] == 0)) fail("zero learning: %s%s (%ld)", "learns with the bridge running", "", 0);
    }
    // S: the counts stop at 255
    {
        const scen_t st = {"stuck", 0, 1, 0, 1};
        reset(&st); h_start_safe_n = 0xFE02u; start_after = 0;
        h_adc_battery_current_target = 10;
        h_start_safe_n = 0xFF00u;               // 255 failed starts, 0 belt events
        sr_app_clause(); pm_check();
        int f = h_start_safe_n >> 8;
        reset(&st); h_start_safe_n = 0x00FFu; h_adc_battery_current_target = 0;
        run_isr(E_TICK); h_start_safe_main = 1; run_isr(E_TICK);
        int b = h_start_safe_n & 0xFF, hi = h_start_safe_n >> 8, stopped = !running[0];
        printf("  counts: failed starts at 255 + 1 -> %d; belt at 255 + 1 -> %d (failed starts %d; the event %s)\n", f, b, hi,
               stopped ? "taken: the bridge stopped" : "NOT TAKEN");
        if (f != 255 || b != 255 || hi != 0 || !stopped) fail("counts: %s%s (%ld)", "do not stop at 255", "", 0);
    }
#endif
    printf("start_race: %ld runs; the window in %ld, hangs %ld, a fired trip not honoured %ld; %ld interrupts landed in a"
           " masked section\n", runs, windows, hangs, unhon, masked);
    if (!SR_SS) {
        int ok = windows > 0 && hangs > 0;
        printf("start_race control (the base's code): %s\n", ok ? "the WINDOW and the HANG both SHOW, as they must"
                                                                  : "DID NOT SHOW the window or the hang");
        return ok ? 0 : 1;
    }
    if (bad) {
        fprintf(stderr, "first: %s\n", first);
        printf("start_race: FAIL (%d)\n", bad);
        return 1;
    }
    printf("start_race: ALL OK - no window, no false belt event, no hang, the retry and the belt end as ruled\n");
    return 0;
}
