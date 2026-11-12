// limit_sim — the M-10 watt-limit re-conversion against a sagging pack, and the motor enable gate
// (pre-flash reliability pass 2026-11-04, on motor 0d5d7ba; host only)
//
// Enable gate: the real enable / disable decision of ebike_control_motor() (extracted verbatim),
// one pass per case: latched disabling errors, an ISR1 hard trip not yet folded into the error
// state (review finding 5, fixed 2026-11-04), and the non-disabling errors that must not block.
//
// REAL firmware code under test (extracted verbatim from ebike_app.c at build time):
//   - get_battery_voltage(): the 25 ms voltage filter feeding ui16_battery_voltage_filtered_x1000
//   - the power-limit block of communications_process_packages() (periodic frame, 100 ms): from
//     "ui8_power_limit_configured" to the E07 threshold - the 1 V re-conversion test, battery cap,
//     phase max (configuration only) and ui8_adc_battery_overcurrent
//   - ui8_min() from common.c (linked whole)
//
// MODELED: the pack (open-circuit voltage + series resistance, both assumptions stated in the
// output), the rider's current demand, and the motor current following the cap with a 100 ms lag.
// Not modelled: the per-mode clamps, the 25.9 A DC soft derate and the E07 counter itself - the
// harness reports the cap and the E07 threshold the firmware would compare against.
//
// Questions: can the cap ever exceed the configured amps (or the 143 ADC hardware max) during sag;
// can the E07 threshold exceed 193 ADC (30.9 A); does the 1 V test chatter (conversions per
// minute, size of each cap step); does the phase max ever move after configuration.

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "main.h"
#include "common.h"
#include "ebike_app.h"   // the ERROR_* bitmasks the enable gate tests

// link stubs for common.c (its logging helpers are not used here)
volatile uint32_t ui32_ms_counter = 0;
unsigned SEGGER_RTT_WriteNoLock(unsigned i, const void *b, unsigned n) { (void)i; (void)b; return n; }

// firmware globals the extracted code reads / writes
uint16_t ui16_adc_voltage = 0;
uint16_t ui16_adc_battery_voltage_filtered = 0;
uint16_t ui16_battery_voltage_filtered_x1000 = 0;
static uint8_t ui8_target_battery_max_power_div25 = 20;
static uint8_t ui8_target_battery_max_power_div25_temp = 0;
static uint16_t ui16_battery_voltage_x1000_at_power_max = 0;
static uint8_t ui8_battery_current_max = 23;
uint8_t ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
volatile uint16_t ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
static uint8_t ui8_adc_battery_overcurrent = ADC_10_BIT_BATTERY_CURRENT_MAX + ADC_10_BIT_BATTERY_EXTRACURRENT;

#include "voltage_extract.inc"

static long g_conversions = 0;
static void periodic_frame(void)
{
    uint16_t ui16_temp;
    uint16_t at_before = ui16_battery_voltage_x1000_at_power_max;
    uint8_t temp_before = ui8_target_battery_max_power_div25_temp;
#include "limit_extract.inc"
    if (at_before != ui16_battery_voltage_x1000_at_power_max || temp_before != ui8_target_battery_max_power_div25_temp)
        g_conversions++;
}

static void reset_fw(void)
{
    ui16_adc_voltage = 0; ui16_adc_battery_voltage_filtered = 0; ui16_battery_voltage_filtered_x1000 = 0;
    ui8_target_battery_max_power_div25_temp = 0; ui16_battery_voltage_x1000_at_power_max = 0;
    ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
    ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
    ui8_adc_battery_overcurrent = ADC_10_BIT_BATTERY_CURRENT_MAX + ADC_10_BIT_BATTERY_EXTRACURRENT;
    g_conversions = 0;
}

static double adc_amps(int adc) { return adc * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100 / 100.0; }
static double g_rnd(void) { return (double)rand() / RAND_MAX * 2.0 - 1.0; }

#define R_PACK 0.15     // ohm, 13S pack + wiring: an assumption, not a measurement
#define NOISE_V 0.15    // +- volts of reading noise on top of the sag

// demand: 0 = rider asks for more than the cap all the time (the worst case for a feedback loop),
//         1 = two strokes per crank turn at 70 rpm: demand swings 0.3..1.2 x cap,
//         2 = bursts: 3 s at full demand, 3 s coasting
static void run(int watts, int amps, int demand, double v_full, double v_end, double minutes)
{
    srand(1104);
    reset_fw();
    ui8_target_battery_max_power_div25 = (uint8_t)(watts / 25);
    ui8_battery_current_max = (uint8_t)amps;
    double i_batt = 0, voc = v_full;
    // the get_battery_voltage() accumulator is a function-static: it seeds once and then tracks, so
    // each case starts by settling it at the case's rest voltage
    for (int k = 0; k < 400; k++) { ui16_adc_voltage = (uint16_t)(voc * 1000 / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000); get_battery_voltage(); }
    long steps = (long)(minutes * 60 * 40);   // 25 ms control loop
    double cap_a_max = 0, cap_a_min = 99, step_max = 0, cap_prev = -1; int ovc_max = 0;
    uint16_t phase_after_first = 0; int phase_moved = 0;
    for (long n = 0; n < steps; n++) {
        double t = n * 0.025;
        voc = v_full + (v_end - v_full) * (double)n / steps;
        double cap_a = adc_amps(ui8_adc_battery_current_max);
        double want;
        if (demand == 0) want = 99;
        else if (demand == 1) { double s = sin(2 * M_PI * (70.0 / 60.0) * t); want = cap_a * (0.3 + 0.9 * s * s); }
        else want = (fmod(t, 6.0) < 3.0) ? 99 : 0;
        double target = want < cap_a ? want : cap_a;
        i_batt += (target - i_batt) * (0.025 / 0.1);
        double v = voc - R_PACK * i_batt + NOISE_V * g_rnd();
        ui16_adc_voltage = (uint16_t)(v * 1000 / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000);
        get_battery_voltage();
        if (n % 4 == 3) {
            periodic_frame();
            double c = adc_amps(ui8_adc_battery_current_max);
            if (c > cap_a_max) cap_a_max = c;
            if (c < cap_a_min) cap_a_min = c;
            if (cap_prev >= 0 && fabs(c - cap_prev) > step_max) step_max = fabs(c - cap_prev);
            cap_prev = c;
            if (ui8_adc_battery_overcurrent > ovc_max) ovc_max = ui8_adc_battery_overcurrent;
            if (n == 3) phase_after_first = ui16_adc_motor_phase_current_max;
            else if (ui16_adc_motor_phase_current_max != phase_after_first) phase_moved = 1;
        }
    }
    const char *dn[] = { "full demand", "pedal strokes", "3 s bursts" };
    int over = cap_a_max > amps + 0.001 || ui8_adc_battery_current_max > ADC_10_BIT_BATTERY_CURRENT_MAX;
    printf("  %4d W %2d A, %-13s %4.1f->%4.1f V: cap %4.1f..%4.1f A%s, step <= %.2f A, %4.1f conv/min, E07 thr <= %3d ADC (%4.1f A), phase max %u%s\n",
           watts, amps, dn[demand], v_full, v_end, cap_a_min, cap_a_max, over ? " ABOVE CONFIG" : "", step_max,
           g_conversions / minutes, ovc_max, adc_amps(ovc_max),
           phase_after_first, phase_moved ? " MOVED" : " fixed");
}

// ---------------------------------------------------------------------------
// enable gate (pre-flash pass 2026-11-04): the real enable / disable decision of
// ebike_control_motor(), with the hard-trip flags ISR1 latches (motor.c) added to the gate
// ---------------------------------------------------------------------------
volatile uint8_t ui8_motor_enabled = 0;
uint8_t ui8_m_system_state = 0;
volatile bool fault_phase_current_peak = false, fault_idc_fast = false;
static uint8_t ui8_brake_state = 0, ui8_adc_battery_current_target = 0;
static uint16_t ui16_motor_speed_erps = 0, ui16_g_duty_cycle = 0;
static void motor_enable_pwm(void) { }
static void motor_disable_pwm(void) { }
static void enable_decision(void)
{
#include "gate_extract.inc"
}

// state after one 26 ms pass, PWM off at entry, rider pedalling (target 40), rotor slow (erps 30)
static void gate_case(const char *label, uint8_t state, bool peak, bool idc)
{
    ui8_motor_enabled = 0; ui8_brake_state = 0; ui8_adc_battery_current_target = 40;
    ui16_motor_speed_erps = 30; ui16_g_duty_cycle = 0;
    ui8_m_system_state = state; fault_phase_current_peak = peak; fault_idc_fast = idc;
    enable_decision();
    printf("  %-58s -> motor %s\n", label, ui8_motor_enabled ? "RE-ENABLED" : "stays off");
}

// ---------------------------------------------------------------------------
// bounded recovery of the soft E07 (2026-11-12): per 25 ms pass the real filtered E07 latch +
// trip-flag fold (e07_extract.inc), the real e07_soft_recovery(), the real enable gate — in
// ebike_control_motor()'s order. The rider's inputs are set per pass; the motor's current is
// what the case says (no plant: the question is the decision logic).
// ---------------------------------------------------------------------------
volatile uint8_t ui8_adc_battery_current_filtered = 0;
static uint8_t ui8_battery_overcurrent_delay = 2;
static uint8_t ui8_error_battery_overcurrent_counter = 0;
static uint8_t ui8_e07_soft_latched = 0, ui8_e07_soft_rest_ticks = 0, ui8_e07_soft_clears = 0;
static uint8_t ui8_cruise_armed = 0;
static uint8_t ui8_throttle_virtual = 0, ui8_throttle_adc_in = 0;
static uint8_t ui8_optional_ADC_function = THROTTLE_CONTROL;
static uint8_t ui8_pedal_cadence_RPM = 0;
static uint16_t ui16_adc_pedal_torque_delta = 0;
uint8_t ui8_test_mode_flag = NORMAL_RUNNING_MODE;
static uint8_t ui8_riding_mode = POWER_ASSIST_MODE;

#include "recovery_extract.inc"   // throttle_input_active(), e07_soft_recovery()

static void control_pass(void)
{
#include "e07_extract.inc"
    e07_soft_recovery();
    enable_decision();
}

typedef struct { int throttle, virt, cadence, torque, target, cruise, test, calib; double amps; } rider_t;
static const rider_t REST = { 0 };
static void apply_rider(const rider_t *r)
{
    ui8_throttle_adc_in = r->throttle ? 120 : 0; ui8_throttle_virtual = r->virt ? 100 : 0;
    ui8_pedal_cadence_RPM = r->cadence ? 40 : 0; ui16_adc_pedal_torque_delta = r->torque ? 30 : 0;
    ui8_adc_battery_current_target = r->target ? 80 : 0;
    ui8_cruise_armed = (uint8_t)r->cruise;
    ui8_test_mode_flag = r->test ? 1 : NORMAL_RUNNING_MODE;
    ui8_riding_mode = r->calib ? MOTOR_CALIBRATION_MODE : POWER_ASSIST_MODE;
    ui8_adc_battery_current_filtered = (uint8_t)(r->amps / 0.16 + 0.5);
}
// run passes with a rider; return the pass index (from 0) at which E07 cleared, or -1
static int passes(int n, const rider_t *r)
{
    for (int i = 0; i < n; i++) {
        apply_rider(r);
        control_pass();
        if (!(ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)) return i;
    }
    return -1;
}
// riding at 20 A with the motor on, then a soft E07: filtered 35 A on two passes (cap 23 A, threshold 30.9 A)
static void soft_e07(void)
{
    rider_t ride = REST; ride.throttle = 1; ride.target = 1; ride.amps = 35;
    ui8_adc_battery_overcurrent = ADC_10_BIT_BATTERY_CURRENT_MAX + ADC_10_BIT_BATTERY_EXTRACURRENT;
    ui16_motor_speed_erps = 100;
    for (int i = 0; i < 3; i++) { apply_rider(&ride); control_pass(); }
    ui16_motor_speed_erps = 0;
}
static void recovery_reset(void)
{
    ui8_m_system_state = 0; ui8_error_battery_overcurrent_counter = 0;
    ui8_e07_soft_latched = 0; ui8_e07_soft_rest_ticks = 0; ui8_e07_soft_clears = 0;   // a fresh power-on
    fault_phase_current_peak = false; fault_idc_fast = false; ui8_brake_state = 0;
    ui8_motor_enabled = 1; ui16_g_duty_cycle = 0; ui16_motor_speed_erps = 0;
    rider_t idle = REST; idle.target = 1; apply_rider(&idle);
}
static void report(const char *label, int cleared_at, const char *extra)
{
    if (cleared_at < 0) printf("  %-64s -> E07 stays latched%s\n", label, extra);
    else printf("  %-64s -> E07 cleared after %.3f s of rest%s\n", label, (cleared_at + 1) * 0.025, extra);
}

static void recovery_cases(void)
{
    printf("== soft E07 recovery (real latch + e07_soft_recovery() + enable gate, 25 ms passes; each case starts from power-on) ==\n");
    rider_t r;
    char extra[128];
    int at;
    // 1. full rest -> clears at exactly 3 s; the motor stays off while the rider still rests
    {
    recovery_reset(); soft_e07();
    int motor_on_during_latch = ui8_motor_enabled;
    at = passes(400, &REST);
    passes(80, &REST);
    int on_while_resting = ui8_motor_enabled;
    r = REST; r.throttle = 1; r.target = 1; apply_rider(&r); control_pass();
    snprintf(extra, sizeof extra, "; motor off while latched: %s, still off while resting after: %s, on at a new throttle input: %s",
             motor_on_during_latch ? "NO" : "yes", on_while_resting ? "NO" : "yes", ui8_motor_enabled ? "yes" : "NO");
    report("1. soft E07, everything at rest", at, extra); }
    // 2. throttle held through the latch -> no clear; released -> 3 s later
    {
    recovery_reset(); soft_e07();
    r = REST; r.throttle = 1; r.target = 1;
    int held = passes(400, &r);
    at = passes(400, &REST);
    snprintf(extra, sizeof extra, " (none while held 10 s: %s)", held < 0 ? "yes" : "NO");
    report("2. soft E07, throttle held 10 s then released", at, extra); }
    // 3. each blocking input alone, 20 s
    struct { const char *n; rider_t r; } blk[] = {
        { "3a. virtual throttle held", { .virt = 1 } },
        { "3b. cadence (pedals turning)", { .cadence = 1 } },
        { "3c. foot weight on a pedal (torque, no rotation)", { .torque = 1 } },
        { "3d. assist request without the above (walk button)", { .target = 1 } },
        { "3e. cruise armed", { .cruise = 1 } },
        { "3f. test mode", { .test = 1 } },
        { "3g. motor calibration mode", { .calib = 1 } },
        { "3h. current 0.64 A with PWM off (not ~0)", { .amps = 0.64 } },
    };
    for (unsigned i = 0; i < sizeof blk / sizeof blk[0]; i++) {
        { recovery_reset(); soft_e07(); report(blk[i].n, passes(800, &blk[i].r), ""); }
    }
    // 4. rest interrupted at 2.9 s by a pedal touch: the count restarts
    {
    recovery_reset(); soft_e07();
    int early = passes(116, &REST);
    r = REST; r.torque = 1; passes(1, &r);
    at = passes(400, &REST);
    snprintf(extra, sizeof extra, " (none in the first 2.9 s: %s)", early < 0 ? "yes" : "NO");
    report("4. rest 2.9 s, pedal touch, rest again", at, extra); }
    // 5. hard trips never clear
    { recovery_reset(); fault_idc_fast = true; ui8_motor_enabled = 0;
               report("5a. Idc fast trip (ISR), 60 s of rest", passes(2400, &REST), ""); }
    { recovery_reset(); fault_phase_current_peak = true; ui8_motor_enabled = 0;
               report("5b. phase-peak trip (ISR), 60 s of rest", passes(2400, &REST), ""); }
    { recovery_reset(); soft_e07(); passes(60, &REST); fault_idc_fast = true;
               report("5c. soft E07, an Idc fast trip 1.5 s into the rest", passes(2400, &REST), ""); }
    // 6. the bound: E07 #1-#3 clear, #4 latches; the rider restarts after each clear and the fault comes back
    {
    recovery_reset();
    int ok = 0;
    for (int k = 1; k <= 4; k++) {
        soft_e07();
        at = passes(400, &REST);
        printf("  6. E07 #%d of this power-on%-41s -> %s\n", k, "", at < 0 ? "stays latched (until power-off)" : "cleared after 3 s");
        if ((k <= 3) == (at >= 0)) ok++;
        r = REST; r.throttle = 1; r.target = 1; apply_rider(&r); control_pass();   // rider restarts
    }
    printf("  6. bound respected: %s\n", ok == 4 ? "yes" : "NO"); }
    printf("\n");
}

int main(void)
{
    recovery_cases();
    printf("== enable gate: one pass with PWM off, pedalling (target > 0, erps 30) ==\n");
    gate_case("no error", 0, false, false);
    gate_case("E04 motor blocked latched", ERROR_MOTOR_BLOCKED, false, false);
    gate_case("E05 throttle latched", ERROR_THROTTLE, false, false);
    gate_case("E07 overcurrent latched", ERROR_BATTERY_OVERCURRENT, false, false);
    gate_case("FATAL latched", ERROR_FATAL, false, false);
    gate_case("ISR1 phase-peak trip, error bit not folded yet", 0, true, false);
    gate_case("ISR1 Idc-fast trip, error bit not folded yet", 0, false, true);
    gate_case("E03 cadence only (auto-clearing, not a disabling error)", ERROR_CADENCE_SENSOR, false, false);
    gate_case("E02 torque / E08 speed (not disabling errors)", ERROR_TORQUE_SENSOR | ERROR_SPEED_SENSOR, false, false);
    printf("\n");

    printf("== limit_sim: M-10 watt limit re-converted on a > 1 V move of the filtered pack voltage ==\n");
    printf("(real get_battery_voltage() + periodic-frame limit block; pack modelled: Voc ramp, R %.2f ohm, +-%.2f V noise)\n",
           R_PACK, NOISE_V);
    int w[] = { 500, 750, 1000, 1250 };
    for (int d = 0; d < 3; d++)
        for (int i = 0; i < 4; i++) run(w[i], 23, d, 54.6, 44.0, 20);
    printf("\nconfigured amps below the power-derived current (the amps cap must bind all ride):\n");
    for (int d = 0; d < 3; d++) run(1000, 15, d, 54.6, 42.0, 20);
    printf("\nresting pack, voltage hovering (no discharge) - re-conversions should stop:\n");
    for (int d = 1; d < 3; d++) run(1000, 23, d, 50.0, 50.0, 10);
    return 0;
}
