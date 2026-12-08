// SPDX-License-Identifier: GPL-3.0-only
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
#include "battery_scale.h"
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
uint8_t ui8_adc_battery_current_max = BATTERY_CURRENT_MAX_STEPS;
volatile uint16_t ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
static uint8_t ui8_adc_battery_overcurrent = BATTERY_OVERCURRENT_MAX_STEPS;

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
    ui8_adc_battery_current_max = BATTERY_CURRENT_MAX_STEPS;
    ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
    ui8_adc_battery_overcurrent = BATTERY_OVERCURRENT_MAX_STEPS;
    g_conversions = 0;
}

// real amps since M10 (battery_scale.h, 2026-12-04): steps x 0.16 x 25 / 27
static double adc_amps(int adc) { return adc * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100 / 100.0 * BATTERY_SCALE_NUM / BATTERY_SCALE_DEN; }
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
    int over = cap_a_max > amps + 0.001 || ui8_adc_battery_current_max > BATTERY_CURRENT_MAX_STEPS;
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
volatile uint8_t phase_trip_hold = 0;    // phase-current trip (phase_trip.h): ISR1 flag, 1 = no re-enable
static uint8_t ui8_brake_state = 0, ui8_adc_battery_current_target = 0;
static uint16_t ui16_motor_speed_erps = 0, ui16_g_duty_cycle = 0;
static void motor_enable_pwm(void) { }
static void motor_disable_pwm(void) { }
#if DIAG_BUILD
// diag_round1: no drive while a diagnostics capture is written to flash. False = riding,
// so every case below runs the gate exactly as without diagnostics; diag_lock_check()
// shows the lock (prints only on a failure, so the output stays identical to HEAD).
static bool diag_save_running = false;
static bool diag_drive_locked(void) { return diag_save_running; }
#endif
static void enable_decision(void)
{
#include "gate_extract.inc"
}
#if DIAG_BUILD
static void diag_lock_check(void)
{
    ui8_motor_enabled = 0; ui8_brake_state = 0; ui8_adc_battery_current_target = 40;
    ui8_m_system_state = 0; fault_phase_current_peak = false; fault_idc_fast = false;
    ui16_motor_speed_erps = 0; ui16_g_duty_cycle = 0;
    diag_save_running = true;
    enable_decision();
    if (ui8_motor_enabled) printf("FAIL: drive enabled while a diagnostics save runs\n");
    diag_save_running = false;
    enable_decision();
    if (!ui8_motor_enabled) printf("FAIL: drive not enabled after the save\n");
    ui8_motor_enabled = 0;
}
#endif

// state after one 26 ms pass, PWM off at entry, rider pedalling (target 40), rotor slow (erps 30)
static void gate_case(const char *label, uint8_t state, bool peak, bool idc)
{
    ui8_motor_enabled = 0; ui8_brake_state = 0; ui8_adc_battery_current_target = 40;
    ui16_motor_speed_erps = 30; ui16_g_duty_cycle = 0;
    ui8_m_system_state = state; fault_phase_current_peak = peak; fault_idc_fast = idc;
    enable_decision();
    printf("  %-58s -> motor %s\n", label, ui8_motor_enabled ? "RE-ENABLED" : "stays off");
}

int main(void)
{
#if DIAG_BUILD
    diag_lock_check();
#endif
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
