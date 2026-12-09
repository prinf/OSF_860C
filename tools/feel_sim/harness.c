// SPDX-License-Identifier: GPL-3.0-only
// feel_sim — host-side checks for the 2026-10-04 rider-feel bug hunt.
//
// REAL firmware code under test (compiled, not re-typed — see Makefile):
//   systick.c whole  : SysTick_Handler() (cadence/wheel capture + timeouts, torque ADC
//                      filter), update_duty_cycle()
//   common.c whole   : filter(), map_ui16(), map_ui8()
//   ebike_app.c      : torque chain (new_torque_sample, torque_*_linearize,
//                      get_pedal_torque — Spider v3 path), assist modes (set_motor_ramp,
//                      apply_smooth_start, apply_power_assist, apply_hybrid_assist, ...),
//                      calc_wheel_speed(), calc_cadence() — extracted verbatim
//
// MODELED here: the rider (pedal force over crank angle, cadence), the PAS quadrature
// edges and wheel pulses, and where an experiment needs it a crude motor speed. The
// 26 ms period of the control loop is the firmware's own ("> 25" in main.c:394).
//
// Experiments (each prints a short table; traces go to out/*.csv):
//   E1  the duty cycle does not return to exactly 0 after a normal ramp-down
//   E2  duty ramp-down rates (maps the pll_sim deceleration cases to ramp settings)
//   E3  assist input on a hard press / on easing off while the cranks keep turning
//   E4  hybrid mode: smooth start re-arms on every coast; standstill kick then collapse
//   E5  cadence timeout versus wheel speed
//   E6  wheel-speed reading: after a stop, pulling away after a long stop, single glitches
//   E7  one PAS edge crossed twice: cadence spike while pedalling, phantom cadence at rest

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "main.h"
#include "motor.h"
#include "ebike_app.h"
#include "common.h"
#include "adc.h"
#include "systick.h"

// ---------------------------------------------------------------------------
// simulated sensors (stubs/cybsp.h routes the firmware's reads here)
// ---------------------------------------------------------------------------
static uint16_t sim_torque_adc10 = 236;   // torque sensor, 10-bit counts
static uint16_t sim_voltage_adc10 = 552;  // 48.0 V / 87 mV
static uint8_t  sim_brake = 0;
static uint16_t sim_idc_adc12 = 0;        // battery-current shunt, 12-bit counts (0.04 A) — slip_sim
static uint16_t sim_throttle_adc12 = 0;   // throttle pot, 12-bit counts — slip_sim
uint32_t sim_adc_result(int grp, int reg) {
    if (grp == vadc_0_group_0_HW && reg == VADC_TORQUE_RESULT_REG) return (uint32_t)sim_torque_adc10 << 2;
    if (grp == vadc_0_group_1_HW && reg == VADC_VDC_RESULT_REG)    return (uint32_t)sim_voltage_adc10 << 2;
    if (grp == vadc_0_group_0_HW && reg == VADC_I4_RESULT_REG)     return sim_idc_adc12;
    if (grp == vadc_0_group_1_HW && reg == VADC_POT_RESULT_REG)    return sim_throttle_adc12;
    return 0;
}
uint32_t sim_gpio_input(int port, int pin) { (void)port; (void)pin; return sim_brake ? 0 : 1; }
unsigned SEGGER_RTT_WriteNoLock(unsigned i, const void *b, unsigned n) { (void)i; (void)b; return n; }

// ---------------------------------------------------------------------------
// firmware globals owned by motor.c in the real build
// ---------------------------------------------------------------------------
volatile uint8_t ui8_adc_battery_current_filtered = 0;
uint32_t ui32_adc_battery_current_15b = 0;   // latest raw sample (motor.c); the overshoot cutback reads it
volatile int32_t i32_id_sum = 0, i32_iq_sum = 0;
volatile uint8_t ui8_id_iq_counter = 0;
volatile int32_t debug_id = 0, debug_iq = 0;
volatile uint32_t ui32_Iu_rms_2_filt = 0, ui32_Iv_rms_2_filt = 0, ui32_Iw_rms_2_filt = 0, ui32_Imotor_rms_2_filt = 0;
volatile bool fault_phase_current_peak = false, fault_idc_fast = false;
uint16_t hall_pattern_error_counter = 0;   // motor.c; read by the lead-trim envelope in systick.c (lead_trim.h, 2026-12-04)
uint8_t lead_trim_host_rail = 0;       // modes 3 / 4 of the lead trim: "a phase channel was at a rail" (systick.c)
volatile uint8_t ui8_motor_enabled;        // ebike_app.c; same reader. No initialiser: slip_harness.c, which
                                           // includes this file, defines it with one (the trim mode is 0 here anyway)
static double g_erps = 0;   // what the PLL getters report
uint32_t pll_get_velocity(void) { return (uint32_t)(g_erps * 67.0 + 0.5); }
uint32_t pll_get_rpm(void)      { return (uint32_t)(g_erps * 15.0 + 0.5); }
uint16_t pll_get_erps(void)     { return (uint16_t)(g_erps + 0.5); }

// ---------------------------------------------------------------------------
// firmware globals owned by ebike_app.c (same names and types as there)
// ---------------------------------------------------------------------------
volatile uint16_t ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;
uint16_t ui16_cadence_ticks_count_min_speed_adj = (CADENCE_SENSOR_CALC_COUNTER_MIN / 19);
static uint8_t ui8_pedal_cadence_RPM = 0;
uint8_t ui8_pedal_cadence_RPM_previous = 0;
uint16_t ui16_motor_speed_erps = 0;
static uint16_t ui16_wheel_perimeter = 2190;     // 27.5" wheel, mm
static uint16_t ui16_wheel_speed_x10 = 0;
uint8_t ui8_wheel_speed_simulate = 0;

// torque chain — Ivan's config snapshot (research/torque-calibration/static-weights-2026-08-23.md)
static uint16_t ui16_adc_pedal_torque_offset = 205;
static uint16_t ui16_adc_pedal_torque_offset_init = ADC_TORQUE_SENSOR_OFFSET_DEFAULT;
static uint16_t ui16_adc_pedal_torque_offset_set = 205;
static uint16_t ui16_adc_pedal_torque_offset_min = 205 - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
static uint16_t ui16_adc_pedal_torque_offset_max = 205;
static uint8_t ui8_adc_pedal_torque_offset_error = 0;
static uint8_t ui8_adc_pedal_torque_range_adj = 20;   // neutral expo
static uint16_t ui16_adc_pedal_torque_range = 265;    // 470 - 205
static uint16_t ui16_adc_pedal_torque = 0;
static uint16_t ui16_adc_pedal_torque_delta = 0;
static uint16_t ui16_adc_pedal_torque_delta_temp = 0;
static uint16_t ui16_adc_pedal_torque_delta_no_boost = 0;
static uint8_t ui8_torque_sensor_calibration_enabled = 0;
static uint16_t torque_report_linearize(uint16_t ui16_norm_old);
static uint16_t torque_assist_linearize(uint16_t ui16_norm_old);

// assist modes
uint8_t ui8_riding_mode_parameter = 0;
static uint8_t ui8_hybrid_torque_parameter = 0;
uint8_t ui8_pedal_torque_per_10_bit_ADC_step_x100 = 67;
uint8_t ui8_assist_without_pedal_rotation_threshold = 0;
static uint8_t ui8_assist_without_pedal_rotation_enabled = 0;
static uint8_t ui8_assist_with_error_enabled = 0;
static uint8_t ui8_eMTB_based_on_power = 1;
uint16_t ui16_battery_voltage_filtered_x1000 = 48000;
uint8_t ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
uint8_t ui8_adc_battery_current_target = 0;
uint8_t ui8_duty_cycle_target = 0;
uint8_t ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_up_inverse_step_default = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step_default = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
static uint8_t ui8_startup_boost_enabled = 0;
static uint8_t ui8_startup_boost_at_zero = 0;
static uint8_t ui8_startup_boost_flag = 0;
// M23 item 1: the factor table is computed on demand from its start value and step (0 / 0: no boost, as the zeroed
// table was here)
static uint16_t ui16_startup_boost_factor_0 = 0;
static uint8_t ui8_startup_boost_cadence_step = 0;
#include "boost_extract.inc"    // STARTUP_BOOST_FACTORS, startup_boost_factor()
static uint8_t ui8_smooth_start_enabled = 1;
static uint8_t ui8_smooth_start_flag = 0;
static uint8_t ui8_smooth_start_counter = 0;
static uint8_t ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
static uint8_t ui8_smooth_start_counter_set_temp = SMOOTH_START_RAMP_DEFAULT;
static uint8_t ui8_startup_assist_flag = 0;
static uint8_t ui8_startup_assist_adc_battery_current_target = 0;

#include "speed_extract.inc"    // calc_wheel_speed(), calc_cadence()
#include "torque_extract.inc"   // expo .. get_pedal_torque (Spider v3 path)
#include "modes_extract.inc"    // set_motor_ramp .. apply_hybrid_assist

// ---------------------------------------------------------------------------
// rider / drivetrain model
// ---------------------------------------------------------------------------
#define BOOT_IDLE_RAW   236     // boot offset 234-237 (fit-2026-08-23.md)
static double g_crank_rev = 0;  // crank position, revolutions
static double g_cadence = 0;    // rpm
static int    g_pas_edges = 0;  // PAS quadrature edges emitted so far
static double g_pas_uneven = 0; // 0 = evenly spaced edges; 0.2 = 60/40 spacing
static double g_wheel_rev = 0;  // wheel position, revolutions
static double g_speed_kmh = 0;  // true bike speed
static double g_pwm_ticks = 0;  // fractional PWM tick counter (19047.6 Hz)
static int    g_skip_wheel_pulse = 0; // drop the next wheel pulse (missed magnet)
static double g_stroke_phase = 0; // crank revolutions added to the stroke shape (0.25 = start at peak)

// true pedal force (kg) -> raw ADC, through the inverse of the firmware's own
// calibration map (torque_lin_delta / torque_lin_norm, norm = kg * 167 / 67)
static uint16_t kg_to_raw(double kg) {
    double norm = kg * 167.0 / 67.0;
    int n = TORQUE_LIN_POINTS;
    if (norm >= torque_lin_norm[n - 1]) return BOOT_IDLE_RAW + torque_lin_delta[n - 1] + 4;
    int i = 1;
    while (norm > torque_lin_norm[i]) i++;
    double d = torque_lin_delta[i - 1] + (norm - torque_lin_norm[i - 1])
             * (torque_lin_delta[i] - torque_lin_delta[i - 1]) / (double)(torque_lin_norm[i] - torque_lin_norm[i - 1]);
    return (uint16_t)(BOOT_IDLE_RAW + d + 0.5);
}

// seated pedalling: two strokes per crank revolution, force between f_min (dead
// spots) and f_peak (cranks level)
static double stroke_force(double f_peak, double f_min) {
    double s = sin(2.0 * M_PI * (g_crank_rev + g_stroke_phase));
    return f_min + (f_peak - f_min) * s * s;
}

// one millisecond of the world + the real 1 kHz interrupt + the main-loop poll
static void step_1ms(void) {
    g_pwm_ticks += 19.0476;
    ui32_pwm_ticks = (uint32_t)g_pwm_ticks;
    // PAS: 80 quadrature edges per crank revolution, forward codes 0,1,2,3
    g_crank_rev += g_cadence / 60000.0;
    for (;;) {
        int k = g_pas_edges + 1;
        double pos = (k / 4) / 20.0 + ((k % 4) / 80.0);
        if (k % 2) pos += g_pas_uneven / 80.0;      // uneven duty/phase of the two sensors
        if (g_crank_rev < pos) break;
        g_pas_edges = k;
        ui32_cadence_last_ticks[k % 4] = ui32_pwm_ticks;
    }
    // wheel: one pulse per revolution
    double before = floor(g_wheel_rev);
    g_wheel_rev += (g_speed_kmh / 3.6) / (ui16_wheel_perimeter / 1000.0) / 1000.0;
    if (floor(g_wheel_rev) > before) {
        if (g_skip_wheel_pulse) g_skip_wheel_pulse = 0;
        else ui32_wheel_last_pwm_ticks = ui32_pwm_ticks;
    }

    SysTick_Handler();
    if (ui8_pas_new_transition) new_torque_sample();   // main.c:377
}

static void loop_26ms_sense(void) {    // the sensing half of ebike_app_controller()
    ui16_motor_speed_erps = pll_get_erps();
    calc_wheel_speed();
    calc_cadence();
    get_pedal_torque();
}

static void world_reset(void) {
    g_crank_rev = 0; g_cadence = 0; g_pas_edges = 0; g_pas_uneven = 0;
    g_wheel_rev = 0; g_speed_kmh = 0; g_erps = 0; g_stroke_phase = 0;
    sim_torque_adc10 = BOOT_IDLE_RAW;
    // power-on: 3 s offset capture + let every filter settle (feet off the pedals)
    for (int ms = 0; ms < 4000; ms++) { step_1ms(); if (ms % 26 == 25) loop_26ms_sense(); }
}

// ---------------------------------------------------------------------------
// E1 / E2: duty controller
// ---------------------------------------------------------------------------
static void duty_ctrl_idle(void) {
    ui16_adc_voltage = 552; ui16_adc_voltage_cut_off = 471; ui8_brake_state = 0;
    ui8_adc_battery_current_filtered = 0; ui16_adc_motor_phase_current = 0;
    ui8_controller_adc_battery_current_target = 0;
    ui8_controller_duty_cycle_target = 0;
}

static void e1_duty_residual(void) {
    printf("== E1: does ui16_g_duty_cycle return to exactly 0 after the target drops to 0? ==\n");
    printf("(real update_duty_cycle(); no brake input, battery current reads 0; every start duty 31.0..254.0\n");
    printf(" in 1/16 steps; PWM is only switched off when duty == 0, ebike_app.c:687-691)\n");
    printf("  ramp-down inverse step    reaches 0     stuck residual (x/256 of one duty count)\n");
    int steps[] = { PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT, 70, 41, 24, 19, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN };
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
        int zero = 0, n = 0; unsigned lo = 65535, hi = 0;
        for (uint32_t start = 31 << 8; start <= (254u << 8); start += 16) {
            duty_ctrl_idle();
            ui16_g_duty_cycle = (uint16_t)start;
            ui8_controller_duty_cycle_ramp_down_inverse_step = steps[i];
            for (int ms = 0; ms < 6000; ms++) update_duty_cycle();
            n++;
            if (ui16_g_duty_cycle == 0) zero++;
            else { if (ui16_g_duty_cycle < lo) lo = ui16_g_duty_cycle; if (ui16_g_duty_cycle > hi) hi = ui16_g_duty_cycle; }
        }
        if (zero == n) printf("        %3d                %5.1f %%      -\n", steps[i], 100.0);
        else printf("        %3d                %5.1f %%      %u..%u\n", steps[i], 100.0 * zero / n, lo, hi);
    }
    // same, with an idle battery-current reading of 1 ADC10 step (sensor offset)
    duty_ctrl_idle();
    ui8_adc_battery_current_filtered = 1;
    ui16_g_duty_cycle = 200 << 8;
    ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
    for (int ms = 0; ms < 6000; ms++) update_duty_cycle();
    printf("  with the idle battery-current reading at 1 ADC10 step (0.16 A offset): final duty %u\n", ui16_g_duty_cycle);
    // and with the brake input (no brake sensor fitted on the bike, per the hub)
    duty_ctrl_idle();
    ui8_brake_state = 1; ui16_g_duty_cycle = 200 << 8;
    for (int ms = 0; ms < 6000; ms++) update_duty_cycle();
    printf("  with the brake input active: final duty %u\n\n", ui16_g_duty_cycle);
}

static void e2_ramp_rates(void) {
    printf("== E2: duty ramp-down rate per inverse step (real update_duty_cycle()) ==\n");
    int steps[] = { PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT, 40, 24, 17, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN };
    for (unsigned i = 0; i < 5; i++) {
        duty_ctrl_idle();
        ui16_g_duty_cycle = 250 << 8;
        ui8_controller_duty_cycle_ramp_down_inverse_step = steps[i];
        int ms = 0;
        while (ui16_g_duty_cycle >= 256 && ms < 5000) { update_duty_cycle(); ms++; }
        // no-load speed at full duty and 48 V ~ 283 erps (knowledge doc) => 283/254 erps per count
        printf("  inverse step %3d : duty 250 -> <1 in %4d ms = %5.0f duty/s ~ %5.0f erps/s\n",
               steps[i], ms, 250000.0 / ms, 250000.0 / ms * 283.0 / 254.0);
    }
    printf("\n");
}

// ---------------------------------------------------------------------------
// E3: assist input on press / release with the cranks turning
// ---------------------------------------------------------------------------
static void e3_torque_transients(const char *outdir) {
    char path[512];
    snprintf(path, sizeof(path), "%s/e3_torque.csv", outdir);
    FILE *f = fopen(path, "w");
    fprintf(f, "t_s,crank_rev,true_kg,raw_adc,assist_input_norm,assist_input_kg,reported_kg,phase\n");

    printf("== E3: assist input (ui16_adc_pedal_torque_delta) vs true pedal force, cadence 60 rpm ==\n");
    printf("(real SysTick torque filter + new_torque_sample() + get_pedal_torque(); kg = norm*67/167)\n");
    world_reset();
    g_cadence = 60; g_speed_kmh = 18;
    // phases: 0 ghost pedalling (1 kg), 1 hard press (peak 30 kg, dead spots 4 kg),
    //         2 ease off to ghost pedalling again
    struct { double dur, peak, min; const char *name; } ph[] = {
        { 3.0, 1.0, 0.5, "ghost-pedal" }, { 4.0, 30.0, 4.0, "press" }, { 3.0, 1.0, 0.5, "ease-off" } };
    double t = 0; int ms_total = 0;
    for (int p = 0; p < 3; p++) {
        double steady = -1;
        printf("  -- %s: true force peak %.0f kg / dead-spot %.1f kg (mean %.1f kg)\n",
               ph[p].name, ph[p].peak, ph[p].min, (ph[p].peak + ph[p].min) / 2);
        printf("     t(s)  crank(rev)  true kg   assist-input kg\n");
        for (int ms = 0; ms < (int)(ph[p].dur * 1000); ms++, ms_total++) {
            double kg = stroke_force(ph[p].peak, ph[p].min);
            sim_torque_adc10 = kg_to_raw(kg);
            step_1ms();
            t += 0.001;
            if (ms_total % 26 == 25) {
                loop_26ms_sense();
                double in_kg = ui16_adc_pedal_torque_delta * 67.0 / 167.0;
                fprintf(f, "%.3f,%.3f,%.2f,%u,%u,%.2f,%.2f,%s\n", t, g_crank_rev, kg, sim_torque_adc10,
                        ui16_adc_pedal_torque_delta, in_kg, ui16_adc_pedal_torque_delta_no_boost * 67.0 / 167.0, ph[p].name);
                // console: the first 1.6 s of each phase, every 4th loop (~104 ms)
                if (ms < 1650 && (ms_total / 26) % 4 == 0)
                    printf("    %5.2f   %6.2f     %5.1f      %5.1f\n", ms / 1000.0, g_crank_rev, kg, in_kg);
                steady = in_kg;
            }
        }
        printf("     settled value at the end of the phase: %.1f kg\n", steady);
    }
    fclose(f);
    printf("\n");
}

// ---------------------------------------------------------------------------
// E4: hybrid mode — smooth start
// ---------------------------------------------------------------------------
static void hybrid_loop(void) {
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
    ui8_adc_battery_current_target = 0;
    ui8_duty_cycle_target = 0;
    loop_26ms_sense();
    apply_hybrid_assist();
}

static void e4_smooth_start(const char *outdir, uint8_t smooth_pct, uint8_t without_rotation) {
    char path[512];
    snprintf(path, sizeof(path), "%s/e4_hybrid_smooth%u_wor%u.csv", outdir, smooth_pct, without_rotation);
    FILE *f = fopen(path, "w");
    fprintf(f, "t_s,cadence_rpm,erps,true_kg,assist_input_norm,target_A,scenario\n");

    // display config -> motor variables exactly as communications_process_packages() does
    ui8_smooth_start_enabled = 1;
    ui8_smooth_start_counter_set = map_ui8(smooth_pct, 0, 100, 255, SMOOTH_START_RAMP_MIN);
    ui8_smooth_start_counter_set_temp = ui8_smooth_start_counter_set;
    ui8_assist_without_pedal_rotation_enabled = without_rotation;
    ui8_assist_without_pedal_rotation_threshold = without_rotation ? 20 : 0;
    ui8_riding_mode_parameter = 100;       // power factor x50 (illustrative level)
    ui8_hybrid_torque_parameter = 60;      // torque factor (illustrative level)

    printf("== E4: hybrid mode, smooth start %u %% (counter %u = %.1f s), assist-without-rotation %s ==\n",
           smooth_pct, ui8_smooth_start_counter_set, ui8_smooth_start_counter_set * 0.026,
           without_rotation ? "ON" : "off");
    printf("(real apply_hybrid_assist() + apply_smooth_start(); level factors illustrative: power x2.0, torque 60)\n");

    // --- scenario A: standing start, rider leans 25 kg on the pedal for 1 s, then rolls ---
    world_reset();
    ui8_smooth_start_flag = 0;
    g_stroke_phase = 0.25;   // pedal forward (level) at the start: force at its peak
    double t = 0; int ms_total = 0;
    printf("  A) standing start: 25 kg on the pedal from t=0, cranks start to turn at t=0.6 s\n");
    printf("     t(s)   cadence  erps   target A\n");
    for (int ms = 0; ms < 7000; ms++, ms_total++) {
        double kg = (ms < 600) ? 25.0 : stroke_force(25.0, 4.0);
        g_cadence = (ms < 600) ? 0 : fmin(60.0, (ms - 600) * 0.03);      // 0 -> 60 rpm over 2 s
        g_speed_kmh = g_cadence * 0.25;
        double erps_true = g_cadence * 2.72;
        g_erps = (erps_true < 20) ? 0 : erps_true;                        // PLL reads 0 under ~20 erps
        sim_torque_adc10 = kg_to_raw(kg);
        step_1ms(); t += 0.001;
        if (ms_total % 26 == 25) {
            hybrid_loop();
            double amps = ui8_adc_battery_current_target * 0.16;
            fprintf(f, "%.3f,%u,%.0f,%.1f,%u,%.2f,A\n", t - 4.0 + 4.0, ui8_pedal_cadence_RPM, g_erps, kg, ui16_adc_pedal_torque_delta, amps);
            if ((ms_total / 26) % 12 == 0 || (ms > 500 && ms < 1000 && (ms_total / 26) % 3 == 0))
                printf("    %5.2f    %3u     %3.0f    %5.1f\n", ms / 1000.0, ui8_pedal_cadence_RPM, g_erps, amps);
        }
    }

    // --- scenario B: steady riding, coast 2 s, resume ---
    printf("  B) riding at 70 rpm / 22 km/h (peak 18 kg), coast for 2.0 s, resume the same effort\n");
    printf("     t(s)   cadence  erps   target A\n");
    double erps_true = 190;
    for (int ms = 0; ms < 11000; ms++, ms_total++) {
        int coasting = (ms >= 4000 && ms < 6000);
        g_cadence = coasting ? 0 : 70;
        g_speed_kmh = 22;
        double kg = coasting ? 0.5 : stroke_force(18.0, 3.0);
        // motor: follows the chainring while assisting; after pedalling stops the duty
        // ramps down at the default rate (E2: ~1 s from full duty), rotor with it
        if (coasting) { erps_true -= 280.0 / 1000.0; if (erps_true < 0) erps_true = 0; }
        else if (ui8_adc_battery_current_target > 0) { erps_true += 0.8; if (erps_true > 190) erps_true = 190; }
        g_erps = (erps_true < 20) ? 0 : erps_true;
        sim_torque_adc10 = kg_to_raw(kg);
        step_1ms(); t += 0.001;
        if (ms_total % 26 == 25) {
            hybrid_loop();
            double amps = ui8_adc_battery_current_target * 0.16;
            fprintf(f, "%.3f,%u,%.0f,%.1f,%u,%.2f,B\n", ms / 1000.0, ui8_pedal_cadence_RPM, g_erps, kg, ui16_adc_pedal_torque_delta, amps);
            if (ms > 3400 && (ms_total / 26) % 10 == 0)
                printf("    %5.2f    %3u     %3.0f    %5.1f%s\n", ms / 1000.0, ui8_pedal_cadence_RPM, g_erps, amps,
                       ui8_smooth_start_flag ? "   (smooth-start ramp active)" : "");
        }
    }
    fclose(f);
    printf("\n");
}

// ---------------------------------------------------------------------------
// E5: cadence timeout versus wheel speed
// ---------------------------------------------------------------------------
static int cadence_survives(double kmh, double rpm, double uneven) {
    world_reset();
    g_pas_uneven = uneven;
    g_speed_kmh = kmh; g_cadence = rpm;
    int zero_reads = 0, reads = 0;
    for (int ms = 0; ms < 12000; ms++) {
        step_1ms();
        if (ms % 26 == 25) {
            loop_26ms_sense();
            if (ms > 8000) { reads++; if (ui8_pedal_cadence_RPM == 0) zero_reads++; }
        }
    }
    return zero_reads == 0;
}

static void e5_cadence_timeout(void) {
    printf("== E5: slowest cadence that still reads as pedalling, per wheel speed ==\n");
    printf("(real SysTick cadence timeout + calc_cadence(); below this the cadence reads 0 = no assist)\n");
    printf("  km/h   timeout(ms)   min cadence, even PAS edges   min cadence, 60/40 edge spacing\n");
    double speeds[] = { 10, 20, 25, 30, 35, 38, 40, 45 };
    for (unsigned i = 0; i < 8; i++) {
        int even = 0, uneven = 0;
        for (int rpm = 2; rpm <= 110 && !even; rpm++)   if (cadence_survives(speeds[i], rpm, 0.0)) even = rpm;
        for (int rpm = 2; rpm <= 110 && !uneven; rpm++) if (cadence_survives(speeds[i], rpm, 0.2)) uneven = rpm;
        cadence_survives(speeds[i], 60, 0.0);
        printf("  %4.0f      %4u              %3d rpm                       %3d rpm\n",
               speeds[i], ui16_cadence_ticks_count_min_speed_adj, even, uneven);
    }
    printf("\n");
}

// ---------------------------------------------------------------------------
// E6: wheel-speed reading after the bike has stopped
// ---------------------------------------------------------------------------
static void e6_stop(double decel_ms2) {
    world_reset();
    g_speed_kmh = 25;
    for (int ms = 0; ms < 20000; ms++) { step_1ms(); if (ms % 26 == 25) loop_26ms_sense(); }
    int t_stop = -1, below_walk = -1, zero = -1; double at_stop = 0;
    for (int ms = 0; ms < 25000; ms++) {
        if (g_speed_kmh > 0) {
            g_speed_kmh -= decel_ms2 * 3.6 / 1000.0;
            if (g_speed_kmh <= 0) { g_speed_kmh = 0; t_stop = ms; }
        }
        step_1ms();
        if (ms % 26 == 25) {
            loop_26ms_sense();
            if (t_stop >= 0 && at_stop == 0 && ms >= t_stop) at_stop = ui16_wheel_speed_x10 / 10.0 + 1e-9;
            if (t_stop >= 0 && below_walk < 0 && ui16_wheel_speed_x10 < WALK_ASSIST_THRESHOLD_SPEED_X10) below_walk = ms;
            if (t_stop >= 0 && zero < 0 && ui16_wheel_speed_x10 == 0) zero = ms;
        }
    }
    printf("  braking %.1f m/s^2 (25 -> 0 in %.1f s): reads %4.1f km/h at standstill, under the 7.0 km/h\n"
           "      walk-assist gate %.1f s after stopping, reads 0 after %.1f s\n",
           decel_ms2, t_stop / 1000.0, at_stop, (below_walk - t_stop) / 1000.0, (zero - t_stop) / 1000.0);
}

// pull away after standing still for stand_s seconds: what the reading does
static void e6_restart(double stand_s) {
    world_reset();
    g_speed_kmh = 25;
    for (int ms = 0; ms < 15000; ms++) { step_1ms(); if (ms % 26 == 25) loop_26ms_sense(); }
    for (int ms = 0; ms < 6000; ms++) {   // brake to a stop at 1.5 m/s^2, then stand
        g_speed_kmh -= 1.5 * 3.6 / 1000.0; if (g_speed_kmh < 0) g_speed_kmh = 0;
        step_1ms(); if (ms % 26 == 25) loop_26ms_sense();
    }
    for (int ms = 0; ms < (int)(stand_s * 1000) - 1400; ms++) { step_1ms(); if (ms % 26 == 25) loop_26ms_sense(); }
    uint32_t odo0 = ui32_wheel_speed_sensor_ticks_total; double rev0 = floor(g_wheel_rev);
    printf("  stood %2.0f s, then 1.0 m/s^2 up to 18 km/h:  true/read km/h at +1..+7 s:", stand_s);
    for (int ms = 0; ms < 9000; ms++) {
        if (g_speed_kmh < 18) g_speed_kmh += 1.0 * 3.6 / 1000.0;
        step_1ms(); if (ms % 26 == 25) loop_26ms_sense();
        if (ms % 1000 == 999 && ms < 7000) printf("  %2.0f/%4.1f", g_speed_kmh, ui16_wheel_speed_x10 / 10.0);
    }
    printf("\n      wheel revolutions %d, counted by the odometer %u\n",
           (int)(floor(g_wheel_rev) - rev0), (unsigned)(ui32_wheel_speed_sensor_ticks_total - odo0));
}

// a single noise pulse / a single missed magnet pulse at a steady 25 km/h
static void e6_glitch(int spike_after_ms, int miss) {
    world_reset();
    g_speed_kmh = 25;
    double peak = 0, low = 99; int done = 0, t0 = -1;
    for (int ms = 0; ms < 30000; ms++) {
        uint32_t tick_before = ui32_wheel_last_pwm_ticks;
        if (miss && ms == 15000) { g_skip_wheel_pulse = 1; done = 1; t0 = ms; }
        step_1ms();
        if (!miss && ms > 15000 && !done && ui32_wheel_last_pwm_ticks != tick_before) { t0 = ms; done = 2; }
        if (done == 2 && ms == t0 + spike_after_ms) { ui32_wheel_last_pwm_ticks = ui32_pwm_ticks; done = 1; }
        if (ms % 26 == 25) {
            loop_26ms_sense();
            if (done == 1 && ms < t0 + 4000) {
                double v = ui16_wheel_speed_x10 / 10.0;
                if (v > peak) peak = v;
                if (v < low) low = v;
            }
        }
    }
    if (miss) printf("  one missed pulse at 25 km/h: reading dips to %.1f km/h\n", low);
    else      printf("  one noise pulse %3d ms after a real one at 25 km/h: reading peaks at %.1f km/h\n", spike_after_ms, peak);
}

static void e6_wheel_speed(void) {
    printf("== E6: wheel-speed reading (real SysTick wheel code + calc_wheel_speed()) ==\n");
    e6_stop(1.5);
    e6_stop(3.0);
    e6_stop(6.0);
    e6_restart(5);
    e6_restart(20);
    e6_restart(45);
    e6_glitch(70, 0);
    e6_glitch(150, 0);
    e6_glitch(0, 1);
    printf("\n");
}

// ---------------------------------------------------------------------------
// E7: one PAS edge crossed twice (forward, back, forward again)
// ---------------------------------------------------------------------------
static void e7_same_edge(void) {
    printf("== E7: the reference PAS edge re-fires after an ignored reverse code ==\n");
    printf("(real SysTick cadence code + calc_cadence(); the single reverse is dropped by the 3-code debounce)\n");
    // A) steady pedalling, the reference edge dithers once
    // the re-crossing must come before the next real edge (9.4 ms at 80 rpm): a later one would need the
    // next edge to be crossed back first (a second reverse code). The injection is skipped if the next edge
    // came first; at 7 ms the re-fire usually lands in the same SysTick ms as the next real edge
    double gaps_ms[] = { 2, 3, 5, 7 };
    for (unsigned g = 0; g < 4; g++) {
        world_reset();
        g_cadence = 80; g_speed_kmh = 22;
        int armed = 0, t_inject = -1, lo = 255, hi = 0, bad_loops = 0, edges_at_inject = 0, refired = 0;
        for (int ms = 0; ms < 6000; ms++) {
            int before = g_pas_edges;
            step_1ms();
            // after world_reset() the first forward edge (code 1) is the reference code
            if (ms > 3000 && !armed && g_pas_edges != before && (g_pas_edges % 4) == 1) { armed = 1; t_inject = ms; edges_at_inject = g_pas_edges; }
            if (armed && ms == t_inject + 1) ui32_cadence_last_ticks[4] = ui32_pwm_ticks;                     // reverse code
            if (armed && ms == t_inject + 1 + (int)gaps_ms[g] && g_pas_edges == edges_at_inject) {            // only before the next real edge
                ui32_cadence_last_ticks[1] = ui32_pwm_ticks; refired = 1;                                    // same edge, forward again
            }
            if (ms % 26 == 25) {
                loop_26ms_sense();
                if (armed && ms > t_inject && ms < t_inject + 400) {
                    if (ui8_pedal_cadence_RPM < lo) lo = ui8_pedal_cadence_RPM;
                    if (ui8_pedal_cadence_RPM > hi) hi = ui8_pedal_cadence_RPM;
                    if (ui8_pedal_cadence_RPM < 76 || ui8_pedal_cadence_RPM > 84) bad_loops++;
                }
            }
        }
        if (refired)
            printf("  A) true cadence 80 rpm, edge re-crossed %2.0f ms later: cadence reads %d..%d for %d control loop(s)\n",
                   gaps_ms[g], lo, hi, bad_loops);
        else
            printf("  A) true cadence 80 rpm, edge re-crossed %2.0f ms later: not injected (the next real edge came first)\n", gaps_ms[g]);
    }
    // B) cranks not turning, rocking across one edge
    double periods_ms[] = { 40, 80, 150, 200 };
    double speeds[] = { 0, 22 };
    for (unsigned s = 0; s < 2; s++) for (unsigned p = 0; p < 4; p++) {
        world_reset();
        g_cadence = 0; g_speed_kmh = speeds[s];
        int P = (int)periods_ms[p], nonzero = 0, loops = 0, last = 0;
        for (int ms = 0; ms < 12000; ms++) {
            step_1ms();
            if (ms > 8000) {
                int ph = ms % P;
                if (ph == 0)     ui32_cadence_last_ticks[1] = ui32_pwm_ticks;   // forward over the edge
                if (ph == P / 2) ui32_cadence_last_ticks[4] = ui32_pwm_ticks;   // and back
            }
            if (ms % 26 == 25) {
                loop_26ms_sense();
                if (ms > 9500) { loops++; if (ui8_pedal_cadence_RPM) { nonzero++; last = ui8_pedal_cadence_RPM; } }
            }
        }
        printf("  B) cranks stopped, rocking over one edge every %3d ms at %2.0f km/h: cadence non-zero in %3d %% of loops (reads %d rpm)\n",
               P, speeds[s], 100 * nonzero / loops, last);
    }
    // C) slow steady pedalling with EVERY edge dithered once (forward, back 1 ms later, forward again 2 ms
    //    after that): the re-fires and isolated reverses must not move the period nor let the stop timeout fire
    double cads[] = { 20, 40, 80 };
    for (unsigned c = 0; c < 3; c++) {
        world_reset();
        g_cadence = cads[c]; g_speed_kmh = 4;
        int last_edge_ms = -100, code = 0, loops = 0, off = 0, zero = 0, lo = 255, hi = 0;
        for (int ms = 0; ms < 12000; ms++) {
            int before = g_pas_edges;
            step_1ms();
            if (g_pas_edges != before) { last_edge_ms = ms; code = g_pas_edges % 4; }
            else if (ms == last_edge_ms + 1) ui32_cadence_last_ticks[4] = ui32_pwm_ticks;      // back over the edge
            else if (ms == last_edge_ms + 3) ui32_cadence_last_ticks[code] = ui32_pwm_ticks;   // forward over it again
            if (ms % 26 != 25) continue;
            loop_26ms_sense();
            if (ms > 4000) {
                loops++;
                int r = ui8_pedal_cadence_RPM;
                if (!r) zero++;
                if (fabs(r - cads[c]) > 0.1 * cads[c]) off++;
                if (r < lo) lo = r;
                if (r > hi) hi = r;
            }
        }
        printf("  C) true cadence %2.0f rpm, every edge dithered: reads %d..%d, off by >10%% in %d of %d loops, zero in %d\n",
               cads[c], lo, hi, off, loops, zero);
    }
    // D) cranks stopped, rocking across TWO edges (~9 deg): forward 1, forward 2, back, back
    for (unsigned p = 0; p < 4; p++) {
        world_reset();
        g_cadence = 0; g_speed_kmh = 0;
        int P = (int)periods_ms[p] * 2, nonzero = 0, loops = 0, last = 0;
        for (int ms = 0; ms < 12000; ms++) {
            step_1ms();
            if (ms > 8000) {
                int ph = ms % P;
                if (ph == 0)         ui32_cadence_last_ticks[1] = ui32_pwm_ticks;
                if (ph == P / 4)     ui32_cadence_last_ticks[2] = ui32_pwm_ticks;
                if (ph == P / 2)     ui32_cadence_last_ticks[4] = ui32_pwm_ticks;
                if (ph == 3 * P / 4) ui32_cadence_last_ticks[4] = ui32_pwm_ticks;
            }
            if (ms % 26 == 25) {
                loop_26ms_sense();
                if (ms > 9500) { loops++; if (ui8_pedal_cadence_RPM) { nonzero++; last = ui8_pedal_cadence_RPM; } }
            }
        }
        printf("  D) cranks stopped, rocking over TWO edges every %3d ms: cadence non-zero in %3d %% of loops (reads %d rpm)\n",
               P, 100 * nonzero / loops, last);
    }
    // E) pre-flash pass 2026-11-04: fast, uneven pedalling against a bouncy sensor - 60/40 edge spacing,
    //    +-15 % cadence ripple twice per crank turn (the strokes), and a random 25 % of edges dithered
    //    (back 1 ms after the edge, forward again 1 ms later, only while the next real edge is still ahead).
    //    Must never read 0 (= assist cut mid-stroke) and must stay near the true cadence.
    double fast[] = { 60, 90, 120, 140 };
    srand(20261104);
    for (unsigned c = 0; c < 4; c++) {
        world_reset();
        g_pas_uneven = 0.2; g_speed_kmh = 25;
        int last_edge_ms = -100, code = 0, dither = 0, loops = 0, zero = 0, off = 0, lo = 255, hi = 0, dithered = 0;
        for (int ms = 0; ms < 14000; ms++) {
            g_cadence = fast[c] * (1.0 + 0.15 * sin(4.0 * M_PI * g_crank_rev));
            int before = g_pas_edges;
            step_1ms();
            if (g_pas_edges != before) { last_edge_ms = ms; code = g_pas_edges % 4; dither = (rand() % 4) == 0; }
            else if (dither && ms == last_edge_ms + 1) { ui32_cadence_last_ticks[4] = ui32_pwm_ticks; }
            else if (dither && ms == last_edge_ms + 2) { ui32_cadence_last_ticks[code] = ui32_pwm_ticks; dithered++; dither = 0; }
            if (ms % 26 != 25) continue;
            loop_26ms_sense();
            if (ms > 6000) {
                loops++;
                int r = ui8_pedal_cadence_RPM;
                if (!r) zero++;
                if (r < 0.75 * fast[c] || r > 1.25 * fast[c]) off++;
                if (r < lo) lo = r;
                if (r > hi) hi = r;
            }
        }
        printf("  E) cadence %3.0f rpm +-15%%, 60/40 edges, %4d dithered edges: reads %3d..%3d, outside +-25%% in %d of %d loops, zero in %d\n",
               fast[c], dithered, lo, hi, off, loops, zero);
    }
    g_pas_uneven = 0;
    printf("\n");
}

#ifndef FEEL_SIM_NO_MAIN   // slip_harness.c includes this file for its world and extracts
int main(int argc, char **argv) {
    const char *outdir = (argc > 1) ? argv[1] : "out";
    e1_duty_residual();
    e2_ramp_rates();
    e3_torque_transients(outdir);
    e4_smooth_start(outdir, 35, 1);   // display defaults: smooth start on, 35 %
    e4_smooth_start(outdir, 100, 0);  // shortest ramp the menu allows
    e5_cadence_timeout();
    e6_wheel_speed();
    e7_same_edge();
    return 0;
}
#endif
