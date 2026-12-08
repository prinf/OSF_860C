// SPDX-License-Identifier: GPL-3.0-only
// Host-side simulation harness for the lead-angle / field-weakening loop.
// 2026-08-26 investigation: "lead angle STILL capped at ~10-15 deg".
//
// REAL firmware code under test (compiled, not re-typed):
//   - update_lead_angle(), update_duty_cycle(), systick_security_checks()
//     from systick.c (with all constants/tables/filters from main.h/common.h)
//   - the FW arm gate from ebike_app.c (extracted verbatim at build time,
//     see fw_gate.c / Makefile)
//
// MODELED here (the plant - sources in README.md):
//   - quasi-static PMSM in dq coordinates with the measured motor parameters
//     (R 51.4 mOhm, L 210 uH, Psi_PM 14.57 mWb, 4 pole pairs - VESC detection
//     2026-04-23, ebike-docs/docs/tsdz8_motor_knowledge.md). The firmware
//     applies a voltage vector that leads the rotor q-axis by the lead angle;
//     Id/Iq follow from the steady-state phasor solve. Electrical transients
//     (tau_e ~ 4 ms) are below the 5 ms control tick, so quasi-static is fair.
//   - erps is PRESCRIBED by the scenario: on a mid-drive the motor turns with
//     the crank (~2.72 erps per rpm of cadence: erps 245 = the code's "90 rpm"
//     comment), so cadence dictates motor speed; FW at held cadence buys
//     current draw, not speed.
//   - battery current = electrical power / Vdc, moving-average filtered like
//     motor.c's 64-PWM-cycle window (~3.4 ms); optional ADC ripple noise.
//   - the 25 ms controller tick only sets the battery-current target (the
//     scenario's value, standing in for the assist computation) and runs the
//     real FW gate.
//
// Everything below main() is scenario plumbing and CSV/console reporting.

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
#include "systick.h"

// ---------------------------------------------------------------------------
// Firmware globals owned by motor.c in the real build (defined here because
// motor.c is not compiled on the host)
// ---------------------------------------------------------------------------
volatile uint8_t ui8_adc_battery_current_filtered = 0;
uint8_t ui8_adc_battery_current_max = 143;     // ebike_app.c; read by the systick.c overshoot cutback (2026-11-12)
uint32_t ui32_adc_battery_current_15b = 0;      // motor.c raw sample; 0 = the cutback never acts in this sim
volatile int32_t i32_id_sum = 0;
volatile int32_t i32_iq_sum = 0;
volatile uint8_t ui8_id_iq_counter = 0;
volatile int32_t debug_id = 0, debug_iq = 0;
volatile uint32_t ui32_Iu_rms_2_filt = 0, ui32_Iv_rms_2_filt = 0,
                  ui32_Iw_rms_2_filt = 0, ui32_Imotor_rms_2_filt = 0;
volatile bool fault_phase_current_peak = false, fault_idc_fast = false;
uint16_t hall_pattern_error_counter = 0;        // motor.c; read by the lead-trim envelope (lead_trim.h, 2026-12-04)
uint8_t lead_trim_host_rail = 0;       // modes 3 / 4 of the lead trim: "a phase channel was at a rail" (systick.c)
volatile uint8_t ui8_motor_enabled = 1;         // ebike_app.c; the drive is on in every scenario of this sim
uint32_t ui32_hall_velocity_q8_8X1024 = 0;

// owned by ebike_app.c in the real build
volatile uint16_t ui16_adc_motor_phase_current_max = 187; // 30 A phase limit (default)
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;      // 254
uint16_t ui16_cadence_ticks_count_min_speed_adj = 0;      // only read by SysTick_Handler (not called)

// FW gate mirrors (fw_gate.c)
extern uint8_t ui8_field_weakening_feature_enabled;
extern uint16_t ui16_motor_speed_erps;
extern uint8_t ui8_adc_throttle_assist;
void fw_gate_run(void);

// ---------------------------------------------------------------------------
// Plant
// ---------------------------------------------------------------------------
#define R_PHASE   0.0514   // ohm     (measured)
#define L_PHASE   210e-6   // henry   (measured)
#define PSI_PM    0.01457  // weber   (measured)
#define A_PER_ADC 0.16     // battery-current ADC10 step
#define ERPS_PER_CADENCE 2.722  // 245 erps == "90 rpm" comment in main.h

static double g_erps_chain = 0; // chainring-equivalent electrical speed (rider cadence x gearing)
static double g_erps = 0;       // MOTOR electrical speed - a state: the sprag clutch
                                // lets the motor freewheel below chainring speed
                                // (engaged and speed-locked only while it can push)
static double g_vdc  = 48.0;    // pack voltage for the scenario
static int    g_noise_amp = 0; // ADC ripple, +/- counts uniform
static double g_Id, g_Iq, g_Ibatt_A; // last plant solution
static double g_eff;           // last plant efficiency (mech out / elec in)
// Commutation-reference calibration: the firmware's lead_total is an advance
// relative to the hall-derived commutation reference, whose own angle vs the
// rotor q-axis is not known on this bench. delta_eff = lead_total - DELTA0.
// DELTA0 = 0 uses the raw measured-parameter plant (currents run high vs
// Ivan's glass); DELTA0 = 12 deg reproduces his field observation that duty
// pins at 100% around erps 200-210 under load with ~5-15 A. Both are run;
// conclusions quoted in the report are those that hold under both.
static double g_delta0_deg = 0;
static int    g_nogate = 0;    // WHAT-IF: arm FW without the erps condition —
                               // evaluated ADDENDUM 2's removal option; since
                               // 2026-08-26 the real gate is feature-only, so
                               // this variant now matches the firmware gate
static double g_filt_acc = 0;  // battery-current filter accumulator (counts)
static uint32_t g_rng = 0x1234567;

static double rng_uniform(void) { // xorshift32 -> [-1, 1)
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5;
    return ((double)(int32_t)g_rng) / 2147483648.0;
}

// PLL getters: the real ones read the hall PLL; here they read the plant.
// Unit ratios from motor.c ("erps => rpm 15", "erps => velocity 67").
uint32_t pll_get_velocity(void) { return (uint32_t)(g_erps * 67.0 + 0.5); }
uint32_t pll_get_rpm(void)      { return (uint32_t)(g_erps * 15.0 + 0.5); }
uint16_t pll_get_erps(void)     { return (uint16_t)(g_erps + 0.5); }

// One 1 ms plant step: solve the steady-state dq currents for the present
// duty cycle and lead angle, derive battery current, feed the firmware's
// input variables (battery filter, Id/Iq sums, phase-current estimate).
static void plant_step(void) {
    double duty_frac = (double)(ui16_g_duty_cycle >> 8) / 254.0;
    double vmag  = duty_frac * g_vdc / sqrt(3.0);       // SVPWM linear region, phase peak
    double omega = 2.0 * M_PI * g_erps;                 // electrical rad/s
    double X = omega * L_PHASE;
    double E = omega * PSI_PM;                          // phase peak BEMF
    double delta = (double)ui16_lead_total_q8_8 * (2.0 * M_PI / 65536.0)
                   - g_delta0_deg * M_PI / 180.0;
    double vd = -vmag * sin(delta);
    double vq =  vmag * cos(delta);
    double D = R_PHASE * R_PHASE + X * X;
    double id = (R_PHASE * vd + X * (vq - E)) / D;
    double iq = (-X * vd + R_PHASE * (vq - E)) / D;
    // One-quadrant drive + sprag clutch: the machine is never driven as a
    // brake. When the applied voltage is too low for the present rotor speed
    // (solve says Iq < 0), the real rotor just decelerates through the
    // freewheel - no circulating current. Modeled as zero current + friction
    // spin-down in the speed integration below.
    if (iq < 0) { iq = 0; id = 0; }
    g_Id = id; g_Iq = iq;

    // motor speed state: torque accelerates the rotor; the chainring speed is
    // a ceiling (surplus torque pushes the bike, which the scenario absorbs)
    {
        #define J_ROTOR   1.0e-3   // kg m^2, rotor-referred (spin-up ~0.3 s)
        #define T_FRIC    0.03     // Nm static drag
        double omega_m = 2.0 * M_PI * g_erps / 4.0;          // mech rad/s (4 pole pairs)
        double t_em = 1.5 * 4.0 * PSI_PM * iq;               // Nm
        double t_net = t_em - (T_FRIC + 1e-5 * omega_m);
        g_erps += (t_net / J_ROTOR) * (4.0 / (2.0 * M_PI)) * 0.001; // 1 ms step
        if (g_erps > g_erps_chain) g_erps = g_erps_chain;    // engaged: bike absorbs surplus
        if (g_erps < 0) g_erps = 0;
    }

    double p_elec = 1.5 * (vd * id + vq * iq);          // W (peak-value dq convention)
    g_Ibatt_A = p_elec > 0 ? p_elec / g_vdc : 0;
    double p_mech = 1.5 * PSI_PM * iq * omega;          // T*w_mech = 1.5*Psi*Iq*w_e
    g_eff = p_elec > 1.0 ? p_mech / p_elec : 0;

    // battery-current moving average (64 PWM cycles ~ 3.4 ms box -> 1-pole IIR
    // at the 1 ms sim step), with optional ADC ripple before the filter
    double counts = g_Ibatt_A / A_PER_ADC + (double)g_noise_amp * rng_uniform();
    if (counts < 0) counts = 0;
    g_filt_acc += 0.45 * (counts - g_filt_acc);
    double f = g_filt_acc;
    ui8_adc_battery_current_filtered = (uint8_t)(f > 255.0 ? 255 : (f + 0.5));

    // phase-current estimate for update_duty_cycle()'s phase-limit check
    // (10-bit-equivalent counts, RMS-ish; only compared against 187 = 30 A)
    double iph_rms = hypot(id, iq) * 0.7071;
    ui16_adc_motor_phase_current = (uint16_t)(iph_rms / A_PER_ADC + 0.5);

    // Id/Iq for the lead-correction integrator, in 15-bit phase-ADC counts
    // (0.16 A per 10-bit step -> 5 mA per 15-bit count -> A * 200), presented
    // exactly as the FOC IRQ does: a 64-sample sum with the ready counter at 0
    i32_id_sum = (int32_t)(id * 200.0) << 6;
    i32_iq_sum = (int32_t)(iq * 200.0) << 6;
    ui8_id_iq_counter = 0;

    ui16_adc_voltage = (uint16_t)(g_vdc * 1000.0 / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000);
}

// ---------------------------------------------------------------------------
// Binding-condition classifier (reporting only - re-states the firmware's
// conditions; the behavior itself comes from the compiled firmware code)
// ---------------------------------------------------------------------------
#define SIM_FW_MAX_Q8_8  ((int32_t)((10 * 65536L) / 360))
#define FW_DUTY_TARGET_SIM 250
static const char *binding_label(int target_adc) {
    if (!ui8_field_weakening_enabled) {
        if (!ui8_field_weakening_feature_enabled) return "FEATURE_OFF";
        return "GATE_THROTTLE"; // only remaining arm condition since option C+E
    }
    if (target_adc == 0) return "TARGET_ZERO";
    // erps-taper allowance, same formula as update_lead_angle() (label only)
    int32_t vel = (int32_t)(g_erps * 67.0);
    int32_t allow = 0;
    if (vel >= (int32_t)FW_ERPS_TAPER_HIGH * 67) allow = SIM_FW_MAX_Q8_8;
    else if (vel > (int32_t)FW_ERPS_TAPER_LOW * 67)
        allow = ((vel - (int32_t)FW_ERPS_TAPER_LOW * 67) * SIM_FW_MAX_Q8_8)
                / (((int32_t)FW_ERPS_TAPER_HIGH - FW_ERPS_TAPER_LOW) * 67);
    uint8_t duty = (uint8_t)(ui16_g_duty_cycle >> 8);
    if (fw_lead_offset_q8_8 >= allow)
        return allow == 0 ? "ERPS_TAPER_0" : (allow < SIM_FW_MAX_Q8_8 ? "ERPS_TAPER" : "AT_MAX");
    if (ui8_adc_battery_current_filtered > target_adc) return "CURRENT_OVER";
    if (duty < FW_DUTY_TARGET_SIM) {
        return duty < 244 ? "DUTY_DOWN" : "DUTY_HOLD";
    }
    if ((int)ui8_adc_battery_current_filtered + FW_ENABLE_CURRENT_MARGIN_ADC > target_adc)
        return "CURRENT_MARGIN";
    return "RAMP_UP";
}

// ---------------------------------------------------------------------------
// Simulation driver
// ---------------------------------------------------------------------------
typedef struct {
    double t_s;
    double erps;
    int    target_adc;   // battery-current target in ADC10 counts (0.16 A)
    int    feature_on;
} sim_input_t;

typedef void (*input_fn)(double t_s, sim_input_t *in);

static uint32_t g_ms;              // sim clock
static int g_cur_target = 0;

static double q8_8_deg(int32_t v) { return (double)v * 360.0 / 65536.0; }
static double corr_deg(void) {     // sign-decode the exported correction
    int16_t c = (int16_t)ui16_lead_corr_q8_8;
    return (double)c * 360.0 / 65536.0;
}

// run n_ms milliseconds; if csv != NULL, log every 25 ms; accumulate binding
// histogram and steady-state averages over the trailing avg_window_ms
typedef struct {
    double duty_pct, ibatt_A, fw_deg, total_deg, base_deg, corr_deg, eff;
    char dominant_binding[24];
} steady_t;

static void run_span(input_fn fn, double n_s, FILE *csv, double avg_win_s,
                     steady_t *out, const char *tag) {
    sim_input_t in = {0};
    long n_ms = (long)(n_s * 1000.0);
    long avg_start = n_ms - (long)(avg_win_s * 1000.0);
    double acc_duty = 0, acc_i = 0, acc_fw = 0, acc_tot = 0, acc_base = 0, acc_corr = 0, acc_eff = 0;
    long acc_n = 0;
    struct { char name[24]; long n; } hist[12]; int hist_n = 0;

    for (long ms = 0; ms < n_ms; ms++, g_ms++) {
        fn((double)ms / 1000.0, &in);
        g_erps_chain = in.erps;
        ui8_field_weakening_feature_enabled = (uint8_t)in.feature_on;
        ui8_adc_throttle_assist = 0;

        if (g_ms % 25 == 0) { // the 25 ms ebike_app controller tick
            ui16_motor_speed_erps = (uint16_t)(g_erps + 0.5);
            fw_gate_run();
            if (g_nogate) {
                // WHAT-IF variant (sim only, never firmware): erps condition
                // dropped from the arm flag — duty band + current headroom in
                // update_lead_angle() become the only FW governors (plus the
                // low-speed reset at motor 200 RPM = erps ~13)
                ui8_field_weakening_enabled =
                    (ui8_field_weakening_feature_enabled && !ui8_adc_throttle_assist);
            }
            g_cur_target = in.target_adc;
            ui8_controller_adc_battery_current_target = (uint8_t)g_cur_target;
            ui8_controller_duty_cycle_target = g_cur_target > 0 ? ui8_pwm_duty_cycle_max : 0;
        }

        plant_step();
        // real firmware, real call order (SysTick_Handler tail)
        update_lead_angle();
        systick_security_checks();
        update_duty_cycle();

        const char *b = binding_label(g_cur_target);
        if (ms >= avg_start) {
            acc_duty += (double)(ui16_g_duty_cycle >> 8) * 100.0 / 254.0;
            acc_i    += g_Ibatt_A;
            acc_fw   += q8_8_deg(fw_lead_offset_q8_8);
            acc_tot  += q8_8_deg((int32_t)ui16_lead_total_q8_8);
            acc_base += q8_8_deg((int32_t)ui16_lead_base_total_q8_8);
            acc_corr += corr_deg();
            acc_eff  += g_eff;
            acc_n++;
            int k;
            for (k = 0; k < hist_n; k++) if (!strcmp(hist[k].name, b)) { hist[k].n++; break; }
            if (k == hist_n && hist_n < 12) { snprintf(hist[hist_n].name, 24, "%s", b); hist[hist_n].n = 1; hist_n++; }
        }
        if (csv && (g_ms % 25 == 0)) {
            fprintf(csv, "%s,%.3f,%.0f,%.0f,%.1f,%.2f,%d,%d,%.2f,%.2f,%.2f,%.2f,%d,%s\n",
                tag, (double)g_ms / 1000.0, in.erps, in.erps / ERPS_PER_CADENCE,
                (double)(ui16_g_duty_cycle >> 8) * 100.0 / 254.0,
                g_Ibatt_A, ui8_adc_battery_current_filtered, g_cur_target,
                q8_8_deg((int32_t)ui16_lead_base_total_q8_8), corr_deg(),
                q8_8_deg(fw_lead_offset_q8_8), q8_8_deg((int32_t)ui16_lead_total_q8_8),
                (int)((fw_lead_offset_q8_8 * 45) >> 9), b);
        }
    }
    if (out && acc_n) {
        out->duty_pct = acc_duty / acc_n;  out->ibatt_A = acc_i / acc_n;
        out->fw_deg = acc_fw / acc_n;      out->total_deg = acc_tot / acc_n;
        out->base_deg = acc_base / acc_n;  out->corr_deg = acc_corr / acc_n;
        out->eff = acc_eff / acc_n;
        long best = -1; int bi = 0;
        for (int k = 0; k < hist_n; k++) if (hist[k].n > best) { best = hist[k].n; bi = k; }
        snprintf(out->dominant_binding, 24, "%s(%ld%%)", hist[bi].name, best * 100 / acc_n);
    }
}

// spin-down between scenarios: lets the firmware's low-speed reset clear the
// static correction/FW state exactly the way stopping the bike does
static void in_spindown(double t, sim_input_t *in) {
    (void)t; in->erps = 5; in->target_adc = 0; in->feature_on = 1;
}
static void scenario_reset(void) {
    ui16_g_duty_cycle = 0;
    g_filt_acc = 0;
    g_erps = 5; // bike stopped: rotor parked below the low-speed threshold
    run_span(in_spindown, 4.0, NULL, 0.5, NULL, "reset");
}

// ---------------------------------------------------------------------------
// Scenarios
// ---------------------------------------------------------------------------
static double sc_erps, sc_vdc = 48.0; static int sc_target, sc_noise;

static void in_const(double t, sim_input_t *in) {
    (void)t; in->erps = sc_erps; in->target_adc = sc_target; in->feature_on = 1;
}
static void in_erps_ramp(double t, sim_input_t *in) { // 150 -> 400 over 100 s
    in->erps = 150.0 + t * 2.5; in->target_adc = sc_target; in->feature_on = 1;
}
static void in_press_release(double t, sim_input_t *in) { // load step down, then brake
    in->erps = sc_erps; in->feature_on = 1;
    if (t < 25)      in->target_adc = sc_target;      // hard press
    else if (t < 40) in->target_adc = sc_target / 3;  // press released
    else if (t < 45) in->target_adc = 0;              // brake / level 0
    else             in->target_adc = sc_target;      // press again
}
static void in_launch(double t, sim_input_t *in) { // standing start to cruising erps
    in->erps = t < 10 ? sc_erps * t / 10.0 : sc_erps;
    in->target_adc = sc_target; in->feature_on = 1;
}
static void in_taper_downstep(double t, sim_input_t *in) { // moving-cap check:
    // build FW high in the taper, then drop erps so the allowance shrinks below
    // the standing offset — must ramp down at 10 deg/s, not hard-clip
    in->erps = t < 20 ? 300 : 210;
    in->target_adc = sc_target; in->feature_on = 1;
}


// fopen with a hard error instead of a NULL-deref segfault when the output
// directory does not exist (run via `make run`, which mkdirs it) (2026-08-26 review fix)
static FILE *open_csv(const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "lead_sim: cannot open %s - create the output directory or use `make run`\n", path);
        exit(1);
    }
    return f;
}
static const char *CSV_HDR =
    "scenario,t_s,erps,cadence_rpm,duty_pct,ibatt_A,ibatt_adc,target_adc,"
    "base_deg,corr_deg,fw_deg,total_deg,mode15,binding\n";

int main(int argc, char **argv) {
    const char *outdir = argc > 1 ? argv[1] : "out";
    char path[256];

    // ---------------- regime grid: erps x target ----------------
    // 30 s per cell (last 5 s averaged) from a spun-down start.
    static const double erps_list[] = {150, 180, 200, 220, 240, 246, 255, 270, 285, 300, 320, 350, 400};
    static const int    tgt_list[]  = {20, 35, 55, 75, 95, 115, 143};
    static const double cal_list[]  = {0.0, 12.0}; // commutation-offset calibrations
    g_noise_amp = 1;
    for (unsigned c = 0; c < sizeof cal_list / sizeof *cal_list; c++) {
        g_delta0_deg = cal_list[c];
        snprintf(path, sizeof path, "%s/grid_cal%c.csv", outdir, 'A' + c);
        FILE *g = open_csv(path);
        fprintf(g, "erps,cadence_rpm,target_adc,target_A,duty_pct,ibatt_A,eff_pct,base_deg,corr_deg,fw_deg,total_deg,binding\n");
        printf("=== Regime grid, calibration %c: delta0 = %.0f deg (Vdc=48.0, noise=1 count) ===\n",
               'A' + c, cal_list[c]);
        printf("%6s %8s %9s | %7s %8s %5s | %6s %6s %6s %7s  %s\n",
               "erps", "cadence", "target_A", "duty%", "Ibatt_A", "eff%", "base", "corr", "fw", "mode10", "binding");
        for (unsigned e = 0; e < sizeof erps_list / sizeof *erps_list; e++) {
            for (unsigned t = 0; t < sizeof tgt_list / sizeof *tgt_list; t++) {
                scenario_reset();
                sc_erps = erps_list[e]; sc_target = tgt_list[t];
                steady_t s;
                run_span(in_const, 30.0, NULL, 5.0, &s, "grid");
                fprintf(g, "%.0f,%.0f,%d,%.1f,%.1f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%s\n",
                        erps_list[e], erps_list[e] / ERPS_PER_CADENCE, tgt_list[t],
                        tgt_list[t] * A_PER_ADC, s.duty_pct, s.ibatt_A, s.eff * 100,
                        s.base_deg, s.corr_deg, s.fw_deg, s.total_deg, s.dominant_binding);
                printf("%6.0f %8.0f %9.1f | %7.1f %8.2f %5.1f | %6.1f %+6.1f %6.1f %7.1f  %s\n",
                       erps_list[e], erps_list[e] / ERPS_PER_CADENCE, tgt_list[t] * A_PER_ADC,
                       s.duty_pct, s.ibatt_A, s.eff * 100, s.base_deg, s.corr_deg, s.fw_deg,
                       s.total_deg, s.dominant_binding);
            }
        }
        fclose(g);
        printf("\n");
    }
    // field-matching calibration for everything below
    g_delta0_deg = 12.0;

    // ---------------- WHAT-IF: erps arm condition removed (ADDENDUM 2) ------
    // Same grid over the low-erps band where the gate currently locks FW out.
    // Sim-only variant: arm = feature + no-throttle; duty band + current
    // headroom in update_lead_angle() do all the governing.
    static const double erps_ng[] = {150, 180, 200, 210, 220, 240, 255};
    snprintf(path, sizeof path, "%s/grid_nogate.csv", outdir);
    FILE *g2 = open_csv(path);
    fprintf(g2, "erps,cadence_rpm,target_adc,target_A,duty_pct,ibatt_A,eff_pct,base_deg,corr_deg,fw_deg,total_deg,binding\n");
    printf("\n=== WHAT-IF grid: erps arm condition removed (sim only) ===\n");
    printf("%6s %8s %9s | %7s %8s %5s | %6s %6s %6s %7s  %s\n",
           "erps", "cadence", "target_A", "duty%", "Ibatt_A", "eff%", "base", "corr", "fw", "mode10", "binding");
    g_nogate = 1;
    for (unsigned e = 0; e < sizeof erps_ng / sizeof *erps_ng; e++) {
        for (unsigned t = 0; t < sizeof tgt_list / sizeof *tgt_list; t++) {
            scenario_reset();
            sc_erps = erps_ng[e]; sc_target = tgt_list[t];
            steady_t s;
            run_span(in_const, 30.0, NULL, 5.0, &s, "grid_ng");
            fprintf(g2, "%.0f,%.0f,%d,%.1f,%.1f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%s\n",
                    erps_ng[e], erps_ng[e] / ERPS_PER_CADENCE, tgt_list[t],
                    tgt_list[t] * A_PER_ADC, s.duty_pct, s.ibatt_A, s.eff * 100,
                    s.base_deg, s.corr_deg, s.fw_deg, s.total_deg, s.dominant_binding);
            printf("%6.0f %8.0f %9.1f | %7.1f %8.2f %5.1f | %6.1f %+6.1f %6.1f %7.1f  %s\n",
                   erps_ng[e], erps_ng[e] / ERPS_PER_CADENCE, tgt_list[t] * A_PER_ADC,
                   s.duty_pct, s.ibatt_A, s.eff * 100, s.base_deg, s.corr_deg, s.fw_deg,
                   s.total_deg, s.dominant_binding);
        }
    }
    g_nogate = 0;
    fclose(g2);

    // ---------------- narrative time-domain scenarios ----------------
    snprintf(path, sizeof path, "%s/traces.csv", outdir);
    FILE *csv = open_csv(path);
    fprintf(csv, "%s", CSV_HDR);

    struct { const char *tag; input_fn fn; double dur; double erps; int tgt; int noise; } scen[] = {
        // Ivan's "won't climb" regime: erps ~200 (cadence ~73), solid press
        {"grind_erps200",  in_const,        30, 200, 55, 1},
        // his 2026-08-23 observation: stuck at erps 250-260
        {"spin_erps255",   in_const,        30, 255, 55, 1},
        // higher target, same speed (old Stage-A-scale press / retuned level)
        {"spin_erps255_hi",in_const,        30, 255, 115, 1},
        // fast spin, voltage-starved region: the "climbs to ~25 deg" regime
        {"fast_erps320",   in_const,        40, 320, 95, 1},
        // slow erps sweep across the 245 gate: the cliff itself
        {"erps_ramp",      in_erps_ramp,   100,   0, 75, 1},
        // settle dynamics + real disables at speed
        {"press_release",  in_press_release,55, 300, 115, 1},
        // noise robustness in the hold band
        {"noisy_hold",     in_const,        30, 255, 55, 3},
        // ADDENDUM 2 what-if: launch transient with the erps gate removed —
        // does FW arm spuriously while duty ramps and the current filter lags?
        {"launch_nogate",  in_launch,       30, 210, 75, 1},
        // and the grind regime with the gate removed
        {"grind200_nogate",in_const,        40, 200, 55, 1},
        // option-C moving cap: erps 300 -> 210 with FW standing above the new
        // allowance (3.0 deg at erps 210) — expect a 10 deg/s ramp-down to it
        {"taper_downstep", in_taper_downstep,40,   0, 143, 1},
    };
    printf("\n=== Time-domain scenarios (traces.csv) ===\n");
    printf("%-15s | %7s %8s | %6s %6s %6s %7s  %s\n",
           "scenario", "duty%", "Ibatt_A", "base", "corr", "fw", "mode10", "binding");
    for (unsigned i = 0; i < sizeof scen / sizeof *scen; i++) {
        scenario_reset();
        g_nogate = (strstr(scen[i].tag, "nogate") != NULL);
        sc_erps = scen[i].erps; sc_target = scen[i].tgt; g_noise_amp = scen[i].noise;
        steady_t s;
        run_span(scen[i].fn, scen[i].dur, csv, 5.0, &s, scen[i].tag);
        printf("%-15s | %7.1f %8.2f | %6.1f %+6.1f %6.1f %7.1f  %s\n",
               scen[i].tag, s.duty_pct, s.ibatt_A, s.base_deg, s.corr_deg,
               s.fw_deg, s.total_deg, s.dominant_binding);
    }
    g_nogate = 0;
    fclose(csv);

    // ---------------- Stage A target-scale comparison ----------------
    // Same physical press (15 kg at the pedal), same cadence, three assist
    // scalings. Target derived with the firmware's power-assist formula
    // (ebike_app.c apply_power_assist, re-derived here for input generation):
    //   power_x100 = (cadence * mult_x50 * delta * 67) >> 8
    //   target_adc = power_x100 * 1000 / (Vdc_mV) / 16
    // pre-Stage-A delta for a mid-band press is ~2.2x the linearized one
    // (3939d68 commit message, host-verified drive table).
    printf("\n=== Stage A target comparison (15 kg press, cadence 95 -> erps 259) ===\n");
    double cad = 95, kg = 15, mult_x50 = 19;
    double delta_new = kg * 167.0 / 67.0; if (delta_new > 80) delta_new = 80;
    double delta_old = delta_new * 2.2;
    struct { const char *tag; double delta; double mult; } sa[] = {
        {"old_scale (pre-3939d68)", delta_old, mult_x50},
        {"new_scale (3939d68, level unchanged)", delta_new, mult_x50},
        {"new_scale + 2.25x level retune", delta_new, mult_x50 * 2.25},
    };
    printf("%-38s | %9s | %7s %8s | %6s %7s  %s\n",
           "case", "target_A", "duty%", "Ibatt_A", "fw", "mode10", "binding");
    for (unsigned i = 0; i < sizeof sa / sizeof *sa; i++) {
        double power_x100 = (cad * sa[i].mult * sa[i].delta * 67.0) / 256.0;
        int tgt = (int)(power_x100 / 48.0 / 16.0); // power_x100/(48 V * 100)/0.16 A-per-count
        if (tgt > 143) tgt = 143;
        scenario_reset();
        sc_erps = cad * ERPS_PER_CADENCE; sc_target = tgt; g_noise_amp = 1;
        steady_t s;
        run_span(in_const, 30.0, NULL, 5.0, &s, "stageA");
        printf("%-38s | %9.1f | %7.1f %8.2f | %6.1f %7.1f  %s\n",
               sa[i].tag, tgt * A_PER_ADC, s.duty_pct, s.ibatt_A, s.fw_deg,
               s.total_deg, s.dominant_binding);
    }

    printf("\nCSV written to %s/grid_calA.csv, grid_calB.csv, grid_nogate.csv, traces.csv\n", outdir);
    return 0;
}
