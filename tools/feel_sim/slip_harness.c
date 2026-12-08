// SPDX-License-Identifier: GPL-3.0-only
// slip_sim — rear wheel slips on ice under drive, then regrips (Ivan's 2026-11-12 snow ride:
// "saw overcurrent a few times", throttle + pedalling, power-cycled each time), and the
// ordinary rides a fast battery-current cutback must leave alone.
//
// REAL firmware code under test (compiled / extracted verbatim, see Makefile):
//   systick.c whole   : SysTick_Handler() -> systick_security_checks() (the recoverable
//                       Idc-slow layer) -> update_duty_cycle() (the 1 kHz duty controller)
//   ebike_app.c       : set_motor_ramp() + apply_power_assist() (via harness.c),
//                       apply_throttle(), apply_speed_limit(), the filtered E07 latch with the
//                       trip-flag fold, the safety reset / clamp block that hands the targets
//                       to the controller; calc_wheel_speed() / calc_cadence() / the torque
//                       chain (via harness.c)
//   motor.c (CCU80_1) : the 64-sample battery-current moving average, the filtered ADC10
//                       value and the Idc fast trip (one raw sample > IDC_FAST_TRIP)
// The order inside one 25 ms pass (assist mode, throttle, speed limit, E07, hand-over) is
// ebike_control_motor()'s; nothing else that function does is involved here.
//
// MODELED (not firmware):
//   - the motor as a q-axis machine at the PWM rate: L di/dt = Vq - R i - w_e Psi,
//     Vq = duty/256 * (1600/1680)/sqrt(3) * Vbat (the LUT's line-line peak 1600 of the
//     1680 PWM counts), R = 51.4 mOhm, L = 210 uH, Psi = 14.57 mWb, 4 pole pairs
//     (ebike-docs docs/tsdz8_motor_knowledge.md). No lead angle, no d-axis: the lead
//     angle trims the reactance drop, it does not change the BEMF mismatch that matters here.
//   - battery current by power balance, Ibat = 1.5 Vq iq / Vbat; the DC shunt reads that
//     (no PWM ripple, +-0.3 A uniform noise per sample, SLIP_NOISE_A=x overrides) — the firmware itself treats one raw sample as
//     battery current (the 38.9 A fast trip), which only works on a filtered signal.
//   - pack: Voc 52 V, 0.15 ohm.
//   - drivetrain: reduction 38, gear = cog/chainring, 27.5" wheel (2190 mm), bike + rider
//     110 kg, rolling 0.015, CdA 0.6, grade. The motor drives the chainring through its
//     one-way clutch: the rotor follows the drivetrain while it pushes and runs free
//     (rotor inertia only) when it would be slower. Gripping: drivetrain speed = bike speed.
//     Slipping: rotor + reflected rear wheel, driven by the motor torque, braked by the
//     sliding friction (which also pushes the bike). Regrip: the drivetrain is dragged back
//     to bike speed along a straight line over the regrip time (imposed, not computed).
//   - the slip starts the first time the transmitted motor torque exceeds the grip
//     (expressed as a phase current), after the ride has settled; sliding friction is
//     0.6 x the grip.
//   - the rider: throttle ramped to full (and released / re-applied), and/or seated
//     pedalling (power assist, x50 parameter 150) with 35/8 kg strokes at the cadence the
//     bike speed and gear give; the legs push the bike through the same gear. Cadence and
//     pedal force do not follow the wheel while it slips (the crank freewheel).
//   - a gear shift slews the ratio linearly over 80 ms under full load.
//
// Output per slip case: which E07 path fires (filtered latch / Idc fast trip) or none, the
// peak filtered and raw battery current after the slip starts, ms the recoverable 25.9 A
// layer held, ms the overshoot cutback acted, drive recovery. Ride cases:
// the same counters over the whole ride. out/slip_*.csv: traces.

#define FEEL_SIM_NO_MAIN
#include "harness.c"
#include "battery_scale.h"       // the extracted control code clamps to its ceiling (M10)
#include <unistd.h>
#include <sys/wait.h>

// ---------------------------------------------------------------------------
// firmware globals the extracted app pieces need (ebike_app.c / motor.c owners)
// ---------------------------------------------------------------------------
uint8_t ui8_adc_battery_overcurrent = (uint8_t)(ADC_10_BIT_BATTERY_CURRENT_MAX + ADC_10_BIT_BATTERY_EXTRACURRENT);
static uint8_t ui8_battery_overcurrent_delay = 2;
static uint8_t ui8_error_battery_overcurrent_counter = 0;
uint8_t ui8_m_system_state = 0;
volatile uint8_t ui8_motor_enabled = 1;
static uint8_t ui8_assist_level_flag = 1;
uint16_t ui16_adc_throttle;
static uint8_t ui8_throttle_adc_in = 0;
static uint8_t ui8_throttle_feature_enabled = 1;
static uint8_t ui8_throttle_virtual = 0;
static uint8_t ui8_optional_ADC_function = THROTTLE_CONTROL;
static uint8_t ui8_adc_throttle_assist = 0;
static uint8_t ui8_throttle_legal = 0;
static uint8_t ui8_throttle_assist_latched = 0;
static uint8_t ui8_throttle_min = 40, ui8_throttle_max = 200;
static uint8_t ui8_wheel_speed_max = 25;
static uint8_t ui8_speed_limit_high_exceeded = 0;
int battery_current_moving_avg_index = 0;
int battery_current_moving_avg_sum = 0;
int battery_current_moving_avg_buffer[64] = {0};
// zero level of the battery-current channel (battery_zero.h, 2026-12-04): 0 here = the reading as it was
volatile uint16_t ui16_adc_battery_current_zero_15b = 0;
extern uint32_t debug_duty_limit_active_cnt;              // systick.c: ms the recoverable layer held the duty
extern uint32_t debug_overshoot_cut_cnt;                  // systick.c: ms the overshoot cutback acted
static int g_pwm_on = 1;
void motor_disable_pwm(void) { g_pwm_on = 0; }

#include "throttle_extract.inc"     // apply_throttle()
#include "speedlimit_extract.inc"   // apply_speed_limit()
#include "idc_extract.inc"          // update_moving_average(), isr0_battery_current()

// one 25 ms pass of ebike_control_motor(), the pieces that matter here, in its order
static int g_pedal_assist = 0;
static void control_pass(void) {
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
    ui8_adc_battery_current_target = 0;
    ui8_duty_cycle_target = 0;
    if (g_pedal_assist) apply_power_assist();
    ui8_throttle_assist_latched = 0;
    apply_throttle();
    apply_speed_limit();
#include "e07_extract.inc"
#include "ctrl_extract.inc"
}

// ---------------------------------------------------------------------------
// plant
// ---------------------------------------------------------------------------
#define DT        (1.0 / 19047.62)
#define PP        4.0
#define PSI       0.01457
#define RPH       0.0514
#define LPH       210e-6
#define K_MOD     ((1600.0 / 1680.0) / sqrt(3.0))
#define KT        (1.5 * PP * PSI)        // Nm per A (peak phase current)
#define VOC       52.0
#define RBAT      0.15
#define REDUCTION 38.0
#define J_ROT     1.5e-4                  // rotor + first gear stage, kg m2 (estimate)
#define J_WHEEL   0.20                    // 27.5" rear wheel with a winter tyre, kg m2 (estimate)
#define WHEEL_M   (ui16_wheel_perimeter / 1000.0)   // harness.c: 27.5" wheel
#define ADC_A(x)  ((x) * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100 / 100.0)   // ADC10 steps -> A
#define R_WHEEL   (WHEEL_M / (2.0 * M_PI))
#define MASS      110.0
#define CRANK_M   0.170

typedef struct {
    int throttle, pedal;        // rider inputs
    double kmh0, gear;          // initial bike speed, cog/chainring
    double cap_a;               // battery cap (A): 23 = config, lower = a watt limit
    double grip_a;              // grip as phase current; 0 = never slips
    int slip_ms, regrip_ms;
    int t_on;                   // ms the rider starts (throttle ramp / pedalling)
    int thr_ramp_ms;            // throttle 0 -> full
    int t_thr_off, t_thr_on2;   // throttle released / re-applied (0 = never)
    int t_pedal_off;            // pedalling stops (0 = never)
    int t_cap; double cap1_a;   // cap changes under load (street-mode toggle, M-10 step)
    int t_gear; double gear1;   // gear shift under load (80 ms ratio slew)
    int t_grade; double grade0, grade1;
    int t_fault; double fault_a; // a standing extra current through the shunt the controller cannot reduce (A)
    int end_ms;
    double stroke_kg;
} ride_t;

typedef struct {
    int slipped, e07_ms, fast;
    double peak_filt_a, peak_raw_a, peak_iq, duty_pre, duty_at_regrip, pre_ibat, kmh_end;
    int slow_layer_ms, cut_ms, recover_ms;
    double pre_cap_a;           // filtered battery current just before a cap change
} result_t;

// plant state: rotor and drivetrain speed (motor mech rad/s), phase current, battery current, pack voltage, bike speed
static double g_wr, g_wd, g_iq, g_ibat, g_vbat, g_v;
static double g_gear, g_grade, g_jw_ref, g_t_fric, g_regrip_from, g_regrip_t, g_regrip_len, g_rider_force;
static int    g_phase;                                // 0 grip, 1 slip, 2 regrip
static unsigned g_noise = 12345;
static double g_noise_a = 0.3;                        // shunt noise, +- A (uniform); SLIP_NOISE_A overrides
static double noise(void) { g_noise = g_noise * 1103515245u + 12345u; return ((g_noise >> 16) & 0x7FFF) / 32767.0 - 0.5; }
static double g_raw_peak_a; static int g_track;
static double g_fault_a;                              // injected standing overcurrent, A (ride_t.fault_a)

static double v_to_wm(double v, double gear) { return v / R_WHEEL * REDUCTION * gear; }
static double wm_to_v(double w, double gear) { return w / (REDUCTION * gear) * R_WHEEL; }

static void isr_step(void) {
    double d = g_pwm_on ? ((ui16_g_duty_cycle + 0x80) >> 8) / 256.0 : 0.0;
    g_vbat = VOC - RBAT * g_ibat;
    double vq = d * K_MOD * g_vbat;
    if (g_pwm_on) g_iq += (vq - RPH * g_iq - PP * g_wr * PSI) / LPH * DT;
    else g_iq = 0;   // bridge off: the phase current decays in well under a ms
    g_ibat = 1.5 * vq * g_iq / g_vbat;

    double n = REDUCTION * g_gear;                    // motor rad per wheel rad
    double tm = KT * g_iq;
    double f_res = MASS * 9.81 * (0.015 + g_grade) + 0.5 * 1.2 * 0.6 * g_v * g_v;
    if (g_v <= 0 && f_res > 0 && g_rider_force < f_res) f_res = g_rider_force;   // standing still
    double w_free = g_wr + tm / J_ROT * DT;           // rotor alone
    if (g_phase == 1) {                               // wheel slipping: drivetrain = rotor + wheel, bike pushed by sliding friction
        double f_slide = g_t_fric * n / R_WHEEL;
        g_v += (f_slide + g_rider_force - f_res) / MASS * DT;
        double wd_free = g_wd + (-g_t_fric) / g_jw_ref * DT;
        double wground = v_to_wm(g_v, g_gear);
        if (w_free >= wd_free) {
            g_wd += (tm - g_t_fric) / (J_ROT + g_jw_ref) * DT;
            g_wr = g_wd;
        } else { g_wd = wd_free; g_wr = w_free; }
        if (g_wd < wground) g_wd = wground;
        if (g_wr < 0) g_wr = 0;
    } else {
        double m_eff = MASS + J_WHEEL / (R_WHEEL * R_WHEEL);
        double v_free = g_v + (g_rider_force - f_res) / m_eff * DT;
        if (v_free < 0) v_free = 0;
        double wd_free = v_to_wm(v_free, g_gear);
        if (g_phase == 0 && w_free >= wd_free) {      // clutch engaged: motor pushes the bike
            double m_all = m_eff + J_ROT * n * n / (R_WHEEL * R_WHEEL);
            g_v += (tm * n / R_WHEEL + g_rider_force - f_res) / m_all * DT;
            if (g_v < 0) g_v = 0;
            g_wd = v_to_wm(g_v, g_gear);
            g_wr = g_wd;
        } else {
            g_v = v_free;
            double wground = v_to_wm(g_v, g_gear);
            if (g_phase == 2) {                       // regrip: drivetrain dragged down to bike speed
                g_regrip_t += DT;
                double f = g_regrip_t / g_regrip_len;
                g_wd = (f >= 1.0) ? wground : g_regrip_from + (wground - g_regrip_from) * f;
                if (f >= 1.0) g_phase = 0;
            } else g_wd = wground;
            g_wr = (w_free >= g_wd) ? g_wd : (w_free > 0 ? w_free : 0);
        }
    }

    double raw12 = (g_ibat + g_fault_a + noise() * 2.0 * g_noise_a) / 0.04;   // 0.04 A per 12-bit count, +-g_noise_a
    if (raw12 < 0) raw12 = 0;
    if (raw12 > 4095) raw12 = 4095;
    sim_idc_adc12 = (uint16_t)raw12;
    isr0_battery_current();
    double raw_a = ADC_A(ui32_adc_battery_current_15b >> 5);
    if (g_track && raw_a > g_raw_peak_a) g_raw_peak_a = raw_a;
}

static void set_cap(double cap_a) {
    uint8_t cap = (uint8_t)(cap_a * 100.0 / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100);
    ui8_adc_battery_current_max = cap;
    ui8_adc_battery_overcurrent = cap + ADC_10_BIT_BATTERY_EXTRACURRENT;      // as the ebike_app.c M-10 block
}

static void run_case(const ride_t *c, result_t *r, const char *csv) {
    memset(r, 0, sizeof *r); r->e07_ms = -1; r->recover_ms = -1;
    world_reset();                                    // power-on, 4 s at standstill
    g_noise = 12345;                                  // same shunt noise in every run (before/after comparisons)
    set_cap(c->cap_a);
    ui16_adc_motor_phase_current_max = (uint16_t)(ui8_adc_battery_current_max * ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX) / ADC_10_BIT_BATTERY_CURRENT_MAX;
    if (ui16_adc_motor_phase_current_max > ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX)   // as the ebike_app.c M-10 block
        ui16_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;
    ui8_m_system_state = 0; ui8_error_battery_overcurrent_counter = 0;
    fault_idc_fast = false; fault_phase_current_peak = false;
    ui8_motor_enabled = 1; g_pwm_on = 1; ui16_g_duty_cycle = 0;
    ui16_adc_voltage_cut_off = 0; ui8_brake_state = 0; sim_brake = 0;
    ui8_wheel_speed_max = 25;
    g_pedal_assist = c->pedal;
    ui8_riding_mode_parameter = 150;
    g_gear = c->gear; g_grade = c->grade0; g_v = c->kmh0 / 3.6;
    g_wr = 0; g_wd = v_to_wm(g_v, g_gear); g_iq = 0; g_ibat = 0; g_vbat = VOC; g_phase = 0;
    g_raw_peak_a = 0; g_track = 0;
    g_jw_ref = J_WHEEL / pow(REDUCTION * g_gear, 2);
    g_t_fric = 0.6 * KT * c->grip_a;
    uint32_t slow0 = debug_duty_limit_active_cnt, cut0 = debug_overshoot_cut_cnt;
    FILE *f = csv ? fopen(csv, "w") : NULL;
    if (f) fprintf(f, "ms,phase,bike_kmh,drivetrain_kmh,erps,duty,iq_a,ibat_a,filtered_a,raw_a,target_a,cap_a,slow_layer,cut\n");

    double isr_acc = 0, gear_from = c->gear;
    int slip_start = -1, regrip_end = -1, t0 = c->t_on;
    for (int ms = 0; ms < c->end_ms; ms++) {
        int on = ms >= t0;
        int pedalling = on && c->pedal && !(c->t_pedal_off && ms >= c->t_pedal_off);
        // rider: cadence follows the bike through the gear (not the slipping wheel)
        double cad = pedalling ? g_v / WHEEL_M * 60.0 * g_gear : 0;
        g_cadence = cad;
        double kg = pedalling ? stroke_force(c->stroke_kg, 8) : 0;
        sim_torque_adc10 = kg > 0 ? kg_to_raw(kg) : BOOT_IDLE_RAW;
        g_rider_force = kg * 9.81 * CRANK_M * 0.5 * g_gear / R_WHEEL;   // ~half the stroke force is useful torque
        if (pedalling && g_v < 0.5) g_rider_force = 35 * 9.81 * CRANK_M * g_gear / R_WHEEL;  // first push from standstill
        double thr = 0;
        if (c->throttle && on) {
            thr = (ms - t0) / (double)c->thr_ramp_ms; if (thr > 1) thr = 1;
            if (c->t_thr_off && ms >= c->t_thr_off) thr = 0;
            if (c->t_thr_on2 && ms >= c->t_thr_on2) { thr = (ms - c->t_thr_on2) / (double)c->thr_ramp_ms; if (thr > 1) thr = 1; }
        }
        sim_throttle_adc12 = (uint16_t)((ui8_throttle_min + thr * (220 - ui8_throttle_min)) * 16);
        sim_voltage_adc10 = (uint16_t)(g_vbat / 0.087);
        // events
        g_fault_a = (c->t_fault && ms >= c->t_fault) ? c->fault_a : 0;
        if (c->t_grade && ms == c->t_grade) g_grade = c->grade1;
        if (c->t_gear && ms >= c->t_gear && ms <= c->t_gear + 80) {
            g_gear = gear_from + (c->gear1 - gear_from) * (ms - c->t_gear) / 80.0;
            g_jw_ref = J_WHEEL / pow(REDUCTION * g_gear, 2);
            if (g_phase == 0 && g_wr >= g_wd - 1e-6) { g_wd = v_to_wm(g_v, g_gear); g_wr = g_wd; }  // the chain drags the rotor
        }
        if (c->grip_a > 0 && g_phase == 0 && slip_start < 0 && ms > t0 + 1500 && g_wr >= g_wd - 1e-6 && g_iq > c->grip_a) {
            g_phase = 1; slip_start = ms; r->slipped = 1; r->pre_ibat = g_ibat; r->duty_pre = ui16_g_duty_cycle / 256.0;
            g_track = 1; slow0 = debug_duty_limit_active_cnt; cut0 = debug_overshoot_cut_cnt;
        }
        if (g_phase == 1 && ms - slip_start >= c->slip_ms) {
            g_phase = 2; g_regrip_from = g_wd; g_regrip_t = 0; g_regrip_len = c->regrip_ms / 1000.0;
            r->duty_at_regrip = ui16_g_duty_cycle / 256.0;
        }
        if (slip_start >= 0 && g_phase == 0 && regrip_end < 0) regrip_end = ms;
        if (!c->grip_a && ms == t0) g_track = 1;

        isr_acc += 0.001 / DT;
        while (isr_acc >= 1.0) { isr_step(); isr_acc -= 1.0; }
        g_speed_kmh = wm_to_v(g_wd, g_gear) * 3.6;   // the wheel sensor sits on the rear wheel
        step_1ms();
        if (ms % 26 == 25) {
            // a cap change lands in the frame handler just before the pass that checks E07 (ebike_app.c)
            if (c->t_cap && ms >= c->t_cap && !r->pre_cap_a) { r->pre_cap_a = ADC_A(ui8_adc_battery_current_filtered); set_cap(c->cap1_a); }
            loop_26ms_sense();
            ui16_battery_voltage_filtered_x1000 = (uint16_t)(g_vbat * 1000);
            control_pass();
            if ((ui8_m_system_state & ERROR_BATTERY_OVERCURRENT) && r->e07_ms < 0 && g_track) {
                r->e07_ms = ms - (slip_start >= 0 ? slip_start : t0);
                r->fast = fault_idc_fast;
            }
        }
        g_erps = g_wr * PP / (2 * M_PI);
        if (g_track) {
            double filt = ADC_A(ui8_adc_battery_current_filtered);
            if (filt > r->peak_filt_a) r->peak_filt_a = filt;
            if (g_iq > r->peak_iq) r->peak_iq = g_iq;
        }
        // drive recovery after a regrip: battery current back to 80 % of what it was before the slip
        if (regrip_end >= 0 && r->recover_ms < 0 && g_ibat >= 0.8 * r->pre_ibat) r->recover_ms = ms - regrip_end;
        if (f && ms >= t0 - 100)
            fprintf(f, "%d,%d,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u\n", ms, g_phase, g_v * 3.6,
                    wm_to_v(g_wd, g_gear) * 3.6, g_erps, ui16_g_duty_cycle / 256.0, g_iq, g_ibat,
                    ADC_A(ui8_adc_battery_current_filtered), ADC_A(ui32_adc_battery_current_15b >> 5),
                    ADC_A(ui8_controller_adc_battery_current_target), ADC_A(ui8_adc_battery_current_max),
                    debug_duty_limit_active_cnt - slow0, debug_overshoot_cut_cnt - cut0);
        if (c->grip_a > 0 && regrip_end >= 0 && ms > regrip_end + 1500) break;
    }
    r->peak_raw_a = g_raw_peak_a;
    r->slow_layer_ms = (int)(debug_duty_limit_active_cnt - slow0);
    r->cut_ms = (int)(debug_overshoot_cut_cnt - cut0);
    r->kmh_end = g_v * 3.6;
    if (f) fclose(f);
}

// every case in a fresh child process: no controller, wheel-sensor, PAS, average-buffer or cutback
// state carries from one case into the next, so results do not depend on run order (code review 2026-11-12)
static void run(const ride_t *c, result_t *r, const char *csv) {
    int fd[2];
    if (pipe(fd)) { perror("pipe"); exit(1); }
    fflush(stdout);
    pid_t pid = fork();
    if (pid < 0) { perror("fork"); exit(1); }
    if (pid == 0) {
        close(fd[0]); run_case(c, r, csv);
        if (write(fd[1], r, sizeof *r) != (ssize_t)sizeof *r) _exit(1);
        _exit(0);
    }
    close(fd[1]);
    ssize_t got = read(fd[0], r, sizeof *r);
    close(fd[0]); waitpid(pid, NULL, 0);
    if (got != (ssize_t)sizeof *r) { fprintf(stderr, "slip_sim: case child failed\n"); exit(1); }
}

// the ride every case starts from: rider on at 0.5 s, throttle to full in 300 ms, 35 kg strokes, 9 s
static const ride_t BASE = { .gear = 0.6, .cap_a = 23, .t_on = 500, .thr_ramp_ms = 300, .end_ms = 9000, .stroke_kg = 35 };

static const char *mode_name(int thr, int ped) { return thr && ped ? "thr+pedal" : thr ? "throttle" : "pedal"; }
static const char *e07_name(const result_t *r) { return r->e07_ms < 0 ? "-" : r->fast ? "FAST TRIP" : "filtered latch"; }

// ---------------------------------------------------------------------------
// ride cases — no slip: the cutback must not act, E07 must not fire
// ---------------------------------------------------------------------------
static int rides(const char *outdir) {
    printf("-- ordinary rides (grip never lost): cutback ms must be 0 --\n");
    printf("  %-46s | peak filt  raw   iq  | layer ms | cut ms | E07 | end km/h\n", "case");
    struct { const char *name; ride_t c; } cs[] = {
        { "throttle launch, gear 0.35",               { 0 } },
        { "throttle launch, gear 0.60",               { 0 } },
        { "throttle launch, gear 1.00",               { 0 } },
        { "throttle stab (100 ms) at 15 km/h",        { 0 } },
        { "throttle release + re-apply at speed",     { 0 } },
        { "pedal launch, gear 0.60",                  { 0 } },
        { "pedal launch, gear 1.00, 50 kg strokes",   { 0 } },
        { "thr+pedal launch, gear 0.60",              { 0 } },
        { "throttle, 0 -> 12 % grade at 12 km/h",     { 0 } },
        { "throttle, upshift 0.60 -> 0.50 under load",{ 0 } },
        { "throttle, upshift 0.35 -> 0.30 under load",{ 0 } },
        { "throttle, downshift 0.60 -> 0.70",         { 0 } },
        { "throttle, 6 % grade, cap -1 A (M-10 step)",{ 0 } },
        { "throttle, cap 10 A, launch (watt limit)",  { 0 } },
        { "pedal, cap 10 A, launch (watt limit)",     { 0 } },
        { "pedal on a 6 % climb, pedals stop at 5 s",  { 0 } },
        { "throttle on a 6 % climb, released at 5 s",  { 0 } },
    };
    int n = sizeof cs / sizeof cs[0];
    for (int i = 0; i < n; i++) cs[i].c = BASE;
    cs[0].c.throttle = 1; cs[0].c.gear = 0.35;
    cs[1].c.throttle = 1;
    cs[2].c.throttle = 1; cs[2].c.gear = 1.0;
    cs[3].c.throttle = 1; cs[3].c.kmh0 = 15; cs[3].c.thr_ramp_ms = 100;
    cs[4].c.throttle = 1; cs[4].c.t_thr_off = 4000; cs[4].c.t_thr_on2 = 4600;
    cs[5].c.pedal = 1;
    cs[6].c.pedal = 1; cs[6].c.gear = 1.0; cs[6].c.stroke_kg = 50;
    cs[7].c.pedal = 1; cs[7].c.throttle = 1;
    cs[8].c.throttle = 1; cs[8].c.kmh0 = 12; cs[8].c.gear = 0.8; cs[8].c.t_grade = 3000; cs[8].c.grade1 = 0.12;
    cs[9].c.throttle = 1; cs[9].c.t_gear = 3000; cs[9].c.gear1 = 0.5;
    cs[10].c.throttle = 1; cs[10].c.gear = 0.35; cs[10].c.t_gear = 4000; cs[10].c.gear1 = 0.30;
    cs[11].c.throttle = 1; cs[11].c.t_gear = 3000; cs[11].c.gear1 = 0.7;
    cs[12].c.throttle = 1; cs[12].c.grade0 = 0.06; cs[12].c.t_cap = 3500; cs[12].c.cap1_a = 22;
    cs[13].c.throttle = 1; cs[13].c.cap_a = 10;
    cs[14].c.pedal = 1; cs[14].c.cap_a = 10;
    cs[15].c.pedal = 1; cs[15].c.grade0 = 0.06; cs[15].c.t_pedal_off = 5000;
    cs[16].c.throttle = 1; cs[16].c.grade0 = 0.06; cs[16].c.t_thr_off = 5000;
    int bad = 0;
    char path[256];
    for (int i = 0; i < n; i++) {
        result_t r;
        snprintf(path, sizeof path, "%s/slip_ride%02d.csv", outdir, i);
        run(&cs[i].c, &r, path);
        printf("  %-46s | %5.1f %5.1f %5.1f | %5d    | %5d  | %s | %5.1f\n", cs[i].name,
               r.peak_filt_a, r.peak_raw_a, r.peak_iq, r.slow_layer_ms, r.cut_ms, e07_name(&r), r.kmh_end);
        if (r.cut_ms || r.e07_ms >= 0) bad++;
    }
    return bad;
}

// street-mode toggle under load (2026-11-04 candidate 1): the cap drops from 23 A to a watt-limit cap with ~20 A flowing
static void cap_drop(const char *outdir) {
    printf("\n-- cap drops under load (street-mode toggle / watt-limit drop, 2026-11-04 candidate 1) --\n");
    printf("  %-40s | pre A | peak filt  raw | cut ms | E07\n", "case");
    static const double to[] = {15, 10, 7.5, 5};    // 5 A = a 250 W street limit at ~50 V
    // slower duty ramp-down at lower speed; below ~16 km/h the phase-current limit keeps the battery
    // current under the new E07 lines anyway, so 16 km/h (~19 A drawn) is the slowest case that can latch
    static const struct { double kmh, grade, cap0; const char *name; } where[] = {
        { 20, 0.08, 23, "8 % climb at 20 km/h" },
        { 16, 0.10, 23, "10 % climb at 16 km/h" },
    };
    char path[256];
    for (uint8_t delay = 2; delay >= 1; delay--) {   // display "overcurrent delay": default 2, lowest 1
    ui8_battery_overcurrent_delay = delay;
    printf("  overcurrent delay %u\n", delay);
    for (int w = 0; w < 2; w++)
    for (int i = 0; i < 4; i++) {
        if (to[i] >= where[w].cap0) continue;
        ride_t c = BASE;
        c.throttle = 1; c.kmh0 = where[w].kmh; c.end_ms = 6000; c.grade0 = where[w].grade; c.cap_a = where[w].cap0;
        c.t_cap = 3500; c.cap1_a = to[i];
        result_t r;
        snprintf(path, sizeof path, "%s/slip_capdrop%02.0f_%02.0fkmh_d%u.csv", outdir, to[i], where[w].kmh, delay);
        run(&c, &r, path);
        char name[64]; snprintf(name, sizeof name, "%s, cap %.0f -> %.1f A", where[w].name, where[w].cap0, to[i]);
        printf("  %-40s | %5.1f | %5.1f %5.1f | %5d  | %s", name, r.pre_cap_a, r.peak_filt_a, r.peak_raw_a, r.cut_ms, e07_name(&r));
        if (r.e07_ms >= 0) printf(" (+%d ms after the cap change)", r.e07_ms - (c.t_cap - c.t_on));
        printf("\n");
    }
    }

    // a REAL overcurrent after the drop: a standing shunt current the controller cannot reduce, ~1 A above
    // the new cap + 8 A from the drop on - must still latch. The throttle is released 1 s before, so the
    // reading is the fault alone (on top of 23 A of drive it would go past the 38.9 A raw trip at once)
    printf("\n-- real overcurrent after a cap drop 23 A -> x (standing fault current from the drop on) --\n");
    for (uint8_t delay = 2; delay >= 1; delay--) {
    ui8_battery_overcurrent_delay = delay;
    printf("  overcurrent delay %u\n", delay);
    for (int i = 0; i < 4; i++) {
        ride_t c = BASE;
        c.throttle = 1; c.kmh0 = 20; c.end_ms = 6000; c.grade0 = 0.08; c.t_cap = 3500; c.cap1_a = to[i];
        c.t_thr_off = 2500; c.t_fault = 3500; c.fault_a = to[i] + ADC_A(ADC_10_BIT_BATTERY_EXTRACURRENT) + 1.0;   // 1 A over the new E07 line
        result_t r;
        run(&c, &r, NULL);
        printf("  cap 23 -> %4.1f A, fault %4.1f A        | E07 %s", to[i], c.fault_a, e07_name(&r));
        if (r.e07_ms >= 0) printf(" +%d ms after the drop", r.e07_ms - (c.t_cap - c.t_on));
        printf("\n");
    }
    }
    ui8_battery_overcurrent_delay = 2;
}

static void slip_sweep(const char *outdir);

#ifndef SLIP_SIM_NO_MAIN   // thr_guard.c includes this file for its world and extracts
int main(int argc, char **argv) {
    const char *outdir = (argc > 1) ? argv[1] : "out";
    if (getenv("SLIP_NOISE_A")) g_noise_a = atof(getenv("SLIP_NOISE_A"));
    printf("shunt noise +-%.1f A per raw sample (SLIP_NOISE_A)\n", g_noise_a);
    printf("== slip_sim: rear wheel slip -> regrip under drive (q-axis plant + real duty controller / E07 paths) ==\n");
    printf("E07 filtered latch: filtered > cap + 8 A on two 25 ms passes; Idc fast trip: one raw sample > %.1f A;\n",
           ADC_A(IDC_FAST_TRIP >> 5));
    printf("recoverable layer: filtered > %.1f A for 100 ms (-1/8 duty per ms, ramp-up blocked 2 s)\n\n", ADC_A(IDC_SLOW_WARN >> 5));

    if (argc < 3 || strcmp(argv[2], "rides"))       // "rides": ride + cap-drop cases only (fresh process, before/after diffs)
        slip_sweep(outdir);
    int bad = rides(outdir);
    cap_drop(outdir);
    printf("\nride summary: %d ordinary ride case(s) with a cutback action or an E07\n", bad);
    return 0;
}
#endif

static void slip_sweep(const char *outdir)
{
    char path[256];
    static const double kmhs[] = {5, 10, 15, 20, 25};
    static const double gears[] = {0.35, 0.6, 1.0};
    static const double caps[] = {23.0, 10.0};
    static const int regrips[] = {30, 50, 100, 200};
    static const int slips[] = {150, 400, 800};
    static const int modes[][2] = {{1, 0}, {0, 1}, {1, 1}};
    int total = 0, slipped = 0, trips = 0, n_fast = 0, n_filt = 0, worst_rec = 0;
    double worst_raw = 0, worst_filt = 0;

    for (unsigned m = 0; m < 3; m++)
    for (unsigned ci = 0; ci < 2; ci++) {
        printf("-- slip: %s, cap %.0f A (E07 at %.1f A filtered) --\n", mode_name(modes[m][0], modes[m][1]), caps[ci],
               caps[ci] + ADC_A(ADC_10_BIT_BATTERY_EXTRACURRENT));
        printf("  km/h gear  slip regrip | pre A duty->rg | peak filt  raw   iq  | layer ms | cut ms | recov ms | E07\n");
        for (unsigned k = 0; k < 5; k++)
        for (unsigned g = 0; g < 3; g++) {
            double erps = v_to_wm(kmhs[k] / 3.6, gears[g]) * PP / (2 * M_PI);
            if (erps > 250 || erps < 25) continue;          // beyond full duty / below the PLL's useful range
            for (unsigned s = 0; s < 3; s++)
            for (unsigned rg = 0; rg < 4; rg++) {
                ride_t c = BASE;
                c.throttle = modes[m][0]; c.pedal = modes[m][1]; c.kmh0 = kmhs[k]; c.gear = gears[g];
                c.cap_a = caps[ci]; c.grip_a = 10.0; c.slip_ms = slips[s]; c.regrip_ms = regrips[rg];
                result_t r;
                const char *csv = NULL;
                if (k == 1 && g == 1 && rg == 1 && ci == 0) {
                    snprintf(path, sizeof path, "%s/slip_%s_%d.csv", outdir, mode_name(modes[m][0], modes[m][1]), slips[s]);
                    csv = path;
                }
                run(&c, &r, csv);
                total++;
                if (!r.slipped) { printf("  %4.0f %4.2f  %4d %4d   | no slip\n", c.kmh0, c.gear, c.slip_ms, c.regrip_ms); continue; }
                slipped++;
                if (r.e07_ms >= 0) { trips++; if (r.fast) n_fast++; else n_filt++; }
                if (r.peak_raw_a > worst_raw) worst_raw = r.peak_raw_a;
                if (r.peak_filt_a > worst_filt) worst_filt = r.peak_filt_a;
                if (r.recover_ms > worst_rec) worst_rec = r.recover_ms;
                printf("  %4.0f %4.2f  %4d %4d   | %5.1f %3.0f->%3.0f | %5.1f %5.1f %5.1f | %5d    | %5d  | %5d    | %s",
                       c.kmh0, c.gear, c.slip_ms, c.regrip_ms, r.pre_ibat, r.duty_pre, r.duty_at_regrip,
                       r.peak_filt_a, r.peak_raw_a, r.peak_iq, r.slow_layer_ms, r.cut_ms, r.recover_ms, e07_name(&r));
                if (r.e07_ms >= 0) printf(" (+%d ms after slip start)", r.e07_ms);
                printf("\n");
            }
        }
    }
    printf("\nslip summary: %d cases, %d slipped, E07 in %d (filtered latch %d, Idc fast trip %d); worst filtered %.1f A, worst raw %.1f A, slowest recovery %d ms\n\n",
           total, slipped, trips, n_filt, n_fast, worst_filt, worst_raw, worst_rec);
}
