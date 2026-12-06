// glue_rel_test (M22, proof (d) and the duty controller's hooks): systick.c compiled whole on the host in the reg-rel
// configuration (FOC_REL_ON), its update_duty_cycle() EXECUTED - nothing re-typed. Every case is run twice from the
// same state, once with the release regime's floor in force (foc_rel ZONE) and once without, and the two are compared:
//   - exhaustive over the reasons of the ramp-down (duty target, battery target, phase-current estimate, low voltage,
//     brake) x the overshoot cutback in the same ms x the 1/8 cut (duty_limit_active) x the floor above / at / under /
//     far under the duty: the floor changes the duty ONLY for a ramp-down for a target alone with no cut in the ms,
//     and then never raises it and never takes it under the floor;
//   - no ramp-up while r < 0 (ACTIVE), the ramp-up as before otherwise;
//   - the notes FALL / FLOOR set exactly when the floor capped a step for a target alone.
// Mutations of these hooks die here (tools/diag/mutate_rel.sh).
#define DIAG_FOC_ACT                    1
#define FOC_ACT_RIDE                    1
#define FOC_ACT_RIDE_EDGE               0
#define DIAG_FOC_REC                    0
#define DIAG_REG_VARIANT                1
#define DIAG_REG_REL                    1
#define FOC_REL_ON                      1
#ifndef TQ_LIM_ON
#define TQ_LIM_ON                       1       // M26: the torque law's pass; M27: its hooks (glue_rel_off: 0, the trace only)
#endif
#define SCU_RESET_RSTSTAT_RSTSTAT_Msk   0x03FFu
#define foc_act_start_rule  foc_act_start_rule_ride
#define foc_act_step        glue_step
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include <sys/mman.h>
#include "diag_peak.h"
diag_peak_t diag_peak;
uint16_t diag_reset_reason;
#include "systick.c"
#undef foc_act_step
void foc_act_step_ride(foc_act_t *a, const foc_act_in_t *in);
static foc_act_in_t last_in;
void glue_step(foc_act_t *a, const foc_act_in_t *in) { last_in = *in; foc_act_step_ride(a, in); }

volatile uint8_t ui8_adc_battery_current_filtered = 0;
uint8_t ui8_adc_battery_current_max = 143;
uint32_t ui32_adc_battery_current_15b = 0;
volatile int32_t i32_id_sum = 0, i32_iq_sum = 0;
volatile uint8_t ui8_id_iq_counter = 0;
volatile int32_t debug_id = 0, debug_iq = 0;
volatile uint32_t ui32_Iu_rms_2_filt = 0, ui32_Iv_rms_2_filt = 0, ui32_Iw_rms_2_filt = 0, ui32_Imotor_rms_2_filt = 0;
volatile bool fault_phase_current_peak = false, fault_idc_fast = false;
uint16_t hall_pattern_error_counter = 0;
uint8_t lead_trim_host_rail = 0;
volatile uint8_t ui8_motor_enabled = 1;
volatile uint16_t ui16_adc_motor_phase_current_max = 187;
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;
uint16_t ui16_cadence_ticks_count_min_speed_adj = 0;
uint16_t ui16_motor_speed_erps = 0;
uint16_t ui16_battery_voltage_filtered_x1000 = 0;
uint8_t ui8_pedal_cadence_RPM_previous = 0;
uint16_t ui16_adc_throttle = 0;
uint8_t ui8_throttle_min = 46, ui8_throttle_max = 184;      // ebike_app.c (reg-rel, M28: the lever's settings; the stand's)
uint8_t ui8_m_system_state = 0;       // ebike_app.c (M22: an input of foc_rel_gate)
uint8_t ui8_test_mode_flag = 0;       // ebike_app.c (M26: an input of the torque law's gate)
static uint8_t g_riding_mode = 1;
uint8_t ebike_app_riding_mode(void) { return g_riding_mode; }     // ebike_app.c (reg-rel, M26)
uint32_t diag_isqrt32(uint32_t v)     // diag_analysis.c (reg-rel, M26): floor(sqrt(v)), here by a plain search
{
    uint32_t r = 0, b = 1u << 15;
    for (; b; b >>= 1) if ((uint64_t) (r | b) * (r | b) <= v) r |= b;
    return r;
}
phase_trip_t phase_trip;
static int32_t g_erps = 0;
uint32_t pll_get_velocity(void) { return (uint32_t) (g_erps * LEAD_TRIM_VEL_PER_ERPS); }
uint32_t pll_get_rpm(void) { return (uint32_t) (g_erps * 15); }
uint16_t pll_get_erps(void) { return (uint16_t) g_erps; }

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; if (fails <= 12) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

typedef struct { uint32_t duty_target_low, batt_target_low, phase_high, volt_low, brake, overshoot, limit, zero; } why_t;

static uint16_t g_run_erps = 250;      // (M29 item 6: the hall speed of run(); 250 everywhere else)
// one ms of update_duty_cycle from a fixed state; returns the duty after it, the notes in *notes
static uint16_t run(const why_t *w, uint16_t duty, uint32_t zone, uint32_t active, uint8_t *notes)
{
    ui8_controller_duty_cycle_ramp_up_inverse_step = 20; ui8_controller_duty_cycle_ramp_down_inverse_step = 20;
    ui16_g_duty_cycle = duty;
    ui8_controller_duty_cycle_target = w->duty_target_low ? (uint8_t) ((duty >> 8) - 10u) : 254u;
    ui8_adc_battery_current_filtered = 30;
    ui8_controller_adc_battery_current_target = w->batt_target_low ? 20u : 60u;
    if (w->zero) { ui8_controller_duty_cycle_target = 0; ui8_controller_adc_battery_current_target = 0; }     // both targets 0
    ui16_adc_motor_phase_current = w->phase_high ? 300u : 100u;
    ui16_adc_motor_phase_current_max = 187;
    ui16_adc_voltage_cut_off = 500; ui16_adc_voltage = w->volt_low ? 400u : 700u;
    ui8_brake_state = (uint8_t) w->brake;
    ui8_adc_battery_current_max = 100; ui8_overshoot_ref_cap = 100;
    ui32_adc_battery_current_15b = w->overshoot ? ((uint32_t) 200u << 5) : 0u;
    if (w->overshoot) ui8_adc_battery_current_filtered = 200;     // (confirmed: the filtered reading over the cap too)
    duty_limit_active = (w->limit != 0);
    fault_phase_current_peak = false; fault_idc_fast = false;
    t_ramp_up_delay = 0;
    ui16_motor_speed_erps = g_run_erps; ui16_battery_voltage_filtered_x1000 = 54000;      // the floor: 41046 x 250 / 54000 = 190
    i32_pll_velocity_filt_q8_8X1024 = 250 * LEAD_TRIM_VEL_PER_ERPS;               // (the PLL's filtered speed: the same)
    memset(&foc_rel, 0, sizeof(foc_rel));
    foc_rel.flags = (uint8_t) ((zone ? FOC_REL_F_ZONE : 0u) | (active ? FOC_REL_F_ACTIVE : 0u));
    if (active) foc_rel.r_q8_8 = -500;
    update_duty_cycle();
    *notes = (uint8_t) (foc_rel.flags & (FOC_REL_F_FALL | FOC_REL_F_FLOOR));
    return ui16_g_duty_cycle;
}

// ======== the lead side (update_lead_angle executed, as glue_test does): one ms, one 200 Hz pass, a ride
static int32_t g_id = 0, g_iq = 0;
static void one_ms(void)
{
    ui32_ms_counter++;
    foc_rec_tick();
    ui8_id_iq_counter = 0; i32_id_sum = g_id * 64; i32_iq_sum = g_iq * 64;
    update_lead_angle();
}
static uint8_t notes = 0;               // the duty controller's notes of the ms before (FALL / FLOOR), as update_duty_cycle sets them
static void one_pass(void) { for (int k = 0; k < 5; k++) { foc_rel.flags |= notes; one_ms(); } }
static void world(int erps, int id, int iq)
{
    ui8_motor_enabled = 1; ui8_brake_state = 0;
    ui16_adc_voltage = 560; ui16_battery_voltage_filtered_x1000 = 45800;
    ui8_controller_adc_battery_current_target = 60; ui8_adc_battery_current_filtered = 30;
    ui16_g_duty_cycle = 200 << 8; ui8_field_weakening_enabled = 0;
    g_erps = erps; ui16_motor_speed_erps = (uint16_t) erps;
    g_id = id; g_iq = iq;
    phase_trip.state = PHASE_TRIP_READY;
}
static void in_child(void (*fn)(void))
{
    fflush(stdout);
    pid_t p = fork();
    if (p == 0) { fails = 0; fn(); fflush(stdout); _exit(fails > 250 ? 250 : fails); }
    int st = 0;
    waitpid(p, &st, 0);
    if (!WIFEXITED(st)) { fails++; printf("  FAIL: a scenario did not end (signal)\n"); }
    else fails += WEXITSTATUS(st);
}
// the sum as update_lead_angle publishes it (before its caps): base + trim + field weakening + regulator + R
static int32_t sum_now(void)
{
    return (int32_t) ui16_lead_base_total_q8_8 + lead_corr_q8_8 + fw_lead_offset_q8_8 + foc_act.delta_q8_8 + foc_rel.r_q8_8;
}
static void start_passes_to(int brake)
{
    diag_reset_reason = FOC_ACT_START_POR;
    world(0, 0, 0);
    ui8_brake_state = (uint8_t) brake;
    for (int p = 0; p < 200; p++) one_pass();
    ui8_brake_state = 0;
}
// L1: a brake-held start: trim mode 1 in every pass after, R off for the power-on (r 0, SESSION_OFF), at a speed in the zone
static void l_brake_start(void)
{
    lead_trim_mode = LEAD_TRIM_MODE_CORRECTED;
    start_passes_to(1);
    CHECK(foc_act.start == FOC_ACT_START_BRAKE, "L1: start %u (want BRAKE)", foc_act.start);
    world(320, -2000, 8000); notes = FOC_REL_F_FALL | FOC_REL_F_FLOOR; ui8_adc_battery_current_filtered = 70;
    int mode1 = 1, r0 = 1;
    for (int p = 0; p < 300; p++) { one_pass(); if (lead_trim_obs.mode != LEAD_TRIM_MODE_OFF) mode1 = 0; if (foc_rel.r_q8_8 != 0) r0 = 0; }
    CHECK(mode1, "L1: trim not in mode 1 after a brake-held start");
    CHECK(r0 && (foc_rel.flags & FOC_REL_F_SESSION_OFF), "L1: R acted after a brake-held start (r %d flags %02x)", foc_rel.r_q8_8, foc_rel.flags);
    // ... and at the low-speed branch as after a session latch (201, M19a): the correction goes to 0 at the slew, no jump
    lead_corr_q8_8 = (int32_t) MAX_LEAD_CORR_Q8_8;
    g_erps = 0; ui16_motor_speed_erps = 0; i32_pll_velocity_filt_q8_8X1024 = 0; notes = 0;
    one_pass();
    CHECK(lead_corr_q8_8 == (int32_t) MAX_LEAD_CORR_Q8_8 - (int32_t) LEAD_STEP_MAX_Q8_8,
          "L1: brake-held start, speed 0: the correction %d after one pass (want %d: the slew, as after a latch)",
          (int) lead_corr_q8_8, (int) (MAX_LEAD_CORR_Q8_8 - LEAD_STEP_MAX_Q8_8));
}
// L2: armed start, in the zone with the reading above the target and the floor noted: r steps down; while r < 0 field
// weakening does not grow, fw_wants is 0, and the published sum carries r. Then the brake (drive on): r frozen; then the
// drive off: r 0 in that pass; on again: the sum without r
static void l_armed(void)
{
    lead_trim_mode = LEAD_TRIM_MODE_CORRECTED;
    start_passes_to(0);
    CHECK(foc_act.start == FOC_ACT_START_ARMED, "L2: start %u (want ARMED)", foc_act.start);
    world(320, -2000, 8000);
    ui16_g_duty_cycle = 252 << 8; ui8_adc_battery_current_filtered = 70; ui8_controller_adc_battery_current_target = 60;
    notes = FOC_REL_F_FALL | FOC_REL_F_FLOOR;
    int stepped = 0, sum_ok = 1, fw_grew = 0, wants = 0;
    for (int p = 0; p < 40; p++) {
        int32_t fw0 = fw_lead_offset_q8_8, r0 = foc_rel.r_q8_8;
        one_pass();
        if (foc_rel.r_q8_8 < r0) stepped++;
        if ((r0 < 0) && (fw_lead_offset_q8_8 > fw0)) fw_grew++;
        if ((foc_rel.r_q8_8 != 0) && last_in.fw_wants) wants++;
        int32_t want = sum_now(); if (want < 0) want = 0;
        if ((ui16_lead_total_q8_8 != (uint16_t) want) && (want <= (int32_t) LEAD_TOTAL_MAX_Q8_8)) sum_ok = 0;
    }
    CHECK(stepped > 0 && foc_rel.r_q8_8 < 0, "L2: r did not step down in the zone (r %d, flags %02x, iq_corr %d)", foc_rel.r_q8_8, foc_rel.flags, (int) lead_trim_obs.iq_corr);
    CHECK(fw_grew == 0, "L2: field weakening grew while r < 0 (%d passes)", fw_grew);
    CHECK(wants == 0, "L2: fw_wants 1 while r != 0 (%d passes)", wants);
    CHECK(sum_ok, "L2: the published lead does not carry r");
    // the walk back (reading well under the target, duty at field weakening's band, field weakening on): while r < 0
    // field weakening does not grow and the regulator is not asked to give back; once r is 0 both are free again
    ui8_field_weakening_enabled = 1; ui8_adc_battery_current_filtered = 30; ui16_g_duty_cycle = 254 << 8; notes = 0;
    fw_grew = 0; wants = 0; int back = 0, grew_after = 0, wants_after = 0;
    for (int p = 0; p < 200; p++) {
        int32_t fw0 = fw_lead_offset_q8_8, r0 = foc_rel.r_q8_8;
        one_pass();
        if (r0 < 0) { back++; if (fw_lead_offset_q8_8 > fw0) fw_grew++; if (last_in.fw_wants) wants++; }
        else if (foc_rel.r_q8_8 == 0) { if (fw_lead_offset_q8_8 > fw0) grew_after++; if (last_in.fw_wants) wants_after++; }
    }
    CHECK(back > 0 && foc_rel.r_q8_8 == 0, "L2: r did not walk back (%d passes, r %d)", back, foc_rel.r_q8_8);
    CHECK(fw_grew == 0 && wants == 0, "L2: during the walk back field weakening grew in %d passes, fw_wants 1 in %d", fw_grew, wants);
    CHECK(grew_after > 0 && wants_after > 0, "L2: the test is not live: after r = 0 field weakening grew in %d passes, fw_wants in %d", grew_after, wants_after);
    // r down again for the off modes
    ui8_field_weakening_enabled = 0; ui16_g_duty_cycle = 252 << 8; ui8_adc_battery_current_filtered = 70; notes = FOC_REL_F_FALL | FOC_REL_F_FLOOR;
    for (int p = 0; p < 20; p++) one_pass();
    CHECK(foc_rel.r_q8_8 < 0, "L2: r did not step down again (r %d)", foc_rel.r_q8_8);
    int16_t held = foc_rel.r_q8_8;
    ui8_brake_state = 1; one_pass(); one_pass();
    CHECK(foc_rel.r_q8_8 == held, "L2: the brake with the drive on moved r (%d -> %d)", held, foc_rel.r_q8_8);
    ui8_brake_state = 0;
    // M6: an error state with the PWM on: the battery target 0 freezes r, a target above 0 walks it back
    ui8_m_system_state = 7; ui8_controller_adc_battery_current_target = 0; one_pass(); one_pass();
    CHECK(foc_rel.r_q8_8 == held, "L2 M6: error state, target 0: r moved (%d -> %d)", held, foc_rel.r_q8_8);
    ui8_controller_adc_battery_current_target = 60; one_pass();
    CHECK(foc_rel.r_q8_8 == held + FOC_REL_STEP, "L2 M6: error state, target 60: r %d (want %d, one step back)", foc_rel.r_q8_8, held + FOC_REL_STEP);
    ui8_m_system_state = 0; ui8_controller_adc_battery_current_target = 60;
    ui8_motor_enabled = 0; one_pass();
    CHECK(foc_rel.r_q8_8 == 0, "L2: drive off: r %d (want 0 in that pass)", foc_rel.r_q8_8);
    ui8_motor_enabled = 1; notes = 0; ui8_adc_battery_current_filtered = 30; one_pass();
    int32_t want = sum_now() - foc_rel.r_q8_8; if (want < 0) want = 0;
    CHECK(foc_rel.r_q8_8 == 0 && (ui16_lead_total_q8_8 == (uint16_t) want || want > (int32_t) LEAD_TOTAL_MAX_Q8_8),
          "L2: first pass after a re-enable: r %d, lead %u (want %d)", foc_rel.r_q8_8, ui16_lead_total_q8_8, (int) want);
}

// L3 (start code): foc_act.start is written ONCE, at the decision, and only then can set the session bit. The reset
// reason reads 0 for the first 150 passes (diag_boot not yet run - on the controller it runs about 15 ms after the
// SysTick start [est]), then the power-on value: the start rule's returns before pass 200 are NONE, the decision ARMED;
// the session bit is never set and foc_act.start goes NONE -> ARMED once. With the reason still 0 at the decision:
// RESTART, latched, the bit set (the regulator's own rule, as in 201).
static void l_start(int late)
{
    diag_reset_reason = 0;
    world(0, 0, 0);
    int changes = 0; uint8_t prev = foc_act.start; int bit = 0;
    for (int p = 0; p < 400; p++) {
        if (p == (late ? 250 : 150)) diag_reset_reason = FOC_ACT_START_POR;
        one_pass();
        if (foc_act.start != prev) { changes++; prev = foc_act.start; }
        if (foc_rel.flags & FOC_REL_F_SESSION_OFF) bit = 1;
    }
    if (!late) CHECK(foc_act.start == FOC_ACT_START_ARMED && changes == 1 && !bit,
                     "L3: reason 0 until pass 150: start %u, %d changes, session bit %d (want ARMED, 1, 0)", foc_act.start, changes, bit);
    else CHECK(foc_act.start == FOC_ACT_START_RESTART && changes == 1 && bit,
               "L3: reason 0 at the decision: start %u, %d changes, bit %d (want RESTART latched, 1, 1)", foc_act.start, changes, bit);
}
static void l_start_early(void) { l_start(0); }
static void l_start_late(void) { l_start(1); }

// the world the law's glue cases start from (also the ride's start in glue_rel_off, without the law)
static void tq_world(void)
{
    lead_trim_obs.id_corr = -300; lead_trim_obs.iq_corr = 6000;
    ui16_motor_speed_erps = 120; ui8_motor_enabled = 1; ui8_brake_state = 0;
    ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max; g_riding_mode = 1; ui8_test_mode_flag = 0; foc_rel.flags = 0;
    ui16_g_duty_cycle = 180u << 8; ui16_controller_duty_cycle_ramp_up_step = 486; phase_trip.count = 0;
}
#if TQ_LIM_ON
// ======== M26: the torque law's glue (systick.c tq_lim_pass), DRY
// T1: every input wired to the global it names - each one alone changes the law's state as the rule says
static void tq_on(void)
{
    memset(&tq_lim, 0, sizeof(tq_lim));
    tq_lim.mode = TQ_LIM_MODE_DRY; tq_lim.gain = TQ_LIM_GAIN_DEFAULT; tq_lim.level = TQ_LIM_LEVEL_MAX;
    tq_lim.step = TQ_LIM_NO_LIMIT; tq_lim.since_bind = 255u;
    tq_lim.path = TQ_LIM_PATH_RAMP; tq_lim.ff_k = TQ_LIM_FF_K_DEFAULT; tq_lim.ff_max = TQ_LIM_FF_MAX_DEFAULT;
    tq_lim.thr_half = TQ_LIM_THR_HALF_DEFAULT; tq_lim.thr_rise = TQ_LIM_THR_RISE_DEFAULT; tq_lim.start2 = TQ_LIM_START_TODAY;
    tq_lim_thr_cmd = 0; ui16_adc_throttle = 168; ui8_throttle_min = 46; ui8_throttle_max = 184;
    tq_world();
}
// one pass of the glue: the fresh note and the PLL's filtered speed as update_lead_angle leaves them
static void tq_pass(uint32_t fresh, uint32_t erps_f)
{
    tq_lim_fresh = (uint8_t) fresh;
    i32_pll_velocity_filt_q8_8X1024 = (int32_t) (erps_f * LEAD_TRIM_VEL_PER_ERPS);
    tq_lim_pass();
}
static void l_tq_wiring(void)
{
    memset(&tq_lim, 0, sizeof(tq_lim));                         // M27: the start values at power-on (.bss, then diag_boot)
    CHECK(tq_lim_act_step(&tq_lim) == TQ_LIM_NO_LIMIT && !tq_lim_holding(&tq_lim), "T1: .bss before the boot acts");
    tq_lim_boot();
    CHECK(tq_lim.mode == TQ_LIM_MODE_OFF && tq_lim.level == 900u && tq_lim.gain == 21u && tq_lim.path == TQ_LIM_PATH_RAMP
          && tq_lim.ff_k == 220u && tq_lim.ff_max == 16u && tq_lim.step == TQ_LIM_NO_LIMIT && tq_lim.since_bind == 255u
          && tq_lim.thr_half == 128u && tq_lim.thr_rise == 4u && tq_lim.start2 == 30u && tq_lim_stall == 8u && z_tq_start3 == 0u,
          "T1: start values: mode %u level %u gain %u path %u ff_k %u ff_max %u", tq_lim.mode, tq_lim.level, tq_lim.gain,
          tq_lim.path, tq_lim.ff_k, tq_lim.ff_max);
    tq_on();
    tq_pass(1, 120);
    CHECK((tq_lim.flags & TQ_LIM_F_IN_FORCE) && tq_lim.q == 6000 && tq_lim.step == ((7200 - 6000) * 21) / 512
          && (tq_lim.flags & TQ_LIM_F_BIND) && tq_lim.q_max_erps == 120u,
          "T1: all inputs on: flags %02x, q %d, step %d, q_max at %u erps", tq_lim.flags, tq_lim.q, tq_lim.step, tq_lim.q_max_erps);
    // M28: the lever's inputs - bit 0 of tq_lim_thr_cmd (bit 1 is ebike_app.c's working copy), the reading, min and max
    tq_on(); tq_lim.mode = TQ_LIM_MODE_ACT_SCALED; ui16_adc_throttle = 736;
    tq_lim_thr_cmd = 2u; tq_pass(1, 120);
    CHECK(!(tq_lim.flags & TQ_LIM_F_IN_FORCE) && tq_lim.thr_on == 0u, "T1: the working bit alone puts the lever in command");
    tq_lim_thr_cmd = 1u; tq_pass(1, 120);
    CHECK((tq_lim.flags & TQ_LIM_F_ACT) && tq_lim.thr_on == 1u && tq_lim.thr_dem == 4u && tq_lim.level_used == (900u * 4u) >> 8,
          "T1: the lever in command: flags %02x, thr_on %u, demand %u", tq_lim.flags, tq_lim.thr_on, tq_lim.thr_dem);
    tq_lim.thr_dem = 256; ui16_adc_throttle = 456; tq_lim.thr_half = 96; tq_pass(1, 120);   // half lever, curve 96: 96
    CHECK(tq_lim.thr_dem == 96u, "T1: the reading: demand %u (want 96)", tq_lim.thr_dem);
    tq_lim.thr_dem = 256; ui8_throttle_min = 114; tq_pass(1, 120);                  // the min at 456: position 0
    CHECK(tq_lim.thr_dem == 0u, "T1: the min: demand %u", tq_lim.thr_dem);
    tq_lim.thr_dem = 256; ui8_throttle_min = 46; ui8_throttle_max = 114; tq_pass(1, 120);    // the max at 456: full
    CHECK(tq_lim.thr_dem == 256u, "T1: the max: demand %u", tq_lim.thr_dem);
    ui8_throttle_max = 184;
    tq_on(); tq_lim.mode = TQ_LIM_MODE_ACT; tq_lim_thr_cmd = 1u; ui16_adc_throttle = 736; tq_lim.level = 300; tq_pass(1, 120);
    CHECK(tq_lim.thr_on == 0u, "T1: mode 2 counts the lever");
    static const char *row[] = { "drive disabled", "brake", "duty target under its top", "testing mode", "R's ZONE", "R's ACTIVE",
                                 "hall and filtered speed 300" };
    for (int r = 0; r < 7; r++) {
        tq_on();
        uint32_t ef = 120;
        switch (r) {
        case 0: ui8_motor_enabled = 0; break;
        case 1: ui8_brake_state = 1; break;
        case 2: ui8_controller_duty_cycle_target = (uint8_t) (ui8_pwm_duty_cycle_max - 1u); break;
        case 3: ui8_test_mode_flag = 1; break;
        case 4: foc_rel.flags = FOC_REL_F_ZONE; break;
        case 5: foc_rel.flags = FOC_REL_F_ACTIVE; break;
        case 6: ui16_motor_speed_erps = 300; ef = 300; break;
        }
        tq_pass(1, ef);
        CHECK(!(tq_lim.flags & TQ_LIM_F_IN_FORCE) && tq_lim.step == TQ_LIM_NO_LIMIT && tq_lim.in_force == 0u, "T1: '%s' alone: in force", row[r]);
    }
    for (int m = 0; m < 12; m++) {                              // riding modes: 1 ... 5 only
        tq_on(); g_riding_mode = (uint8_t) m;
        tq_pass(1, 120);
        CHECK(!!(tq_lim.flags & TQ_LIM_F_IN_FORCE) == (m >= 1 && m <= 5), "T1: riding mode %d: in force %d", m, !!(tq_lim.flags & TQ_LIM_F_IN_FORCE));
    }
    tq_on(); ui16_motor_speed_erps = 300; tq_pass(1, 100);  // the speed: the smaller of hall and the argument (filtered)
    CHECK(tq_lim.flags & TQ_LIM_F_IN_FORCE, "T1: hall 300, filtered 100: out");
    tq_on(); ui16_motor_speed_erps = 100; tq_pass(1, 300);
    CHECK(tq_lim.flags & TQ_LIM_F_IN_FORCE, "T1: hall 100, filtered 300: out");
    tq_on(); ui16_motor_speed_erps = 30; tq_pass(1, 30);    // the amplitude below 50 erps, from id_corr and iq_corr
    CHECK(tq_lim.q == 6007 && (tq_lim.flags & TQ_LIM_F_AMP), "T1: amplitude at 30 erps %d (want 6007)", tq_lim.q);
    tq_on(); tq_pass(1, 120); lead_trim_obs.iq_corr = 100; tq_pass(0, 120);    // the fresh argument
    CHECK(tq_lim.q == 6000 && tq_lim.stale == 1u, "T1: not fresh: q %d, stale %u", tq_lim.q, tq_lim.stale);
    tq_on(); ui16_controller_duty_cycle_ramp_up_step = 40; tq_pass(1, 120);         // the ramp-up step (step 49)
    CHECK(!(tq_lim.flags & TQ_LIM_F_BIND), "T1: up-step 40, step 49: binding");
    tq_on(); tq_pass(1, 120); phase_trip.count = 1; tq_pass(1, 120);           // the trip count
    CHECK(tq_lim.trips_in == 1u && tq_lim.trips_bind == 1u, "T1: a trip: in %u, bind %u", tq_lim.trips_in, tq_lim.trips_bind);
}
// T2: update_lead_angle calls the pass once per 200 Hz pass, after R's, with the fresh flag and the filtered speed; mode 0:
// nothing counted
static void l_tq_pass(void)
{
    lead_trim_mode = LEAD_TRIM_MODE_CORRECTED;
    start_passes_to(0);
    tq_on();
    world(120, -800, 6000);
    ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max;
    uint8_t seq0 = tq_lim.seq;
    for (int p = 0; p < 20; p++) one_pass();
    CHECK((uint8_t) (tq_lim.seq - seq0) == 20u, "T2: %u law passes in 20 passes", (uint8_t) (tq_lim.seq - seq0));
    CHECK(tq_lim.q == lead_trim_obs.iq_corr && tq_lim.in_force == 20u && (tq_lim.flags & TQ_LIM_F_IN_FORCE),
          "T2: q %d (iq_corr %d), in force %u", tq_lim.q, lead_trim_obs.iq_corr, tq_lim.in_force);
    // not fresh: the means' counter not at 0 in the pass - the law keeps its step and counts it
    uint16_t stale0 = tq_lim.stale;
    for (int k = 0; k < 5; k++) { ui32_ms_counter++; foc_rec_tick(); ui8_id_iq_counter = 7; update_lead_angle(); }
    CHECK(tq_lim.stale == stale0 + 1u, "T2: a pass without a fresh mean: stale %u (was %u)", tq_lim.stale, stale0);
    // the filtered speed is the argument: hall 300 with the PLL at 100 -> in force (the min); both 300 -> out
    g_erps = 100;
    for (int p = 0; p < 200; p++) { one_pass(); ui16_motor_speed_erps = 300; }
    CHECK(tq_lim.flags & TQ_LIM_F_IN_FORCE, "T2: hall 300, PLL 100: out (flags %02x, filtered %d)", tq_lim.flags, (int) i32_pll_velocity_filt_q8_8X1024);
    g_erps = 300;
    for (int p = 0; p < 200; p++) { one_pass(); ui16_motor_speed_erps = 300; }
    CHECK(!(tq_lim.flags & TQ_LIM_F_IN_FORCE), "T2: hall and PLL 300: in force (flags %02x, filtered %d)", tq_lim.flags, (int) i32_pll_velocity_filt_q8_8X1024);
    // mode 0: nothing counted, nothing computed
    world(120, -800, 6000);
    memset(&tq_lim, 0, sizeof(tq_lim)); tq_lim.since_bind = 255u;
    for (int p = 0; p < 20; p++) one_pass();
    static const uint8_t z[TQ_LIM_RECORD_BYTES];
    CHECK(!memcmp((uint8_t *) &tq_lim + TQ_LIM_RECORD_OFFSET, z, sizeof(z)) && tq_lim.seq == 0u && tq_lim.q == 0,
          "T2: mode 0 counted or computed");
    // M27: the previous speed for the fall: the filtered speed of the last pass, clamped to 255
    tq_on(); tq_pass(1, 150); tq_pass(1, 140);
    CHECK(tq_lim_spd_prev == 140u, "T2: the previous speed %u (want 140)", tq_lim_spd_prev);
    tq_on(); tq_pass(1, 400);
    CHECK(tq_lim_spd_prev == 255u, "T2: the previous speed above 255: %u", tq_lim_spd_prev);
    tq_on(); tq_lim.mode = TQ_LIM_MODE_ACT; tq_lim.path = TQ_LIM_PATH_FF; tq_pass(1, 150); tq_pass(1, 147);    // q 750 = 900 - 150
    CHECK(tq_lim.ff_due == 0u, "T2: feed-forward under the band: %u", tq_lim.ff_due);
    tq_on(); tq_lim.mode = TQ_LIM_MODE_ACT; tq_lim.path = TQ_LIM_PATH_FF; lead_trim_obs.iq_corr = 7000;
    tq_pass(1, 150); tq_lim.ff_passes = 0; tq_pass(1, 148);
    CHECK(tq_lim.ff_due == 2u * 220u && tq_lim.ff_passes == 1u, "T2: feed-forward for a fall of 2: %u", tq_lim.ff_due);
    tq_pass(1, 145);                                        // a fall of 3: 660, bounded to 2 duty steps
    CHECK(tq_lim.ff_due == 512u, "T2: feed-forward bound: %u", tq_lim.ff_due);
}
#endif /* TQ_LIM_ON */
// T3: DRY - mode 1 against mode 0 over the same ride (speed sweeps through the edge and R's zone, currents, brake, field
// weakening, targets): the published lead, field weakening, the regulator's angle, R and the duty identical, ms by ms
// M27: the same ride in mode 2 (path 1 and path 2) for the counters; and mode 0 against the image WITHOUT the law
// (glue_rel_off: systick.c compiled with TQ_LIM_ON 0 writes its trace, this one compares): the mode-0 differential proof
#define TQ_TRACE_MS 6000
typedef struct { uint16_t lead, duty; int32_t fw, act, rel; } tq_trace_t;
static tq_trace_t *tq_trace[5];
#if TQ_LIM_ON
static uint32_t tq_ride_acted[5], tq_ride_ff[5];
#endif
static void tq_ride(int k)
{
    lead_trim_mode = LEAD_TRIM_MODE_CORRECTED;
    start_passes_to(0);
#if TQ_LIM_ON
    tq_on();
    if (k == 0) tq_lim.mode = TQ_LIM_MODE_OFF;
#else
    tq_world();
#endif
#if TQ_LIM_ON
    if (k >= 2) { tq_lim.mode = TQ_LIM_MODE_ACT; tq_lim.path = (uint8_t) ((k == 3) ? TQ_LIM_PATH_FF : TQ_LIM_PATH_RAMP); }
    if (k == 4) { tq_lim.mode = TQ_LIM_MODE_ACT_SCALED; tq_lim.path = TQ_LIM_PATH_FF; }    // M28: the torque throttle
#endif
    uint32_t r = 777u;
    for (int ms = 0; ms < TQ_TRACE_MS; ms++) {
        if ((ms % 5) == 0) {
            int erps = (ms < 3000) ? ms / 10 : (6000 - ms) / 10;            // 0 ... 300 ... 0
            r = r * 1664525u + 1013904223u;
            world(erps, -1500 + (int) ((r >> 8) % 3000u), (int) ((r >> 12) % 12000u) - 1000);
            ui8_controller_duty_cycle_target = ((r >> 20) & 7u) ? ui8_pwm_duty_cycle_max : 100u;
            ui8_controller_adc_battery_current_target = (uint8_t) (40u + ((r >> 24) % 40u));
            ui8_adc_battery_current_filtered = (uint8_t) (30u + ((r >> 16) % 50u));
            ui8_field_weakening_enabled = (r >> 28) & 1u;
            ui8_brake_state = ((r >> 29) & 7u) == 0u;
            notes = (uint8_t) (((r >> 4) & 1u) ? (FOC_REL_F_FALL | FOC_REL_F_FLOOR) : 0u);
            ui16_g_duty_cycle = (uint16_t) ((200u + ((r >> 10) % 55u)) << 8);
            ui16_adc_throttle = (uint16_t) (150u + ((r >> 3) % 600u));     // M28: the lever (every ride: mode 0 must ignore it)
#if TQ_LIM_ON
            tq_lim_thr_cmd = (uint8_t) ((((r >> 14) & 7u) != 0u) ? 1u : 0u) | (uint8_t) (((r >> 17) & 1u) << 1);
#endif
        }
        foc_rel.flags |= notes;
        one_ms();
        ui16_adc_motor_phase_current = 100; ui16_adc_voltage = 560; ui16_adc_voltage_cut_off = 400;
        update_duty_cycle();
        tq_trace[k][ms].lead = ui16_lead_total_q8_8; tq_trace[k][ms].duty = ui16_g_duty_cycle;
        tq_trace[k][ms].fw = fw_lead_offset_q8_8; tq_trace[k][ms].act = foc_act.delta_q8_8; tq_trace[k][ms].rel = foc_rel.r_q8_8;
    }
#if TQ_LIM_ON
    if (k == 1) CHECK(tq_lim.in_force > 100u && tq_lim.bind > 10u && tq_lim.over_0 > 10u,
                      "T3: the dry law did not run (in force %u, bind %u)", tq_lim.in_force, tq_lim.bind);
    if (k <= 1) CHECK(tq_lim.acted == 0u && tq_lim.ff_passes == 0u, "T3: mode %d acted (%u ms, ff %u)", k, tq_lim.acted, tq_lim.ff_passes);
    if (k >= 2) CHECK(tq_lim.acted > 50u, "T4: mode %d did not act (%u ms)", (k == 4) ? 3 : 2, tq_lim.acted);
    if (k == 4) CHECK(tq_lim.thr_on > 500u && tq_lim.ff_passes > 5u, "T4: mode 3: the lever in command %u passes, ff %u",
                      tq_lim.thr_on, tq_lim.ff_passes);
    if (k != 4) CHECK(tq_lim.thr_on == 0u && tq_lim.thr_dem == 0u, "T4: mode %d counted the lever", k);
    if (k == 2) CHECK(tq_lim.ff_passes == 0u, "T4: path 1 fed forward (%u passes)", tq_lim.ff_passes);
    if (k == 3) CHECK(tq_lim.ff_passes > 5u, "T4: path 2 never fed forward (%u passes)", tq_lim.ff_passes);
    tq_ride_acted[k] = tq_lim.acted; tq_ride_ff[k] = tq_lim.ff_passes;
#endif
}
static void l_tq_ride0(void) { tq_ride(0); }
static void l_tq_ride1(void) { tq_ride(1); }
static void l_tq_ride2(void) { tq_ride(2); }
static void l_tq_ride3(void) { tq_ride(3); }
static void l_tq_ride4(void) { tq_ride(4); }

#if TQ_LIM_ON
// T5 (M27): update_duty_cycle with the law acting, from a fixed state, against the rule - every reason x the cuts x the
// law's step (down / up / zero / none) x the feed-forward's duty; and the law never raises the duty against mode 0
static void set_law(int32_t step, uint32_t ff)
{
    memset(&tq_lim, 0, sizeof(tq_lim));
    tq_lim.mode = TQ_LIM_MODE_ACT; tq_lim.path = TQ_LIM_PATH_FF; tq_lim.start2 = TQ_LIM_START_TODAY;      // (power-on)
    if (step != TQ_LIM_NO_LIMIT) tq_lim.flags = TQ_LIM_F_IN_FORCE | TQ_LIM_F_ACT;
    tq_lim.step = (int16_t) step; tq_lim.ff_due = (uint16_t) ff;
}
static unsigned t5_cases, t5_acted;
static void l_tq_duty(void)
{
    static const int32_t steps[] = { -32767, -5000, -243, -242, -30, -1, 0, 1, 100, 242, 243, 5000, TQ_LIM_NO_LIMIT };
    static const uint32_t ffs[] = { 0, 300, 1024 };
    const uint16_t duties[] = { 60000u, 48640u, 30000u, 7000u, 500u, 0u };
    const uint32_t rd = ((((uint32_t) PWM_CYCLES_SECOND) / 1000u) << 8) / 20u;     // the run's ramp steps (inverse 20)
    for (uint32_t bits = 0; bits < 256u; bits++) {
        why_t w = { bits & 1u, (bits >> 1) & 1u, (bits >> 2) & 1u, (bits >> 3) & 1u, (bits >> 4) & 1u, (bits >> 5) & 1u, (bits >> 6) & 1u, (bits >> 7) & 1u };
        if (w.zero && (w.duty_target_low || w.batt_target_low)) continue;
        for (unsigned d = 0; d < sizeof(duties) / sizeof(duties[0]); d++) {
            if (w.duty_target_low && duties[d] < (11u << 8)) continue;
            for (unsigned si = 0; si < sizeof(steps) / sizeof(steps[0]); si++) {
                for (unsigned fi = 0; fi < sizeof(ffs) / sizeof(ffs[0]); fi++) {
                    uint8_t n0, n1, n2;
                    int32_t st = steps[si]; uint32_t ff = ffs[fi];
                    set_law(TQ_LIM_NO_LIMIT, 0); uint16_t base = run(&w, duties[d], 0, 0, &n0);
                    uint16_t d_ff = (uint16_t) ((duties[d] > ff) ? duties[d] - ff : 0u);
                    set_law(TQ_LIM_NO_LIMIT, 0); uint16_t base_ff = run(&w, d_ff, 0, 0, &n0);    // mode 0 from the duty after ff
                    set_law(st, ff); uint16_t law = run(&w, duties[d], 0, 0, &n1);
                    uint32_t acted = tq_lim.acted, ff_left = tq_lim.ff_due;
                    t5_cases++; t5_acted += acted;
                    uint32_t other = w.duty_target_low || w.batt_target_low || w.zero || w.phase_high || w.volt_low || w.brake || w.overshoot;
                    CHECK(law <= base || w.limit, "T5: THE LAW RAISED THE DUTY: bits %02x duty %u step %d ff %u: %u > %u", bits, duties[d], st, ff, law, base);
                    if (w.limit) {                                  // the 1/8 cut returns before the law: as mode 0, ff kept
                        CHECK(law == base && ff_left == ff && acted == 0u, "T5: the 1/8 cut: bits %02x %u vs %u", bits, law, base);
                        continue;
                    }
                    CHECK(ff_left == 0u, "T5: the feed-forward's duty not taken (%u left)", ff_left);
                    uint32_t want, want_acted = 0;
                    if (st == TQ_LIM_NO_LIMIT || (other && st < 0)) want = base_ff;      // the law silent, or beside another reason
                    else if (st < 0) {                                                      // alone: min(today, -step)
                        uint32_t dn = ((uint32_t) -st < rd) ? (uint32_t) -st : rd;
                        want = (d_ff > dn) ? d_ff - dn : 0u; want_acted = 1;
                    } else if (other) want = base_ff;
                    else {                                                                  // ramp-up: min(up, step); 0: none
                        uint32_t up = ((uint32_t) st < rd) ? (uint32_t) st : rd;
                        want_acted = ((uint32_t) st < rd);
                        if (!up) want = d_ff;
                        else { want = d_ff + up; if (want < (PWM_DUTY_CYCLE_STARTUP << 8)) want = PWM_DUTY_CYCLE_STARTUP << 8;
                               if (want > ((uint32_t) ui8_pwm_duty_cycle_max << 8)) want = (uint32_t) ui8_pwm_duty_cycle_max << 8; }
                    }
                    CHECK(law == want && acted == want_acted, "T5: bits %02x duty %u step %d ff %u: %u (want %u), acted %u (want %u)",
                          bits, duties[d], st, ff, law, want, acted, want_acted);
                    // R's floor is not entered for the law's reason alone - even with R's zone set
                    if (st < 0 && !other) {
                        set_law(st, 0); run(&w, duties[d], 1, 0, &n2);
                        CHECK(n2 == 0u, "T5: R's floor entered for the law's reason alone (bits %02x, notes %02x)", bits, n2);
                    }
                }
            }
        }
    }
}
// T6 (M27): field weakening's growth and the regulator's give-back wait while the law binds in mode 2, not in mode 1
static void l_tq_fw(int mode)
{
    lead_trim_mode = LEAD_TRIM_MODE_CORRECTED;
    start_passes_to(0);
    tq_on(); tq_lim.mode = (uint8_t) mode;
    world(200, -300, 6000);                         // 200 erps: in the taper (180 ... 280), below the edge; q 750: binds
    ui8_field_weakening_enabled = 1; ui16_g_duty_cycle = 252u << 8;
    ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max; ui8_controller_adc_battery_current_target = 60;
    ui8_adc_battery_current_filtered = 30;
    int wants = 0;
    for (int p = 0; p < 40; p++) { one_pass(); ui16_g_duty_cycle = 252u << 8; wants += last_in.fw_wants; }
    if (mode == TQ_LIM_MODE_DRY) CHECK(fw_lead_offset_q8_8 > 0 && wants > 30 && (tq_lim.flags & TQ_LIM_F_BIND),
                                       "T6: mode 1: field weakening did not grow (%d) or give-back not wanted (%d)", (int) fw_lead_offset_q8_8, wants);
    else CHECK(fw_lead_offset_q8_8 == 0 && wants <= 1 && tq_lim_holding(&tq_lim),
               "T6: mode 2 binding: field weakening grew to %d, give-back wanted in %d passes", (int) fw_lead_offset_q8_8, wants);
    // the law stops binding (q low: step >= the up-step): growth resumes
    if (mode == TQ_LIM_MODE_ACT) {
        world(200, -300, -2000); ui8_field_weakening_enabled = 1; ui16_controller_duty_cycle_ramp_up_step = 30;
        ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max;
        for (int p = 0; p < 40; p++) { one_pass(); ui16_g_duty_cycle = 252u << 8; }
        CHECK(fw_lead_offset_q8_8 > 0 && !tq_lim_holding(&tq_lim), "T6: mode 2 not binding: field weakening held (%d, flags %02x)",
              (int) fw_lead_offset_q8_8, tq_lim.flags);
    }
}
// T7 (M28): the start value in update_duty_cycle - today's 30 unless the pass lowered it (mode 3 under 500 counts); none in
// a ms in which the law sets the up-step; never above mode 0's duty
// T7 (M29, review M1 / M2 of M28): the start value per ms - none in mode 3 with the lever's bit 0, mode 2's setting
// start2 (0 ... 30), today's 30 in every other case; from the mode byte, the bit and the setting alone (whatever the pass
// left), and never a duty above mode 0's
static void l_tq_start(void)
{
    why_t w = { 0, 0, 0, 0, 0, 0, 0, 0 };
    uint8_t n;
    const uint32_t up = ((((uint32_t) PWM_CYCLES_SECOND) / 1000u) << 8) / 20u;     // run(): inverse 20
    static const struct { uint8_t mode, cmd; int32_t step; uint16_t duty; uint32_t want; uint8_t s2; } c[] = {
        { 3, 1, TQ_LIM_NO_LIMIT, 0, 0 },     { 3, 3, TQ_LIM_NO_LIMIT, 0, 0 },     // mode 3, the lever: no start value
        { 3, 1, 5000, 0, 0 },                { 3, 1, 100, 0, 100u },              // (the law's up-step or today's)
        { 3, 1, TQ_LIM_NO_LIMIT, 1000, 0 }, { 3, 1, 0, 0, 0 },
        { 3, 0, TQ_LIM_NO_LIMIT, 0, 30u << 8 }, { 3, 2, TQ_LIM_NO_LIMIT, 0, 30u << 8 },   // bit 1 alone is not a command
        { 2, 1, TQ_LIM_NO_LIMIT, 0, 30u << 8 }, { 2, 1, 100, 0, 30u << 8 }, { 1, 1, TQ_LIM_NO_LIMIT, 0, 30u << 8 },
        { 0, 1, TQ_LIM_NO_LIMIT, 0, 30u << 8 }, { 4, 1, TQ_LIM_NO_LIMIT, 0, 30u << 8 }, { 255, 1, TQ_LIM_NO_LIMIT, 0, 30u << 8 },
        { 3, 1, TQ_LIM_NO_LIMIT, 10000, 10000u }, { 0, 0, TQ_LIM_NO_LIMIT, 10000, 10000u },
        { 2, 0, TQ_LIM_NO_LIMIT, 0, 18u << 8, 18 }, { 2, 0, 5000, 0, 12u << 8, 12 }, { 2, 0, TQ_LIM_NO_LIMIT, 0, 30u << 8, 200 },
        { 3, 0, TQ_LIM_NO_LIMIT, 0, 30u << 8, 0 }, { 1, 0, TQ_LIM_NO_LIMIT, 0, 30u << 8, 0 } };     // start2 only in mode 2
    for (unsigned i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        set_law(c[i].step, 0); tq_lim.mode = c[i].mode; tq_lim_thr_cmd = c[i].cmd;
        if (i >= 16u) tq_lim.start2 = c[i].s2;
        uint16_t d = run(&w, c[i].duty, 0, 0, &n);
        uint32_t want = c[i].want;
        if (want == 0u && c[i].step == TQ_LIM_NO_LIMIT) want = c[i].duty + up;   // (no start value: today's up-step from 0)
        if (want == 0u && c[i].step == 5000) want = c[i].duty + up;
        if (c[i].duty == 10000u) want = c[i].duty + up;
        CHECK(d == want, "T7: start row %u: duty %u (want %u)", i, d, (unsigned) want);
    }
    // M29 (S2, m6): mode 3's start3 (bounded 18), and 30 outside the riding modes 1 ... 5 / in the testing mode
    static const struct { uint8_t mode, cmd, s3, s2, rm, test; uint32_t want; } c2[] = {
        { 3, 1, 12, 30, 1, 0, 12u << 8 }, { 3, 1, 18, 30, 5, 0, 18u << 8 }, { 3, 1, 19, 30, 1, 0, 18u << 8 },
        { 3, 1, 255, 30, 1, 0, 18u << 8 }, { 3, 0, 12, 30, 1, 0, 30u << 8 }, { 2, 1, 12, 18, 1, 0, 18u << 8 },
        { 3, 1, 12, 30, 7, 0, 30u << 8 }, { 3, 1, 12, 30, 6, 0, 30u << 8 }, { 3, 1, 12, 30, 0, 0, 30u << 8 },
        { 2, 0, 0, 18, 7, 0, 30u << 8 }, { 2, 0, 0, 18, 6, 0, 30u << 8 }, { 2, 0, 0, 0, 8, 0, 30u << 8 },
        { 2, 0, 0, 18, 1, 1, 30u << 8 }, { 3, 1, 12, 30, 1, 1, 30u << 8 }, { 2, 0, 0, 18, 5, 0, 18u << 8 } };
    for (unsigned i = 0; i < sizeof(c2) / sizeof(c2[0]); i++) {
        set_law(TQ_LIM_NO_LIMIT, 0); tq_lim.mode = c2[i].mode; tq_lim_thr_cmd = c2[i].cmd; tq_lim.start2 = c2[i].s2;
        z_tq_start3 = c2[i].s3; g_riding_mode = c2[i].rm; ui8_test_mode_flag = c2[i].test;
        uint16_t d = run(&w, 0, 0, 0, &n);
        CHECK(d == c2[i].want, "T7 (M29 S2 / m6): row %u: duty %u (want %u)", i, d, (unsigned) c2[i].want);
    }
    z_tq_start3 = 0; g_riding_mode = 1; ui8_test_mode_flag = 0;
    long bad = 0, cases = 0;                                        // never above mode 0, over the T5 grid of steps and duties
    static const int32_t steps[] = { -500, -1, 0, 1, 100, 242, 243, 5000, TQ_LIM_NO_LIMIT };
    static const uint8_t modes[] = { 0, 1, 2, 3, 4, 255 };
    static const uint8_t s2s[] = { 0, 18, 30, 255 };
    for (uint32_t bits = 0; bits < 256u; bits++) {
        why_t v = { bits & 1u, (bits >> 1) & 1u, (bits >> 2) & 1u, (bits >> 3) & 1u, (bits >> 4) & 1u, (bits >> 5) & 1u, (bits >> 6) & 1u, (bits >> 7) & 1u };
        if (v.zero && (v.duty_target_low || v.batt_target_low)) continue;
        for (uint32_t duty = 0; duty < 65000u; duty += 1237u) {
            if (v.duty_target_low && duty < (11u << 8)) continue;
            set_law(TQ_LIM_NO_LIMIT, 0); tq_lim.mode = 0; tq_lim_thr_cmd = 0; uint16_t base = run(&v, (uint16_t) duty, 0, 0, &n);
            for (unsigned si = 0; si < sizeof(steps) / sizeof(steps[0]); si++)
                for (unsigned mi = 0; mi < sizeof(modes); mi++)
                    for (uint32_t cmd = 0; cmd < 16u; cmd++) {
                        set_law(steps[si], 0); tq_lim.mode = modes[mi]; tq_lim_thr_cmd = (uint8_t) (cmd & 3u);
                        tq_lim.start2 = s2s[(cmd >> 1) & 3u];
                        z_tq_start3 = (cmd & 8u) ? 255u : 18u;      // (M29 S2: the largest start3 as read)
                        uint16_t d = run(&v, (uint16_t) duty, 0, 0, &n);
                        cases++;
                        if (d > base && !v.limit) bad++;
                    }
        }
    }
    tq_lim_thr_cmd = 0; z_tq_start3 = 0;
    CHECK(bad == 0, "T7: the start rule raised the duty above mode 0's in %ld of %ld cases", bad, cases);
    printf("glue_rel_test: M29 the start value - mode 3 with the lever's bit 0 start3 (0 ... 18, 0 at power-on), mode 2 start2"
           " (0 ... 30), 30 otherwise and outside the riding modes 1 ... 5 / in the testing mode (every mode byte, bit 1 alone not a"
           " command); %ld cases over every reason, never above mode 0's duty\n", cases);
}
// T9 (M29, review M1 / M2 of M28): a start from rest at a held wheel in mode 3, closed loop, through the real order -
// ebike_app.c's 25 ms cycle (the lever's bit committed, then the targets, 0 while the motor is off, then the enable at the
// cycle's end; the targets reach the duty controller in the next cycle), SysTick's order (the pass, every 5th ms, before
// update_duty_cycle), the cycle's phase against the passes (all 25), the mean of the current 1 or 2 passes late, a plant
// of 30 / 46 / 60 counts per duty step (first order, 4 ms). Nothing set by hand between the ms.
// Pass: the duty never rises by more than the up-step in a ms (no start jump, no jump back up = no cycling); q never above
// the level + 150 counts, or 600 when that is higher (small levels: the law's transient, below); from 1.2 s within the
// level - 150 ... + 150 (it holds).
// Mode 0 in the same run jumps to 30. The overshoot over the level is printed (M29 review m1: until then every run but the
// first ran with tq_on()'s up-step 486, not the throttle's 19 - the "219 ... 471 counts" of the first M29 report were that).
// The plant has no dead time unless t9_dead is set (the study of mode 3's start3 below: 18 duty steps); a duty jump to the
// start value itself (start3) is not counted as a jump.
static uint32_t t9_level, t9_start2 = TQ_LIM_START_TODAY, t9_dead = 0;
typedef struct { uint32_t jumps, q_peak, q_lo_after, q_hi_after, duty_max, first_ms; } t9_out_t;
static t9_out_t t9_run(uint32_t mode, uint32_t lever_raw, uint32_t phase, uint32_t lag, uint32_t gain)
{
    t9_out_t o = { 0, 0, 0xFFFFFFFFu, 0, 0, 0 };
    tq_on(); tq_lim.mode = (uint8_t) mode; tq_lim.path = TQ_LIM_PATH_RAMP; tq_lim.start2 = (uint8_t) t9_start2;
    if (t9_level) tq_lim.level = (uint16_t) t9_level;
    ui8_motor_enabled = 0; ui8_controller_duty_cycle_target = 0; ui8_controller_adc_battery_current_target = 0;
    ui16_g_duty_cycle = 0; ui16_motor_speed_erps = 0; i32_pll_velocity_filt_q8_8X1024 = 0; foc_rel.flags = 0;
    ui16_adc_throttle = (uint16_t) lever_raw; tq_lim_thr_cmd = 0;
    ui8_controller_duty_cycle_ramp_up_inverse_step = THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;     // 244: wheel 0
    ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;      // 73
    ui8_controller_duty_cycle_ramp_up_inverse_step_prev = 0;      // (M29 review m1: the steps recomputed in every run)
    ui8_controller_duty_cycle_ramp_down_inverse_step_prev = 0;
    ui16_adc_voltage = 700; ui16_adc_voltage_cut_off = 500; ui16_adc_motor_phase_current_max = 187;
    ui8_adc_battery_current_max = 143; ui8_overshoot_ref_cap = 143; ui32_adc_battery_current_15b = 0;
    ui8_adc_battery_current_filtered = 1; ui16_adc_motor_phase_current = 10;
    duty_limit_active = false; fault_phase_current_peak = false; fault_idc_fast = false;
    double q = 0.0, win = 0.0, mean[3] = { 0, 0, 0 };
    uint32_t level_end = 0;
    uint16_t prev = 0;
    for (uint32_t ms = 0; ms < 1500u; ms++) {
        if (((ms + phase) % 25u) == 0u) {   // ebike_app.c's cycle: the lever pulled from the first one
            tq_lim_thr_cmd = 1u;            // (bit 1 -> bit 0 in one store before the targets: disassembly, M28)
            if (ui8_motor_enabled) {
                ui8_controller_duty_cycle_target = ui8_pwm_duty_cycle_max;
                ui8_controller_adc_battery_current_target = 100;
            }
            if (!ui8_motor_enabled) { ui8_motor_enabled = 1; }      // the enable, last in the cycle
        }
        t_ramp_up_delay = 0;
        if ((ms % 5u) == 0u) {              // the pass: the mean of the current `lag` passes late
            mean[2] = mean[1]; mean[1] = mean[0]; mean[0] = win / 5.0; win = 0.0;
            lead_trim_obs.iq_corr = (int16_t) (mean[lag - 1u] * 8.0);
            lead_trim_obs.id_corr = 0;
            tq_pass(1, 0);
        }
        uint16_t before = ui16_g_duty_cycle;
        update_duty_cycle();
        uint32_t s3 = (z_tq_start3 < 18u) ? z_tq_start3 : 18u;
        if ((ui16_g_duty_cycle > before + ui16_controller_duty_cycle_ramp_up_step)
                && !((mode == TQ_LIM_MODE_ACT_SCALED) && s3 && (ui16_g_duty_cycle == (s3 << 8)))) o.jumps++;
        if (ui16_g_duty_cycle > o.duty_max) o.duty_max = ui16_g_duty_cycle;
        double drive = ui16_g_duty_cycle / 256.0 - (double) t9_dead;
        if (drive < 0.0) drive = 0.0;
        q += ((double) gain * drive - q) / 4.0;                                 // held wheel: no back-EMF
        if (!o.first_ms && q > 20.0) o.first_ms = ms;
        win += q;
        if (q > o.q_peak) o.q_peak = (uint32_t) q;
        if (ms >= 1200u) {                  // (the demand reaches full in 320 ms: the hold is judged at its end)
            if (q < o.q_lo_after) o.q_lo_after = (uint32_t) q;
            if (q > o.q_hi_after) o.q_hi_after = (uint32_t) q;
        }
        prev = ui16_g_duty_cycle;
    }
    (void) prev; (void) level_end;
    return o;
}
// T9b (M29, the hub's ruling S2): mode 3 with the inverter's dead time in the plant (18 duty steps: no current under it)
// and start3 0 / 12 / 14 / 18 (19 reads 18): no jump past the start value, q never above max(level + 150, 600), holds;
// the time to the first current (q over 20 counts) printed for each start3
static void l_tq_start_dead(void)
{
    static const uint16_t raws[] = { 216, 320, 456, 736 };
    static const uint32_t gains[] = { 23, 30, 46, 60 };
    static const uint8_t s3s[] = { 0, 12, 14, 18, 19 };
    unsigned bad = 0, runs = 0;
    t9_dead = 18;
    printf("glue_rel_test: M29 T9b mode 3 with an 18-step dead time (lever 216 / 320 / 456 / 736 x 25 phases x lag 1 / 2 x gains"
           " 23 / 30 / 46 / 60), first current at (ms):");
    for (unsigned k = 0; k < sizeof(s3s); k++) {
        z_tq_start3 = s3s[k];
        uint32_t fmin = 0xFFFFFFFFu, fmax = 0, over = 0;
        for (unsigned li = 0; li < 4u; li++)
            for (uint32_t ph = 0; ph < 25u; ph++)
                for (uint32_t lag = 1; lag <= 2u; lag++)
                    for (unsigned gi = 0; gi < 4u; gi++) {
                        t9_out_t o = t9_run(TQ_LIM_MODE_ACT_SCALED, raws[li], ph, lag, gains[gi]);
                        uint32_t level = tq_lim.level_used;
                        runs++;
                        int ok = (o.jumps == 0u) && (o.q_peak <= ((level + 150u > 600u) ? level + 150u : 600u))
                                 && (o.q_lo_after + 150u >= level) && (o.q_hi_after <= level + 150u)
                                 && (o.duty_max >= (((s3s[k] < 18u) ? s3s[k] : 18u) << 8));
                        if (!ok) { bad++; if (bad <= 4u) printf("\n  T9b start3 %u lever %u phase %u lag %u gain %u: jumps %u peak %u level %u hold %u ... %u",
                                                                  s3s[k], raws[li], ph, lag, gains[gi], o.jumps, o.q_peak, level, o.q_lo_after, o.q_hi_after); }
                        if (o.first_ms && o.first_ms < fmin) fmin = o.first_ms;
                        if (o.first_ms > fmax) fmax = o.first_ms;
                        if (o.q_peak > level && o.q_peak - level > over) over = o.q_peak - level;
                    }
        printf(" start3 %u: %u ... %u (q at most %u over the level);", s3s[k], fmin, fmax, over);
    }
    printf("\n");
    z_tq_start3 = 0; t9_dead = 0;
    CHECK(bad == 0, "T9b: %u of %u starts with the dead time failed", bad, runs);
}
static void l_tq_start_closed(void)
{
    static const struct { uint16_t raw; const char *name; } lv[] = { { 320, "25 %" }, { 456, "50 %" }, { 592, "75 %" }, { 736, "100 %" } };
    static const uint32_t gains[] = { 23, 30, 46, 60 };     // 23: measured on 245 (hub, 2026-12-06, held wheel, level 900)
    unsigned runs = 0, bad = 0;
    uint32_t worst_peak_over = 0, worst_jumps = 0;
    for (unsigned li = 0; li < 4u; li++)
        for (uint32_t ph = 0; ph < 25u; ph++)
            for (uint32_t lag = 1; lag <= 2u; lag++)
                for (unsigned gi = 0; gi < 4u; gi++) {
                    t9_out_t o = t9_run(TQ_LIM_MODE_ACT_SCALED, lv[li].raw, ph, lag, gains[gi]);
                    uint32_t level = tq_lim.level_used;
                    runs++;
                    int ok = (o.jumps == 0u) && (o.q_peak <= ((level + 150u > 600u) ? level + 150u : 600u))
                             && (o.q_lo_after + 150u >= level) && (o.q_hi_after <= level + 150u);
                    if (!ok) {
                        bad++;
                        if (bad <= 4u) printf("  T9 %s, phase %u, lag %u, gain %u: jumps %u, q peak %u (level %u), after 1.2 s %u ... %u\n",
                                              lv[li].name, ph, lag, gains[gi], o.jumps, o.q_peak, level, o.q_lo_after, o.q_hi_after);
                    }
                    if (o.q_peak > level && o.q_peak - level > worst_peak_over) worst_peak_over = o.q_peak - level;
                    if (o.jumps > worst_jumps) worst_jumps = o.jumps;
                }
    CHECK(bad == 0, "T9: %u of %u starts from rest in mode 3 failed", bad, runs);
    // mode 2 (level 900, the lever's demand not used): start2 0 = no jump in any run; 30 (power-on) = today's jump
    uint32_t m2_jumps0 = 0, m2_peak0 = 0, m2_peak0_lo = 0, m2_peak30 = 0, m2_jumps30 = 0;   // (lo: gains 23 / 30)
    for (uint32_t ph = 0; ph < 25u; ph++)
        for (uint32_t lag = 1; lag <= 2u; lag++)
            for (unsigned gi = 0; gi < 4u; gi++) {
                t9_start2 = 0; t9_out_t a = t9_run(TQ_LIM_MODE_ACT, 736, ph, lag, gains[gi]);
                t9_start2 = 30; t9_out_t b = t9_run(TQ_LIM_MODE_ACT, 736, ph, lag, gains[gi]);
                m2_jumps0 += a.jumps; if (a.q_peak > m2_peak0) m2_peak0 = a.q_peak;
                if (gains[gi] <= 30u && a.q_peak > m2_peak0_lo) m2_peak0_lo = a.q_peak;
                m2_jumps30 += b.jumps; if (b.q_peak > m2_peak30) m2_peak30 = b.q_peak;
            }
    t9_start2 = TQ_LIM_START_TODAY;
    // (no jump at any gain; the peak bounded at the stand's stop line for the gains near the measured 23 - at 46 / 60 with 2
    // passes of lag the law's own transient reaches 1110 / 1291, printed)
    CHECK(m2_jumps0 == 0u && m2_peak0_lo <= 1050u, "T9: mode 2 with start2 0: %u jumps, q peak %u (gains 23 / 30)", m2_jumps0, m2_peak0_lo);
    CHECK(m2_jumps30 >= 200u, "T9: mode 2 with start2 30 did not jump (%u)", m2_jumps30);
    // the same start in mode 0: the jump to 30 the review measured (the test sees what M1 was)
    t9_out_t z = t9_run(TQ_LIM_MODE_OFF, 320, 0, 1, 46);
    CHECK(z.jumps >= 1u && z.duty_max >= (30u << 8), "T9: mode 0 did not jump to 30 (jumps %u, duty max %u)", z.jumps, z.duty_max);
    printf("glue_rel_test: M29 T9 %u starts from rest, held wheel, mode 3 (lever 25 / 50 / 75 / 100 %% x 25 phases of the 25 ms cycle"
           " x lag 1 / 2 passes x 23 / 30 / 46 / 60 counts per duty step; the throttle's up-step 19, no dead time): no jump (largest %u),"
           " q at most %u over the level, never above max(level + 150, 600), holds;"
           " mode 0 in the same run: duty to 30 at once, q peak %u; mode 2 (level 900, 200 runs) start2 0: no jump, q peak %u"
           " (%u at gains 23 / 30);"
           " start2 30 (power-on): %u jumps, q peak %u\n", runs, worst_jumps, worst_peak_over, z.q_peak, m2_peak0, m2_peak0_lo, m2_jumps30, m2_peak30);
}
static void l_grade(void)
{   // M29 item 6 (DRY): every combination of the cut reasons, the phase estimate over (300 against 187) or not, gains
    // 0 / 8 / 16 / 255, 49 / 50 / 250 erps, R's zone / active: the duty is that of gain 0, and the record is the rule's on
    // the step TAKEN (the duty before the step, after the 1/8 cut, less the duty after it)
    long bad = 0, acted = 0;
    static const uint16_t er[3] = { 49, 50, 250 };
    static const uint8_t gn[4] = { 0, 8, 16, 255 };
    for (uint32_t m = 0; m < 512u; m++) {
        why_t w = { m & 1u, (m >> 1) & 1u, (m >> 2) & 1u, (m >> 3) & 1u, (m >> 4) & 1u, (m >> 5) & 1u, 0, (m >> 6) & 1u };
        uint32_t zone = (m >> 7) & 1u, active = (m >> 8) & 1u;
        for (int e = 0; e < 3; e++) for (int k = 0; k < 4; k++) {
            uint8_t nt;
            g_run_erps = er[e];
            memset(&z_tq_grade, 0, sizeof(z_tq_grade));
            uint16_t d0 = run(&w, 200u << 8, zone, active, &nt);
            tq_grade_t g0 = z_tq_grade;
            memset(&z_tq_grade, 0, sizeof(z_tq_grade)); z_tq_grade.gain = gn[k];
            uint16_t d1 = run(&w, 200u << 8, zone, active, &nt);
            if (d1 != d0) bad++;
            uint32_t before = w.overshoot ? (200u << 8) - ((200u << 8) >> 3) : (200u << 8);
            uint32_t taken = (before > d0) ? before - d0 : 0u;
            uint32_t acts = w.phase_high && (er[e] >= 50u);
            if (!acts) { if (g0.ms_over || z_tq_grade.ms_over || z_tq_grade.step_max) bad++; continue; }
            acted++;
            uint32_t g = (gn[k] > 16u) ? 16u : gn[k];
            uint32_t want = taken + g * 113u, cap = (taken > 540u) ? taken : 540u;
            if (want > cap) want = cap;
            if (g0.ms_over != 1u || g0.over_max != 113u || g0.step_max != taken || taken == 0u) bad++;
            if (z_tq_grade.ms_over != 1u || z_tq_grade.over_max != 113u || z_tq_grade.step_max != want) bad++;
        }
    }
    g_run_erps = 250;
    CHECK(bad == 0, "M29 item 6: the graded ramp-down's hook: %ld wrong (%ld acting cases)", bad, acted);
    printf("glue_rel_test: M29 item 6 - update_duty_cycle with the graded phase-estimate record (DRY): the duty of gain 0 at"
           " every gain, every cut reason x R's zone / active x 49 / 50 / 250 erps; its record on the step taken (%ld acting cases)\n", acted);
}

// T8 (M28, hub question on the second analysis of 2026-12-06): the feed-forward's duty is never handed over into R's
// zone, R's ACTIVE, above the edge, or out of command (mode 3): the pass that leaves force writes 0, and a duty left over
// by a ms that returned first (the 1/8 cut) does not survive the next pass
static void l_tq_ff_out(void)
{
    static const char *why[] = { "R's ZONE", "R's ACTIVE", "above the edge (300 erps)", "the lever out of command (mode 3)",
                                 "the brake", "mode 0" };
    for (int k = 0; k < 6; k++) {
        for (int left = 0; left < 2; left++) {
            tq_on(); tq_lim.mode = (uint8_t) ((k == 3) ? TQ_LIM_MODE_ACT_SCALED : TQ_LIM_MODE_ACT); tq_lim.path = TQ_LIM_PATH_FF;
            tq_lim_thr_cmd = 1u; ui16_adc_throttle = 736; tq_lim.thr_dem = 256;
            lead_trim_obs.iq_corr = 7600;                       // q 950: over the level, binds
            tq_pass(1, 150); tq_pass(1, 148);                   // a fall of 2: 440 handed over
            CHECK(tq_lim.ff_due == 440u, "T8 %s: the set-up handed over %u", why[k], tq_lim.ff_due);
            if (left) {                                         // a ms that returns first (the 1/8 cut) leaves it
                why_t w = { 0, 0, 0, 0, 0, 0, 1, 0 }; uint8_t n;       // (limit: the 1/8 cut)
                set_law(TQ_LIM_NO_LIMIT, 0); tq_lim.ff_due = 440u; tq_lim.mode = TQ_LIM_MODE_ACT; tq_lim.path = TQ_LIM_PATH_FF;
                run(&w, 50000u, 0, 0, &n);
                CHECK(tq_lim.ff_due == 440u, "T8: the 1/8 cut took the feed-forward");
                tq_lim.mode = (uint8_t) ((k == 3) ? TQ_LIM_MODE_ACT_SCALED : TQ_LIM_MODE_ACT);
                tq_lim.flags = TQ_LIM_F_IN_FORCE | TQ_LIM_F_ACT | TQ_LIM_F_BELOW_EDGE | TQ_LIM_F_BIND;
                lead_trim_obs.iq_corr = 7600;
            }
            foc_rel.flags = 0; ui16_motor_speed_erps = 120; ui8_brake_state = 0; tq_lim_thr_cmd = 1u;
            uint32_t spd = 146;
            switch (k) {
            case 0: foc_rel.flags = FOC_REL_F_ZONE; break;
            case 1: foc_rel.flags = FOC_REL_F_ACTIVE; break;
            case 2: ui16_motor_speed_erps = 300; spd = 300; break;    // (min of hall and filtered: both 300)
            case 3: tq_lim_thr_cmd = 2u; break;
            case 4: ui8_brake_state = 1; break;
            case 5: tq_lim.mode = TQ_LIM_MODE_OFF; break;
            }
            tq_pass(1, spd);                                    // the pass that leaves force (with a fall when below 255)
            CHECK(tq_lim.ff_due == 0u && tq_lim_act_step(&tq_lim) == TQ_LIM_NO_LIMIT,
                  "T8: %s%s: the pass handed over %u (flags %02x)", why[k], left ? " after a 1/8 cut" : "", tq_lim.ff_due, tq_lim.flags);
            // and the duty controller's next ms takes nothing: the duty as mode 0 (a ramp-up world, the zone's floor aside)
            why_t w0 = { 0, 0, 0, 0, 0, 0, 0, 0 }; uint8_t n0;
            uint16_t ff0 = tq_lim.ff_due;
            uint8_t keep_rel = foc_rel.flags;
            uint16_t d = run(&w0, 40000u, keep_rel & FOC_REL_F_ZONE, 0, &n0);
            tq_lim.ff_due = 0; tq_lim.flags = 0;
            uint16_t d0 = run(&w0, 40000u, keep_rel & FOC_REL_F_ZONE, 0, &n0);
            CHECK(ff0 == 0u && d == d0, "T8: %s: the next ms %u, mode 0 %u", why[k], d, d0);
        }
    }
    printf("glue_rel_test: M28 the feed-forward's duty is not handed over into R's zone / R's ACTIVE / above the edge / out of"
           " command / with the brake / in mode 0: the pass that leaves force writes 0, also after a 1/8-cut ms left it\n");
}
static void l_tq_fw1(void) { l_tq_fw(TQ_LIM_MODE_DRY); }
static void l_tq_fw2(void) { l_tq_fw(TQ_LIM_MODE_ACT); }
#endif

int main(int argc, char **argv)
{
    // the lead side first: the children must start from RAM as after a power-on (the duty cases below leave state behind)
    in_child(l_brake_start);
    in_child(l_armed);
    in_child(l_start_early);
    in_child(l_start_late);
    // the floor at 250 erps, 54 V: 190 x 256 = 48640; the duties above (far, within one step), at, under, far under it
    // (all >= 11 x 256, so that "the duty target is lower" can be made)
    const uint32_t fl = 190u << 8;
    const uint16_t duties[] = { (uint16_t) (fl + 3000u), (uint16_t) (fl + 100u), (uint16_t) fl, (uint16_t) (fl - 100u), 30000u, 3000u };
    unsigned cases = 0, applied = 0;
    for (uint32_t bits = 0; bits < 256u; bits++) {
        why_t w = { bits & 1u, (bits >> 1) & 1u, (bits >> 2) & 1u, (bits >> 3) & 1u, (bits >> 4) & 1u, (bits >> 5) & 1u, (bits >> 6) & 1u, (bits >> 7) & 1u };
        if (w.zero && (w.duty_target_low || w.batt_target_low)) continue;     // (the targets are both 0: those two bits say nothing)
        for (unsigned d = 0; d < sizeof(duties) / sizeof(duties[0]); d++) {
            for (uint32_t active = 0; active < 2u; active++) {
                uint8_t n_on, n_off;
                uint16_t with = run(&w, duties[d], 1, active, &n_on);
                uint16_t without = run(&w, duties[d], 0, active, &n_off);
                cases++;
                uint32_t down = w.duty_target_low || w.batt_target_low || w.zero || w.phase_high || w.volt_low || w.brake;
                // M1: the floor only for the battery target alone (the duty target not below the duty), or both targets 0
                uint32_t target_alone = ((w.batt_target_low && !w.duty_target_low) || w.zero)
                    && !w.phase_high && !w.volt_low && !w.brake && !w.overshoot && !w.limit;
                (void) down;
                CHECK(n_off == 0, "no floor: no notes (bits %02x)", bits);
                if (!target_alone) {
                    CHECK(with == without && n_on == 0, "the floor acted outside a ramp-down for a target alone: bits %02x duty %u: %u / %u notes %02x",
                          bits, duties[d], with, without, n_on);
                } else {
                    uint16_t before = duties[d];
                    CHECK(with <= before, "THE FLOOR RAISED THE DUTY: bits %02x duty %u -> %u", bits, before, with);
                    CHECK(with >= without, "the floor took the duty further down: %u < %u", with, without);
                    if (before >= fl) CHECK(with >= fl, "the duty went under the floor: %u from %u", with, before);
                    else CHECK(with == before, "a duty under the floor moved: %u -> %u", before, with);
                    CHECK(n_on & FOC_REL_F_FALL, "no FALL note on a ramp-down for a target alone (bits %02x)", bits);
                    CHECK(((n_on & FOC_REL_F_FLOOR) != 0) == ((uint32_t) before - ((before > without) ? (before - without) : 0u) <= fl),
                          "the FLOOR note is wrong: duty %u, step to %u, note %02x", before, without, n_on);
                    if (with != without) applied++;
                }
            }
        }
    }
    // the floor's speed (hub 2026-12-06): a ramp-down for a target alone at the floor, ms by ms; the hall speed at 2 x the
    // PLL's for 3 ms, later at 0 for 3 ms
    {
        why_t w = { 0, 1, 0, 0, 0, 0, 0, 0 };
        uint8_t n;
        uint16_t d = run(&w, (uint16_t) (fl + 600u), 1, 1, &n);        // (sets the scene; one ms)
        int over_ok = 1, over_notes = 1; uint16_t dmin_drop = 65535; int drop_notes = 0;
        for (int ms = 0; ms < 20; ms++) {
            ui16_motor_speed_erps = (ms >= 5 && ms < 8) ? 500 : ((ms >= 12 && ms < 15) ? 0 : ((ms >= 15 && ms < 18) ? 100 : 250));
            foc_rel.flags |= FOC_REL_F_ZONE;
            foc_rel.flags &= (uint8_t) ~(FOC_REL_F_FALL | FOC_REL_F_FLOOR);
            uint16_t before = ui16_g_duty_cycle;
            update_duty_cycle();
            if (ms >= 5 && ms < 8) {
                if (ui16_g_duty_cycle > before || (before >= fl && ui16_g_duty_cycle < fl)) over_ok = 0;
                if (!(foc_rel.flags & FOC_REL_F_FALL)) over_notes = 0;
                if (ui16_g_duty_cycle != before && before <= fl) over_ok = 0;
            }
            if (ms >= 12 && ms < 15) { if (ui16_g_duty_cycle < dmin_drop) dmin_drop = ui16_g_duty_cycle; if (foc_rel.flags & FOC_REL_F_FALL) drop_notes++; }
            if (ms == 8) CHECK(ui16_g_duty_cycle == fl, "overread: after it the duty %u (want at the floor %u)", ui16_g_duty_cycle, (unsigned) fl);
            if (ms >= 12) CHECK(ui16_g_duty_cycle == fl && (foc_rel.flags & FOC_REL_F_FALL) && (foc_rel.flags & FOC_REL_F_FLOOR),
                                "hall 0 / at 40 %% (ms %d): the duty %u, notes %02x (want held at the floor from the PLL's speed)", ms, ui16_g_duty_cycle, foc_rel.flags);
        }
        (void) d;
        CHECK(over_ok && over_notes, "overread: the floor was lifted or the duty went under it / no FALL note");
        CHECK(dmin_drop == fl && drop_notes == 3, "dropout: duty %u (want the floor %u), FALL notes %d of 3", dmin_drop, (unsigned) fl, drop_notes);
        // hall at 60 %% of the PLL's speed: the min is used, the floor follows the hall (lower): the duty steps down to it
        {
            ui16_motor_speed_erps = 150; foc_rel.flags |= FOC_REL_F_ZONE;
            uint32_t fl60 = ((41046u * 150u) / 54000u) << 8;
            for (int ms = 0; ms < 200; ms++) { foc_rel.flags |= FOC_REL_F_ZONE; update_duty_cycle(); }
            CHECK(ui16_g_duty_cycle == fl60, "hall at 60 %%: the duty %u (want the hall's floor %u)", ui16_g_duty_cycle, (unsigned) fl60);
        }
        printf("glue_rel_test: the floor's speed - hall 2 x the PLL 3 ms: held at the floor; hall 0 and at 40 %% 3 ms each: held at the"
               " floor (the PLL's speed, the half-speed guard); hall at 60 %%: the floor follows the hall\n");
    }
    // no ramp-up while r < 0; ramp-up as before otherwise
    {
        why_t w = { 0, 0, 0, 0, 0, 0, 0, 0 };
        uint8_t n;
        uint16_t up_free = run(&w, 30000u, 1, 0, &n);
        uint16_t up_held = run(&w, 30000u, 1, 1, &n);
        CHECK(up_free > 30000u, "the ramp-up does not run without R (%u)", up_free);
        CHECK(up_held == 30000u, "the duty ramped up while r < 0 (%u)", up_held);
    }
    for (int k = 0; k < 5; k++) {
        tq_trace[k] = mmap(0, sizeof(tq_trace_t) * TQ_TRACE_MS, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
        memset(tq_trace[k], 0x11 * (k + 1), sizeof(tq_trace_t) * TQ_TRACE_MS);
    }
#if !TQ_LIM_ON
    // glue_rel_off: systick.c WITHOUT the law; write the ride's trace for glue_rel_test's mode-0 comparison
    in_child(l_tq_ride0);
    {
        FILE *f = fopen(argc > 1 ? argv[1] : "glue_rel_off.trace", "wb");
        if (!f || fwrite(tq_trace[0], sizeof(tq_trace_t), TQ_TRACE_MS, f) != TQ_TRACE_MS) { printf("glue_rel_off: cannot write the trace\n"); return 1; }
        fclose(f);
        printf("glue_rel_off: the %d ms ride of systick.c without the law written\n", TQ_TRACE_MS);
        return fails ? 1 : 0;
    }
#else
    // M26: the torque law's glue, dry
    in_child(l_tq_wiring);
    in_child(l_tq_pass);
    in_child(l_tq_ride0);
    in_child(l_tq_ride1);
    in_child(l_tq_ride2);
    in_child(l_tq_ride3);
    in_child(l_tq_ride4);
    // M27: the mode-0 differential proof - mode 0 against systick.c without the law (glue_rel_off), ms by ms
    {
        static tq_trace_t off[TQ_TRACE_MS];
        FILE *f = fopen(argc > 1 ? argv[1] : "glue_rel_off.trace", "rb");
        int got = f && fread(off, sizeof(tq_trace_t), TQ_TRACE_MS, f) == TQ_TRACE_MS;
        if (f) fclose(f);
        CHECK(got, "M27: no trace of the image without the law (run glue_rel_off first)");
        int diff = 0;
        for (int ms = 0; got && ms < TQ_TRACE_MS; ms++) if (memcmp(&off[ms], &tq_trace[0][ms], sizeof(tq_trace_t))) diff++;
        CHECK(got && diff == 0, "M27: mode 0 differs from the image without the law in %d of %d ms", diff, TQ_TRACE_MS);
        int d2 = 0, d3 = 0, d4 = 0, up4 = 0;
        for (int ms = 0; ms < TQ_TRACE_MS; ms++) {
            if (memcmp(&tq_trace[0][ms], &tq_trace[2][ms], sizeof(tq_trace_t))) d2++;
            if (memcmp(&tq_trace[0][ms], &tq_trace[3][ms], sizeof(tq_trace_t))) d3++;
            if (memcmp(&tq_trace[0][ms], &tq_trace[4][ms], sizeof(tq_trace_t))) d4++;
        }
        CHECK(d2 > 0 && d3 > 0 && d4 > 0, "M27/M28: modes 2 / 3 changed nothing in the ride (%d / %d / %d ms)", d2, d3, d4);
        (void) up4;
        printf("glue_rel_test: M27/M28 mode 0 against systick.c WITHOUT the law over the %d ms ride (the lever's inputs moving):"
               " %d differing ms (lead, field weakening, regulator, R, duty); mode 2 path 1 / path 2 / mode 3 differ from mode 0"
               " in %d / %d / %d ms\n", TQ_TRACE_MS, diff, d2, d3, d4);
    }
    in_child(l_tq_duty);
    in_child(l_tq_fw1);
    in_child(l_tq_fw2);
    in_child(l_tq_start);
    in_child(l_tq_start_closed);
    in_child(l_tq_start_dead);
    in_child(l_tq_ff_out);
    in_child(l_grade);
    printf("glue_rel_test: M27 update_duty_cycle with the law acting - every reason x the cuts x 6 duties x 13 steps x 3"
           " feed-forward duties against the rule (the agreed hook: alone min(today's step, -step), beside another reason as"
           " today; up-step min(today, step), 0 = none; the feed-forward taken once, before the ramp; the 1/8 cut before it all);"
           " never above mode 0's duty; R's floor not entered for the law alone; field weakening's growth and the regulator's"
           " give-back held while it binds in mode 2, not in mode 1\n");
    {
        int diff = 0, moved = 0, rel = 0;
        for (int ms = 0; ms < TQ_TRACE_MS; ms++) {
            if (memcmp(&tq_trace[0][ms], &tq_trace[1][ms], sizeof(tq_trace_t))) diff++;
            if (ms && tq_trace[0][ms].duty != tq_trace[0][ms - 1].duty) moved++;
            if (tq_trace[0][ms].rel) rel++;
        }
        CHECK(diff == 0, "T3: dry mode changed the drive in %d of %d ms", diff, TQ_TRACE_MS);
        CHECK(moved > 1000 && rel > 0, "T3: the ride is not live (duty moved in %d ms, R active in %d)", moved, rel);
        printf("glue_rel_test: M26 the torque law, dry - every input wired to its global (7 gate rows, riding modes 0 ... 11, the speed's"
               " min, the amplitude, fresh, the up-step, trips); one law pass per 200 Hz pass from update_lead_angle, mode 0 counts"
               " nothing; a %d ms ride through the edge and R's zone: lead, field weakening, regulator, R and duty identical in mode 1"
               " and mode 0 (%d differing ms; duty moved in %d ms, R active in %d)\n", TQ_TRACE_MS, diff, moved, rel);
    }
#endif
    printf("glue_rel_test: update_lead_angle of reg-rel: brake-held start (trim mode 1, R off), armed (r steps, gates, the sum, brake freezes, M6 target 0 freezes / above 0 walks back, drive off zeroes); start code latched once\n");
    printf("glue_rel_test: update_duty_cycle of reg-rel, %u cases (reasons incl. both targets 0 x cuts x floor position x active; M1: duty target alone ramps as before), the floor acting in %u: %s\n",
           cases, applied, fails ? "FAILED" : "ALL OK");
    return fails ? 1 : 0;
}
