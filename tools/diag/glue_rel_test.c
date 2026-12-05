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
#define SCU_RESET_RSTSTAT_RSTSTAT_Msk   0x03FFu
#define foc_act_start_rule  foc_act_start_rule_ride
#define foc_act_step        glue_step
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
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
uint8_t ui8_m_system_state = 0;       // ebike_app.c (M22: an input of foc_rel_gate)
phase_trip_t phase_trip;
static int32_t g_erps = 0;
uint32_t pll_get_velocity(void) { return (uint32_t) (g_erps * LEAD_TRIM_VEL_PER_ERPS); }
uint32_t pll_get_rpm(void) { return (uint32_t) (g_erps * 15); }
uint16_t pll_get_erps(void) { return (uint16_t) g_erps; }

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; if (fails <= 12) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

typedef struct { uint32_t duty_target_low, batt_target_low, phase_high, volt_low, brake, overshoot, limit, zero; } why_t;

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
    ui16_motor_speed_erps = 250; ui16_battery_voltage_filtered_x1000 = 54000;      // the floor: 41046 x 250 / 54000 = 190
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

int main(void)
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
    printf("glue_rel_test: update_lead_angle of reg-rel: brake-held start (trim mode 1, R off), armed (r steps, gates, the sum, brake freezes, M6 target 0 freezes / above 0 walks back, drive off zeroes); start code latched once\n");
    printf("glue_rel_test: update_duty_cycle of reg-rel, %u cases (reasons incl. both targets 0 x cuts x floor position x active; M1: duty target alone ramps as before), the floor acting in %u: %s\n",
           cases, applied, fails ? "FAILED" : "ALL OK");
    return fails ? 1 : 0;
}
