// SPDX-License-Identifier: GPL-3.0-only
// glue_test (hub task M19f item 6; review of 2026-12-05, tests lens T-3 / T-4 / T-5): the places in systick.c that
// build the reg image's rules' inputs, EXECUTED. systick.c is compiled whole on the host (as tools/lead_sim does, with
// its hardware stubs) with the regulator in its ride variant (DIAG_FOC_ACT, FOC_ACT_RIDE: the reg-hold image) and
// foc_act.c's ride object (foc_act_ride.o) - nothing of it is re-typed. Included, not linked, so that its statics
// (foc_rec_tick, lead_trim_prepare, foc_cut_*, lead_corr_q8_8) can be called and read. Each scenario runs in its own
// process (fork), so that every function-local static of systick.c starts from 0 as after a power-on.
//   A. the fast-cut window of foc_rec_tick (T-3): which cut flags a trip sees, at every phase of the 128 ms roll-over
//   B. M19a, a session latch puts the lead trim in mode 1 (T-5): the latched image against the same run with the
//      mode byte written to 1, and against the same run without the latch; M19f item 3: the low-speed branch
//   C. the act_in glue of update_lead_angle (T-4): volt_mv, erps_f, fw_wants, trip_ready / count / release / cut, and
//      the start rule's caller (reset reason and brake passed, one call per 200 Hz pass)
//   D. M19g: the trip log's glue in foc_rec_tick - the cut window strictly before the counting millisecond, the target
//      at the boundary before the last, every field from where the image takes it
// This target has no grep guards: what it kills, it kills by behaviour.

#define DIAG_FOC_ACT                    1
#define FOC_ACT_RIDE                    1       // the reg-hold image
#define FOC_ACT_RIDE_EDGE               0
#define DIAG_FOC_REC                    0
#define SCU_RESET_RSTSTAT_RSTSTAT_Msk   0x03FFu // (the device header's value; systick.c checks it against foc_act.h)
// the start rule and the step of the ride object (Makefile: foc_act_ride.o); the step through a wrapper that keeps
// what update_lead_angle gave it
#define foc_act_start_rule  foc_act_start_rule_ride
#define foc_act_step        glue_step
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include "diag_peak.h"
diag_peak_t diag_peak;                  // diag.c (only rail_count is read here)
uint16_t diag_reset_reason;             // diag.c: SCU_RESET->RSTSTAT as diag_boot() found it
#include "systick.c"
#undef foc_act_step
void foc_act_step_ride(foc_act_t *a, const foc_act_in_t *in);
static foc_act_in_t last_in;
static unsigned steps;
void glue_step(foc_act_t *a, const foc_act_in_t *in)
{
    last_in = *in;
    steps++;
    foc_act_step_ride(a, in);
}
void foc_act_step_edge(foc_act_t *a, const foc_act_in_t *in);     // foc_act_edge.o (Makefile)

// ---- what motor.c / ebike_app.c own in the image (as tools/lead_sim/harness.c)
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
uint8_t ui8_pedal_cadence_RPM_previous = 0;     // ebike_app.c (M19g)
uint16_t ui16_adc_throttle = 0;                 // ebike_app.c (M19g)
phase_trip_t phase_trip;
static int32_t g_erps = 0;              // the PLL's speed
uint32_t pll_get_velocity(void) { return (uint32_t) (g_erps * LEAD_TRIM_VEL_PER_ERPS); }
uint32_t pll_get_rpm(void) { return (uint32_t) (g_erps * 15); }
uint16_t pll_get_erps(void) { return (uint16_t) g_erps; }

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; if (fails <= 12) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

// one millisecond of SysTick_Handler, in its order: the trip service (here: the trip count moves), foc_rec_tick, the
// 200 Hz pass (every fifth call); the duty's cuts (update_duty_cycle, later in the same ms) are noted by the caller
static int32_t g_id = 0, g_iq = 0;      // the 64-cycle means the next pass finds (15-bit units)
static void one_ms(int trip)
{
    ui32_ms_counter++;
    if (trip) phase_trip.count++;
    foc_rec_tick();
    ui8_id_iq_counter = 0; i32_id_sum = g_id * 64; i32_iq_sum = g_iq * 64;
    update_lead_angle();
}
static void one_pass(void) { for (int k = 0; k < 5; k++) one_ms(0); }
// a ride the lead trim may act in (lead_trim.h's envelope): drive on, a target, the pack in range, 150 erps, Iq > 0
static void world(int erps, int id)
{
    ui8_motor_enabled = 1; ui8_brake_state = 0;
    ui16_adc_voltage = 560; ui16_battery_voltage_filtered_x1000 = 45800;
    ui8_controller_adc_battery_current_target = 60; ui8_adc_battery_current_filtered = 30;
    ui16_g_duty_cycle = 200 << 8; ui8_field_weakening_enabled = 0;
    g_erps = erps; ui16_motor_speed_erps = (uint16_t) erps;
    g_id = id; g_iq = 8000;
}

// run fn in a child process (RAM as after a power-on); its failures add to ours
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

// ======== A. the fast-cut window (systick.c foc_rec_tick)
// a cut noted in ms c (by update_duty_cycle, after foc_rec_tick) and a trip in ms t: is it in foc_cut_trip?
static int window_sees(uint32_t t, uint32_t c, uint8_t *trip_out)
{
    foc_cut_acc = foc_cut_pass = foc_cut_half = foc_cut_prev = 0; foc_cut_trip = 0;
    phase_trip.count = foc_cut_trips_seen = 3;
    for (uint32_t m = t - 400; m <= t; m++) {
        ui32_ms_counter = m;
        if (m == t) phase_trip.count++;
        foc_rec_tick();
        if (m == c) foc_rec_cut(FOC_REC_CUT_OVERSHOOT);
        if (m == t) foc_rec_cut(FOC_REC_CUT_BRAKE);        // the trip's own ms: after the capture, not in it
    }
    *trip_out = foc_cut_trip;
    return (foc_cut_trip & FOC_REC_CUT_OVERSHOOT) != 0;
}
static void part_a(void)
{
    printf("A. the fast-cut window of foc_rec_tick (systick.c), every phase of the 128 ms roll-over:\n");
    int shortest = 1000, longest = 0, cases = 0;
    for (uint32_t t = 4096; t < 4096 + 128; t++) {
        // the roll-over happens in the ms whose counter is a multiple of 128, after that ms's capture: the window of a
        // trip in ms t reaches back to the ms L - 128, L = the last multiple of 128 before t
        uint32_t L = ((t - 1u) / 128u) * 128u, reach = t - (L - 128u);         // reach: the oldest ms seen is t - reach
        if ((int) reach < shortest) shortest = (int) reach;
        if ((int) reach > longest) longest = (int) reach;
        static const int ds[] = { 1, 2, 64, 127, 128, 129, 200, 255, 256, 257, 300 };
        for (unsigned k = 0; k < sizeof(ds) / sizeof(ds[0]); k++) {
            uint8_t f; int seen = window_sees(t, t - (uint32_t) ds[k], &f);
            CHECK(seen == (ds[k] <= (int) reach), "trip in ms %u (phase %u): a cut %d ms before: seen %d, want %d (flags %02X)",
                  (unsigned) t, (unsigned) (t & 127u), ds[k], seen, ds[k] <= (int) reach, f);
            CHECK(!(f & FOC_REC_CUT_BRAKE), "trip in ms %u: the cut of the trip's own ms is in the window (flags %02X)", (unsigned) t, f);
            cases++;
        }
        uint8_t f;
        CHECK(window_sees(t, t - reach, &f) && !window_sees(t, t - reach - 1u, &f),
              "trip in ms %u (phase %u): the window's edge is not %u ms", (unsigned) t, (unsigned) (t & 127u), (unsigned) reach);
        cases += 2;
    }
    CHECK(shortest == 129 && longest == 256, "window from %d to %d ms", shortest, longest);
    // between trips: no new trip, no new capture; the next trip captures anew
    {
        uint8_t f; window_sees(5000, 4990, &f);
        foc_rec_cut(FOC_REC_CUT_PHASE_RMS);
        for (uint32_t m = 5001; m < 5600; m++) { ui32_ms_counter = m; foc_rec_tick(); }
        CHECK(foc_cut_trip == FOC_REC_CUT_OVERSHOOT, "no trip: the capture changed to %02X", foc_cut_trip);
        ui32_ms_counter = 5600; phase_trip.count++; foc_rec_tick();
        CHECK(foc_cut_trip == 0, "a later trip with no cut in its window: %02X", foc_cut_trip);
        cases += 2;
    }
    printf("   %d cases: a trip in ms t sees every cut of the ms t - reach ... t - 1, reach = 129 ... 256 by the phase of t (t - 1 to the\n"
           "     roll-over, plus the 128 ms before it); not the cut of its own ms; nothing older; the capture holds until the next trip\n", cases);
}

// ======== B. M19a: a session latch puts the lead trim in mode 1 (systick.c lead_trim_prepare, update_lead_angle)
#define B_PASSES 400
typedef struct { int32_t corr[B_PASSES], fw[B_PASSES]; uint16_t total[B_PASSES]; uint8_t mode[B_PASSES]; int32_t corr0, acted; } btrace_t;
static btrace_t *bt;                    // shared with the children: [variant][sign]
static int b_variant, b_sign, b_low;
// 600 passes of mode 2 with the regulator off for this power-on (a watchdog reset: start 4), the trim acting on a
// positive or negative Id; then at pass 600 one of: 0 the latch (foc_act.latch = 7, as the trip latch leaves it), 1 the
// mode byte written to 1 (the trim image's mode 1), 2 nothing; then B_PASSES passes. b_low: the speed drops to 0 at once
static void b_run(void)
{
    diag_reset_reason = 0x0020u;
    lead_trim_mode = LEAD_TRIM_MODE_CORRECTED;
    world(150, b_sign * 8000);         // (the trim turns the means by 33 deg: Id +-8000 at Iq 8000 is +11069 / -2355 in its frame)
    for (int p = 0; p < 600; p++) one_pass();
    CHECK(lead_trim_obs.mode == LEAD_TRIM_MODE_CORRECTED && foc_act.start == FOC_ACT_START_RESTART && foc_act.state == 0 && foc_act.delta_q8_8 == 0,
          "B: before: trim mode %u, regulator start %u state %u", lead_trim_obs.mode, foc_act.start, foc_act.state);
    btrace_t *o = &bt[b_variant * 2 + (b_sign > 0)];
    o->acted = lead_corr_q8_8;                                  // what the trim made of the Id in mode 2
    lead_corr_q8_8 = b_sign * (int32_t) MAX_LEAD_CORR_Q8_8;     // the correction at its limit (+-1274), as a trim at a stop leaves it
    o->corr0 = lead_corr_q8_8;
    if (b_variant == 0) foc_act.latch = FOC_ACT_ABORT_TRIP2;
    if (b_variant == 1) lead_trim_mode = LEAD_TRIM_MODE_OFF;
    if (b_low) { g_erps = 0; ui16_motor_speed_erps = 0; i32_pll_velocity_filt_q8_8X1024 = 0; }
    for (int p = 0; p < B_PASSES; p++) {
        one_pass();
        o->corr[p] = lead_corr_q8_8; o->fw[p] = fw_lead_offset_q8_8; o->total[p] = ui16_lead_total_q8_8; o->mode[p] = lead_trim_obs.mode;
    }
    if (b_variant == 0) CHECK(foc_act.latch == FOC_ACT_ABORT_TRIP2 && foc_act.mode == 0 && foc_act.delta_q8_8 == 0, "B: the latch did not hold");
}
static void b_run_all(int low)
{
    b_low = low;
    for (b_variant = 0; b_variant < 3; b_variant++) for (b_sign = -1; b_sign <= 1; b_sign += 2) in_child(b_run);
}
static void part_b(void)
{
    printf("B. M19a: after a session latch the lead trim is in mode 1 (lead_trim_prepare / update_lead_angle of systick.c):\n");
    bt = mmap(NULL, 6 * sizeof(btrace_t), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    for (int low = 0; low <= 1; low++) {
        memset(bt, 0, 6 * sizeof(btrace_t));
        b_run_all(low);
        const char *how = low ? "speed 0 at the latch" : "150 erps";
        for (int s = 0; s <= 1; s++) {
            btrace_t *lat = &bt[0 + s], *m1 = &bt[2 + s], *none = &bt[4 + s];
            int same = 1, step_ok = 1, mode1 = 1, zero_at = -1, other_mode2 = 1, other_moves = 0;
            for (int p = 0; p < B_PASSES; p++) {
                if (lat->corr[p] != m1->corr[p] || lat->fw[p] != m1->fw[p] || lat->total[p] != m1->total[p] || lat->mode[p] != m1->mode[p]) same = 0;
                int32_t before = p ? lat->corr[p - 1] : lat->corr0;
                if (abs(lat->corr[p] - before) != ((before == 0) ? 0 : ((abs(before) < (int32_t) LEAD_STEP_MAX_Q8_8) ? abs(before) : (int32_t) LEAD_STEP_MAX_Q8_8))) step_ok = 0;
                if (lat->mode[p] != LEAD_TRIM_MODE_OFF) mode1 = 0;
                if (lat->corr[p] == 0 && zero_at < 0) zero_at = p;
                if (none->mode[p] != LEAD_TRIM_MODE_CORRECTED) other_mode2 = 0;
                if (none->corr[p] != lat->corr[p]) other_moves++;
            }
            int want_zero = (int) ((MAX_LEAD_CORR_Q8_8 + LEAD_STEP_MAX_Q8_8 - 1u) / LEAD_STEP_MAX_Q8_8) - 1;
            CHECK(mode1 && lat->corr[B_PASSES - 1] == 0, "%s, correction %d: after the latch trim mode %u, correction at the end %d",
                  how, (int) lat->corr0, lat->mode[0], (int) lat->corr[B_PASSES - 1]);
            CHECK(step_ok && zero_at == want_zero, "%s, correction %d: not 15 per pass to 0 (0 reached at pass %d, want %d)", how, (int) lat->corr0, zero_at, want_zero);
            // (at speed 0 mode 1 itself jumps to 0 - the low-speed branch's old rule, kept for modes 0 and 1 - so the latched
            // image is compared with mode 1 at speed only)
            if (!low) CHECK(same, "%s, correction %d: the latched pass sequence is not the one of mode 1", how, (int) lat->corr0);
            CHECK(lat->acted * (s ? 1 : -1) > 0 && m1->acted == lat->acted && none->acted == lat->acted,
                  "%s, correction %d: the trim in mode 2 before the latch made %d of Id (want the sign of Id)", how, (int) lat->corr0, (int) lat->acted);
            if (!low) CHECK(other_mode2 && other_moves > B_PASSES / 2, "%s, correction %d: without the latch the trim is not in mode 2 (mode %u, %d passes differ)",
                            how, (int) lat->corr0, none->mode[B_PASSES - 1], other_moves);
        }
    }
    munmap(bt, 6 * sizeof(btrace_t));
    printf("   correction +-1274 (7 deg), regulator off (watchdog start), trim mode 2 acting; then foc_act.latch = 7: trim mode 1 in every\n"
           "     pass, the correction to 0 at 15 per pass (85 passes) and 0 after, the correction, field-weakening offset and total lead\n"
           "     equal pass for pass to the same run with the mode byte written to 1; without the latch the trim stays in mode 2 and\n"
           "     acts. The speed falling to 0 at the latch (the low-speed branch, M19f item 3): the same, no jump\n");
}

// ======== C. the act_in glue (systick.c update_lead_angle) and the start rule's caller
static void c_armed(void)
{
    diag_reset_reason = FOC_ACT_START_POR;
    world(230, 0);
    ui16_motor_speed_erps = 150;                // the hall speed: other than the PLL's
    ui16_g_duty_cycle = 250 << 8;               // field weakening's "more": duty at its target band ...
    ui8_adc_battery_current_filtered = 40; ui8_controller_adc_battery_current_target = 60;     // ... and 4 under the target
    ui8_field_weakening_enabled = 0;            // switched off at the display (M18b finding 2: fw_wants regardless)
    unsigned decided = 0;
    for (int p = 1; p <= 199; p++) { one_pass(); if (last_in.start != FOC_ACT_START_NONE && !decided) decided = (unsigned) p; }
    CHECK(decided == 0 && steps == 199, "C: decided at pass %u (want 200), %u passes", decided, steps);
    one_pass();
    CHECK(last_in.start == FOC_ACT_START_ARMED && foc_act.start == FOC_ACT_START_ARMED && foc_act.mode == FOC_ACT_MODE_ACT,
          "C: power-on, no brake: at pass 200 start %u / %u mode %u", last_in.start, foc_act.start, foc_act.mode);
    for (int p = 0; p < 300; p++) one_pass();
    int32_t ef = i32_pll_velocity_filt_q8_8X1024 / LEAD_TRIM_VEL_PER_ERPS;
    CHECK(last_in.volt_mv == 45800 && foc_act.neg_edge_erps == 215, "C: volt_mv %u, the edge %u erps (want 45800, 215)", last_in.volt_mv, foc_act.neg_edge_erps);
    CHECK(last_in.erps_f == ef && ef >= 228 && ef <= 230 && last_in.erps == 150 && foc_act.erps_f == ef,
          "C: erps_f %u (the filtered PLL speed %d), erps %u", last_in.erps_f, (int) ef, last_in.erps);
    CHECK(last_in.fw_wants == 1, "C: field weakening off at the display, duty 250, reading 40 / target 60: fw_wants %u", last_in.fw_wants);
    ui8_adc_battery_current_filtered = 57; one_pass();
    CHECK(last_in.fw_wants == 0, "C: reading 57 / target 60: fw_wants %u", last_in.fw_wants);
    ui8_adc_battery_current_filtered = 56; ui16_g_duty_cycle = (249 << 8) | 255; one_pass();
    CHECK(last_in.fw_wants == 0, "C: duty 249: fw_wants %u", last_in.fw_wants);
    ui16_g_duty_cycle = 250 << 8; one_pass();
    CHECK(last_in.fw_wants == 1, "C: reading 56 / target 60, duty 250: fw_wants %u", last_in.fw_wants);
    ui8_controller_adc_battery_current_target = 0; ui8_adc_battery_current_filtered = 0; one_pass();
    CHECK(last_in.fw_wants == 0, "C: target 0: fw_wants %u", last_in.fw_wants);
    ui8_controller_adc_battery_current_target = 60; ui8_adc_battery_current_filtered = 40;
    ui16_battery_voltage_filtered_x1000 = 54600; one_pass();
    CHECK(last_in.volt_mv == 54600 && foc_act.neg_edge_erps == 256, "C: at 54.6 V: volt_mv %u, edge %u", last_in.volt_mv, foc_act.neg_edge_erps);
    // the trip's inputs: ready, count, release class (the last trip's word 0), what cut the duty before it
    phase_trip.state = 1; one_pass();
    CHECK(last_in.trip_ready == 0, "C: trip blocked: ready %u", last_in.trip_ready);
    phase_trip.state = PHASE_TRIP_READY;
    phase_trip.last[1] = PHASE_TRIP_EV_RELEASE_BIT; phase_trip.last[0] = 0;
    for (int k = 0; k < 3; k++) one_ms(0);
    foc_rec_cut(FOC_REC_CUT_OVERSHOOT);         // noted in the ms before the trip ...
    one_ms(1); one_ms(0);                       // ... the trip; then the pass
    CHECK(last_in.trip_ready == 1 && last_in.trip_count == phase_trip.count && last_in.trip_count == 1 && last_in.trip_release == 0
          && last_in.trip_cut == FOC_REC_CUT_OVERSHOOT, "C: a trip: ready %u count %u release %u cut %02X",
          last_in.trip_ready, last_in.trip_count, last_in.trip_release, last_in.trip_cut);
    phase_trip.last[0] = PHASE_TRIP_EV_RELEASE_BIT | 0x1234u; phase_trip.last[1] = 0; one_pass();
    CHECK(last_in.trip_release == 1, "C: the last trip of the release class: trip_release %u", last_in.trip_release);
    printf("   power-on reset, no brake: decided in pass 200 (start 1, mode 2); volt_mv = the filtered pack voltage (45.8 V: edge 215 erps,\n"
           "     54.6 V: 256); erps_f = the filtered PLL speed (230) and not the hall speed (150); fw_wants with field weakening switched\n"
           "     off at the display: 1 at duty 250 / reading 4 under the target, 0 at 3 under, at duty 249 and at target 0; trip_ready,\n"
           "     trip_count, trip_release (word 0 bit 26 only) and trip_cut (the overshoot cut 1 ms before the trip) as phase_trip has them\n");
}
static void c_watchdog(void)
{
    diag_reset_reason = 0x0020u;
    world(150, 0);
    for (int p = 0; p < 400; p++) one_pass();
    CHECK(foc_act.start == FOC_ACT_START_RESTART && foc_act.mode == 0 && foc_act.state == 0,
          "C: watchdog reset: start %u mode %u state %u", foc_act.start, foc_act.mode, foc_act.state);
}
static void c_brake(void)
{
    diag_reset_reason = FOC_ACT_START_POR;
    world(150, 0);
    ui8_brake_state = 1;                        // held from the start through the decision (M30: armed all the same)
    for (int p = 0; p < 200; p++) one_pass();
    CHECK(foc_act.start == FOC_ACT_START_ARMED && foc_act.mode == 2,
          "C (M30): brake held at the start: at the decision start %u mode %u (want ARMED, 2)", foc_act.start, foc_act.mode);
    ui8_brake_state = 0;
}
static void c_edge(void)
{
    // the same inputs through the reg-edge object: its edge is the reg-hold image's (one formula, one input)
    foc_act_t e; memset(&e, 0, sizeof e);
    foc_act_in_t in; memset(&in, 0, sizeof in);
    in.volt_mv = 45800; in.erps_f = 230; in.erps = 150; in.trip_ready = 1;
    foc_act_step_edge(&e, &in);
    CHECK(e.neg_edge_erps == 215 && e.erps_f == 230, "C: reg-edge object: edge %u erps_f %u", e.neg_edge_erps, e.erps_f);
}
static void part_c(void)
{
    printf("C. the act_in glue of update_lead_angle (systick.c) and the start rule's caller:\n");
    in_child(c_armed);
    in_child(c_watchdog);
    in_child(c_brake);
    in_child(c_edge);
    printf("   the caller passes the reset reason (watchdog 0x0020: start 4, off) and the brake (held 2 s from the start: start 2, off)\n");
}

// ======== D. M19g: the trip log's glue (systick.c foc_rec_tick)
static const trip_log_entry_t *last_entry(void) { return &trip_log.e[(trip_log.head + TRIP_LOG_N - 1u) % TRIP_LOG_N]; }
static void d_window(void)
{
    int cases = 0;
    for (uint32_t t = 4096; t < 4096 + 128; t++) {
        uint32_t L = ((t - 1u) / 128u) * 128u, reach = t - (L - 128u);
        static const int ds[] = { 1, 2, 3, 64, 127, 128, 129, 255, 256, 257 };
        for (unsigned k = 0; k < sizeof(ds) / sizeof(ds[0]); k++) {
            memset(&trip_log, 0, sizeof trip_log);
            uint8_t f; int seen_t1 = window_sees(t, t - (uint32_t) ds[k], &f);
            const trip_log_entry_t *e = last_entry();
            int seen = (e->cut & FOC_REC_CUT_OVERSHOOT) != 0;
            CHECK(trip_log.count == 1u, "D: trip in ms %u: %u entries", (unsigned) t, trip_log.count);
            CHECK(seen == ((ds[k] >= 2) && (ds[k] <= (int) reach)), "D: trip in ms %u: a cut %d ms before: in the log %d (reach %u)", (unsigned) t, ds[k], seen, (unsigned) reach);
            CHECK(seen_t1 == (ds[k] <= (int) reach), "D: T1's window changed: trip ms %u, cut %d before", (unsigned) t, ds[k]);
            CHECK(!(e->cut & FOC_REC_CUT_BRAKE), "D: the trip's own ms in the log");
            cases++;
        }
    }
    printf("D. M19g trip log: the cut flags in the log are those noted 2 ... reach ms before the counting ms (the 1 ms just before\n"
           "   is left out: a cut there can follow the trip), at every phase of the roll-over (%d cases); T1's window is unchanged\n", cases);
}
static void d_fields(void)
{
    diag_reset_reason = FOC_ACT_START_POR;
    world(240, 0);
    foc_act.state = 2; foc_act.delta_q8_8 = -728;      // (as the 200 Hz pass before left them)
    phase_trip.count = foc_cut_trips_seen = 0;
    ui32_ms_counter = 70000u - 1u;
    for (uint32_t m = 0; m < 600; m++) {
        // the target falls by one step every 10 ms; the trip in the last ms
        ui8_controller_adc_battery_current_target = (uint8_t) (120u - m / 10u);
        ui32_ms_counter++;
        if (m == 599u) {
            phase_trip.count++;
            phase_trip.last[0] = 300u | (250u << 10) | (77u << 18) | (1u << 26);
            phase_trip.last[1] = 100u | ((uint32_t) (-300 & 0x3FF) << 10) | (1u << 30);
            i32_pll_velocity_filt_q8_8X1024 = 280 * LEAD_TRIM_VEL_PER_ERPS;
            ui16_adc_throttle = 600u; ui8_pedal_cadence_RPM_previous = 0;
        }
        foc_rec_tick();
    }
    const trip_log_entry_t *e = last_entry();
    uint32_t ms = e->ms_lo | ((uint32_t) e->ms_hi << 16);
    // the counting ms is 70599; the boundaries before it: 70528 (the last) and 70400 (the one before): m = 401
    CHECK(trip_log.count == 1u && ms == 70599u && (e->erps_flags & 0x3FFu) == 280u && e->duty == 250u && e->batt == 77u
          && e->target == 120u - 599u / 10u && e->target_before == 120u - 401u / 10u && e->throttle == 150u
          && (e->erps_flags & TRIP_LOG_F_RELEASE) && (e->erps_flags & TRIP_LOG_F_RAIL) && !(e->erps_flags & TRIP_LOG_F_PEDALS)
          && ((e->erps_flags >> TRIP_LOG_STATE_SHIFT) & 3u) == 2u && e->angle_qd == -16 && e->peak_x8 == 150u,
          "D: fields: count %u ms %u erps %u duty %u batt %u target %u before %u throttle %u flags %04X angle %d peak %u", trip_log.count,
          (unsigned) ms, e->erps_flags & 0x3FFu, e->duty, e->batt, e->target, e->target_before, e->throttle, e->erps_flags, e->angle_qd, e->peak_x8);
    printf("   one trip at 70.599 s: the hall speed 300 / PLL 280 -> 280; duty, reading, release and rail from phase_trip.last; the target at\n"
           "   the trip (61) and at the boundary before the last (70.400 s: 80); throttle 600 >> 2 = 150; state ACT, -4.00 deg; peak 1200\n");
}
static void part_d(void)
{
    in_child(d_window);
    in_child(d_fields);
}

int main(void)
{
    in_child(part_a);
    part_b();
    part_c();
    part_d();
    if (fails) { printf("glue_test: %d FAILED\n", fails); return 1; }
    printf("glue_test: ALL OK\n");
    return 0;
}
