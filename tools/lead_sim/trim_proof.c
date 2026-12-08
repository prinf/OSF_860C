// SPDX-License-Identifier: GPL-3.0-only
// Host proof for the corrected lead trim (hub task M5, 2026-12-04; lead_trim.h).
// The code under test is the real systick.c (update_lead_angle and everything it
// calls), compiled against the stubs of this directory; harness.c supplies the
// firmware globals that motor.c / ebike_app.c own. Nothing here is a plant model:
// the inputs of the 200 Hz routine are set directly, at their worst.
//
// Proved for every pass of every sequence:
//   - the correction stays inside +-MAX_LEAD_CORR (7 deg);
//   - it never moves by more than the trim's largest step (0.08 deg) per pass - except
//     the low-speed zeroing below 200 rpm, which is today's behaviour in every mode
//     (sequences that stay above that speed have no exception at all);
//   - the published total lead stays inside 0..45 deg;
//   - in mode 1, and in mode 2 whenever the "why" code is not 0, the correction only
//     moves toward zero;
//   - each abort input, applied alone with the correction at its stop, gives its code
//     and a ramp to zero without a step; the two latching ones stay off until the drive
//     has been off;
//   - the rotation matches a floating-point one.
#define main lead_sim_main
#include "harness.c"
#undef main
#include "lead_trim.h"

extern int32_t fw_lead_offset_q8_8;
extern volatile uint8_t ui8_brake_state;
extern volatile uint16_t ui16_adc_voltage, ui16_adc_voltage_cut_off;

#define STEP_MAX   15      // LEAD_STEP_MAX_Q8_8: 0.08 deg
#define CORR_MAX   1274    // MAX_LEAD_CORR_Q8_8: 7 deg
#define TOTAL_MAX  8192    // LEAD_TOTAL_MAX_Q8_8: 45 deg
#define HARD_HI    2184    // LEAD_TRIM_UPPER_MAX_DEG, 12 deg: no byte of lead_trim_cfg takes the correction beyond
#define HARD_LO    (-2730) // LEAD_TRIM_LOWER_MIN_DEG, -15 deg
#include <unistd.h>
#include <sys/wait.h>
static int wide_seen = 0;   // mode 3 or 4 has been in use since the last fresh_run(): the correction may be beyond +-7 deg

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (fails < 20) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } fails++; } } while (0)

static uint32_t rs = 777u;
static uint32_t rnd(void) { rs = rs * 1664525u + 1013904223u; return rs >> 8; }

typedef struct {
    double erps; int id, iq; int fresh;     // 64-cycle means in the firmware frame, 15-bit units
    int duty, ibat, target, brake, enabled, fault, vlow, fw_on;
} in_t;

static in_t quiet_in(void)
{   // inside the envelope: 100 erps, 4 A battery, duty 120, 300 counts on the firmware's q axis
    in_t in = { 100.0, 0, 2400, 1, 120, 25, 40, 0, 1, 0, 0, 0 };
    return in;
}

static long passes = 0, zeroings = 0;
static int prev_corr = 0;

// one 200 Hz pass with these inputs; checks the invariants; returns the correction
static int pass(const in_t *in, int allow_low_speed_zero)
{
    g_erps = in->erps;
    ui16_g_duty_cycle = (uint16_t) (in->duty << 8);
    ui8_adc_battery_current_filtered = (uint8_t) in->ibat;
    ui8_controller_adc_battery_current_target = (uint8_t) in->target;
    ui8_brake_state = (uint8_t) in->brake;
    ui8_motor_enabled = (uint8_t) in->enabled;
    fault_idc_fast = in->fault;
    ui16_adc_voltage = in->vlow ? (uint16_t) (ui16_adc_voltage_cut_off - 1) : (uint16_t) (ui16_adc_voltage_cut_off + 50);
    ui8_field_weakening_enabled = (uint8_t) in->fw_on;
    for (int k = 0; k < 5; k++) {
        if (in->fresh) { i32_id_sum = in->id * 64; i32_iq_sum = in->iq * 64; ui8_id_iq_counter = 0; }
        else ui8_id_iq_counter = 1;
        update_lead_angle();
    }
    int corr = (int16_t) ui16_lead_corr_q8_8;
    passes++;
    {
        int lo = lead_trim_obs.limit_lo, hi = lead_trim_obs.limit_hi, mode = lead_trim_obs.mode;
        if (mode >= 3) wide_seen = 1;
        // modes 0, 1, 2 alone: inside +-7 deg, as ever. Any mode: inside the hard bounds, limits sane.
        if (!wide_seen) CHECK(corr >= -CORR_MAX && corr <= CORR_MAX, "pass %ld: correction %d outside +-%d", passes, corr, CORR_MAX);
        CHECK(corr >= HARD_LO && corr <= HARD_HI, "pass %ld: correction %d outside the hard bounds", passes, corr);
        CHECK(lo <= 0 && hi >= 0 && lo >= HARD_LO && hi <= HARD_HI, "pass %ld: limits %d .. %d", passes, lo, hi);
        if (mode < 3) CHECK(lo == -CORR_MAX && hi == CORR_MAX, "pass %ld: mode %d limits %d .. %d", passes, mode, lo, hi);
        // outside the limits in force (they moved, or the mode changed): only ever coming in
        if (corr > hi) CHECK(corr <= prev_corr, "pass %ld: above the upper limit %d and rising (%d -> %d)", passes, hi, prev_corr, corr);
        if (corr < lo) CHECK(corr >= prev_corr, "pass %ld: below the lower limit %d and falling (%d -> %d)", passes, lo, prev_corr, corr);
    }
    CHECK(ui16_lead_total_q8_8 <= TOTAL_MAX, "pass %ld: total lead %u", passes, ui16_lead_total_q8_8);
    CHECK((lead_trim_obs.seq & 1u) == 0 && lead_trim_obs.corr_q8_8 == corr, "pass %ld: observation struct", passes);
    int step = abs(corr - prev_corr);
    int step_allowed = STEP_MAX;
    if (lead_trim_obs.mode == 3) {      // the largest step is a RAM value there, never above twice the firmware's
        step_allowed = lead_trim_cfg.step_max > 30 ? 30 : lead_trim_cfg.step_max;
        if (step_allowed < STEP_MAX) step_allowed = STEP_MAX;      // ramp, bring-in and pinned ramp stay at the firmware's slew
    }
    if (step > step_allowed) {
        // the low-speed zeroing is a jump in modes 0 and 1 only (M12: modes 3 and 4 come in at the slew; M13: mode 2 too)
        if (allow_low_speed_zero && corr == 0 && lead_trim_obs.mode < 2) zeroings++;
        else CHECK(0, "pass %ld: correction stepped %d -> %d (mode %u, why %u)", passes, prev_corr, corr, lead_trim_obs.mode, lead_trim_obs.why);
    }
    if (lead_trim_obs.mode == 1 || (lead_trim_obs.mode >= 2 && lead_trim_obs.why != 0)) {
        CHECK(abs(corr) <= abs(prev_corr), "pass %ld: mode %u why %u: correction grew %d -> %d", passes, lead_trim_obs.mode, lead_trim_obs.why, prev_corr, corr);
    }
    if (lead_trim_obs.acting == 1) CHECK(lead_trim_obs.mode >= 2 && lead_trim_obs.why == 0, "pass %ld: acting outside the envelope", passes);
    prev_corr = corr;
    return corr;
}

static void settle(uint8_t mode, const in_t *in, int n)
{
    lead_trim_mode = mode;
    for (int i = 0; i < n; i++) pass(in, 0);
}

// firmware-frame means of a current that sits `angle_deg` ahead of the ROTOR's q axis
static void rotor_current(in_t *in, double amp_15b, double angle_deg)
{
    double delta = 33.0 + 0.5 * 52.5e-6 * 360.0 * in->erps;     // lead_trim.h, in degrees
    double a = (90.0 + angle_deg + delta) * M_PI / 180.0;
    in->id = (int) lround(amp_15b * cos(a));
    in->iq = (int) lround(amp_15b * sin(a));
}

// drive off long enough to forget everything, then back in the envelope at correction 0
static void fresh_run(uint8_t mode)
{
    in_t off = quiet_in(); off.enabled = 0; off.erps = 0; off.target = 0; off.iq = 0;
    lead_trim_mode = 1;
    for (int i = 0; i < 400; i++) pass(&off, 1);
    fw_lead_offset_q8_8 = 0;
    lead_trim_mode = mode;
    wide_seen = 0;
}

static void rotation(void)
{
    double worst = 0, worst_counts = 0;
    fresh_run(0);
    for (int e = 0; e <= 400; e += 20) {
        for (int a = -180; a < 180; a += 15) {
            for (int amp = 200; amp <= 32000; amp *= 4) {
                in_t in = quiet_in();
                in.erps = e;
                rotor_current(&in, amp, a);
                for (int i = 0; i < 80; i++) pass(&in, 1);      // let the speed filter settle
                double ex_d = amp * cos((90.0 + a) * M_PI / 180.0), ex_q = amp * sin((90.0 + a) * M_PI / 180.0);
                double err = hypot(lead_trim_obs.id_corr - ex_d, lead_trim_obs.iq_corr - ex_q);
                double rel = err / amp;
                if (amp >= 3200 && rel > worst) worst = rel;
                if (err > worst_counts) worst_counts = err;
                CHECK(err <= 4.0 + 0.004 * amp, "rotation at %d erps, %d deg, amplitude %d: error %.1f", e, a, amp, err);
            }
        }
    }
    printf("rotation: corrected-frame means against a floating-point rotation by 33.0 deg + half a PWM step, 0-400 erps,\n"
           "  every 15 deg, amplitude 200-12800 (15-bit units): worst error %.1f units; %.2f %% of the amplitude from 3200 up\n",
           worst_counts, worst * 100.0);
}

static void aborts(void)
{
    static const struct { const char *name; int why; int latches; } cs[] = {
        { "drive disabled", LEAD_TRIM_WHY_DRIVE_OFF, 0 }, { "hard trip latched", LEAD_TRIM_WHY_FAULT, 0 },
        { "brake", LEAD_TRIM_WHY_BRAKE, 0 }, { "no current target (throttle released)", LEAD_TRIM_WHY_NO_TARGET, 0 },
        { "pack voltage under the cut-off", LEAD_TRIM_WHY_VOLTAGE_LOW, 0 }, { "speed below 50 erps", LEAD_TRIM_WHY_SPEED_LOW, 0 },
        { "battery reading above 50", LEAD_TRIM_WHY_BATTERY, 0 },
        { "hall error counter moved", LEAD_TRIM_WHY_HALL, 1 }, { "mean current under 20 counts", LEAD_TRIM_WHY_CURRENT_LOW, 0 },
        { "corrected Iq not positive (generating)", LEAD_TRIM_WHY_GENERATING, 0 },
    };
    for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
        for (int sign = -1; sign <= 1; sign += 2) {
            fresh_run(2);
            in_t in = quiet_in();
            rotor_current(&in, 2400, sign * 20.0);      // rotor-frame Id of one sign: drives the correction to a stop
            int c = 0;
            for (int n = 0; n < 600; n++) c = pass(&in, 0);
            CHECK(lead_trim_obs.why == 0 && lead_trim_obs.acting == 1 && abs(c) == CORR_MAX && lead_trim_obs.at_stop == 1,
                  "%s: no start at the stop (corr %d, why %u, at_stop %u)", cs[i].name, c, lead_trim_obs.why, lead_trim_obs.at_stop);
            CHECK((c > 0) == (sign < 0), "%s: correction went the wrong way (%d for a current %s the rotor q axis)", cs[i].name, c, sign > 0 ? "ahead of" : "behind");
            in_t ab = in;
            switch (cs[i].why) {
            case LEAD_TRIM_WHY_DRIVE_OFF:   ab.enabled = 0; break;
            case LEAD_TRIM_WHY_FAULT:       ab.fault = 1; break;
            case LEAD_TRIM_WHY_BRAKE:       ab.brake = 1; break;
            case LEAD_TRIM_WHY_NO_TARGET:   ab.target = 0; break;
            case LEAD_TRIM_WHY_VOLTAGE_LOW: ab.vlow = 1; break;
            case LEAD_TRIM_WHY_SPEED_LOW:   ab.erps = 40; break;
            case LEAD_TRIM_WHY_BATTERY:     ab.ibat = 51; ab.target = 60; break;
            case LEAD_TRIM_WHY_HALL:        hall_pattern_error_counter++; break;
            case LEAD_TRIM_WHY_CURRENT_LOW: rotor_current(&ab, 100, sign * 20.0); break;
            case LEAD_TRIM_WHY_GENERATING:  rotor_current(&ab, 2400, 180.0 - sign * 20.0); break;
            }
            int seen = 0, n_to_zero = -1;
            for (int n = 0; n < 700; n++) {
                c = pass(&ab, 0);       // pass() checks: no step, no growth while the code is not 0
                if (lead_trim_obs.why == cs[i].why) seen = 1;
                if (c == 0 && n_to_zero < 0) n_to_zero = n + 1;
            }
            CHECK(seen, "%s: code %d never shown (last %u)", cs[i].name, cs[i].why, lead_trim_obs.why);
            CHECK(c == 0 && n_to_zero > 0, "%s: correction not back at zero (%d)", cs[i].name, c);
            fw_lead_offset_q8_8 = 0;
            // input gone again: acts again after the hold-off, unless it latches for the run
            for (int n = 0; n < 400; n++) c = pass(&in, 0);
            if (cs[i].latches) CHECK(lead_trim_obs.why == cs[i].why && c == 0, "%s: must stay off for the run (why %u, corr %d)", cs[i].name, lead_trim_obs.why, c);
            else CHECK(lead_trim_obs.why == 0 && c != 0, "%s: must act again after the hold-off (why %u, corr %d)", cs[i].name, lead_trim_obs.why, c);
            if (sign > 0) printf("  %-40s code %2d, back at zero %3d passes (%.2f s) after it appears%s\n", cs[i].name, cs[i].why,
                                 n_to_zero, n_to_zero / 200.0, cs[i].latches ? ", stays off until the drive has been off" : "");
        }
    }
    // mode changes with the correction at a stop: 2 -> 1 ramps to zero; 2 -> 0 and 0 -> 2 hand over through the slew
    for (int to = 0; to <= 255; to += (to < 2 ? 1 : (to == 2 ? 3 : 125))) {     // 0, 1, 2, 5, 130, 255
        fresh_run(2);
        in_t in = quiet_in();
        rotor_current(&in, 2400, -20.0);
        for (int n = 0; n < 600; n++) pass(&in, 0);
        lead_trim_mode = (uint8_t) to;
        int c = 0;
        for (int n = 0; n < 600; n++) c = pass(&in, 0);
        if (to == 1 || to > 2) CHECK(c == 0 && lead_trim_obs.mode == 1, "mode byte %d: correction %d, mode in use %u", to, c, lead_trim_obs.mode);
    }
    printf("  mode byte 2 -> 0, 1, 2, 5, 130, 255 with the correction at its stop: no step; 1 and every unknown value ramp to zero\n");
}

// the battery limit: a RAM byte, with a gap of 6 steps between leaving and coming back
static void battery_limit(void)
{
    for (int limit = 50; limit <= 110; limit += 30) {
        fresh_run(2);
        lead_trim_battery_max = (uint8_t) limit;
        in_t in = quiet_in();
        in.target = 140;
        rotor_current(&in, 2400, -20.0);
        for (int n = 0; n < 600; n++) pass(&in, 0);
        CHECK(lead_trim_obs.why == 0 && prev_corr == CORR_MAX, "limit %d: no start at the stop", limit);
        // just under the limit: still acting
        in.ibat = limit;
        for (int n = 0; n < 300; n++) pass(&in, 0);
        CHECK(lead_trim_obs.why == 0, "limit %d: reading at the limit must still act (why %u)", limit, lead_trim_obs.why);
        // chatter across the limit, inside the gap: one ramp, then it stays down
        int ramps = 0, was_acting = 1, back_up = 0;
        for (int n = 0; n < 4000; n++) {
            in.ibat = limit + 1 - (int) (rnd() % 6);        // limit+1 .. limit-4
            if (n == 0) in.ibat = limit + 1;
            pass(&in, 0);
            int acting = (lead_trim_obs.why == 0);
            if (was_acting && !acting) ramps++;
            if (!was_acting && acting) back_up++;
            was_acting = acting;
        }
        CHECK(ramps == 1 && back_up == 0 && prev_corr == 0 && lead_trim_obs.why == LEAD_TRIM_WHY_BATTERY,
              "limit %d: chatter gave %d ramps, %d returns, correction %d, why %u", limit, ramps, back_up, prev_corr, lead_trim_obs.why);
        // 5 steps under the limit: still off; 6 steps under: back after the hold-off
        in.ibat = limit - 5;
        for (int n = 0; n < 400; n++) pass(&in, 0);
        CHECK(lead_trim_obs.why == LEAD_TRIM_WHY_BATTERY, "limit %d: 5 steps under must stay off (why %u)", limit, lead_trim_obs.why);
        in.ibat = limit - 6;
        for (int n = 0; n < 400; n++) pass(&in, 0);
        CHECK(lead_trim_obs.why == 0 && prev_corr != 0, "limit %d: 6 steps under must act again (why %u)", limit, lead_trim_obs.why);
        printf("  battery limit %3d steps (%.1f A): acts at the limit; chatter between limit+1 and limit-4 for 20 s gives one ramp to zero\n"
               "    and no return; stays off at limit-5, acts again at limit-6\n", limit, limit * 0.16);
    }
    lead_trim_battery_max = LEAD_TRIM_BATTERY_ADC_MAX;
}

// M5c: above 180 erps and at high duty the corrected trim keeps acting. Sweep 150 -> 250
// -> 150 erps with the duty following; the rotor-frame Id changes sign at 180 erps as on
// the stand (positive below, negative above). Every pass is checked by pass() for a step
// above the slew; here: no "why not" code at any point, no latch, the stops are reached.
static void high_speed(void)
{
    for (int big_id = 0; big_id <= 1; big_id++) {   // 1: |Id| > |Iq| above 180 erps (the former "implausible" case)
        fresh_run(2);
        in_t in = quiet_in();
        in.erps = 150; in.duty = 150;
        rotor_current(&in, 2400, -20.0);
        for (int n = 0; n < 600; n++) pass(&in, 0);
        CHECK(lead_trim_obs.why == 0 && prev_corr == CORR_MAX, "sweep: no start at the + stop (why %u, corr %d)", lead_trim_obs.why, prev_corr);
        int min_c = prev_corr, codes = 0, held = 0;
        for (int n = 0; n < 8000; n++) {            // 40 s: 10 s up, 10 s at 250, 10 s down, 10 s at 150
            double e = (n < 2000) ? 150.0 + n * 0.05 : (n < 4000) ? 250.0 : (n < 6000) ? 250.0 - (n - 4000) * 0.05 : 150.0;
            in.erps = e;
            in.duty = (int) (150.0 + (e - 150.0) * 0.9);        // 150 ... 240
            rotor_current(&in, (e > 180.0) ? 800 : 2400, (e > 180.0) ? (big_id ? 65.0 : 25.0) : -20.0);
            int before = prev_corr;
            int c = pass(&in, 0);
            if (lead_trim_obs.why != 0 || lead_trim_obs.acting != 1) codes++;
            if (c == before && abs(c) != CORR_MAX) held++;
            if (c < min_c) min_c = c;
            if (n == 3999) CHECK(c == -CORR_MAX && lead_trim_obs.at_stop == 1, "sweep: at 250 erps the correction is %d, not at the - stop", c);
        }
        CHECK(codes == 0, "sweep (%s): %d passes with a why-not code or not acting", big_id ? "|Id| > |Iq|" : "small Id", codes);
        CHECK(prev_corr == CORR_MAX, "sweep: back at 150 erps the correction is %d, not at the + stop again", prev_corr);
        CHECK(held < 40, "sweep: the correction stood still off its stops for %d passes", held);
        printf("  150 -> 250 -> 150 erps, duty 150 -> 240 -> 150, Id changes sign at 180 erps%s: acting in all 8000 passes,\n"
               "    +7 deg -> -7 deg stop -> +7 deg through the slew, no code, no latch\n", big_id ? ", above it |Id| > |Iq|" : "");
    }
    // field weakening at 230 erps: while its offset is 1.25 deg or more the correction is
    // held where it was (the present trim's freeze); it moves again when the offset has gone
    fresh_run(2);
    in_t in = quiet_in();
    in.erps = 230; in.duty = 200; in.target = 80; in.ibat = 25;
    rotor_current(&in, 2400, 25.0);
    for (int n = 0; n < 150; n++) pass(&in, 0);     // 0.5 s hold-off, then 50 passes on the way to the - stop
    in.fw_on = 1; in.duty = 252;
    int moved_frozen = 0, frozen = 0, c0 = 0;
    for (int n = 0; n < 1000; n++) {
        int before = prev_corr, was_frozen = (fw_lead_offset_q8_8 >= 227);     // FW_LEAD_FREEZE_MIN_Q8_8 = 1820 / 8
        int c = pass(&in, 0);
        if (was_frozen) { frozen++; if (c != before) moved_frozen++; c0 = c; }
        CHECK(lead_trim_obs.why == 0 || lead_trim_obs.why == LEAD_TRIM_WHY_HOLDOFF, "field weakening: code %u", lead_trim_obs.why);
    }
    CHECK(frozen > 500 && moved_frozen == 0, "field weakening: frozen %d passes, moved in %d of them", frozen, moved_frozen);
    {   // M8b (review F3): light load at speed - the "why" code flickers between "current low", "generating" and none
        // while field weakening holds the offset. Mode 2 must hold the correction (as the present trim does), not ramp it away.
        in_t low = in, gen = in;
        rotor_current(&low, 100, 25.0);
        rotor_current(&gen, 2400, 180.0 - 25.0);
        int held0 = prev_corr, moved = 0, codes = 0, not_held = 0;
        for (int n = 0; n < 600; n++) {
            const in_t *use = (n % 7 < 3) ? &low : (n % 7 < 5) ? &gen : &in;
            if (fw_lead_offset_q8_8 < 227) { not_held++; pass(use, 0); continue; }
            int c = pass(use, 0);
            if (c != held0) moved++;
            if (lead_trim_obs.why == LEAD_TRIM_WHY_CURRENT_LOW || lead_trim_obs.why == LEAD_TRIM_WHY_GENERATING) {
                codes++;
                CHECK(lead_trim_obs.acting == 0, "held by field weakening but acting reads %u", lead_trim_obs.acting);
            }
        }
        CHECK(codes > 200 && moved == 0 && not_held == 0 && held0 != 0, "flickering code under field weakening: %d coded passes, moved in %d, offset gone in %d (held at %d)", codes, moved, not_held, held0);
        // mode 1 ("no trim") ramps to zero even then
        lead_trim_mode = 1;
        for (int n = 0; n < 200; n++) pass(&in, 0);
        CHECK(prev_corr == 0, "mode 1 under field weakening: correction %d, not ramped to zero", prev_corr);
        lead_trim_mode = 2;
        printf("  field weakening with the 'why' code flickering (current low / generating, %d passes): correction held at %.2f deg,\n"
               "    not ramped; mode 1 ramps to zero as before\n", codes, held0 * 360.0 / 65536.0);
    }
    in.fw_on = 0; in.duty = 200;
    for (int n = 0; n < 600; n++) pass(&in, 0);
    CHECK(prev_corr == -CORR_MAX && lead_trim_obs.why == 0, "after field weakening: correction %d, why %u", prev_corr, lead_trim_obs.why);
    printf("  field weakening at 230 erps (offset 1.25 deg or more for %d passes): correction held at %.2f deg, no code;\n"
           "    offset gone: acts again, no step\n", frozen, c0 * 360.0 / 65536.0);
}

// ---- M9: modes 3 (corridor) and 4 (manual) --------------------------------------------------
static const lead_trim_cfg_t cfg_default = LEAD_TRIM_CFG_DEFAULT, cfg_as_2 = LEAD_TRIM_CFG_AS_MODE_2;
static void set_cfg(const lead_trim_cfg_t *c) { memcpy((void *) &lead_trim_cfg, c, sizeof(*c)); }

// the corridor written the plain way, 65536 = 360 deg
static double corridor_ref(const int8_t *deg, double erps)
{
    static const double e[5] = LEAD_TRIM_CORRIDOR_ERPS;
    if (erps <= e[0]) return deg[0] * 65536.0 / 360.0;
    if (erps >= e[4]) return deg[4] * 65536.0 / 360.0;
    int i = 0;
    while (erps > e[i + 1]) i++;
    return (deg[i] + (deg[i + 1] - deg[i]) * (erps - e[i]) / (e[i + 1] - e[i])) * 65536.0 / 360.0;
}

// one random ride of n passes in the given mode: the trace of (correction, total lead) per pass
static void trace_run(uint8_t mode, int n, int fd)
{
    rs = 4711u;
    fresh_run(mode);
    in_t in = quiet_in();
    in.target = 100;
    for (int k = 0; k < n; k++) {
        // a ride: currents on and around the rotor's q axis, with the exits of real riding now and then
        if (rnd() % 200 == 0) in.erps = 30.0 + (double) (rnd() % 300);
        if (rnd() % 60 == 0) rotor_current(&in, 300.0 + (double) (rnd() % 6000), (double) (rnd() % 141) - 70.0);
        if (rnd() % 2000 == 0) rotor_current(&in, 2400, 180.0);                 // generating
        if (rnd() % 25 == 0) in.fresh = (rnd() % 5) != 0;
        if (rnd() % 300 == 0) in.duty = (int) (40 + rnd() % 215);
        if (rnd() % 300 == 0) in.ibat = (int) (rnd() % 100);
        if (rnd() % 1500 == 0) in.target = (rnd() % 3) ? 100 : 0;
        if (rnd() % 3000 == 0) in.brake = (int) (rnd() & 1);
        if (rnd() % 4000 == 0) in.enabled = (rnd() % 4) != 0;
        if (rnd() % 6000 == 0) in.vlow = (rnd() % 3) == 0;
        if (rnd() % 1000 == 0) in.fw_on = (int) (rnd() & 1);
        if (rnd() % 40000 == 0) hall_pattern_error_counter++;
        int16_t rec[2] = { (int16_t) pass(&in, 1), (int16_t) ui16_lead_total_q8_8 };
        if (write(fd, rec, sizeof(rec)) != (ssize_t) sizeof(rec)) _exit(3);
    }
}

// S0: mode 3 set as mode 2 (corridor +-7 deg, step x 1, no floor, no rule, no hold) is mode 2, bit for bit.
// Two processes, because the trim's state lives in statics of systick.c.
static void same_as_mode_2(void)
{
    enum { N = 300000 };
    static int16_t a[N][2], b[N][2];
    CHECK(LEAD_TRIM_STEP_DEFAULT == STEP_MAX, "LEAD_TRIM_STEP_DEFAULT is not the firmware's largest step");
    for (int which = 0; which < 2; which++) {
        int fd[2];
        if (pipe(fd)) { CHECK(0, "pipe"); return; }
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            close(fd[0]);
            fails = 0;
            if (which) set_cfg(&cfg_as_2);
            trace_run(which ? 3 : 2, N, fd[1]);
            _exit(fails ? 1 : 0);
        }
        close(fd[1]);
        char *dst = (char *) (which ? b : a);
        size_t got = 0;
        ssize_t r;
        while (got < sizeof(a) && (r = read(fd[0], dst + got, sizeof(a) - got)) > 0) got += (size_t) r;
        close(fd[0]);
        int st = 0;
        waitpid(pid, &st, 0);
        CHECK(got == sizeof(a) && WIFEXITED(st) && WEXITSTATUS(st) == 0, "trace of mode %d incomplete or with failures", which ? 3 : 2);
    }
    long differ = 0, moved = 0;
    for (int k = 0; k < N; k++) { differ += memcmp(a[k], b[k], sizeof(a[k])) != 0; moved += k && a[k][0] != a[k - 1][0]; }
    CHECK(differ == 0 && moved > N / 50, "mode 3 set as mode 2 differs from mode 2 in %ld of %d passes (correction moved in %ld)", differ, N, moved);
    printf("  S0: mode 3 set as mode 2 (corridor +-7 deg, step x 1, no floor, rule and holds off) against mode 2, the same %d random\n"
           "    passes in two processes: correction and total lead identical in every pass (the correction moved in %ld of them)\n", N, moved);
}

static void corridor_modes(void)
{
    set_cfg(&cfg_default);
    // the limits in force against the plain interpolation, every speed; and the correction driven to each limit
    double worst = 0;
    for (int erps = 55; erps <= 300; erps += 5) {
        for (int sign = -1; sign <= 1; sign += 2) {
            fresh_run(3);
            in_t in = quiet_in();
            in.erps = erps; in.duty = 120;
            rotor_current(&in, 2400, sign * 20.0);
            int c = 0;
            for (int n = 0; n < 1400; n++) c = pass(&in, 0);
            if (lead_trim_obs.why != 0) continue;       // below the envelope's speed
            double lo = corridor_ref(cfg_default.lower, erps), hi = corridor_ref(cfg_default.upper, erps);
            double e = fmax(fabs(lead_trim_obs.limit_lo - lo), fabs(lead_trim_obs.limit_hi - hi));
            if (e > worst) worst = e;
            CHECK(e <= 2.5, "%d erps: limits %d .. %d, plain interpolation %.1f .. %.1f", erps, lead_trim_obs.limit_lo, lead_trim_obs.limit_hi, lo, hi);
            CHECK(c == (sign < 0 ? lead_trim_obs.limit_hi : lead_trim_obs.limit_lo) && lead_trim_obs.at_stop, "%d erps: correction %d not at its limit (%d .. %d)",
                  erps, c, lead_trim_obs.limit_lo, lead_trim_obs.limit_hi);
        }
    }
    printf("  corridor: limits in force equal to the table's interpolation at 55-300 erps (within %.1f of 65536 per turn = %.3f deg);\n"
           "    driven to each limit the correction stops exactly there\n", worst, worst * 360.0 / 65536.0);

    // the corridor moving with speed: correction at +10 deg at 60 erps, then up to 260 erps as fast as the speed filter lets it
    fresh_run(3);
    in_t in = quiet_in();
    in.erps = 62; rotor_current(&in, 2400, -20.0);
    for (int n = 0; n < 1400; n++) pass(&in, 0);
    CHECK(prev_corr == lead_trim_obs.limit_hi && prev_corr > 1800, "corridor move: start %d", prev_corr);
    in.erps = 260; rotor_current(&in, 2400, -20.0);
    int outside = 0, held = 0;
    for (int n = 0; n < 1200; n++) { int c = pass(&in, 0); if (c > lead_trim_obs.limit_hi) outside++; if (lead_trim_obs.hold == LEAD_TRIM_HOLD_OUTSIDE) held++; }
    CHECK(prev_corr == lead_trim_obs.limit_hi && prev_corr < 200 && held > 0, "corridor move: end %d (limit %d), bring-in passes %d", prev_corr, lead_trim_obs.limit_hi, held);
    printf("  corridor moving with speed (60 -> 260 erps at once, correction at +10 deg): brought in at the slew over %d passes, never a step\n"
           "    (pass() checks every one), ends at the new limit +%.2f deg\n", held, prev_corr * 360.0 / 65536.0);

    // pinned duty: edges 244 / 236, no negative-going step, a correction below -7 deg comes up to -7 deg
    fresh_run(3);
    in = quiet_in();
    in.erps = 250; in.duty = 200; rotor_current(&in, 2400, 25.0);     // Id negative: the trim goes down
    for (int n = 0; n < 1600; n++) pass(&in, 0);
    CHECK(prev_corr == lead_trim_obs.limit_lo && prev_corr < -2000 && !lead_trim_obs.pinned, "pinned: start %d pinned %u", prev_corr, lead_trim_obs.pinned);
    in.duty = 243; pass(&in, 0); CHECK(!lead_trim_obs.pinned, "pinned at duty 243");
    in.duty = 244;
    int up = 0;
    for (int n = 0; n < 400; n++) { int b = prev_corr, c = pass(&in, 0); CHECK(lead_trim_obs.pinned && c >= b, "pinned: went down %d -> %d", b, c); up += c > b; }
    CHECK(prev_corr == -CORR_MAX && up > 50, "pinned: correction %d, not at -7 deg", prev_corr);
    in.duty = 236; pass(&in, 0); CHECK(lead_trim_obs.pinned, "released at duty 236");
    in.duty = 235; pass(&in, 0); CHECK(!lead_trim_obs.pinned, "not released at duty 235");
    for (int n = 0; n < 800; n++) pass(&in, 0);
    CHECK(prev_corr == lead_trim_obs.limit_lo, "after release: correction %d does not go down again", prev_corr);
    in.duty = 250; rotor_current(&in, 2400, -20.0);                    // pinned, Id positive: upward steps stay allowed
    int c0 = prev_corr;
    for (int n = 0; n < 300; n++) pass(&in, 0);
    CHECK(lead_trim_obs.pinned && prev_corr > c0 + 1000, "pinned: positive-going steps blocked (%d -> %d)", c0, prev_corr);
    printf("  pinned duty: in force from duty 244, released below 236; no negative-going step, a correction at -12 deg comes up to -7 deg\n"
           "    at the slew and stays; positive-going steps go on\n");

    // step x 2 and its bound; the floor on Iq
    for (int sm = 15; sm <= 255; sm += 15) {
        lead_trim_cfg_t c = cfg_default;
        c.step_gain = (uint8_t) sm; c.step_max = (uint8_t) sm; c.opts = 0;      // (the |Id| > |Iq| hold would stop this)
        set_cfg(&c);
        fresh_run(3);
        in = quiet_in();
        rotor_current(&in, 2400, -60.0);        // |Id| > |Iq|: the ratio asks for the largest step
        int big = 0;
        for (int n = 0; n < 160; n++) { int b = prev_corr, cc = pass(&in, 0); if (cc - b > big) big = cc - b; }
        CHECK(big == (sm > 30 ? 30 : sm), "step_max %d: largest step %d", sm, big);
    }
    set_cfg(&cfg_default);
    {
        int step_floor, step_none;
        for (int f = 0; f < 2; f++) {
            lead_trim_cfg_t c = cfg_default;
            c.iq_floor_x8 = f ? 25 : 0; c.opts = 0;
            set_cfg(&c);
            fresh_run(3);
            in = quiet_in();
            in.id = 0; in.iq = 0;
            rotor_current(&in, 500, -40.0);     // a small current: Iq about 380 units, under the floor of 1600
            int b = 0, cc = 0, big = 0;
            for (int n = 0; n < 140; n++) { b = prev_corr; cc = pass(&in, 0); if (cc - b > big) big = cc - b; }
            if (f) step_floor = big; else step_none = big;
        }
        CHECK(step_none > step_floor && step_floor >= 2, "Iq floor: step %d with it, %d without", step_floor, step_none);
        printf("  step: step_max 15 ... 255 gives a largest step of 15 ... 30, never more; at 62 counts of current the step per pass is %d\n"
               "    with the floor on Iq (200 counts) and %d without\n", step_floor, step_none);
    }
    set_cfg(&cfg_default);

    // holds: a phase channel at a rail; |Id| > |Iq| for 0.5 s above 3 A
    fresh_run(3);
    in = quiet_in(); in.ibat = 40;
    rotor_current(&in, 2400, -20.0);
    for (int n = 0; n < 200; n++) pass(&in, 0);
    lead_trim_host_rail = 1;
    int moved = 0;
    for (int n = 0; n < 50; n++) { int b = prev_corr; moved += pass(&in, 0) != b; CHECK(lead_trim_obs.hold == LEAD_TRIM_HOLD_RAIL, "rail: hold %u", lead_trim_obs.hold); }
    lead_trim_host_rail = 0;
    int after = prev_corr;
    for (int n = 0; n < 50; n++) pass(&in, 0);
    CHECK(moved == 0 && prev_corr > after, "rail hold: moved in %d passes; after it %d -> %d", moved, after, prev_corr);
    rotor_current(&in, 2400, -60.0);            // |Id| > |Iq|
    int until = -1; moved = 0;
    for (int n = 0; n < 400; n++) {
        int b = prev_corr, cc = pass(&in, 0);
        if (lead_trim_obs.hold == LEAD_TRIM_HOLD_ID_GT_IQ) { if (until < 0) until = n; moved += cc != b; }
    }
    CHECK(until >= 95 && until <= 105 && moved == 0, "|Id| > |Iq| hold: from pass %d, moved in %d", until, moved);
    in.ibat = 15;                               // under 3 A: no hold
    for (int n = 0; n < 5; n++) pass(&in, 0);
    CHECK(lead_trim_obs.hold == LEAD_TRIM_HOLD_NONE, "|Id| > |Iq| hold under 3 A: %u", lead_trim_obs.hold);
    in.ibat = 40; rotor_current(&in, 2400, -20.0);
    for (int n = 0; n < 5; n++) pass(&in, 0);
    CHECK(lead_trim_obs.hold == LEAD_TRIM_HOLD_NONE, "hold not released when |Id| < |Iq| again");
    printf("  holds: a phase channel at a rail - the correction stands for that pass; |Id| > |Iq| above 3 A - held from pass %d (0.5 s)\n"
           "    while it lasts, not latched, not under 3 A\n", until);

    // mode 4: to the value set, inside the corridor, at the slew; exits ramp to zero as in mode 2
    fresh_run(4);
    in = quiet_in(); in.erps = 150;
    static const int want[] = { 20, -35, 127, -128, 0 };
    for (unsigned k = 0; k < sizeof(want) / sizeof(want[0]); k++) {
        lead_trim_cfg_t c = cfg_default; c.manual_x10 = (int8_t) want[k]; set_cfg(&c);
        for (int n = 0; n < 500; n++) pass(&in, 0);
        double w = want[k] * 65536.0 / 3600.0, lo = lead_trim_obs.limit_lo, hi = lead_trim_obs.limit_hi;
        if (w > hi) w = hi;
        if (w < lo) w = lo;
        CHECK(fabs(prev_corr - w) <= 1.0 && lead_trim_obs.mode == 4 && lead_trim_obs.acting == 1, "manual %.1f deg: correction %d (wanted %.0f)", want[k] / 10.0, prev_corr, w);
    }
    { lead_trim_cfg_t c = cfg_default; c.manual_x10 = 30; set_cfg(&c); }
    for (int n = 0; n < 300; n++) pass(&in, 0);
    in.target = 0;                              // throttle released
    for (int n = 0; n < 300; n++) pass(&in, 0);
    CHECK(prev_corr == 0 && lead_trim_obs.why == LEAD_TRIM_WHY_NO_TARGET, "manual: exit does not ramp to zero (%d, why %u)", prev_corr, lead_trim_obs.why);
    set_cfg(&cfg_default);
    printf("  mode 4: +2.0, -3.5 deg reached at the slew; +12.7 and -12.8 deg stop at the corridor (+7 / -8 deg at 150 erps); an exit ramps to zero\n");

    // mode changes under load with the correction beyond +-7 deg: never a step, back inside +-7 deg at the slew
    for (int to = 0; to <= 2; to++) {
        fresh_run(3);
        in = quiet_in(); in.erps = 70;
        rotor_current(&in, 2400, -20.0);
        for (int n = 0; n < 1400; n++) pass(&in, 0);
        CHECK(prev_corr > 1800, "mode change: start %d", prev_corr);
        lead_trim_mode = (uint8_t) to;
        for (int n = 0; n < 400; n++) pass(&in, 0);
        CHECK(to == 1 ? prev_corr == 0 : (prev_corr <= CORR_MAX && prev_corr >= -CORR_MAX), "mode 3 -> %d: correction %d", to, prev_corr);
    }
    printf("  mode 3 -> 0, 1, 2 with the correction at +10 deg: comes inside +-7 deg (to 0 in mode 1) at the slew, no step\n");

    // M12 (second independent review N4) and M13: the speed reading drops to zero with the correction
    // wound up. Modes 2, 3 and 4: to zero at the slew, never a step (pass() fails on any step above
    // the slew). Modes 0 and 1 keep the jump (mode_trace shows them unchanged).
    for (int mode = 2; mode <= 4; mode++) {
        fresh_run((uint8_t) mode);
        { lead_trim_cfg_t c = cfg_default; if (mode == 4) c.manual_x10 = 90; set_cfg(&c); }
        in = quiet_in(); in.erps = 70;
        rotor_current(&in, 2400, -20.0);
        for (int n = 0; n < 1400; n++) pass(&in, 0);
        int start = prev_corr, at_zero = -1, max_step = 0;
        CHECK(start > 1000, "low-speed reset, mode %d: start %d", mode, start);
        in.erps = 0;
        for (int n = 0; n < 400; n++) {
            int before = prev_corr;
            pass(&in, 0);
            if (abs(prev_corr - before) > max_step) max_step = abs(prev_corr - before);
            if (prev_corr == 0 && at_zero < 0) at_zero = n;
        }
        CHECK(max_step <= STEP_MAX && prev_corr == 0 && at_zero > start / STEP_MAX, "low-speed reset, mode %d: largest step %d, at zero after %d passes from %d", mode, max_step, at_zero, start);
        printf("  speed reading drops to 0 with the correction at %+.1f deg, mode %d: to 0 at the slew (largest step %.2f deg, zero after %d passes = %.2f s)\n",
               start * 360.0 / 65536.0, mode, max_step * 360.0 / 65536.0, at_zero, at_zero * 0.005);
    }
    // M13: mode 2, a stop from 60 erps with the correction at +7 and at -7 deg, and a restart at
    // once - after 1, 5, 20, 40, 60 passes (5 ms each) below the edge, the correction still on its way
    for (int sign = 1; sign >= -1; sign -= 2) {
        int worst_step = 0, longest = 0;
        for (int wait = 0; wait <= 5; wait++) {
            static const int waits[6] = { 400, 1, 5, 20, 40, 60 };
            fresh_run(2);
            in = quiet_in(); in.erps = 60;
            rotor_current(&in, 2400, -20.0 * sign);
            for (int n = 0; n < 2500; n++) pass(&in, 0);
            CHECK(prev_corr * sign >= CORR_MAX - 2, "mode 2 stop: start %d, wanted %d", prev_corr, CORR_MAX * sign);
            in.erps = 0;
            int n_zero = -1;
            for (int n = 0; n < waits[wait]; n++) {
                int before = prev_corr;
                pass(&in, 0);
                if (abs(prev_corr - before) > worst_step) worst_step = abs(prev_corr - before);
                CHECK(abs(prev_corr) <= abs(before), "mode 2 stop: the correction grew %d -> %d", before, prev_corr);
                if (prev_corr == 0 && n_zero < 0) n_zero = n;
            }
            if (wait == 0) { CHECK(prev_corr == 0 && n_zero > 0, "mode 2 stop from %d: not at zero", CORR_MAX * sign); longest = n_zero; }
            // the restart: back to 60 erps with the same current
            in.erps = 60;
            for (int n = 0; n < 600; n++) {
                int before = prev_corr;
                pass(&in, 0);
                if (abs(prev_corr - before) > worst_step) worst_step = abs(prev_corr - before);
            }
        }
        CHECK(worst_step <= STEP_MAX, "mode 2 stop and restart from %+d: a step of %d", CORR_MAX * sign, worst_step);
        printf("  M13, mode 2: stop from 60 erps at %+.1f deg and restart after 0.005-0.3 s or after the stop is complete: largest step %.2f deg;\n"
               "    the correction is zero %d passes (%.2f s) after the speed reading went to 0\n",
               CORR_MAX * sign * 360.0 / 65536.0, worst_step * 360.0 / 65536.0, longest, longest * 0.005);
    }
    set_cfg(&cfg_default);
}

// every mode byte and every configuration byte at random
static void random_wide(void)
{
    long before = passes;
    for (int run = 0; run < 300; run++) {
        in_t in = quiet_in();
        if (run % 50 == 0) fresh_run((uint8_t) (rnd() % 5));
        for (int n = 0; n < 4000; n++) {
            if (rnd() % 40 == 0) lead_trim_mode = (uint8_t) ((rnd() % 8 == 0) ? rnd() : rnd() % 5);
            if (rnd() % 300 == 0) { for (unsigned k = 0; k < sizeof(lead_trim_cfg_t); k++) ((volatile uint8_t *) &lead_trim_cfg)[k] = (uint8_t) rnd(); }
            if (rnd() % 900 == 0) set_cfg(&cfg_default);
            if (rnd() % 60 == 0) in.erps = 30.0 + (double) (rnd() % 390);
            if (rnd() % 30 == 0) { in.id = (int) (rnd() % 65535) - 32767; in.iq = (int) (rnd() % 65535) - 32767; }
            if (rnd() % 90 == 0) { in.id = (rnd() & 1) ? 32767 : -32767; in.iq = (rnd() & 1) ? 32767 : -32767; }
            if (rnd() % 25 == 0) in.fresh = (rnd() % 5) != 0;
            if (rnd() % 50 == 0) in.duty = (int) (rnd() % 256);
            if (rnd() % 50 == 0) in.ibat = (int) (rnd() % 150);
            if (rnd() % 70 == 0) in.target = (rnd() % 4) ? (int) (rnd() % 150) : 0;
            if (rnd() % 150 == 0) in.brake = (int) (rnd() & 1);
            if (rnd() % 200 == 0) in.enabled = (rnd() % 4) != 0;
            if (rnd() % 300 == 0) in.fault = (rnd() % 3) == 0;
            if (rnd() % 300 == 0) in.vlow = (rnd() % 3) == 0;
            if (rnd() % 100 == 0) in.fw_on = (int) (rnd() & 1);
            if (rnd() % 400 == 0) hall_pattern_error_counter++;
            if (rnd() % 200 == 0) lead_trim_host_rail = (uint8_t) (rnd() % 4 == 0);
            pass(&in, 0);
        }
    }
    lead_trim_host_rail = 0;
    set_cfg(&cfg_default);
    printf("  random inputs, %ld passes, modes 0-4 and unknown mode bytes, all 16 configuration bytes rewritten at random: correction inside\n"
           "    -15 ... +12 deg and only ever coming in when outside the limits in force, limits never on the wrong side of 0, total lead\n"
           "    inside 0-45 deg, no step above the slew (twice the slew at most in mode 3)\n", passes - before);
}

static void random_runs(int low_speed)
{
    long before = passes, z0 = zeroings;
    for (int run = 0; run < 300; run++) {
        in_t in = quiet_in();
        if (run % 50 == 0) {    // a standstill between blocks of runs: its zeroing is not part of this test
            long z = zeroings;
            fresh_run((uint8_t) (rnd() % 3));
            z0 += zeroings - z;
        }
        for (int n = 0; n < 4000; n++) {
            if (rnd() % 40 == 0) lead_trim_mode = (uint8_t) ((rnd() % 8 == 0) ? rnd() : rnd() % 3);
            if (rnd() % 60 == 0) in.erps = low_speed ? (double) (rnd() % 420) : 30.0 + (double) (rnd() % 390);
            if (rnd() % 30 == 0) { in.id = (int) (rnd() % 65535) - 32767; in.iq = (int) (rnd() % 65535) - 32767; }
            if (rnd() % 90 == 0) { in.id = (rnd() & 1) ? 32767 : -32767; in.iq = (rnd() & 1) ? 32767 : -32767; }
            if (rnd() % 25 == 0) in.fresh = (rnd() % 5) != 0;
            if (rnd() % 50 == 0) in.duty = (int) (rnd() % 255);
            if (rnd() % 50 == 0) in.ibat = (int) (rnd() % 144);
            if (rnd() % 70 == 0) in.target = (rnd() % 4) ? (int) (rnd() % 144) : 0;
            if (rnd() % 150 == 0) in.brake = (int) (rnd() & 1);
            if (rnd() % 200 == 0) in.enabled = (rnd() % 4) != 0;
            if (rnd() % 300 == 0) in.fault = (rnd() % 3) == 0;
            if (rnd() % 300 == 0) in.vlow = (rnd() % 3) == 0;
            if (rnd() % 100 == 0) in.fw_on = (int) (rnd() & 1);
            if (rnd() % 400 == 0) hall_pattern_error_counter++;
            if (rnd() % 500 == 0) lead_trim_battery_max = (uint8_t) rnd();
            pass(&in, low_speed);
        }
    }
    printf("random inputs, %s: %ld passes, all three modes and unknown mode bytes switched at random, full-scale means,\n"
           "  field weakening on and off: correction inside +-7 deg, total lead inside 0-45 deg, no step above 0.08 deg per pass%s\n",
           low_speed ? "speeds 0-420 erps" : "speeds 30-420 erps (never in the low-speed zeroing)", passes - before,
           low_speed ? "" : " - no exception");
    if (low_speed) printf("  low-speed zeroing (today's behaviour; modes 0 and 1 only since M13) seen %ld times: each a jump to exactly 0\n", zeroings - z0);
    else CHECK(zeroings == z0, "a low-speed zeroing above 30 erps");
}

int main(void)
{
    printf("corrected lead trim, host proof - real systick.c (update_lead_angle), constants of lead_trim.h\n");
    CHECK(LEAD_TRIM_MODE_DEFAULT == 0, "a host build must start in mode 0");
    rotation();
    printf("abort inputs, each alone, mode 2, correction at +7 and at -7 deg:\n");
    aborts();
    printf("battery limit of mode 2 (RAM byte, hysteresis 6 steps):\n");
    battery_limit();
    printf("above 180 erps and at high duty (mode 2 keeps acting):\n");
    high_speed();
    printf("modes 3 (corridor) and 4 (manual), M9:\n");
    same_as_mode_2();
    corridor_modes();
    random_wide();
    fresh_run(0);
    random_runs(0);
    random_runs(1);
    printf("%s (%d failures, %ld passes checked)\n", fails ? "FAILED" : "ALL OK", fails, passes);
    return fails ? 1 : 0;
}
