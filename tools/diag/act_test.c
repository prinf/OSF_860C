// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the Id regulator (hub task M17 items 2 and 3): firmware files foc_act.h / foc_act.c
 * unchanged (-DDIAG_HOST), beside build 107's acting step (ref107/, the files of commit 42ebe57).
 *   A. start values and the limits of the settings
 *   B. WITH THE START VALUES AND INSIDE BUILD 107'S ENVELOPE THE OUTPUT EQUALS BUILD 107'S, pass by
 *      pass: random runs with mode changes, exits, heartbeat loss, hall errors, the Id-above-Iq abort
 *   C. every place where it deliberately does NOT equal build 107, each shown by a vector
 *   D. the cases of the design analysis' simulation as vectors: pin crossing, give-back, every exit
 *      and hold cause, a bound moving past the angle, the taper, heartbeat loss from -12 deg,
 *      runaway with the sign reversed, the frame multiplier, gain and slew
 *   E. (M18 task 1) BESIDE BUILD 131 (ref131/, the files of commit fdd2882): the whole state struct equals build
 *      131's in every pass of parts A - D in which no setting is outside the new limits and no new rule is on, and
 *      over 2 x 10^6 random passes (start values; settings anywhere inside the new limits); vectors for the speed
 *      edge, the speed hold, the filtered speed, the Id-above-Iq test at full authority only, the four points of
 *      the M17 review taken in; the cycle of stand step 7a replayed with and without the edge
 *   F. (M18 task 2) the hunting counter; the ride variant's latches (the same file compiled with -DFOC_ACT_RIDE=1);
 *      the stand variant beside the file of task 1 (ref135/): its 60 bytes equal in every pass of every part
 *   G. (M18 task 3; M18e: +-9 deg) the ride variant's compiled bounds (the corridor inside +-9 deg), start values, the hold above
 *      200 erps, what can be set and what not; 10^6 random passes with every settings byte written at random
 *   H. (M18b, the independent review of M18) the hunting count without a blind zone round the run's starting angle;
 *      the runaway count not while the integrator is held; gain and slew fixed in the ride variant
 *   I. (M18d item B) what latches as hunting: three give-back turns inside 5 s (design analysis section I). The ten
 *      vectors of the analysis (hunt_vectors/, one line per pass) through the detector with its expected values, the
 *      six hand cases, and the turns on the regulator itself
 *   J. (M18d item A) the reg image's start: armed one second after the controller starts unless the brake is held
 *   K. (M18e) the reg-edge image's regulator: no hold; no negative-going step above 4.7 erps per volt of pack
 * In every pass of every part: the applied angle never moves by more than the slew in force, never
 * leaves the compiled bounds, and hold_trim / state / mode / seq are consistent.
 * usage: act_test           exit 0 = every check passed
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <math.h>
#include "foc_act.h"
#include "ref107/ref107.h"
#include "ref131/ref131.h"
#include "ref135/ref135.h"

// the same file compiled as the ride variant (-DFOC_ACT_RIDE=1): Makefile
void foc_act_step_ride(foc_act_t *act, const foc_act_in_t *in);
uint32_t foc_act_hunt_ride(foc_act_t *act, int32_t delta, uint32_t tracking, uint32_t giving);
// ... and as the reg-edge image has it (-DFOC_ACT_RIDE=1 -DFOC_ACT_RIDE_EDGE=1)
void foc_act_step_edge(foc_act_t *act, const foc_act_in_t *in);
uint32_t foc_act_hunt_edge(foc_act_t *act, int32_t delta, uint32_t tracking, uint32_t giving);
// the start rule of the reg images (M19f: in foc_act.c, called by systick.c with the reset reason)
uint32_t foc_act_start_rule_ride(uint8_t *passes, uint32_t reset_reason);
uint32_t foc_act_start_rule_edge(uint8_t *passes, uint32_t reset_reason);

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { if (fails < 25) { printf("  FAIL (line %d): ", __LINE__); printf(__VA_ARGS__); printf("\n"); } fails++; } } while (0)

static uint32_t rng = 20261204u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }
static int rnd_s(int amp) { return (int) (rnd() % (uint32_t) (2 * amp + 1)) - amp; }
#define DEG(q) ((q) * 360.0 / 65536.0)
#define Q(deg) ((int) ((deg) * 65536.0 / 360.0))

// ---- the corridor as systick.c computes it (lead_trim_corridor), start bytes of lead_trim.h
static const int c_erps[5] = { 60, 100, 150, 200, 250 };
static int c_up[5] = { 10, 10, 7, 3, 1 }, c_lo[5] = { -4, -4, -8, -10, -12 };
static int corridor(const int *deg, int erps, int dmin, int dmax)
{
    int d[5], i = 0, v = erps * 67;
    for (int k = 0; k < 5; k++) d[k] = deg[k] < dmin ? dmin : (deg[k] > dmax ? dmax : deg[k]);
    while ((i < 3) && (v >= c_erps[i + 1] * 67)) i++;
    int v0 = c_erps[i] * 67, v1 = c_erps[i + 1] * 67;
    if (v < v0) v = v0;
    if (v > v1) v = v1;
    return ((d[i] * (v1 - v) + d[i + 1] * (v - v0)) * 18204) / (100 * (v1 - v0));
}

// ---- the world one pass sees
typedef struct {
    int id, iq, erps, hall, fresh, trim_why, battery, duty, fw, fw_wants, trip_ready, trip_count, rail, hot;
    int erps_f;         // the filtered speed; -1: the same as erps
    int volt_mv, duty_pin;
    int start;          // reg image: what systick.c says about the start (FOC_ACT_START_*)
    int trip_release, trip_cut;     // M19b: the last trip's class and cut flags (systick.c)
} world_t;
static world_t W;
// this file is compiled as the stand variant (foc_act_t 84 bytes); the ride objects (reg-hold, reg-edge) have the reg
// images' 88 bytes - from M19b the trip counters at +84 ... +87 (foc_act.h). The struct lives in room for both.
static union { foc_act_t s; uint8_t raw[88]; } a_mem;
#define a (a_mem.s)
#define A_TRIPS_COUNTED (a_mem.raw[84])
#define A_TRIPS_RELEASE (a_mem.raw[85])
#define A_TRIP_CUT_LAST (a_mem.raw[86])
#define A_TRIP_CUT_OR   (a_mem.raw[87])
static long steps = 0, worst_step = 0;
static int worst_lo = 0, worst_hi = 0;
// build 131 beside every pass: equal while nothing of M18 is in force (reset_a() starts both again)
static int ref131_differs = 0;
static long ref131_same = 0, ref131_not_compared = 0;
// the pass of M18 task 1 (ref135/) beside every pass of the stand variant: its 60 bytes equal, always
static long ref135_same = 0;
// M18b (review finding 5): the count toward the runaway abort (bound_passes, offset 48) no longer runs in a pass in
// which a hold is in force. A pass that differs from an earlier build in that byte ONLY, with a hold shown, is the
// deliberate difference: counted here, and the earlier build's state is set to the present one's so that the passes
// after it are compared again.
static long runaway_held = 0;
static int only_bound_passes(const uint8_t *x, const uint8_t *y, int n)
{
    for (int k = 0; k < n; k++) if ((x[k] != y[k]) && (k != 48) && (k != 51)) return 0;
    return 1;
}
// M18c: offset 51, a reserved byte up to build 153, is now mech_max (the hunting detector's own, read by nothing in
// the regulator): the comparisons with the earlier builds leave it out
static int same_but_51(const uint8_t *x, const uint8_t *y, int n)
{
    for (int k = 0; k < n; k++) if ((x[k] != y[k]) && (k != 51)) return 0;
    return 1;
}
static int ride = 0;                    // 1: step() runs the ride variant (reg-hold), 2: the reg-edge one; nothing beside it
static void reset_a(void) { memset(&a_mem, 0, sizeof(a_mem)); ref131_reset(); ref131_differs = 0; ref135_reset(); }

static void good(void)
{
    memset(&W, 0, sizeof(W));
    W.erps = 90; W.battery = 12; W.duty = 120; W.trip_ready = 1; W.fresh = 1; W.iq = 125 * 8;
    W.erps_f = -1; W.volt_mv = 45800; W.duty_pin = 244;
    W.start = FOC_ACT_START_RESTART;    // (ride variant: the start decided, as off (M30: up to 269 code 2, the brake-held start) - the vectors then write the mode as the hub would; part J has the rule)
}
static void step(void)
{
    foc_act_in_t in;
    memset(&in, 0, sizeof(in));
    in.id = (int16_t) W.id; in.iq = (int16_t) W.iq; in.erps = (uint16_t) W.erps; in.hall_errors = (uint16_t) W.hall;
    int erps_f = (W.erps_f < 0) ? W.erps : W.erps_f;       // the corridor is read with the filtered speed (systick.c)
    // (the ride variant's compiled bounds are +-9 deg: FOC_ACT_HARD_*_DEG with FOC_ACT_RIDE; this file is compiled as the stand variant)
    in.corr_lo = (int16_t) corridor(c_lo, erps_f, ride ? -9 : FOC_ACT_HARD_LO_DEG, 0);
    in.corr_hi = (int16_t) corridor(c_up, erps_f, 0, ride ? 9 : FOC_ACT_HARD_HI_DEG);
    in.fresh = (uint8_t) W.fresh; in.trim_why = (uint8_t) W.trim_why; in.battery = (uint8_t) W.battery; in.duty = (uint8_t) W.duty;
    in.fw = (uint8_t) W.fw; in.fw_wants = (uint8_t) W.fw_wants; in.trip_ready = (uint8_t) W.trip_ready;
    in.trip_count = (uint8_t) W.trip_count; in.rail = (uint8_t) W.rail; in.duty_pin = (uint8_t) W.duty_pin;
    in.erps_f = (uint16_t) ((W.erps_f < 0) ? W.erps : W.erps_f); in.volt_mv = (uint16_t) W.volt_mv;
    in.start = (uint8_t) W.start;
    in.trip_release = (uint8_t) W.trip_release; in.trip_cut = (uint8_t) W.trip_cut;
    int before = a.delta_q8_8;
    // build 131 gets the same settings bytes and the same inputs. From the first pass in which something that
    // M18 changed is in force it is no longer compared: a setting outside the new limits (slew below 15, taper
    // above 420), a new rule switched on, a filtered speed other than the unfiltered one, or field weakening
    // asking for more with give-back on while the pin rule does not block (M17 review, finding 3)
    if (((a.flags & FOC_ACT_F_INIT) && ((a.slew < FOC_ACT_SLEW_MIN) || (a.taper_erps > FOC_ACT_TAPER_MAX)))
        || a.hold_erps || a.neg_edge_x10 || (a.opts & 0xF0u) || (in.erps_f != in.erps)
        || ((a.opts & FOC_ACT_OPT_GIVE) && in.fw_wants && !((a.opts & FOC_ACT_OPT_PIN) && (in.duty >= in.duty_pin)))) ref131_differs = 1;
    if (ride) {
        if (ride == 2) foc_act_step_edge(&a, &in); else foc_act_step_ride(&a, &in);
    } else {
    ref131_settings((const uint8_t *) &a + 4);
    ref131_step(&in);
    ref135_settings((const uint8_t *) &a);
    ref135_step(&in);
    foc_act_step(&a, &in);
    if (!same_but_51((const uint8_t *) &a, ref135_state(), REF135_STATE_BYTES)) {
        const uint8_t *x = (const uint8_t *) &a, *y = ref135_state();
        if (a.hold && (a.bound_passes == 0) && only_bound_passes(x, y, REF135_STATE_BYTES)) {
            runaway_held++;
            ref135_load(x);
            if (!ref131_differs && only_bound_passes(x, ref131_state(), REF131_STATE_BYTES)) ref131_load(x);
        } else {
            int k = 0;
            while (x[k] == y[k]) k++;
            CHECK(0, "NOT EQUAL TO M18 TASK 1 (build 135): first different byte at offset %d (%u, build 135 %u)", k, x[k], y[k]);
        }
    }
    ref135_same++;
    CHECK(a.latch == 0, "the stand variant set a session latch");
    if (ref131_differs) {
        ref131_not_compared++;
    } else {
        ref131_same++;
        if (!same_but_51((const uint8_t *) &a, ref131_state(), REF131_STATE_BYTES)) {
            const uint8_t *x = (const uint8_t *) &a, *y = ref131_state();
            int k = 0;
            while (x[k] == y[k]) k++;
            CHECK(0, "NOT EQUAL TO BUILD 131: first different byte at offset %d (%u, build 131 %u)", k, x[k], y[k]);
            ref131_differs = 1;
        }
    }
    }
    steps++;
    long d = labs((long) a.delta_q8_8 - before);
    if (d > worst_step) worst_step = d;
    if (a.delta_q8_8 < worst_lo) worst_lo = a.delta_q8_8;
    if (a.delta_q8_8 > worst_hi) worst_hi = a.delta_q8_8;
    CHECK(d <= a.slew && a.slew <= FOC_ACT_SLEW_MAX, "applied angle moved %ld in one pass (slew %u)", d, a.slew);
    CHECK(a.delta_q8_8 >= FOC_ACT_HARD_LO_Q8_8 && a.delta_q8_8 <= FOC_ACT_HARD_HI_Q8_8, "applied angle %d beyond the compiled bounds", a.delta_q8_8);
    if (ride) CHECK(a.delta_q8_8 >= -1638 && a.delta_q8_8 <= 1638 && a.bound_lo >= -1638 && a.bound_hi <= 1638, "ride variant: angle %d, bounds %d / %d beyond +-9 deg", a.delta_q8_8, a.bound_lo, a.bound_hi);
    CHECK(a.bound_lo >= FOC_ACT_HARD_LO_Q8_8 && a.bound_lo <= 0 && a.bound_hi <= FOC_ACT_HARD_HI_Q8_8 && a.bound_hi >= 0
          && a.bound_hi <= (int) a.cap_q8_8 && a.bound_lo >= -(int) a.cap_q8_8, "bounds %d / %d", a.bound_lo, a.bound_hi);
    CHECK(a.delta_wanted >= a.bound_lo && a.delta_wanted <= a.bound_hi || a.state == FOC_ACT_STATE_OUT || a.state == FOC_ACT_STATE_IDLE,
          "wanted angle %d outside the bounds %d / %d while running", a.delta_wanted, a.bound_lo, a.bound_hi);
    CHECK(a.hold_trim == (uint8_t) ((a.state == FOC_ACT_STATE_ACT) || (a.delta_q8_8 != 0)), "hold_trim %u with state %u, angle %d", a.hold_trim, a.state, a.delta_q8_8);
    CHECK(!(a.seq & 1u), "seq odd after a pass");
    CHECK(a.state != FOC_ACT_STATE_ACT || a.mode == FOC_ACT_MODE_ACT, "acting with mode %u", a.mode);
    CHECK(a.delta_q8_8 == 0 || a.state != FOC_ACT_STATE_IDLE, "angle applied in state idle");
    CHECK(!(a.flags & FOC_ACT_F_GIVING) || a.state == FOC_ACT_STATE_ACT, "field weakening made to wait while not acting");
}
static void fresh_start(void) { reset_a(); good(); step(); }
// the whole range opened, as the hub would after the widening steps
static void widen(void)
{
    a.cap_q8_8 = FOC_ACT_CAP_MAX; a.taper_erps = FOC_ACT_TAPER_MAX; a.batt_limit = 255; a.duty_limit = 255; a.gen_counts = 30;
}
// plant: Id (counts) = gain x (applied angle in deg - optimum)
static double plant_opt = 0.0, plant_gain = -18.0;
static void plant(void) { W.id = (int) (8.0 * plant_gain * (DEG(a.delta_q8_8) - plant_opt)); }
static void run(int passes, int with_plant)
{
    while (passes--) {
        a.heartbeat = 200;      // the hub's write
        if (with_plant) plant();
        step();
    }
}
// acting and settled at about `deg` (the plant's optimum), everything opened
static void settle(double deg, int erps)
{
    fresh_start();
    widen();
    W.erps = erps;
    a.mode = FOC_ACT_MODE_ACT;
    plant_opt = deg; plant_gain = -18.0;
    run(1200, 1);
    CHECK(a.state == FOC_ACT_STATE_ACT && abs(a.delta_q8_8 - Q(deg)) < 40, "settle at %.1f deg / %d erps: state %u, angle %.2f deg (bounds %.2f / %.2f)",
          deg, erps, a.state, DEG(a.delta_q8_8), DEG(a.bound_lo), DEG(a.bound_hi));
}

// ---- build 107 beside it
static ref107_out_t R;
static void ref_step(void)
{
    ref107_in_t i;
    memset(&i, 0, sizeof(i));
    i.id = (int16_t) W.id; i.iq = (int16_t) W.iq; i.erps = (uint16_t) W.erps; i.hall_errors = (uint16_t) W.hall;
    i.fresh = (uint8_t) W.fresh; i.trim_why = (uint8_t) W.trim_why; i.battery = (uint8_t) W.battery; i.duty = (uint8_t) W.duty;
    i.fw = (uint8_t) W.fw; i.trip_ready = (uint8_t) W.trip_ready; i.hot = (uint8_t) W.hot;
    ref107_step(&i, &R);
}
static void pair_start(void)
{
    fresh_start();
    ref107_reset();
    ref_step();
}
static void pair_mode(int m) { a.mode = (uint8_t) m; ref107_mode((uint8_t) m); }
static void pair_run(int passes, int with_plant)
{
    while (passes--) {
        a.heartbeat = 200; ref107_heartbeat(200);
        if (with_plant) plant();
        step();
        ref_step();
    }
}
// both acting and settled at `deg` inside build 107's envelope
static void pair_settle(double deg)
{
    pair_start();
    pair_mode(2);
    plant_opt = deg; plant_gain = -18.0;
    pair_run(800, 1);
    CHECK(a.state == 2 && R.state == 2 && a.delta_q8_8 == R.delta && abs(a.delta_q8_8 - Q(deg)) < 30, "pair settle: %d / %d", a.delta_q8_8, R.delta);
}

#include "act_test_e.h"
#include "act_test_f.h"
#include "act_test_g.h"
#include "act_test_h.h"
#include "act_test_i.h"
#include "act_test_j.h"
#include "act_test_k.h"
#include "act_test_l.h"

int main(void)
{
    printf("Id regulator host test - firmware files foc_act.h, foc_act.c (-DDIAG_HOST); build 107's beside them (ref107/)\n");

    // =========================================================== A. start values, limits
    reset_a();
    good();
    step();
    CHECK(a.hold_erps == 0 && a.neg_edge_x10 == 0, "start values of M18's settings");
    CHECK(a.mode == 0 && a.cap_q8_8 == 364 && a.authority_pct == 100 && a.opts == 0x0F && a.taper_erps == 150 && a.batt_limit == 31
          && a.duty_limit == 200 && a.frame_x16 == 0 && a.gen_counts == 0 && a.gain_x2 == 0 && a.slew == 15 && a.start == 0 && a.mode_seen == 0,
          "start values");
    CHECK(a.bound_hi == 364 && a.bound_lo == -364 && a.state == 0 && a.delta_q8_8 == 0, "start: bounds %d / %d", a.bound_lo, a.bound_hi);
    a.cap_q8_8 = 60000; a.authority_pct = 250; a.opts = 0xFF; a.frame_x16 = 200; a.gen_counts = 255; a.gain_x2 = 9; a.slew = 99; a.mode = 7; a.taper_erps = 9999;
    step();
    CHECK(a.cap_q8_8 == 2184 && a.authority_pct == 100 && a.opts == 0x1F && a.taper_erps == 420 && a.frame_x16 == 32 && a.gen_counts == 100 && a.gain_x2 == 1 && a.slew == 30,
          "limits of the settings: cap %u pct %u opts %02X frame %u gen %u gain %u slew %u", a.cap_q8_8, a.authority_pct, a.opts, a.frame_x16, a.gen_counts, a.gain_x2, a.slew);
    CHECK(a.state == 0 && a.delta_q8_8 == 0, "a mode number that is none must be off");
    a.slew = 0;
    step();
    CHECK(a.slew == 15, "slew 0");
    a.slew = 14;
    step();
    CHECK(a.slew == 15, "slew 14");
    {   // whatever the corridor bytes and the settings say: never beyond -12 / +10 deg
        int up0[5], lo0[5];
        memcpy(up0, c_up, sizeof(up0)); memcpy(lo0, c_lo, sizeof(lo0));
        for (int k = 0; k < 5; k++) { c_up[k] = 127; c_lo[k] = -128; }
        fresh_start();
        widen();
        step();
        CHECK(a.bound_hi == FOC_ACT_HARD_HI_Q8_8 && a.bound_lo == FOC_ACT_HARD_LO_Q8_8, "corridor bytes at their ends: bounds %d / %d", a.bound_lo, a.bound_hi);
        for (int k = 0; k < 5; k++) { c_up[k] = -50; c_lo[k] = 50; }       // on the wrong side of 0
        step();
        CHECK(a.bound_hi == 0 && a.bound_lo == 0, "corridor bytes on the wrong side of 0: bounds %d / %d", a.bound_lo, a.bound_hi);
        memcpy(c_up, up0, sizeof(up0)); memcpy(c_lo, lo0, sizeof(lo0));
    }
    printf("A. start values: mode 0, cap 2.00 deg, authority 100 %%, taper from 150 erps, battery hold from 31 steps, duty hold above 200,\n"
           "   frame 0, generating at Iq <= 0, gain x 1, slew 15, pin rule / give-back / both aborts on. Limits written back: cap 12 deg,\n"
           "   authority 100 %%, frame 2 steps, generating 100 counts, gain x 2, slew 15 ... 30, taper 420 erps. Bounds never beyond -12 / +10 deg.\n");

    // =========================================================== B. equal to build 107 inside its envelope
    {
        long passes = 0, acting = 0, dry = 0, exits = 0, ab[6] = { 0 }, left = 0, mode_changes = 0;
        for (int sc = 0; sc < 400; sc++) {
            pair_start();
            int mode = 0, dead = 0, ev_why = 0, ev_left = 0, block = 0, big = 0, big_sign = 1;
            double opt = 0.0;
            int erps = 60 + (int) (rnd() % 91u), hall = 0;
            ref107_out_t Rb = R;
            for (int p = 0; p < 6000; p++) {
                if (rnd() % 400u == 0) { mode = (int) (rnd() % 3u); pair_mode(mode); mode_changes++; }
                if (!dead && (rnd() % 3000u == 0)) dead = 150 + (int) (rnd() % 250u);
                if (dead) dead--; else { a.heartbeat = 200; ref107_heartbeat(200); }
                erps += rnd_s(1);
                if (erps < 40) erps = 40;
                if (erps > 150) erps = 150;
                if (!ev_left && (rnd() % 1500u == 0)) { ev_why = 1 + (int) (rnd() % 5u); ev_left = 5 + (int) (rnd() % 146u); }
                if (ev_left) ev_left--;
                if (!block && (rnd() % 2500u == 0)) block = 100;
                if (block) block--;
                if (rnd() % 4000u == 0) hall++;
                if (rnd() % 2000u == 0) opt = rnd_s(150) / 100.0;
                if (!big && (rnd() % 5000u == 0)) big = 160;
                good();
                W.erps = erps; W.hall = hall; W.trim_why = ev_left ? ev_why : 0; W.trip_ready = !block;
                W.battery = (int) (rnd() % 31u); W.duty = 30 + (int) (rnd() % 171u); W.fresh = (rnd() % 10u != 0);
                W.iq = 1000 + rnd_s(600);
                if (big) {
                    big--;
                    if ((big % 10) == 0) big_sign = -big_sign;      // |Id| above |Iq|, but not long enough one way to sit at the limit
                    W.id = big_sign * (W.iq + 900);
                } else {
                    W.id = (int) (8.0 * -18.0 * (DEG(a.delta_q8_8) - opt)) + rnd_s(40);
                }
                step();
                ref_step();
                passes++;
                if (R.abort == 1) {             // build 107's "integrator at its limit": outside what part B covers (part C)
                    left++;
                    pair_mode(0); mode = 0;
                }
                int same = (a.delta_q8_8 == R.delta) && (a.delta_wanted == R.wanted) && (a.state == R.state) && (a.hold_trim == R.hold_trim)
                        && (a.abort == R.abort) && (a.entries == R.entries) && (a.exits == R.exits) && ((a.why == 0) == (R.why == 0));
                if (!same && R.abort != 1) {
                    CHECK(0, "run %d pass %d: angle %d / %d, wanted %d / %d, state %u / %u, abort %u / %u, why %u / %u (new / build 107)",
                          sc, p, a.delta_q8_8, R.delta, a.delta_wanted, R.wanted, a.state, R.state, a.abort, R.abort, a.why, R.why);
                    break;
                }
                if (a.state == 2) acting++;
                if (a.state == 1) dry++;
                if (R.exits != Rb.exits) exits++;
                if (R.abort && !Rb.abort && R.abort < 6) ab[R.abort]++;
                Rb = R;
            }
        }
        CHECK(left == 0, "%ld times build 107 aborted with the integrator at its limit: the runs left the envelope part B is meant to cover", left);
        CHECK(acting > 300000 && dry > 300000 && exits > 500 && ab[2] > 20 && ab[3] > 20 && ab[5] > 20, "part B did not exercise enough: acting %ld dry %ld exits %ld aborts %ld %ld %ld",
              acting, dry, exits, ab[2], ab[3], ab[5]);
        printf("B. start values, inside build 107's envelope (60 ... 150 erps, battery below 31, duty 200 or below, no field weakening, the trim's\n"
               "   'may act' or one of its exits 1 ... 5, trip ready or blocked): %ld passes in 400 random runs, %ld acting, %ld dry, %ld mode changes,\n"
               "   %ld exits, aborts Id-above-Iq %ld / hall %ld / heartbeat %ld - applied angle, wanted angle, state, hold_trim, abort and the\n"
               "   entry and exit counts EQUAL BUILD 107'S IN EVERY PASS\n", passes, acting, dry, mode_changes, exits, ab[2], ab[3], ab[5]);
    }

    // =========================================================== C. where it deliberately differs from build 107
    printf("C. deliberately NOT as build 107 (each line: build 107 | now):\n");
    {   // 1. speed above 150 erps
        pair_settle(1.0);
        int n107 = -1;
        for (int e = 150; e <= 185; e++) {
            W.erps = e;
            pair_run(40, 1);
            if ((n107 < 0) && (R.state != 2)) n107 = e;
            if (e == 165) CHECK(a.state == 2 && a.bound_hi == 182 && a.delta_q8_8 <= 182 && R.delta == 0, "165 erps: bound %d angle %d | %d", a.bound_hi, a.delta_q8_8, R.delta);
        }
        CHECK(n107 == 161 && a.state == 2 && a.bound_hi == 0 && a.bound_lo == 0 && a.delta_q8_8 == 0 && a.exits == 0, "taper: build 107 left at %d; now state %u bounds %d / %d", n107, a.state, a.bound_lo, a.bound_hi);
        printf("   1. speed above 150 erps: exit above 160 (ramp to 0, hold-off) | the bounds shrink from 150 to 0 at 180 erps, no exit (165 erps: +-1.00 deg)\n");
    }
    {   // 2. battery limit, 3. duty limit: exit | hold
        for (int k = 0; k < 2; k++) {
            pair_settle(-1.2);
            int before = a.delta_q8_8;
            if (k == 0) W.battery = 40; else W.duty = 210;
            W.id = 300;                         // would move the integrator
            pair_run(60, 0);
            CHECK(R.state != 2 && R.delta == 0 && a.state == 2 && a.delta_q8_8 == before && a.hold == (k ? FOC_ACT_HOLD_DUTY : FOC_ACT_HOLD_BATTERY) && a.exits == 0,
                  "limit %d: build 107 state %u angle %d; now state %u angle %d (was %d) hold %u", k, R.state, R.delta, a.state, a.delta_q8_8, before, a.hold);
            W.battery = 12; W.duty = 120;
            pair_run(1, 0);
            CHECK(a.hold == 0 && a.integ != (before << 5), "limit %d: not running on at once", k);
        }
        printf("   2. battery reading 31 steps or more: exit | hold (integrator frozen, the angle stays, on again in the next pass)\n"
               "   3. duty step above 200: exit | hold\n");
    }
    {   // 4. field-weakening offset
        pair_settle(-1.2);
        int before = a.delta_q8_8;
        W.fw = 1; W.id = -300;
        pair_run(60, 0);
        CHECK(R.delta == 0 && a.state == 2 && a.delta_q8_8 == before && a.hold == FOC_ACT_HOLD_NEG_BLOCKED, "fw, Id negative: %d | %d hold %u", R.delta, a.delta_q8_8, a.hold);
        W.id = 300;
        pair_run(20, 0);
        CHECK(a.delta_q8_8 > before && a.hold == 0, "fw, Id positive: the angle must still go up (%d from %d)", a.delta_q8_8, before);
        printf("   4. field-weakening offset not 0: exit | only negative-going steps are not taken\n");
    }
    {   // 5. current low, generating (build 107: through the trim's code)
        for (int k = 0; k < 2; k++) {
            pair_settle(-1.2);
            int before = a.delta_q8_8;
            if (k == 0) { W.id = 50; W.iq = 60; W.trim_why = 12; } else { W.id = 300; W.iq = -80; W.trim_why = 15; }
            pair_run(60, 0);
            CHECK(R.delta == 0 && a.state == 2 && a.delta_q8_8 == before && a.hold == (k ? FOC_ACT_HOLD_GENERATING : FOC_ACT_HOLD_CURRENT_LOW),
                  "case %d: %d | %d hold %u", k, R.delta, a.delta_q8_8, a.hold);
        }
        printf("   5. mean current under 20 counts, or Iq not positive: exit (the trim's code) | hold\n");
    }
    {   // 6. the trim's other codes: its battery limit (9), hall latch (11), hold-off (14)
        static const int codes[3] = { 9, 11, 14 };
        for (int k = 0; k < 3; k++) {
            pair_settle(1.0);
            W.trim_why = codes[k];
            pair_run(60, 1);
            CHECK(R.delta == 0 && R.state != 2 && a.state == 2 && abs(a.delta_q8_8 - Q(1.0)) < 30, "trim code %d: %d | %d", codes[k], R.delta, a.delta_q8_8);
        }
        // consequence: after an exit the trim shows its hold-off (14) for 100 passes; build 107 waited for it, then its own
        pair_settle(1.0);
        W.trim_why = 3;
        pair_run(40, 1);
        int n_new = -1, n_ref = -1;
        for (int p = 0; p < 400; p++) {
            W.trim_why = (p < 100) ? 14 : 0;
            pair_run(1, 1);
            if ((n_new < 0) && (a.state == 2)) n_new = p + 1;
            if ((n_ref < 0) && (R.state == 2)) n_ref = p + 1;
        }
        CHECK(n_new == 101 && n_ref == 201, "back after an exit: %d | %d passes", n_ref, n_new);
        printf("   6. the trim's battery limit (8 A in the stand image), its hall latch, its hold-off: exit | not looked at. So: back %d passes\n"
               "      (%.1f s) after an exit ends | %d passes (%.1f s)\n", n_ref, n_ref * 0.005, n_new, n_new * 0.005);
    }
    {   // 7. a phase sample above 650 counts
        pair_settle(1.0);
        W.hot = 1;
        pair_run(5, 1);
        CHECK(R.abort == 4 && a.abort == 0 && a.state == 2, "phase sample: abort %u | %u", R.abort, a.abort);
        printf("   7. a phase sample above 650 counts in the last second: latched abort | nothing (dropped; a counted trip is an exit, 9)\n");
    }
    {   // 8. integrator at its limit
        pair_start();
        pair_mode(2);
        W.id = 600; W.iq = 1500;                // asks for more than 2 deg, |Id| below |Iq|
        pair_run(400, 0);
        CHECK(R.abort == 1 && a.abort == 0 && a.state == 2 && a.delta_q8_8 == 364 && (a.flags & FOC_ACT_F_AT_BOUND), "at the limit: abort %u | %u, angle %d", R.abort, a.abort, a.delta_q8_8);
        printf("   8. integrator at its limit for 0.5 s: latched abort | no abort at a bound made by the cap, the authority or the taper (flag and\n"
               "      record count it); the runaway abort is for the corridor's own limit (part D)\n");
    }
    {   // 9. a trip counted
        pair_settle(1.0);
        W.trip_count = 1;
        pair_run(1, 1);
        CHECK(a.why == FOC_ACT_WHY_TRIP && a.state == FOC_ACT_STATE_OUT && R.state == 2, "trip counted: why %u state %u | build 107 state %u", a.why, a.state, R.state);
        pair_run(30, 1);
        CHECK(a.delta_q8_8 == 0 && a.why == FOC_ACT_WHY_HOLDOFF && a.abort == 0, "trip counted: angle %d why %u", a.delta_q8_8, a.why);
        printf("   9. the phase-current trip count moved: nothing by itself (only 'trip not ready') | exit with hold-off, no latch\n");
    }
    {   // 10. the compiled bound
        printf("  10. compiled bound of the applied angle: +-3 deg | -12 / +10 deg; authority: +-2 deg, settable downward only | cap (start 2 deg,\n"
               "      settable to 12) x authority %% of the corridor\n"
               "  11. the lead trim while the angle is applied: held where it is | treated as mode 1, its correction goes to 0 at its slew\n"
               "      (systick.c; shown on the compiled image, not here)\n");
    }

    // =========================================================== D. the cases of the analysis' simulation
    printf("D. vectors:\n");
    {   // pin crossing
        settle(-5.0, 240);
        int at = a.delta_q8_8;
        plant_opt = -9.0;                       // Id negative: wants a more negative angle
        int first_block = -1, moved_before = 0;
        for (int d = 230; d <= 250; d++) {
            W.duty = d;
            int b = a.delta_q8_8;
            run(4, 1);
            if (a.delta_q8_8 < b) moved_before = d;
            if ((first_block < 0) && (a.hold == FOC_ACT_HOLD_NEG_BLOCKED)) first_block = d;
        }
        int frozen = a.delta_q8_8;
        CHECK(first_block == 244 && moved_before == 243 && frozen < at && (a.flags & FOC_ACT_F_PINNED), "pin: first blocked at duty %d, last move at %d", first_block, moved_before);
        run(200, 1);
        CHECK(a.delta_q8_8 == frozen, "pinned: the angle went on (%d -> %d)", frozen, a.delta_q8_8);
        int release = -1;
        for (int d = 250; d >= 230; d--) {
            W.duty = d;
            run(4, 1);
            if ((release < 0) && (a.delta_q8_8 < frozen)) release = d;
        }
        CHECK(release == 235, "pin released at duty %d", release);
        plant_opt = -1.0;                       // while pinned a positive-going step is still taken
        W.duty = 250;
        run(300, 1);
        CHECK(abs(a.delta_q8_8 - Q(-1.0)) < 40, "pinned: positive-going steps must go on (%.2f deg)", DEG(a.delta_q8_8));
        a.opts &= (uint8_t) ~FOC_ACT_OPT_PIN;
        plant_opt = -6.0;
        run(600, 1);
        CHECK(abs(a.delta_q8_8 - Q(-6.0)) < 40, "pin rule switched off: the angle must follow (%.2f deg)", DEG(a.delta_q8_8));
        printf("   pin crossing (240 erps, Id asking for a more negative angle while the duty rises 230 -> 250 -> 230): negative-going steps stop\n"
               "     at duty 244, resume at 235; positive-going steps go on while pinned; switched off in opts it follows\n");
    }
    {   // give-back at full throttle
        settle(-5.0, 260);
        int start = a.delta_q8_8;
        W.duty = 252; W.fw_wants = 1;
        plant_opt = -9.0;
        int n = 0, flag_while_negative = 1, worst = 0;
        while ((a.delta_q8_8 < 0) && (n < 1000)) {
            int b = a.delta_q8_8;
            run(1, 1);
            n++;
            if (a.delta_q8_8 - b > worst) worst = a.delta_q8_8 - b;
            if (b < 0 && !(a.flags & FOC_ACT_F_GIVING)) flag_while_negative = 0;
            CHECK(a.delta_q8_8 >= b, "give-back went the wrong way");
        }
        CHECK(n == (-start + 8) / 9 && worst == 9 && flag_while_negative, "give-back: %d passes from %d units, largest step %d", n, start, worst);
        run(1, 1);
        CHECK(a.delta_q8_8 == 0 && !(a.flags & FOC_ACT_F_GIVING) && a.integ == 0, "give-back ended: angle %d flags %02X", a.delta_q8_8, a.flags);
        W.fw = 1;                               // field weakening now grows: the angle stays at 0 against a negative Id
        run(300, 1);
        CHECK(a.delta_q8_8 == 0, "at the pin with field weakening the angle left 0 (%d)", a.delta_q8_8);
        // field weakening stops wanting more half-way: the give-back stops there
        settle(-5.0, 260);
        W.duty = 252; W.fw_wants = 1; plant_opt = -9.0;
        run(40, 1);
        int half = a.delta_q8_8;
        W.fw_wants = 0;
        run(100, 1);
        CHECK(half > start && half < 0 && a.delta_q8_8 == half && !(a.flags & FOC_ACT_F_GIVING), "give-back stopped half-way: %d then %d", half, a.delta_q8_8);
        // dry mode: computed, and field weakening is NOT made to wait
        fresh_start(); widen(); W.erps = 260; a.mode = 1; W.id = -400;
        run(600, 0);
        int dry_at = a.delta_wanted;
        W.duty = 252; W.fw_wants = 1;
        run(50, 0);
        CHECK(dry_at < -500 && a.delta_wanted == dry_at + 50 * 9 && a.delta_q8_8 == 0 && !(a.flags & FOC_ACT_F_GIVING), "dry give-back: %d -> %d flags %02X", dry_at, a.delta_wanted, a.flags);
        // switched off
        settle(-5.0, 260);
        a.opts &= (uint8_t) ~FOC_ACT_OPT_GIVE;
        W.duty = 252; W.fw_wants = 1; plant_opt = -9.0;
        run(100, 1);
        CHECK(a.delta_q8_8 == start && !(a.flags & FOC_ACT_F_GIVING), "give-back switched off: %d", a.delta_q8_8);
        printf("   give-back (260 erps, angle %.2f deg, duty 252, the battery reading a margin under its target): to 0 in %d passes (%.2f s) at 9 units\n"
               "     per pass, field weakening made to wait until the angle is 0; stops where field weakening stops wanting; in dry mode\n"
               "     computed only; off in opts: the angle stays\n", DEG(start), n, n * 0.005);
    }
    {   // every exit cause
        static const struct { int why; const char *name; } ex[] = {
            { 1, "drive off" }, { 2, "fault" }, { 3, "brake" }, { 4, "no target" }, { 5, "voltage low" }, { 6, "speed below 50 erps" },
            { 7, "speed above 450 erps" }, { 8, "trip counted" }, { 9, "trip not ready" }, { 10, "no heartbeat" }, { 0, "mode switched off" } };
        for (unsigned k = 0; k < sizeof(ex) / sizeof(ex[0]); k++) {
            settle(-3.0, 200);
            int start = a.delta_q8_8, exits0 = a.exits, hb = 1;
            switch (ex[k].why) {
            case 6: W.erps = 49; break;
            case 7: W.erps = 451; break;
            case 8: W.trip_count = 5; W.trim_why = 1; W.trip_ready = 0; break;     // as on the motor: the trip switches the drive off and blocks for 0.5 s
            case 9: W.trip_ready = 0; break;
            case 10: hb = 0; a.heartbeat = 0; break;
            case 0: a.mode = 0; break;
            default: W.trim_why = ex[k].why; break;
            }
            W.id = -400;                        // Id goes on asking
            int n = 0, mono = 1, why_first = -1;
            do {
                int b = a.delta_q8_8;
                if (hb) a.heartbeat = 200;
                step();
                if (why_first < 0) why_first = a.why;
                if (a.delta_q8_8 < b) mono = 0;
                n++;
            } while ((a.delta_q8_8 != 0) && (n < 1000));
            int expect_why = (ex[k].why == 10) ? (int) FOC_ACT_WHY_ABORTED : ex[k].why;    // heartbeat lost while acting is the abort
            CHECK(why_first == expect_why && mono && n == (-start + 14) / 15 && a.exits == exits0 + 1 && a.state == FOC_ACT_STATE_IDLE,
                  "exit '%s': why %d, %d passes from %d units, exits %d", ex[k].name, why_first, n, start, a.exits - exits0);
            // the cause goes: back after the hold-off, from 0, no step
            if (ex[k].why == 10) { CHECK(a.abort == FOC_ACT_ABORT_HEARTBEAT, "heartbeat lost while acting must latch"); continue; }
            int count = W.trip_count;
            good(); W.erps = 200; W.trip_count = count;         // (the trip count does not go back)
            a.mode = 2;
            int back = 0;
            while ((a.state != FOC_ACT_STATE_ACT) && (back < 1000)) { a.heartbeat = 200; plant(); step(); back++; }
            CHECK(back == 101 && a.abort == 0, "exit '%s': back after %d passes, abort %u", ex[k].name, back, a.abort);
        }
        printf("   every exit (drive off, fault, brake, no target, voltage low, below 50 erps, above 450 erps, trip counted, trip not ready, mode off):\n"
               "     from -3.00 deg the angle goes to 0 in 37 passes (0.19 s), never back; acting again 101 passes after the cause has gone; not latched\n");
    }
    {   // every hold cause
        static const char *names[] = { "", "current low", "generating", "rail", "battery limit", "duty limit" };
        for (int h = 1; h <= 5; h++) {
            settle(-3.0, 200);
            a.batt_limit = 100; a.duty_limit = 230;
            int32_t integ = a.integ;
            int at = a.delta_q8_8, exits0 = a.exits;
            W.id = -500;
            switch (h) {
            case 1: W.id = 80; W.iq = -60; break;               // |I| = 12.5 counts
            case 2: W.iq = -31 * 8; break;                      // gen_counts 30
            case 3: W.rail = 1; break;
            case 4: W.battery = 100; break;
            case 5: W.duty = 231; break;
            }
            run(300, 0);
            CHECK(a.hold == h && a.integ == integ && a.delta_q8_8 == at && a.state == 2 && a.exits == exits0, "hold '%s': hold %u, integrator %d -> %d", names[h], a.hold, (int) integ, (int) a.integ);
            good(); W.erps = 200; W.id = -500;
            run(1, 0);
            CHECK(a.hold == 0 && a.integ < integ, "hold '%s': not on again in the next pass", names[h]);
        }
        settle(-3.0, 200);
        W.iq = -30 * 8 + 1; W.id = -500;
        run(1, 0);
        CHECK(a.hold == 0, "generating threshold: Iq -29.9 counts must not hold with gen_counts 30");
        a.batt_limit = 255; W.battery = 255; W.iq = 1000;
        run(1, 0);
        CHECK(a.hold == 0, "battery limit 255 must be no limit");
        printf("   every hold (current low, generating at Iq <= -30 counts, rail, battery limit, duty limit): integrator and angle unchanged over\n"
               "     300 passes, no exit counted, integrating again in the next pass\n");
    }
    {   // a bound moving past the angle; the taper
        settle(8.0, 100);
        CHECK(a.bound_hi == 1820, "corridor at 100 erps: %d", a.bound_hi);
        int worst = 0, erps_x10 = 1000, was = a.delta_q8_8;
        while (erps_x10 < 2000) {
            erps_x10 += 25;                      // 50 erps per second
            W.erps = erps_x10 / 10;
            int b = a.delta_q8_8;
            run(1, 1);
            if (b - a.delta_q8_8 > worst) worst = b - a.delta_q8_8;
        }
        run(100, 1);
        CHECK(a.bound_hi == 546 && a.delta_q8_8 == 546 && worst <= 15 && a.integ == (546 << 5) && (a.flags & FOC_ACT_F_AT_BOUND),
              "bound moved past the angle: bound %d angle %d, largest step %d", a.bound_hi, a.delta_q8_8, worst);
        printf("   a bound moving past the angle (+%.2f deg at 100 erps, then to 200 erps where the corridor allows +3.00): the integrator is\n"
               "     limited at once, the angle comes in at %d units per pass at most and ends at the bound\n", DEG(was), worst);
        settle(-6.0, 220);
        a.taper_erps = 230;
        int at230 = 0, at245 = 0;
        for (int e = 220; e <= 265; e++) {
            W.erps = e;
            run(60, 1);
            if (e == 230) at230 = a.bound_lo;
            if (e == 245) at245 = a.bound_lo;
        }
        CHECK(at230 == corridor(c_lo, 230, -12, 0) && at245 == corridor(c_lo, 245, -12, 0) / 2 && a.bound_lo == 0 && a.bound_hi == 0 && a.delta_q8_8 == 0 && a.state == 2 && a.exits == 0,
              "taper from 230: bound %d at 230, %d at 245, %d at 265; angle %d", at230, at245, a.bound_lo, a.delta_q8_8);
        printf("   taper set to 230 erps: bounds full at 230 (%.2f deg), half at 245 (%.2f deg), 0 from 260; the angle follows, the run does not end\n", DEG(at230), DEG(at245));
        settle(-6.0, 220);
        a.authority_pct = 25;
        run(400, 1);
        CHECK(a.bound_lo == corridor(c_lo, 220, -12, 0) / 4 && a.delta_q8_8 == a.bound_lo && a.abort == 0, "authority 25 %%: bound %d angle %d abort %u", a.bound_lo, a.delta_q8_8, a.abort);
    }
    {   // heartbeat loss from -12 deg
        settle(-11.9, 250);
        a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;
        plant_opt = -14.0;
        run(300, 1);
        CHECK(a.delta_q8_8 == corridor(c_lo, 250, -12, 0) && a.delta_q8_8 <= -2180, "at the corridor's -12 deg: %d", a.delta_q8_8);
        int start = a.delta_q8_8, n = 0, hb = a.heartbeat, lost_at = -1;
        while ((a.delta_q8_8 != 0) && (n < 2000)) {
            plant();
            step();
            n++;
            if ((lost_at < 0) && a.abort) lost_at = n;
        }
        CHECK(a.abort == FOC_ACT_ABORT_HEARTBEAT && lost_at == hb + 1 && (n - lost_at + 1) == (-start + 14) / 15, "heartbeat loss: abort %u after %d passes, back in %d", a.abort, lost_at, n - lost_at + 1);
        printf("   heartbeat loss at %.2f deg: abort %d passes after the last write, the angle back at 0 after %d more (%.2f s), 15 units per pass\n",
               DEG(start), lost_at, n - lost_at + 1, (n - lost_at + 1) * 0.005);
        run(300, 1);
        CHECK(a.state == 0 && a.delta_q8_8 == 0 && a.why == FOC_ACT_WHY_ABORTED, "an abort must stay latched with the heartbeat back");
        a.mode = 0; run(1, 1); a.mode = 2; run(102, 1);
        CHECK(a.abort == 0 && a.state == 2, "re-arm by mode 0");
    }
    {   // runaway with the sign reversed
        fresh_start(); widen(); W.erps = 150; a.mode = 2;
        a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;     // (it would fire first here: shown separately below)
        plant_gain = +18.0; plant_opt = 0.5;    // the angle moves Id the other way round
        W.iq = 2000;
        int n = 0, at_bound_pass = -1, wanted_last = 0;
        while (!a.abort && (n < 3000)) {
            wanted_last = a.delta_wanted;
            run(1, 1);
            n++;
            if ((at_bound_pass < 0) && (a.flags & FOC_ACT_F_AT_BOUND)) at_bound_pass = n;
        }
        int lo150 = corridor(c_lo, 150, -12, 0);
        CHECK(a.abort == FOC_ACT_ABORT_RUNAWAY && n - at_bound_pass == 200 && wanted_last == lo150, "runaway: abort %u, %d passes after reaching the bound %d (%d)", a.abort, n - at_bound_pass, wanted_last, lo150);
        printf("   runaway (plant sign reversed, 150 erps): the integrator runs to the corridor's limit (%.2f deg) in %d passes, abort 1 after %d\n"
               "     more (1.0 s) with Id %d counts", DEG(lo150), at_bound_pass, n - at_bound_pass, W.id / 8);
        // not at a reduced bound, not pinned, not with field weakening, not when switched off
        static const char *nm[] = { "authority 50 %", "cap 2 deg", "duty pinned", "field-weakening offset", "switched off in opts" };
        for (int k = 0; k < 5; k++) {
            fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_gain = +18.0; plant_opt = 0.5; W.iq = 2000;
            a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;
            if (k == 0) a.authority_pct = 50;
            if (k == 1) a.cap_q8_8 = 364;
            if (k == 2) { W.duty = 250; plant_opt = -0.5; }     // Id positive: the push goes up, which the pin does not block
            if (k == 3) { W.fw = 1; plant_opt = -0.5; }
            if (k == 4) a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_RUNAWAY;
            run(1500, 1);
            CHECK(a.abort == 0 && a.state == 2 && (a.flags & FOC_ACT_F_AT_BOUND), "runaway must not fire with %s (abort %u, flags %02X)", nm[k], a.abort, a.flags);
        }
        printf("; no abort at a bound made smaller by authority or cap, at pinned duty, with a\n     field-weakening offset, or with the test switched off\n");
        plant_gain = -18.0;
        // dry: nothing latches, the count is visible
        fresh_start(); widen(); W.erps = 150; a.mode = 1; W.id = -900; W.iq = 1000;
        a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;
        run(1500, 0);
        CHECK(a.abort == 0 && a.bound_passes == 255 && a.state == 1, "dry at the limit: abort %u, count %u", a.abort, a.bound_passes);
    }
    {   // |Id| above |Iq| above 3 A
        fresh_start(); widen(); W.erps = 150; a.mode = 2;
        W.iq = 300; W.id = -700; a.authority_pct = 10;
        int n = 0;
        while (!a.abort && (n < 1000)) { run(1, 0); n++; }
        CHECK(a.abort == FOC_ACT_ABORT_ID_GT_IQ && n == 100 + 100 + 1, "Id above Iq: abort %u after %d passes", a.abort, n);
        for (int k = 0; k < 3; k++) {
            fresh_start(); widen(); W.erps = 150; a.mode = 2; W.iq = 300; W.id = -700;
            if (k == 0) W.duty = 250;
            if (k == 1) W.fw = 1;
            if (k == 2) a.opts &= (uint8_t) ~(FOC_ACT_OPT_AB_IDQ | FOC_ACT_OPT_AB_RUNAWAY);
            run(1500, 0);
            CHECK(a.abort == 0 && a.state == 2, "Id above Iq must not abort in case %d", k);
        }
        printf("   |Id| above |Iq| above 3 A: abort 2 after 100 fresh means with the duty not pinned and no field-weakening offset; never at pinned\n"
               "     duty or with an offset; can be switched off. NOTE: at light load with the authority too small for the angle needed\n"
               "     (Id -280, Iq 40 on the free wheel) this abort fires by design after 0.5 s\n");
    }
    {   // the frame's extra speed term and the "generating" hold
        fresh_start(); widen(); W.erps = 382; a.mode = 1; a.gen_counts = 0;
        W.id = -700 * 8; W.iq = -47 * 8;        // the 330+ free cell of the stand record
        run(150, 0);
        CHECK(a.hold == FOC_ACT_HOLD_GENERATING && a.delta_wanted == 0, "382 erps free spin, frame 0: hold %u", a.hold);
        a.frame_x16 = 16; a.gen_counts = 30;
        run(150, 0);
        CHECK(a.hold != FOC_ACT_HOLD_GENERATING && a.delta_wanted < 0, "382 erps free spin, frame 16: hold %u wanted %d", a.hold, a.delta_wanted);
        // the turn itself: one PWM step x (300 - 95) erps = 3.87 deg
        fresh_start(); widen(); a.mode = 1; a.frame_x16 = 16; W.erps = 300; W.iq = 8000; W.id = -541;   // Id turned = -541 + 8000 x 0.0676 = 0
        run(101, 0);
        int32_t i0 = a.integ;
        run(100, 0);
        CHECK(labs((long) (a.integ - i0)) <= 100 * 3, "frame turn at 300 erps: the integrator moved %ld in 100 passes", (long) (a.integ - i0));
        W.erps = 95;                            // no extra term at or below 95 erps
        i0 = a.integ;
        run(10, 0);
        CHECK(a.integ - i0 == 10 * -480, "no extra turn at 95 erps: %ld", (long) (a.integ - i0));
        printf("   frame: with frame_x16 = 16 the means are turned by one PWM step x (erps - 95): 3.87 deg at 300 erps; the 382-erps free-spin\n"
               "     point of the stand record (Id -700, Iq -47) is 'generating' with the start values and integrates with frame 16 / threshold 30\n");
    }
    {   // gain and slew
        fresh_start(); widen(); W.erps = 200; a.mode = 1; W.id = 100;
        run(101, 0);
        int32_t i0 = a.integ;
        run(10, 0);
        int32_t d1 = a.integ - i0;
        a.gain_x2 = 1; i0 = a.integ;
        run(10, 0);
        CHECK(d1 == 1000 && a.integ - i0 == 2000, "gain: %d then %d per 10 passes", (int) d1, (int) (a.integ - i0));
        W.id = 5000; a.slew = 30; i0 = a.integ;
        run(1, 0);
        CHECK(a.integ - i0 == 30 * 32, "slew 30: one pass moved %d", (int) (a.integ - i0));
        settle(4.0, 100);
        a.slew = 30; a.mode = 0;
        int n = 0;
        while (a.delta_q8_8 && (n < 100)) { step(); n++; }
        CHECK(n == (Q(4.0) + 29) / 30 || n == (Q(4.0) + 29) / 30 + 1, "slew 30 on the way back: %d passes", n);
        printf("   gain x 2 doubles the integrator's step; the slew setting (15 ... 30) is the largest change per pass of integrator and angle\n");
    }
    printf("  %ld passes in all: largest change of the applied angle in one pass %ld units (%.3f deg; settable slew at most 30), angle between\n"
           "  %.2f and %.2f deg\n", steps, worst_step, DEG(worst_step), DEG(worst_lo), DEG(worst_hi));
    CHECK(worst_step <= 30 && worst_lo >= FOC_ACT_HARD_LO_Q8_8 && worst_hi <= FOC_ACT_HARD_HI_Q8_8, "bounds of the whole test");
    part_e();
    part_f();
    part_g();
    part_h();
    part_i();
    part_j();
    part_k();
    part_l();
    if (fails) { printf("act_test: %d FAILED\n", fails); return 1; }
    printf("act_test: ALL OK\n");
    return 0;
}
