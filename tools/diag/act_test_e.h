// SPDX-License-Identifier: GPL-3.0-only
// Part E of act_test.c (hub task M18, task 1 of the stage-2 design analysis, section E): included by act_test.c.

// ---- E1: random passes beside build 131 (step() compares the whole 52-byte state in every pass)
static void ident_run(int widened, long passes, long *count)
{
    // count: 0 acting, 1 dry, 2 exits, 3 ... 7 aborts 1 ... 5, 8 pinned, 9 giving, 10 at a bound, 11 ... 17 holds 1 ... 7
    int erps = 100, duty = 120, mode = 0, dead = 0, ev_why = 0, ev_left = 0, block = 0, hall = 0, trips = 0, fw = 0, kind = 0;
    double opt = 0.0, gain = -18.0;
    reset_a(); good(); step();
    foc_act_t prev = a;
    for (long p = 0; p < passes; p++) {
        if ((p % 4000) == 0) {
            // a new stretch: (widened) settings anywhere inside the limits of M18, the new rules off
            if (widened) {
                a.cap_q8_8 = (uint16_t) (rnd() % 2185u); a.authority_pct = (uint8_t) (rnd() % 101u); a.opts = (uint8_t) (rnd() & 0x0Fu);
                if (rnd() % 3u) a.opts |= FOC_ACT_OPT_PIN | FOC_ACT_OPT_GIVE;
                if (a.opts & FOC_ACT_OPT_GIVE) a.opts |= FOC_ACT_OPT_PIN;      // (give-back without the pin rule is a deliberate difference: below)
                if (rnd() % 3u) { a.cap_q8_8 = 2184; a.authority_pct = 100; }
                a.taper_erps = (uint16_t) (100u + rnd() % 321u); a.batt_limit = (uint8_t) (31u + rnd() % 225u); a.duty_limit = (uint8_t) (150u + rnd() % 106u);
                a.frame_x16 = (uint8_t) (rnd() % 33u); a.gen_counts = (uint8_t) (rnd() % 101u); a.gain_x2 = (uint8_t) (rnd() & 1u);
                a.slew = (uint8_t) (15u + rnd() % 16u);
                W.duty_pin = 200 + (int) (rnd() % 51u);        // the trim's byte: 200 ... 250 (field weakening's "more" starts at duty 250)
            }
            erps = (int) (rnd() % 480u);
            gain = (rnd() % 8u) ? -18.0 : 18.0;
            fw = (rnd() % 6u == 0);
            // some stretches made for the two tests on Id: 1 = |Id| above |Iq| steadily, 2 = a reversed plant at light load
            kind = (int) (rnd() % 8u);
            if (kind == 1 || kind == 2) { fw = 0; mode = 2; a.mode = 2; erps = 100 + (int) (rnd() % 140u); duty = 150; }
            if (kind == 2) gain = 18.0;
        }
        if (rnd() % 600u == 0) { mode = (int) (rnd() % 3u); a.mode = (uint8_t) mode; }
        if (a.abort && (rnd() % 300u == 0)) { a.mode = 0; mode = 0; }
        if (!dead && (rnd() % 6000u == 0)) dead = 150 + (int) (rnd() % 250u);
        if (dead) dead--; else a.heartbeat = 200;
        erps += rnd_s(2);
        if (rnd() % 3000u == 0) erps = (int) (rnd() % 480u);
        if (erps < 0) erps = 0;
        if (erps > 479) erps = 479;
        duty += rnd_s(2);
        if (rnd() % 1500u == 0) duty = (int) (rnd() % 256u);
        if (duty < 0) duty = 0;
        if (duty > 255) duty = 255;
        if (!ev_left && (rnd() % 3000u == 0)) { ev_why = 1 + (int) (rnd() % 15u); ev_left = 5 + (int) (rnd() % 146u); }
        if (ev_left) ev_left--;
        if (!block && (rnd() % 5000u == 0)) block = 100;
        if (block) block--;
        if (rnd() % 20000u == 0) hall++;
        if (rnd() % 20000u == 0) { trips++; block = 100; }
        if (rnd() % 1500u == 0) opt = rnd_s(1400) / 100.0;
        int pin = W.duty_pin;
        good();
        W.duty_pin = pin;
        W.erps = erps + ((rnd() % 4u == 0) ? rnd_s(25) : 0);
        if (W.erps < 0) W.erps = 0;
        W.hall = hall; W.trim_why = ev_left ? ev_why : 0; W.trip_ready = !block; W.trip_count = trips;
        W.battery = (int) (rnd() % 160u); W.duty = duty; W.fresh = (rnd() % 10u != 0); W.fw = fw; W.rail = (rnd() % 900u == 0);
        // field weakening's "more" condition as systick.c computes it: only from duty 250 (FW_DUTY_TARGET)
        W.fw_wants = (duty >= 250) && (rnd() % 3u != 0);
        W.iq = (int) (rnd() % 4000u) - 300;
        W.id = (int) (8.0 * gain * (DEG(a.delta_q8_8) - opt)) + rnd_s(60);
        if (kind == 1) { W.iq = 300 + rnd_s(50); W.id = -900 + rnd_s(50); W.battery = 10; }
        else if (kind == 2) { W.iq = 600 + rnd_s(50); W.battery = 10; }
        else if (rnd() % 7u == 0) W.id = rnd_s(4000);
        step();
        if (a.state == 2) count[0]++;
        if (a.state == 1) count[1]++;
        if (a.exits != prev.exits) count[2]++;
        if (a.abort && !prev.abort && (a.abort <= 5)) count[2 + a.abort]++;
        if (a.flags & FOC_ACT_F_PINNED) count[8]++;
        if (a.flags & FOC_ACT_F_GIVING) count[9]++;
        if ((a.flags & FOC_ACT_F_AT_BOUND) && (a.state == 2)) count[10]++;
        if (a.hold && (a.hold <= 7) && (a.state == 1 || a.state == 2)) count[10 + a.hold]++;
        CHECK(a.hold != FOC_ACT_HOLD_NEG_SPEED && a.hold != FOC_ACT_HOLD_SPEED && a.neg_edge_erps == 0, "a rule of M18 acted while off");
        prev = a;
    }
}

// ---- the cycle of stand step 7a, replayed (the inputs are those of the closed-loop simulation; the replay is open-loop)
static const struct { int erps, raw, duty, reading, target, id, iq, delta; } T7[] = {
#include "trace7a.h"
};
#define T7_ROWS ((int) (sizeof(T7) / sizeof(T7[0])))
static int replay_latch_row;
static int replay_erps = 0;      // not 0: the replay runs at this speed instead of the trace's own
typedef struct { double swing_deg, worst_diff_deg, lo_deg, hi_deg; int neg_above_edge, neg_steps, turns; } replay_t;
// filt: 1 = the regulator's filtered speed is the trace's speed, 0 = the unfiltered one (as build 131 read it)
static replay_t replay7a(int filt, int taper, int edge_x10, int hold_erps)
{
    static int d[T7_ROWS * 10];
    replay_t r = { 0, 0, 0, 0, 0, 0, 0 };
    replay_latch_row = -1;
    fresh_start(); widen();
    a.frame_x16 = 16; a.gen_counts = 30; a.taper_erps = 420; a.mode = 2; a.opts = 0x07;
    W.erps = 200; W.duty = 200; W.id = -300 * 8; W.iq = 60 * 8;
    while (a.delta_q8_8 > T7[0].delta) run(1, 0);      // to where the trace begins
    a.taper_erps = (uint16_t) taper; a.neg_edge_x10 = (uint8_t) edge_x10; a.hold_erps = (uint16_t) hold_erps;
    int n = 0, dir = 0, ext = a.delta_q8_8;
    for (int k = 0; k < T7_ROWS; k++) {
        for (int j = 0; j < 10; j++) {
            good();
            W.erps = T7[k].raw; W.erps_f = filt ? T7[k].erps : T7[k].raw;
            if (replay_erps) W.erps = W.erps_f = replay_erps;
            W.duty = T7[k].duty; W.battery = T7[k].reading; W.id = T7[k].id * 8; W.iq = T7[k].iq * 8;
            W.fw_wants = (T7[k].duty >= 250) && (T7[k].reading + 4 <= T7[k].target);
            int b = a.delta_wanted;
            run(1, 0);
            if (!ride) CHECK(a.state == 2, "replay: not acting in row %d (why %u)", k, a.why);
            if (replay_latch_row < 0 && a.latch) replay_latch_row = k;
            if (a.delta_wanted < b) {
                r.neg_steps++;
                if (a.neg_edge_erps && (a.erps_f > a.neg_edge_erps) && (a.hold != FOC_ACT_HOLD_NONE || a.delta_wanted > a.bound_lo)) r.neg_above_edge++;
            }
            d[n++] = a.delta_q8_8;
            double diff = fabs(DEG(a.delta_q8_8 - T7[k].delta));
            if (diff > r.worst_diff_deg) r.worst_diff_deg = diff;
            // reversals of 2 deg or more
            if (dir >= 0) { if (a.delta_q8_8 > ext) ext = a.delta_q8_8; else if (ext - a.delta_q8_8 >= Q(2.0)) { if (dir) r.turns++; dir = -1; ext = a.delta_q8_8; } }
            if (dir < 0) { if (a.delta_q8_8 < ext) ext = a.delta_q8_8; else if (a.delta_q8_8 - ext >= Q(2.0)) { r.turns++; dir = 1; ext = a.delta_q8_8; } }
        }
    }
    int lo = d[0], hi = d[0];
    for (int i = 0; i < n; i++) {
        if (d[i] < lo) lo = d[i];
        if (d[i] > hi) hi = d[i];
        if (i >= 200 + 200) {       // the largest swing inside one second, the first second left out
            int wl = d[i], wh = d[i];
            for (int j = i - 199; j <= i; j++) { if (d[j] < wl) wl = d[j]; if (d[j] > wh) wh = d[j]; }
            if (DEG(wh - wl) > r.swing_deg) r.swing_deg = DEG(wh - wl);
        }
    }
    r.lo_deg = DEG(lo); r.hi_deg = DEG(hi);
    return r;
}

static void part_e(void)
{
    printf("E. M18 task 1, beside build 131 (ref131/):\n");
    long same_abcd = ref131_same, skipped_abcd = ref131_not_compared;
    CHECK(same_abcd > 2000000, "parts A - D compared with build 131 in %ld passes only", same_abcd);
    printf("   parts A - D above ran with build 131 beside them: the 52-byte state EQUAL IN EVERY ONE OF %ld PASSES; %ld passes not compared\n"
           "     (a setting outside the new limits - slew below 15, taper above 420, opts above 0x0F - or give-back with the pin rule off)\n",
           same_abcd, skipped_abcd);
    for (int w = 0; w < 2; w++) {
        long c[18] = { 0 }, s0 = ref131_same, n0 = ref131_not_compared;
        ident_run(w, 1000000, c);
        long compared = ref131_same - s0;
        CHECK(compared == 1000001 && ref131_not_compared == n0, "random run %d: %ld passes compared, %ld not", w, compared, ref131_not_compared - n0);
        if (w == 0) {
            CHECK(c[0] > 20000 && c[1] > 20000 && c[2] > 200 && c[4] > 0 && c[5] > 0 && c[7] > 0, "start-value run did not exercise enough: %ld %ld %ld %ld %ld %ld", c[0], c[1], c[2], c[4], c[5], c[7]);
        } else {
            CHECK(c[0] > 100000 && c[1] > 100000 && c[2] > 500 && c[3] > 0 && c[4] > 0 && c[5] > 0 && c[7] > 0 && c[8] > 10000 && c[9] > 100 && c[10] > 10000,
                  "widened run did not exercise enough: %ld %ld %ld / %ld %ld %ld %ld / %ld %ld %ld", c[0], c[1], c[2], c[3], c[4], c[5], c[7], c[8], c[9], c[10]);
            for (int h = 1; h <= 7; h++) CHECK(c[10 + h] > 100, "widened run: hold %d seen %ld times", h, c[10 + h]);
        }
        printf("   %s: 1 000 000 random passes over 0 ... 480 erps, any duty, battery reading, field weakening, trips, hall errors, exits,\n"
               "     heartbeat loss, a reversed plant, filtered speed = unfiltered: EQUAL TO BUILD 131 IN EVERY PASS (acting %ld, dry %ld, exits %ld,\n"
               "     aborts runaway %ld / Id-above-Iq %ld / hall %ld / heartbeat %ld, pinned %ld, giving back %ld, at a bound %ld,\n"
               "     holds 1 ... 7: %ld %ld %ld %ld %ld %ld %ld)\n",
               w ? "settings anywhere inside the new limits (cap, authority, opts 0 ... 0x0F, taper 100 ... 420, limits, frame, gen, gain, slew 15 ... 30,\n     the trim's pin byte 200 ... 250), the new rules off"
                 : "start values",
               c[0], c[1], c[2], c[3], c[4], c[5], c[7], c[8], c[9], c[10], c[11], c[12], c[13], c[14], c[15], c[16], c[17]);
    }

    {   // ---- the speed edge for negative-going steps
        settle(-4.0, 200);
        a.neg_edge_x10 = 47;
        plant_opt = -9.0;                       // Id negative: asks for a more negative angle
        W.erps = 240; W.erps_f = 200;
        run(1, 1);
        CHECK(a.neg_edge_erps == 215 && a.erps_f == 200, "edge at 45.8 V: %u erps (filtered speed %u)", a.neg_edge_erps, a.erps_f);
        int first_block = -1, last_move = -1;
        for (int e = 205; e <= 225; e++) {
            W.erps_f = e;
            int b = a.delta_q8_8;
            run(4, 1);
            if (a.delta_q8_8 < b) last_move = e;
            if ((first_block < 0) && (a.hold == FOC_ACT_HOLD_NEG_SPEED)) first_block = e;
        }
        CHECK(first_block == 216 && last_move == 215, "speed edge: first blocked at %d erps, last move at %d", first_block, last_move);
        int frozen = a.delta_q8_8;
        W.erps = 150;                           // the unfiltered speed below the edge changes nothing: the rule reads the filtered one
        run(200, 1);
        CHECK(a.delta_q8_8 == frozen && a.hold == FOC_ACT_HOLD_NEG_SPEED && a.state == 2 && a.exits == 0, "above the edge the angle went on (%d -> %d), hold %u", frozen, a.delta_q8_8, a.hold);
        plant_opt = -1.0;                       // a positive-going step is taken
        run(400, 1);
        CHECK(abs(a.delta_q8_8 - Q(-1.0)) < 40 && a.hold == 0, "above the edge positive-going steps must go on (%.2f deg)", DEG(a.delta_q8_8));
        // give-back above the edge, as built
        W.duty = 252; W.fw_wants = 1; plant_opt = -9.0;
        run(100, 1);
        CHECK(a.delta_q8_8 == 0, "give-back above the edge: %d", a.delta_q8_8);
        // the edge follows the pack; with no voltage reading every negative-going step is blocked
        good(); W.erps = 300; W.volt_mv = 42000; run(1, 1);
        int e42 = a.neg_edge_erps;
        W.volt_mv = 54600; run(1, 1);
        int e546 = a.neg_edge_erps;
        W.volt_mv = 0; W.erps = 100; plant_opt = -9.0; run(50, 1);
        CHECK(e42 == 197 && e546 == 256 && a.neg_edge_erps == 0 && a.hold == FOC_ACT_HOLD_NEG_SPEED && a.delta_q8_8 == 0, "edge at 42 V %d, at 54.6 V %d; no reading: hold %u", e42, e546, a.hold);
        // the pin's code comes first where both block
        settle(-4.0, 200);
        a.neg_edge_x10 = 47; plant_opt = -9.0; W.erps = 240; W.duty = 250;
        run(5, 1);
        CHECK(a.hold == FOC_ACT_HOLD_NEG_BLOCKED, "pinned and above the edge: hold %u", a.hold);
        printf("   speed edge (neg_edge_x10 = 47 = 4.7 erps per volt): 215 erps at 45.8 V, 197 at 42.0 V, 256 at 54.6 V; on the FILTERED speed:\n"
               "     negative-going steps taken up to 215 erps, none from 216 (hold 8), positive-going steps and give-back as before, no exit;\n"
               "     at pinned duty the hold shown stays 6; with a pack reading of 0 no negative-going step at any speed\n");
    }
    {   // ---- the speed hold
        settle(-4.0, 200);
        a.hold_erps = 200;
        int32_t integ = a.integ;
        W.erps_f = 201;
        for (int k = 0; k < 2; k++) {
            plant_opt = k ? -1.0 : -9.0;
            run(200, 1);
            CHECK(a.hold == FOC_ACT_HOLD_SPEED && a.integ == integ && a.state == 2 && a.exits == 0, "speed hold, direction %d: hold %u, integrator %d -> %d", k, a.hold, (int) integ, (int) a.integ);
        }
        W.erps_f = 200; plant_opt = -9.0;
        run(1, 1);
        CHECK(a.hold == 0 && a.integ < integ, "speed hold: not integrating again at 200 erps");
        // above the hold speed the angle can only go toward 0: give-back, and a bound that closes
        settle(-4.0, 200);
        a.hold_erps = 200; W.erps = 260; W.duty = 252; W.fw_wants = 1;
        int b = a.delta_q8_8;
        run(30, 1);
        CHECK(a.delta_q8_8 == b + 30 * 9 && a.hold == FOC_ACT_HOLD_GIVING, "speed hold: give-back %d -> %d", b, a.delta_q8_8);
        settle(2.5, 200);
        a.hold_erps = 200;
        int was = a.delta_q8_8, worst = 0;
        for (int e = 200; e <= 250; e++) {
            W.erps = e;
            int bb = a.delta_q8_8;
            run(8, 1);
            if (bb - a.delta_q8_8 > worst) worst = bb - a.delta_q8_8;
        }
        CHECK(was > Q(2.4) && a.delta_q8_8 == corridor(c_up, 250, 0, 10) && worst <= 15, "speed hold: the upper bound closing 200 -> 250 erps: %d -> %d, largest step %d", was, a.delta_q8_8, worst);
        // every exit still works from the hold
        W.trim_why = 3;
        run(60, 1);
        CHECK(a.state == 0 && a.delta_q8_8 == 0 && a.why == 3, "speed hold: exit by the brake: state %u angle %d", a.state, a.delta_q8_8);
        printf("   speed hold (hold_erps = 200): above 200 erps (filtered) no step either way (hold 9), on again at 200; give-back, the bounds\n"
               "     (+2.5 deg comes in to the corridor's +1.0 deg at 250 erps, 15 units per pass at most) and the exits as before\n");
    }
    {   // ---- the taper reads the filtered speed
        settle(-6.0, 220);
        a.taper_erps = 230;
        W.erps_f = 225;
        int lo = 0, hi = -30000;
        for (int p = 0; p < 400; p++) {
            W.erps = 225 + rnd_s(45);           // single reads scatter (stand: sd 15 erps above 250 erps)
            run(1, 1);
            if (a.bound_lo > hi) hi = a.bound_lo;
            if (a.bound_lo < lo) lo = a.bound_lo;
        }
        CHECK(lo == hi && lo == corridor(c_lo, 225, -12, 0) && abs(a.delta_q8_8 - Q(-6.0)) < 40, "taper on the filtered speed: bound between %d and %d", lo, hi);
        W.erps_f = 245; run(1, 1);
        CHECK(a.bound_lo == corridor(c_lo, 245, -12, 0) / 2, "taper at 245 filtered: %d", a.bound_lo);
        // the speed exits stay on the unfiltered speed, as built
        W.erps_f = 225; W.erps = 451; run(1, 1);
        CHECK(a.why == FOC_ACT_WHY_SPEED_HIGH, "exit above 450 erps on the unfiltered speed: why %u", a.why);
        printf("   filtered speed: with the unfiltered speed scattering 180 ... 270 erps round a taper at 230 and the filtered speed steady at 225\n"
               "     the bounds do not move (build 131: cut to the momentary bound); the exits below 50 / above 450 erps read the unfiltered speed as before\n");
    }
    {   // ---- |Id| above |Iq|: with FOC_ACT_OPT_AB_IDQ_FULL only at the corridor's own bound
        int n[4] = { 0, 0, 0, 0 };
        for (int k = 0; k < 4; k++) {
            // 0: reduced authority, bit off (build 131)   1: reduced authority, bit on   2: full authority, bit on   3: taper band, bit on
            fresh_start(); widen(); W.erps = 150; a.mode = 2;
            W.iq = 300; W.id = -700;
            if (k < 2) a.authority_pct = 25;
            if (k) a.opts |= FOC_ACT_OPT_AB_IDQ_FULL;
            if (k == 3) { a.taper_erps = 140; }
            while (!a.abort && (n[k] < 1500)) { run(1, 0); n[k]++; }
            CHECK((a.abort == FOC_ACT_ABORT_ID_GT_IQ) == (k == 0 || k == 2), "Id above Iq, case %d: abort %u after %d passes", k, a.abort, n[k]);
            if (k == 1 || k == 3) CHECK(a.idq_passes == 0 && a.state == 2, "Id above Iq, case %d: counted %u", k, a.idq_passes);
        }
        CHECK(n[0] == 201 && n[2] == 201, "Id above Iq: %d / %d passes", n[0], n[2]);
        printf("   |Id| above |Iq| (Id -87, Iq 37 counts, 150 erps): opts bit 0x10 off, authority 25 %%: abort 2 after 0.5 s (as build 131);\n"
               "     bit on: no abort and no count at authority 25 %% or in the taper band, abort 2 after 0.5 s at the corridor's own bound\n");
    }
    {   // ---- the four points of the M17 review
        // 1: the slew is never below 15, so a return to 0 from -12 deg takes 146 passes at most
        settle(-11.9, 250);
        a.slew = 1; a.mode = 0;
        int n = 0, start = a.delta_q8_8;
        while (a.delta_q8_8 && (n < 5000)) { step(); n++; }
        CHECK(a.slew == 15 && n == (-start + 14) / 15, "slew 1 written: slew %u, back in %d passes", a.slew, n);
        // 2: taper "none" (600) is 420: the bounds are 0 where the exit above 450 erps is
        fresh_start(); widen(); a.taper_erps = 600; W.erps = 449; run(1, 0);
        int b449 = a.bound_lo;
        W.erps = 450; run(1, 0);
        CHECK(a.taper_erps == 420 && b449 == corridor(c_lo, 449, -12, 0) / 30 && a.bound_lo == 0 && a.bound_hi == 0, "taper 600: %u, bound at 449 erps %d, at 450 %d", a.taper_erps, b449, a.bound_lo);
        // 3: give-back with the pin rule's bit off, and with the pin threshold above the duty: the angle comes back and stays
        for (int k = 0; k < 2; k++) {
            settle(-5.0, 260);
            if (k == 0) a.opts &= (uint8_t) ~FOC_ACT_OPT_PIN; else W.duty_pin = 255;
            a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;       // (with the threshold at 255 the duty does not count as pinned for that test)
            W.duty = 252; W.fw_wants = 1; plant_opt = -9.0;
            int start3 = a.delta_q8_8, m = 0, mono = 1;
            while ((a.delta_q8_8 < 0) && (m < 1000)) { int bb = a.delta_q8_8; run(1, 1); m++; if (a.delta_q8_8 < bb) mono = 0; }
            run(300, 1);
            CHECK(m == (-start3 + 8) / 9 && mono && a.delta_q8_8 == 0 && a.integ == 0 && !(a.flags & FOC_ACT_F_GIVING) && a.hold == FOC_ACT_HOLD_NEG_BLOCKED,
                  "give-back, case %d: %d passes from %d, then angle %d, flags %02X, hold %u", k, m, start3, a.delta_q8_8, a.flags, a.hold);
        }
        printf("   M17 review: (1) slew written as 1 is 15: back from %.2f deg in %d passes (%.2f s); (2) taper written as 600 is 420: bounds 0 from\n"
               "     450 erps; (3) give-back with the pin rule's bit off, or the pin threshold at 255: the angle goes to 0 at 9 units per pass and\n"
               "     stays, field weakening is released (build 131: the integrator went on down against it); (5) each setting is read once per pass\n"
               "     (foc_act.c: set8 / set16)\n", DEG(start), n, n * 0.005);
    }
    {   // ---- the cycle of stand step 7a
        long s0 = ref131_same, n0 = ref131_not_compared;
        replay_t as131 = replay7a(0, 300, 0, 0);
        CHECK(ref131_not_compared == n0 && ref131_same > s0 + 1000, "the replay as built was not compared with build 131");
        replay_t filt = replay7a(1, 300, 0, 0);
        replay_t t420 = replay7a(1, 420, 0, 0);
        replay_t edge = replay7a(1, 420, 47, 0);
        replay_t hold = replay7a(1, 420, 0, 200);
        CHECK(as131.swing_deg > 4.0 && as131.turns >= 6, "replay as built: swing %.2f deg, %d turns", as131.swing_deg, as131.turns);
        CHECK(t420.swing_deg > 2.0, "replay without the edge, taper 420: swing %.2f", t420.swing_deg);
        CHECK(edge.neg_steps == 0 && edge.swing_deg < 1.0 && edge.turns == 0 && edge.hi_deg == 0.0, "replay with the edge: %d negative-going steps, swing %.2f deg, %d turns", edge.neg_steps, edge.swing_deg, edge.turns);
        CHECK(hold.neg_steps == 0 && hold.swing_deg < 1.0 && hold.turns == 0, "replay with the speed hold: %d negative-going steps, swing %.2f deg", hold.neg_steps, hold.swing_deg);
        printf("   the cycle of stand step 7a (the design analysis' trace: %d rows of 50 ms, speed %d ... %d erps; inputs replayed, open loop):\n"
               "                                               angle between      largest swing in 1 s   reversals of 2 deg   negative-going steps\n",
               T7_ROWS, 242, 324);
        const replay_t *r[5] = { &as131, &filt, &t420, &edge, &hold };
        static const char *nm[5] = { "as build 131 (taper 300, unfiltered speed) ", "taper 300 on the filtered speed            ", "taper 420, no edge                         ",
                                     "taper 420, speed edge 4.7 erps per volt    ", "taper 420, speed hold above 200 erps       " };
        for (int k = 0; k < 5; k++) printf("     %s %6.2f / %5.2f deg   %5.2f deg              %2d                   %d\n", nm[k], r[k]->lo_deg, r[k]->hi_deg, r[k]->swing_deg, r[k]->turns, r[k]->neg_steps);
        printf("     as build 131 the replay is EQUAL TO BUILD 131 pass by pass and swings as the measured cycle did (an open-loop replay does not\n"
               "     follow the trace's own angle: up to %.1f deg apart); with the edge, and with the hold, the angle is given back once and no\n"
               "     negative-going step follows\n", as131.worst_diff_deg);
    }
}
