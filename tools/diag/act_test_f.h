// SPDX-License-Identifier: GPL-3.0-only
// Part F of act_test.c (hub task M18, task 2 of the stage-2 design analysis, section E): the hunting counter, and
// the ride variant's latches (design B.3) - foc_act.c compiled a second time with -DFOC_ACT_RIDE=1.

// the angle made to swing between two optima: a square wave of the plant's optimum, `half` passes each way
static void swing(double lo_deg, double hi_deg, int half, int halves)
{
    for (int k = 0; k < halves; k++) {
        plant_opt = (k & 1) ? hi_deg : lo_deg;
        run(half, 1);
    }
}
// acting again after an exit's hold-off
static int back_in(int limit)
{
    int n = 0;
    while ((a.state != FOC_ACT_STATE_ACT) && (n < limit)) { run(1, 1); n++; }
    return n;
}

static void part_f(void)
{
    printf("F. M18 task 2:\n");
    CHECK(ref135_same > 4400000, "the stand variant ran beside the file of task 1 in %ld passes only", ref135_same);
    printf("   stand variant beside the file of task 1 (ref135/): its 60 bytes EQUAL IN EVERY ONE OF THE %ld PASSES of parts A - E\n", ref135_same);
    long same0 = ref135_same;

    {   // ---- the hunting counter, stand variant: counted and shown, nothing latches
        settle(-3.0, 150);
        CHECK(a.reversals == 0 && a.hunt_max == 0 && a.turn_gap[0] == 0xFFFF, "no reversal yet: %u %u %u", a.reversals, a.hunt_max, a.turn_gap[0]);
        swing(-5.5, -3.0, 340, 2);              // 1.7 s each way: down 2.5 deg, up 2.5 deg
        CHECK(a.reversals == 1 && a.hunt_max == 1, "one swing down and up: %u reversals, most in 5 s %u", a.reversals, a.hunt_max);
        swing(-4.8, -3.0, 340, 8);              // 1.8 deg each way: no reversal
        CHECK(a.reversals == 1, "swings of 1.8 deg counted: %u", a.reversals);
        settle(-3.0, 150);
        swing(-5.5, -3.0, 340, 12);             // a reversal every 1.7 s: the fourth comes 5.1 s after the first
        CHECK(a.reversals == 11 && a.hunt_max == 3, "period 3.4 s: %u reversals, most in 5 s %u", a.reversals, a.hunt_max);
        settle(-3.0, 150);
        swing(-5.5, -3.0, 320, 12);             // every 1.6 s: four inside 4.8 s
        CHECK(a.reversals == 11 && a.hunt_max == 4 && a.state == 2 && a.abort == 0 && a.latch == 0, "period 3.2 s: %u reversals, most in 5 s %u, state %u", a.reversals, a.hunt_max, a.state);
        // exits and entries are not reversals: six brake taps in 6 s from -5 deg
        settle(-5.0, 150);
        for (int k = 0; k < 6; k++) {
            W.trim_why = 3; run(80, 1);
            W.trim_why = 0; run(120, 1);
        }
        back_in(400); run(300, 1);
        CHECK(a.reversals == 0 && a.exits == 6 && abs(a.delta_q8_8 - Q(-5.0)) < 40, "brake taps: %u reversals, %u exits", a.reversals, a.exits);
        // the cycle of stand step 7a
        replay_t r = replay7a(0, 300, 0, 0);
        CHECK(a.reversals >= r.turns && r.turns >= 8 && a.hunt_max == 4 && a.state == 2 && a.abort == 0, "the cycle, stand variant: %u reversals (the test counted %d), most in 5 s %u", a.reversals, r.turns, a.hunt_max);
        printf("   hunting counter (stand variant: shown, nothing latches): a reversal = the applied angle turning back by 2.00 deg or more while\n"
               "     acting; swings of 1.8 deg: none; a reversal every 1.7 s: at most 3 inside 5 s; every 1.6 s: 4; six brake taps with the angle\n"
               "     going to 0 and back: none (the count starts anew with every run); the cycle of stand step 7a as build 131 ran it: %u\n"
               "     reversals in 6 s, 4 inside 5 s - still acting, no abort\n", a.reversals);
    }
    CHECK(ref135_same > same0 + 10000, "the hunting vectors did not run beside the file of task 1");

    // =========================================================== the ride variant
    ride = 1;
    {   // no heartbeat
        settle(-3.0, 150);                      // (settle writes the heartbeat; from here it is 0)
        a.heartbeat = 0;
        for (int p = 0; p < 2000; p++) { plant(); step(); }
        CHECK(a.state == 2 && a.abort == 0 && a.latch == 0 && a.heartbeat == 0 && abs(a.delta_q8_8 - Q(-3.0)) < 40, "ride, no heartbeat: state %u abort %u", a.state, a.abort);
        a.heartbeat = 77;
        for (int p = 0; p < 10; p++) { plant(); step(); }
        CHECK(a.heartbeat == 77, "ride: the heartbeat byte was touched (%u)", a.heartbeat);
        // a mode number that is none is off
        a.mode = 3; run(1, 1);
        CHECK(a.state != 2 && a.hold_trim == 1, "ride: mode 3 must be off");
        printf("   ride variant: acts without a heartbeat (2000 passes with the byte at 0; the byte is not touched); a mode byte other than 0 / 1 / 2 is off\n");
    }
    {   // hall error: off until the drive has been off
        settle(-3.0, 150);
        int start = a.delta_q8_8;
        W.hall = 1;
        int n = 0, worst = 0;
        do { int b = a.delta_q8_8; run(1, 1); n++; if (a.delta_q8_8 - b > worst) worst = a.delta_q8_8 - b; CHECK(a.hold_trim == (a.delta_q8_8 != 0), "hall: hold_trim"); } while (a.delta_q8_8 && n < 1000);
        CHECK(a.abort == FOC_ACT_ABORT_HALL && a.latch == 0 && a.why == FOC_ACT_WHY_ABORTED && n == (-start + 14) / 15 && worst <= 15, "ride, hall error: abort %u latch %u why %u, back in %d passes", a.abort, a.latch, a.why, n);
        a.mode = 0; run(5, 1); a.mode = 2; run(600, 1);         // the mode byte does not re-arm it
        CHECK(a.abort == FOC_ACT_ABORT_HALL && a.state == 0 && a.mode == 2, "ride, hall error: re-armed by the mode byte (abort %u state %u)", a.abort, a.state);
        W.trim_why = 1; run(3, 1);                              // the drive goes off
        CHECK(a.abort == 0 && a.why == 1, "ride, hall error: not cleared by drive off");
        W.trim_why = 0;
        int back = back_in(1000);
        CHECK(back == 101 && a.latch == 0, "ride, hall error: back %d passes after the drive is on again", back);
        printf("   ride, hall error counter moved while acting: off (cause 12), the angle to 0 in %d passes at 15 units per pass at most, the trim\n"
               "     released when it is 0; writing the mode byte does not bring it back; after the drive has been off: acting again 101 passes later\n", n);
    }
    {   // runaway with the sign reversed: session latch
        fresh_start(); widen(); W.erps = 150; a.mode = 2;
        plant_gain = +18.0; plant_opt = 0.5; W.iq = 2000;
        int n = 0, at_bound_pass = -1;
        while (!a.latch && (n < 3000)) { run(1, 1); n++; if ((at_bound_pass < 0) && (a.flags & FOC_ACT_F_AT_BOUND)) at_bound_pass = n; }
        int at = a.delta_q8_8;
        CHECK(a.latch == FOC_ACT_ABORT_RUNAWAY && a.mode == 0 && a.why == FOC_ACT_WHY_LATCHED && a.abort == 0 && n - at_bound_pass == 200 && a.exits == 1,
              "ride, runaway: latch %u mode %u why %u, %d passes after the bound", a.latch, a.mode, a.why, n - at_bound_pass);
        // the fall-back: to 0 at the slew, the trim released only at 0, and it stays off whatever is written
        int m = 0, worst = 0, released_early = 0;
        while (a.delta_q8_8 && (m < 1000)) {
            int b = a.delta_q8_8;
            a.mode = 2;                         // the hub (or anything) writes the mode again
            run(1, 1);
            m++;
            if (a.delta_q8_8 - b > worst) worst = a.delta_q8_8 - b;
            if (a.delta_q8_8 < b) worst = 999;
            if (a.delta_q8_8 && !a.hold_trim) released_early = 1;
        }
        CHECK(m == (-at + 14) / 15 && worst <= 15 && !released_early && a.hold_trim == 0 && a.state == 0, "ride, fall-back: %d passes from %d, largest step %d, state %u", m, at, worst, a.state);
        plant_gain = -18.0;
        for (int p = 0; p < 3000; p++) {
            a.mode = (uint8_t) (1 + (p & 1));
            if (p == 1000) W.trim_why = 1;      // the drive off and on does not clear a session latch
            if (p == 1010) W.trim_why = 0;
            run(1, 1);
            CHECK(a.mode == 0 && a.state == 0 && a.delta_q8_8 == 0 && a.hold_trim == 0 && a.latch == FOC_ACT_ABORT_RUNAWAY && a.why == FOC_ACT_WHY_LATCHED, "ride: a session latch did not hold (pass %d)", p);
        }
        // not at a bound made smaller by the authority, and not with the test "switched off": opts are the hub's to
        // write in the stand variant only (task 3 fixes them for the ride variant)
        fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_gain = +18.0; plant_opt = 0.5; W.iq = 2000; a.authority_pct = 50;
        run(1500, 1);
        CHECK(a.latch == 0 && a.state == 2, "ride, runaway at authority 50 %%: latch %u", a.latch);
        plant_gain = -18.0;
        printf("   ride, runaway (plant sign reversed): SESSION LATCH 1 after 1.0 s at the bound: the mode byte is written to 0, cause 13; the angle\n"
               "     goes from %.2f deg to 0 in %d passes, never faster than 15 units per pass, the trim is released only at 0; mode written as 1 or\n"
               "     2 in each of 3000 further passes, and the drive off and on: stays off\n", DEG(at), m);
    }
    {   // |Id| above |Iq|: counted only
        fresh_start(); widen(); W.erps = 150; a.mode = 2; W.iq = 300; W.id = -700; a.authority_pct = 25;
        run(1500, 0);
        CHECK(a.abort == 0 && a.latch == 0 && a.state == 2 && a.idq_passes == 255, "ride, Id above Iq: abort %u latch %u count %u", a.abort, a.latch, a.idq_passes);
        printf("   ride, |Id| above |Iq| for 7 s: counted (idq_passes), no abort, no latch\n");
    }
    {   // hunting: session latch
        // the cycle's inputs (duty, battery reading and target, Id, Iq of every row) at 190 erps, where the ride variant
        // still steps (at the trace's own 242 ... 324 erps it holds: part G)
        replay_erps = 190;
        replay_t r = replay7a(0, 420, 0, 0);
        replay_erps = 0;
        int row = replay_latch_row;
        CHECK(a.latch == FOC_ACT_ABORT_HUNTING && a.mech_max == 3 && a.mech_reversals == 3 && a.mode == 0 && a.delta_q8_8 == 0 && a.state == 0 && row > 0,
              "ride, the cycle: latch %u, %u give-back turns, row %d", a.latch, a.mech_reversals, row);
        (void) r;
        settle(-3.0, 150);
        swing(-5.5, -3.0, 340, 12);
        CHECK(a.latch == 0 && a.reversals == 11 && a.state == 2, "ride, a reversal every 1.7 s must not latch (latch %u)", a.latch);
        settle(-3.0, 150);
        swing(-5.5, -3.0, 320, 12);            // (M18c) the load alone moving the angle: counted, no latch
        CHECK(a.latch == 0 && a.reversals == 11 && a.hunt_max == 4 && a.mech_reversals == 0 && a.state == 2, "ride, a reversal every 1.6 s by the load alone: latch %u, %u reversals, %u of the latching kind", a.latch, a.reversals, a.mech_reversals);
        settle(-5.0, 150);
        for (int k = 0; k < 6; k++) {
            W.trim_why = 3; run(80, 1);
            W.trim_why = 0; run(120, 1);
        }
        CHECK(a.latch == 0 && a.reversals == 0, "ride, brake taps must not latch");
        printf("   ride, hunting: the inputs of the cycle of stand step 7a, given at 190 erps, are SESSION LATCH 6 at the third give-back turn, %.2f s into the trace;\n"
               "     reversals made by the load alone (the optimum jumping every 1.6 s, the duty never at the pin) are counted and do not latch (M18c);\n"
               "     six brake taps in 6 s do not\n", row * 0.05);
    }
    {   // phase-current trips
        settle(-3.0, 150);
        W.trip_count = 1; W.trim_why = 1; W.trip_ready = 0;
        run(1, 1);
        CHECK(a.why == FOC_ACT_WHY_TRIP && a.trips_acting == 1 && a.latch == 0, "ride, first trip: why %u, counted %u, latch %u", a.why, a.trips_acting, a.latch);
        run(100, 1);
        W.trim_why = 0; W.trip_ready = 1;
        int back = back_in(1000);
        CHECK(back == 101 && a.latch == 0, "ride, first trip: back after %d passes", back);
        // a trip while it does not act is not counted
        a.mode = 0; run(300, 1);
        W.trip_count = 2; run(50, 1);
        CHECK(a.trips_acting == 1 && a.latch == 0, "ride: a trip with the regulator off was counted");
        a.mode = 2; back_in(1000); run(600, 1);
        // the second with the angle applied - here on its way back to 0 after a brake exit
        W.trim_why = 3; run(5, 1);
        CHECK(a.state == FOC_ACT_STATE_OUT && a.delta_q8_8 != 0, "ride: not on its way back");
        W.trip_count = 3; W.trim_why = 1; W.trip_ready = 0;
        run(1, 1);
        CHECK(a.latch == FOC_ACT_ABORT_TRIP2 && a.trips_acting == 2 && a.mode == 0 && a.why == FOC_ACT_WHY_LATCHED, "ride, second trip: latch %u counted %u", a.latch, a.trips_acting);
        printf("   ride, phase-current trips: the first with the angle applied is an exit (acting again 101 passes after the drive is back); one\n"
               "     counted while the regulator is off does not count; the second with the angle applied or on its way back: SESSION LATCH 7\n");
    }
    {   // a reset: RAM 0, mode 0, no latch
        fresh_start();
        run(500, 1);
        CHECK(a.mode == 0 && a.latch == 0 && a.state == 0 && a.delta_q8_8 == 0 && a.hold_trim == 0, "ride: not off after a reset");
        printf("   ride, after a reset (RAM 0): mode 0, no latch, nothing applied, the trim not touched\n");
    }
    ride = 0;
}
