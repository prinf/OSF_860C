// SPDX-License-Identifier: GPL-3.0-only
// Part H of act_test.c (hub task M18b: the findings of the independent review of M18, ebike-docs
// research/code-review-m18-2026-12-05.md).

// the reviewer's case: a stiff plant (60 counts per degree) whose optimum jumps between -`amp` and +`amp` every `half` passes
static int swing_phase = 0;         // (goes on from call to call)
static void swing_round_zero(double centre, double amp, int half, int halves)
{
    plant_gain = -60.0;
    for (int k = 0; k < halves; k++) {
        plant_opt = centre + ((swing_phase++ & 1) ? amp : -amp);
        run(half, 1);
    }
    plant_gain = -18.0;
}

static void part_h(void)
{
    printf("H. M18b, the review's findings:\n");
    {   // ---- finding 1: the hunting count has no blind zone round the run's starting angle
        // stand variant: counted
        fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_opt = 0.0;
        run(300, 1);                            // acting, the angle at 0: where every run begins
        CHECK(a.state == 2 && abs(a.delta_q8_8) < 20 && a.reversals == 0, "start of the swing round 0: state %u angle %d", a.state, a.delta_q8_8);
        int lo = 0, hi = 0;
        for (int k = 0; k < 60; k++) {
            swing_round_zero(0.0, 2.0, 67, 1);
            if (a.delta_q8_8 < lo) lo = a.delta_q8_8;
            if (a.delta_q8_8 > hi) hi = a.delta_q8_8;
        }
        CHECK(hi - lo >= Q(3.0) && hi < Q(2.0) && lo > Q(-2.0) && a.reversals >= 50 && a.hunt_max == 4 && a.latch == 0 && a.state == 2,
              "stand, swing round 0: %.2f ... %.2f deg, %u reversals, most in 5 s %u", DEG(lo), DEG(hi), a.reversals, a.hunt_max);
        int stand_rev = a.reversals;
        // ride variant (M18d): a swing is counted and latches nothing - also with the duty at the pin in every upward half
        // (the rule of builds 157 / 161 latched there). What latches is in part I.
        ride = 1;
        int pin_rev[2] = { 0, 0 };
        for (int c = 0; c < 2; c++) {
            fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_opt = c ? 1.0 : 0.0;
            run(400, 1);
            for (int n = 0; n < 60; n++) { W.duty = (swing_phase & 1) ? 246 : 150; swing_round_zero(c ? 1.0 : 0.0, 2.0, 67, 1); }
            pin_rev[c] = a.reversals;
            CHECK(a.latch == 0 && a.reversals >= 50 && a.hunt_max == 4 && a.mech_reversals == 0 && a.mech_max == 0 && a.state == 2,
                  "ride, swing of 3.5 deg every 0.67 s round %+d deg through the pin: latch %u, %u reversals, %u give-back turns", c, a.latch, a.reversals, a.mech_reversals);
        }
        fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_opt = 0.0;
        run(400, 1);
        swing_round_zero(0.0, 2.0, 67, 60);
        CHECK(a.latch == 0 && a.reversals >= 50 && a.hunt_max == 4 && a.mech_reversals == 0 && a.mech_max == 0 && a.state == 2,
              "ride, the same swing by the load alone: latch %u, %u reversals, %u give-back turns", a.latch, a.reversals, a.mech_reversals);
        int plain_rev = a.reversals;
        // one pull: the angle goes by 2.5 deg and comes back once - one reversal, no latch; a run that only pulls its angle to its place: none
        fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_opt = 0.0;
        run(300, 1);
        plant_opt = -2.5; run(400, 1);
        plant_opt = 0.0; run(400, 1);
        CHECK(a.reversals == 1 && a.hunt_max == 1 && a.latch == 0 && a.state == 2, "ride, one pull and back: %u reversals, latch %u", a.reversals, a.latch);
        fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_opt = -6.0;
        run(1200, 1);
        CHECK(a.reversals == 0 && a.turn_dir == -1 && a.latch == 0, "ride, a run pulling its angle to -6 deg: %u reversals, dir %d", a.reversals, a.turn_dir);
        // slow: the same swing every 1.7 s does not latch
        fresh_start(); widen(); W.erps = 150; a.mode = 2; plant_opt = 0.0;
        run(400, 1);
        swing_round_zero(0.0, 2.0, 340, 12);
        CHECK(a.latch == 0 && a.reversals == 11 && a.hunt_max == 3 && a.state == 2, "ride, swing round 0 every 1.7 s: latch %u, %u reversals, most in 5 s %u", a.latch, a.reversals, a.hunt_max);
        ride = 0;
        printf("   hunting, no blind zone (finding 1): the reviewer's case - the angle swinging %.2f ... %.2f deg round 0 every 0.67 s (build 149:\n"
               "     0 reversals for ever) - stand variant: %d reversals in 20 s, 4 inside 5 s; ride variant: counted and NO LATCH, by the load\n"
               "     alone (%d reversals in 20 s) and with the duty at the pin in every upward half (%d, round +1 deg %d) - no give-back turn\n"
               "     in any of them (M18d: the pin is not the mechanism); one pull of 2.5 deg and back: 1 reversal, no latch; a run that pulls its angle from 0 to -6 deg:\n"
               "     none (the first move of a run is not a reversal); the same swing every 1.7 s: 3 inside 5 s, no latch\n",
               DEG(lo), DEG(hi), stand_rev, plain_rev, pin_rev[0], pin_rev[1]);
    }
    {   // ---- finding 5: the runaway count does not run while the integrator is held
        ride = 1;
        // the reviewer's case: at the lower bound at 190 erps (-8.8 deg since M18e), then the speed above 200 with Id -230, Iq 150, duty 205
        fresh_start(); widen(); W.erps = 190; a.mode = 2; W.duty = 205; W.iq = 150 * 8;
        plant_opt = -11.5; run(900, 1);
        int bound190 = a.bound_lo;
        CHECK(a.delta_q8_8 == bound190 && bound190 == -1601 && a.latch == 0, "at the bound at 190 erps: %d (%d)", a.delta_q8_8, bound190);
        int worst = 0;
        for (int e = 191; e <= 270; e++) {
            W.erps = e; W.id = (e > 230) ? -230 * 8 : -40 * 8;
            run(8, 0);
            if (a.bound_passes > worst) worst = a.bound_passes;
        }
        W.id = -230 * 8; run(600, 0);
        CHECK(a.latch == 0 && a.bound_passes == 0 && worst < 100 && a.hold == FOC_ACT_HOLD_SPEED && a.state == 2 && a.delta_q8_8 <= bound190 && a.delta_q8_8 == a.bound_lo,
              "ride, held above 200 erps at the bound with Id -230: latch %u, count %u", a.latch, a.bound_passes);
        // the same Id where the integrator may move (190 erps): the latch after 1 s, as before
        W.erps = 190;
        int n = 0;
        while (!a.latch && (n < 1000)) { run(1, 0); n++; }
        CHECK(a.latch == FOC_ACT_ABORT_RUNAWAY && n == 201, "ride, the same at 190 erps: latch %u after %d passes", a.latch, n);
        // "generating" hold at the bound
        fresh_start(); widen(); W.erps = 150; a.mode = 2; W.iq = 150 * 8; plant_opt = -10.5; run(900, 1);
        W.iq = -40 * 8; W.id = -230 * 8; run(600, 0);
        CHECK(a.latch == 0 && a.bound_passes == 0 && a.hold == FOC_ACT_HOLD_GENERATING, "ride, generating at the bound: latch %u, count %u, hold %u", a.latch, a.bound_passes, a.hold);
        ride = 0;
        // stand variant: a battery hold at the corridor's own limit; above the speed edge with Id asking downward
        long before = runaway_held;
        fresh_start(); widen(); W.erps = 150; a.mode = 2; W.iq = 150 * 8; plant_opt = -11.0; run(600, 1);
        a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;         // (that test would fire first with this Id: not what is shown here)
        a.batt_limit = 50; W.battery = 60; W.id = -230 * 8;
        run(600, 0);
        CHECK(a.abort == 0 && a.bound_passes == 0 && a.hold == FOC_ACT_HOLD_BATTERY && a.state == 2, "stand, battery hold at the limit: abort %u count %u", a.abort, a.bound_passes);
        CHECK(runaway_held > before + 100, "stand: the deliberate difference from build 135 was not seen (%ld passes)", runaway_held - before);
        a.batt_limit = 255;
        run(202, 0);
        CHECK(a.abort == FOC_ACT_ABORT_RUNAWAY, "stand, the hold gone: abort %u", a.abort);
        fresh_start(); widen(); W.erps = 250; a.mode = 2; W.iq = 150 * 8; plant_opt = -13.0; run(900, 1);
        a.opts &= (uint8_t) ~FOC_ACT_OPT_AB_IDQ;
        a.neg_edge_x10 = 47; W.id = -230 * 8;
        run(600, 0);
        CHECK(a.abort == 0 && a.bound_passes == 0, "stand, above the speed edge at the lower limit: abort %u count %u", a.abort, a.bound_passes);
        printf("   runaway count (finding 5): the reviewer's case - at the lower bound (-8.80 deg at 190 erps), then above 200 erps with Id -230, Iq 150, duty 205 for 3 s\n"
               "     (build 149: latch 1 after 200 passes) - no latch, the count stays 0 while held; the same Id at 190 erps, where the integrator\n"
               "     may move: latch 1 after 201 passes; 'generating' at the bound: no count. Stand variant: a battery hold at the corridor's own\n"
               "     limit: no count, abort 1 after 1 s once the hold is gone; above the speed edge with Id asking downward: no count.\n"
               "     Against builds 131 / 135 the count (offset 48) differs in %ld passes of this whole test, all with a hold shown, nothing else\n", runaway_held);
    }
    {   // ---- gain and slew fixed in the ride variant
        ride = 1;
        fresh_start(); a.gain_x2 = 1; a.slew = 30; step();
        CHECK(a.gain_x2 == 0 && a.slew == 15, "ride: gain %u slew %u", a.gain_x2, a.slew);
        a.slew = 1; step();
        CHECK(a.slew == 15, "ride: slew %u", a.slew);
        ride = 0;
        fresh_start(); a.gain_x2 = 1; a.slew = 30; step();
        CHECK(a.gain_x2 == 1 && a.slew == 30, "stand: gain %u slew %u", a.gain_x2, a.slew);
        printf("   ride variant: gain written as x 2 is x 1, slew written as 30 (or 1) is 15; the stand variant takes both as before\n");
    }
}
