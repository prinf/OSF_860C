// SPDX-License-Identifier: GPL-3.0-only
// Part G of act_test.c (hub task M18, task 3 of the stage-2 design analysis, section E): the ride variant as the
// reg image has it (design B.2, B.4) - foc_act.c compiled with -DFOC_ACT_RIDE=1.

static void part_g(void)
{
    printf("G. M18 task 3, the ride variant (the reg image's regulator):\n");
    ride = 1;
    {   // start values, limits
        reset_a(); good(); step();
        CHECK(a.mode == 0 && a.cap_q8_8 == 1638 && a.authority_pct == 100 && a.opts == 0x07 && a.taper_erps == 420 && a.batt_limit == 255 && a.duty_limit == 255
              && a.frame_x16 == 16 && a.gen_counts == 30 && a.gain_x2 == 0 && a.slew == 15 && a.hold_erps == 200 && a.neg_edge_x10 == 47 && a.latch == 0
              && a.state == 0 && a.delta_q8_8 == 0 && a.hold_trim == 0, "ride: start values");
        a.cap_q8_8 = 2184; a.opts = 0x1F; a.hold_erps = 0; a.authority_pct = 200; a.slew = 99; a.taper_erps = 9999; a.frame_x16 = 99; a.gen_counts = 255; a.gain_x2 = 5;
        step();
        CHECK(a.cap_q8_8 == 1638 && a.opts == 0x07 && a.hold_erps == 200 && a.authority_pct == 100 && a.slew == 15 && a.taper_erps == 420 && a.frame_x16 == 32
              && a.gen_counts == 100 && a.gain_x2 == 0, "ride: limits: cap %u opts %02X hold %u", a.cap_q8_8, a.opts, a.hold_erps);
        a.opts = 0x00; a.hold_erps = 500; step();
        CHECK(a.opts == 0x07 && a.hold_erps == 200, "ride: opts %02X hold %u", a.opts, a.hold_erps);
        a.hold_erps = 150; a.cap_q8_8 = 500; a.authority_pct = 50; step();
        CHECK(a.hold_erps == 150 && a.cap_q8_8 == 500 && a.authority_pct == 50, "ride: settable downward");
        printf("   start values: mode 0 (off), cap 9.00 deg, authority 100 %%, opts 0x07 (pin rule, give-back, runaway test), taper 420, no battery\n"
               "     or duty hold, frame 16, gen 30, gain x 1, slew 15, hold above 200 erps, speed edge 47 (M18e). Written over the link: cap above 9 deg\n"
               "     is 9 deg, a hold speed of 0 or above 200 is 200, opts are always 0x07, gain always x 1, slew always 15 (M18b); cap, authority\n"
               "     and hold speed can be set lower\n");
    }
    {   // the bounds
        static const int e[6] = { 60, 100, 150, 200, 250, 300 }, up[6] = { 9, 9, 7, 3, 1, 1 }, lo[6] = { -4, -4, -8, -9, -9, -9 };
        fresh_start();
        printf("   bounds in force (deg):");
        for (int k = 0; k < 6; k++) {
            W.erps = e[k]; run(1, 0);
            CHECK(a.bound_hi == (up[k] * 18204) / 100 && a.bound_lo == (lo[k] * 18204) / 100, "ride, bounds at %d erps: %d / %d", e[k], a.bound_lo, a.bound_hi);
            printf(" %d erps %+.2f / %+.2f%s", e[k], DEG(a.bound_lo), DEG(a.bound_hi), k < 5 ? "," : "\n");
        }
        int up0[5], lo0[5];
        memcpy(up0, c_up, sizeof(up0)); memcpy(lo0, c_lo, sizeof(lo0));
        for (int k = 0; k < 5; k++) { c_up[k] = 127; c_lo[k] = -128; }
        W.erps = 150; run(1, 0);
        CHECK(a.bound_hi == 1638 && a.bound_lo == -1638, "ride, corridor bytes at their ends: %d / %d", a.bound_lo, a.bound_hi);
        memcpy(c_up, up0, sizeof(up0)); memcpy(c_lo, lo0, sizeof(lo0));
        // the angle asked for beyond them stops there
        settle(-7.9, 150); plant_opt = -11.0; run(600, 1);
        int at_lo = a.delta_q8_8;
        settle(8.9, 100); plant_opt = 11.0; run(600, 1);
        CHECK(at_lo == -1456 && a.delta_q8_8 == 1638, "ride: at the bounds %d / %d", at_lo, a.delta_q8_8);
        printf("     = the corridor inside +-9 deg (M18e); with the trim's corridor bytes at their ends (this test's corridor; systick.c\n"
               "     takes them no wider than their start values): -9.00 / +9.00; an angle asked for beyond stops at them\n");
    }
    {   // the hold above 200 erps
        settle(-4.0, 150);
        W.erps = 200; run(200, 1);
        int32_t integ = a.integ;
        plant_opt = -6.5; run(1, 1);
        CHECK(a.hold == 0 && a.integ < integ, "ride: no step at 200 erps");
        integ = a.integ;
        int at = a.delta_q8_8;
        for (int e = 201; e <= 320; e++) {
            W.erps = e;
            plant_opt = (e & 1) ? -6.5 : -1.0;
            run(5, 1);
            CHECK(a.hold == FOC_ACT_HOLD_SPEED && a.integ == integ, "ride: stepped at %d erps (hold %u)", e, a.hold);
        }
        run(40, 1);
        CHECK(abs(a.delta_q8_8 - at) <= 15 && a.state == 2, "ride: the angle above 200 erps: %d (was %d)", a.delta_q8_8, at);
        W.duty = 252; W.fw_wants = 1;
        run(200, 1);
        CHECK(a.delta_q8_8 == 0 && a.state == 2, "ride: give-back above 200 erps: %d", a.delta_q8_8);
        // the cycle of stand step 7a at its own speeds: nothing to hunt with
        replay_t r = replay7a(1, 420, 0, 200);
        CHECK(r.neg_steps == 0 && r.turns == 0 && a.latch == 0 && a.reversals <= 1 && a.state == 2, "ride, the cycle at its own speeds: %d negative-going steps, %d turns, latch %u", r.neg_steps, r.turns, a.latch);
        printf("   hold above 200 erps: steps at 200, none from 201 to 320 erps whichever way Id asks; the angle stays (%.2f deg); give-back takes it\n"
               "     to 0; the cycle of stand step 7a at its own speeds (242 ... 324 erps): no negative-going step, the angle given back once, no latch\n", DEG(at));
    }
    {   // 10^6 random passes, every settings byte written at random
        long acting = 0, latches[8] = { 0 }, halls = 0, held = 0, n_latched = 0;
        int erps = 100, duty = 120, hall = 0, trips = 0, block = 0, ev_why = 0, ev_left = 0, fw = 0, kind = 0;
        double opt = 0.0, gain = -18.0;
        reset_a(); good(); step();
        foc_act_t prev = a;
        for (long p = 0; p < 1000000; p++) {
            if ((p % 20000) == 0) {             // a power-on now and then: the only thing that ends a session latch
                if (a.latch) latches[a.latch & 7]++;
                reset_a(); good(); step();
                prev = a;
                gain = (rnd() % 6u) ? -18.0 : 18.0;
                fw = (rnd() % 6u == 0);
                erps = (int) (rnd() % 400u);
                // some power-ons made for a latch: 1 a reversed plant at light load, 2 an optimum that jumps, 3 trips
                kind = (int) (rnd() % 5u);
                if (kind == 1) { gain = 18.0; fw = 0; }
                if (kind == 1 || kind == 2) { erps = 110 + (int) (rnd() % 80u); duty = 150; }
                a.mode = 2;
            }
            if (kind == 0 || kind >= 3) {
                if (rnd() % 500u == 0) ((uint8_t *) &a)[4 + rnd() % 16u] = (uint8_t) rnd();      // any settings byte, any value
                if (rnd() % 2000u == 0) ((uint8_t *) &a)[52 + rnd() % 3u] = (uint8_t) rnd();
                if (rnd() % 2500u == 0) a.mode = (uint8_t) (rnd() % 4u);
                if (rnd() % 3000u == 0) { a.cap_q8_8 = 1638; a.authority_pct = 100; a.mode = 2; a.hold_erps = 200; }
            }
            if ((kind == 3) && (rnd() % 3000u == 0)) { trips++; block = 100; }
            if ((kind == 2) && ((p % 200) == 0)) opt = ((p / 200) & 1) ? -1.0 : -5.0;
            if (kind == 2) duty = ((p / 200) & 1) ? 252 : 150;      // (M18d) at the top of the duty while the angle comes up: given back, then pulled back
            erps += rnd_s(2);
            if (rnd() % 3000u == 0) erps = (int) (rnd() % 400u);
            if (erps < 0) erps = 0;
            duty += rnd_s(2);
            if (rnd() % 1500u == 0) duty = (int) (rnd() % 256u);
            if (duty < 0) duty = 0;
            if (duty > 255) duty = 255;
            if (!ev_left && (rnd() % 3000u == 0)) { ev_why = 1 + (int) (rnd() % 15u); ev_left = 5 + (int) (rnd() % 146u); }
            if (ev_left) ev_left--;
            if (block) block--;
            if (rnd() % 30000u == 0) hall++;
            if (rnd() % 40000u == 0) { trips++; block = 100; }
            if ((kind != 2) && (rnd() % 400u == 0)) opt = rnd_s(1000) / 100.0;
            good();
            W.erps = erps + ((rnd() % 4u == 0) ? rnd_s(25) : 0);
            if (W.erps < 0) W.erps = 0;
            W.erps_f = erps;
            W.hall = hall; W.trim_why = ev_left ? ev_why : 0; W.trip_ready = !block; W.trip_count = trips;
            W.battery = (int) (rnd() % 160u); W.duty = duty; W.fresh = (rnd() % 10u != 0); W.fw = fw; W.rail = (rnd() % 900u == 0);
            W.fw_wants = (duty >= 250) && (rnd() % 3u != 0);
            W.iq = (int) (rnd() % 4000u) - 300;
            W.id = (int) (8.0 * gain * (DEG(a.delta_q8_8) - opt)) + rnd_s(60);
            if (kind == 1) { W.iq = 600 + rnd_s(50); W.battery = 10; }
            else if (kind == 2) { W.iq = 1500 + rnd_s(50); W.battery = 10; }
            else if (rnd() % 7u == 0) W.id = rnd_s(4000);
            uint8_t mode_written = a.mode;
            step();                             // (checks in every pass: step <= slew <= 30, +-9 deg, bounds, hold_trim, state against mode)
            if (a.state == 2) acting++;
            if (a.abort == FOC_ACT_ABORT_HALL && !prev.abort) halls++;
            CHECK(a.opts == 0x07 && a.hold_erps >= 1 && a.hold_erps <= 200 && a.cap_q8_8 <= 1638 && a.neg_edge_x10 == 47 && a.slew == 15 && a.gain_x2 == 0, "ride, random: a setting outside its limits");
            CHECK(a.abort == 0 || a.abort == FOC_ACT_ABORT_HALL, "ride, random: abort %u", a.abort);
            if (prev.latch) {
                n_latched++;
                CHECK(a.latch == prev.latch && a.mode == 0 && a.state != 1 && a.state != 2 && abs(a.delta_q8_8) <= abs(prev.delta_q8_8) && a.why == FOC_ACT_WHY_LATCHED,
                      "ride, random: a session latch did not hold: latch %u -> %u, mode %u, state %u, angle %d -> %d", prev.latch, a.latch, a.mode, a.state, prev.delta_q8_8, a.delta_q8_8);
            }
            if (mode_written > 2) CHECK(a.state != 1 && a.state != 2, "ride, random: running with mode byte %u", mode_written);
            // above the hold speed in force the wanted angle never moves away from 0
            if ((a.state == 1 || a.state == 2) && (prev.state == a.state) && (a.erps_f > a.hold_erps)) {
                held++;
                CHECK(abs(a.delta_wanted) <= abs(prev.delta_wanted), "ride, random: above the hold speed the wanted angle went %d -> %d", prev.delta_wanted, a.delta_wanted);
            }
            prev = a;
        }
        CHECK(acting > 100000 && held > 50000 && n_latched > 20000 && latches[1] > 0 && latches[6] > 0 && latches[7] > 0 && halls > 0,
              "ride, random run did not exercise enough: acting %ld, held %ld, latched %ld, latches %ld %ld %ld, hall %ld", acting, held, n_latched, latches[1], latches[6], latches[7], halls);
        printf("   1 000 000 random passes, every settings byte written with any value at random moments, 50 power-ons: acting %ld passes;\n"
               "     in every pass the angle inside +-9.00 deg and its step at most 15 units; opts 0x07, gain x 1, slew 15, cap at most 9 deg, speed edge 47, hold speed\n"
               "     1 ... 200; %ld passes above the hold speed, the wanted angle never away from 0 there; session latches by cause runaway %ld /\n"
               "     hunting %ld / second trip %ld (as counted at the next power-on), %ld passes latched: mode 0, not running, the angle only toward 0;\n"
               "     hall errors while acting %ld\n", acting, held, latches[1], latches[6], latches[7], n_latched, halls);
    }
    ride = 0;
}
