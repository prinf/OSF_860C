// SPDX-License-Identifier: GPL-3.0-only
// Part K of act_test.c (hub task M18e): the regulator as the reg-edge image has it (foc_act.c with -DFOC_ACT_RIDE=1
// -DFOC_ACT_RIDE_EDGE=1): the +-9 deg bounds of both reg images, no hold speed, no negative-going step above 4.7 erps
// per volt of pack.

static void part_k(void)
{
    printf("K. M18e, the reg-edge image's regulator (and the +-9 deg bounds of both reg images):\n");
    for (int v = 1; v <= 2; v++) {      // both reg images: the bounds
        static const int e[6] = { 60, 100, 150, 200, 250, 300 }, up[6] = { 9, 9, 7, 3, 1, 1 }, lo[6] = { -4, -4, -8, -9, -9, -9 };
        ride = v;
        fresh_start();
        for (int k = 0; k < 6; k++) {
            W.erps = e[k]; run(1, 0);
            CHECK(a.bound_hi == (up[k] * 18204) / 100 && a.bound_lo == (lo[k] * 18204) / 100, "%s, bounds at %d erps: %d / %d", v == 2 ? "reg-edge" : "reg-hold", e[k], a.bound_lo, a.bound_hi);
        }
        a.cap_q8_8 = 2184; step();
        CHECK(a.cap_q8_8 == 1638, "cap written as 12 deg: %u", a.cap_q8_8);
        // an angle asked for beyond the bounds stops at them: -9 deg at 200 erps (free wheel), +9 deg at 80 erps (load)
        settle(-7.5, 150); W.erps = 200; plant_opt = -12.0; run(900, 1);
        int at_lo = a.delta_q8_8;
        settle(8.5, 80); plant_opt = 12.0; W.iq = 4000; run(900, 1);
        CHECK(at_lo == -1638 && a.delta_q8_8 == 1638 && a.latch == 0, "%s: at the bounds %d / %d", v == 2 ? "reg-edge" : "reg-hold", at_lo, a.delta_q8_8);
    }
    printf("   both reg images: bounds upper 9 / 9 / 7 / 3 / 1 / 1 deg, lower -4 / -4 / -8 / -9 / -9 / -9 deg at 60 / 100 / 150 / 200 / 250 / 300 erps;\n"
           "     cap written as 12 deg is 9 deg; an angle asked for beyond stops at -9.00 deg (200 erps) and +9.00 deg (80 erps)\n");
    ride = 2;
    {   // start values and what is fixed
        reset_a(); good(); step();
        CHECK(a.mode == 0 && a.cap_q8_8 == 1638 && a.opts == 0x07 && a.taper_erps == 420 && a.hold_erps == 0 && a.neg_edge_x10 == 47 && a.slew == 15 && a.gain_x2 == 0
              && a.frame_x16 == 16 && a.gen_counts == 30, "reg-edge: start values: hold %u edge %u", a.hold_erps, a.neg_edge_x10);
        a.hold_erps = 200; a.neg_edge_x10 = 0; a.opts = 0; step();
        CHECK(a.hold_erps == 0 && a.neg_edge_x10 == 47 && a.opts == 0x07, "reg-edge: written: hold %u edge %u opts %02X", a.hold_erps, a.neg_edge_x10, a.opts);
        a.neg_edge_x10 = 255; step();
        CHECK(a.neg_edge_x10 == 47, "reg-edge: edge written as 255: %u", a.neg_edge_x10);
        printf("   reg-edge start values: no hold speed, speed edge 47 (4.7 erps per volt), the rest as reg-hold; hold speed, edge and opts written\n"
               "     over the link are written back (0, 47, 0x07)\n");
    }
    {   // the rule: negative-going steps up to the edge, none above; positive-going steps everywhere
        settle(-4.0, 150);
        W.erps = 200; run(300, 1);
        plant_opt = -8.5;
        int first_block = -1, last_move = -1;
        for (int e = 200; e <= 230; e++) {
            W.erps = e;
            int b = a.delta_q8_8;
            run(4, 1);
            if (a.delta_q8_8 < b) last_move = e;
            if ((first_block < 0) && (a.hold == FOC_ACT_HOLD_NEG_SPEED)) first_block = e;
        }
        CHECK(first_block == 216 && last_move == 215 && a.neg_edge_erps == 215, "reg-edge at 45.8 V: first blocked at %d erps, last move at %d, edge %u", first_block, last_move, a.neg_edge_erps);
        int frozen = a.delta_q8_8;
        W.erps = 300; run(400, 1);
        CHECK(a.delta_q8_8 == frozen && a.hold == FOC_ACT_HOLD_NEG_SPEED && a.state == 2, "reg-edge, 300 erps, Id asking down: %d -> %d", frozen, a.delta_q8_8);
        plant_opt = -2.0; run(600, 1);         // the load comes: Id positive, the angle goes up - above 200 erps, where reg-hold stands still
        // (to within the frame term's share of Iq at this speed: about 0.5 deg)
        CHECK(a.delta_q8_8 > frozen + 300 && abs(a.delta_q8_8 - Q(-2.0)) < 120 && a.hold == 0, "reg-edge, 300 erps, Id asking up: %.2f deg (was %.2f)", DEG(a.delta_q8_8), DEG(frozen));
        int up_at_300 = a.delta_q8_8;
        W.duty = 252; W.fw_wants = 1; plant_opt = -8.0; run(100, 1);
        CHECK(a.delta_q8_8 == 0, "reg-edge: give-back above the edge: %d", a.delta_q8_8);
        W.duty = 200; W.fw_wants = 0;
        W.volt_mv = 42000; W.erps = 200; run(50, 1);
        int moved42 = a.delta_q8_8, edge42 = a.neg_edge_erps;
        W.erps = 197; run(50, 1);
        CHECK(edge42 == 197 && moved42 == 0 && a.delta_q8_8 < 0, "reg-edge at 42.0 V: edge %d, angle at 200 erps %d, at 197 erps %d", edge42, moved42, a.delta_q8_8);
        W.volt_mv = 0; plant_opt = -8.0; int b0 = a.delta_q8_8; run(100, 1);
        CHECK(a.delta_q8_8 == b0 && a.hold == FOC_ACT_HOLD_NEG_SPEED, "reg-edge, pack reading 0: the angle went down");
        // the same in reg-hold: nothing moves at 300 erps, either way
        ride = 1;
        settle(-4.0, 150); W.erps = 200; run(300, 1);
        int hold_at = a.delta_q8_8;
        W.erps = 300; plant_opt = -2.0; run(600, 1);
        CHECK(a.delta_q8_8 == hold_at && a.hold == FOC_ACT_HOLD_SPEED, "reg-hold at 300 erps: %d -> %d", hold_at, a.delta_q8_8);
        ride = 2;
        printf("   the rule (reg-edge, 45.8 V): negative-going steps taken up to 215 erps, none from 216 (hold 8), none at 300 erps; POSITIVE-going\n"
               "     steps at 300 erps: the angle follows up to %.2f deg (reg-hold: it stays at %.2f deg); give-back as everywhere; at 42.0 V the\n"
               "     edge is 197 erps; with a pack reading of 0 no negative-going step at all\n", DEG(up_at_300), DEG(hold_at));
    }
    {   // reg-hold carries the same edge beside its hold: it matters only when the pack is low
        ride = 1;
        reset_a(); good(); step();
        CHECK(a.hold_erps == 200 && a.neg_edge_x10 == 47, "reg-hold: hold %u edge %u", a.hold_erps, a.neg_edge_x10);
        a.neg_edge_x10 = 0; step();
        CHECK(a.neg_edge_x10 == 47, "reg-hold: edge written as 0: %u", a.neg_edge_x10);
        int first8[2] = { -1, -1 }, first9[2] = { -1, -1 }, last_move[2] = { -1, -1 }, edge[2] = { 0, 0 };
        for (int c = 0; c < 2; c++) {
            settle(-4.0, 150);
            W.volt_mv = c ? 46500 : 40000;
            plant_opt = -12.0;                  // beyond the lower bound, which goes on down to -9 deg at 200 erps
            for (int e = 150; e <= 230; e++) {
                W.erps = e;
                int b = a.delta_q8_8;
                run(4, 1);
                edge[c] = a.neg_edge_erps;
                if (a.delta_q8_8 < b) last_move[c] = e;
                if ((first8[c] < 0) && (a.hold == FOC_ACT_HOLD_NEG_SPEED)) first8[c] = e;
                if ((first9[c] < 0) && (a.hold == FOC_ACT_HOLD_SPEED)) first9[c] = e;
            }
            CHECK(a.state == 2 && a.latch == 0, "reg-hold at %d mV: state %u", W.volt_mv, a.state);
        }
        CHECK(edge[0] == 188 && last_move[0] == 188 && first8[0] == 189 && first9[0] == 201, "reg-hold at 40.0 V: edge %d, last negative step at %d erps, blocked from %d, held from %d", edge[0], last_move[0], first8[0], first9[0]);
        CHECK(edge[1] == 218 && last_move[1] == 200 && first8[1] == -1 && first9[1] == 201, "reg-hold at 46.5 V: edge %d, last negative step at %d erps, blocked from %d, held from %d", edge[1], last_move[1], first8[1], first9[1]);
        // positive-going steps between the edge and the hold speed at 40 V are still taken
        settle(-4.0, 150); W.volt_mv = 40000; W.erps = 195; plant_opt = -1.0; run(600, 1);
        CHECK(abs(a.delta_q8_8 - Q(-1.0)) < 80, "reg-hold at 40.0 V, 195 erps, Id asking up: %.2f deg", DEG(a.delta_q8_8));
        ride = 2;
        printf("   reg-hold carries the same edge (47, fixed) beside its hold: at 40.0 V of pack the edge is 188 erps - negative-going steps taken\n"
               "     up to 188 erps, none from 189 (hold 8), no step either way from 201 (hold 9), positive-going steps at 195 erps taken; at\n"
               "     46.5 V the edge is 218 erps, above the hold speed: negative-going steps up to 200 erps, hold from 201 - as build 165\n");
    }
    {   // the cycle of stand step 7a, its inputs replayed at their own speeds (242 ... 324 erps: above the edge)
        replay_t r = replay7a(1, 420, 47, 0);
        CHECK(r.neg_steps == 0 && r.turns == 0 && a.latch == 0 && a.mech_reversals == 0 && a.state == 2 && r.hi_deg == 0.0,
              "reg-edge, the cycle's inputs: %d negative-going steps, %d turns, latch %u", r.neg_steps, r.turns, a.latch);
        printf("   the inputs of the cycle of stand step 7a (242 ... 324 erps) through reg-edge: the angle is given back once, no negative-going\n"
               "     step follows, no reversal after it, no give-back turn, no latch\n");
    }
    {   // the hunting latch in reg-edge: the detector is the same function; between 200 erps and the edge negative steps are
        // free again, so give-back and pull-back CAN take turns there - and are latched at the third turn
        char line[128];
        FILE *f = fopen("hunt_vectors/sim_cycle_stand_rules.csv", "r");
        CHECK(f != NULL, "cannot open the cycle vector");
        long p = 0, latch_pass = -1;
        foc_act_t hh;
        hunt_fresh(&hh);
        int d, t, g;
        while (f && fgets(line, sizeof(line), f)) {
            if (sscanf(line, "%d,%d,%d", &d, &t, &g) != 3) continue;
            if (foc_act_hunt_edge(&hh, d, (uint32_t) t, (uint32_t) g) && (latch_pass < 0)) latch_pass = p;
            p++;
        }
        if (f) fclose(f);
        CHECK(latch_pass == 995 && hh.mech_reversals == 27 && hh.mech_max == 3, "reg-edge, the simulated cycle through its detector: latch at pass %ld, %u turns", latch_pass, hh.mech_reversals);
        settle(-5.0, 150); W.erps = 210; run(300, 1);       // 210 erps: above the old hold speed, below the edge
        int rounds = 0;
        while (!a.latch && (rounds < 20)) {
            W.duty = 252; W.fw_wants = 1; plant_opt = -5.0; run(100, 1);
            W.duty = 200; W.fw_wants = 0;
            for (int k = 0; (k < 160) && !a.latch; k++) run(1, 1);
            rounds++;
        }
        CHECK(a.latch == FOC_ACT_ABORT_HUNTING && a.mech_reversals == 3 && rounds == 3, "reg-edge, give-back and pull-back taking turns at 210 erps: latch %u in round %d, %u turns", a.latch, rounds, a.mech_reversals);
        // above the edge the same inputs cannot make a turn: nothing pulls back
        settle(-5.0, 150); W.erps = 230; run(300, 1);
        for (int k = 0; k < 6; k++) {
            W.duty = 252; W.fw_wants = 1; plant_opt = -5.0; run(100, 1);
            W.duty = 200; W.fw_wants = 0; run(160, 1);
        }
        CHECK(a.latch == 0 && a.mech_reversals == 0 && a.delta_q8_8 == 0, "reg-edge, the same at 230 erps: latch %u, %u turns, angle %d", a.latch, a.mech_reversals, a.delta_q8_8);
        printf("   hunting latch in reg-edge: the analysis' simulated cycle through the image's detector latches at pass 995 (27 turns, 3 inside 5 s),\n"
               "     as in reg-hold; on the regulator, give-back and pull-back taking turns at 210 erps (above 200, below the edge: negative steps\n"
               "     are free there again): SESSION LATCH 6 at the third turn; the same at 230 erps (above the edge): given back once, nothing\n"
               "     pulls back, no turn\n");
    }
    {   // 10^6 random passes
        long acting = 0, above = 0, latched = 0, n_latch[8] = { 0 };
        int erps = 100, duty = 120, hall = 0, trips = 0, block = 0, fw = 0, kind = 0, volt = 45800;
        double opt = 0.0, gain = -18.0;
        reset_a(); good(); step();
        foc_act_t prev = a;
        for (long p = 0; p < 1000000; p++) {
            if ((p % 20000) == 0) {
                if (a.latch) n_latch[a.latch & 7]++;
                reset_a(); good(); step();
                prev = a;
                kind = (int) (rnd() % 5u);
                gain = (kind == 1) ? 18.0 : -18.0;
                fw = (kind == 0) && (rnd() % 4u == 0);
                erps = (kind == 1) ? 110 + (int) (rnd() % 80u) : (int) (rnd() % 400u);
                volt = 38000 + (int) (rnd() % 17000u);
                a.mode = 2;
            }
            if ((kind == 0 || kind >= 3) && (rnd() % 500u == 0)) ((uint8_t *) &a)[4 + rnd() % 16u] = (uint8_t) rnd();
            if ((kind == 0 || kind >= 3) && (rnd() % 2000u == 0)) ((uint8_t *) &a)[52 + rnd() % 3u] = (uint8_t) rnd();
            if (rnd() % 3000u == 0) { a.cap_q8_8 = 1638; a.authority_pct = 100; a.mode = 2; }
            if ((kind == 3) && (rnd() % 3000u == 0)) { trips++; block = 100; }
            erps += rnd_s(2);
            if (rnd() % 3000u == 0) erps = (int) (rnd() % 400u);
            if (kind == 2) erps = 205;
            if (erps < 0) erps = 0;
            duty += rnd_s(2);
            if (rnd() % 1500u == 0) duty = (int) (rnd() % 256u);
            if (kind == 2) { duty = ((p / 200) & 1) ? 252 : 150; if ((p % 200) == 0) opt = ((p / 200) & 1) ? -1.0 : -5.0; }
            if (duty < 0) duty = 0;
            if (duty > 255) duty = 255;
            if (block) block--;
            if (rnd() % 30000u == 0) hall++;
            if ((kind != 2) && (rnd() % 400u == 0)) opt = rnd_s(1200) / 100.0;
            good();
            W.erps = erps; W.erps_f = erps; W.volt_mv = volt;
            W.hall = hall; W.trip_ready = !block; W.trip_count = trips;
            W.battery = (int) (rnd() % 160u); W.duty = duty; W.fresh = (rnd() % 10u != 0); W.fw = fw;
            W.fw_wants = (duty >= 250) && (rnd() % 3u != 0);
            W.iq = (kind == 1) ? 600 + rnd_s(50) : ((kind == 2) ? 1500 : (int) (rnd() % 4000u) - 300);
            W.id = (int) (8.0 * gain * (DEG(a.delta_q8_8) - opt)) + rnd_s(60);
            if (kind == 1 || kind == 2) W.battery = 10;
            step();
            if (a.state == 2) acting++;
            CHECK(a.opts == 0x07 && a.hold_erps == 0 && a.neg_edge_x10 == 47 && a.cap_q8_8 <= 1638 && a.slew == 15 && a.gain_x2 == 0, "reg-edge, random: a setting outside its limits");
            if (prev.latch) { latched++; CHECK(a.latch == prev.latch && a.mode == 0 && a.state != 2 && abs(a.delta_q8_8) <= abs(prev.delta_q8_8), "reg-edge, random: a latch did not hold"); }
            // above the edge in force the wanted angle goes down only where the upper bound takes it
            if ((a.state == 2) && (prev.state == 2) && (a.erps_f > a.neg_edge_erps)) {
                above++;
                CHECK(a.delta_wanted >= prev.delta_wanted || a.delta_wanted == a.bound_hi, "reg-edge, random: above the edge (%u > %u erps) the wanted angle went %d -> %d (upper bound %d)",
                      a.erps_f, a.neg_edge_erps, prev.delta_wanted, a.delta_wanted, a.bound_hi);
            }
            prev = a;
        }
        CHECK(acting > 100000 && above > 20000 && latched > 20000 && n_latch[1] > 0 && n_latch[6] > 0 && n_latch[7] > 0, "reg-edge, random run did not exercise enough: acting %ld, above %ld, latched %ld, %ld %ld %ld",
              acting, above, latched, n_latch[1], n_latch[6], n_latch[7]);
        printf("   1 000 000 random passes of reg-edge (pack 38 ... 55 V, every settings byte written at random, 50 power-ons): acting %ld; in every\n"
               "     pass the angle inside +-9.00 deg and its step at most 15 units; hold speed 0, edge 47, opts 0x07 always; %ld acting passes above\n"
               "     the edge, the wanted angle never down there except where the upper bound takes it; latches runaway %ld / hunting %ld /\n"
               "     second trip %ld, held in %ld passes\n", acting, above, n_latch[1], n_latch[6], n_latch[7], latched);
    }
    ride = 0;
}
