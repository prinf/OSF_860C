// SPDX-License-Identifier: GPL-3.0-only
// Part I of act_test.c (hub task M18d item B): what latches as hunting - three give-back turns inside 5 s (ebike-docs
// research/foc/stage2-design-analysis-2026-12-05, section I). The detector's own function (foc_act_hunt, as the ride
// variant compiles it) is given the analysis' ten vectors (hunt_vectors/*.csv, copied from its folder: one line per
// 200 Hz pass, "delta_q8_8,tracking,giving") and must give the values its reference code gave (out_hunt_vectors.txt).

static void hunt_fresh(foc_act_t *h)
{
    memset(h, 0, sizeof(*h));
    h->turn_gap[0] = h->turn_gap[1] = h->turn_gap[2] = 0xFFFF;
    h->mech_gap[0] = h->mech_gap[1] = 0xFFFF;
}
// n passes toward `to` at `step` units a pass (0: stand), with the give-back flag
static int hunt_angle;
static int hunt_go(foc_act_t *h, int to, int step, int n, int tracking, int giving)
{
    int latched = 0;
    for (int k = 0; k < n; k++) {
        if (hunt_angle < to) { hunt_angle += step; if (hunt_angle > to) hunt_angle = to; }
        else if (hunt_angle > to) { hunt_angle -= step; if (hunt_angle < to) hunt_angle = to; }
        if (foc_act_hunt_ride(h, hunt_angle, (uint32_t) tracking, (uint32_t) giving)) latched = 1;
    }
    return latched;
}
// one round: `give` passes of give-back upward from the bottom, then the regulator's own steps `more` units higher,
// then pulled back to the bottom. Returns 1 if the detector reported the cycle in it.
static int hunt_round(foc_act_t *h, int bottom, int give, int more)
{
    int l = hunt_go(h, bottom + 9 * give, 9, give, 1, 1);
    if (more) l |= hunt_go(h, hunt_angle + more, 15, (more + 14) / 15, 1, 0);
    l |= hunt_go(h, bottom, 15, 200, 1, 0);
    return l;
}

static void part_i(void)
{
    printf("I. M18d item B, the hunting latch - three give-back turns inside 5 s:\n"
           "   the design analysis' vectors through the detector               passes   reversals (most in 5 s)   give-back turns (most in 5 s)   latch at pass\n");
    static const struct { const char *file; long passes; int rev, rev_max, turns, turns_max; long latch; const char *what; } vec[] = {
        { "log_7a_20261204_233915.csv",                  7192,  26, 4, 11, 3, 1567, "stand run 7a, the cycle: latches at its third turn" },
        { "sim_cycle_stand_rules.csv",                   5999,  55, 4, 27, 3,  995, "the cycle simulated at 200 Hz" },
        { "log_run1_20261205_143252.csv",                8976,   8, 3,  1, 1,   -1, "stand run 1 on build 157, to one row before its latch" },
        { "log_run2_20261205_144053.csv",               10904,  15, 4,  1, 1,   -1, "stand run 2 on build 157, the same" },
        { "sim_P7b_climb_185erps.csv",                  23999, 241, 4,  0, 0,   -1, "climb at the pin, stroke-driven reversals" },
        { "sim_P6_gear_changes.csv",                    23999,  14, 4,  0, 0,   -1, "gear changes across 200 erps" },
        { "sim_P4_hover_190-212erps.csv",               23999,  62, 4,  4, 2,   -1, "heavy hover round 75 rpm" },
        { "sim_P11_low_pack.csv",                       23999,  61, 4, 23, 2,   -1, "low pack, forced crossings" },
        { "sim_H1_hand_120-255-115-240-180erps.csv",    23999,  56, 4,  0, 0,   -1, "the hand-driven pattern, simulated" },
        { "sim_F_free_38V.csv",                         23999,  16, 4,  8, 2,   -1, "free wheel at 38 V" },
    };
    for (unsigned k = 0; k < sizeof(vec) / sizeof(vec[0]); k++) {
        char path[160], line[128];
        snprintf(path, sizeof(path), "hunt_vectors/%s", vec[k].file);
        FILE *f = fopen(path, "r");
        CHECK(f != NULL, "cannot open %s (run the test in tools/diag)", path);
        if (!f) continue;
        foc_act_t h;
        hunt_fresh(&h);
        long p = 0, latch = -1;
        int d, t, g;
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "%d,%d,%d", &d, &t, &g) != 3) continue;
            if (foc_act_hunt_ride(&h, d, (uint32_t) t, (uint32_t) g) && (latch < 0)) latch = p;
            p++;
        }
        fclose(f);
        printf("     %-44s %6ld   %3u (%u)                   %3u (%u)                         %ld   %s\n", vec[k].file, p, h.reversals, h.hunt_max, h.mech_reversals, h.mech_max, latch, vec[k].what);
        CHECK(p == vec[k].passes && h.reversals == vec[k].rev && h.hunt_max == vec[k].rev_max && h.mech_reversals == vec[k].turns && h.mech_max == vec[k].turns_max && latch == vec[k].latch,
              "%s: NOT THE EXPECTED VALUES (%ld passes, %d (%d) reversals, %d (%d) turns, latch %ld)", vec[k].file, vec[k].passes, vec[k].rev, vec[k].rev_max, vec[k].turns, vec[k].turns_max, vec[k].latch);
    }
    printf("     = the expected values of the analysis (out_hunt_vectors.txt) in all ten: run 7a latches at pass 1567 (7.8 s, its third turn);\n"
           "     the two runs of 2026-12-05 on build 157 pass without a latch up to where build 157's own rule had latched\n");

    {   // ---- the six hand cases of I.6
        foc_act_t h;
        // (1) 39 passes of give-back on the way up, pulled back: not counted; 40: counted
        int n39, n40;
        hunt_fresh(&h); hunt_angle = -900; hunt_go(&h, -900, 0, 5, 0, 0); hunt_go(&h, -900, 0, 5, 1, 0);
        hunt_go(&h, -300, 15, 60, 1, 0); hunt_go(&h, -900, 15, 60, 1, 0);       // (the way is known: down)
        hunt_go(&h, -900 + 39 * 9, 9, 39, 1, 1); hunt_go(&h, -900 + 39 * 9 + 60, 15, 4, 1, 0); hunt_go(&h, -900, 15, 100, 1, 0);
        n39 = h.mech_reversals;
        hunt_go(&h, -900 + 40 * 9, 9, 40, 1, 1); hunt_go(&h, -900 + 40 * 9 + 60, 15, 4, 1, 0); hunt_go(&h, -900, 15, 100, 1, 0);
        n40 = h.mech_reversals;
        CHECK(n39 == 0 && n40 == 1 && h.reversals == 5, "hand case 1: %d then %d turns, %u reversals", n39, n40, h.reversals);
        // (2) 40 passes of give-back, then the regulator's own steps carry the top 2 deg + 1 unit higher: not counted; 2 deg exactly: counted
        hunt_fresh(&h); hunt_angle = -1200; hunt_go(&h, -1200, 0, 5, 0, 0); hunt_go(&h, -600, 15, 60, 1, 0); hunt_go(&h, -1200, 15, 60, 1, 0);
        hunt_round(&h, -1200, 40, 365);
        int over = h.mech_reversals;
        hunt_round(&h, -1200, 40, 364);
        CHECK(over == 0 && h.mech_reversals == 1, "hand case 2: top 2 deg + 1 unit above the give-back: %d turns; 2 deg exactly: %u", over, h.mech_reversals);
        // (3) three counted turns, the first and the third 1000 passes apart: latch; 1001: none
        int l[2];
        for (int c = 0; c < 2; c++) {
            hunt_fresh(&h); hunt_angle = -900; hunt_go(&h, -900, 0, 5, 0, 0); hunt_go(&h, -300, 15, 60, 1, 0); hunt_go(&h, -900, 15, 60, 1, 0);
            int latched = 0;
            long t0 = 0, pass = 0;
            for (int turn = 0; turn < 3; turn++) {
                // each turn: 60 passes of give-back (540 units), then down; the reversal is seen 25 passes into the way down (375 >= 364)
                hunt_go(&h, -900 + 540, 9, 60, 1, 1); pass += 60;
                int before = h.mech_reversals;
                for (int k = 0; k < 36; k++) { latched |= hunt_go(&h, -900, 15, 1, 1, 0); pass++; if (h.mech_reversals != before && turn == 0 && !t0) t0 = pass; }
                if (turn < 2) { int wait = 500 - 96 + ((turn == 1) ? c : 0); hunt_go(&h, -900, 0, wait, 1, 0); pass += wait; }
            }
            l[c] = latched;
            CHECK(h.mech_reversals == 3 && h.mech_max == (c ? 2 : 3), "hand case 3, %s: %u turns, most in 5 s %u", c ? "1001 passes" : "1000 passes", h.mech_reversals, h.mech_max);
        }
        CHECK(l[0] == 1 && l[1] == 0, "hand case 3: latch at 1000 passes apart %d, at 1001 %d", l[0], l[1]);
        // (4) a run that ends between the give-back and the pull-back: not counted, give_passes 0 afterwards
        hunt_fresh(&h); hunt_angle = -900; hunt_go(&h, -900, 0, 5, 0, 0); hunt_go(&h, -300, 15, 60, 1, 0); hunt_go(&h, -900, 15, 60, 1, 0);
        hunt_go(&h, -900 + 540, 9, 60, 1, 1);
        int gp = h.give_passes;
        hunt_go(&h, 0, 15, 30, 0, 0);                   // the run ends: the angle leaves at the slew, not tracking
        CHECK(gp == 60 && h.give_passes == 0 && h.mech_reversals == 0, "hand case 4: give_passes %d -> %u, turns %u", gp, h.give_passes, h.mech_reversals);
        hunt_go(&h, 0, 0, 5, 1, 0); hunt_go(&h, -900, 15, 80, 1, 0);
        CHECK(h.mech_reversals == 0, "hand case 4: a turn counted after the run ended (%u)", h.mech_reversals);
        // (5) give-back passes before a new bottom do not count toward the next way up
        hunt_fresh(&h); hunt_angle = -600; hunt_go(&h, -600, 0, 5, 0, 0); hunt_go(&h, 0, 15, 60, 1, 0); hunt_go(&h, -600, 15, 60, 1, 0);
        hunt_go(&h, -600 + 270, 9, 30, 1, 1);           // 30 passes of give-back (1.5 deg up: no reversal) ...
        hunt_go(&h, -900, 15, 60, 1, 0);                // ... then down to a new bottom: they are forgotten
        CHECK(h.give_passes == 0, "hand case 5: give_passes %u at the new bottom", h.give_passes);
        hunt_go(&h, -900 + 270, 9, 30, 1, 1); hunt_go(&h, -900 + 270 + 150, 15, 10, 1, 0); hunt_go(&h, -900, 15, 100, 1, 0);
        CHECK(h.mech_reversals == 0 && h.reversals >= 2, "hand case 5: 30 + 30 passes of give-back with a bottom between: %u turns", h.mech_reversals);
        printf("   hand cases: (1) 39 passes of give-back on the way up, pulled back 2 deg: not a give-back turn; 40: one. (2) the regulator's own\n"
               "     steps carry the top 2 deg + 1 unit above where the give-back stopped: none; 2 deg exactly: one. (3) three turns, first and\n"
               "     third 1000 passes apart: the detector reports the cycle; 1001: not. (4) a run that ends between give-back and pull-back:\n"
               "     none, the give-back count is 0 afterwards. (5) give-back passes before a new bottom do not count toward the next way up\n");
    }
    {   // ---- (6) on the regulator itself: the full pass, ride and stand variant
        ride = 1;
        settle(-5.0, 150); W.erps = 190; run(300, 1);
        int rounds = 0, aborts0 = a.aborts;
        while (!a.latch && (rounds < 20)) {
            W.duty = 252; W.fw_wants = 1; plant_opt = -5.0; run(100, 1);      // at the top with current to spare: given back
            W.duty = 200; W.fw_wants = 0;                                       // the duty falls: the regulator pulls back
            for (int k = 0; (k < 160) && !a.latch; k++) run(1, 1);
            rounds++;
        }
        int at = a.delta_q8_8, m = 0, worst = 0;
        CHECK(a.latch == FOC_ACT_ABORT_HUNTING && a.mech_reversals == 3 && a.mech_max == 3 && rounds == 3 && a.aborts == aborts0 + 1,
              "ride, give-back and pull-back taking turns: latch %u in round %d, %u turns, aborts +%u", a.latch, rounds, a.mech_reversals, a.aborts - aborts0);
        while (a.delta_q8_8 && (m < 500)) { int b = a.delta_q8_8; a.mode = 2; run(1, 1); m++; if (abs(a.delta_q8_8 - b) > worst) worst = abs(a.delta_q8_8 - b); }
        run(2000, 1);
        CHECK(worst <= 15 && m <= (abs(at) + 14) / 15 + 1 && a.mode == 0 && a.state == 0 && a.latch == FOC_ACT_ABORT_HUNTING && a.aborts == aborts0 + 1 && a.why == FOC_ACT_WHY_LATCHED,
              "ride, after the latch: %d passes from %d, largest step %d, mode %u, aborts +%u", m, at, worst, a.mode, a.aborts - aborts0);
        // two turns inside 5 s and a pause: no latch
        settle(-5.0, 150); W.erps = 190; run(300, 1);
        for (int k = 0; k < 6; k++) {
            W.duty = 252; W.fw_wants = 1; plant_opt = -5.0; run(100, 1);
            W.duty = 200; W.fw_wants = 0; run(160, 1);
            if (k & 1) run(900, 1);
        }
        CHECK(a.latch == 0 && a.mech_reversals == 6 && a.mech_max == 2 && a.state == 2, "ride, turns in pairs with a pause: latch %u, %u turns, most in 5 s %u", a.latch, a.mech_reversals, a.mech_max);
        // the pin and the hold speed between reversals: reversals, no turn
        settle(-3.0, 150);
        for (int k = 0; k < 12; k++) { W.erps = 190; W.duty = (k & 1) ? 246 : 150; plant_opt = (k & 1) ? -3.0 : -5.5; run(200, 1); W.erps = 205; run(60, 1); }
        CHECK(a.latch == 0 && a.mech_reversals == 0 && a.reversals >= 9 && a.hunt_max == 4, "ride, pin and hold speed between the reversals: latch %u, %u turns of %u reversals", a.latch, a.mech_reversals, a.reversals);
        ride = 0;
        settle(-5.0, 150); W.erps = 190; run(300, 1);
        for (int k = 0; k < 4; k++) {
            W.duty = 252; W.fw_wants = 1; plant_opt = -5.0; run(100, 1);
            W.duty = 200; W.fw_wants = 0; run(160, 1);
        }
        CHECK(a.latch == 0 && a.abort == 0 && a.mech_reversals == 4 && a.mech_max == 3 && a.state == 2, "stand: %u give-back turns, most in 5 s %u, abort %u", a.mech_reversals, a.mech_max, a.abort);
        printf("   (6) on the regulator (ride variant): give-back and pull-back taking turns at 190 erps: SESSION LATCH 6 at the third turn, cause\n"
               "     set once, the angle from %.2f deg to 0 in %d passes at 15 units a pass at most, mode 0 against a write of 2 in every pass;\n"
               "     the same turns in pairs with 4.5 s between the pairs: 6 turns, at most 2 inside 5 s, no latch; reversals with the pin and\n"
               "     the hold speed between them (what builds 157 / 161 latched on): counted, no give-back turn, no latch. Stand variant:\n"
               "     4 turns counted, mech_max 3, nothing latches\n", DEG(at), m);
    }
}
