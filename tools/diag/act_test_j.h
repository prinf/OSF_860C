// Part J of act_test.c (hub task M18d item A, M19f): how a power-on of the reg image begins. foc_act.c as the ride
// variant; the rule itself is foc_act_start_rule() of foc_act.c (from M19f; systick.c calls it - its call line is
// checked by its text in the Makefile), run here with the image's own code.

// systick.c's call, one pass; the reset reason as diag_boot() found it (0x0001 = power-on)
static uint8_t start_passes, start_brake;
static uint32_t start_reason = FOC_ACT_START_POR;
static int start_rule(int brake)
{
    return (int) foc_act_start_rule_ride(&start_passes, &start_brake, (uint32_t) brake, start_reason);
}
// a power-on: RAM 0, then `passes` passes with the brake input as brake(p) says, the world otherwise ready to act
static void power_on_run(int passes, int (*brake)(int), int hub_mode)
{
    reset_a(); start_passes = 0; start_brake = 0;
    for (int p = 0; p < passes; p++) {
        int b = brake(p);
        good();
        W.erps = 150; W.trim_why = b ? 3 : 0;       // (the lead trim shows "brake" while the lever is held)
        W.start = start_rule(b);
        if (hub_mode >= 0) a.mode = (uint8_t) hub_mode;
        plant_opt = -3.0; plant();
        step();
    }
}
static int brake_never(int p) { (void) p; return 0; }
static int brake_until;
static int brake_until_p(int p) { return p < brake_until; }
static int brake_2s(int p) { return p < 400; }
static int brake_until_04(int p) { return p < 80; }             // let go 0.4 s after the start: too early
static int brake_from_07(int p) { return (p >= 140) && (p < 400); }   // pulled 0.7 s after the start: too late
static int brake_bounce(int p) { return (p < 400) && ((p % 23) != 0); }       // held, the contact open in one pass of 23

static void part_j(void)
{
    printf("J. M18d item A, the reg image's start (ride variant):\n");
    ride = 1;
    // armed by default
    power_on_run(199, brake_never, -1);
    CHECK(a.mode == 0 && a.start == FOC_ACT_START_NONE && a.state == 0 && a.delta_q8_8 == 0, "before the decision: mode %u start %u", a.mode, a.start);
    power_on_run(200, brake_never, -1);
    CHECK(a.mode == 2 && a.start == FOC_ACT_START_ARMED && a.state == 0, "the decision, no brake: mode %u start %u", a.mode, a.start);
    power_on_run(300, brake_never, -1);
    int first_act = (a.state == 2);
    power_on_run(299, brake_never, -1);
    CHECK(first_act && a.state != 2, "armed by default: acting from pass 300 (state %u at pass 299)", a.state);
    power_on_run(1500, brake_never, -1);
    CHECK(a.state == 2 && a.start == FOC_ACT_START_ARMED && a.mode == 2 && abs(a.delta_q8_8 - Q(-3.0)) < 60 && a.latch == 0, "armed by default, 7.5 s: state %u start %u angle %d", a.state, a.start, a.delta_q8_8);
    // the hub's write of 2 in the first second does nothing before the decision
    power_on_run(199, brake_2s, 2);
    CHECK(a.mode == 0 && a.state == 0 && a.start == FOC_ACT_START_NONE, "a write in the first second: mode %u", a.mode);
    // brake held: off for the power-on
    power_on_run(200, brake_2s, -1);
    CHECK(a.mode == 0 && a.start == FOC_ACT_START_BRAKE, "the decision, brake held: mode %u start %u", a.mode, a.start);
    power_on_run(6000, brake_2s, -1);
    CHECK(a.mode == 0 && a.start == FOC_ACT_START_BRAKE && a.state == 0 && a.delta_q8_8 == 0 && a.hold_trim == 0 && a.entries == 0, "brake held: 30 s later mode %u start %u entries %u", a.mode, a.start, a.entries);
    // held with a bouncing contact: still "held"; let go too early or pulled too late: armed
    power_on_run(600, brake_bounce, -1);
    CHECK(a.mode == 0 && a.start == FOC_ACT_START_BRAKE, "brake held, contact bouncing: mode %u start %u", a.mode, a.start);
    power_on_run(600, brake_until_04, -1);
    CHECK(a.mode == 2 && a.start == FOC_ACT_START_ARMED, "lever let go 0.4 s after the start: mode %u start %u", a.mode, a.start);
    power_on_run(600, brake_from_07, -1);
    CHECK(a.mode == 2 && a.start == FOC_ACT_START_ARMED, "lever pulled 0.7 s after the start: mode %u start %u", a.mode, a.start);
    // the hub's writes after the decision
    power_on_run(600, brake_2s, -1);
    a.mode = 2;
    for (int p = 0; p < 400; p++) { good(); W.erps = 150; W.start = FOC_ACT_START_BRAKE; plant_opt = -3.0; plant(); step(); }
    CHECK(a.mode == 2 && a.start == FOC_ACT_START_HUB && a.state == 2, "off by brake, then the hub writes 2: mode %u start %u state %u", a.mode, a.start, a.state);
    power_on_run(1000, brake_never, -1);
    a.mode = 0;
    for (int p = 0; p < 200; p++) { good(); W.erps = 150; W.start = FOC_ACT_START_ARMED; plant(); step(); }
    CHECK(a.mode == 0 && a.start == FOC_ACT_START_HUB && a.state == 0 && a.delta_q8_8 == 0, "armed by default, then the hub writes 0: mode %u start %u state %u", a.mode, a.start, a.state);
    // a session latch after a default start: off until power-off; the start byte keeps saying how it began
    power_on_run(1000, brake_never, -1);
    W.trip_count = 1;
    for (int p = 0; p < 300; p++) { int t = W.trip_count; good(); W.trip_count = t; W.erps = 150; W.start = FOC_ACT_START_ARMED; plant(); step(); if (p == 280) W.trip_count = 2; }
    for (int p = 0; p < 2000; p++) { good(); W.trip_count = 2; W.erps = 150; W.start = FOC_ACT_START_ARMED; plant(); step(); }
    CHECK(a.latch == FOC_ACT_ABORT_TRIP2 && a.mode == 0 && a.start == FOC_ACT_START_ARMED && a.state == 0, "latch after a default start: latch %u mode %u start %u", a.latch, a.mode, a.start);
    // the next power-on (RAM cleared; a brown-out shows as a power-on reset): the rule decides again (a watchdog
    // reset leaves it off from 185 / 189: below)
    power_on_run(600, brake_never, -1);
    CHECK(a.latch == 0 && a.mode == 2 && a.start == FOC_ACT_START_ARMED && a.state == 2, "the power-on after a latch: latch %u mode %u state %u", a.latch, a.mode, a.state);
    // M19f: the window starts at pass 101 exactly (review T-1): the lever held from the start to pass 189 (89 passes in
    // the window) arms, to pass 190 (90) does not
    brake_until = 189; power_on_run(400, brake_until_p, -1);
    CHECK(a.mode == 2 && a.start == FOC_ACT_START_ARMED, "lever held to pass 189 (89 in the window): mode %u start %u", a.mode, a.start);
    brake_until = 190; power_on_run(400, brake_until_p, -1);
    CHECK(a.mode == 0 && a.start == FOC_ACT_START_BRAKE, "lever held to pass 190 (90 in the window): mode %u start %u", a.mode, a.start);
    // M19f: only a power-on reset arms. Watchdog 0x20, lockup 0x08, software 0x04, master 0x02, power-on with another
    // cause 0x21, none read (0): off for the power-on, start 4, also with the brake never held; the lockup-enable bit
    // (0x400) is a setting and not a cause: 0x401 arms
    {
        static const uint32_t rs[] = { 0x0020u, 0x0008u, 0x0004u, 0x0002u, 0x0021u, 0x0000u, 0x0080u };
        for (unsigned k = 0; k < sizeof(rs) / sizeof(rs[0]); k++) {
            start_reason = rs[k];
            power_on_run(199, brake_never, -1);
            CHECK(a.mode == 0 && a.start == FOC_ACT_START_NONE, "reset 0x%04X: before the decision mode %u start %u", (unsigned) rs[k], a.mode, a.start);
            power_on_run(1500, brake_never, -1);
            CHECK(a.mode == 0 && a.start == FOC_ACT_START_RESTART && a.state == 0 && a.delta_q8_8 == 0 && a.entries == 0,
                  "reset 0x%04X: off for the power-on: mode %u start %u state %u entries %u", (unsigned) rs[k], a.mode, a.start, a.state, a.entries);
            power_on_run(1500, brake_2s, -1);
            CHECK(a.mode == 0 && a.start == FOC_ACT_START_RESTART, "reset 0x%04X, brake held too: mode %u start %u", (unsigned) rs[k], a.mode, a.start);
        }
        // the hub's write still works after a restart start (start becomes 3)
        start_reason = 0x0020u;
        power_on_run(400, brake_never, 2);
        CHECK(a.mode == 2 && a.start == FOC_ACT_START_HUB, "after a watchdog reset, the hub writes 2: mode %u start %u", a.mode, a.start);
        start_reason = 0x0401u;
        power_on_run(600, brake_never, -1);
        CHECK(a.mode == 2 && a.start == FOC_ACT_START_ARMED && a.state == 2, "power-on with the lockup-enable bit (0x0401): mode %u start %u", a.mode, a.start);
        // M19f: after the decision the rule's answer and its counters stay as they are (the lever pulled at pass 121 and held
        // on: 80 passes in the window - armed; held on to pass 400, the counters must not run on to 255 and make it 135)
        {
            uint8_t sp = 0, sb = 0; uint32_t r = 0, changed = 0;
            for (int p = 1; p <= 400; p++) {
                r = foc_act_start_rule_ride(&sp, &sb, (p >= 121) ? 1u : 0u, FOC_ACT_START_POR);
                if ((p >= 200) && (r != FOC_ACT_START_ARMED)) changed++;
            }
            CHECK(changed == 0 && sp == 200 && sb == 80, "after the decision: the answer changed in %u calls, passes %u brake %u", (unsigned) changed, sp, sb);
        }
        // the same rule in the reg-edge object
        uint8_t sp = 0, sb = 0; uint32_t r = 0;
        for (int p = 0; p < 200; p++) r = foc_act_start_rule_edge(&sp, &sb, 0, 0x0020u);
        CHECK(r == FOC_ACT_START_RESTART, "reg-edge object: watchdog -> %u", (unsigned) r);
        sp = 0; sb = 0;
        for (int p = 0; p < 200; p++) r = foc_act_start_rule_edge(&sp, &sb, 0, FOC_ACT_START_POR);
        CHECK(r == FOC_ACT_START_ARMED && sp == 200 && sb == 0, "reg-edge object: power-on -> %u", (unsigned) r);
        start_reason = FOC_ACT_START_POR;
    }
    ride = 0;
    // stand variant: nothing of it
    power_on_run(600, brake_never, -1);
    CHECK(a.mode == 0 && a.start == 0 && a.mode_seen == 0 && a.state == 0, "stand variant: mode %u start %u", a.mode, a.start);
    printf("   no brake: mode 0 for the first 199 passes (a write of 2 in that time does nothing), written to 2 in pass 200 (1.0 s), acting from\n"
           "     pass 300 (1.5 s) when the drive is ready; brake held from the start for 2 s: mode 0 and start = 2, off 30 s later; held with the contact\n"
           "     open in one pass of 23: still off; lever let go 0.4 s after the start, or pulled only 0.7 s after it: armed. After the\n"
           "     decision the hub's write stands (0 or 2) and start = 3. A session latch after a default start: mode 0 until power-off,\n"
           "     start still 1; the next power-on (RAM cleared): armed again. Stand variant: no such rule (mode 0, start 0)\n"
           "   M19f (the rule is foc_act_start_rule() of foc_act.c, as the image runs it): the window starts at pass 101 (held to\n"
           "     pass 189: armed; to 190: off); after any reset other than a power-on (watchdog, lockup, software, master, RAM\n"
           "     parity, power-on with another cause, none read): off for the power-on, start 4, the hub's write still arms it;\n"
           "     0x0401 (the lockup-enable bit) arms; the reg-edge object has the same rule; after the decision the rule's answer and\n"
           "     its counters stay (the lever held on from pass 121: armed, passes 200, brake 80 at pass 400)\n");
}
