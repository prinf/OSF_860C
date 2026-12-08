// SPDX-License-Identifier: GPL-3.0-only
// Part L of act_test.c (hub task M19b): rule T1 of the reg images (foc_act.h) - a trip counts toward the session latch
// only if the regulator was acting (or on its way back), the trip is not of the release class and the applied angle
// was 2 deg or more either way; trips_acting counts as before; the trips' record bytes (+84 ... +87).

// acting at `deg` at `erps`; then the applied angle is set to exactly `q` (the integrator with it) and one trip comes
static void l_acting(double deg, int erps)
{
    W.trip_release = 0; W.trip_cut = 0;
    plant_opt = deg; plant_gain = -18.0;
    W.erps = erps;
    run(700, 1);
    CHECK(a.state == FOC_ACT_STATE_ACT, "L: acting again at %d erps: state %u why %u hold %u", erps, a.state, a.why, a.hold);
}
static void l_trip(int q, int release, int cut)
{
    a.delta_q8_8 = (int16_t) q; a.delta_wanted = (int16_t) q; a.integ = (int32_t) q * (1 << FOC_ACT_I_SHIFT);
    W.trip_count++; W.trip_release = release; W.trip_cut = cut;
    step();
}

// (M19f, review T-7) the applied angle and the integrator's apart, as in a pass where a bound has just moved past the
// angle (the applied angle follows at the slew, the integrator is already at the bound): one trip
static void l_trip_apart(int applied, int wanted, int release, int cut)
{
    a.delta_q8_8 = (int16_t) applied; a.delta_wanted = (int16_t) wanted; a.integ = (int32_t) wanted * (1 << FOC_ACT_I_SHIFT);
    W.trip_count++; W.trip_release = release; W.trip_cut = cut;
    step();
}

static void part_l(void)
{
    printf("L. M19b, rule T1 of the reg images (a trip counts toward the latch only if not of the release class and |angle| >= 2 deg):\n");
    for (int v = 1; v <= 2; v++) {
        const char *img = (v == 2) ? "reg-edge" : "reg-hold";
        ride = v;
        // the angles 0 / 1.9 / 2.0 / -2.0 / -1.9 deg (in units: 2.0 deg = 364 = FOC_ACT_TRIP_ANGLE_MIN), release or not:
        // ONE trip each, from a fresh start (so that none latches), counted or not
        static const int qa[6] = { 0, 345, 364, -364, -345, 1638 };
        for (int k = 0; k < 6; k++) for (int rel = 0; rel <= 1; rel++) {
            settle(0.0, 150);
            l_trip(qa[k], rel, 0x20);
            int want = !rel && (abs(qa[k]) >= FOC_ACT_TRIP_ANGLE_MIN);
            CHECK(A_TRIPS_COUNTED == want && A_TRIPS_RELEASE == rel && a.trips_acting == 1 && A_TRIP_CUT_LAST == 0x20 && A_TRIP_CUT_OR == 0x20 && a.latch == 0,
                  "%s, one trip at %d units, release %d: counted %u (want %d), release %u, acting %u, cut %02X / %02X, latch %u",
                  img, qa[k], rel, A_TRIPS_COUNTED, want, A_TRIPS_RELEASE, a.trips_acting, A_TRIP_CUT_LAST, A_TRIP_CUT_OR, a.latch);
        }
        // the hub's ruling (2026-12-05): a release trip with a FAST cut in its flags (overshoot 0x08, the 1/8 cuts 0x01 /
        // 0x02 / 0x04) counts as non-release; with only the ramp-down flags (0x10 / 0x20 / 0x40 / 0x80) it stays release
        {
            static const struct { int q, cut, want; } fv[] = {
                { 364, 0x08, 1 }, { 345, 0x08, 0 }, { 363, 0x08, 0 }, { -363, 0x04, 0 }, { -364, 0x08, 0 }, { -1638, 0x08, 0 },
                { 1638, 0x08, 1 }, { 364, 0x01, 1 }, { 364, 0x02, 1 }, { 364, 0x04, 1 }, { -546, 0x01, 0 },
                { 364, 0x18, 1 }, { 546, 0x30, 0 }, { 546, 0x10, 0 }, { 546, 0x20, 0 }, { 546, 0x40, 0 }, { 546, 0x80, 0 }, { 546, 0xF0, 0 },
            };
            for (unsigned k = 0; k < sizeof(fv) / sizeof(fv[0]); k++) {
                settle(0.0, 150);
                l_trip(fv[k].q, 1, fv[k].cut);
                CHECK(A_TRIPS_COUNTED == fv[k].want && A_TRIPS_RELEASE == 1 && a.trips_acting == 1 && A_TRIP_CUT_LAST == fv[k].cut && a.latch == 0,
                      "%s, a release trip at %d units with cut flags %02X: counted %u (want %d), release %u",
                      img, fv[k].q, fv[k].cut, A_TRIPS_COUNTED, fv[k].want, A_TRIPS_RELEASE);
            }
            // a fast cut while the regulator does not run (idle): counts nowhere but in trips_release, at any angle
            for (int q = 0; q <= 546; q += 546) {
                settle(0.0, 150);
                a.mode = 0; run(300, 1);
                CHECK(a.state == FOC_ACT_STATE_IDLE, "%s: idle %u", img, a.state);
                l_trip(q, 1, 0x08);
                CHECK(A_TRIPS_COUNTED == 0 && A_TRIPS_RELEASE == 1 && a.trips_acting == 0 && a.latch == 0,
                      "%s: idle, a release trip at %d units after the overshoot cutback: counted %u release %u", img, q, A_TRIPS_COUNTED, A_TRIPS_RELEASE);
            }
            // two release trips with the overshoot cutback at 3 deg latch
            settle(0.0, 150);
            l_trip(Q(3.0), 1, 0x08); l_acting(3.0, 150); l_trip(Q(3.0), 1, 0x28);
            CHECK(a.latch == FOC_ACT_ABORT_TRIP2 && A_TRIPS_COUNTED == 2 && A_TRIPS_RELEASE == 2,
                  "%s: two release trips with the overshoot cutback at 3 deg: latch %u counted %u", img, a.latch, A_TRIPS_COUNTED);
        }
        // M19f (review T-7): T1 reads the APPLIED angle (a->delta_q8_8), not the integrator's (delta_wanted). They differ in the
        // passes in which a bound moves past the angle - e.g. the taper taking the lower bound from -8 to -1 deg: the
        // integrator is at -1 deg at once, the applied angle comes in at 15 units per pass from -8 deg
        {
            static const struct { int applied, wanted, release, cut, want; } aw[] = {
                { 546, 0, 0, 0x20, 1 },         // applied 3 deg, wanted 0: counted
                { 0, 546, 0, 0x20, 0 },         // applied 0, wanted 3 deg: not
                { -1456, -182, 0, 0x20, 1 },    // the taper case: applied -8 deg, wanted -1 deg: counted
                { -182, -1456, 0, 0x20, 0 },    // applied -1 deg, wanted -8 deg: not
                { 345, 1638, 0, 0x20, 0 },      // applied 1.9 deg, wanted 9 deg: not
                { 364, 0, 1, 0x08, 1 },         // release with a fast cut: applied 2.0 deg, wanted 0: counted
                { 0, 364, 1, 0x08, 0 },         // release with a fast cut: applied 0, wanted 2.0 deg: not
            };
            for (unsigned k = 0; k < sizeof(aw) / sizeof(aw[0]); k++) {
                settle(0.0, 150);
                l_trip_apart(aw[k].applied, aw[k].wanted, aw[k].release, aw[k].cut);
                CHECK(A_TRIPS_COUNTED == aw[k].want && a.trips_acting == 1 && a.latch == 0,
                      "%s, a trip with the applied angle %d and the integrator's %d units (release %d, cut %02X): counted %u (want %d)",
                      img, aw[k].applied, aw[k].wanted, aw[k].release, aw[k].cut, A_TRIPS_COUNTED, aw[k].want);
            }
        }
        // two counted trips (not release, 3 deg) latch, as before
        settle(0.0, 150);
        l_trip(Q(3.0), 0, 0x20);
        l_acting(3.0, 150);
        l_trip(Q(3.0), 0, 0x01);
        CHECK(a.latch == FOC_ACT_ABORT_TRIP2 && A_TRIPS_COUNTED == 2 && a.trips_acting == 2 && A_TRIP_CUT_LAST == 0x01 && A_TRIP_CUT_OR == 0x21,
              "%s: two counted trips: latch %u counted %u acting %u cut %02X / %02X", img, a.latch, A_TRIPS_COUNTED, a.trips_acting, A_TRIP_CUT_LAST, A_TRIP_CUT_OR);
        // the ride of build 169 (2026-12-05): three release trips, the angle 0.00 - no latch now (it latched at the second)
        settle(0.0, 150);
        l_trip(0, 1, 0x10);
        l_acting(0.0, 150);
        l_trip(0, 1, 0x30);
        l_acting(0.0, 150);
        l_trip(0, 1, 0x10);
        run(200, 1);
        CHECK(a.latch == 0 && A_TRIPS_COUNTED == 0 && A_TRIPS_RELEASE == 3 && a.trips_acting == 3 && a.mode == FOC_ACT_MODE_ACT && A_TRIP_CUT_OR == 0x30,
              "%s, the ride's sequence (three release trips at 0.00 deg): latch %u counted %u release %u acting %u mode %u",
              img, a.latch, A_TRIPS_COUNTED, A_TRIPS_RELEASE, a.trips_acting, a.mode);
        // the same three trips NOT of the release class but at 0.00 deg: no latch either (the angle rule)
        settle(0.0, 150);
        l_trip(0, 0, 0); l_acting(0.0, 150); l_trip(Q(1.9), 0, 0); l_acting(0.0, 150); l_trip(-Q(1.9), 0, 0);
        run(200, 1);
        CHECK(a.latch == 0 && A_TRIPS_COUNTED == 0 && a.trips_acting == 3, "%s: three trips under 2 deg, not release: latch %u counted %u", img, a.latch, A_TRIPS_COUNTED);
        // release trips between them do not reset anything: counted, release, counted -> latch at the second counted
        settle(0.0, 150);
        l_trip(-Q(4.0), 0, 0); l_acting(-4.0, 150); l_trip(-Q(4.0), 1, 0);
        CHECK(a.latch == 0 && A_TRIPS_COUNTED == 1, "%s: counted then release: latch %u", img, a.latch);
        l_acting(-4.0, 150); l_trip(-Q(4.0), 0, 0);
        CHECK(a.latch == FOC_ACT_ABORT_TRIP2 && A_TRIPS_COUNTED == 2 && A_TRIPS_RELEASE == 1 && a.trips_acting == 3,
              "%s: counted, release, counted: latch %u counted %u release %u acting %u", img, a.latch, A_TRIPS_COUNTED, A_TRIPS_RELEASE, a.trips_acting);
        // on its way back (state OUT: switched off while at 3 deg): a trip there counts as while acting - not release: counted
        for (int rel = 0; rel <= 1; rel++) {
            settle(0.0, 150);
            l_acting(3.0, 150);
            a.mode = 0; step();
            CHECK(a.state == FOC_ACT_STATE_OUT && a.delta_q8_8 != 0, "%s: on its way back: state %u angle %d", img, a.state, a.delta_q8_8);
            l_trip(Q(3.0), rel, 0);
            CHECK(A_TRIPS_COUNTED == !rel && a.trips_acting == 1 && A_TRIPS_RELEASE == rel,
                  "%s: a trip on the way back at 3 deg, release %d: counted %u acting %u release %u", img, rel, A_TRIPS_COUNTED, a.trips_acting, A_TRIPS_RELEASE);
        }
        // a trip while the regulator does not run (idle, angle 0) counts nowhere but in trips_release
        settle(0.0, 150);
        a.mode = 0; run(300, 1);
        CHECK(a.state == FOC_ACT_STATE_IDLE, "%s: idle %u", img, a.state);
        l_trip(0, 0, 0x02);
        l_trip(0, 1, 0x02);
        CHECK(A_TRIPS_COUNTED == 0 && a.trips_acting == 0 && A_TRIPS_RELEASE == 1 && A_TRIP_CUT_LAST == 0x02 && a.latch == 0,
              "%s: trips while idle: counted %u acting %u release %u", img, A_TRIPS_COUNTED, a.trips_acting, A_TRIPS_RELEASE);
    }
    ride = 0;
    printf("   both reg images: one trip at 0 / 1.9 / 2.0 / -2.0 / -1.9 / 9 deg (units 0 / 345 / 364 / -364 / -345 / 1638), release or not:\n"
           "     counted exactly when not release and |angle| >= 364 units; trips_acting counts every one (as builds 145 ... 173);\n"
           "     two counted trips latch (7); the ride of build 169 (three release trips at 0.00 deg) no longer latches; three\n"
           "     trips under 2 deg do not; counted / release / counted latches at the second counted; on the way back (OUT) at\n"
           "     3 deg: counted unless release; idle: release counted only;\n"
           "     the cut flags of the last trip and of all of them are kept (+86 / +87); a release trip with a fast cut (overshoot,\n"
           "     1/8 cuts: 0x0F) counts as non-release (2.0 deg yes, 1.9 deg no); with ramp-down flags only (0x10 ... 0x80) it does not;\n"
           "     M19f (T-7): with the applied angle and the integrator's apart (a bound moving past the angle) the APPLIED one decides\n");
}
