// SPDX-License-Identifier: GPL-3.0-only
// The Id regulator's ride page (hub task M18, task 4): firmware files foc_page.h / foc_page.c, unchanged; included
// by ride_test.c. Output: regp_page.bin (the page as a save would write it) and regp_expected.txt (its values in
// decode.py's line form). M19f (review D-1 / D-2): the page carries the build number of the present reg-hold image (185),
// which has every field; the same page as builds 169 and 153 wrote it (the fields those builds do not have are reserved,
// so 0) goes to regp_page_169.bin / regp_page_153.bin with regp_expected_169.txt / _153.txt; the Makefile also checks
// that decode.py prints no value of a field those builds do not have.
#include "foc_page.h"
static void regp_seal(foc_page_t *p);
static void regp_expect(const foc_page_t *pp, const char *name, uint32_t at);

static void test_foc_page(void)
{
    CHECK(sizeof(foc_page_t) == 256 && offsetof(foc_page_t, type) == 12 && offsetof(foc_page_t, passes) == 16 && offsetof(foc_page_t, passes_acting) == 24
          && offsetof(foc_page_t, passes_at_lo) == 40 && offsetof(foc_page_t, entries) == 44 && offsetof(foc_page_t, exits) == 48 && offsetof(foc_page_t, holds) == 76
          && offsetof(foc_page_t, cell) == 96 && offsetof(foc_page_t, angle_max) == 192 && offsetof(foc_page_t, reversals) == 196 && offsetof(foc_page_t, latch) == 200
          && offsetof(foc_page_t, latch_pass) == 204 && offsetof(foc_page_t, latch_erps) == 208 && offsetof(foc_page_t, latch_angle) == 214
          && offsetof(foc_page_t, mech_reversals) == 216 && offsetof(foc_page_t, mech_max) == 218 && offsetof(foc_page_t, start) == 219 && offsetof(foc_page_t, crc) == 254,
          "regulator page: an offset moved: update decode.py and the comments");
    static foc_page_t p;
    foc_page_prev_t prev;
    foc_act_t a;
    foc_page_in_t in;
    memset(&p, 0, sizeof(p)); memset(&prev, 0, sizeof(prev)); memset(&a, 0, sizeof(a)); memset(&in, 0, sizeof(in));
    p.type = FOC_PAGE_TYPE; p.build_id = 201;      // the reg-hold image of M21: every field
    in.erps = 120; in.duty = 150; in.reading = 20; in.speed_band = 1; in.batt_band = 0; in.id = -80; in.iq = 900;
#define PASSES(n) for (int i_ = 0; i_ < (n); i_++) foc_page_pass(&p, &prev, &a, &in)
    PASSES(100);                                                            // off
    CHECK(p.passes == 100 && p.passes_armed == 0 && p.entries == 0 && p.mode == 0, "page: off");
    a.mode = 1; a.state = FOC_ACT_STATE_IDLE; a.why = FOC_ACT_WHY_HOLDOFF; PASSES(100);     // dry, hold-off
    a.state = FOC_ACT_STATE_DRY; a.why = 0; a.delta_wanted = -300; PASSES(50);              // dry running: nothing applied
    CHECK(p.entries == 1 && p.passes_armed == 150 && p.passes_acting == 0 && p.cell[1][0].n == 0, "page: dry");
    a.mode = 2; a.state = FOC_ACT_STATE_ACT; a.delta_q8_8 = -300; a.bound_lo = -728; a.bound_hi = 1274; PASSES(200);      // dry -> act: a run starts
    a.hold = FOC_ACT_HOLD_SPEED; in.speed_band = 3; in.erps = 240; PASSES(30);
    a.hold = FOC_ACT_HOLD_GIVING; a.flags = FOC_ACT_F_INIT | FOC_ACT_F_PINNED | FOC_ACT_F_GIVING; a.delta_q8_8 = -100; in.batt_band = 2; PASSES(10);
    a.hold = 0; a.flags = FOC_ACT_F_INIT | FOC_ACT_F_AT_BOUND; a.delta_q8_8 = a.delta_wanted = -728; in.speed_band = 0; in.batt_band = 1; PASSES(7);
    a.delta_q8_8 = a.delta_wanted = 1274; PASSES(5);
    a.flags = FOC_ACT_F_INIT;
    CHECK(p.entries == 2 && p.passes_acting == 252 && p.cell[1][0].n == 200 && p.cell[1][0].angle_sum == -60000 && p.cell[3][0].n == 30 && p.cell[3][0].angle_sum == -9000
          && p.cell[3][2].n == 10 && p.cell[3][2].angle_sum == -1000 && p.cell[0][1].n == 12 && p.cell[0][1].angle_sum == 7 * -728 + 5 * 1274
          && p.holds[9] == 30 && p.holds[7] == 10 && p.passes_pinned == 10 && p.passes_giving == 10 && p.passes_at_lo == 7 && p.passes_at_hi == 5
          && p.angle_min == -728 && p.angle_max == 1274, "page: acting: entries %u acting %u", p.entries, (unsigned) p.passes_acting);
    a.state = FOC_ACT_STATE_OUT; a.why = FOC_ACT_WHY_BRAKE; a.delta_q8_8 = 600; PASSES(20);    // an exit by the brake: counted once
    a.state = FOC_ACT_STATE_IDLE; a.delta_q8_8 = 0; PASSES(100);
    a.state = FOC_ACT_STATE_ACT; a.why = 0; PASSES(40);
    a.abort = FOC_ACT_ABORT_HALL; a.state = FOC_ACT_STATE_IDLE; a.why = FOC_ACT_WHY_ABORTED; PASSES(30);
    a.abort = 0; a.why = FOC_ACT_WHY_DRIVE_OFF; PASSES(10);
    a.state = FOC_ACT_STATE_ACT; a.why = 0; a.delta_q8_8 = -500; PASSES(60);
    CHECK(p.exits[3] == 1 && p.exits[12] == 1 && p.hall_offs == 1 && p.entries == 4 && p.latch == 0, "page: exits %u %u hall %u entries %u", p.exits[3], p.exits[12], p.hall_offs, p.entries);
    // a session latch: the moment is kept, a later pass does not change it
    a.reversals = 9; a.hunt_max = 4; a.trips_acting = 1; a.mech_reversals = 3; a.mech_max = 3; a.start = FOC_ACT_START_ARMED;
    a.latch = FOC_ACT_ABORT_HUNTING; a.mode = 0; a.state = FOC_ACT_STATE_OUT; a.why = FOC_ACT_WHY_LATCHED; a.delta_q8_8 = -485;
    in.erps = 188; in.duty = 231; in.reading = 17; in.id = -333; in.iq = 444;
    PASSES(1);
    uint32_t at = p.passes;
    in.erps = 10; in.duty = 1; in.reading = 2; in.id = 5; in.iq = 6; a.delta_q8_8 = 0; a.state = FOC_ACT_STATE_IDLE; a.latch = FOC_ACT_ABORT_TRIP2;
    PASSES(500);
    CHECK(p.latch == 6 && p.latch_pass == at && p.latch_erps == 188 && p.latch_duty == 231 && p.latch_reading == 17 && p.latch_id == -333 && p.latch_iq == 444
          && p.latch_angle == -485 && p.exits[13] == 1 && p.reversals == 9 && p.hunt_max == 4 && p.mech_reversals == 3 && p.mech_max == 3 && p.trips_acting == 1 && p.mode == 0, "page: the latch's moment");
    // 16-bit counts stop
    p.exits[4] = 65535; p.holds[1] = 65535; p.entries = 65535;
    a.latch = 0; a.mode = 2; a.state = FOC_ACT_STATE_ACT; a.why = 0; a.hold = 1; PASSES(3);
    a.state = FOC_ACT_STATE_IDLE; a.why = 4; a.hold = 0; PASSES(1);
    CHECK(p.exits[4] == 65535 && p.holds[1] == 65535 && p.entries == 65535, "page: a counter went round");
    p.exits[4] = 2; p.holds[1] = 9; p.entries = 7;
    // an exit cause or a band that is none: counted at the end of the table / not counted, nothing written outside
    a.state = FOC_ACT_STATE_ACT; a.why = 0; in.speed_band = 9; PASSES(2);
    a.state = FOC_ACT_STATE_IDLE; a.why = 200; PASSES(1);
    CHECK(p.exits[13] == 2 && p.crc == 0 && p.amp2_max == 0, "page: a cause or band that is none");
    // ---- M19b / M19c (builds 177 / 181): the regulator's trip bytes are copied every pass; the passes at the voltage ceiling
    a.state = FOC_ACT_STATE_IDLE; a.why = 0; a.hold = 0; a.flags = 0; in.speed_band = 0;
    in.trips_counted = 1; in.trips_release = 2; in.trip_cut_last = 0x10; in.trip_cut_or = 0x31;
    in.duty = 252; in.target = 100; in.reading = 90; in.batt_max = 120;
    in.trim_corr = -183; a.delta_q8_8 = 0; PASSES(10);             // trim below -1 deg (-182 units): deficit 10
    in.trim_corr = -182; a.delta_q8_8 = -183; PASSES(7);           // the trim at -1 deg exactly is not below; the regulator is
    in.trim_corr = 0; a.delta_q8_8 = -182; in.reading = 96; PASSES(5);     // neither below -1 deg; reading + 4 = target: deficit 4
    in.reading = 97; PASSES(3);                                     // reading + 4 above the target: not "current to spare"
    in.duty = 249; in.reading = 50; PASSES(4);                      // under duty 250: nothing
    in.duty = 250; in.reading = 50; in.batt_max = 104; a.delta_q8_8 = 0; in.trim_corr = -4000; PASSES(2);     // target + 4 = limit: not cut
    in.duty = 254; in.target = 0; in.reading = 0; in.batt_max = 120; PASSES(3);    // a release at top speed (target 0): not a cut
    CHECK(p.trips_counted == 1 && p.trips_release == 2 && p.trip_cut_last == 0x10 && p.trip_cut_or == 0x31, "page: the trip bytes");
    CHECK(p.ceil_trim_neg == 12 && p.ceil_reg_neg == 7 && p.ceil_rest == 5 && p.ceil_deficit == 10 * 10 + 7 * 10 + 5 * 4 + 2 * 50
          && p.top_target_cut == 25, "page: ceiling %u / %u / %u, deficit %u, target cut %u",
          (unsigned) p.ceil_trim_neg, (unsigned) p.ceil_reg_neg, (unsigned) p.ceil_rest, (unsigned) p.ceil_deficit, (unsigned) p.top_target_cut);
    CHECK(p.amp_over[0] == 0 && p.amp2_max == 0 && p.crc == 0, "page: no amplitude pass with the drive off or no fresh mean");
    // M21: the amplitude. Gate: drive on, fresh mean, under 230 erps; levels 800 / 900 / 1000 counts (x 8 units)
    in.enabled = 1; in.fresh = 0; in.erps = 100; in.id = 0; in.iq = 8000; PASSES(5);           // not fresh
    in.enabled = 0; in.fresh = 1; PASSES(5);                                                     // drive off
    in.enabled = 1; in.erps = 230; PASSES(5);                                                    // at the speed limit: out
    CHECK(p.amp_over[0] == 0 && p.amp2_max == 0, "page: amplitude gate");
    in.erps = 229; in.duty = 77; in.id = -3840; in.iq = 5120; PASSES(3);                        // exactly 6400: level 1 only
    CHECK(p.amp_over[0] == 3 && p.amp_over[1] == 0 && p.amp_over[2] == 0 && p.amp2_max == (6400u * 6400u) >> 16
          && p.amp_max_erps == 114 && p.amp_max_duty == 77, "page: amplitude at level 1 edge: %u %u %u max %u erps %u duty %u",
          p.amp_over[0], p.amp_over[1], p.amp_over[2], p.amp2_max, p.amp_max_erps, p.amp_max_duty);
    in.id = 0; in.iq = 6399; PASSES(2);                                                          // just under
    CHECK(p.amp_over[0] == 3, "page: amplitude just under level 1");
    in.erps = 60; in.duty = 40; in.id = -7199; in.iq = 0; PASSES(1);                            // just under level 2
    CHECK(p.amp_over[0] == 4 && p.amp_over[1] == 0, "page: amplitude just under level 2");
    in.id = 0; in.iq = 7999; PASSES(1);                                                          // just under level 3
    CHECK(p.amp_over[0] == 5 && p.amp_over[1] == 1 && p.amp_over[2] == 0, "page: amplitude just under level 3");
    in.id = -7200; in.iq = 0; PASSES(2);                                                         // level 2 exactly
    in.erps = 50; in.duty = 30; in.id = 0; in.iq = -8000; PASSES(2);                            // level 3 exactly: the new maximum
    in.erps = 10; in.duty = 5; PASSES(1);                                                        // the same size again: where stays
    CHECK(p.amp_over[0] == 10 && p.amp_over[1] == 6 && p.amp_over[2] == 3 && p.amp2_max == (8000u * 8000u) >> 16
          && p.amp_max_erps == 30 && p.amp_max_duty == 40, "page: amplitude levels 2 / 3, the maximum and where (7999 and 8000 are one"
          " step of a2 >> 16: the first, at 60 erps, is kept)");
    in.id = -32768; in.iq = -32768; in.erps = 229; in.duty = 254; PASSES(1);                    // the largest possible: no overflow
    CHECK(p.amp2_max == 0x8000u && p.amp_max_erps == 114 && p.amp_max_duty == 254, "page: amplitude at full scale %u", p.amp2_max);
    p.amp_over[0] = 65534; PASSES(3);
    CHECK(p.amp_over[0] == 65535 && p.amp_over[2] == 7, "page: amplitude count stops at 65535");
    p.amp_over[0] = 10; p.amp2_max = (8000u * 8000u) >> 16; p.amp_max_erps = 30; p.amp_max_duty = 40; p.amp_over[1] = 6; p.amp_over[2] = 3;
    in.enabled = 0; in.fresh = 0;
    CHECK(p.crc == 0, "page: nothing written past the new fields");
#undef PASSES
    // as the save machine seals it (diag_store.c)
    p.magic = FOC_PAGE_MAGIC; p.session = 12; p.gen = 57;
    regp_seal(&p);
    if (write_file("regp_page.bin", &p, sizeof(p))) exit(2);
    regp_expect(&p, "regp_expected.txt", at);
    // M19f (review D-2): the same page from builds that do not have every field: 169 (no M19 fields; its latch, the
    // second trip, drove the trim in mode 2) and 153 (no mech, start and M19 fields)
    CHECK(offsetof(foc_page_t, trips_counted) == 220 && offsetof(foc_page_t, top_target_cut) == 240 && offsetof(foc_page_t, amp_over) == 244
          && offsetof(foc_page_t, amp2_max) == 250 && offsetof(foc_page_t, amp_max_erps) == 252 && offsetof(foc_page_t, amp_max_duty) == 253,
          "regulator page: the M19 / M21 fields moved: update decode.py and the old-build pages here");
    static foc_page_t q;
    q = p; q.build_id = 169; q.latch = FOC_ACT_ABORT_TRIP2;
    memset((uint8_t *) &q + 220, 0, 34);         // the M19 and M21 fields
    regp_seal(&q);
    if (write_file("regp_page_169.bin", &q, sizeof(q))) exit(2);
    regp_expect(&q, "regp_expected_169.txt", at);
    q.build_id = 153; q.mech_reversals = 0; q.mech_max = 0; q.start = 0;
    regp_seal(&q);
    if (write_file("regp_page_153.bin", &q, sizeof(q))) exit(2);
    regp_expect(&q, "regp_expected_153.txt", at);
    printf("regulator page (foc_page.c): passes armed and acting, runs started and ended by cause (once per run), passes held by cause, the cells\n"
           "  of the ride record's grid (passes acting, sum of the applied angle), passes pinned / giving back / at either bound, the angle's\n"
           "  extremes, the reversal counts, the hall switch-off; a session latch's moment is kept as first seen; 16-bit counts stop at 65535;\n"
           "  written as build 201 (every field), and as builds 169 / 153 with the fields they do not have at 0 (M19f, decode.py's gating);\n"
           "  M21: the mean current vector's size - gate (drive on, fresh, under 230 erps), the three levels at their edges, the maximum and\n"
           "  where it was first reached, full scale without overflow, counts stop at 65535\n");
}

static void regp_seal(foc_page_t *p)
{
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < FOC_PAGE_CRC_OFFSET; i++) crc16(((const uint8_t *) p)[i], &c);
    p->crc = c;
}

// the lines decode.py must print for this page (exact lines; the Makefile checks that every one is there)
static void regp_expect(const foc_page_t *pp, const char *name, uint32_t at)
{
    const foc_page_t *q = pp;
    unsigned b = q->build_id;
    FILE *e = fopen(name, "w");
    if (!e) exit(2);
    fprintf(e, "  regp_valid: YES\n  regp_session = 12\n  regp_gen = 57\n  regp_type = 1\n  regp_build_id = %u\n", b);
    fprintf(e, "  regp_passes = %u\n  regp_passes_armed = %u\n  regp_passes_acting = %u\n", (unsigned) q->passes, (unsigned) q->passes_armed, (unsigned) q->passes_acting);
    fprintf(e, "  regp_passes_pinned = 10\n  regp_passes_giving = 10\n  regp_passes_at_hi = 5\n  regp_passes_at_lo = 7\n");
    fprintf(e, "  regp_entries = 8\n  regp_hall_offs = 1\n");
    fprintf(e, "  regp_exits = 0 0 0 1 2 0 0 0 0 0 0 0 1 2\n  regp_holds = 0 9 0 0 0 0 0 10 0 30\n");
    fprintf(e, "  regp_cell[1][0] = 200 -60000\n  regp_cell[3][2] = 10 -1000\n");
    fprintf(e, "  regp_angle_max = 1274\n  regp_angle_min = -728\n  regp_reversals = 9\n  regp_hunt_max = 4\n  regp_trips_acting = 1\n");
    if (b >= 157) fprintf(e, "  regp_mech_reversals = 3\n  regp_mech_max = 3\n");
    else fprintf(e, "  regp_mech_reversals / mech_max: not in build %u (from build 157)\n", b);
    if (b >= 161) fprintf(e, "  regp_start = 1\n    -> this power-on began: ARMED BY DEFAULT (the brake was not held at the start)\n");
    else fprintf(e, "  regp_start: not in build %u (from build 161)\n", b);
    if (b >= 177) {
        fprintf(e, "  regp_trips_counted = 1\n  regp_trips_release = 2\n  regp_trip_cut_last = 0x10\n  regp_trip_cut_or = 0x31\n");
        fprintf(e, "  regp_ceil_trim_neg = 12\n  regp_ceil_reg_neg = 7\n  regp_ceil_rest = 5\n  regp_ceil_deficit = 290\n  regp_top_target_cut = 25\n");
    } else {
        fprintf(e, "  regp_trips_counted / trips_release / trip_cut_* / ceil_* / top_target_cut (M19): not in build %u (from build 177)\n", b);
    }
    if (b >= 201) {
        fprintf(e, "  regp_amp_over = 10 6 3\n  regp_amp2_max = 976\n  regp_amp_max_erps = 30\n  regp_amp_max_duty = 40\n");
    } else {
        fprintf(e, "  regp_amp_over / amp2_max / amp_max_* (M21): not in build %u (from build 201)\n", b);
    }
    fprintf(e, "  regp_latch = %u\n  regp_latch_pass = %u\n  regp_latch_erps = 188\n  regp_latch_duty = 231\n  regp_latch_reading = 17\n  regp_latch_id = -333\n  regp_latch_iq = 444\n  regp_latch_angle = -485\n",
            q->latch, (unsigned) at);
    fprintf(e, "       The regulator was off from then until power-off; %s drove.\n",
            (b >= 177) ? "the table and field weakening (lead trim in mode 1, M19a)" : "the lead trim (mode 2)");
    fclose(e);
}
