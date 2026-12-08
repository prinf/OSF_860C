// SPDX-License-Identifier: GPL-3.0-only
// M22: host vectors for the release regime R (foc_rel.h): every row of the rule (RELEASE.md section 1 with the
// accepted changes and the hub's "off" definition), then invariants on random input. Exit 1 on a failure.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "foc_rel.h"

foc_rel_t foc_rel;      // (the header declares it; the firmware's is in systick.c)
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static foc_rel_in_t base(void)
{
    foc_rel_in_t in;
    memset(&in, 0, sizeof(in));
    in.erps = 350; in.erps_f = 350; in.id = -200; in.iq = 300; in.target = 20; in.reading = 30; in.mode = FOC_REL_RUN; in.frame = 16;
    return in;
}
// one 200 Hz pass after a ms in which the duty controller ramped down for a target alone and stood at the floor
static int32_t pass_floored(foc_rel_t *s, const foc_rel_in_t *in)
{
    s->flags |= FOC_REL_F_FALL | FOC_REL_F_FLOOR;
    return foc_rel_step(s, in);
}

int main(void)
{
    foc_rel_t s;
    foc_rel_in_t in;

    // ---- DOWN: zone, both notes, reading over target, Iq > 0 -> r falls by min(91, 16 x steps over)
    memset(&s, 0, sizeof(s)); in = base();
    in.reading = 22; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == -32 && (s.flags & FOC_REL_F_ACTIVE) && (s.flags & FOC_REL_F_ZONE), "down: 2 steps over = -32, r %d", s.r_q8_8);
    in.reading = 30; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == -32 - 91, "down: 10 steps over = the full step 91, r %d", s.r_q8_8);
    // without the notes, or one of them: no fall
    memset(&s, 0, sizeof(s)); foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == 0, "down: no notes, no fall");
    s.flags |= FOC_REL_F_FALL; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == 0, "down: FALL without FLOOR, no fall");
    s.flags |= FOC_REL_F_FLOOR; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == 0, "down: FLOOR without FALL, no fall");
    // the notes are taken: the next pass without new notes does not fall again
    pass_floored(&s, &in); int32_t r1 = s.r_q8_8; foc_rel_step(&s, &in);
    CHECK(r1 == -91 && s.r_q8_8 == -91, "down: notes cleared after a pass (%d, %d)", r1, s.r_q8_8);
    // reading at or under target: no fall
    memset(&s, 0, sizeof(s)); in = base(); in.reading = 20; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == 0, "down: reading = target, no fall");

    // ---- ZONE: min(hall, filtered) >= 250
    memset(&s, 0, sizeof(s)); in = base(); in.erps = 300; in.erps_f = 249; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == 0 && !(s.flags & FOC_REL_F_ZONE), "zone: filtered 249 -> out");
    in.erps = 249; in.erps_f = 300; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == 0 && !(s.flags & FOC_REL_F_ZONE), "zone: hall 249 -> out");
    in.erps = 250; in.erps_f = 250; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == -91 && (s.flags & FOC_REL_F_ZONE), "zone: 250 / 250 -> in");

    // ---- Iq in the regulator's frame (foc_act's frame in force)
    // at 385 erps, frame 16: eps = (290 x 16 x 173) >> 8 = 3135; Id -600 adds (600 x 3135) >> 15 = 57 to Iq
    memset(&s, 0, sizeof(s)); in = base(); in.erps = 385; in.erps_f = 385; in.id = -600; in.iq = -50; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == -91, "frame: trim-frame Iq -50 turns to +7 at 385 erps: falls, r %d", s.r_q8_8);
    memset(&s, 0, sizeof(s)); in.frame = 0; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == 0, "frame 0: Iq -50 stays: no fall");
    memset(&s, 0, sizeof(s)); in.frame = 16; in.iq = -58; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == 0, "frame: Iq -58 turns to -1: no fall");
    memset(&s, 0, sizeof(s)); in = base(); in.iq = 0; in.id = 0; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == 0, "Iq 0: no fall");

    // ---- BACK: reading 2 steps or more under target -> r rises by min(91, 16 x steps under); out of the zone 91
    memset(&s, 0, sizeof(s)); in = base(); s.r_q8_8 = -500; s.r_min = -500;
    in.reading = 19; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == -500, "back: 1 step under: holds, r %d", s.r_q8_8);
    in.reading = 18; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == -500 + 32, "back: 2 steps under: +32, r %d", s.r_q8_8);
    in.reading = 0; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == -468 + 91, "back: 20 steps under: +91");
    s.r_q8_8 = -50; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == 0, "back: stops at 0");
    memset(&s, 0, sizeof(s)); in = base(); s.r_q8_8 = -500; in.erps = 200; in.reading = 30; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == -409 && s.left_zone == 1 && (s.flags & FOC_REL_F_LEFT), "back: out of the zone +91, left counted, r %d", s.r_q8_8);
    foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == -318 && s.left_zone == 1, "back: left counted once per event");

    // ---- GIVE UP at FOC_REL_MIN: the floor drops (no ZONE flag), counted; r stays until the event is over
    memset(&s, 0, sizeof(s)); in = base(); s.r_q8_8 = FOC_REL_MIN + 50; pass_floored(&s, &in);
    CHECK(s.r_q8_8 == FOC_REL_MIN && s.gave_up_min == 1 && (s.flags & FOC_REL_F_GAVE_UP) && !(s.flags & FOC_REL_F_ZONE),
          "give up at -25 deg: r %d flags %02x", s.r_q8_8, s.flags);
    pass_floored(&s, &in);
    CHECK(s.r_q8_8 == FOC_REL_MIN && s.gave_up_min == 1, "give up: no further fall, counted once");
    // the event ends: back to 0 with the target above the reading, the floor returns
    in.reading = 0; for (int i = 0; i < 60; i++) foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == 0 && !(s.flags & FOC_REL_F_GAVE_UP) && (s.flags & FOC_REL_F_ZONE), "give up: over at r 0 with target > reading");

    // ---- the TIME LIMIT: 200 passes of floor in a row with the reading over its target
    memset(&s, 0, sizeof(s)); in = base(); in.iq = -100; in.id = 0;           // (Iq <= 0: r does not fall, the floor holds)
    for (int i = 0; i < 199; i++) pass_floored(&s, &in);
    CHECK(!(s.flags & FOC_REL_F_GAVE_UP) && s.gave_up_time == 0, "time limit: not at 199");
    pass_floored(&s, &in);
    CHECK((s.flags & FOC_REL_F_GAVE_UP) && s.gave_up_time == 1 && !(s.flags & FOC_REL_F_ZONE), "time limit: at 200 the floor drops");
    CHECK(s.hold_passes == 0, "M4: the counter is cleared at the give-up (%u)", s.hold_passes);
    // M3: a pass without the floor note counts DOWN by one (not a reset): 150 counted, 10 without the note, then the
    // give-up after 60 more counted passes
    memset(&s, 0, sizeof(s));
    for (int i = 0; i < 150; i++) pass_floored(&s, &in);
    for (int i = 0; i < 10; i++) foc_rel_step(&s, &in);
    CHECK(s.hold_passes == 140, "M3: 150 counted, 10 without the note: %u (want 140)", s.hold_passes);
    { int at = -1; for (int i = 0; i < 80 && at < 0; i++) { pass_floored(&s, &in); if (s.flags & FOC_REL_F_GAVE_UP) at = i; }
      CHECK(at == 59 && s.gave_up_time == 1, "M3: the give-up after 60 more counted passes (at %d)", at); }
    // ... and not below 0
    memset(&s, 0, sizeof(s)); for (int i = 0; i < 5; i++) foc_rel_step(&s, &in);
    CHECK(s.hold_passes == 0, "M3: counts down not below 0");
    // M3: the target 0 counts even with the reading at 0 (no down step possible: reading not above the target)
    memset(&s, 0, sizeof(s)); in = base(); in.target = 0; in.reading = 0;
    { int at = -1; for (int i = 0; i < 220 && at < 0; i++) { pass_floored(&s, &in); if (s.flags & FOC_REL_F_GAVE_UP) at = i; }
      CHECK(at == 199 && s.gave_up_time == 1 && s.r_q8_8 == 0, "M3: target 0, reading 0 at the floor: give-up at the 200th pass (%d)", at); }
    // M3: the reading at the target (> 0) does not count
    memset(&s, 0, sizeof(s)); in = base(); in.target = 20; in.reading = 20;
    for (int i = 0; i < 300; i++) pass_floored(&s, &in);
    CHECK(s.gave_up_time == 0 && s.hold_passes == 0, "M3: reading = target > 0 is not counted (%u)", s.hold_passes);
    // M3: the counter is cleared at the end of the event
    memset(&s, 0, sizeof(s)); in = base(); in.iq = -100; in.id = 0;
    for (int i = 0; i < 120; i++) pass_floored(&s, &in);
    in.reading = 0; foc_rel_step(&s, &in);
    CHECK(s.hold_passes == 0, "M3: the end of the event clears the counter (%u)", s.hold_passes);
    // M4: whatever the caller leaves in it, the counter is < 200 after a pass; after a give-up the next event counts 200 anew
    memset(&s, 0, sizeof(s)); in = base(); in.iq = -100; in.id = 0;
    s.hold_passes = 250; foc_rel_step(&s, &in);
    CHECK(s.hold_passes < FOC_REL_HOLD_PASSES, "M4: 250 left in the counter: %u after a pass without the note", s.hold_passes);
    memset(&s, 0, sizeof(s));
    for (int i = 0; i < 200; i++) pass_floored(&s, &in);
    CHECK(s.gave_up_time == 1, "M4: first event gave up");
    in.reading = 0; foc_rel_step(&s, &in); in.reading = 30;                    // the event is over
    { int at = -1; for (int i = 0; i < 220 && at < 0; i++) { pass_floored(&s, &in); if (s.flags & FOC_REL_F_GAVE_UP) at = i; }
      CHECK(at == 199 && s.gave_up_time == 2, "M4: the next event gives up only after 200 counted passes again (at %d)", at); }

    // ---- M5: an event under way with the target 0 stays in the zone down to FOC_REL_ERPS_HOLD
    memset(&s, 0, sizeof(s)); in = base(); in.target = 0; in.reading = 10;
    for (int i = 0; i < 5; i++) pass_floored(&s, &in);
    CHECK(s.r_q8_8 < 0, "M5: r under way (%d)", s.r_q8_8);
    in.erps = in.erps_f = 200; { int16_t r0 = s.r_q8_8; foc_rel_step(&s, &in);
      CHECK((s.flags & FOC_REL_F_ZONE) && s.r_q8_8 == r0 && s.left_zone == 0, "M5: 200 erps, target 0: still in the zone, r held (%d -> %d, flags %02x)", r0, s.r_q8_8, s.flags); }
    pass_floored(&s, &in);
    CHECK(s.r_q8_8 < -91, "M5: at 200 erps with the target 0 the floor still steps r down (%d)", s.r_q8_8);
    in.erps = in.erps_f = 150; foc_rel_step(&s, &in);
    CHECK(s.flags & FOC_REL_F_ZONE, "M5: 150 erps: still in the zone");
    in.erps = in.erps_f = 149; { int16_t r0 = s.r_q8_8; foc_rel_step(&s, &in);
      CHECK(!(s.flags & FOC_REL_F_ZONE) && s.r_q8_8 == r0 + FOC_REL_STEP && s.left_zone == 1, "M5: 149 erps: out, walks back"); }
    // the target above 0 at 200 erps: out of the zone (the plain edge)
    memset(&s, 0, sizeof(s)); in = base(); in.target = 20; in.reading = 30;
    for (int i = 0; i < 5; i++) pass_floored(&s, &in);
    in.erps = in.erps_f = 200; foc_rel_step(&s, &in);
    CHECK(!(s.flags & FOC_REL_F_ZONE), "M5: target 20 at 200 erps: out of the zone");
    // r at 0 (no event under way) with the target 0 at 200 erps: not in the zone (an event must begin at 250)
    memset(&s, 0, sizeof(s)); in = base(); in.target = 0; in.reading = 10; in.erps = in.erps_f = 200;
    pass_floored(&s, &in);
    CHECK(!(s.flags & FOC_REL_F_ZONE) && s.r_q8_8 == 0, "M5: no event under way: 200 erps is out of the zone");

    // ---- the hold counter counts only floor passes WITHOUT a down step (hub ruling 2026-12-05)
    // a hand ease longer than 1 s: target 149 -> 20 over 300 passes (1.5 s), the reading one step above it, Iq > 0:
    // no give-up before r reaches FOC_REL_MIN
    {
        memset(&s, 0, sizeof(s)); in = base(); int gave_at = -1, min_at = -1;
        for (int i = 0; i < 300; i++) {
            in.target = (uint8_t) (149 - (129 * i) / 299); in.reading = (uint8_t) (in.target + 1);
            pass_floored(&s, &in);
            if ((gave_at < 0) && (s.flags & FOC_REL_F_GAVE_UP)) gave_at = i;
            if ((min_at < 0) && (s.r_q8_8 == FOC_REL_MIN)) min_at = i;
        }
        CHECK(s.gave_up_time == 0 && min_at >= 0 && gave_at == min_at && s.gave_up_min == 1,
              "hold: a long ease gave up by the time limit while r was still stepping (give-up %d, end %d)", gave_at, min_at);
    }
    // the worst case with progress: 16 a pass from 0 to the end - 285 passes, ends at FOC_REL_MIN, nothing after
    {
        memset(&s, 0, sizeof(s)); in = base(); in.target = 20; in.reading = 21; int min_at = -1;
        for (int i = 0; i < 400; i++) { pass_floored(&s, &in); if ((min_at < 0) && (s.r_q8_8 == FOC_REL_MIN)) min_at = i; }
        CHECK(min_at == 284 && s.gave_up_min == 1 && s.gave_up_time == 0 && s.r_q8_8 == FOC_REL_MIN && !(s.flags & FOC_REL_F_ZONE),
              "hold: worst case with progress ends at pass %d (285th), then nothing further", min_at);
    }
    // alternating: 150 passes without a step, one with a step, 150 without - a step does NOT reset the count: gives up
    // at the 200th pass without a step (the 50th of the second run)
    {
        memset(&s, 0, sizeof(s)); in = base(); in.target = 20; in.reading = 30; int gave_at = -1;
        for (int i = 0; i < 301; i++) {
            in.iq = (i == 150) ? 300 : -100; in.id = 0;
            pass_floored(&s, &in);
            if ((gave_at < 0) && (s.flags & FOC_REL_F_GAVE_UP)) gave_at = i;
        }
        CHECK(gave_at == 200 && s.gave_up_time == 1 && s.r_q8_8 == -91, "hold: a step does not reset the count (give-up at %d, r %d)", gave_at, s.r_q8_8);
    }
    // ---- the record
    memset(&s, 0, sizeof(s)); in = base();
    pass_floored(&s, &in); pass_floored(&s, &in); pass_floored(&s, &in);       // -91, -182, -273
    CHECK(s.events == 1 && s.r_min == -273 && s.passes == 3, "record: event at -1 deg once, r_min, passes (%u %d %u)", s.events, s.r_min, s.passes);

    // ---- OFF (hub rulings): r is never stepped while the PWM is on
    // the brake with the drive enabled: r FROZEN at -25 deg, this pass and the following ones; no floor
    memset(&s, 0, sizeof(s)); in = base(); s.r_q8_8 = FOC_REL_MIN; s.flags = FOC_REL_F_ZONE | FOC_REL_F_ACTIVE;
    in.mode = FOC_REL_FREEZE;
    for (int i = 0; i < 10; i++) { pass_floored(&s, &in); in.reading = (uint8_t) (i * 7); }
    CHECK(s.r_q8_8 == FOC_REL_MIN && (s.flags & FOC_REL_F_ACTIVE) && !(s.flags & FOC_REL_F_ZONE), "brake, drive on: r frozen, r %d flags %02x", s.r_q8_8, s.flags);
    CHECK(foc_rel_floor(&s, 350, 350 * 67, 48000) == 0, "brake: no floor");
    // the drive disabled (PWM off): 0 at once, record and session bit kept
    s.r_min = -273; s.events = 1; s.flags |= FOC_REL_F_SESSION_OFF; in.mode = FOC_REL_ZERO; foc_rel_step(&s, &in);
    CHECK(s.r_q8_8 == 0 && s.flags == FOC_REL_F_SESSION_OFF && s.r_min == -273 && s.events == 1, "drive off: r 0 at once, flags %02x", s.flags);
    // any other off condition with the PWM on: walks back at 91 a pass, never falls
    memset(&s, 0, sizeof(s)); s.r_q8_8 = -200; in = base(); in.mode = FOC_REL_BACK;
    pass_floored(&s, &in); CHECK(s.r_q8_8 == -109 && !(s.flags & FOC_REL_F_ZONE), "back off: +91, r %d", s.r_q8_8);
    pass_floored(&s, &in); pass_floored(&s, &in); CHECK(s.r_q8_8 == 0 && !(s.flags & FOC_REL_F_ACTIVE), "back off: to 0");
    CHECK(foc_rel_floor(&s, 350, 350 * 67, 48000) == 0, "back off: no floor");

    // ---- the gate
    memset(&s, 0, sizeof(s));
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_RUN, "gate: armed start, all clear -> on");
    CHECK(foc_rel_gate(&s, FOC_REL_START_HUB, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_RUN, "gate: hub -> on");
    CHECK(foc_rel_gate(&s, 0, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_BACK, "gate: start not decided -> back");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 0, 1, 60, 0, 1, 1, 7) == FOC_REL_ZERO, "gate: drive off -> zero (before all else)");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 1, 60, 0, 1, 1, 7) == FOC_REL_FREEZE, "gate: brake, drive on -> freeze (before the faults)");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 60, 0, 0, 0, 0) == FOC_REL_BACK, "gate: phase trip held or latched");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 60, 1, 1, 0, 0) == FOC_REL_BACK, "gate: fault_phase_current_peak");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 60, 1, 0, 1, 0) == FOC_REL_BACK, "gate: fault_idc_fast");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 60, 1, 0, 0, 7) == FOC_REL_BACK, "gate: an error state (E07)");
    // M6: with the PWM on and R not running, the battery target 0 freezes r; above 0 it walks back; drive off zeroes
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 0, 1, 0, 0, 7) == FOC_REL_FREEZE, "gate M6: error state with the target 0 -> freeze");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 0, 0, 1, 0, 0) == FOC_REL_FREEZE, "gate M6: trip held, target 0 -> freeze");
    CHECK(foc_rel_gate(&s, 0, 1, 0, 0, 1, 0, 0, 0) == FOC_REL_FREEZE, "gate M6: start not decided, target 0 -> freeze");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 1, 1, 0, 0, 7) == FOC_REL_BACK, "gate M6: error state with the target 1 -> back");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 0, 0, 0, 1, 0, 0, 7) == FOC_REL_ZERO, "gate M6: drive off, target 0 -> zero");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 0, 1, 0, 0, 0) == FOC_REL_RUN, "gate M6: all clear with the target 0 -> on (a release to zero runs R)");
    CHECK(!(s.flags & FOC_REL_F_SESSION_OFF), "gate: none of these is for the whole power-on");
    // M30: code 2 (up to 269 the brake-held start) is never set; if it came it would be "not armed" now, not off for the power-on
    CHECK(foc_rel_gate(&s, 2u, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_BACK && !(s.flags & FOC_REL_F_SESSION_OFF), "gate M30: code 2 -> back, not for the power-on");
    CHECK(foc_rel_gate(&s, FOC_REL_START_HUB, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_RUN, "gate M30: code 2 then hub -> on");
    memset(&s, 0, sizeof(s));
    CHECK(foc_rel_gate(&s, FOC_REL_START_RESTART, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_BACK && (s.flags & FOC_REL_F_SESSION_OFF), "gate: restart start -> off");
    CHECK(foc_rel_gate(&s, FOC_REL_START_ARMED, 1, 0, 60, 1, 0, 0, 0) == FOC_REL_BACK, "gate: restart then armed code -> still off");
    // (a regulator session latch is not an input of the gate: R stays on with it - by the signature)

    // ---- the floor
    memset(&s, 0, sizeof(s)); s.flags = FOC_REL_F_ZONE;
    CHECK(foc_rel_floor(&s, 250, 250 * 67, 54000) == (190u << 8), "floor: K x erps / mV = 190 at 250 erps, 54 V (%u)", foc_rel_floor(&s, 250, 250 * 67, 54000) >> 8);
    CHECK(foc_rel_floor(&s, 350, 350 * 67, 48000) == (254u << 8), "floor: 350 erps at 48 V needs more than full duty: 254");
    CHECK(foc_rel_floor(&s, 1023, 1023 * 67, 30000) == (254u << 8) && foc_rel_floor(&s, 5000, 5000 * 67, 30000) == (254u << 8), "floor: at most 254");
    CHECK(foc_rel_floor(&s, 350, 350 * 67, 29999) == 0, "floor: none under 30 V");
    // the smaller speed (hub 2026-12-06): a hall overread does not lift it; a lower filtered speed lowers it; a negative is 0
    CHECK(foc_rel_floor(&s, 500, 250 * 67, 54000) == (190u << 8), "floor: hall 2 x the PLL speed: the PLL's (%u)", foc_rel_floor(&s, 500, 250 * 67, 54000) >> 8);
    CHECK(foc_rel_floor(&s, 250, 500 * 67, 54000) == (190u << 8), "floor: PLL 2 x the hall speed: the hall's");
    CHECK(foc_rel_floor(&s, 250, -5, 54000) == 0, "floor: a filtered speed below 0: 0");
    // the half-speed guard (hub ruling, option 3): hall 0 or at 40 % of the filtered speed: the filtered; at 60 %: the hall
    CHECK(foc_rel_floor(&s, 0, 250 * 67, 54000) == (190u << 8), "floor: hall 0 (dropout): the filtered speed's (%u)", foc_rel_floor(&s, 0, 250 * 67, 54000) >> 8);
    CHECK(foc_rel_floor(&s, 100, 250 * 67, 54000) == (190u << 8), "floor: hall at 40 %%: the filtered speed's");
    CHECK(foc_rel_floor(&s, 150, 250 * 67, 54000) == (((41046u * 150u * 67u) / (67u * 54000u)) << 8), "floor: hall at 60 %%: the hall's (%u)", foc_rel_floor(&s, 150, 250 * 67, 54000) >> 8);
    CHECK(foc_rel_floor(&s, 125, 250 * 67, 54000) == (((41046u * 125u * 67u) / (67u * 54000u)) << 8), "floor: hall at exactly half: the hall's (the guard is strict)");
    CHECK(foc_rel_floor(&s, 5000, 0x7FFFFFFF, 30000) == (254u << 8), "floor: both speeds at their top: 254 (no overflow)");
    s.flags = 0;
    CHECK(foc_rel_floor(&s, 350, 350 * 67, 48000) == 0, "floor: none without ZONE");

    // ---- the cap of the ramp-down step: never under the floor, NEVER RAISING the duty
    uint32_t at = 0;
    CHECK(foc_rel_cap_step(60000, 300, 0, &at) == 300 && !at, "cap: no floor -> the step");
    CHECK(foc_rel_cap_step(60000, 300, 50000, &at) == 300 && !at, "cap: far over the floor -> the step");
    at = 0; CHECK(foc_rel_cap_step(50200, 300, 50000, &at) == 200 && at, "cap: crossing -> to the floor, noted");
    at = 0; CHECK(foc_rel_cap_step(50000, 300, 50000, &at) == 0 && at, "cap: at the floor -> 0");
    at = 0; CHECK(foc_rel_cap_step(40000, 300, 50000, &at) == 0 && at, "cap: under the floor -> 0 (never raised)");

    // ---- invariants on random input
    srand(12345);
    memset(&s, 0, sizeof(s));
    unsigned long n_down = 0, n_back = 0, n_off = 0;
    for (long k = 0; k < 2000000; k++) {
        in.erps = (uint16_t) (rand() % 500); in.erps_f = (uint16_t) (in.erps + rand() % 40 - 20);
        in.id = (int16_t) (rand() % 4000 - 2000); in.iq = (int16_t) (rand() % 4000 - 2000);
        in.target = (uint8_t) (rand() % 60); in.reading = (uint8_t) (rand() % 60);
        in.mode = (rand() % 50) ? FOC_REL_RUN : (uint8_t) (1 + rand() % 3); in.frame = (uint8_t) ((rand() % 3) * 8);
        uint32_t notes = (uint32_t) (rand() % 4);
        s.flags = (uint8_t) ((s.flags & ~(FOC_REL_F_FALL | FOC_REL_F_FLOOR)) | ((notes & 1) ? FOC_REL_F_FALL : 0) | ((notes & 2) ? FOC_REL_F_FLOOR : 0));
        if (rand() % 20 == 0) s.flags |= FOC_REL_F_SESSION_OFF; else if (rand() % 20 == 0) s.flags &= (uint8_t) ~FOC_REL_F_SESSION_OFF;
        if (rand() % 500 == 0) s.hold_passes = (uint8_t) rand();                // M4: whatever a caller leaves in it
        int32_t r0 = s.r_q8_8;
        uint32_t erps = (in.erps_f < in.erps) ? in.erps_f : in.erps;
        uint32_t zone_x = (erps >= FOC_REL_ERPS_MIN) || ((r0 < 0) && (in.target == 0) && (erps >= FOC_REL_ERPS_HOLD));
        int32_t r = foc_rel_step(&s, &in);
        CHECK(s.hold_passes < FOC_REL_HOLD_PASSES, "random M4: the counter at %u after a pass", s.hold_passes);
        CHECK(r == s.r_q8_8 && r >= FOC_REL_MIN && r <= 0, "random: r out of its range %d", r);
        if (in.mode != FOC_REL_RUN) {
            n_off++;
            CHECK((in.mode == FOC_REL_ZERO) ? (r == 0) : (in.mode == FOC_REL_FREEZE) ? (r == r0) : ((r >= r0) && (r - r0 <= FOC_REL_STEP)),
                  "random: off mode %u: r %d from %d", in.mode, r, r0);
            CHECK(!(s.flags & FOC_REL_F_ZONE), "random: off with ZONE");
            continue;
        }
        CHECK(r - r0 <= FOC_REL_STEP && r0 - r <= FOC_REL_STEP, "random: step %d", r - r0);
        if (r < r0) {
            n_down++;
            CHECK(zone_x && notes == 3 && in.reading > in.target, "random: fell without zone / notes / reading over");
        } else if (r > r0) n_back++;
        if (!zone_x) CHECK(r >= r0, "random: fell out of the zone");
        if (fails > 20) break;
    }
    printf("rel_test: rule rows, gate, floor, cap; random 2e6 passes (%lu down, %lu back, %lu off): %s\n", n_down, n_back, n_off, fails ? "FAILED" : "ALL OK");
    return fails ? 1 : 0;
}
