/*
 * Id regulator through the lead angle, stage 1 (hub task M17 item 2, 2026-12-04; design: ebike-docs
 * research/foc/stage1-design-analysis-2026-12-04, sections 2.3 and 4). It replaces the first acting
 * step of M14 (build 107). Compiled only with DIAG_FOC_ACT (diag.h): the STAND image, and since M18
 * the REG image in its RIDE VARIANT (FOC_ACT_RIDE; ebike-docs research/foc/stage2-design-analysis-2026-12-05,
 * B.2 - B.4: compiled bounds +-9 deg (M18e; +-7 deg until build 165), no step above 200 erps - or, in the
 * reg-edge image, no negative-going step above 4.7 erps per volt of pack -, no heartbeat, session latches). The ride
 * and trim images do not contain it.
 * THIS ACTS ON THE DRIVE - through one number, delta_q8_8, an angle that the 200 Hz pass
 * (update_lead_angle, systick.c) adds into the sum that builds the total lead, before that sum's
 * 0 ... 45 deg limit - and through one flag (FOC_ACT_F_GIVING) that makes field weakening wait.
 * Nothing of it is in a PWM interrupt.
 *
 * What it is: an integrator on the filtered rotor-frame Id (the 64-cycle mean of the corrected
 * frame, lead_trim_obs.id_corr, turned further by a settable speed term) that moves the lead.
 * Positive Id -> more lead (the trim's sign).
 *
 *   mode (THE SWITCH, 0 from every power-on in the stand image):  0 off   1 dry: computed and shown, NOT applied   2 act
 *               REG IMAGE (M18d, on the rider's word of 2026-12-05: the bike is switched off and on during a
 *               ride): ARMED AT POWER-ON - one second after the controller starts the firmware writes mode 2,
 *               UNLESS THE BRAKE IS HELD THEN (the lever held from before switching on until 2 s after: mode 0
 *               for this power-on, the ridden trim behaviour - the rider's way back that needs no tool). Until
 *               that moment the mode is 0. Afterwards the byte is the hub's to write (0 / 1 / 2) as before, and
 *               a session latch holds it at 0 until power-off. `start` says how this power-on began. A brown-out
 *               shows as a power-on reset and arms as before (RAM is cleared, a session latch is gone). From
 *               builds 185 / 189 (M19f) a watchdog, lockup, software or debugger reset leaves it OFF for that
 *               power-on (start 4); the rider's off/on arms it again.
 *   dead-man:   mode 2 acts only while `heartbeat` is not 0. The firmware counts it down by one per
 *               pass (200 per second); the hub rewrites it over the debug link. Lost while acting =
 *               a latched abort.
 *   BOUNDS of the angle, per pass (bound_lo / bound_hi show them):
 *               the corridor of lead_trim.h at this speed (the trim's bytes lead_trim_cfg.upper /
 *               .lower)  x  authority_pct / 100,  not beyond +-cap_q8_8,  not beyond the COMPILED
 *               FOC_ACT_HARD_* (stand -12 / +10 deg, reg +-9 deg),  x  the speed taper: full up to taper_erps, to 0 over the next
 *               30 erps (on the FILTERED speed, M18; taper_erps is limited to 420, so that the bounds are 0
 *               where the exit above 450 erps comes). The integrator is limited to the bounds in force
 *               (anti-wind-up); a bound that moves past the angle brings it in at the slew.
 *   EXIT (the angle goes to 0 at the slew, the integrator with it; back after FOC_ACT_HOLDOFF_PASSES
 *               good passes): drive off, fault, brake, no target, pack voltage low, speed below
 *               50 erps (in again from 60), speed above 450 erps, a phase-current trip counted,
 *               the trip not ready, mode 2 without heartbeat, mode switched off.
 *   HOLD (integrator frozen, no hold-off; `hold` says which): mean current low, generating (the
 *               turned Iq at or below -gen_counts), a phase channel at a rail, battery reading at
 *               or above batt_limit, duty step above duty_limit, the filtered speed above hold_erps
 *               (M18; 0 = no such hold).
 *   NO NEGATIVE-GOING STEP while the duty is pinned (lead_trim_cfg.duty_pin, release 8 below), the
 *               field-weakening offset is not 0, or field weakening's "more" condition holds with
 *               give-back on (M18: whatever the pin rule's bit and threshold say);
 *               and (M18, THE VOLTAGE CEILING) while the filtered speed is above neg_edge_x10 / 10 erps
 *               per volt of pack (0 = no such edge): above the base speed Id = 0 cannot be reached, and
 *               a negative-going step there only trades speed (stage-2 design analysis, A.5).
 *   GIVE-BACK:  while field weakening's own "more" condition holds (duty at its target band, battery
 *               reading a margin under its target) a negative angle goes toward 0 at field
 *               weakening's step, and field weakening does not grow until the angle is back at 0.
 *   ABORT, latched until the hub writes mode 0 (while acting only): the hall error counter moved;
 *               heartbeat lost; RUNAWAY: for 1 s at the corridor's own limit (not at a bound made
 *               smaller by authority_pct, the cap or the taper) with Id asking for more, the duty
 *               not pinned, no field-weakening offset and |Id| above max(100 counts, |Iq| / 2) - and
 *               (M18b, review finding 5) only in passes in which the integrator may move that way: not
 *               while any hold is in force, not above the speed edge for a negative-going push;
 *               |Id| above |Iq| above 3 A for 0.5 s with the duty not pinned and no
 *               field-weakening offset. The last two can be switched off in `opts`: the second one
 *               fires by design while the authority is set too small for the correction needed; with
 *               FOC_ACT_OPT_AB_IDQ_FULL (M18) it counts only where the bound on the side Id asks for is
 *               the corridor's own, as the runaway test does.
 *   HUNTING (M18): a REVERSAL is the applied angle turning back by 2 deg or more while acting (the count starts
 *               anew with every run). `reversals` counts them, `hunt_max` is the largest number inside 5 s (stops
 *               at 4). The stand variant shows them; in the ride variant they latch nothing (see WHAT LATCHES).
 *               WHAT LATCHES (M18d; design analysis section I): three GIVE-BACK TURNS inside 5 s. A give-back
 *               turn is a downward reversal whose way up held 2 deg of give-back (40 passes) and whose top lies
 *               no more than 2 deg above where the give-back left the angle: the give-back has raised the angle
 *               and the regulator has pulled it back, one turn each - the cycle of stand run 7a (2026-12-04).
 *               `mech_reversals` counts them, `mech_max` is the most inside 5 s (stops at 3). Nothing else
 *               latches: the pin, the hold above 200 erps and blocked steps are places a ridden regulator
 *               visits all the time (the rule of builds 157 / 161 latched on speed changes made by the rider,
 *               stand runs of 2026-12-05), and a regulator that follows the load reverses whenever the load
 *               does. Those reversals are counted in `reversals` / `hunt_max` as before.
 *               A swing counts wherever it lies (M18b, review finding 1): until a run's angle has gone one way,
 *               its smallest and largest value are kept, and the way is known as soon as they are 2 deg apart
 *               (that first move is not a reversal: a run that pulls its angle from 0 to its place has none).
 *   RIDE VARIANT (FOC_ACT_RIDE, M18; stage-2 design analysis B.3) - what replaces the heartbeat and the hub's
 *               latched aborts: the heartbeat byte is ignored. Hall error counter moved while acting: off until
 *               the drive has been off (`abort` 3, cleared by "drive off", the lead trim's own rule). SESSION
 *               LATCHES, `latch`, never cleared by the firmware, the mode byte is held at 0 until power-off:
 *               runaway (1), hunting (6), the second phase-current trip of this power-on with the angle
 *               applied (7) - from builds 177 / 181 (M19b) the second trip COUNTED by rule T1 (below: not of
 *               the release class, |angle| >= 2 deg). |Id| above |Iq| is counted only (idq_passes).
 *   the trim:   while the angle is applied or on its way back to 0 (hold_trim) the lead trim is
 *               treated as mode 1: its correction goes to 0 at its slew and stays (systick.c). The
 *               regulator's angle is then an absolute correction of the base table. Not in dry mode.
 *               After a session latch (M19a, builds 177 / 181) the trim stays in mode 1 for the rest of the
 *               power-on: table + field weakening, the daily firmware's angle without its trim.
 *
 * SETTINGS are RAM bytes of foc_act_t written over the debug link; the firmware reads each one once
 * per pass, limits it and writes the limited value back. THE STAND VARIANT'S START VALUES GIVE THE ENVELOPE OF BUILD 107
 * (the ride variant's are its own, below):
 * +-2 deg, 60 ... 150 erps (tapered to 0 at 180), battery reading below 31 steps, duty step 200 or below;
 * the rules of M18 (speed edge, speed hold, FOC_ACT_OPT_AB_IDQ_FULL) are off at the start values.
 *
 * No hardware access and no globals: tools/diag/act_test.c compiles this file and foc_act.c as they are.
 */
#ifndef FOC_ACT_H_
#define FOC_ACT_H_

#include <stdint.h>

#ifndef FOC_ACT_RIDE
#define FOC_ACT_RIDE                0       // 1: the ride variant (diag.h sets it for the firmware: the reg image)
#endif

// ---- compiled
#if FOC_ACT_RIDE
// the ride variant's bounds: the corridor AND +-9 deg (M18e, the rider's decision of 2026-12-05, ebike-docs
// docs/power_and_current_limits.txt; +-7 deg, the lead trim's own range, until build 165):
// upper 9 / 9 / 7 / 3 / 1 deg, lower -4 / -4 / -8 / -9 / -9 deg at 60 / 100 / 150 / 200 / 250 erps.
// (The lead trim's +-7 deg, MAX_LEAD_CORR_Q8_8, is another constant and is not changed.)
#define FOC_ACT_HARD_LO_DEG         (-9)    // the bounds in degrees (the corridor bytes) ...
#define FOC_ACT_HARD_HI_DEG         9
#ifndef FOC_ACT_RIDE_EDGE
#define FOC_ACT_RIDE_EDGE           0       // 1: the reg-edge image (diag.h sets it for the firmware)
#endif
#else
#define FOC_ACT_HARD_LO_DEG         (-12)   // the bounds in degrees (the corridor bytes) ...
#define FOC_ACT_HARD_HI_DEG         10
#endif
// ... and of delta_q8_8 (65536 = 360 deg), whatever is set: derived, so that the two cannot drift apart (M19f, review B2;
// the arithmetic of lead_trim_corridor): ride -1638 / +1638, stand -2184 / +1820
#define FOC_ACT_HARD_LO_Q8_8        ((FOC_ACT_HARD_LO_DEG * 18204) / 100)
#define FOC_ACT_HARD_HI_Q8_8        ((FOC_ACT_HARD_HI_DEG * 18204) / 100)
#define FOC_ACT_SLEW_MAX            30      // largest settable slew per pass (0.16 deg per 5 ms)
#define FOC_ACT_SLEW_MIN            15      // smallest: the slew is also the rate of every return to 0 (M17 review, finding 1)
#define FOC_ACT_TAPER_MAX           420u    // largest settable taper_erps: bounds 0 from 450 erps, where the exit is (finding 2)
#define FOC_ACT_I_SHIFT             5       // integrator: delta = sum of Id (15b) >> 5: 1 count of Id moves 0.0014 deg per pass
#define FOC_ACT_ERPS_IN_LO          60u
#define FOC_ACT_ERPS_OUT_LO         50u
#define FOC_ACT_ERPS_OUT_HI         450u    // above: exit
#define FOC_ACT_TAPER_ERPS          30u     // the bounds go to 0 over this much speed above taper_erps
#define FOC_ACT_FRAME_ERPS          95u     // the extra speed term of the frame counts from here
#define FOC_ACT_FRAME_MUL           173     // Q15 radians per erps and per 1/16 PWM step, x 256 (52.5 us x 2 pi x 32768 / 16 = 0.6756)
#define FOC_ACT_FRAME_MAX           32u     // 2 PWM steps
#define FOC_ACT_GIVE_Q8_8           9       // give-back per pass = field weakening's step (checked in systick.c)
#define FOC_ACT_I_MIN_15B           160     // "current low": mean |I| under 20 counts (as the trim's LEAD_TRIM_I_MIN_15B)
#define FOC_ACT_IDQ_MIN_15B         600     // 3 A at 25 counts per amp, x 8
#define FOC_ACT_IDQ_PASSES          100u    // 0.5 s of fresh means
#define FOC_ACT_RUNAWAY_PASSES      200u    // 1 s
#define FOC_ACT_RUNAWAY_ID_15B      800     // 100 counts x 8
#define FOC_ACT_HOLDOFF_PASSES      100u    // 0.5 s
#define FOC_ACT_GEN_MAX             100u    // largest settable "generating" threshold, counts
#define FOC_ACT_TURN_Q8_8           364     // 2 deg: a reversal of the applied angle
#define FOC_ACT_HUNT_PASSES         1000u   // 5 s
#define FOC_ACT_HUNT_TURNS          4u      // hunt_max stops here (reversals of any kind inside FOC_ACT_HUNT_PASSES; latches nothing)
#define FOC_ACT_CYCLE_TURNS         3u      // so many give-back turns inside FOC_ACT_HUNT_PASSES = the cycle: the hunting latch
#define FOC_ACT_GIVE_TURN_PASSES    40u     // 2 deg of give-back at FOC_ACT_GIVE_Q8_8 a pass, on the way up of a give-back turn
#define FOC_ACT_TRIPS_LATCH         2u      // ride variant: the second COUNTED trip latches (T1 below; up to build 173: every trip with
                                            // the angle applied or on its way back)
// T1 (M19b; ebike-docs research/foc/angle-owner-design-2026-12-05, README 3.3, critique F9): a trip counts toward the
// ride variant's latch only if the regulator was running with its angle applied or on its way back (as before), the
// trip is NOT of the release class (phase_trip.h) and the applied angle was at least 2 deg either way. The latch exists
// to stop a regulator whose angle drives the current up; a release trip is the motor's own generator current above
// its base speed, and at |angle| < 2 deg the angle's share in a trip is under ~50 counts. trips_acting keeps
// counting every trip with the angle applied, as before, so that records stay comparable.
// Hub ruling of 2026-12-05 (critique finding 1 of M19), NARROWED in M19f (day review, safety #2): a release-class trip
// whose cut flags (in->trip_cut) hold a fast cut - the overshoot cutback or a 1/8-per-ms cut - counts only if the applied
// angle was +2 deg OR MORE (not -2 deg): there the speeds the class used may be stale (a regrip), so the class is not
// trusted; but at top speed only a positive angle adds to a release peak, and a latch that takes a negative angle to 0
// raises the next one. trips_release still counts the class itself.
#define FOC_ACT_TRIP_ANGLE_MIN      364     // 2 deg (65536 = 360 deg), as FOC_ACT_TURN_Q8_8
#define FOC_ACT_TRIP_CUT_FAST       0x0Fu   // the cut flags of the record: phase RMS, motor RMS, slow battery, overshoot (systick.c checks)

#if FOC_ACT_RIDE
// ---- settings of the ride variant: start values = the mode of design B.2 (the values the stand evidence of
// build 131 belongs to). The bounds and the speed hold can be set DOWN over the link, never up; opts are fixed.
#define FOC_ACT_CAP_START           1638u   // 9 deg
#define FOC_ACT_CAP_MAX             1638u
#define FOC_ACT_PCT_START           100u
#define FOC_ACT_TAPER_START         420u    // erps: no bound that closes with speed in the range used
#define FOC_ACT_BATT_START          255u    // no battery hold (the trim variant has none either)
#define FOC_ACT_DUTY_START          255u    // no duty hold
#define FOC_ACT_FRAME_START         16u     // one PWM step
#define FOC_ACT_GEN_START           30u     // counts
#if FOC_ACT_RIDE_EDGE
// REG-EDGE (M18e): no hold; instead THE VOLTAGE CEILING'S RULE of design A.5 - no negative-going step above 4.7 erps
// per volt of filtered pack voltage (215 erps at 45.8 V, 197 at 42 V). Positive-going steps and the give-back as
// everywhere. Both values are fixed: written back in every pass.
#define FOC_ACT_HOLD_START          0u      // no hold speed
#define FOC_ACT_EDGE_RIDE           47u     // neg_edge_x10
#else
// REG-HOLD: no step either way above 200 erps (as builds 145 ... 165) AND the same speed edge: below about 42.5 V of
// pack the edge lies under 200 erps, and without it negative-going steps would still be taken between the edge and
// the hold speed on a low pack (stage-3 design analysis, section C). At 46 - 47 V the edge (216 - 221 erps) lies above
// the hold speed and changes nothing.
#define FOC_ACT_HOLD_START          200u    // erps: no step either way above
#define FOC_ACT_HOLD_MAX            200u    // 0 (none) or a larger number is this
#define FOC_ACT_EDGE_RIDE           47u     // neg_edge_x10, fixed
#endif
#define FOC_ACT_GAIN_MAX            0u      // gain x 1 only, and ...
#define FOC_ACT_SLEW_RIDE           15u     // ... the slew is 15: the values the stand evidence belongs to (M18b)
#else
// ---- settings: start values (= the envelope of build 107) and limits
#define FOC_ACT_CAP_START           364u    // 2 deg
#define FOC_ACT_CAP_MAX             2184u   // 12 deg (the compiled bounds apply on top)
#define FOC_ACT_PCT_START           100u
#define FOC_ACT_TAPER_START         150u    // erps
#define FOC_ACT_BATT_START          31u     // hold at this battery reading and above; 255 = no limit
#define FOC_ACT_DUTY_START          200u    // hold above this duty step; 255 = no limit
#define FOC_ACT_FRAME_START         0u
#define FOC_ACT_GEN_START           0u
#define FOC_ACT_HOLD_START          0u      // none
#define FOC_ACT_GAIN_MAX            1u      // gain x 2 can be set
#endif
#define FOC_ACT_SLEW_START          15u     // per pass; = the trim's LEAD_STEP_MAX_Q8_8 (checked in systick.c)
#define FOC_ACT_OPT_PIN             0x01u   // no negative-going step at pinned duty
#define FOC_ACT_OPT_GIVE            0x02u   // give-back
#define FOC_ACT_OPT_AB_RUNAWAY      0x04u   // the runaway abort
#define FOC_ACT_OPT_AB_IDQ          0x08u   // the "|Id| above |Iq|" abort
#define FOC_ACT_OPT_AB_IDQ_FULL     0x10u   // the "|Id| above |Iq|" test counts only at the corridor's own bound (M18)
#define FOC_ACT_OPT_ALL             0x1Fu
#define FOC_ACT_OPT_START           0x0Fu   // (as build 131)
#define FOC_ACT_OPT_RIDE            0x07u   // ride variant, fixed: pin rule, give-back, runaway test (a session latch there)

#define FOC_ACT_START_NONE          0u      // not decided yet (the first second), or the stand image
#define FOC_ACT_START_ARMED         1u      // armed by default: the brake was not held at the start
#define FOC_ACT_START_BRAKE         2u      // off for this power-on: the brake was held at the start
#define FOC_ACT_START_HUB           3u      // (after any of 1 / 2 / 4) the mode byte was written over the link (a start 4 is then
                                            // seen only in the ride record's reset_reason)
#define FOC_ACT_START_RESTART       4u      // off for this power-on: the controller started from a reset other than a power-on
                                            // (watchdog, lockup, software, ...: SCU RSTSTAT not exactly FOC_ACT_START_POR;
                                            // M19f). The rider's off/on is a power-on and arms as before
#define FOC_ACT_START_POR           0x0001u // SCU_RESET->RSTSTAT of a power-on reset (diag_ride.h reset_reason; 169 ride: 0x0001)
#define FOC_ACT_START_RSTSTAT_MASK  0x03FFu // the status bits (SCU_RESET_RSTSTAT_RSTSTAT_Msk; bit 10 LCKEN is a setting, not a cause)
#define FOC_ACT_START_PASSES        200u    // the decision is taken this many passes (1.0 s) after the controller starts ...
#define FOC_ACT_START_FROM          100u    // ... on the brake input of the passes from here on (0.5 s ... 1.0 s) ...
#define FOC_ACT_START_BRAKE_MIN     90u     // ... "held" = on in at least this many of those 100 passes

#define FOC_ACT_MODE_OFF            0u
#define FOC_ACT_MODE_DRY            1u
#define FOC_ACT_MODE_ACT            2u

#define FOC_ACT_STATE_IDLE          0u
#define FOC_ACT_STATE_DRY           1u      // computing, nothing applied
#define FOC_ACT_STATE_ACT           2u      // the angle is applied
#define FOC_ACT_STATE_OUT           3u      // not running, the applied angle is on its way back to 0

// why it does not run (the first that applies). 1 ... 6 are the lead trim's numbers (LEAD_TRIM_WHY_*).
// The record counts a run's end under the number shown in that pass; 0 there = the mode was switched off.
#define FOC_ACT_WHY_OK              0u
#define FOC_ACT_WHY_DRIVE_OFF       1u
#define FOC_ACT_WHY_FAULT           2u
#define FOC_ACT_WHY_BRAKE           3u
#define FOC_ACT_WHY_NO_TARGET       4u
#define FOC_ACT_WHY_VOLTAGE_LOW     5u
#define FOC_ACT_WHY_SPEED_LOW       6u
#define FOC_ACT_WHY_SPEED_HIGH      7u      // above FOC_ACT_ERPS_OUT_HI
#define FOC_ACT_WHY_TRIP            8u      // a phase-current trip was counted (shown for one pass)
#define FOC_ACT_WHY_TRIP_BLOCK      9u      // the phase-current trip is not ready (blocked or latched)
#define FOC_ACT_WHY_HEARTBEAT       10u     // mode 2 without a heartbeat
#define FOC_ACT_WHY_HOLDOFF         11u
#define FOC_ACT_WHY_ABORTED         12u     // latched: write mode 0 to re-arm (ride variant: hall error, until the drive has been off)
#define FOC_ACT_WHY_LATCHED         13u     // ride variant: a session latch (`latch` says which), until power-off
#define FOC_ACT_WHY_COUNT           14u     // the number of exit causes: keep it right after the list (the page's and the record's
                                            // tables are checked against it, systick.c)

// why the integrator stands still this pass (while running)
#define FOC_ACT_HOLD_NONE           0u
#define FOC_ACT_HOLD_CURRENT_LOW    1u
#define FOC_ACT_HOLD_GENERATING     2u
#define FOC_ACT_HOLD_RAIL           3u
#define FOC_ACT_HOLD_BATTERY        4u
#define FOC_ACT_HOLD_DUTY           5u
#define FOC_ACT_HOLD_NEG_BLOCKED    6u      // a negative-going step was not taken (pinned duty or field-weakening offset)
#define FOC_ACT_HOLD_GIVING         7u      // the angle is being given back
#define FOC_ACT_HOLD_NEG_SPEED      8u      // a negative-going step was not taken: above the speed edge (neg_edge_x10)
#define FOC_ACT_HOLD_SPEED          9u      // above hold_erps: no step either way
#define FOC_ACT_HOLD_COUNT          10u     // the number of hold causes: keep it right after the list (as FOC_ACT_WHY_COUNT)

#define FOC_ACT_ABORT_RUNAWAY       1u
#define FOC_ACT_ABORT_ID_GT_IQ      2u
#define FOC_ACT_ABORT_HALL          3u
#define FOC_ACT_ABORT_HEARTBEAT     5u      // (4 was "a phase sample above 650 counts" in build 107: dropped)
#define FOC_ACT_ABORT_HUNTING       6u      // ride variant, in `latch` only
#define FOC_ACT_ABORT_TRIP2         7u      // ride variant, in `latch` only

#define FOC_ACT_F_PINNED            0x01u   // flags: the duty is pinned (with its hysteresis)
#define FOC_ACT_F_AT_BOUND          0x02u   //        the integrator is at a bound in force
#define FOC_ACT_F_GIVING            0x04u   //        acting and giving back: field weakening must not grow (systick.c reads this)
#define FOC_ACT_F_INIT              0x80u   //        the start values have been written

// RAM, address from the map. seq is odd while the firmware writes the struct.
typedef struct {
    uint32_t seq;               // 0
    // ---- settings, written over the debug link (start values: above)
    uint8_t  mode;              // 4: THE SWITCH
    uint8_t  heartbeat;         // 5: passes of acting left; the hub rewrites it
    uint16_t cap_q8_8;          // 6: the angle never goes beyond +- this (limit FOC_ACT_CAP_MAX)
    uint8_t  authority_pct;     // 8: part of the corridor used, 0 ... 100
    uint8_t  opts;              // 9: FOC_ACT_OPT_*
    uint16_t taper_erps;        // 10: the bounds are full up to this (filtered) speed and 0 from 30 erps above it; limit 420
    uint8_t  batt_limit;        // 12: hold at this battery reading and above (255: none)
    uint8_t  duty_limit;        // 13: hold above this duty step (255: none)
    uint8_t  frame_x16;         // 14: extra speed term of the frame above 95 erps, 1/16 PWM steps (0: the trim's frame; 16: one step)
    uint8_t  gen_counts;        // 15: "generating" = turned Iq at or below minus this many counts (limit 100)
    uint8_t  gain_x2;           // 16: 0 = the gain of build 107, 1 = twice
    uint8_t  slew;              // 17: largest change of the angle per pass, 15 ... 30
    uint8_t  start;             // 18: reg image (M18d): how this power-on began - FOC_ACT_START_*; stand image: 0. (This byte and
    uint8_t  mode_seen;         // 19: the next were reserved up to build 157.) The mode byte as the firmware left it in the pass before
    // ---- what it does
    int16_t  delta_q8_8;        // 20: APPLIED: what update_lead_angle adds to the lead
    int16_t  delta_wanted;      // 22: the integrator's angle (dry: this, with nothing applied)
    int32_t  integ;             // 24: the integrator, delta << FOC_ACT_I_SHIFT
    int16_t  bound_lo;          // 28: the bounds in force this pass
    int16_t  bound_hi;          // 30
    uint8_t  state;             // 32: FOC_ACT_STATE_*
    uint8_t  why;               // 33: FOC_ACT_WHY_*
    uint8_t  abort;             // 34: FOC_ACT_ABORT_*, latched
    uint8_t  hold_trim;         // 35: 1 = the lead trim is treated as mode 1
    uint8_t  hold;              // 36: FOC_ACT_HOLD_*
    uint8_t  flags;             // 37: FOC_ACT_F_*
    uint8_t  trips_seen;        // 38: the phase-current trip count of the last pass
    uint8_t  inside;            // 39: the lower speed edge with its hysteresis
    uint16_t hall_errors;       // 40: the hall error counter when it started to run
    uint16_t entries;           // 42: times it started to run (dry or act) since power-on
    uint16_t exits;             // 44
    uint16_t aborts;            // 46
    uint8_t  bound_passes;      // 48: passes in a row that count toward the runaway abort
    uint8_t  idq_passes;        // 49: fresh means in a row with |Id| above |Iq| above 3 A (not pinned, no field weakening)
    uint8_t  good_passes;       // 50: the hold-off: passes in a row with the switch on and nothing saying no
    uint8_t  mech_max;          // 51: the largest number of GIVE-BACK TURNS inside 5 s (stops at 3 = the hunting latch of the ride variant).
                                //     (Builds 157 / 161: of reversals "of the latching kind", stopping at 4. Reserved up to build 153.)
    // ---- M18: two more settings (start value 0 = off) and what they work on
    uint16_t hold_erps;         // 52: SETTING: hold (no step either way) while the filtered speed is above this; 0 = none
    uint8_t  neg_edge_x10;      // 54: SETTING: no negative-going step above this many 0.1 erps per volt of pack; 0 = none
    uint8_t  latch;             // 55: ride variant: the session latch's cause (FOC_ACT_ABORT_*), 0 = none; stand variant: always 0
    uint16_t erps_f;            // 56: the filtered speed of this pass (taper, speed edge and speed hold read it)
    uint16_t neg_edge_erps;     // 58: the speed edge in force this pass, erps (0 with neg_edge_x10 = 0)
    // ---- hunting
    int16_t  turn_ext;          // 60: the applied angle's extreme since its last reversal
    uint16_t turn_gap[3];       // 62: passes since the last reversal (stops at 65535), and the two intervals before it
    uint16_t reversals;         // 68: reversals of 2 deg or more while acting, since power-on (stops at 65535)
    int8_t   turn_dir;          // 70: +1 / -1: the way the angle last went by 2 deg; 0: not yet in this run
    uint8_t  hunt_max;          // 71: the largest number of reversals inside 5 s (stops at 4)
    uint8_t  trips_acting;      // 72: phase-current trips counted with the angle applied or on its way back (stops at 255)
    uint8_t  give_passes;       // 73: passes of give-back on the way up since the last bottom (stops at 255). (157 / 161: turn_mech)
    int16_t  turn_lo;           // 74: while turn_dir is 0: the smallest applied angle of this run (turn_ext: the largest)
    // ---- hunting, the latching kind (M18c)
    uint16_t mech_gap[2];       // 76: passes since the last give-back turn (stops at 65535), and the interval before it
    int16_t  give_top;          // 80: the applied angle at the last pass of give-back. (157 / 161: mech_gap[2])
    uint16_t mech_reversals;    // 82: GIVE-BACK TURNS since power-on (stops at 65535). (157 / 161: reversals of the latching kind)
#if FOC_ACT_RIDE
    // ---- reg images only (M19b): the trips (the stand image has no RAM for these four bytes; its stand record has its own)
    uint8_t  trips_counted;     // 84: trips counted toward the session latch by T1 (above; stops at 255)
    uint8_t  trips_release;     // 85: trips of the release class, whatever the regulator did (stops at 255)
    uint8_t  trip_cut_last;     // 86: what took the duty down in the 128 ... 256 ms before the last trip (FOC_REC_CUT_*: the flags of the stand record, systick.c)
    uint8_t  trip_cut_or;       // 87: the same, ORed over every trip of this power-on
#endif
} foc_act_t;                    // 84 bytes; reg images 88 (the stand image has no RAM for more: mech_max and give_passes are at +51 and +73)
typedef char foc_act_size_check[(sizeof(foc_act_t) == (FOC_ACT_RIDE ? 88 : 84)) ? 1 : -1];

// what one 200 Hz pass sees
typedef struct {
    int16_t  id, iq;            // corrected-frame 64-cycle means, raw count x 8 (lead_trim_obs)
    uint16_t erps;              // the application's speed (the last hall interval, not filtered): speed exits, frame term
    uint16_t hall_errors;
    int16_t  corr_lo, corr_hi;  // the corridor's limits at this speed, 65536 = 360 deg (bytes limited to the compiled bounds)
    uint8_t  fresh;             // a new mean arrived this pass
    uint8_t  trim_why;          // lead_trim_obs.why: 1 ... 6 are exits here too, anything else is ignored
    uint8_t  battery;
    uint8_t  duty;
    uint8_t  fw;                // field-weakening offset not 0
    uint8_t  fw_wants;          // field weakening's "more" condition: duty at its target band and the battery reading a margin under its target
    uint8_t  trip_ready;        // phase_trip.state == PHASE_TRIP_READY
    uint8_t  trip_count;        // phase_trip.count
    uint8_t  rail;              // a phase channel was at a rail since the last pass
    uint8_t  duty_pin;          // lead_trim_cfg.duty_pin
    uint16_t erps_f;            // the filtered speed (the PLL velocity the corridor is read with), erps
    uint16_t volt_mv;           // the filtered pack voltage, mV
    uint8_t  start;             // reg image: 0 until the start is decided, then FOC_ACT_START_ARMED, _BRAKE or _RESTART (foc_act_start_rule)
    uint8_t  trip_release;      // (M19b) the last trip is of the release class (phase_trip.last[0] bit 26); read in the pass that sees the trip
    uint8_t  trip_cut;          // (M19b) FOC_REC_CUT_* of the 128 ... 256 ms before the last trip (reg images; 0 in the stand image)
} foc_act_in_t;

void foc_act_step(foc_act_t *a, const foc_act_in_t *in);
// the hunting detector's pass, called by foc_act_step (its own function so that logged runs can be replayed through it)
uint32_t foc_act_hunt(foc_act_t *a, int32_t delta, uint32_t tracking, uint32_t giving);
// reg images (M18d, M19f): how this power-on begins - the caller's rule, one call per 200 Hz pass from the first on, with
// its own two counters (RAM 0 at the start), the brake input of this pass and the reset reason found at start-up.
// Returns FOC_ACT_START_NONE in the first second, then FOC_ACT_START_RESTART (a reset other than a power-on),
// FOC_ACT_START_BRAKE (the brake held in at least FOC_ACT_START_BRAKE_MIN of the passes 0.5 ... 1.0 s) or
// FOC_ACT_START_ARMED. In foc_act.c so that the host test runs the image's own rule.
uint32_t foc_act_start_rule(uint8_t *passes, uint8_t *brake_passes, uint32_t brake, uint32_t reset_reason);

// One row per 200 Hz pass for the hub's fast poll (M18): RAM, address from the map, one contiguous block,
// stand and reg variants, observe only, written by update_lead_angle (systick.c) right after the pass.
// seq is odd while it is written; seq / 2 counts the passes (wraps), so a reader sees a new row and a missed one.
typedef struct {
    uint16_t seq;               // 0
    uint16_t erps;              // 2: speed as the application reads it (last hall interval)
    uint16_t erps_f;            // 4: filtered speed
    int16_t  id, iq;            // 6, 8: corrected-frame 64-cycle means, raw count x 8
    int16_t  delta;             // 10: the regulator's applied angle, 65536 = 360 deg
    int16_t  wanted;            // 12: its wanted angle
    int16_t  trim_corr;         // 14: the lead trim's correction, one pass old
    int16_t  fw;                // 16: field-weakening offset, one pass old
    uint8_t  duty;              // 18: duty step
    uint8_t  reading;           // 19: battery reading (ui8_adc_battery_current_filtered)
    uint8_t  target;            // 20: its target (ui8_controller_adc_battery_current_target)
    uint8_t  hold;              // 21: FOC_ACT_HOLD_*
    uint8_t  flags;             // 22: FOC_ACT_F_*
    uint8_t  cut_now;           // 23: why the duty came down since the pass before (the FOC_REC_CUT_* bits)
    uint8_t  cut_recent;        // 24: the same over the last 128 ... 256 ms
    uint8_t  state;             // 25: FOC_ACT_STATE_*
    uint8_t  why;               // 26: FOC_ACT_WHY_*
    uint8_t  latch;             // 27: ride variant: session latch
    uint16_t mech_reversals;    // 28: give-back turns (builds 157 / 161: reversals of the latching kind) ...
    uint8_t  mech_max;          // 30: ... and the most of them inside 5 s (3 = the hunting latch; 157 / 161: 4)
    uint8_t  hunt_max;          // 31: the most reversals of any kind inside 5 s
} foc_poll_t;                   // 32 bytes
typedef char foc_poll_size_check[(sizeof(foc_poll_t) == 32) ? 1 : -1];

#endif /* FOC_ACT_H_ */
