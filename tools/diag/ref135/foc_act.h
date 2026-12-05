/*
 * Id regulator through the lead angle, stage 1 (hub task M17 item 2, 2026-12-04; design: ebike-docs
 * research/foc/stage1-design-analysis-2026-12-04, sections 2.3 and 4). It replaces the first acting
 * step of M14 (build 107). STAND VARIANT ONLY: compiled only with DIAG_FOC_ACT (diag.h); the ride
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
 *   mode (THE SWITCH, 0 from every power-on):  0 off   1 dry: computed and shown, NOT applied   2 act
 *   dead-man:   mode 2 acts only while `heartbeat` is not 0. The firmware counts it down by one per
 *               pass (200 per second); the hub rewrites it over the debug link. Lost while acting =
 *               a latched abort.
 *   BOUNDS of the angle, per pass (bound_lo / bound_hi show them):
 *               the corridor of lead_trim.h at this speed (the trim's bytes lead_trim_cfg.upper /
 *               .lower)  x  authority_pct / 100,  not beyond +-cap_q8_8,  not beyond the COMPILED
 *               -12 deg / +10 deg,  x  the speed taper: full up to taper_erps, to 0 over the next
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
 *               not pinned, no field-weakening offset and |Id| above max(100 counts, |Iq| / 2);
 *               |Id| above |Iq| above 3 A for 0.5 s with the duty not pinned and no
 *               field-weakening offset. The last two can be switched off in `opts`: the second one
 *               fires by design while the authority is set too small for the correction needed; with
 *               FOC_ACT_OPT_AB_IDQ_FULL (M18) it counts only where the bound on the side Id asks for is
 *               the corridor's own, as the runaway test does.
 *   the trim:   while the angle is applied or on its way back to 0 (hold_trim) the lead trim is
 *               treated as mode 1: its correction goes to 0 at its slew and stays (systick.c). The
 *               regulator's angle is then an absolute correction of the base table. Not in dry mode.
 *
 * SETTINGS are RAM bytes of foc_act_t written over the debug link; the firmware reads each one once
 * per pass, limits it and writes the limited value back. THE START VALUES GIVE THE ENVELOPE OF BUILD 107:
 * +-2 deg, 60 ... 150 erps (tapered to 0 at 180), battery reading below 31 steps, duty step 200 or below;
 * the rules of M18 (speed edge, speed hold, FOC_ACT_OPT_AB_IDQ_FULL) are off at the start values.
 *
 * No hardware access and no globals: tools/diag/act_test.c compiles this file and foc_act.c as they are.
 */
#ifndef FOC_ACT_H_
#define FOC_ACT_H_

#include <stdint.h>

// ---- compiled
#define FOC_ACT_HARD_LO_Q8_8        (-2184) // -12 deg (65536 = 360 deg): bound of delta_q8_8, whatever is set
#define FOC_ACT_HARD_HI_Q8_8        1820    // +10 deg
#define FOC_ACT_HARD_LO_DEG         (-12)   // the same for the corridor bytes
#define FOC_ACT_HARD_HI_DEG         10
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

// ---- settings: start values (= the envelope of build 107) and limits
#define FOC_ACT_CAP_START           364u    // 2 deg
#define FOC_ACT_CAP_MAX             2184u   // 12 deg (the compiled bounds apply on top)
#define FOC_ACT_PCT_START           100u
#define FOC_ACT_TAPER_START         150u    // erps
#define FOC_ACT_BATT_START          31u     // hold at this battery reading and above; 255 = no limit
#define FOC_ACT_DUTY_START          200u    // hold above this duty step; 255 = no limit
#define FOC_ACT_SLEW_START          15u     // per pass; = the trim's LEAD_STEP_MAX_Q8_8 (checked in systick.c)
#define FOC_ACT_OPT_PIN             0x01u   // no negative-going step at pinned duty
#define FOC_ACT_OPT_GIVE            0x02u   // give-back
#define FOC_ACT_OPT_AB_RUNAWAY      0x04u   // the runaway abort
#define FOC_ACT_OPT_AB_IDQ          0x08u   // the "|Id| above |Iq|" abort
#define FOC_ACT_OPT_AB_IDQ_FULL     0x10u   // the "|Id| above |Iq|" test counts only at the corridor's own bound (M18)
#define FOC_ACT_OPT_ALL             0x1Fu
#define FOC_ACT_OPT_START           0x0Fu   // (as build 131)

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
#define FOC_ACT_WHY_ABORTED         12u     // latched: write mode 0 to re-arm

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

#define FOC_ACT_ABORT_RUNAWAY       1u
#define FOC_ACT_ABORT_ID_GT_IQ      2u
#define FOC_ACT_ABORT_HALL          3u
#define FOC_ACT_ABORT_HEARTBEAT     5u      // (4 was "a phase sample above 650 counts" in build 107: dropped)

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
    int8_t   ff_slope;          // 18: speed feed-forward (item 5 of the task): 0 = off
    int8_t   ff_offset;         // 19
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
    uint8_t  reserved;          // 51
    // ---- M18: two more settings (start value 0 = off) and what they work on
    uint16_t hold_erps;         // 52: SETTING: hold (no step either way) while the filtered speed is above this; 0 = none
    uint8_t  neg_edge_x10;      // 54: SETTING: no negative-going step above this many 0.1 erps per volt of pack; 0 = none
    uint8_t  reserved2;         // 55
    uint16_t erps_f;            // 56: the filtered speed of this pass (taper, speed edge and speed hold read it)
    uint16_t neg_edge_erps;     // 58: the speed edge in force this pass, erps (0 with neg_edge_x10 = 0)
} foc_act_t;                    // 60 bytes
typedef char foc_act_size_check[(sizeof(foc_act_t) == 60) ? 1 : -1];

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
} foc_act_in_t;

void foc_act_step(foc_act_t *a, const foc_act_in_t *in);

#endif /* FOC_ACT_H_ */
