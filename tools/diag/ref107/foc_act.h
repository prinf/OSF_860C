/*
 * First acting regulator step (hub task M14 item 5, 2026-12-04; ebike-docs
 * research/foc/next-build-analysis-2026-12-04, section 3). STAND VARIANT ONLY: compiled
 * only with DIAG_FOC_ACT (diag.h: the stand build); the ride and trim images do not contain it.
 * THIS ACTS ON THE DRIVE - through one number: delta_q8_8, a small angle that the 200 Hz pass
 * (update_lead_angle, systick.c) adds into the sum that builds the total lead, before that
 * sum's 0 ... 45 deg limit. Nothing of it is in a PWM interrupt.
 *
 * What it is: an integrator on the filtered rotor-frame Id (the 64-cycle mean of the corrected
 * frame, lead_trim_obs.id_corr) that moves the lead - the d axis by angle, the same actuator
 * as the lead trim. Positive Id -> more lead (the trim's sign). Its worth is the plumbing:
 * switch, gates, hand-over, abort; not performance.
 *
 *   mode (THE SWITCH, 0 from every power-on):  0 off   1 dry: computed and shown, NOT applied   2 act
 *   authority:  +-2 deg in force (can be set lower over the link, never higher), +-3 deg is the
 *               compiled bound of what is ever added; the applied angle moves by at most the
 *               trim's largest step per pass (0.08 deg per 5 ms) - on entry, while acting, on exit
 *   dead-man:   mode 2 acts only while `heartbeat` is not 0. The firmware counts it down by one
 *               per pass (200 per second); the hub rewrites it over the debug link (200 = one
 *               second). No link, no acting. Lost while acting = a latched abort.
 *   enable (all of them, FOC_ACT_WHY_* says which one fails first): the lead trim's own
 *               "may act" (drive on, no fault, no brake, a target, voltage, speed, hall latch,
 *               current not low, not generating, its hold-off); 60 ... 150 erps (left below 50 /
 *               above 160); battery reading below 31 steps; duty step 200 or below; no phase
 *               sample above 650 counts in the last second; the phase-current trip ready; no
 *               field-weakening offset; in mode 2 the heartbeat; then FOC_ACT_HOLDOFF_PASSES
 *               passes with the switch on and all of it good.
 *   exit:       an enable condition fails -> the applied angle goes to 0 at the slew, the
 *               integrator with it; back after the hold-off.
 *   ABORT, latched until the hub writes mode 0 (while acting only): integrator at its limit
 *               for 0.5 s; |Id| above |Iq| above 3 A for 0.5 s; the hall error counter moved;
 *               a phase sample above 650 counts; heartbeat lost.
 *   the trim:   while the angle is applied (and until it is back at 0) the lead trim's
 *               correction is held where it is (hold_trim, read by update_lead_angle); the
 *               trim's own hold-off starts when it is released.
 *
 * No hardware access and no globals: tools/diag/act_test.c compiles this file and foc_act.c
 * as they are.
 */
#ifndef FOC_ACT_H_
#define FOC_ACT_H_

#include <stdint.h>

#define FOC_ACT_AUTH_Q8_8           364     // 2 deg (65536 = 360 deg): the authority, unless set lower
#define FOC_ACT_HARD_Q8_8           546     // 3 deg: compiled bound of delta_q8_8
#define FOC_ACT_SLEW_Q8_8           15      // per pass; = the trim's LEAD_STEP_MAX_Q8_8 (checked in systick.c)
#define FOC_ACT_I_SHIFT             5       // integrator: delta = sum of Id (15b) >> 5: 1 count of Id moves 0.0014 deg per pass
#define FOC_ACT_ERPS_IN_LO          60u
#define FOC_ACT_ERPS_IN_HI          150u
#define FOC_ACT_ERPS_OUT_LO         50u
#define FOC_ACT_ERPS_OUT_HI         160u
#define FOC_ACT_BATT_LIMIT          31u     // battery reading must be below (5 A nominal)
#define FOC_ACT_DUTY_MAX            200u
#define FOC_ACT_HOT_MS              1000u   // "in the last second" (the caller's test)
#define FOC_ACT_ABORT_PASSES        100u    // 0.5 s
#define FOC_ACT_HOLDOFF_PASSES      100u    // 0.5 s
#define FOC_ACT_IDQ_MIN_15B         600     // 3 A at 25 counts per amp, x 8

#define FOC_ACT_MODE_OFF            0u
#define FOC_ACT_MODE_DRY            1u
#define FOC_ACT_MODE_ACT            2u

#define FOC_ACT_STATE_IDLE          0u
#define FOC_ACT_STATE_DRY           1u      // computing, nothing applied
#define FOC_ACT_STATE_ACT           2u      // the angle is applied
#define FOC_ACT_STATE_OUT           3u      // not running, the applied angle is on its way back to 0

#define FOC_ACT_WHY_OK              0u
#define FOC_ACT_WHY_TRIM            1u      // the lead trim's "may act" says no (its code: lead_trim_obs.why)
#define FOC_ACT_WHY_SPEED           2u
#define FOC_ACT_WHY_BATTERY         3u
#define FOC_ACT_WHY_DUTY            4u
#define FOC_ACT_WHY_PHASE           5u      // a phase sample above 650 counts in the last second
#define FOC_ACT_WHY_TRIP            6u      // the phase-current trip is not ready (blocked or latched)
#define FOC_ACT_WHY_FW              7u      // field-weakening offset not 0
#define FOC_ACT_WHY_HEARTBEAT       8u      // mode 2 without a heartbeat
#define FOC_ACT_WHY_HOLDOFF         9u
#define FOC_ACT_WHY_ABORTED         10u     // latched: write mode 0 to re-arm

#define FOC_ACT_ABORT_CLAMP         1u
#define FOC_ACT_ABORT_ID_GT_IQ      2u
#define FOC_ACT_ABORT_HALL          3u
#define FOC_ACT_ABORT_PHASE         4u
#define FOC_ACT_ABORT_HEARTBEAT     5u

// RAM, address from the map; mode, heartbeat and auth_lower are written over the debug link.
// seq is odd while the firmware writes the struct.
typedef struct {
    uint32_t seq;               // 0
    uint8_t  mode;              // 4: THE SWITCH
    uint8_t  heartbeat;         // 5: passes of acting left; the hub rewrites it
    uint16_t auth_lower;        // 6: taken off FOC_ACT_AUTH_Q8_8 (the authority can only be set down)
    int16_t  delta_q8_8;        // 8: APPLIED: what update_lead_angle adds to the lead
    int16_t  delta_wanted;      // 10: the integrator's angle (dry: this, with nothing applied)
    int32_t  integ;             // 12: the integrator, delta << FOC_ACT_I_SHIFT
    uint8_t  state;             // 16: FOC_ACT_STATE_*
    uint8_t  why;               // 17: FOC_ACT_WHY_*: the first condition that says no
    uint8_t  abort;             // 18: FOC_ACT_ABORT_*, latched
    uint8_t  hold_trim;         // 19: 1 = the lead trim's correction is held
    uint16_t authority;         // 20: in force, q8_8
    uint16_t hall_errors;       // 22: the hall error counter when it started to run
    uint16_t entries;           // 24: times it started to run (dry or act)
    uint16_t exits;             // 26: times it stopped
    uint16_t aborts;            // 28
    uint8_t  clamp_passes;      // 30: passes with the integrator at its limit
    uint8_t  idq_passes;        // 31: fresh means with |Id| above |Iq| above 3 A
    uint8_t  good_passes;       // 32: the hold-off: passes in a row with the switch on and every condition met
    uint8_t  inside;            // 33: the speed window with its hysteresis
    uint16_t reserved;          // 34
} foc_act_t;                    // 36 bytes

// what one 200 Hz pass sees
typedef struct {
    int16_t  id, iq;            // corrected-frame 64-cycle means, raw count x 8 (lead_trim_obs)
    uint16_t erps;
    uint16_t hall_errors;
    uint8_t  fresh;             // a new mean arrived this pass
    uint8_t  trim_why;          // lead_trim_obs.why (0 = may act)
    uint8_t  battery;
    uint8_t  duty;
    uint8_t  fw;                // field-weakening offset not 0
    uint8_t  trip_ready;        // phase_trip.state == PHASE_TRIP_READY
    uint8_t  hot;               // a phase sample above 650 counts within FOC_ACT_HOT_MS
    uint8_t  reserved;
} foc_act_in_t;

void foc_act_step(foc_act_t *a, const foc_act_in_t *in);

#endif /* FOC_ACT_H_ */
