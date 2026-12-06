/*
 * REGIME R, THE RELEASE (hub task M22, 2026-12-05): variant reg-rel (build 209) only - reg-hold plus R.
 * Specification: ebike-docs research/foc/owner-spec-v2-2026-12-05/RELEASE.md (section 1) and its integer reference
 * foc_rel.c there, with the changes of motor-plan-review.md (accepted) and the hub's definition of "off".
 *
 * Above FOC_REL_ERPS_MIN a falling battery target is met by taking the lead ANGLE down while the duty is held at a
 * floor: a duty taken down at a high lead drives the generator current toward psi / Ld (the release-class phase trip).
 *   duty controller (systick.c update_duty_cycle, every ms), normal ramp-down branch only, and only when its reason is
 *     the BATTERY TARGET ALONE (the duty target not below the present duty step; M1 of the critique: cruise, testing
 *     mode and calibration steer by the duty target and ramp as before) or both targets are 0 - no brake, no
 *     phase-current estimate, no low voltage - and the overshoot cutback did not cut in this ms: the RAMP-DOWN STEP is
 *     capped so that the duty does not go under
 *     foc_rel_floor(). The cap NEVER RAISES the duty (a duty already under the floor is left where it is). It notes
 *     FOC_REL_F_FALL, and FOC_REL_F_FLOOR when the duty is at the floor. While r < 0 the duty does not ramp UP.
 *   200 Hz pass (foc_rel_step, after the field-weakening block of update_lead_angle):
 *     ZONE  min(hall, filtered speed) >= FOC_REL_ERPS_MIN; an event under way (r < 0) with the target 0 stays in the
 *           zone down to FOC_REL_ERPS_HOLD (M5: a release to zero at the zone's lower edge)
 *     DOWN  zone, both notes since the last pass, not given up, reading > target, Iq > 0 (the regulator's frame):
 *           r -= min(FOC_REL_STEP, FOC_REL_GAIN x steps over)
 *     BACK  r < 0 and (reading + FOC_REL_BACK_MARGIN <= target, or out of the zone):
 *           r += min(FOC_REL_STEP, FOC_REL_GAIN x steps under; out of the zone FOC_REL_STEP)
 *     GIVE UP (the floor is dropped, the duty ramps as without R) at r = FOC_REL_MIN, or when the hold counter
 *           (FOC_REL_HOLD_PASSES, below) reaches its end; back when r is 0 and the target above the reading.
 *     OFF   (input `mode`, foc_rel_gate() below; hub rulings 2026-12-05 / -06, M6 of the critique: r is NEVER STEPPED
 *           DOWN WHILE THE PWM IS ON and R is not running):
 *           drive disabled (PWM off): r = 0 at once (harmless; the next enable starts at 0);
 *           the brake, or the controller's battery target at 0, with the drive still enabled: r FROZEN (the safety
 *             branch ramps the duty 254 -> 0 in about 120 ms; walking back would add lead during that ramp);
 *           any other off condition with a target above 0 (a fault flag before the disable, the phase trip's hold /
 *             latch, an error state, a brake-held or restart power-on): r walks back at FOC_REL_STEP a pass.
 *           No floor and no fall in any of them.
 * While r < 0 field weakening does not grow and the regulator does not give back (systick.c: "more" is false).
 * r is added to the total lead only: it never enters foc_act (bounds, hunting detector, latches) or field weakening.
 * No hardware access and no globals here: tools/diag compiles it on the host.
 */
#ifndef FOC_REL_H_
#define FOC_REL_H_
#include <stdint.h>

// ---- the rule's constants (all of them; RELEASE.md section 1)
// Two of them may be set from outside for the HOST tests only; in a firmware build that is an error (hub ruling
// 2026-12-06: safety constants)
#if !defined(DIAG_HOST) && (defined(FOC_REL_STEP) || defined(FOC_REL_ERPS_MIN))
#error "FOC_REL_STEP / FOC_REL_ERPS_MIN are the release rule's constants: not to be set from outside a host test"
#endif
#ifndef FOC_REL_STEP
#define FOC_REL_STEP            91      // q8.8 a pass = 0.5 deg (100 deg/s)
#endif
#define FOC_REL_GAIN            16u     // q8.8 a pass per battery step over (down) or under (back) the target, up to FOC_REL_STEP
#define FOC_REL_MIN             (-4551) // -25 deg
#ifndef FOC_REL_ERPS_MIN
#define FOC_REL_ERPS_MIN        250u    // the zone: min(hall speed, filtered speed) at or above (PHASE_TRIP_RELEASE_ERPS)
#endif
#define FOC_REL_ERPS_HOLD       150u    // M5: an event under way with the target 0 stays in the zone down to this speed
#define FOC_REL_BACK_MARGIN     2u      // steps: r returns only when the reading is this far under its target
#define FOC_REL_EVENT           182     // 1 deg: r passing this on the way down counts as an event
#define FOC_REL_HOLD_PASSES     200u    // 1 s: the floor held WITHOUT PROGRESS for this many counted passes gives up
// The hold counter (hub rulings 2026-12-05 / -06, M3 + M4 of the critique):
//   + 1   a pass in the zone at the floor (FLOOR note), not given up, NO down step, and (reading > target or target 0);
//   =     a pass with a down step (no count, no reset: a dithering Iq cannot hold the floor forever);
//   - 1   a pass without the FLOOR note (not below 0);
//   0     at a give-up (either kind), at the end of the event, and in every OFF pass.
// It is closed here whatever the caller leaves in it: at entry it is taken at most FOC_REL_HOLD_PASSES - 1, so after
// every pass it is < FOC_REL_HOLD_PASSES. Bounds of one event: with progress, every down step is >= FOC_REL_GAIN (16),
// so r reaches FOC_REL_MIN in <= 285 passes (1.43 s) and gives up there; stuck, <= 200 counted passes; mixed, at most
// 285 steps + 199 counted passes (+ the passes without the note, each of which takes one count back).
#define FOC_REL_FRAME_ERPS      95u     // = FOC_ACT_FRAME_ERPS (checked in systick.c)
#define FOC_REL_FRAME_MUL       173u    // = FOC_ACT_FRAME_MUL (checked in systick.c); the frame itself is foc_act's in force
#define FOC_REL_FLOOR_K         41046u  // 254 x 0.85 / 5.26 erps per volt x 1000: floor duty = K x erps / mV, at most 254
#define FOC_REL_FLOOR_MV_MIN    30000u  // no floor under 30 V (and no division by a voltage not yet measured)
#define FOC_REL_VEL_PER_ERPS    67u     // = LEAD_TRIM_VEL_PER_ERPS (checked in systick.c): the PLL's filtered velocity a erps

// ---- flags (foc_rel_t.flags)
#define FOC_REL_F_ZONE          0x01u   // the floor is in force (the duty controller reads this)
#define FOC_REL_F_ACTIVE        0x02u   // r < 0: no ramp-up (the duty controller reads this)
#define FOC_REL_F_FALL          0x04u   // set by the duty controller: it ramped down for a target alone since the last pass
#define FOC_REL_F_FLOOR         0x08u   // set by the duty controller: ... and the duty stood at its floor
#define FOC_REL_F_GAVE_UP       0x10u   // the floor was given up for this event (r at its end, or the time limit)
#define FOC_REL_F_LEFT          0x20u   // "left the zone" already counted for this event
#define FOC_REL_F_SESSION_OFF   0x40u   // R is off for the whole power-on (a brake-held or restart start; kept)

typedef struct {
    int16_t  r_q8_8;        // 0: the release part of the lead, FOC_REL_MIN ... 0
    volatile uint8_t flags; // 2: FOC_REL_F_*
    uint8_t  hold_passes;   // 3: the hold counter (FOC_REL_HOLD_PASSES), < FOC_REL_HOLD_PASSES after every pass
    // ---- the record of this power-on (observe only; also saved at byte 128 of the trip page, copied at the seal: diag_store.c, M25)
    int16_t  r_min;         // 4: the deepest r
    uint16_t passes;        // 6: passes with r < 0 (stops at 65535)
    uint8_t  events;        // 8: times r went below -1 deg (stops at 255)
    uint8_t  gave_up_min;   // 9: events that ended at FOC_REL_MIN
    uint8_t  gave_up_time;  // 10: events that ended by the time limit
    uint8_t  left_zone;     // 11: events in which the speed left the zone with r < 0
} foc_rel_t;                // 12 bytes
typedef char foc_rel_size_check[(sizeof(foc_rel_t) == 12u) ? 1 : -1];
#define FOC_REL_RECORD_OFFSET   4u      // the record: bytes 4 ... 11
#define FOC_REL_RECORD_BYTES    8u

typedef struct {
    uint16_t erps, erps_f;  // hall speed (ui16_motor_speed_erps) and the filtered speed (act_in.erps_f)
    int16_t  id, iq;        // lead_trim_obs.id_corr, iq_corr (the trim's frame; turned inside by `frame`)
    uint8_t  target, reading;
    uint8_t  mode;          // FOC_REL_RUN / _ZERO / _FREEZE / _BACK (foc_rel_gate)
    uint8_t  frame;         // foc_act.frame_x16 in force (0: no turn)
} foc_rel_in_t;

// R ON (hub's definition, M22), kept here with the rule. start: foc_act.start (FOC_ACT_START_*); the rest as named in
// systick.c's glue. A BRAKE-held or RESTART start switches R off FOR THE WHOLE POWER-ON (the bit is kept, so a later
// start code HUB - the mode byte written over the link - does not switch it on). A regulator session latch is not an input.
#define FOC_REL_START_ARMED     1u      // = FOC_ACT_START_ARMED (checked in systick.c)
#define FOC_REL_START_BRAKE     2u      // = FOC_ACT_START_BRAKE
#define FOC_REL_START_HUB       3u      // = FOC_ACT_START_HUB
#define FOC_REL_START_RESTART   4u      // = FOC_ACT_START_RESTART
#define FOC_REL_RUN             0u      // R on
#define FOC_REL_ZERO            1u      // the drive is disabled (PWM off): r = 0 at once
#define FOC_REL_FREEZE          2u      // the brake with the drive still enabled: r does not move
#define FOC_REL_BACK            3u      // any other off condition: r walks back at FOC_REL_STEP a pass
// start is foc_act.start, which foc_act_step writes ONCE, at the decision (from NONE), and afterwards only to HUB: a
// value the start rule returns in a single pass never reaches it (glue_rel_test L3). target: the controller's battery
// current target (M6: with the PWM on, r is frozen while it is 0).
static inline uint32_t foc_rel_gate(foc_rel_t *s, uint32_t start, uint32_t enabled, uint32_t brake, uint32_t target,
                                    uint32_t trip_ready, uint32_t f_peak, uint32_t f_idc_fast, uint32_t system_state)
{
    if ((start == FOC_REL_START_BRAKE) || (start == FOC_REL_START_RESTART)) s->flags |= FOC_REL_F_SESSION_OFF;
    if (!enabled) return FOC_REL_ZERO;
    if (brake) return FOC_REL_FREEZE;
    if ((s->flags & FOC_REL_F_SESSION_OFF) || !((start == FOC_REL_START_ARMED) || (start == FOC_REL_START_HUB))
            || !trip_ready || f_peak || f_idc_fast || (system_state != 0u))
        return (target == 0u) ? FOC_REL_FREEZE : FOC_REL_BACK;
    return FOC_REL_RUN;
}

// the ramp-down step with the floor applied: never more than step, never below the floor, NEVER RAISING THE DUTY
static inline uint32_t foc_rel_cap_step(uint32_t duty, uint32_t step, uint32_t fl, uint32_t *at_floor)
{
    if (!fl) return step;
    if (duty <= fl) { *at_floor = 1u; return 0u; }
    if (duty - fl <= step) { *at_floor = 1u; return duty - fl; }
    return step;
}

extern foc_rel_t foc_rel;       // systick.c (reg-rel); copied into the trip page's RAM image at the seal (M25)
#ifndef FOC_REL_DECL_ONLY
// ---- the rule. Defined here (static), not in a .c file: included only by systick.c in the reg-rel image and by the
// host test, so that the other images do not even link an empty object (that alone reorders the linker's veneers
// and the reg-hold image would no longer be byte-identical to 201: proof (a) of M22).
// foc_rel_step: the 200 Hz pass; returns r_q8_8 for the lead sum.
// foc_rel_floor: 0 = no floor; else ui16_g_duty_cycle's lowest value for a ramp-down for a target alone.
static int32_t foc_rel_step(foc_rel_t *s, const foc_rel_in_t *in)
{
    uint32_t f = s->flags;                      // (the duty controller's two notes are taken and cleared here)
    int32_t r = s->r_q8_8;
    if (in->mode != FOC_REL_RUN) {              // OFF (above): no floor, no fall, no notes; the record and the session bit kept
        if (in->mode == FOC_REL_ZERO) r = 0;
        else if (in->mode == FOC_REL_BACK) { r += FOC_REL_STEP; if (r > 0) r = 0; }
        // (FOC_REL_FREEZE: r unchanged)
        s->hold_passes = 0;
        if ((r < 0) && (s->passes < 65535u)) s->passes++;
        s->r_q8_8 = (int16_t) r;
        s->flags = (uint8_t) ((f & (FOC_REL_F_SESSION_OFF | FOC_REL_F_GAVE_UP | FOC_REL_F_LEFT)) | ((r < 0) ? FOC_REL_F_ACTIVE : 0u));
        return r;
    }
    uint32_t fell = f & FOC_REL_F_FALL, floored = f & FOC_REL_F_FLOOR, gave = f & FOC_REL_F_GAVE_UP;
    uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;
    uint32_t zone = (erps >= FOC_REL_ERPS_MIN)
        || ((s->r_q8_8 < 0) && (in->target == 0u) && (erps >= FOC_REL_ERPS_HOLD));     // M5: a release to zero under way
    uint32_t hold = s->hold_passes;
    if (hold >= FOC_REL_HOLD_PASSES) hold = FOC_REL_HOLD_PASSES - 1u;                   // M4: closed here
    // Iq in the regulator's frame: the mean turned by the frame in force, as foc_act.c (the means, turned ...)
    int32_t iq = in->iq;
    if ((in->erps > FOC_REL_FRAME_ERPS) && in->frame) {
        int32_t eps = (int32_t) ((((uint32_t) in->erps - FOC_REL_FRAME_ERPS) * in->frame * FOC_REL_FRAME_MUL) >> 8);
        if (eps > 16384) eps = 16384;
        iq -= ((int32_t) in->id * eps) >> 15;
    }
    uint32_t stepped = 0;
    if (zone && fell && floored && !gave && (in->reading > in->target) && (iq > 0)) {
        stepped = 1;
        uint32_t st = ((uint32_t) in->reading - in->target) * FOC_REL_GAIN;
        if (st > FOC_REL_STEP) st = FOC_REL_STEP;
        r -= (int32_t) st;
        if (r <= FOC_REL_MIN) { r = FOC_REL_MIN; gave = FOC_REL_F_GAVE_UP; hold = 0; if (s->gave_up_min < 255u) s->gave_up_min++; }
    } else if ((r < 0) && (!zone || (((uint32_t) in->reading + FOC_REL_BACK_MARGIN) <= in->target))) {
        if (!zone && !(f & FOC_REL_F_LEFT) && (s->left_zone < 255u)) s->left_zone++;
        uint32_t st = zone ? (((uint32_t) in->target - in->reading) * FOC_REL_GAIN) : FOC_REL_STEP;
        if (st > FOC_REL_STEP) st = FOC_REL_STEP;
        r += (int32_t) st;
        if (r > 0) r = 0;
    }
    // the hold counter (FOC_REL_HOLD_PASSES above)
    if (zone && floored && !gave && !stepped && ((in->reading > in->target) || (in->target == 0u))) {
        hold++;
        if (hold >= FOC_REL_HOLD_PASSES) { gave = FOC_REL_F_GAVE_UP; hold = 0; if (s->gave_up_time < 255u) s->gave_up_time++; }
    } else if (!floored && (hold > 0u)) hold--;     // (a pass with a down step: no count, no reset)
    if ((r == 0) && (in->target > in->reading)) { gave = 0; hold = 0; }    // the event is over
    s->hold_passes = (uint8_t) hold;
    uint32_t left = (!zone && (r < 0)) ? FOC_REL_F_LEFT : 0u;
    if ((s->r_q8_8 > -FOC_REL_EVENT) && (r <= -FOC_REL_EVENT) && (s->events < 255u)) s->events++;
    if (r < s->r_min) s->r_min = (int16_t) r;
    if ((r < 0) && (s->passes < 65535u)) s->passes++;
    s->r_q8_8 = (int16_t) r;
    s->flags = (uint8_t) ((f & FOC_REL_F_SESSION_OFF) | left | gave | ((zone && !gave) ? FOC_REL_F_ZONE : 0u)
                          | ((r < 0) ? FOC_REL_F_ACTIVE : 0u));
    return r;
}

// The speed is the SMALLER of the hall speed and the PLL's filtered speed (hub ruling 2026-12-06, option 3): a hall
// overread (a spurious edge) does not lift the floor; a hall speed UNDER HALF the filtered speed is a dropout and is
// ignored (the filtered speed is used), so a hall dropout does not open a ms without a floor. (A real deceleration does
// not halve the speed within the filter's lag; the zone test - the plain min, no guard, at 200 Hz - and the give-up
// bounds end an event in any case.) Compared in velocity units (erps x FOC_REL_VEL_PER_ERPS): still one division; with
// the hall speed the smaller and not a dropout, the result is K x erps / mV exactly as before.
static uint32_t foc_rel_floor(const foc_rel_t *s, uint32_t erps, int32_t vel_filt, uint32_t volt_mv)
{
    if (!(s->flags & FOC_REL_F_ZONE) || (volt_mv < FOC_REL_FLOOR_MV_MIN)) return 0;
    if (erps > 1023u) erps = 1023u;
    uint32_t v = erps * FOC_REL_VEL_PER_ERPS;
    if (vel_filt < 0) vel_filt = 0;
    uint32_t vf = (uint32_t) vel_filt;
    if (vf > 1023u * FOC_REL_VEL_PER_ERPS) vf = 1023u * FOC_REL_VEL_PER_ERPS;
    if ((vf < v) || (2u * v < vf)) v = vf;          // the smaller; a hall speed under half the filtered one: the filtered
    // K x v <= 41046 x 68541 < 2^32; VEL x mV <= 67 x 65535
    uint32_t duty = (FOC_REL_FLOOR_K * v) / (FOC_REL_VEL_PER_ERPS * volt_mv);     // (XMCLib's __aeabi_uidiv: the hardware divider, in a critical section)
    if (duty > 254u) duty = 254u;
    return duty << 8;
}

#endif /* FOC_REL_DECL_ONLY */
#endif /* FOC_REL_H_ */
