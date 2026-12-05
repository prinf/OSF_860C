/*
 * First acting regulator step: the 200 Hz pass (foc_act.h has the description and every
 * constant). No hardware access and no globals; tools/diag compiles this file on the host.
 */
#ifndef DIAG_HOST
#include "diag.h"       // DIAG_FOC_ACT
#endif
#if defined(DIAG_HOST) || DIAG_FOC_ACT
#include "foc_act.h"

static int32_t lim(int32_t v, int32_t bound)
{
    if (v > bound) return bound;
    if (v < -bound) return -bound;
    return v;
}

void foc_act_step(foc_act_t *a, const foc_act_in_t *in)
{
    a->seq++;                                   // odd: being written
    uint32_t mode = a->mode;
    if (mode > FOC_ACT_MODE_ACT) mode = FOC_ACT_MODE_OFF;
    uint32_t lower = a->auth_lower;
    if (lower > FOC_ACT_AUTH_Q8_8) lower = FOC_ACT_AUTH_Q8_8;
    int32_t authority = (int32_t) (FOC_ACT_AUTH_Q8_8 - lower);
    a->authority = (uint16_t) authority;
    if (mode == FOC_ACT_MODE_OFF) a->abort = 0;         // the hub's re-arm

    uint32_t erps = in->erps;
    if ((erps >= FOC_ACT_ERPS_IN_LO) && (erps <= FOC_ACT_ERPS_IN_HI)) a->inside = 1;
    else if ((erps < FOC_ACT_ERPS_OUT_LO) || (erps > FOC_ACT_ERPS_OUT_HI)) a->inside = 0;

    uint32_t heartbeat = a->heartbeat;
    if (heartbeat) a->heartbeat = (uint8_t) (heartbeat - 1u);

    uint32_t state = a->state;
    int32_t id = in->id, iq = in->iq;
    // ---- latched aborts: while the angle is applied only
    if ((state == FOC_ACT_STATE_ACT) && !a->abort) {
        uint8_t ab = 0;
        if (in->hot) ab = FOC_ACT_ABORT_PHASE;
        else if (in->hall_errors != a->hall_errors) ab = FOC_ACT_ABORT_HALL;
        else if (!heartbeat) ab = FOC_ACT_ABORT_HEARTBEAT;
        else if (a->clamp_passes >= FOC_ACT_ABORT_PASSES) ab = FOC_ACT_ABORT_CLAMP;
        else if (a->idq_passes >= FOC_ACT_ABORT_PASSES) ab = FOC_ACT_ABORT_ID_GT_IQ;
        if (ab) {
            a->abort = ab;
            a->aborts++;
        }
    }
    // ---- may it run? The first condition that says no
    uint8_t why = FOC_ACT_WHY_OK;
    if (a->abort) why = FOC_ACT_WHY_ABORTED;
    else if (in->trim_why) why = FOC_ACT_WHY_TRIM;
    else if (!a->inside) why = FOC_ACT_WHY_SPEED;
    else if (in->battery >= FOC_ACT_BATT_LIMIT) why = FOC_ACT_WHY_BATTERY;
    else if (in->duty > FOC_ACT_DUTY_MAX) why = FOC_ACT_WHY_DUTY;
    else if (in->hot) why = FOC_ACT_WHY_PHASE;
    else if (!in->trip_ready) why = FOC_ACT_WHY_TRIP;
    else if (in->fw) why = FOC_ACT_WHY_FW;
    else if ((mode == FOC_ACT_MODE_ACT) && !heartbeat) why = FOC_ACT_WHY_HEARTBEAT;
    // the hold-off: FOC_ACT_HOLDOFF_PASSES passes in a row with the switch on and nothing saying no
    // (counted up from 0, so that RAM as it is after a reset cannot start it at once)
    if (why || (mode == FOC_ACT_MODE_OFF)) {
        a->good_passes = 0;
    } else if (a->good_passes < FOC_ACT_HOLDOFF_PASSES) {
        a->good_passes++;
        why = FOC_ACT_WHY_HOLDOFF;
    }
    uint32_t run = (mode != FOC_ACT_MODE_OFF) && !why;
    uint32_t act = run && (mode == FOC_ACT_MODE_ACT);

    int32_t integ = a->integ;
    int32_t delta = a->delta_q8_8;
    const int32_t slew = (int32_t) FOC_ACT_SLEW_Q8_8 << FOC_ACT_I_SHIFT;
    if (run) {
        if (state != mode) {                    // it starts to run (also: dry -> act, act -> dry)
            a->entries++;
            a->hall_errors = in->hall_errors;
            a->clamp_passes = 0;
            a->idq_passes = 0;
            if (act) integ = delta << FOC_ACT_I_SHIFT;  // from what is applied (0, or what an exit left): no step
        }
        int32_t bound = authority << FOC_ACT_I_SHIFT;
        if (in->fresh) {
            integ += lim(id, slew);
            int32_t abs_d = (id < 0) ? -id : id, abs_q = (iq < 0) ? -iq : iq;
            if ((abs_d > abs_q) && (abs_d > FOC_ACT_IDQ_MIN_15B)) {
                if (a->idq_passes < 255u) a->idq_passes++;
            } else {
                a->idq_passes = 0;
            }
        }
        integ = lim(integ, bound);
        if ((integ >= bound) || (integ <= -bound)) {
            if (a->clamp_passes < 255u) a->clamp_passes++;
        } else {
            a->clamp_passes = 0;
        }
    } else {
        if ((state == FOC_ACT_STATE_DRY) || (state == FOC_ACT_STATE_ACT)) a->exits++;
        integ -= lim(integ, slew);              // to zero at the slew
    }
    a->integ = integ;
    int32_t wanted = integ >> FOC_ACT_I_SHIFT;
    a->delta_wanted = (int16_t) wanted;
    // ---- the applied angle: toward the integrator's (acting) or toward 0, never faster than the slew
    delta += lim((act ? wanted : 0) - delta, FOC_ACT_SLEW_Q8_8);
    delta = lim(delta, FOC_ACT_HARD_Q8_8);
    a->delta_q8_8 = (int16_t) delta;
    a->hold_trim = (uint8_t) (act || (delta != 0));
    a->state = (uint8_t) (run ? mode : (delta ? FOC_ACT_STATE_OUT : FOC_ACT_STATE_IDLE));
    a->why = why;
    a->seq++;                                   // even: consistent
}
#endif /* DIAG_HOST || DIAG_FOC_ACT */
