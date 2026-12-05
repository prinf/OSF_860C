/*
 * Id regulator through the lead angle, stage 1: the 200 Hz pass (foc_act.h has the description and
 * every constant). No hardware access and no globals; tools/diag compiles this file on the host.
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

static int32_t iabs(int32_t v)
{
    return (v < 0) ? -v : v;
}

void foc_act_step(foc_act_t *a, const foc_act_in_t *in)
{
    a->seq++;                                   // odd: being written
    uint32_t flags = a->flags;
    if (!(flags & FOC_ACT_F_INIT)) {
        // the first pass after a reset: the start values (RAM is 0 then; mode stays 0)
        a->cap_q8_8 = FOC_ACT_CAP_START;
        a->authority_pct = FOC_ACT_PCT_START;
        a->opts = FOC_ACT_OPT_START;
        a->taper_erps = FOC_ACT_TAPER_START;
        a->batt_limit = FOC_ACT_BATT_START;
        a->duty_limit = FOC_ACT_DUTY_START;
        a->slew = FOC_ACT_SLEW_START;
        a->trips_seen = in->trip_count;
        flags = FOC_ACT_F_INIT;
    }
    // ---- the settings, each limited where it is used; the limited value is written back
    uint32_t mode = a->mode;
    if (mode > FOC_ACT_MODE_ACT) mode = FOC_ACT_MODE_OFF;
    if (a->cap_q8_8 > FOC_ACT_CAP_MAX) a->cap_q8_8 = FOC_ACT_CAP_MAX;
    if (a->authority_pct > 100u) a->authority_pct = 100u;
    if (a->frame_x16 > FOC_ACT_FRAME_MAX) a->frame_x16 = FOC_ACT_FRAME_MAX;
    if (a->gen_counts > FOC_ACT_GEN_MAX) a->gen_counts = FOC_ACT_GEN_MAX;
    if (a->gain_x2 > 1u) a->gain_x2 = 1u;
    if (a->slew > FOC_ACT_SLEW_MAX) a->slew = FOC_ACT_SLEW_MAX;
    if (a->slew == 0u) a->slew = 1u;
    a->opts &= FOC_ACT_OPT_ALL;
    uint32_t opts = a->opts;
    const int32_t slew = a->slew;
    if (mode == FOC_ACT_MODE_OFF) a->abort = 0;         // the hub's re-arm

    uint32_t erps = in->erps;
    if (erps >= FOC_ACT_ERPS_IN_LO) a->inside = 1;
    else if (erps < FOC_ACT_ERPS_OUT_LO) a->inside = 0;

    uint32_t heartbeat = a->heartbeat;
    if (heartbeat) a->heartbeat = (uint8_t) (heartbeat - 1u);

    // ---- the means, turned by the extra speed term of the frame (0 with frame_x16 = 0)
    int32_t id = in->id, iq = in->iq;
    if ((erps > FOC_ACT_FRAME_ERPS) && a->frame_x16) {
        int32_t eps = (int32_t) (((erps - FOC_ACT_FRAME_ERPS) * a->frame_x16 * FOC_ACT_FRAME_MUL) >> 8);    // rad, Q15
        if (eps > 16384) eps = 16384;
        int32_t d = id + ((iq * eps) >> 15);
        iq = iq - ((id * eps) >> 15);
        id = d;
    }
    int32_t abs_d = iabs(id), abs_q = iabs(iq);

    // ---- the bounds in force
    // the corridor at this speed, inside the compiled bounds and on the right side of 0
    int32_t full_hi = in->corr_hi, full_lo = in->corr_lo;
    if (full_hi > FOC_ACT_HARD_HI_Q8_8) full_hi = FOC_ACT_HARD_HI_Q8_8;
    if (full_lo < FOC_ACT_HARD_LO_Q8_8) full_lo = FOC_ACT_HARD_LO_Q8_8;
    if (full_hi < 0) full_hi = 0;
    if (full_lo > 0) full_lo = 0;
    int32_t hi = (full_hi * a->authority_pct) / 100;
    int32_t lo = (full_lo * a->authority_pct) / 100;
    int32_t cap = a->cap_q8_8;
    if (hi > cap) hi = cap;
    if (lo < -cap) lo = -cap;
    uint32_t taper = a->taper_erps;
    if (erps > taper) {
        int32_t k = (erps >= (taper + FOC_ACT_TAPER_ERPS)) ? 0 : (int32_t) (taper + FOC_ACT_TAPER_ERPS - erps);
        hi = (hi * k) / (int32_t) FOC_ACT_TAPER_ERPS;
        lo = (lo * k) / (int32_t) FOC_ACT_TAPER_ERPS;
    }
    a->bound_lo = (int16_t) lo;
    a->bound_hi = (int16_t) hi;

    // ---- pinned duty, with the trim's hysteresis
    uint32_t pinned = flags & FOC_ACT_F_PINNED;
    if (in->duty >= in->duty_pin) pinned = FOC_ACT_F_PINNED;
    else if (((uint32_t) in->duty + 8u) < in->duty_pin) pinned = 0;
    flags = FOC_ACT_F_INIT | pinned;
    uint32_t no_neg = (pinned && (opts & FOC_ACT_OPT_PIN)) || in->fw;      // negative-going steps are not taken
    uint32_t limit_free = !pinned && !in->fw;                               // Id can be judged: the voltage is not at its limit

    uint32_t tripped = (in->trip_count != a->trips_seen);
    a->trips_seen = in->trip_count;

    uint32_t state = a->state;
    // ---- latched aborts: while the angle is applied only
    if ((state == FOC_ACT_STATE_ACT) && !a->abort) {
        uint8_t ab = 0;
        if (in->hall_errors != a->hall_errors) ab = FOC_ACT_ABORT_HALL;
        else if (!heartbeat) ab = FOC_ACT_ABORT_HEARTBEAT;
        else if ((opts & FOC_ACT_OPT_AB_RUNAWAY) && (a->bound_passes >= FOC_ACT_RUNAWAY_PASSES)) ab = FOC_ACT_ABORT_RUNAWAY;
        else if ((opts & FOC_ACT_OPT_AB_IDQ) && (a->idq_passes >= FOC_ACT_IDQ_PASSES)) ab = FOC_ACT_ABORT_ID_GT_IQ;
        if (ab) {
            a->abort = ab;
            a->aborts++;
        }
    }
    // ---- may it run? The first condition that says no
    uint8_t why = FOC_ACT_WHY_OK;
    if (a->abort) why = FOC_ACT_WHY_ABORTED;
    else if (tripped) why = FOC_ACT_WHY_TRIP;       // before "drive off", which a trip also is: the record counts the run's end as a trip
    else if ((in->trim_why >= FOC_ACT_WHY_DRIVE_OFF) && (in->trim_why <= FOC_ACT_WHY_SPEED_LOW)) why = in->trim_why;
    else if (!a->inside) why = FOC_ACT_WHY_SPEED_LOW;
    else if (erps > FOC_ACT_ERPS_OUT_HI) why = FOC_ACT_WHY_SPEED_HIGH;
    else if (!in->trip_ready) why = FOC_ACT_WHY_TRIP_BLOCK;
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
    const int32_t slew_i = slew << FOC_ACT_I_SHIFT;
    uint8_t hold = FOC_ACT_HOLD_NONE;
    if (run) {
        if (state != mode) {                    // it starts to run (also: dry -> act, act -> dry)
            a->entries++;
            a->hall_errors = in->hall_errors;
            a->bound_passes = 0;
            a->idq_passes = 0;
            if (act) integ = delta << FOC_ACT_I_SHIFT;  // from what is applied (0, or what an exit left): no step
        }
        if ((abs_d < FOC_ACT_I_MIN_15B) && (abs_q < FOC_ACT_I_MIN_15B)
            && ((id * id + iq * iq) < (FOC_ACT_I_MIN_15B * FOC_ACT_I_MIN_15B))) hold = FOC_ACT_HOLD_CURRENT_LOW;
        else if (iq <= -((int32_t) a->gen_counts * 8)) hold = FOC_ACT_HOLD_GENERATING;
        else if (in->rail) hold = FOC_ACT_HOLD_RAIL;
        else if ((a->batt_limit != 255u) && (in->battery >= a->batt_limit)) hold = FOC_ACT_HOLD_BATTERY;
        else if (in->duty > a->duty_limit) hold = FOC_ACT_HOLD_DUTY;
        if (in->fresh) {
            if (!hold) {
                int32_t step = lim(a->gain_x2 ? (2 * id) : id, slew_i);
                if ((step < 0) && no_neg) {
                    step = 0;
                    hold = FOC_ACT_HOLD_NEG_BLOCKED;
                }
                integ += step;
            }
            if ((abs_d > abs_q) && (abs_d > FOC_ACT_IDQ_MIN_15B) && limit_free) {
                if (a->idq_passes < 255u) a->idq_passes++;
            } else {
                a->idq_passes = 0;
            }
        }
        // give-back: field weakening wants more lead and the regulator holds a negative angle
        if ((opts & FOC_ACT_OPT_GIVE) && in->fw_wants && ((integ < 0) || (act && (delta < 0)))) {
            integ += (int32_t) FOC_ACT_GIVE_Q8_8 << FOC_ACT_I_SHIFT;
            if (integ > 0) integ = 0;
            hold = FOC_ACT_HOLD_GIVING;
            if (act) flags |= FOC_ACT_F_GIVING;
        }
        // anti-wind-up: the integrator lives inside the bounds in force
        int32_t hi_i = hi << FOC_ACT_I_SHIFT, lo_i = lo * (1 << FOC_ACT_I_SHIFT);
        if (integ > hi_i) integ = hi_i;
        if (integ < lo_i) integ = lo_i;
        uint32_t at_bound = (integ >= hi_i) || (integ <= lo_i);
        if (at_bound) flags |= FOC_ACT_F_AT_BOUND;
        // runaway: pushed all the way - to the corridor's own limit, not to one made smaller by the
        // authority, the cap or the taper, where staying short of Id = 0 is what was asked for -
        // with the voltage not at its limit, and Id still asks for more
        int32_t id_min = (abs_q >> 1 > FOC_ACT_RUNAWAY_ID_15B) ? (abs_q >> 1) : FOC_ACT_RUNAWAY_ID_15B;
        uint32_t pushed = ((integ >= hi_i) && (id > 0) && (hi == full_hi) && (hi > 0))
                       || ((integ <= lo_i) && (id < 0) && (lo == full_lo) && (lo < 0));
        if (pushed && limit_free && (abs_d > id_min)) {
            if (a->bound_passes < 255u) a->bound_passes++;
        } else {
            a->bound_passes = 0;
        }
    } else {
        if ((state == FOC_ACT_STATE_DRY) || (state == FOC_ACT_STATE_ACT)) a->exits++;
        integ -= lim(integ, slew_i);            // to zero at the slew
    }
    a->integ = integ;
    int32_t wanted = integ >> FOC_ACT_I_SHIFT;
    a->delta_wanted = (int16_t) wanted;
    // ---- the applied angle: toward the integrator's (acting) or toward 0, never faster than the slew
    delta += lim((act ? wanted : 0) - delta, slew);
    if (delta > FOC_ACT_HARD_HI_Q8_8) delta = FOC_ACT_HARD_HI_Q8_8;
    if (delta < FOC_ACT_HARD_LO_Q8_8) delta = FOC_ACT_HARD_LO_Q8_8;
    a->delta_q8_8 = (int16_t) delta;
    a->hold_trim = (uint8_t) (act || (delta != 0));
    a->state = (uint8_t) (run ? mode : (delta ? FOC_ACT_STATE_OUT : FOC_ACT_STATE_IDLE));
    a->why = why;
    a->hold = hold;
    a->flags = (uint8_t) flags;
    a->seq++;                                   // even: consistent
}
#endif /* DIAG_HOST || DIAG_FOC_ACT */
