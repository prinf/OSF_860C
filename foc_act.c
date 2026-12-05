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

// a setting is read ONCE per pass (the hub may write it at any moment over the debug link)
static uint32_t set8(const volatile uint8_t *p) { return *p; }
static uint32_t set16(const volatile uint16_t *p) { return *p; }

// M19f (review B2): the bounds are now derived from their degrees; the values are those of builds 167 ... 181
typedef char foc_act_hard_check[(FOC_ACT_RIDE ? ((FOC_ACT_HARD_LO_Q8_8 == -1638) && (FOC_ACT_HARD_HI_Q8_8 == 1638))
                                              : ((FOC_ACT_HARD_LO_Q8_8 == -2184) && (FOC_ACT_HARD_HI_Q8_8 == 1820))) ? 1 : -1];
// M19f (review B4): the limits 4 (hunt_max) and 3 (the cycle) are the NESTING DEPTHS of hunt_count and cycle_count below,
// not the constants. FOC_ACT_HUNT_TURNS only names the 4 (nothing reads it); FOC_ACT_CYCLE_TURNS is the latch's count.
// This check pins both to the depths as written: a change of either constant needs a change of the function's code.
typedef char foc_act_turns_check[((FOC_ACT_HUNT_TURNS == 4u) && (FOC_ACT_CYCLE_TURNS == 3u)) ? 1 : -1];

// this reversal and those before it inside the last FOC_ACT_HUNT_PASSES: 1 ... 4. gap[0]: passes since the reversal
// before; the ring moves on
static uint32_t hunt_count(uint16_t *gap)
{
    uint32_t n = 1, sum = gap[0];
    if (sum <= FOC_ACT_HUNT_PASSES) {
        n = 2;
        sum += gap[1];
        if (sum <= FOC_ACT_HUNT_PASSES) {
            n = 3;
            sum += gap[2];
            if (sum <= FOC_ACT_HUNT_PASSES) n = 4;
        }
    }
    gap[2] = gap[1];
    gap[1] = gap[0];
    gap[0] = 0;
    return n;
}

// this give-back turn and those before it inside the last FOC_ACT_HUNT_PASSES: 1 ... 3. gap[0]: passes since the turn before
static uint32_t cycle_count(uint16_t *gap)
{
    uint32_t n = 1, sum = gap[0];
    if (sum <= FOC_ACT_HUNT_PASSES) {
        n = 2;
        sum += gap[1];
        if (sum <= FOC_ACT_HUNT_PASSES) n = 3;
    }
    gap[1] = gap[0];
    gap[0] = 0;
    return n;
}

// The hunting detector, one pass (foc_act.h: HUNTING; the rule of ebike-docs research/foc/stage2-design-analysis-2026-12-05,
// section I.5, whose reference hunt_ref.c this is integer for integer). delta: the applied angle; tracking: acting,
// and not the first pass of a run (a run starts the direction anew); giving: the angle is being given back in this pass
// (FOC_ACT_HOLD_GIVING while acting).
// Returns 1 in the pass in which the THIRD GIVE-BACK TURN inside 5 s is seen.
uint32_t foc_act_hunt(foc_act_t *a, int32_t delta, uint32_t tracking, uint32_t giving)
{
    if (a->turn_gap[0] < 0xFFFFu) a->turn_gap[0]++;
    if (a->mech_gap[0] < 0xFFFFu) a->mech_gap[0]++;
    int32_t ext = a->turn_ext, dir = a->turn_dir, lo_ext = a->turn_lo, top = 0;
    uint32_t turned = 0, down = 0, hunting = 0;
    if (!tracking) {                                // not acting, or the first pass of a run: from here
        ext = delta;
        lo_ext = delta;
        dir = 0;
        a->give_passes = 0;
    } else {
        if ((dir < 0) && (delta < ext)) a->give_passes = 0;     // a new bottom: the way up starts here
        if (giving) {
            if (a->give_passes < 255u) a->give_passes++;
            a->give_top = (int16_t) delta;                      // where the give-back has left the angle
        }
        if (dir == 0) {
            // no way known yet: the run's largest (ext) and smallest (lo_ext) angle; 2 deg apart = the angle has
            // gone one way by that much, wherever the run began. The way is the one it is going now.
            if (delta > ext) ext = delta;
            if (delta < lo_ext) lo_ext = delta;
            if ((ext - lo_ext) >= FOC_ACT_TURN_Q8_8) {
                if (delta == ext) { dir = 1; }
                else if (delta == lo_ext) { dir = -1; ext = lo_ext; }
                // (neither: it cannot be - the extreme that made them 2 deg apart is this pass's angle)
            }
        } else if (dir > 0) {
            if (delta > ext) ext = delta;
            else if ((ext - delta) >= FOC_ACT_TURN_Q8_8) { top = ext; dir = -1; ext = delta; turned = 1; down = 1; }
        } else {
            if (delta < ext) ext = delta;
            else if ((delta - ext) >= FOC_ACT_TURN_Q8_8) { dir = 1; ext = delta; turned = 1; }
        }
    }
    if (turned) {
        // every reversal is counted, and latches nothing: the angle for Id = 0 moves with the load, and a regulator
        // that follows it reverses whenever the load does
        uint32_t n = hunt_count(a->turn_gap);
        if (a->reversals < 0xFFFFu) a->reversals++;
        if (n > a->hunt_max) a->hunt_max = (uint8_t) n;
        if (down) {
            // a GIVE-BACK TURN: the angle came up by the give-back (2 deg of it: FOC_ACT_GIVE_TURN_PASSES), stopped
            // no more than 2 deg above where the give-back left it, and has now been pulled back by 2 deg - the
            // give-back and the regulator have taken one turn each. Three of them inside 5 s are the cycle.
            if ((a->give_passes >= FOC_ACT_GIVE_TURN_PASSES) && ((top - (int32_t) a->give_top) <= FOC_ACT_TURN_Q8_8)) {
                uint32_t m = cycle_count(a->mech_gap);
                if (a->mech_reversals < 0xFFFFu) a->mech_reversals++;
                if (m > a->mech_max) a->mech_max = (uint8_t) m;
                if (m >= FOC_ACT_CYCLE_TURNS) hunting = 1;
            }
            a->give_passes = 0;
        }
    }
    a->turn_ext = (int16_t) ext;
    a->turn_lo = (int16_t) lo_ext;
    a->turn_dir = (int8_t) dir;
    return hunting;
}

#if FOC_ACT_RIDE
uint32_t foc_act_start_rule(uint8_t *passes, uint8_t *brake_passes, uint32_t brake, uint32_t reset_reason)
{
    if (*passes < FOC_ACT_START_PASSES) {
        *passes = (uint8_t) (*passes + 1u);
        if ((*passes > FOC_ACT_START_FROM) && brake) *brake_passes = (uint8_t) (*brake_passes + 1u);
    }
    if (*passes < FOC_ACT_START_PASSES) return FOC_ACT_START_NONE;
    if ((reset_reason & FOC_ACT_START_RSTSTAT_MASK) != FOC_ACT_START_POR) return FOC_ACT_START_RESTART;   // (also 0: not read yet)
    return (*brake_passes >= FOC_ACT_START_BRAKE_MIN) ? FOC_ACT_START_BRAKE : FOC_ACT_START_ARMED;
}
#endif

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
        a->frame_x16 = FOC_ACT_FRAME_START;
        a->gen_counts = FOC_ACT_GEN_START;
        a->hold_erps = FOC_ACT_HOLD_START;
#if FOC_ACT_RIDE
        a->neg_edge_x10 = FOC_ACT_EDGE_RIDE;
#endif
        a->trips_seen = in->trip_count;
        a->turn_gap[0] = a->turn_gap[1] = a->turn_gap[2] = 0xFFFFu;     // no reversal yet
        a->mech_gap[0] = a->mech_gap[1] = 0xFFFFu;                      // no give-back turn yet
        flags = FOC_ACT_F_INIT;
    }
    // ---- the settings: each read once, limited, the limited value written back
    uint32_t mode_raw = set8(&a->mode);
#if FOC_ACT_RIDE
    // how this power-on begins (foc_act.h): the mode is 0 until the caller has decided, then 2 unless the brake was
    // held; from then on the byte is the hub's, and a write of it is noted
    uint32_t start = a->start;
    if (start == FOC_ACT_START_NONE) {
        mode_raw = FOC_ACT_MODE_OFF;
        if (in->start == FOC_ACT_START_ARMED) { start = FOC_ACT_START_ARMED; mode_raw = FOC_ACT_MODE_ACT; }
        else if (in->start == FOC_ACT_START_RESTART) { start = FOC_ACT_START_RESTART; }
        else if (in->start) { start = FOC_ACT_START_BRAKE; }
        a->mode = (uint8_t) mode_raw;
    } else if (mode_raw != a->mode_seen) {
        start = FOC_ACT_START_HUB;
    }
    a->start = (uint8_t) start;
#endif
    uint32_t mode = mode_raw;
    if (mode > FOC_ACT_MODE_ACT) mode = FOC_ACT_MODE_OFF;
    int32_t cap = (int32_t) set16(&a->cap_q8_8);
    if (cap > (int32_t) FOC_ACT_CAP_MAX) { cap = FOC_ACT_CAP_MAX; a->cap_q8_8 = FOC_ACT_CAP_MAX; }
    int32_t pct = (int32_t) set8(&a->authority_pct);
    if (pct > 100) { pct = 100; a->authority_pct = 100u; }
    uint32_t frame = set8(&a->frame_x16);
    if (frame > FOC_ACT_FRAME_MAX) { frame = FOC_ACT_FRAME_MAX; a->frame_x16 = FOC_ACT_FRAME_MAX; }
    uint32_t gen = set8(&a->gen_counts);
    if (gen > FOC_ACT_GEN_MAX) { gen = FOC_ACT_GEN_MAX; a->gen_counts = FOC_ACT_GEN_MAX; }
    uint32_t gain_x2 = set8(&a->gain_x2);
    if (gain_x2 > FOC_ACT_GAIN_MAX) { gain_x2 = FOC_ACT_GAIN_MAX; a->gain_x2 = FOC_ACT_GAIN_MAX; }
    int32_t slew = (int32_t) set8(&a->slew);
#if FOC_ACT_RIDE
    if (slew != (int32_t) FOC_ACT_SLEW_RIDE) { slew = FOC_ACT_SLEW_RIDE; a->slew = FOC_ACT_SLEW_RIDE; }       // fixed
#else
    if (slew > FOC_ACT_SLEW_MAX) { slew = FOC_ACT_SLEW_MAX; a->slew = FOC_ACT_SLEW_MAX; }
    if (slew < FOC_ACT_SLEW_MIN) { slew = FOC_ACT_SLEW_MIN; a->slew = FOC_ACT_SLEW_MIN; }
#endif
    uint32_t opts = set8(&a->opts);
#if FOC_ACT_RIDE
    if (opts != FOC_ACT_OPT_RIDE) { opts = FOC_ACT_OPT_RIDE; a->opts = FOC_ACT_OPT_RIDE; }      // fixed
#else
    if (opts & ~FOC_ACT_OPT_ALL) { opts &= FOC_ACT_OPT_ALL; a->opts = (uint8_t) opts; }
#endif
    uint32_t taper = set16(&a->taper_erps);
    if (taper > FOC_ACT_TAPER_MAX) { taper = FOC_ACT_TAPER_MAX; a->taper_erps = FOC_ACT_TAPER_MAX; }
    uint32_t batt_limit = set8(&a->batt_limit), duty_limit = set8(&a->duty_limit);
    uint32_t hold_erps = set16(&a->hold_erps), neg_x10 = set8(&a->neg_edge_x10);
#if FOC_ACT_RIDE && FOC_ACT_RIDE_EDGE
    // reg-edge: no hold speed, the speed edge at its compiled value - both fixed
    if (hold_erps != 0u) { hold_erps = 0u; a->hold_erps = 0u; }
    if (neg_x10 != FOC_ACT_EDGE_RIDE) { neg_x10 = FOC_ACT_EDGE_RIDE; a->neg_edge_x10 = FOC_ACT_EDGE_RIDE; }
#elif FOC_ACT_RIDE
    // reg-hold: the hold speed settable downward only, the speed edge at its compiled value
    if ((hold_erps == 0u) || (hold_erps > FOC_ACT_HOLD_MAX)) { hold_erps = FOC_ACT_HOLD_MAX; a->hold_erps = FOC_ACT_HOLD_MAX; }
    if (neg_x10 != FOC_ACT_EDGE_RIDE) { neg_x10 = FOC_ACT_EDGE_RIDE; a->neg_edge_x10 = FOC_ACT_EDGE_RIDE; }
#endif
#if FOC_ACT_RIDE
    uint32_t latch = a->latch;
    if (latch) {                                        // a session latch: off until power-off, whatever is written
        mode = FOC_ACT_MODE_OFF;
        a->mode = FOC_ACT_MODE_OFF;
    }
    // a hall error ends with the drive off (the lead trim's own rule), not with the mode byte
    if (in->trim_why == FOC_ACT_WHY_DRIVE_OFF) a->abort = 0;
#else
    if (mode == FOC_ACT_MODE_OFF) a->abort = 0;         // the hub's re-arm
#endif

    uint32_t erps = in->erps;
    if (erps >= FOC_ACT_ERPS_IN_LO) a->inside = 1;
    else if (erps < FOC_ACT_ERPS_OUT_LO) a->inside = 0;

    // the filtered speed, and the speed edge for negative-going steps: so many erps per volt of pack
    uint32_t erps_f = in->erps_f;
    uint32_t neg_edge = (neg_x10 * (uint32_t) in->volt_mv) / 10000u;
    uint32_t neg_speed = neg_x10 && (erps_f > neg_edge);
    a->erps_f = (uint16_t) erps_f;
    a->neg_edge_erps = (uint16_t) neg_edge;

#if !FOC_ACT_RIDE
    uint32_t heartbeat = set8(&a->heartbeat);
    if (heartbeat) a->heartbeat = (uint8_t) (heartbeat - 1u);
#endif

    // ---- the means, turned by the extra speed term of the frame (0 with frame_x16 = 0)
    int32_t id = in->id, iq = in->iq;
    if ((erps > FOC_ACT_FRAME_ERPS) && frame) {
        int32_t eps = (int32_t) (((erps - FOC_ACT_FRAME_ERPS) * frame * FOC_ACT_FRAME_MUL) >> 8);    // rad, Q15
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
    int32_t hi = (full_hi * pct) / 100;
    int32_t lo = (full_lo * pct) / 100;
    if (hi > cap) hi = cap;
    if (lo < -cap) lo = -cap;
    if (erps_f > taper) {
        int32_t k = (erps_f >= (taper + FOC_ACT_TAPER_ERPS)) ? 0 : (int32_t) (taper + FOC_ACT_TAPER_ERPS - erps_f);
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
    // negative-going steps are not taken: pinned duty, a field-weakening offset, or field weakening asking for more
    // while give-back is on (so that give-back never works against the integrator, whatever the pin rule's bit
    // and threshold are: M17 review, finding 3)
    uint32_t no_neg = (pinned && (opts & FOC_ACT_OPT_PIN)) || in->fw || ((opts & FOC_ACT_OPT_GIVE) && in->fw_wants);
    uint32_t limit_free = !pinned && !in->fw;                               // Id can be judged: the voltage is not at its limit

    uint32_t tripped = (in->trip_count != a->trips_seen);
    a->trips_seen = in->trip_count;

    uint32_t state = a->state;
    if (tripped && ((state == FOC_ACT_STATE_ACT) || (state == FOC_ACT_STATE_OUT)) && (a->trips_acting < 255u)) a->trips_acting++;
#if FOC_ACT_RIDE
    if (tripped) {
        // T1 (foc_act.h): the applied angle is the one of the pass the trip happened in (this pass has not moved it yet)
        // (hub ruling of 2026-12-05, narrowed in M19f: a release trip after a fast cut counts only at +2 deg or more)
        int32_t applied = a->delta_q8_8;
        uint32_t big = (applied >= FOC_ACT_TRIP_ANGLE_MIN) || (applied <= -FOC_ACT_TRIP_ANGLE_MIN);
        uint32_t counts = in->trip_release ? ((in->trip_cut & FOC_ACT_TRIP_CUT_FAST) && (applied >= FOC_ACT_TRIP_ANGLE_MIN)) : big;
        if (((state == FOC_ACT_STATE_ACT) || (state == FOC_ACT_STATE_OUT)) && counts && (a->trips_counted < 255u)) a->trips_counted++;
        if (in->trip_release && (a->trips_release < 255u)) a->trips_release++;
        a->trip_cut_last = in->trip_cut;
        a->trip_cut_or |= in->trip_cut;
    }
    // ---- ride variant: no heartbeat; a hall error switches it off until the drive has been off; runaway and the
    // second trip counted by T1 are session latches (hunting: at the end of the pass)
    if (!latch) {
        if ((state == FOC_ACT_STATE_ACT) && !a->abort) {
            if (in->hall_errors != a->hall_errors) {
                a->abort = FOC_ACT_ABORT_HALL;
                a->aborts++;
            } else if ((opts & FOC_ACT_OPT_AB_RUNAWAY) && (a->bound_passes >= FOC_ACT_RUNAWAY_PASSES)) {
                latch = FOC_ACT_ABORT_RUNAWAY;
            }
        }
        if (tripped && (a->trips_counted >= FOC_ACT_TRIPS_LATCH)) latch = FOC_ACT_ABORT_TRIP2;   // (T1: up to build 173 trips_acting)
        if (latch) {
            a->aborts++;
            mode = FOC_ACT_MODE_OFF;
            a->mode = FOC_ACT_MODE_OFF;
        }
    }
#else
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
#endif
    // ---- may it run? The first condition that says no
    uint8_t why = FOC_ACT_WHY_OK;
#if FOC_ACT_RIDE
    if (latch) why = FOC_ACT_WHY_LATCHED;
    else
#endif
    if (a->abort) why = FOC_ACT_WHY_ABORTED;
    else if (tripped) why = FOC_ACT_WHY_TRIP;       // before "drive off", which a trip also is: the record counts the run's end as a trip
    else if ((in->trim_why >= FOC_ACT_WHY_DRIVE_OFF) && (in->trim_why <= FOC_ACT_WHY_SPEED_LOW)) why = in->trim_why;
    else if (!a->inside) why = FOC_ACT_WHY_SPEED_LOW;
    else if (erps > FOC_ACT_ERPS_OUT_HI) why = FOC_ACT_WHY_SPEED_HIGH;
    else if (!in->trip_ready) why = FOC_ACT_WHY_TRIP_BLOCK;
#if !FOC_ACT_RIDE
    else if ((mode == FOC_ACT_MODE_ACT) && !heartbeat) why = FOC_ACT_WHY_HEARTBEAT;
#endif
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
            if (act) integ = delta * (1 << FOC_ACT_I_SHIFT);    // from what is applied (0, or what an exit left): no step
        }
        if ((abs_d < FOC_ACT_I_MIN_15B) && (abs_q < FOC_ACT_I_MIN_15B)
            && ((id * id + iq * iq) < (FOC_ACT_I_MIN_15B * FOC_ACT_I_MIN_15B))) hold = FOC_ACT_HOLD_CURRENT_LOW;
        else if (iq <= -((int32_t) gen * 8)) hold = FOC_ACT_HOLD_GENERATING;
        else if (in->rail) hold = FOC_ACT_HOLD_RAIL;
        else if ((batt_limit != 255u) && (in->battery >= batt_limit)) hold = FOC_ACT_HOLD_BATTERY;
        else if (in->duty > duty_limit) hold = FOC_ACT_HOLD_DUTY;
        else if (hold_erps && (erps_f > hold_erps)) hold = FOC_ACT_HOLD_SPEED;
        const uint32_t held = (hold != FOC_ACT_HOLD_NONE);      // the integrator stands still this pass
        if (in->fresh) {
            if (!hold) {
                int32_t step = lim(gain_x2 ? (2 * id) : id, slew_i);
                if ((step < 0) && (no_neg || neg_speed)) {
                    step = 0;
                    hold = no_neg ? FOC_ACT_HOLD_NEG_BLOCKED : FOC_ACT_HOLD_NEG_SPEED;
                }
                integ += step;
            }
            // with FOC_ACT_OPT_AB_IDQ_FULL only where the bound on the side Id asks for is the corridor's own
            uint32_t idq_armed = limit_free;
            if (opts & FOC_ACT_OPT_AB_IDQ_FULL) {
                idq_armed = idq_armed && ((id > 0) ? ((hi == full_hi) && (hi > 0)) : ((lo == full_lo) && (lo < 0)));
            }
            if ((abs_d > abs_q) && (abs_d > FOC_ACT_IDQ_MIN_15B) && idq_armed) {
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
        // ... and only while the integrator may move that way at all: a regulator that is held (above the hold
        // speed, generating, any hold) or whose negative-going steps are not taken above the speed edge is not
        // running away when Id stays large (M18b, review finding 5)
        if (pushed && limit_free && !held && !(neg_speed && (id < 0)) && (abs_d > id_min)) {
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
    // ---- hunting: reversals of the applied angle while acting are counted; give-back turns latch in the ride variant
    {
        uint32_t hunting = foc_act_hunt(a, delta, act && (state == FOC_ACT_STATE_ACT), act && (hold == FOC_ACT_HOLD_GIVING));
#if FOC_ACT_RIDE
        if (hunting && !latch) {                        // (the mode goes to 0 in the next pass)
            latch = FOC_ACT_ABORT_HUNTING;
            a->aborts++;
        }
#else
        (void) hunting;                                 // stand variant: counted and shown only
#endif
    }
#if FOC_ACT_RIDE
    a->latch = (uint8_t) latch;
    a->mode_seen = a->mode;                             // (as written above: by the start rule or by a latch, or as the hub left it)
#endif
    a->hold_trim = (uint8_t) (act || (delta != 0));
    a->state = (uint8_t) (run ? mode : (delta ? FOC_ACT_STATE_OUT : FOC_ACT_STATE_IDLE));
    a->why = why;
    a->hold = hold;
    a->flags = (uint8_t) flags;
    a->seq++;                                   // even: consistent
}
#endif /* DIAG_HOST || DIAG_FOC_ACT */
