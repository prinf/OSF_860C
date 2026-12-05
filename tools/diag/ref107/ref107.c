/*
 * Build 107's acting step (foc_act.h / foc_act.c of commit 42ebe57, kept verbatim in this
 * directory) behind a small interface, so that act_test.c can run it beside the present
 * regulator: the two headers define the same names and cannot share a translation unit.
 */
#include <string.h>
#include "foc_act.h"            // this directory's: build 107
#include "ref107.h"

static foc_act_t a;

void ref107_reset(void) { memset(&a, 0, sizeof(a)); }
void ref107_mode(uint8_t mode) { a.mode = mode; }
void ref107_heartbeat(uint8_t passes) { a.heartbeat = passes; }

void ref107_step(const ref107_in_t *i, ref107_out_t *o)
{
    foc_act_in_t in;
    memset(&in, 0, sizeof(in));
    in.id = i->id; in.iq = i->iq; in.erps = i->erps; in.hall_errors = i->hall_errors;
    in.fresh = i->fresh; in.trim_why = i->trim_why; in.battery = i->battery; in.duty = i->duty;
    in.fw = i->fw; in.trip_ready = i->trip_ready; in.hot = i->hot;
    foc_act_step(&a, &in);
    o->delta = a.delta_q8_8; o->wanted = a.delta_wanted; o->state = a.state; o->why = a.why;
    o->abort = a.abort; o->hold_trim = a.hold_trim; o->entries = a.entries; o->exits = a.exits;
}
