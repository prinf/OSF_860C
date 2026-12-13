// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_stand.c - Stand A's run engine (loop_stand.h: the rules, the causes). The tables are Stand A's sheet as proposed in
 * active/motor/log.md 20:05 and ruled by the hub (5 levels the main form; the 3-level fallback is levels 1, 2, 4).
 * Which one the image carries: STAND_LEVELS (5 or 3), Ivan's display setting; both are compiled and tested on the host.
 */
#include "loop_stand.h"

#define FRAME_40DEG     7282u           // 40 / 360 x 65536: sequence "the frame 40 deg off" (10g run 7)
#define LOWER_BY_3A     1325u           // PHASE_TRIP_LEVEL_MAX 1400 - 75 counts (3 A at 25 counts / A): "the forced trip" (10g run 5)

// level 1, at rest, measuring (10g runs 0-1; 12g runs 2-3: R, the clamp, L): 13.76 s
static const stand_step_t seq_rest[] = {
    {     0, 0, 2000,   0, 0, 0, 0, S_AT_REST },                  // run 0: nothing moves
    {  2000, 0, 2560, 500, 0, 0, 0, S_AT_REST | S_DELAY },        // run 1: Id 2 A, ramped from 60 ms over 0.5 s, held 2 s
    {  5000, 0, 2500, 500, 0, 0, 0, S_AT_REST },                  // R: 5 A ...
    { 10000, 0, 2500, 500, 0, 0, 0, S_AT_REST },                  // ... 10 A ...
    {  7500, 0, 2500, 500, 0, 0, 0, S_AT_REST },                  // ... 7.5 A (the linearity check)
    {  5000, 0, 1500, 500, 0, 0, 0, S_AT_REST },                  // L: from 5 A ...
    {  7500, 0,  200,   0, 0, 0, 0, S_AT_REST | S_TRIG },         // ... stepped to 7.5 A, the recorder triggered (13c M-4)
};
// levels 2 / 3, the wheel spins (10g runs 2-4, 6, 8; 12g run 5: psi at two speeds): 8 s
static const stand_step_t seq_spin5[] = {
    { 0, 5000, 3000, 0, 0, 0,  60, 0 },
    { 0, 5000, 3000, 0, 0, 0, 120, 0 },
    { 0,    0, 2000, 0, 0, 0, 120, 0 },                           // run 3: demand 0 at speed
};
static const stand_step_t seq_spin10[] = {
    { 0, 10000, 3000, 0, 0, 0,  60, 0 },
    { 0, 10000, 3000, 0, 0, 0, 120, 0 },
    { 0,     0, 2000, 0, 0, 0, 120, 0 },
};
// level 4, PLANTED: the frame 40 deg off (10g run 7: the voltage check must stop it): 3 s
static const stand_step_t seq_frame[] = {
    { 0, 5000, 3000, 0, FRAME_40DEG, 0, 60, 0 },
};
// level 5, PLANTED: the forced trip (10g run 5: the phase trip must stop it): 3 s
static const stand_step_t seq_trip[] = {
    { 0, 5000, 3000, 0, 0, LOWER_BY_3A, 60, 0 },
};

#define SEQ(a, spins, total)    { a, (uint8_t) (sizeof a / sizeof a[0]), spins, total }
static const stand_seq_t seq5[] = {
    SEQ(seq_rest, 0, 13760), SEQ(seq_spin5, 1, 8000), SEQ(seq_spin10, 1, 8000), SEQ(seq_frame, 1, 3000), SEQ(seq_trip, 1, 3000),
};
static const stand_seq_t seq3[] = {
    SEQ(seq_rest, 0, 13760), SEQ(seq_spin5, 1, 8000), SEQ(seq_frame, 1, 3000),
};
const stand_table_t stand_table5 = { seq5, 5 };
const stand_table_t stand_table3 = { seq3, 3 };

void stand_init(stand_t *s, const stand_table_t *tab)
{
    *s = (stand_t) { 0 };
    s->tab = tab;
    s->seen = 0xFF;                     // the first frame starts byte 4's hold
    s->link_ms = STAND_LINK_MS;         // no frame yet: the link is down
}

static void outputs_off(stand_t *s)
{
    s->drive = 0; s->at_rest_step = 0; s->cap_erps = 0; s->frame_off_q16 = 0; s->lower_by = 0;
    s->id_ma = 0; s->iq_ma = 0;
}

static void enter_step(stand_t *s)
{
    const stand_step_t *st = &s->tab->seq[s->level - 1].step[s->step];
    s->step_ms = 0;
    s->id_from_ma = s->id_ma;
    if (st->flags & S_TRIG) s->trig = 1;
}

static void end_run(stand_t *s, uint8_t cause)
{
    s->end_cause = cause; s->end_level = s->level; s->end_step = s->step; s->end_ms = s->run_ms;
    s->running = 0; s->released = 0;   // a new run needs the throttle released and pressed again
    outputs_off(s);
}

static uint8_t end_cause(stand_t *s, const stand_in_t *in)
{
    if (s->link_ms >= STAND_LINK_MS) return STAND_END_LINK;
    if (!in->assist_on || in->level == 0) return STAND_END_LEVEL0;
    if (!in->throttle_on) return STAND_END_BIT5;
    if (in->walk) return STAND_END_WALK;
    if (in->startup) return STAND_END_STARTUP;
    if (in->level != s->level) return STAND_END_LEVEL_CHANGE;
    if (!in->throttle) return STAND_END_RELEASED;
    if (in->lever) return STAND_END_LEVER;
    if (in->guard) return STAND_END_GUARD;
    if (s->run_ms > 20 && !in->motor_on) return STAND_END_DRIVE_LOST;
    if (s->at_rest_step && in->edges >= STAND_EDGES_AT_REST) return STAND_END_EDGE4;
    if (in->e_q8 > (int32_t) s->cap_erps * 256 + STAND_SPEED_OVER_Q8) { if (++s->over_ms >= STAND_SPEED_MS) return STAND_END_SPEED; }
    else s->over_ms = 0;
    if (s->run_ms >= STAND_RUN_MAX_MS) return STAND_END_BACKSTOP;
    return STAND_NONE;
}

static uint8_t refusal(const stand_t *s, const stand_in_t *in)
{
    if (s->link_ms >= STAND_LINK_MS) return STAND_NO_LINK;
    if (!in->assist_on || in->level == 0) return STAND_NO_LEVEL0;
    if (in->level > s->tab->levels) return STAND_NO_LEVEL_RANGE;
    if (s->level_ms < STAND_LEVEL_HOLD_MS) return STAND_NO_LEVEL_UNSTABLE;
    if (!in->throttle_on) return STAND_NO_BIT5;
    if (in->walk) return STAND_NO_WALK;
    if (in->startup) return STAND_NO_STARTUP;
    if (in->lever) return STAND_NO_LEVER;
    if (in->guard) return STAND_NO_GUARD;
    if (!in->at_rest) return STAND_NO_NOT_AT_REST;
    return STAND_NONE;
}

void stand_ms(stand_t *s, const stand_in_t *in)
{
    if (in->frame_new) s->link_ms = 0; else if (s->link_ms < 0xFFFFu) s->link_ms++;
    if (in->frame_new) {
        if (in->level != s->seen) { s->seen = in->level; s->level_ms = 0; }
        else if (s->level_ms < 0xFFFFu) s->level_ms++;
    } else if (s->level_ms < 0xFFFFu && s->seen != 0xFF) s->level_ms++;
    s->trig = 0;

    if (!s->running) {
        if (!in->throttle) { s->released = 1; return; }
        if (!s->released) return;
        s->released = 0;                // this press is used: a refusal or a start
        uint8_t r = refusal(s, in);
        if (r) { s->refusal = r; if (s->refusals < 0xFFFFu) s->refusals++; return; }
        s->running = 1; s->level = in->level; s->step = 0; s->run_ms = 0; s->over_ms = 0;
        s->id_ma = 0; s->iq_ma = 0;
        if (s->runs < 0xFFFFu) s->runs++;
        enter_step(s);
    } else {
        s->run_ms++; s->step_ms++;
        uint8_t c = end_cause(s, in);
        if (c) { end_run(s, c); return; }
        const stand_seq_t *q = &s->tab->seq[s->level - 1];
        if (s->step_ms >= q->step[s->step].ms) {
            if (++s->step >= q->n) { s->step = (uint8_t) (q->n - 1); end_run(s, STAND_END_DONE); return; }
            enter_step(s);
        }
    }
    // the step's outputs
    const stand_step_t *st = &s->tab->seq[s->level - 1].step[s->step];
    int32_t t = (int32_t) s->step_ms - ((st->flags & S_DELAY) ? (int32_t) STAND_ID_DELAY_MS : 0);
    if (st->ramp_ms == 0 || t >= (int32_t) st->ramp_ms) s->id_ma = st->id_ma;
    else if (t <= 0) s->id_ma = s->id_from_ma;
    else s->id_ma = s->id_from_ma + (st->id_ma - s->id_from_ma) * t / (int32_t) st->ramp_ms;
    if (st->iq_ma > s->iq_ma) s->iq_ma += (st->iq_ma - s->iq_ma > STAND_IQ_RISE_MA) ? STAND_IQ_RISE_MA : st->iq_ma - s->iq_ma;
    else s->iq_ma = st->iq_ma;
    s->drive = 1;
    s->at_rest_step = (uint8_t) (st->flags & S_AT_REST);
    s->cap_erps = st->cap_erps;
    s->frame_off_q16 = st->frame_off_q16;
    s->lower_by = st->lower_by;
}

int stand_table_check(const stand_table_t *t)
{
    if (t->levels < 1 || t->levels > 9) return 1;
    int planted_seen = 0;
    for (int l = 0; l < t->levels; l++) {
        const stand_seq_t *q = &t->seq[l];
        uint32_t sum = 0; int planted = 0, spins = 0;
        if (q->n == 0) return 100 * (l + 1) + 1;
        for (int i = 0; i < q->n; i++) {
            const stand_step_t *st = &q->step[i];
            int line = 100 * (l + 1) + 10 * (i + 1);
            sum += st->ms;
            if (st->ms == 0) return line + 1;
            if (st->iq_ma < 0 || st->iq_ma > STAND_MAX_IQ_MA) return line + 2;
            if (st->id_ma < -STAND_MAX_ID_MA || st->id_ma > STAND_MAX_ID_MA) return line + 3;
            if (st->cap_erps > STAND_MAX_CAP_ERPS) return line + 4;
            if ((st->flags & S_AT_REST) && st->iq_ma != 0) return line + 5;
            if (st->ramp_ms + ((st->flags & S_DELAY) ? STAND_ID_DELAY_MS : 0) > st->ms) return line + 6;
            if (st->frame_off_q16 || st->lower_by) planted = 1;
            if (st->iq_ma > 0) spins = 1;
            if (!(st->flags & S_AT_REST) && st->iq_ma == 0 && i == 0) return line + 7;   // a first step neither at rest nor driving
        }
        if (sum != q->total_ms || sum > STAND_RUN_MAX_MS) return 100 * (l + 1) + 2;
        if (spins != q->spins) return 100 * (l + 1) + 3;
        if (planted) planted_seen = 1;
        else if (planted_seen) return 100 * (l + 1) + 4;     // the planted sequences are the LAST ones
    }
    return 0;
}
