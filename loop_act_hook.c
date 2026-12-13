// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_act_hook.c - the acting image's SysTick side (L2, image 573, STAND-ONLY; loop_act_hook.h: who writes what).
 * Linked into 573 alone (Makefile). The arithmetic is the desk's own C: loop_act.c, loop_stand.c, loop_guard.c.
 *
 * act_ms, every ms, in the hub's order (2026-12-13): PROTECT (the caller runs S first; here the run engine and the guards,
 * and the disable they ask for), then CONTROL (the set for the pass, published by one store). The recorder follows in
 * SysTick and yields.
 *
 * THE DISABLE (553's rule, ebike_app.c:848-861, and plan 14 (b)):
 *   at once:      the lever, a trip or a stop of ISR0's (the sum check, 60 V, the overrun), the Idc stop, the drive lost,
 *                 the 4th edge of an at-rest run
 *   two stages:   the speed stop and the voltage check: the references 0 with the loop on (stage 1); the disable on a
 *                 reading over 2 A or a rising speed for 20 ms, or at rest (stage 2: loop_guard.c)
 *   a normal end: the references 0 with the loop on until at rest (553: the drive stays on at demand 0 while it turns)
 */
#include "main.h"
#include "diag.h"
#include "motor.h"
#include "ebike_app.h"
#include "systick.h"
#include "hall_count.h"
#include "phase_trip.h"
#include "loop_act_hook.h"
#include "loop_stand.h"
#include "loop_guard.h"
#include "adc.h"                        // VADC_VDC_RESULT_REG (the 60 V check)
#include "loop_hook.h"                  // loop_obs (recipe 8's frame; 573 fills it from the acting pass)
#include <stddef.h>                     // offsetof (act_keep's check)

extern hall_count_t hall_count;        // motor.c (as loop_hook.c)
extern phase_trip_t phase_trip;        // motor.c

volatile uint8_t act_pub;
act_set_t act_set[2];
loop_act_state_t act_s;
act_isr_t act_isr;
act_keep_t act_keep __attribute__((section(".act_keep")));     // NOLOAD (linker.ld): a reset leaves it

// ---- ISR0's flash part (called from CCU80_0_IRQHandler, loop_act_isr0.h; the hub's re-ruling (alpha) of 2026-12-13)

// a pass cycle: the latch read and released (569's protocol, the reader moved to ISR0), the pass on the published set,
// the two turns written, the sum check and the 60 V check. The answer: the cause of a stop (ISR0 stops at once), or 0
uint8_t act_isr0_pass(void)
{
    act_isr_t *A = &act_isr;
    const act_set_t *P = &act_set[act_pub];
    loop_act_in_t in;
    in.iu = ((int32_t) diag_latch.raw[0] - (int32_t) ADC_Bias_Iu) << 3;
    in.iv = ((int32_t) diag_latch.raw[1] - (int32_t) ADC_Bias_Iv) << 3;
    in.iw = ((int32_t) diag_latch.raw[2] - (int32_t) ADC_Bias_Iw) << 3;
    in.ang_q16 = diag_latch.angle; in.lead_q16 = diag_latch.lead; in.duty = diag_latch.duty;
    __asm volatile ("" ::: "memory");   // the copy stays above the release
    diag_latch.state = DIAG_LATCH_WANTED;
    in.e_q8 = P->e_q8; in.e_valid = P->e_valid;
    loop_act_pass(&act_s, &P->k, &in, &A->last);
    A->passes++;
    if ((uint32_t) A->last.big_cnt > A->big_max) A->big_max = (uint32_t) A->last.big_cnt;
    if (A->last.vec_err) A->vec_err++;          // the CORDIC did not answer: ISR0 keeps turning the last duty and lead
    else { ui16_g_duty_cycle = A->last.duty_q8_8; ui16_lead_total_q8_8 = A->last.lead_q16; }
    // the sum check (12c; Stand A's 2 A + 8 % of the largest, 20 passes running): three-phase form only (sum_cnt -1 over
    // the switch). 8 % as x 1311 >> 14 (0.0800): no divide in ISR0
    int32_t s = A->last.sum_cnt;
    if (s > A->sum_max) { A->sum_max = s; A->sum_duty = A->last.duty_q8_8; }     // recipe 8 (act_publish takes it)
    if ((s >= 0) && (s > ACT_SUM_FLOOR_CNT + ((A->last.big_cnt * 1311) >> 14))) { if (A->sum_n < 255u) A->sum_n++; }
    else A->sum_n = 0u;
    // the 60 V check (12h, 13c M-11): the bus result >> 2 at 704 or over, the drive on
    uint32_t v = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW, VADC_VDC_RESULT_REG) & 0x0FFFu) >> 2;
    if (A->sum_n >= ACT_SUM_PASSES) { A->sum_fires++; return ACT_CAUSE_SUM; }
    if (v >= ACT_V60_RAW) { A->v60_fires++; return ACT_CAUSE_V60; }
    return 0u;
}

void act_isr0_freeze(void)
{
    act_isr.held = act_isr.last; act_isr.held_s = act_s; act_isr.held_taken = 1u;
}

// what the main loop leaves for act_ms (ebike_app.c, under DIAG_ACT): the periodic frame's rx[4], rx[5] and its count,
// and 553's own "the throttle asks" (ui8_adc_throttle_assist)
volatile uint8_t act_rx4, act_rx5, act_frames, act_throttle;

#define ACT_REST_MS         50u         // no hall edge for this long: at rest (the PLL's own timeout, motor.c:82)
act_rec_t act_rec;
static loop_par_t act_par;

typedef struct {                        // recipe 8's sums between two publishes (SysTick alone)
    int32_t s[5];                       // id, iq (mA), vd, vq (mV), the speed (erps x 16)
    uint32_t n;                         // the ms summed (the drive on)
    uint32_t v_max;                     // the bus result >> 2, the largest (the 60 V check's counts)
} act_acc_t;
static act_acc_t act_acc;

static uint32_t act_keep_sum(const act_keep_t *k)
{
    const uint32_t *w = (const uint32_t *) k;
    uint32_t c = 0x4B454550u;
    for (uint32_t i = 0; i < offsetof(act_keep_t, check) / 4u; i++) c = (c ^ w[i]) * 0x01000193u + i;
    return c;
}
static uint32_t act_keep_ok(void) { return (act_keep.magic == ACT_KEEP_MAGIC) && (act_keep.check == act_keep_sum(&act_keep)); }

static void act_keep_write(void)
{
    act_keep_t *k = &act_keep;
    const stand_t *st = &act_rec.st;
    k->magic = ACT_KEEP_MAGIC; k->ms = ui32_ms_counter;
    k->overruns = act_isr.overruns; k->sum_fires = act_isr.sum_fires; k->v60_fires = act_isr.v60_fires;
    k->stale = act_isr.stale; k->vec_err = act_isr.vec_err;
    k->runs = st->runs; k->refusals = st->refusals; k->entry_max = act_isr.entry_max; k->end_max = act_isr.end_max;
    k->running = st->running; k->level = st->level; k->step = st->step; k->end_cause = st->end_cause;
    k->end_level = st->end_level; k->end_step = st->end_step; k->guard_kind = act_rec.guard_kind;
    k->stage2_by = act_rec.stage2_by; k->resets = 0u; k->isr_cause = act_isr.cause; k->pad[0] = 0u; k->pad[1] = 0u;
    k->check = act_keep_sum(k);
}

static inline int32_t act_e_q8(void) { return (int32_t) ((pll_get_velocity() * 3913u) >> 10); }   // as loop_hook.c

void act_boot(void)
{
    // a reset met: the last power-on's block kept (its count of resets raised), until this power-on's first run
    if (act_keep_ok() && (act_keep.resets < 255u)) { act_keep.resets++; act_keep.check = act_keep_sum(&act_keep); }
    loop_par_nominal(&act_par);
    loop_act_set_init(&act_set[0].k, &act_par);
    loop_act_set_init(&act_set[1].k, &act_par);
    stand_init(&act_rec.st, &STAND_TABLE);
    act_isr.sum_max = -1;
    vcheck_start(&act_rec.vc);
}

uint8_t act_drive(void) { return act_rec.st.drive && !act_isr.cause; }
uint8_t act_at_rest(void) { return act_rec.at_rest; }

static void act_disable(void)
{
    motor_disable_pwm();
    ui8_motor_enabled = 0;
}

void act_ms(void)
{
    act_rec_t *R = &act_rec;
    stand_t *st = &R->st;
    const int32_t e = act_e_q8();
    // ---- PROTECT: the inputs, the run engine, the guards, the disable they ask for
    uint8_t in_now = hall_count.in;
    if (in_now != R->hall_in) { R->hall_in = in_now; R->rest_ms = 0u; }
    else if (R->rest_ms < 0xFFFFu) R->rest_ms++;
    R->at_rest = (R->rest_ms >= ACT_REST_MS);
    const uint8_t on = ui8_motor_enabled;

    // the guards' stops this ms (their kind kept for the answer)
    uint8_t guard = 0u;
    if (act_isr.cause || fault_phase_current_peak || fault_idc_fast || phase_trip_hold) guard = ACT_GUARD_AT_ONCE;
    else if (on && st->running && vcheck_ms(&R->vc, &act_par, e, &act_isr.last, act_s.hold)) guard = ACT_GUARD_VCHECK;
    if (guard && !R->guard_kind) R->guard_kind = guard;

    stand_in_t in;
    uint8_t f = act_frames, rx5 = act_rx5;
    in.frame_new = (uint8_t) (f != R->frames_seen); R->frames_seen = f;
    in.level = act_rx4;
    in.assist_on = (uint8_t) ((rx5 >> 2) & 1u);
    in.throttle_on = (uint8_t) ((rx5 >> 5) & 1u);
    in.walk = (uint8_t) ((rx5 >> 1) & 1u);
    in.startup = (uint8_t) ((rx5 >> 4) & 1u);
    in.throttle = (uint8_t) (act_throttle != 0u);
    in.lever = (uint8_t) (ui8_brake_state != 0u);
    in.at_rest = R->at_rest;
    in.motor_on = on;
    in.guard = (uint8_t) (guard != 0u);
    uint16_t er = (uint16_t) (act_isr.edges - R->edges_run0);
    in.edges = er;
    in.e_q8 = e;
    uint8_t was = st->running;
    stand_ms(st, &in);
    if (!was && st->running) {
        // a run's start (the drive is off: ISR0 writes nothing of act_isr now): its guards and records fresh
        act_isr.cause = 0u; R->guard_kind = 0u; R->stage2_by = 0u; R->stage2_ms = 0u; R->sg.on = 0u;
        act_keep.isr_cause_k = 0xFF00u;
        R->edges_run0 = act_isr.edges; vcheck_start(&R->vc);
    }
    if (was && !st->running) R->isr_cause = act_isr.cause;

    // the disable
    if (!st->drive && ui8_motor_enabled) {
        uint8_t c = st->end_cause;
        uint8_t two = (c == STAND_END_SPEED) || ((c == STAND_END_GUARD) && (R->guard_kind == ACT_GUARD_VCHECK));
        uint8_t at_once = (c == STAND_END_LEVER) || ((c == STAND_END_GUARD) && (R->guard_kind == ACT_GUARD_AT_ONCE))
                       || (c == STAND_END_DRIVE_LOST) || (c == STAND_END_EDGE4);
        if (two) {
            if (!R->sg.on) stage_start(&R->sg, e);
            uint32_t big = act_isr.big_max; act_isr.big_max = 0u;   // the ms's largest |reading|, counts (200 an amp)
            if (stage_ms(&R->sg, (int32_t) big * 5, e, R->at_rest)) {
                R->stage2_by = R->at_rest ? 2u : 1u; R->stage2_ms = R->sg.ms;
                act_disable();
            }
        } else if (at_once || R->at_rest) act_disable();
    }

    // ---- CONTROL: the set for the pass (the inactive copy, then one store), the planted lower_by
    act_set_t *P = &act_set[act_pub ^ 1u];
    int32_t vbus = (int32_t) ui16_adc_voltage * BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;     // mV
    loop_act_set_ms(&P->k, (uint32_t) act_par.frame_q16 + st->frame_off_q16, st->id_ma, st->iq_ma, st->cap_erps,
                    st->at_rest_step, e, vbus);
    P->e_q8 = e;
    P->e_valid = (uint8_t) (act_isr.edges >= ACT_E_VALID_EDGES);
    act_pub ^= 1u;
    if (st->lower_by && !R->lowered) { R->lower_by_saved = phase_trip.lower_by; phase_trip.lower_by = st->lower_by; R->lowered = 1u; }
    else if (!st->lower_by && R->lowered) { phase_trip.lower_by = R->lower_by_saved; R->lowered = 0u; }

    // ---- OBSERVE: recipe 8's sums (the drive on), the bus's largest; what a reset leaves (once a run has started)
    if (on) {
        const loop_act_out_t *o = &act_isr.last;
        act_acc.s[0] += o->id_ma; act_acc.s[1] += o->iq_ma; act_acc.s[2] += o->vd_mv; act_acc.s[3] += o->vq_mv;
        act_acc.s[4] += e >> 4; act_acc.n++;
    }
    uint32_t v = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW, VADC_VDC_RESULT_REG) & 0x0FFFu) >> 2;
    if (v > act_acc.v_max) act_acc.v_max = v;
    R->vbus_mv = vbus;
    if (st->runs) act_keep_write();
}

static int16_t act_s16(int32_t x) { return (int16_t) ((x > 32767) ? 32767 : (x < -32768) ? -32768 : x); }
static int16_t act_mean(int32_t s, uint32_t n) { return n ? act_s16(s / (int32_t) n) : 0; }

// recipe 8's frame in 573 (the same 30 bytes, ids 22-37, read by 573's meanings: decode.py, the contract's dated
// section): the means since the last publish, the run's numbers, the largest sum and its duty, the stops
void act_publish(void)
{
    loop_obs_t *O = &loop_obs;
    const stand_t *st = &act_rec.st;
    const loop_act_set_t *k = &act_set[act_pub].k;
    uint32_t n = act_acc.n;
    O->id = act_mean(act_acc.s[0], n); O->iq = act_mean(act_acc.s[1], n);
    O->rd = act_s16(act_rec.vc.res_mv); O->rq = act_s16(act_rec.vc.lim_mv);
    O->vd = act_mean(act_acc.s[2], n); O->vq = act_mean(act_acc.s[3], n); O->pll = act_mean(act_acc.s[4], n);
    O->six = (uint16_t) (st->level | (st->step << 8));
    O->gref = (uint16_t) act_s16(k->iq_ref_ma);
    O->gfac = (uint16_t) act_s16(k->id_ref_ma);
    O->cap = (uint16_t) (st->cap_erps * 16u);
    O->bus = (uint16_t) ((act_rec.vbus_mv > 65535) ? 65535 : (act_rec.vbus_mv < 0) ? 0 : act_rec.vbus_mv);
    O->floor = (uint16_t) act_acc.v_max;
    int32_t sm = act_isr.sum_max; act_isr.sum_max = -1; uint32_t du = act_isr.sum_duty;     // (ISR0 may add one pass after)
    O->sum = (uint16_t) ((sm < 0) ? 0 : (sm > 65535) ? 65535 : sm); O->duty = (uint8_t) (du >> 8);
    O->stop = (uint8_t) ((act_isr.cause & 3u) | ((act_rec.guard_kind & 3u) << 2) | ((st->running & 1u) << 4)
                         | ((act_rec.vc.fired & 1u) << 5) | ((act_rec.stage2_by & 3u) << 6));
    for (uint32_t i = 0; i < 5u; i++) act_acc.s[i] = 0;
    act_acc.n = 0u; act_acc.v_max = 0u;
}

// the saved ride record (diag.c, peak_count[0..5]; the loop images' own use of the peak counters, 557 on): what a
// power-off leaves of an acting power-on. decode.py names them for 573
void act_ride_words(uint32_t w[6])
{
    const stand_t *st = &act_rec.st;
    uint32_t ovr = (act_isr.overruns > 255u) ? 255u : act_isr.overruns;
    w[0] = st->runs | ((uint32_t) st->end_cause << 16) | ((uint32_t) st->end_level << 24);
    w[1] = st->end_step | ((uint32_t) act_rec.isr_cause << 8) | ((uint32_t) act_rec.guard_kind << 16) | ((uint32_t) act_rec.stage2_by << 24);
    w[2] = act_isr.entry_max | ((uint32_t) act_isr.end_max << 16);
    w[3] = act_isr.sum_fires | (ovr << 24);
    w[4] = act_isr.v60_fires;
    w[5] = (uint32_t) act_rec.vc.res_max_mv;
}
