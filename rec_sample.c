// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: the 200 Hz pass's side of a card (rec_sample.h has the rules and the border). Linked into
 * VARIANT=reg-rel-tqrec alone (509, 537); tools/diag/rec_card_test.c runs this file on the host.
 */
#ifdef DIAG_HOST
#include "rec_signals_host.h"   // the signals, the test's own
#else
#include "main.h"
#include "diag.h"
#include "motor.h"
#include "ebike_app.h"
#include "systick.h"
#include "lead_trim.h"
extern uint16_t ui16_motor_speed_erps, ui16_adc_pedal_torque_delta, ui16_wheel_speed_x10;      // ebike_app.c
extern uint16_t ui16_battery_voltage_filtered_x1000;
extern uint8_t ui8_throttle_adc_in, ui8_pedal_cadence_RPM, ui8_duty_cycle_target, ui8_riding_mode_parameter;
extern volatile uint32_t ui32_ms_counter;
#if DIAG_LOOP
#include "loop_hook.h"          // L1: loop_obs, recipe 8's frame (catalogue version 4, level 3)
#endif
#endif
#define REC_COPY_FRAMES
#include "rec_catalogue.h"
#include "rec_ring.h"
#include "rec_sample.h"

rec_trig_t rec_trig;

// by the signal's id (kind 0: no such signal)
static const volatile void *const rec_sig_at[] = {
#define X(id, sig, width, sgn) [id] = sig,
    REC_SIGNALS(X)
#undef X
};
static const uint8_t rec_sig_kind[] = {
#define X(id, sig, width, sgn) [id] = (uint8_t) (REC_K_KNOWN | ((width) == 2 ? REC_K_WIDE : 0u) | ((sgn) ? REC_K_SIGNED : 0u) \
                                                 | (((id) == REC_SIG_DIAG_STANDSTILL) ? REC_K_STOP : 0u)),
    REC_SIGNALS(X)
#undef X
};

uint32_t rec_sig_known(uint32_t id) { return (id < sizeof rec_sig_kind) && rec_sig_kind[id]; }

void rec_trig_set(const uint8_t *p)
{
    rec_trig_t *t = &rec_trig;
    uint32_t level = p[10] | ((uint32_t) p[11] << 8), kind = rec_sig_kind[p[8]];
    t->on = 0;
    REC_FENCE();
    t->sig = (kind & REC_K_STOP) ? &t->still : rec_sig_at[p[8]];
    t->cmp = p[9] & 7u;
    uint32_t arming = (p[9] >> 3) & 3u;
    t->kind = (uint8_t) (kind | ((arming == REC_ARM_AFTER_STOP) ? REC_K_STOP | REC_K_AFTER_STOP : 0u));
    t->bias = ((kind & REC_K_SIGNED) && (t->cmp != REC_CMP_AND)) ? 0x8000u : 0u;
    t->level = level ^ t->bias;
    t->hold = p[12];
    t->arm_t = (uint16_t) (arming ? p[13] * 20u : 0u);      // 0.1 s = 20 passes
    if ((arming == REC_ARM_AFTER_STOP) && !t->arm_t) t->arm_t = 1u;         // (still at the previous pass)
    t->arm_n = t->arm_t;
    t->run = 0;
    REC_FENCE();
    t->on = REC_TRIG_WAITS;
}

// one pass of a waiting card. armed: as of the pass before (a standstill ends in the pass the drive is enabled, and that
// pass is the trigger of a start card). Cheap on purpose: it runs in SysTick (tqrec_cost.py has the bound)
void rec_pass(void)
{
    rec_trig_t *t = &rec_trig;
    uint32_t kind = t->kind, x, level = t->level, cmp = t->cmp, left = t->arm_n, still = 0, cond, run;
    if (kind & REC_K_STOP) {
        still = DIAG_STANDSTILL();
        t->still = (uint8_t) still;
    }
    if (kind & REC_K_WIDE) x = *(const uint16_t *) t->sig ^ (uint32_t) t->bias;
    else x = *(const uint8_t *) t->sig;
    if (cmp == REC_CMP_GT) cond = (x > level);
    else if (cmp == REC_CMP_LT) cond = (x < level);
    else if (cmp == REC_CMP_NE) cond = x ^ level;
    else cond = x & level;
    if (kind & REC_K_AFTER_STOP) {
        if (!still) t->arm_n = t->arm_t;
        else if (left) t->arm_n = (uint16_t) (left - 1u);
    } else if (left) {
        t->arm_n = (uint16_t) (cond ? t->arm_t : left - 1u);
    }
    run = t->run;
    if (!cond || left) {            // (a running hold is armed: after a false for good, and arming 2 has none)
        t->run = 0;
        return;
    }
    if (!run) {
        t->at = rec_ring_now();
        t->at_ms = ui32_ms_counter;
    }
    if (run >= t->hold) t->on = REC_TRIG_FIRED;
    else t->run = (uint8_t) (run + 1u);
}

static struct { uint8_t recipe, period, left; } rec_smp;      // left: the passes to the next frame (0, 1: this one)

void rec_frame_set(uint32_t recipe, uint32_t period)
{
    rec_smp.recipe = (uint8_t) recipe;
    rec_smp.period = (uint8_t) period;
    rec_smp.left = 0;
}

#if DIAG_LOOP
// L1 (contract 10.5): the 200 Hz pass publishes loop_obs unless this is true: a recipe-8 card takes frames and the next ms
// puts none (rec_frame below: left over 1). So each frame holds the values since the card's last frame, at any period
uint32_t rec_frame_loop_skip(void)
{
    return (tqrec.on == REC_RING_FRAMES) && (rec_smp.recipe == 8u) && (rec_smp.left > 1u);
}
#endif

void rec_frame(void)
{
    uint32_t left = rec_smp.left;
    if (left > 1u) {
        rec_smp.left = (uint8_t) (left - 1u);
        return;
    }
    rec_smp.left = rec_smp.period;
    if (!rec_ring_room()) return;
    rec_copy_frame(rec_smp.recipe, rec_ring_slot());
    rec_ring_put();
}
