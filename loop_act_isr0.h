// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_act_isr0.h - ISR0's part of the acting image (573), always inline in CCU80_0_IRQHandler (motor.c includes it under
 * DIAG_ACT alone). loop_act_hook.h has who writes what. The RAM code here is the cadence, the stop and H-3's latches; a
 * pass cycle's body (act_isr0_pass) and the frozen set's copy (act_isr0_freeze) run from FLASH (loop_act_hook.c), as the
 * pass does (the hub's re-ruling (alpha) of 2026-12-13: RAM is 573's tighter limit)
 *   act_isr0_entry   first in ISR0: H-3's entry latch (how far ISR1 ran into this cycle)
 *   act_isr0         after the angle is published, before the SVM index: the cadence, then a pass cycle's body, its stop
 *   act_isr0_end     last in ISR0: H-3's end latch and the overrun check, in a pass cycle only
 * Every stop here is a fault answer: motor_disable_pwm (553's, untouched) at once, its cause kept (the first since the enable).
 */
#ifndef LOOP_ACT_ISR0_H_
#define LOOP_ACT_ISR0_H_

#include "loop_act_hook.h"

static uint8_t act_pass_cycle;          // this cycle ran a pass (the end latch reads it)

static __RAM_FUNC __attribute__((always_inline)) inline void act_isr0_stop(uint8_t cause)
{
    motor_disable_pwm();
    ui8_motor_enabled = 0;
    if (!act_isr.cause) { act_isr.cause = cause; act_keep.isr_cause_k = (uint16_t) (cause | ((uint8_t) ~cause << 8)); }
}

static __RAM_FUNC __attribute__((always_inline)) inline void act_isr0_entry(void)
{
    uint16_t t = (uint16_t) XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    if (t > act_isr.entry_max) act_isr.entry_max = t;
}

static __RAM_FUNC __attribute__((always_inline)) inline void act_isr0(uint32_t hall_event)
{
    act_isr_t *A = &act_isr;
    act_pass_cycle = 0u;
    if (!ui8_motor_enabled) {
        // the drive off: the pass's last set frozen once (13d), the cadence reset
        if (A->was_on && !A->held_taken) act_isr0_freeze();
        A->was_on = 0u; A->div = 0u; A->moved = 0u;
        return;
    }
    if (!A->was_on) {
        // the enable: the pass's state 0 (10c M4a: no preset), a fresh set asked of ISR1
        A->was_on = 1u; A->held_taken = 0u; A->cause = 0u; A->sum_n = 0u; A->edges = 0u; A->overrun_run = 0u;
        loop_act_start(&act_s);
        diag_latch.state = DIAG_LATCH_WANTED;
    }
    if (hall_event && (A->edges < 0xFFFFu)) A->edges++;
    if (++A->div < ACT_PASS_EVERY) return;
    if (hall_event || (diag_latch.state != DIAG_LATCH_FULL)) {
        // no pass in a hall-event cycle (12a): moved to the next cycle, at most twice; then skipped, a stale set (M-1)
        if (++A->moved > ACT_MOVES_MAX) { A->div = 0u; A->moved = 0u; A->stale++; }
        return;
    }
    A->div = 0u; A->moved = 0u; act_pass_cycle = 1u;
    uint8_t c = act_isr0_pass();        // FLASH: the latch, the pass, the two turns, the sum check, the 60 V check
    if (c) act_isr0_stop(c);            // RAM: the fault answer at once, in this cycle
}

static __RAM_FUNC __attribute__((always_inline)) inline void act_isr0_end(void)
{
    if (!act_pass_cycle) return;
    // H-3: a pass cycle that ends after the ADC trigger (1,679 counting up) is an overrun; two pass cycles in a row: the
    // fault answer. The direction is read first: a turn at the top between the reads leaves the timer near 1,680 (counted)
    uint32_t down = (XMC_CCU8_SLICE_GetCountingDir(PWM_IRQ_TIMER_HW) == XMC_CCU8_SLICE_TIMER_COUNT_DIR_DOWN);
    uint16_t t = (uint16_t) XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    uint16_t e = down ? 0xFFFFu : t;
    if (e > act_isr.end_max) act_isr.end_max = e;
    if (down || (t >= ACT_ADC_TRIG)) {
        act_isr.overruns++;
        if (++act_isr.overrun_run >= 2u) act_isr0_stop(ACT_CAUSE_OVERRUN);
    } else act_isr.overrun_run = 0u;
}

#endif
