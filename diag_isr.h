// SPDX-License-Identifier: GPL-3.0-only
/*
 * Diagnostics round 1 — the capture hook of ISR1 and the ISR-only state it uses.
 * Included by motor.c only. Nothing in here is read by the drive.
 * Also: the per-cycle phase-current peak-hold (diag_peak.h), observe only.
 */
#ifndef DIAG_ISR_H_
#define DIAG_ISR_H_

#include "diag.h"

#if DIAG_BUILD
#include "diag_peak.h"
#include "diag_trig.h"
extern diag_rec_t diag_buf[DIAG_ISR_SAMPLES];                // M33: 1 record in reg-rel (diag.h)
extern volatile uint8_t  diag_isr_mode;
extern volatile uint8_t  diag_isr_decimation;
extern volatile uint8_t  diag_isr_dec_cnt;
extern volatile uint16_t diag_isr_idx;
extern volatile uint16_t diag_isr_duty_start;
extern volatile uint16_t diag_isr_duty_end;
extern volatile uint8_t  diag_isr0_duty;                    // written by ISR0 every cycle: the duty step it used
extern uint16_t diag_isr_lead[DIAG_ISR_LEAD_SAMPLES];       // lead at every 64th record of the running capture

// ring capture (trigger 4) and delayed start (trigger 2 with a delay), set by diag.c when arming
extern volatile uint8_t  diag_isr_wrapped;                  // the ring went round at least once
extern volatile uint16_t diag_isr_after;                    // records stored after the release trigger
extern uint16_t diag_isr_post;                              // records wanted after it
extern uint32_t diag_isr_delay_cycles;                      // PWM cycles between the motor start and record 0
extern uint32_t diag_isr_delay_cnt;
extern uint8_t  diag_isr_release_drop, diag_isr_release_min_duty;
extern diag_release_t diag_isr_release;
// phase-current peak-hold and counters (observe only). ISR1 only tests; a sample that is
// not quiet goes into this ring and the update runs in PendSV (diag.c).
extern diag_peak_t diag_peak;
extern volatile diag_peak_slot_t diag_peak_ring[DIAG_PEAK_RING];

void diag_isr_transient(uint8_t mode, uint16_t I1, uint16_t I2, uint16_t I3);  // diag.c

extern bool motor_just_starting;
extern uint8_t ui8_curr_hall_pattern;
// (ui16_angle_for_id_prev_q8_8: motor.h, a member of motor_isr since M11)

// called in ISR1 right after the three raw current reads; the idle path is one
// byte load and one branch
__attribute__((always_inline)) static inline void diag_isr_store(uint16_t I1, uint16_t I2, uint16_t I3)
{
    uint8_t mode = diag_isr_mode;
    if (mode == DIAG_ISR_OFF) return;
    if (mode >= DIAG_ISR_START_DELAY) {
        // the triggers for transients (delayed start, ring around a throttle release):
        // ordinary flash code, so that the interrupt code in RAM stays small
        diag_isr_transient(mode, I1, I2, I3);
        return;
    }
    if (mode != DIAG_ISR_RECORDING) {
        // trigger 2. ebike_app.c sets ui8_motor_enabled = 1 a few instructions BEFORE
        // motor_enable_pwm() sets motor_just_starting, so one cycle with "enabled and not
        // starting" is not proof that ISR0 has done its start handling. Recording begins
        // at the SECOND consecutive ISR1 with the drive enabled and motor_just_starting
        // cleared: by then ISR0 has run its start handling, record 0 has no stale angle.
        if (!ui8_motor_enabled || motor_just_starting) {
            diag_isr_mode = DIAG_ISR_WAIT_START;
            return;
        }
        if (mode == DIAG_ISR_WAIT_START) {
            diag_isr_mode = DIAG_ISR_START_SEEN;
            return;
        }
        uint32_t delay = diag_isr_delay_cycles;
        if (delay) {                                // the window begins a set time after the start
            diag_isr_delay_cnt = delay;
            diag_isr_mode = DIAG_ISR_START_DELAY;
            return;
        }
        diag_isr_mode = DIAG_ISR_RECORDING;
        diag_isr_dec_cnt = 0;
    }
    uint8_t cnt = diag_isr_dec_cnt;
    if (cnt) {
        diag_isr_dec_cnt = cnt - 1u;
        return;
    }
    diag_isr_dec_cnt = diag_isr_decimation - 1u;
    uint16_t idx = diag_isr_idx;
    if (idx == 0u) diag_isr_duty_start = ui16_g_duty_cycle;
    if ((idx & (DIAG_LEAD_EVERY - 1u)) == 0u) diag_isr_lead[idx / DIAG_LEAD_EVERY] = ui16_lead_total_q8_8;
    diag_rec_t *r = &diag_buf[idx];
    // v2: the duty step of this cycle's ISR0 in the 8 spare bits (layout: diag_analysis.h)
    uint16_t duty = diag_isr0_duty;
    r->i1_hall = (uint16_t) (I1 | ((uint16_t) ui8_curr_hall_pattern << 12) | ((duty & 0x80u) << 8));
    r->i2_en = (uint16_t) (I2 | ((uint16_t) (ui8_motor_enabled & 1u) << 12) | ((duty & 0x70u) << 9));
    r->i3 = (uint16_t) (I3 | ((duty & 0x0Fu) << 12));
    r->angle = ui16_angle_for_id_prev_q8_8;
    idx++;
    diag_isr_idx = idx;
    if (idx >= DIAG_ISR_SAMPLES) {                  // M33: 1 in reg-rel: one record, then off
        diag_isr_duty_end = ui16_g_duty_cycle;
        diag_isr_mode = DIAG_ISR_OFF;
    }
}

// called in ISR1 after the capture hook, every cycle. Straight-line, no call, no loop:
// three window compares; a sample that is not quiet is counted and, while the budget of
// this millisecond lasts (diag_peak_admit), its raw values go into the ring and PendSV
// is pended. The peaks and counters are updated in PendSV, which both PWM interrupts
// preempt. Observe only - but for the rail latch (diag.h), which the regulators read.
__attribute__((always_inline)) static inline void diag_isr_peak(uint16_t I1, uint16_t I2, uint16_t I3)
{
    // THE DRIVE DEPENDS ON THIS TEST TOO: the rail latch below it is what the regulators read, so a sample at a rail must
    // never be quiet, whatever the windows (diag_peak_window; tools/diag/rail_quiet_test.c proves it for every zero level)
    if (DIAG_PEAK_QUIET(&diag_peak, I1, I2, I3)) return;
#if DIAG_RAIL_LATCH
    if ((DIAG_AT_RAIL(I1) || DIAG_AT_RAIL(I2) || DIAG_AT_RAIL(I3)) && ui8_motor_enabled) rail_n++;     // (a quiet sample is at no rail)
#endif
    if (!diag_peak_admit(&diag_peak)) return;
    uint32_t tick = ui32_pwm_ticks;
    volatile diag_peak_slot_t *s = &diag_peak_ring[tick & (DIAG_PEAK_RING - 1u)];
    s->raw[0] = I1;
    s->raw[1] = I2;
    s->raw[2] = I3;
    s->tick = tick;
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}

// FOC shadow (foc_shadow.h): called in ISR1 after the peak-hold, every cycle. One byte
// test; when the 1 kHz consumer wants a sample (once per millisecond, never with the
// shadow switched off) the three readings, the stored angle, the lead and the duty step
// are copied. Straight-line, no call. Observe only.
extern volatile diag_latch_t diag_latch;
__attribute__((always_inline)) static inline void diag_isr_latch(uint16_t I1, uint16_t I2, uint16_t I3)
{
    volatile diag_latch_t *l = &diag_latch;
    if (l->state != DIAG_LATCH_WANTED) return;
    l->raw[0] = I1;
    l->raw[1] = I2;
    l->raw[2] = I3;
    l->angle = ui16_angle_for_id_prev_q8_8;
    l->lead = ui16_lead_total_q8_8;
    l->duty = diag_isr0_duty;
    l->state = DIAG_LATCH_FULL;
}

#endif /* DIAG_BUILD */
#endif /* DIAG_ISR_H_ */
