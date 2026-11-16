/*
 * Diagnostics round 1 — the capture hook of ISR1 and the ISR-only state it uses.
 * Included by motor.c only.
 */
#ifndef DIAG_ISR_H_
#define DIAG_ISR_H_

#include "diag.h"

#if DIAG_BUILD
extern diag_rec_t diag_buf[DIAG_SAMPLES];
extern volatile uint8_t  diag_isr_mode;
extern volatile uint8_t  diag_isr_decimation;
extern volatile uint8_t  diag_isr_dec_cnt;
extern volatile uint16_t diag_isr_idx;
extern volatile uint16_t diag_isr_duty_start;
extern volatile uint16_t diag_isr_duty_end;

extern bool motor_just_starting;
extern uint8_t ui8_curr_hall_pattern;
extern uint16_t ui16_angle_for_id_prev_q8_8;

// called in ISR1 right after the three raw current reads; the idle path is one
// byte load and one branch
__attribute__((always_inline)) static inline void diag_isr_store(uint16_t I1, uint16_t I2, uint16_t I3)
{
    uint8_t mode = diag_isr_mode;
    if (mode == DIAG_ISR_OFF) return;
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
    diag_rec_t *r = &diag_buf[idx];
    r->i1_hall = (uint16_t) (I1 | ((uint16_t) ui8_curr_hall_pattern << 12));
    r->i2_en = (uint16_t) (I2 | ((uint16_t) (ui8_motor_enabled & 1u) << 12));
    r->i3 = I3;
    r->angle = ui16_angle_for_id_prev_q8_8;
    idx++;
    diag_isr_idx = idx;
    if (idx >= DIAG_SAMPLES) {
        diag_isr_duty_end = ui16_g_duty_cycle;
        diag_isr_mode = DIAG_ISR_OFF;
    }
}

#endif /* DIAG_BUILD */
#endif /* DIAG_ISR_H_ */
