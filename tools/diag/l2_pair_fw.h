// SPDX-License-Identifier: GPL-3.0-only
// M42 (critic round 8): the L2 header's pass means made BY THE FIRMWARE'S OWN LINES, for store_test_l2 part 4. The
// Makefile extracts them (not re-typed): ISR1's phase currents, Clarke and the windowed Park sum (motor.c), the pass's
// mean (systick.c tq_lim's caller: i32_id_sum >> 6) and the trim's turn by delta and eps (systick.c lead_trim_prepare:
// lead_trim_obs.id_corr / iq_corr, the values the record's event header keeps as id_mean / iq_mean).
#ifndef L2_PAIR_FW_H_
#define L2_PAIR_FW_H_

#include <stdint.h>

#define __RAM_FUNC
#define MOTOR_DEBUG_STORES 0
#include "l2pair_defs.inc"          // DIV_3, SCALE_DIV_3, DIV_SQRT3_Q14, SIN_TABLE_SIZE, ANGLE_TO_INDEX_SHIFT (motor.c),
                                    // ID_IQ_COUNTER (motor.h), LEAD_TRIM_COS/SIN_DELTA_Q15, _EPS_MUL, _EPS_SHIFT
                                    // (lead_trim.h), clamp32 (systick.c)
#include "sin_table_extract.inc"    // sin_table (motor.c)
#include "park_extract.inc"         // mult_q15, park_transform_q15 (motor.c)

typedef struct { int16_t id_corr, iq_corr, eps_q15; } fw_obs_t;     // the three lead_trim_obs fields the turn writes

static int32_t i32_id_sum, i32_iq_sum;
static uint8_t ui8_id_iq_counter;

// the pass reloads the window (systick.c: ui8_id_iq_counter = ID_IQ_COUNTER after taking the sums)
static void fw_window_open(void)
{
    i32_id_sum = 0;
    i32_iq_sum = 0;
    ui8_id_iq_counter = ID_IQ_COUNTER;
}

// one ISR1: the three 12-bit readings, the angle ISR0 published for this period, the bias and the offset
static void fw_isr1(uint16_t I1, uint16_t I2, uint16_t I3, uint16_t ui16_angle_for_id_prev_q8_8,
                    uint16_t ADC_Bias_Iu, uint16_t ADC_Bias_Iv, uint16_t ADC_Bias_Iw, uint8_t cordic_offset)
{
    int32_t i32_raw_Iu = (int32_t) I1, i32_raw_Iv = (int32_t) I2, i32_raw_Iw = (int32_t) I3;
#include "l2pair_clarke.inc"
    int32_t I_Alpha_1Q31;
    int32_t I_Beta_1Q31;
#include "l2pair_ab.inc"
    if (ui8_id_iq_counter) {
#include "l2pair_sum.inc"
    }
}

// the pass after the window: the means (>> 6), then the trim's turn (the pass's velocity: pll_velocity_used)
static void fw_pass(int32_t velocity, fw_obs_t *o)
{
    int32_t Id_filt = 0;
    int32_t Iq_filt = 0;
#include "l2pair_mean.inc"
    int32_t *id = &Id_filt, *iq = &Iq_filt;
#include "l2pair_turn.inc"
}

#endif /* L2_PAIR_FW_H_ */
