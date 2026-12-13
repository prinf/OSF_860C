// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_act.h - the ACTING current loop's pass (L2, image 573, STAND-ONLY). ONE C for the firmware (ISR0, every 4th PWM
 * cycle, never in a hall-event cycle) and the desk (tools/foc_host). Design: ebike-docs research/foc/
 * l2-acting-plan-2026-12-13.md sections 0-2, 9b, 10-13 (where they differ the later one rules).
 *
 * CONVENTIONS: loop_fast.c's (the shadow's, held by loop_fast_test to replay.c's doubles):
 *   currents   -5 mA a 15-bit count (200 counts an amp); the readings as diag_latch has them, the bias off ((raw - bias) << 3)
 *   Clarke     three phases under the switch (the mean cancels); over it the phase motor.c's ui8_LUT_SECTOR_CASE leaves out
 *              at the SVM index (the latch's angle + lead) is rebuilt from the other two. The switch reads the LATCH's duty
 *              (13c M-2), with hysteresis (on over clarke2_on, off under clarke2_off: 180 / 176, 12c)
 *   Park       at the latch's angle + frame + speed x 26.25 us, on motor.c's sin_table, the index rounded
 *   voltage    mV in the Park's frame; the hand-over to ISR0 (9b items 3, 10, 11): duty q8.8 = the CORDIC's length x k_duty_q12 >> 12,
 *              lead = the CORDIC's angle + dth (frame - a third of a turn, a 1 kHz number) + speed x 78.75 us (k_lag)
 *
 * BORDERS. This unit owns the two PI, the decoupling, the feed-forward and its bumpless start (10c M4b), the length's limit
 * and the hold, the sum check's reading. It reads no peripheral but the CORDIC (loop_act_vec: the MATH unit in the
 * firmware, a model on the host), divides nothing, keeps no counter of the guards (the caller's: loop_hook.c).
 *
 * WHO WRITES WHAT: loop_act_set_t is written at 1 kHz (SysTick) and read by the pass: each field one aligned word, one
 * store (10c M6d); a pass that reads a mixed set is harmless because each moves slowly (listed in loop_act.c).
 */
#ifndef LOOP_ACT_H_
#define LOOP_ACT_H_

#include <stdint.h>
#include "loop.h"

typedef struct {                // the 1 kHz part's numbers for the pass
    int32_t kp_q12;             // mV a mA x 4096
    int32_t ki_q12;             // mV a mA x 4096, a pass
    int32_t xlim_q12;           // each integrator within +-xlim, mV x 4096
    int32_t id_ref_ma;          // the d reference (0 in a ride image; a stand session's table)
    int32_t iq_ref_ma;          // the q command (loop_iq_step's: the fall, the floor)
    uint32_t vmax_cnt;          // the length's limit in the CORDIC's counts (the reach, or the stand's 32-step ceiling)
    int32_t k_duty_q12;         // duty q8.8 = length (counts) x k_duty >> 12 (about 12,400 at 48 V; the product under 3e8)
    uint32_t dth_q16;           // frame - a third of a turn, turns x 65536
    int32_t k_lag;              // speed x 78.75 us: q16 = e_q8 x k_lag >> 16 (loop_par_t's)
    int32_t k_ts;               // speed x 26.25 us (the sample): as k_lag
    uint32_t frame_q16;         // the Park's frame
    int32_t k_wl, k_wpsi;       // loop_par_t's (loop_fast.c's forms)
    uint8_t clarke2_on, clarke2_off;    // the switch, duty steps (180 / 176)
} loop_act_set_t;

typedef struct {                // the pass's own state: all of it cleared at an enable
    int32_t xd, xq;             // the integrators, mV x 4096
    int32_t wpsi_mv;            // the feed-forward last pass (0 until the speed is valid)
    uint8_t hold;               // the length was limited last pass: the integrators move only to unwind
    uint8_t clarke2;            // the switch's state
    uint8_t ff_on;              // the feed-forward is on (the speed valid since the enable)
    uint8_t spare;
} loop_act_state_t;

typedef struct {                // one set, as the latch has it (the bias off, << 3)
    int32_t iu, iv, iw;
    uint16_t ang_q16, lead_q16; // ISR0's angle and lead of the sampled cycle
    uint8_t duty;               // ISR0's duty step of the sampled cycle
    uint8_t e_valid;            // the PLL's speed is a speed (10 edges since its start), not the 0 it reads before
    int32_t e_q8;               // the PLL's speed, erps x 256
} loop_act_in_t;

typedef struct {
    int32_t id_ma, iq_ma, vd_mv, vq_mv;
    int32_t sum_cnt;            // |iu + iv + iw| (15-bit counts) in the three-phase form; -1 over the switch (not judged)
    int32_t big_cnt;            // the largest |phase| of the set (the sum check's 8 %)
    uint32_t len_cnt;           // the length after the limit, the CORDIC's counts
    uint16_t duty_q8_8;         // for ui16_g_duty_cycle
    uint16_t lead_q16;          // for ui16_lead_total_q8_8
    uint8_t clarke;             // 0 three phases; 1, 2, 3 motor.c's cases
    uint8_t vec_err;            // the CORDIC did not answer (the pass held its last output)
} loop_act_out_t;

#define LOOP_ACT_LEN_MIN    32u          // under this length (counts) the pass hands ISR0 length 0 (13c M-8)

// the CORDIC's vectoring: x + j y (mV, signed; X_USIGN shapes the result only) -> the length (counts, (K / 2) x |v|,
// the chip within ND 3 of the exact, the host's model rounded) and the angle (q16 turns);
// returns 0, or 1 when it did not answer (the firmware's bounded wait). x is never 0 (the pass nudges it to 1)
uint32_t loop_act_vec(int32_t x, int32_t y, uint32_t *len, uint32_t *ang_q16);

void loop_act_start(loop_act_state_t *s);       // at each enable: everything 0
// the pass: the set, the numbers, the state -> the outputs (out's duty / lead are what ISR0 is to turn; on vec_err the
// caller keeps the last ones)
void loop_act_pass(loop_act_state_t *s, const loop_act_set_t *k, const loop_act_in_t *in, loop_act_out_t *out);

#endif
