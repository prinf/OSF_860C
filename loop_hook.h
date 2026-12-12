// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_hook.h - the loop image's shadow (L1, image 557): the firmware's side of the loop (loop.h has the loop itself).
 * Design: ebike-docs research/foc/l1-loop-image-decisions-2026-12-12.md (D1-D3, P), its read
 * (fable-read-l1-decisions-2026-12-12.md: the pass every 16th cycle, the sum check in ISR1, the shortest and longest
 * pass), and specs/recording-cards-contract.md section 10 (loop_obs, recipe 8, the publish a ms before the frame).
 *
 * WHO WRITES WHAT (nothing here reaches the drive: the shadow acts on nothing):
 *   ISR1, every cycle      loop_isr.sum_max / sum_duty: the largest |sum of three readings| and the duty at it
 *   ISR1, every 16th cycle loop_isr's readings (the mean NOT taken off), ISR0's angle, lead and duty; due = 1
 *   ISR0's tail, when due  loop_isr0_pass (flash): loop_fast_shadow, the CORDIC's vectoring, loop_acc (drive enabled),
 *                          loop_ride (the pass's shortest / longest, the CORDIC's longest wait, cycles)
 *   SysTick, every ms      loop_tick_ms: the bus, the speed, the hall readings, the 1 kHz rules (loop_ms), their records
 *   SysTick, the 200 Hz pass  loop_publish: the means since the last publish into loop_obs, the sums cleared; every pass
 *                          but while a recipe-8 card takes frames and the next ms puts none (rec_frame_loop_skip). So a
 *                          frame (the next ms; recipe 8 copies loop_obs) holds the values since the card's last frame, and
 *                          no sum runs longer than 255 passes (1.275 s: 32 bits hold them)
 */
#ifndef LOOP_HOOK_H_
#define LOOP_HOOK_H_

#include <stdint.h>
#include "loop.h"

typedef struct {
    int16_t  iu, iv, iw;        // 0: the readings, 15-bit counts, the offsets off, the mean NOT off (ISR1, every 16th)
    uint16_t ang;               // 6: ISR0's angle of the sampled cycle (ui16_angle_for_id_prev_q8_8)
    uint16_t lead;              // 8: ISR0's lead in force (ui16_lead_total_q8_8)
    uint8_t  duty;              // 10: ISR0's duty step of the cycle (diag_isr0_duty)
    volatile uint8_t due;       // 11: ISR1 sets it with the readings, ISR0's pass clears it
    uint8_t  cnt;               // 12: ISR1's cycle count (mod 256)
    uint8_t  sum_duty;          // 13: the duty at the largest sum
    uint16_t spare;             // 14
    uint32_t sum_max;           // 16: the largest |iu + iv + iw| since the last publish, 15-bit counts (200 an amp)
} loop_isr_t;                   // 20 bytes

typedef struct {
    int32_t  s[7];              // 0: sums of Id, Iq, the residual d / q, the voltage d / q (mA, mV), the PLL's speed (erps x 16)
    uint32_t n;                 // 28: the passes summed (drive enabled)
} loop_acc_t;                   // 32 bytes

typedef struct {                // recipe 8's frame, in frame order (recording-cards-contract.md 10.1)
    int16_t  id, iq, rd, rq, vd, vq;    // 0: means (mA, mV)
    int16_t  pll;               // 12: mean, erps x 16
    uint16_t six;               // 14: the mean of six hall readings, erps x 16, the last
    uint16_t gref;              // 16: the governor's reference, erps x 16, the last
    uint16_t gfac;              // 18: the governor's factor, x 4096, the smallest
    uint16_t cap;               // 20: the speed cap, erps x 16, the last
    uint16_t bus;               // 22: the bus through 5 ms, mV, the last
    uint16_t floor;             // 24: the bus term's floor, mA, the largest
    uint16_t sum;               // 26: the largest |sum of three|, 15-bit counts
    uint8_t  duty;              // 28: the duty at it
    uint8_t  stop;              // 29: LOOP_RUN / FALL / HOLD / SHORT, the last
} loop_obs_t;                   // 30 bytes

typedef struct {                // the ride record's three numbers (557: peak_count[0..2]), cycles; from the power-on
    uint32_t pass_min, pass_max, cordic_max;
} loop_ride_t;

extern loop_isr_t loop_isr;
extern loop_acc_t loop_acc;
extern loop_obs_t loop_obs;
extern loop_ride_t loop_ride;

void loop_boot(void);           // main, before the interrupts: the parameters (loop_par_nominal)
void loop_isr0_pass(void);      // ISR0's tail, when loop_isr.due
void loop_tick_ms(void);        // SysTick, every ms
void loop_publish(void);        // SysTick, the 200 Hz pass, unless rec_frame_loop_skip()
uint32_t rec_frame_loop_skip(void);     // rec_sample.c: a recipe-8 card takes frames and the next ms puts none

#endif
