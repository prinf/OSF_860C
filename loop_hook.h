// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_hook.h - the loop image's shadow (L1, image 557): the firmware's side of the loop (loop.h has the loop itself).
 * Design: ebike-docs research/foc/l1-loop-image-decisions-2026-12-12.md (D1-D3, P), its read
 * (fable-read-l1-decisions-2026-12-12.md: the pass every 16th cycle, the sum check in ISR1, the shortest and longest
 * pass), and specs/recording-cards-contract.md section 10 (loop_obs, recipe 8, the publish a ms before the frame).
 *
 * WHO WRITES WHAT (nothing here reaches the drive: the shadow acts on nothing):
 *   ISR1, diag_isr_latch   diag_latch (diag.h): the three raw readings, ISR0's angle, lead and duty; state FULL, last.
 *                          Only while the state is WANTED: SysTick has taken the last set, so a set is never torn by ISR1
 *                          (565, M4 of 561's review: before, ISR1 stored loop_isr's own set every 16th cycle; the latch
 *                          was there already, filled once at boot and never read: no FOC shadow in these images)
 *   SysTick, every ms      loop_tick_ms: the bus, the speed, the hall readings, the 1 kHz rules (loop_ms), their records;
 *                          then, when the latch is FULL, loop_pass: the set rebuilt ((raw - bias) << 3), the sum check on the set (loop_isr.sum_max / sum_duty: the largest
 *                          |sum of three readings| and the duty at it; one set a ms, so a single cycle's spike between
 *                          sets is not seen: the Currents card's 256 cycles in a row show those), loop_fast_shadow, the CORDIC's vectoring (no other user of the
 *                          CORDIC in this image: loop_race.py), loop_acc (drive enabled), loop_ride (the pass's shortest / longest, the
 *                          CORDIC's longest wait, cycles). The hub's ruling (A) of 14:06: at ISR0's tail the pass ended
 *                          ISR0 past ISR1's start (research/foc/l1-pass-cost-2026-12-12.md); ISR0 is 553's
 *   SysTick, the 200 Hz pass  loop_publish: the means since the last publish into loop_obs, the sums cleared; every pass
 *                          but while a recipe-8 card takes frames and the next ms puts none (rec_frame_loop_skip). So a
 *                          frame (the next ms; recipe 8 copies loop_obs) holds the values since the card's last frame, and
 *                          no sum runs longer than 255 passes (1.275 s: 32 bits hold them)
 */
#ifndef LOOP_HOOK_H_
#define LOOP_HOOK_H_

#include <stdint.h>
#include "loop.h"

// 1 in every image. 0 only in loop_base.py's test-only build (never an image): the loop's five calls compiled out (main's
// loop_boot, SysTick's loop_tick_ms / loop_pass / loop_publish; 561 also ISR1's store), the rest of 557 as it is: the base on which
// tqrec_cost measures the loop's own cost and the recorder's
#ifndef LOOP_CALLS
#define LOOP_CALLS 1
#endif

typedef struct {                // 565 (M4): bytes 0-12 are no longer written (the set is diag_latch's); kept, so that
                                // sum_duty and sum_max keep their offsets (recipe 8, the tools, the live reads)
    int16_t  iu, iv, iw;        // 0: (561: the readings, 15-bit counts, the offsets off, the mean NOT off, ISR1 every 16th)
    uint16_t ang;               // 6: ISR0's angle of the sampled cycle (ui16_angle_for_id_prev_q8_8)
    uint16_t lead;              // 8: ISR0's lead in force (ui16_lead_total_q8_8)
    uint8_t  duty;              // 10: ISR0's duty step of the cycle (diag_isr0_duty)
    volatile uint8_t due;       // 11: ISR1 sets it with the readings, SysTick's pass clears it when it has copied them
    uint8_t  cnt;               // 12: ISR1's cycle count (mod 256)
    uint8_t  sum_duty;          // 13: the duty at the largest sum
    uint16_t spare;             // 14
    uint32_t sum_max;           // 16: the largest |iu + iv + iw| of the sets since the last publish, 15-bit counts
                                //     (200 an amp); SysTick's (the pass, the publish), as sum_duty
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
extern int32_t loop_vlen;          // the vectoring's result, the voltage's length (mV x K): kept, so that it is computed (loop_race.py reads it)

void loop_boot(void);           // main, before the interrupts: the parameters (loop_par_nominal)
void loop_pass(void);          // SysTick, when diag_latch is FULL (565; 561: loop_isr.due)
void loop_tick_ms(void);        // SysTick, every ms
void loop_publish(void);        // SysTick, the 200 Hz pass, unless rec_frame_loop_skip()
uint32_t rec_frame_loop_skip(void);     // rec_sample.c: a recipe-8 card takes frames and the next ms puts none

#endif
