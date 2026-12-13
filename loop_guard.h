// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_guard.h - the acting image's 1 kHz guards that judge the loop (L2, image 573): the voltage check (plan 10g, 13: H2)
 * and the two-stage answer of the plan's at-speed stops (section 14, the hub's ruling of 2026-12-13: (b)). ONE C for the
 * firmware (SysTick) and the host. It reads no peripheral and acts on nothing: the caller disables the drive.
 *
 * THE VOLTAGE CHECK: the voltage the loop applies against what this motor needs for the currents the loop reads,
 *   r = v - (R i + j w L i + j w psi + the dead time's fundamental along i), in the loop's frame (loop_fast.c's model);
 *   |r| over 0.4 x w psi for 20 ms running, above 50 erps, fires. Not judged while the length is limited (the hold: the
 *   applied voltage is not the asked one) or under 50 erps. A wrong frame by theta gives |r| about 2 sin(theta / 2) w psi:
 *   0.68 w psi at 40 deg, 0.35 at 20 deg (under the line: 20 deg is within what the loop carries).
 * THE TWO STAGES: stage 1 (at the stop): the references 0, the loop on; zero current is zero torque in any frame.
 *   Stage 2, the disable: a phase current over 2 A, or the speed 1 erps over its lowest since the stop, for 20 ms running;
 *   or the rotor at rest. Trips and the brake are not here: they disable at once (553's answer).
 */
#ifndef LOOP_GUARD_H_
#define LOOP_GUARD_H_

#include <stdint.h>
#include "loop.h"
#include "loop_act.h"

#define VCHECK_MIN_Q8       (50 * 256)  // judged above this speed
#define VCHECK_MS           20u
#define STAGE2_MA           2000        // stage 2: a phase current over this ...
#define STAGE2_RISE_Q8      256         // ... or the speed this far over its lowest since the stop ...
#define STAGE2_MS           20u         // ... for this many ms running

typedef struct {
    uint16_t over_ms;
    uint8_t fired;
    int32_t res_mv, lim_mv;             // the last judged residual's size and its line (for the dump)
    int32_t res_max_mv;                 // the largest residual judged since the start
} vcheck_t;

typedef struct {
    uint8_t on;                         // stage 1 is running
    uint8_t off;                        // stage 2 fired: disable now
    uint16_t bad_ms;
    int32_t e_low_q8;
    uint16_t ms;                        // how long stage 1 has run
} stage_t;

void vcheck_start(vcheck_t *v);
// once a ms, from the pass's last output and the speed: returns 1 once it fires (and stays fired)
uint8_t vcheck_ms(vcheck_t *v, const loop_par_t *p, int32_t e_q8, const loop_act_out_t *o, uint8_t hold);

void stage_start(stage_t *s, int32_t e_q8);     // at a stop of the plan's (the speed stop, the voltage check)
// once a ms while stage 1 runs: the largest |phase current| of the ms (mA), the speed, at rest; returns 1: disable now
uint8_t stage_ms(stage_t *s, int32_t i_max_ma, int32_t e_q8, uint8_t at_rest);

#endif
