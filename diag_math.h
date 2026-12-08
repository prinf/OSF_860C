// SPDX-License-Identifier: GPL-3.0-only
// M35 part 3: the MATH unit's self-check, run on request over the debug link (reg-rel images only).
//
// The hub writes 1 to z_zmath.req. At the next main-loop check (every 100 ms), if the motor is at standstill with the
// PWM off, the check runs in 16 steps of 64 cases (about 1.6 s), one step per 100 ms check:
//   group 0: unsigned division - the divider (registers, interrupts masked) against a shift-subtract reference
//   group 1: signed division   - the same, signed (INT32_MIN / -1 and division by 0 excluded)
//   group 2: CORDIC rotation   - the Park transform (circular rotation) against the firmware's table Park (diag_park)
//                                for the direction, and its magnitude against the input's for the gain
//   group 3: CORDIC vectoring  - the magnitude sqrt(id^2 + iq^2) against diag_isqrt32
// The first 8 cases of each group are fixed edge vectors, the rest pseudo-random from a fixed seed (the same every run).
// A mismatch: divisions - any difference; rotation - more than the table's own step allows,
// (|al| + |be|) x 25 / 1024 + 4 counts (1.41 deg = 0.0246), or the magnitude changed by more than 2 + mag / 4096
// counts (a gain error); vectoring - more than 2 + mag / 4096 counts.
// Timing: MCLK cycles from SysTick->VAL around each operation (interrupts masked, so nothing else runs inside):
// the smallest and largest per kind. Nothing here runs in an interrupt; nothing switches any firmware path over.
// If the motor is enabled or turns during a run, the run stops: state REFUSED.
#ifndef DIAG_MATH_H_
#define DIAG_MATH_H_
#include <stdint.h>

#define DM_IDLE         0u
#define DM_RUNNING      1u
#define DM_DONE         2u
#define DM_REFUSED      3u

#define DM_G_UDIV       0u
#define DM_G_SDIV       1u
#define DM_G_ROT        2u
#define DM_G_VEC        3u
#define DM_GROUPS       4u
#define DM_STEP_CASES   64u
#define DM_STEPS_PER_G  4u          // 256 cases a group

// timing kinds
#define DM_T_HW_UDIV    0u          // the divider, by its registers
#define DM_T_SW_UDIV    1u          // the shift-subtract reference
#define DM_T_ABI_UDIV   2u          // a C '/' (XMCLib's __aeabi_uidiv: the divider, masked)
#define DM_T_ROT        3u          // CORDIC rotation, inputs to results
#define DM_T_PARK_TAB   4u          // the firmware's table Park (diag_park)
#define DM_T_VEC        5u          // CORDIC vectoring
#define DM_T_ISQRT      6u          // diag_isqrt32
#define DM_T_KINDS      7u

typedef struct {
    uint8_t  req;                   // 0: the hub writes 1 to start a run (cleared when the run starts)
    uint8_t  state;                 // 1: DM_*
    uint8_t  runs;                  // 2: completed runs (wraps)
    uint8_t  step;                  // 3: the next step while running (0 ... 15)
    uint16_t n[DM_GROUPS];          // 4: cases run per group
    uint16_t bad[DM_GROUPS];        // 12: mismatches per group
    uint32_t bad_a, bad_b;          // 20: the first mismatch's inputs (division: dividend, divisor; rotation: al | be << 16,
                                    //     angle; vectoring: id | iq << 16, 0)
    uint8_t  bad_g;                 // 28: its group (255: none)
    uint8_t  ran;                   // 29: 1 after a step, until diag_task has seen it (review M35 M1)
    uint8_t  spare[2];              // 30
    uint16_t rot_dmax;              // 32: the largest |CORDIC - table| in the Park transform, counts (Id or Iq)
    uint16_t vec_dmax;              // 34: the largest |CORDIC - isqrt| in the magnitude, counts
    uint16_t t_min[DM_T_KINDS];     // 36: MCLK cycles (32 MHz), the smallest
    uint16_t t_max[DM_T_KINDS];     // 50: the largest
    uint32_t seed;                  // 64: the case generator's state (here, not a static: no other object moves)
} diag_math_t;                      // 68 bytes

extern diag_math_t z_zmath;         // systick.c (the last object in .bss); the host test defines its own

// Review M35 M1: a step (3 - 4.5 ms) and a Save's flash page (up to 10.5 ms) never fall into one main-loop pass, where
// the watchdog (15.26 ms) is served only once: no step while a Save is in any phase (the run waits), and diag_task
// writes no page in the pass that ran a step.
uint32_t diag_save_running(void);   // diag.c: a Save in any phase
uint32_t diag_math_page_ok(void);   // for diag_task: 0 (and the mark cleared) in the pass that ran a step

void diag_math_run(uint32_t standstill);
// Called from the main loop every 100 ms. standstill: the PWM off and the hall speed 0.
// Review M35 r5: the dormant path is these two loads, inlined at the caller; diag_math_run's frame only when needed.
static inline void diag_math_poll(uint32_t standstill)
{
    if ((z_zmath.state != DM_RUNNING) && !z_zmath.req) return;
    diag_math_run(standstill);
}

#endif /* DIAG_MATH_H_ */
