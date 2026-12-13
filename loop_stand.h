// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_stand.h - Stand A's run engine (L2, image 573, STAND-ONLY): the ONLY demand source of the acting image. ONE C for the
 * firmware (SysTick, once a ms) and the host (loop_stand_test). It reads no peripheral: the caller hands it the display's
 * bits, the throttle as pressed / not, the lever, the motor's state and the guards' stop; it hands back what to drive.
 *
 * The rules (the hub's rulings of 2026-12-13, active/motor/log.md 19:19 and 20:05):
 *   - level 0 (rx byte 5 bit 2 clear, or byte 4 = 0): no run, not even with the throttle (553's gate, ebike_app.c:790-800)
 *   - byte 4 picks the sequence (1 .. STAND_LEVELS); it must have held its value for 1 s
 *   - the THROTTLE starts a run: a press after a release, the motor at rest (the PLL's timeout), every other condition met
 *   - a run ends at once, in the same ms, at: the link lost (300 ms without a frame), level 0, bit 5 clear, walk, startup,
 *     a level change, the throttle released, the lever, a guard's stop, the drive lost, the 4th hall edge in an at-rest
 *     step, the speed stop (over the step's cap + 20 erps for 20 ms), the backstop (STAND_RUN_MAX_MS), or its last step's end
 *   - after an end, nothing drives until the throttle is released and pressed again
 *   - the pedals and the torque sensor are no input here: pedalling gives nothing
 * Every end and every refusal has a cause number (STAND_*), kept with the run's number, level, step and ms for the dump.
 */
#ifndef LOOP_STAND_H_
#define LOOP_STAND_H_

#include <stdint.h>

#define STAND_LINK_MS           300u    // the frames stopped this long: the run ends
#define STAND_LEVEL_HOLD_MS     1000u   // byte 4 held this long before a run may start
#define STAND_SPEED_OVER_Q8     (20 * 256)  // the speed stop: over the step's cap by this ...
#define STAND_SPEED_MS          20u     // ... for this many ms in a row
#define STAND_EDGES_AT_REST     4u      // an at-rest step: this hall edge since the run's start stops it
#define STAND_IQ_RISE_MA        100     // Iq rises at most this a ms (0 to 10 A in 100 ms); it falls at once
#define STAND_RUN_MAX_MS        20000u  // the backstop: no run longer, whatever the table says
#define STAND_ID_DELAY_MS       60u     // an S_DELAY step's ramp begins this late (after the PLL's timeout)
#define STAND_MAX_IQ_MA         10000   // the table check: Stand A's Iq cap
#define STAND_MAX_ID_MA         10000
#define STAND_MAX_CAP_ERPS      120

enum {                                  // the step's flags
    S_AT_REST = 1,                      // the 4th-edge stop and the 32-step ceiling
    S_TRIG = 2,                         // the recorder's trigger at the step's first ms
    S_DELAY = 4,                        // the Id ramp begins STAND_ID_DELAY_MS into the step
};

typedef struct {
    int16_t id_ma, iq_ma;               // the step's targets (Id ramped, Iq rise-limited)
    uint16_t ms;                        // the step's length
    uint16_t ramp_ms;                   // the Id ramp from the last step's Id (0: at once)
    uint16_t frame_off_q16;             // a PLANTED fault: the frame turned by this (0 but in the frame sequence)
    uint16_t lower_by;                  // a PLANTED fault: phase_trip.lower_by for the step (0: the build's)
    uint8_t cap_erps;                   // the governor's cap (the speed stop at + 20)
    uint8_t flags;
} stand_step_t;

typedef struct {
    const stand_step_t *step;
    uint8_t n;
    uint8_t spins;                      // the sheet says "the wheel spins" before the throttle
    uint16_t total_ms;                  // the sum of its steps (the table check holds it): it ends by itself then
} stand_seq_t;

typedef struct {
    const stand_seq_t *seq;             // [levels], level 1 at [0]
    uint8_t levels;
} stand_table_t;

extern const stand_table_t stand_table5, stand_table3;

enum {                                  // causes: ends 1-19, refusals 20-
    STAND_NONE = 0,
    STAND_END_DONE = 1, STAND_END_LINK, STAND_END_LEVEL0, STAND_END_BIT5, STAND_END_WALK, STAND_END_STARTUP,
    STAND_END_LEVEL_CHANGE, STAND_END_RELEASED, STAND_END_LEVER, STAND_END_GUARD, STAND_END_DRIVE_LOST,
    STAND_END_EDGE4, STAND_END_SPEED, STAND_END_BACKSTOP,
    STAND_NO_LINK = 20, STAND_NO_LEVEL0, STAND_NO_LEVEL_RANGE, STAND_NO_LEVEL_UNSTABLE, STAND_NO_BIT5, STAND_NO_WALK,
    STAND_NO_STARTUP, STAND_NO_LEVER, STAND_NO_NOT_AT_REST, STAND_NO_GUARD,
};

typedef struct {                        // the ms's inputs
    uint8_t level;                      // rx byte 4
    uint8_t assist_on;                  // rx byte 5 bit 2
    uint8_t throttle_on;                // rx byte 5 bit 5
    uint8_t walk, startup;              // walk assist (bit 1) / startup assist asked
    uint8_t frame_new;                  // a valid frame arrived this ms
    uint8_t throttle;                   // the throttle pressed (over its threshold)
    uint8_t lever;                      // the brake / sensor lever
    uint8_t at_rest;                    // the PLL's timeout: the motor at rest
    uint8_t motor_on;                   // the drive is enabled now
    uint8_t guard;                      // a guard's stop this ms (its own cause kept by the caller)
    uint16_t edges;                     // hall edges since the run's start
    int32_t e_q8;                       // the PLL's speed
} stand_in_t;

typedef struct {
    const stand_table_t *tab;
    uint8_t running, level, step, released, seen;   // seen: byte 4 as last read (its hold counts from a change)
    uint16_t step_ms, link_ms, level_ms, over_ms;
    uint32_t run_ms;
    int32_t id_from_ma, id_ma, iq_ma;
    // the outputs (valid while running; all 0 when not)
    uint8_t drive, at_rest_step, trig;
    uint8_t cap_erps;
    uint16_t frame_off_q16, lower_by;
    // the record (the dump)
    uint16_t runs;                      // runs started since power-on
    uint8_t end_cause, end_level, end_step, refusal;
    uint16_t refusals;
    uint32_t end_ms;
} stand_t;

void stand_init(stand_t *s, const stand_table_t *tab);
void stand_ms(stand_t *s, const stand_in_t *in);
// the table check (host and a build-time test): 0 or the first fault's line
int stand_table_check(const stand_table_t *t);

#endif
