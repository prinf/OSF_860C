// SPDX-License-Identifier: GPL-3.0-only
/*
 * hall_shadow.h - M42 (L2, the recording image), part H: the hall timestamp cure's would-fire counters, evaluated on
 * a SHADOW of the hall block's state. Observe only: nothing here changes what the drive does.
 *
 * ONE SOURCE (critique, hub ruling 2026-12-09): the decisions are the cure gate's as coded at m37 25dc3da
 * (tools/feel_sim/hall_isr0_world.inc: cure_gate() and rule4_due(); rules 1, 2 and 4, rule 3 not in the baseline).
 * The image includes this header in ISR0; tools/feel_sim/hall_cure_harness.c includes it too and checks, on every one
 * of its cases, that with the cure acting these decisions and this state equal the gate's, cycle by cycle.
 *
 * The shadow keeps its own previous pattern and timestamp. With the cure acting they are the block's own; in the
 * image, where today's block takes every event, they part from the block's only while the shadow holds an event, and
 * meet again at the next front both take as valid and in sequence (the re-sync, counted when it found a difference).
 *
 * Per event (ISR0's hall branch, before today's block runs):
 *   not tracking          -> pass, re-sync to the block's state as the block leaves it (the gate: "not tracking:
 *                            clear, let through")
 *   a repeat of prev      -> the hold cleared (today's block drops the event as a duplicate)
 *   out of sequence       -> RULE 1 would fire: the event is held
 *   early valid front     -> RULE 2 would fire: (uint32_t) dt x v < K on the stored speed; held
 *   else (a valid front)  -> pass: the hold cleared, prev = this event
 * Per ISR0 cycle without an event:
 *   a hold outlives a quarter sector at the stored speed, or tracking -> RULE 4 would fire: prev = the held event
 * The cost without a hold is the one byte test in hall_shadow_tick().
 */
#ifndef HALL_SHADOW_H_
#define HALL_SHADOW_H_

#include <stdint.h>
#include <stdbool.h>

#define HALL_SHADOW_K   2791667u    // dt_us x velocity under this = a front within a quarter sector (the gate's CURE_K)

// "tracking", as the cure defines it (the proposal; the gate's tracking()): the PLL has seen 10 transitions and has a
// speed. p: the PLL's state struct (motor.c's pll)
#define HALL_SHADOW_TRACKING(p)  (((p).hall_transition_count >= 10u) && ((p).ui32_hall_step_q8_24 > 0u))

// the stored speed as pll_get_velocity() computes it (motor.c:1760-1763), inline for ISR0 (which runs from RAM and
// must not call into flash). hall_cure_sim checks it against the real function in every cycle
#define HALL_SHADOW_VELOCITY(step_q8_24)  ((uint32_t) ((((uint32_t) (step_q8_24) >> 8) * 4981u) >> 16))

// always inlined: the image calls these from ISR0, which runs from RAM and must not call into flash
#define HS_INLINE static inline __attribute__((always_inline))

enum { HS_PASS = 0, HS_REPEAT = 1, HS_R1 = 2, HS_R2 = 3, HS_R4 = 4 };
enum { HS_RULE1 = 0, HS_RULE2 = 1, HS_RULE4 = 2 };

typedef struct {
    uint16_t prev_ticks;        // 0: the shadow's previous front, capture timer us
    uint16_t held_ticks;        // 2: the held event's timestamp
    uint8_t  prev_pattern;      // 4: the shadow's previous pattern
    uint8_t  held_pattern;      // 5
    uint8_t  hold;              // 6: an event is held (rule 1 or 2 would have withheld it)
    uint8_t  assist;            // 7: written by the 5 ms pass: 1 while assist is asked (battery target > 0)
    uint16_t cnt[3][2];         // 8: rules 1, 2, 4 x assist not asked / asked; saturating
    uint16_t resync_diff;       // 20: re-syncs that found the shadow's prev pattern or ticks different from the block's
} hall_shadow_t;                // 22 bytes

HS_INLINE void hall_shadow_count(hall_shadow_t *s, uint32_t rule)
{
    uint16_t *c = &s->cnt[rule][s->assist ? 1u : 0u];
    if (*c != 0xFFFFu) (*c)++;
}

// the explicit re-sync: the shadow takes the block's state (at motor_just_starting, and from hall_shadow_event)
HS_INLINE void hall_shadow_resync(hall_shadow_t *s, uint8_t blk_pattern, uint16_t blk_ticks)
{
    s->prev_pattern = blk_pattern;
    s->prev_ticks = blk_ticks;
    s->hold = 0u;
}

// one hall event, before today's block runs. blk_*: the block's previous pattern / timestamp / valid flag as they
// stand before this event; expected: expected_pattern_table; vel: pll_get_velocity() (the stored speed)
HS_INLINE uint32_t hall_shadow_event(hall_shadow_t *s, uint8_t pat, uint16_t ticks, bool tracking,
                                         uint8_t blk_pattern, uint16_t blk_ticks, bool blk_valid,
                                         uint32_t vel, const uint8_t *expected)
{
    if (!tracking) {
        // the re-sync: the shadow takes the block's state as the block leaves it. The block drops a repeat of ITS prev
        // (motor.c:825) and takes anything else as its new prev (:851-855)
        if (pat == blk_pattern) {
            hall_shadow_resync(s, blk_pattern, blk_ticks);
            return HS_REPEAT;
        }
        hall_shadow_resync(s, pat, ticks);
        return HS_PASS;
    }
    if (pat == s->prev_pattern) {
        s->hold = 0u;
        return HS_REPEAT;
    }
    if (pat != expected[s->prev_pattern]) {
        hall_shadow_count(s, HS_RULE1);
        s->hold = 1u; s->held_pattern = pat; s->held_ticks = ticks;
        return HS_R1;
    }
    uint16_t dt = (uint16_t) (ticks - s->prev_ticks);
    if (blk_valid && ((uint32_t) dt * vel < HALL_SHADOW_K)) {
        hall_shadow_count(s, HS_RULE2);
        s->hold = 1u; s->held_pattern = pat; s->held_ticks = ticks;
        return HS_R2;
    }
    // a valid, in-sequence front the shadow accepts. The re-sync point: if the block also sees it as the next front
    // (its prev equals the shadow's), nothing differed; else count the difference. Both take this event as prev.
    if ((blk_pattern != s->prev_pattern) || (blk_ticks != s->prev_ticks)) {
        if (s->resync_diff != 0xFFFFu) s->resync_diff++;
    }
    s->hold = 0u;
    s->prev_pattern = pat;
    s->prev_ticks = ticks;
    return HS_PASS;
}

// every ISR0 cycle without a hall event (the gate's rule4_due). now: the capture timer, us
HS_INLINE uint32_t hall_shadow_tick(hall_shadow_t *s, bool tracking, uint16_t now, uint32_t vel)
{
    if (!s->hold) return HS_PASS;
    if (tracking && ((uint32_t) (uint16_t) (now - s->held_ticks) * vel < HALL_SHADOW_K)) return HS_PASS;
    hall_shadow_count(s, HS_RULE4);
    s->hold = 0u;
    s->prev_pattern = s->held_pattern;
    s->prev_ticks = s->held_ticks;
    return HS_R4;
}

#endif /* HALL_SHADOW_H_ */
