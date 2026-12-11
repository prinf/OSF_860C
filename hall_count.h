// SPDX-License-Identifier: GPL-3.0-only
/*
 * hall_count.h - the hall errors counted by kind and state, and how often the hall cure would have acted (DIAG_HALL_COUNT).
 * OBSERVE ONLY: ISR0 puts each hall event into a queue before its own code sees it and reads nothing back; SysTick takes
 * the events out once a ms and counts. The drive's own hall_pattern_error_counter (the trim and the regulator read it)
 * counts as before, and is the ride record's hall_errors: decode.py takes the backward steps with the drive off from it.
 *
 * Kinds, by ISR0's own tests (motor.c):
 *   repeat     the pattern already processed
 *   backward   the pattern BEFORE the last one: with the drive off a motor turned backward, no error (or a hall line that
 *              flickers to the pattern before, which looks the same)
 *   other      out of sequence otherwise: a skip, or 0 / 7, which no rotor position gives
 *   too fast   in sequence, sooner than 6,000 rpm allows, while the PLL tracks (it clamps it). Not below: the timer comes
 *              round in 65 ms
 * The first event after a start has no valid one before it: only a repeat counts there, as in ISR0.
 * States: the drive off; on, no assist asked (the brake, coasting); assist asked; the Id regulator acting.
 *
 * The cure (hall_shadow.h, one source with the cure's own model): its rules' counts, fed here with each event and, as "the
 * stored speed", the PLL's of one ms ago (that of now has the event in it). "By how much": at the next front the cure
 * takes, how far into the sector ISR0's own last time mark stood, in quarters: the speed ISR0 reads at that front is
 * 1 / (1 - share) of the true one. While errors come in bursts the PLL's speed is spoiled: rule 4 reads high, rule 2 low.
 */
#ifndef HALL_COUNT_H_
#define HALL_COUNT_H_

#include "hall_shadow.h"

#define HALL_COUNT_QUEUE    16u         // a power of 2
#define HALL_COUNT_A_MS     4u          // events taken out in one ms: 400 erps make 2.4
#define HALL_COUNT_DRIVE    0x80000000u // the queue's word: the event (hall_sample_t: ticks, pattern << 16), the drive on (bit 31),
#define HALL_COUNT_START    0x40000000u // or a start: the pattern ISR0 starts from
#define HALL_COUNT_FAST_US  416u        // motor.c's DT_US_MAX_SPEED (checked there)

enum { HALL_REPEAT, HALL_BACKWARD, HALL_OTHER, HALL_FAST, HALL_KINDS };
enum { HALL_OFF, HALL_NO_ASSIST, HALL_ASSIST, HALL_REGULATOR, HALL_STATES };

typedef struct {                // in the ride record, where the shadow's cells were (diag_ride.h)
    hall_shadow_t sh;           // 0: the cure: cnt at 8 (rules 1, 2, 4 x assist not asked / asked), resync_diff at 20
    uint16_t spare;             // 22
    uint16_t lost;              // 24: 1: the queue had no room once, events are missing (a save's own ms count nothing)
    uint16_t late[2][5];        // 26: x assist: ISR0's mark in the sector's 1st ... 4th quarter; on another pattern than the cure's
    uint16_t spare2;            // 46
    uint16_t kind[HALL_STATES][HALL_KINDS];     // 48
} hall_count_rec_t;             // 80 bytes

typedef struct {
    uint32_t vel;               // the PLL's speed of one ms ago, 0: not tracking
    uint16_t ticks;             // ISR0's ui16_prev_hall_ticks ...
    uint8_t pattern;            // ... ui8_prev_hall_pattern ...
    uint8_t valid;              // ... and valid_prev_hall_ticks, as they stand before the next event of the queue
    uint8_t out;
    volatile uint8_t in;        // ISR0 alone writes in and q
    volatile uint32_t q[HALL_COUNT_QUEUE];
} hall_count_t;                 // 76 bytes

HS_INLINE void hall_count_put(hall_count_t *H, uint32_t w)
{
    uint32_t in = H->in;
    H->q[in & (HALL_COUNT_QUEUE - 1u)] = w;
    H->in = (uint8_t) (in + 1u);
}

#endif /* HALL_COUNT_H_ */
