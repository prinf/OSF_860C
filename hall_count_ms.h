// SPDX-License-Identifier: GPL-3.0-only
// hall_count_ms.h - the hall counters' ms (hall_count.h), for diag.c alone
#ifndef HALL_COUNT_MS_H_
#define HALL_COUNT_MS_H_

#include "hall_count.h"

// out of line, for the room
#define HALL_COUNT_FN static __attribute__((noinline, noclone, optimize("Os")))

HALL_COUNT_FN void hall_count_up(uint16_t *c) { if (*c != 0xFFFFu) (*c)++; }

HALL_COUNT_FN void hall_count_held(hall_shadow_t *s, uint32_t now, uint32_t vel) { hall_shadow_tick(s, vel != 0u, (uint16_t) now, vel); }

extern const uint8_t expected_pattern_table[8];     // motor.c

// what the cure would do with an event
HALL_COUNT_FN void hall_count_cure(hall_count_t *H, hall_count_rec_t *R, uint32_t w, uint32_t vel)
{
    hall_shadow_t *s = &R->sh;
    uint16_t ticks = (uint16_t) w;
    uint32_t cure = s->prev_pattern, at = 4u * (uint16_t) (H->ticks - s->prev_ticks), sector = (uint16_t) (ticks - s->prev_ticks), q = 0;
    uint32_t r = hall_shadow_event(s, (w >> 16) & 7u, ticks, vel != 0u, H->pattern, H->ticks, H->valid, vel, expected_pattern_table);
    if ((r != HS_PASS) || !vel) return;
    if (cure != H->pattern) q = 4u;
    else if (!at) return;
    else while ((q < 3u) && (at >= (q + 1u) * sector)) q++;
    hall_count_up(&R->late[s->assist][q]);
}

// one ms. on: the state if the drive was on at the event (HALL_NO_ASSIST ... HALL_REGULATOR); now: the capture timer; vel: the
// PLL's speed now, 0 if it does not track
HS_INLINE void hall_count_ms(hall_count_t *H, hall_count_rec_t *R, uint32_t on, uint32_t now, uint32_t vel)
{
    uint32_t waiting = (uint8_t) (H->in - H->out), v = H->vel;
    H->vel = vel;
    R->sh.assist = (uint8_t) (on >> 1);
    if (waiting > HALL_COUNT_QUEUE) {       // the oldest are gone
        R->lost = 1;
        H->out += (uint8_t) (waiting - HALL_COUNT_QUEUE);
    }
    if (waiting > HALL_COUNT_A_MS) waiting = HALL_COUNT_A_MS;
    else if (!waiting) hall_count_held(&R->sh, now, v);
    while (waiting--) {
        uint32_t w = H->q[H->out++ % HALL_COUNT_QUEUE], pattern = (w >> 16) & 7u, prev = H->pattern;
        uint16_t ticks = (uint16_t) w, dt = (uint16_t) (ticks - H->ticks);
        if (w & HALL_COUNT_START) {
            H->valid = 0;
            H->pattern = (uint8_t) pattern;
            hall_shadow_resync(&R->sh, (uint8_t) pattern, H->ticks);
            continue;
        }
        uint32_t kind = HALL_KINDS;
        if (pattern == prev) kind = HALL_REPEAT;
        else if (!H->valid) v = 0;          // the cure has nothing to go by either
        else if (pattern != expected_pattern_table[prev]) kind = ((pattern - 1u < 6u) && (expected_pattern_table[pattern] == prev)) ? HALL_BACKWARD : HALL_OTHER;
        else if (v && (dt < HALL_COUNT_FAST_US)) kind = HALL_FAST;
        if (kind != HALL_KINDS) hall_count_up(&R->kind[(w & HALL_COUNT_DRIVE) ? on : HALL_OFF][kind]);
        hall_count_held(&R->sh, w, v);       // (rule 4, its time over before this event)
        hall_count_cure(H, R, w, v);
        if (pattern != prev) {
            H->pattern = (uint8_t) pattern;
            H->ticks = ticks;
            H->valid = 1;
        }
    }
}

#endif /* HALL_COUNT_MS_H_ */
