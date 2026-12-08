// SPDX-License-Identifier: GPL-3.0-only
/*
 * Capture triggers for transients (hub task M3, 2026-12-04): the "duty begins to fall"
 * detector used by the throttle-release trigger. No hardware access and no globals:
 * the host test (tools/diag/peak_test.c) compiles this file as it is.
 */
#ifndef DIAG_TRIG_H_
#define DIAG_TRIG_H_

#include <stdint.h>

// The reference is the duty step of 256..511 PWM cycles ago (13.4..26.9 ms): a new
// reference is taken every 256 cycles and the one before it is compared against.
typedef struct {
    uint8_t ref_old;    // duty step one to two reference periods ago
    uint8_t ref_new;    // duty step at the last reference instant
    uint8_t cnt;        // PWM cycles since then (wraps at 256)
} diag_release_t;

// One PWM cycle. duty: the duty step ISR0 used (256 = 100 %); enabled: the drive is
// switching. Returns 1 when the duty is at least `drop` steps below the reference and
// the reference is at least `min_duty` (so a start, where the reference is still 0,
// and a drive that is off never trigger).
// Reaction: 2 steps per ms (fastest ramp-down) -> about 2 ms after the fall begins;
// 0.26 steps per ms (slowest) with drop 4 -> at most about 27 ms.
static inline __attribute__((always_inline)) uint8_t diag_release_step(diag_release_t *s, uint8_t duty, uint8_t enabled,
        uint8_t drop, uint8_t min_duty)
{
    if (!enabled) {
        s->ref_old = 0;
        s->ref_new = 0;
        s->cnt = 0;
        return 0;
    }
    if (++s->cnt == 0u) {
        s->ref_old = s->ref_new;
        s->ref_new = duty;
    }
    return (s->ref_old >= min_duty) && (((uint16_t) duty + drop) <= s->ref_old);
}

#endif /* DIAG_TRIG_H_ */
