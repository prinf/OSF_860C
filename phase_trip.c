// SPDX-License-Identifier: GPL-3.0-only
/*
 * Phase-current trip: the part that runs once per millisecond (phase_trip.h has the
 * description). No hardware access and no globals; tools/diag compiles this file on the host.
 */
#include "phase_trip.h"

uint8_t phase_trip_step(phase_trip_t *t, uint32_t now_ms, uint32_t hold)
{
    // the level in force: the compiled value less what the setting takes off
    uint32_t lower = t->lower_by;
    if (lower > PHASE_TRIP_LEVEL_MAX) lower = PHASE_TRIP_LEVEL_MAX;
    t->level = (uint16_t) (PHASE_TRIP_LEVEL_MAX - lower);

    if (t->state != PHASE_TRIP_READY) {
        // blocked (or latched): count the block down, then release ISR1's flag. A latched
        // fault keeps the drive off by itself (fault_phase_current_peak).
        if (t->block_ms > 1u) {
            t->block_ms--;
            return 0;
        }
        t->block_ms = 0;
        if (t->state == PHASE_TRIP_BLOCKED) t->state = PHASE_TRIP_READY;
        return hold ? PHASE_TRIP_OUT_RELEASE : 0;
    }
    if (!hold) return 0;

    // ---- a new trip
    t->state = PHASE_TRIP_BLOCKED;
    t->block_ms = PHASE_TRIP_BLOCK_MS;
    if (t->count < 255u) t->count++;
    if ((t->count >= PHASE_TRIP_LATCH_COUNT) && ((now_ms - t->t_before) <= PHASE_TRIP_WINDOW_MS)) t->state = PHASE_TRIP_LATCHED;
    t->t_before = t->t_last;
    t->t_last = now_ms;
    return PHASE_TRIP_OUT_NEW;
}

uint32_t phase_trip_release(uint32_t erps_hall, uint32_t erps_pll, uint32_t duty)
{
    uint32_t erps = (erps_pll < erps_hall) ? erps_pll : erps_hall;
    if (erps > 1023u) erps = 1023u;             // (keeps 254000 x erps < 2^32; every class decision is made far below)
    if (duty > 255u) duty = 255u;
    if (erps < PHASE_TRIP_RELEASE_ERPS) return 0;
    return ((PHASE_TRIP_RELEASE_DUTY_K * duty) < (PHASE_TRIP_RELEASE_ERPS_K * erps)) ? PHASE_TRIP_EV_RELEASE_BIT : 0;
}

uint8_t phase_trip_event(phase_trip_t *t, uint32_t where, const volatile int16_t *sample, const volatile uint16_t *bias)
{
    uint32_t w1 = 0;
    for (uint32_t c = 0; c < 3u; c++) {
        int32_t d0 = (int32_t) sample[c] >> 3;          // raw - zero, the cycle before the cut ...
        int32_t d = (int32_t) sample[3u + c] >> 3;      // ... and the cycle of the cut
        int32_t lo = PHASE_TRIP_RAIL_LOW - (int32_t) bias[c], hi = PHASE_TRIP_RAIL_HIGH - (int32_t) bias[c];
        if (((d0 <= lo) || (d0 >= hi)) && ((d <= lo) || (d >= hi))) w1 |= PHASE_TRIP_EV_RAIL_BIT;
        if (d > 2047) d = 2047;
        if (d < -2048) d = -2048;
        w1 |= (((uint32_t) d >> 2) & 0x3FFu) << (10u * c);
    }
    if (w1 & PHASE_TRIP_EV_RAIL_BIT) t->state = PHASE_TRIP_LATCHED;
    if (t->state == PHASE_TRIP_LATCHED) w1 |= PHASE_TRIP_EV_LATCH_BIT;
    t->last[0] = where;
    t->last[1] = w1;
    if (t->count == 1u) {
        t->first[0] = where;
        t->first[1] = w1;
    }
    return (t->state == PHASE_TRIP_LATCHED) ? PHASE_TRIP_OUT_LATCH : 0;
}
