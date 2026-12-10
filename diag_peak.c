// SPDX-License-Identifier: GPL-3.0-only
/*
 * Phase-current peak-hold and level counters: everything that changes the struct
 * (diag_peak.h has the per-sample test and the description). Observe only. None of this
 * runs in a PWM interrupt.
 * No hardware access and no globals; tools/diag compiles this file on the host.
 */
#ifndef DIAG_HOST
#include "main.h"     // DIAG_BUILD
#endif
#if defined(DIAG_HOST) || DIAG_BUILD
#include <stddef.h>
#include <string.h>
#include "diag_peak.h"

// the window of raw values in which channel c has nothing to report: within
// min(peak, level 0) of the zero level and off both rails
// (the clips at the rails are the drive's too: diag_isr.h, the rail latch)
static void diag_peak_window(diag_peak_t *p, uint8_t c)
{
    int32_t limit = (p->peak[c] < DIAG_PEAK_LEVEL_0) ? p->peak[c] : (int32_t) DIAG_PEAK_LEVEL_0;
    int32_t lo = (int32_t) p->zero[c] - limit;
    int32_t hi = (int32_t) p->zero[c] + limit;
    if (lo < (int32_t) DIAG_PEAK_RAIL_LOW + 1) lo = (int32_t) DIAG_PEAK_RAIL_LOW + 1;
    if (hi > (int32_t) DIAG_PEAK_RAIL_HIGH - 1) hi = (int32_t) DIAG_PEAK_RAIL_HIGH - 1;
    if (hi < lo) {              // zero level at a rail: no raw value is inside
        p->win_lo[c] = 0x8000u;
        p->win_width[c] = 0;
    } else {
        p->win_lo[c] = (uint16_t) lo;
        p->win_width[c] = (uint16_t) (hi - lo);
    }
}

uint16_t diag_peak_update(diag_peak_t *p, uint32_t raw01, uint32_t raw2_en)
{
    const uint16_t raw[3] = { (uint16_t) raw01, (uint16_t) (raw01 >> 16), (uint16_t) raw2_en };
    static const uint16_t level[DIAG_PEAK_LEVELS] = { DIAG_PEAK_LEVEL_0, DIAG_PEAK_LEVEL_1, DIAG_PEAK_LEVEL_2,
                                                      DIAG_PEAK_LEVEL_3, DIAG_PEAK_LEVEL_4, DIAG_PEAK_LEVEL_5 };
    uint32_t rail_bit = (raw2_en >> 16) ? 8u : 0u;      // rails count only with the drive enabled
    uint32_t events = 0;
    p->seq++;                                   // odd: being written
    p->updated++;
    for (uint32_t c = 0; c < 3u; c++) {
        int32_t d = (int32_t) raw[c] - (int32_t) p->zero[c];
        uint32_t dev = (uint32_t) ((d < 0) ? -d : d);
        if (dev > p->peak[c]) {
            p->peak[c] = (uint16_t) dev;
            p->rewin = 1;
        }
        uint32_t band = 0;
        while ((band < DIAG_PEAK_LEVELS) && (dev > level[band])) band++;
        uint32_t now = band;
        if ((raw[c] <= DIAG_PEAK_RAIL_LOW) || (raw[c] >= DIAG_PEAK_RAIL_HIGH)) now |= rail_bit;
        if (dev > DIAG_PEAK_LEVEL_SPLIT) now |= 16u;
        uint32_t prev = p->prev[c];
        if (now | prev) {
            uint32_t both = prev & 7u;          // band reached by this sample AND the one before
            if (band < both) both = band;
            p->count[c][band]++;
            p->pair[c][both]++;
            // the band between levels 2 and 3, upper part (M14)
            if ((now & prev & 16u) && (both == 3u) && (p->pair_split < 0xFFFFu)) p->pair_split++;
            if ((now & 16u) && (band == 3u) && (p->count_split < 0xFFFFu)) p->count_split++;
            events |= ((1u << band) - 1u) | (((1u << both) - 1u) << 8);
            if (now & 8u) {
                p->rail_count[c]++;
                events |= DIAG_PEAK_EV_RAIL;
                if (prev & 8u) {
                    p->rail_pair[c]++;
                    events |= DIAG_PEAK_EV_RAIL_PAIR;
                }
            }
            p->prev[c] = (uint8_t) now;
        }
    }
    if (p->rewin) {     // a new peak, a clear or new zero levels: windows again (a clear or a
        p->rewin = 0;   // set_zero that this update cut in two asks again when it is done)
        for (uint8_t c = 0; c < 3u; c++) diag_peak_window(p, c);
    }
    p->seq++;                                   // even: consistent
    return (uint16_t) events;
}

void diag_peak_gap(diag_peak_t *p)
{
    p->prev[0] = 0;
    p->prev[1] = 0;
    p->prev[2] = 0;
}

// diag_peak_set_zero() and diag_peak_clear() run in the main loop WITHOUT masking the
// exception that runs the update. That is safe: every store is one word, half word or
// byte; the interrupt's two seq increments keep the parity; an update that cuts in
// rewrites the windows from the values it finds, and the next update repairs anything
// left inconsistent. Worst case: the counts of one sample survive a clear.
void diag_peak_set_zero(diag_peak_t *p, uint16_t zero0, uint16_t zero1, uint16_t zero2)
{
    volatile uint32_t *seq = &p->seq;
    *seq = *seq | 1u;
    p->zero[0] = zero0;
    p->zero[1] = zero1;
    p->zero[2] = zero2;
    for (uint8_t c = 0; c < 3u; c++) diag_peak_window(p, c);
    p->rewin = 1;
    *seq = *seq + 1u;
}

void diag_peak_clear(diag_peak_t *p, uint32_t now_ms)
{
    volatile uint32_t *seq = &p->seq;
    *seq = *seq | 1u;
    p->clear_ms = now_ms;
    // two runs of the struct (M1c: the same clear in less flash): prev, ringed, updated,
    // peak - and count, pair, rail_count, rail_pair. The zero levels between them stay.
    memset(p->prev, 0, offsetof(diag_peak_t, zero) - offsetof(diag_peak_t, prev));
    memset(p->count, 0, offsetof(diag_peak_t, rewin) - offsetof(diag_peak_t, count));
    p->count_split = 0;
    p->pair_split = 0;
    for (uint8_t c = 0; c < 3u; c++) diag_peak_window(p, c);
    p->rewin = 1;
    *seq = *seq + 1u;
}
#endif /* DIAG_HOST || DIAG_BUILD */
