// SPDX-License-Identifier: GPL-3.0-only
/*
 * TRIP LOG of the reg images (hub task M19g, 2026-12-05, record only): the last TRIP_LOG_N phase-current trips of a
 * power-on, the oldest replaced, saved with the ride record into a page of its own below the diagnostics region
 * (diag_store.h: two places, this power-on and the one before). Purpose (ebike-docs active/motor/tasks.md, M19g):
 * whether the top-speed trips are throttle eases or pedal-target drops, and what the duty and the target did.
 *
 * RAM: `trip_log` (systick.c; the log is 128 bytes, the first half of the trip page's RAM image `trip_page_ram`, M25 -
 * the map lists the symbol with 256 bytes; address from the map). Filled in foc_rec_tick() (1 kHz) in the
 * millisecond the trip count moves - the same moment the regulator's cut flags are taken (foc_cut_trip). The
 * entry describes the trip's own millisecond except the regulator's state and angle (its 200 Hz pass before), the
 * pedals flag (the 25 ms application cycle before) and the cut flags (below). Nothing reads it back: observe only.
 * CUT FLAGS (hub, final review of M19f, item 2): `cut` is the window as it stood at the END OF THE MILLISECOND BEFORE
 * the one in which the trip was counted, so every flag in it is from before the trip. The flags noted inside the
 * counting millisecond are left out: a cut there can come after the trip (the trip fires in ISR1, the duty's cut is
 * noted later in the same millisecond). So up to 1 ms right before the trip is not seen; the regulator's own
 * foc_cut_trip (T1) is unchanged and does include that millisecond.
 * THROTTLE (hub hint, 2026-12-05): ui16_adc_throttle (ebike_app.c, a global: the raw throttle reading >> 2, written
 * every 25 ms) is read; `throttle` = its >> 2, the 8-bit scale of the throttle's min / max settings (ebike_app.c maps
 * it so). TARGET TREND (hub hint): `target_before` is the target at the start of the cut window - sampled at the
 * 128 ms boundaries, the sample of the boundary before the last one: 129 ... 256 ms before the counting millisecond,
 * where the cut window begins. ui16_adc_throttle is refreshed only while the optional ADC function is the throttle (or a
 * display throttle is on, which it then does not show): with the physical throttle it is the lever's reading.
 *
 * Only the reg images have it: the cut flags it records exist only where the regulator does (DIAG_FOC_ACT),
 * and the stand image has no RAM.
 */
#ifndef TRIP_LOG_H_
#define TRIP_LOG_H_

#include <stdint.h>

#define TRIP_LOG_N              8u
#define TRIP_LOG_MAGIC          0x50495254u     // "TRIP"
#define TRIP_LOG_BYTES          128u            // header 16 + 8 x 14: eight 16-byte flash blocks
#define TRIP_LOG_CRC_OFFSET     14u             // the checksum covers the other 126 bytes (diag_page_crc, diag_store.c)

typedef struct {
    uint16_t ms_lo, ms_hi;      // 0: millisecond counter (ui32_ms_counter) at the trip, low and high half (2-byte
                                //    halves: the entry is 14 bytes, 2-aligned)
    uint16_t erps_flags;        // 4: bits 0-9 the smaller of the hall and PLL speeds, erps (stops at 1023);
                                //    bit 10 release class (phase_trip.h); bit 11 0 (reserved); bit 12 the PEDALS
                                //    were turning (cadence above 0, the 25 ms cycle before);
                                //    bits 13-14 the regulator's state (foc_act.h: 0 idle, 1 dry, 2 act, 3 out);
                                //    bit 15 a phase channel at a rail (phase_trip.h)
    uint8_t  duty;              // 6: duty step at the trip (254 = 100 %; phase_trip.h)
    uint8_t  batt;              // 7: battery reading at the trip (steps)
    uint8_t  target;            // 8: battery-current target in force (steps)
    uint8_t  target_before;     // 9: the target 129 ... 256 ms before the counting millisecond (above)
    uint8_t  throttle;          // 10: throttle reading, 8 bits (ui16_adc_throttle >> 2; above), the 25 ms cycle before
    uint8_t  cut;               // 11: FOC_REC_CUT_* noted 2 ... 129-256 ms before the counting millisecond (foc_rec.h; above)
    int8_t   angle_qd;          // 12: the regulator's applied angle, quarter degrees (+-9 deg = +-36, rounded to the nearest)
    uint8_t  peak_x8;           // 13: the largest of the three |raw - zero| at the cut, units of 8 counts (255 = 2040+)
} trip_log_entry_t;             // 14 bytes

typedef struct {
    uint32_t magic;             // 0: written at the save, with session and gen (0 in RAM until the first save)
    uint32_t session;           // 4: the power-on ...
    uint32_t gen;               // 8: ... and the ride record it was saved with
    uint8_t  count;             // 12: trips since power-on (stops at 255); entries held: min(count, TRIP_LOG_N)
    uint8_t  head;              // 13: where the next trip goes = the oldest entry once count >= TRIP_LOG_N
    uint16_t crc;               // 14: crc16 (diag_crc) of bytes 0-13 and 16-127
    trip_log_entry_t e[TRIP_LOG_N];     // 16
} trip_log_t;                   // 128 bytes
typedef char trip_log_entry_check[(sizeof(trip_log_entry_t) == 14) ? 1 : -1];
typedef char trip_log_size_check[(sizeof(trip_log_t) == TRIP_LOG_BYTES) && ((TRIP_LOG_BYTES % 16u) == 0u) ? 1 : -1];

#define TRIP_LOG_F_RELEASE      (1u << 10)
#define TRIP_LOG_F_PEDALS       (1u << 12)
#define TRIP_LOG_STATE_SHIFT    13u
#define TRIP_LOG_F_RAIL         (1u << 15)

// One entry, filled in place at x (no copy on the SysTick stack), from what the 1 kHz tick has at the trip. w0 / w1: phase_trip.last (phase_trip.h); pll_erps: the PLL's
// filtered speed in erps (0 if negative); throttle_raw: ui16_adc_throttle; state 0 ... 3; angle_q8_8: 65536 = 360 deg.
static inline void trip_log_pack(trip_log_entry_t *x, uint32_t ms, uint32_t w0, uint32_t w1, uint32_t pll_erps, uint32_t target,
                                             uint32_t target_before, uint32_t throttle_raw,
                                             uint32_t cut, uint32_t pedals, uint32_t state,
                                             int32_t angle_q8_8)
{
    uint32_t erps = w0 & 0x3FFu;
    if (pll_erps < erps) erps = pll_erps;
    uint32_t f = erps | ((w0 & (1u << 26)) ? TRIP_LOG_F_RELEASE : 0u)
               | (pedals ? TRIP_LOG_F_PEDALS : 0u) | ((state & 3u) << TRIP_LOG_STATE_SHIFT)
               | ((w1 & (1u << 30)) ? TRIP_LOG_F_RAIL : 0u);
    x->ms_lo = (uint16_t) (ms & 0xFFFFu);
    x->ms_hi = (uint16_t) (ms >> 16);
    x->erps_flags = (uint16_t) f;
    x->duty = (uint8_t) ((w0 >> 10) & 0xFFu);
    x->batt = (uint8_t) ((w0 >> 18) & 0xFFu);
    x->target = (uint8_t) ((target > 255u) ? 255u : target);
    x->target_before = (uint8_t) ((target_before > 255u) ? 255u : target_before);
    throttle_raw >>= 2;
    x->throttle = (uint8_t) ((throttle_raw > 255u) ? 255u : throttle_raw);
    x->cut = (uint8_t) cut;
    // quarter degrees: 65536 / 1440 units each, rounded to the nearest (halves up); the reg bounds keep it inside +-36
    int32_t qd = (angle_q8_8 * 1440 + 32768) >> 16;     // (arithmetic shift: GCC on both targets)
    x->angle_qd = (int8_t) ((qd > 127) ? 127 : ((qd < -128) ? -128 : qd));
    // the three 10-bit two's complement fields of w1, units of 4 counts: the largest magnitude, in units of 8
    uint32_t peak = 0;
    for (uint32_t k = 0; k < 3u; k++) {
        int32_t v = (int32_t) ((w1 >> (10u * k)) & 0x3FFu);
        if (v & 0x200) v -= 0x400;
        uint32_t m = (uint32_t) ((v < 0) ? -v : v) * 4u;
        if (m > peak) peak = m;
    }
    peak /= 8u;
    x->peak_x8 = (uint8_t) ((peak > 255u) ? 255u : peak);
}

extern trip_log_t trip_log;     // systick.c (reg images): the first 128 bytes of trip_page_ram (M25)
#define TRIP_PAGE_BYTES         256u            // M25: the trip page's image in RAM (one flash page), the log first
// a union, so that the storage is aligned at least as the compiler assumes for `trip_log` (an alias of its start)
typedef union { trip_log_t log; uint32_t w[TRIP_PAGE_BYTES / 4u]; } trip_page_t;
extern trip_page_t trip_page_ram;
typedef char trip_page_check[(sizeof(trip_page_t) == TRIP_PAGE_BYTES) && (TRIP_PAGE_BYTES == 2u * TRIP_LOG_BYTES) ? 1 : -1];

// the slot of one more trip (count and head move on; trip_log_pack fills it): the oldest is replaced once the log is full
static inline trip_log_entry_t *trip_log_next(trip_log_t *t)
{
    uint32_t h = t->head;
    if (h >= TRIP_LOG_N) h = 0;
    t->head = (uint8_t) ((h + 1u) % TRIP_LOG_N);
    if (t->count < 255u) t->count++;
    return &t->e[h];
}

#endif /* TRIP_LOG_H_ */
