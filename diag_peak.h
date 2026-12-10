// SPDX-License-Identifier: GPL-3.0-only
/*
 * Phase-current peak-hold and level counters (hub task M1, 2026-12-04; ebike-docs
 * research/foc/regulator-second-analysis-2026-12-04, sections 3.1-3.3).
 * OBSERVE ONLY: nothing in here acts on the drive. It measures what an over-current
 * rule of the form "two samples in a row on the same channel above a level" would see.
 *
 * Split in two (reworked 2026-12-04 after the hub's review - the update must never run
 * inside a PWM interrupt):
 *   DIAG_PEAK_QUIET()   three window compares and one flag test: the only part that runs
 *                       in ISR1, in every PWM cycle. Straight-line, the same cost for
 *                       any input.
 *   diag_peak_update()  everything that changes the struct. On the controller it runs
 *                       in the PendSV exception (lowest priority, preempted by both PWM
 *                       interrupts), only for samples that are not quiet.
 *
 * No hardware access and no globals: the host test (tools/diag/peak_test.c) compiles
 * this file and diag_peak.c as they are. DIAG_PEAK_STEP() is the decision logic in one
 * piece; a later acting rule can use it and act on its return value (where it may run
 * is then that task's question - the update is not PWM-interrupt code).
 *
 * Hard bound on the update's share of the CPU (M1c, 2026-12-04, after build 13 did not
 * start: with every sample not quiet the update ran in every PWM cycle and the main loop
 * got nothing). ISR1 hands a sample to the update only while a budget lasts
 * (diag_peak_admit); the 1 ms tick refills the budget with `refill`. So at most `refill`
 * updates run between two 1 ms ticks, for any input - and if the 1 ms tick itself is held
 * off, nothing is refilled. Samples that were not quiet but found no budget are counted
 * in `ringed` only: they are not in the peaks and counters. `refill` is 0 from reset until
 * the firmware's zero levels are valid (diag.c): before that nothing is ringed or pended.
 *
 * Quantity: per channel |raw - zero level|, in raw 12-bit ADC counts, BEFORE the
 * common-mode step of motor.c. "Above a level" means strictly greater.
 */
#ifndef DIAG_PEAK_H_
#define DIAG_PEAK_H_

#include <stdint.h>

// Candidate levels, raw counts (report 3.3; 2026-12-04; candidates to be judged from the
// counters, not protection values - nothing trips on them)
// (M2, 2026-12-04: three more, for the trip decision of M4 - 816 counts were seen at 8 A
// battery and 1249 at about 12 A on the stand, so 800 is too low to be a trip level)
#define DIAG_PEAK_LEVELS        6u
#define DIAG_PEAK_LEVEL_0       650u
#define DIAG_PEAK_LEVEL_1       800u
#define DIAG_PEAK_LEVEL_2       1200u
#define DIAG_PEAK_LEVEL_3       1400u
#define DIAG_PEAK_LEVEL_4       1600u
#define DIAG_PEAK_LEVEL_5       1800u
#define DIAG_PEAK_LEVEL_SPLIT    1300u       // M14: splits the band between levels 2 and 3 (count_split, pair_split)
#define DIAG_PEAK_BANDS         (DIAG_PEAK_LEVELS + 1u)     // band 0 = not above any level
// A channel at a rail: raw <= 8 or raw >= 4087 (12-bit converter), counted only while
// the drive is enabled
#define DIAG_PEAK_RAIL_LOW      8u
#define DIAG_PEAK_RAIL_HIGH     4087u
// the same test in one compare (ISR1's rail latch, diag.h DIAG_RAIL_LATCH)
#define DIAG_AT_RAIL(raw)       (((uint32_t) (raw) - (DIAG_PEAK_RAIL_LOW + 1u)) > (DIAG_PEAK_RAIL_HIGH - DIAG_PEAK_RAIL_LOW - 2u))

// return value of diag_peak_step(): what this sample was, over all three channels
#define DIAG_PEAK_EV_ABOVE(l)   (1u << (l))             // a channel above level l (bits 0-5)
#define DIAG_PEAK_EV_RAIL       (1u << 6)               // a channel at a rail, drive enabled
#define DIAG_PEAK_EV_PAIR(l)    (1u << (8u + (l)))      // same channel above level l in this and the previous sample (bits 8-13)
#define DIAG_PEAK_EV_RAIL_PAIR  (1u << 14)              // same channel at a rail in this and the previous sample

// Results and state in one struct, read by address over the debug link.
// seq is odd while it is being written: a reader takes seq, the struct, seq again and
// keeps the copy only if both are equal and even.
typedef struct {
    uint32_t seq;                               // offset 0
    uint32_t clear_ms;                          // 4: ui32_ms_counter when the struct was last cleared
    // state (first, so that the per-sample test reaches it with short offsets). A raw value
    // inside [win_lo, win_lo + win_width] is not a new peak, not above level 0 and not at
    // a rail: nothing to do for that channel.
    uint16_t win_lo[3];                         // 8
    uint16_t win_width[3];                      // 14
    uint8_t  prev[3];                           // 20: the sample before, per channel: bits 0-2 its band, bit 3 at a rail,
                                                //     bit 4 above DIAG_PEAK_LEVEL_SPLIT
    uint8_t  reserved0;                         // 23
    // results
    uint32_t ringed;                            // 24: samples found not quiet (counted where they are found)
    uint32_t updated;                           // 28: of those, samples the update has handled. ringed - updated,
                                                //     read while nothing is happening, = samples NOT in the peaks
                                                //     and counters (no budget left, or lost on the way)
    uint16_t peak[3];                           // 32: largest |raw - zero| per channel (I1, I2, I3) since the clear
    uint16_t zero[3];                           // 38: the zero levels in use (diag_peak_set_zero)
    // Per channel, by BAND of that channel's deviation: 1 = above 650 up to 800, 2 = above
    // 800 up to 1200, 3 = up to 1400, 4 = up to 1600, 5 = up to 1800, 6 = above 1800.
    // Samples above level l = the sum of the bands l + 1 ... 6. Index 0 is bookkeeping
    // (the sample after one above).
    uint32_t count[3][DIAG_PEAK_BANDS];         // 44
    // Two in a row on the same channel: band = the lower of this sample's and the previous
    // sample's. Pairs above level l = the sum of the bands l + 1 ... 6.
    uint32_t pair[3][DIAG_PEAK_BANDS];          // 128
    uint32_t rail_count[3];                     // 212: samples at a rail with the drive enabled, per channel
    uint32_t rail_pair[3];                      // 224: of those, the previous sample of that channel was one too
    uint8_t  rewin;                             // 236: state - the windows must be recomputed at the next update
    uint8_t  budget;                            // 237: state - updates still allowed before the next 1 ms tick
    uint8_t  refill;                            // 238: updates allowed per 1 ms tick. 0 from reset = statistics
                                                //      off (zero levels not valid yet); then DIAG_PEAK_BUDGET
    uint8_t  reserved;
    // M14: the band above 1200 up to 1400 split at DIAG_PEAK_LEVEL_SPLIT, summed over the three
    // channels (both stop at 65535). Samples above 1200 up to 1300 = count[.][3] summed - count_split.
    uint16_t count_split;                       // 240: samples above 1300 up to 1400 counts
    uint16_t pair_split;                        // 242: two in a row on the same channel, the lower of the two there
} diag_peak_t;

typedef char diag_peak_size_check[(sizeof(diag_peak_t) == 244) ? 1 : -1];  // layout is read by address (log entry)  // layout is read by address (log entry)

// The part of a step that changes the struct (diag_peak.c; on the controller ordinary
// flash code, called only for a sample that is a new peak, above a level, at a rail, or
// that follows such a sample). raw01 = raw0 | raw1 << 16; raw2_en = raw2 | enabled << 16.
uint16_t diag_peak_update(diag_peak_t *p, uint32_t raw01, uint32_t raw2_en);

// Sets the three zero levels (and the windows that follow from them). Call it when they
// change; the zero levels are part of the state so that a step needs only the raw values.
void diag_peak_set_zero(diag_peak_t *p, uint16_t zero0, uint16_t zero1, uint16_t zero2);

// Everything back to zero except the zero levels; the sequence counter moves on and
// ends even. May be cut in two by the interrupt that runs diag_peak_step(): see diag_peak.c.
void diag_peak_clear(diag_peak_t *p, uint32_t now_ms);

static inline __attribute__((always_inline)) uint8_t diag_peak_in_window(const diag_peak_t *p, uint8_t c, uint16_t raw)
{
    return (uint16_t) (raw - p->win_lo[c]) <= p->win_width[c];
}

// A quiet sample: every channel inside its window. It is not a new peak, not above a
// level and not at a rail; it needs no update.
#define DIAG_PEAK_QUIET(p, raw0, raw1, raw2) \
    (diag_peak_in_window((p), 0, (raw0)) && diag_peak_in_window((p), 1, (raw1)) && diag_peak_in_window((p), 2, (raw2)))

// Updates allowed between two 1 ms ticks (19 PWM cycles) once the statistics are on.
// 2 = one two-in-a-row pair can still be seen in every millisecond of a saturated stretch.
#define DIAG_PEAK_BUDGET        2u

// ISR1, for a sample that is not quiet: counts it and says whether it may go to the
// update. Straight-line. The 1 ms tick does p->budget = p->refill.
static inline __attribute__((always_inline)) uint8_t diag_peak_admit(diag_peak_t *p)
{
    p->ringed++;
    uint8_t left = p->budget;
    if (left == 0u) return 0;
    p->budget = (uint8_t) (left - 1u);
    return 1;
}

// The sample before the one about to be updated was quiet (or was lost): no pair may be
// counted across it. To be called before diag_peak_update() whenever the previous
// sample was not updated.
void diag_peak_gap(diag_peak_t *p);

// One sample of the three channels, test and update in one piece (host test; a later
// acting rule). raw: the three 12-bit results; enabled: the drive is switching (asked
// only when needed). Updates *p, returns the DIAG_PEAK_EV_* bits of this sample.
#define DIAG_PEAK_STEP(p, raw0, raw1, raw2, enabled) \
    (DIAG_PEAK_QUIET((p), (raw0), (raw1), (raw2)) ? (diag_peak_gap(p), (uint16_t) 0) \
     : diag_peak_update((p), (uint32_t) (raw0) | ((uint32_t) (raw1) << 16), (uint32_t) (raw2) | ((uint32_t) ((enabled) ? 1u : 0u) << 16)))

#endif /* DIAG_PEAK_H_ */
