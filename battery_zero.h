// SPDX-License-Identifier: GPL-3.0-only
/*
 * Zero level of the battery-current channel (hub task M8, 2026-12-04; Ivan: "yes, remove
 * the offset").
 * Controller 2 reads 3 steps (0.16 A nominal each) with no current flowing: 3 by hand,
 * 2.99 / 2.98 / 2.83 as standstill means of three ride summaries of build 34. The display
 * showed 0.4 A at rest and every battery-current limit acted about 0.5 A below its value.
 *
 * The level is measured ONCE per power-on, with the drive off, before the firmware can
 * enable the drive (that needs the display's configuration and one second more):
 * BATT_ZERO_SAMPLES readings at 100 Hz after BATT_ZERO_SKIP. It is used only if
 *   - the mean is inside 0 ... BATT_ZERO_MAX_15B (6 steps = 0.96 A nominal), and
 *   - the readings lie within BATT_ZERO_SPREAD_15B of each other (3 steps);
 * otherwise the zero stays 0 - the reading is then what it was before this change - and
 * the status says why. So a start with current flowing, a faulty amplifier, or noise
 * cannot move the limits by more than 6 steps, and only towards "limit acts later by
 * at most the offset that was measured at rest".
 * A controller whose amplifier rests at its lower rail reads 0: zero 0, nothing changes.
 *
 * NO LIMIT VALUE CHANGES. Every BATTERY-current limit compares the same numbers as before;
 * the reading they are compared with is lower by the zero, so each acts later by the zero.
 * NOT so the phase-current estimate (systick.c: reading x 256 / duty) and the start-up
 * limiter that uses it: scaled by 256 / duty the zero would be amps of phase current at a
 * start, so that estimate keeps the reading without the subtraction
 * (ui8_adc_battery_current_raw) and acts as before (M8b, independent review F1).
 * Scale (0.16 A per step nominal) untouched.
 *
 * Units: "15b" = the 12-bit result << 3, as ui32_adc_battery_current_15b; one step of the
 * battery reading (ui8_adc_battery_current_filtered) = 32 of these.
 * No hardware access: tools/diag/zero_test.c compiles this file as it is.
 */
#ifndef BATTERY_ZERO_H_
#define BATTERY_ZERO_H_

#include <stdint.h>

#define BATT_ZERO_SKIP          16u     // readings ignored first (0.16 s)
#define BATT_ZERO_SAMPLES       64u     // readings averaged (0.64 s)
#define BATT_ZERO_MAX_15B       (6u * 32u)  // largest zero accepted: 6 steps (2026-12-04; measured: 3)
#define BATT_ZERO_SPREAD_15B    (3u * 32u)  // largest difference between two of the readings: 3 steps = 12 counts of the 12-bit result

#define BATT_ZERO_MEASURING     0u      // zero in use: 0
#define BATT_ZERO_IN_USE        1u      // the measured zero is subtracted
#define BATT_ZERO_OUTSIDE       2u      // mean above the window: zero 0
#define BATT_ZERO_UNSTEADY      3u      // readings too far apart: zero 0
#define BATT_ZERO_DRIVE_ON      4u      // the drive was enabled before the measurement ended: zero 0

typedef struct {
    uint32_t sum;
    uint16_t min, max;
    uint16_t zero_15b;      // the zero in use (0 unless status is BATT_ZERO_IN_USE)
    uint16_t mean_15b;      // what was measured, also when it was rejected
    uint8_t  count;
    uint8_t  status;        // BATT_ZERO_*
} batt_zero_t;

// One reading (100 Hz, main loop). sample_15b: the raw reading with no zero subtracted
// (it is, while the status is BATT_ZERO_MEASURING). Returns 1 when the measurement has
// just ended, whatever the outcome.
static inline uint8_t batt_zero_step(batt_zero_t *z, uint32_t sample_15b, uint8_t drive_off)
{
    if (z->status != BATT_ZERO_MEASURING) return 0;
    if (!drive_off) {
        if (z->count == 0u) return 0;       // not begun (the first control pass has not run yet)
        z->status = BATT_ZERO_DRIVE_ON;
        return 1;
    }
    uint8_t n = z->count;
    z->count = (uint8_t) (n + 1u);
    if (n < BATT_ZERO_SKIP) return 0;
    if (sample_15b > 0xFFFFu) sample_15b = 0xFFFFu;
    if (n == BATT_ZERO_SKIP) {
        z->sum = 0;
        z->min = 0xFFFFu;
        z->max = 0;
    }
    z->sum += sample_15b;
    if (sample_15b < z->min) z->min = (uint16_t) sample_15b;
    if (sample_15b > z->max) z->max = (uint16_t) sample_15b;
    if (n < (BATT_ZERO_SKIP + BATT_ZERO_SAMPLES - 1u)) return 0;
    uint32_t mean = (z->sum + BATT_ZERO_SAMPLES / 2u) / BATT_ZERO_SAMPLES;
    z->mean_15b = (uint16_t) mean;
    if ((uint16_t) (z->max - z->min) > BATT_ZERO_SPREAD_15B) {
        z->status = BATT_ZERO_UNSTEADY;
    } else if (mean > BATT_ZERO_MAX_15B) {
        z->status = BATT_ZERO_OUTSIDE;
    } else {
        z->zero_15b = (uint16_t) mean;
        z->status = BATT_ZERO_IN_USE;
    }
    return 1;
}

#endif /* BATTERY_ZERO_H_ */
