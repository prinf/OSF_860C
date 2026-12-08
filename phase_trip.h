// SPDX-License-Identifier: GPL-3.0-only
/*
 * Phase-current trip (hub task M14 item 1, "M4", 2026-12-04; ebike-docs
 * research/foc/next-build-analysis-2026-12-04, section 4; Ivan's decision of that day:
 * 1400 counts, twice in a row). THIS ACTS ON THE DRIVE. It replaces the old phase peak
 * trip of ISR1 (2240 counts, a level the measurement cannot reach).
 *
 * In ISR1 (motor.c), every PWM cycle: the three phase currents after the common-mode
 * step, squared, against the level squared. Above it in two consecutive cycles with the
 * drive enabled -> PWM off at once, ui8_motor_enabled = 0, phase_trip_hold = 1.
 * Here, once per millisecond (1 kHz tick): the trip is counted with its circumstances,
 * re-enabling stays blocked for PHASE_TRIP_BLOCK_MS, then the hold is released and the
 * ordinary re-enable rule of ebike_app.c applies (target above 0, motor below 160 erps).
 * NOT latched, no error code - except:
 *   the third trip within PHASE_TRIP_WINDOW_MS, or
 *   a trip whose two cycles both had the same channel at a rail of the converter
 *   -> the old latched fault (fault_phase_current_peak: E07 until power-off).
 *
 * The level compares the value AFTER the common-mode step (the mean of the three channels
 * taken off each), as the old trip did; the peak-hold statistics (diag_peak.h) count
 * |raw - zero| BEFORE it. With three currents that sum to zero the two are the same; the
 * difference is the channels' gain mismatch (estimate: up to 35 counts at 1400).
 * A single channel stuck at a rail with the two others at zero reads 2/3 of its deviation
 * after the step (about 1360 counts): just under 1400, so that sensor fault alone does not
 * trip at the start level.
 *
 * No hardware access and no globals: tools/diag/trip_test.c compiles this file and
 * phase_trip.c as they are.
 */
#ifndef PHASE_TRIP_H_
#define PHASE_TRIP_H_

#include <stdint.h>

// SAFETY VALUE. Counts = raw 12-bit ADC steps of a phase channel (25 per amp assumed, not
// calibrated: about 56 A). The level in force can be set lower over the debug link
// (phase_trip.lower_by), never higher than this.
#define PHASE_TRIP_LEVEL_MAX        1400u
#define PHASE_TRIP_BLOCK_MS         500u        // no re-enable for this long after a trip
#define PHASE_TRIP_WINDOW_MS        60000u      // the third trip within this latches
#define PHASE_TRIP_LATCH_COUNT      3u
// a channel at a rail: as diag_peak.h
#define PHASE_TRIP_RAIL_LOW         8
#define PHASE_TRIP_RAIL_HIGH        4087

#define PHASE_TRIP_READY            0u
#define PHASE_TRIP_BLOCKED          1u          // a trip happened, re-enable blocked
#define PHASE_TRIP_LATCHED          2u          // latched fault set (E07), power-off to clear

// One trip in two words.
//   w[0]: bits 0-9 erps (stops at 1023), 10-17 duty step (254 = 100 %, PWM_DUTY_CYCLE_MAX), 18-25 battery reading
//         (filtered, zero taken off); bit 26 (from builds 175 - 181, M19b; 0 in older records): the trip is of the
//         RELEASE CLASS (phase_trip_release below)
//   w[1]: 3 x 10 bits (bits 0-9 I1, 10-19 I2, 20-29 I3): raw - zero in the cycle of the cut, in
//         units of 4 counts, two's complement (stops at -2048 / +2044 counts); bit 30: a channel
//         at a rail in both cycles; bit 31: this trip latched the fault
#define PHASE_TRIP_EV_RAIL_BIT      (1u << 30)  // in w[1]
#define PHASE_TRIP_EV_LATCH_BIT     (1u << 31)  // in w[1]
#define PHASE_TRIP_EV_RELEASE_BIT   (1u << 26)  // in w[0]

// RELEASE CLASS of a trip (M19b; ebike-docs research/foc/angle-owner-design-2026-12-05: README 3.2, critique F7 / F8 /
// F10). OBSERVE AND CLASSIFY ONLY: it changes nothing of the trip, its block, its re-enable or the E07 latch.
// A trip is of the release class when the motor turns at 250 erps or more and the duty is under half the duty that
// speed needs: the motor is then a generator above its base speed, its current mostly Id from the back-EMF.
//   - "needed" at a FIXED 54.6 V (the 13S pack full): its smallest value, so the fewest trips are classed release, and
//     no pack reading (0 at the start, a glitch) can move a trip into the class (F7);
//   - the speed is the SMALLER of the hall speed and the PLL's filtered speed, so that one spurious hall edge (half an
//     interval, twice the speed) cannot class a motoring trip as release (F8);
//   - integer form without division or overflow (F10): needed = erps * 254 / (5.26 erps/V * 54.6 V), and
//     duty < needed / 2  <=>  574392 * duty < 254000 * erps. With duty <= 255 and erps <= 1023 both sides < 2^32.
#define PHASE_TRIP_RELEASE_ERPS     250u
#define PHASE_TRIP_RELEASE_DUTY_K   574392u     // 2 x 5.26 erps per volt (the model fit's base speed) x 54.6 V x 1000
#define PHASE_TRIP_RELEASE_ERPS_K   254000u     // 254 duty steps (the duty at 100 %) x 1000
#define PHASE_TRIP_VEL_PER_ERPS     67          // the PLL velocity per erps (LEAD_TRIM_VEL_PER_ERPS; systick.c checks they agree)
// PHASE_TRIP_EV_RELEASE_BIT or 0. erps_hall: the application's speed; erps_pll: the PLL's filtered speed in erps;
// duty: the duty step (0 ... 255) at the trip.
uint32_t phase_trip_release(uint32_t erps_hall, uint32_t erps_pll, uint32_t duty);

// RAM, address from the map; read and (lower_by only) written over the debug link
typedef struct {
    uint16_t lower_by;          // 0: THE SETTING: counts taken off PHASE_TRIP_LEVEL_MAX. Start 0. The level can only
                                //    be set DOWN: no value written here gives a level above the compiled one
    uint16_t level;             // 2: the level in force = PHASE_TRIP_LEVEL_MAX - lower_by, not below 0
    uint8_t  count;             // 4: trips since power-on (stops at 255)
    uint8_t  state;             // 5: PHASE_TRIP_READY / BLOCKED / LATCHED
    uint16_t block_ms;          // 6: milliseconds of the block left
    uint32_t t_last;            // 8: millisecond counter at the last trip ...
    uint32_t t_before;          // 12: ... and at the one before it
    uint32_t first[2];          // 16: the first trip since power-on
    uint32_t last[2];           // 24: the last one
} phase_trip_t;                 // 32 bytes

#define PHASE_TRIP_OUT_RELEASE      1u          // clear ISR1's hold flag: the block is over
#define PHASE_TRIP_OUT_LATCH        2u          // set the latched fault
#define PHASE_TRIP_OUT_NEW          4u          // a new trip: call phase_trip_event() now

// Once per millisecond. hold: ISR1's flag - it cut the PWM and nothing has released it yet.
uint8_t phase_trip_step(phase_trip_t *t, uint32_t now_ms, uint32_t hold);

// At a new trip, right after phase_trip_step() said so. where = erps | duty step << 10 |
// battery reading << 18 (the caller keeps erps at 1023 or below). sample[2][3]: ISR1's two
// cycles (the one before the cut, the cut): raw - zero of the three channels, x 8.
// bias[3]: the channels' zero levels. Returns PHASE_TRIP_OUT_LATCH or 0.
uint8_t phase_trip_event(phase_trip_t *t, uint32_t where, const volatile int16_t *sample, const volatile uint16_t *bias);

#endif /* PHASE_TRIP_H_ */
