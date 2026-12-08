// SPDX-License-Identifier: GPL-3.0-only
/*
 * The Id regulator's ride page (hub task M18, task 4; ebike-docs research/foc/stage2-design-analysis-2026-12-05,
 * B.5). REG VARIANT ONLY (diag.h: DIAG_REG_VARIANT). Observe only.
 *
 * One flash page of counters about the regulator in its ride variant (foc_act.h), saved with the ride record:
 * how long it was armed and acting, why its runs ended and what held it, where its angle was per cell of the
 * ride record's own grid, the reversals of its angle, and - if a session latch came - which one and the moment.
 * With the ride record's corrected-frame cells (diag_ride.h) this is the verdict on a ride with the regulator.
 *
 * WHERE IT IS SAVED (diag_store.h, hub's ruling 2026-12-05): the diagnostics region has no free page, so in the
 * reg image the extension page (high-speed cells) always goes to extension place 0 and this page to extension
 * place 1 (0x10010F00). The first 12 bytes are the extension page's (magic, session, gen); the MAGIC NUMBER
 * tells the two page types apart, `type` names this layout.
 *
 * Filled once per 200 Hz pass by diag_ride_tick() (diag.c), which stands still while a save runs. No hardware
 * access and no globals: tools/diag/ride_test.c compiles this file and foc_page.c as they are.
 */
#ifndef FOC_PAGE_H_
#define FOC_PAGE_H_

#include <stdint.h>
#include "foc_act.h"

#define FOC_PAGE_MAGIC          0x4D554752u     // "RGUM" (the extension page: "XSUM")
#define FOC_PAGE_TYPE           1u              // this layout
#define FOC_PAGE_BYTES          256u
#define FOC_PAGE_CRC_OFFSET     254u            // CRC16 (common.c) over bytes 0..253
#define FOC_PAGE_EXITS          14u             // causes 0 ... 13 (FOC_ACT_WHY_*; 0 = the mode byte was written to 0)
#define FOC_PAGE_HOLDS          10u             // causes 0 ... 9 (FOC_ACT_HOLD_*; 0 is not counted)
#define FOC_PAGE_SPEED_BANDS    4u              // the ride record's grid (diag_ride.h): the caller gives the band numbers;
                                                // band 0 here also holds the passes at 50 ... 59 erps
#define FOC_PAGE_BATT_BANDS     3u

typedef struct {
    uint32_t n;                 // passes with the angle applied (state "act")
    int32_t  angle_sum;         // sum of the applied angle, 65536 = 360 deg: the cell's mean angle = angle_sum / n
} foc_page_cell_t;

typedef struct {
    uint32_t magic;             // 0: written when the page is saved, as session and gen:
    uint32_t session;           // 4: the power-on it belongs to ...
    uint32_t gen;               // 8: ... and the ride record it was saved with
    uint16_t type;              // 12: FOC_PAGE_TYPE
    uint16_t build_id;          // 14
    uint32_t passes;            // 16: 200 Hz passes counted here (none while a save runs)
    uint32_t passes_armed;      // 20: mode byte 1 or 2
    uint32_t passes_acting;     // 24: state "act": the angle applied
    uint32_t passes_pinned;     // 28: of those, with the duty pinned (FOC_ACT_F_PINNED)
    uint32_t passes_giving;     // 32: giving the angle back (FOC_ACT_F_GIVING)
    uint32_t passes_at_hi;      // 36: the integrator at the upper bound in force
    uint32_t passes_at_lo;      // 40: at the lower bound in force
    uint16_t entries;           // 44: runs started (dry or act; stops at 65535, as every 16-bit count here)
    uint16_t hall_offs;         // 46: times a hall error switched it off until the drive had been off
    uint16_t exits[FOC_PAGE_EXITS];     // 48: runs ended, by the cause shown in the pass they ended
    uint16_t holds[FOC_PAGE_HOLDS];     // 76: passes held while running, by cause
    foc_page_cell_t cell[FOC_PAGE_SPEED_BANDS][FOC_PAGE_BATT_BANDS];    // 96
    int16_t  angle_max;         // 192: largest and ...
    int16_t  angle_min;         // 194: ... smallest applied angle
    uint16_t reversals;         // 196: reversals of the applied angle by 2 deg or more (foc_act.h)
    uint8_t  hunt_max;          // 198: the largest number of them inside 5 s (of any kind: no latch by itself since M18c)
    uint8_t  trips_acting;      // 199: phase-current trips counted with the angle applied or on its way back
    // ---- the session latch, if one came: the moment (the pass in which this page first saw it)
    uint8_t  latch;             // 200: FOC_ACT_ABORT_*: 1 runaway, 6 hunting, 7 second trip; 0 = none
    uint8_t  latch_duty;        // 201: duty step
    uint8_t  latch_reading;     // 202: battery reading
    uint8_t  mode;              // 203: the mode byte at the last pass counted (0 off, 1 dry, 2 armed)
    uint32_t latch_pass;        // 204: `passes` at that moment
    uint16_t latch_erps;        // 208
    int16_t  latch_id;          // 210: corrected-frame means, raw count x 8
    int16_t  latch_iq;          // 212
    int16_t  latch_angle;       // 214: the applied angle
    uint16_t mech_reversals;    // 216: GIVE-BACK TURNS (foc_act.h; from build 165. Builds 157 / 161: reversals "of the latching kind";
                                //      0 in pages of builds 149, 153) ...
    uint8_t  mech_max;          // 218: ... and the largest number of them inside 5 s (3 = the hunting latch; builds 157 / 161: 4)
    uint8_t  start;             // 219: (M18d; 0 in pages of earlier builds) how this power-on began: FOC_ACT_START_* - 1 armed by
                                //      default, 2 off: the brake was held at the start, 4 off: a reset other than a power-on (from
                                //      builds 185 / 189), 3 the mode byte was written over the link since
    // ---- M19b (builds 177 / 181; 0 in pages of earlier builds): the trips as the regulator saw them (foc_act.h)
    uint8_t  trips_counted;     // 220: trips counted toward the session latch by rule T1 (not of the release class: |angle| >= 2 deg; of
                                //      the release class after a fast cut: angle >= +2 deg - such a trip is in both counts)
    uint8_t  trips_release;     // 221: trips of the release class (phase_trip.h), whatever the regulator did
    uint8_t  trip_cut_last;     // 222: FOC_REC_CUT_* (foc_rec.h) of the 128 ... 256 ms before the last trip: what took the duty down
    uint8_t  trip_cut_or;       // 223: the same, ORed over every trip of this power-on
    // ---- M19c (builds 177 / 181): at the voltage ceiling. "At the ceiling with current to spare" = duty step 250 or above
    //      and battery reading + 4 <= its target (field weakening's own condition for "more"), split by what held the
    //      angle low there (first that applies):
    uint32_t ceil_trim_neg;     // 224: passes at the ceiling with current to spare, the lead trim's correction below -1 deg
    uint32_t ceil_reg_neg;      // 228: ... the regulator's applied angle below -1 deg
    uint32_t ceil_rest;         // 232: ... neither
    uint32_t ceil_deficit;      // 236: sum of (target - reading) over the three: the mean deficit = ceil_deficit / (their sum), steps
    uint32_t top_target_cut;    // 240: passes with duty step 250 or above and the target itself above 0 but under the battery limit by more
                                //      than 4 steps (cut by the speed taper, a watt limit, the assist level, ...)
    // ---- M21 (builds 201 / 205; torque axis stage T0-min, ebike-docs research/foc/torque-axis-design-2026-12-05):
    //      the size of the corrected-frame mean current vector, a2 = id^2 + iq^2 (raw count x 8 units, so 8 x counts),
    //      over passes with the drive on, a fresh 64-cycle mean and a speed under FOC_PAGE_AMP_ERPS. Record only.
    uint16_t amp_over[3];       // 244: such passes with a2 >= FOC_PAGE_AMP_1/2/3 squared (800 / 900 / 1000 counts); each stops at 65535
    uint16_t amp2_max;          // 250: the largest a2 >> 16 (amplitude in counts = sqrt(amp2_max x 65536) / 8)
    uint8_t  amp_max_erps;      // 252: ... where it was first reached: speed / 2 (erps; stops at 255)
    uint8_t  amp_max_duty;      // 253: ... and the duty step
    uint16_t crc;               // 254
} foc_page_t;
typedef char foc_page_size_check[(sizeof(foc_page_t) == FOC_PAGE_BYTES) ? 1 : -1];

// what the page keeps between two passes (RAM only)
typedef struct {
    uint8_t  state;             // the regulator's state of the pass before
    uint8_t  abort;
} foc_page_prev_t;

typedef struct {
    uint16_t erps;
    int16_t  id, iq;            // corrected-frame 64-cycle means, raw count x 8
    uint8_t  duty;
    uint8_t  reading;
    uint8_t  speed_band;        // of the ride record's grid
    uint8_t  batt_band;
    // M19b / M19c
    uint8_t  target;            // the duty controller's battery-current target, steps
    uint8_t  batt_max;          // the battery limit in force (ui8_adc_battery_current_max), steps
    int16_t  trim_corr;         // the lead trim's correction (lead_corr_q8_8), 65536 = 360 deg
    uint8_t  trips_counted, trips_release, trip_cut_last, trip_cut_or;     // foc_act's (reg images, foc_act.h)
    // M21
    uint8_t  enabled;           // the drive is on (ui8_motor_enabled)
    uint8_t  fresh;             // id / iq are a new 64-cycle mean this pass
} foc_page_in_t;
#define FOC_PAGE_CEIL_DUTY      250u    // FW_DUTY_TARGET (systick.c checks they agree)
#define FOC_PAGE_CEIL_MARGIN    4u      // FW_ENABLE_CURRENT_MARGIN_ADC (the same)
#define FOC_PAGE_NEG_Q8_8       (-182)  // -1 deg
// M21: the amplitude gate and levels (id / iq in raw count x 8)
#define FOC_PAGE_AMP_ERPS       230u    // only passes under this speed
#define FOC_PAGE_AMP_1          (800 * 8)
#define FOC_PAGE_AMP_2          (900 * 8)
#define FOC_PAGE_AMP_3          (1000 * 8)

// one 200 Hz pass, after the regulator's own
void foc_page_pass(foc_page_t *p, foc_page_prev_t *prev, const foc_act_t *a, const foc_page_in_t *in);

#endif /* FOC_PAGE_H_ */
