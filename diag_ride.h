// SPDX-License-Identifier: GPL-3.0-only
/*
 * Ride summary (hub task M7, 2026-12-04; ebike-docs
 * active/proposals/foc-tracking-regulators.md, section "Ride summary").
 * OBSERVE ONLY: running sums since power-on of what the firmware already measures.
 * Nothing reads them back into the drive; nothing of this runs in a PWM interrupt.
 *
 * One struct of exactly three flash pages (768 bytes). It lives in RAM (diag_ride, address
 * from the map file), is stepped at 200 Hz from update_lead_angle() (the 1 kHz tick's
 * context) and is written to flash behind the two capture slots - by itself at every
 * stop and by the display's Save (diag_store.h has the rules). All values are in the
 * controller's own units.
 *
 * No hardware access and no globals: tools/diag/ride_test.c compiles this file and
 * diag_ride.c as they are. tools/diag/decode.py prints a saved summary; its layout
 * string must follow this struct.
 */
#ifndef DIAG_RIDE_H_
#define DIAG_RIDE_H_

#include <stdint.h>
#include "hall_count.h"         // hall_count_rec_t
#include "foc_shadow.h"         // foc_shadow_cell_t
#include "bus_rec.h"            // bus_rec_t

#define DIAG_RIDE_MAGIC         0x4D555352u     // "RSUM"
#define DIAG_RIDE_VERSION       3u      // 1: build 34 (512 bytes, one place, no session). 2: builds 35-46 (512 bytes:
                                        // session, gen, reset reason, battery zero). 3: 768 bytes - FOC shadow cells,
                                        // phase-peak totals for six bands; the fields behind offset 312 moved
#define DIAG_RIDE_BYTES         768u            // three flash pages
#define DIAG_RIDE_CRC_OFFSET    766u            // CRC16 (common.c) over bytes 0..765

// corrected-frame grid: 4 speed bands x 3 battery bands. Below the first speed edge
// nothing is counted. Edges in erps and in steps of the battery reading (0.16 A nominal).
#define DIAG_RIDE_SPEED_BANDS   4u
#define DIAG_RIDE_BATT_BANDS    3u
#define DIAG_RIDE_ERPS_0        60u     // band 0: 60..109 erps
#define DIAG_RIDE_ERPS_1        110u    // band 1: 110..169
#define DIAG_RIDE_ERPS_2        170u    // band 2: 170..229
#define DIAG_RIDE_ERPS_3        230u    // band 3: 230 and above
#define DIAG_RIDE_BATT_1        31u     // band 0: below 31 steps (5 A nominal)
#define DIAG_RIDE_BATT_2        75u     // band 1: 31..74; band 2: 75 steps (12 A nominal) and above

#define DIAG_RIDE_ERPS_HIGH     180u    // "time above 180 erps"
#define DIAG_RIDE_DUTY_A        200u    // "time above duty 200" (256 = 100 %)
#define DIAG_RIDE_DUTY_B        250u
#define DIAG_RIDE_DUTY_STOP      244u    // "pinned duty" for the split of the time at the lower stop: duty step from
                                        // here up (the value of the lead trim's pinned-duty rule, lead_trim.h)

// flags of one step
#define DIAG_RIDE_F_FW_FREEZE   0x01u   // the field-weakening offset holds the trim's correction
#define DIAG_RIDE_F_STOP_POS    0x02u   // correction at its +7 deg stop
#define DIAG_RIDE_F_STOP_NEG    0x04u   // correction at its -7 deg stop
#define DIAG_RIDE_F_PINNED      0x08u   // the lead trim's pinned-duty rule is in force (mode 3)

typedef struct {
    int32_t  id_sum;            // sum of the corrected-frame Id means, raw ADC counts (rounded from x8)
    int32_t  iq_sum;            // same for Iq
    uint32_t n;                 // means summed. Mean Id of the cell = id_sum / n
} diag_ride_cell_t;

typedef struct {
    // ---- identity; magic, version, build_id are written when the summary is saved
    uint32_t magic;             // 0
    uint16_t version;           // 4
    uint16_t build_id;          // 6
    // ---- time. One "pass" = 5 ms (200 Hz). Passes are not counted while a Save runs.
    uint32_t powered_ms;        // 8: the firmware's millisecond counter at the save
    uint32_t passes;            // 12
    uint32_t passes_on;         // 16: drive enabled
    uint32_t passes_still;      // 20: drive off, motor and wheel speed 0
    // ---- battery reading (filtered, 0.16 A nominal per step), summed per pass
    uint32_t batt_sum;          // 24: all passes            -> x 5 ms x scale = charge
    uint32_t batt_sum_on;       // 28: drive enabled only
    uint32_t batt_sum_still;    // 32: at standstill only    -> / passes_still = the channel's zero level
    uint32_t batt_raw_sum;      // 36: all passes, the reading WITHOUT the zero subtracted (M8; = batt_sum
                                //     in records of builds before 39). batt_sum* below / above have it subtracted
    uint64_t energy_sum;        // 40: sum of battery reading x pack voltage reading (10-bit ADC), all passes
    uint16_t volt_min;          // 48: pack voltage reading, lowest (0 = none seen yet) ...
    uint16_t volt_max;          // 50: ... and highest
    uint16_t erps_max;          // 52
    uint8_t  batt_max;          // 54
    uint8_t  duty_max;          // 55
    // ---- speed and duty, passes with the drive enabled
    uint32_t passes_erps_high;  // 56: above 180 erps
    uint32_t passes_duty_a;     // 60: duty above 200
    uint32_t passes_duty_b;     // 64: duty above 250
    // ---- lead trim (lead_trim.h)
    uint32_t trim_acting;       // 68: passes in which the corrected trim acted (lead_trim_obs.acting == 1)
    uint32_t trim_stop_pos;     // 72: passes with the correction at its upper limit in force, drive enabled (+7 deg in
    uint32_t trim_stop_neg;     // 76: modes 0-2, the corridor's limit in modes 3, 4); same at the lower limit
    uint32_t fw_freeze;         // 80: passes with the correction held by the field-weakening offset
    uint32_t why[16];           // 84: passes per "why not" code of lead_trim_obs (0 = may act; 1 = drive off ...)
    // ---- corrected frame: [speed band][battery band], passes with the drive enabled and a fresh 64-cycle mean
    diag_ride_cell_t cell[DIAG_RIDE_SPEED_BANDS][DIAG_RIDE_BATT_BANDS];    // 148
    // ---- health; the first four are written when the summary is saved
    uint16_t hall_errors;       // 292: hall pattern error counter (537: hall.kind says which were a motor turned backward)
    uint16_t irq0_max;          // 294: longest ISR0 / ISR1, microseconds
    uint16_t irq1_max;          // 296
    uint16_t stack_free;        // 298: bytes of the stack never used
    uint8_t  trim_mode;         // 300: lead-trim mode of the last pass
    uint8_t  system_state_or;   // 301: every bit ui8_m_system_state has shown (error codes)
    uint8_t  faults_or;         // 302: bit 0 latched phase-current fault, bit 1 fast battery-current trip,
                                //      bit 2 (from build 79) a phase-current trip happened (phase_trip.h; not latched by itself)
    uint8_t  saves;             // 303: saves of the summary since power-on, this one included
    // ---- phase current
    uint16_t peak_all[3];       // 304: largest |raw - zero| per channel since power-on (the counters below
    uint16_t peak_count_split;  // 310: start again with every Rest / Capture / Arm start). From build 79: of
                                //      peak_count[2] (above 1200 up to 1400), the samples above 1300 (stops at 65535)
    // Phase-current peak-hold (diag_peak.h) at the save, summed over the three channels. The
    // per-channel table stays in RAM (diag_peak). band[b]: b = 0 above 650 up to 800 counts,
    // 1 up to 1200, 2 up to 1400, 3 up to 1600, 4 up to 1800, 5 above 1800. Samples above a
    // level = the sum of its band and all bands above it.
    uint32_t peak_ringed;       // 312: samples that mattered ...
    uint32_t peak_updated;      // 316: ... and of those, the ones in the counters below (2 per ms at most)
    uint32_t peak_count[6];     // 320: samples per band
    uint32_t peak_pair[6];      // 344: of those, two in a row on the same channel (band = the lower of the two)
    uint32_t peak_rail_count;   // 368: samples at a rail with the drive enabled
    uint32_t peak_rail_pair;    // 372
    uint16_t peak_zero[3];      // 376: the zero levels in use
    uint16_t peak_pair_split;   // 382: from build 79: of peak_pair[2], the pairs with both samples above 1300
    // ---- FOC shadow (foc_shadow.h): the forced integrator value per [speed band][battery band],
    // the same bands as `cell` above; one sample per millisecond with the drive enabled, 60 erps and above
    // image 1 (537): no cells (shadow_format 0xFF); the hall counters stand there (hall_count.h)
    // image 2 (DIAG_BUS_REC): the bus record behind them (bus_rec.h), at 464
    union {
        foc_shadow_cell_t shadow[DIAG_RIDE_SPEED_BANDS][DIAG_RIDE_BATT_BANDS];     // 384
        struct {
            hall_count_rec_t hall;      // 384
            bus_rec_t bus;              // 464
        };
    };
    int64_t  corr_sum;          // 672: sum of the trim's correction (65536 = 360 deg), drive enabled
    // ---- which power-on this record belongs to (diag_store.h)
    uint32_t session;           // 680: counts the power-ons that wrote a record; one record set per session
    uint32_t gen;               // 684: grows with every record ever written: the newest record has the largest
    uint16_t reset_reason;      // 688: SCU reset status found at this start-up (0x01 power-on, 0x02 master reset,
                                //      0x04 software, 0x08 lockup, 0x10 flash, 0x20 WATCHDOG, 0x40 clock loss, 0x80 RAM parity)
    uint16_t batt_zero_15b;     // 690: the battery channel's zero in use, 32 = one step (battery_zero.h)
    uint16_t batt_zero_mean_15b; // 692: what was measured at power-on, also when it was rejected
    uint8_t  batt_zero_status;  // 694: 0 measuring, 1 in use, 2 rejected: above 6 steps, 3 rejected: unsteady,
                                //      4 rejected: the drive came on first
    uint8_t  cell_saturated;    // 695: 1 = a cell's Id / Iq sum reached the end of 32 bits and stopped (its
                                //      count stopped with it, so the mean stays right)
    uint32_t shadow_samples;    // 696: FOC shadow: samples computed since power-on ...
    uint32_t shadow_skipped;    // 700: ... and milliseconds without one
    uint8_t  shadow_enable;     // 704: the shadow's switch at the save (1 on, 0 off)
    uint8_t  batt_scale_num;    // 705: battery-current scale in use: real amps = steps x 0.16 x num / den
    uint8_t  batt_scale_den;    // 706: (battery_scale.h; 0 / 0 in records of builds before 51: 0.16 A per step)
    uint8_t  trip_count;        // 707: phase-current trips since power-on (phase_trip.h; from build 79; stops at 255)
    // ---- lead trim, M9 (lead_trim.h)
    uint32_t mode_passes[5];    // 708: passes in each lead-trim mode 0 ... 4 (all passes)
    uint32_t trim_pinned;       // 728: passes with the pinned-duty rule in force, drive enabled
    uint16_t hall_latches;      // 732: times the trim's hall latch was set since power-on (time latched: why[11])
    uint8_t  irq0_unseen;       // 734: core cycles (32 = 1 us) of ISR0 / ISR1 that irq0_max / irq1_max do not
    uint8_t  irq1_unseen;       // 735: see (motor.h); 0 in records before build 63, where they were 90 / 56.
                                // C5 (501 / 505 / 509 and on): instead the longest watchdog gap WITHOUT a page operation, u16 LE, watchdog clock cycles (32.768 kHz),
                                // taken at the record's seal: a save's own passes show in the NEXT record of the power-on
    uint8_t  store_failed;      // 736: bit p = summary place p could not be written (a page failed) in this or an
                                //      earlier power-on and has not been written since (diag_store.h; from build 67)
    uint8_t  shadow_format;     // 737: format of the shadow cells (foc_shadow.h): 0 = builds 47-66, 1 = from build 67,
                                //      2 = from build 87: as 1, and I_f no longer contains the resistance term
    uint16_t shadow_full;       // 738: bit 3 x speed band + battery band = that shadow cell is at its end and took
                                //      no more samples (its means stay right). With the rail latch (next base D2,
                                //      from 501 / 505 / 509 on, which have no shadow cells): the samples with a phase
                                //      channel at a rail, the drive on, since power-on - every one; stops at 65535
    uint16_t wdt_gap_max;       // 740: longest gap between two watchdog services since power-on, in cycles of the
                                //      32.768 kHz watchdog clock; the reset comes at 500 (diag.h; from build 75)
    uint16_t wdt_gap_page_max;  // 742: longest gap that contained a flash page - pages of EARLIER saves of this
                                //      power-on: the record is sealed before its own pages are written
    uint32_t trip_first[2];     // 744: the first phase-current trip of this power-on and ...
    uint32_t trip_last[2];      // 752: ... the last: erps, duty, battery reading | the three raw - zero, flags;
                                //      packed as phase_trip.h says (0 = none)
    // ---- the time at the lower stop (trim_stop_neg) split in three (M14 item 2; from build 83). Two 24-bit
    // counters of passes, low 16 bits and high 8; the third part is what is left:
    //   frozen:  the field-weakening offset holds the correction there (the trim is not pushing)
    //   pinned:  not frozen, duty step at DIAG_RIDE_DUTY_STOP or above (the stop is the floor under the assist)
    //   neither: trim_stop_neg - frozen - pinned (the stop costs lead the trim would take off)
    uint16_t stop_frozen_lo;    // 760
    uint16_t stop_pinned_lo;    // 762
    uint8_t  stop_frozen_hi;    // 764
    uint8_t  stop_pinned_hi;    // 765

    uint16_t crc;               // 766
} diag_ride_t;

typedef char diag_ride_size_check[(sizeof(diag_ride_t) == DIAG_RIDE_BYTES) ? 1 : -1];

// ---- extension page: high-speed cells (M14 item 4, 2026-12-04; ebike-docs
// research/foc/next-build-analysis-2026-12-04, 1.5 C; from build 91). OBSERVE ONLY.
// One flash page of its own beside the record (diag_store.h). Above DIAG_EXT_ERPS_0 the FOC shadow's
// samples (one per millisecond, drive enabled) are summed RAW per [speed band][battery band], so that
// the host can fit any constant: V - (R i + w L i + w psi + dead time) with the cell's own mean speed.
// Speed bands: 230-259 / 260-289 / 290-329 / 330 erps and above; battery: below / from 75 steps.
#define DIAG_EXT_MAGIC          0x4D555358u     // "XSUM"
#define DIAG_EXT_BYTES          256u
#define DIAG_EXT_CRC_OFFSET     254u            // CRC16 (common.c) over bytes 0..253
#define DIAG_EXT_SPEED_BANDS    4u
#define DIAG_EXT_ERPS_0         230u
#define DIAG_EXT_ERPS_1         260u
#define DIAG_EXT_ERPS_2         290u
#define DIAG_EXT_ERPS_3         330u
#define DIAG_EXT_BATT           75u             // steps of the battery reading (12 A nominal)
#define DIAG_EXT_DUTY_A         244u            // duty step: time at this and above ...
#define DIAG_EXT_DUTY_B         250u            // ... and at this and above, per speed band
// A cell takes no more samples at this count (8.7 minutes in one cell): every sum then still fits
// 32 bits for any input (largest term 4096 per sample). n == DIAG_EXT_CELL_MAX says so.
#define DIAG_EXT_CELL_MAX       0x7FFFFu

typedef struct {
    uint32_t n;                 // samples
    uint32_t erps_sum;          // erps: the cell's mean speed = erps_sum / n
    int32_t  id_sum, iq_sum;    // rotor-frame currents, raw counts (rounded from x 8)
    int32_t  vd_sum, vq_sum;    // the applied vector, rotor frame, compare counts (rounded from c16)
    uint32_t fw_sum;            // field-weakening offset of the lead, 65536 = 360 deg
} diag_ext_cell_t;              // 28 bytes

typedef struct {
    uint32_t magic;             // 0: written when the page is saved, as session and gen:
    uint32_t session;           // 4: the power-on it belongs to ...
    uint32_t gen;               // 8: ... and the record it was saved with (the record's session and gen)
    diag_ext_cell_t cell[DIAG_EXT_SPEED_BANDS][2];      // 12
    uint16_t duty_ms[DIAG_EXT_SPEED_BANDS][2];  // 236: milliseconds (samples) with the duty step at DIAG_EXT_DUTY_A /
                                                //      DIAG_EXT_DUTY_B or above, per speed band (each stops at 65535)
    uint16_t reserved;          // 252
    uint16_t crc;               // 254
} diag_ext_t;
typedef char diag_ext_size_check[(sizeof(diag_ext_t) == DIAG_EXT_BYTES) ? 1 : -1];

// one sample of the FOC shadow with the drive enabled; nothing happens below DIAG_EXT_ERPS_0
void diag_ext_add(diag_ext_t *x, uint32_t erps, uint32_t battery, uint32_t duty, const foc_shadow_out_t *o, uint32_t fw);

// what one 200 Hz pass sees
typedef struct {
    uint16_t adc_voltage;       // pack voltage reading, 10-bit ADC
    uint16_t erps;
    int16_t  id_corr;           // lead_trim_obs: corrected-frame means, raw count x 8
    int16_t  iq_corr;
    int16_t  corr_q8_8;         // the trim's correction
    uint8_t  battery;           // filtered battery reading, zero level subtracted
    uint8_t  battery_raw;       // the same without the subtraction
    uint8_t  duty;              // duty step, 256 = 100 %
    uint8_t  enabled;           // drive enabled
    uint8_t  standstill;        // drive off, motor and wheel speed 0
    uint8_t  fresh;             // a new 64-cycle mean arrived this pass
    uint8_t  flags;             // DIAG_RIDE_F_*
    uint8_t  why;               // lead_trim_obs.why
    uint8_t  acting;            // lead_trim_obs.acting
    uint8_t  mode;              // lead_trim_obs.mode
    uint8_t  system_state;
    uint8_t  faults;
} diag_ride_in_t;

void diag_ride_step(diag_ride_t *r, const diag_ride_in_t *in);

// the bands of the two grids; erps must be DIAG_RIDE_ERPS_0 or more
static inline uint32_t diag_ride_speed_band(uint32_t erps)
{
    return (erps >= DIAG_RIDE_ERPS_3) ? 3u : (erps >= DIAG_RIDE_ERPS_2) ? 2u : (erps >= DIAG_RIDE_ERPS_1) ? 1u : 0u;
}
static inline uint32_t diag_ride_batt_band(uint32_t battery)
{
    return (battery >= DIAG_RIDE_BATT_2) ? 2u : (battery >= DIAG_RIDE_BATT_1) ? 1u : 0u;
}

#endif /* DIAG_RIDE_H_ */
