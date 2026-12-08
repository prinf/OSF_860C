// SPDX-License-Identifier: GPL-3.0-only
/*
 * Diagnostics round 1 (branch diag_round1, 2026-11-16): capture record, saved-slot
 * header and the on-board analysis. No hardware access in here and in
 * diag_analysis.c, so tools/diag/ compiles the same code on the host.
 * Contract: ebike-docs specs/display-motor-contract.md, "DIAG frame, type 5".
 */
#ifndef DIAG_ANALYSIS_H_
#define DIAG_ANALYSIS_H_

#include <stdint.h>

#define DIAG_SAMPLES            1024u   // records in the capture buffer
#define DIAG_PWM_HZ             19048u  // ISR1 rate: 64 MHz / (2 * PWM_COUNTER_MAX 1680) = 19047.6 Hz
#define DIAG_HEADER_MAGIC       0x47414944u // "DIAG" little-endian
#define DIAG_HEADER_VERSION     2u      // 1: round 1 (builds 1, 2). 2: duty per record, lead samples, end-of-window values
#define DIAG_LEAD_EVERY         64u     // v2: ui16_lead_total_q8_8 stored at every 64th record
#define DIAG_LEAD_SAMPLES       (DIAG_SAMPLES / DIAG_LEAD_EVERY)
#define DIAG_PAGES              5u
#define DIAG_PAGE_VALUES        10u

// triggers (header field, P0.1)
#define TRIG_NOW                1u
#define TRIG_START              2u
#define TRIG_REST               3u
#define TRIG_RELEASE            4u      // armed; window around the instant the duty begins to fall (with pre-trigger history)

// one capture record, 8 bytes, stored by ISR1 (motor.c CCU80_1_IRQHandler)
//   i1_hall: bits 0-11 raw I1 (= Iu), bits 12-14 hall pattern (ui8_curr_hall_pattern)
//   i2_en:   bits 0-11 raw I2 (= Iv), bit 12 ui8_motor_enabled at that cycle
//   i3:      bits 0-11 raw I3 (= Iw)
//   angle:   ui16_angle_for_id_prev_q8_8 (no lead, no cordic_offset; 65536 = 360 deg el.)
// v2 (header version 2): the 8 bits that were spare (0 in v1) hold the duty step ISR0
// used in the same PWM cycle as the stored angle (motor.c temp_duty_cycle, 256 = 100 %):
//   i1_hall bit 15 = duty bit 7, i2_en bits 13-15 = duty bits 4-6, i3 bits 12-15 = duty bits 0-3.
// Like the angle, it is one PWM step newer than the voltage behind the sampled current.
typedef struct {
    uint16_t i1_hall;
    uint16_t i2_en;
    uint16_t i3;
    uint16_t angle;
} diag_rec_t;

// derived wheel speed (diag.h DIAG_DERIVED_WHEEL_SPEED): motor erps -> 0.1 km/h.
// 32-bit product (erps * 414 passes 16 bits from 159 erps); 999 = the display's ceiling.
#define DIAG_SPEED_X10_MAX  999u
static inline uint16_t diag_derived_speed_x10(uint16_t erps, uint16_t k_x256)
{
    uint32_t speed_x10 = ((uint32_t) erps * k_x256) >> 8;
    return (speed_x10 > DIAG_SPEED_X10_MAX) ? (uint16_t) DIAG_SPEED_X10_MAX : (uint16_t) speed_x10;
}

#define DIAG_RAW(x)         ((uint16_t) ((x) & 0x0FFFu))
#define DIAG_REC_HALL(r)    ((uint8_t) (((r)->i1_hall >> 12) & 0x07u))
#define DIAG_REC_ENABLED(r) ((uint8_t) (((r)->i2_en >> 12) & 0x01u))
#define DIAG_REC_DUTY(r)    ((uint8_t) ((((r)->i1_hall >> 8) & 0x80u) | (((r)->i2_en >> 9) & 0x70u) | ((r)->i3 >> 12)))

// header: first page of a saved slot (256 bytes, CRC in the last two bytes).
// Taken at the trigger, completed at the end of the window and after the analysis.
typedef struct {
    uint32_t magic;             // DIAG_HEADER_MAGIC
    uint16_t version;           // DIAG_HEADER_VERSION
    uint16_t build_id;          // DIAG_BUILD_ID
    uint8_t  trigger;           // 1 now, 2 start, 3 rest
    uint8_t  decimation;        // 1, 2, 4, 8, 16
    uint8_t  slot;              // 0 / 1 (set when saved; 0xFF in RAM)
    uint8_t  result_gen;        // result generation of the page values below
    uint16_t samples;           // records stored (DIAG_SAMPLES when complete)
    uint16_t pwm_hz;            // DIAG_PWM_HZ
    uint16_t bias_u;            // ADC_Bias_Iu/Iv/Iw (raw 12-bit) at the start of the window
    uint16_t bias_v;
    uint16_t bias_w;
    uint8_t  cordic_offset;     // 256 = 360 deg
    uint8_t  hall_reference_angle; // 256 = 360 deg
    uint16_t duty_start;        // ui16_g_duty_cycle (256 = one duty step; 65536 = 100 %)
    uint16_t duty_end;
    uint16_t erps_start;        // ui16_motor_speed_erps
    uint16_t erps_end;
    uint16_t lead_start_q8_8;   // ui16_lead_total_q8_8 (65536 = 360 deg)
    uint16_t lead_end_q8_8;
    uint16_t battery_voltage_x1000; // ui16_battery_voltage_filtered_x1000 (mV) at the start
    uint8_t  adc_battery_current;   // ui8_adc_battery_current_filtered (ADC10, 0.16 A) at the start
    uint8_t  hall_calib_state;      // HALL_CALIBRATED = 5
    uint16_t sector_q8_8[6];        // ui16_sector_angle_q8_8 at the start
    uint16_t hall_error_counter;    // hall_pattern_error_counter at the start
    uint16_t an_slice_max_us;      // longest analysis slice, 1 us steps (on-board timing check)
    uint32_t start_ms;              // ui32_ms_counter at the start of the window
    int16_t  page[DIAG_PAGES][DIAG_PAGE_VALUES]; // P0..P4 as shown on the display
    // ---- header version 2 (bytes 160..199; 0 in a v1 header)
    uint16_t lead_q8_8[DIAG_LEAD_SAMPLES];  // ui16_lead_total_q8_8 at records 0, 64, 128 ... 960
    // "end" values here and above (erps_end, lead_end): read when the main loop notices the
    // end of the window, up to one loop pass after the last record
    uint16_t battery_voltage_end_x1000;     // as battery_voltage_x1000, at the end of the window
    uint16_t lead_corr_end_q8_8;            // ui16_lead_corr_q8_8 (the Id trim inside the lead) at the end
    uint8_t  adc_battery_current_end;       // as adc_battery_current, at the end
    uint8_t  reserved_v2;                    // 0
    uint16_t trig_aux;                       // trigger 2: delay between the motor start and record 0, ms (0 = none);
                                             // trigger 4: index of the first record after the trigger (= records before it)
} diag_header_fields_t;

#define DIAG_HEADER_CRC_OFFSET  254u
typedef union {
    diag_header_fields_t f;
    uint8_t  b[256];
    uint32_t w[64];             // 4-byte alignment for the flash ROM routine
} diag_header_t;

// sizes are part of the dump format (tools/diag/decode.py)
typedef char diag_rec_size_check[(sizeof(diag_rec_t) == 8) ? 1 : -1];
typedef char diag_hdr_size_check[(sizeof(diag_header_fields_t) == 200u) ? 1 : -1]; // decode.py HDR_FMT + HDR_V2_FMT
typedef char diag_hdr_union_check[(sizeof(diag_header_t) == 256) ? 1 : -1];

// analysis state: one pass over the records, resumable in slices
typedef struct {
    uint64_t sq_d[2], sq_q[2];          // [0] daily frame, [1] mirrored frame
    uint64_t sq_dev[3];
    const diag_rec_t *rec;
    int32_t  sum_d[2], sum_q[2];
    int32_t  sum_raw[3];
    uint32_t sum_amp;
    uint16_t n;
    uint16_t k;                 // next record
    uint16_t bias[3];
    uint16_t max_sum3;
    uint16_t mn[3], mx[3];
    uint8_t  cordic_offset;
    uint8_t  frames;            // 1: compute P1 (trigger 1)
    uint8_t  enabled_seen;      // a record with the drive enabled (REST validity)
    uint8_t  hall_last;
} diag_an_t;

// the sine table of motor.c (park_transform_q15), shared, not copied
extern const int16_t sin_table[256];

int16_t  diag_sat16(int32_t v);
// as park_transform_q15() in motor.c; also used by the FOC shadow (foc_shadow.c)
void diag_park(int16_t al, int16_t be, uint16_t angle, int16_t *id, int16_t *iq);
uint32_t diag_isqrt64(uint64_t v);
void diag_an_start(diag_an_t *a, const diag_rec_t *rec, uint16_t n, const uint16_t bias[3],
                   uint8_t cordic_offset, uint8_t frames);
// processes up to max_count records; returns 1 when all records are done
uint8_t diag_an_step(diag_an_t *a, uint16_t max_count);
// P1 (all zero unless frames), P4, and the six REST values P3.0-5 (all zero for n = 0)
void diag_an_finish(const diag_an_t *a, int16_t p1[10], int16_t p4[10], int16_t p3_0_5[6]);
// P0.9 bits 0-2 from the header fields
uint8_t diag_quality_bits(const diag_header_fields_t *h);
// all page values except the live P2 (see diag_analysis.c); p3 is written only for a
// REST (trigger 3) and left untouched otherwise
void diag_results(const diag_header_fields_t *h, const diag_an_t *a,
                  int16_t p0[10], int16_t p1[10], int16_t p3[10], int16_t p4[10]);
// unit conversions used for the pages
int16_t diag_angle_q8_8_to_deg_x10(uint16_t a);

// in-place rotation of the capture buffer, resumable in slices: after it the record that
// was at index `first` is at index 0 (a ring capture becomes chronological)
typedef struct {
    uint16_t lo, hi;            // the reversal in progress: records lo .. hi-1 still to swap
    uint16_t first, n;
    uint8_t  phase;             // 0..2: the three reversals; 3: done
} diag_rot_t;
void diag_rot_start(diag_rot_t *r, uint16_t first, uint16_t n);
// swaps up to max_swaps record pairs; returns 1 when the rotation is complete
uint8_t diag_rot_step(diag_rot_t *r, diag_rec_t *rec, uint16_t max_swaps);

#endif /* DIAG_ANALYSIS_H_ */
