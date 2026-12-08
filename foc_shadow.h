// SPDX-License-Identifier: GPL-3.0-only
/*
 * FOC shadow, stage 1 (hub task M2, 2026-12-04; ebike-docs
 * research/foc/regulator-second-analysis-2026-12-04, sections 2.2-2.8).
 * OBSERVE ONLY. Once per millisecond one current sample that ISR1 latched is turned
 * into the rotor frame together with the voltage vector the daily drive applied, and
 * the value a current regulator's integrator would have to hold is recorded:
 *
 *     I_f = V_daily - feed-forward - Kp * e          (per axis, rotor frame)
 *       feed-forward:  d: R id - w Lq iq       q: R iq + w Ld id + w psi
 *                      (the R terms from build 87, M14 item 3; the ride record's shadow_format 2 says so)
 *       e_d = -id      e_q = iq_mean - iq            (iq_mean: the 64-cycle mean)
 *
 * Nothing here is read by the drive. No hardware access and no globals:
 * tools/diag/shadow_test.c compiles this file and foc_shadow.c as they are and checks
 * them against floating point.
 *
 * ALL CONSTANTS OF THE SHADOW ARE HERE (the frame's delta and the half-step term are
 * the corrected lead trim's: lead_trim.h).
 *
 * Units: currents "15b" = raw ADC count x 8 (as the firmware's Id / Iq).
 *        voltages "c16" = PWM compare counts x 16; 1680 compare counts = the pack voltage.
 */
#ifndef FOC_SHADOW_H_
#define FOC_SHADOW_H_

#include <stdint.h>

// ---- timing --------------------------------------------------------------------------
// The compare values in force when a current is sampled were written by ISR0 one PWM
// cycle before the cycle whose angle is stored with the sample (code order; the hardware
// transfer instant is not measured: tools/diag/balance.py, 2026-12-04). So the voltage's
// table index uses the stored angle minus one PWM step; with the half step of the
// current's frame (lead_trim.h) that is the "1.5 steps" of the analysis.
// One PWM step as an angle (65536 = 360 deg) = velocity x 3365 >> 16:
//   velocity is the PLL's, 67 units per erps; 65536 / 19048 Hz = 3.4406 per erps; / 67 = 0.05135
#define FOC_SH_STEP_MUL             3365
#define FOC_SH_STEP_SHIFT           16
#define FOC_SH_VEL_PER_ERPS         67

// ---- channel to leg ------------------------------------------------------------------
// Assignment B (shadow-second-analysis-2026-12-04, confirmed by the 33 deg sign gate on
// the stand, build 17, 2026-12-04): I1 measures PWM leg W, I2 leg V, I3 leg U, sign -.
// ISR0 reads its table at index +171 for leg U, +0 for V, +85 for W (motor.c).
#define FOC_SH_IDX_U                171u
#define FOC_SH_IDX_V                0u
#define FOC_SH_IDX_W                85u

// ---- motor (docs/tsdz8_motor_knowledge.md) ---------------------------------------------
// flux linkage 15.26 mWb (free-wheel line of 5 points, this motor, 2026-12-04; VESC on an
//   identical motor: 14.57)
// Ld 150 uH, Lq 270 uH (VESC detection on an identical motor, 2026-04-23)
// current scale 25 counts per amp ASSUMED (open: 17-30 by the analyses; it enters the
//   w L i terms and nothing else here)
// The volts-to-c16 factor follows the pack voltage: F = 1680 * 16 / V, kept x 16 (F_q4 =
// 430 080 000 / mV; 8601 at 50 V).
#define FOC_SH_FQ4_NUM              430080000
// w psi in c16 = ((velocity * F_q4) >> 10) * 94 >> 10
//   2 pi * 0.01526 V per erps / 67 per velocity unit = 1.4311e-3 V; / 16 (F_q4) * 2^20 = 93.8
#define FOC_SH_PSI_MUL              94
// w L i in c16 = ((((velocity * i15) >> 10) * (F_q4 >> 4)) >> 8) * MUL >> 12
//   2 pi * L / (8 * 25 counts per A) / 67 * 2^30:  Lq 270 uH -> 135.9, Ld 150 uH -> 75.5
#define FOC_SH_LQ_MUL               136
#define FOC_SH_LD_MUL               76
// Resistance of the loop (M14 item 3, 2026-12-04; ebike-docs research/foc/next-build-analysis-2026-12-04,
// 1.4): 2.7 mV per count of phase current - a start value from the ride of that day (range 2.0-3.5 mV;
// winding + FETs + leads, warm; 68 mOhm at 25 counts per amp). Written per count, it needs no current scale.
// R i in c16 = ((i15 * (F_q4 >> 4)) >> 8) * MUL >> 12
//   0.0027 V / 8 (15b per count) / 16 (F_q4) * 2^24 = 353.9
#define FOC_SH_R_MUL                354

// ---- regulator of the shadow (analysis 1.6: crossover 600 rad/s, first proposal) --------
// Kp in the foc_v2 format: compare counts = (Kp * error in 15b) >> 17, so c16 is >> 13.
// 0.090 V/A on d, 0.162 V/A on q at 25 counts/A and 49.6 V.
#define FOC_SH_KP_D                 1998
#define FOC_SH_KP_Q                 3597
#define FOC_SH_KP_SHIFT             13
// "would hit its limit": feed-forward + Kp e + the cell's mean I_f longer than the largest
// vector the output stage gives at duty 256: the fundamental of ISR0's table, 923.8 compare
// counts (table peak 800; computed from the table by tools/diag/shadow_test.c), x 16
#define FOC_SH_LIMIT_C16            14781

// ---- one sample ------------------------------------------------------------------------
typedef struct {
    uint16_t raw[3];            // I1, I2, I3, 12-bit, as ISR1 read them
    uint16_t angle;             // the angle stored with them (ui16_angle_for_id_prev_q8_8)
    uint16_t lead;              // the drive's total lead at that moment (65536 = 360 deg), lead trim included
    uint8_t  duty;              // duty step of that cycle's ISR0 (256 = 100 %)
    uint8_t  cordic_offset;     // 256 = 360 deg
    uint16_t bias[3];           // zero levels of the three channels
    uint16_t vbat_mv;           // pack voltage, mV
    int32_t  velocity;          // PLL velocity, 67 per erps
    int16_t  iq_mean;           // 64-cycle mean of the corrected-frame Iq (lead_trim_obs.iq_corr)
    uint16_t reserved;
} foc_shadow_in_t;              // 28 bytes

typedef struct {
    int16_t id, iq;             // rotor frame, 15b
    int16_t vd, vq;             // daily vector, rotor frame, c16
    int16_t ffd, ffq;           // feed-forward, c16
    int16_t ifd, ifq;           // forced integrator value, c16
} foc_shadow_out_t;             // 16 bytes

// lut: the table ISR0 builds the compare values from (i16_LUT_SINUS, motor.c)
void foc_shadow_sample(const foc_shadow_in_t *in, const int16_t *lut, foc_shadow_out_t *out);

// ---- per speed x load cell, in the ride record (diag_ride.h) -------------------------------
// FORMAT 1 (from build 67, M12; the ride record's shadow_format says which): the sums of I_f
// are 40 bits wide - the low 32 bits and a high byte where format 0 had a reserved 0 - and
// the deviation sums count in units of 16 c16 (one compare count), each sample rounded.
// Format 0 (builds 47-66) had 32-bit sums in c16 that wrapped unnoticed: a mean I_f of
// 2000 c16 after 18 minutes in one cell (second independent review F1, 2026-12-04).
// Format 1 reaches its end at full-scale I_f (32767 c16) after 4.6 hours in one cell, and
// the deviation sums at a mean deviation of 2000 c16 after 9.5 hours; a cell at its end
// takes no more samples (count, sums and limit hits stop together, so its means stay
// right) and foc_shadow_cell_add() says so - the ride record keeps a bit per cell.
#define FOC_SH_FORMAT_NONE          0xFFu   // the ride record's shadow_format when the image has no shadow cells (M29: reg-rel)
#define FOC_SH_CELL_FORMAT          2u      // 2 (from build 87): the cells as format 1; the feed-forward has the resistance term
#define FOC_SH_DEV_SHIFT            4       // deviation sums: units of 16 c16
typedef struct {
    uint32_t n;                 // samples
    uint32_t ifd_lo, ifq_lo;    // sums of I_f, c16: low 32 bits. Sum = (hi << 32) | lo, two's complement. Mean = sum / n
    uint32_t dev_d_sum, dev_q_sum; // sums of |I_f - the cell's mean so far|, in units of 16 c16
    uint16_t limit_hits;        // samples in which the shadow's output would have been past its limit (stops at 65535)
    int8_t   ifd_hi, ifq_hi;    // sums of I_f: bits 32-39
} foc_shadow_cell_t;            // 24 bytes

// returns 0 = sample added, 1 = the cell is at its end: nothing changed
uint8_t foc_shadow_cell_add(foc_shadow_cell_t *c, const foc_shadow_out_t *o);

// ---- what is read over the debug link (RAM, address from the map) ---------------------------
#define FOC_SH_WINDOW               1024u   // samples per published window (about 1 s)
typedef struct {
    uint32_t seq;               // 0: odd while being written
    uint8_t  enable;            // 4: THE SWITCH. 1 = shadow on (start value), 0 = off: ISR1 no longer fills the latch
    uint8_t  state;             // 5: 0 off, 1 running
    uint16_t reserved;
    uint32_t samples;           // 8: samples computed since power-on
    uint32_t skipped;           // 12: milliseconds without a sample (latch not filled, or a save running)
    foc_shadow_in_t last_in;    // 16: the last sample with everything it was computed from ...
    foc_shadow_out_t last_out;  // 44: ... and its result: feed last_in to the host build and compare
    // the last complete window of FOC_SH_WINDOW samples: means, and for I_f min and max
    int16_t  mean[8];           // 60: id, iq, vd, vq, ffd, ffq, ifd, ifq
    int16_t  if_min[2], if_max[2]; // 76: I_f d, q
    uint32_t windows;           // 84: windows completed
    // the running window
    int32_t  acc[8];            // 88
    int16_t  run_min[2], run_max[2]; // 120
    uint16_t run_n;             // 128
    uint16_t reserved2;
} foc_shadow_t;                 // 132 bytes

void foc_shadow_window_add(foc_shadow_t *s, const foc_shadow_in_t *in, const foc_shadow_out_t *o);

#endif /* FOC_SHADOW_H_ */
