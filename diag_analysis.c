// SPDX-License-Identifier: GPL-3.0-only
/*
 * Diagnostics round 1 — on-board analysis of one capture (see diag_analysis.h).
 * Compiled into the firmware only with DIAG_BUILD (main.h) and on the host by tools/diag/.
 *
 * Replicates the firmware's own Clarke/Park (motor.c CCU80_1_IRQHandler and
 * park_transform_q15), checked against the code on 2026-11-16:
 *   currents  i = (raw - bias) << 3                              (motor.c:955-957)
 *   the three-phase average subtraction (motor.c:959-962) is left out: it cancels
 *   exactly in 2Iu - Iv - Iw and in Iv - Iw, also in integer arithmetic
 *   I_alpha = ((2Iu - (Iv + Iw)) * 5461) >> 14                    (DIV_3, SCALE_DIV_3)
 *   I_beta  = ((Iv - Iw) * 9459) >> 14  daily frame               (DIV_SQRT3_Q14)
 *             ((Iw - Iv) * 9459) >> 14  mirrored frame, same angle
 *   theta   = stored angle + (cordic_offset << 8)                 (motor.c:1030)
 *   index   = theta >> 8, cos = sin_table[(index + 64) & 255], no interpolation
 *   Id = a*cos + b*sin, Iq = b*cos - a*sin, each product Q15 rounded (+0x4000 >> 15)
 * Units: Id / Iq / amplitude / RMS in 1/8 raw ADC count (the firmware's 15-bit scale).
 */
#ifndef DIAG_HOST
#include "main.h"     // DIAG_BUILD
#endif
#if defined(DIAG_HOST) || DIAG_BUILD
#include "diag_analysis.h"
#include <string.h>

#define DIAG_DIV_3          5461
#define DIAG_DIV_SQRT3_Q14  9459
#define DIAG_SCALE_DIV_3    14

int16_t diag_sat16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t) v;
}

uint32_t diag_isqrt64(uint64_t v)
{
    uint64_t res = 0;
    uint64_t bit = (uint64_t) 1 << 62;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= res + bit) {
            v -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t) res;
}

// floor(sqrt(v)) for 32-bit v: the per-record amplitude (al^2 + be^2 < 2^31); same
// digit-by-digit method as diag_isqrt64, ~4x cheaper on the M0 (checked equal to it
// over all 2^32 inputs, simplify review 2026-11-16)
#ifndef DIAG_VARIANT_H_
#include "diag_variant.h"     // M26: DIAG_REG_VARIANT, DIAG_REG_REL - the root's linkage below
#endif
#if DIAG_REG_VARIANT && DIAG_REG_REL
uint32_t diag_isqrt32(uint32_t v)       // M26 (reg-rel): also the torque law's amplitude (tq_lim.h); not a copy
#else
static uint32_t diag_isqrt32(uint32_t v)
#endif
{
    uint32_t res = 0;
    uint32_t bit = (uint32_t) 1 << 30;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= res + bit) {
            v -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

// as mult_q15() in motor.c
static int16_t diag_mult_q15(int16_t a, int16_t b)
{
    int32_t t = (int32_t) a * (int32_t) b;
    t += 0x4000;
    return (int16_t) (t >> 15);
}

// as park_transform_q15() in motor.c
void diag_park(int16_t al, int16_t be, uint16_t angle, int16_t *id, int16_t *iq)
{
    uint16_t index = (angle >> 8) & 255u;
    uint16_t cos_index = (index + 64u) & 255u;
    int16_t s = sin_table[index];
    int16_t c = sin_table[cos_index];
    int16_t d = diag_mult_q15(al, c) + diag_mult_q15(be, s);
    int16_t q = diag_mult_q15(be, c) - diag_mult_q15(al, s);
    *id = d;
    *iq = q;
}

void diag_an_start(diag_an_t *a, const diag_rec_t *rec, uint16_t n, const uint16_t bias[3],
                   uint8_t cordic_offset, uint8_t frames)
{
    memset(a, 0, sizeof(*a));
    a->rec = rec;
    a->n = n;
    for (uint8_t c = 0; c < 3; c++) {
        a->bias[c] = bias[c];
        a->mn[c] = 0xFFFFu;
    }
    a->cordic_offset = cordic_offset;
    a->frames = frames;
}

uint8_t diag_an_step(diag_an_t *a, uint16_t max_count)
{
    while ((a->k < a->n) && max_count) {
        const diag_rec_t *r = &a->rec[a->k];
        uint16_t raw[3] = { DIAG_RAW(r->i1_hall), DIAG_RAW(r->i2_en), DIAG_RAW(r->i3) };
        int32_t dev[3];
        for (uint8_t c = 0; c < 3; c++) {
            dev[c] = (int32_t) raw[c] - (int32_t) a->bias[c];
            a->sum_raw[c] += raw[c];
            a->sq_dev[c] += (uint64_t) (dev[c] * dev[c]);
            if (raw[c] < a->mn[c]) a->mn[c] = raw[c];
            if (raw[c] > a->mx[c]) a->mx[c] = raw[c];
        }
        if (DIAG_REC_ENABLED(r)) a->enabled_seen = 1;
        a->hall_last = DIAG_REC_HALL(r);

        if (a->frames) {
            int32_t s3 = dev[0] + dev[1] + dev[2];
            if (s3 < 0) s3 = -s3;
            if (s3 > a->max_sum3) a->max_sum3 = (uint16_t) s3;

            int32_t iu = dev[0] << 3, iv = dev[1] << 3, iw = dev[2] << 3;
            int16_t al = (int16_t) ((((iu << 1) - (iv + iw)) * DIAG_DIV_3) >> DIAG_SCALE_DIV_3);
            int16_t be[2];
            be[0] = (int16_t) (((iv - iw) * DIAG_DIV_SQRT3_Q14) >> DIAG_SCALE_DIV_3);
            be[1] = (int16_t) (((iw - iv) * DIAG_DIV_SQRT3_Q14) >> DIAG_SCALE_DIV_3);
            uint16_t theta = (uint16_t) (r->angle + ((uint16_t) a->cordic_offset << 8));
            for (uint8_t f = 0; f < 2; f++) {
                int16_t id, iq;
                diag_park(al, be[f], theta, &id, &iq);
                a->sum_d[f] += id;
                a->sum_q[f] += iq;
                a->sq_d[f] += (uint64_t) ((int32_t) id * id);
                a->sq_q[f] += (uint64_t) ((int32_t) iq * iq);
            }
            a->sum_amp += diag_isqrt32((uint32_t) ((int32_t) al * al) + (uint32_t) ((int32_t) be[0] * be[0]));
        }
        a->k++;
        max_count--;
    }
    return (a->k >= a->n) ? 1u : 0u;
}

// v / n for 0 < n < 65536 with 32-bit divisions only (M14, 2026-12-04): this was the image's one
// 64-bit division, and it pulled in the library's 64-bit divider (456 bytes of flash). Long division
// in three steps of 16 bits; the remainder carried is below n, so each step fits 32 bits. Equal to
// v / n for every v (host: 200 million values, ebike-docs research/m14-build-2026-12-04/div_check.c).
static uint64_t diag_div64_16(uint64_t v, uint32_t n)
{
    uint32_t hi = (uint32_t) (v >> 32), lo = (uint32_t) v;
    uint32_t q2 = hi / n, r = hi % n;
    uint32_t t = (r << 16) | (lo >> 16);
    uint32_t q1 = t / n;
    r = t % n;
    t = (r << 16) | (lo & 0xFFFFu);
    return ((uint64_t) q2 << 32) | ((uint64_t) q1 << 16) | (t / n);
}

// mean, rounded to nearest (n > 0)
static int32_t diag_mean(int32_t sum, uint16_t n)
{
    int32_t h = (int32_t) (n / 2u);
    return (sum >= 0) ? ((sum + h) / (int32_t) n) : -((-sum + h) / (int32_t) n);
}

// sqrt(E[x^2] - mean^2) = sqrt(n*sq - sum^2) / n, exact in 64 bits for n <= 1024 and |x| < 2^15
static int32_t diag_ripple(int32_t sum, uint64_t sq, uint16_t n)
{
    int64_t v = (int64_t) ((uint64_t) n * sq) - ((int64_t) sum * sum);
    if (v <= 0) return 0;
    return (int32_t) ((diag_isqrt64((uint64_t) v) + n / 2u) / n);
}

void diag_an_finish(const diag_an_t *a, int16_t p1[10], int16_t p4[10], int16_t p3_0_5[6])
{
    uint16_t n = a->n;
    for (uint8_t i = 0; i < 10; i++) { p1[i] = 0; p4[i] = 0; }
    for (uint8_t i = 0; i < 6; i++) p3_0_5[i] = 0;
    if (n == 0u) return;
    if (a->frames) {
        for (uint8_t f = 0; f < 2; f++) {
            p1[f * 4 + 0] = diag_sat16(diag_mean(a->sum_d[f], n));
            p1[f * 4 + 1] = diag_sat16(diag_ripple(a->sum_d[f], a->sq_d[f], n));
            p1[f * 4 + 2] = diag_sat16(diag_mean(a->sum_q[f], n));
            p1[f * 4 + 3] = diag_sat16(diag_ripple(a->sum_q[f], a->sq_q[f], n));
        }
        p1[8] = diag_sat16((int32_t) ((a->sum_amp + n / 2u) / n));
        p1[9] = diag_sat16(a->max_sum3);
    }
    for (uint8_t c = 0; c < 3; c++) {
        // RMS of (raw - bias) in 1/8 count: sqrt(64 * sq / n)
        p4[c] = diag_sat16((int32_t) diag_isqrt64(diag_div64_16(a->sq_dev[c] * 64u + n / 2u, n)));
        p4[3 + c] = (int16_t) a->mn[c];
        p4[6 + c] = (int16_t) a->mx[c];
        // REST: mean raw in 1/8 count, peak-to-peak in raw counts
        p3_0_5[c] = diag_sat16(diag_mean(a->sum_raw[c] * 8, n));
        p3_0_5[3 + c] = (int16_t) (a->mx[c] - a->mn[c]);
    }
}

int16_t diag_angle_q8_8_to_deg_x10(uint16_t a)
{
    // signed reading (a lead of 0xFF00 is -1.4 deg), rounded: 65536 = 3600
    int32_t v = (int32_t) (int16_t) a * 3600;
    return (int16_t) ((v + ((v >= 0) ? 32768 : -32768)) / 65536);
}

uint8_t diag_quality_bits(const diag_header_fields_t *h)
{
    uint8_t q = 0;
    // bit0: fewer than 2 electrical periods: erps_avg * samples * decimation / pwm_hz < 2
    uint32_t erps_avg = ((uint32_t) h->erps_start + h->erps_end) / 2u;
    if ((erps_avg * h->samples * h->decimation) < (2u * DIAG_PWM_HZ)) q |= 0x01u;
    // bit1: duty above 60 % (> 153/256)
    if (((h->duty_end + 0x80u) >> 8) > 153u) q |= 0x02u;
    // bit2: erps at the end differs more than 10 % from the start
    int32_t de = (int32_t) h->erps_end - (int32_t) h->erps_start;
    if (de < 0) de = -de;
    if ((uint32_t) de * 10u > h->erps_start) q |= 0x04u;
    return q;
}
// all page values of one result except the live P2: P0 (bits 3-5 of P0.9 are added
// live when sent), P1, P3 (filled for a REST, trigger 3; zeros otherwise) and P4
void diag_results(const diag_header_fields_t *h, const diag_an_t *a,
                  int16_t p0[10], int16_t p1[10], int16_t p3[10], int16_t p4[10])
{
    int16_t p3x[6];
    diag_an_finish(a, p1, p4, p3x);

    p0[0] = (int16_t) h->build_id;
    p0[1] = h->trigger;
    p0[2] = h->decimation;
    p0[3] = diag_sat16(h->samples);
    p0[4] = diag_sat16(h->erps_end);
    p0[5] = (int16_t) ((h->duty_end + 0x80u) >> 8);                 // 0-254 (256 = 100 %)
    p0[6] = diag_sat16(h->battery_voltage_x1000 / 10u);              // 0.01 V
    p0[7] = (int16_t) ((uint16_t) h->adc_battery_current * 16u);     // 0.01 A (0.16 A per ADC10 step)
    p0[8] = diag_angle_q8_8_to_deg_x10(h->lead_end_q8_8);            // 0.1 deg el.
    p0[9] = diag_quality_bits(h);

    if (h->trigger == TRIG_REST) {     // P3 only from a REST; untouched otherwise
        for (uint8_t i = 0; i < 6u; i++) p3[i] = p3x[i];
        p3[6] = a->hall_last;
        p3[7] = p0[6];
        p3[8] = (int16_t) (((uint16_t) h->hall_reference_angle * 3600u + 128u) / 256u); // 0.1 deg el.
        p3[9] = 0;
    }
}

// ---- ring capture -> chronological order: rotate left by `first` with three reversals
// (0..first-1, first..n-1, then the whole buffer), a few swaps per main-loop pass
static void diag_rot_phase(diag_rot_t *r)
{
    switch (r->phase) {
    case 0:  r->lo = 0;        r->hi = r->first; break;
    case 1:  r->lo = r->first; r->hi = r->n;     break;
    default: r->lo = 0;        r->hi = r->n;     break;
    }
}

void diag_rot_start(diag_rot_t *r, uint16_t first, uint16_t n)
{
    r->first = first;
    r->n = n;
    r->phase = ((first == 0u) || (first >= n)) ? 3u : 0u;    // nothing to do
    diag_rot_phase(r);
}

uint8_t diag_rot_step(diag_rot_t *r, diag_rec_t *rec, uint16_t max_swaps)
{
    while (r->phase < 3u) {
        while ((uint16_t) (r->lo + 1u) < r->hi) {
            if (max_swaps == 0u) return 0;
            max_swaps--;
            r->hi--;
            diag_rec_t t = rec[r->lo];
            rec[r->lo] = rec[r->hi];
            rec[r->hi] = t;
            r->lo++;
        }
        r->phase++;
        diag_rot_phase(r);
    }
    return 1;
}
#endif /* DIAG_HOST || DIAG_BUILD */
