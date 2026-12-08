// SPDX-License-Identifier: GPL-3.0-only
/*
 * tools/diag/harness.c — host check of the diagnostics round-1 analysis
 * (diag_analysis.c, compiled here unchanged with -DDIAG_HOST).
 *
 * Synthetic three-phase currents are turned into capture records exactly as ISR1
 * stores them (raw 12-bit I1/I2/I3 = Iu/Iv/Iw around a bias, hall pattern, angle
 * ui16_angle_for_id_prev_q8_8) and run through the on-board analysis in slices.
 * Shows:
 *   - the right frame always has |mean| well above its ripple, the other frame has
 *     mean ~ 0 with ripple ~ amplitude; for both senses of the current vector against
 *     the angle, both rotation directions, 40-250 erps, decimation 1-16,
 *     amplitudes 25-1500 raw counts (plus a 2047 clipping case), with noise;
 *   - the integer results match an independent double-precision recomputation of the
 *     same per-sample values (nothing overflows), and sliced == one-pass;
 *   - a dead channel shows in P4 (RMS ~ noise) and P1.9 (large |Iu+Iv+Iw|);
 *   - the quality flags (P0.9 bits 0-2) fire when they should;
 *   - a region image (two slots, layout as diag.c writes it) for decode.py.
 * Usage: harness [region.bin]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "diag_analysis.h"

#include "sin_table_extract.inc"   // const int16_t sin_table[256] from motor.c
#include "crc16_extract.inc"       // crc16() from common.c
#include "speed_k_extract.inc"     // DIAG_WHEEL_SPEED_K_X256 from diag.h

#define PI 3.14159265358979323846

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static diag_rec_t rec[DIAG_SAMPLES];

// deterministic noise (LCG + Box-Muller)
static uint32_t rng = 12345u;
static double urand(void) { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) + 0.5) / 16777216.0; }
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * PI * urand()); }

typedef struct {
    double erps;        // electrical rev/s, sign = rotation direction of the angle
    uint8_t dec;
    double amp;         // raw counts, peak phase current
    int sense;          // +1: current vector turns with the angle (daily frame right), -1: mirrored
    double delta_deg;   // current vector angle against theta (90 = pure +Iq in the right frame)
    double noise;       // raw counts, sigma
    int dead;           // -1 none, 0..2 channel stuck at its bias
    uint16_t bias[3];
    uint8_t cordic;
} gen_t;

// capture format: 2 packs a duty step into the 8 bits that are spare in format 1
static int gen_version = 2;
static uint8_t gen_duty(uint16_t k) { return (uint8_t) ((k * 7u + 3u) & 0xFFu); }   // every value, every bit

static void generate(const gen_t *g)
{
    double theta0 = 0.3;  // turns
    for (uint16_t k = 0; k < DIAG_SAMPLES; k++) {
        double t = (double) k * g->dec / DIAG_PWM_HZ;
        double turns = theta0 + g->erps * t;
        uint16_t angle = (uint16_t) ((long long) floor(turns * 65536.0) & 0xFFFF);
        // the park angle the firmware uses
        uint16_t th = (uint16_t) (angle + ((uint16_t) g->cordic << 8));
        double thr = th / 65536.0 * 2.0 * PI;
        double phi = g->sense * (thr + g->delta_deg * PI / 180.0);
        double ia = g->amp * cos(phi), ib = g->amp * sin(phi);
        double ph[3] = { ia, -0.5 * ia + 0.8660254037844386 * ib, -0.5 * ia - 0.8660254037844386 * ib };
        uint16_t raw[3];
        for (int c = 0; c < 3; c++) {
            double v = g->bias[c] + ((c == g->dead) ? 0.0 : ph[c]) + g->noise * gauss();
            long r = lround(v);
            if (r < 0) r = 0;
            if (r > 4095) r = 4095;
            raw[c] = (uint16_t) r;
        }
        uint8_t hall = (uint8_t) (1 + ((uint16_t) (angle >> 8) * 6u / 256u)); // any 1..6 pattern
        rec[k].i1_hall = (uint16_t) (raw[0] | (hall << 12));
        rec[k].i2_en = (uint16_t) (raw[1] | (1u << 12));
        rec[k].i3 = raw[2];
        rec[k].angle = angle;
        if (gen_version >= 2) {     // the firmware's packing (diag_isr.h diag_isr_store)
            uint16_t duty = gen_duty(k);
            rec[k].i1_hall |= (uint16_t) ((duty & 0x80u) << 8);
            rec[k].i2_en |= (uint16_t) ((duty & 0x70u) << 9);
            rec[k].i3 |= (uint16_t) (duty << 12);
        }
    }
}

static void analyse(const gen_t *g, diag_an_t *a, uint16_t slice, uint8_t frames)
{
    diag_an_start(a, rec, DIAG_SAMPLES, g->bias, g->cordic, frames);
    while (!diag_an_step(a, slice)) { }
}

// independent recomputation in double of what P1 must be: the firmware's integer
// Clarke/Park per sample (same formulas re-typed), then plain double statistics
static void reference_p1(const gen_t *g, double out[10])
{
    double sd[2] = {0}, sq[2] = {0}, sdd[2] = {0}, sqq[2] = {0}, amp = 0, m3 = 0;
    for (uint16_t k = 0; k < DIAG_SAMPLES; k++) {
        int32_t d[3] = { (rec[k].i1_hall & 0xFFF) - g->bias[0], (rec[k].i2_en & 0xFFF) - g->bias[1], (rec[k].i3 & 0xFFF) - g->bias[2] };
        double s3 = fabs((double) d[0] + d[1] + d[2]);
        if (s3 > m3) m3 = s3;
        int32_t iu = d[0] * 8, iv = d[1] * 8, iw = d[2] * 8;
        int16_t al = (int16_t) (((2 * iu - (iv + iw)) * 5461) >> 14);
        int16_t be[2] = { (int16_t) (((iv - iw) * 9459) >> 14), (int16_t) (((iw - iv) * 9459) >> 14) };
        uint16_t th = (uint16_t) (rec[k].angle + ((uint16_t) g->cordic << 8));
        int idx = th >> 8;
        int32_t s = sin_table[idx], c = sin_table[(idx + 64) & 255];
        amp += floor(sqrt((double) al * al + (double) be[0] * be[0]));
        for (int f = 0; f < 2; f++) {
            int16_t id = (int16_t) ((int16_t) (((int32_t) al * c + 0x4000) >> 15) + (int16_t) (((int32_t) be[f] * s + 0x4000) >> 15));
            int16_t iq = (int16_t) ((int16_t) (((int32_t) be[f] * c + 0x4000) >> 15) - (int16_t) (((int32_t) al * s + 0x4000) >> 15));
            sd[f] += id; sq[f] += iq; sdd[f] += (double) id * id; sqq[f] += (double) iq * iq;
        }
    }
    double n = DIAG_SAMPLES;
    for (int f = 0; f < 2; f++) {
        out[f * 4 + 0] = sd[f] / n;
        out[f * 4 + 1] = sqrt(fmax(0.0, sdd[f] / n - (sd[f] / n) * (sd[f] / n)));
        out[f * 4 + 2] = sq[f] / n;
        out[f * 4 + 3] = sqrt(fmax(0.0, sqq[f] / n - (sq[f] / n) * (sq[f] / n)));
    }
    out[8] = amp / n;
    out[9] = m3;
}

static void fill_header(diag_header_fields_t *h, const gen_t *g, uint8_t trigger, uint16_t erps_start, uint16_t erps_end,
                        uint16_t duty_end)
{
    memset(h, 0, sizeof(*h));
    h->magic = DIAG_HEADER_MAGIC;
    h->version = (uint16_t) gen_version;
    h->build_id = (gen_version >= 2) ? 3 : 1;
    h->trigger = trigger;
    h->decimation = g->dec;
    h->slot = 0xFF;
    h->samples = DIAG_SAMPLES;
    h->pwm_hz = DIAG_PWM_HZ;
    h->bias_u = g->bias[0]; h->bias_v = g->bias[1]; h->bias_w = g->bias[2];
    h->cordic_offset = g->cordic;
    h->hall_reference_angle = 66;
    h->duty_start = duty_end; h->duty_end = duty_end;
    h->erps_start = erps_start; h->erps_end = erps_end;
    h->lead_start_q8_8 = 0xFC00; h->lead_end_q8_8 = 0x0A80;
    h->battery_voltage_x1000 = 52340;
    h->adc_battery_current = 40;
    h->hall_calib_state = 5;
    for (int i = 0; i < 6; i++) h->sector_q8_8[i] = (uint16_t) ((42 + i) << 8);
    h->hall_error_counter = 3;
    h->an_slice_max_us = 0;
    h->start_ms = 123456;
}

// ---------------------------------------------------------------------------------
static int sweep(void)
{
    const double erps_list[] = { 40, 80, 150, 250 };
    const uint8_t dec_list[] = { 1, 2, 4, 8, 16 };
    const double amp_list[] = { 25, 100, 400, 1500 };
    int n = 0, flagged = 0;
    double worst_right = 1e9, worst_wrong = 0, worst_dev = 0;
    for (int dir = -1; dir <= 1; dir += 2)
    for (int sense = -1; sense <= 1; sense += 2)
    for (unsigned e = 0; e < 4; e++)
    for (unsigned d = 0; d < 5; d++)
    for (unsigned a = 0; a < 4; a++) {
        gen_t g = { dir * erps_list[e], dec_list[d], amp_list[a], sense, 80.0, 2.0, -1, {2035, 2061, 2049}, 128 };
        generate(&g);
        diag_an_t an;
        analyse(&g, &an, 32, 1);
        diag_header_fields_t h;
        fill_header(&h, &g, 1, (uint16_t) erps_list[e], (uint16_t) erps_list[e], 100 << 8);
        int16_t p0[10], p1[10], p3[10], p4[10];
        diag_results(&h, &an, p0, p1, p3, p4);
        n++;
        // nothing overflows: integer results = double recomputation (rounding only)
        double ref[10];
        reference_p1(&g, ref);
        for (int i = 0; i < 9; i++) {
            double dv = fabs(p1[i] - ref[i]);
            if (dv > worst_dev) worst_dev = dv;
            CHECK(dv <= 1.0, "erps %g dec %u amp %g sense %d: P1.%d %d vs reference %.2f", g.erps, g.dec, g.amp, sense, i, p1[i], ref[i]);
        }
        CHECK(p1[9] == (int16_t) ref[9], "P1.9 %d vs %g", p1[9], ref[9]);
        if (p0[9] & 1) { flagged++; continue; }   // fewer than 2 periods: flagged, not judged
        // right / wrong frame
        int r = (sense > 0) ? 0 : 1, w = 1 - r;
        double mr = hypot(p1[r * 4 + 0], p1[r * 4 + 2]);
        double rr = fmax(p1[r * 4 + 1], p1[r * 4 + 3]);
        double mw = hypot(p1[w * 4 + 0], p1[w * 4 + 2]);
        double rw = fmax(p1[w * 4 + 1], p1[w * 4 + 3]);
        double A = p1[8];
        if (mr / fmax(rr, 1) < worst_right) worst_right = mr / fmax(rr, 1);
        if (mw / A > worst_wrong) worst_wrong = mw / A;
        CHECK(mr > 0.9 * A && rr < 0.25 * mr, "right frame erps %g dec %u amp %g sense %d: |mean| %.0f ripple %.0f amp %.0f", g.erps, g.dec, g.amp, sense, mr, rr, A);
        CHECK(mw < 0.15 * A && rw > 0.5 * A, "wrong frame erps %g dec %u amp %g sense %d: |mean| %.0f ripple %.0f amp %.0f", g.erps, g.dec, g.amp, sense, mw, rw, A);
        // independent of the integer transform: |mean| = generator amplitude x 8 (1/8 count,
        // amplitude-invariant Clarke), within the sine-table / noise error
        CHECK(fabs(mr - 8.0 * g.amp) < 0.03 * 8.0 * g.amp + 8.0, "right frame |mean| %.0f vs generator %.0f", mr, 8.0 * g.amp);
        // the current vector angle: 80 deg in the right frame
        double ang = atan2(p1[r * 4 + 2], p1[r * 4 + 0]) * 180.0 / PI;
        CHECK(fabs(ang - 80.0) < 4.0, "vector angle %.1f deg, expected 80", ang);
    }
    printf("sweep: %d cases (2 directions x 2 senses x 4 erps x 5 decimations x 4 amplitudes), %d flagged bit0 (< 2 periods)\n", n, flagged);
    printf("  right frame: worst |mean| / ripple = %.1f; wrong frame: worst |mean| / amplitude = %.3f\n", worst_right, worst_wrong);
    printf("  worst |integer - double reference| over P1.0-8 = %.2f (1/8 count)\n", worst_dev);
    return 0;
}

static void slices_equal(void)
{
    gen_t g = { 180, 2, 700, 1, 60, 3.0, -1, {2040, 2050, 2060}, 128 };
    generate(&g);
    diag_an_t a1, a2;
    analyse(&g, &a1, 1, 1);
    analyse(&g, &a2, DIAG_SAMPLES, 1);
    int16_t p[2][4][10] = {{{0}}};
    diag_header_fields_t h;
    fill_header(&h, &g, 1, 180, 180, 0);
    diag_results(&h, &a1, p[0][0], p[0][1], p[0][2], p[0][3]);
    diag_results(&h, &a2, p[1][0], p[1][1], p[1][2], p[1][3]);
    CHECK(memcmp(p[0], p[1], sizeof(p[0])) == 0, "slice 1 and one pass differ");
    printf("slices: slice 1 == slice %u == the firmware's 32: identical results\n", DIAG_SAMPLES);
}

static void extremes(void)
{
    // amplitude 2047: raw clips at 0 / 4095; no wrap anywhere
    gen_t g = { 200, 1, 2047, 1, 90, 0.0, -1, {2048, 2048, 2048}, 128 };
    generate(&g);
    diag_an_t an;
    analyse(&g, &an, 32, 1);
    diag_header_fields_t h;
    fill_header(&h, &g, 1, 200, 200, 0);
    int16_t p0[10], p1[10], p3[10], p4[10];
    diag_results(&h, &an, p0, p1, p3, p4);
    double ref[10];
    reference_p1(&g, ref);
    int ok = 1;
    for (int i = 0; i < 9; i++) if (fabs(p1[i] - ref[i]) > 1.0) ok = 0;
    CHECK(ok, "clipping case differs from the reference");
    CHECK(p1[2] > 14000, "clipping case Iq %d", p1[2]);
    printf("extreme: amplitude 2047 (clipped): Iq mean %d ripple %d, amplitude %d (1/8 count), P4 min %d max %d — matches reference\n",
           p1[2], p1[3], p1[8], p4[3], p4[6]);
    // saturation helper
    CHECK(diag_sat16(40000) == 32767 && diag_sat16(-40000) == -32768 && diag_sat16(-5) == -5, "diag_sat16");
    CHECK(diag_isqrt64(((uint64_t) 1 << 50) - 1) == (1u << 25) - 1, "isqrt64");
    CHECK(diag_angle_q8_8_to_deg_x10(0x4000) == 900 && diag_angle_q8_8_to_deg_x10(0xFF00) == -14, "deg_x10");
}

static void dead_channel(void)
{
    for (int dead = 0; dead < 3; dead++) {
        gen_t g = { 150, 1, 400, 1, 80, 2.0, dead, {2035, 2061, 2049}, 128 };
        generate(&g);
        diag_an_t an;
        analyse(&g, &an, 32, 1);
        diag_header_fields_t h;
        fill_header(&h, &g, 1, 150, 150, 0);
        int16_t p0[10], p1[10], p3[10], p4[10];
        diag_results(&h, &an, p0, p1, p3, p4);
        printf("dead channel %c: P4 RMS %d %d %d (1/8 count), P1.9 max|Iu+Iv+Iw| %d counts, daily Id/Iq %d/%d ripple %d/%d\n",
               "uvw"[dead], p4[0], p4[1], p4[2], p1[9], p1[0], p1[2], p1[1], p1[3]);
        CHECK(p4[dead] < 8 * 4, "dead channel RMS %d", p4[dead]);
        for (int c = 0; c < 3; c++) if (c != dead) CHECK(p4[c] > 8 * 250, "live channel RMS %d", p4[c]);
        CHECK(p1[9] > 300, "dead channel sum %d", p1[9]);
    }
}

static void flags(void)
{
    gen_t g = { 40, 1, 100, 1, 80, 2.0, -1, {2048, 2048, 2048}, 128 };
    generate(&g);
    diag_header_fields_t h;
    // 40 erps x 1024 / 19048 = 2.15 periods -> bit0 clear; 30 erps -> 1.6 periods -> set
    fill_header(&h, &g, 1, 40, 40, 100 << 8);  CHECK(diag_quality_bits(&h) == 0, "40 erps flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 30, 30, 100 << 8);  CHECK(diag_quality_bits(&h) == 1, "30 erps flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 0, 0, 0);           CHECK(diag_quality_bits(&h) == 1, "standstill flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 100, 100, 153 << 8); CHECK(diag_quality_bits(&h) == 0, "duty 153 flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 100, 100, 154 << 8); CHECK(diag_quality_bits(&h) == 2, "duty 154 flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 100, 110, 0);       CHECK(diag_quality_bits(&h) == 0, "erps +10 %% flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 100, 111, 0);       CHECK(diag_quality_bits(&h) == 4, "erps +11 %% flags %u", diag_quality_bits(&h));
    fill_header(&h, &g, 1, 100, 89, 0);        CHECK(diag_quality_bits(&h) == 4, "erps -11 %% flags %u", diag_quality_bits(&h));
    printf("flags: bit0 at < 2 periods (30 erps dec 1 yes, 40 no), bit1 at duty > 153/256, bit2 at erps change > 10 %%: as expected\n");
}

// ---------------------------------------------------------------------------------
// region image: two slots as diag.c saves them (header page with the CRC over header +
// data, then 32 data pages); slot 0 a loaded spin capture, slot 1 a REST
#define SLOT_BYTES (33 * 256)
static uint8_t region[2 * SLOT_BYTES];

static void make_slot(int slot, const gen_t *g, uint8_t trigger, uint16_t erps, uint16_t duty)
{
    generate(g);
    if (trigger == 3) for (unsigned k = 0; k < DIAG_SAMPLES; k++) rec[k].i2_en &= (uint16_t) ~0x1000u; // drive off
    diag_an_t an;
    analyse(g, &an, 32, trigger == TRIG_NOW);
    diag_header_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    fill_header(&hdr.f, g, trigger, erps, erps, duty);
    if (gen_version >= 2) {
        for (unsigned i = 0; i < DIAG_LEAD_SAMPLES; i++) hdr.f.lead_q8_8[i] = (uint16_t) (1200 + 40 * i - (slot ? 2000 : 0));
        hdr.f.battery_voltage_end_x1000 = (uint16_t) (hdr.f.battery_voltage_x1000 - 150);
        hdr.f.lead_corr_end_q8_8 = (uint16_t) -700;
        hdr.f.adc_battery_current_end = (uint8_t) (hdr.f.adc_battery_current + 3);
    }
    hdr.f.slot = (uint8_t) slot;
    hdr.f.result_gen = (uint8_t) (slot + 1);
    diag_results(&hdr.f, &an, hdr.f.page[0], hdr.f.page[1], hdr.f.page[3], hdr.f.page[4]);
    hdr.f.page[0][9] |= 0x10 | 0x08;                 // as sent: hall calibrated, slot 0 valid
    for (int i = 0; i < 6; i++) hdr.f.page[2][i] = diag_angle_q8_8_to_deg_x10(hdr.f.sector_q8_8[i]);
    hdr.f.page[2][6] = 3; hdr.f.page[2][7] = 4; hdr.f.page[2][8] = 3; hdr.f.page[2][9] = 600;
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < DIAG_HEADER_CRC_OFFSET; i++) crc16(hdr.b[i], &crc);
    for (unsigned i = 0; i < sizeof(rec); i++) crc16(((uint8_t *) rec)[i], &crc);
    hdr.b[DIAG_HEADER_CRC_OFFSET] = (uint8_t) (crc & 0xFF);
    hdr.b[DIAG_HEADER_CRC_OFFSET + 1] = (uint8_t) (crc >> 8);
    memcpy(&region[slot * SLOT_BYTES], hdr.b, 256);
    memcpy(&region[slot * SLOT_BYTES + 256], rec, sizeof(rec));
}

// capture format 2: the duty bits must not disturb anything format 1 reads, and must
// come back unchanged for every value next to full-scale neighbours
static void v2_bits(void)
{
    gen_t g = { 120, 1, 600, 1, 95, 2.0, -1, {2037, 2058, 2044}, 128 };
    diag_an_t a1, a2;
    int16_t p1a[10], p4a[10], p3a[6], p1b[10], p4b[10], p3b[6];
    uint32_t seed = rng;
    gen_version = 1; generate(&g); analyse(&g, &a1, 64, 1); diag_an_finish(&a1, p1a, p4a, p3a);
    for (unsigned k = 0; k < DIAG_SAMPLES; k++) CHECK(DIAG_REC_DUTY(&rec[k]) == 0, "format 1 record %u has duty bits", k);
    rng = seed;
    gen_version = 2; generate(&g); analyse(&g, &a2, 64, 1); diag_an_finish(&a2, p1b, p4b, p3b);
    CHECK(!memcmp(p1a, p1b, sizeof(p1a)) && !memcmp(p4a, p4b, sizeof(p4a)) && !memcmp(p3a, p3b, sizeof(p3a)),
          "page values differ between format 1 and format 2 records");
    CHECK(a1.hall_last == a2.hall_last && a1.enabled_seen == a2.enabled_seen, "hall / enabled differ");
    for (unsigned k = 0; k < DIAG_SAMPLES; k++) CHECK(DIAG_REC_DUTY(&rec[k]) == gen_duty((uint16_t) k), "record %u duty", k);
    for (unsigned d = 0; d < 256; d++) {
        for (unsigned full = 0; full < 2; full++) {     // other fields all zeros / all ones
            diag_rec_t r;
            uint16_t raw = full ? 0x0FFFu : 0u, hall = full ? 7u : 0u, en = full;
            r.i1_hall = (uint16_t) (raw | (hall << 12) | ((d & 0x80u) << 8));
            r.i2_en = (uint16_t) (raw | (en << 12) | ((d & 0x70u) << 9));
            r.i3 = (uint16_t) (raw | (d << 12));
            CHECK(DIAG_REC_DUTY(&r) == d && DIAG_RAW(r.i1_hall) == raw && DIAG_RAW(r.i2_en) == raw && DIAG_RAW(r.i3) == raw
                  && DIAG_REC_HALL(&r) == hall && DIAG_REC_ENABLED(&r) == en, "duty %u packing", d);
        }
    }
    printf("format 2: duty bits round-trip for 0..255, currents / hall / enabled unchanged, pages identical to format 1\n");
}

static int write_region(const char *path, int version)
{
    gen_t spin = { 120, 4, 600, 1, 95, 2.0, -1, {2037, 2058, 2044}, 128 };
    gen_t rest = { 0, 1, 0, 1, 0, 1.5, -1, {2037, 2058, 2044}, 128 };
    gen_version = version;
    make_slot(0, &spin, 1, 120, 90 << 8);
    make_slot(1, &rest, 3, 0, 0);
    gen_version = 2;
    FILE *f = fopen(path, "wb");
    if (!f || fwrite(region, 1, sizeof(region), f) != sizeof(region)) { printf("cannot write %s\n", path); return 2; }
    fclose(f);
    printf("region image, format %d: %s (%zu bytes = the two capture slots, the first 0x4200 bytes of the region): slot 0 spin capture, slot 1 REST\n",
           version, path, sizeof(region));
    return 0;
}

// derived wheel speed (diag.h DIAG_DERIVED_WHEEL_SPEED): the firmware's conversion with the
// firmware's K against an exact 64-bit reference; the listed points assume K = 414
static void derived_speed(void)
{
    static const struct { uint16_t erps, speed_x10; } pt[] = {
        { 0, 0 }, { 1, 1 }, { 20, 32 }, { 100, 161 }, { 153, 247 }, { 158, 255 }, { 159, 257 },
        { 313, 506 }, { 600, 970 }, { 617, 997 }, { 618, 999 }, { 619, 999 }, { 2000, 999 }, { 65535, 999 },
    };
    unsigned k = DIAG_WHEEL_SPEED_K_X256;
    printf("derived wheel speed: K = %u / 256 (0.1 km/h per erps)\n", k);
    CHECK(k == 414, "points below are for K = 414, diag.h has %u: update them", k);
    for (unsigned i = 0; i < sizeof(pt) / sizeof(pt[0]); i++) {
        uint16_t got = diag_derived_speed_x10(pt[i].erps, (uint16_t) k);
        printf("  erps %5u -> %3u (%2u.%u km/h)\n", pt[i].erps, got, got / 10, got % 10);
        CHECK(got == pt[i].speed_x10, "erps %u: %u, expected %u", pt[i].erps, got, pt[i].speed_x10);
    }
    // every erps, and K over the whole walk-ratio range: exact, monotonic, clamped, 0 only at 0
    static const unsigned ks[] = { 80, 400, 414, 429, 550, 65535 };
    for (unsigned j = 0; j < sizeof(ks) / sizeof(ks[0]); j++) {
        uint16_t prev = 0;
        for (uint32_t e = 0; e <= 65535; e++) {
            uint64_t ref = ((uint64_t) e * ks[j]) >> 8;
            if (ref > 999) ref = 999;
            uint16_t got = diag_derived_speed_x10((uint16_t) e, (uint16_t) ks[j]);
            if (got != ref || got < prev) { CHECK(0, "K %u erps %u: %u, reference %u, previous %u", ks[j], e, got, (unsigned) ref, prev); break; }
            prev = got;
        }
    }
    // what a 16-bit product would have given at 313 erps (the reason for the 32-bit one)
    CHECK((uint16_t) ((uint16_t) (313u * 414u) >> 8) == 250, "16-bit wrap example");
    CHECK(diag_derived_speed_x10(1, 414) > 0 && diag_derived_speed_x10(0, 414) == 0, "speed 0 exactly when erps 0 (standstill check)");
}

int main(int argc, char **argv)
{
    printf("diag harness — analysis = diag_analysis.c (firmware file, -DDIAG_HOST)\n");
    sweep();
    slices_equal();
    extremes();
    dead_channel();
    flags();
    derived_speed();
    v2_bits();
    // usage: harness [region_v2.bin [region_v1.bin [expected_duty.csv]]]
    if (argc > 1 && write_region(argv[1], 2)) return 2;
    if (argc > 2 && write_region(argv[2], 1)) return 2;
    if (argc > 3) {     // what decode.py must print as k,duty_step for slot 0 of the format 2 image
        FILE *f = fopen(argv[3], "w");
        if (!f) { printf("cannot write %s\n", argv[3]); return 2; }
        for (unsigned k = 0; k < DIAG_SAMPLES; k++) fprintf(f, "%u,%u\n", k, gen_duty((uint16_t) k));
        fclose(f);
    }
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
