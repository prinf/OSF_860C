// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the ride summary (hub task M7, 2026-12-04), compiled from the firmware
 * files diag_ride.h / diag_ride.c unchanged (-DDIAG_HOST); crc16 is extracted from
 * common.c.
 *   - layout: the offsets decode.py and the log entry state
 *   - the 200 Hz step against sums written the plain way, over a synthetic ride
 *   - writes  summary_zero.bin      an all-zero summary, sealed as a Save seals it (768 bytes)
 *             region_sum.bin        a dump of the whole region (0x5000 bytes): two empty slots
 *                                   and the synthetic summary behind them
 *             summary_expected.txt  the synthetic summary's values in decode.py's line form
 * usage: ride_test            exit 0 = every check passed
 */
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "diag_ride.h"
#include "diag_peak.h"
#include "phase_trip.h"

#include "crc16_extract.inc"
#include "sin_table_extract.inc"        // foc_shadow.c -> diag_analysis.c needs the table; not used by this test

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static uint32_t rng = 31337u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

// what diag.c's diag_ride_seal() does, without the firmware's globals
static void seal(diag_ride_t *r, uint16_t build_id, uint32_t ms, const diag_peak_t *peak)
{
    r->magic = DIAG_RIDE_MAGIC;
    r->version = DIAG_RIDE_VERSION;
    r->build_id = build_id;
    r->powered_ms = ms;
    r->saves++;
    if (peak) {
        for (int c = 0; c < 3; c++) if (peak->peak[c] > r->peak_all[c]) r->peak_all[c] = peak->peak[c];
        r->peak_ringed = peak->ringed; r->peak_updated = peak->updated;
        for (int c = 0; c < 3; c++) {
            for (int b = 0; b < 6; b++) { r->peak_count[b] += peak->count[c][b + 1]; r->peak_pair[b] += peak->pair[c][b + 1]; }
            r->peak_rail_count += peak->rail_count[c]; r->peak_rail_pair += peak->rail_pair[c];
            r->peak_zero[c] = peak->zero[c];
        }
    }
    uint16_t crc = 0xFFFF;
    const uint8_t *b = (const uint8_t *) r;
    for (unsigned i = 0; i < DIAG_RIDE_CRC_OFFSET; i++) crc16(b[i], &crc);
    r->crc = crc;
}

static int write_file(const char *path, const void *p, size_t n)
{
    FILE *f = fopen(path, "wb");
    if (!f || fwrite(p, 1, n, f) != n) { printf("cannot write %s\n", path); return 1; }
    fclose(f);
    return 0;
}

#include "ride_test_page.h"

// plain reference
typedef struct {
    uint32_t mode[5], pinned; long stop_frozen, stop_pinned, stop_neither;
    uint32_t passes, on, still, braw, bsum, bsum_on, bsum_still, erps_high, duty_a, duty_b, acting, pos, neg, fw, why[16];
    uint64_t energy;
    int64_t corr;
    long long id[4][3], iq[4][3];
    uint32_t n[4][3];
    unsigned vmin, vmax, emax, bmax, dmax, state_or, faults_or;
} ref_t;

int main(void)
{
    printf("ride summary host test - firmware files diag_ride.h, diag_ride.c (-DDIAG_HOST)\n");
    CHECK(sizeof(diag_ride_t) == 768, "size %zu", sizeof(diag_ride_t));
    CHECK(offsetof(diag_ride_t, powered_ms) == 8 && offsetof(diag_ride_t, batt_sum) == 24 && offsetof(diag_ride_t, energy_sum) == 40
          && offsetof(diag_ride_t, volt_min) == 48 && offsetof(diag_ride_t, passes_erps_high) == 56 && offsetof(diag_ride_t, trim_acting) == 68
          && offsetof(diag_ride_t, why) == 84 && offsetof(diag_ride_t, cell) == 148 && offsetof(diag_ride_t, hall_errors) == 292
          && offsetof(diag_ride_t, trim_mode) == 300 && offsetof(diag_ride_t, peak_all) == 304 && offsetof(diag_ride_t, batt_raw_sum) == 36
          && offsetof(diag_ride_t, peak_ringed) == 312 && offsetof(diag_ride_t, peak_count) == 320 && offsetof(diag_ride_t, peak_pair) == 344
          && offsetof(diag_ride_t, peak_rail_count) == 368 && offsetof(diag_ride_t, peak_zero) == 376 && offsetof(diag_ride_t, shadow) == 384
          && offsetof(diag_ride_t, corr_sum) == 672 && offsetof(diag_ride_t, session) == 680 && offsetof(diag_ride_t, gen) == 684
          && offsetof(diag_ride_t, reset_reason) == 688 && offsetof(diag_ride_t, batt_zero_15b) == 690
          && offsetof(diag_ride_t, batt_zero_mean_15b) == 692 && offsetof(diag_ride_t, batt_zero_status) == 694
          && offsetof(diag_ride_t, cell_saturated) == 695 && offsetof(diag_ride_t, shadow_samples) == 696
          && offsetof(diag_ride_t, shadow_enable) == 704 && offsetof(diag_ride_t, batt_scale_num) == 705
          && offsetof(diag_ride_t, batt_scale_den) == 706 && offsetof(diag_ride_t, mode_passes) == 708
          && offsetof(diag_ride_t, trim_pinned) == 728 && offsetof(diag_ride_t, hall_latches) == 732
          && offsetof(diag_ride_t, irq0_unseen) == 734 && offsetof(diag_ride_t, irq1_unseen) == 735 && offsetof(diag_ride_t, crc) == 766, "an offset moved: update decode.py and the comments");
    CHECK(sizeof(diag_peak_t) == 244, "peak table size");

    // ---- all-zero summary
    static diag_ride_t zero;
    seal(&zero, 32, 0, NULL);
    if (write_file("summary_zero.bin", &zero, sizeof(zero))) return 2;

    // ---- a synthetic ride: 40 minutes of passes with every input changing
    static diag_ride_t r;
    static ref_t f;
    diag_ride_in_t in;
    memset(&in, 0, sizeof(in));
    in.mode = 2;
    int pinned = 0;
    for (long n = 0; n < 40L * 60 * 200; n++) {
        if (rnd() % 400 == 0) in.enabled = (rnd() % 5) != 0;
        if (rnd() % 50 == 0) in.erps = in.enabled ? (uint16_t) (rnd() % 420) : 0;
        if (rnd() % 30 == 0) in.battery = (uint8_t) (in.enabled ? rnd() % 144 : rnd() % 3);
        in.battery_raw = (uint8_t) (in.battery + 3);
        if (rnd() % 30 == 0) in.duty = (uint8_t) (rnd() % 256);
        if (rnd() % 200 == 0) in.adc_voltage = (uint16_t) ((n < 100) ? 0 : 500 + rnd() % 160);
        in.standstill = (uint8_t) (!in.enabled && in.erps == 0);
        in.fresh = (rnd() % 6) != 0;
        in.id_corr = (int16_t) ((int) (rnd() % 8001) - 4000);
        in.iq_corr = (int16_t) ((int) (rnd() % 20001) - 2000);
        in.corr_q8_8 = (int16_t) ((int) (rnd() % 2549) - 1274);
        in.flags = (uint8_t) (((in.corr_q8_8 >= 1274) ? DIAG_RIDE_F_STOP_POS : 0) | ((in.corr_q8_8 <= -1274) ? DIAG_RIDE_F_STOP_NEG : 0)
                              | ((rnd() % 97 == 0) ? DIAG_RIDE_F_FW_FREEZE : 0));
        in.why = (uint8_t) (in.enabled ? ((rnd() % 3) ? 0 : rnd() % 16) : 1);
        in.acting = (uint8_t) ((in.why == 0) ? 1 : 2);
        if (rnd() % 5000 == 0) in.mode = (uint8_t) (rnd() % 5);
        if (rnd() % 300 == 0) pinned = (rnd() % 4) == 0;
        if (pinned) in.flags |= DIAG_RIDE_F_PINNED;
        in.system_state = (uint8_t) ((rnd() % 100000 == 0) ? 0x08 : 0);
        in.faults = (uint8_t) ((rnd() % 200000 == 0) ? 1 : 0);

        diag_ride_step(&r, &in);

        f.passes++; f.bsum += in.battery; f.braw += in.battery_raw; f.energy += (uint64_t) in.battery * in.adc_voltage;
        if (in.battery > f.bmax) f.bmax = in.battery;
        if (in.adc_voltage) { if (!f.vmin || in.adc_voltage < f.vmin) f.vmin = in.adc_voltage; if (in.adc_voltage > f.vmax) f.vmax = in.adc_voltage; }
        f.why[in.why]++; f.state_or |= in.system_state; f.faults_or |= in.faults; f.mode[in.mode]++;
        if (in.standstill) { f.still++; f.bsum_still += in.battery; }
        if (in.enabled) {
            f.on++; f.bsum_on += in.battery; f.corr += in.corr_q8_8;
            if (in.erps > f.emax) f.emax = in.erps;
            if (in.duty > f.dmax) f.dmax = in.duty;
            f.erps_high += in.erps > 180; f.duty_a += in.duty > 200; f.duty_b += in.duty > 250;
            f.acting += in.acting == 1; f.pos += in.corr_q8_8 >= 1274; f.neg += in.corr_q8_8 <= -1274;
            f.fw += (in.flags & DIAG_RIDE_F_FW_FREEZE) != 0; f.pinned += (in.flags & DIAG_RIDE_F_PINNED) != 0;
            if (in.corr_q8_8 <= -1274) {
                if (in.flags & DIAG_RIDE_F_FW_FREEZE) f.stop_frozen++;
                else if (in.duty >= 244) f.stop_pinned++;
                else f.stop_neither++;
            }
            if (in.fresh && in.erps >= 60) {
                int s = in.erps < 110 ? 0 : in.erps < 170 ? 1 : in.erps < 230 ? 2 : 3;
                int b = in.battery < 31 ? 0 : in.battery < 75 ? 1 : 2;
                f.id[s][b] += (long long) floor((in.id_corr + 4) / 8.0);
                f.iq[s][b] += (long long) floor((in.iq_corr + 4) / 8.0);
                f.n[s][b]++;
            }
        }
    }
    CHECK(r.passes == f.passes && r.passes_on == f.on && r.passes_still == f.still, "pass counts");
    CHECK(r.batt_raw_sum == f.braw && r.batt_raw_sum == r.batt_sum + 3u * r.passes &&
          r.batt_sum == f.bsum && r.batt_sum_on == f.bsum_on && r.batt_sum_still == f.bsum_still && r.energy_sum == f.energy, "battery sums");
    CHECK(r.volt_min == f.vmin && r.volt_max == f.vmax && r.erps_max == f.emax && r.batt_max == f.bmax && r.duty_max == f.dmax, "minima and maxima");
    CHECK(r.passes_erps_high == f.erps_high && r.passes_duty_a == f.duty_a && r.passes_duty_b == f.duty_b, "speed and duty times");
    CHECK(r.trim_acting == f.acting && r.trim_stop_pos == f.pos && r.trim_stop_neg == f.neg && r.fw_freeze == f.fw && r.corr_sum == f.corr, "lead trim");
    CHECK((r.stop_frozen_lo | ((long) r.stop_frozen_hi << 16)) == f.stop_frozen && (r.stop_pinned_lo | ((long) r.stop_pinned_hi << 16)) == f.stop_pinned &&
          (long) r.trim_stop_neg - f.stop_frozen - f.stop_pinned == f.stop_neither && f.stop_neither > 50, "the time at the lower stop in three parts");
    {   // M14 item 2: the three parts over more passes than 16 bits hold, and nothing counted with the drive off
        static diag_ride_t q;
        diag_ride_in_t qi;
        memset(&qi, 0, sizeof(qi));
        qi.enabled = 1; qi.erps = 250; qi.flags = DIAG_RIDE_F_STOP_NEG | DIAG_RIDE_F_FW_FREEZE; qi.duty = 255;
        for (long n = 0; n < 70000; n++) diag_ride_step(&q, &qi);              // frozen (also at high duty: frozen wins)
        qi.flags = DIAG_RIDE_F_STOP_NEG; qi.duty = 244;
        for (long n = 0; n < 140000; n++) diag_ride_step(&q, &qi);             // pinned, not frozen
        qi.duty = 243;
        for (long n = 0; n < 1000; n++) diag_ride_step(&q, &qi);               // neither
        qi.flags = DIAG_RIDE_F_FW_FREEZE; qi.duty = 255;
        for (long n = 0; n < 500; n++) diag_ride_step(&q, &qi);                // not at the stop: none of the three
        qi.flags = DIAG_RIDE_F_STOP_NEG | DIAG_RIDE_F_FW_FREEZE; qi.enabled = 0;
        for (long n = 0; n < 500; n++) diag_ride_step(&q, &qi);                // drive off: none
        qi.flags = DIAG_RIDE_F_STOP_POS | DIAG_RIDE_F_FW_FREEZE; qi.enabled = 1;
        for (long n = 0; n < 500; n++) diag_ride_step(&q, &qi);                // the upper stop: none
        CHECK(q.trim_stop_neg == 211000 && (q.stop_frozen_lo | ((long) q.stop_frozen_hi << 16)) == 70000 &&
              (q.stop_pinned_lo | ((long) q.stop_pinned_hi << 16)) == 140000, "stop split: 70 000 frozen, 140 000 pinned, 1 000 neither");
    }
    CHECK(!memcmp(r.why, f.why, sizeof(f.why)), "why codes");
    {   // M14 item 4: the high-speed cells against 64-bit sums
        static diag_ext_t x;
        long long ref[4][2][7];
        long duty_ref[4][2];
        memset(ref, 0, sizeof(ref)); memset(duty_ref, 0, sizeof(duty_ref));
        foc_shadow_out_t o;
        memset(&o, 0, sizeof(o));
        for (long n = 0; n < 3000000; n++) {
            uint32_t erps = (rnd() % 8 == 0) ? (uint32_t) (rnd() % 500) : (uint32_t) (225 + rnd() % 110);
            uint32_t batt = rnd() % 150, duty = rnd() % 256, fw = rnd() % 1821;
            o.id = (int16_t) ((int) (rnd() % 65535) - 32767); o.iq = (int16_t) ((int) (rnd() % 65535) - 32767);
            o.vd = (int16_t) ((int) (rnd() % 65535) - 32767); o.vq = (int16_t) ((int) (rnd() % 65535) - 32767);
            diag_ext_add(&x, erps, batt, duty, &o, fw);
            if (erps < 230) continue;
            int sp = erps < 260 ? 0 : erps < 290 ? 1 : erps < 330 ? 2 : 3, b = batt >= 75;
            if (duty >= 244) duty_ref[sp][0]++;
            if (duty >= 250) duty_ref[sp][1]++;
            long long *q = ref[sp][b];
            q[0]++; q[1] += erps; q[2] += (long long) floor((o.id + 4) / 8.0); q[3] += (long long) floor((o.iq + 4) / 8.0);
            q[4] += (long long) floor((o.vd + 8) / 16.0); q[5] += (long long) floor((o.vq + 8) / 16.0); q[6] += fw;
        }
        int bad = 0;
        long total = 0;
        for (int sp = 0; sp < 4; sp++) for (int b = 0; b < 2; b++) {
            const diag_ext_cell_t *c = &x.cell[sp][b]; const long long *q = ref[sp][b];
            if (c->n != q[0] || c->erps_sum != q[1] || c->id_sum != q[2] || c->iq_sum != q[3] || c->vd_sum != q[4] || c->vq_sum != q[5] || c->fw_sum != q[6]) bad++;
            total += (long) c->n;
        }
        for (int sp = 0; sp < 4; sp++) for (int k = 0; k < 2; k++)
            if (x.duty_ms[sp][k] != (duty_ref[sp][k] > 65535 ? 65535 : duty_ref[sp][k])) bad++;
        CHECK(bad == 0 && total > 2000000, "high-speed cells: sums, bands and duty times as the reference");
        CHECK(x.magic == 0 && x.session == 0 && x.gen == 0 && x.crc == 0 && x.reserved == 0, "high-speed cells: the page's header is not touched by a sample");
        // a cell at its end: every sum at its largest for the longest time - no wrap, then no more samples
        static diag_ext_t y;
        o.id = 32767; o.iq = -32767; o.vd = 32767; o.vq = -32767;
        for (long n = 0; n < 600000; n++) diag_ext_add(&y, 4000, 200, 255, &o, 5000);
        const diag_ext_cell_t *c = &y.cell[3][1];
        CHECK(c->n == DIAG_EXT_CELL_MAX && c->erps_sum == 4000u * DIAG_EXT_CELL_MAX && c->id_sum == 4096 * (int32_t) DIAG_EXT_CELL_MAX
              && c->iq_sum == -4096 * (int32_t) DIAG_EXT_CELL_MAX && c->vd_sum == 2048 * (int32_t) DIAG_EXT_CELL_MAX
              && c->fw_sum == 4095u * DIAG_EXT_CELL_MAX && y.duty_ms[3][0] == 65535 && y.duty_ms[3][1] == 65535,
              "high-speed cell at its end: stops at 524 287 samples with every sum inside 32 bits");
        for (uint32_t e = 0; e < 230; e++) diag_ext_add(&y, e, 200, 255, &o, 5000);
        CHECK(y.cell[0][1].n == 0 && y.duty_ms[0][0] == 0, "below 230 erps nothing is taken");
    }
    CHECK(r.system_state_or == f.state_or && r.faults_or == f.faults_or && r.trim_mode == in.mode, "health");
    CHECK(!memcmp(r.mode_passes, f.mode, sizeof(f.mode)) && r.trim_pinned == f.pinned && f.pinned > 1000 && f.mode[3] + f.mode[4] > 1000, "lead-trim modes and pinned time");
    long cells = 0;
    for (int s = 0; s < 4; s++) for (int b = 0; b < 3; b++) {
        CHECK(r.cell[s][b].id_sum == f.id[s][b] && r.cell[s][b].iq_sum == f.iq[s][b] && r.cell[s][b].n == f.n[s][b], "grid cell %d %d", s, b);
        cells += r.cell[s][b].n;
    }
    CHECK(f.vmin >= 500 && cells > 100000 && f.still > 1000 && f.fw > 100, "the synthetic ride does not exercise the summary");
    printf("synthetic ride: %u passes (%.0f min), %ld grid entries: every sum, count, minimum and maximum equal to the plain reference\n",
           (unsigned) r.passes, r.passes / 12000.0, cells);

    // extremes: the sums must not wrap in a long ride at full scale
    {
        static diag_ride_t x;
        diag_ride_in_t m;
        memset(&m, 0, sizeof(m));
        m.enabled = 1; m.battery = 143; m.adc_voltage = 1023; m.erps = 400; m.duty = 255; m.fresh = 1;
        m.id_corr = 32767; m.iq_corr = 32767; m.corr_q8_8 = 1274;
        for (long n = 0; n < 6L * 3600 * 200; n++) diag_ride_step(&x, &m);      // 6 hours
        CHECK(x.batt_sum == 143u * 6u * 3600u * 200u && x.energy_sum == 143ull * 1023ull * 6ull * 3600ull * 200ull, "battery sums wrap within 6 h");
        CHECK(x.corr_sum == 1274ll * 6 * 3600 * 200, "correction sum wraps");
        // grid: full-scale means (4096 counts) in one cell wrap an int32 after 2^31 / 4096 passes = 43 min
        // 6 h of 4096-count means in one cell: the sums stop at the end of 32 bits, the count with them, and the record says so
        CHECK(x.cell_saturated == 1 && x.cell[3][2].id_sum > 2147400000 && x.cell[3][2].iq_sum > 2147400000
              && x.cell[3][2].n == (uint32_t) (x.cell[3][2].id_sum / 4096), "grid saturation: flag %u sums %d %d n %u",
              x.cell_saturated, (int) x.cell[3][2].id_sum, (int) x.cell[3][2].iq_sum, (unsigned) x.cell[3][2].n);
        printf("6 h at full scale: battery, energy and correction sums do not wrap. A grid cell's Id / Iq sum stops at 2^31 counts\n"
               "  (43 min of a 4096-count mean in ONE cell, 6 h at a mean of 500 counts) with its count, and sets cell_saturated\n");
    }

    // ---- sealed like a Save, with a peak table; region file and expected values
    static diag_peak_t peak;
    peak.peak[0] = 1249; peak.peak[1] = 1140; peak.peak[2] = 1201;
    peak.zero[0] = 2031; peak.zero[1] = 2044; peak.zero[2] = 2052;
    peak.ringed = 231721; peak.updated = 37616;
    peak.count[0][1] = 11; peak.count[0][2] = 7; peak.count[0][3] = 2; peak.pair[0][1] = 5;
    peak.count[1][1] = 4; peak.count[2][4] = 3; peak.count[2][6] = 1; peak.pair[2][4] = 2; peak.rail_count[1] = 9; peak.rail_pair[1] = 8;
    // FOC shadow cells: a few samples through the firmware's own accumulator
    for (int k = 0; k < 500; k++) {
        foc_shadow_out_t o;
        memset(&o, 0, sizeof(o));
        o.ifd = (int16_t) (300 + k % 7); o.ifq = (int16_t) (900 - k % 11); o.vd = (int16_t) (-2000 + k); o.vq = (int16_t) ((k == 77) ? 16000 : 6000);
        foc_shadow_cell_add(&r.shadow[2][1], &o);
    }
    r.shadow_samples = 2400000; r.shadow_skipped = 1234; r.shadow_enable = 1; r.shadow_format = FOC_SH_CELL_FORMAT;
    r.wdt_gap_max = 61; r.wdt_gap_page_max = 344;
    r.peak_all[1] = 1300;
    r.hall_errors = 3; r.irq0_max = 15; r.irq1_max = 18; r.stack_free = 412;
    r.session = 12; r.gen = 57; r.reset_reason = 0x20;
    r.batt_zero_15b = 93; r.batt_zero_mean_15b = 93; r.batt_zero_status = 1;
    r.batt_scale_num = 25; r.batt_scale_den = 27; r.hall_latches = 2;
    r.irq0_unseen = 82; r.irq1_unseen = 63;
    // M14: phase-current trips, packed by the firmware's own function, and the 1300 split
    {
        phase_trip_t t;
        memset(&t, 0, sizeof(t));
        volatile int16_t smp[2][3] = { { 1410 * 8, -700 * 8, -710 * 8 }, { 1432 * 8, -712 * 8, -720 * 8 } };
        volatile uint16_t bias[3] = { 2031, 2044, 2052 };
        phase_trip_step(&t, 5000, 1);
        phase_trip_event(&t, 87u | (61u << 10) | (112u << 18), &smp[0][0], bias);
        for (int k = 0; k < 501; k++) phase_trip_step(&t, 5001 + k, 1);
        smp[1][0] = -1500 * 8; smp[1][1] = 4095 * 8 - 2044 * 8; smp[0][1] = 4090 * 8 - 2044 * 8;
        phase_trip_step(&t, 9000, 1);
        phase_trip_event(&t, 301u | (254u << 10) | (140u << 18), &smp[0][0], bias);
        r.trip_count = t.count;
        memcpy(r.trip_first, t.first, 16);
        r.peak_count_split = 1; r.peak_pair_split = 0;
        CHECK(t.count == 2 && t.state == PHASE_TRIP_LATCHED, "synthetic trips: two, the second latched at a rail");
    }
    seal(&r, 38, 2412345u, &peak);
    static uint8_t region[0x5000];
    memset(region, 0, sizeof(region));
    memcpy(region + 0x4200, &r, sizeof(r));
    {   // M14 item 4: an extension page saved with this record (session 12, record 57), in the second place
        static diag_ext_t x;
        foc_shadow_out_t o;
        memset(&o, 0, sizeof(o));
        o.id = -329 * 8; o.iq = 155 * 8; o.vd = (int16_t) (-700 * 16); o.vq = (int16_t) (590 * 16);
        for (int k = 0; k < 2000; k++) diag_ext_add(&x, 301, 60, (k < 1500) ? 252 : 240, &o, 910);
        x.magic = DIAG_EXT_MAGIC; x.session = 12; x.gen = 57;
        uint16_t c = 0xFFFF;
        for (unsigned i = 0; i < DIAG_EXT_CRC_OFFSET; i++) crc16(((const uint8_t *) &x)[i], &c);
        x.crc = c;
        memcpy(region + 0x4F00, &x, sizeof(x));
    }
    if (write_file("region_sum.bin", region, sizeof(region))) return 2;
    {   // M29 item 1: the same record as reg-rel (from build 269) saves it - no shadow cells, shadow_format 0xFF; the
        // extension page as before
        static diag_ride_t r2;
        static uint8_t region2[0x5000];
        r2 = r;
        memset(r2.shadow, 0, sizeof(r2.shadow));
        r2.shadow_full = 0; r2.shadow_format = FOC_SH_FORMAT_NONE;
        uint16_t c = 0xFFFF;
        for (unsigned i = 0; i < DIAG_RIDE_CRC_OFFSET; i++) crc16(((const uint8_t *) &r2)[i], &c);
        r2.crc = c;
        memcpy(region2, region, sizeof(region2));
        memcpy(region2 + 0x4200, &r2, sizeof(r2));
        if (write_file("region_sum_noshadow.bin", region2, sizeof(region2))) return 2;
        // image 1: the shadow's tick out as well - its counts and its switch are 0
        r2.shadow_samples = 0; r2.shadow_skipped = 0; r2.shadow_enable = 0;
        c = 0xFFFF;
        for (unsigned i = 0; i < DIAG_RIDE_CRC_OFFSET; i++) crc16(((const uint8_t *) &r2)[i], &c);
        r2.crc = c;
        memcpy(region2 + 0x4200, &r2, sizeof(r2));
        if (write_file("region_sum_shadowout.bin", region2, sizeof(region2))) return 2;
        r2.shadow_samples = r.shadow_samples; r2.shadow_skipped = r.shadow_skipped; r2.shadow_enable = r.shadow_enable;
        // next base D2: 501's record - the same field is the rail latch's count
        r2.build_id = 501; r2.shadow_full = 259;
        c = 0xFFFF;
        for (unsigned i = 0; i < DIAG_RIDE_CRC_OFFSET; i++) crc16(((const uint8_t *) &r2)[i], &c);
        r2.crc = c;
        memcpy(region2 + 0x4200, &r2, sizeof(r2));
        if (write_file("region_sum_rail.bin", region2, sizeof(region2))) return 2;
    }
    FILE *e = fopen("summary_expected.txt", "w");
    if (!e) return 2;
    fprintf(e, "  session = 12\n  gen = 57\n  reset_reason = 32\n    -> this power-on started by: WATCHDOG\n");
    fprintf(e, "  batt_raw_sum = %u\n  batt_zero_15b = 93\n    -> zero in use 2.91 steps = 0.43 A\n  batt_zero_status = 1\n    -> measured zero in use\n", (unsigned) r.batt_raw_sum);
    fprintf(e, "  batt_scale = 25 27\n    -> real amps = steps x 0.16 x 25 / 27\n");
    fprintf(e, "  build_id = 38\n  powered_ms = 2412345\n  passes = %u\n  passes_on = %u\n  passes_still = %u\n", (unsigned) r.passes, (unsigned) r.passes_on, (unsigned) r.passes_still);
    fprintf(e, "  batt_sum = %u\n  batt_sum_on = %u\n  batt_sum_still = %u\n  energy_sum = %llu\n", (unsigned) r.batt_sum, (unsigned) r.batt_sum_on, (unsigned) r.batt_sum_still, (unsigned long long) r.energy_sum);
    fprintf(e, "  volt_min = %u\n  volt_max = %u\n  erps_max = %u\n  batt_max = %u\n  duty_max = %u\n", r.volt_min, r.volt_max, r.erps_max, r.batt_max, r.duty_max);
    fprintf(e, "  passes_erps_high = %u\n  passes_duty_a = %u\n  passes_duty_b = %u\n", (unsigned) r.passes_erps_high, (unsigned) r.passes_duty_a, (unsigned) r.passes_duty_b);
    fprintf(e, "  trim_acting = %u\n  trim_stop_pos = %u\n  trim_stop_neg = %u\n  fw_freeze = %u\n  corr_sum = %lld\n", (unsigned) r.trim_acting, (unsigned) r.trim_stop_pos, (unsigned) r.trim_stop_neg, (unsigned) r.fw_freeze, (long long) r.corr_sum);
    for (int w = 0; w < 16; w++) fprintf(e, "  why[%d] = %u\n", w, (unsigned) r.why[w]);
    for (int s = 0; s < 4; s++) for (int b = 0; b < 3; b++)
        fprintf(e, "  cell[%d][%d] = %d %d %u\n", s, b, (int) r.cell[s][b].id_sum, (int) r.cell[s][b].iq_sum, (unsigned) r.cell[s][b].n);
    fprintf(e, "    -> time the handlers really occupy: ISR0 17.6 us, ISR1 20.0 us (the maxima + 2.6 / 2.0 us they do not see)\n");
    fprintf(e, "  hall_errors = 3\n  irq0_max = 15\n  irq1_max = 18\n  stack_free = 412\n  trim_mode = %u\n  system_state_or = %u\n  faults_or = %u\n  saves = 1\n", r.trim_mode, r.system_state_or, r.faults_or);
    fprintf(e, "  peak_all = 1249 1300 1201\n  peak_zero = 2031 2044 2052\n  peak_ringed = 231721\n  peak_updated = 37616\n");
    fprintf(e, "  peak_count = 15 7 2 3 0 1\n  peak_pair = 5 0 0 2 0 0\n  peak_rail_count = 9\n  peak_rail_pair = 8\n");
    fprintf(e, "  peak_count_split = 1\n  peak_pair_split = 0\n");
    fprintf(e, "    -> of the 2 samples above 1200 up to 1400 counts: 1 up to 1300, 1 above 1300 (two in a row: 0 up to 1300 or mixed, 0 above 1300)\n");
    fprintf(e, "  stop_frozen = %ld\n  stop_pinned = %ld\n", (long) (r.stop_frozen_lo | ((long) r.stop_frozen_hi << 16)), (long) (r.stop_pinned_lo | ((long) r.stop_pinned_hi << 16)));
    fprintf(e, "  trip_count = 2\n");
    fprintf(e, "    -> first phase-current trip: 87 erps, duty 61 of 255, battery reading 112 steps, raw - zero 1432 / -712 / -720 counts (steps of 4)\n");
    fprintf(e, "    -> last phase-current trip: 301 erps, duty 254 of 255, battery reading 140 steps, raw - zero -1500 / 2044 / -720 counts (steps of 4), a channel at a rail in both cycles, LATCHED the fault (E07)\n");
    fprintf(e, "  shadow[2][1] = %u %d %d %u %u %u\n", (unsigned) r.shadow[2][1].n, (int) r.shadow[2][1].ifd_lo, (int) r.shadow[2][1].ifq_lo,
            (unsigned) r.shadow[2][1].dev_d_sum, (unsigned) r.shadow[2][1].dev_q_sum, r.shadow[2][1].limit_hits);
    fprintf(e, "  shadow_format = 2\n  shadow_full = 0x000\n");
    fprintf(e, "  shadow_samples = 2400000\n  shadow_skipped = 1234\n  shadow_enable = 1\n");
    fprintf(e, "  wdt_gap_max = 61\n  wdt_gap_page_max = 344\n");
    fprintf(e, "    -> longest gap between two watchdog services 1.86 ms, longest with a flash page in it 10.50 ms (pages of earlier\n");
    fprintf(e, "       saves of this power-on); the watchdog resets at 500 cycles = 15.26 ms: margin 4.76 ms\n");
    fprintf(e, "  store_failed = 0x0\n");
    fprintf(e, "  mode_passes = %u %u %u %u %u\n  trim_pinned = %u\n  hall_latches = 2\n", (unsigned) r.mode_passes[0], (unsigned) r.mode_passes[1],
            (unsigned) r.mode_passes[2], (unsigned) r.mode_passes[3], (unsigned) r.mode_passes[4], (unsigned) r.trim_pinned);
    fprintf(e, "extension page 1 (flash 0x1000EF00): high-speed cells of session 12, saved with record number 57\n");
    fprintf(e, "  ext[2][0] = 2000 602000 -658000 310000 -1400000 1180000 1820000\n");
    fprintf(e, "  ext_duty_ms[2] = 1500 1500\n");
    fprintf(e, "    -> 290-329 erps: duty step 244 or above for 1.5 s, 250 or above for 1.5 s\n");
    fclose(e);

    test_foc_page();
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
