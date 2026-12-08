// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the regulator's record (hub task M17 item 1): firmware files foc_rec.h / foc_rec.c
 * unchanged (-DDIAG_HOST).
 *   1. layout: sizes and the offsets the hub's tool reads by
 *   2. cells: the band edges (speed and Iq), every sum against a reference kept in 64 bits, the
 *      rounding of the currents and voltages, a cell at its end
 *   3. commands: freeze, run, clear, an unknown number; `clears`
 *   4. counters: runs started, ended by cause, passes held by cause, aborts by cause; a cause
 *      number beyond the table
 *   5. trips: count, cut flags of the last and of all
 * Writes rec_dump.bin (the struct as the hub reads it from RAM) for foc_rec.py.
 * usage: rec_test           exit 0 = every check passed
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include "foc_rec.h"

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (fails < 25) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } fails++; } } while (0)

static uint32_t rng = 20261204u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }
static int32_t rnd_s(int32_t amp) { return (int32_t) (rnd() % (uint32_t) (2 * amp + 1)) - amp; }

static foc_rec_t r;

typedef struct { long long n, bound, pin, act, erps, id, iq, vd, vq, batt, app, want; } ref_t;
static ref_t ref[FOC_REC_SPEED_BANDS][FOC_REC_LOAD_BANDS];

static int ref_band(unsigned erps)
{
    static const unsigned e[] = { 170, 230, 260, 290, 330, 370 };
    int b = -1;
    for (int i = 0; i < 6; i++) if (erps >= e[i]) b = i;
    return b;
}
static long long round_div(long long v, int shift)     // as the firmware: add half, shift right (floor)
{
    long long h = 1LL << (shift - 1), d = 1LL << shift, x = v + h;
    return (x >= 0) ? x / d : -((-x + d - 1) / d);
}
static void ref_add(const foc_rec_in_t *in)
{
    int sb = ref_band(in->erps);
    if (sb < 0) return;
    int lb = (in->iq_mean < 800) ? 0 : ((in->iq_mean <= 2400) ? 1 : 2);
    ref_t *c = &ref[sb][lb];
    if (c->n >= 65535) return;
    c->n++; c->bound += !!in->at_bound; c->pin += (in->duty >= 244); c->act += !!in->acting;
    c->erps += in->erps; c->id += round_div(in->id, 3); c->iq += round_div(in->iq, 3);
    c->vd += round_div(in->vd, 4); c->vq += round_div(in->vq, 4);
    c->batt += in->battery; c->app += in->applied; c->want += in->wanted;
}
static void compare(const char *what)
{
    for (unsigned s = 0; s < FOC_REC_SPEED_BANDS; s++) for (unsigned l = 0; l < FOC_REC_LOAD_BANDS; l++) {
        const foc_rec_cell_t *c = &r.cell[s][l];
        const ref_t *x = &ref[s][l];
        CHECK(c->n == x->n && c->at_bound == x->bound && c->pinned == x->pin && c->acting == x->act
              && c->erps_sum == x->erps && c->id_sum == x->id && c->iq_sum == x->iq && c->vd_sum == x->vd && c->vq_sum == x->vq
              && c->batt_sum == x->batt && c->applied_sum == x->app && c->wanted_sum == x->want,
              "%s: cell [%u][%u] differs from the reference (n %u / %lld)", what, s, l, c->n, x->n);
    }
}
static foc_rec_in_t sample(unsigned erps, int iq_mean)
{
    foc_rec_in_t in;
    memset(&in, 0, sizeof(in));
    in.erps = (uint16_t) erps; in.iq_mean = (int16_t) iq_mean;
    in.id = (int16_t) rnd_s(16000); in.iq = (int16_t) rnd_s(16000);
    in.vd = (int16_t) rnd_s(15000); in.vq = (int16_t) rnd_s(15000);
    in.applied = (int16_t) rnd_s(2184); in.wanted = (int16_t) rnd_s(2184);
    in.battery = (uint8_t) (rnd() % 150u); in.duty = (uint8_t) (rnd() % 256u);
    in.at_bound = (uint8_t) (rnd() % 5u == 0); in.acting = (uint8_t) (rnd() % 2u);
    return in;
}
static void add(const foc_rec_in_t *in) { foc_rec_sample(&r, in); ref_add(in); }

int main(void)
{
    printf("regulator record host test - firmware files foc_rec.h, foc_rec.c (-DDIAG_HOST)\n");
    // ---- 1. layout
    printf("layout: foc_rec_t %zu bytes; cmd %zu, state %zu, clears %zu, trips %zu, trip_cut_last %zu, trip_cut_or %zu, trip_state_last %zu,\n"
           "  entries %zu, passes %zu, exits %zu (%u x 2), holds %zu (%u x 2), aborts %zu (%u x 1), cells %zu (%u x %u of %zu bytes)\n",
           sizeof(foc_rec_t), offsetof(foc_rec_t, cmd), offsetof(foc_rec_t, state), offsetof(foc_rec_t, clears), offsetof(foc_rec_t, trips),
           offsetof(foc_rec_t, trip_cut_last), offsetof(foc_rec_t, trip_cut_or), offsetof(foc_rec_t, trip_state_last),
           offsetof(foc_rec_t, entries), offsetof(foc_rec_t, passes), offsetof(foc_rec_t, exits), FOC_REC_EXITS,
           offsetof(foc_rec_t, holds), FOC_REC_HOLDS, offsetof(foc_rec_t, aborts), FOC_REC_ABORTS, offsetof(foc_rec_t, cell),
           FOC_REC_SPEED_BANDS, FOC_REC_LOAD_BANDS, sizeof(foc_rec_cell_t));
    CHECK(offsetof(foc_rec_t, entries) == 8 && offsetof(foc_rec_t, exits) == 12 && offsetof(foc_rec_t, holds) == 40
          && offsetof(foc_rec_t, aborts) == 60 && offsetof(foc_rec_t, cell) == 68, "header offsets");
    CHECK(offsetof(foc_rec_cell_t, erps_sum) == 8 && offsetof(foc_rec_cell_t, id_sum) == 12 && offsetof(foc_rec_cell_t, vd_sum) == 20
          && offsetof(foc_rec_cell_t, batt_sum) == 28 && offsetof(foc_rec_cell_t, applied_sum) == 32 && offsetof(foc_rec_cell_t, wanted_sum) == 36, "cell offsets");

    // ---- 2. cells
    memset(&r, 0, sizeof(r));
    static const struct { unsigned erps; int sb; } se[] = { {0,-1},{169,-1},{170,0},{229,0},{230,1},{259,1},{260,2},{289,2},{290,3},{329,3},{330,4},{369,4},{370,5},{450,5},{5000,5} };
    static const struct { int iq; int lb; } le[] = { {-3000,0},{0,0},{799,0},{800,1},{2400,1},{2401,2},{32767,2} };
    for (unsigned i = 0; i < sizeof(se) / sizeof(se[0]); i++) for (unsigned k = 0; k < sizeof(le) / sizeof(le[0]); k++) {
        foc_rec_t before = r;
        foc_rec_in_t in = sample(se[i].erps, le[k].iq);
        in.erps = (uint16_t) se[i].erps;
        foc_rec_sample(&r, &in);
        if (se[i].sb < 0) { CHECK(!memcmp(&before, &r, sizeof(r)), "%u erps: something was added", se[i].erps); continue; }
        CHECK(r.cell[se[i].sb][le[k].lb].n == before.cell[se[i].sb][le[k].lb].n + 1u, "%u erps, Iq mean %d: not in cell [%d][%d]", se[i].erps, le[k].iq, se[i].sb, le[k].lb);
        unsigned total = 0, was = 0;
        for (unsigned s = 0; s < 6; s++) for (unsigned l = 0; l < 3; l++) { total += r.cell[s][l].n; was += before.cell[s][l].n; }
        CHECK(total == was + 1u, "%u erps, Iq mean %d: more than one cell took it", se[i].erps, le[k].iq);
    }
    {   // 5000 erps is summed as 4095 (a sum can then never overflow)
        memset(&r, 0, sizeof(r));
        foc_rec_in_t in = sample(5000, 0);
        foc_rec_sample(&r, &in);
        CHECK(r.cell[5][0].erps_sum == 4095u, "erps above 4095 not limited in the sum");
    }
    printf("cells: band edges 170 / 230 / 260 / 290 / 330 / 370 erps and Iq mean 100 / 300 counts (100 and 300 in the middle band, negative in the first)\n");
    memset(&r, 0, sizeof(r));
    memset(ref, 0, sizeof(ref));
    for (long i = 0; i < 400000; i++) {
        foc_rec_in_t in = sample(100u + rnd() % 400u, rnd_s(4000));
        add(&in);
    }
    compare("400 000 random samples");
    {   // the rounding: (v + 4) >> 3 and (v + 8) >> 4 on negative and positive values
        memset(&r, 0, sizeof(r));
        foc_rec_in_t in = sample(200, 0);
        in.id = -12; in.iq = 11; in.vd = -24; in.vq = 23;        // -1.5 -> -1, 1.375 -> 1, -1.5 -> -1, 1.44 -> 1
        foc_rec_sample(&r, &in);
        CHECK(r.cell[0][0].id_sum == -1 && r.cell[0][0].iq_sum == 1 && r.cell[0][0].vd_sum == -1 && r.cell[0][0].vq_sum == 1, "rounding");
    }
    // a cell at its end: 70 000 samples into one cell, the largest values
    memset(&r, 0, sizeof(r));
    memset(ref, 0, sizeof(ref));
    foc_rec_cell_t at_end;
    memset(&at_end, 0, sizeof(at_end));
    for (long i = 0; i < 70000; i++) {
        foc_rec_in_t in = sample(4095, 3000);
        in.id = 16376; in.iq = -16376; in.vd = 32767; in.vq = -32768; in.applied = 2184; in.wanted = -2184; in.battery = 255;
        add(&in);
        if (i == 65534) at_end = r.cell[5][2];
    }
    compare("a cell at its end");
    CHECK(r.cell[5][2].n == 65535u && !memcmp(&at_end, &r.cell[5][2], sizeof(at_end)), "a cell at its end changed");
    CHECK(r.cell[5][2].erps_sum == 65535u * 4095u && r.cell[5][2].id_sum == 65535 * 2047 && r.cell[5][2].vq_sum == -65535 * 2048
          && r.cell[5][2].batt_sum == 65535u * 255u && r.cell[5][2].applied_sum == 65535 * 2184, "largest sums");
    printf("  400 000 random samples: every sum equals the 64-bit reference; a cell stops at 65 535 samples with all its sums\n"
           "  (largest sums there: erps %u, Id %d, Vq %d, battery %u, angle %d - all inside 32 bits)\n",
           r.cell[5][2].erps_sum, r.cell[5][2].id_sum, r.cell[5][2].vq_sum, r.cell[5][2].batt_sum, r.cell[5][2].applied_sum);

    // ---- 3. commands
    memset(&r, 0, sizeof(r));
    foc_rec_in_t one = sample(250, 1000);
    foc_rec_sample(&r, &one);
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 0);
    CHECK(r.passes == 1 && r.cell[1][1].n == 1, "running: a pass and a sample");
    r.cmd = FOC_REC_CMD_FREEZE;
    foc_rec_pass(&r, 0, 1, 0, 0, 0, 0);
    CHECK(r.cmd == 0 && r.state == FOC_REC_STATE_FROZEN && r.passes == 1 && r.entries == 0, "freeze: taken in that pass, the pass itself not counted");
    foc_rec_t frozen = r;
    for (int i = 0; i < 50; i++) { foc_rec_sample(&r, &one); foc_rec_pass(&r, 1, 0, 3, 2, 0, 4); foc_rec_trip(&r, 0xFF, 2); }
    CHECK(!memcmp(&frozen, &r, sizeof(r)), "frozen: something changed");
    r.cmd = FOC_REC_CMD_RUN;
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 0);
    foc_rec_sample(&r, &one);
    CHECK(r.cmd == 0 && r.state == 0 && r.passes == 2 && r.cell[1][1].n == 2, "run: counting again, nothing cleared");
    r.cmd = 77;
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 0);
    CHECK(r.cmd == 0 && r.state == 0 && r.passes == 3 && r.cell[1][1].n == 2, "an unknown command: taken, nothing done");
    r.trips = 3; r.trip_cut_or = 0x55; r.clears = 254;
    r.cmd = FOC_REC_CMD_FREEZE;
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 0);
    r.cmd = FOC_REC_CMD_CLEAR;
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 0);
    {
        foc_rec_t z;
        memset(&z, 0, sizeof(z));
        z.clears = 255; z.passes = 1;       // the pass of the clear is the first of the new block
        CHECK(!memcmp(&z, &r, sizeof(r)), "clear: not everything is 0 (clears %u, passes %u, state %u)", r.clears, r.passes, r.state);
    }
    r.cmd = FOC_REC_CMD_CLEAR;
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 0);
    CHECK(r.clears == 0, "clears does not wrap");
    printf("commands: freeze (nothing is added, the struct does not change), run, clear (everything 0, also a freeze; `clears` + 1, wraps at 256),\n"
           "  an unknown number is taken and does nothing; each within the pass that finds it\n");

    // ---- 4. counters
    memset(&r, 0, sizeof(r));
    foc_rec_pass(&r, 0, 1, 0, 0, 0, 0);     // idle -> dry: a run starts
    foc_rec_pass(&r, 1, 1, 0, 3, 0, 0);     // dry, held by cause 3
    foc_rec_pass(&r, 1, 1, 0, 3, 0, 0);
    foc_rec_pass(&r, 1, 2, 0, 0, 0, 0);     // dry -> act: a run starts
    foc_rec_pass(&r, 2, 2, 0, 7, 0, 0);
    foc_rec_pass(&r, 2, 2, 0, 9, 0, 0);     // a hold cause beyond the table: not counted
    foc_rec_pass(&r, 2, 3, 6, 0, 0, 4);     // act -> out by cause 6, abort 4 latched in this pass
    foc_rec_pass(&r, 3, 3, 6, 5, 4, 4);     // on its way back: no run, no new abort, a hold cause outside a run is not counted
    foc_rec_pass(&r, 3, 0, 6, 0, 4, 4);
    foc_rec_pass(&r, 0, 2, 0, 0, 0, 0);     // a run starts
    foc_rec_pass(&r, 2, 0, 200, 0, 0, 0);   // ended by a cause beyond the table: counted in the last entry
    foc_rec_pass(&r, 0, 0, 0, 0, 0, 99);    // an abort beyond the table: counted in entry 0
    CHECK(r.entries == 3 && r.exits[6] == 1 && r.exits[13] == 1 && r.holds[3] == 2 && r.holds[7] == 1 && r.holds[5] == 0
          && r.aborts[4] == 1 && r.aborts[0] == 1 && r.passes == 12, "counters: entries %u exits[6] %u exits[13] %u holds[3] %u holds[7] %u aborts[4] %u aborts[0] %u passes %u",
          r.entries, r.exits[6], r.exits[13], r.holds[3], r.holds[7], r.aborts[4], r.aborts[0], r.passes);
    unsigned sum = 0;
    for (unsigned i = 0; i < FOC_REC_EXITS; i++) sum += r.exits[i];
    CHECK(sum == 2, "exits counted twice");
    r.passes = 65535; r.holds[1] = 65535; r.aborts[2] = 255;
    foc_rec_pass(&r, 1, 1, 0, 1, 0, 2);
    CHECK(r.passes == 65535 && r.holds[1] == 65535 && r.aborts[2] == 255, "a counter went round");
    printf("counters: a run starts (also dry <-> act), ends by the cause shown in that pass, passes held by cause, aborts when they latch;\n"
           "  cause numbers beyond the tables do not write outside them; counters stop at their largest value\n");

    // ---- 5. trips
    memset(&r, 0, sizeof(r));
    foc_rec_trip(&r, FOC_REC_CUT_DUTY_TARGET, 2);
    foc_rec_trip(&r, FOC_REC_CUT_OVERSHOOT | FOC_REC_CUT_BATT_TARGET, 0);
    CHECK(r.trips == 2 && r.trip_cut_last == 0x28 && r.trip_cut_or == 0x38 && r.trip_state_last == 0, "trips");
    r.trips = 255;
    foc_rec_trip(&r, 0, 1);
    CHECK(r.trips == 255, "trip count went round");
    printf("trips: count, the cut flags of the last and of all since the clear, the regulator's state at the last\n");

    // ---- a dump for foc_rec.py
    memset(&r, 0, sizeof(r));
    r.clears = 7;
    foc_rec_pass(&r, 0, 2, 0, 0, 0, 0);
    foc_rec_pass(&r, 2, 2, 0, 2, 0, 0);
    foc_rec_pass(&r, 2, 0, 4, 0, 0, 0);
    foc_rec_trip(&r, FOC_REC_CUT_DUTY_TARGET | FOC_REC_CUT_BATT_TARGET, 3);
    for (int i = 0; i < 2000; i++) {
        foc_rec_in_t in;
        memset(&in, 0, sizeof(in));
        in.erps = 274; in.iq_mean = 40 * 8; in.id = -150 * 8; in.iq = 40 * 8; in.vd = -(300 << 4); in.vq = 800 << 4;
        in.applied = -801; in.wanted = -910; in.battery = 9; in.duty = (i < 500) ? 250 : 230; in.at_bound = (i < 100); in.acting = 1;
        foc_rec_sample(&r, &in);
    }
    FILE *f = fopen("rec_dump.bin", "wb");
    if (!f || fwrite(&r, 1, sizeof(r), f) != sizeof(r)) { printf("cannot write rec_dump.bin\n"); return 2; }
    fclose(f);
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
