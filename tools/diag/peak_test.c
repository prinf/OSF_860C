// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the observe-only logic of hub tasks M1 and M3 (2026-12-04), compiled
 * from the firmware files unchanged (-DDIAG_HOST):
 *   diag_peak.h / diag_peak.c   peak-hold, level counters, two-in-a-row, rail rule
 *   diag_trig.h                 "duty begins to fall" detector of the release trigger
 *   diag_analysis.c             rotation of a ring capture into chronological order
 * usage: peak_test            exit 0 = every check passed
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "diag_peak.h"
#include "diag_trig.h"
#include "diag_analysis.h"

const int16_t sin_table[256];   // diag_analysis.c links against it; not used here

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static uint32_t rng = 2026u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

// ---- reference: the rule written the obvious way, no windows, no shortcuts
#define NL ((int) DIAG_PEAK_LEVELS)     // levels; index NL of the reference's counters = at a rail
#define NK (NL + 1)
typedef struct { uint16_t peak[3]; uint32_t count[3][NK], pair[3][NK]; uint16_t prev[3]; } ref_t;
static uint16_t ref_step(ref_t *r, const uint16_t raw[3], const uint16_t zero[3], int enabled)
{
    static const int level[NL] = { DIAG_PEAK_LEVEL_0, DIAG_PEAK_LEVEL_1, DIAG_PEAK_LEVEL_2, DIAG_PEAK_LEVEL_3, DIAG_PEAK_LEVEL_4, DIAG_PEAK_LEVEL_5 };
    uint16_t ev = 0;
    for (int c = 0; c < 3; c++) {
        int dev = abs((int) raw[c] - (int) zero[c]);
        if (dev > r->peak[c]) r->peak[c] = (uint16_t) dev;
        uint16_t f = 0;
        for (int l = 0; l < NL; l++) if (dev > level[l]) f |= (uint16_t) (1u << l);
        if (enabled && (raw[c] <= 8 || raw[c] >= 4087)) f |= (uint16_t) (1u << NL);
        for (int k = 0; k < NK; k++) {
            if (f & (1u << k)) { r->count[c][k]++; if (r->prev[c] & (1u << k)) r->pair[c][k]++; }
        }
        ev |= (uint16_t) (f | ((f & r->prev[c]) << 8));
        r->prev[c] = f;
    }
    return ev;
}

static uint16_t step(diag_peak_t *p, const uint16_t raw[3], int enabled)
{
    return DIAG_PEAK_STEP(p, raw[0], raw[1], raw[2], enabled);
}

// the struct's band counters as "above level l" / "at a rail" totals, the reference's form
static void totals(const diag_peak_t *p, uint32_t count[3][NK], uint32_t pair[3][NK])
{
    for (int c = 0; c < 3; c++) {
        for (int l = 0; l < NL; l++) {
            count[c][l] = 0; pair[c][l] = 0;
            for (int b = l + 1; b <= NL; b++) { count[c][l] += p->count[c][b]; pair[c][l] += p->pair[c][b]; }
        }
        count[c][NL] = p->rail_count[c];
        pair[c][NL] = p->rail_pair[c];
    }
}

static void same(const diag_peak_t *p, const ref_t *r, const char *what, long n)
{
    uint32_t count[3][NK], pair[3][NK];
    totals(p, count, pair);
    int ok = !memcmp(p->peak, r->peak, sizeof(r->peak)) && !memcmp(count, r->count, sizeof(r->count))
          && !memcmp(pair, r->pair, sizeof(r->pair));
    CHECK(ok, "%s: struct differs from the reference after %ld samples", what, n);
    CHECK((p->seq & 1u) == 0, "%s: seq odd after a step", what);
}

#define CNT(p, c, k)  (tot_count(&(p), (c), (k)))
#define PAIR(p, c, k) (tot_pair(&(p), (c), (k)))
static uint32_t tot_count(const diag_peak_t *p, int c, int k) { uint32_t a[3][NK], b[3][NK]; totals(p, a, b); return a[c][k]; }
static uint32_t tot_pair(const diag_peak_t *p, int c, int k) { uint32_t a[3][NK], b[3][NK]; totals(p, a, b); return b[c][k]; }

static void peak_directed(void)
{
    diag_peak_t p;
    memset(&p, 0, sizeof(p));
    diag_peak_set_zero(&p, 2030, 2040, 2050);
    uint32_t seq0 = p.seq;
    uint16_t s[3] = { 2030, 2040, 2050 };

    // never counts at or below the level; the peak follows
    s[0] = 2030 + 650; CHECK(step(&p, s, 1) == 0, "dev 650 is not above 650");
    s[0] = 2030 - 650; CHECK(step(&p, s, 1) == 0, "dev -650 is not above 650");
    CHECK(p.peak[0] == 650 && CNT(p, 0, 0) == 0 && PAIR(p, 0, 0) == 0, "peak 650, no counts");
    for (int i = 0; i < 1000; i++) { s[0] = (uint16_t) (2030 - 650 + rnd() % 1301); CHECK(step(&p, s, 1) == 0, "inside the level"); }
    CHECK(CNT(p, 0, 0) == 0, "nothing counted inside the level");
    uint32_t seq1 = p.seq;
    for (int i = 0; i < 1000; i++) { s[0] = (uint16_t) (2030 - 650 + rnd() % 1301); step(&p, s, 1); }
    CHECK(p.seq == seq1, "samples that change nothing do not move seq");
    CHECK(seq1 != seq0, "a new peak moved seq");

    // one sample above level 0: counted, no pair; the sample after it is not a pair either
    s[0] = 2030 + 651; CHECK(step(&p, s, 1) == DIAG_PEAK_EV_ABOVE(0), "651 above level 0");
    s[0] = 2030;       CHECK(step(&p, s, 1) == 0, "back inside");
    s[0] = 2030 - 651; CHECK(step(&p, s, 1) == DIAG_PEAK_EV_ABOVE(0), "-651 above level 0, alone");
    CHECK(CNT(p, 0, 0) == 2 && PAIR(p, 0, 0) == 0, "two single samples, no pair");
    // two in a row on the same channel: a pair, also with opposite signs
    s[0] = 2030 + 700; CHECK(step(&p, s, 1) == (DIAG_PEAK_EV_ABOVE(0) | DIAG_PEAK_EV_PAIR(0)), "second in a row = pair");
    s[0] = 2030 + 900; CHECK(step(&p, s, 1) == (DIAG_PEAK_EV_ABOVE(0) | DIAG_PEAK_EV_ABOVE(1) | DIAG_PEAK_EV_PAIR(0)),
                             "third in a row: pair at level 0, first at level 1");
    s[0] = 2030 + 1300; CHECK(step(&p, s, 1) == (7u | DIAG_PEAK_EV_PAIR(0) | DIAG_PEAK_EV_PAIR(1)), "1300: pairs at 0 and 1, first at 2");
    s[0] = 2030 + 1201; CHECK(step(&p, s, 1) == (7u | (7u << 8)), "1201 after 1300: pairs at the first three");
    s[0] = 2030;        step(&p, s, 1);
    {   // M14: the band above 1200 up to 1400 split at 1300 (all channels together)
        diag_peak_t u;
        memset(&u, 0, sizeof(u));
        diag_peak_set_zero(&u, 2030, 2040, 2050);
        uint16_t q[3] = { 2030, 2040, 2050 };
        q[0] = 2030 + 1300; step(&u, q, 1);
        CHECK(u.count[0][3] == 1 && u.count_split == 0, "1300 is not above 1300");
        q[0] = 2030 + 1301; step(&u, q, 1);
        CHECK(u.count[0][3] == 2 && u.count_split == 1 && u.pair[0][3] == 1 && u.pair_split == 0, "1301 after 1300: counted above 1300, the pair is not (the lower one is 1300)");
        q[0] = 2030 - 1400; step(&u, q, 1);
        CHECK(u.count_split == 2 && u.pair_split == 1, "-1400 after 1301: a pair above 1300");
        q[0] = 2030 + 1401; step(&u, q, 1);
        CHECK(u.count_split == 2 && u.pair_split == 2 && u.pair[0][3] == 3, "1401 after 1400: above the band, the pair's lower one is in it");
        q[0] = 2030 + 1250; step(&u, q, 1);
        CHECK(u.count_split == 2 && u.pair_split == 2 && u.pair[0][3] == 4, "1250 after 1401: pair in the band, lower part");
        q[0] = 2030; step(&u, q, 1);
        q[1] = 2040 + 1350; step(&u, q, 1); q[1] = 2040; q[2] = 2050 - 1350; step(&u, q, 1);
        CHECK(u.count_split == 4 && u.pair_split == 2, "other channels count into the same sum; different channels are no pair");
        u.count_split = 0xFFFE; u.pair_split = 0xFFFE;
        q[2] = 2050 + 1350; step(&u, q, 1); step(&u, q, 1); step(&u, q, 1);
        CHECK(u.count_split == 0xFFFF && u.pair_split == 0xFFFF, "both stop at 65535");
        diag_peak_clear(&u, 0);
        CHECK(u.count_split == 0 && u.pair_split == 0, "a clear clears them");
    }
    {   // the three upper levels (M2): 1400 / 1600 / 1800, never at the level itself
        diag_peak_t u;
        memset(&u, 0, sizeof(u));
        diag_peak_set_zero(&u, 2030, 2040, 2050);
        uint16_t t[3] = { 2030, 2040, 2050 };
        t[1] = 2040 + 1400; CHECK(step(&u, t, 1) == 7u, "dev 1400 is not above 1400");
        t[1] = 2040 - 1401; CHECK(step(&u, t, 1) == (15u | (7u << 8)), "-1401 after 1400: above 1400, pairs at the three below");
        t[1] = 2040 + 1601; CHECK(step(&u, t, 1) == (31u | (15u << 8)), "1601: above 1600, pair at 1400");
        t[1] = 2040 + 1801; CHECK(step(&u, t, 1) == (63u | (31u << 8)), "1801: above 1800, pair at 1600");
        t[1] = 2040 - 1900; CHECK(step(&u, t, 1) == (63u | (63u << 8)), "-1900: pair at 1800");
        t[1] = 2040; step(&u, t, 1);
        CHECK(CNT(u, 1, 3) == 4 && PAIR(u, 1, 3) == 3 && CNT(u, 1, 4) == 3 && PAIR(u, 1, 4) == 2 && CNT(u, 1, 5) == 2 && PAIR(u, 1, 5) == 1
              && CNT(u, 1, 0) == 5 && PAIR(u, 1, 0) == 4 && u.peak[1] == 1900, "upper levels: counters");
    }
    CHECK(CNT(p, 0, 0) == 6 && PAIR(p, 0, 0) == 4 && CNT(p, 0, 1) == 3 && PAIR(p, 0, 1) == 2
          && CNT(p, 0, 2) == 2 && PAIR(p, 0, 2) == 1, "counters of channel 0: %u %u %u %u %u %u",
          (unsigned) CNT(p, 0, 0), (unsigned) PAIR(p, 0, 0), (unsigned) CNT(p, 0, 1), (unsigned) PAIR(p, 0, 1),
          (unsigned) CNT(p, 0, 2), (unsigned) PAIR(p, 0, 2));
    // two in a row on DIFFERENT channels is not a pair
    s[0] = 2030 + 700; s[1] = 2040; CHECK(step(&p, s, 1) == DIAG_PEAK_EV_ABOVE(0), "channel 0 alone");
    s[0] = 2030; s[1] = 2040 + 700; CHECK(step(&p, s, 1) == DIAG_PEAK_EV_ABOVE(0), "then channel 1 alone: no pair");
    s[1] = 2040; step(&p, s, 1);
    CHECK(PAIR(p, 1, 0) == 0 && CNT(p, 1, 0) == 1, "channel 1: one sample, no pair");

    // rail rule: raw <= 8 or >= 4087, only with the drive enabled; 9 and 4086 are not rails
    diag_peak_clear(&p, 77);
    CHECK(p.clear_ms == 77 && p.peak[2] == 0 && CNT(p, 0, 0) == 0 && p.zero[2] == 2050 && (p.seq & 1u) == 0, "clear keeps the zero levels");
    s[2] = 9;    CHECK(!(step(&p, s, 1) & DIAG_PEAK_EV_RAIL), "raw 9 is not a rail");
    s[2] = 4086; CHECK(!(step(&p, s, 1) & DIAG_PEAK_EV_RAIL), "raw 4086 is not a rail");
    s[2] = 2050; step(&p, s, 1);
    s[2] = 8;    CHECK(step(&p, s, 0) == 63u, "raw 8 with the drive off: above all six levels, no rail event");
    s[2] = 8;    CHECK((step(&p, s, 1) & (DIAG_PEAK_EV_RAIL | DIAG_PEAK_EV_RAIL_PAIR)) == DIAG_PEAK_EV_RAIL, "first rail sample with the drive on");
    s[2] = 4087; CHECK((step(&p, s, 1) & (DIAG_PEAK_EV_RAIL | DIAG_PEAK_EV_RAIL_PAIR)) == (DIAG_PEAK_EV_RAIL | DIAG_PEAK_EV_RAIL_PAIR), "second rail sample: pair");
    s[2] = 2050; step(&p, s, 1);
    CHECK(CNT(p, 2, NL) == 2 && PAIR(p, 2, NL) == 1, "rail counters %u %u", (unsigned) CNT(p, 2, NL), (unsigned) PAIR(p, 2, NL));

    // a channel whose zero level sits at a rail (stuck from power-on): deviation 0, still counted as a rail
    diag_peak_set_zero(&p, 2030, 2040, 4095);
    diag_peak_clear(&p, 0);
    s[2] = 4095;
    CHECK(step(&p, s, 1) == DIAG_PEAK_EV_RAIL, "stuck channel: rail");
    CHECK(step(&p, s, 1) == (DIAG_PEAK_EV_RAIL | DIAG_PEAK_EV_RAIL_PAIR), "stuck channel: rail pair");
    CHECK(p.peak[2] == 0 && CNT(p, 2, 0) == 0, "stuck channel: deviation 0, no level count");
    printf("peak-hold: never counts at or below a level, two in a row only on the same channel, rail rule, stuck channel: checked\n");
}

static void peak_random(void)
{
    // against the plain reference: random walks with bursts, rails, drive on and off, zero levels anywhere
    long total = 0;
    for (int run = 0; run < 400; run++) {
        diag_peak_t p;
        ref_t r;
        memset(&p, 0, sizeof(p));
        memset(&r, 0, sizeof(r));
        uint16_t zero[3];
        for (int c = 0; c < 3; c++) zero[c] = (uint16_t) ((run % 8 == 0) ? rnd() % 4096 : 1900 + rnd() % 300);
        diag_peak_set_zero(&p, zero[0], zero[1], zero[2]);
        int amp = (int) (rnd() % 2100);
        for (int n = 0; n < 5000; n++) {
            uint16_t raw[3];
            for (int c = 0; c < 3; c++) {
                int v = zero[c] + (int) (rnd() % (2u * (unsigned) amp + 1u)) - amp;
                if (rnd() % 200 == 0) v = (rnd() & 1) ? (int) (rnd() % 12) : 4095 - (int) (rnd() % 12);
                if (v < 0) v = 0;
                if (v > 4095) v = 4095;
                raw[c] = (uint16_t) v;
            }
            int en = (rnd() % 10) != 0;
            if (rnd() % 500 == 0) amp = (int) (rnd() % 2100);
            uint16_t a = step(&p, raw, en), b = ref_step(&r, raw, zero, en);
            if (a != b) { CHECK(0, "run %d sample %d: events %04x, reference %04x", run, n, a, b); break; }
            total++;
        }
        same(&p, &r, "random", total);
    }
    printf("peak-hold: %ld random samples (levels, rails, drive on / off, zero levels anywhere): events, peaks and all counters equal to the plain rule\n", total);
}

static void release(void)
{
    // duty ramps as the firmware makes them: one update per ms (19 PWM cycles), in 1/256 duty steps
    struct { const char *name; int hold, down_per_ms_x256; int expect_fire; int max_ms; } cs[] = {
        { "fastest ramp-down (inverse step 9, 2.1 steps/ms)", 120, 540, 1, 4 },
        { "slowest ramp-down (inverse step 73, 0.26 steps/ms)", 120, 66, 1, 28 },
        { "1/8 per ms cutback", 200, -1, 1, 2 },
        { "steady with +-1 step jitter", 120, 0, 0, 0 },
        { "low duty (25): below the minimum", 25, 540, 0, 0 },
    };
    for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
        diag_release_t s = { 0, 0, 0 };
        int fired_at = -1, fall_start = -1;
        int32_t duty16 = ((cs[i].hold < 30) ? cs[i].hold : 30) << 8;
        // start: drive off, then ramp up to the hold value, hold 300 ms, then fall
        for (int ms = 0; ms < 3000 && fired_at < 0; ms++) {
            int enabled = ms >= 50;
            if (enabled && ms < 1200 && duty16 < (cs[i].hold << 8)) duty16 += 300;
            if (ms >= 1500) {
                if (fall_start < 0) fall_start = ms;
                if (cs[i].down_per_ms_x256 < 0) duty16 -= duty16 >> 3; else duty16 -= cs[i].down_per_ms_x256;
                if (duty16 < 0) duty16 = 0;
            }
            for (int k = 0; k < 19; k++) {
                int d = (duty16 + 0x80) >> 8;
                if (cs[i].down_per_ms_x256 == 0 && enabled) d += (int) (rnd() % 3) - 1;
                if (diag_release_step(&s, (uint8_t) d, (uint8_t) enabled, 4, 30) && fired_at < 0) fired_at = ms;
            }
        }
        if (cs[i].expect_fire) {
            CHECK(fired_at >= fall_start && fired_at - fall_start <= cs[i].max_ms, "%s: fired at %d ms, fall began at %d", cs[i].name, fired_at, fall_start);
            printf("release trigger, %s: fires %d ms after the fall begins\n", cs[i].name, fired_at - fall_start);
        } else {
            CHECK(fired_at < 0, "%s: fired at %d ms", cs[i].name, fired_at);
            printf("release trigger, %s: does not fire\n", cs[i].name);
        }
    }
}

static void rotation(void)
{
    static diag_rec_t a[DIAG_SAMPLES], b[DIAG_SAMPLES];
    static const uint16_t firsts[] = { 0, 1, 64, 128, 448, 512, 960, 1023 };
    static const uint16_t slices[] = { 1, 7, 64, 5000 };
    for (unsigned f = 0; f < sizeof(firsts) / sizeof(firsts[0]); f++) {
        for (unsigned sl = 0; sl < sizeof(slices) / sizeof(slices[0]); sl++) {
            for (unsigned k = 0; k < DIAG_SAMPLES; k++) {
                a[k].i1_hall = (uint16_t) k; a[k].i2_en = (uint16_t) (k * 3u); a[k].i3 = (uint16_t) ~k; a[k].angle = (uint16_t) (k * 64u);
            }
            memcpy(b, a, sizeof(a));
            diag_rot_t r;
            diag_rot_start(&r, firsts[f], DIAG_SAMPLES);
            unsigned passes = 0;
            while (!diag_rot_step(&r, a, slices[sl])) passes++;
            int ok = 1;
            for (unsigned k = 0; k < DIAG_SAMPLES; k++) ok &= !memcmp(&a[k], &b[(k + firsts[f]) % DIAG_SAMPLES], sizeof(diag_rec_t));
            CHECK(ok, "rotation by %u in slices of %u", firsts[f], slices[sl]);
            if (slices[sl] == 64) CHECK(passes <= 24, "rotation by %u needs %u passes of 64 swaps", firsts[f], passes);
        }
    }
    printf("ring rotation: record `first` ends at index 0 for every tested start and slice size; at most 24 main-loop passes of 64 swaps\n");
}

// ---- the interrupt-side code of the transient triggers, extracted verbatim from diag.c,
// run against stand-ins for the firmware's variables; the main-loop side is re-typed here
// (rotation of buffer and lead samples, sample count, trigger index) as diag.c does it
#include <stdbool.h>
static diag_rec_t diag_buf[DIAG_SAMPLES];
static volatile uint8_t diag_isr_mode, diag_isr_decimation, diag_isr_dec_cnt, diag_isr0_duty, diag_isr_wrapped;
static volatile uint16_t diag_isr_idx, diag_isr_duty_end, diag_isr_after;
static uint16_t diag_isr_lead[DIAG_LEAD_SAMPLES], diag_isr_post;
static uint32_t diag_isr_delay_cnt;
static uint8_t diag_isr_release_drop, diag_isr_release_min_duty;
static diag_release_t diag_isr_release;
static bool motor_just_starting;
static uint8_t ui8_curr_hall_pattern, ui8_motor_enabled;
static uint16_t ui16_angle_for_id_prev_q8_8, ui16_g_duty_cycle, ui16_lead_total_q8_8;
#include "transient_extract.inc"

static void transient(void)
{
    // (a) ring around a release, at decimation 1, 2, 4, armed early (ring goes round) and late (it does not)
    static const struct { uint8_t dec; long run_cycles; uint16_t post; } cs[] = {
        { 1, 40000, 640 }, { 2, 40000, 640 }, { 4, 40000, 640 }, { 1, 300, 640 }, { 4, 1700, 64 }, { 2, 5000, 960 },
    };
    for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
        memset(diag_buf, 0, sizeof(diag_buf));
        diag_isr_decimation = cs[i].dec; diag_isr_dec_cnt = 0; diag_isr_idx = 0; diag_isr_wrapped = 0; diag_isr_after = 0;
        diag_isr_post = cs[i].post; diag_isr_release_drop = 4; diag_isr_release_min_duty = 30;
        memset(&diag_isr_release, 0, sizeof(diag_isr_release));
        diag_isr_mode = DIAG_ISR_RING;
        ui8_motor_enabled = 1; motor_just_starting = false; ui8_curr_hall_pattern = 5;
        long cyc = 0, trig_cyc = -1, stored = 0, stored_at_trig = -1;
        int32_t duty16 = 120 << 8;
        while (diag_isr_mode != DIAG_ISR_OFF && cyc < 200000) {
            if (cyc >= cs[i].run_cycles && (cyc % 19) == 0) { duty16 -= 540; if (duty16 < 0) duty16 = 0; }
            diag_isr0_duty = (uint8_t) ((duty16 + 0x80) >> 8);
            ui16_g_duty_cycle = (uint16_t) duty16;
            ui16_angle_for_id_prev_q8_8 = (uint16_t) cyc;          // the cycle number is the "angle": order is checkable
            ui16_lead_total_q8_8 = (uint16_t) (cyc / 64);
            uint8_t mode_before = diag_isr_mode;
            uint16_t idx_before = diag_isr_idx;
            diag_isr_transient(mode_before, (uint16_t) (cyc & 0xFFF), 2000, 2100);
            if (diag_isr_idx != idx_before) stored++;
            if (mode_before == DIAG_ISR_RING && diag_isr_mode != DIAG_ISR_RING && trig_cyc < 0) { trig_cyc = cyc; stored_at_trig = stored - (diag_isr_idx != idx_before); }
            cyc++;
        }
        CHECK(diag_isr_mode == DIAG_ISR_OFF && trig_cyc >= cs[i].run_cycles, "case %u: no trigger / no stop", i);
        uint16_t first = diag_isr_idx;
        CHECK((first & 63u) == 0, "case %u: stopped at record %u, not a multiple of 64", i, first);
        CHECK(diag_isr_after >= cs[i].post && diag_isr_after < cs[i].post + 64u, "case %u: %u records after the trigger, wanted %u", i, diag_isr_after, cs[i].post);
        // main-loop side
        uint16_t samples = diag_isr_wrapped ? DIAG_SAMPLES : first;
        if (diag_isr_wrapped && first) {
            uint16_t lead[DIAG_LEAD_SAMPLES];
            for (unsigned k = 0; k < DIAG_LEAD_SAMPLES; k++) lead[k] = diag_isr_lead[(k + first / DIAG_LEAD_EVERY) & (DIAG_LEAD_SAMPLES - 1u)];
            memcpy(diag_isr_lead, lead, sizeof(lead));
            diag_rot_t r;
            diag_rot_start(&r, first, DIAG_SAMPLES);
            while (!diag_rot_step(&r, diag_buf, 64)) { }
        }
        uint16_t trig_index = (uint16_t) (samples - diag_isr_after);
        int ok = 1;
        for (unsigned k = 1; k < samples; k++) ok &= ((uint16_t) (diag_buf[k].angle - diag_buf[k - 1].angle) == cs[i].dec);
        CHECK(ok, "case %u: records are not consecutive after the rotation", i);
        // the record at the trigger index is the first one stored in or after the trigger cycle
        long first_cycle = (long) trig_cyc - (long) ((uint16_t) ((uint16_t) trig_cyc - diag_buf[0].angle));
        long trig_rec_cycle = first_cycle + (long) trig_index * cs[i].dec;
        CHECK(trig_rec_cycle >= trig_cyc && trig_rec_cycle < trig_cyc + cs[i].dec, "case %u: trigger index %u is cycle %ld, trigger was cycle %ld", i, trig_index, trig_rec_cycle, trig_cyc);
        for (unsigned k = 0; k * DIAG_LEAD_EVERY < samples; k++) {
            CHECK(diag_isr_lead[k] == (uint16_t) ((first_cycle + (long) k * 64 * cs[i].dec) / 64), "case %u: lead sample %u does not belong to record %u", i, k, k * 64u);
        }
        CHECK(DIAG_REC_DUTY(&diag_buf[samples - 1]) < 120 && DIAG_REC_HALL(&diag_buf[0]) == 5 && DIAG_REC_ENABLED(&diag_buf[0]) == 1, "case %u: record fields", i);
        (void) stored_at_trig;
        printf("ring capture, decimation %u, armed %ld cycles before the release, post %u: %u records, %u before the trigger, in order, lead samples aligned\n",
               cs[i].dec, cs[i].run_cycles, cs[i].post, samples, trig_index);
    }
    // (b) delayed start: counts cycles, hands over to plain recording; a stop during the delay re-arms
    ui8_motor_enabled = 1; motor_just_starting = false;
    diag_isr_delay_cnt = 5; diag_isr_mode = DIAG_ISR_START_DELAY; diag_isr_idx = 0; diag_isr_dec_cnt = 3;
    int n = 0;
    while (diag_isr_mode == DIAG_ISR_START_DELAY && n < 100) { diag_isr_transient(diag_isr_mode, 1, 2, 3); n++; }
    CHECK(n == 5 && diag_isr_mode == DIAG_ISR_RECORDING && diag_isr_idx == 0 && diag_isr_dec_cnt == 0, "delay of 5 cycles: %d calls, mode %u", n, diag_isr_mode);
    diag_isr_delay_cnt = 5; diag_isr_mode = DIAG_ISR_START_DELAY;
    diag_isr_transient(diag_isr_mode, 1, 2, 3);
    ui8_motor_enabled = 0;
    diag_isr_transient(diag_isr_mode, 1, 2, 3);
    CHECK(diag_isr_mode == DIAG_ISR_WAIT_START, "drive off during the delay: back to waiting for a start (mode %u)", diag_isr_mode);
    printf("delayed start: record 0 after exactly the set number of cycles; a stop during the delay goes back to waiting\n");
}

// ---- the peak-hold as it runs on the controller: ISR1's part re-typed from diag_isr.h
// (quiet test, ring store, pend), the update exception extracted verbatim from diag.c and
// run late by a random number of PWM cycles
static diag_peak_t diag_peak;
static volatile uint32_t ui32_pwm_ticks;
#include "pendsv_types_extract.inc"
static volatile diag_peak_slot_t diag_peak_ring[DIAG_PEAK_RING];
static uint32_t diag_peak_last_tick;
#include "pendsv_extract.inc"
static int pended;
static void isr1_part(uint16_t I1, uint16_t I2, uint16_t I3)
{
    ui32_pwm_ticks++;
    if (DIAG_PEAK_QUIET(&diag_peak, I1, I2, I3)) return;
    if (!diag_peak_admit(&diag_peak)) return;
    uint32_t tick = ui32_pwm_ticks;
    volatile diag_peak_slot_t *s = &diag_peak_ring[tick & (DIAG_PEAK_RING - 1u)];
    s->raw[0] = I1; s->raw[1] = I2; s->raw[2] = I3;
    s->tick = tick;
    pended = 1;
}
// the 1 ms tick's line (systick.c) and the arming in diag_task (diag.c), re-typed
static void systick_part(void) { diag_peak.budget = diag_peak.refill; }
static void arm_part(void) { diag_peak_clear(&diag_peak, 0); diag_peak.refill = DIAG_PEAK_BUDGET; }

// ---- M1c: the update's share of the CPU is bounded for any input.
// Time model, microseconds, from the log entries: one PWM cycle 52.5; ISR0 15 and ISR1 19
// (their measured maxima); one run of the update exception with one sample 23 (counted
// worst case, entry and exit included). The main loop gets what is left of each cycle;
// an exception that does not fit runs on into the next cycle (debt).
#define T_CYCLE 52.5
#define T_ISRS  34.0
#define T_UPD   23.0
#define CYCLES_PER_MS 19
// what: 0 = from reset, zero levels never set, statistics never armed (build 13's start)
//       1 = armed, every sample not quiet
//       2 = as 1, the 1 ms tick never runs (held off)
//       3 = build 13's behaviour: as 0 but with the budget refilled in every cycle
static double starve_run(int what, uint32_t *updates_out, uint32_t *max_per_ms_out)
{
    memset(&diag_peak, 0, sizeof(diag_peak));
    memset((void *) diag_peak_ring, 0, sizeof(diag_peak_ring));
    ui32_pwm_ticks = 5000; diag_peak_last_tick = ui32_pwm_ticks; pended = 0;
    ui8_motor_enabled = 1;
    if (what == 1 || what == 2) { diag_peak_set_zero(&diag_peak, 2030, 2040, 2050); arm_part(); systick_part(); }
    double main_time = 0, debt = 0;
    uint32_t in_ms = 0, max_per_ms = 0;
    const int cycles = 20000 * CYCLES_PER_MS;
    for (int n = 0; n < cycles; n++) {
        if ((n % CYCLES_PER_MS) == 0) {
            if (in_ms > max_per_ms) max_per_ms = in_ms;
            in_ms = 0;
            if (what != 2 && debt <= 0) systick_part();     // same priority as the update: it waits its turn
        }
        if (what == 3) diag_peak.budget = 255;
        // reset: all three channels near mid-scale; armed: channel 0 far above every level
        isr1_part((uint16_t) ((what == 1 || what == 2) ? 3400 : 2040 + (int) (rnd() % 9)), 2040, 2050);
        double left = T_CYCLE - T_ISRS;
        if (pended) {
            pended = 0;
            uint32_t before = diag_peak.updated;
            PendSV_Handler();
            in_ms += diag_peak.updated - before;
            debt += T_UPD * (double) (diag_peak.updated - before);
        }
        double pay = (debt < left) ? debt : left;
        debt -= pay;
        main_time += left - pay;
    }
    *updates_out = diag_peak.updated;
    *max_per_ms_out = max_per_ms;
    return main_time / ((double) cycles * T_CYCLE);
}

static void budget(void)
{
    uint32_t upd, per_ms;
    double share_idle = (T_CYCLE - T_ISRS) / T_CYCLE;

    double old = starve_run(3, &upd, &per_ms);
    CHECK(old < 0.01, "the model does not reproduce build 13: main loop share %.3f with an update in every cycle", old);
    printf("M1c, build 13 as it was (zero levels 0 from reset, an update in every cycle): main loop share %.1f %% - reproduced\n", 100.0 * old);

    double s0 = starve_run(0, &upd, &per_ms);
    CHECK(upd == 0 && diag_peak.peak[0] == 0 && diag_peak.ringed > 0, "from reset: %u updates before the zero levels are valid", (unsigned) upd);
    for (unsigned i = 0; i < DIAG_PEAK_RING; i++) CHECK(diag_peak_ring[i].tick == 0, "from reset: a sample was ringed");
    CHECK(s0 > share_idle - 1e-9, "from reset: main loop share %.3f", s0);
    printf("M1c, from reset, zero levels not valid: nothing ringed, no update, main loop share %.1f %% (all that the PWM interrupts leave)\n", 100.0 * s0);

    double s1 = starve_run(1, &upd, &per_ms);
    CHECK(per_ms <= DIAG_PEAK_BUDGET && upd <= 20000u * DIAG_PEAK_BUDGET + DIAG_PEAK_BUDGET, "armed, all samples not quiet: %u updates, %u in one ms", (unsigned) upd, (unsigned) per_ms);
    CHECK(upd >= 20000u * DIAG_PEAK_BUDGET - DIAG_PEAK_BUDGET, "armed: budget not used (%u updates)", (unsigned) upd);
    CHECK(diag_peak.ringed == 20000u * CYCLES_PER_MS, "armed: ringed %u is not every sample", (unsigned) diag_peak.ringed);
    CHECK(diag_peak.peak[0] == 3400 - 2030 && diag_peak.count[0][3] == upd && diag_peak.pair[0][3] > 0 && diag_peak.pair[0][3] < upd, "armed: counters do not follow the admitted samples");
    CHECK(s1 > share_idle - (DIAG_PEAK_BUDGET * T_UPD) / (CYCLES_PER_MS * T_CYCLE) - 1e-9 && s1 > 0.30, "armed, all samples not quiet: main loop share %.3f", s1);
    printf("M1c, armed, every sample not quiet: at most %u updates per ms, %u of %u samples in the counters (rest only in ringed), main loop share %.1f %%\n",
           (unsigned) per_ms, (unsigned) upd, (unsigned) diag_peak.ringed, 100.0 * s1);

    double s2 = starve_run(2, &upd, &per_ms);
    CHECK(upd <= DIAG_PEAK_BUDGET, "1 ms tick held off: %u updates", (unsigned) upd);
    printf("M1c, 1 ms tick never runs: %u updates in all, main loop share %.1f %%\n", (unsigned) upd, 100.0 * s2);
}

static void deferred(void)
{
    // max_late: how many cycles the exception may run late (SysTick holds it off). Up to
    // 3 nothing is lost and the result is the plain rule's; beyond, samples are lost and counted.
    for (int max_late = 0; max_late <= 6; max_late += 3) {
        long lost_runs = 0, n_total = 0;
        int exact = 1;
        for (int run = 0; run < 60; run++) {
            ref_t r;
            memset(&diag_peak, 0, sizeof(diag_peak));
            memset(&r, 0, sizeof(r));
            memset((void *) diag_peak_ring, 0, sizeof(diag_peak_ring));
            ui32_pwm_ticks = 1000u * (unsigned) run; diag_peak_last_tick = ui32_pwm_ticks; pended = 0;
            uint16_t zero[3] = { 2030, 2040, 2050 };
            diag_peak_set_zero(&diag_peak, zero[0], zero[1], zero[2]);
            ui8_motor_enabled = 1;
            int amp = 300 + (int) (rnd() % 1500), late = 0;
            for (int n = 0; n < 20000; n++, n_total++) {
                uint16_t raw[3];
                for (int c = 0; c < 3; c++) {
                    int v = zero[c] + (int) (rnd() % (2u * (unsigned) amp + 1u)) - amp;
                    if (rnd() % 300 == 0) v = (rnd() & 1) ? 3 : 4090;
                    raw[c] = (uint16_t) (v < 0 ? 0 : (v > 4095 ? 4095 : v));
                }
                if (rnd() % 700 == 0) amp = 100 + (int) (rnd() % 1900);
                ref_step(&r, raw, zero, 1);
                diag_peak.budget = 255;         // not the subject here: budget() below
                isr1_part(raw[0], raw[1], raw[2]);
                // held off for `late` cycles, then the exception runs before it can be held off again
                if (late > 0) { late--; continue; }
                if (pended) { pended = 0; PendSV_Handler(); }
                if (max_late && (rnd() % 20 == 0)) late = (int) (rnd() % (unsigned) (max_late + 1));
            }
            PendSV_Handler();
            uint32_t count[3][NK], pair[3][NK];
            totals(&diag_peak, count, pair);
            int same_all = !memcmp(diag_peak.peak, r.peak, sizeof(r.peak)) && !memcmp(count, r.count, sizeof(count)) && !memcmp(pair, r.pair, sizeof(pair));
            if (diag_peak.ringed != diag_peak.updated) lost_runs++;
            if (max_late <= 3) { exact &= same_all && diag_peak.ringed == diag_peak.updated; }
            else {
                // samples lost: nothing may be counted that the plain rule did not count
                for (int c = 0; c < 3; c++) for (int k = 0; k < NK; k++)
                    CHECK(count[c][k] <= r.count[c][k] && pair[c][k] <= r.pair[c][k] && diag_peak.peak[c] <= r.peak[c],
                          "late %d run %d: more counted than the plain rule", max_late, run);
            }
        }
        if (max_late <= 3) {
            CHECK(exact, "update up to %d cycles late: result differs from the plain rule or samples were lost", max_late);
            printf("peak-hold on the controller's path, update up to %d cycles late: %ld samples, equal to the plain rule, none lost\n", max_late, n_total);
        } else {
            CHECK(lost_runs > 0, "late %d: expected losses", max_late);
            printf("peak-hold, update up to %d cycles late: losses visible as ringed - updated in %ld of 60 runs, never more counted than the plain rule\n", max_late, lost_runs);
        }
    }
    // the same pending exception run twice must not count a sample twice
    memset(&diag_peak, 0, sizeof(diag_peak));
    diag_peak_set_zero(&diag_peak, 2030, 2040, 2050);
    diag_peak.budget = 1;
    isr1_part(2030 + 900, 2040, 2050);
    PendSV_Handler(); PendSV_Handler();
    CHECK(diag_peak.count[0][2] == 1 && diag_peak.peak[0] == 900, "a sample handled twice");
}

// ---- M12 (second independent review F4): where in the 1 ms tick the budget is refilled.
// A saturated stretch (every sample not quiet). The tick takes `len` PWM cycles; ISR1 runs in
// each of them, the update exception (the tick's priority) only after the tick. refill_last:
// 0 = the budget refilled at the start of the tick (builds up to 66), 1 = at its end (systick.c now).
// Returns the samples that were admitted but never reached the counters.
static long tick_run(int len, int refill_last, long *admitted_out)
{
    memset(&diag_peak, 0, sizeof(diag_peak));
    memset((void *) diag_peak_ring, 0, sizeof(diag_peak_ring));
    ui32_pwm_ticks = 9000; diag_peak_last_tick = ui32_pwm_ticks; pended = 0;
    ui8_motor_enabled = 1;
    diag_peak_set_zero(&diag_peak, 2030, 2040, 2050);
    arm_part();
    long admitted = 0;
    for (int ms = 0; ms < 2000; ms++) {
        for (int c = 0; c < CYCLES_PER_MS; c++) {
            if ((c == 0) && !refill_last) systick_part();
            uint8_t before = diag_peak.budget;
            isr1_part(3400, 2040, 2050);
            admitted += before - diag_peak.budget;
            if (c < len - 1) continue;                      // still inside the tick: the update waits
            if ((c == len - 1) && refill_last) systick_part();      // the tick's last statement
            if (pended) { pended = 0; PendSV_Handler(); }
        }
    }
    *admitted_out = admitted;
    return admitted - (long) diag_peak.updated;
}

static void tick_order(void)
{
    long adm, lost_first_max = 0;
    int first_loss_len = 0;
    // up to a tick that leaves 2 cycles of the millisecond free: the budget's two samples need them
    // (a tick that fills the whole millisecond starves the update whatever the order)
    const int len_max = CYCLES_PER_MS - (int) DIAG_PEAK_BUDGET;
    for (int len = 1; len <= len_max; len++) {
        long lost_first = tick_run(len, 0, &adm);
        if (lost_first && !first_loss_len) first_loss_len = len;
        if (lost_first > lost_first_max) lost_first_max = lost_first;
        long lost_last = tick_run(len, 1, &adm);
        CHECK(lost_last == 0 && adm >= 2000L * DIAG_PEAK_BUDGET - DIAG_PEAK_BUDGET && diag_peak.pair[0][3] > 0,
              "budget refilled at the end of a tick of %d cycles: %ld of %ld admitted samples lost", len, lost_last, adm);
    }
    // the fault the review found must show in the model, or the model proves nothing
    CHECK(first_loss_len > 0 && first_loss_len <= (int) DIAG_PEAK_RING + 2 && lost_first_max >= 2000, "refill at the start: first loss at a tick of %d cycles, %ld lost at most",
          first_loss_len, lost_first_max);
    printf("M12, place of the budget refill in the 1 ms tick, every sample not quiet, ticks of 1-%d PWM cycles: refilled at the\n"
           "  START (builds up to 66) admitted samples are lost from a tick of %d cycles (%.0f us) on - up to all of them; refilled\n"
           "  at the END (now) none is lost up to a tick of %d cycles (%.0f us) and two-in-a-row pairs are still counted\n",
           len_max, first_loss_len, first_loss_len * T_CYCLE, len_max, len_max * T_CYCLE);
}

int main(void)
{
    printf("peak / trigger host test - firmware files diag_peak.h, diag_peak.c, diag_trig.h, diag_analysis.c (-DDIAG_HOST)\n");
    peak_directed();
    peak_random();
    release();
    rotation();
    transient();
    deferred();
    budget();
    tick_order();
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
