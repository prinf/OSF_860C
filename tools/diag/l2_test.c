// SPDX-License-Identifier: GPL-3.0-only
// l2_test - M42 (L2, the recording image), parts R and A on the host: foc_l2.h COMPILED AS THE IMAGE COMPILES IT, driven
// cycle by cycle (ISR0's record after its compare writes, ISR1's latch, the 5 ms pass every 95 / 96 cycles) with synthetic samples whose
// currents and angle carry the cycle number, so that every frozen record can be traced to the cycle that wrote it.
// Checks: the ring and the freeze (194 records before the trigger pass, 190 after, chronological from frz_idx, the
// pairing of currents and angle within a record), the trigger's every condition and the floor, the duty clause and
// the two counts, best / pending / re-arm / a Save's capture phase, the histogram's bands and bins, the packing
// against the capture decoder's macros (diag_analysis.h), the NOLOAD marker at a power-on and a watchdog reset
// (including one inside the flip), an index corrupted out of range.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include "foc_l2.h"
#include "diag_analysis.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("  FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// the struct between two canaries: an out-of-range store would hit one
static struct { uint32_t pre[64]; l2_t L; uint32_t post[64]; } g_mem;
#define L (&g_mem.L)

static uint32_t g_c;            // the cycle number
static uint32_t g_ms;           // the ms counter
static unsigned g_sub;          // cycles since the last pass
static l2_in_t g_in;            // the pass's inputs (the test sets them)

static uint16_t cur1(uint32_t c) { return (uint16_t) (c & 0x0FFFu); }
static uint16_t cur2(uint32_t c) { return (uint16_t) ((c >> 12) & 0x0FFFu); }
static uint16_t cur3(uint32_t c) { return (uint16_t) ((c * 7u + 3u) & 0x0FFFu); }
static uint16_t ang(uint32_t c)  { return (uint16_t) (c * 2654435761u >> 16); }
// what ISR0 of cycle c leaves beside the angle (written before ISR1 of cycle c reads): every bit varies between cycles
static uint8_t hall_of(uint32_t c) { return (uint8_t) (1u + (c * 5u) % 7u); }     // 1 ... 7 (bit 2 and bit 0 vary)
static uint8_t en_of(uint32_t c)   { return (uint8_t) ((c >> 1) & 1u); }
static uint8_t duty_of(uint32_t c) { return (uint8_t) (c * 157u + 11u); }

static uint32_t g_trig_cycle;   // the last cycle whose record was written before the pass that set a freeze
static unsigned g_freezes;

// one PWM cycle c: ISR0 (after its compare writes) records cycle c - 1 - ISR1's latch of c - 1 with what ISR0 of c - 1
// left - and leaves cycle c's angle, duty, hall, enable; ISR1 of cycle c latches its currents. So the record of cycle c
// is written by ISR0 of cycle c + 1, as before the split (then from ISR0's start)
static void cycle(void)
{
    l2_isr0_record(L, ang(g_c), duty_of(g_c), hall_of(g_c), en_of(g_c));
    l2_isr1_latch(L, cur1(g_c), cur2(g_c), cur3(g_c));
    g_c++;
    if (++g_sub >= ((g_c / 95u) & 1u ? 96u : 95u)) {    // 5 ms = 95.24 cycles
        g_sub = 0;
        g_ms += 5;
        g_in.ms = g_ms;
        if (l2_pass(L, &g_in)) { g_trig_cycle = g_c - 2u; g_freezes++; }     // the last record written: cycle g_c - 2
    }
}
static void run_passes(unsigned n) { unsigned p = L->pass + n; while (L->pass < p) cycle(); }

static void fresh_start(void)
{
    memset(&g_mem, 0, sizeof g_mem);
    for (int i = 0; i < 64; i++) g_mem.pre[i] = g_mem.post[i] = 0xC0FFEE00u + (uint32_t) i;
    uint8_t cl; l2_boot(L, &cl);
    g_c = 1000; g_ms = 0; g_sub = 0; g_freezes = 0;
    memset(&g_in, 0, sizeof g_in);
    g_in.iq = 800; g_in.id = -40; g_in.fresh = 1; g_in.erps = 120; g_in.enabled = 1; g_in.brake = 0; g_in.target = 20;
    g_in.duty = 100; g_in.level = 900;
}
static void canaries(const char *where)
{
    for (int i = 0; i < 64; i++)
        CHECK(g_mem.pre[i] == 0xC0FFEE00u + (uint32_t) i && g_mem.post[i] == 0xC0FFEE00u + (uint32_t) i, "%s: a canary was hit", where);
}

// the frozen ring in time order; checks that it is 384 consecutive cycles ending 190 after the trigger cycle
static void check_frozen(const char *what, uint32_t trig)
{
    CHECK(L->best <= 1u, "%s: no best ring", what);
    if (L->best > 1u) return;
    const l2_evt_t *e = &L->evt[L->best];
    CHECK(e->frz_idx < L2_RING_N, "%s: frz_idx %u", what, e->frz_idx);
    uint32_t first = trig - 193u;                   // the spec: 194 records up to the trigger pass, 190 after (literals)
    unsigned bad = 0;
    for (uint32_t k = 0; k < L2_RING_N; k++) {
        const l2_rec_t *r = &L->ring[L->best][(e->frz_idx + k) % L2_RING_N];
        uint32_t c = first + k;
        diag_rec_t d; memcpy(&d, r, sizeof d);
        if ((DIAG_RAW(d.i1_hall) != cur1(c)) || (DIAG_RAW(d.i2_en) != cur2(c)) || (DIAG_RAW(d.i3) != cur3(c)) || (d.angle != ang(c))
            || (DIAG_REC_HALL(&d) != hall_of(c)) || (DIAG_REC_ENABLED(&d) != en_of(c)) || (DIAG_REC_DUTY(&d) != duty_of(c))) {
            if (!bad) printf("    %s: record %u holds cycle %u's? I1 %03x (want %03x) angle %04x (want %04x) duty %02x hall %u en %u\n",
                             what, k, c, DIAG_RAW(d.i1_hall), cur1(c), d.angle, ang(c), DIAG_REC_DUTY(&d), DIAG_REC_HALL(&d),
                             DIAG_REC_ENABLED(&d));
            bad++;
        }
    }
    CHECK(bad == 0, "%s: %u of 384 records are not the 384 cycles around the trigger (194 before, 190 after)", what, bad);
}

// a qualifying ride: drive on, then n passes steady
static void ride_steady(unsigned n) { run_passes(n); }

int main(void)
{
    printf("l2_test: foc_l2.h (R and A) against synthetic cycles\n");
    CHECK(sizeof(l2_rec_t) == sizeof(diag_rec_t) && sizeof(l2_rec_t) == 8, "the record is 8 bytes");
    CHECK(sizeof(l2_evt_t) == 32, "the event header is %zu bytes", sizeof(l2_evt_t));
    CHECK(sizeof(l2_slot_tail_t) == 54, "the slot tail is %zu bytes (header bytes 200 ... 253)", sizeof(l2_slot_tail_t));
    CHECK(offsetof(l2_t, hist_pad) == offsetof(l2_t, hist) + 384, "the histogram's pad follows it");
    printf("  sizeof(l2_t) = %zu bytes\n", sizeof(l2_t));

    // ---- 1. one event: the ring around it ----
    fresh_start();
    ride_steady(150);                                   // 0.75 s: past the 0.5 s
    CHECK(g_freezes == 0 && L->best == 0xFFu, "1: a steady ride froze something");
    g_in.iq = 800 + 8 * 200;                            // +200 counts
    run_passes(1);
    uint32_t trig = g_trig_cycle;
    CHECK(g_freezes == 1 && L->pending, "1: the step did not set a freeze (freezes %u)", g_freezes);
    CHECK(L->best == 0xFFu, "1: the best moved before the freeze was done");
    g_in.iq = 800 + 8 * 200;
    run_passes(3);                                      // 190 records = 2 passes; the pass after the freeze takes it
    CHECK(!L->pending && L->best <= 1u, "1: the freeze was not taken (pending %u best %u)", L->pending, L->best);
    check_frozen("1", trig);
    const l2_evt_t *e = &L->evt[L->best];
    CHECK(e->score == 200 && L->best_score == 200, "1: score %d / best %d", e->score, L->best_score);
    CHECK(e->iq_mean == 800 + 1600 && e->iq_prev == 800 && e->id_mean == -40 && e->erps == 120 && e->duty == 100 &&
          e->target == 20 && e->level == 900 && e->floor_lo == 150 && e->ring == L->best && e->over_floor == 1,
          "1: the event header");
    CHECK(L->r_run != L->best, "1: running on the best ring");
    run_passes(400);                                    // 2 s more: the frozen ring must not change
    check_frozen("1 after 2 s", trig);
    canaries("1");

    // ---- 2. each condition stops the trigger ----
    static const char *conds[] = { "brake", "no assist", "erps 59", "erps 220", "drive off", "mean not fresh",
                                   "score 149", "duty +2" };
    for (unsigned i = 0; i < sizeof conds / sizeof conds[0]; i++) {
        fresh_start();
        ride_steady(150);
        g_in.iq = 800 + 8 * 200;
        switch (i) {
        case 0: g_in.brake = 1; break;
        case 1: g_in.target = 0; break;
        case 2: g_in.erps = 59; break;
        case 3: g_in.erps = 220; break;
        case 4: g_in.enabled = 0; break;
        case 5: g_in.fresh = 0; break;
        case 6: g_in.iq = 800 + 8 * 149; break;
        case 7: g_in.duty = 102; break;
        }
        run_passes(1);
        CHECK(g_freezes == 0, "2: %s: the trigger fired", conds[i]);
        if (i == 7) CHECK(L->cnt_duty == 1, "2: duty +2 not counted (%u)", L->cnt_duty);
    }
    // the boundaries that must still fire
    fresh_start(); ride_steady(150); g_in.erps = 60; g_in.iq = 800 + 8 * 150; run_passes(1);
    CHECK(g_freezes == 1, "2: erps 60 with a score of exactly 150 did not fire");
    fresh_start(); ride_steady(150); g_in.erps = 219; g_in.duty = 101; g_in.iq = 800 + 8 * 200; run_passes(1);
    CHECK(g_freezes == 1, "2: erps 219 with the duty +1 did not fire");
    fresh_start(); ride_steady(150); g_in.duty = 101; run_passes(1); g_in.duty = 102; g_in.iq = 800 + 8 * 200; run_passes(1);
    CHECK(g_freezes == 0 && L->cnt_duty == 1, "2: +1 then +1 (2 over two passes) fired or was not counted");
    // a pass without a fresh mean in between: the next pass has no previous pass to compare with
    fresh_start(); ride_steady(150); g_in.fresh = 0; g_in.iq = 800 - 8 * 100; run_passes(1); g_in.fresh = 1;
    g_in.iq = 800 + 8 * 200; run_passes(1);
    CHECK(g_freezes == 0, "2: compared with a pass that had no fresh mean");
    // the 0.5 s: 100 passes with the drive on are not enough, 101 are
    fresh_start(); g_in.enabled = 0; run_passes(5); g_in.enabled = 1; run_passes(99); g_in.iq = 800 + 8 * 200; run_passes(1);
    CHECK(g_freezes == 0, "2: fired at the 100th pass after the start");
    fresh_start(); g_in.enabled = 0; run_passes(5); g_in.enabled = 1; run_passes(100); g_in.iq = 800 + 8 * 200; run_passes(1);
    CHECK(g_freezes == 1, "2: did not fire at the 101st pass after the start");
    // the target rose (the old clause): counted and still a candidate
    fresh_start(); ride_steady(150); g_in.target = 21; g_in.iq = 800 + 8 * 200; run_passes(1);
    CHECK(g_freezes == 1 && L->cnt_target == 1, "2: a rising target stopped the trigger or was not counted");
    // the floor over the link: 5 x 4 = 20 counts
    fresh_start(); L->floor = 20; ride_steady(150); g_in.iq = 800 + 8 * 20; run_passes(1);
    CHECK(g_freezes == 1, "2: the floor of 20 did not fire at 20");
    fresh_start(); L->floor = 20; ride_steady(150); g_in.iq = 800 + 8 * 19; run_passes(1);
    CHECK(g_freezes == 0, "2: the floor of 20 fired at 19");
    // a fall is not an event
    fresh_start(); ride_steady(150); g_in.iq = 800 - 8 * 300; run_passes(1);
    CHECK(g_freezes == 0, "2: a fall of 300 fired");

    // ---- 3. best, pending, the re-arm, a Save ----
    fresh_start(); ride_steady(150);
    g_in.iq = 800 + 8 * 200; run_passes(1); trig = g_trig_cycle; run_passes(4);
    uint8_t b1 = L->best;
    g_in.iq = 800; run_passes(10);
    g_in.iq = 800 + 8 * 180; run_passes(1);            // lower: no new freeze, counted over the floor
    CHECK(g_freezes == 1 && L->best == b1 && L->over_floor == 2, "3: a lower score froze or was not counted");
    g_in.iq = 800; run_passes(10);
    g_in.iq = 800 + 8 * 300; run_passes(1);            // higher: a new freeze into the other ring
    uint32_t trig2 = g_trig_cycle;
    CHECK(g_freezes == 2 && L->best == b1 && L->pending, "3: the higher score: freezes %u, best moved early", g_freezes);
    check_frozen("3 (old best while the new freeze runs)", trig);
    run_passes(4);
    CHECK(L->best == (b1 ^ 1u) && L->best_score == 300, "3: the new best (ring %u score %d)", L->best, L->best_score);
    check_frozen("3 (the new best)", trig2);
    // a higher score while a freeze is still pending: missed, the pending one kept
    g_in.iq = 800; run_passes(10); uint32_t mp = L->missed;
    g_in.iq = 800 + 8 * 350; run_passes(1); uint32_t f3 = g_freezes;
    g_in.iq = 800 + 8 * 350 + 8 * 360; run_passes(1);
    CHECK(f3 == 3 && g_freezes == 3 && L->missed == mp + 1, "3: a higher score during a pending freeze (freezes %u, missed %u)",
          g_freezes, L->missed);
    run_passes(4);
    CHECK(L->best_score == 350, "3: the pending freeze's score was not kept (%d)", L->best_score);
    g_freezes = 2;                                      // (the counts below are relative to the two freezes above)
    // within 25 ms of the freeze: missed
    g_in.iq = 800; run_passes(1); g_in.iq = 800 + 8 * 400; uint32_t m0 = L->missed;
    // the last freeze was taken 2-3 passes ago at most: force the window
    L->last_freeze_ms = g_ms;
    run_passes(1);
    CHECK(g_freezes == 2 && L->missed == m0 + 1, "3: a trigger inside 25 ms of a freeze (missed %u)", L->missed);
    // a Save's capture phase: missed
    g_in.iq = 800; run_passes(10); L->save_busy = 1; g_in.iq = 800 + 8 * 500; run_passes(1);
    CHECK(g_freezes == 2 && L->missed == m0 + 2, "3: a trigger during a Save");
    L->save_busy = 0; g_in.iq = 800; run_passes(1); g_in.iq = 800 + 8 * 500; run_passes(1);
    CHECK(g_freezes == 3, "3: no trigger after the Save");
    canaries("3");

    // ---- 4. the histogram ----
    fresh_start(); ride_steady(150);
    static const struct { uint16_t erps; int16_t iq0, d; uint32_t sb, cb, bin; } hs[] = {
        { 60, 8 * 100, 0, 0, 0, 0 }, { 99, 8 * 100, 3, 0, 0, 0 }, { 100, 8 * 100, 4, 1, 0, 1 }, { 139, 8 * 199, -7, 1, 0, 1 },
        { 140, 8 * 200, 8, 2, 1, 2 }, { 179, 8 * 499, -64, 2, 1, 8 }, { 180, 8 * 500, 511, 3, 2, 13 }, { 219, 8 * 600, -512, 3, 2, 14 }, { 190, 8 * 600, 767, 3, 2, 14 }, { 191, 8 * 600, 768, 3, 2, 15 },
        { 200, 8 * 600, 2000, 3, 2, 15 }, { 120, 8 * 203, -4, 1, 0, 1 }, { 120, 8 * 196, 4, 1, 1, 1 },
    };
    for (unsigned i = 0; i < sizeof hs / sizeof hs[0]; i++) {
        memset(L->hist, 0, sizeof L->hist);
        g_in.erps = hs[i].erps; g_in.iq = hs[i].iq0; run_passes(1);
        memset(L->hist, 0, sizeof L->hist);
        g_in.iq = (int16_t) (hs[i].iq0 + 8 * hs[i].d); run_passes(1);
        unsigned tot = 0; for (unsigned a = 0; a < 4; a++) for (unsigned b = 0; b < 3; b++) for (unsigned c = 0; c < 16; c++) tot += L->hist[a][b][c];
        // the current band is the NEW pass's mean
        int32_t m = g_in.iq / 8; uint32_t cb = (m < 200) ? 0u : ((m < 500) ? 1u : 2u);
        CHECK(tot == 1 && L->hist[hs[i].sb][cb][hs[i].bin] == 1, "4: erps %u d %d: not in band %u / %u bin %u",
              hs[i].erps, hs[i].d, hs[i].sb, cb, hs[i].bin);
        g_in.iq = hs[i].iq0; run_passes(1);
    }
    for (uint32_t d = 0; d < 2000; d++) {               // the bin edges
        uint32_t b = l2_bin(d), want = 15;
        for (uint32_t k = 0; k < 15; k++) if (d < l2_bin_lo[k + 1]) { want = k; break; }
        if (d < 4) want = 0;
        if (b != want) { CHECK(0, "4: l2_bin(%u) = %u, want %u", d, b, want); break; }
    }
    L->hist[0][0][0] = 0xFFFFu; g_in.erps = 70; g_in.iq = 800; run_passes(2);
    CHECK(L->hist[0][0][0] == 0xFFFFu, "4: the histogram's count does not saturate");

    // ---- 5. the marker: a power-on clears, a watchdog reset keeps ----
    fresh_start(); ride_steady(150); g_in.iq = 800 + 8 * 200; run_passes(1); trig = g_trig_cycle; run_passes(4);
    uint8_t cl;
    l2_t keep; memcpy(&keep, L, sizeof keep);
    l2_boot(L, &cl);                                    // a watchdog reset
    CHECK(!cl && L->best == keep.best && !memcmp(L->ring, keep.ring, sizeof keep.ring) && !memcmp(L->evt, keep.evt, sizeof keep.evt)
          && L->poweron == keep.poweron + 1 && L->best_score == 200, "5: a watchdog reset lost the best");
    check_frozen("5 after a watchdog reset", trig);
    L->marker = 0x12345678u; l2_boot(L, &cl);           // a power-on: whatever RAM held
    CHECK(cl && L->best == 0xFFu && L->evt[0].score == 0 && L->ring[1][100].angle == 0 && L->marker == L2_MARKER,
          "5: a power-on did not clear");
    // a reset inside the flip: r_run already flipped onto the best, frz_done not yet set
    fresh_start(); ride_steady(150); g_in.iq = 800 + 8 * 200; run_passes(1); run_passes(4);
    uint8_t best = L->best; g_in.iq = 800; run_passes(10);
    g_in.iq = 800 + 8 * 300; run_passes(1);            // a second, higher event is being frozen
    L->r_run = best;                                   // as if ISR0 had flipped and the reset came before frz_done
    l2_boot(L, &cl);
    CHECK(L->best == best && L->r_run == (best ^ 1u) && !L->pending && L->r_post == 0, "5: a reset inside the flip: "
          "best %u run %u", L->best, L->r_run);
    // a corrupted index: the store goes to 0
    fresh_start(); cycle(); L->r_idx = 5000; cycle();      // (one cycle first: the record carries the previous ISR0's angle)
    CHECK(L->r_idx == 1 && L->ring[L->r_run][0].angle == ang(g_c - 2), "5: an index out of range was not reset first");
    L->r_idx = 383; cycle();
    CHECK(L->r_idx == 0, "5: the index does not wrap at 384");
    canaries("5");

    // ---- 6. the Save's choice of slot (l2_save_pick / l2_save_done) and the histogram during a Save ----
    fresh_start();
    CHECK(l2_save_pick(L) == 0u, "6: a slot picked with no event");
    ride_steady(150); g_in.iq = 800 + 8 * 200; run_passes(1); run_passes(4);
    CHECK(l2_save_pick(L) == 1u, "6: the unsaved best does not go to slot 0 (%u)", l2_save_pick(L));
    L->cap_slot = 0; l2_save_done(L);
    CHECK(l2_save_pick(L) == 2u, "6: slot 1 empty: the saved best does not go to slot 1 next (%u)", l2_save_pick(L));
    L->cap_slot = 1; l2_save_done(L);
    CHECK(l2_save_pick(L) == 0u && L->slot1_ok && L->slot1_score == 200, "6: after both slots, a third write");
    g_in.iq = 800; run_passes(10); g_in.iq = 800 + 8 * 250; run_passes(1); run_passes(4);      // a higher best
    CHECK(l2_save_pick(L) == 1u, "6: a new best does not go to slot 0");
    L->cap_slot = 0; l2_save_done(L);
    CHECK(l2_save_pick(L) == 2u, "6: a new best over slot 1's score does not go to slot 1");
    L->slot1_score = 250;
    CHECK(l2_save_pick(L) == 0u, "6: a best equal to slot 1's score goes to slot 1");
    L->slot1_score = 300;
    CHECK(l2_save_pick(L) == 0u, "6: a best under slot 1's score goes to slot 1");
    L->slot1_ok = 0;                                    // slot 1 invalid (a write cut short): its old score does not count
    CHECK(l2_save_pick(L) == 2u, "6: an invalid slot 1 kept its old score");
    L->slot1_ok = 1;
    // no histogram count while a Save's capture phase runs
    memset(L->hist, 0, sizeof L->hist); L->save_busy = 1;
    g_in.iq = 800; run_passes(1); g_in.iq = 800 + 8 * 30; run_passes(1);
    unsigned tot6 = 0; for (unsigned a = 0; a < 4; a++) for (unsigned b = 0; b < 3; b++) for (unsigned c = 0; c < 16; c++) tot6 += L->hist[a][b][c];
    CHECK(tot6 == 0, "6: the histogram counted during a Save (%u)", tot6);
    L->save_busy = 0; run_passes(1);
    tot6 = 0; for (unsigned a = 0; a < 4; a++) for (unsigned b = 0; b < 3; b++) for (unsigned c = 0; c < 16; c++) tot6 += L->hist[a][b][c];
    CHECK(tot6 == 1, "6: the histogram does not count after the Save (%u)", tot6);
    canaries("6");

    printf("%s: %d of %d checks failed\n", g_fail ? "FAIL" : "PASS", g_fail, g_checks);
    return g_fail ? 1 : 0;
}
