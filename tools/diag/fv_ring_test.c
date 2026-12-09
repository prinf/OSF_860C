// SPDX-License-Identifier: GPL-3.0-only
// fv_ring_test - M46: the kept L2 record fuzzed on the ring AS 457 USES IT. 457 keeps 441's ring (foc_l2.h, ISR0's
// record and freeze) but not its 5 ms pass while the test runs (l2_pass idle); instead the sequencer's adapter reads
// and writes the record: the hall scan over the ring (fva_hall_poll), a freeze of its own (fva_freeze: r_post only
// while 0), its end (fva_frozen: frz_done taken, the ring r_run ^ 1 masked), the copies (fva_copy). That adapter is
// EXTRACTED VERBATIM from foc_fv.c (fv_ring_adapter.inc, by the Makefile) and run on the record at the END of its
// mapped memory (l2_test.c's part-7 block: any access past the record faults; guard bytes before it).
// 1. random kept records with the marker intact (all 0, all 0xFF, random, random with small selectors), each booted
//    (l2_boot) and then run: ISR0 / ISR1 every cycle, the adapter every 5 ms (scan, freeze, end, copy with the
//    sequencer's arguments AND with any arguments), the kept selectors also corrupted AFTER boot (r_run, r_idx,
//    frz_idx, r_post, frz_done): no access outside the record, no write before it, every result in range;
// 2. the function on a clean record: a freeze of 457's (320 after) gives the 384 cycles in order from frz_idx; a copy
//    finds the first record with the duty asked and holds the 32 records from there, as ISR0 wrote them; a copy across
//    a flip is refused; the scan sees every hall transition in the ring, its direction, and every 0 / 7 counted.
#define main l2_test_main
#include "l2_test.c"
#undef main
#include "foc_fv.h"

fv_t fv;
static volatile uint8_t ui8_curr_hall_pattern = 1u;
static uint8_t hall_reference_angle = 60u;              // set from DEFAULT_HALL_REFERENCE_ANGLE (extracted) in part 3
// (the firmware's tables - expected_pattern_table, hall_to_sector, ui16_base_sector_q8_8 - come in the extract)
#define l2_ram (*F)
#include "fv_ring_adapter.inc"
#undef l2_ram

static unsigned g_hall_fwd, g_hall_back, g_hall_odd, g_hall_baddir;
static void fv_on_hall(int8_t dir)
{
    if (dir == 1) g_hall_fwd++; else if (dir == -1) g_hall_back++; else if (dir == 0) g_hall_odd++; else g_hall_baddir++;
}

static fv_rec_t g_dst[3][FV_COPY_N + 1];                // + 1: a canary record after each copy
static int dst_canary_ok(void)
{
    for (int k = 0; k < 3; k++) for (int w = 0; w < 4; w++) if (g_dst[k][FV_COPY_N].w[w] != 0xBEEFu) return 0;
    return 1;
}
static void dst_canary_set(void) { for (int k = 0; k < 3; k++) for (int w = 0; w < 4; w++) g_dst[k][FV_COPY_N].w[w] = 0xBEEFu; }

// a copy's result: 0xFFFF, or the index of a record carrying `duty` with the 32 records from there in dst
static int copy_ok(uint16_t first, const fv_rec_t *dst, uint8_t run, uint8_t duty)
{
    if (first == 0xFFFFu) return 1;
    if (first >= L2_RING_N) return 0;
    const l2_rec_t *ring = (const l2_rec_t *) (const void *) F->ring[run & 1u];
    if (fva_rec_duty(&ring[first]) != duty) return 0;
    for (uint32_t n = 0; n < FV_COPY_N; n++) {
        const l2_rec_t *r = &ring[(first + n) % L2_RING_N];
        if (dst[n].w[0] != r->i1_hall || dst[n].w[1] != r->i2_en || dst[n].w[2] != r->i3 || dst[n].w[3] != r->angle) return 0;
    }
    return 1;
}

// one run of a kept record as 457 runs it; `post`: a selector corrupted after boot (0 none)
enum { Q_NONE, Q_RUN, Q_IDX, Q_FRZIDX, Q_POST, Q_DONE, Q_ALL };
static unsigned g_bad_range, g_bad_copy, g_frozen, g_copies;
static void exercise(int q, uint32_t v)
{
    uint8_t cl;
    l2_boot(F, &cl);
    memset(&fva_scan, 0, sizeof fva_scan);
    fva_bad = 0;
    memset(&fv, 0, sizeof fv);
    dst_canary_set();
    uint32_t c = 0, sub = 0, passes = 0;
    while (passes < 40u) {
        if (q == Q_ALL && (f7_rand() % 97u) == 0u) {         // noise on the kept selectors at any time
            switch (f7_rand() % 5u) {
            case 0: F->r_run = (uint8_t) f7_rand(); break;
            case 1: F->r_idx = (uint16_t) f7_rand(); break;
            case 2: F->frz_idx = (uint16_t) f7_rand(); break;
            case 3: F->r_post = (uint16_t) f7_rand(); break;
            default: F->frz_done = (uint8_t) f7_rand(); break;
            }
        }
        ui8_curr_hall_pattern = (uint8_t) (f7_rand() & 7u);
        l2_isr0_record(F, c & 0xFFFFu, f7_rand() & 0xFFu, ui8_curr_hall_pattern, 1u);
        l2_isr1_latch(F, (uint16_t) c, (uint16_t) (c >> 3), (uint16_t) (c >> 5));
        c++;
        if (++sub < 95u) continue;
        sub = 0; passes++;
        if (q == Q_RUN) F->r_run = (uint8_t) v;
        if (q == Q_IDX) F->r_idx = (uint16_t) v;
        if (q == Q_FRZIDX) F->frz_idx = (uint16_t) v;
        if (q == Q_POST) F->r_post = (uint16_t) v;
        if (q == Q_DONE) F->frz_done = (uint8_t) v;
        fva_hall_poll();
        if (fv.hall_pat > 7u || fva_scan.run > 1u || fva_scan.idx >= L2_RING_N) g_bad_range++;
        (void) fva_freeze((passes & 1u) ? FV_FRZ_POST : (uint16_t) f7_rand());
        uint16_t idx; uint8_t ring;
        if (fva_frozen(&idx, &ring)) { g_frozen++; if (ring > 1u) g_bad_range++; }
        uint8_t run;
        uint16_t from = fva_ring_now(&run);
        if (run > 1u) g_bad_range++;
        for (int k = 0; k < 3; k++) {
            uint8_t duty = (uint8_t) f7_rand();
            uint8_t r2 = (k == 0) ? run : (uint8_t) f7_rand();
            uint16_t f2 = (k == 0) ? from : (uint16_t) ((k == 1) ? f7_rand() % 400u : f7_rand());
            uint16_t first = fva_copy(g_dst[k], f2, r2, duty);
            g_copies++;
            if (!copy_ok(first, g_dst[k], r2, duty)) g_bad_copy++;
        }
    }
}

// ---- 2. the function on a clean record ----
static void clean_record(void)
{
    f7_guard_set(); memset(F, 0, sizeof *F); F->marker = 0u;
    uint8_t cl; l2_boot(F, &cl);
    memset(&fva_scan, 0, sizeof fva_scan); fva_bad = 0; memset(&fv, 0, sizeof fv);
}
static uint32_t g_cc;                                   // the cycle number, carried in the angle and the currents
static uint8_t dut(uint32_t c) { return (uint8_t) (c * 37u + 5u); }
static void cyc(uint8_t hall)
{
    l2_isr0_record(F, g_cc & 0xFFFFu, dut(g_cc), hall, 1u);
    l2_isr1_latch(F, (uint16_t) (g_cc & 0xFFFu), (uint16_t) ((g_cc >> 12) & 0xFFFu), 0);
    g_cc++;
}
static void part2(void)
{
    // (a) a freeze of 457's: 320 records after the call, 64 before; the ring in time order from frz_idx
    clean_record(); g_cc = 5000;
    for (int i = 0; i < 1000; i++) cyc(1);
    CHECK(fva_freeze(FV_FRZ_POST) == 1u, "2a: the freeze not taken on a quiet record");
    CHECK(fva_freeze(FV_FRZ_POST) == 0u, "2a: a second freeze taken while one runs");
    uint32_t c_call = g_cc;                             // ISR0 of g_cc writes the record of cycle g_cc - 1
    uint16_t idx = 0; uint8_t ring = 9;
    for (int i = 0; i < 319; i++) cyc(1);
    CHECK(fva_frozen(&idx, &ring) == 0u, "2a: frozen before the 320th record");
    cyc(1);
    CHECK(fva_frozen(&idx, &ring) == 1u && ring <= 1u, "2a: not frozen after 320 records");
    CHECK(fva_frozen(&idx, &ring) == 0u, "2a: the end taken twice");
    unsigned bad = 0;
    for (uint32_t k = 0; k < L2_RING_N; k++) {
        const l2_rec_t *r = &F->ring[ring][(idx + k) % L2_RING_N];
        uint32_t c = c_call - 1u - 64u + k;             // the oldest: 64 records before the call's cycle
        if (r->angle != (uint16_t) (c & 0xFFFFu) || fva_rec_duty(r) != dut(c) || (r->i1_hall & 0xFFFu) != (c & 0xFFFu)) bad++;
    }
    CHECK(bad == 0, "2a: %u of 384 frozen records not the cycles %u ... (64 before the freeze, 320 after)", bad, c_call - 65u);
    // (b) a copy: the first record with the duty asked, then 32 in order, as ISR0 wrote them
    clean_record(); g_cc = 7000;
    for (int i = 0; i < 500; i++) cyc(1);
    uint8_t run; uint16_t from = fva_ring_now(&run);
    uint32_t c0 = g_cc - 1u;                            // the next record written is cycle g_cc - 1's
    for (int i = 0; i < 60; i++) cyc(1);
    uint8_t want = dut(c0 + 9u);
    uint32_t hit = c0;
    while (dut(hit) != want) hit++;
    dst_canary_set();
    uint16_t first = fva_copy(g_dst[0], from, run, want);
    CHECK(first != 0xFFFFu && copy_ok(first, g_dst[0], run, want) && g_dst[0][0].w[3] == (uint16_t) hit
          && g_dst[0][FV_COPY_N - 1].w[3] == (uint16_t) (hit + FV_COPY_N - 1u) && dst_canary_ok(),
          "2b: the copy (first %u, its cycle %u, want %u)", first, g_dst[0][0].w[3], hit);
    CHECK(fva_copy(g_dst[1], from, run, (uint8_t) 0xFFu) == 0xFFFFu || copy_ok(fva_copy(g_dst[1], from, run, 0xFFu), g_dst[1], run, 0xFFu),
          "2b: a duty not in the next 40 records");
    CHECK(fva_copy(g_dst[1], L2_RING_N, run, want) == 0xFFFFu && fva_copy(g_dst[1], 0xFFFFu, run, want) == 0xFFFFu,
          "2b: a start index out of range not refused");
    // (c) a copy across a flip is refused (the ring it was asked for is no longer the running one)
    F->r_post = 1u; cyc(1);
    CHECK(fva_copy(g_dst[2], from, run, want) == 0xFFFFu, "2c: a copy from the ring that flipped");
    // (d) the scan: forward, backward, an odd jump, 0 / 7 counted
    clean_record(); g_cc = 0; g_hall_fwd = g_hall_back = g_hall_odd = g_hall_baddir = 0;
    ui8_curr_hall_pattern = 1u;
    cyc(1); fva_hall_poll();                            // the first pass: starts here
    const uint8_t seq[] = { 1, 3, 2, 6, 4, 5, 1, 5, 4, 7, 4, 0, 4, 1, 3 };  // fwd x6, back x2, 7, 0, odd 4->1, fwd 1->3
    for (unsigned i = 0; i < sizeof seq; i++) for (int k = 0; k < 5; k++) cyc(seq[i]);
    cyc(3);                                             // the last pattern's record is written by the next ISR0
    fva_hall_poll();
    // transitions: 1>3>2>6>4>5>1 forward 6; 1>5 back, 5>4 back; 4 (7) 4 (0) 4: no transition; 4>1 odd (4's successor is
    // 5); 1>3 forward
    CHECK(g_hall_fwd == 7u && g_hall_back == 2u && g_hall_odd == 1u && fva_bad == 10u && fv.hall_pat == 3u,
          "2d: the scan: forward %u back %u odd %u bad %u last %u (want 7 2 1 10 3)", g_hall_fwd, g_hall_back, g_hall_odd,
          fva_bad, fv.hall_pat);
    // (e) the scan across a freeze's flip: no transition lost or invented
    clean_record(); g_cc = 0; g_hall_fwd = g_hall_back = g_hall_odd = 0;
    cyc(1); fva_hall_poll();
    for (int k = 0; k < 100; k++) cyc(1);
    F->r_post = 50u;
    const uint8_t f2[] = { 3, 2, 6, 4 };
    for (unsigned i = 0; i < sizeof f2; i++) for (int k = 0; k < 30; k++) cyc(f2[i]);
    cyc(4);
    fva_hall_poll();
    CHECK(g_hall_fwd == 4u && g_hall_back == 0u && g_hall_odd == 0u, "2e: the scan across the flip: forward %u back %u odd %u (want 4 0 0)",
          g_hall_fwd, g_hall_back, g_hall_odd);
    CHECK(f7_guard_ok(), "2: a write before the record");
}

// ---- 3. the axis table and "backward" pinned, on the firmware's own tables (design page items 2 and 7) ----
static void part3(void)
{
    // the page's table (fv_free.py axes): sector -> the A axis's LUT index
    static const uint8_t page_axis[6] = { 43u, 85u, 128u, 171u, 213u, 0u };
    hall_reference_angle = DEFAULT_HALL_REFERENCE_ANGLE;
    for (uint8_t s = 0; s < 6u; s++)
        CHECK(fva_axis_for(s) == page_axis[s], "3: sector %u: the A axis %u, the page's %u", s, fva_axis_for(s), page_axis[s]);
    // the run-time calibration overwrites the table (within 1.2 deg on this motor): the choice holds to +-10 deg
    uint16_t keep[6]; memcpy(keep, ui16_base_sector_q8_8, sizeof keep);
    unsigned moved = 0;
    for (uint8_t s = 0; s < 6u; s++) for (int dq = -1820; dq <= 1820; dq += 91) {      // +-10 deg in q8.8 steps of 0.5
        ui16_base_sector_q8_8[s] = (uint16_t) (keep[s] + dq);
        if (fva_axis_for(s) != page_axis[s]) moved++;
        ui16_base_sector_q8_8[s] = keep[s];
    }
    CHECK(moved == 0, "3: the A axis moves for %u sector bases within 10 deg of the table", moved);
    // "backward" pinned: the firmware's forward successor steps the sector index up by one (1, 3, 2, 6, 4, 5 is sectors
    // 0 ... 5), and the sequencer's scan calls that +1, the reverse -1: the abort-3 test's "forward first transition"
    unsigned bad = 0;
    for (uint8_t p = 1; p <= 6u; p++) {
        uint8_t n = expected_pattern_table[p];
        if (n < 1u || n > 6u || hall_to_sector[n] != (int8_t) ((hall_to_sector[p] + 1) % 6)) bad++;
    }
    CHECK(bad == 0, "3: %u of 6 forward successors do not step the sector up by one", bad);
    clean_record(); g_cc = 0;
    for (uint8_t p0 = 1; p0 <= 6u; p0++) {
        for (int dir = 1; dir >= -1; dir -= 2) {
            uint8_t p1 = 0;
            for (uint8_t q = 1; q <= 6u; q++)
                if ((dir == 1 && expected_pattern_table[p0] == q) || (dir == -1 && expected_pattern_table[q] == p0)) p1 = q;
            memset(&fva_scan, 0, sizeof fva_scan); g_hall_fwd = g_hall_back = g_hall_odd = 0;
            ui8_curr_hall_pattern = p0; cyc(p0); fva_hall_poll();
            for (int k = 0; k < 3; k++) cyc(p0);
            for (int k = 0; k < 3; k++) cyc(p1);
            cyc(p1); fva_hall_poll();
            CHECK((dir == 1) ? (g_hall_fwd == 1u && g_hall_back == 0u) : (g_hall_back == 1u && g_hall_fwd == 0u),
                  "3: %u -> %u: the scan says forward %u back %u (want %s)", p0, p1, g_hall_fwd, g_hall_back, dir == 1 ? "forward" : "back");
        }
    }
}

int main(void)
{
    f7_map();
    char name[96];
    // ---- 1. kept records, as 457 runs them ----
    unsigned runs = 0;
    for (unsigned k = 0; k < 1202u; k++) {
        snprintf(name, sizeof name, "random record %u", k); f7_case = name;
        f7_guard_set();
        if (k == 0) memset(F, 0x00, sizeof *F);
        else if (k == 1) memset(F, 0xFF, sizeof *F);
        else for (size_t b = 0; b < sizeof *F; b++) ((uint8_t *) F)[b] = (uint8_t) f7_rand();
        if (k >= 2 && (k & 1u)) {
            F->r_run = (uint8_t) (f7_rand() % 3u); F->best = (uint8_t) ((f7_rand() % 3u == 2u) ? 0xFFu : f7_rand() % 2u);
            F->best_saved = (uint8_t) (f7_rand() % 2u); F->cap_slot = F->cap_ring = 0; F->r_idx = (uint16_t) (f7_rand() % 400u);
            if (F->best <= 1u) { F->evt[F->best].ring = F->best; F->evt[F->best].frz_idx = (uint16_t) (f7_rand() % 390u); }
        }
        F->marker = L2_MARKER;
        exercise((k % 3u == 2u) ? Q_ALL : Q_NONE, 0);
        runs++;
        if (!f7_guard_ok() || !dst_canary_ok()) { CHECK(0, "1: %s: a write outside (before the record %d, past a copy %d)", name, !f7_guard_ok(), !dst_canary_ok()); break; }
    }
    // the selectors corrupted after boot, each at every value (r_idx / frz_idx / r_post by steps)
    struct { int q; uint32_t lo, hi, step; const char *n; } sel[] = {
        { Q_RUN, 0, 255, 1, "r_run" }, { Q_IDX, 0, 65535, 97, "r_idx" }, { Q_FRZIDX, 0, 65535, 97, "frz_idx" },
        { Q_POST, 0, 65535, 97, "r_post" }, { Q_DONE, 0, 255, 1, "frz_done" },
    };
    for (unsigned i = 0; i < sizeof sel / sizeof sel[0]; i++) {
        for (uint32_t v = sel[i].lo; v <= sel[i].hi; v += sel[i].step) {
            snprintf(name, sizeof name, "after boot: %s = %u", sel[i].n, v); f7_case = name;
            f7_guard_set(); memset(F, 0, sizeof *F); F->marker = 0u;
            exercise(sel[i].q, v);
            runs++;
            if (!f7_guard_ok() || !dst_canary_ok()) { CHECK(0, "1: %s: a write outside", name); break; }
        }
    }
    CHECK(g_bad_range == 0, "1: %u results out of range (the scan's state, a frozen ring, the running ring)", g_bad_range);
    CHECK(g_bad_copy == 0, "1: %u of %u copies not as the ring holds them", g_bad_copy, g_copies);
    CHECK(g_frozen > 100u, "1: only %u freezes ended (the fuzz does not reach the end)", g_frozen);
    CHECK(g_hall_baddir == 0, "1: a direction other than -1 / 0 / 1");
    printf("  1: %u runs (1,202 kept records, the rest a selector corrupted after boot), %u copies, %u freezes ended\n",
           runs, g_copies, g_frozen);
    f7_case = "part 2";
    part2();
    f7_case = "part 3";
    part3();
    printf("fv_ring_test: %s (%d of %d checks failed)\n", g_fail ? "FAIL" : "ALL OK", g_fail, g_checks);
    return g_fail ? 1 : 0;
}
