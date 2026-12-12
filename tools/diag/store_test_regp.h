// SPDX-License-Identifier: GPL-3.0-only
// The reg image's store (hub task M18, task 4): included by store_test.c when it is compiled with
// -DDIAG_REG_VARIANT=1. The extension page always in extension place 0, the Id regulator's page (foc_page.h) in
// place 1, one page operation each after the record. M19g: the regulator's page in one of THREE places (extension
// place 1 and two pages below the region), the trip page in one of two (test_low below).
#include "../../foc_page.h"
#include "../../trip_log.h"
#include <math.h>
trip_page_t trip_page_ram;                          // M25: as systick.c
extern trip_log_t trip_log __attribute__((alias("trip_page_ram")));
#if FOC_REL_ON
#define FOC_REL_DECL_ONLY
#include "../../foc_rel.h"
foc_rel_t foc_rel __attribute__((aligned(4)));     // M22: the release regime (systick.c in the image)
#endif
#if TQ_LIM_ON
#define TQ_LIM_DECL_ONLY
#include "../../tq_lim.h"
tq_lim_t tq_lim __attribute__((aligned(4)));       // M26: the torque law (systick.c in the image)
#define TQ_REC ((const uint8_t *) &tq_lim + TQ_LIM_RECORD_OFFSET)
tq_grade_t z_tq_grade __attribute__((aligned(4)));  // M29 item 6: the graded ramp-down's record (systick.c in the image)
// M37 commit 2: the trip page's form and the end of its checksummed span (re-typed: 0x32 to 202; with the pedal leg's
// record, store_test_ped, 0x33 to 232 - M37 review M2: 0x36 to 234; M37 commit 3: with the k sums, store_test_ksum, 0x34
// to 250)
#if DIAG_L2H
// M42 image 2 (store_test_l2h / _l2h373): the hall cure's counters (foc_l2h.h) behind the base's records
#include "foc_l2h.h"
l2h_t l2h_ram __attribute__((aligned(8)));          // (diag.c in the image)
#define L2H_OFF DIAG_TRIP_L2H_OFFSET
static void l2h_want(uint8_t *b) { l2h_record(&l2h_ram, b); }
#endif
#if TQ_PED_REC
tq_ped_t z_zz_ped __attribute__((aligned(4)));      // M37 commit 2: the pedal leg's record (systick.c in the image)
#if DIAG_L2H
#define T_FORM 0x37u                                    // M42 image 2 (425): 0x36's plus the counters at 235 ... 248
#define T_END 249u
#else
#define T_FORM 0x36u                                    // M37 review M2: free_still at 233 (0x33 / 232: build 389)
#define T_END 235u
#endif
#elif DIAG_L2H
#define T_FORM 0x38u                                    // M42 image 2 (429): 0x32's plus the counters at 203 ... 216
#define T_END 217u
#elif TQ_KSUM
#include "ksum.h"
ksum_t z_zz_ksum __attribute__((aligned(8)));       // M37 commit 3: the k sums (systick.c in the image)
#define T_FORM 0x35u                                    // M37 commit 4: and the freeze byte at 251 (0x34 / 250: 393, never flashed)
#define T_END 252u
#else
#define T_FORM 0x32u
#define T_END 203u
#endif
#if TQ_KSUM
typedef char t_end_check[(T_END == 140u + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES + KSUM_RECORD_BYTES + 1u) ? 1 : -1];
#else
typedef char t_end_check[(T_END == 140u + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES + (TQ_PED_REC ? TQ_PED_RECORD_BYTES : 0u)
#if DIAG_L2H
                           + L2H_RECORD_BYTES
#endif
                           ) ? 1 : -1];
#endif
#endif
static void wipe(void)
{
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    memset(diag_host_low, 0xFF, sizeof(diag_host_low));
}
static uint8_t snap_low[sizeof(diag_host_low)];

static diag_ext_t ext;
static foc_page_t regp;
#define NPR (NP + 1 + DIAG_REGP_SAVE)    // page operations of one save with the extension page and the regulator's (549: none)
#define REGP_AS_BUILT(s) ((regp_of((s), 0) >= 0) == DIAG_REGP_SAVE)   // this session's regulator page there exactly when saved

// what an extension place holds: 0 nothing valid, 'X' a valid extension page, 'R' a valid regulator page
static int page_in_flash(unsigned p, uint32_t *session, uint32_t *gen, uint32_t *marker)
{
    uint8_t b[DIAG_PAGE_BYTES];
    uint32_t w[3];
    memcpy(b, DIAG_FLASH_PTR(DIAG_EXT_ADDR(p)), sizeof(b));
    memcpy(w, b, sizeof(w));
    if ((w[0] != DIAG_EXT_MAGIC) && (w[0] != FOC_PAGE_MAGIC)) return 0;
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < 254u; i++) crc16_real(b[i], &c);
    if (c != (uint16_t) (b[254] | (b[255] << 8))) return 0;
    if (session) *session = w[1];
    if (gen) *gen = w[2];
    if (marker) {
        if (w[0] == DIAG_EXT_MAGIC) { diag_ext_t x; memcpy(&x, b, sizeof(x)); *marker = x.cell[0][0].n; }
        else { foc_page_t g; memcpy(&g, b, sizeof(g)); *marker = g.passes_acting; }
    }
    return (w[0] == DIAG_EXT_MAGIC) ? 'X' : 'R';
}
#if DIAG_REGP_SAVE      // (the regulator page's own tests)
// an extension page as an earlier build (or the trim image) left it
static void old_ext_page(unsigned p, uint32_t session, uint32_t gen, uint32_t marker)
{
    diag_ext_t x;
    memset(&x, 0, sizeof(x));
    x.magic = DIAG_EXT_MAGIC; x.session = session; x.gen = gen; x.cell[0][0].n = marker;
    x.cell[0][0].erps_sum = 240u * marker;      // a mean speed inside the cell, for decode.py
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < DIAG_EXT_CRC_OFFSET; i++) crc16_real(((const uint8_t *) &x)[i], &c);
    x.crc = c;
    memcpy(&diag_host_flash[DIAG_EXT_ADDR(p) - DIAG_FLASH_START], &x, sizeof(x));
}
#endif
// M19g: a valid regulator page in regulator place q (0 = extension place 1, 1 / 2 below the region): 1, else 0
static int regp_at(unsigned q, uint32_t *session, uint32_t *gen, uint32_t *marker)
{
    uint8_t b[DIAG_PAGE_BYTES];
    memcpy(b, DIAG_FLASH_PTR(DIAG_REGP_ADDR(q)), sizeof(b));
    uint32_t w[3];
    memcpy(w, b, sizeof(w));
    if (w[0] != FOC_PAGE_MAGIC) return 0;
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < 254u; i++) crc16_real(b[i], &c);
    if (c != (uint16_t) (b[254] | (b[255] << 8))) return 0;
    if (session) *session = w[1];
    if (gen) *gen = w[2];
    if (marker) { foc_page_t g; memcpy(&g, b, sizeof(g)); *marker = g.passes_acting; }
    return 1;
}
// the regulator place that holds a valid page of this session (-1: none); its marker
static int regp_of(uint32_t session, uint32_t *marker)
{
    int found = -1;
    for (unsigned q = 0; q < DIAG_REGP_PLACES; q++) {
        uint32_t s = 0, m = 0;
        if (regp_at(q, &s, 0, &m) && (s == session)) {
            CHECK(found < 0, "two regulator pages of session %u", (unsigned) session);
            found = (int) q;
            if (marker) *marker = m;
        }
    }
    return found;
}
static uint16_t regp_build = 149;
static uint8_t save_manual = 0;         // M37 commit 4: 1 = the save is a display Save (diag_save_t.manual)
static uint8_t regp_save(diag_save_t *sv, uint32_t marker, long fail, long loss, long still_until)
{
    memset(&ride, 0, sizeof(ride));
    ride.passes_on = marker;
    ride.build_id = regp_build;
    memset(&ext, 0, sizeof(ext));
    ext.cell[0][0].n = marker;
    ext.cell[0][0].erps_sum = 240u * marker;
    memset(&regp, 0, sizeof(regp));
    regp.type = FOC_PAGE_TYPE; regp.build_id = regp_build;
    regp.passes = 2u * marker; regp.passes_armed = marker; regp.passes_acting = marker; regp.entries = 3; regp.exits[3] = 2; regp.holds[9] = 77;
    regp.cell[1][0].n = marker; regp.cell[1][0].angle_sum = -(int32_t) (300u * marker); regp.angle_min = -728; regp.angle_max = 90;
    arm(fail, loss);
    diag_save_start(sv, 1, 0, 0, save_manual, now_ms);
    return run_save(sv, still_until);
}
static void boot(diag_save_t *sv)
{
    diag_save_scan(sv);
    sv->ext = &ext;
#if DIAG_REGP_SAVE
    sv->regp = (uint32_t *) (void *) &regp;
#endif
}
#if DIAG_REGP_SAVE      // (the regulator page's own tests)
// THE RULE: whatever the flash holds, the newest valid record has no page of the wrong type with its session and
// gen - place 0 is an extension page or not this record's, place 1 a regulator page or not this record's
static void check_types(const char *what, long at)
{
    diag_save_t s;
    diag_save_scan(&s);
    int best = -1;
    for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) if (s.valid[p] && ((best < 0) || (s.gen[p] > s.gen[best]))) best = (int) p;
    if (best < 0) return;
    for (unsigned p = 0; p < 2u; p++) {
        uint32_t session = 0, gen = 0;
        int t = page_in_flash(p, &session, &gen, 0);
        if (t && (session == s.session[best]) && (gen == s.gen[best])) {
            CHECK(t == (p ? 'R' : 'X'), "%s, operation %ld: the newest record (session %u, number %u) has a page of type %c in place %u",
                  what, at, (unsigned) session, (unsigned) gen, t, p);
        }
    }
}
#endif

#if DIAG_REGP_SAVE
static void test_regp(void)
{
    static uint8_t snap[sizeof(diag_host_flash)];
    // ---- 1. a controller that ran a trim image: extension pages of two earlier power-ons in both places; three power-ons of three saves
    wipe();
    old_ext_page(0, 0, 0, 0);       // (made valid below)
    old_ext_page(0, 41, 400, 5001);
    old_ext_page(1, 42, 401, 5002);
    regp_build = 193;
    for (int b = 0; b < 4; b++) {
        diag_save_t sv;
        boot(&sv);
        if (b == 3) {   // (for decode.py: three power-ons, every page in the place the rule gives)
            FILE *f = fopen("region_regp.bin", "wb"); if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
            f = fopen("low_regp.bin", "wb"); if (f) { fwrite(diag_host_low, 1, sizeof(diag_host_low), f); fclose(f); }
        }
        for (uint32_t k = 1; k <= 3; k++) {
            uint32_t marker = 1000u * (uint32_t) (b + 1) + k, session = 0, gen = 0, m = 0;
            int q = (b < 3) ? b : 0;    // M19g: places 0, 1, 2, then the oldest power-on's (place 0)
            int erased_first = (b == 0) && (k == 1);
            uint8_t r = regp_save(&sv, marker, -1, -1, -1);
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR + (erased_first ? 1 : 0), "power-on %d save %u: result %02X, %ld page operations", b, k, r, ops);
            CHECK(newest_of(sv.cur_session) == marker, "power-on %d save %u: the record", b, k);
            CHECK(page_in_flash(0, &session, &gen, &m) == 'X' && m == marker && session == sv.cur_session && gen == sv.next_gen - 1u, "power-on %d save %u: extension page not in place 0 with the record's numbers", b, k);
            CHECK(regp_at((unsigned) q, &session, &gen, &m) && m == marker && session == sv.cur_session && gen == sv.next_gen - 1u
                  && regp_of(sv.cur_session, 0) == q && sv.regp_place == q, "power-on %d save %u: regulator page not in place %d with the record's numbers", b, k, q);
            for (int o = 1; o <= ((b < 2) ? b : 2); o++) {      // the two power-ons before keep theirs
                CHECK(regp_of(sv.cur_session - (uint32_t) o, &m) >= 0 && m == 1000u * (uint32_t) (b + 1 - o) + 3u, "power-on %d save %u: the page of the power-on %d before is gone", b, k, o);
            }
            if (b == 3) CHECK(regp_of(sv.cur_session - 3u, 0) < 0, "power-on 3: the oldest power-on's page was not the one replaced");
            foc_page_t g;
            memcpy(&g, DIAG_FLASH_PTR(DIAG_REGP_ADDR((unsigned) q)), sizeof(g));
            CHECK(g.type == FOC_PAGE_TYPE && g.build_id == regp_build && g.holds[9] == 77 && g.cell[1][0].angle_sum == -(int32_t) (300u * marker), "power-on %d save %u: the regulator page's content", b, k);
            CHECK(sv.ext_saves == k && sv.regp_saves == k && sv.ext_place == 0, "saves counted: %u %u", sv.ext_saves, sv.regp_saves);
            check_types("plain save", -1);
        }
    }
    regp_build = 149;
    printf("regulator page (reg image): on a flash with extension pages of earlier power-ons in BOTH places, 4 power-ons of 3 saves:\n"
           "  every save writes the record, then the extension page to place 0, then the regulator page (2 page operations after\n"
           "  the record's %ld); both carry the record's session and number; the very first save erases the old extension page at place 1\n"
           "  before the record (1 operation more, once). M19g: the regulator page goes to regulator places 0, 1, 2 (extension place 1,\n"
           "  0x1000BE00, 0x1000BF00) in the three power-ons, every save of a power-on to its own place, the pages of the two power-ons\n"
           "  before are kept, the fourth power-on replaces the oldest (place 0)\n", NP);

    // ---- 2. power lost in EVERY page operation of the first save of a power-on, over old extension pages whose session and
    // number are exactly those the new record will get (a controller whose records were lost but whose pages stayed)
    long cases = 0, kept_old = 0, got_new = 0;
    for (int variant = 0; variant < 2; variant++) {         // 0: old pages with colliding numbers; 1: a reg image's own pages of the power-on before
        wipe();
        diag_save_t sv0;
        if (variant == 0) {
            boot(&sv0);
            old_ext_page(0, sv0.cur_session, sv0.next_gen, 6001);
            old_ext_page(1, sv0.cur_session, sv0.next_gen, 6002);
        } else {
            boot(&sv0);
            CHECK(regp_save(&sv0, 6100, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "the power-on before");
        }
        memcpy(snap, diag_host_flash, sizeof(snap));
        memcpy(snap_low, diag_host_low, sizeof(snap_low));
        diag_save_t probe;
        boot(&probe);
        long total = NPR + ((variant == 0) ? 1 : 0);
        static long loss;
        static uint32_t before_session;
        for (loss = 0; loss < total; loss++) {
            memcpy(diag_host_flash, snap, sizeof(snap));
            memcpy(diag_host_low, snap_low, sizeof(snap_low));
            diag_save_t sv;
            boot(&sv);
            before_session = (variant == 0) ? 0u : sv.cur_session - 1u;
            if (setjmp(power_lost) == 0) {
                (void) regp_save(&sv, 6200, -1, loss, -1);
                CHECK(0, "power was not lost (operation %ld of %ld)", loss, total);
            }
            check_types(variant ? "power lost, second power-on" : "power lost, first save over old pages", loss);
            diag_save_t after;
            boot(&after);
            // the record: the new one complete, or what there was before (variant 1: the power-on before's)
            uint32_t now_new = newest_of(sv.cur_session);
            CHECK(now_new == 0 || now_new == 6200, "operation %ld: a record that is neither", loss);
            if (now_new == 6200) got_new++; else kept_old++;
            if (variant == 1) CHECK(newest_of(before_session) == 6100, "operation %ld: the record of the power-on before is gone", loss);
            long first_page_op = (variant == 0) ? NP + 1 : NP;     // the extension page's operation
            if (loss >= first_page_op) CHECK(now_new == 6200, "operation %ld: the record was complete before the pages", loss);
            if (loss == first_page_op) CHECK(page_in_flash(0, 0, 0, 0) == 0, "power lost in the extension page: it reads as valid");
            if (loss == first_page_op + 1) {
                uint32_t session = 0, gen = 0, m = 0;
                CHECK(page_in_flash(0, &session, &gen, &m) == 'X' && m == 6200, "power lost in the regulator page: the extension page of this save is not there");
                CHECK(regp_of(sv.cur_session, 0) < 0, "power lost in the regulator page: it reads as valid");
                if (variant == 1) CHECK(regp_of(before_session, &m) >= 0 && m == 6100, "power lost in the regulator page: the power-on before's page is gone");
            }
            // the next power-on saves, and everything is whole
            uint32_t session = 0, gen = 0, m = 0;
            CHECK(regp_save(&after, 6300, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && newest_of(after.cur_session) == 6300
                  && page_in_flash(0, &session, &gen, &m) == 'X' && m == 6300 && regp_of(after.cur_session, &m) >= 0 && m == 6300,
                  "operation %ld: the save after the power loss", loss);
            check_types("after the repair", loss);
            cases++;
        }
    }
    CHECK(kept_old > 0 && got_new > 0, "power-loss cases one-sided");
    printf("  power lost in each page operation of the first save of a power-on (%ld cases: over old extension pages that carry the very\n"
           "  session and number the new record gets, and over a reg image's own pages of the power-on before): the newest valid record\n"
           "  never has a page of the other type with its numbers; the record is complete before either page is touched (lost in the\n"
           "  extension page: no extension page, the regulator place as it was; lost in the regulator page: the extension page is this\n"
           "  save's, no regulator page); the record of the power-on before stays; the next save makes everything whole\n", cases);

    // ---- 3. a page operation fails, or the bike moves before it
    long cases3 = 0;
    for (int mode = 0; mode < 2; mode++) {
        for (long at = NP; at < NPR; at++) {
            wipe();
            diag_save_t sv;
            boot(&sv);
            CHECK(regp_save(&sv, 7001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "save before the disturbed one");
            uint8_t r = regp_save(&sv, 7002, (mode == 0) ? at : -1, -1, (mode == 1) ? at : -1);
            uint32_t m0 = 0, m1 = 0;
            int t0 = page_in_flash(0, 0, 0, &m0), t1 = page_in_flash(1, 0, 0, &m1);
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && sv.phase == 0 && newest_of(sv.cur_session) == 7002, "mode %d at %ld: the record's result %02X", mode, at, r);
            if (at == NP) CHECK(t0 == 'X' && m0 == 7001 && ((mode == 0) ? (t1 == 'R' && m1 == 7002) : (t1 == 'R' && m1 == 7001)), "mode %d: extension page not written: places %c %u / %c %u", mode, t0, (unsigned) m0, t1, (unsigned) m1);
            else CHECK(t0 == 'X' && m0 == 7002 && t1 == 'R' && m1 == 7001, "mode %d: regulator page not written: places %c %u / %c %u", mode, t0, (unsigned) m0, t1, (unsigned) m1);
            check_types("page not written", at);
            CHECK(regp_save(&sv, 7003, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && page_in_flash(0, 0, 0, &m0) == 'X' && m0 == 7003 && page_in_flash(1, 0, 0, &m1) == 'R' && m1 == 7003, "the save after it");
            cases3++;
        }
    }
    // (for decode.py: the record of save 2 with the regulator's page of save 1 - the bike moved before the page's operation)
    {
        wipe();
        diag_save_t s2;
        boot(&s2);
        CHECK(regp_save(&s2, 7001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "stale page: the first save");
        CHECK(regp_save(&s2, 7002, -1, -1, NP + 1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "stale page: the second save");
        FILE *f = fopen("region_regp_stale.bin", "wb");
        if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
    }
    // the bike moves before the erase of the old extension page: nothing is touched
    wipe();
    old_ext_page(1, 9, 9, 8001);
    memcpy(snap, diag_host_flash, sizeof(snap));
    diag_save_t sv;
    boot(&sv);
    uint8_t r = regp_save(&sv, 8002, -1, -1, 0);
    CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_FAIL) && ops == 0 && !memcmp(diag_host_flash, snap, sizeof(snap)) && sv.phase == 0, "bike moving before the first save: result %02X, %ld operations", r, ops);
    // no regulator buffer: the extension page still goes to place 0 and place 1 is left alone
    boot(&sv);
    sv.regp = 0;
    r = regp_save(&sv, 8003, -1, -1, -1);
    uint32_t m = 0;
    CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NP + 1 && page_in_flash(0, 0, 0, &m) == 'X' && m == 8003
          && !memcmp(DIAG_FLASH_PTR(DIAG_EXT_ADDR(1)), snap + (DIAG_EXT_ADDR(1) - DIAG_FLASH_START), DIAG_PAGE_BYTES), "without a regulator buffer: %02X, %ld operations", r, ops);
    // (this last state - a reg image's record, an extension page of an earlier build still in place 1 - for decode.py)
    { FILE *f = fopen("region_regp_old.bin", "wb"); if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); } }
    printf("  a page operation of one of the two pages failing, or the bike moving before it (%ld cases): the record of that save is valid,\n"
           "  the page keeps what the save before wrote, the other page is this save's, the next save writes both; the bike moving before\n"
           "  the old extension page is erased: the save ends, nothing is touched\n", cases3);
}

#endif /* DIAG_REGP_SAVE */

// ===================================================================================================================
// M19g: the trip log (trip_log.h, the image's own pack / add) and its page below the region (diag_store.h)
#define NPT (NPR + 1)           // operations of one save with the regulator page and the trip page (M25: one page operation)

// a valid trip page in trip place p: 1 (its session, gen, count), else 0
static int trip_at(unsigned p, uint32_t *session, uint32_t *gen, uint8_t *count)
{
    uint8_t b[TRIP_LOG_BYTES];
    memcpy(b, DIAG_FLASH_PTR(DIAG_TRIP_ADDR(p)), sizeof(b));
    uint32_t w[3];
    memcpy(w, b, sizeof(w));
    if (w[0] != TRIP_LOG_MAGIC) return 0;
    uint16_t crc = (uint16_t) (b[14] | (b[15] << 8));
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < TRIP_LOG_BYTES; i++) if ((i != 14u) && (i != 15u)) crc16_real(b[i], &c);   // (re-typed, not diag_page_crc)
#if FOC_REL_ON
#if TQ_LIM_ON
    for (unsigned i = 132u; i < T_END; i++) crc16_real(DIAG_FLASH_PTR(DIAG_TRIP_ADDR(p))[i], &c);   // M26-M29: ... the torque law's record, its form byte, the graded ramp-down's record
#else
    for (unsigned i = 132u; i < 140u; i++) crc16_real(DIAG_FLASH_PTR(DIAG_TRIP_ADDR(p))[i], &c);         // M22: continued over the R record
#endif
#endif
    if (c != crc) return 0;
    if (session) *session = w[1];
    if (gen) *gen = w[2];
    if (count) *count = b[12];
    return 1;
}
static int trip_of(uint32_t session, uint8_t *count)
{
    int found = -1;
    for (unsigned p = 0; p < DIAG_TRIP_PLACES; p++) {
        uint32_t s = 0; uint8_t n = 0;
        if (trip_at(p, &s, 0, &n) && (s == session)) {
            CHECK(found < 0, "two trip pages of session %u", (unsigned) session);
            found = (int) p;
            if (count) *count = n;
        }
    }
    return found;
}
static void boot_t(diag_save_t *sv)
{
    boot(sv);
    sv->trip = trip_page_ram.w;                 // M25: the page image (diag.c)
#if FOC_REL_ON
    memset(&foc_rel, 0, sizeof(foc_rel));       // M22: RAM (.bss) - 0 at every power-on
#endif
}
// a power-on's trip log: n trips (the RAM is cleared at power-on)
static void trips(unsigned n, uint32_t base)
{
    memset(&trip_log, 0, sizeof(trip_log));
    memset((uint8_t *) trip_page_ram.w + TRIP_LOG_BYTES, 0xA5, TRIP_PAGE_BYTES - TRIP_LOG_BYTES);   // M25: a stale tail: the seal must overwrite it
    for (unsigned i = 0; i < n; i++) {
        trip_log_pack(trip_log_next(&trip_log), base + 1000u * i, (300u + i) | (200u << 10) | (60u << 18), 0, 1000u, 40u + i, 50u, 400u, 0x08, 1, 2, 0);
    }
}

static int hook_fired = 0;
static void hook_trip_on_trip_page(uint32_t addr)       // 5f: one trip, at the first write of a trip page place
{
    if (hook_fired || (addr < DIAG_LOW_BASE) || (addr >= DIAG_TRIP_ADDR(DIAG_TRIP_PLACES))) return;
    hook_fired = 1;
    trip_log_pack(trip_log_next(&trip_log), 9999u, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
}

#if !DIAG_REGP_SAVE
// a regulator page as a build that saved it left it (537 / 545): valid, in regulator place q
static void old_regp_page(unsigned q, uint32_t session, uint32_t gen, uint32_t marker)
{
    uint8_t b[DIAG_PAGE_BYTES];
    foc_page_t g;
    memset(&g, 0, sizeof(g));
    g.type = FOC_PAGE_TYPE; g.build_id = 545; g.passes_acting = marker;
    memcpy(b, &g, sizeof(b));
    const uint32_t w[3] = { FOC_PAGE_MAGIC, session, gen };
    memcpy(b, w, sizeof(w));
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < 254u; i++) crc16_real(b[i], &c);
    b[254] = (uint8_t) c; b[255] = (uint8_t) (c >> 8);
    uint32_t a = DIAG_REGP_ADDR(q);
    memcpy((a < DIAG_FLASH_START) ? &diag_host_low[a - DIAG_LOW_BASE] : &diag_host_flash[a - DIAG_FLASH_START], b, sizeof(b));
}
static int regp_bytes_same(const uint8_t *flash, const uint8_t *low)
{
    for (unsigned q = 0; q < DIAG_REGP_PLACES; q++) {
        uint32_t a = DIAG_REGP_ADDR(q);
        if ((a < DIAG_FLASH_START) ? memcmp(&diag_host_low[a - DIAG_LOW_BASE], &low[a - DIAG_LOW_BASE], DIAG_PAGE_BYTES)
                                   : memcmp(&diag_host_flash[a - DIAG_FLASH_START], &flash[a - DIAG_FLASH_START], DIAG_PAGE_BYTES)) return 0;
    }
    return 1;
}
// A3's other half (549): over flash that a regulator-page build left - its record, an extension page, a regulator page in
// each place, of the session this power-on takes too (the worst case: the same numbers) - the scan reads the same as
// with those pages erased, every save is the extension page and the trip page, and no regulator place is touched
static void test_noregp(void)
{
    static uint8_t fl[sizeof(diag_host_flash)], lo[sizeof(diag_host_low)];
    diag_save_t s0, a, b;
    wipe();
    regp_build = 545;
    boot_t(&s0);
    trips(3, 0);
    CHECK(regp_save(&s0, 4001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "the record before: %ld operations", ops);
    diag_save_scan(&a);                                 // the next power-on's numbers, with the regulator places erased
    for (unsigned q = 0; q < DIAG_REGP_PLACES; q++) old_regp_page(q, (q == 2u) ? a.cur_session : s0.cur_session, a.next_gen - 1u + q, 77u + q);
    for (unsigned q = 0; q < DIAG_REGP_PLACES; q++) CHECK(regp_at(q, 0, 0, 0), "the planted regulator page %u is not valid", q);
    diag_save_scan(&b);
    CHECK(!memcmp(&a, &b, sizeof(a)), "the scan reads the regulator pages: it differs with them");
    memcpy(fl, diag_host_flash, sizeof(fl));
    memcpy(lo, diag_host_low, sizeof(lo));
    regp_build = 549;                                   // (the records from here on: build 549's)
    long saves = 0;
    for (int p = 0; p < 3; p++) {
        diag_save_t sv;
        boot_t(&sv);
        for (uint32_t k = 1; k <= 3u; k++) {
            trips(k + (uint32_t) p, 50u);
            uint8_t r = regp_save(&sv, 4100u + 10u * (uint32_t) p + k, -1, -1, -1);
            uint32_t s = 0, g = 0;
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && newest_of(sv.cur_session) == 4100u + 10u * (uint32_t) p + k,
                  "power-on %d save %u: result %02X, %ld operations (want %ld)", p, k, r, ops, (long) NPT);
            CHECK(page_in_flash(0, &s, &g, 0) == 'X' && s == sv.cur_session && g == sv.next_gen - 1u, "power-on %d save %u: the extension page in place 0", p, k);
            CHECK(trip_of(sv.cur_session, 0) >= 0, "power-on %d save %u: no trip page", p, k);
            CHECK(regp_bytes_same(fl, lo), "power-on %d save %u: a regulator place changed", p, k);
            CHECK(sv.regp == 0 && sv.regp_saves == 0u, "power-on %d save %u: a regulator page in the save", p, k);
            saves++;
        }
    }
    // for decode.py (store_test_noregp_run): 545's record and pages, 549's three power-ons, the page with a 549 session
    { FILE *f = fopen("region_noregp.bin", "wb"); if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
      f = fopen("low_noregp.bin", "wb"); if (f) { fwrite(diag_host_low, 1, sizeof(diag_host_low), f); fclose(f); } }
    printf("  over a regulator-page build's flash (its record, a valid regulator page in each place, one with this power-on's\n"
           "  session): the scan the same as without them; %ld saves of %ld page operations each (the record, the extension page, the\n"
           "  trip page), the regulator places byte for byte as they were\n", saves, (long) NPT);
}
#endif
static void test_low(void)
{
    // ---- 1. the log: pack and add, as the image runs them, at a scripted sequence of 11 trips
    memset(&trip_log, 0, sizeof(trip_log));
    // w1: I1 = -300 counts (-75 in units of 4), I2 = +2044 (511, the end), I3 = 8; the rail bit
    uint32_t w1 = ((uint32_t) (-75 & 0x3FF)) | (511u << 10) | (2u << 20) | (1u << 30);
    struct { uint32_t erps, pll, duty, batt, target, before, thr, cut, pedals, state; int32_t angle; uint32_t w1; uint32_t release; } t[11];
    for (unsigned i = 0; i < 11u; i++) {
        t[i].erps = 280u + 7u * i; t[i].pll = (i & 1u) ? 250u + i : 2000u; t[i].duty = 254u - i; t[i].batt = 100u + i;
        t[i].target = (i == 10u) ? 300u : 90u - 3u * i; t[i].cut = 1u << (i & 7u); t[i].pedals = (i % 3u) == 0u; t[i].state = i & 3u;
        t[i].angle = (i == 4u) ? 1638 : (i == 5u) ? -1638 : (int32_t) (91 * i) - 300; t[i].w1 = (i == 7u) ? w1 : (5u | (3u << 10) | ((uint32_t) (-2 & 0x3FF) << 20));
        t[i].release = (i & 2u) ? 1u : 0u;
        t[i].before = (i == 9u) ? 260u : 95u - 3u * i; t[i].thr = (i == 8u) ? 1023u : 180u + 20u * i;
        uint32_t w0 = (t[i].erps & 0x3FFu) | (t[i].duty << 10) | (t[i].batt << 18) | (t[i].release << 26);
        trip_log_pack(trip_log_next(&trip_log), 70000u + 37u * i, w0, t[i].w1, t[i].pll, t[i].target, t[i].before, t[i].thr, t[i].cut, t[i].pedals, t[i].state, t[i].angle);
        CHECK(trip_log.count == i + 1u && trip_log.head == (i + 1u) % TRIP_LOG_N, "trip %u: count %u head %u", i, trip_log.count, trip_log.head);
    }
    for (unsigned k = 0; k < TRIP_LOG_N; k++) {         // oldest first: trips 3 ... 10, the oldest at head
        unsigned i = 3u + k;
        const trip_log_entry_t *e = &trip_log.e[(trip_log.head + k) % TRIP_LOG_N];
        uint32_t erps = (t[i].pll < t[i].erps) ? t[i].pll : t[i].erps;
        int32_t qd = (int32_t) lround(t[i].angle * 1440.0 / 65536.0);
        CHECK((e->ms_lo | ((uint32_t) e->ms_hi << 16)) == 70000u + 37u * i && (e->erps_flags & 0x3FFu) == erps && e->duty == t[i].duty && e->batt == t[i].batt
              && e->target == ((t[i].target > 255u) ? 255u : t[i].target) && e->target_before == ((t[i].before > 255u) ? 255u : t[i].before)
              && e->throttle == ((t[i].thr >> 2) > 255u ? 255u : (t[i].thr >> 2)) && e->cut == t[i].cut && e->angle_qd == qd
              && !!(e->erps_flags & TRIP_LOG_F_RELEASE) == t[i].release && !!(e->erps_flags & TRIP_LOG_F_PEDALS) == t[i].pedals
              && ((e->erps_flags >> TRIP_LOG_STATE_SHIFT) & 3u) == t[i].state && !(e->erps_flags & (1u << 11))
              && !!(e->erps_flags & TRIP_LOG_F_RAIL) == (i == 7u) && e->peak_x8 == ((i == 7u) ? 2044u / 8u : 2u),
              "entry %u (trip %u): ms %u erps %u duty %u target %u cut %u angle %d peak %u", k, i, (unsigned) (e->ms_lo | ((uint32_t) e->ms_hi << 16)),
              e->erps_flags & 0x3FFu, e->duty, e->target, e->cut, e->angle_qd, e->peak_x8);
    }
    CHECK(trip_log.e[(trip_log.head + 1u) % TRIP_LOG_N].angle_qd == 36 && trip_log.e[(trip_log.head + 2u) % TRIP_LOG_N].angle_qd == -36,
          "+-9 deg in quarter degrees (rounded to the nearest): %d %d", trip_log.e[(trip_log.head + 1u) % TRIP_LOG_N].angle_qd, trip_log.e[(trip_log.head + 2u) % TRIP_LOG_N].angle_qd);
    { trip_log_t z; memset(&z, 0, sizeof(z)); z.count = 254; z.head = 9;   // a head out of range (never written so) is taken as 0
      trip_log_pack(trip_log_next(&z), 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0); trip_log_pack(trip_log_next(&z), 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
      CHECK(z.count == 255 && z.head == 2, "the count stops at 255: %u, head %u", z.count, z.head); }
    { FILE *f = fopen("trip_ram.bin", "wb"); if (f) { fwrite(&trip_log, 1, sizeof(trip_log), f); fclose(f); } }
    trip_log_t scripted = trip_log;
    printf("trip log (trip_log.h, the image's next / pack): 11 scripted trips -> count 11, the last 8 kept, oldest at head; speed = the smaller\n"
           "  of hall and PLL, target / target before stop at 255, throttle = reading >> 2 (stops at 255), ms over 16 bits, angle in quarter degrees (+-9 deg = +-36, nearest), largest |phase value| from the three 10-bit\n"
           "  fields (negative ones too), the release / pedals / rail bits and the state; the count stops at 255\n");

    // ---- 2. four power-ons of two saves: the trip page goes to place 0, 1, then the oldest power-on's; each with its record
    wipe();
    regp_build = 193;
    uint32_t sess[4] = { 0 };
    for (int b = 0; b < 4; b++) {
        diag_save_t sv;
        boot_t(&sv);
        sess[b] = sv.cur_session;
        for (uint32_t k = 1; k <= 2; k++) {
            trips(3u * (uint32_t) b + k, 100u * (uint32_t) b);
            uint8_t r = regp_save(&sv, 2000u + 10u * (uint32_t) b + k, -1, -1, -1);
            uint8_t n = 0; uint32_t s = 0, g = 0;
            int p = (b == 2) ? 0 : (b == 3) ? 1 : b;
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "power-on %d save %u: result %02X, %ld operations", b, k, r, ops);
            CHECK(trip_at((unsigned) p, &s, &g, &n) && s == sv.cur_session && g == sv.next_gen - 1u && n == 3u * (uint32_t) b + k
                  && trip_of(sv.cur_session, 0) == p && sv.trip_place == p && sv.trip_saves == k,
                  "power-on %d save %u: trip page not in place %d with the record's numbers (count %u)", b, k, p, n);
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)), &trip_log, TRIP_LOG_BYTES), "power-on %d save %u: the page is not the RAM log", b, k);
        #if FOC_REL_ON
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + TRIP_LOG_BYTES, &foc_rel, sizeof(foc_rel)), "M22: the record at byte 128 is not foc_rel");
#if TQ_LIM_ON
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + 140u, TQ_REC, TQ_LIM_RECORD_BYTES), "M26: the record at byte 140 is not the torque law's");
            CHECK(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p))[190] == T_FORM, "M31b: the form byte at 190");
#if TQ_PED_REC
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + 203u, &z_zz_ped, TQ_PED_RECORD_BYTES), "M37: the record at byte 203 is not the pedal leg's");
#endif
#if DIAG_L2H
            { uint8_t hb[L2H_RECORD_BYTES]; l2h_want(hb);
              CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + L2H_OFF, hb, L2H_RECORD_BYTES), "M42: the hall cure's counters at byte %u", L2H_OFF); }
#endif
#if TQ_KSUM
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + 203u, &z_zz_ksum, KSUM_RECORD_BYTES), "M37: the record at byte 203 is not the k sums");
#endif
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + 191u, &z_tq_grade, TQ_GRADE_RECORD_BYTES), "M29: the record at byte 191 is not the graded ramp-down's");
            for (unsigned i = T_END; i < DIAG_PAGE_BYTES; i++)
#else
            for (unsigned i = TRIP_LOG_BYTES + sizeof(foc_rel); i < DIAG_PAGE_BYTES; i++)
#endif
                CHECK(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p))[i] == 0xFF, "M25: page byte %u is not erased", i);
#else
            for (unsigned i = TRIP_LOG_BYTES; i < DIAG_PAGE_BYTES; i++)
                CHECK(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p))[i] == 0xFF, "M25: page byte %u is not erased", i);
#endif
            if (b >= 1) CHECK(trip_of(sess[b - 1], &n) >= 0 && n == 3u * (uint32_t) (b - 1) + 2u, "power-on %d: the power-on before's trip page is gone", b);
            if (b >= 2) CHECK(trip_of(sess[b - 2], 0) < 0, "power-on %d: the trip page of two power-ons before is still there", b);
            CHECK(REGP_AS_BUILT(sv.cur_session), "power-on %d: the regulator page not as built", b);
        }
    }
    printf("  four power-ons of two saves with the trip page: %ld operations per save (record %ld, extension, %sthe trip page\n"
           "  (M25: one page operation)); the trip page goes to places 0, 1, 0, 1 - every save of a power-on to its own place, the power-on before's is kept,\n"
           "  the oldest is replaced; the page is the RAM log with the record's session and number, its last 128 bytes left erased\n", (long) NPT, (long) NP, DIAG_REGP_SAVE ? "regulator, " : "");

    // ---- 3. power lost in EVERY operation of the second save of a power-on, over the trip page of the power-on before
    wipe();
    diag_save_t s0;
    boot_t(&s0);
    trips(5, 0);
    CHECK(regp_save(&s0, 3001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "power loss: the power-on before");
    diag_save_t s1;
    boot_t(&s1);
    trips(2, 0);
    CHECK(regp_save(&s1, 3002, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "power loss: save 1");
    static uint8_t snap[sizeof(diag_host_flash)];
    memcpy(snap, diag_host_flash, sizeof(snap));
    memcpy(snap_low, diag_host_low, sizeof(snap_low));
    diag_save_t s1_state = s1;
    long cases = 0;
    for (static long loss = 0; loss < NPT; loss++) {
        memcpy(diag_host_flash, snap, sizeof(snap));
        memcpy(diag_host_low, snap_low, sizeof(snap_low));
        static diag_save_t sv;
        sv = s1_state;
        trips(4, 0);
        if (setjmp(power_lost) == 0) {
            (void) regp_save(&sv, 3003, -1, loss, -1);
            CHECK(0, "power was not lost (operation %ld)", loss);
        }
        uint8_t n = 0;
        CHECK(trip_of(s0.cur_session, &n) >= 0 && n == 5u, "operation %ld: the trip page of the power-on before is gone", loss);
        uint32_t rec = newest_of(s1.cur_session);
        CHECK(rec == 3002u || rec == 3003u, "operation %ld: the session's record is lost (%u)", loss, (unsigned) rec);
        if (loss >= NP) CHECK(rec == 3003u, "operation %ld: the record was not complete before the pages", loss);
        if (loss < NPR) CHECK(trip_of(s1.cur_session, &n) >= 0 && n == 2u, "operation %ld: the session's trip page of save 1 is gone before its operation", loss);
        else CHECK(trip_of(s1.cur_session, 0) < 0, "operation %ld: a trip page of this session reads as valid after a loss in its operation", loss);
        // the next power-on saves: everything whole
        diag_save_t after;
        boot_t(&after);
        trips(1, 0);
        CHECK(regp_save(&after, 3004, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(after.cur_session, &n) >= 0 && n == 1u
              && newest_of(after.cur_session) == 3004u && REGP_AS_BUILT(after.cur_session), "operation %ld: the save after the power loss", loss);
        cases++;
    }
    printf("  power lost in each operation of the second save of a power-on (%ld cases): the power-on before's trip page stays; the record\n"
           "  is complete before any page; up to the trip page's own operations the session's page of save 1 stays, lost in its erase or\n"
           "  its blocks only that page is lost (it reads as no page); the next power-on's save makes everything whole\n", cases);

    // ---- 4. the trip page's erase or blocks fail, or the bike moves before either
    long cases4 = 0;
    for (int mode = 0; mode < 2; mode++) {
        for (long at = NPR; at < NPT; at++) {
            memcpy(diag_host_flash, snap, sizeof(snap));
            memcpy(diag_host_low, snap_low, sizeof(snap_low));
            diag_save_t sv = s1_state;
            trips(6, 0);
            uint8_t r = regp_save(&sv, 3005, (mode == 0) ? at : -1, -1, (mode == 1) ? at : -1);
            uint8_t n = 0;
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && sv.phase == 0 && newest_of(sv.cur_session) == 3005u && REGP_AS_BUILT(sv.cur_session),
                  "mode %d at %ld: the record's result %02X", mode, at, r);
            CHECK(trip_of(s0.cur_session, &n) >= 0 && n == 5u, "mode %d at %ld: the power-on before's trip page", mode, at);
            // M25: the one page operation failing leaves the place as it was (the simulator's failure touches nothing), the
            // bike moving before it touches nothing either: save 1's page stays, and the next save writes this one
            CHECK(at == NPR && trip_of(sv.cur_session, &n) >= 0 && n == 2u && sv.trip_saves == 1u && sv.trip_done == ((mode == 0) ? 0u : 2u)
                  && ops == NPR + ((mode == 0) ? 1 : 0), "mode %d: page not written: save 1's page should stay (%ld ops)", mode, ops);
            diag_save_t nx = sv;
            trips(7, 0);
            CHECK(regp_save(&nx, 3006, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(nx.cur_session, &n) >= 0 && n == 7u
                  && trip_of(s0.cur_session, 0) >= 0, "mode %d at %ld: the save after it", mode, at);
            cases4++;
        }
    }
    printf("  the trip page's operation failing, or the bike moving before it (%ld cases): the record and the regulator page of that\n"
           "  save are valid, the power-on before's trip page stays, the session's page of the save before stays; the next save writes it\n", cases4);

    // ---- 5. a trip counted after the seal: the seal is done again, the page checks
    {
        memcpy(diag_host_flash, snap, sizeof(snap));
        memcpy(diag_host_low, snap_low, sizeof(snap_low));
        diag_save_t sv = s1_state;
        trips(3, 0);
        memset(&ride, 0, sizeof(ride)); ride.passes_on = 3007; ride.build_id = 193;
        arm(-1, -1);
        diag_save_start(&sv, 1, 0, 0, 0, now_ms);
        int added = 0;
        for (int guard = 0; guard < 100000; guard++) {
            if (!added && (sv.step == 2u * DIAG_SUM_PAGES + 7u)) {
                trip_log_pack(trip_log_next(&trip_log), 77, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0); added = 1;
            }
            uint8_t r = diag_save_run(&sv, now_ms, 1, &ride, &hdr, buf);
            now_ms += 7;
            if (r & DIAG_SAVE_DONE) break;
        }
        uint8_t n = 0;
        CHECK(added && trip_of(sv.cur_session, &n) >= 0 && n == 4u && ops == NPT, "a trip after the seal: added %d, count %u, %ld operations", added, n, ops);
        printf("  a trip counted between the seal and the page: sealed again, the page checks with 4 trips (%ld operations)\n", ops);
    }

#if FOC_REL_ON
    // ---- 5d. M22 (reg-rel): the release regime's record as the trip page's 9th block
    {
        wipe();
        diag_save_t a;
        boot_t(&a); trips(0, 0);
        memset(&foc_rel, 0, sizeof(foc_rel));
        CHECK(regp_save(&a, 5301, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR && trip_of(a.cur_session, 0) < 0,
              "5d: no trips and no R passes: no trip page (%ld operations)", ops);
        foc_rel.r_min = -2000; foc_rel.passes = 300; foc_rel.events = 3; foc_rel.gave_up_min = 1; foc_rel.left_zone = 2;
        foc_rel.r_q8_8 = -17; foc_rel.flags = 0x42;
        CHECK(regp_save(&a, 5302, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "5d: R passes, no trips: %ld operations", ops);
        int p = trip_of(a.cur_session, 0);
        CHECK(p >= 0 && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + DIAG_TRIP_REL_OFFSET, &foc_rel, sizeof(foc_rel)),
              "5d: the page with the R record (place %d)", p);
        CHECK(regp_save(&a, 5303, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "5d: R passes: written at every save (%ld)", ops);
        // the page operation fails (M25: the record goes with the page): the page of the save before stays; the next save writes it
        foc_rel.passes = 301;
        CHECK(regp_save(&a, 5304, NPT - 1, -1, -1) & DIAG_SAVE_DONE, "5d: a save with the trip page's operation failing");
        CHECK(trip_of(a.cur_session, 0) >= 0
              && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + DIAG_TRIP_REL_OFFSET + 6u, "\x2c\x01", 2),
              "5d: after a failed page operation the save before's page (passes 300) stays");
        CHECK(regp_save(&a, 5305, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(a.cur_session, 0) >= 0
              && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + DIAG_TRIP_REL_OFFSET + 6u, "\x2d\x01", 2),
              "5d: written again at the next save, passes 301");
        // a record byte changed in flash after the write (a torn page): the checksum catches it
        p = trip_of(a.cur_session, 0);
        if (p >= 0) {
            diag_host_low[DIAG_TRIP_ADDR((unsigned) p) - DIAG_LOW_BASE + DIAG_TRIP_REC_OFFSET + 2u] &= 0x0F;     // (passes low byte 0x2D -> 0x0D)
            CHECK(trip_of(a.cur_session, 0) < 0, "5d: a changed record byte fails the page's checksum");
        }
        memset(&foc_rel, 0, sizeof(foc_rel));
        printf("  M22: the release record goes with the trip page (byte 128, M25: copied at the seal, in the checksum); written with R passes alone\n");
    }
#endif
#if TQ_LIM_ON
    // ---- 5g. M26: the torque law's record at page byte 140, in the checksum; the page also goes when the law counted a
    // pass in force (hub ruling), without trips and without R
    {
        wipe();
        diag_save_t a;
        boot_t(&a); trips(0, 0);
        memset(&foc_rel, 0, sizeof(foc_rel));
        memset(&tq_lim, 0, sizeof(tq_lim));
        memset(&z_tq_grade, 0, sizeof(z_tq_grade)); z_tq_grade.gain = 16;       // M29 (a gain set, nothing counted)
        tq_lim.mode = 1; tq_lim.gain = 21; tq_lim.level = 900; tq_lim.step = 1234; tq_lim.q = 4321; tq_lim.flags = 0x0B;
        CHECK(regp_save(&a, 5701, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR && trip_of(a.cur_session, 0) < 0,
              "5g: the law switched on but nothing in force, no trips, no R: no trip page (%ld operations)", ops);
        tq_lim.in_force = 70000; tq_lim.bind = 5000; tq_lim.down = 1200; tq_lim.over_0 = 9000; tq_lim.thr_on = 3000; tq_lim.thr_dem = 200; tq_lim.over_2 = 7;
        tq_lim.q_max = 7333; tq_lim.q_max_erps = 88; tq_lim.thr_rise = 5; tq_lim.stale = 3; tq_lim.thr_half = 100; tq_lim.start2 = 20;
        tq_lim.trips_bind = 1; tq_lim.trips_in = 1; tq_lim.level_used = 700;
        tq_lim.acted = 60001; tq_lim.ff_taken = 123456; tq_lim.ff_passes = 77; tq_lim.fall_max = 9;    // M27
        tq_lim.path = 2; tq_lim.ff_k = 220; tq_lim.ff_max = 16; tq_lim.ff_due = 0x5A5A;              // (ff_due: not saved)
        CHECK(regp_save(&a, 5702, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "5g: the law's record alone: %ld operations", ops);
        uint8_t n = 9;
        int p = trip_of(a.cur_session, &n);
        CHECK(p >= 0 && n == 0u, "5g: the page with the law's record alone (place %d, count %u)", p, n);
        if (p >= 0) {
            const uint8_t *pg = DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p));
            CHECK(!memcmp(pg + 140u, TQ_REC, TQ_LIM_RECORD_BYTES), "5g: page bytes 140 ... 189 are not the law's record");
            CHECK(!memcmp(pg + 128u, &foc_rel, sizeof(foc_rel)), "5g: page bytes 128 ... 139 are not the R record");
            int tail = 1;
            for (unsigned i = T_END; i < DIAG_PAGE_BYTES; i++) tail &= (pg[i] == 0xFF);
            CHECK(tail && pg[190] == T_FORM, "5g: page byte 190 not the form (%02x) or the bytes after the records not erased", pg[190]);
            CHECK(!memcmp(pg + 191u, &z_tq_grade, TQ_GRADE_RECORD_BYTES), "5g: page bytes 191 ... 202 are not the graded ramp-down's record");
            // every byte of the record is in the checksum: one changed byte (one bit cleared, as flash) fails the page
            uint8_t keep[DIAG_PAGE_BYTES];
            memcpy(keep, pg, sizeof(keep));
            unsigned caught = 0;
            for (unsigned i = 140u; i < T_END; i++) {     // (M28: and the form byte; M29: and 191 ... 199; M37: and 203 ... 232)
                uint8_t *b = &diag_host_low[DIAG_TRIP_ADDR((unsigned) p) - DIAG_LOW_BASE + i];
                uint8_t v = *b;
                *b = (uint8_t) (v ^ ((v & 0x01u) ? 0x01u : 0x80u));
                caught += (trip_of(a.cur_session, 0) < 0);
                *b = v;
            }
            CHECK(caught == T_END - 140u, "5g: %u of %u changed record bytes caught by the checksum", caught, T_END - 140u);
            CHECK(trip_of(a.cur_session, 0) == p, "5g: the page after the bytes were put back");
        }
        tq_lim.in_force = 70001;
        CHECK(regp_save(&a, 5703, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + 140u, "\x71\x11\x01\x00", 4),
              "5g: written again at the next save, in force 70001 (%ld operations)", ops);
        memset(&tq_lim, 0, sizeof(tq_lim));
        // M29 item 6: the graded ramp-down's record alone writes the page too (and not when nothing counted)
        CHECK(regp_save(&a, 5704, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M29): nothing counted, gain set: no trip page (%ld operations)", ops);
        z_tq_grade.ms_over = 3; z_tq_grade.over_max = 40; z_tq_grade.step_max = 386;
        CHECK(regp_save(&a, 5705, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + 191u, &z_tq_grade, TQ_GRADE_RECORD_BYTES),
              "5g (M29): the graded ramp-down's record alone: the page (%ld operations)", ops);
        memset(&z_tq_grade, 0, sizeof(z_tq_grade));
        // M30 (review m30a m10): the torque law's latch alone writes the page too, with the cause at byte 200
        CHECK(regp_save(&a, 5706, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M30): nothing counted, no latch: no trip page (%ld operations)", ops);
        z_tq_grade.tq_latch = 1u;
        CHECK(regp_save(&a, 5707, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0)))[200] == 1u
              && DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0)))[190] == T_FORM,
              "5g (M30): the latch alone: the page with byte 200 = 1 (%ld operations)", ops);
        memset(&z_tq_grade, 0, sizeof(z_tq_grade));
#if TQ_PED_REC
        // M37 commit 2: a demand after the cranks alone writes the page too (dem_still, dem_cad0), with the record at 203
        CHECK(regp_save(&a, 5708, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M37): nothing counted: no trip page (%ld operations)", ops);
        memset(&z_zz_ped, 0, sizeof(z_zz_ped)); z_zz_ped.passes = 999u; z_zz_ped.hold_max = 40u;
        CHECK(regp_save(&a, 5709, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M37): passes and a short hold only: no trip page (%ld operations)", ops);
        for (unsigned k = 0; k < 2u; k++) {
            memset(&z_zz_ped, 0, sizeof(z_zz_ped)); z_zz_ped.passes = 1000u + k;
            if (k == 0u) z_zz_ped.dem_still = 3u; else z_zz_ped.dem_cad0 = 2u;
            CHECK(regp_save(&a, 5710 + k, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
                  && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + 203u, &z_zz_ped, TQ_PED_RECORD_BYTES),
                  "5g (M37): %s alone: the page with the record at 203 (%ld operations)", k ? "dem_cad0" : "dem_still", ops);
        }
        memset(&z_zz_ped, 0, sizeof(z_zz_ped));
        printf("  M37 commit 2: the pedal leg's record at page byte 203 (M37 review M2: 32 bytes, form 0x36 - M42 image 2: 0x37), in the checksum to 234, bytes 235 ...\n"
               "  255 erased; the page written for a demand after the cranks alone (dem_still, dem_cad0), not for passes alone\n");
#endif
#if DIAG_L2H
        // M42 image 2: one would-fire count (any rule, either assist state) or one differing re-sync alone writes the page
        CHECK(regp_save(&a, 5720, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M42 H): nothing counted: no trip page (%ld operations)", ops);
        memset(&l2h_ram, 0, sizeof(l2h_ram)); l2h_ram.sh.hold = 1u; l2h_ram.sh.assist = 1u; l2h_ram.sh.prev_ticks = 77u;
        CHECK(regp_save(&a, 5721, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M42 H): the shadow's working bytes only: no trip page (%ld operations)", ops);
        for (unsigned k = 0; k < 7u; k++) {
            memset(&l2h_ram, 0, sizeof(l2h_ram));
            if (k < 6u) l2h_ram.sh.cnt[k / 2u][k % 2u] = (uint16_t) (1u + 0x100u * k); else l2h_ram.sh.resync_diff = 1u;
            uint8_t hb[L2H_RECORD_BYTES]; l2h_want(hb);
            CHECK(regp_save(&a, 5722 + k, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
                  && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + L2H_OFF, hb, L2H_RECORD_BYTES)
                  && DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0)))[190] == T_FORM,
                  "5g (M42 H): count %u alone: the page with the counters at %u (%ld operations)", k, L2H_OFF, ops);
        }
        memset(&l2h_ram, 0, sizeof(l2h_ram));
        printf("  M42 image 2: the hall cure's counters at page byte %u (14 bytes, form 0x%02X), in the checksum to %u, bytes %u ...\n"
               "  255 erased; the page written for any one count alone, not for the shadow's working bytes\n",
               L2H_OFF, T_FORM, T_END - 1u, T_END);
#endif
#if TQ_KSUM
        // M37 commit 3: a summed pass (n) or a settling pass alone writes the page too, with the sums at 203
        CHECK(regp_save(&a, 5708, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M37c3): nothing summed: no trip page (%ld operations)", ops);
        memset(&z_zz_ksum, 0, sizeof(z_zz_ksum)); z_zz_ksum.tgt = 77u; z_zz_ksum.wait = 50u;
        CHECK(regp_save(&a, 5709, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR,
              "5g (M37c3): the working bytes only: no trip page (%ld operations)", ops);
        for (unsigned k = 0; k < 2u; k++) {
            memset(&z_zz_ksum, 0, sizeof(z_zz_ksum));
            if (k == 0u) { z_zz_ksum.n = 1u; z_zz_ksum.s_in = 0x0102030405060708ull; z_zz_ksum.s_em = -5; } else z_zz_ksum.settle = 1u;
            CHECK(regp_save(&a, 5710 + k, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
                  && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + 203u, &z_zz_ksum, KSUM_RECORD_BYTES),
                  "5g (M37c3): %s alone: the page with the sums at 203 (%ld operations)", k ? "settle" : "n", ops);
        }
        memset(&z_zz_ksum, 0, sizeof(z_zz_ksum));
        printf("  M37 commit 3: the k sums at page byte 203 (48 bytes), form 0x35 (commit 4: the freeze byte at 251), in the\n"
               "  checksum to 251, bytes 252 ... 255 erased; the page written for a summed or a settling pass alone, not for the\n"
               "  working bytes alone\n");
#endif
        printf("  M26-M31b: the torque law's record at page byte 140 (50 bytes), its form byte 0x32 at 190, the graded ramp-down's\n"
               "  record at 191 (9 bytes), the law's latch at 200 and ms_above at 201, in the checksum (each byte changed is caught), bytes 203 ... 255\n"
               "  erased; the page written for the law's record alone, the graded record alone and the latch alone, at every save;\n"
               "  not when nothing counted\n");
    }
#endif
#if TQ_KSUM
    // ---- 5h. M37 commit 4: the freeze (ksum.h FREEZE; hub ruling 2026-12-08, the no-clear rule), on the real day
    {
        wipe();
        diag_save_t a;
        uint8_t keep1[DIAG_PAGE_BYTES], keep2[DIAG_PAGE_BYTES];
        memset(&foc_rel, 0, sizeof(foc_rel)); memset(&tq_lim, 0, sizeof(tq_lim)); memset(&z_tq_grade, 0, sizeof(z_tq_grade));
#define KS(nn, fr) do { memset(&z_zz_ksum, 0, sizeof(z_zz_ksum)); z_zz_ksum.n = (nn); z_zz_ksum.s_in = 1000ull * (nn); \
                        z_zz_ksum.s_em = 7 * (int64_t) (nn); z_zz_ksum.frozen = (fr); } while (0)
#define PG(s) DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of((s), 0)))
        // the ride to the hill: automatic saves only
        boot_t(&a); trips(0, 0); KS(100u, 0u); save_manual = 0;
        CHECK(regp_save(&a, 5801, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && PG(a.cur_session)[251] == 0u, "5h: the ride to the hill: its page, not frozen");
        uint32_t s0 = a.cur_session;
        // Part 1: an automatic save at a stop, then the display Save
        boot_t(&a); trips(0, 0); KS(1000u, 0u);
        CHECK(regp_save(&a, 5802, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && trip_of(s0, 0) >= 0 && PG(a.cur_session)[251] == 0u, "5h: Part 1's stop: its page on the free place, the ride to the hill kept");
        volatile uint32_t s1 = a.cur_session;     // (volatile: the power-loss loop below uses setjmp)
        int p1 = trip_of(s1, 0);
        KS(2000u, 1u); save_manual = 1;
        CHECK(regp_save(&a, 5803, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(s1, 0) == p1
              && PG(s1)[251] == 1u && !memcmp(PG(s1) + 203u, &z_zz_ksum, KSUM_RECORD_BYTES), "5h: Part 1's Save: its own place, frozen");
        memcpy(keep1, PG(s1), DIAG_PAGE_BYTES);
        // the Save pressed again (M37 delta review D1: the part is kept - written frozen and verified): no trip page
        // operation, the page byte-identical
        CHECK(z_zz_ksum.kept == 1u, "5h: Part 1's Save: not marked kept");
        CHECK(regp_save(&a, 5804, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR && trip_of(s1, 0) == p1
              && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES), "5h: a second Save in Part 1: no trip page operation (%ld), the page byte-identical", ops);
        memcpy(keep1, PG(s1), DIAG_PAGE_BYTES);
        // Part 2: automatic saves, then the display Save; the ride to the hill is replaced, Part 1 kept
        boot_t(&a); trips(0, 0); KS(3000u, 0u); save_manual = 0;
        CHECK(regp_save(&a, 5805, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(s0, 0) < 0
              && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES), "5h: Part 2's stop replaces the ride to the hill, Part 1 byte-identical");
        volatile uint32_t s2 = a.cur_session;
        KS(4000u, 1u); save_manual = 1;
        CHECK(regp_save(&a, 5806, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && PG(s2)[251] == 1u
              && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES), "5h: Part 2's Save: frozen, Part 1 byte-identical");
        memcpy(keep2, PG(s2), DIAG_PAGE_BYTES);
        // M37 delta review D1: the ride home in Part 2's OWN power-on (no power-cycle after the Save): trips, R and the law
        // counting, twenty standstills over 5 s - no trip page operation, both parts byte-identical; then power lost in
        // every operation of a further save - both parts intact. M37 delta review E1: these are AUTOMATIC saves (manual 0);
        // until E1 they ran with save_manual still 1 from Part 2's Save, so "automatic saves rewrite the kept page" passed
        save_manual = 0;
        for (unsigned j = 0; j < 20u; j++) {
            trips(j % 3u + 1u, 9000u + 100u * j); foc_rel.passes = 30u + j; tq_lim.in_force = 40u + j; z_tq_grade.ms_over = j;
            CHECK(save_manual == 0u && regp_save(&a, 5850 + j, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR
                  && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES) && !memcmp(PG(s2), keep2, DIAG_PAGE_BYTES),
                  "5h (D1): ride home without a power-cycle, save %u: a trip page operation (%ld operations) or a part changed", j, ops);
        }
        {
            static diag_save_t sl;
            for (volatile long loss = 0; loss < NPR; loss++) {
                sl = a;
                if (setjmp(power_lost) == 0) {
                    (void) regp_save(&sl, 5880, -1, loss, -1);
                    CHECK(0, "5h (D1): power was not lost (operation %ld)", loss);
                }
                CHECK(trip_of(s1, 0) >= 0 && trip_of(s2, 0) >= 0 && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES)
                      && !memcmp(PG(s2), keep2, DIAG_PAGE_BYTES), "5h (D1): power lost in operation %ld of a later save: a part changed", loss);
            }
        }
        z_tq_grade.ms_over = 0;
        // the ride home, a shop stop and more: three power-ons with riding (sums, trips, R and the law counting) and
        // standstills over 5 s (automatic saves), then a further automatic save - no trip page, both parts byte-identical
        save_manual = 0;
        for (unsigned k = 0; k < 3u; k++) {
            boot_t(&a); trips(k, 7000u); KS(5000u + k, 0u);
            foc_rel.passes = 10u + k; tq_lim.in_force = 20u + k; z_zz_ksum.settle = 3u;
            for (unsigned j = 0; j < 2u; j++)
                CHECK(regp_save(&a, 5810 + 2 * k + j, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR && trip_of(a.cur_session, 0) < 0
                      && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES) && !memcmp(PG(s2), keep2, DIAG_PAGE_BYTES),
                      "5h: ride home, power-on %u save %u: a trip page written (%ld operations) or a part changed", k, j, ops);
        }
        CHECK(regp_save(&a, 5820, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR
              && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES) && !memcmp(PG(s2), keep2, DIAG_PAGE_BYTES), "5h: the further automatic save");
        memset(&foc_rel, 0, sizeof(foc_rel)); memset(&tq_lim, 0, sizeof(tq_lim));
        // a display Save with both frozen: the older part (Part 1) is replaced, Part 2 kept
        boot_t(&a); trips(0, 0); KS(6000u, 1u); save_manual = 1;
        CHECK(regp_save(&a, 5821, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(s1, 0) < 0
              && trip_of(a.cur_session, 0) == p1 && PG(a.cur_session)[251] == 1u && !memcmp(PG(s2), keep2, DIAG_PAGE_BYTES),
              "5h: a Save with both parts frozen replaces the older (Part 1), Part 2 kept");
        // a forgotten Save: Part 1 frozen, Part 2 automatic only; the ride home replaces Part 2, Part 1 kept
        wipe();
        save_manual = 0;
        boot_t(&a); trips(0, 0); KS(1000u, 1u); save_manual = 1;
        CHECK(regp_save(&a, 5830, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "5h: forgotten Save: Part 1 saved");
        s1 = a.cur_session; memcpy(keep1, PG(s1), DIAG_PAGE_BYTES);
        boot_t(&a); trips(0, 0); KS(3000u, 0u); save_manual = 0;
        CHECK(regp_save(&a, 5831, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && PG(a.cur_session)[251] == 0u,
              "5h: forgotten Save: Part 2 by automatic saves only, not frozen");
        s2 = a.cur_session;
        boot_t(&a); trips(0, 0); KS(5000u, 0u);
        CHECK(regp_save(&a, 5832, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(s2, 0) < 0
              && trip_of(a.cur_session, 0) >= 0 && !memcmp(PG(s1), keep1, DIAG_PAGE_BYTES),
              "5h: forgotten Save: the ride home replaces Part 2 (the decoder says not frozen), Part 1 byte-identical");
        // a display Save whose trip page fails: not frozen in flash; the Save again writes it, frozen, on the same place
        wipe();
        boot_t(&a); trips(0, 0); KS(1000u, 1u); save_manual = 1;
        uint8_t r = regp_save(&a, 5840, NPR, -1, -1);
        CHECK(trip_of(a.cur_session, 0) < 0, "5h: the failed trip page is not valid (result %02X, %ld operations)", r, ops);
        CHECK(z_zz_ksum.kept == 0u, "5h: a failed trip page marked kept");
        CHECK(regp_save(&a, 5841, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && PG(a.cur_session)[251] == 1u, "5h: the Save again: the page, frozen");
        // M37 delta review D1: kept from here - a third save does no trip page operation
        memcpy(keep1, PG(a.cur_session), DIAG_PAGE_BYTES);
        CHECK(z_zz_ksum.kept == 1u && regp_save(&a, 5842, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR
              && !memcmp(PG(a.cur_session), keep1, DIAG_PAGE_BYTES), "5h (D1): after the retry the part is kept (%ld operations)", ops);
        // the wheel moved before the trip page: not written, not kept; the next save writes it
        wipe();
        boot_t(&a); trips(0, 0); KS(1000u, 1u); save_manual = 1;
        (void) regp_save(&a, 5843, -1, -1, NPR);
        CHECK(trip_of(a.cur_session, 0) < 0 && z_zz_ksum.kept == 0u, "5h (D2): the wheel moved before the trip page: written or kept (%ld operations)", ops);
        CHECK(regp_save(&a, 5844, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && PG(a.cur_session)[251] == 1u
              && z_zz_ksum.kept == 1u, "5h (D2): the Save again after the wheel moved: written frozen, kept");
        // M37 delta review D2: a Save with nothing summed and nothing settling still writes its page (frozen) and is kept
        wipe();
        boot_t(&a); trips(0, 0); KS(0u, 1u); save_manual = 1;
        CHECK(regp_save(&a, 5845, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(a.cur_session, 0) >= 0
              && PG(a.cur_session)[251] == 1u && z_zz_ksum.kept == 1u, "5h (D2): a Save with nothing summed: its page, frozen, kept (%ld operations)", ops);
        // a page of a LATER session than the running one counts as free, frozen or not (the ride records wiped while
        // the image is on the bike: the protection is gone): two frozen parts of sessions 4 and 5, the ride records
        // erased, the next power-on (session 1) writes its page over one of them
        wipe();
        save_manual = 0;
        for (unsigned k = 0; k < 3u; k++) { boot_t(&a); trips(0, 0); KS(100u, 0u); (void) regp_save(&a, 5846 + k, -1, -1, -1); }
        save_manual = 1;
        boot_t(&a); trips(0, 0); KS(1000u, 1u); (void) regp_save(&a, 5850, -1, -1, -1); s1 = a.cur_session;
        boot_t(&a); trips(0, 0); KS(2000u, 1u); (void) regp_save(&a, 5851, -1, -1, -1); s2 = a.cur_session;
        CHECK(PG(s1)[251] == 1u && PG(s2)[251] == 1u && s1 >= 2u, "5h: two frozen parts for the later-session case (sessions %u, %u)", (unsigned) s1, (unsigned) s2);
        memset(&diag_host_flash[DIAG_SUM_BASE - DIAG_FLASH_START], 0xFF, DIAG_SUM_PLACES * DIAG_RIDE_BYTES);      // the ride records erased
        save_manual = 0;
        boot_t(&a); trips(0, 0); KS(100u, 0u);
        CHECK(a.cur_session < s1 && regp_save(&a, 5852, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT
              && trip_of(a.cur_session, 0) >= 0 && ((trip_of(s1, 0) < 0) != (trip_of(s2, 0) < 0)),
              "5h: frozen pages of later sessions (%u, %u; running %u) count as free (%ld operations)", (unsigned) s1, (unsigned) s2,
              (unsigned) a.cur_session, ops);
#undef KS
#undef PG
        save_manual = 0;
        memset(&z_zz_ksum, 0, sizeof(z_zz_ksum));
        printf("  M37 commit 4: the freeze - the ride to the hill replaced, Part 1 and Part 2 frozen by their Saves (a second Save:\n"
               "  the same place and record), then three power-ons with riding and two automatic saves each and a further one: no\n"
               "  trip page, both parts byte-identical; a Save with both frozen replaces the older; a forgotten Save: that part\n"
               "  replaced by the ride home, the other kept; a failed trip page written frozen by the next Save\n"
               "  M37 delta review D1 / D2: a part written frozen and verified is KEPT - no more trip page operation in that\n"
               "  power-on (a second Save, twenty automatic saves of the ride home without a power-cycle, power lost in every\n"
               "  operation of a later save: both parts byte-identical); not kept after a failed page or a move before it (the\n"
               "  next save writes it); a Save with nothing summed writes its page; pages of later sessions count as free\n");
    }
#endif
        // ---- 5e. M25: the trip page written whole with the page routine (the block routine of this controller's ROM refuses
    // every odd 16-byte block: store_test.c's model, which made the M19g store fail as on the bike). One, eight and eleven
    // trips (the log wrapped), with a stale tail in RAM that the seal must overwrite; in reg-rel the release record copied
    // at the seal. The page in flash is byte for byte the expected image, and the block routine is never called
    {
        static const unsigned ntrips[3] = { 1u, 8u, 11u };
        long calls0 = blocks_calls;
        for (unsigned k = 0; k < 3u; k++) {
            wipe();
            diag_save_t a;
            boot_t(&a);
            trips(ntrips[k], 500u * k);
#if FOC_REL_ON
            foc_rel.r_q8_8 = (int16_t) -(100 + (int) k); foc_rel.flags = 0x41; foc_rel.hold_passes = 7;
            foc_rel.r_min = (int16_t) -(1500 + (int) k); foc_rel.passes = 250u + k; foc_rel.events = 2u; foc_rel.gave_up_min = 1;
            foc_rel.gave_up_time = 1; foc_rel.left_zone = (uint8_t) k;
#endif
#if TQ_LIM_ON
            for (unsigned i = 0; i < sizeof(tq_lim); i++) ((uint8_t *) &tq_lim)[i] = (uint8_t) (0x31u + 7u * i + k);
            tq_lim.in_force = 0;                                    // (with trips the page goes whatever the law counted)
#if TQ_PED_REC
            for (unsigned i = 0; i < sizeof(z_zz_ped); i++) ((uint8_t *) &z_zz_ped)[i] = (uint8_t) (0x5Bu + 11u * i + k);
            z_zz_ped.dem_still = 0; z_zz_ped.dem_cad0 = 0;
#endif
#if DIAG_L2H
            for (unsigned i = 0; i < sizeof(l2h_ram); i++) ((uint8_t *) &l2h_ram)[i] = (uint8_t) (0x17u + 5u * i + k);
#endif
#if TQ_KSUM
            for (unsigned i = 0; i < sizeof(z_zz_ksum); i++) ((uint8_t *) &z_zz_ksum)[i] = (uint8_t) (0x6Du + 13u * i + k);
            z_zz_ksum.n = 0; z_zz_ksum.settle = 0;
            z_zz_ksum.frozen = (uint8_t) (k & 1u);              // M37 commit 4: the freeze byte, 0 and 1
            z_zz_ksum.kept = 0u;                                // M37 delta review D1: not yet written in this power-on
#endif
#endif
            uint8_t r = regp_save(&a, 5501u + k, -1, -1, -1);
            uint8_t n = 0;
            int p = trip_of(a.cur_session, &n);
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && p >= 0 && n == (uint8_t) ntrips[k] && a.trip_saves == 1u,
                  "5e: %u trips: result %02X, %ld operations, place %d, count %u", ntrips[k], r, ops, p, n);
            if (p < 0) continue;
            uint8_t want[DIAG_PAGE_BYTES];
            memcpy(want, &trip_log, TRIP_LOG_BYTES);                       // the sealed log (magic, session, gen, crc)
            memset(want + TRIP_LOG_BYTES, 0xFF, DIAG_PAGE_BYTES - TRIP_LOG_BYTES);
#if FOC_REL_ON
            memcpy(want + DIAG_TRIP_REL_OFFSET, &foc_rel, sizeof(foc_rel));
#endif
#if TQ_LIM_ON
            memcpy(want + 140u, TQ_REC, TQ_LIM_RECORD_BYTES);
            want[190] = T_FORM;                                                 // M31b: the record's form (M37: 0x33 with the pedal record)
            memcpy(want + 191u, &z_tq_grade, TQ_GRADE_RECORD_BYTES);           // M29: the graded ramp-down's record
#if TQ_PED_REC
            memcpy(want + 203u, &z_zz_ped, TQ_PED_RECORD_BYTES);             // M37 commit 2: the pedal leg's record
#endif
#if DIAG_L2H
            l2h_want(want + L2H_OFF);                                          // M42 image 2: the hall cure's counters
#endif
#if TQ_KSUM
            memcpy(want + 203u, &z_zz_ksum, KSUM_RECORD_BYTES);              // M37 commit 3: the k sums (not the working bytes)
            want[251] = z_zz_ksum.frozen;                                    // M37 commit 4: the freeze byte
#endif
#endif
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)), want, DIAG_PAGE_BYTES), "5e: %u trips: the page is not the expected image", ntrips[k]);
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)), trip_page_ram.w, DIAG_PAGE_BYTES), "5e: %u trips: the page is not the RAM image", ntrips[k]);
            uint32_t w[3]; memcpy(w, DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)), sizeof(w));
            CHECK(w[0] == TRIP_LOG_MAGIC && w[1] == a.cur_session && w[2] == a.next_gen - 1u, "5e: %u trips: magic / session / gen", ntrips[k]);
        }
        CHECK(blocks_calls == calls0, "5e: the block routine was called %ld times", blocks_calls - calls0);
#if FOC_REL_ON
        memset(&foc_rel, 0, sizeof(foc_rel));
#endif
#if TQ_LIM_ON
        memset(&tq_lim, 0, sizeof(tq_lim));
#endif
#if TQ_PED_REC
        memset(&z_zz_ped, 0, sizeof(z_zz_ped));
#endif
#if DIAG_L2H
        memset(&l2h_ram, 0, sizeof(l2h_ram));
#endif
#if TQ_KSUM
        memset(&z_zz_ksum, 0, sizeof(z_zz_ksum));
#endif
        printf("  M25: the trip page written whole (one page operation) with 1, 8 and 11 trips%s: byte for byte the RAM image (log,\n"
               "  then erased bytes), a stale tail in RAM overwritten at the seal; the block routine never called\n",
               FOC_REL_ON ? " and the release record copied at the seal" : "");
    }
    // ---- 5f. M25 review m1: a trip counted after the store's last count check but before the page operation masks the
    // interrupts goes into flash with a stale checksum. The save must not count that page as written (trip_done 0), so
    // the next save writes it again, valid, with the new count
    {
        wipe();
        diag_save_t a;
        boot_t(&a);
        trips(3, 0);
        hook_fired = 0;
        page_hook = hook_trip_on_trip_page;
        uint8_t r = regp_save(&a, 5601u, -1, -1, -1);
        page_hook = 0;
        uint8_t n = 0;
        CHECK(hook_fired == 1 && (r & DIAG_SAVE_DONE) && ops == NPT, "5f: result %02X, %ld operations, hook %d", r, ops, hook_fired);
        CHECK(a.trip_done == 0u && a.trip_saves == 0u, "5f: the stale page counted as written: trip_done %u, trip_saves %u", a.trip_done, a.trip_saves);
        CHECK(trip_of(a.cur_session, &n) < 0, "5f: the page with the stale checksum reads as valid (count %u)", n);
        r = regp_save(&a, 5602u, -1, -1, -1);
        int p = trip_of(a.cur_session, &n);
        CHECK((r & DIAG_SAVE_DONE) && ops == NPT && p >= 0 && n == 4u && a.trip_done == 4u && a.trip_saves == 1u,
              "5f: the next save: result %02X, %ld operations, place %d, count %u, trip_done %u", r, ops, p, n, a.trip_done);
        printf("  M25 review m1: a trip between the last count check and the page: that page is not counted as written; the next\n"
               "  save writes it again, valid, with 4 trips\n");
    }
    // ---- 5b. (hub, 2026-12-05) a page only with trips, and only with a count not yet in flash: three power-ons with trips /
    // none / trips - the first one's page survives the second; and the same count again is not written twice
    {
        wipe();
        diag_save_t a, b, c;
        boot_t(&a); trips(4, 0);
        CHECK(regp_save(&a, 5001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "5b: power-on 1 (trips): %ld operations", ops);
        CHECK(regp_save(&a, 5002, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR && a.trip_saves == 1u,
              "5b: power-on 1, a save with no new trip: %ld operations (no trip page)", ops);
        boot_t(&b); trips(0, 0);
        for (int k = 0; k < 3; k++)
            CHECK(regp_save(&b, 5101 + (uint32_t) k, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR && b.trip_saves == 0u,
                  "5b: power-on 2 (no trips) save %d: %ld operations", k, ops);
        uint8_t n = 0;
        CHECK(trip_of(a.cur_session, &n) >= 0 && n == 4u && trip_of(b.cur_session, 0) < 0, "5b: after the power-on without trips the first one's page is gone");
        boot_t(&c); trips(2, 0);
        CHECK(regp_save(&c, 5201, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT, "5b: power-on 3 (trips)");
        CHECK(trip_of(a.cur_session, &n) >= 0 && n == 4u && trip_of(c.cur_session, &n) >= 0 && n == 2u, "5b: the pages of power-ons 1 and 3 are not both kept");
        // the page operation fails: the same count is written again at the next save (M25: the save before's page stays meanwhile)
        trips(3, 0);
        CHECK(regp_save(&c, 5202, NPR, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(c.cur_session, &n) >= 0 && n == 2u && c.trip_done == 0u,
              "5b: page operation failed");
        CHECK(regp_save(&c, 5203, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(c.cur_session, &n) >= 0 && n == 3u,
              "5b: the same count after a failed write is written again: %ld operations", ops);
        // the bike moves before the page operation: nothing touched, written at the next save
        trips(5, 0);
        CHECK(regp_save(&c, 5204, -1, -1, NPR) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(c.cur_session, &n) >= 0 && n == 3u, "5b: moved before the page operation");
        CHECK(regp_save(&c, 5205, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(c.cur_session, &n) >= 0 && n == 5u, "5b: written after the move");
        printf("  (hub) a trip page only with trips and only for a count not yet in flash: power-ons with trips / none / trips keep the\n"
               "  first and the third's pages (the one without trips writes none: %ld operations per save); a save with no new trip writes\n"
               "  none; after a failed page operation or a move before it the same power-on's next save writes it\n", (long) NPR);
    }

    // ---- 5c. (critique 4 / 5) a torn page and a stale page do not take the place of a good one
    {
        // power lost in the BLOCKS of power-on 2's first trip page so that its first block (magic, session) is there and
        // the rest is not: the next power-on must replace that torn page, not power-on 1's good one
        wipe();
        diag_save_t a, b, c;
        boot_t(&a); trips(4, 0);
        CHECK(regp_save(&a, 6001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "5c: power-on 1");
        boot_t(&b); trips(2, 0);
        CHECK(regp_save(&b, 6002, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "5c: power-on 2");
        int pb = trip_of(b.cur_session, 0);
        CHECK(pb >= 0, "5c: power-on 2's page");
        uint8_t *pg = &diag_host_low[DIAG_TRIP_ADDR((unsigned) pb) - DIAG_LOW_BASE];
        memset(pg + 16, 0xFF, TRIP_LOG_BYTES - 16u);        // blocks 1-7 never written: torn
        CHECK(trip_of(b.cur_session, 0) < 0 && trip_of(a.cur_session, 0) >= 0, "5c: the torn page reads as invalid");
        boot_t(&c); trips(3, 0);
        CHECK(regp_save(&c, 6003, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && c.trip_place == pb, "5c: place %u, not the torn one %d", c.trip_place, pb);
        uint8_t n = 0;
        CHECK(trip_of(a.cur_session, &n) >= 0 && n == 4u && trip_of(c.cur_session, &n) >= 0 && n == 3u, "5c: power-on 1's good page lost to a torn one");
        // a stale page with a session AFTER the running one (the record places were wiped, the low pages were not): it
        // counts as no page, so both places keep rotating
        wipe();
        diag_save_t d;
        boot_t(&d); trips(1, 0);
        CHECK(regp_save(&d, 6101, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "5c: stale: the first save");
        uint8_t *p0 = &diag_host_low[DIAG_TRIP_ADDR(0u) - DIAG_LOW_BASE];
        CHECK(d.trip_place == 0, "5c: stale: the first page in place 0");
        memcpy(diag_host_low + 256, p0, 256);               // a copy in place 1 ...
        uint32_t big = 900u; memcpy(diag_host_low + 256 + 4, &big, 4);     // ... of session 900
        uint16_t crc = diag_page_crc(diag_host_low + 256, DIAG_TRIP_CRC_OFFSET, TRIP_LOG_BYTES);
        diag_host_low[256 + 14] = (uint8_t) crc; diag_host_low[256 + 15] = (uint8_t) (crc >> 8);
        for (int k = 0; k < 3; k++) {
            diag_save_t e; boot_t(&e); trips(2u + (unsigned) k, 0);
            CHECK(regp_save(&e, 6102 + (uint32_t) k, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && e.trip_place == (uint8_t) ((k + 1) & 1),
                  "5c: stale session 900: power-on %d went to place %u", k, e.trip_place);
        }
        printf("  (critique) a torn trip page (magic and session there, the rest not) and a page of a session after the running one\n"
               "  count as no page: the next power-on replaces them, never the good page of the power-on before; both places rotate\n");
    }

    // ---- 6. for decode.py: a power-on with the scripted log, and the power-on before with 5 trips; then one without trips
    wipe();
    boot_t(&s0);
    trips(5, 0);
    CHECK(regp_save(&s0, 4001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "decode: power-on 1");
    boot_t(&s1);
    trip_log = scripted;
#if FOC_REL_ON
    // M22: a release record for the decoder's check (Makefile): -10 deg deepest, 2.0 s, 2 events, 1 give-up by time, 1 left
    memset(&foc_rel, 0, sizeof(foc_rel));
    foc_rel.r_min = -1820; foc_rel.passes = 400; foc_rel.events = 2; foc_rel.gave_up_time = 1; foc_rel.left_zone = 1;
#if TQ_LIM_ON
    memset(&tq_lim, 0, sizeof(tq_lim));             // M26: the torque law's record for decode.py's check (Makefile)
    tq_lim.in_force = 2400; tq_lim.bind = 600; tq_lim.down = 200; tq_lim.over_0 = 900; tq_lim.thr_on = 333; tq_lim.thr_dem = 128; tq_lim.over_2 = 45;    // M28
    tq_lim.q_max = 7616; tq_lim.q_max_erps = 87; tq_lim.thr_rise = 4; tq_lim.stale = 3; tq_lim.thr_half = 96; tq_lim.start2 = 18;
    tq_lim.trips_bind = 1; tq_lim.trips_in = 2; tq_lim.level_used = 700;
    tq_lim.acted = 12345; tq_lim.ff_taken = 25600; tq_lim.ff_passes = 42; tq_lim.fall_max = 6;     // M27
    tq_lim.path = 2; tq_lim.ff_k = 220; tq_lim.ff_max = 16;
    memset(&z_tq_grade, 0, sizeof(z_tq_grade));     // M29: the graded ramp-down's record
    z_tq_grade.ms_over = 1234; z_tq_grade.over_max = 37; z_tq_grade.step_max = 540; z_tq_grade.gain = 16; z_tq_grade.tq_latch = 1;     // M30: the latch (a trip after a binding pass)
    z_tq_grade.ms_above = 321;                       // M31b: ms over the limit above the base speed
#if TQ_PED_REC
    memset(&z_zz_ped, 0, sizeof(z_zz_ped));         // M37 commit 2: the pedal leg's record for decode.py's check (Makefile)
    z_zz_ped.passes = 360000u; z_zz_ped.ped_in = 2000u; z_zz_ped.ped_down = 40u; z_zz_ped.ped_bind = 300u; z_zz_ped.dq_over = 7u;
    z_zz_ped.dq_max_lo = -12; z_zz_ped.dq_max_hi = 133; z_zz_ped.dem_still = 9u; z_zz_ped.dem_cad0 = 4u; z_zz_ped.hold_max = 1875u;
    z_zz_ped.free_still = 5000u;                     // M37 review M2: the chances (25 s)
    z_zz_ped.from_rest = 0xEEu;                      // (working byte: not saved)
#endif
#if DIAG_L2H
    memset(&l2h_ram, 0, sizeof(l2h_ram));           // M42 image 2: known counts for decode.py's check (Makefile)
    for (unsigned r = 0; r < 3u; r++) for (unsigned a2 = 0; a2 < 2u; a2++) l2h_ram.sh.cnt[r][a2] = (uint16_t) (100u + 10u * r + a2);
    l2h_ram.sh.cnt[2][1] = 65535u;                   // (a count at its stop)
    l2h_ram.sh.resync_diff = 5u; l2h_ram.sh.hold = 1u; l2h_ram.sh.prev_ticks = 0xEEEEu;     // (working bytes: not saved)
#endif
#if TQ_KSUM
    memset(&z_zz_ksum, 0, sizeof(z_zz_ksum));       // M37 commit 3: the k sums for decode.py's check (Makefile)
    z_zz_ksum.s_in = 1234567890123ull; z_zz_ksum.s_em = 98765432101ll; z_zz_ksum.s_cu = 5555555555555ull; z_zz_ksum.s_rel = -4321ll;
    z_zz_ksum.n = 36000u; z_zz_ksum.batt = 3600000u; z_zz_ksum.erps = 5400000u; z_zz_ksum.settle = 777u;
    z_zz_ksum.tgt = 0xEEu; z_zz_ksum.wait = 0xEEu;   // (working bytes: not saved)
    z_zz_ksum.frozen = 1u;                           // M37 commit 4: a part ended by a display Save (page byte 251)
#endif
#endif
#endif
    CHECK(regp_save(&s1, 4002, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "decode: power-on 2");
#if TQ_LIM_ON
    memset(&tq_lim, 0, sizeof(tq_lim));             // (a new power-on: the law's record starts at 0)
    memset(&z_tq_grade, 0, sizeof(z_tq_grade));
#if TQ_PED_REC
    memset(&z_zz_ped, 0, sizeof(z_zz_ped));
#endif
#if DIAG_L2H
    memset(&l2h_ram, 0, sizeof(l2h_ram));
#endif
#if TQ_KSUM
    memset(&z_zz_ksum, 0, sizeof(z_zz_ksum));
#endif
#endif
    diag_save_t s2;
    boot_t(&s2); trips(0, 0);
    CHECK(regp_save(&s2, 4003, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR, "decode: power-on 3, no trips");
    {
        FILE *f = fopen("region_trip.bin", "wb"); if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
        f = fopen("low_trip.bin", "wb"); if (f) { fwrite(diag_host_low, 1, sizeof(diag_host_low), f); fclose(f); }
        // (critique 2) the same with the blank pages as the XMC1 may read erased flash: 0x00
        static uint8_t z[sizeof(diag_host_low)];
        memcpy(z, diag_host_low, sizeof(z));
        for (unsigned p = 0; p < 4u; p++) {
            int blank = 1;
            for (unsigned i = 0; i < 256u; i++) blank &= (z[256u * p + i] == 0xFF);
            if (blank) memset(z + 256u * p, 0, 256);
        }
        f = fopen("low_trip0.bin", "wb"); if (f) { fwrite(z, 1, sizeof(z), f); fclose(f); }
    }
    regp_build = 149;
}
