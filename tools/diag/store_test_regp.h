// The reg image's store (hub task M18, task 4): included by store_test.c when it is compiled with
// -DDIAG_REG_VARIANT=1. The extension page always in extension place 0, the Id regulator's page (foc_page.h) in
// place 1, one page operation each after the record.
#include "../../foc_page.h"

static diag_ext_t ext;
static foc_page_t regp;
#define NPR (NP + 2)            // page operations of one save with both pages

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
static uint8_t regp_save(diag_save_t *sv, uint32_t marker, long fail, long loss, long still_until)
{
    memset(&ride, 0, sizeof(ride));
    ride.passes_on = marker;
    ride.build_id = 149;
    memset(&ext, 0, sizeof(ext));
    ext.cell[0][0].n = marker;
    ext.cell[0][0].erps_sum = 240u * marker;
    memset(&regp, 0, sizeof(regp));
    regp.type = FOC_PAGE_TYPE; regp.build_id = 149;
    regp.passes = 2u * marker; regp.passes_armed = marker; regp.passes_acting = marker; regp.entries = 3; regp.exits[3] = 2; regp.holds[9] = 77;
    regp.cell[1][0].n = marker; regp.cell[1][0].angle_sum = -(int32_t) (300u * marker); regp.angle_min = -728; regp.angle_max = 90;
    arm(fail, loss);
    diag_save_start(sv, 1, 0, 0, 0, now_ms);
    return run_save(sv, still_until);
}
static void boot(diag_save_t *sv)
{
    diag_save_scan(sv);
    sv->ext = &ext;
    sv->regp = (uint32_t *) (void *) &regp;
}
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

static void test_regp(void)
{
    static uint8_t snap[sizeof(diag_host_flash)];
    // ---- 1. a controller that ran a trim image: extension pages of two earlier power-ons in both places; three power-ons of three saves
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    old_ext_page(0, 0, 0, 0);       // (made valid below)
    old_ext_page(0, 41, 400, 5001);
    old_ext_page(1, 42, 401, 5002);
    for (int b = 0; b < 3; b++) {
        diag_save_t sv;
        boot(&sv);
        for (uint32_t k = 1; k <= 3; k++) {
            uint32_t marker = 1000u * (uint32_t) (b + 1) + k, session = 0, gen = 0, m = 0;
            int erased_first = (b == 0) && (k == 1);
            uint8_t r = regp_save(&sv, marker, -1, -1, -1);
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPR + (erased_first ? 1 : 0), "power-on %d save %u: result %02X, %ld page operations", b, k, r, ops);
            CHECK(newest_of(sv.cur_session) == marker, "power-on %d save %u: the record", b, k);
            CHECK(page_in_flash(0, &session, &gen, &m) == 'X' && m == marker && session == sv.cur_session && gen == sv.next_gen - 1u, "power-on %d save %u: extension page not in place 0 with the record's numbers", b, k);
            CHECK(page_in_flash(1, &session, &gen, &m) == 'R' && m == marker && session == sv.cur_session && gen == sv.next_gen - 1u, "power-on %d save %u: regulator page not in place 1 with the record's numbers", b, k);
            foc_page_t g;
            memcpy(&g, DIAG_FLASH_PTR(DIAG_EXT_ADDR(1)), sizeof(g));
            CHECK(g.type == FOC_PAGE_TYPE && g.build_id == 149 && g.holds[9] == 77 && g.cell[1][0].angle_sum == -(int32_t) (300u * marker), "power-on %d save %u: the regulator page's content", b, k);
            CHECK(sv.ext_saves == k && sv.regp_saves == k && sv.ext_place == 0, "saves counted: %u %u", sv.ext_saves, sv.regp_saves);
            check_types("plain save", -1);
        }
    }
    { FILE *f = fopen("region_regp.bin", "wb"); if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); } }
    printf("regulator page (reg image): on a flash with extension pages of earlier power-ons in BOTH places, 3 power-ons of 3 saves:\n"
           "  every save writes the record, then the extension page to place 0, then the regulator page to place 1 (2 page operations after\n"
           "  the record's %ld); both carry the record's session and number; the very first save erases the old extension page at place 1\n"
           "  before the record (1 operation more, once)\n", NP);

    // ---- 2. power lost in EVERY page operation of the first save of a power-on, over old extension pages whose session and
    // number are exactly those the new record will get (a controller whose records were lost but whose pages stayed)
    long cases = 0, kept_old = 0, got_new = 0;
    for (int variant = 0; variant < 2; variant++) {         // 0: old pages with colliding numbers; 1: a reg image's own pages of the power-on before
        memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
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
        diag_save_t probe;
        boot(&probe);
        long total = NPR + ((variant == 0) ? 1 : 0);
        static long loss;
        static uint32_t before_session;
        for (loss = 0; loss < total; loss++) {
            memcpy(diag_host_flash, snap, sizeof(snap));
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
                CHECK(page_in_flash(1, 0, 0, 0) == 0, "power lost in the regulator page: it reads as valid");
            }
            // the next power-on saves, and everything is whole
            uint32_t session = 0, gen = 0, m = 0;
            CHECK(regp_save(&after, 6300, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && newest_of(after.cur_session) == 6300
                  && page_in_flash(0, &session, &gen, &m) == 'X' && m == 6300 && page_in_flash(1, &session, &gen, &m) == 'R' && m == 6300 && session == after.cur_session,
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
            memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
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
        memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
        diag_save_t s2;
        boot(&s2);
        CHECK(regp_save(&s2, 7001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "stale page: the first save");
        CHECK(regp_save(&s2, 7002, -1, -1, NP + 1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "stale page: the second save");
        FILE *f = fopen("region_regp_stale.bin", "wb");
        if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
    }
    // the bike moves before the erase of the old extension page: nothing is touched
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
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
