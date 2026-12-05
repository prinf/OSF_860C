// The reg image's store (hub task M18, task 4): included by store_test.c when it is compiled with
// -DDIAG_REG_VARIANT=1. The extension page always in extension place 0, the Id regulator's page (foc_page.h) in
// place 1, one page operation each after the record. M19g: the regulator's page in one of THREE places (extension
// place 1 and two pages below the region), the trip page in one of two (test_low below).
#include "../../foc_page.h"
#include "../../trip_log.h"
#include <math.h>
trip_log_t trip_log;
#if FOC_REL_ON
#define FOC_REL_DECL_ONLY
#include "../../foc_rel.h"
foc_rel_t foc_rel __attribute__((aligned(4)));     // M22: the release regime (systick.c in the image)
#endif
static void wipe(void)
{
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    memset(diag_host_low, 0xFF, sizeof(diag_host_low));
}
static uint8_t snap_low[sizeof(diag_host_low)];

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

// ===================================================================================================================
// M19g: the trip log (trip_log.h, the image's own pack / add) and its page below the region (diag_store.h)
#if FOC_REL_ON
#define NPT (NPR + 3)           // reg-rel (M22): ... (erase, 8 blocks, the release regime's 9th block)
#else
#define NPT (NPR + 2)           // operations of one save with the regulator page and the trip page (erase, blocks)
#endif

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
    for (unsigned i = 132u; i < 140u; i++) crc16_real(DIAG_FLASH_PTR(DIAG_TRIP_ADDR(p))[i], &c);         // M22: continued over the R record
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
    sv->trip = (uint32_t *) (void *) &trip_log;
#if FOC_REL_ON
    memset(&foc_rel, 0, sizeof(foc_rel));       // M22: RAM (.bss) - 0 at every power-on
#endif
}
// a power-on's trip log: n trips (the RAM is cleared at power-on)
static void trips(unsigned n, uint32_t base)
{
    memset(&trip_log, 0, sizeof(trip_log));
    for (unsigned i = 0; i < n; i++) {
        trip_log_pack(trip_log_next(&trip_log), base + 1000u * i, (300u + i) | (200u << 10) | (60u << 18), 0, 1000u, 40u + i, 50u, 400u, 0x08, 1, 2, 0);
    }
}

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
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p)) + TRIP_LOG_BYTES, &foc_rel, sizeof(foc_rel))
                  && DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p))[TRIP_LOG_BYTES + 16u] == 0xFF, "M22: the 9th block is not foc_rel, or the rest not erased");
#else
            CHECK(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) p))[TRIP_LOG_BYTES] == 0xFF, "the rest of the trip page is not left erased");
#endif
            if (b >= 1) CHECK(trip_of(sess[b - 1], &n) >= 0 && n == 3u * (uint32_t) (b - 1) + 2u, "power-on %d: the power-on before's trip page is gone", b);
            if (b >= 2) CHECK(trip_of(sess[b - 2], 0) < 0, "power-on %d: the trip page of two power-ons before is still there", b);
            CHECK(regp_of(sv.cur_session, 0) >= 0, "power-on %d: no regulator page", b);
        }
    }
    printf("  four power-ons of two saves with the trip page: %ld operations per save (record %ld, extension, regulator, trip erase, trip\n"
           "  blocks); the trip page goes to places 0, 1, 0, 1 - every save of a power-on to its own place, the power-on before's is kept,\n"
           "  the oldest is replaced; the page is the RAM log with the record's session and number, its last 128 bytes left erased\n", (long) NPT, (long) NP);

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
              && newest_of(after.cur_session) == 3004u && regp_of(after.cur_session, 0) >= 0, "operation %ld: the save after the power loss", loss);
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
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && sv.phase == 0 && newest_of(sv.cur_session) == 3005u && regp_of(sv.cur_session, 0) >= 0,
                  "mode %d at %ld: the record's result %02X", mode, at, r);
            CHECK(trip_of(s0.cur_session, &n) >= 0 && n == 5u, "mode %d at %ld: the power-on before's trip page", mode, at);
            if (at == NPR) CHECK(trip_of(sv.cur_session, &n) >= 0 && n == 2u && ops == NPR + ((mode == 0) ? 1 : 0), "mode %d: erase not done: save 1's page should stay (%ld ops)", mode, ops);
            else CHECK(trip_of(sv.cur_session, 0) < 0 && sv.trip_saves == 1u, "mode %d: blocks not written: the place reads as no page", mode);
            diag_save_t nx = sv;
            trips(7, 0);
            CHECK(regp_save(&nx, 3006, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(nx.cur_session, &n) >= 0 && n == 7u
                  && trip_of(s0.cur_session, 0) >= 0, "mode %d at %ld: the save after it", mode, at);
            cases4++;
        }
    }
    printf("  the trip page's erase or blocks failing, or the bike moving before either (%ld cases): the record and the regulator page\n"
           "  of that save are valid, the power-on before's trip page stays; erase not done: the session's page of the save before\n"
           "  stays; blocks not written: the place reads as no page; the next save writes it\n", cases4);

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
            if (!added && (sv.step == 2u * DIAG_SUM_PAGES + 8u)) {
                trip_log_pack(trip_log_next(&trip_log), 77, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0); added = 1;
            }
            uint8_t r = diag_save_run(&sv, now_ms, 1, &ride, &hdr, buf);
            now_ms += 7;
            if (r & DIAG_SAVE_DONE) break;
        }
        uint8_t n = 0;
        CHECK(added && trip_of(sv.cur_session, &n) >= 0 && n == 4u && ops == NPT + 1, "a trip after the seal: added %d, count %u, %ld operations", added, n, ops);
        printf("  a trip counted between the seal and the blocks: sealed again, the page checks with 4 trips (%ld operations: one erase more)\n", ops);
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
        // the 9th block fails: the page's checksum fails, it counts as none; the next save writes it whole
        foc_rel.passes = 301;
        CHECK(regp_save(&a, 5304, NPT - 1, -1, -1) & DIAG_SAVE_DONE, "5d: a save with the 9th block failing");
        CHECK(trip_of(a.cur_session, 0) < 0, "5d: a page without its 9th block does not count");
        CHECK(regp_save(&a, 5305, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(a.cur_session, 0) >= 0
              && !memcmp(DIAG_FLASH_PTR(DIAG_TRIP_ADDR((unsigned) trip_of(a.cur_session, 0))) + DIAG_TRIP_REL_OFFSET + 6u, "\x2d\x01", 2),
              "5d: written again at the next save, passes 301");
        // a record byte changed in flash after the write (a torn 9th block): the checksum catches it
        p = trip_of(a.cur_session, 0);
        if (p >= 0) {
            diag_host_low[DIAG_TRIP_ADDR((unsigned) p) - DIAG_LOW_BASE + DIAG_TRIP_REC_OFFSET + 2u] &= 0x0F;     // (passes low byte 0x2D -> 0x0D)
            CHECK(trip_of(a.cur_session, 0) < 0, "5d: a changed record byte fails the page's checksum");
        }
        memset(&foc_rel, 0, sizeof(foc_rel));
        printf("  M22: the release record goes with the trip page (9th block, own pass, in the checksum); written with R passes alone\n");
    }
#endif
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
        // the blocks fail: the same count is written again at the next save (the place was erased)
        trips(3, 0);
        CHECK(regp_save(&c, 5202, NPR + 1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(c.cur_session, 0) < 0 && c.trip_done == 0u, "5b: blocks failed");
        CHECK(regp_save(&c, 5203, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(c.cur_session, &n) >= 0 && n == 3u,
              "5b: the same count after a failed write is written again: %ld operations", ops);
        // the bike moves before the erase: nothing touched, written at the next save
        trips(5, 0);
        CHECK(regp_save(&c, 5204, -1, -1, NPR) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && trip_of(c.cur_session, &n) >= 0 && n == 3u, "5b: moved before the erase");
        CHECK(regp_save(&c, 5205, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NPT && trip_of(c.cur_session, &n) >= 0 && n == 5u, "5b: written after the move");
        printf("  (hub) a trip page only with trips and only for a count not yet in flash: power-ons with trips / none / trips keep the\n"
               "  first and the third's pages (the one without trips writes none: %ld operations per save); a save with no new trip writes\n"
               "  none; after a failed block write or a move before the erase the same power-on's next save writes it\n", (long) NPR);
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
#endif
    CHECK(regp_save(&s1, 4002, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "decode: power-on 2");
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
