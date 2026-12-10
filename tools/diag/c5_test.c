// SPDX-License-Identifier: GPL-3.0-only
// c5_test.c - C5 (next-base generation): the ride record's save in passes of at most one page's checksum or compare
// (DIAG_SAVE_SLICE). The real diag_store.c in 501's configuration, built twice by c5_run.py: DIAG_SAVE_SLICE 0 (477's
// machine) and 1. Each prints a transcript; c5_run.py compares them line by line ("pass" lines apart).
// 1. Every pick case: each regulator place x each trip place in one of 7 states, the whole save: the flash afterwards,
//    the fields, the result. The bike moving after page operation k and staying; page operation k failing.
// 2. SLICE 1 only: in no pass more than 256 B of checksum and compare, and none in a pass with a page operation; the
//    bike moving at EVERY pass; a trip added at every pass; power lost after every pass; the ride record "ticked"
//    between the passes unless the save holds it. After each: the record in flash checks, a trip page in flash is the
//    old one or checks.
// The control: SLICE 0 must exceed the 256 B.
#include <stdio.h>
#include <string.h>
static long bytes;                                  // of checksum and compare in this pass
int c5_memcmp(const void *a, const void *b, size_t n) { bytes += (long) n; return __builtin_memcmp(a, b, n); }
#include "diag_store.h"
#define crc16 crc16_real
#include "crc16_extract.inc"
#undef crc16
void crc16(uint8_t d, uint16_t *crc) { bytes++; crc16_real(d, crc); }
#include "foc_page.h"
#include "trip_log.h"
#define FOC_REL_DECL_ONLY
#include "foc_rel.h"
foc_rel_t foc_rel;
#define TQ_LIM_DECL_ONLY
#include "tq_lim.h"
tq_lim_t tq_lim;
tq_grade_t z_tq_grade;
tq_ped_t z_zz_ped;
volatile uint16_t start_safe_n = 0x0201u;
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }
uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START];
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE];
static long ops, fail_at, wrong_at = -1, fails;
static uint8_t *fp(uint32_t a) { return (a < DIAG_FLASH_START) ? &diag_host_low[a - DIAG_LOW_BASE] : &diag_host_flash[a - DIAG_FLASH_START]; }
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    ops++;
    if (ops == fail_at) return false;
    if (src) memcpy(fp(addr), src, DIAG_PAGE_BYTES); else memset(fp(addr), 0xFF, DIAG_PAGE_BYTES);
    if (src && (ops == wrong_at)) fp(addr)[200] ^= 4u;      // written wrong, reported good
    return true;
}
bool diag_flash_blocks(uint32_t a, const uint32_t *s, uint32_t n) { (void) a; (void) s; (void) n; return false; }
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL c5_test.c:%d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)
static uint64_t hash(void)
{
    uint64_t h = 1469598103934665603ull;
    for (size_t i = 0; i < sizeof diag_host_low; i++) { h ^= diag_host_low[i]; h *= 1099511628211ull; }
    for (size_t i = 0; i < sizeof diag_host_flash; i++) { h ^= diag_host_flash[i]; h *= 1099511628211ull; }
    return h;
}
#define CUR 20u                                     // this power-on's session in every case
// a page place: 0 erased, 1 no magic, 2 the magic and a bad checksum, 3 session 5, 4 session 5 of another content (equal
// sessions), 5 this session's, 6 a later session's
static void place(uint32_t a, int trip, int how)
{
    uint8_t *p = fp(a);
    memset(p, 0xFF, DIAG_PAGE_BYTES);
    if (!how) return;
    for (uint32_t i = 0; i < DIAG_PAGE_BYTES; i++) p[i] = (uint8_t) (i * 5u + (unsigned) how);
    uint32_t m = trip ? DIAG_TRIP_MAGIC : DIAG_REGP_MAGIC, s = (how == 5) ? CUR : (how == 6) ? CUR + 1u : (how == 2) ? 3u : 5u;
    if (how == 1) m ^= 1u;
    memcpy(p, &m, 4); memcpy(p + 4, &s, 4);
    uint16_t c = trip ? diag_crc(diag_page_crc(p, DIAG_TRIP_CRC_OFFSET, DIAG_TRIP_BLOCKS * 16u), p + DIAG_TRIP_REC_OFFSET, DIAG_TRIP_REC_BYTES)
                      : diag_crc(0xFFFF, p, DIAG_REGP_CRC_OFFSET);
    if (how == 2) c ^= 1u;
    memcpy(p + (trip ? DIAG_TRIP_CRC_OFFSET : DIAG_REGP_CRC_OFFSET), &c, 2);
}
static int page_ok(uint32_t a, int trip)
{
    uint8_t *p = fp(a);
    uint16_t w, c = trip ? diag_crc(diag_page_crc(p, DIAG_TRIP_CRC_OFFSET, DIAG_TRIP_BLOCKS * 16u), p + DIAG_TRIP_REC_OFFSET, DIAG_TRIP_REC_BYTES)
                         : diag_crc(0xFFFF, p, DIAG_REGP_CRC_OFFSET);
    memcpy(&w, p + (trip ? DIAG_TRIP_CRC_OFFSET : DIAG_REGP_CRC_OFFSET), 2);
    return w == c;
}
static diag_ride_t ride;
static diag_ext_t ext;
static uint32_t regp[DIAG_PAGE_BYTES / 4u], trip[DIAG_PAGE_BYTES / 4u];
static uint8_t f0[sizeof diag_host_flash], l0[sizeof diag_host_low];
static long worst, saves, page_and;
static long npass, pass_ops[4096];                  // of the last undisturbed save
static char line[300];
typedef struct { long move_op, fail, wrong, move_pass, trip_pass, cut_pass, roll_step, roll_pass; } dist_t;     // roll: for that ONE pass of that step
static const dist_t NONE = { -1, -1, -1, -1, -1, -1, -1, -1 };
static long rolled;                                 // the roll happened
static void save(dist_t d)
{
    memcpy(diag_host_flash, f0, sizeof f0); memcpy(diag_host_low, l0, sizeof l0);
    diag_save_t sv;
    diag_save_scan(&sv);
    sv.cur_session = CUR;
    memset(&ride, 0x11, sizeof ride); memset(&ext, 0x22, sizeof ext); memset(regp, 0x33, sizeof regp); memset(trip, 0, sizeof trip);
    ((uint8_t *) trip)[DIAG_TRIP_COUNT_OFFSET] = 3u;
    sv.ext = &ext; sv.regp = regp; sv.trip = trip;
    ops = 0; fail_at = d.fail; wrong_at = d.wrong;
    uint8_t r = 0;
    long k = 0, st = -1, sp = 0;                     // the step, and the pass of it
    rolled = 0;
    diag_save_start(&sv, 1, 0, 0, 0, 1000);
    for (uint32_t now = 1000; sv.phase && (k < 4000); now += 60u, k++) {
        uint8_t still = !(((d.move_op >= 0) && (ops >= d.move_op)) || ((d.move_pass >= 0) && (k >= d.move_pass)));
        sp = (sv.step == st) ? sp + 1 : 0;
        st = sv.step;
        if ((st == d.roll_step) && (sp == d.roll_pass)) { still = 0; rolled = 1; }
        if (k == d.trip_pass) ((uint8_t *) trip)[DIAG_TRIP_COUNT_OFFSET]++;
        long o = ops;
        bytes = 0;
        r = diag_save_run(&sv, now, still, &ride, 0, 0);
        if (bytes > worst) worst = bytes;
        if ((ops != o) && bytes) page_and++;
        pass_ops[k] = ops;
        if (!diag_save_holds_ride(&sv)) ((uint8_t *) &ride)[40]++;      // the 200 Hz pass
        if (k == d.cut_pass) break;                                     // the power goes
    }
    npass = k;
    saves++;
    static uint8_t f1[sizeof diag_host_flash], l1[sizeof diag_host_low];
    memcpy(f1, diag_host_flash, sizeof f1); memcpy(l1, diag_host_low, sizeof l1);
    diag_save_t sv1 = sv;
    long ops1 = ops;
    if (d.move_pass >= 0) {                         // the rider stopped again: the next save of this power-on is whole
        uint8_t ok0 = sv.saves_ok;
        memset(&ride, 0x12, sizeof ride);
        fail_at = wrong_at = -1;
        diag_save_start(&sv, 1, 0, 0, 0, 900000u);
        for (uint32_t now = 900000u, j = 0; sv.phase && (j < 4000u); now += 60u, j++) (void) diag_save_run(&sv, now, 1, &ride, 0, 0);
        diag_save_t s3;
        diag_save_scan(&s3);
        CHECK((sv.saves_ok == ok0 + 1) && s3.valid[sv.cur_place], "the save after one cut short at pass %ld did not leave a good record", d.move_pass);
        memcpy(diag_host_flash, f1, sizeof f1); memcpy(diag_host_low, l1, sizeof l1);
        memcpy(&sv, &sv1, sizeof sv);
        ops = ops1;
    }
    snprintf(line, sizeof line, "r %02X ops %ld place %d failed %02X ok %u ext %u regp %u at %u trip %u at %u done %u flash %016llx", r, ops, sv.cur_place,
             sv.failed, sv.saves_ok, sv.ext_saves, sv.regp_saves, sv.regp_saves ? sv.regp_place : 9u, sv.trip_saves, sv.trip_saves ? sv.trip_place : 9u,
             sv.trip_done, (unsigned long long) hash());
    if (sv.saves_ok) {                              // the record reported written is in flash and checks
        diag_save_t s2;
        diag_save_scan(&s2);
        CHECK(s2.valid[sv.cur_place] && (s2.session[sv.cur_place] == CUR), "a record reported written does not check in flash");
    }
    // a page that this save changed in flash checks, unless a trip came in after its seal (then the save knows: not done)
    for (uint32_t p = 0; p < DIAG_REGP_PLACES; p++) {
        uint32_t a = DIAG_REGP_ADDR(p);
        const uint8_t *was = (a < DIAG_FLASH_START) ? &l0[a - DIAG_LOW_BASE] : &f0[a - DIAG_FLASH_START];
        if (memcmp(fp(a), was, DIAG_PAGE_BYTES)) CHECK(page_ok(a, 0) || (d.wrong > 0), "regulator place %u: a page that does not check", p);
    }
    for (uint32_t p = 0; p < DIAG_TRIP_PLACES; p++) {
        uint32_t a = DIAG_TRIP_ADDR(p);
        if (memcmp(fp(a), &l0[a - DIAG_LOW_BASE], DIAG_PAGE_BYTES)) CHECK(page_ok(a, 1) || (d.wrong > 0), "trip place %u: a page that does not check", p);
    }
}
static void start(int r0, int r1, int r2, int t0, int t1)
{
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash); memset(diag_host_low, 0xFF, sizeof diag_host_low);
    place(DIAG_REGP_ADDR(0u), 0, r0); place(DIAG_REGP_ADDR(1u), 0, r1); place(DIAG_REGP_ADDR(2u), 0, r2);
    place(DIAG_TRIP_ADDR(0u), 1, t0); place(DIAG_TRIP_ADDR(1u), 1, t1);
    memcpy(f0, diag_host_flash, sizeof f0); memcpy(l0, diag_host_low, sizeof l0);
}
int main(void)
{
    for (int c = 0; c < 343; c++) {                 // the 343 regulator cases; the 49 trip cases run through beside them
        int t = c % 49;
        start(c % 7, (c / 7) % 7, c / 49, t % 7, t / 7);
        save(NONE);
        printf("pick %03d trip %02d: %s\n", c, t, line);
    }
    static const int some[4][5] = { {0, 0, 0, 0, 0}, {3, 4, 5, 3, 5}, {2, 6, 3, 2, 3}, {3, 3, 4, 4, 3} };
    for (int c = 0; c < 4; c++) {
        start(some[c][0], some[c][1], some[c][2], some[c][3], some[c][4]);
        for (long k = 0; k < 14; k++) {
            dist_t d = NONE; d.move_op = k;
            save(d); printf("case %d moved after op %ld: %s\n", c, k, line);
            d = NONE; d.fail = k + 1;
            save(d); printf("case %d op %ld fails: %s\n", c, k + 1, line);
            d = NONE; d.wrong = k + 1;
            save(d); printf("case %d op %ld wrong: %s\n", c, k + 1, line);
        }
        // K1: the bike rolls for ONE pass, in every pass of every step: as in the machine before (whose steps are one pass)
        for (long s = 0; s < 24; s++) {
            char first[300] = "";
            for (long j = 0; j < 8; j++) {
                dist_t d = NONE; d.roll_step = s; d.roll_pass = j;
                save(d);
                if (!rolled) break;
                if (j) CHECK(!strcmp(first, line), "case %d rolled at step %ld pass %ld:\n  %s\n  %s", c, s, j, first, line);
                strcpy(first, line);
            }
            if (first[0]) printf("case %d rolled at step %ld: %s\n", c, s, first);
        }
#if DIAG_SAVE_SLICE
        save(NONE);
        long n = npass, po[4096];
        memcpy(po, pass_ops, sizeof po);
        for (long k = 0; k < n; k++) {
            dist_t d = NONE; d.move_pass = k;
            char by_op[300];
            save(d); strcpy(by_op, line);
            d = NONE; d.move_op = k ? po[k - 1] : 0;         // the same ride-off, named by the page operations before it
            save(d);
            CHECK(!strcmp(by_op, line), "case %d moved at pass %ld:\n  %s\n  %s", c, k, by_op, line);
            d = NONE; d.trip_pass = k; save(d);
            d = NONE; d.cut_pass = k; save(d);
        }
        printf("pass case %d: %ld passes\n", c, n);
#endif
    }
    printf("pass worst %ld B, %ld passes with a page and a checksum\n", worst, page_and);
#if DIAG_SAVE_SLICE
    CHECK(worst <= 256, "a pass of %ld B", worst);
    CHECK(worst > 200, "the count does not count");
    CHECK(page_and == 0, "%ld passes hold a page and a checksum", page_and);
#else
    CHECK(worst > 256, "the control: 477's machine within 256 B");
#endif
    printf("c5_test: %ld saves; %s\n", saves, fails ? "FAIL" : "ALL OK");
    return fails ? 1 : 0;
}
