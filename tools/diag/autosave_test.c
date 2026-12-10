// SPDX-License-Identifier: GPL-3.0-only
// autosave_test.c - M48 (the display contract's D2): how long the automatic ride-record save keeps the motor "busy"
// (SAVE and cmd 6 answered 2, the state nibble unchanged). The real diag_store.c in 465's configuration (reg-rel,
// DIAG_TQ_BOOT 4: TQ_PED_REC, the 0x36 trip page): diag_save_start (the summary, no capture, not manual) and
// diag_save_run every ms until the phase is 0, every page operation succeeding and the bike standing. The ms clock
// does not count a page operation's own 7-10 ms (interrupts masked; diag_store.h), added here as a range.
// Asserted, exactly (a changed page count or gap fails): the summary alone 6 page operations in 314 ms; with the
// extension, regulator and trip pages 9 in 422 ms; the first save of a power-on (an old extension page in the
// regulator page's place, erased first) 10 in 474 ms - the bound for the contract: at most 10 operations, 474 ms.
#include <stdio.h>
#include <string.h>
#include "diag_store.h"
#include "crc16_extract.inc"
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
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }

uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START];
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE];
static long ops;
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    uint8_t *p = (addr < DIAG_FLASH_START) ? &diag_host_low[addr - DIAG_LOW_BASE] : &diag_host_flash[addr - DIAG_FLASH_START];
    ops++;
    if (src) memcpy(p, src, DIAG_PAGE_BYTES); else memset(p, 0xFF, DIAG_PAGE_BYTES);
    return true;
}
bool diag_flash_blocks(uint32_t addr, const uint32_t *src, uint32_t blocks)
{
    uint8_t *p = (addr < DIAG_FLASH_START) ? &diag_host_low[addr - DIAG_LOW_BASE] : &diag_host_flash[addr - DIAG_FLASH_START];
    ops++;
    for (uint32_t i = 0; i < blocks * 16u; i++) p[i] &= ((const uint8_t *) src)[i];
    return true;
}

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL autosave_test.c:%d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static diag_ride_t ride;
static diag_ext_t ext;
static uint32_t regp[DIAG_PAGE_BYTES / 4u], trip[DIAG_PAGE_BYTES / 4u];
// the ms of the three cases; C5's passes (DIAG_SAVE_SLICE, the START_SAFE images) take a few more, a ms each here
#if DIAG_SAVE_SLICE
#define WANT(a, b) b
#else
#define WANT(a, b) a
#endif
#define BOUND_MS WANT(474u, 483u)          // with 10 pages of 10 ms: under the contract's 0.6 s (T2) in both
static void run(const char *what, int with_more, int old_ext, long want_ops, uint32_t want_ms)
{
    diag_save_t sv;
    memset(&sv, 0, sizeof sv);
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
    memset(diag_host_low, 0xFF, sizeof diag_host_low);
    sv.cur_session = 7;
    sv.next_gen = 1;
    sv.cur_place = -1;
    memset(&ride, 0x11, sizeof ride);
    memset(&ext, 0x22, sizeof ext);
    memset(regp, 0x33, sizeof regp);
    memset(trip, 0, sizeof trip);
    ((uint8_t *) trip)[DIAG_TRIP_COUNT_OFFSET] = 3u;            // three trips logged: the trip page is written
    sv.ext = with_more ? &ext : 0;
    sv.regp = with_more ? regp : 0;
    sv.trip = with_more ? trip : 0;
    if (old_ext) {
        uint32_t m = DIAG_EXT_MAGIC;
        memcpy(&diag_host_flash[DIAG_EXT_ADDR(DIAG_REGP_PLACE) - DIAG_FLASH_START], &m, 4);
    }
    ops = 0;
    uint32_t now = 100000u, t0 = now, passes = 0;
    diag_save_start(&sv, 1, 0, 0, 0, now);
    while (sv.phase && (passes < 100000u)) { (void) diag_save_run(&sv, now, 1, &ride, 0, 0); now++; passes++; }
    uint32_t span = now - t0;
    CHECK((sv.phase == 0u) && (ops == want_ops) && (span == want_ms), "%s: %ld page operations in %u ms (want %ld in %u)", what, ops, span, want_ops, want_ms);
    CHECK((ops <= 10) && (span <= BOUND_MS), "%s: above the bound (10 operations, %u ms)", what, BOUND_MS);
    printf("  %-50s %2ld page operations, %3u ms of the ms clock; %.2f ... %.2f s with 7 ... 10 ms a page\n",
           what, ops, span, (span + 7.0 * ops) / 1000.0, (span + 10.0 * ops) / 1000.0);
}

int main(void)
{
    printf("autosave_test: diag_store.c's automatic save (465's flags), DIAG_SUM_PAGES %u, the gap %u ms\n",
           (unsigned) DIAG_SUM_PAGES, (unsigned) DIAG_SAVE_PAGE_GAP_MS);
    run("the summary alone", 0, 0, 6, WANT(314u, 318u));
    run("+ the extension, regulator and trip pages", 1, 0, 9, WANT(422u, 431u));
    run("+ all, the first of a power-on (an old extension page)", 1, 1, 10, WANT(474u, 483u));
    if (fails) printf("autosave_test: FAIL\n");
    else printf("autosave_test: ALL OK (busy at most 10 page operations, %u ms of the clock, %.2f s)\n", BOUND_MS, (BOUND_MS + 100u) / 1000.0);
    return fails ? 1 : 0;
}
