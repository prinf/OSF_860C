// SPDX-License-Identifier: GPL-3.0-only
// capout_test.c - build 485 (the hub's ruling of 2026-12-10): the Save's capture phase and the two boot slot checks
// compiled out (DIAG_CAP_PHASE_OUT). The real diag_store.c in 477's / 485's configuration (reg-rel, DIAG_TQ_BOOT 4:
// TQ_PED_REC, START_SAFE's count in the extension page), built twice: capout_test0 (CAP_PHASE_OUT 0 = 477) and
// capout_test1 (CAP_PHASE_OUT 1 = 485). Each prints a transcript; `make capout_test` compares them line by line after
// leaving out the lines that begin "slot " (only 477 has slot_valid) and "ctrl " (477's control runs).
//
// 1. The boot scan: the two slots of the old capture range (erased / a CRC-valid capture / a bad CRC / the wrong slot
//    byte, each slot) x the ride summary's places (none / one / two / four records with wrapping gens / the newest
//    record marking a failed place that holds none / a corrupt place). Everything diag_save_scan fills but slot_valid
//    is printed: valid, session, gen, cur_session, next_gen, cur_place, failed, suspect, saves_ok.
// 2. The ride record's Save after each scan: summary only, with and without the extension / regulator / trip pages,
//    manual or automatic; undisturbed, the bike moving before page operation k, page operation k failing (every k).
//    Printed: the return value, the page operations, the ms, every field above, and a hash of the WHOLE flash model.
//    485 runs each Save twice, with do_capture 0 and 1, and both must give the same transcript (any do_capture is
//    ignored); 477 runs it with do_capture 0 (its own: 477's diag.c passes the constant 0).
// 3. 485 only: the phase is never 2 at any step of any Save; no byte of the old slot range is written by a Save.
//    477 only ("ctrl"): with do_capture 1 its phase 2 IS entered (the control: the check can fail).
// Exit 0 and "ALL OK" from each binary; the comparison is the Makefile's.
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
volatile uint16_t start_safe_n = 0x0201u;      // motor.c's counts (M44): into the extension page at the seal
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }

uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START];
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE];
static long ops, fail_at = -1;
static uint8_t *fp(uint32_t addr) { return (addr < DIAG_FLASH_START) ? &diag_host_low[addr - DIAG_LOW_BASE] : &diag_host_flash[addr - DIAG_FLASH_START]; }
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    ops++;
    if (ops == fail_at) return false;
    if (src) memcpy(fp(addr), src, DIAG_PAGE_BYTES); else memset(fp(addr), 0xFF, DIAG_PAGE_BYTES);
    return true;
}
bool diag_flash_blocks(uint32_t addr, const uint32_t *src, uint32_t blocks)
{
    uint8_t *p = fp(addr);
    ops++;
    if (ops == fail_at) return false;
    for (uint32_t i = 0; i < blocks * 16u; i++) p[i] &= ((const uint8_t *) src)[i];
    return true;
}

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL capout_test.c:%d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static uint64_t hash(const uint8_t *p, size_t n)
{
    uint64_t h = 1469598103934665603ull;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
    return h;
}
#define SLOTS_BYTES (2u * DIAG_SLOT_PAGES * DIAG_PAGE_BYTES)
static uint64_t flash_hash(void) { return hash(diag_host_flash, sizeof diag_host_flash) ^ (hash(diag_host_low, sizeof diag_host_low) << 1); }

// a slot of the old capture range: 0 erased, 1 a CRC-valid capture, 2 its CRC wrong, 3 the wrong slot byte
static void slot_put(uint8_t s, int how)
{
    uint8_t *b = fp(DIAG_SLOT_BASE(s));
    memset(b, 0xFF, DIAG_SLOT_PAGES * DIAG_PAGE_BYTES);
    if (!how) return;
    for (uint32_t i = DIAG_PAGE_BYTES; i < DIAG_SLOT_PAGES * DIAG_PAGE_BYTES; i++) b[i] = (uint8_t) (i * 7u + s);
    memset(b, 0, DIAG_PAGE_BYTES);
    uint32_t m = DIAG_HEADER_MAGIC;
    uint16_t v = DIAG_HEADER_VERSION;
    memcpy(b, &m, 4);
    memcpy(b + 4, &v, 2);
    b[10] = (how == 3) ? (uint8_t) (s ^ 1u) : s;
    uint16_t c = diag_crc(0xFFFF, b, DIAG_HEADER_CRC_OFFSET);
    c = diag_crc(c, b + DIAG_PAGE_BYTES, DIAG_DATA_PAGES * DIAG_PAGE_BYTES);
    if (how == 2) c ^= 0x0100u;
    b[DIAG_HEADER_CRC_OFFSET] = (uint8_t) c;
    b[DIAG_HEADER_CRC_OFFSET + 1u] = (uint8_t) (c >> 8);
}

// a ride record at place p (session, gen, the newest's store_failed mark); corrupt: its CRC broken
static void sum_put(uint8_t p, uint32_t session, uint32_t gen, uint8_t marked, int corrupt)
{
    static diag_ride_t r;
    memset(&r, 0x5A, sizeof r);
    r.magic = DIAG_RIDE_MAGIC;
    r.version = DIAG_RIDE_VERSION;
    r.session = session;
    r.gen = gen;
    r.store_failed = marked;
    uint16_t c = diag_crc(0xFFFF, (const uint8_t *) &r, DIAG_RIDE_CRC_OFFSET);
    if (corrupt) c ^= 1u;
    memcpy((uint8_t *) &r + DIAG_RIDE_CRC_OFFSET, &c, 2);
    memcpy(fp(DIAG_SUM_ADDR(p)), &r, DIAG_RIDE_BYTES);
}
static void sum_state(int k)
{
    for (uint8_t p = 0; p < DIAG_SUM_PLACES; p++) memset(fp(DIAG_SUM_ADDR(p)), 0xFF, DIAG_RIDE_BYTES);
    switch (k) {
    case 0: break;                                                      // none
    case 1: sum_put(2, 5, 9, 0, 0); break;                              // one
    case 2: sum_put(0, 5, 9, 0, 0); sum_put(1, 6, 10, 0, 0); break;     // two
    case 3: for (uint8_t p = 0; p < 4u; p++) sum_put(p, 40u + p, 0xFFFFFFF0u + p, 0, 0); break;    // four, gens high
    case 4: sum_put(0, 5, 9, 0x06, 0); sum_put(3, 4, 8, 0, 0); break;   // the newest marks places 1 and 2 failed (none held)
    case 5: sum_put(0, 5, 9, 0, 0); sum_put(1, 6, 10, 0, 1); break;     // place 1 corrupt
    }
}

static void scan_print(const char *tag, const diag_save_t *sv)
{
    printf("%s valid", tag);
    for (uint8_t p = 0; p < DIAG_SUM_PLACES; p++) printf(" %u/%u/%u", sv->valid[p], (unsigned) sv->session[p], (unsigned) sv->gen[p]);
    printf(" cur %u next %u place %d failed %02X suspect %02X ok %u\n", (unsigned) sv->cur_session, (unsigned) sv->next_gen,
           sv->cur_place, sv->failed, sv->suspect, sv->saves_ok);
#if !DIAG_CAP_PHASE_OUT
    printf("slot %u %u\n", sv->slot_valid[0], sv->slot_valid[1]);
#endif
}

static diag_ride_t ride;
static diag_ext_t ext;
static uint32_t regp[DIAG_PAGE_BYTES / 4u], trip[DIAG_PAGE_BYTES / 4u];
static long runs = 0;
#if !DIAG_CAP_PHASE_OUT
static long ctrl_phase2 = 0;
#endif

// one Save from the state `sv0` (a scan's result); prints its transcript line into `out`
static void save(char *out, size_t n, const diag_save_t *sv0, int more, int manual, int do_cap, int move_at, int fail)
{
    diag_save_t sv = *sv0;
    memset(&ride, 0x11, sizeof ride);
    memset(&ext, 0x22, sizeof ext);
    memset(regp, 0x33, sizeof regp);
    memset(trip, 0, sizeof trip);
    ((uint8_t *) trip)[DIAG_TRIP_COUNT_OFFSET] = 3u;
    sv.ext = more ? &ext : 0;
    sv.regp = more ? regp : 0;
    sv.trip = more ? trip : 0;
    uint8_t slots[SLOTS_BYTES];
    memcpy(slots, fp(DIAG_SLOT_BASE(0)), SLOTS_BYTES);
    ops = 0;
    fail_at = fail;
    uint32_t now = 100000u, t0 = now, passes = 0;
    uint8_t r = 0, max_phase = 0;
    diag_save_start(&sv, 1, (uint8_t) do_cap, 1, (uint8_t) manual, now);
    while (sv.phase && (passes < 200000u)) {
        uint8_t still = !((move_at >= 0) && (ops >= move_at));
        r = diag_save_run(&sv, now, still, &ride, 0, 0);
        if (sv.phase > max_phase) max_phase = sv.phase;
        now++;
        passes++;
    }
    fail_at = -1;
    runs++;
#if DIAG_CAP_PHASE_OUT
    CHECK(max_phase <= 1u, "485: a Save entered phase %u (more %d manual %d do_cap %d move %d fail %d)", max_phase, more, manual, do_cap, move_at, fail);
    CHECK(!memcmp(slots, fp(DIAG_SLOT_BASE(0)), SLOTS_BYTES), "485: a Save wrote into the old slot range");
#endif
    snprintf(out, n, "save more %d manual %d move %d fail %d: r %02X ops %ld ms %u phase %u place %d failed %02X ok %u ext %u regp %u trip %u flash %016llx",
             more, manual, move_at, fail, r, ops, (unsigned) (now - t0), sv.phase, sv.cur_place, sv.failed, sv.saves_ok,
             sv.ext_saves, sv.regp_saves, sv.trip_saves, (unsigned long long) flash_hash());
}

int main(void)
{
    static uint8_t base_flash[sizeof diag_host_flash], base_low[sizeof diag_host_low];
    char a[512], b[512];
    printf("capout_test: diag_store.c, DIAG_CAP_PHASE_OUT %d (%s)\n", DIAG_CAP_PHASE_OUT, DIAG_CAP_PHASE_OUT ? "485" : "477");
    for (int s0 = 0; s0 < 4; s0++) for (int s1 = 0; s1 < 4; s1++) for (int k = 0; k < 6; k++) {
        memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
        memset(diag_host_low, 0xFF, sizeof diag_host_low);
        slot_put(0, s0);
        slot_put(1, s1);
        sum_state(k);
        diag_save_t sv;
        diag_save_scan(&sv);
        char tag[64];
        snprintf(tag, sizeof tag, "scan slots %d %d places %d:", s0, s1, k);
        scan_print(tag, &sv);
        if ((s0 != s1) && !((s0 == 1) && (s1 == 0))) continue;     // the Saves: slots both alike, or 1 / 0
        memcpy(base_flash, diag_host_flash, sizeof base_flash);
        memcpy(base_low, diag_host_low, sizeof base_low);
        for (int more = 0; more < 2; more++) for (int manual = 0; manual < 2; manual++) for (int m = -1; m < 12; m++) for (int f = -1; f < 12; f++) {
            if ((m >= 0) && (f >= 0)) continue;                     // one disturbance at a time
            memcpy(diag_host_flash, base_flash, sizeof base_flash);
            memcpy(diag_host_low, base_low, sizeof base_low);
            save(a, sizeof a, &sv, more, manual, 0, m, f);
            printf("%s\n", a);
            memcpy(diag_host_flash, base_flash, sizeof base_flash);
            memcpy(diag_host_low, base_low, sizeof base_low);
#if DIAG_CAP_PHASE_OUT
            save(b, sizeof b, &sv, more, manual, 1, m, f);          // any do_capture is ignored
            CHECK(!strcmp(a, b), "485: do_capture 1 differs from 0:\n  %s\n  %s", a, b);
#else
            ops = 0;
            {   // the control: 477's code with do_capture 1 enters the capture phase (the check above can fail)
                diag_save_t c = sv;
                diag_save_start(&c, 1, 1, 1, (uint8_t) manual, 0);
                for (uint32_t t = 0; c.phase && (t < 200000u); t++) {
                    (void) diag_save_run(&c, t, 1, &ride, (diag_header_t *) (void *) regp, diag_host_flash);
                    if (c.phase == 2u) { ctrl_phase2++; break; }
                }
            }
            (void) b;
#endif
        }
    }
#if DIAG_CAP_PHASE_OUT
    {   // no summary, a capture asked: nothing starts (477's diag_save_start would begin at phase 2)
        diag_save_t c;
        memset(&c, 0, sizeof c);
        diag_save_start(&c, 0, 1, 1, 1, 0);
        CHECK(c.phase == 0u, "485: diag_save_start(no summary, capture) began phase %u", c.phase);
        CHECK(diag_save_run(&c, 100, 1, &ride, 0, 0) == DIAG_SAVE_DONE, "485: a Save with nothing to do did not end at once");
    }
#else
    printf("ctrl 477 with do_capture 1: phase 2 entered in %ld of the runs\n", ctrl_phase2);
    CHECK(ctrl_phase2 > 0, "the control: 477's code never entered phase 2");
#endif
    printf("capout_test: %ld Saves; %s\n", runs, fails ? "FAIL" : "ALL OK");
    return fails ? 1 : 0;
}
