// SPDX-License-Identifier: GPL-3.0-only
/*
 * Host test of the diagnostics flash store (hub task M7b, 2026-12-04): firmware files
 * diag_store.h / diag_store.c unchanged (-DDIAG_HOST) against a simulated flash region
 * (DIAG_FLASH_START ... DIAG_FLASH_END; from M16 0x1000C000..0x10010FFF). crc16 is extracted from common.c.
 *   1. command freshness: nothing runs before "initialised"; a command left over from
 *      before a reset is refused, the next new one runs
 *   2. ride summary: sessions and saves in a row, power lost at EVERY page of EVERY save
 *   3. capture save: a page failing, or power lost, at every page - summary records and
 *      the other slot untouched; Save writes the summary before the capture
 *   4. automatic save: when it is due; the rider starting before every page
 *   5. watchdog rule: no pass of the save machine does a page AND a checksum
 *   6. (M12) a record place with a failing page: the save goes on to the next place, the place
 *      is not picked again in that power-on and is tried late after the next power-on
 *   7. (M12) records of an older version (1, 2) in the places at power-on
 *   8. (M16) the first start after the region moved up by 0x2000: what the firmware finds where
 *      the old layout's slots, records and extension pages were left, and that it saves normally
 * Writes region_store.bin (a region dump with several sessions) and region_moved.bin (the region
 * after part 8's first saves, records of build 112) for decode.py.
 * usage: store_test           exit 0 = every check passed
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "diag_store.h"
#if DIAG_L2_REC
// M42 (store_test_l2): the L2 image's capture phase - 14 data pages from l2_ram (the ring's 12, the histogram's 2)
#include "../../foc_l2.h"
l2_t l2_ram __attribute__((aligned(8)));
#define CAP_OPS  ((long) (2u + L2_DATA_PAGES))      // erase the header page, 14 pages, the header page: 16
#define CAP_BUF  ((const uint8_t *) (const void *) l2_ram.ring[0])
#else
#define CAP_OPS  34L
#define CAP_BUF  buf
#endif

#define crc16 crc16_real
#include "crc16_extract.inc"
#undef crc16
static long crc_calls = 0;
void crc16(uint8_t d, uint16_t *crc) { crc_calls++; crc16_real(d, crc); }

static int fails = 0;
#define NP   ((long) (2 * DIAG_SUM_PAGES))      // page operations of one summary save: erase and write each page
#define KEPT ((int) DIAG_SUM_PLACES - 2)        // older sessions kept beside the running one's two places
#define CHECK(cond, ...) do { if (!(cond)) { if (fails < 25) { printf("  FAIL: " __VA_ARGS__); printf("\n"); } fails++; } } while (0)

static uint32_t rng = 4242u;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

// ---- simulated flash -------------------------------------------------------------------
uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START];
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE];       // M19g: the four pages below the region (reg images)
static long ops_low = 0;        // operations below the region (must stay 0 in the other images)
#if !DIAG_REG_VARIANT
typedef char low_refused_check[(DIAG_WRITE_LOW == DIAG_FLASH_START) ? 1 : -1];
#endif
static long ops = 0;            // page operations since the last arm()
static long fail_at = -1;       // this operation returns "failed" and changes nothing
static long loss_at = -1;       // power is lost in the middle of this operation
static jmp_buf power_lost;
// (M12) summary places with a defect: every page operation there fails (bad_fail) or reports
// success and leaves wrong data (bad_wrong); ops_bad counts the operations tried there
static unsigned bad_fail = 0, bad_wrong = 0;
static long ops_bad = 0;
#if DIAG_REG_VARIANT && !DIAG_REGP_SAVE
static long ops_regp = 0;       // A3's other half (DIAG_REGP_SAVE 0): page operations at a regulator place
#endif

static void arm(long fail, long loss) { ops = 0; fail_at = fail; loss_at = loss; }
// M25 review m1: called at the start of a page operation that writes (before the copy), as an interrupt that comes
// after the store's last count check but before diag_flash_page masks the interrupts
static void (*page_hook)(uint32_t addr) = 0;

static uint8_t *host_page(uint32_t addr)
{
    if (addr < DIAG_FLASH_START) { ops_low++; return &diag_host_low[addr - DIAG_LOW_BASE]; }
    return &diag_host_flash[addr - DIAG_FLASH_START];
}
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if ((addr < DIAG_WRITE_LOW) || (addr > (DIAG_FLASH_END - DIAG_PAGE_BYTES)) || (addr & (DIAG_PAGE_BYTES - 1u))) {
        CHECK(0, "page operation outside the region: %08X", (unsigned) addr);
        return false;
    }
    long n = ops++;
#if DIAG_REG_VARIANT && !DIAG_REGP_SAVE
    for (unsigned q = 0; q < DIAG_REGP_PLACES; q++) if (addr == DIAG_REGP_ADDR(q)) ops_regp++;     // (549: must stay 0)
#endif
    if (page_hook && src) page_hook(addr);
    uint8_t *page = host_page(addr);
    if ((addr >= DIAG_SUM_BASE) && (addr < DIAG_SUM_ADDR(DIAG_SUM_PLACES))) {
        unsigned bit = 1u << ((addr - DIAG_SUM_BASE) / DIAG_RIDE_BYTES);
        if ((bad_fail | bad_wrong) & bit) ops_bad++;
        if (bad_fail & bit) return false;
        if (bad_wrong & bit) { memset(page, src ? 0x5A : 0xFF, DIAG_PAGE_BYTES); return true; }
    }
    if (n == fail_at) return false;
    if (n == loss_at) {
        // half done: part of the page erased, part old, part new
        for (unsigned i = 0; i < DIAG_PAGE_BYTES; i++) {
            unsigned r = rnd() % 3u;
            if (r == 0) page[i] = 0xFF;
            else if ((r == 1) && src) page[i] = ((const uint8_t *) src)[i];
        }
        longjmp(power_lost, 1);
    }
    if (src) memcpy(page, src, DIAG_PAGE_BYTES);
    else memset(page, 0xFF, DIAG_PAGE_BYTES);
    return true;
}
long blocks_calls = 0;          // M25: the trip page no longer uses the block routine - the tests check that it is never called
// M19g: blocks into an erased page. Flash programming only clears bits: a block written over a byte that is not
// erased gives old AND new, and the verify reports it (as the NVM's VERR would)
bool diag_flash_blocks(uint32_t addr, const uint32_t *src, uint32_t blocks)
{
    if ((addr < DIAG_WRITE_LOW) || (addr > (DIAG_FLASH_END - DIAG_PAGE_BYTES))
#if FOC_REL_ON
        || (addr & 15u) || (blocks == 0u) || (((addr & (DIAG_PAGE_BYTES - 1u)) + blocks * 16u) > DIAG_PAGE_BYTES)) {    // as diag.c (M22)
#else
        || (addr & (DIAG_PAGE_BYTES - 1u)) || (blocks == 0u) || (blocks > DIAG_PAGE_BYTES / 16u)) {
#endif
        CHECK(0, "block operation outside the region: %08X %u", (unsigned) addr, (unsigned) blocks);
        return false;
    }
    blocks_calls++;
    long n = ops++;
    uint8_t *page = host_page(addr);
    const uint8_t *s = (const uint8_t *) src;
    if (n == fail_at) return false;
    if (n == loss_at) {
        for (unsigned i = 0; i < blocks * 16u; i++) if (rnd() & 1u) page[i] &= s[i];    // some bytes programmed
        longjmp(power_lost, 1);
    }
    // M25: as diag.c's loop on this controller's ROM (0x114 -> 0x210, read 2026-12-06): one call per block, and the
    // ROM refuses a destination with address bit 4 set (NVM_E_DST_ALIGNMENT) - the loop stops at the first refusal
    for (unsigned b = 0; b < blocks; b++) {
        if ((addr + 16u * b) & 16u) return false;
        for (unsigned i = 16u * b; i < 16u * (b + 1u); i++) page[i] &= s[i];
        if (memcmp(page + 16u * b, s + 16u * b, 16u) != 0) return false;
    }
    return true;
}
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }

// ---- helpers ---------------------------------------------------------------------------
static diag_ride_t ride;        // the "RAM" record
static diag_header_t hdr;
static uint8_t buf[DIAG_DATA_PAGES * DIAG_PAGE_BYTES];
static uint32_t now_ms = 1000;
static long passes_both = 0;    // passes of the save machine that did a page AND a checksum

// runs a started save to its end; still_until: page operations allowed before the bike "moves" (-1: never)
static uint8_t run_save(diag_save_t *sv, long still_until)
{
    for (int guard = 0; guard < 100000; guard++) {
        long ops0 = ops, crc0 = crc_calls;
        uint8_t still = (still_until < 0) || (ops < still_until);
#ifdef STORE_M33_NO_CAPTURE_PTRS
        // M33: reg-rel passes no header and no buffer (diag.c diag_save_poll): a save without the capture must not need them
        uint8_t r = diag_save_run(sv, now_ms, still, &ride, sv->want_capture ? &hdr : 0, sv->want_capture ? CAP_BUF : 0);
#else
        uint8_t r = diag_save_run(sv, now_ms, still, &ride, &hdr, CAP_BUF);
#endif
        if ((ops != ops0) && (crc_calls != crc0)) passes_both++;
        CHECK(ops - ops0 <= 1, "more than one page operation in one pass");
        now_ms += 7;
        if (r & DIAG_SAVE_DONE) return r;
    }
    CHECK(0, "save never ended");
    return DIAG_SAVE_DONE;
}

// what a scan of the flash finds for one session: its newest record's passes_on, 0 if none
static uint32_t newest_of(uint32_t session)
{
    diag_save_t s;
    diag_save_scan(&s);
    int best = -1;
    for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) {
        if (s.valid[p] && (s.session[p] == session) && ((best < 0) || (s.gen[p] > s.gen[best]))) best = (int) p;
    }
    if (best < 0) return 0;
    diag_ride_t r;
    memcpy(&r, DIAG_FLASH_PTR(DIAG_SUM_ADDR(best)), sizeof(r));
    return r.passes_on;
}

static void new_capture(void)
{
    memset(&hdr, 0, sizeof(hdr));
    hdr.f.magic = DIAG_HEADER_MAGIC;
    hdr.f.version = DIAG_HEADER_VERSION;
    hdr.f.slot = 0xFF;
    hdr.f.samples = DIAG_SAMPLES;
    for (unsigned i = 0; i < sizeof(buf); i++) buf[i] = (uint8_t) rnd();
#if DIAG_L2_REC
    hdr.f.trigger = L2_TRIG;
    hdr.f.samples = L2_RING_N;
    hdr.b[L2_SLOT_FORM_OFFSET] = (uint8_t) (L2_SLOT_FORM & 0xFFu);
    hdr.b[L2_SLOT_FORM_OFFSET + 1u] = (uint8_t) (L2_SLOT_FORM >> 8);
    uint8_t *rb = (uint8_t *) (void *) l2_ram.ring[0], *hb = (uint8_t *) (void *) l2_ram.hist;
    for (unsigned i = 0; i < L2_RING_PAGES * DIAG_PAGE_BYTES; i++) rb[i] = (uint8_t) rnd();
    for (unsigned i = 0; i < (L2_DATA_PAGES - L2_RING_PAGES) * DIAG_PAGE_BYTES; i++) hb[i] = (uint8_t) rnd();
#endif
}
// the slot holds the capture just saved (header page aside)
static int slot_holds_capture(size_t own)
{
#if DIAG_L2_REC
    return !memcmp(diag_host_flash + own + DIAG_PAGE_BYTES, l2_ram.ring[0], L2_RING_PAGES * DIAG_PAGE_BYTES)
           && !memcmp(diag_host_flash + own + (1u + L2_RING_PAGES) * DIAG_PAGE_BYTES, l2_ram.hist,
                      (L2_DATA_PAGES - L2_RING_PAGES) * DIAG_PAGE_BYTES);
#else
    return !memcmp(diag_host_flash + own + DIAG_PAGE_BYTES, buf, sizeof(buf));
#endif
}

// ---- 1. command freshness ----------------------------------------------------------------
static void commands(void)
{
    diag_seq_t q;
    // the incident: the controller restarts while the display repeats Save number 3
    memset(&q, 0, sizeof(q));
    int ran = 0;
    for (int i = 0; i < 50; i++) ran += diag_seq_check(&q, 1, 3, 0) == DIAG_SEQ_EXECUTE;    // not initialised
    CHECK(ran == 0 && q.stored_seq == 3, "a command ran while not initialised");
    for (int i = 0; i < 50; i++) ran += diag_seq_check(&q, 1, 3, 1) == DIAG_SEQ_EXECUTE;    // initialised later, same command still repeated
    CHECK(ran == 0, "the left-over command ran after initialisation");
    CHECK(diag_seq_check(&q, 1, 4, 1) == DIAG_SEQ_EXECUTE, "the next new command must run");
    CHECK(diag_seq_check(&q, 1, 4, 1) == DIAG_SEQ_REPEAT, "a repeated command ran twice");
    // restart, the configuration arrives, and the first DIAG frame is the left-over command
    memset(&q, 0, sizeof(q));
    CHECK(diag_seq_check(&q, 1, 7, 1) == DIAG_SEQ_REFUSE, "first frame after ready is a command: must be refused");
    CHECK(diag_seq_check(&q, 1, 7, 1) == DIAG_SEQ_REPEAT && diag_seq_check(&q, 0, 7, 1) == DIAG_SEQ_REPEAT, "left-over command");
    CHECK(diag_seq_check(&q, 1, 8, 1) == DIAG_SEQ_EXECUTE, "new command after the left-over one");
    // normal start: display and controller power on together; queries first, then command 1
    memset(&q, 0, sizeof(q));
    for (int i = 0; i < 5; i++) CHECK(diag_seq_check(&q, 0, 0, 0) == DIAG_SEQ_REPEAT, "query while not ready");
    for (int i = 0; i < 5; i++) CHECK(diag_seq_check(&q, 0, 0, 1) == DIAG_SEQ_REPEAT, "query");
    CHECK(diag_seq_check(&q, 1, 1, 1) == DIAG_SEQ_EXECUTE, "first command of a normal start must run");
    // every number, every start state: a command seen before or at "ready" never runs
    for (int seq = 0; seq < 256; seq++) for (int stored = 0; stored < 256; stored += 51) {
        q.stored_seq = (uint8_t) stored; q.base_taken = 0;
        CHECK(diag_seq_check(&q, 1, (uint8_t) seq, 0) != DIAG_SEQ_EXECUTE && diag_seq_check(&q, 1, (uint8_t) seq, 1) != DIAG_SEQ_EXECUTE,
              "seq %d stored %d ran", seq, stored);
    }
    printf("commands: nothing runs before 'initialised'; a command still repeated from before a reset is refused\n"
           "  (answer 'busy') for every number; the next new command runs; a normal start is not affected\n");
}

// ---- 2. ride summary: sessions, saves, power loss at every page ---------------------------
static void summaries(void)
{
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    static uint8_t snap[sizeof(diag_host_flash)];
    static uint32_t last_content[64];   // newest saved passes_on per session
    memset(last_content, 0, sizeof(last_content));
    static long losses, saves;
    static uint32_t prev_session;
    losses = 0; saves = 0; prev_session = 0;
    static int boot;
    for (boot = 1; boot <= 30; boot++) {
        static diag_save_t sv;
        diag_save_scan(&sv);
        static uint32_t session;
        session = sv.cur_session;
        CHECK(session > prev_session, "session number did not grow (%u after %u)", (unsigned) session, (unsigned) prev_session);
        prev_session = session;
        for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) CHECK(!sv.valid[p] || sv.session[p] < session, "a record of a later session exists");
        memset(&ride, 0, sizeof(ride));
        static int n_saves;
        n_saves = 1 + (int) (rnd() % 5);
        static int k;
        static long loss;
        for (k = 0; k < n_saves; k++) {
            ride.passes_on += 400 + rnd() % 5000;
            // power lost in each of the NP page operations of this save, then the real save
            for (loss = 0; loss <= NP; loss++) {
                memcpy(snap, diag_host_flash, sizeof(snap));
                static diag_save_t trial;
                static diag_ride_t ride0;
                trial = sv;
                ride0 = ride;
                arm(-1, (loss < NP) ? loss : -1);
                if (setjmp(power_lost) == 0) {
                    diag_save_start(&trial, 1, 0, 0, 0, now_ms);
                    uint8_t r = run_save(&trial, -1);
                    CHECK(loss == NP && (r & DIAG_SAVE_R_SUM_OK) && ops == NP, "save did not end well (result %02X, %ld pages)", r, ops);
                    sv = trial;
                    last_content[session] = ride.passes_on;
                    saves++;
                    CHECK(newest_of(session) == ride.passes_on, "the record just saved is not the session's newest");
                } else {
                    // power is back: what does the flash hold?
                    losses++;
                    CHECK(newest_of(session) == last_content[session], "boot %d save %d, power lost in page %ld: the session's last record is gone (%u, wanted %u)",
                          boot, k, loss, (unsigned) newest_of(session), (unsigned) last_content[session]);
                    int kept = 0;
                    // one place is being rewritten when the power goes: all but one of the older sessions' places still hold theirs
                    for (uint32_t s = session; s-- > 1 && s + KEPT > session; ) kept += newest_of(s) == last_content[s];
                    CHECK(kept >= (((int) session > KEPT - 1) ? KEPT - 1 : (int) session - 1), "power loss: only %d of the last sessions kept", kept);
                    diag_save_t after;
                    diag_save_scan(&after);
                    // a session that has a record keeps its number for itself; one that lost its very
                    // first save left nothing behind, so its number is free again
                    CHECK(last_content[session] ? (after.cur_session > session) : (after.cur_session == session),
                          "after a power loss the next power-on gets session %u (this one: %u)", (unsigned) after.cur_session, (unsigned) session);
                    memcpy(diag_host_flash, snap, sizeof(snap));    // back to before the loss: the ride goes on
                    ride = ride0;
                }
            }
        }
        // the KEPT sessions before this one are all still there with their last record
        int kept = 0, want = 0;
        for (uint32_t s = session; s-- > 1 && s + KEPT + 1 > session; ) { want++; kept += newest_of(s) == last_content[s]; }
        CHECK(kept == want, "boot %d: %d of the %d sessions before it kept", boot, kept, want);
    }
    printf("ride summary: 30 power-ons, %ld saves, power lost in every page of every save (%ld times): the session's last\n"
           "  record always survives; a finished save is the newest; the %d sessions before the running one are kept\n", saves, losses, KEPT);
    FILE *f = fopen("region_store.bin", "wb");
    if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
}

// ---- 3. capture save ----------------------------------------------------------------------
static void captures(void)
{
    static uint8_t snap[sizeof(diag_host_flash)], good[sizeof(buf)];
    static diag_save_t sv;
    // both slots hold a capture, the summary places are full (left by summaries())
    arm(-1, -1);
    for (uint8_t s = 0; s < 2; s++) {
        new_capture();
        diag_save_scan(&sv);
        diag_save_start(&sv, 0, 1, s, 1, now_ms);
        CHECK(run_save(&sv, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_CAP_OK) && ops == CAP_OPS * (s + 1), "capture save to slot %d", s);
    }
    diag_save_scan(&sv);
    CHECK(sv.slot_valid[0] && sv.slot_valid[1], "slots not valid after two saves");
    memcpy(snap, diag_host_flash, sizeof(snap));
    const size_t sum_off = DIAG_SUM_BASE - DIAG_FLASH_START;
    static long cases;
    cases = 0;
    static uint8_t s;
    static int mode;
    static long at;
    static size_t other, own;
    for (s = 0; s < 2; s++) {
        other = (size_t) (1 - s) * DIAG_SLOT_PAGES * DIAG_PAGE_BYTES;
        own = (size_t) s * DIAG_SLOT_PAGES * DIAG_PAGE_BYTES;
        for (mode = 0; mode < 3; mode++) {              // 0 a page fails, 1 power lost, 2 the bike moves
            for (at = 0; at < CAP_OPS; at++, cases++) {
                memcpy(diag_host_flash, snap, sizeof(snap));
                diag_save_scan(&sv);
                new_capture();
                memcpy(good, buf, sizeof(good));
                memset(&ride, 0, sizeof(ride));
                ride.passes_on = 777777;
                arm(-1, -1);
                static uint8_t r;
                r = 0;
                if (setjmp(power_lost) == 0) {
                    // a Save with both: the summary goes first (NP page operations), then the capture
                    diag_save_start(&sv, 1, 1, s, 1, now_ms);
                    fail_at = (mode == 0) ? at + NP : -1;
                    loss_at = (mode == 1) ? at + NP : -1;
                    r = run_save(&sv, (mode == 2) ? at + NP : -1);
                    CHECK((r & DIAG_SAVE_R_SUM_OK) && (r & DIAG_SAVE_R_CAP_FAIL) && !(r & DIAG_SAVE_R_CAP_OK), "slot %d mode %d page %ld: result %02X", s, mode, at, r);
                    // (M42) the bike moved: no page operation after the one refused - the write is abandoned there
                    if (mode == 2) CHECK(ops == at + NP, "slot %d page %ld: %ld page operations after the bike moved", s, at, ops - (at + NP));
                }
                // after it (and after a restart): summary there, other slot as it was, own slot never "valid" with wrong data
                CHECK(newest_of(sv.cur_session) == 777777, "slot %d mode %d page %ld: the summary written before the capture is not there", s, mode, at);
                CHECK(!memcmp(diag_host_flash + other, snap + other, DIAG_SLOT_PAGES * DIAG_PAGE_BYTES), "the other slot changed");
                diag_save_t after;
                diag_save_scan(&after);
                CHECK(after.slot_valid[1 - s], "the other slot is no longer valid");
                if (at == 0 && mode != 1) {
                    // stopped before the first page of the capture: the old capture is still there
                    CHECK(after.slot_valid[s] && !memcmp(diag_host_flash + own, snap + own, DIAG_SLOT_PAGES * DIAG_PAGE_BYTES), "old capture lost before any page");
                } else {
                    CHECK(!after.slot_valid[s], "slot %d mode %d page %ld: a half-written slot reads as valid", s, mode, at);
                }
                // the summary places: only the one place the summary save wrote may differ
                int changed = 0;
                for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) changed += memcmp(diag_host_flash + sum_off + p * DIAG_RIDE_BYTES, snap + sum_off + p * DIAG_RIDE_BYTES, DIAG_RIDE_BYTES) != 0;
                CHECK(changed == 1, "%d summary places changed", changed);
            }
        }
        // and the save that is not disturbed
        memcpy(diag_host_flash, snap, sizeof(snap));
        diag_save_scan(&sv);
        new_capture();
        arm(-1, -1);
        diag_save_start(&sv, 1, 1, s, 1, now_ms);
        uint8_t r = run_save(&sv, -1);
        CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK | DIAG_SAVE_R_CAP_OK) && ops == CAP_OPS + NP, "undisturbed Save: result %02X, %ld pages", r, ops);
        diag_save_t after;
        diag_save_scan(&after);
        CHECK(after.slot_valid[s] && slot_holds_capture(own), "undisturbed Save: slot content");
    }
    printf("capture save: a page failing, power lost, or the bike moving at each of the %ld pages, both slots (%ld cases):\n"
           "  the summary (written first) is there, the other slot and all other summary places are untouched,\n"
           "  the slot being written never reads as valid unless complete\n", CAP_OPS, cases);
}

// ---- 4. automatic save --------------------------------------------------------------------
static void automatic(void)
{
    diag_auto_t a;
    memset(&a, 0, sizeof(a));
    uint32_t t = 0;
    int due = 0;
    for (; t < 60000; t += 3) due += diag_auto_due(&a, t, 1, 399);              // no drive-on time worth a record
    CHECK(due == 0, "automatic save without drive-on time");
    for (due = 0; t < 120000; t += 3) due += diag_auto_due(&a, t, 0, 5000);      // riding
    CHECK(due == 0, "automatic save while riding");
    uint32_t t_stop = t, t_due = 0;
    for (due = 0; t < 180000; t += 3) if (diag_auto_due(&a, t, 1, 5000)) { due++; if (!t_due) t_due = t; a.saved_on_passes = 5000; }
    CHECK(due == 1 && t_due - t_stop >= 5000 && t_due - t_stop < 5010, "at a stop: %d saves, first after %u ms", due, (unsigned) (t_due - t_stop));
    for (due = 0; t < 240000; t += 3) due += diag_auto_due(&a, t, (t / 3) % 2000 < 1990, 6999);   // short moves, under 10 s more drive-on time
    CHECK(due == 0, "automatic save with less than 10 s of new drive-on time");
    for (due = 0; t < 300000; t += 3) if (diag_auto_due(&a, t, 1, 7000)) { due++; a.saved_on_passes = 7000; }
    CHECK(due == 1, "automatic save after 10 s more drive-on time: %d", due);
    // a save that fails is tried again only after another full standstill time
    for (due = 0; t < 320000; t += 3) due += diag_auto_due(&a, t, 1, 20000);
    CHECK(due >= 3 && due <= 4, "retries of a failing automatic save in 20 s: %d", due);

    // the rider starts before each page of an automatic save
    static uint8_t snap[sizeof(diag_host_flash)];
    memcpy(snap, diag_host_flash, sizeof(snap));
    for (long at = 0; at < NP; at++) {
        memcpy(diag_host_flash, snap, sizeof(snap));
        diag_save_t sv;
        diag_save_scan(&sv);
        memset(&ride, 0, sizeof(ride));
        ride.passes_on = 1111;
        arm(-1, -1);
        diag_save_start(&sv, 1, 0, 0, 0, now_ms);
        CHECK(run_save(&sv, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "first automatic save");
        ride.passes_on = 2222;
        arm(-1, -1);
        diag_save_start(&sv, 1, 0, 0, 0, now_ms);
        uint8_t r = run_save(&sv, at);
        CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_FAIL) && ops == at, "rider starts before page %ld: result %02X, %ld pages written", at, r, ops);
        CHECK(sv.phase == 0 && !sv.manual, "save machine not idle after giving up");
        CHECK(newest_of(sv.cur_session) == 1111, "rider starts before page %ld: the session's previous record is gone", at);
        ride.passes_on = 3333;
        arm(-1, -1);
        diag_save_start(&sv, 1, 0, 0, 0, now_ms);
        CHECK(run_save(&sv, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && newest_of(sv.cur_session) == 3333, "the save at the next stop");
    }
    printf("automatic save: due after 5 s at standstill and 2 s (first) / 10 s more (later) of drive-on time, never while moving;\n"
           "  the rider starting before any of its page operations: no further page is written, the previous record stands,\n"
           "  the save at the next stop succeeds\n");
}

// ---- 6. a record place with a failing page (M12, second independent review F3) -------------
static uint8_t one_save(diag_save_t *sv, uint32_t passes_on)
{
    ride.passes_on = passes_on;
    arm(-1, -1);
    diag_save_start(sv, 1, 0, 0, 0, now_ms);
    return run_save(sv, -1);
}

static diag_ride_t flash_record(unsigned p)
{
    diag_ride_t r;
    memcpy(&r, DIAG_FLASH_PTR(DIAG_SUM_ADDR(p)), sizeof(r));
    return r;
}

static void bad_places(void)
{
    long cases = 0;
    for (int wrong = 0; wrong < 2; wrong++) for (unsigned b = 0; b < DIAG_SUM_PLACES; b++, cases++) {
        const unsigned bit = 1u << b;
        memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
        bad_fail = wrong ? 0 : bit; bad_wrong = wrong ? bit : 0; ops_bad = 0;
        uint32_t content = 1000;
        long tried_first_boot = 0;
        for (int boot = 1; boot <= 6; boot++) {
            diag_save_t sv;
            diag_save_scan(&sv);
            CHECK((int) sv.cur_session == boot, "bad place %u: power-on %d got session %u", b, boot, (unsigned) sv.cur_session);
            // from the second power-on the mark is known before the first save
            if (boot >= 2 && tried_first_boot) CHECK(sv.suspect == bit, "bad place %u, power-on %d: suspect %02X", b, boot, sv.suspect);
            memset(&ride, 0, sizeof(ride));
            long bad0 = ops_bad;
            for (int k = 0; k < 6; k++) {
                long before = ops_bad;
                uint8_t r = one_save(&sv, ++content);
                CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "bad place %u (%s), power-on %d save %d: result %02X", b, wrong ? "wrong data" : "page fails", boot, k, r);
                CHECK(newest_of(sv.cur_session) == content, "bad place %u, power-on %d save %d: the record is not the session's newest", b, boot, k);
                CHECK(ride.saves == k + 1 && flash_record((unsigned) sv.cur_place).saves == k + 1, "bad place %u: saves %u after %d successful saves", b, ride.saves, k + 1);
                if (ops_bad != before) {
                    CHECK(sv.failed == bit, "bad place %u: tried and failed, but failed mask %02X", b, sv.failed);
                    // the record written right after it carries the mark
                    CHECK(flash_record((unsigned) sv.cur_place).store_failed == bit, "bad place %u: the record after the failure does not carry the mark", b);
                }
                CHECK(!sv.valid[b], "bad place %u reads as valid", b);
            }
            // tried in this power-on at most once: 1 operation when the page fails, a whole place when it takes wrong data
            long tried = ops_bad - bad0;
            CHECK(tried == 0 || tried == (wrong ? NP : 1), "bad place %u, power-on %d: %ld page operations on the bad place", b, boot, tried);
            if (boot == 1) { CHECK(tried > 0, "bad place %u was never tried in 6 saves of the first power-on", b); tried_first_boot = tried; }
            // the session before this one is still there
            if (boot >= 2) CHECK(newest_of(sv.cur_session - 1) == content - 6, "bad place %u, power-on %d: the session before is gone", b, boot);
        }
        // the place is repaired: within one power-on it is used again and the mark goes
        bad_fail = 0; bad_wrong = 0;
        diag_save_t sv;
        diag_save_scan(&sv);
        CHECK(sv.suspect == bit, "bad place %u before the repair: suspect %02X", b, sv.suspect);
        memset(&ride, 0, sizeof(ride));
        for (int k = 0; k < 4; k++) CHECK(one_save(&sv, ++content) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "save after the repair");
        CHECK(sv.valid[b] && sv.suspect == 0 && sv.failed == 0, "bad place %u after the repair: valid %d suspect %02X", b, sv.valid[b], sv.suspect);
        CHECK(flash_record((unsigned) sv.cur_place).store_failed == 0, "the mark is still in the newest record after the repair");
    }
    // every place bad: one attempt each, then nothing in flash is touched any more
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    bad_fail = (1u << DIAG_SUM_PLACES) - 1u; bad_wrong = 0; ops_bad = 0;
    diag_save_t sv;
    diag_save_scan(&sv);
    memset(&ride, 0, sizeof(ride));
    uint8_t r = one_save(&sv, 5);
    CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_FAIL) && ops == (long) DIAG_SUM_PLACES && ride.saves == 0, "all places bad: result %02X, %ld operations, saves %u", r, ops, ride.saves);
    r = one_save(&sv, 6);
    CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_FAIL) && ops == 0 && sv.phase == 0, "all places bad, second save: result %02X, %ld operations", r, ops);
    // one good place only: the first save of a power-on is written, the next has nowhere to go
    // (the newest record is never overwritten) and fails without touching the flash
    for (unsigned g = 0; g < DIAG_SUM_PLACES; g++) {
        memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
        bad_fail = ((1u << DIAG_SUM_PLACES) - 1u) & ~(1u << g);
        diag_save_scan(&sv);
        memset(&ride, 0, sizeof(ride));
        CHECK(one_save(&sv, 70) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && sv.cur_place == (int8_t) g, "one good place %u: first save", g);
        r = one_save(&sv, 71);
        r |= one_save(&sv, 72);
        CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_FAIL) && newest_of(sv.cur_session) == 70 && ride.saves == 1, "one good place %u: later saves (result %02X)", g, r);
    }
    bad_fail = 0;
    // the bike moving in the middle of a save marks nothing
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    diag_save_scan(&sv);
    memset(&ride, 0, sizeof(ride));
    for (long at = 0; at < NP; at++) {
        ride.passes_on = 900;
        arm(-1, -1);
        diag_save_start(&sv, 1, 0, 0, 0, now_ms);
        r = run_save(&sv, at);
        CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_FAIL) && sv.failed == 0 && ride.saves == 0, "bike moves before page %ld: result %02X, failed mask %02X", at, r, sv.failed);
    }
    printf("failing record place (%ld cases: each of the %u places, page operations failing or leaving wrong data, 6 power-ons\n"
           "  of 6 saves): every save succeeds in another place, the bad place is tried at most once per power-on, the records\n"
           "  carry the mark, the session before is kept; a repaired place is used again and the mark goes; all places bad:\n"
           "  one attempt each, then the save fails without a page operation; the bike moving marks nothing\n", cases, (unsigned) DIAG_SUM_PLACES);
}

// ---- 7. records of an older version in the places at power-on (M12) -------------------------
static void old_versions(void)
{
    long cases = 0;
    // which places hold an old record: every combination; the others are erased
    for (unsigned mask = 1; mask < (1u << DIAG_SUM_PLACES); mask++, cases++) {
        memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
        static uint8_t old[DIAG_SUM_PLACES][DIAG_RIDE_BYTES];
        for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) {
            if (!(mask & (1u << p))) continue;
            // a record as builds before 47 wrote it: the magic number, version 1 or 2, a session and a
            // save number where they are today, and a checksum that is right for the whole record -
            // only the version makes it "not ours"
            diag_ride_t r;
            for (unsigned i = 0; i < sizeof(r); i++) ((uint8_t *) &r)[i] = (uint8_t) rnd();
            r.magic = DIAG_RIDE_MAGIC;
            r.version = (uint16_t) (1u + ((p + mask) & 1u));
            r.session = 40 + p;
            r.gen = 900 + p;
            r.crc = diag_crc(0xFFFF, (const uint8_t *) &r, DIAG_RIDE_CRC_OFFSET);
            memcpy(old[p], &r, sizeof(r));
            memcpy(&diag_host_flash[DIAG_SUM_ADDR(p) - DIAG_FLASH_START], &r, sizeof(r));
        }
        diag_save_t sv;
        diag_save_scan(&sv);
        int any_valid = 0;
        for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) any_valid |= sv.valid[p];
        CHECK(!any_valid && sv.cur_session == 1 && sv.next_gen == 1 && sv.suspect == 0, "old records (mask %X): scan found valid %d, session %u, gen %u, suspect %02X",
              mask, any_valid, (unsigned) sv.cur_session, (unsigned) sv.next_gen, sv.suspect);
        memset(&ride, 0, sizeof(ride));
        for (unsigned k = 0; k < 6; k++) {
            uint8_t r = one_save(&sv, 100 + k);
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NP, "old records (mask %X) save %u: result %02X, %ld operations", mask, k, r, ops);
            CHECK(newest_of(1) == 100 + k, "old records (mask %X) save %u: not the newest", mask, k);
            // the places are taken from the lowest up, one per save: an old record further up is still there, byte for byte
            for (unsigned p = k + 1; p < DIAG_SUM_PLACES; p++) {
                if (mask & (1u << p)) CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_SUM_ADDR(p)), old[p], DIAG_RIDE_BYTES), "old records (mask %X): place %u changed by save %u", mask, p, k);
            }
        }
        diag_save_scan(&sv);
        CHECK(sv.cur_session == 2, "old records (mask %X): the next power-on gets session %u", mask, (unsigned) sv.cur_session);
    }
    printf("records of an older version (1 or 2, checksum right) in any combination of the places at power-on (%ld cases):\n"
           "  none is taken as a record, the session count starts at 1, the saves overwrite them from the lowest place up,\n"
           "  one per save - an old record is in flash until its place is needed\n", cases);
}

// ---- M14 item 4: the extension page (high-speed cells) ---------------------------------
#if DIAG_REG_VARIANT
#include "store_test_regp.h"
#if DIAG_L2_REC
#include "store_test_l2.h"
#endif
#else
static diag_ext_t ext;
static uint16_t ext_build = 0;  // build number written into the records of ext_save()
// what the flash holds in extension place p: 0 = no valid page, else its marker (cell[0][0].n); *session, *gen as stored
static uint32_t ext_in_flash(unsigned p, uint32_t *session, uint32_t *gen)
{
    diag_ext_t x;
    memcpy(&x, DIAG_FLASH_PTR(DIAG_EXT_ADDR(p)), sizeof(x));
    if (x.magic != DIAG_EXT_MAGIC) return 0;
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < DIAG_EXT_CRC_OFFSET; i++) crc16_real(((const uint8_t *) &x)[i], &c);
    if (c != x.crc) return 0;
    if (session) *session = x.session;
    if (gen) *gen = x.gen;
    return x.cell[0][0].n;
}
static uint8_t ext_save(diag_save_t *sv, uint32_t marker, long fail, long loss, long still_until)
{
    memset(&ride, 0, sizeof(ride));
    ride.passes_on = marker;
    ride.build_id = ext_build;
    memset(&ext, 0, sizeof(ext));
    ext.cell[0][0].n = marker;
    ext.cell[0][0].erps_sum = 240u * marker;    // a mean speed inside the cell, for decode.py
    ext.cell[3][1].vq_sum = -(int32_t) marker;
    arm(fail, loss);
    diag_save_start(sv, 1, 0, 0, 0, now_ms);
    return run_save(sv, still_until);
}
static void test_ext(void)
{
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    uint32_t prev_last = 0;     // marker of the previous power-on's last save
    int prev_place = -1;
    for (int boot = 0; boot < 6; boot++) {
        diag_save_t sv;
        diag_save_scan(&sv);
        sv.ext = &ext;
        int own = -1;
        for (uint32_t k = 1; k <= 3; k++) {
            uint32_t marker = 1000u * (uint32_t) (boot + 1) + k, session = 0, gen = 0;
            uint8_t r = ext_save(&sv, marker, -1, -1, -1);
            CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NP + 1, "power-on %d save %u with the extension page: result %02X, %ld operations", boot, k, r, ops);
            CHECK(newest_of(sv.cur_session) == marker, "power-on %d save %u: the record", boot, k);
            unsigned p = sv.ext_place;
            CHECK(ext_in_flash(p, &session, &gen) == marker && session == sv.cur_session && gen == sv.next_gen - 1u,
                  "power-on %d save %u: extension page not in place %u with the record's session and number", boot, k, p);
            CHECK(own < 0 || own == (int) p, "power-on %d: the session's extension page changed place", boot);
            own = (int) p;
            if (boot > 0) {
                CHECK((int) p != prev_place && ext_in_flash(1u - p, 0, 0) == prev_last, "power-on %d save %u: the page of the power-on before is gone", boot, k);
            }
            CHECK(sv.ext_saves == k, "extension saves counted");
        }
        prev_last = 1000u * (uint32_t) (boot + 1) + 3u;
        prev_place = own;
    }
    // the page operation of the extension page fails, loses power, or the bike moves before it:
    // the record of that save is valid and newest, the other extension place is untouched, and the next save repairs it
    static uint8_t snap[sizeof(diag_host_flash)];
    memcpy(snap, diag_host_flash, sizeof(snap));
    long cases = 0;
    for (int mode = 0; mode < 3; mode++) {
        for (int first = 0; first < 2; first++) {      // 1: the session has no extension page yet
            memcpy(diag_host_flash, snap, sizeof(snap));
            diag_save_t sv;
            diag_save_scan(&sv);
            sv.ext = &ext;
            if (!first) CHECK(ext_save(&sv, 7001, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "save before the disturbed one");
            // the place the disturbed save will write to: the session's own, or (first save of the session) not the newest other page's
            volatile unsigned other = first ? (unsigned) prev_place : 1u - sv.ext_place;
            static uint8_t before[2 * DIAG_PAGE_BYTES];
            memcpy(before, DIAG_FLASH_PTR(DIAG_EXT_BASE), sizeof(before));
            uint8_t r = 0;
            if (setjmp(power_lost) == 0) {
                r = ext_save(&sv, 7002, (mode == 0) ? NP : -1, (mode == 1) ? NP : -1, (mode == 2) ? NP : -1);
                CHECK(mode != 1, "power was not lost");
                CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "extension page %s: the record's result %02X", mode ? "not written (bike moved)" : "failed", r);
                CHECK(sv.phase == 0, "save machine not idle");
            }
            diag_save_t after;
            diag_save_scan(&after);
            after.ext = &ext;
            CHECK(newest_of(after.cur_session - 1u) == 7002, "mode %d: the record written before the extension page is not the newest valid one", mode);
            CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_EXT_ADDR(other)), before + other * DIAG_PAGE_BYTES, DIAG_PAGE_BYTES) && ext_in_flash(other, 0, 0) != 0,
                  "mode %d: the other extension place changed", mode);
            if (mode == 1) {
                // THE LIMIT OF THE RULE (diag_store.h): the page is rewritten in place, so power lost in its one page
                // operation leaves no valid page for this session - also not the one of its earlier save
                CHECK(ext_in_flash(1u - other, 0, 0) == 0, "power lost in the extension page: a half-written page reads as valid");
            } else {
                CHECK(!memcmp(DIAG_FLASH_PTR(DIAG_EXT_ADDR(1u - other)), before + (1u - other) * DIAG_PAGE_BYTES, DIAG_PAGE_BYTES),
                      "mode %d: the place changed although the page operation did not happen", mode);
            }
            // the next power-on saves and has a valid page
            CHECK(ext_save(&after, 7100, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ext_in_flash(after.ext_place, 0, 0) == 7100, "mode %d: the save after it", mode);
            cases++;
        }
    }
    // no extension buffer: the save is the one of the builds before 91
    diag_save_t sv;
    diag_save_scan(&sv);
    memcpy(snap, diag_host_flash, sizeof(snap));
    memset(&ride, 0, sizeof(ride));
    ride.passes_on = 9;
    arm(-1, -1);
    diag_save_start(&sv, 1, 0, 0, 0, now_ms);
    CHECK(run_save(&sv, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NP
          && !memcmp(diag_host_flash + (DIAG_EXT_BASE - DIAG_FLASH_START), snap + (DIAG_EXT_BASE - DIAG_FLASH_START), 2 * DIAG_PAGE_BYTES),
          "without an extension buffer nothing is written to the extension places");
    printf("extension page: 6 power-ons of 3 saves - one more page operation per save, after the record; the session's page stays in its\n"
           "  place, the page of the power-on before is kept; page failing / power lost / bike moving at that operation (%ld cases):\n"
           "  the record of that save is valid, the other extension place untouched, the next save writes a valid page\n", cases);
}

// ---- 8. (M16) first start of a build with the region 0x2000 higher ----------------------------
// The old layout (builds up to 107 / 108 / 110) had the same region 0x2000 lower. A region full of
// valid things - two captures, four records, two extension pages - is built with the store itself
// (nothing in it depends on the address), then laid where the old layout had it:
//   old 0x1000A000 ... 0x1000EFFF; new region 0x1000C000 ... 0x10010FFF
// so the new region's first 0x3000 bytes hold the old region's bytes 0x2000 ... 0x4FFF and its last
// 0x2000 bytes are what the flash held behind the old region: blank.
#define MOVE_UP 0x2000u
static void check_fresh_region(const char *what, int stale)
{
    static diag_save_t sv;
    diag_save_scan(&sv);
    sv.ext = &ext;
    CHECK(!sv.slot_valid[0] && !sv.slot_valid[1], "%s: a slot is taken as valid", what);
    unsigned valid = 0;
    for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) valid += sv.valid[p];
    CHECK(valid == 0 && sv.cur_session == 1 && sv.next_gen == 1 && sv.suspect == 0,
          "%s: records %u, session %u, number %u, suspect %02X", what, valid, (unsigned) sv.cur_session, (unsigned) sv.next_gen, sv.suspect);
    int blank = 1;
    for (uint32_t a = DIAG_SUM_BASE; a < DIAG_FLASH_END; a++) blank &= (*DIAG_FLASH_PTR(a) == 0xFF);
    CHECK(blank, "%s: record or extension places not blank", what);
    CHECK(ext_in_flash(0, NULL, NULL) == 0 && ext_in_flash(1, NULL, NULL) == 0, "%s: an extension page is taken as valid", what);
    if (stale) {
        int any0 = 0, any1 = 0;
        for (unsigned i = 0; i < DIAG_PAGE_BYTES; i++) {
            any0 |= (*DIAG_FLASH_PTR(DIAG_SLOT_BASE(0) + i) != 0xFF);
            any1 |= (*DIAG_FLASH_PTR(DIAG_SLOT_BASE(1) + i) != 0xFF);
        }
        CHECK(any0 && any1, "%s: the test meant old data to lie at both header pages", what);
    }
    // the first saves: record with its extension page, then a capture to each slot
    uint8_t r = ext_save(&sv, 4711u, -1, -1, -1);
    uint32_t session = 0, gen = 0;
    CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK) && ops == NP + 1, "%s: first record save: result %02X, %ld operations", what, r, ops);
    CHECK(newest_of(1) == 4711u, "%s: the first record is not found as session 1", what);
    CHECK(ext_in_flash(sv.ext_place, &session, &gen) == 4711u && session == 1 && gen == 1, "%s: the first extension page", what);
    for (uint8_t s = 0; s < 2; s++) {
        new_capture();
        arm(-1, -1);
        diag_save_start(&sv, 0, 1, s, 1, now_ms);
        r = run_save(&sv, -1);
        CHECK(r == (DIAG_SAVE_DONE | DIAG_SAVE_R_CAP_OK) && ops == 34, "%s: capture save to slot %d: result %02X, %ld operations", what, s, r, ops);
    }
    diag_save_scan(&sv);
    CHECK(sv.slot_valid[0] && sv.slot_valid[1] && sv.cur_session == 2 && sv.next_gen == 2, "%s: after the first saves", what);
}
static void moved_region(void)
{
    static uint8_t old[sizeof(diag_host_flash)];
    static diag_save_t sv;
    // a full region as an older build leaves it
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    for (int boot = 0; boot < 5; boot++) {
        diag_save_scan(&sv);
        sv.ext = &ext;
        for (uint32_t k = 1; k <= 2; k++) CHECK(ext_save(&sv, 100u * (uint32_t) (boot + 1) + k, -1, -1, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_SUM_OK), "filling the old region");
    }
    for (uint8_t s = 0; s < 2; s++) {
        new_capture();
        arm(-1, -1);
        diag_save_start(&sv, 0, 1, s, 1, now_ms);
        CHECK(run_save(&sv, -1) == (DIAG_SAVE_DONE | DIAG_SAVE_R_CAP_OK), "filling the old region: slot %d", s);
    }
    diag_save_scan(&sv);
    unsigned valid = 0;
    for (unsigned p = 0; p < DIAG_SUM_PLACES; p++) valid += sv.valid[p];
    CHECK(sv.slot_valid[0] && sv.slot_valid[1] && valid == DIAG_SUM_PLACES && ext_in_flash(0, NULL, NULL) && ext_in_flash(1, NULL, NULL),
          "the old region is not full of valid things");
    memcpy(old, diag_host_flash, sizeof(old));
    // (a) the flashing tool wrote only the image: everything from 0x1000C000 up is as the old build left it
    memcpy(diag_host_flash, old + MOVE_UP, sizeof(old) - MOVE_UP);
    memset(diag_host_flash + sizeof(old) - MOVE_UP, 0xFF, MOVE_UP);
    // where the old things lie now, in the new region's terms
    const uint32_t old_slot1 = DIAG_SLOT_BASE(1) - MOVE_UP, old_sum = DIAG_SUM_BASE - MOVE_UP, old_ext = DIAG_EXT_BASE - MOVE_UP;
    CHECK(DIAG_SLOT_BASE(0) == old_slot1 - DIAG_PAGE_BYTES && DIAG_SLOT_BASE(1) == old_sum - DIAG_PAGE_BYTES,
          "the new header pages are not the last data pages of the old slots");
    CHECK(old_sum > DIAG_SLOT_BASE(1), "the old records do not lie inside the new slot 1");
    CHECK(old_ext + DIAG_EXT_PLACES * DIAG_PAGE_BYTES <= DIAG_SLOT_BASE(1) + DIAG_SLOT_PAGES * DIAG_PAGE_BYTES,
          "old records or extension pages reach beyond the new slot 1");
    ext_build = 112;    // decode.py takes the layout from the build number
    check_fresh_region("old things left in place", 1);
    ext_build = 0;
    FILE *f = fopen("region_moved.bin", "wb");
    if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
    // (b) the flashing tool erased the whole flash
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    check_fresh_region("flash all blank", 0);
    printf("first start after the region moved up by 0x%X (M16): with everything of the old layout left in place the new header\n"
           "  pages (0x%08X, 0x%08X) hold the last data page of the old slot 0 and of the old slot 1; the old slot 1's header,\n"
           "  the old records (from 0x%08X) and extension pages (from 0x%08X) lie inside the new slots' data pages. Found: no capture,\n"
           "  no record, no extension page; record and extension places blank; session 1, save number 1. The first record save\n"
           "  with its extension page and a capture save to each slot end valid. The same with the whole flash blank.\n",
           (unsigned) MOVE_UP, (unsigned) DIAG_SLOT_BASE(0), (unsigned) DIAG_SLOT_BASE(1), (unsigned) old_sum, (unsigned) old_ext);
}

#endif /* !DIAG_REG_VARIANT */

int main(void)
{
    printf("flash store host test - firmware files diag_store.h, diag_store.c (-DDIAG_HOST)\n");
    commands();
    summaries();
    captures();
    automatic();
    bad_places();
    old_versions();
#if DIAG_REG_VARIANT
    printf("THIS IS THE STORE AS THE REG IMAGE HAS IT (-DDIAG_REG_VARIANT=1): everything above ran on it unchanged.\n");
#if DIAG_REGP_SAVE
    test_regp();
#else
    printf("THE REGULATOR'S PAGE IS NOT SAVED (-DDIAG_REGP_SAVE=0, build 549): the extension page, then the trip page\n");
    test_noregp();
#endif
    test_low();
#if !DIAG_REGP_SAVE
    CHECK(ops_regp == 0, "%ld page operations at a regulator place", ops_regp);
    printf("no page operation at a regulator place in the whole run (%ld)\n", ops_regp);
#endif
#if DIAG_L2_REC
    test_l2();
#endif
#else
    test_ext();
    moved_region();
    CHECK(ops_low == 0, "%ld operations below the region in a non-reg image", ops_low);
    printf("non-reg image: no operation below the region (%ld); its flash routines refuse it (DIAG_WRITE_LOW = the region's start)\n", ops_low);
#endif
    CHECK(passes_both == 0, "%ld passes of the save machine did a page operation AND a checksum", passes_both);
    printf("watchdog rule: no pass of the save machine does a page operation and a checksum (%ld such passes)\n", passes_both);
    printf("%s (%d failures)\n", fails ? "FAILED" : "ALL OK", fails);
    return fails ? 1 : 0;
}
