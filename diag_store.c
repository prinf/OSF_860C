// SPDX-License-Identifier: GPL-3.0-only
/*
 * Diagnostics flash store: summary places, capture slots, the save machine, command
 * freshness, the automatic save (diag_store.h has the rules). No hardware access;
 * tools/diag/store_test.c runs this file against a simulated flash.
 */
#ifndef DIAG_HOST
#include "main.h"     // DIAG_BUILD
#endif
#if defined(DIAG_HOST) || DIAG_BUILD
#include <stddef.h>
#include <string.h>
#include "diag_store.h"
#if DIAG_SAVE_SLICE && defined(DIAG_HOST)
// K4 (C5's review): in EVERY host harness that runs a save: more than a page of checksum or compare in one pass, or in
// one call, ends the run
#include <stdio.h>
#include <stdlib.h>
static uint32_t diag_pass_bytes;
static void diag_pass(uint32_t n)
{
    diag_pass_bytes += n;
    if (n && (diag_pass_bytes <= DIAG_PAGE_BYTES)) return;
    printf("FAIL: the save: %u B in a call, %u B in a pass (at most %u)\n", (unsigned) n, (unsigned) diag_pass_bytes, (unsigned) DIAG_PAGE_BYTES);
    fflush(stdout);
    abort();
}
#define DIAG_PASS(n) diag_pass(n)
#define DIAG_PASS_START() (diag_pass_bytes = 0)
#else
#define DIAG_PASS(n)
#define DIAG_PASS_START()
#endif
#ifndef FOC_REL_ON
#error "FOC_REL_ON must come from diag_store.h"
#endif
#if FOC_REL_ON
#define FOC_REL_DECL_ONLY
#if DIAG_L2_REC
#include "foc_l2.h"       // M42: the L2 record's capture pages (diag.c l2_ram; the host test has its own)
extern l2_t l2_ram;
#endif
#if DIAG_L2H
#include "foc_l2h.h"      // M42 image 2: the hall cure's counters into the trip page (diag.c l2h_ram; the host test has its own)
extern l2h_t l2h_ram;
#endif
#include "foc_rel.h"      // M22: foc_rel (systick.c; the host test has its own) - no pointer in diag_sv: RAM is full
#define DIAG_REL_BYTES ((const uint8_t *) &foc_rel)
#endif
#if TQ_LIM_ON
#define TQ_LIM_DECL_ONLY
#include "tq_lim.h"       // M26: tq_lim (systick.c; the host test has its own)
#if TQ_KSUM
#include "ksum.h"         // M37 commit 3: z_zz_ksum (systick.c; the host test has its own)
#endif
extern tq_lim_t tq_lim;
extern tq_grade_t z_tq_grade;                 // M29 item 6 (systick.c)
#define DIAG_TQ_BYTES ((const uint8_t *) &tq_lim + TQ_LIM_RECORD_OFFSET)
typedef char diag_tq_check[((DIAG_TRIP_TQ_OFFSET == DIAG_TRIP_REC_OFFSET + FOC_REL_RECORD_BYTES)
    && (DIAG_TRIP_GRADE_OFFSET == DIAG_TRIP_TQ_OFFSET + TQ_LIM_RECORD_BYTES + 1u)
#if TQ_PED_REC && DIAG_L2H
    && (DIAG_TRIP_PED_OFFSET == DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES)
    && (DIAG_TRIP_L2H_OFFSET == DIAG_TRIP_PED_OFFSET + TQ_PED_RECORD_BYTES)
    && (DIAG_TRIP_REC_BYTES == FOC_REL_RECORD_BYTES + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES + TQ_PED_RECORD_BYTES + L2H_RECORD_BYTES)
    && (DIAG_TRIP_L2H_OFFSET + L2H_RECORD_BYTES <= DIAG_PAGE_BYTES)) ? 1 : -1];
extern tq_ped_t z_zz_ped;                     // M37 commit 2 (systick.c)
#elif TQ_PED_REC
    && (DIAG_TRIP_PED_OFFSET == DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES)
    && (DIAG_TRIP_REC_BYTES == FOC_REL_RECORD_BYTES + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES + TQ_PED_RECORD_BYTES)
    && (DIAG_TRIP_PED_OFFSET + TQ_PED_RECORD_BYTES <= DIAG_PAGE_BYTES)) ? 1 : -1];
extern tq_ped_t z_zz_ped;                     // M37 commit 2 (systick.c)
#elif TQ_KSUM
    && (DIAG_TRIP_KSUM_OFFSET == DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES)
    && (DIAG_TRIP_KFROZEN_OFFSET == DIAG_TRIP_KSUM_OFFSET + KSUM_RECORD_BYTES)
    && (DIAG_TRIP_REC_BYTES == FOC_REL_RECORD_BYTES + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES + KSUM_RECORD_BYTES + 1u)
    && (DIAG_TRIP_KFROZEN_OFFSET < DIAG_PAGE_BYTES)) ? 1 : -1];
extern ksum_t z_zz_ksum;                      // M37 commit 3 (systick.c)
#elif DIAG_L2H
    && (DIAG_TRIP_L2H_OFFSET == DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES)
    && (DIAG_TRIP_REC_BYTES == FOC_REL_RECORD_BYTES + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES + L2H_RECORD_BYTES)
    && (DIAG_TRIP_L2H_OFFSET + L2H_RECORD_BYTES <= DIAG_PAGE_BYTES)) ? 1 : -1];
#else
    && (DIAG_TRIP_REC_BYTES == FOC_REL_RECORD_BYTES + TQ_LIM_RECORD_BYTES + 1u + TQ_GRADE_RECORD_BYTES)
    && (DIAG_TRIP_GRADE_OFFSET + TQ_GRADE_RECORD_BYTES <= DIAG_PAGE_BYTES)) ? 1 : -1];
#endif
#endif

uint16_t diag_crc(uint16_t crc, const uint8_t *p, uint16_t n)
{
    while (n--) crc16(*p++, &crc);
    return crc;
}

static uint32_t rd32(uint32_t addr)
{
    uint32_t v;
    memcpy(&v, DIAG_FLASH_PTR(addr), sizeof(v));
    return v;
}

static uint16_t rd16(uint32_t addr)
{
    uint16_t v;
    memcpy(&v, DIAG_FLASH_PTR(addr), sizeof(v));
    return v;
}

// ---- command freshness ---------------------------------------------------------------
uint8_t diag_seq_check(diag_seq_t *q, uint8_t is_command, uint8_t seq, uint8_t ready)
{
    uint8_t is_new = (seq != q->stored_seq);
    if (!ready) {
        // not initialised (also: after a reset the display does not send its configuration
        // again): nothing runs. The number is taken so that the display stops repeating it.
        q->base_taken = 0;
        if (is_command && is_new) {
            q->stored_seq = seq;
            return DIAG_SEQ_REFUSE;
        }
        return DIAG_SEQ_REPEAT;
    }
    if (!q->base_taken) {
        // first DIAG frame since ready: whatever number it carries is the reference. If it
        // is a command, the display was already repeating it - left over, not run.
        q->base_taken = 1;
        if (is_new) {
            q->stored_seq = seq;
            return is_command ? DIAG_SEQ_REFUSE : DIAG_SEQ_REPEAT;
        }
        return DIAG_SEQ_REPEAT;
    }
    if (is_command && is_new) {
        q->stored_seq = seq;
        return DIAG_SEQ_EXECUTE;
    }
    return DIAG_SEQ_REPEAT;
}

// ---- capture slots -------------------------------------------------------------------
#if !DIAG_CAP_PHASE_OUT     // 485: no slot check (the range is the recorder's code pages and area; slot_valid stays 0)
bool diag_slot_check(uint8_t s)
{
    uint32_t base = DIAG_SLOT_BASE(s);
    const uint8_t *h = DIAG_FLASH_PTR(base);
    diag_flash_read_begin();
    // a slot saved by build 1 / 2 (header version 1) stays valid: same slot layout and CRC
    uint16_t version = rd16(base + 4u);
    if ((rd32(base) != DIAG_HEADER_MAGIC) || (version < 1u) || (version > DIAG_HEADER_VERSION) || (h[10] != s)) return false;
    uint16_t crc = diag_crc(0xFFFF, h, DIAG_HEADER_CRC_OFFSET);
#if DIAG_L2_REC
    // M42: an L2 slot's checksum covers its 14 data pages; a slot of another image keeps its 32
    uint32_t pages = (rd16(base + L2_SLOT_FORM_OFFSET) == L2_SLOT_FORM) ? L2_DATA_PAGES : DIAG_DATA_PAGES;
    crc = diag_crc(crc, DIAG_FLASH_PTR(base + DIAG_PAGE_BYTES), (uint16_t) (pages * DIAG_PAGE_BYTES));
#else
    crc = diag_crc(crc, DIAG_FLASH_PTR(base + DIAG_PAGE_BYTES), DIAG_DATA_PAGES * DIAG_PAGE_BYTES);
#endif
    // a double-bit ECC error while reading a half-written page is reported by the flash
    if (!diag_flash_read_ok()) return false;
    return crc == rd16(base + DIAG_HEADER_CRC_OFFSET);
}
#endif
typedef char diag_slot_field_check[(offsetof(diag_header_fields_t, slot) == 10) ? 1 : -1];

// ---- summary places ------------------------------------------------------------------
static bool diag_sum_check(uint8_t p)
{
    uint32_t base = DIAG_SUM_ADDR(p);
    diag_flash_read_begin();
    if ((rd32(base) != DIAG_RIDE_MAGIC) || (rd16(base + 4u) != DIAG_RIDE_VERSION)) return false;
    uint16_t crc = diag_crc(0xFFFF, DIAG_FLASH_PTR(base), DIAG_RIDE_CRC_OFFSET);
    if (!diag_flash_read_ok()) return false;
    return crc == rd16(base + DIAG_RIDE_CRC_OFFSET);
}

void diag_save_scan(diag_save_t *sv)
{
    memset(sv, 0, sizeof(*sv));
#if !DIAG_CAP_PHASE_OUT
    sv->slot_valid[0] = diag_slot_check(0);
    sv->slot_valid[1] = diag_slot_check(1);
#endif
    uint32_t max_session = 0, max_gen = 0;
    uint8_t marked = 0, valid_mask = 0;
    for (uint8_t p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!diag_sum_check(p)) continue;
        sv->valid[p] = 1;
        valid_mask |= (uint8_t) (1u << p);
        sv->session[p] = rd32(DIAG_SUM_ADDR(p) + offsetof(diag_ride_t, session));
        sv->gen[p] = rd32(DIAG_SUM_ADDR(p) + offsetof(diag_ride_t, gen));
        if (sv->session[p] > max_session) max_session = sv->session[p];
        if (sv->gen[p] >= max_gen) {
            max_gen = sv->gen[p];
            marked = *DIAG_FLASH_PTR(DIAG_SUM_ADDR(p) + offsetof(diag_ride_t, store_failed));   // the newest record's mark
        }
    }
    // places the newest record says failed, and that hold no record now: tried late (diag_store.h)
    sv->suspect = (uint8_t) (marked & ~valid_mask & ((1u << DIAG_SUM_PLACES) - 1u));
    sv->cur_session = max_session + 1u;
    sv->next_gen = max_gen + 1u;
    sv->cur_place = -1;
}

uint8_t diag_sum_pick(const diag_save_t *sv)
{
    uint8_t p, best = DIAG_SUM_PLACES;
    uint8_t avoid = (uint8_t) (sv->failed | sv->suspect);
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!sv->valid[p] && !((avoid >> p) & 1u)) return p;    // empty or invalid, and not known to fail
    }
    // a superseded record: its session has a newer one. Oldest first.
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        uint8_t superseded = 0;
        if (!sv->valid[p]) continue;
        for (uint8_t o = 0; o < DIAG_SUM_PLACES; o++) {
            if (sv->valid[o] && (sv->session[o] == sv->session[p]) && (sv->gen[o] > sv->gen[p])) superseded = 1;
        }
        if (superseded && ((best == DIAG_SUM_PLACES) || (sv->gen[p] < sv->gen[best]))) best = p;
    }
    if (best != DIAG_SUM_PLACES) return best;
    // a place that failed in an earlier power-on, before a record of an older session is given up
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!sv->valid[p] && !((sv->failed >> p) & 1u)) return p;
    }
    // the oldest record that is not this session's newest
    for (p = 0; p < DIAG_SUM_PLACES; p++) {
        if (!sv->valid[p] || ((int8_t) p == sv->cur_place)) continue;
        if ((best == DIAG_SUM_PLACES) || (sv->gen[p] < sv->gen[best])) best = p;
    }
    return best;                                        // DIAG_SUM_PLACES: every place but the newest record's failed
}

// ---- the save machine ----------------------------------------------------------------
void diag_save_start(diag_save_t *sv, uint8_t do_summary, uint8_t do_capture, uint8_t slot, uint8_t manual, uint32_t now_ms)
{
#if DIAG_CAP_PHASE_OUT
    (void) do_capture;
    (void) slot;
#else
    sv->want_capture = do_capture;
    sv->slot = slot ? 1u : 0u;
#endif
    sv->manual = manual;
    sv->result = 0;
    sv->step = 0;
#if DIAG_SAVE_SLICE
    sv->sub = 0;
#endif
#if DIAG_CAP_PHASE_OUT
    sv->phase = do_summary ? 1u : 0u;                   // 485: never the capture phase
#else
    sv->phase = do_summary ? 1u : (do_capture ? 2u : 0u);
#endif
    sv->last_ms = now_ms - DIAG_SAVE_PAGE_GAP_MS;       // no page yet: no wait
}

static uint8_t diag_save_next(diag_save_t *sv)
{
#if !DIAG_CAP_PHASE_OUT
    if ((sv->phase == 1u) && sv->want_capture) {
        sv->phase = 2;
        sv->step = 0;
        return 0;
    }
#endif
    sv->phase = 0;
    sv->manual = 0;
    return (uint8_t) (DIAG_SAVE_DONE | sv->result);
}

#if DIAG_REG_VARIANT
// M19g: the checksum of a page of `len` bytes whose crc16 sits at `crc_off`: over every other byte (diag_store.h)
uint16_t diag_page_crc(const uint8_t *p, uint32_t crc_off, uint32_t len)
{
    return diag_crc(diag_crc(0xFFFF, p, (uint16_t) crc_off), p + crc_off + 2u, (uint16_t) (len - crc_off - 2u));
}
// M19g: which of n page places a page of `session` goes to: the one that holds this session's page, else the first
// without a valid page of ours (no magic number, a checksum that fails - a torn write - or a session after this one: a
// page left from before the record places were wiped; all count as session 0), else the one of the oldest session
#if FOC_REL_ON
// A record written by the 200 Hz pass (an interrupt), copied at the seal until a read-back equals the source, so a pass
// during the copy cannot leave a torn 2-byte field (M25 review m3; one pass a 5 ms, a copy ~1 us)
static void diag_copy_stable(uint8_t *dst, const uint8_t *from, uint32_t n)
{
    const volatile uint8_t *src = (const volatile uint8_t *) from;
    for (uint32_t k = 0; k < 4u; k++) {
        uint32_t same = 1u;
        for (uint32_t i = 0; i < n; i++) dst[i] = src[i];
        for (uint32_t i = 0; i < n; i++) if (dst[i] != src[i]) same = 0u;
        if (same) break;
    }
}
// M22 (reg-rel): the trip page's checksum continues over the release record (page bytes 132 ... 139; M26: ... 175 with
// the torque law's record)
static uint16_t diag_trip_crc(const uint8_t *t, const uint8_t *rec)
{
    return diag_crc(diag_page_crc(t, DIAG_TRIP_CRC_OFFSET, DIAG_TRIP_BLOCKS * 16u), rec, DIAG_TRIP_REC_BYTES);
}
#endif
#if DIAG_SAVE_SLICE
// C5: THE caller of the checksum in the passes of a save (the ride record's, rec_store.c's): 1 ... a page of bytes
uint16_t diag_slice(uint16_t crc, const uint8_t *p, uint32_t n)
{
    DIAG_PASS(n);
    return diag_crc(crc, p, (uint16_t) n);
}
// ... and of a trip page's, whose own place is in its middle: 128 B and the record, under a page
typedef char diag_slice_trip_check[(DIAG_TRIP_BLOCKS * 16u + DIAG_TRIP_REC_BYTES <= DIAG_PAGE_BYTES) ? 1 : -1];
static uint16_t diag_slice_trip(const uint8_t *t)
{
    DIAG_PASS(DIAG_TRIP_BLOCKS * 16u + DIAG_TRIP_REC_BYTES);
    return diag_trip_crc(t, t + DIAG_TRIP_REC_OFFSET);
}
// C5: diag_page_pick, one place a pass (sv->sub), the magic before the checksum; done: the place in sv->pk_best and
// sv->sub DIAG_PICKED. The same choice: the same places in the same order
#define DIAG_PICKED 0xFFu
static void diag_pick_pass(diag_save_t *sv, const uint32_t *addr, uint32_t n, uint32_t magic, uint32_t session, uint32_t crc_off)
{
    uint32_t a = addr[sv->sub], s = 0;
    const uint8_t *fp = DIAG_FLASH_PTR(a);
    if ((rd32(a) == magic) && (((magic == DIAG_TRIP_MAGIC) ? diag_slice_trip(fp) : diag_slice(0xFFFF, fp, crc_off)) == rd16(a + crc_off))) s = rd32(a + 4u);
    if (s > session) s = 0;
    if (s == session) { sv->pk_best = sv->sub; sv->sub = DIAG_PICKED; return; }
    // the oldest so far (pk_old: its page checks and is of no later session; else it counts as session 0)
    if ((sv->sub == 0u) || (s < (sv->pk_old ? rd32(addr[sv->pk_best] + 4u) : 0u))) { sv->pk_best = sv->sub; sv->pk_old = (s != 0u); }
    if (++sv->sub >= n) sv->sub = DIAG_PICKED;
}
#else
static uint8_t diag_page_pick(const uint32_t *addr, uint32_t n, uint32_t magic, uint32_t session, uint32_t crc_off, uint32_t len)
{
    uint32_t best = 0, best_s = 0xFFFFFFFFu;
    for (uint32_t p = 0; p < n; p++) {
#if FOC_REL_ON
        const uint8_t *fp = DIAG_FLASH_PTR(addr[p]);
        uint16_t crc = (magic == DIAG_TRIP_MAGIC) ? diag_trip_crc(fp, fp + DIAG_TRIP_REC_OFFSET) : diag_page_crc(fp, crc_off, len);
        uint32_t s = ((rd32(addr[p]) == magic) && (crc == rd16(addr[p] + crc_off))) ? rd32(addr[p] + 4u) : 0u;
#else
        uint32_t s = ((rd32(addr[p]) == magic) && (diag_page_crc(DIAG_FLASH_PTR(addr[p]), crc_off, len) == rd16(addr[p] + crc_off)))
                   ? rd32(addr[p] + 4u) : 0u;
#endif
        if (s > session) s = 0;
        if (s == session) return (uint8_t) p;
        if (s < best_s) { best_s = s; best = p; }
    }
    return (uint8_t) best;
}
#endif
#if TQ_KSUM
// M37 commit 4 (reg-rel-limit-k only; ksum.h FREEZE): the trip page's place. This power-on's own page; else the oldest
// page that is not frozen (a page that does not check - erased, another form, power lost - counts as session 0, not
// frozen); else (both frozen) the oldest frozen page for a display Save, and none for an automatic save. Returns the
// place, or DIAG_KPICK_NONE
#define DIAG_KPICK_NONE 0xFFu
static uint8_t diag_kpick(const uint32_t *addr, uint32_t session, uint8_t manual)
{
    uint32_t best = DIAG_KPICK_NONE, best_s = 0xFFFFFFFFu, fbest = 0, fbest_s = 0xFFFFFFFFu;
    for (uint32_t p = 0; p < DIAG_TRIP_PLACES; p++) {
        const uint8_t *fp = DIAG_FLASH_PTR(addr[p]);
        uint32_t ok = (rd32(addr[p]) == DIAG_TRIP_MAGIC) && (diag_trip_crc(fp, fp + DIAG_TRIP_REC_OFFSET) == rd16(addr[p] + DIAG_TRIP_CRC_OFFSET));
        uint32_t s = ok ? rd32(addr[p] + 4u) : 0u;
        if (s > session) s = 0;
        if (s == session) return (uint8_t) p;
        uint32_t frozen = (s != 0u) && (fp[DIAG_TRIP_TQ_OFFSET + TQ_LIM_RECORD_BYTES] == DIAG_TRIP_TQ_FORM) && (fp[DIAG_TRIP_KFROZEN_OFFSET] == 1u);
        if (frozen) {
            if (s < fbest_s) { fbest_s = s; fbest = p; }
        } else if (s < best_s) { best_s = s; best = p; }
    }
    if (best != DIAG_KPICK_NONE) return (uint8_t) best;
    return manual ? (uint8_t) fbest : (uint8_t) DIAG_KPICK_NONE;
}
#endif
#endif

uint8_t diag_save_run(diag_save_t *sv, uint32_t now_ms, uint8_t still, diag_ride_t *ride, diag_header_t *hdr, const uint8_t *buf)
{
    if (sv->phase == 0u) return DIAG_SAVE_DONE;
    // between two page operations the main loop runs freely for a while
    if ((uint32_t) (now_ms - sv->last_ms) < DIAG_SAVE_PAGE_GAP_MS) return 0;
    uint8_t step = sv->step;
    DIAG_PASS_START();

    if (sv->phase == 1u) {
        // ---- ride summary, N = DIAG_SUM_PAGES pages. Steps: 0 seal (no page), 1..N erase page 0..N-1,
        // N+1..2N write page N-1..0 (the first page, with the magic number, last), 2N+1 read back
        uint32_t base = DIAG_SUM_ADDR(sv->target);
        const uint32_t *src = (const uint32_t *) (const void *) ride;
#if DIAG_REG_VARIANT && DIAG_REGP_SAVE
        if ((step == 0u) && sv->regp && !sv->regp_checked) {
            // once per power-on, before anything of the record is written: an extension page that an earlier
            // build left in the regulator page's place is erased (a pass of its own: one page operation, no checksum)
            if (rd32(DIAG_EXT_ADDR(DIAG_REGP_PLACE)) == DIAG_EXT_MAGIC) {
                if (!still) {
                    // the bike moved: the save ends here, nothing is touched
                    ride->saves = sv->saves_ok;
                    sv->result |= DIAG_SAVE_R_SUM_FAIL;
                    return diag_save_next(sv);
                }
                (void) diag_flash_page(DIAG_EXT_ADDR(DIAG_REGP_PLACE), 0);
                sv->last_ms = now_ms;
                sv->regp_checked = 1;
                return 0;
            }
            sv->regp_checked = 1;
        }
#endif
        if (step == 0u) {
            sv->target = diag_sum_pick(sv);
            if (sv->target >= DIAG_SUM_PLACES) {
                // no place left that can be written: nothing in flash is touched
                ride->saves = sv->saves_ok;
                sv->result |= DIAG_SAVE_R_SUM_FAIL;
                return diag_save_next(sv);
            }
            ride->magic = DIAG_RIDE_MAGIC;
            ride->version = DIAG_RIDE_VERSION;
            ride->session = sv->cur_session;
            ride->gen = sv->next_gen;
            ride->saves = (uint8_t) ((sv->saves_ok < 255u) ? (sv->saves_ok + 1u) : 255u);  // successful saves, this one included
            ride->store_failed = (uint8_t) (sv->failed | sv->suspect);
#if DIAG_SAVE_SLICE
            // C5: a page of it a pass (the fields above are the same at each: nothing they are made from changes meanwhile)
            uint32_t o = (uint32_t) sv->sub * DIAG_PAGE_BYTES;
            sv->crc = diag_slice(o ? sv->crc : 0xFFFFu, (const uint8_t *) ride + o,
                                 (DIAG_RIDE_CRC_OFFSET - o > DIAG_PAGE_BYTES) ? DIAG_PAGE_BYTES : (DIAG_RIDE_CRC_OFFSET - o));
            if (++sv->sub < DIAG_SUM_PAGES) return 0;
            sv->sub = 0;
            ride->crc = sv->crc;
#else
            ride->crc = diag_crc(0xFFFF, (const uint8_t *) ride, DIAG_RIDE_CRC_OFFSET);
#endif
        } else if (step == 2u * DIAG_SUM_PAGES + 1u) {
            diag_flash_read_begin();
#if DIAG_SAVE_SLICE
            uint32_t o = (uint32_t) sv->sub * DIAG_PAGE_BYTES;         // C5: a page of it a pass
            DIAG_PASS(DIAG_PAGE_BYTES);
            uint32_t bad = memcmp(DIAG_FLASH_PTR(base + o), (const uint8_t *) ride + o, DIAG_PAGE_BYTES) || !diag_flash_read_ok();
            if (!bad && (++sv->sub < DIAG_SUM_PAGES)) return 0;
            sv->sub = 0;
            if (bad) {
#else
            if (memcmp(DIAG_FLASH_PTR(base), ride, DIAG_RIDE_BYTES) || !diag_flash_read_ok()) {
#endif
                // what was written does not read back: this place failed, the next one is tried
                sv->failed |= (uint8_t) (1u << sv->target);
                sv->step = 0;
                return 0;
            }
            sv->valid[sv->target] = 1;
            sv->session[sv->target] = ride->session;
            sv->gen[sv->target] = ride->gen;
            sv->cur_place = (int8_t) sv->target;
            sv->suspect &= (uint8_t) ~(1u << sv->target);
            sv->next_gen++;
            if (sv->saves_ok < 255u) sv->saves_ok++;
            sv->result |= DIAG_SAVE_R_SUM_OK;
            if (!sv->ext) return diag_save_next(sv);
            // the record is complete; the extension page follows in two more steps
        } else if (step == 2u * DIAG_SUM_PAGES + 2u) {
            // extension page, seal (no page): the record's session and gen, the place, the checksum
            diag_ext_t *x = sv->ext;
            uint32_t s[DIAG_EXT_PLACES];
            for (uint32_t p = 0; p < DIAG_EXT_PLACES; p++) {
                s[p] = (rd32(DIAG_EXT_ADDR(p)) == DIAG_EXT_MAGIC) ? rd32(DIAG_EXT_ADDR(p) + 4u) : 0u;  // 0: empty or not ours
            }
            sv->ext_place = (uint8_t) ((s[1] == ride->session) ? 1u : (s[0] == ride->session) ? 0u : (s[1] < s[0]) ? 1u : 0u);
#if DIAG_REG_VARIANT
            sv->ext_place = 0;          // always: place 1 is the regulator's page (diag_store.h)
#endif
            x->magic = DIAG_EXT_MAGIC;
            x->session = ride->session;
            x->gen = ride->gen;
#if DIAG_START_SAFE
            extern volatile uint16_t start_safe_n;      // (motor.c)
            x->reserved = start_safe_n;     // M44: the belt's events (bits 0-7) and the failed starts (8-15) of the power-on
#endif
#if DIAG_SAVE_SLICE
            x->crc = diag_slice(0xFFFF, (const uint8_t *) x, DIAG_EXT_CRC_OFFSET);
#else
            x->crc = diag_crc(0xFFFF, (const uint8_t *) x, DIAG_EXT_CRC_OFFSET);
#endif
        } else if (step == 2u * DIAG_SUM_PAGES + 3u) {
            // extension page, the one page operation; if the bike moved it is left for the next save
            if (still) {
                if (diag_flash_page(DIAG_EXT_ADDR(sv->ext_place), (const uint32_t *) (const void *) sv->ext) && (sv->ext_saves < 255u)) sv->ext_saves++;
                sv->last_ms = now_ms;
            }
#if DIAG_REG_VARIANT
#if DIAG_REGP_SAVE
            if (!sv->regp) return diag_save_next(sv);
            // the regulator's page follows in two more steps
        } else if (step == 2u * DIAG_SUM_PAGES + 4u) {
            // regulator's page, seal (no page): the place (M19g), the record's session and gen, the checksum
            static const uint32_t regp_addr[DIAG_REGP_PLACES] = { DIAG_REGP_ADDR(0u), DIAG_REGP_ADDR(1u), DIAG_REGP_ADDR(2u) };
#if DIAG_SAVE_SLICE
            if (sv->sub != DIAG_PICKED) {
                diag_pick_pass(sv, regp_addr, DIAG_REGP_PLACES, DIAG_REGP_MAGIC, ride->session, DIAG_REGP_CRC_OFFSET);
                return 0;
            }
            sv->sub = 0;
            sv->regp_place = sv->pk_best;
#else
            sv->regp_place = diag_page_pick(regp_addr, DIAG_REGP_PLACES, DIAG_REGP_MAGIC, ride->session, DIAG_REGP_CRC_OFFSET, DIAG_PAGE_BYTES);
#endif
            uint32_t *g = sv->regp;
            g[0] = DIAG_REGP_MAGIC;
            g[1] = ride->session;
            g[2] = ride->gen;
#if DIAG_SAVE_SLICE
            uint16_t crc = diag_slice(0xFFFF, (const uint8_t *) g, DIAG_REGP_CRC_OFFSET);
#else
            uint16_t crc = diag_crc(0xFFFF, (const uint8_t *) g, DIAG_REGP_CRC_OFFSET);
#endif
            ((uint8_t *) g)[DIAG_REGP_CRC_OFFSET] = (uint8_t) (crc & 0xFFu);
            ((uint8_t *) g)[DIAG_REGP_CRC_OFFSET + 1u] = (uint8_t) (crc >> 8);
        } else if (step == 2u * DIAG_SUM_PAGES + 5u) {
            // regulator's page, the one page operation; if the bike moved it is left for the next save
            if (still) {
                if (diag_flash_page(DIAG_REGP_ADDR(sv->regp_place), sv->regp) && (sv->regp_saves < 255u)) sv->regp_saves++;
                sv->last_ms = now_ms;
            }
#endif
            // the trip page follows in two more steps (M19g; M25: seal, page) - only with trips in the log, and only when this power-on's
            // page does not already hold this count (hub, 2026-12-05): a power-on without trips keeps the earlier pages
            if (!sv->trip) return diag_save_next(sv);
#if TQ_KSUM
            // M37 delta review D1: this power-on's part is in flash, frozen and verified - no more trip page operation
            // in this power-on (no erase, no program of the only copy)
            if (z_zz_ksum.kept) return diag_save_next(sv);
#endif
            uint8_t count = ((const uint8_t *) sv->trip)[DIAG_TRIP_COUNT_OFFSET];
#if FOC_REL_ON
            // reg-rel (M22): also written when the release regime acted (its passes are not 0) - then at every save
            // (no "unchanged" test for it: that would cost RAM); without trips and without R the earlier pages are kept
            uint32_t rel_passes = foc_rel.passes;
#if TQ_LIM_ON
            // M26 (hub ruling): also when the torque law's record is not empty (it counted a pass in force), so a ride
            // without trips and without R keeps it - then at every save, as R
            rel_passes |= tq_lim.in_force;
            rel_passes |= z_tq_grade.ms_over;           // M29 item 6: and when the graded ramp-down's record counted
            rel_passes |= z_tq_grade.tq_latch;          // M30 (review m30a m10): and when the torque law latched off
#if TQ_PED_REC
            rel_passes |= z_zz_ped.dem_still | z_zz_ped.dem_cad0;  // M37 commit 2: and when a demand outlived the cranks
#endif
#if DIAG_L2H
            // M42 image 2: and when the hall cure's shadow counted (one of its rules would have fired, or a re-sync differed)
            for (uint32_t r = 0; r < 3u; r++) rel_passes |= (uint32_t) l2h_ram.sh.cnt[r][0] | l2h_ram.sh.cnt[r][1];
            rel_passes |= l2h_ram.sh.resync_diff;
#endif
#if TQ_KSUM
            rel_passes |= z_zz_ksum.n | z_zz_ksum.settle;  // M37 commit 3: and when a pass was summed (or settling)
            rel_passes |= z_zz_ksum.frozen;     // M37 delta review D2: and after a display Save, so that a Save always
                                                // writes its part (a Save with nothing summed would else say "failed")
#endif
#endif
            if ((rel_passes == 0u) && ((count == 0u) || (count == sv->trip_done))) return diag_save_next(sv);
#else
            if ((count == 0u) || (count == sv->trip_done)) return diag_save_next(sv);
#endif
#if !DIAG_REGP_SAVE
            // (no regulator page: from the extension page's step straight to the trip page's seal)
            sv->step = (uint8_t) (2u * DIAG_SUM_PAGES + 6u);
            return 0;
#endif
        } else if (step == 2u * DIAG_SUM_PAGES + 6u) {
            // trip page, seal (no page): the place, the record's session and gen, the page's last 128 bytes, the checksum.
            // The drive is off at a save, so no trip is added meanwhile; if one were, the count tells and the seal is done
            // again (below)
            static const uint32_t trip_addr[DIAG_TRIP_PLACES] = { DIAG_TRIP_ADDR(0u), DIAG_TRIP_ADDR(1u) };
#if TQ_KSUM
            // M37 commit 4: never over a frozen part but by a display Save; both frozen and automatic: no trip page
            uint8_t kp = diag_kpick(trip_addr, ride->session, sv->manual);
            if (kp == DIAG_KPICK_NONE) return diag_save_next(sv);
            sv->trip_place = kp;
#else
#if DIAG_SAVE_SLICE
            if (sv->sub != DIAG_PICKED) {
                diag_pick_pass(sv, trip_addr, DIAG_TRIP_PLACES, DIAG_TRIP_MAGIC, ride->session, DIAG_TRIP_CRC_OFFSET);
                return 0;
            }
            sv->sub = 0;
            sv->trip_place = sv->pk_best;
#else
            sv->trip_place = diag_page_pick(trip_addr, DIAG_TRIP_PLACES, DIAG_TRIP_MAGIC, ride->session, DIAG_TRIP_CRC_OFFSET, DIAG_TRIP_BLOCKS * 16u);
#endif
#endif
            uint8_t *t = (uint8_t *) sv->trip;
            sv->trip[0] = DIAG_TRIP_MAGIC;
            sv->trip[1] = ride->session;
            sv->trip[2] = ride->gen;
            sv->trip_sealed = t[DIAG_TRIP_COUNT_OFFSET];
            // M25: the page is written whole from RAM (sv->trip: DIAG_PAGE_BYTES, systick.c trip_page_ram): the log, then
            // erased bytes - in reg-rel with the release record at byte 128, copied here at the seal (it was written from
            // live RAM three passes later as a 9th block)
            memset(t + DIAG_TRIP_BLOCKS * 16u, 0xFF, DIAG_PAGE_BYTES - DIAG_TRIP_BLOCKS * 16u);
#if FOC_REL_ON
            diag_copy_stable(t + DIAG_TRIP_REL_OFFSET, DIAG_REL_BYTES, sizeof(foc_rel_t));
#if TQ_LIM_ON
            diag_copy_stable(t + DIAG_TRIP_TQ_OFFSET, DIAG_TQ_BYTES, TQ_LIM_RECORD_BYTES);    // M26: the torque law's record
            t[DIAG_TRIP_TQ_OFFSET + TQ_LIM_RECORD_BYTES] = DIAG_TRIP_TQ_FORM;      // M28: its form, in the checksum
            diag_copy_stable(t + DIAG_TRIP_GRADE_OFFSET, (const uint8_t *) &z_tq_grade, TQ_GRADE_RECORD_BYTES);    // M29 item 6
#if TQ_PED_REC
            diag_copy_stable(t + DIAG_TRIP_PED_OFFSET, (const uint8_t *) &z_zz_ped, TQ_PED_RECORD_BYTES);    // M37 commit 2
#endif
#if DIAG_L2H
            l2h_record(&l2h_ram, t + DIAG_TRIP_L2H_OFFSET);  // M42 image 2: the hall cure's counters (the drive is off)
#endif
#if TQ_KSUM
            diag_copy_stable(t + DIAG_TRIP_KSUM_OFFSET, (const uint8_t *) &z_zz_ksum, KSUM_RECORD_BYTES);    // M37 commit 3
            t[DIAG_TRIP_KFROZEN_OFFSET] = z_zz_ksum.frozen ? 1u : 0u;        // M37 commit 4: the freeze, in the checksum
#endif
#endif
#if DIAG_SAVE_SLICE
            uint16_t crc = diag_slice_trip(t);
#else
            uint16_t crc = diag_trip_crc(t, t + DIAG_TRIP_REC_OFFSET);
#endif
#else
            uint16_t crc = diag_page_crc(t, DIAG_TRIP_CRC_OFFSET, DIAG_TRIP_BLOCKS * 16u);
#endif
            t[DIAG_TRIP_CRC_OFFSET] = (uint8_t) (crc & 0xFFu);
            t[DIAG_TRIP_CRC_OFFSET + 1u] = (uint8_t) (crc >> 8);
        } else if (step == 2u * DIAG_SUM_PAGES + 7u) {
            // trip page, the one page operation (M25): the ROM's page routine erases and programs the page, as for the
            // regulator's page. This controller's ROM block routine (0x114) refuses every block whose address has bit 4
            // set, so the trip page is not written in blocks (until M25 only its first 16 bytes reached the flash)
            if (((const uint8_t *) sv->trip)[DIAG_TRIP_COUNT_OFFSET] != sv->trip_sealed) {
                sv->step = (uint8_t) (2u * DIAG_SUM_PAGES + 6u);   // a trip came in after the seal: seal again
                return 0;
            }
            if (still) {
                sv->trip_done = 0;                  // from here this power-on's page is gone until the page is written
                // done only if no trip came in between the count check above and the page (M25 review m1: the
                // interrupts are masked only inside diag_flash_page; such a page has a stale checksum - left not done,
                // so the next save writes it again)
                if (diag_flash_page(DIAG_TRIP_ADDR(sv->trip_place), sv->trip)
                        && (((const uint8_t *) sv->trip)[DIAG_TRIP_COUNT_OFFSET] == sv->trip_sealed)) {
                    sv->trip_done = sv->trip_sealed;
                    if (sv->trip_saves < 255u) sv->trip_saves++;
#if TQ_KSUM
                    // M37 delta review D1: written and verified (ProgramVerifyPage) with the freeze byte (1; else 0: not
                    // kept): kept. Never back to 0 - once kept, this step is not reached again in the power-on
                    z_zz_ksum.kept = ((const uint8_t *) sv->trip)[DIAG_TRIP_KFROZEN_OFFSET];
#endif
                }
                sv->last_ms = now_ms;
            }
            return diag_save_next(sv);
#else
            return diag_save_next(sv);
#endif
        } else {
            // a page operation: only at standstill (re-checked before every page)
            uint8_t erase = (step <= DIAG_SUM_PAGES);
            uint32_t page = erase ? (step - 1u) : (2u * DIAG_SUM_PAGES - step);
            uint32_t off = page * DIAG_PAGE_BYTES;
            bool ok = false;
            if (still) {
                sv->valid[sv->target] = 0;              // from the first erase on the place holds no record
                ok = diag_flash_page(base + off, erase ? 0 : (src + off / 4u));
                sv->last_ms = now_ms;
            }
            if (!ok) {
                if (still) {
                    // the page failed: this place is not picked again in this power-on; the same
                    // save goes on with the next place (step 0 picks it)
                    sv->failed |= (uint8_t) (1u << sv->target);
                    sv->step = 0;
                    return 0;
                }
                // the bike moved: the save ends here, the place is invalid and is picked again next time
                ride->saves = sv->saves_ok;
                sv->result |= DIAG_SAVE_R_SUM_FAIL;
                return diag_save_next(sv);
            }
        }
        sv->step = (uint8_t) (step + 1u);
        return 0;
    }

#if DIAG_CAP_PHASE_OUT
    (void) hdr;
    (void) buf;
    return diag_save_next(sv);                          // 485: no capture phase (never entered: phase is 0 or 1)
#else
    // ---- capture. Steps: 0 header checksum (no page), 1 erase the header page (the slot is
    // invalid from here), then per data page k: 2 + 2k its checksum, 3 + 2k the page;
    // 66 header with the checksum over header + data (the commit), 67 read back
    uint32_t base = DIAG_SLOT_BASE(sv->slot);
#if DIAG_L2_REC
    // M42: 14 data pages - buf: the ring's 12, then the histogram's 2 (l2_ram.hist and hist_pad, 512 B). The same
    // steps and the same 52 ms gap before every page; the header page erased first and written last, as before
    const uint32_t step_hdr = 2u + 2u * L2_DATA_PAGES;
#define DIAG_CAP_PAGE(k) (((k) < L2_RING_PAGES) ? (buf + (k) * DIAG_PAGE_BYTES) \
                          : ((const uint8_t *) (const void *) l2_ram.hist + ((k) - L2_RING_PAGES) * DIAG_PAGE_BYTES))
#else
    const uint32_t step_hdr = 2u + 2u * DIAG_DATA_PAGES;
#define DIAG_CAP_PAGE(k) (buf + (k) * DIAG_PAGE_BYTES)
#endif
    bool ok = true;
    if (step == 0u) {
        hdr->f.slot = sv->slot;
        sv->crc = diag_crc(0xFFFF, hdr->b, DIAG_HEADER_CRC_OFFSET);
    } else if (step == step_hdr + 1u) {
        diag_flash_read_begin();
#if DIAG_L2_REC
        ok = !memcmp(DIAG_FLASH_PTR(base), hdr->b, DIAG_PAGE_BYTES)
             && !memcmp(DIAG_FLASH_PTR(base + DIAG_PAGE_BYTES), buf, L2_RING_PAGES * DIAG_PAGE_BYTES)
             && !memcmp(DIAG_FLASH_PTR(base + (1u + L2_RING_PAGES) * DIAG_PAGE_BYTES), DIAG_CAP_PAGE(L2_RING_PAGES),
                        (L2_DATA_PAGES - L2_RING_PAGES) * DIAG_PAGE_BYTES)
             && diag_flash_read_ok();
#else
        ok = !memcmp(DIAG_FLASH_PTR(base), hdr->b, DIAG_PAGE_BYTES)
             && !memcmp(DIAG_FLASH_PTR(base + DIAG_PAGE_BYTES), buf, DIAG_DATA_PAGES * DIAG_PAGE_BYTES)
             && diag_flash_read_ok();
#endif
        if (ok) sv->slot_valid[sv->slot] = 1;
        sv->result |= ok ? DIAG_SAVE_R_CAP_OK : DIAG_SAVE_R_CAP_FAIL;
        return diag_save_next(sv);
    } else if ((step >= 2u) && (step < step_hdr) && ((step & 1u) == 0u)) {
        uint32_t k = (step - 2u) / 2u;
        sv->crc = diag_crc(sv->crc, DIAG_CAP_PAGE(k), DIAG_PAGE_BYTES);
    } else {
        ok = false;
        if (still) {
            if (step == 1u) {
                sv->slot_valid[sv->slot] = 0;
                ok = diag_flash_page(base, 0);
            } else if (step == step_hdr) {
                hdr->b[DIAG_HEADER_CRC_OFFSET] = (uint8_t) (sv->crc & 0xFFu);
                hdr->b[DIAG_HEADER_CRC_OFFSET + 1u] = (uint8_t) (sv->crc >> 8);
                ok = diag_flash_page(base, hdr->w);
            } else {
                uint32_t k = (step - 3u) / 2u;
                ok = diag_flash_page(base + (k + 1u) * DIAG_PAGE_BYTES, (const uint32_t *) (const void *) DIAG_CAP_PAGE(k));
            }
            sv->last_ms = now_ms;
        }
        if (!ok) {
            sv->result |= DIAG_SAVE_R_CAP_FAIL;
            return diag_save_next(sv);
        }
    }
    sv->step = (uint8_t) (step + 1u);
    return 0;
#undef DIAG_CAP_PAGE
#endif
}

// ---- automatic save ------------------------------------------------------------------
uint8_t diag_auto_due(diag_auto_t *a, uint32_t now_ms, uint8_t still, uint32_t on_passes)
{
    if (!still) {
        a->still = 0;
        return 0;
    }
    if (!a->still) {
        a->still = 1;
        a->still_since_ms = now_ms;
    }
    if ((uint32_t) (now_ms - a->still_since_ms) < DIAG_AUTO_STILL_MS) return 0;
    uint32_t need = a->saved_on_passes ? (a->saved_on_passes + DIAG_AUTO_MIN_ON_PASSES) : DIAG_SUM_MIN_ON_PASSES;
    if (on_passes < need) return 0;
    a->still = 0;               // whatever comes of it: the next try needs a full standstill time again
    return 1;
}
#endif /* DIAG_HOST || DIAG_BUILD */
