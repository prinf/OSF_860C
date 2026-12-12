// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: the area and its blocks (rec_store.h has the formats, the rules and this unit's border).
 * Linked into the recorder's images alone (VARIANT=reg-rel-tqrec); tools/diag/tqrec_test.c runs this file on the host
 * against a simulated flash.
 */
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#include <string.h>
#include "diag_store.h"     // DIAG_FLASH_PTR, diag_flash_page, diag_crc, diag_slice, DIAG_SAVE_PAGE_GAP_MS
#include "rec_store.h"
#ifndef DIAG_BUILD_ID
#define DIAG_BUILD_ID 537
#endif

tqrec_area_t tqrec_a;
#define A (&tqrec_a)
static uint8_t tqrec_buf[256] __attribute__((aligned(4)));     // the page being written
volatile tqrec_mbox_t tqrec_mbox __attribute__((aligned(4)));   // the erase mailbox: .bss, zero at every boot

// the code pages (linker.ld's .tqrec_code at TQREC_CODE_BASE): this unit is cold, all of it goes there
#ifdef DIAG_HOST
#define TQREC_CODE
#else
#define TQREC_CODE __attribute__((section(".tqrec_code")))
// the area's start, for linker.ld's ASSERT (c): an absolute symbol, no byte of the image
#define REC_STR2(x) #x
#define REC_STR(x) REC_STR2(x)
__asm(".global __tqrec_area_base\n.set __tqrec_area_base, " REC_STR(TQREC_AREA_BASE));
#endif

#define TQREC_PAGE(p) (TQREC_AREA_BASE + (uint32_t) (p) * 256u)
#define TQREC_HPTR(p) ((const tqrec_hdr_t *) (const void *) DIAG_FLASH_PTR(TQREC_PAGE(p)))

TQREC_CODE uint32_t rec_pages(uint32_t len) { return (len + TQREC_HDR + 255u) >> 8; }

// THE guard (hub condition (i), 2026-12-09): every page operation of the recorder comes here, and it refuses every
// address outside [TQREC_AREA_BASE, TQREC_AREA_END) - the code pages below, the ride summary above. diag_flash_page's
// own range is wider: the recorder never calls it directly
TQREC_CODE uint8_t tqrec_flash(uint32_t addr, const uint32_t *src)
{
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END) || (addr & 255u)) return 0u;
    return diag_flash_page(addr, src) ? 1u : 0u;
}

// what the area is. VALID: form 3's area page, its crc good. Else EMPTY (the first Save writes the page) when nothing of
// this form can be lost: no block's magic at the start of any page, or the area page erased. Else NOT READY: blocks, and
// an area page that does not name their epoch. The magic alone, not a block's crc: a block is never missed, and nothing
// but form 3 ever wrote "TQR3". An EMPTY area's epoch: one above every block's
TQREC_CODE static void rec_boot_area(void)
{
    const uint8_t *ap = DIAG_FLASH_PTR(TQREC_AREA_BASE);
    const uint16_t *a16 = (const uint16_t *) (const void *) ap;
    uint32_t e = 0;
    A->area = TQREC_VALID;
    diag_flash_read_begin();
    if ((*(const uint32_t *) (const void *) ap == TQREC_AREA_MAGIC) && (ap[TQREC_A_FORM] == TQREC_FORM)
            && (diag_slice(0xFFFF, ap, TQREC_AREA_CRC) == a16[TQREC_AREA_CRC / 2u]) && diag_flash_read_ok()) {
        A->epoch = a16[TQREC_A_EPOCH / 2u];
        return;
    }
    for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {
        const tqrec_hdr_t *h = TQREC_HPTR(p);
        if ((h->magic == TQREC_BLOCK_MAGIC) && (h->epoch > e)) e = h->epoch;
    }
    A->area = TQREC_EMPTY;
    for (uint32_t i = 0; e && (i < 256u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }
    e = (e + 1u) & 0xFFFFu;             // above 0xFFFF: 1, not 0 (0 is no epoch)
    A->epoch = (uint16_t) (e ? e : 1u);
}

// the pages the header at page p claims, inside the area; 0: no header of this area
TQREC_CODE static uint32_t rec_header(uint32_t p)
{
    const tqrec_hdr_t *h = TQREC_HPTR(p);
    uint32_t np = rec_pages(h->data_len);
    if ((h->magic != TQREC_BLOCK_MAGIC) || (h->form != TQREC_FORM) || (h->hdr_len != TQREC_HDR)
            || (h->epoch != A->epoch) || (p + np > TQREC_AREA_PAGES)) return 0;
    return np;
}

// the pages of what may be a block at page p: no other header stands in them. So no two overlap, whatever the flash holds
TQREC_CODE static uint32_t rec_claim(uint32_t p)
{
    uint32_t np = rec_header(p);
    for (uint32_t q = p + 1u; q < p + np; q++) if (rec_header(q)) return 0;
    return np;
}

static inline __attribute__((always_inline)) uint32_t rec_at(uint32_t p) { return (A->at[p >> 5] >> (p & 31u)) & 1u; }
__attribute__((noinline)) static void rec_at_change(uint32_t p) { A->at[p >> 5] ^= 1u << (p & 31u); }

// the area holds no block (a boot's scan begins; the mailbox has emptied it)
__attribute__((noinline)) static void rec_no_block(void)
{
    A->at[0] = 0;
    A->at[1] = 0;
    A->blocks = 0;
    A->del = 0;
}

TQREC_CODE void rec_store_boot(uint16_t session)
{
    rec_no_block();
    A->index = 0;
    rec_boot_area();
    if (A->area != TQREC_VALID) return;
    for (uint32_t p = 1u, np; p < TQREC_AREA_PAGES; p += np) {
        const tqrec_hdr_t *h = TQREC_HPTR(p);
        np = rec_claim(p);
        diag_flash_read_begin();
        if (!np || (diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, TQREC_H_CRC), (const uint8_t *) h + TQREC_HDR, h->data_len) != h->crc)
                || !diag_flash_read_ok()) { np = 1u; continue; }
        A->blocks++;
        rec_at_change(p);
        if ((h->session == session) && (h->index > A->index)) A->index = h->index;
    }
}

// the pages no block covers, in runs: the longest run << 8 | the first page of the first run of np (0: none so long)
uint32_t rec_runs(uint32_t np)
{
    uint32_t run = 0, longest = 0, first = 0, in = 0;              // in: the pages of a block still to come
    for (uint32_t p = 1u; rec_ready() && (p < TQREC_AREA_PAGES); p++) {
        if (rec_at(p)) in = rec_pages(TQREC_HPTR(p)->data_len);     // (a block's first page, whatever the one before says)
        if (in) {
            in--;
            run = 0;
            continue;
        }
        if (++run > longest) longest = run;
        if ((run == np) && !first) first = p + 1u - run;
    }
    return (longest << 8) | first;
}

uint32_t rec_free(void) { return rec_runs(0) >> 8; }

uint8_t rec_fits(uint32_t np)
{
    return ((np <= rec_free()) && (A->index < 255u)) ? 1u : 0u;      // (an area not ready has no free page)
}

TQREC_CODE tqrec_hdr_t *rec_save_hdr(uint16_t session)
{
    tqrec_hdr_t *h = &A->hdr;
    memset(h, 0, sizeof *h);
    h->magic = TQREC_BLOCK_MAGIC;
    h->form = TQREC_FORM;
    h->hdr_len = TQREC_HDR;
    h->session = session;
    h->build = DIAG_BUILD_ID;
    return h;
}

TQREC_CODE void rec_save_start(uint32_t now_ms)
{
    A->hdr.index = (uint8_t) (A->index + 1u);
    A->hdr.epoch = A->epoch;
    uint32_t np = rec_pages(A->hdr.data_len);
    if (!A->hdr.data_len || !rec_fits(np)) np = 0;
    A->sv_np = (uint8_t) np;
    A->sv_p = (uint8_t) rec_runs(np);
    A->sv_step = (A->area == TQREC_EMPTY) ? 0u : 1u;      // 0: the area page first
    A->sv_last_ms = now_ms - DIAG_SAVE_PAGE_GAP_MS;
    A->sv_sub = 0;                       // REC_SV_MAKE
}

// page k of the block into tqrec_buf (k = 0: the data after the header), padded with 0xFF; the number of data bytes in it
// (never 0: a block holds data, and its last page at least one byte of it)
TQREC_CODE static uint32_t rec_fill(uint32_t k)
{
    uint32_t at = k ? 0u : TQREC_HDR, o = k ? (k * 256u - TQREC_HDR) : 0u, len = A->hdr.data_len, m = 0;
    for (uint32_t i = at; i < 256u; i++, o++) {
        uint32_t b = 0xFFu;
        if (o < len) { b = tqrec_seg(o); m++; }
        tqrec_buf[i] = (uint8_t) b;
    }
    return m;
}

// one main-loop pass of a block Save. Steps: 0 the area page (only when the area was empty); 1 the checksum of the
// header and of the first page's data (no page operation); 2 ... np the data pages 1 ... np - 1; np + 1 the first page
// (the header) LAST. A step with a page takes three passes, so that no watchdog gap holds more than one page (256 B) of
// checksum or compare, and the gap of a page operation holds nothing else (the hub's rulings on C5, K5):
//   REC_SV_MAKE the page into tqrec_buf; REC_SV_PAGE the page operation (after the gap; refused when the bike moved);
//   REC_SV_CHECK / REC_SV_BAD read back (the operation said done / failed)
enum { REC_SV_MAKE, REC_SV_PAGE, REC_SV_CHECK, REC_SV_BAD };
TQREC_CODE uint8_t rec_save_step(uint32_t now_ms, uint8_t still)
{
    uint32_t s = A->sv_step, k = s - 1u;                                // k: the block's page (np: the header's, last)
    uint32_t p = (s == 0u) ? 0u : (A->sv_p + ((k < A->sv_np) ? k : 0u)); // the area's page
    if (!A->sv_np || (s > A->sv_np + 1u)) return TQREC_DONE_FAIL;       // refused (rec_save_start), or at its end
    if (A->sv_sub == REC_SV_PAGE) {
        if ((uint32_t) (now_ms - A->sv_last_ms) < DIAG_SAVE_PAGE_GAP_MS) return TQREC_RUNNING;
        if (!still) return TQREC_DONE_MOVED;
        A->sv_last_ms = now_ms;
        A->sv_sub = REC_SV_BAD;
        if (tqrec_flash(TQREC_PAGE(p), (const uint32_t *) (const void *) tqrec_buf)) A->sv_sub = REC_SV_CHECK;
        return TQREC_RUNNING;
    }
    if (A->sv_sub != REC_SV_MAKE) {
        uint32_t ok = (A->sv_sub == REC_SV_CHECK);
        A->sv_sub = REC_SV_MAKE;
        A->sv_step = (uint8_t) (s + 1u);
        if (s == 0u) {
            rec_boot_area();            // what the area page now holds decides, as at the next boot
            return (ok && (A->area == TQREC_VALID)) ? TQREC_RUNNING : TQREC_DONE_FAIL;
        }
        diag_flash_read_begin();
        if (!ok || memcmp(DIAG_FLASH_PTR(TQREC_PAGE(p)), tqrec_buf, 256u) || !diag_flash_read_ok()) return TQREC_DONE_FAIL;
        if (k != A->sv_np) return TQREC_RUNNING;
        rec_at_change(A->sv_p);
        A->blocks++;
        A->index = A->hdr.index;
        return TQREC_DONE_OK;
    }
    if (s == 1u) {
        A->sv_crc = diag_slice(0xFFFF, (const uint8_t *) &A->hdr, TQREC_H_CRC);
        A->sv_crc = diag_slice(A->sv_crc, tqrec_buf + TQREC_HDR, rec_fill(0));
        A->sv_step = 2u;
        return TQREC_RUNNING;
    }
    if (s == 0u) {
        uint16_t *b = (uint16_t *) (void *) tqrec_buf;
        memset(tqrec_buf, 0xFF, 256u);
        *(uint32_t *) (void *) b = TQREC_AREA_MAGIC;
        b[TQREC_A_EPOCH / 2u] = A->epoch;
        b[3] = DIAG_BUILD_ID;
        tqrec_buf[TQREC_A_FORM] = TQREC_FORM;
        b[TQREC_AREA_CRC / 2u] = diag_slice(0xFFFF, tqrec_buf, TQREC_AREA_CRC);
    } else if (k < A->sv_np) {
        uint32_t m = rec_fill(k);
        A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m);
    } else {
        A->hdr.crc = A->sv_crc;
        rec_fill(0);
        memcpy(tqrec_buf, &A->hdr, TQREC_HDR);
    }
    A->sv_sub = REC_SV_PAGE;
    return TQREC_RUNNING;
}

// the blocks by age: a later session's, then a higher index's, is the newer
static inline __attribute__((always_inline)) uint32_t rec_age(uint32_t p)
{
    const tqrec_hdr_t *h = TQREC_HPTR(p);
    return ((uint32_t) h->session << 14) | ((uint32_t) h->index << 6) | p;
}

const tqrec_hdr_t *rec_nth(uint32_t n)
{
    for (uint32_t p = 1u; p < TQREC_AREA_PAGES; p++) {
        if (!rec_at(p)) continue;
        uint32_t newer = 0, age = rec_age(p);
        for (uint32_t q = 1u; q < TQREC_AREA_PAGES; q++) if (rec_at(q) && (rec_age(q) > age)) newer++;
        if (newer == n) return TQREC_HPTR(p);
    }
    return 0;
}

uint8_t rec_delete(uint32_t session, uint32_t index, uint32_t crc)
{
    for (uint32_t p = 1u; rec_ready() && (p < TQREC_AREA_PAGES); p++) {
        const tqrec_hdr_t *h = TQREC_HPTR(p);
        if (!rec_at(p) || (h->session != session) || (h->index != index) || (h->crc != crc)) continue;
        A->del = (uint8_t) p;
        A->del_n = 0;
        return 1u;
    }
    return 0;
}

// one main-loop pass of a delete: its page operation (the gap as a Save's), and in a pass of its own what the page reads
// then. Not erased: again, REC_DEL_TRIES in all; the bike moves first: no (more) page
TQREC_CODE uint8_t rec_delete_step(uint32_t now_ms, uint8_t still)
{
    uint32_t p = A->del, erased = 0xFFFFFFFFu;
    if (!p) return 0;
    if (A->del_n & 1u) {
        const uint32_t *w = (const uint32_t *) (const void *) DIAG_FLASH_PTR(TQREC_PAGE(p));
        diag_flash_read_begin();
        for (uint32_t i = 0; i < 64u; i++) erased &= w[i];
        if ((erased == 0xFFFFFFFFu) && diag_flash_read_ok()) {
            rec_at_change(p);
            A->blocks--;
            A->del = 0;
        } else if (++A->del_n >= 2u * REC_DEL_TRIES) {
            A->del = 0;
        }
    } else if (!still) {
        A->del = 0;
    } else if ((uint32_t) (now_ms - A->sv_last_ms) >= DIAG_SAVE_PAGE_GAP_MS) {
        A->sv_last_ms = now_ms;
        A->del_n++;
        (void) tqrec_flash(TQREC_PAGE(p), 0);
    }
    return 1u;
}

// the erase mailbox (rec_store.h; the hub's ruling of 2026-12-09), in passes as the Save's: the request checked against
// the page as flash holds it NOW; the page operation (the area not ready from there on: no Save starts on it); what the
// page reads then
enum { REC_ER_NONE, REC_ER_CHECKED, REC_ER_DONE, REC_ER_BAD };
TQREC_CODE void tqrec_erase_poll(uint8_t still, uint8_t saving)
{
    volatile tqrec_mbox_t *m = &tqrec_mbox;
    uint32_t key = m->key, er = A->er, a = TQREC_ERASE_BAD;
    if (er >= REC_ER_DONE) {
        a = TQREC_ERASE_FAILED;
        diag_flash_read_begin();
        rec_boot_area();                // erased = EMPTY (a new epoch); what it reads decides, as at a boot
        if ((er == REC_ER_DONE) && diag_flash_read_ok() && (A->area == TQREC_EMPTY)) {
            rec_no_block();
            a = TQREC_ERASE_DONE;
        }
    } else if (!key) {
        A->er = REC_ER_NONE;            // no request (the key is written last), or one taken back
        return;
    } else if (key == TQREC_ERASE_KEY) {
        a = !still ? TQREC_ERASE_NOT_STILL : (saving ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED);
        if (a == TQREC_ERASE_CHANGED) {
            const uint8_t *ap = DIAG_FLASH_PTR(TQREC_AREA_BASE);
            if (er == REC_ER_CHECKED) {
                A->er = tqrec_flash(TQREC_AREA_BASE, 0) ? REC_ER_DONE : REC_ER_BAD;
                A->area = TQREC_NOT_READY;
                return;
            }
            diag_flash_read_begin();
            if ((diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()) {
                A->er = REC_ER_CHECKED;
                return;
            }
        }
    }
    A->er = REC_ER_NONE;
    m->key = 0;
    m->crc = 0;
    m->answer = (uint16_t) (TQREC_ERASE_ANS | a);
}
