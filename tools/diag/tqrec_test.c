// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings' ring (rec_ring.c) and area (rec_store.c) on the host: the REAL files, compiled with -DDIAG_HOST,
 * against a simulated flash (the region 0x1000C000 ... 0x10010FFF and the four pages below it), with diag_crc from
 * diag_store.c and crc16 from common.c extracted verbatim. The card (rec_engine.c) and the wire are rec_card_test.c's.
 *
 *   ./tqrec_test [IMAGE]    ALL OK, exit 0; IMAGE: the region after the last test, for rec_decode.py --verify
 *
 * What is checked (ebike-docs specs/recording-cards-contract.md, section 7; rec_ring.h, rec_store.h):
 *   F  the ring and STROKES' format, byte by byte against an independent model of the input; W the wrap, complete records
 *   C  the area filled to its last page
 *   B  while saving, the block count, the append point and the pages free stay as before
 *   N / E  not ready, the area page and the epoch, the boot scan, an area of the form before
 *   X  failures: a page that does not program, the bike moving, a torn block: the window kept
 *   A  no page operation outside the area; the code pages never written
 *   D  the queue's depth against the main loop's timing: 30.5 ms between two drains, the watchdog's bound, loses nothing;
 *      33 ms does, and the block says so
 *   K  the boot reading with the code pages present
 *   M  the erase mailbox
 *   L  a delete, the list, the holes; the power cut at every byte of a delete and of a Save into a hole, then the boot
 */
#define DIAG_HOST 1
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "diag_store.h"
#include "rec_host.h"

#include "crc16_extract.inc"
#include "diag_crc_extract.inc"
static uint32_t slice_bad;
static uint32_t gap_crc, gap_crc_max, gap_mixed;        // C5 / K5: the checksum bytes since the pass began; a pass with a page and any
// diag_store.c's real diag_slice (C5): its callers are held to 1 ... 256 B a call
#define DIAG_PASS(n) do { if (!(n) || ((n) > 256u)) slice_bad++; gap_crc += (n); } while (0)
#include "diag_slice_extract.inc"
static void gap_end(uint32_t pages)
{
    if (gap_crc > gap_crc_max) gap_crc_max = gap_crc;
    if (pages > 1u || (pages && gap_crc)) gap_mixed++;
    gap_crc = 0;
}

uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START] __attribute__((aligned(256)));
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE] __attribute__((aligned(256)));
#define AREA (&diag_host_flash[TQREC_AREA_BASE - DIAG_FLASH_START])     // the area page in the simulated flash

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ---- the simulated flash
static uint32_t ops, ops_outside, fail_op, torn_op, ecc_once, lie_op, err_op, half_op;
#define OPLOG 65536u         // the page operations logged (F2's cases add some 1,400)
static uint32_t op_addr[OPLOG], op_ms[OPLOG];
// the power lost in page operation number cut_op: a program's page erased and its first cut_n bytes written; an erase's
// first (cut_end 1: last) cut_n bytes erased. cut_end 2: all of it but one bit of where a header has its data_len, left 1
// (a program), or that bit alone (an erase): a header of this epoch, whole but for its length
static uint32_t cut_op, cut_n, cut_end;
static jmp_buf cut_jmp;
static uint32_t now;
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if (ops < OPLOG) { op_addr[ops] = addr; op_ms[ops] = now; }
    ops++;
    // diag_flash_page's own range in the region (diag.c): the code pages and the ride summary included, so that a
    // write the guard should have refused lands (and is seen)
    if ((addr < DIAG_FLASH_START) || (addr >= DIAG_FLASH_END) || (addr & 255u)) { ops_outside++; return false; }
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END)) ops_outside++;
    uint8_t *p = &diag_host_flash[addr - DIAG_FLASH_START];
    if (ops == cut_op) {
        if (cut_end == 2u) { if (src) memcpy(p, src, 256); p[14u + (cut_n >> 3 & 1u)] |= 1u << (cut_n & 7u); }
        else if (src) { memset(p, 0xFF, 256); memcpy(p, src, cut_n); } else memset(cut_end ? p + 256u - cut_n : p, 0xFF, cut_n);
        longjmp(cut_jmp, 1);
    }
    if (ops == torn_op) { memset(p, 0xFF, 256); memcpy(p, src, 100); return false; }      // half a page, then nothing
    if (ops == fail_op) return false;
    if (ops == half_op) { memset(p + 128, 0xFF, 128); return true; }     // an erase that reached the page's second half
    if (ops == lie_op) return true;                 // reported done, nothing changed (the read-back must see it)
    if (src) memcpy(p, src, 256); else memset(p, 0xFF, 256);
    return ops != err_op;           // err_op: done, but reported failed
}
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { if (ecc_once) { ecc_once = 0; return false; } return true; }

// one main-loop pass of a Save / the mailbox served to its end (a pass a step), each pass's checksum and pages counted
static uint8_t pass_save(uint32_t t, uint8_t still)
{
    uint32_t o0 = ops; gap_crc = 0;
    uint8_t r = rh_save_step(t, still);
    gap_end(ops - o0);
    return r;
}
static void pass_poll(uint8_t still, uint8_t saving)
{
    for (uint32_t i = 0; i < 5u; i++) {
        uint32_t o0 = ops; gap_crc = 0;
        tqrec_erase_poll(still, saving);
        gap_end(ops - o0);
        if (!tqrec_mbox.key) return;
    }
}

// ---- the values the firmware hands in (systick.c / ebike_app.c in the image)
static uint32_t vals = 0x0A0B0Cu;
static uint32_t app_ready = 1;
uint32_t tqrec_status_vals(void) { return vals; }
uint32_t tqrec_app_values(tqrec_hdr_t *h)
{
    h->off_raw = 241; h->off_clamp = 241; h->vbat = 3650; h->level = 7; h->mode = 1;
    return app_ready;
}
#define BASE 225u       // off_clamp - 16

static const uint8_t *F(uint32_t a) { return DIAG_FLASH_PTR(a); }
static const tqrec_hdr_t *H(uint32_t page) { return (const tqrec_hdr_t *) (const void *) F(TQREC_AREA_BASE + page * 256u); }
// the first page behind the last block (the area's end: none free behind it), from the store's own map
static uint32_t nxt(void)
{
    uint32_t e = 1;
    for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) if ((tqrec_a.at[p >> 5] >> (p & 31u)) & 1u) e = p + rec_pages(H(p)->data_len);
    return e;
}

// the code pages as the flash holds them (the TQREC_CODE functions): bytes that are not 0xFF
#define CODE (&diag_host_flash[TQREC_CODE_BASE - DIAG_FLASH_START])
#define CODE_LEN (TQREC_AREA_BASE - TQREC_CODE_BASE)
static uint8_t code_byte(uint32_t i) { return (uint8_t) (0x4Bu + i * 7u); }
static uint32_t code_intact(void) { for (uint32_t i = 0; i < CODE_LEN; i++) if (CODE[i] != code_byte(i)) return 0; return 1; }
static void erase_all(void)
{
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash); memset(diag_host_low, 0xFF, sizeof diag_host_low);
    for (uint32_t i = 0; i < CODE_LEN; i++) CODE[i] = code_byte(i);
}

// a fresh power-on: the area as the flash holds it, STROKES armed; the boot zero taken
static void power_on(void)
{
    memset(&tqrec, 0, sizeof tqrec);
    memset(&tqrec_a, 0, sizeof tqrec_a);
    memset(tqrec_ring, 0x5A, TQREC_RING_BYTES);
    rh_boot();
}

static void rh_boot_keep(void) { rec_store_boot(RH_SESSION); }      // the area read again, the ring as it is

static void ms(uint16_t raw12, uint32_t ev, uint32_t still)
{
    (void) still;                          // (the rider's standstill is the card's business, not the ring's)
    tqrec_tick(raw12, (uint8_t) ev);       // SysTick queues the ms
    rec_ring_poll();                       // the main loop's pass formats it
    now++;
}

// a block Save to its end (the main loop's passes, 1 ms apart): TQREC_DONE_OK / DONE_FAIL; `move`: the bike moves
// from that pass on (0: never)
static uint32_t save(uint32_t move)
{
    if (!tqrec.n || !rec_fits(1u)) return 98;      // (the card never starts such a Save)
    rh_save_start(now);
    for (uint32_t i = 1; i < 100000u; i++) {
        now++;
        uint8_t r = pass_save(now, (uint8_t) (!move || (i < move)));
        if (r != TQREC_RUNNING) return r;
    }
    return 99;
}

static uint32_t crc_of(const uint8_t *h, const uint8_t *d, uint32_t n)
{
    return diag_crc(diag_crc(0xFFFF, h, TQREC_H_CRC), d, (uint16_t) n);
}

// the block at page p: its header checks (STROKES, the only kind), its data copied out (n bytes)
static uint32_t block(uint32_t p, uint8_t *out)
{
    const tqrec_hdr_t *h = H(p);
    CHECK(h->magic == TQREC_BLOCK_MAGIC, "block magic at page %u", p);
    CHECK(h->form == 3u && h->hdr_len == 64u && h->recipe == TQREC_STROKES && h->source == REC_SRC_FORMATTER && !h->frame && !h->nsig, "form %u, header %u B, recipe %u, source %u", h->form, h->hdr_len, h->recipe, h->source);
    CHECK(h->build == 537u && h->epoch == tqrec_a.epoch && !h->card && !h->trig_sig && !h->pre_n, "the header's other fields");
    CHECK(h->off_raw == 241 && h->off_clamp == 241 && h->vbat == 3650 && h->level == 7 && h->mode == 1, "app values");
    CHECK(h->session == 0x1234u, "session");
    memcpy(out, (const uint8_t *) h + TQREC_HDR, h->data_len);
    CHECK(crc_of((const uint8_t *) h, out, h->data_len) == h->crc, "block crc at page %u", p);
    uint32_t np = (h->data_len + TQREC_HDR + 255u) / 256u;
    for (uint32_t i = TQREC_HDR + h->data_len; i < np * 256u; i++) if (F(TQREC_AREA_BASE + p * 256u)[i] != 0xFFu) { CHECK(0, "padding not 0xFF at %u", i); break; }
    return h->data_len;
}

// G1-0: page 5 is retired (ten zeros); the pages still free, as its P5.3 showed them, from the area's state
static uint32_t pfree(void)
{
    return (tqrec_a.area == TQREC_VALID) ? TQREC_AREA_PAGES - nxt() : ((tqrec_a.area == TQREC_EMPTY) ? TQREC_AREA_PAGES - 1u : 0u);
}
#define NPER (TQREC_STROKES_CAP / TQREC_PERIOD)     // the ring's periods (283)

static uint8_t blk[16384];

// ============================================================================================================ F/P
static void t_strokes(void)
{
    erase_all();
    power_on();
    CHECK(!tqrec.n && tqrec.on, "empty at the start: n %u", tqrec.n);
    // 3 s at a standstill
    uint32_t t = 0;
    for (; t < 3000u; t++) ms((uint16_t) ((BASE + 10u + (t / 100u) % 50u) << 2), 0, 1);
    CHECK(tqrec.n == 30u * TQREC_PERIOD, "standing is recorded: n %u", tqrec.n);
    // the ride: 25 edges at a period of 47 ms (one reset at edge 22), each 10 ms window's torque from its time
    uint32_t edge_at[64], ne = 0, reset_at = 0;
    for (uint32_t k = 0; k < 25u; k++) edge_at[ne++] = 3005u + k * 47u;
    reset_at = edge_at[22] + 3u;
    uint32_t t_end = 3005u + 25u * 47u + 200u;      // then 200 ms more, riding (not still)
    tqrec_stage_live(77);
    for (; t < t_end; t++) {
        uint32_t ev = 0;
        for (uint32_t k = 0; k < ne; k++) if (edge_at[k] == t) ev |= TQREC_EV_EDGE;
        if (t == reset_at) ev |= TQREC_EV_RESET;
        if ((t >= 3400u) && (t < 3420u)) ev |= TQREC_EV_BRAKE;
        if ((t % 25u) == 0u) tqrec_stage_live((uint16_t) (t % 151u));
        ms((uint16_t) ((BASE + (t % 200u)) << 2), ev, 0);
    }
    // the window: every whole period; the last partial one not
    uint32_t first = 0u;
    uint32_t periods = (t_end - first) / 100u;
    CHECK(tqrec.n == periods * TQREC_PERIOD, "the segment %u B, not %u periods", tqrec.n, periods);
    uint32_t pre_blocks = tqrec_a.blocks;
    uint32_t now_save = now;
    CHECK(save(0) == TQREC_DONE_OK, "STROKES save");
    uint32_t len = block(1, blk);
    CHECK(len == periods * 28u, "STROKES length %u, not %u periods", len, periods);
    CHECK(H(1)->dur == periods && H(1)->index == pre_blocks + 1u && H(1)->flags == 0u && H(1)->trig_ms == now_save - periods * 100u, "dur %u seq %u flags %02x", H(1)->dur, H(1)->index, H(1)->flags);
    // every word against the input
    uint32_t bad = 0, live_seen = 0;
    uint32_t eidx = 0, live_w = 0;
    (void) live_w;
    for (uint32_t pi = 0; pi < periods; pi++) {
        uint32_t t0 = first + pi * 100u;
        const uint8_t *p = &blk[pi * 28u];
        for (uint32_t wd = 0; wd < 10u; wd++) {
            uint32_t ts = t0 + wd * 10u, sum = 0, em = 15u, rst = 0, brk = 0;
            for (uint32_t m = 0; m < 10u; m++) {
                uint32_t tt = ts + m;
                uint32_t raw10 = (tt < 3000u) ? BASE + 10u + (tt / 100u) % 50u : BASE + (tt % 200u);
                sum += raw10 - BASE;
                for (uint32_t k = 0; k < ne; k++) if ((edge_at[k] == tt) && (em == 15u)) em = m;
                for (uint32_t k = 0; k < ne; k++) if (edge_at[k] == tt) eidx = (eidx + 1u) % 20u;
                if (tt == reset_at) { rst = 1; eidx = 0; }
                if ((tt >= 3400u) && (tt < 3420u)) brk = 1;
            }
            uint32_t want0 = sum / 10u, want1 = em | ((eidx & 3u) << 4) | (rst << 6) | (brk << 7);
            if ((p[wd * 2u] != want0) || (p[wd * 2u + 1u] != want1)) {
                if (bad++ < 5) printf("  STROKES period %u word %u: %02x %02x, not %02x %02x\n", pi, wd, p[wd * 2u], p[wd * 2u + 1u], want0, want1);
            }
        }
        uint32_t cnt = p[20] >> 5;
        if (((p[20] & 31u) != eidx) || (p[21] != 0x0C) || (p[22] != 0x0B) || (p[23] != 0x0A) || (cnt > 4u)) {
            if (bad++ < 5) printf("  STROKES status %u: %02x %02x %02x %02x\n", pi, p[20], p[21], p[22], p[23]);
        }
        for (uint32_t i = 0; i < 4u; i++) {
            if ((i >= cnt) != (p[24u + i] == 0xFFu)) { if (bad++ < 5) printf("  STROKES live %u/%u\n", pi, i); }
            if (i < cnt) live_seen++;
        }
    }
    CHECK(bad == 0, "STROKES words: %u wrong", bad);
    // the 25 ms live norms: 4 per 100 ms while riding (one staged at 3005)
    CHECK(live_seen >= 4u * ((t_end - 3005u) / 100u) - 4u, "live norms: %u", live_seen);
    CHECK(!tqrec.n && tqrec_a.blocks == pre_blocks + 1u && tqrec_a.area == TQREC_VALID
          && nxt() == 1u + (len + TQREC_HDR + 255u) / 256u,
          "after the Save: n %u, blocks %u next %u", tqrec.n, tqrec_a.blocks, nxt());
}

// ============================================================================================================ W
static void t_wrap(void)
{
    // STROKES: 40 s of riding into a 28.3 s ring
    erase_all();
    power_on();
    for (uint32_t t = 0; t < 40000u; t++) ms((uint16_t) ((BASE + 1u + (t / 100u) % 200u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(tqrec.n == TQREC_STROKES_CAP, "STROKES wrapped: the segment %u B", tqrec.n);
    CHECK(save(0) == TQREC_DONE_OK, "save");
    uint32_t len = block(1, blk);
    CHECK(len == TQREC_STROKES_CAP && !H(1)->flags && H(1)->dur == NPER, "STROKES full ring: %u flags %02x dur %u", len, H(1)->flags, H(1)->dur);
    CHECK(blk[len - 28u] == 1u + 399u % 200u && blk[0] == 1u + (399u - (NPER - 1u)) % 200u, "STROKES: the newest %u periods (%u ... %u)", NPER, blk[0], blk[len - 28u]);
    CHECK((nxt() - 1u) == 32u, "a full STROKES ring is 32 pages: %u", nxt() - 1u);
}

// only COMPLETE records in the ring (the hub's ruling of 2026-12-10): period i carries t8 = 1 + i % 250 in every word, so a
// record half written over another shows. Saved at the exact fill and round it, at every 10 ms of the record in progress
static void t_complete(void)
{
    uint32_t mixed = 0, lens = 0;
    for (uint32_t per = NPER - 1u; per <= NPER + 2u; per++)
        for (uint32_t w = 0; w < 10u; w++) {
            erase_all();
            power_on();
            for (uint32_t t = 0; t < per * 100u + w * 10u; t++) ms((uint16_t) ((BASE + 1u + (t / 100u) % 250u) << 2), ((t % 50u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
            CHECK(save(0) == TQREC_DONE_OK, "save");
            uint32_t len = block(1, blk), n = len / 28u, want = (per < NPER) ? per : NPER;
            if (len != want * 28u) lens++;
            for (uint32_t i = 0; i < n; i++)
                for (uint32_t k = 0; k < 10u; k++) if (blk[i * 28u + 2u * k] != 1u + (per - n + i) % 250u) { mixed++; break; }
        }
    CHECK(!mixed && !lens, "complete records only: %u records hold another's words, %u blocks of a wrong length", mixed, lens);
}

// ============================================================================================================ C/B
static void t_full(void)
{
    erase_all();
    power_on();
    // a full STROKES ring (32 pages), then the longest window that fits what is left (24)
    const uint32_t D = TQREC_AREA_PAGES - 1u, FULL = (TQREC_STROKES_CAP + TQREC_HDR + 255u) / 256u, REST = D - FULL;
    const uint32_t PER2 = (REST * 256u - TQREC_HDR) / TQREC_PERIOD;
    for (uint32_t b = 0; b < 2u; b++) {
        uint32_t per = b ? PER2 : 300u, np = b ? REST : FULL;
        for (uint32_t t = 0; t < per * 100u; t++) ms((uint16_t) ((BASE + 1u + b) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
        uint32_t blocks0 = tqrec_a.blocks, next0 = nxt(), t0 = now, o0 = ops, r = TQREC_RUNNING, during = 0;
        CHECK(pfree() == (b ? REST : D) && rec_pages(tqrec.n) == np, "before Save %u: %u pages free, the window %u", b, pfree(), rec_pages(tqrec.n));
        rh_save_start(now);
        while (r == TQREC_RUNNING) {
            now++;
            if ((tqrec_a.blocks != blocks0) || (nxt() != next0)) during++;
            r = pass_save(now, 1);
        }
        CHECK(during == 0, "(b): %u passes showed the block being written", during);
        printf("tqrec_test: a block of %u pages (%s): %u page operations, %u ms on the ms clock, %.1f ... %.1f s with the pages' masked time\n",
               np, b ? "behind a block" : "an empty area", ops - o0, now - t0, (now - t0 + 7.0 * (ops - o0)) / 1000.0, (now - t0 + 10.0 * (ops - o0)) / 1000.0);
        CHECK(r == TQREC_DONE_OK && tqrec_a.blocks == blocks0 + 1u && nxt() == next0 + np && !H(next0)->flags && H(next0)->index == b + 1u,
              "after Save %u: blocks %u, next %u", b, tqrec_a.blocks, nxt());
        block(next0, blk);
        CHECK(blk[0] == b + 1u, "block %u holds its own ride (%u)", b, blk[0]);
    }
    CHECK(pfree() == 0u && nxt() == TQREC_AREA_PAGES && !rec_fits(1u), "full: %u pages free, next %u", pfree(), nxt());
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 2u && nxt() == TQREC_AREA_PAGES, "the boot scan: %u blocks, next %u", tqrec_a.blocks, nxt());
}

// ============================================================================================================ N/E
// a header that counts (its data zeros); and the block at page p: the header, its data, its crc, the padding
static void hdr_of(tqrec_hdr_t *h, uint16_t epoch, uint32_t len)
{
    memset(h, 0, sizeof *h);
    h->magic = TQREC_BLOCK_MAGIC; h->form = 3; h->hdr_len = 64; h->recipe = 1; h->session = 0x1234u; h->index = 1; h->epoch = epoch; h->data_len = (uint16_t) len;
}
static void put_block(uint32_t p, const tqrec_hdr_t *h)
{
    uint8_t *op = &AREA[256u * p];
    uint32_t np = (h->data_len + 64u + 255u) / 256u, room = (uint32_t) sizeof diag_host_flash - (TQREC_AREA_BASE - DIAG_FLASH_START) - 256u * p;
    if (np * 256u <= room) { memset(op, 0xFF, np * 256u); memset(op + 64, 0, h->data_len); }
    else memset(op, 0xFF, 256);
    memcpy(op, h, 64);
    if (np * 256u <= room) ((tqrec_hdr_t *) (void *) op)->crc = (uint16_t) crc_of(op, op + 64, h->data_len);
}

// an area of the form before (465 / 473: blocks "TQRB", base 0x1000C400), as G1's first boot finds it: the flash put the
// new image's code over the old pages 0 ... 4 (549: 0 ... 9), so the new area page is the OLD PAGE 5 (549: 10; OLDP). The contract, section 7: anything
// there = NOT READY, nothing erased or written; erased = no live block lies behind it (blocks were appended without a
// gap), and an empty area starts
#define OLDP ((TQREC_AREA_BASE - 0x1000C400u) / 256u)          // the old area's page at the new base
static void old_area(uint32_t last, uint32_t stale)
{
    const uint32_t OB = 0x1000C400u - DIAG_FLASH_START;
    uint8_t *o = &diag_host_flash[OB];
    erase_all();
    for (uint32_t p = 1, n; p <= last; p += n) {        // live blocks of 2 pages (the last cut short to end at `last`)
        n = (last - p + 1u >= 2u) ? 2u : 1u;
        for (uint32_t i = 0; i < n * 256u - 20u; i++) o[p * 256u + i] = (uint8_t) (i * 5u + p);
        memcpy(&o[p * 256u], "TQRB\001\020", 6);
    }
    if (stale) { memset(&o[stale * 256u], 0x33, 256); memcpy(&o[stale * 256u], "TQRB\001\020", 6); }
    for (uint32_t i = 0; i < CODE_LEN; i++) CODE[i] = code_byte(i);     // the flash of the new image
}
static void t_old_area(void)
{
    static uint8_t before[sizeof diag_host_flash];
    CHECK((TQREC_AREA_BASE - 0x1000C400u == OLDP * 256u) && (OLDP == 10u), "the base is the old area's page 10 (549; 537 / 545: 5)");
    for (uint32_t last = 0; last <= 61u; last++)        // the old area's last used page
        for (uint32_t st = 0; st < 3u; st++) {          // and an older epoch's header left behind it: none, at page 5, further on
            uint32_t stale = (st == 0u) ? 0u : ((st == 1u) ? OLDP : OLDP + 4u);
            if (stale && (stale <= last)) continue;
            old_area(last, stale);
            memcpy(before, diag_host_flash, sizeof before);
            uint32_t o0 = ops;
            power_on();
            CHECK(tqrec_a.area == TQREC_EMPTY && rec_fits(TQREC_AREA_PAGES - 1u) && tqrec_a.blocks == 0u && tqrec_a.epoch == 1u && nxt() == 1u,
                  "an old area to page %u (stale %u): area %u, fits %u", last, stale, tqrec_a.area, rec_fits(1u));
            CHECK(ops == o0 && !memcmp(before, diag_host_flash, sizeof before), "an old area to page %u: the boot wrote nothing", last);
        }
    // the first Save over the old blocks: the area page first, then the block, all inside the area; it counts at the next boot
    old_area(20u, 0u);
    power_on();
    memcpy(before, diag_host_flash, sizeof before);
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    uint32_t o1 = ops, out1 = ops_outside;
    CHECK(tqrec.n && save(0) == TQREC_DONE_OK && op_addr[o1] == TQREC_AREA_BASE && ops_outside == out1, "the first Save over old blocks");
    uint32_t end = TQREC_AREA_BASE + nxt() * 256u - DIAG_FLASH_START;
    CHECK(code_intact() && !memcmp(&before[end], &diag_host_flash[end], sizeof before - end), "what is behind the block: untouched");
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u && tqrec_a.epoch == 1u, "the next boot: area %u, %u blocks", tqrec_a.area, tqrec_a.blocks);
    // an old area page (form 1, its crc good) at the base: empty too; form 2 the same, form 3 is the control
    // and form 3 under another magic is nobody's
    for (uint8_t k = 1; k <= 4u; k++) {
        erase_all();
        uint8_t form = (k == 4u) ? 3u : k;
        uint32_t m = TQREC_AREA_MAGIC + ((k == 4u) ? 1u : 0u);
        uint16_t e = 4, b = 473, c;
        memcpy(AREA, &m, 4); memcpy(AREA + 4, &e, 2); memcpy(AREA + 6, &b, 2); AREA[8] = form;
        c = diag_crc(0xFFFF, AREA, 254); memcpy(AREA + 254, &c, 2);
        power_on();
        CHECK(tqrec_a.area == ((k == 3u) ? TQREC_VALID : TQREC_EMPTY), "an area page of form %u: area %u", k, tqrec_a.area);
    }
}

static void t_not_ready_and_epoch(void)
{
    // N: the first boot of 465 on a bike whose slot 0 holds the 2026-12-04 capture header
    erase_all();
    memset(AREA, 0, 64);
    AREA[0] = 0x43; AREA[1] = 0x41;
    power_on();
    CHECK(tqrec_a.area == TQREC_EMPTY && pfree() == TQREC_AREA_PAGES - 1u && rec_fits(TQREC_AREA_PAGES - 1u), "another record's page and no block: empty (area %u)", tqrec_a.area);
    memcpy(&AREA[256 * 3 + 4], "TQR3", 4);              // (the magic, but not at a page's start)
    power_on();
    CHECK(tqrec_a.area == TQREC_EMPTY, "the magic inside a page: no block");
    tqrec_hdr_t one;
    hdr_of(&one, 2u, 100u);
    memcpy(&AREA[256u * (TQREC_AREA_PAGES - 1u)], &one, sizeof one);          // one block's header, in the last page
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY && pfree() == 0u && tqrec_a.blocks == 0u && !rec_fits(1u), "not ready: area %u, %u pages free", tqrec_a.area, pfree());
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(tqrec.n && !rec_fits(1u), "not ready: records, but nothing fits");
    // E: the probe erased page 0 (the verified dump); old blocks of epoch 7 stay in pages 1 ...
    erase_all();
    tqrec_hdr_t old;
    memset(&old, 0, sizeof old);
    hdr_of(&old, 7u, 100u);
    memcpy(&AREA[256], &old, sizeof old);
    old.epoch = 5;
    memcpy(&AREA[256 * 9], &old, sizeof old);
    power_on();
    CHECK(tqrec_a.area == TQREC_EMPTY && tqrec_a.epoch == 8u && tqrec_a.blocks == 0u, "empty: epoch %u (one above 7)", tqrec_a.epoch);
    CHECK(tqrec_a.blocks == 0u && pfree() == TQREC_AREA_PAGES - 1u && nxt() == 1u, "empty: blocks %u, %u pages free (all but the area page), next %u", tqrec_a.blocks, pfree(), nxt());
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    uint32_t ops0 = ops;
    CHECK(save(0) == TQREC_DONE_OK, "the first block Save");
    CHECK(op_addr[ops0] == TQREC_AREA_BASE, "the area page first: %08x", op_addr[ops0]);
    CHECK(op_addr[ops - 1u] == TQREC_AREA_BASE + 256u, "the block's header page last: %08x", op_addr[ops - 1u]);
    const uint8_t *ap = F(TQREC_AREA_BASE);
    CHECK((ap[0] | ap[1] << 8 | ap[2] << 16 | (uint32_t) ap[3] << 24) == TQREC_AREA_MAGIC && (ap[4] | ap[5] << 8) == 8 && (ap[6] | ap[7] << 8) == 537 && ap[8] == TQREC_FORM
          && diag_crc(0xFFFF, ap, 254) == (uint16_t) (ap[254] | ap[255] << 8), "the area page");
    CHECK(H(1)->epoch == 8u && H(1)->index == 1u, "block 1: epoch %u seq %u", H(1)->epoch, H(1)->index);
    // the next power-on: valid, one block; the old epoch-5 header at page 9 is not walked into
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.epoch == 8u && tqrec_a.blocks == 1u && nxt() == 1u + (H(1)->data_len + TQREC_HDR + 255u) / 256u,
          "valid: blocks %u next %u", tqrec_a.blocks, nxt());
    // what counts behind the last block, and what does not: each refusal is for its one reason (the last row counts)
    {
        uint32_t nx = nxt(), ix = tqrec_a.index;
        static const struct { const char *what; uint8_t form, hdr; int8_t ep; uint32_t magic, len; uint8_t bad, yes; } row[] = {
            { "an older epoch's", 3, 64, -1, TQREC_BLOCK_MAGIC, 10, 0, 0 }, { "a newer epoch's", 3, 64, 1, TQREC_BLOCK_MAGIC, 10, 0, 0 },
            { "form 1", 1, 64, 0, TQREC_BLOCK_MAGIC, 10, 0, 0 }, { "form 4", 4, 64, 0, TQREC_BLOCK_MAGIC, 10, 0, 0 },
            { "a 32 B header", 3, 32, 0, TQREC_BLOCK_MAGIC, 10, 0, 0 }, { "the old magic", 3, 64, 0, 0x42525154u, 10, 0, 0 },
            { "past the area's end", 3, 64, 0, TQREC_BLOCK_MAGIC, 0xFF00u, 0, 0 }, { "a crc one bit off", 3, 64, 0, TQREC_BLOCK_MAGIC, 10, 1, 0 },
            { "a block that counts", 3, 64, 0, TQREC_BLOCK_MAGIC, 10, 0, 1 } };
        for (uint32_t i = 0; i < sizeof row / sizeof row[0]; i++) {
            uint8_t *op = &AREA[256u * nx];
            hdr_of(&old, (uint16_t) (8 + row[i].ep), row[i].len);
            old.form = row[i].form; old.hdr_len = row[i].hdr; old.magic = row[i].magic; old.index = 9;
            put_block(nx, &old);
            if (row[i].bad) op[TQREC_H_CRC] ^= 1u;
            power_on();
            CHECK(tqrec_a.blocks == 1u + row[i].yes && nxt() == nx + row[i].yes && tqrec_a.index == (row[i].yes ? 9u : ix),
                  "%s behind the last: %u blocks, next %u, index %u", row[i].what, tqrec_a.blocks, nxt(), tqrec_a.index);
            memset(op, 0xFF, 256);
        }
        // the length, at the area's end: the block that ends with the area's last page counts, one page more does not
        hdr_of(&old, 8u, 3u * 256u - TQREC_HDR);
        put_block(TQREC_AREA_PAGES - 3u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 2u && nxt() == TQREC_AREA_PAGES && rec_free() == TQREC_AREA_PAGES - 3u - nx, "a block to the area's last page counts; the pages before it free (%u)", rec_free());
        // a longer one there would end outside: a good crc over the bytes that follow the area does not make it count
        hdr_of(&old, 8u, 3u * 256u - TQREC_HDR + 1u);
        put_block(TQREC_AREA_PAGES - 3u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 1u && nxt() == nx, "a block one page past the end does not count (%u blocks)", tqrec_a.blocks);
        memset(&AREA[256u * (TQREC_AREA_PAGES - 3u)], 0xFF, 4u * 256u);
        // pages that hold no block between two that count: free, the longest run the one behind the last
        hdr_of(&old, 8u, 300u);
        put_block(nx + 4u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 2u && nxt() == nx + 6u && rec_free() == TQREC_AREA_PAGES - nx - 6u && (rec_runs(4) & 255u) == nx && (rec_runs(5) & 255u) == nx + 6u, "a gap before the last block (next %u)", nxt());
        // the session's highest index, wherever it lies; another session's does not count; 255: no index left
        hdr_of(&old, 8u, 10u); old.index = 200; put_block(nx, &old);
        hdr_of(&old, 8u, 10u); old.index = 31; put_block(nx + 1u, &old);
        hdr_of(&old, 8u, 10u); old.index = 250; old.session = 0x1235u; put_block(nx + 2u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 5u && tqrec_a.index == 200u && rec_fits(1u), "the index goes on from the session's highest: %u", tqrec_a.index);
        hdr_of(&old, 8u, 10u); old.index = 255; put_block(nx + 1u, &old);
        power_on();
        CHECK(tqrec_a.index == 255u && rec_free() && !rec_fits(1u), "index 255: no block more in this session (index %u)", tqrec_a.index);
        for (uint32_t i = 0; i < 6u * 256u; i++) AREA[256u * nx + i] = 0xFFu;
        power_on();
        CHECK(tqrec_a.blocks == 1u && nxt() == nx && tqrec_a.index == ix, "as before");
    }
    // a block with a broken crc ends the walk
    AREA[256 + 40] ^= 1u;
    power_on();
    CHECK(tqrec_a.blocks == 0u && nxt() == 1u, "a broken block ends the walk: %u", tqrec_a.blocks);
    AREA[256 + 40] ^= 1u;
    // a corrupt area page: not ready
    AREA[100] = 0;
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY, "a corrupt area page: not ready");
    AREA[100] = 0xFF;
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID, "restored");
    // review F9: old headers of epoch 0xFFFF and an erased area page: the new epoch is 1, not 0 (0xFFFE: 0xFFFF)
    {
        static const uint16_t top[2] = { 0xFFFFu, 0xFFFEu }, want[2] = { 1u, 0xFFFFu };
        for (uint32_t i = 0; i < 2u; i++) {
            erase_all();
            memset(&old, 0, sizeof old);
            hdr_of(&old, top[i], 100u);
            memcpy(&AREA[256 * 3], &old, sizeof old);
            power_on();
            CHECK(tqrec_a.area == TQREC_EMPTY && tqrec_a.epoch == want[i], "old epoch 0x%04X: the new epoch %u (want %u)", top[i], tqrec_a.epoch, want[i]);
            for (uint32_t t = 0; t < 2000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
            CHECK(save(0) == TQREC_DONE_OK && H(1)->epoch == want[i], "old epoch 0x%04X: block 1 of epoch %u", top[i], H(1)->epoch);
            power_on();
            CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.epoch == want[i] && tqrec_a.blocks == 1u, "old epoch 0x%04X: a power-on walks block 1 (%u)", top[i], tqrec_a.blocks);
        }
    }
}

// ============================================================================================================ X
// rec_store.c's own refusals (the review of E2, S1): a Save started wrongly in each way, as a caller that asked nothing
static void bad_start(const char *what, uint32_t data_len, uint32_t yes)
{
    uint32_t o = ops, n = 0, r = TQREC_RUNNING, t = now;
    static uint8_t before[sizeof diag_host_flash];
    memcpy(before, diag_host_flash, sizeof before);
    rec_save_hdr(0x1234u)->data_len = (uint16_t) data_len;
    rec_save_start(t);
    for (; (n < 400u) && (r == TQREC_RUNNING); n++, t += 60u) r = rec_save_step(t, 1);
    if (yes) { CHECK(r == TQREC_DONE_OK, "%s: saved (answer %u)", what, r); return; }
    CHECK(r == TQREC_DONE_FAIL && n == 1u && ops == o && !memcmp(before, diag_host_flash, sizeof before),
          "%s: refused at once, nothing written (answer %u after %u passes, %u page operations)", what, r, n, ops - o);
}
static void t_store_refuses(void)
{
    erase_all();
    power_on();
    uint32_t o = ops;
    CHECK(rec_save_step(now, 1) == TQREC_DONE_FAIL && ops == o, "a step with no Save started");
    bad_start("no data", 0, 0);
    bad_start("a page more than the area has", (TQREC_AREA_PAGES - 1u) * 256u - TQREC_HDR + 1u, 0);
    bad_start("the longest length (256 pages: 0 in a byte)", 65535u, 0);
    bad_start("the area page not read", 1u, 1);
    o = ops;
    CHECK(rec_save_step(now, 1) == TQREC_DONE_FAIL && ops == o, "a step after the Save's end");
    bad_start("one page more than is free", (TQREC_AREA_PAGES - 2u) * 256u - TQREC_HDR + 1u, 0);
    tqrec_a.index = 255u;
    bad_start("no index left", 1u, 0);
    tqrec_a.index = 1u;
    bad_start("every free page", (TQREC_AREA_PAGES - 2u) * 256u - TQREC_HDR, 1);
    bad_start("a full area", 1u, 0);
    AREA[100] = 0;
    power_on();
    bad_start("an area not ready", 1u, 0);
    AREA[100] = 0xFF;
    // the boot scan's time (S4): headers of this epoch that claim more than the area has (boot_walk.py: the time)
    power_on();
    tqrec_hdr_t h;
    for (uint32_t bad = 1; bad < 3u; bad++) {
        memset(AREA + 256, 0xFF, (TQREC_AREA_PAGES - 1u) * 256u);
        for (uint32_t k = 0; k < bad; k++) {
            hdr_of(&h, tqrec_a.epoch, (TQREC_AREA_PAGES - 1u - k) * 256u - TQREC_HDR);
            h.crc ^= 1u;
            memcpy(AREA + 256u * (1u + k), &h, sizeof h);
        }
        power_on();
        CHECK(tqrec_a.area == TQREC_VALID && !tqrec_a.blocks, "%u damaged headers of the whole area: state %u", bad, tqrec_a.area);
    }
}

static void t_failures(void)
{
    erase_all();
    power_on();
    for (uint32_t t = 0; t < 5000u; t++) ms((uint16_t) ((BASE + 9u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    uint32_t seg = tqrec.n;
    // a page that does not program (the 3rd page operation)
    fail_op = ops + 3u;
    CHECK(save(0) == TQREC_DONE_FAIL, "a failed page: DONE_FAIL");
    fail_op = 0;
    CHECK(tqrec.n == seg && seg && tqrec_a.blocks == 0u, "failed: the segment kept (%u B of %u), blocks %u", tqrec.n, seg, tqrec_a.blocks);
    // the bike moves between pages
    CHECK(save(4) == TQREC_DONE_MOVED, "moving: DONE_MOVED");
    CHECK(tqrec.n == seg && tqrec_a.blocks == 0u, "moving: kept (%u B)", tqrec.n);
    // a double-bit error at the read-back
    ecc_once = 1;
    CHECK(save(0) == TQREC_DONE_FAIL, "ecc: DONE_FAIL");
    // the power lost before the header: torn pages, no header; the boot walk does not see them
    torn_op = ops + 3u;
    CHECK(save(0) == TQREC_DONE_FAIL, "torn");
    torn_op = 0;
    power_on();
    CHECK(tqrec_a.blocks == 0u && nxt() == 1u, "a block without its header is not walked");
    for (uint32_t t = 0; t < 5000u; t++) ms((uint16_t) ((BASE + 9u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(save(0) == TQREC_DONE_OK, "the next Save writes over the torn pages");
    CHECK(tqrec_a.blocks == 1u && H(1)->index == 1u && !tqrec.n, "written: blocks %u, seq %u", tqrec_a.blocks, H(1)->index);
    block(1, blk);
}

// ============================================================================================================ A
static void t_area_bounds(void)
{
    CHECK(ops_outside == 0u, "page operations outside the area: %u", ops_outside);
    uint32_t o = ops;
    CHECK(code_intact(), "the code pages untouched by every test");
    static const uint32_t bad[] = { TQREC_AREA_BASE - 256u, TQREC_CODE_BASE, TQREC_CODE_BASE + 0x200u, TQREC_AREA_END, TQREC_AREA_END + 256u,
                                    DIAG_LOW_BASE, 0x10010E00u, TQREC_AREA_BASE + 1u, TQREC_AREA_BASE + 128u, 0u, 0xFFFFFF00u,
                                    TQREC_AREA_END - 1u, TQREC_AREA_BASE - 1u };
    uint32_t refused = 0;
    for (uint32_t i = 0; i < sizeof bad / sizeof bad[0]; i++) refused += (tqrec_flash(bad[i], (const uint32_t *) (const void *) blk) == 0u);
    CHECK(refused == sizeof bad / sizeof bad[0] && ops == o, "tqrec_flash refuses every address outside the area (%u of %u; %u ops)",
          refused, (uint32_t) (sizeof bad / sizeof bad[0]), ops - o);
    CHECK(tqrec_flash(TQREC_AREA_BASE, (const uint32_t *) (const void *) blk) && tqrec_flash(TQREC_AREA_END - 256u, (const uint32_t *) (const void *) blk),
          "the first and the last page of the area are reachable");
    uint32_t lo = 0xFFFFFFFFu, hi = 0;
    for (uint32_t i = 0; i < ops && i < OPLOG; i++) { if (op_addr[i] < lo) lo = op_addr[i]; if (op_addr[i] > hi) hi = op_addr[i]; }
    printf("tqrec_test: %u page operations, %08x ... %08x\n", ops, lo, hi);
    CHECK((lo >= TQREC_AREA_BASE) && (hi + 256u <= TQREC_AREA_END), "every page operation inside the area");
    CHECK(code_intact() && (ops_outside == 0u), "the code pages still untouched (%u outside)", ops_outside);
    CHECK((TQREC_AREA_BASE == 0x1000CE00u) && (TQREC_AREA_END == 0x10010200u) && (TQREC_AREA_PAGES == 52u), "the bounds as ruled (549: the hub's 2026-12-12 03:27)");
}

// ============================================================================================================ D
// one main-loop pass: `open` ms with the interrupts open (SysTick queues each), then `masked` ms of a page operation
// (SysTick held: one pending tick queued when they open again), then the drain. Returns the depth the drain found
static uint32_t qmax;
static void pass_ms(uint32_t open, uint32_t masked, uint32_t still, uint32_t edge_every)
{
    for (uint32_t i = 0; i < open; i++) {
        tqrec_tick((uint16_t) ((BASE + 7u + (now % 50u)) << 2), (uint8_t) ((edge_every && !(now % edge_every)) ? TQREC_EV_EDGE : 0u));
        now++;
    }
    if (masked) { tqrec_tick((uint16_t) ((BASE + 7u) << 2), 0u); now += masked; }
    uint32_t d = (uint8_t) (tqrec.qw - tqrec.qr);
    if (d > qmax) qmax = d;
    (void) still; rec_ring_poll();
}

static void t_queue_depth(void)
{
    // the passes (ms): 1 the usual (tqrec_main's own worst 940 cycles = 0.03 ms, tqrec_cost.py); 2 ebike_app_controller's
    // every 25 ms; 5 diag_store's checksum pass (code-review-m18, 4 to 5 ms); 1 + 10 masked a page (diag_store.h: 7 erase,
    // 10 program); 11 the longest pass diag_store.h names; 31 the drain-to-drain bound without a page (two watchdog gaps,
    // 30.5 ms: 31 ticks); with a page the service before it shortens the open part (15.26 - 7 + 15.26 at most: 9 + 15)
    static const struct { const char *name; uint32_t still; uint32_t edge; } scenes[] = {
        { "riding", 0, 60 }, { "stopped", 1, 0 } };
    for (uint32_t s = 0; s < sizeof scenes / sizeof scenes[0]; s++) {
        erase_all();
        power_on();
        qmax = 0;
        for (uint32_t t = 0; t < 4000u; t++) {
            uint32_t k = t % 100u;
            if (k == 10u) pass_ms(5, 0, scenes[s].still, scenes[s].edge);
            else if (k == 30u) pass_ms(1, 10, scenes[s].still, scenes[s].edge);
            else if (k == 50u) pass_ms(11, 0, scenes[s].still, scenes[s].edge);
            else if (k == 70u) pass_ms(1, 7, scenes[s].still, scenes[s].edge);
            else if (k == 90u) pass_ms(31, 0, scenes[s].still, scenes[s].edge);     // the watchdog's bound, no page: 30.5 ms
            else if (k == 93u) pass_ms(9, 7, scenes[s].still, scenes[s].edge), pass_ms(15, 0, scenes[s].still, scenes[s].edge);
            else pass_ms((k % 25u) ? 1u : 2u, 0, scenes[s].still, scenes[s].edge);
        }
        printf("tqrec_test: %s: the queue's depth at most %u of %u\n", scenes[s].name, qmax, TQREC_Q);
        CHECK(qmax <= 31u && !tqrec.hole && !tqrec.qlost, "%s: depth %u, lost %u", scenes[s].name, qmax, tqrec.hole);
        if (tqrec.n && rec_fits(1u)) {
            CHECK(save(0) == TQREC_DONE_OK && !(H(1)->flags & TQREC_F_LOST), "%s: the block unmarked (flags %02x)", scenes[s].name, H(1)->flags);
        }
    }
    // forced: one 33 ms pass (the watchdog would reset the controller first): lost, the block marked
    erase_all();
    power_on();
    for (uint32_t t = 0; t < 500u; t++) pass_ms(1, 0, 0, 60);
    pass_ms(33, 0, 0, 60);
    for (uint32_t t = 0; t < 500u; t++) pass_ms(1, 0, 0, 60);
    CHECK(tqrec.hole != 0u, "a 33 ms pass: lost");
    CHECK(save(0) == TQREC_DONE_OK && (H(1)->flags & TQREC_F_LOST), "a 33 ms pass: the block marked (flags %02x)", H(1)->flags);
}

// ============================================================================================================ K
// the boot reading with the code pages present: the area page erased (ready: empty), torn (blocks: not ready; none: empty), whole (valid)
static void t_boot_code(void)
{
    erase_all();
    power_on();
    CHECK(code_intact() && tqrec_a.area == TQREC_EMPTY && tqrec_a.blocks == 0u && tqrec_a.epoch == 1u, "code present, area page erased: empty (%u blocks)", tqrec_a.blocks);
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(tqrec.n && rec_fits(1u), "empty: ready, the block fits");
    CHECK(save(0) == TQREC_DONE_OK && code_intact(), "the first Save after the code pages: written, the code untouched");
    uint8_t whole[256];
    memcpy(whole, AREA, 256);
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u && nxt() > 1u, "whole area page: valid (%u blocks)", tqrec_a.blocks);
    // torn: the area page's programming cut short - its first 16, 100, 253 bytes written, the rest still erased
    static const uint32_t cut[] = { 16u, 100u, 253u };
    for (uint32_t k = 0; k < 3u; k++) {
        memset(AREA, 0xFF, 256);
        memcpy(AREA, whole, cut[k]);
        power_on();
        CHECK(tqrec_a.area == TQREC_NOT_READY && pfree() == 0u && !rec_fits(1u) && code_intact(), "torn area page (%u B): not ready (area %u)", cut[k], tqrec_a.area);
    }
    // a single programmed byte at its end only (the rest erased): not ready either
    memset(AREA, 0xFF, 256);
    AREA[255] = 0x00;
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY, "one byte programmed: not ready");
    memcpy(AREA, whole, 256);
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && code_intact(), "restored: valid");
    // the power lost in the very first Save, over old data: the area page cut at every byte, the block's header not written
    // yet. No block: EMPTY, and the next Save starts again
    for (uint32_t k = 0; k < 256u; k++) {
        erase_all();
        for (uint32_t i = 256u; i < TQREC_AREA_PAGES * 256u; i++) AREA[i] = (uint8_t) (i * 7u + 3u);
        memcpy(AREA, whole, k);
        power_on();
        CHECK(tqrec_a.area == TQREC_EMPTY && rec_fits(TQREC_AREA_PAGES - 1u), "the first area page cut at byte %u: area %u", k, tqrec_a.area);
        if (k % 16u) continue;
        for (uint32_t t = 0; t < 500u; t++) ms((uint16_t) ((BASE + 5u) << 2), 0, 0);
        CHECK(save(0) == TQREC_DONE_OK && code_intact(), "... the next Save");
        power_on();
        CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u, "... counts: area %u, %u blocks", tqrec_a.area, tqrec_a.blocks);
    }
}

// the boot rule on arbitrary flash: what it must say, worked out here from the flash alone
static uint32_t fz = 1;
static uint32_t fr(void) { fz ^= fz << 13; fz ^= fz >> 17; fz ^= fz << 5; return fz; }
static void t_boot_fuzz(uint32_t scans)
{
    static uint8_t before[sizeof diag_host_flash];
    uint32_t n[3] = { 0, 0, 0 }, saves = 0, counted = 0;
    for (uint32_t k = 0; k < scans; k++) {
        erase_all();
        uint32_t kind = fr() % 4u;
        for (uint32_t p = 0; p < TQREC_AREA_PAGES; p++) {            // each page: erased, noise, zeros, an old block
            uint32_t w = (kind == 0u) ? 0u : fr() % 4u;
            uint8_t *b = &AREA[256u * p];
            if (w == 1u) for (uint32_t i = 0; i < 64u; i++) { uint32_t x = fr(); memcpy(b + 4u * i, &x, 4); }
            else if (w == 2u) memset(b, 0, 256);
            else if (w == 3u) memcpy(b, "TQRB\002\020", 6);
        }
        uint32_t ep = 1u + fr() % 3u, nb = (fr() & 1u) ? 0u : fr() % 5u;
        if (!(fr() % 97u)) ep = 0xFFFFu;
        for (uint32_t i = 0, p = 1; i < nb; i++) {      // blocks of this form, some of them damaged
            tqrec_hdr_t h;
            hdr_of(&h, (uint16_t) ep, 1u + fr() % 2500u);
            put_block(p, &h);
            uint32_t d = fr() % 6u;
            if (d == 0u) AREA[256u * p + fr() % 256u] ^= (uint8_t) (1u << (fr() % 8u));
            if (d == 1u) AREA[256u * p + 4u] = (uint8_t) fr();
            p += (h.data_len + 64u + 255u) / 256u + fr() % 3u;
            if (p > TQREC_AREA_PAGES - 11u) break;
        }
        uint32_t ap = fr() % 5u;                        // the area page: as it is, erased, good, a bit off, another form
        if (ap == 1u) memset(AREA, 0xFF, 256);
        if (ap >= 2u) {
            uint32_t m = TQREC_AREA_MAGIC;
            uint16_t e = (uint16_t) ep, c;
            memset(AREA, 0xFF, 256);
            memcpy(AREA, &m, 4); memcpy(AREA + 4, &e, 2); AREA[8] = (ap == 4u) ? 2u : 3u;
            c = diag_crc(0xFFFF, AREA, 254); memcpy(AREA + 254, &c, 2);
            if (ap == 3u) AREA[fr() % 256u] ^= (uint8_t) (1u << (fr() % 8u));
        }
        // the rule
        uint32_t erased = 1, any = 0, good = 0, top = 0;
        for (uint32_t i = 0; i < 256u; i++) if (AREA[i] != 0xFFu) erased = 0;
        uint16_t c16; memcpy(&c16, AREA + 254, 2);
        uint32_t valid = !memcmp(AREA, "TQRA", 4) && AREA[8] == 3u && diag_crc(0xFFFF, AREA, 254) == c16;
        for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {
            const uint8_t *b = &AREA[256u * p];
            uint32_t e = b[12] | (uint32_t) b[13] << 8, len = b[14] | (uint32_t) b[15] << 8;
            if (memcmp(b, "TQR3", 4)) continue;
            any |= (e != 0u);
            if (e > top) top = e;
            if (b[4] == 3u && b[5] == 64u && len && p * 256u + 64u + len <= TQREC_AREA_PAGES * 256u
                    && crc_of(b, b + 64, len) == (b[62] | (uint32_t) b[63] << 8)) good++;
        }
        memcpy(before, diag_host_flash, sizeof before);
        uint32_t o0 = ops, out0 = ops_outside;
        power_on();
        CHECK(ops == o0 && !memcmp(before, diag_host_flash, sizeof before), "fuzz %u: the boot wrote", k);
        CHECK(valid ? (tqrec_a.area != TQREC_EMPTY) : (tqrec_a.area == ((any && !erased) ? TQREC_NOT_READY : TQREC_EMPTY)),
              "fuzz %u: valid %u erased %u blocks %u (%u that count): area %u", k, valid, erased, any, good, tqrec_a.area);
        CHECK(!good || tqrec_a.area != TQREC_EMPTY || erased, "fuzz %u: EMPTY over a block that counts", k);
        if (tqrec_a.area == TQREC_EMPTY) CHECK(tqrec_a.epoch == ((top >= 0xFFFFu) ? 1u : top + 1u), "fuzz %u: epoch %u, the blocks' top %u", k, tqrec_a.epoch, top);
        n[tqrec_a.area]++;
        counted += good;
        if (!(k % 64u)) {
            uint32_t empty = (tqrec_a.area == TQREC_EMPTY), fits = rec_fits(1u);
            ops = 0; o0 = 0;                            // (the log's start)
            for (uint32_t t = 0; t < 200u; t++) ms((uint16_t) ((BASE + 5u) << 2), 0, 0);
            uint32_t r = save(0);
            CHECK(!fits || r == TQREC_DONE_OK, "fuzz %u: a Save that fits: %u", k, r);
            CHECK(fits || ops == o0, "fuzz %u: a Save with no room wrote", k);
            CHECK(!empty || op_addr[o0] == TQREC_AREA_BASE, "fuzz %u: an empty area's first page operation at %08x", k, op_addr[o0]);
            CHECK(ops_outside == out0 && code_intact(), "fuzz %u: a write outside the area", k);
            saves++;
        }
    }
    CHECK(n[0] > scans / 50u && n[1] > scans / 50u && n[2] > scans / 50u, "the fuzz meets every state: %u %u %u", n[0], n[1], n[2]);
    printf("tqrec_test: the boot rule on %u arbitrary flashes: not ready %u, empty %u, valid %u; %u blocks that count; %u Saves\n", scans, n[0], n[1], n[2], counted, saves);
}

// the flashes a bike can bring: the hub's copy of 473's area with 4 blocks (62 pages from 0x1000C400); G1's own area, kept
// over a flash of the same image, and with its area page damaged
static void t_start_flashes(const char *fn)
{
    static uint8_t keep[sizeof diag_host_flash];
    erase_all();
    FILE *f = fopen(fn, "rb");
    uint32_t got = f ? (uint32_t) fread(&diag_host_flash[0x1000C400u - DIAG_FLASH_START], 1, 62u * 256u, f) : 0u;
    if (f) fclose(f);
    CHECK(got == 62u * 256u && !memcmp(&diag_host_flash[0x1000C400u - DIAG_FLASH_START], "TQRA", 4), "%s: 473's area, %u B", fn, got);
    for (uint32_t i = 0; i < CODE_LEN; i++) CODE[i] = code_byte(i);     // (the new image's flash: its code pages)
    power_on();
    CHECK(tqrec_a.area == TQREC_EMPTY && rec_fits(TQREC_AREA_PAGES - 1u), "473's area with 4 blocks behind: area %u", tqrec_a.area);
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), 0, 0);
    CHECK(save(0) == TQREC_DONE_OK && code_intact(), "the first Save over it");
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u, "its block counts");
    memcpy(keep, diag_host_flash, sizeof keep);
    for (uint32_t i = 0; i < CODE_LEN; i++) CODE[i] = code_byte(i);     // the same image flashed again
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u && !memcmp(keep, diag_host_flash, sizeof keep), "G1's area after a flash of the same image: kept");
    AREA[100] = 0;
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY && !rec_fits(1u), "G1's area, its page damaged: not ready (area %u)", tqrec_a.area);
}

// ============================================================================================================ S
// small rules: the gap between page operations; the queue; stopped and started
static void t_small(void)
{
    erase_all();
    power_on();
    uint32_t ops0 = ops;
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), 0, 1);
    CHECK(save(0) == TQREC_DONE_OK, "save");
    uint32_t gap = 99999;
    for (uint32_t i = ops0 + 1u; i < ops; i++) if (op_ms[i] - op_ms[i - 1u] < gap) gap = op_ms[i] - op_ms[i - 1u];
    CHECK(ops - ops0 >= 3u && gap >= DIAG_SAVE_PAGE_GAP_MS, "the gap between page operations: %u ms (at least %u)", gap, DIAG_SAVE_PAGE_GAP_MS);
    // Q: the queue (the cost ruling (A)): 32 ms queued between two passes are formatted in order, nothing lost; the 33rd
    // and later are not kept and the segment is marked lost (the block's flags bit 2); the next segment starts unmarked
    // the top one of the 12 ADC bits: clamped, not wrapped
    erase_all();
    power_on();
    for (uint32_t i = 0; i < 10u; i++) tqrec_tick(0x800u, TQREC_EV_EDGE);
    rec_ring_poll();
    CHECK(tqrec.rec[0] == 255u && tqrec.po == 2u, "raw12 0x800: t8 %u", tqrec.rec[0]);
    // (G1-0: STROKES, riding; the ms g carries t8 = g + 1, so the 10 ms word w holds the mean 10 w + 5 when every ms
    // came in order; the ms the full queue drops carry 250, which would show in a word)
    erase_all();
    power_on();
#define QRAW(g) ((uint16_t) ((BASE + (g) + 1u) << 2))
    for (uint32_t i = 0; i < TQREC_Q; i++) tqrec_tick(QRAW(i), 0);
    rec_ring_poll();
    CHECK(tqrec.qr == tqrec.qw && tqrec.po == 6u && tqrec.ms10 == 2u && !tqrec.hole, "32 ms between passes: all formatted (word %u, ms %u), lost %u",
          tqrec.po / 2u, tqrec.ms10, tqrec.hole);
    uint32_t bad = 0;
    for (uint32_t i = 0; i < 3u; i++) if (tqrec.rec[2u * i] != 10u * i + 5u) bad++;
    CHECK(bad == 0, "the queue in order: %u words wrong", bad);
    for (uint32_t i = 0; i < TQREC_Q + 8u; i++) tqrec_tick((i < TQREC_Q) ? QRAW(TQREC_Q + i) : (uint16_t) ((BASE + 250u) << 2), 0);
    rec_ring_poll();
    CHECK(tqrec.qr == tqrec.qw && tqrec.po == 12u && tqrec.ms10 == 4u && tqrec.hole != 0u, "40 ms between passes: 32 kept (word %u, ms %u), lost %u",
          tqrec.po / 2u, tqrec.ms10, tqrec.hole);
    for (uint32_t g = 2u * TQREC_Q; g < 2u * TQREC_Q + 100u; g++) ms(QRAW(g), 0, 0);
    CHECK(save(0) == TQREC_DONE_OK && (H(1)->flags & TQREC_F_LOST) && block(1, blk) == TQREC_PERIOD, "the block marked lost: flags %02x, %u B", H(1)->flags, H(1)->data_len);
    bad = 0;
    for (uint32_t i = 0; i < 10u; i++) if ((blk[2u * i] != 10u * i + 5u) || (blk[2u * i + 1u] != 15u)) bad++;
    CHECK(bad == 0, "the block: the ms in order, the 8 dropped not in it (%u words wrong)", bad);
#undef QRAW
    for (uint32_t i = 0; i < 100u; i++) ms((uint16_t) ((BASE + 7u) << 2), 0, 0);
    uint32_t p2 = nxt();
    CHECK(save(0) == TQREC_DONE_OK && !(H(p2)->flags & TQREC_F_LOST) && !tqrec.hole, "the next block unmarked: flags %02x", H(p2)->flags);
    // not recording: SysTick queues nothing, the window does not change, nothing is lost; a page operation then neither
    for (uint32_t i = 0; i < 150u; i++) ms((uint16_t) ((BASE + 7u) << 2), 0, 0);
    uint32_t n0 = tqrec.n, po0 = tqrec.po;
    rec_ring_stop();
    for (uint32_t i = 0; i < 40u; i++) tqrec_tick((uint16_t) ((BASE + 7u) << 2), 0);
    CHECK(tqrec.qr == tqrec.qw && !tqrec.qlost, "stopped: SysTick queues nothing");
    rec_ring_poll();
    rec_ring_hole();
    CHECK(!tqrec.hole && n0 == TQREC_PERIOD && tqrec.n == n0 && tqrec.po == po0, "stopped: the window as it was (%u B), lost %u", tqrec.n, tqrec.hole);
    // a start: empty, whatever the window before left (the half record, the index, the loss, a queued ms)
    rec_ring_start(0, 241u);
    for (uint32_t i = 0; i < 40u; i++) tqrec_tick((uint16_t) ((BASE + 7u) << 2), TQREC_EV_EDGE);
    tqrec.hole = 2u;
    rec_ring_start(0, 300u);
    rec_ring_poll();
    CHECK(!tqrec.n && !tqrec.po && !tqrec.ms10 && !tqrec.eidx && !tqrec.hole && !tqrec.w && tqrec.edge_ms == 15u && tqrec.base == 284u, "a start: an empty window");
    rec_ring_hole();
    CHECK(tqrec.hole != 0u, "a page operation in a window: lost");
    rec_ring_start(0, 10u);
    CHECK(!tqrec.hole && !tqrec.base, "the zero is never below 0");
}

// ---- B: during a block Save the block
// count, the append point and the pages free keep their pre-Save values in every step, from an EMPTY area (the step
// that writes the area page: EMPTY -> VALID) and from a VALID one, through a multi-page block, and change only in the
// step that ends the Save
typedef struct { uint32_t blocks, next, pfree; } area_view_t;
static area_view_t area_view(void) { area_view_t a = { tqrec_a.blocks, nxt(), pfree() }; return a; }
static void t_save_timing(void)
{
    area_view_t v, w;
    erase_all();
    power_on();
    for (uint32_t pass = 0; pass < 2u; pass++) {
        for (uint32_t t = 0; t < 9000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), ((t % 47u) == 0u) ? TQREC_EV_EDGE : 0u, t >= 8800u);
        CHECK(tqrec.n, "(d) a segment");
        v = area_view();
        uint8_t was = tqrec_a.area;
        rh_save_start(now);
        CHECK(tqrec_a.sv_np > 2u, "(d) a multi-page block (%u pages)", tqrec_a.sv_np);
        uint32_t steps = 0, moved = 0, r = TQREC_RUNNING, area_changed_at = 0;
        w = v;
        while ((r == TQREC_RUNNING) && (steps < 100000u)) {
            now++;
            uint8_t a0 = tqrec_a.area;
            r = pass_save(now, 1);
            steps++;
            if ((a0 != tqrec_a.area) && !area_changed_at) area_changed_at = steps;
            w = area_view();
            if ((r == TQREC_RUNNING) && ((w.blocks != v.blocks) || (w.next != v.next) || (w.pfree != v.pfree))) moved++;
        }
        CHECK(r == TQREC_DONE_OK, "(d) the Save ended written (%u)", r);
        CHECK(moved == 0, "(d) %s area: the blocks / the append point / the pages free changed in %u of %u running steps", was == TQREC_EMPTY ? "an EMPTY" : "a VALID", moved, steps);
        if (was == TQREC_EMPTY) CHECK(area_changed_at > 0u && tqrec_a.area == TQREC_VALID, "(d) the area went EMPTY -> VALID during the Save (step %u)", area_changed_at);
        CHECK(w.blocks == v.blocks + 1u && w.next == v.next + tqrec_a.sv_np && w.pfree == v.pfree - tqrec_a.sv_np,
              "(d) in the ending step: blocks %u -> %u, next %u -> %u, pages free %u -> %u", v.blocks, w.blocks, v.next, w.next, v.pfree, w.pfree);
    }
    // the pages still free at a boundary (the hub's ruling on D4: P5.3 = the pages still free): 24 pages free (537 / 545:
    // 32; 549's area of 52 has the segment end at 23), a block of a few pages
    {
        for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), ((t % 47u) == 0u) ? TQREC_EV_EDGE : 0u, t >= 2800u);
        CHECK(tqrec.n && nxt() <= TQREC_AREA_PAGES - 24u, "(d) a segment, the append point %u", nxt());

        tqrec_hdr_t more;                       // one more block, up to 24 pages before the end
        hdr_of(&more, tqrec_a.epoch, (TQREC_AREA_PAGES - 24u - nxt()) * 256u - TQREC_HDR);
        put_block(nxt(), &more);
        rh_boot_keep();
        v = area_view();
        CHECK(v.pfree == 24u, "(d) 24 pages free: %u", v.pfree);
        rh_save_start(now);
        uint32_t r = TQREC_RUNNING, moved = 0, steps = 0;
        w = v;
        while ((r == TQREC_RUNNING) && (steps < 100000u)) {
            now++;
            r = pass_save(now, 1);
            steps++;
            w = area_view();
            if ((r == TQREC_RUNNING) && ((w.blocks != v.blocks) || (w.next != v.next) || (w.pfree != v.pfree))) moved++;
        }
        CHECK(r == TQREC_DONE_OK && moved == 0, "(d) at the boundary: the blocks / the append point / the pages free changed in %u of %u running steps", moved, steps);
        CHECK(w.pfree == 24u - tqrec_a.sv_np && tqrec_a.sv_np > 1u, "(d) %u pages free after the block of %u pages", w.pfree, tqrec_a.sv_np);
    }
}

// ---- the erase mailbox (the hub's ruling of 2026-12-09, conditions 1 - 4)
static uint16_t page0_crc(void) { return diag_crc(diag_crc(0xFFFF, AREA + 128, 128u), AREA, 128u); }
static void req(uint16_t crc, uint16_t nmagic, uint16_t magic)
{
    tqrec_mbox.crc = crc; tqrec_mbox.answer = 0;                            // the word at +4 first
    tqrec_mbox.key = ((uint32_t) magic << 16) | nmagic;                     // then the key (the trigger)
}
static uint32_t mbox_clear(void) { return !tqrec_mbox.crc && !tqrec_mbox.key; }
static uint8_t area_copy[TQREC_AREA_END - TQREC_AREA_BASE];
static void t_erase_mailbox(void)
{
    erase_all();
    power_on();
    for (uint32_t k = 0; k < 2u; k++) {
        for (uint32_t t = 0; t < 4000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), 0, t >= 3800u);
        CHECK(save(0) == TQREC_DONE_OK, "mailbox: block %u", k);
    }
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 2u, "mailbox: a valid area with 2 blocks");
    uint16_t c = page0_crc(), ep = tqrec_a.epoch;
    const uint16_t M = TQREC_ERASE_MAGIC, NM = (uint16_t) ~TQREC_ERASE_MAGIC;
    memcpy(area_copy, AREA, sizeof area_copy);
    uint32_t next0 = nxt();
    // a refusal: nothing written, the area as it was, the mailbox zeroed, the answer and its reason
#define REFUSED(why, ...) do { uint32_t o0 = ops; pass_poll(still, saving); \
        CHECK(ops == o0 && !memcmp(area_copy, AREA, sizeof area_copy) && code_intact() && mbox_clear() \
              && tqrec_mbox.answer == (TQREC_ERASE_ANS | (why)) && tqrec_a.area == TQREC_VALID && nxt() == next0, __VA_ARGS__); } while (0)
    uint8_t still = 1, saving = 0;
    // no request: nothing, no answer
    memset((void *) &tqrec_mbox, 0, sizeof tqrec_mbox);
    uint32_t o0 = ops; pass_poll(1, 0);
    CHECK(ops == o0 && tqrec_mbox.answer == 0 && !memcmp(area_copy, AREA, sizeof area_copy), "mailbox empty: nothing");
    // half a request (the check value only, the key not yet written): nothing, no answer
    tqrec_mbox.crc = c;
    pass_poll(1, 0);
    CHECK(ops == o0 && tqrec_mbox.answer == 0 && tqrec_mbox.crc == c && !tqrec_mbox.key, "the check value alone: nothing, kept for the key");
    CHECK(TQREC_ERASE_KEY == 0x5EA7A158u, "the key 0x%08X", (unsigned) TQREC_ERASE_KEY);
    req(c, NM, (uint16_t) (M ^ 0x0100u)); REFUSED(TQREC_ERASE_BAD, "a wrong magic: BAD");
    req(c, (uint16_t) (NM ^ 1u), M); REFUSED(TQREC_ERASE_BAD, "a wrong complement: BAD");
    req(c, M, M); REFUSED(TQREC_ERASE_BAD, "the magic twice (no complement): BAD");
    req(c, 0, M); REFUSED(TQREC_ERASE_BAD, "the complement 0: BAD");
    req(c, NM, 0xFFFFu); REFUSED(TQREC_ERASE_BAD, "random RAM (0xFFFF): BAD");
    req(c, 0xFFFFu, 0xFFFFu); REFUSED(TQREC_ERASE_BAD, "random RAM (0xFFFFFFFF): BAD");
    req(c, (uint16_t) (NM ^ 0x8000u), M); REFUSED(TQREC_ERASE_BAD, "the complement's top bit off: BAD");
    req(c, NM, (uint16_t) (M ^ 0x0001u)); REFUSED(TQREC_ERASE_BAD, "the magic's low bit off: BAD");
    req(c, M, NM); REFUSED(TQREC_ERASE_BAD, "the halves swapped: BAD");
    req((uint16_t) (c ^ 1u), NM, M); REFUSED(TQREC_ERASE_CHANGED, "a check value one bit off: CHANGED");
    req(0, NM, M); REFUSED(TQREC_ERASE_CHANGED, "check value 0: CHANGED");
    req(c, NM, M); ecc_once = 1; REFUSED(TQREC_ERASE_CHANGED, "an ECC error reading the page: CHANGED");
    still = 0; req(c, NM, M); REFUSED(TQREC_ERASE_NOT_STILL, "moving or the drive on: NOT_STILL"); still = 1;
    saving = 1; req(c, NM, M); REFUSED(TQREC_ERASE_SAVING, "a Save running: SAVING"); saving = 0;
    still = 0; saving = 1; req(0, 0, M); REFUSED(TQREC_ERASE_BAD, "the order: BAD before NOT_STILL"); still = 1; saving = 0;
    still = 0; saving = 1; req(c, NM, M); REFUSED(TQREC_ERASE_NOT_STILL, "the order: NOT_STILL before SAVING"); still = 1; saving = 0;
    still = 1; saving = 1; req(0, NM, M); REFUSED(TQREC_ERASE_SAVING, "the order: SAVING before CHANGED"); saving = 0;
    // a request against an older state of the page: the page changed after the hub's dump (its crc taken before)
    {
        AREA[200] ^= 0x01u;
        memcpy(area_copy, AREA, sizeof area_copy);
        req(c, NM, M);
        uint32_t o1 = ops; pass_poll(1, 0);
        CHECK(ops == o1 && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_CHANGED) && mbox_clear() && !memcmp(area_copy, AREA, sizeof area_copy),
              "the page changed since the dump: CHANGED, nothing written");
        AREA[200] ^= 0x01u;
        memcpy(area_copy, AREA, sizeof area_copy);
    }
    // the page operation fails: FAILED, nothing else written
    {
        req(c, NM, M);
        fail_op = ops + 1u;
        uint32_t o1 = ops, out0 = ops_outside; pass_poll(1, 0);
        fail_op = 0;
        CHECK(ops == o1 + 1u && op_addr[o1] == TQREC_AREA_BASE && ops_outside == out0 && mbox_clear()
              && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_FAILED), "the page operation fails: FAILED (one operation, at the area page)");
        CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 2u && nxt() == next0, "after FAILED (the page unchanged): the area as it was");
    }
    // the page operation reports success but the page does not read back erased: FAILED
    {
        req(c, NM, M);
        lie_op = ops + 1u;
        uint32_t o1 = ops; pass_poll(1, 0);
        lie_op = 0;
        CHECK(ops == o1 + 1u && mbox_clear() && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_FAILED) && !memcmp(area_copy, AREA, sizeof area_copy),
              "the page not erased although the operation said so: FAILED (answer %04X)", tqrec_mbox.answer);
        CHECK(tqrec_a.area == TQREC_VALID && nxt() == next0 && tqrec_a.blocks == 2u, "after it: the area as it was");
    }
    // accepted: exactly the area page erased; pages 1 ... 56, the code pages and the ride summary untouched
    {
        static uint8_t sum0[DIAG_FLASH_END - TQREC_AREA_END];
        memcpy(sum0, &diag_host_flash[TQREC_AREA_END - DIAG_FLASH_START], sizeof sum0);
        req(c, NM, M);
        uint32_t o1 = ops, out0 = ops_outside; pass_poll(1, 0);
        uint32_t ff = 1; for (uint32_t i = 0; i < 256u; i++) if (AREA[i] != 0xFFu) ff = 0;
        CHECK(ops == o1 + 1u && op_addr[o1] == TQREC_AREA_BASE && ops_outside == out0, "accepted: one page operation, at 0x%08X", op_addr[o1]);
        CHECK(ff && !memcmp(area_copy + 256, AREA + 256, sizeof area_copy - 256u) && code_intact()
              && !memcmp(sum0, &diag_host_flash[TQREC_AREA_END - DIAG_FLASH_START], sizeof sum0), "accepted: the area page erased, every other page as it was");
        CHECK(mbox_clear() && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE), "accepted: DONE, the mailbox zeroed");
        CHECK(tqrec_a.area == TQREC_EMPTY && nxt() == 1u && tqrec_a.blocks == 0u && tqrec_a.epoch == ep + 1u, "accepted: an empty area, epoch %u (was %u)", tqrec_a.epoch, ep);
        pass_poll(1, 0);
        CHECK(ops == o1 + 1u && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE), "served once: the next pass does nothing");
        // a replay of the same request (the page's old crc): CHANGED, nothing written
        req(c, NM, M);
        pass_poll(1, 0);
        CHECK(ops == o1 + 1u && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_CHANGED), "a replayed request: CHANGED");
        // the next block starts the new epoch at page 1; a power-on walks it
        for (uint32_t t = 0; t < 4000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), 0, t >= 3800u);
        CHECK(save(0) == TQREC_DONE_OK && H(1)->epoch == ep + 1u && H(1)->index == 3u, "after the erase: block 1 of epoch %u, the index going on", ep + 1u);
        power_on();
        CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u && tqrec_a.epoch == ep + 1u, "a power-on after it: 1 block of the new epoch");
        // two valid area pages (epochs ep and ep + 1): different check values, neither 0 (the in-order crc of a valid
        // page is 0 for every epoch); a request naming the older epoch's page is refused
        uint16_t c2 = page0_crc();
        CHECK(c && c2 && (c2 != c) && (diag_crc(0xFFFF, AREA, 256u) == 0u), "check values: epoch %u 0x%04X, epoch %u 0x%04X (the in-order crc: 0)", ep, c, ep + 1u, c2);
        uint32_t o2 = ops;
        req(c, NM, M); pass_poll(1, 0);
        CHECK(ops == o2 && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_CHANGED), "a request against the older epoch's area page: CHANGED");
    }
    // between its passes: the request taken back, the bike moving, a Save begun: nothing written; and after the page
    // operation no Save starts on an area whose state is not read yet
    {
        uint16_t c3 = page0_crc();
        uint32_t o3 = ops;
        req(c3, NM, M); tqrec_erase_poll(1, 0);
        CHECK(ops == o3 && tqrec_mbox.key, "the mailbox's first pass: the check alone");
        tqrec_mbox.key = 0; tqrec_erase_poll(1, 0);
        req(c3 ^ 1u, NM, M); pass_poll(1, 0);
        CHECK(ops == o3 && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_CHANGED), "a request taken back, then a wrong one: CHANGED, not the first one's erase");
        req(c3, NM, M); tqrec_erase_poll(1, 0); tqrec_erase_poll(0, 0);
        CHECK(ops == o3 && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_NOT_STILL), "moving at the second pass: NOT_STILL");
        req(c3, NM, M); tqrec_erase_poll(1, 0); tqrec_erase_poll(1, 1);
        CHECK(ops == o3 && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_SAVING), "a Save begun at the second pass: SAVING");
        err_op = ops + 1u;
        {
            uint8_t keep[256]; memcpy(keep, AREA, 256); memset(AREA, 0xFF, 256);
            req(page0_crc(), NM, M); pass_poll(1, 0);
            err_op = 0;
            CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_FAILED), "the operation says failed, the page reads erased: FAILED (%04x)", tqrec_mbox.answer);
            memcpy(AREA, keep, 256); power_on(); o3 = ops;
        }
        for (uint32_t t = 0; t < 4000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), 0, t >= 3800u);
        err_op = ops + 1u;
        uint8_t b3 = tqrec_a.blocks;
        CHECK(save(0) == TQREC_DONE_FAIL && tqrec_a.blocks == b3, "a Save whose page reads right but whose operation says failed: FAIL");
        err_op = 0; o3 = ops;
        req(c3, NM, M); tqrec_erase_poll(1, 0); tqrec_erase_poll(1, 0);
        CHECK(ops == o3 + 1u && !rec_fits(1u) && tqrec_mbox.key, "after the page operation: no Save fits until the page is read");
        tqrec_erase_poll(0, 1);
        CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE) && rec_fits(1u), "then DONE, whatever moves meanwhile");
    }
    // the mailbox at boot: .bss (the host: a static, zero); a power-on with any request left over in RAM is not
    // modelled here (the image's startup zeroes .bss: linker.ld, not NOLOAD - checked by the map in the package)
#undef REFUSED
}

// ---- the check values of the pages the hub will meet (the hub's ruling of 2026-12-09, item 1): an ERASED area page and
// the OLD CAPTURE's page now at 0x1000C400 on the bike each give a defined value, pinned here and in the hub's test
// (test_hubmon2_465.py, which also computes them with the motor's C); a request with 0 or 0xFFFF is refused unless that
// really is the page's value
// the bike's page 0x1000C400 as pitstop dumped it (ride_20261208_202232/flash_region.bin offset 0x400, md5
// 157613faf68b29f4e4271b82e34e6cf0; the same in all 20 dumps of 2026-12-06 ... 2026-12-08): old capture data
static const uint8_t old_capture_page[256] = {
    0x45, 0x48, 0x84, 0x17, 0x20, 0x08, 0x5E, 0x18, 0x4E, 0x48, 0x8C, 0x17, 0x12, 0x08, 0x49, 0x19,
    0x4D, 0x48, 0x92, 0x17, 0x09, 0x08, 0x34, 0x1A, 0x51, 0x48, 0x91, 0x17, 0x05, 0x08, 0x1E, 0x1B,
    0x52, 0x48, 0x94, 0x17, 0xFF, 0x07, 0x09, 0x1C, 0x55, 0x48, 0x93, 0x17, 0x04, 0x08, 0xF3, 0x1C,
    0x56, 0x48, 0x91, 0x17, 0x00, 0x08, 0xDE, 0x1D, 0x5A, 0x48, 0x8E, 0x17, 0x02, 0x08, 0xC8, 0x1E,
    0x5E, 0x48, 0x8B, 0x17, 0x01, 0x08, 0xB3, 0x1F, 0x61, 0x48, 0x86, 0x17, 0x00, 0x08, 0x9D, 0x20,
    0x64, 0x48, 0x81, 0x17, 0x00, 0x08, 0x88, 0x21, 0x6F, 0x48, 0x7A, 0x17, 0xFF, 0x07, 0x72, 0x22,
    0x72, 0x48, 0x73, 0x17, 0x00, 0x08, 0x5D, 0x23, 0x7D, 0x48, 0x6D, 0x17, 0xFE, 0x07, 0x48, 0x24,
    0x8B, 0x48, 0x65, 0x17, 0xFE, 0x07, 0x32, 0x25, 0x94, 0x48, 0x5E, 0x17, 0xFD, 0x07, 0x1D, 0x26,
    0x9D, 0x48, 0x58, 0x17, 0xFC, 0x07, 0x07, 0x27, 0xA4, 0x48, 0x4C, 0x17, 0xF9, 0x07, 0xF2, 0x27,
    0xAF, 0x48, 0x45, 0x17, 0xF8, 0x07, 0xDC, 0x28, 0xB3, 0x58, 0x3C, 0x17, 0xF9, 0x07, 0xCA, 0x29,
    0xC0, 0x58, 0x33, 0x17, 0xFB, 0x07, 0xB7, 0x2A, 0xC8, 0x58, 0x2A, 0x17, 0xFC, 0x07, 0xA5, 0x2B,
    0xCB, 0x58, 0x24, 0x17, 0xFD, 0x07, 0x92, 0x2C, 0xD1, 0x58, 0x1E, 0x17, 0xFC, 0x07, 0x80, 0x2D,
    0xD7, 0x58, 0x14, 0x17, 0xFD, 0x07, 0x6D, 0x2E, 0xDC, 0x58, 0x10, 0x17, 0xFF, 0x07, 0x5B, 0x2F,
    0xE0, 0x58, 0x09, 0x17, 0x00, 0x08, 0x48, 0x30, 0xE5, 0x58, 0x08, 0x17, 0x02, 0x08, 0x36, 0x31,
    0xE2, 0x58, 0x05, 0x17, 0xFF, 0x07, 0x23, 0x32, 0xE6, 0x58, 0x08, 0x17, 0x03, 0x08, 0x11, 0x33,
    0xE6, 0x58, 0x07, 0x17, 0x00, 0x08, 0xFE, 0x33, 0xE3, 0x58, 0x09, 0x17, 0x00, 0x08, 0xEC, 0x34
};
#define CV_ERASED       0x30FFu     // the check value of an all-0xFF page
#define CV_OLD_CAPTURE  0x3F80u     // ... of old_capture_page (its in-order crc: 0x5334)
static void t_erase_check_values(void)
{
    const uint16_t M = TQREC_ERASE_MAGIC, NM = (uint16_t) ~TQREC_ERASE_MAGIC;
    static uint8_t rest[DIAG_FLASH_END - TQREC_AREA_BASE - 256u];
    // refused: nothing written, the page and everything after it as they were, the mailbox zeroed, CHANGED
#define CV_REFUSED(cv, ...) do { req((cv), NM, M); uint32_t o0 = ops; memcpy(area_copy, AREA, sizeof area_copy); \
        memcpy(rest, AREA + 256, sizeof rest); uint8_t st0 = tqrec_a.area; pass_poll(1, 0); \
        CHECK(ops == o0 && !memcmp(area_copy, AREA, sizeof area_copy) && !memcmp(rest, AREA + 256, sizeof rest) && code_intact() \
              && mbox_clear() && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_CHANGED) && tqrec_a.area == st0, __VA_ARGS__); } while (0)
    // accepted: one page operation, at the area page; the page erased, the 56 pages after it, the code pages and the
    // ride summary as they were; DONE; an empty area
#define CV_ACCEPTED(cv, ...) do { req((cv), NM, M); uint32_t o0 = ops, out0 = ops_outside; memcpy(rest, AREA + 256, sizeof rest); \
        pass_poll(1, 0); uint32_t ff = 1; for (uint32_t i = 0; i < 256u; i++) if (AREA[i] != 0xFFu) ff = 0; \
        CHECK(ops == o0 + 1u && op_addr[o0] == TQREC_AREA_BASE && ops_outside == out0 && ff && !memcmp(rest, AREA + 256, sizeof rest) \
              && code_intact() && mbox_clear() && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE) \
              && tqrec_a.area == TQREC_EMPTY && nxt() == 1u && !tqrec_a.blocks, __VA_ARGS__); } while (0)

    // (1) an erased area page
    erase_all();
    power_on();
    CHECK(tqrec_a.area == TQREC_EMPTY && page0_crc() == CV_ERASED, "an erased area page: EMPTY, check value 0x%04X (pinned 0x%04X)", page0_crc(), CV_ERASED);
    CV_REFUSED(0, "erased page, check value 0: refused (CHANGED)");
    CV_REFUSED(0xFFFFu, "erased page, check value 0xFFFF: refused (CHANGED)");
    CV_REFUSED(CV_OLD_CAPTURE, "erased page, the old capture's value: refused (CHANGED)");
    CV_ACCEPTED(CV_ERASED, "erased page, its own value 0x%04X: DONE, still erased", CV_ERASED);

    // (2) the old capture's page (not ready), with the pages after it holding old data as well
    erase_all();
    for (uint32_t i = 0; i < sizeof rest; i++) AREA[256u + i] = (uint8_t) (i * 7u + 3u);
    memcpy(AREA, old_capture_page, 256u);
    power_on();
    CHECK(tqrec_a.area == TQREC_EMPTY, "the old capture's page and no block: EMPTY");
    tqrec_hdr_t one;
    hdr_of(&one, 4u, 100u);
    memcpy(AREA + 256u, &one, sizeof one);
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY && page0_crc() == CV_OLD_CAPTURE && diag_crc(0xFFFF, AREA, 256u) == 0x5334u,
          "the old capture's page: NOT_READY, check value 0x%04X (pinned 0x%04X), in-order crc 0x%04X", page0_crc(), CV_OLD_CAPTURE, diag_crc(0xFFFF, AREA, 256u));
    CV_REFUSED(0, "old capture page, check value 0: refused (CHANGED)");
    CV_REFUSED(0xFFFFu, "old capture page, check value 0xFFFF: refused (CHANGED)");
    CV_REFUSED(CV_ERASED, "old capture page, the erased page's value: refused (CHANGED)");
    CV_REFUSED(0x5334u, "old capture page, its in-order crc: refused (CHANGED)");
    CV_ACCEPTED(CV_OLD_CAPTURE, "old capture page, its own value 0x%04X: DONE, the page erased, pages 1 ... 56 untouched", CV_OLD_CAPTURE);

    // (3) a page whose check value really IS 0, and one whose value is 0xFFFF: the request with it is accepted (the two
    // bytes the check value takes last, 126 and 127, chosen so)
    static const uint16_t want[2] = { 0x0000u, 0xFFFFu };
    for (uint32_t k = 0; k < 2u; k++) {
        erase_all();
        memcpy(AREA, old_capture_page, 256u);
        uint32_t v = 0;
        for (v = 0; v < 0x10000u; v++) {
            AREA[126] = (uint8_t) v; AREA[127] = (uint8_t) (v >> 8);
            if (page0_crc() == want[k]) break;
        }
        memcpy(AREA + 256u, &one, sizeof one);
        CHECK(v < 0x10000u, "a page with check value 0x%04X: found (bytes 126/127 = %02X %02X)", want[k], AREA[126], AREA[127]);
        power_on();
        CHECK(tqrec_a.area == TQREC_NOT_READY && page0_crc() == want[k], "that page: NOT_READY, check value 0x%04X", page0_crc());
        CV_REFUSED(want[k ^ 1u], "check value really 0x%04X: a request with 0x%04X refused", want[k], want[k ^ 1u]);
        CV_REFUSED(CV_OLD_CAPTURE, "check value really 0x%04X: the unmodified page's value refused", want[k]);
        CV_ACCEPTED(want[k], "check value really 0x%04X: the request with it accepted (DONE)", want[k]);
    }
#undef CV_REFUSED
#undef CV_ACCEPTED
}

// ============================================================================================================ L
// a block of len data bytes saved (the ring's bytes as they are); its page
static uint32_t put(uint32_t len)
{
    tqrec.n = len;
    for (uint32_t i = 0; i < 64u; i++) tqrec_ring[rand() % TQREC_RING_BYTES] = (uint8_t) rand();
    CHECK(save(0) == TQREC_DONE_OK, "a block of %u B saved", len);
    return tqrec_a.sv_p;
}
static uint32_t del_of(uint32_t p) { return rec_delete(H(p)->session, H(p)->index, H(p)->crc); }
// a delete to its end; the passes it took
static uint32_t del_run(uint32_t move)
{
    uint32_t i = 0;
    while (rec_deleting() && (i < 10000u)) {
        uint32_t o0 = ops; gap_crc = 0;
        now++;
        uint8_t r = rec_delete_step(now, (uint8_t) (!move || (++i < move)));
        if (move == 0u) i++;
        CHECK(r == 1u, "a delete runs: 1");
        gap_end(ops - o0);
    }
    CHECK(!rec_delete_step(now, 1), "no delete runs: 0");
    return i;
}
static uint32_t starts(uint32_t p) { return (tqrec_a.at[p >> 5] >> (p & 31u)) & 1u; }

static void t_delete(void)
{
    erase_all();
    power_on();
    uint32_t a = put(100), b = put(1000), c = put(300), d = put(50);       // 1, 5, 2, 1 pages
    CHECK(a == 1u && b == 2u && c == 7u && d == 9u && rec_free() == TQREC_AREA_PAGES - 10u && rec_blocks() == 4u, "four blocks");
    CHECK(rec_nth(0) == H(d) && rec_nth(1) == H(c) && rec_nth(2) == H(b) && rec_nth(3) == H(a) && !rec_nth(4) && !rec_nth(0xFFFFFFFFu), "the list: the newest first");
    // the identity: each part alone wrong
    const tqrec_hdr_t *h = H(b);
    uint32_t o0 = ops;
    for (uint32_t bit = 0; bit < 16u; bit++) {
        CHECK(!rec_delete(h->session ^ (1u << bit), h->index, h->crc) && !rec_delete(h->session, h->index, h->crc ^ (1u << bit)), "another session or crc: no such block");
        if (bit < 8u) CHECK(!rec_delete(h->session, h->index ^ (1u << bit), h->crc), "another index: no such block");
    }
    CHECK(!rec_deleting() && ops == o0, "nothing begun");
    // the bike moves first: the block stays
    now += 1000u;
    CHECK(del_of(b) && rec_deleting() == b, "a delete begins");
    (void) del_run(1);
    CHECK(ops == o0 && starts(b) && rec_blocks() == 4u, "the bike moved first: nothing erased");
    // one page operation, at its header
    CHECK(del_of(b), "a delete begins");
    (void) del_run(0);
    uint32_t ff = 1;
    for (uint32_t i = 0; i < 256u; i++) if (F(TQREC_AREA_BASE + b * 256u)[i] != 0xFFu) ff = 0;
    CHECK(ops == o0 + 1u && op_addr[o0] == TQREC_AREA_BASE + b * 256u && ff && !starts(b) && rec_blocks() == 3u && rec_free() == TQREC_AREA_PAGES - 10u, "deleted: one page erased, its header's");
    CHECK(rec_nth(0) == H(d) && rec_nth(1) == H(c) && rec_nth(2) == H(a) && !rec_nth(3), "the list without it");
    CHECK(!rec_delete(0xFFFFu, 0xFFu, 0xFFFFu), "an erased page is no block");
    // the page operations keep DIAG_SAVE_PAGE_GAP_MS between them, a delete behind a delete too
    CHECK(del_of(c), "a delete begins");
    (void) del_run(0);
    CHECK(op_ms[ops - 1u] - op_ms[ops - 2u] >= DIAG_SAVE_PAGE_GAP_MS, "the gap between two pages: %u ms", op_ms[ops - 1u] - op_ms[ops - 2u]);
    // pages 2 ... 8 free: a block goes into the first run long enough, nothing is moved; one too long goes behind
    CHECK(rec_free() == TQREC_AREA_PAGES - 10u && (rec_runs(7) & 255u) == 2u && (rec_runs(8) & 255u) == 10u && !(rec_runs(TQREC_AREA_PAGES - 9u) & 255u), "the runs: 7 and the rest (537 / 545: 47)");
    uint32_t e = put(8u * 256u - TQREC_HDR), g = put(7u * 256u - TQREC_HDR);
    CHECK(e == 10u && g == 2u && rec_free() == TQREC_AREA_PAGES - 18u && rec_blocks() == 4u, "8 pages behind, 7 into the hole: %u %u, %u free", e, g, rec_free());
    CHECK(rec_nth(0) == H(g) && rec_nth(1) == H(e) && rec_nth(2) == H(d) && rec_nth(3) == H(a), "the list is by age, not by place");
    power_on();
    CHECK(rec_blocks() == 4u && rec_free() == TQREC_AREA_PAGES - 18u && rec_nth(0) == H(g) && tqrec_a.index == H(g)->index, "a power-on reads the same");
    block(g, blk);
    // a later session is newer whatever its index
    tqrec_hdr_t other;
    hdr_of(&other, tqrec_a.epoch, 10u);
    other.session = 0x1235u;
    put_block(40, &other);
    rh_boot_keep();
    CHECK(rec_nth(0) == H(40) && rec_nth(1) == H(g) && rec_free() == 22u, "a later session's is the newest; the longest run %u", rec_free());
    // the longest run in the middle, at the start, at the end: what a Save and an ARM are held to
    CHECK(rec_fits(22u) && !rec_fits(23u), "22 pages fit, 23 do not");
    CHECK(del_of(a), "a delete begins"); (void) del_run(0);
    CHECK(del_of(g), "a delete begins"); (void) del_run(0);
    CHECK((rec_runs(8) & 255u) == 1u && rec_free() == 22u, "two holes side by side are one run");
    // the same number again: the newest deleted, a power-on (the session's number the same): the crc tells them apart
    erase_all();
    power_on();
    (void) put(500);
    uint32_t p = put(700), ix = H(p)->index, crc = H(p)->crc;
    CHECK(del_of(p), "a delete begins"); (void) del_run(0);
    (void) put(20);
    CHECK(H(p)->index == ix + 1u, "in this power-on a deleted block's index does not come back");
    CHECK(del_of(p), "a delete begins"); (void) del_run(0);
    power_on();
    tqrec_ring[0] ^= 0xFFu;
    uint32_t q = put(700);
    CHECK(H(q)->index == ix && H(q)->session == RH_SESSION && H(q)->crc != crc && !rec_delete(RH_SESSION, ix, crc) && del_of(q), "after a power-on it does: another crc, another block");
    (void) del_run(0);
    // a header left with a longer length, its block still in the map (a try that failed, then the bike moved): the pages of
    // the block behind it are no free ones, and after a power-on it is still whole
    erase_all();
    power_on();
    q = put(300);
    p = put(10u * 256u - TQREC_HDR);
    CHECK(q == 1u && p == 3u, "two blocks");
    CHECK(del_of(q), "a delete begins");
    cut_end = 2u; cut_n = 10u; cut_op = ops + 1u;
    if (!setjmp(cut_jmp)) (void) del_run(0);
    cut_op = 0;
    tqrec_a.del = 0;
    CHECK(starts(q) && H(q)->data_len == 300u + 1024u && rec_free() == TQREC_AREA_PAGES - 13u && (rec_runs(4) & 255u) == 13u, "a longer length: %u free, the first at %u", rec_free(), rec_runs(4) & 255u);
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && rec_blocks() == 1u && starts(p) && rec_free() == TQREC_AREA_PAGES - 13u, "the block behind is whole");
    // an area not ready: nothing in it is deleted
    tqrec_a.area = TQREC_NOT_READY;
    CHECK(!del_of(p) && !rec_deleting(), "not ready: no delete");
    tqrec_a.area = TQREC_VALID;
    // 2 + 32 + 15 pages (537 / 545: 20), the first header's length too long over the second block: both others count (the area is ready)
    erase_all();
    power_on();
    (void) put(10);                 // (the area page)
    for (uint32_t k = 0, at = 1u; k < 3u; k++) {
        static const uint8_t np[3] = { 2u, 32u, (uint8_t) (TQREC_AREA_PAGES - 37u) };
        tqrec_hdr_t one;
        hdr_of(&one, tqrec_a.epoch, np[k] * 256u - TQREC_HDR);
        one.index = (uint8_t) (k + 1u);
        put_block(at, &one);
        at += np[k];
    }
    // a header inside a block's pages, the first page or the last of them, both crcs good: the inner alone is a block
    for (uint32_t in = 2u; in <= 34u; in += 32u) {
        tqrec_hdr_t out, one;
        static uint8_t keep[34u * 256u];
        memcpy(keep, AREA + 256u, sizeof keep);
        hdr_of(&one, tqrec_a.epoch, 100u);
        one.index = 9u;
        hdr_of(&out, tqrec_a.epoch, 34u * 256u - TQREC_HDR);
        put_block(1, &out);
        put_block(in, &one);
        out.crc = crc_of((const uint8_t *) &out, AREA + 256u + TQREC_HDR, out.data_len);
        memcpy(AREA + 256u, &out, sizeof out);
        power_on();
        CHECK(!starts(1) && starts(in) && starts(35) && rec_blocks() == 2u, "a header at page %u of a block's 34", in);
        memcpy(AREA + 256u, keep, sizeof keep);
    }
    AREA[256u + 15u] |= 8u;
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && rec_blocks() == 2u && starts(3) && starts(35) && rec_free() == 2u, "a length over another block: area %u, %u blocks, %u free", tqrec_a.area, rec_blocks(), rec_free());
    erase_all();
    power_on();
    (void) put(10);
    // failures: the operation fails, or says done and did not; the read is bad; three tries, then it is a block as before
    for (uint32_t k = 0; k < 5u; k++) {
        q = put(900);
        o0 = ops;
        uint32_t n0 = rec_blocks();
        if (k == 0u) fail_op = ops + 1u;
        if (k == 1u) lie_op = ops + 1u;
        if (k == 2u) ecc_once = 1;
        if (k == 3u) err_op = ops + 1u;         // done, but reported failed: it is done
        if (k == 4u) half_op = ops + 1u;
        CHECK(del_of(q), "a delete begins"); (void) del_run(0);
        CHECK(ops == o0 + ((k == 3u) ? 1u : 2u) && !starts(q) && rec_blocks() == n0 - 1u, "failure %u: once more, then gone (%u page operations)", k, ops - o0);
    }
    fail_op = lie_op = err_op = half_op = 0;
    q = put(900);
    o0 = ops;
    CHECK(del_of(q), "a delete begins");
    for (uint32_t i = 0; rec_deleting() && i < 100000u; i++) { lie_op = ops + 1u; now++; (void) rec_delete_step(now, 1); }
    lie_op = 0;
    CHECK(ops == o0 + 3u && starts(q) && rec_blocks() == 2u, "never erased: three tries, the block stays");
    for (uint32_t i = o0 + 1u; i < ops; i++) CHECK(op_ms[i] - op_ms[i - 1u] >= DIAG_SAVE_PAGE_GAP_MS, "the gap between two tries of a delete: %u ms", op_ms[i] - op_ms[i - 1u]);
    block(q, blk);
    // a try that failed, then the bike moves: no second one, the block stays
    now += 1000u;
    o0 = ops;
    fail_op = ops + 1u;
    CHECK(del_of(q), "a delete begins");
    for (uint32_t i = 0; (ops == o0) && i < 1000u; i++) { now++; (void) rec_delete_step(now, 1); }
    (void) del_run(1);
    fail_op = 0;
    CHECK(ops == o0 + 1u && starts(q) && rec_blocks() == 2u, "a failed try, then moving: the block stays (%u page operations)", ops - o0);
    block(q, blk);
    // two blocks of one session and index (a Save that failed, its block found good at the next power-on): both listed, and
    // each deleted by its own crc
    tqrec_hdr_t two;
    for (uint32_t k = 0; k < 2u; k++) {
        hdr_of(&two, tqrec_a.epoch, 100u + k);
        two.session = 0x4321u;
        two.index = 5u;
        put_block(40u + 3u * k, &two);
    }
    rh_boot_keep();
    CHECK(rec_blocks() == 4u && starts(40) && starts(43) && rec_nth(0) == H(43) && rec_nth(1) == H(40) && H(40)->crc != H(43)->crc, "two of one session and index: both listed");
    CHECK(del_of(40), "a delete begins"); (void) del_run(0);
    CHECK(!starts(40) && starts(43) && rec_nth(0) == H(43), "the one the crc names is gone");
    CHECK(del_of(43), "a delete begins"); (void) del_run(0);
    // the mailbox empties the area under a delete: none runs, no block (one of them behind page 32)
    (void) put(30u * 256u); (void) put(100);
    CHECK(tqrec_a.at[1] != 0u, "a block behind page 32");
    CHECK(del_of(q), "a delete begins");
    req(page0_crc(), (uint16_t) ~TQREC_ERASE_MAGIC, TQREC_ERASE_MAGIC);
    pass_poll(1, 0);
    CHECK(!rec_deleting() && !rec_blocks() && !rec_nth(0) && rec_free() == TQREC_AREA_PAGES - 1u, "the area emptied: no delete, no block");
}

// the model of the cuts: the blocks that count, as the flash held them when they were whole
static struct { uint32_t np; uint8_t copy[33u * 256u]; } mod[TQREC_AREA_PAGES];
static uint32_t sound(uint32_t p)               // a whole block begins at page p, by this test's own reading; its pages
{
    const tqrec_hdr_t *h = H(p);
    uint32_t np = (h->data_len + 64u + 255u) / 256u;
    if (h->magic != TQREC_BLOCK_MAGIC || h->form != 3u || h->hdr_len != 64u || p + np > TQREC_AREA_PAGES) return 0;
    return (crc_of((const uint8_t *) h, (const uint8_t *) h + 64, h->data_len) == h->crc) ? np : 0u;
}
static void t_cuts(void)
{
    static uint32_t claims, beside, over, holes, dels, saves, run, step, n, at[TQREC_AREA_PAGES], longest, gone, o0, del;       // (static: kept over the longjmp)
    srand(11);
    for (run = 0; run < 12u; run++) {
        erase_all();
        power_on();
        (void) put(10);
        memset(mod, 0, sizeof mod);
        mod[1].np = 1; memcpy(mod[1].copy, H(1), 256);
        for (step = 0; step < 220u; step++) {
            uint32_t cut = !(rand() % 3);
            n = longest = gone = 0;
            o0 = ops;
            for (uint32_t p = 1, r = 0; p < TQREC_AREA_PAGES;) {
                if (mod[p].np) { at[n++] = p; p += mod[p].np; r = 0; } else { p++; if (++r > longest) longest = r; }
            }
            CHECK(tqrec_a.area == TQREC_VALID && rec_blocks() == n && rec_free() == longest, "run %u step %u: area %u, %u blocks of %u, %u free of %u", run, step, tqrec_a.area, rec_blocks(), n, rec_free(), longest);
            for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {
                CHECK(starts(p) == (mod[p].np != 0u), "run %u step %u: page %u", run, step, p);
                if (mod[p].np) CHECK(!memcmp(mod[p].copy, H(p), mod[p].np * 256u), "run %u step %u: the block at page %u is whole", run, step, p);
            }
            // a header that claims pages and does not count; those with a block that counts inside those pages
            for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {
                const tqrec_hdr_t *h = H(p);
                if (mod[p].np || h->magic != TQREC_BLOCK_MAGIC || h->form != 3u || h->hdr_len != 64u || h->epoch != tqrec_a.epoch) continue;
                uint32_t np = (h->data_len + 64u + 255u) / 256u, in = 0;
                if (p + np > TQREC_AREA_PAGES) continue;
                for (uint32_t q = 1; q < TQREC_AREA_PAGES; q++)
                    if (q != p && ((q > p && q < p + np && starts(q)) || (q < p && mod[q].np && q + mod[q].np > p))) in++;
                claims++;
                if (n) beside++;
                if (in) over++;
            }
            cut_op = cut_n = 0;
            del = n && ((longest < 3u) || !(rand() % 3));
            if (cut) {
                cut_n = (uint32_t) rand() % 257u;
                cut_end = (uint32_t) rand() % 3u;
                cut_op = ops + 1u + (del ? 0u : (uint32_t) rand() % 6u);
                if (!del && !(rand() % 2)) cut_op = 0xFFFFFFFFu;        // (in the header's page, below)
            }
            if (!setjmp(cut_jmp)) {
                now += 1000u;
                if (del) {
                    gone = at[(uint32_t) rand() % n];
                    dels++;
                    CHECK(del_of(gone), "run %u step %u: a delete begins", run, step);
                    (void) del_run(0);
                    mod[gone].np = 0;
                } else {
                    uint32_t np = 1u + (uint32_t) rand() % ((longest < 14u) ? longest : 14u), len = np * 256u - 64u - (uint32_t) rand() % 190u;
                    if (cut_op == 0xFFFFFFFFu) cut_op = ops + np;       // the header's page: the last
                    saves++;
                    if (tqrec_a.index >= 250u) { power_on(); }
                    uint32_t p = put(len);
                    for (uint32_t q = p + np; q < TQREC_AREA_PAGES; q++) if (mod[q].np) { holes++; break; }
                    mod[p].np = np;
                    memcpy(mod[p].copy, H(p), np * 256u);
                }
            } else {
                // the power lost: what the flash then holds, by the test's own reading
                for (uint32_t i = o0; i < ops && i < OPLOG; i++) {
                    uint32_t p = (op_addr[i] - TQREC_AREA_BASE) / 256u;
                    if (!del && p == tqrec_a.sv_p && sound(p)) { mod[p].np = sound(p); memcpy(mod[p].copy, H(p), mod[p].np * 256u); }
                }
                if (del && !sound(gone)) mod[gone].np = 0;
                cut_op = 0;
                power_on();
                if (tqrec_a.index >= 250u) break;
            }
            cut_op = 0;
            if (!(step % 37u)) power_on();
        }
    }
    printf("tqrec_test: the cuts: %u deletes, %u Saves (%u before a block), %u claims that do not count, %u of them beside blocks, %u over one\n", dels, saves, holes, claims, beside, over);
    CHECK(dels > 300u && saves > 300u && holes > 100u && beside > 100u && over > 100u, "the cuts meet what they are for");
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);       // (a failed check is out before the sanitizer ends the run)
    now = 1000;
    t_strokes();
    t_wrap();
    t_complete();
    t_full();
    t_not_ready_and_epoch();
    t_old_area();
    t_store_refuses();
    t_failures();
    t_small();
    t_boot_code();
    t_boot_fuzz((argc > 3) ? (uint32_t) atoi(argv[3]) : 4000u);
    if (argc > 2) t_start_flashes(argv[2]);
    t_queue_depth();
    t_delete();
    t_cuts();
    t_save_timing();
    t_erase_mailbox();
    t_erase_check_values();
    // the image for tqrec_decode.py: a valid area, a STROKES block (G1-0: the only kind)
    erase_all();
    power_on();
    for (uint32_t t = 0; t < 4000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), ((t % 47u) == 0u) ? TQREC_EV_EDGE : 0u, t < 1000u);
    CHECK(save(0) == TQREC_DONE_OK, "image: STROKES");
    if (argc > 1) {
        FILE *f = fopen(argv[1], "wb");
        if (!f || (fwrite(diag_host_flash, 1, sizeof diag_host_flash, f) != sizeof diag_host_flash)) { printf("cannot write %s\n", argv[1]); return 2; }
        fclose(f);
    }
    t_area_bounds();        // (last: it programs the area's first and last page)
    CHECK(gap_crc_max == 256u && !gap_mixed, "C5 / K5: the most checksum in a pass %u B, passes with a page and a checksum (or two pages) %u", gap_crc_max, gap_mixed);
    CHECK(!slice_bad, "a checksum of 0 or over 256 B in one call: %u", slice_bad);
    if (fails) { printf("tqrec_test: %d of %d checks FAILED\n", fails, checks); return 1; }
    printf("tqrec_test: ALL OK (%d checks)\n", checks);
    return 0;
}
