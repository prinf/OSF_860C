// SPDX-License-Identifier: GPL-3.0-only
/*
 * M48: the torque recorder (tq_rec.c, build 465) on the host: the REAL tq_rec.c, compiled with -DDIAG_HOST, against
 * a simulated flash (the region 0x1000C000 ... 0x10010FFF and the four pages below it), with diag_crc from
 * diag_store.c and crc16 from common.c extracted verbatim (diag_crc_extract.inc, crc16_extract.inc).
 *
 *   ./tqrec_test [IMAGE]    ALL OK, exit 0; IMAGE: the region after the last test, for tqrec_decode.py --verify
 *
 * G1-0 (guided-rec, the hub's ruling of 2026-12-10): STROKES is the only kind; RAW, EDGES, REC_KIND (cmd 6) and page 5
 * are retired. Page 5 answers ten zeros and cmd 6 answers 4 (unknown) with nothing changed; what page 5 showed is read
 * here from the recorder's own state (tqrec.n / wrapped / paused, tqrec_a.area / blocks / next, the headers in flash,
 * tqrec_unsaved(), tqrec_save_step's return) and, on the wire, from diag.c's state nibble.
 *
 * What is checked (ebike-docs specs/display-motor-contract.md, "DIAG type 5: the torque recorder"; the design note
 * research/foc/m48-torque-recorder-note-2026-12-09.md; tq_rec.h):
 *   F  the ring and STROKES' format, byte by byte against an independent model of the input;
 *   P  STROKES' pause after 2 s at a standstill, the 1 s window before the first edge, in time order;
 *   W  the wrap: the newest data kept, the flag;
 *   C  the cut (an accepted Save whose block carries the cut flag: the newest part that fits), then full;
 *   B  guarantee (b): while saving, the block count and the append point stay the previous block's;
 *   N  not ready at the first boot (an old capture header in page 0): no free page, nothing written;
 *   E  the area page and the epoch: an erased page 0 = empty, epoch one above every old header; the boot walk;
 *   X  failures: a page that does not program, the bike moving between pages, a torn block (power lost before
 *      the header): the segment kept, DONE_FAIL, the next Save writes over the torn pages;
 *   A  no page operation outside the area [0x1000C400, 0x10010200) (every one the recorder makes, and tqrec_flash's
 *      guard - hub condition (i): 0x1000C3xx and 0x10010200 refused); the code pages 0x1000C000 ... 0x1000C3FF never
 *      written (the simulated flash holds code bytes there in every test, as 465's flash does);
 *   D  the queue's depth against the main loop's timing (hub ruling, 2026-12-09): SysTick queues one ms per ms the
 *      interrupts are open, ONE pending tick for a stretch they are masked (a page operation, diag_flash_page), and
 *      the main loop drains it once a pass (tqrec_main, diag_task). Scenes from the outings' passes up to the longest
 *      drain-to-drain the watchdog allows (two service gaps of 15.26 ms: main.c's service at the pass's top and
 *      diag_flash_page's before a page; 30.5 open ms = 31 ticks of 32): never lost. Forced (a 33 ms pass,
 *      which the watchdog would reset first): lost, and the block marked;
 *   K  the boot reading with the code pages present (hub condition (iii)): the area page erased = empty and ready, torn
 *      (part written) = not ready, whole = valid;
 *   R  diag.c's command code itself (tqrec_frame_tu.c: the guided-rec text and 469's): cmd 6 answered 4 in every state
 *      and argument with nothing changed, SAVE arg 2's 2 -> 3 -> 5 -> 1, an accepted block Save through diag_task's
 *      block to state 6 / 7 with guarantee (a) (the recorder's block count and append point new in the very pass that
 *      sets the state) and (b), nothing of the ride record; and every other command and argument (cmd 6, SAVE arg 0
 *      and all but 2 among them) answered and acting exactly as 469's text, the recorder and the area untouched.
 *   L  the reply level (the hub's ten stand-in assumptions, 2026-12-09): diag.c's diag_frame / diag_page /
 *      diag_seq_check between the display's frames (one every 200 ms) and the main loop's passes: (1) the reply
 *      accepting a Save carries 5; (2) the recorder's state changes by the reply that first carries 6 / 7; (3) cmd 6
 *      answered 4 on the wire, nothing changed; (4) page 5 ten zeros in every reply, not initialised, during a block
 *      Save, the automatic save and the mailbox; (5) the frames after a reset; (6) the Saves' durations and a failed
 *      one on the wire; (7) the standstill refusals; (8) a cut and the area filling, frame by frame; (9) SAVE 0 with
 *      nothing to record; (10) every reply formed in its own call, no page operation in it.
 *   Z  what p free pages hold for every p: the contract's conversion is never an over-estimate; one page free always
 *      takes a Save (cut to fit), none is answered 5.
 */
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "diag_store.h"
#include "tq_rec.h"
#include "tqrec_frame.h"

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
static uint32_t ops, ops_outside, fail_op, torn_op, ecc_once, lie_op, err_op;
#define OPLOG 65536u         // the page operations logged (F2's cases add some 1,400)
static uint32_t op_addr[OPLOG], op_ms[OPLOG];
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
    if (ops == torn_op) { memset(p, 0xFF, 256); memcpy(p, src, 100); return false; }      // half a page, then nothing
    if (ops == fail_op) return false;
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
    uint8_t r = tqrec_save_step(t, still);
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

// the code pages as 465's flash holds them (tq_rec.c's TQREC_CODE functions): bytes that are not 0xFF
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
    tqrec_boot(0x1234u);
    tqrec_main(1);
}

static void ms(uint16_t raw12, uint32_t ev, uint32_t still)
{
    tqrec_tick(raw12, (uint8_t) ev);       // SysTick queues the ms
    tqrec_main((uint8_t) still);            // the main loop's pass formats it
    now++;
}

// a block Save to its end (the main loop's passes, 1 ms apart): TQREC_DONE_OK / DONE_FAIL; `move`: the bike moves
// from that pass on (0: never)
static uint32_t save(uint32_t move)
{
    if (!tqrec_unsaved() || !rec_fits()) return 98;      // diag.c's answers 3 / 5: tqrec_save_start is never called then
    tqrec_save_start(now, 0x1234u);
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
    CHECK(h->form == 3u && h->hdr_len == 64u && h->recipe == TQREC_STROKES && h->source == TQREC_SRC_STROKES && !h->frame && !h->nsig, "form %u, header %u B, recipe %u, source %u", h->form, h->hdr_len, h->recipe, h->source);
    CHECK(h->build == 509u && h->epoch == tqrec_a.epoch && !h->card && !h->trig_sig && !h->pre_n, "the header's other fields");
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
    return (tqrec_a.area == TQREC_VALID) ? TQREC_AREA_PAGES - tqrec_a.next : ((tqrec_a.area == TQREC_EMPTY) ? TQREC_AREA_PAGES - 1u : 0u);
}
#define NPER (TQREC_STROKES_CAP / TQREC_PERIOD)     // the ring's periods (283)

static uint8_t blk[16384];

// ============================================================================================================ F/P
static void t_strokes(void)
{
    erase_all();
    power_on();
    CHECK(!tqrec_unsaved() && tqrec.n == 0u && tqrec.paused == 1u, "empty at power-on: n %u paused %u", tqrec.n, tqrec.paused);
    // 3 s at a standstill: the ring pauses after 2 s, the window keeps the last second; nothing is a segment yet
    uint32_t t = 0;
    for (; t < 3000u; t++) ms((uint16_t) ((BASE + 10u + (t / 100u) % 50u) << 2), 0, 1);
    CHECK(tqrec.paused == 1 && tqrec.n == 0u, "a standing start is no segment: paused %u n %u", tqrec.paused, tqrec.n);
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
    CHECK(!tqrec.paused && tqrec_unsaved(), "riding: paused %u", tqrec.paused);
    // the segment: the 1 s window before the ride (time order), then the ride; the last partial period not
    uint32_t first = 2100u;             // the window: the 10 periods up to the one with the first edge (2100 ... 3099)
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
    // the 25 ms live norms: 4 per 100 ms while riding (none were staged before 3005 but the one at power-on... the
    // staging runs whatever the ring does: the first status after the window carries them)
    CHECK(live_seen >= 4u * ((t_end - 3005u) / 100u) - 4u, "live norms: %u", live_seen);
    CHECK(!tqrec_unsaved() && tqrec.paused && tqrec_a.blocks == pre_blocks + 1u && tqrec_a.area == TQREC_VALID
          && tqrec_a.next == 1u + (len + TQREC_HDR + 255u) / 256u,
          "after the Save: n %u paused %u, blocks %u next %u", tqrec.n, tqrec.paused, tqrec_a.blocks, tqrec_a.next);
}

// the pause window when it went round (more than 1 s at a stop), the rotation in the main loop, a Save while paused
static void t_strokes_pause(void)
{
    erase_all();
    power_on();
    uint32_t t = 0;
    // 2 s riding, 3.55 s standing (the window wraps), 0.5 s riding, 1.25 s standing, Save (while paused)
    for (; t < 7300u; t++) {
        uint32_t ride = (t < 2000u) || ((t >= 5550u) && (t < 6050u));
        uint32_t ev = (ride && ((t % 50u) == 0u)) ? TQREC_EV_EDGE : 0u;
        ms((uint16_t) ((BASE + 1u + (t / 100u) % 250u) << 2), ev, !ride);
    }
    // expected: periods 0 ... 19 (riding) + 20 ... 39 (2 s standing before the pause) + the window's last 10 complete
    // periods before 5550 (45 ... 54: 5500 is the resume period, it completes at 5599 with the edge) + 56 ... 60
    // (riding to 6050, 60 completes at 6099 standing) + standing 61 ... 72 (pause after 2 s at 80: not yet)
    CHECK(save(0) == TQREC_DONE_OK, "save");
    uint32_t len = block(1, blk), np = len / 28u, bad = 0;
    uint32_t last = 999;
    for (uint32_t i = 0; i < np; i++) {
        uint32_t per = blk[i * 28u] - 1u;       // the 10 ms mean = 1 + the period number
        if (i && (per != last + 1u) && !((last == 39u) && (per == 46u))) { if (bad++ < 5) printf("  pause: period %u after %u\n", per, last); }
        last = per;
    }
    CHECK(bad == 0 && blk[0] == 1u && last == 72u, "the pause window in time order: %u wrong, first %u, last %u", bad, blk[0] - 1u, last);
    CHECK(np == 40u + 10u + 17u, "periods kept: %u", np);
}

// F2 (the review of 465): a block Save that FAILS while the STROKES ring is paused, then the retry. The retried
// block must be BYTE-EQUAL (its data) to the block an unfailed Save makes at the retry's moment from the same ms.
// The ride: 10 s pedalling, a stop of STOP ms (the ring pauses after 2 s), the Save failing at its third pass (the
// bike moves), then AFTER ms standing (or RIDE ms riding and 300 ms standing), the retry.
static uint8_t f2_ref[16384];
static tqrec_hdr_t f2_hdr;
static uint32_t f2_ride_ms = 10000u;
static uint32_t f2_ride(uint32_t stop, uint32_t ride_on, uint32_t fail, uint32_t full, uint8_t *out, uint32_t *np_out)
{
    erase_all();
    power_on();
    uint32_t t = 0, len = 0, p = 1;
    if (full) {                             // 49 of 56 pages used first: the Save below is CUT to the 7 pages left
        for (uint32_t b = 0; b < 2u; b++) {
            for (uint32_t i = 0; i < (b ? 15000u : 30000u); i++) ms((uint16_t) ((BASE + 7u) << 2), ((i % 50u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
            for (uint32_t i = 0; i < 300u; i++) ms((uint16_t) ((BASE + 7u) << 2), 0u, 1u);
            CHECK(save(0) == TQREC_DONE_OK, "F2: a block before");
        }
        p = tqrec_a.next;
    }
    for (; t < f2_ride_ms; t++) ms((uint16_t) ((BASE + 1u + (t / 100u) % 200u) << 2), ((t % 50u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    for (uint32_t i = 0; i < stop; i++, t++) ms((uint16_t) ((BASE + 1u + (t / 100u) % 200u) << 2), 0u, 1u);
    if (fail == 2u) {                       // a page that does not program (the 2nd page operation)
        fail_op = ops + 2u;
        CHECK(save(0) == TQREC_DONE_FAIL, "F2: the first Save fails (a page)");
        fail_op = 0;
    }
    if (fail == 1u) {
        CHECK(save(3) == TQREC_DONE_FAIL, "F2: the first Save fails");
        CHECK(tqrec_unsaved(), "F2: the segment kept after the failure");
    }
    for (uint32_t i = 0; i < ride_on; i++, t++) ms((uint16_t) ((BASE + 1u + (t / 100u) % 200u) << 2), ((t % 50u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    for (uint32_t i = 0; i < 300u; i++, t++) ms((uint16_t) ((BASE + 1u + (t / 100u) % 200u) << 2), 0u, 1u);
    CHECK(save(0) == TQREC_DONE_OK, "F2: the Save");
    len = block(p, out);
    f2_hdr = *H(p);
    CHECK(!full || (H(p)->flags & TQREC_F_CUT), "F2: the Save is cut");
    *np_out = len / TQREC_PERIOD;
    return len;
}
static void t_f2_failed_paused_save(void)
{
    static const uint32_t stops[] = { 2550u, 4030u, 1500u, 3000u, 2000u, 6000u, 300u };
    // 10 s ridden (the review's case); 27 s: the window taken in makes the ring go round (wrapped set by the Save)
    for (uint32_t full = 0; full < 3u; full++)
        for (uint32_t how = 1; how <= 2u; how++)
            for (uint32_t i = 0; i < sizeof stops / sizeof stops[0]; i++)
                for (uint32_t ride_on = 0; ride_on <= 500u; ride_on += 500u) {
                    uint32_t np_a, np_b;
                    f2_ride_ms = (full == 2u) ? 27000u : 10000u;
                    uint32_t la = f2_ride(stops[i], ride_on, how, full == 1u, blk, &np_a);
                    tqrec_hdr_t ha = f2_hdr;
                    uint32_t lb = f2_ride(stops[i], ride_on, 0u, full == 1u, f2_ref, &np_b);
                    uint32_t diff = (la == lb) ? (uint32_t) (memcmp(blk, f2_ref, la) != 0) : 1u;
                    // the header too: the flags (wrapped, cut, lost), the length, the duration
                    if ((ha.flags != f2_hdr.flags) || (ha.data_len != f2_hdr.data_len) || (ha.dur != f2_hdr.dur)) diff = 1u;
                    if ((full == 2u) && (stops[i] >= 2550u))
                        CHECK(ha.data_len == TQREC_STROKES_CAP, "F2: 27 s ridden, stop %u: the ring went round", stops[i]);
                    if (diff || (full == 0u && how == 1u))
                        printf("tqrec_test: F2 stop %4u ms, %s the retry%s%s: the retried block %3u periods, the unfailed one %3u: %s\n",
                               stops[i], ride_on ? "riding 0.5 s before" : "standing to", (full == 1u) ? ", CUT" : ((full == 2u) ? ", 27 s" : ""),
                               (how == 2u) ? ", a page failed" : "", np_a, np_b, diff ? "DIFFERENT" : "byte-equal");
                    CHECK(!diff, "F2: stop %u, ride on %u, cut %u, how %u: the retried block (%u periods) differs from the unfailed Save's (%u)",
                          stops[i], ride_on, full, how, np_a, np_b);
                }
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
    CHECK((tqrec_a.next - 1u) == 32u, "a full STROKES ring is 32 pages: %u", tqrec_a.next - 1u);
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
static void t_cut_and_full(void)
{
    erase_all();
    power_on();
    // full STROKES rings of 32 pages while they fit (57 pages: one, 24 pages left), then one more: cut to what is left
    const uint32_t D = TQREC_AREA_PAGES - 1u, FULL = (TQREC_STROKES_CAP + TQREC_HDR + 255u) / 256u, K = D / FULL, REST = D - K * FULL;
    const uint32_t CUT_LEN = ((REST * 256u - TQREC_HDR) / TQREC_PERIOD) * TQREC_PERIOD;
    for (uint32_t b = 0; b <= K; b++) {
        for (uint32_t t = 0; t < 30000u; t++) ms((uint16_t) ((BASE + 1u + b) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
        uint32_t blocks0 = tqrec_a.blocks, next0 = tqrec_a.next;
        CHECK(pfree() == D - b * FULL, "pages free before Save %u: %u", b, pfree());
        uint32_t t0 = now, o0 = ops;
        tqrec_save_start(now, 0x1234u);
        // guarantee (b): during the Save the block count and the append point stay the previous block's
        uint32_t r = TQREC_RUNNING, during = 0;
        while (r == TQREC_RUNNING) {
            now++;
            if ((tqrec_a.blocks != blocks0) || (tqrec_a.next != next0)) during++;
            r = pass_save(now, 1);
        }
        CHECK(during == 0, "guarantee (b): %u passes showed the block being written", during);
        // the append time (the note's estimate): the ms clock's time from the accepted Save to the end, and the page
        // operations; each masks the interrupts 7 (erase) to 10 ms (program) the ms clock does not count (diag_store.h)
        printf("tqrec_test: append %s STROKES block (%s): %u page operations, %u ms on the ms clock, %.1f ... %.1f s with the pages' masked time\n",
               (b < K) ? "a full" : "the cut", b ? "behind a block" : "an empty area", ops - o0, now - t0,
               (now - t0 + 7.0 * (ops - o0)) / 1000.0, (now - t0 + 10.0 * (ops - o0)) / 1000.0);
        CHECK(r == TQREC_DONE_OK, "Save %u", b);
        CHECK(tqrec_a.blocks == blocks0 + 1u && (H(next0)->flags & TQREC_F_CUT) == (b == K), "after Save %u: blocks %u, the cut flag %u", b, tqrec_a.blocks, H(next0)->flags & TQREC_F_CUT);
    }
    const uint32_t cp = 1u + K * FULL;          // the cut block's page
    uint32_t len = block(cp, blk);
    CHECK(len == CUT_LEN && (H(cp)->flags & TQREC_F_CUT) && (H(cp)->dur == CUT_LEN / TQREC_PERIOD), "the cut block: %u B, flags %02x, dur %u", len, H(cp)->flags, H(cp)->dur);
    CHECK(blk[0] == K + 1u && H(cp)->index == K + 1u, "the cut keeps the newest part, seq %u", H(cp)->index);
    CHECK(tqrec_a.blocks == K + 1u && pfree() == 0u && tqrec_a.next == TQREC_AREA_PAGES && !rec_fits(), "full: blocks %u, %u pages free, next %u", tqrec_a.blocks, pfree(), tqrec_a.next);
    // a power-on finds the blocks
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == K + 1u && tqrec_a.next == TQREC_AREA_PAGES,
          "boot walk: %u blocks, next %u", tqrec_a.blocks, tqrec_a.next);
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
// new image's code over the old pages 0 ... 4, so the new area page is the OLD PAGE 5. The contract, section 7: anything
// there = NOT READY, nothing erased or written; erased = no live block lies behind it (blocks were appended without a
// gap), and an empty area starts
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
    CHECK(TQREC_AREA_BASE - 0x1000C400u == 5u * 256u, "the base is the old area's page 5");
    for (uint32_t last = 0; last <= 61u; last++)        // the old area's last used page
        for (uint32_t st = 0; st < 3u; st++) {          // and an older epoch's header left behind it: none, at page 5, further on
            uint32_t stale = (st == 0u) ? 0u : ((st == 1u) ? 5u : 9u);
            if (stale && (stale <= last)) continue;
            old_area(last, stale);
            memcpy(before, diag_host_flash, sizeof before);
            uint32_t o0 = ops, live = (last >= 5u) || (stale == 5u);
            power_on();
            CHECK(tqrec_a.area == (live ? TQREC_NOT_READY : TQREC_EMPTY) && rec_fits() == !live && tqrec_a.blocks == 0u,
                  "an old area to page %u (stale %u): area %u, fits %u", last, stale, tqrec_a.area, rec_fits());
            CHECK(ops == o0 && !memcmp(before, diag_host_flash, sizeof before), "an old area to page %u: the boot wrote nothing", last);
            if (!live) {                                 // NO live block behind the erased page 5
                for (uint32_t p = 5; p <= 61u; p++) CHECK((p == stale) || F(0x1000C400u + p * 256u)[0] == 0xFFu, "an old block at page %u behind the erased page 5", p);
                CHECK(tqrec_a.epoch == 1u && tqrec_a.next == 1u, "an empty area: epoch %u, next %u", tqrec_a.epoch, tqrec_a.next);
            }
        }
    // not ready: a ride is recorded, no Save starts, nothing is written
    old_area(20u, 0u);
    power_on();
    memcpy(before, diag_host_flash, sizeof before);
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(tqrec_unsaved() && save(0) == 98u && !memcmp(before, diag_host_flash, sizeof before), "an old block at the base: nothing written");
    // an old area page (form 1, its crc good) at the base: not ready either; form 2 the same, form 3 is the control
    for (uint8_t form = 1; form <= 3u; form++) {
        erase_all();
        uint32_t m = TQREC_AREA_MAGIC;
        uint16_t e = 4, b = 473, c;
        memcpy(AREA, &m, 4); memcpy(AREA + 4, &e, 2); memcpy(AREA + 6, &b, 2); AREA[8] = form;
        c = diag_crc(0xFFFF, AREA, 254); memcpy(AREA + 254, &c, 2);
        power_on();
        CHECK(tqrec_a.area == ((form == 3u) ? TQREC_VALID : TQREC_NOT_READY), "an area page of form %u: area %u", form, tqrec_a.area);
    }
}

static void t_not_ready_and_epoch(void)
{
    // N: the first boot of 465 on a bike whose slot 0 holds the 2026-12-04 capture header
    erase_all();
    memset(AREA, 0, 64);
    AREA[0] = 0x43; AREA[1] = 0x41;
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY && pfree() == 0u && tqrec_a.blocks == 0u && !rec_fits(), "not ready: area %u, %u pages free", tqrec_a.area, pfree());
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(tqrec_unsaved() && !rec_fits(), "not ready: records, but nothing fits");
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
    CHECK(tqrec_a.blocks == 0u && pfree() == TQREC_AREA_PAGES - 1u && tqrec_a.next == 1u, "empty: blocks %u, %u pages free (56), next %u", tqrec_a.blocks, pfree(), tqrec_a.next);
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    uint32_t ops0 = ops;
    CHECK(save(0) == TQREC_DONE_OK, "the first block Save");
    CHECK(op_addr[ops0] == TQREC_AREA_BASE, "the area page first: %08x", op_addr[ops0]);
    CHECK(op_addr[ops - 1u] == TQREC_AREA_BASE + 256u, "the block's header page last: %08x", op_addr[ops - 1u]);
    const uint8_t *ap = F(TQREC_AREA_BASE);
    CHECK((ap[0] | ap[1] << 8 | ap[2] << 16 | (uint32_t) ap[3] << 24) == TQREC_AREA_MAGIC && (ap[4] | ap[5] << 8) == 8 && (ap[6] | ap[7] << 8) == 509 && ap[8] == TQREC_FORM
          && diag_crc(0xFFFF, ap, 254) == (uint16_t) (ap[254] | ap[255] << 8), "the area page");
    CHECK(H(1)->epoch == 8u && H(1)->index == 1u, "block 1: epoch %u seq %u", H(1)->epoch, H(1)->index);
    // the next power-on: valid, one block; the old epoch-5 header at page 9 is not walked into
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.epoch == 8u && tqrec_a.blocks == 1u && tqrec_a.next == 1u + (H(1)->data_len + TQREC_HDR + 255u) / 256u,
          "valid: blocks %u next %u", tqrec_a.blocks, tqrec_a.next);
    // what counts behind the last block, and what does not: each refusal is for its one reason (the last row counts)
    {
        uint32_t nx = tqrec_a.next, ix = tqrec_a.index;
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
            CHECK(tqrec_a.blocks == 1u + row[i].yes && tqrec_a.next == nx + row[i].yes && tqrec_a.index == (row[i].yes ? 9u : ix),
                  "%s behind the last: %u blocks, next %u, index %u", row[i].what, tqrec_a.blocks, tqrec_a.next, tqrec_a.index);
            memset(op, 0xFF, 256);
        }
        // the length, at the area's end: the block that ends with the area's last page counts, one page more does not
        hdr_of(&old, 8u, 3u * 256u - TQREC_HDR);
        put_block(TQREC_AREA_PAGES - 3u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 2u && tqrec_a.next == TQREC_AREA_PAGES && !rec_fits() && !rec_free(), "a block to the area's last page counts; the area is full (next %u)", tqrec_a.next);
        // a longer one there would end outside: a good crc over the bytes that follow the area does not make it count
        hdr_of(&old, 8u, 3u * 256u - TQREC_HDR + 1u);
        put_block(TQREC_AREA_PAGES - 3u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 1u && tqrec_a.next == nx, "a block one page past the end does not count (%u blocks)", tqrec_a.blocks);
        memset(&AREA[256u * (TQREC_AREA_PAGES - 3u)], 0xFF, 4u * 256u);
        // a page that holds no block between two that count: the next block goes behind the LAST one
        hdr_of(&old, 8u, 300u);
        put_block(nx + 4u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 2u && tqrec_a.next == nx + 6u, "a gap before the last block: never written over (next %u)", tqrec_a.next);
        // the session's highest index, wherever it lies; another session's does not count; 255: no index left
        hdr_of(&old, 8u, 10u); old.index = 200; put_block(nx, &old);
        hdr_of(&old, 8u, 10u); old.index = 31; put_block(nx + 1u, &old);
        hdr_of(&old, 8u, 10u); old.index = 250; old.session = 0x1235u; put_block(nx + 2u, &old);
        power_on();
        CHECK(tqrec_a.blocks == 5u && tqrec_a.index == 200u && rec_fits(), "the index goes on from the session's highest: %u", tqrec_a.index);
        hdr_of(&old, 8u, 10u); old.index = 255; put_block(nx + 1u, &old);
        power_on();
        CHECK(tqrec_a.index == 255u && rec_free() && !rec_fits(), "index 255: no block more in this session (index %u)", tqrec_a.index);
        for (uint32_t i = 0; i < 6u * 256u; i++) AREA[256u * nx + i] = 0xFFu;
        power_on();
        CHECK(tqrec_a.blocks == 1u && tqrec_a.next == nx && tqrec_a.index == ix, "as before");
    }
    // a block with a broken crc ends the walk
    AREA[256 + 40] ^= 1u;
    power_on();
    CHECK(tqrec_a.blocks == 0u && tqrec_a.next == 1u, "a broken block ends the walk: %u", tqrec_a.blocks);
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
    bad_start("a page more than the area has", 56u * 256u - TQREC_HDR + 1u, 0);
    bad_start("the longest length (256 pages: 0 in a byte)", 65535u, 0);
    bad_start("the area page not read", 1u, 1);
    o = ops;
    CHECK(rec_save_step(now, 1) == TQREC_DONE_FAIL && ops == o, "a step after the Save's end");
    bad_start("one page more than is free", 55u * 256u - TQREC_HDR + 1u, 0);
    tqrec_a.index = 255u;
    bad_start("no index left", 1u, 0);
    tqrec_a.index = 1u;
    bad_start("every free page", 55u * 256u - TQREC_HDR, 1);
    bad_start("a full area", 1u, 0);
    AREA[100] = 0;
    power_on();
    bad_start("an area not ready", 1u, 0);
    AREA[100] = 0xFF;
    // the boot scan's time (S4): headers of this epoch that claim more than the area has
    power_on();
    tqrec_hdr_t h;
    for (uint32_t bad = 1; bad < 3u; bad++) {
        memset(AREA + 256, 0xFF, 56u * 256u);
        for (uint32_t k = 0; k < bad; k++) {
            hdr_of(&h, tqrec_a.epoch, (TQREC_AREA_PAGES - 1u - k) * 256u - TQREC_HDR);
            h.crc ^= 1u;
            memcpy(AREA + 256u * (1u + k), &h, sizeof h);
        }
        power_on();
        CHECK(tqrec_a.area == ((bad == 1u) ? TQREC_VALID : TQREC_NOT_READY) && !tqrec_a.blocks, "%u damaged headers of the whole area: state %u", bad, tqrec_a.area);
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
    CHECK(tqrec.n == seg && seg && tqrec_a.blocks == 0u && !tqrec.hold && tqrec_unsaved(), "failed: the segment kept (%u B of %u), blocks %u", tqrec.n, seg, tqrec_a.blocks);
    // the bike moves between pages
    CHECK(save(4) == TQREC_DONE_FAIL, "moving: DONE_FAIL");
    CHECK(tqrec.n == seg && tqrec_a.blocks == 0u && !tqrec.hold, "moving: kept (%u B)", tqrec.n);
    // a double-bit error at the read-back
    ecc_once = 1;
    CHECK(save(0) == TQREC_DONE_FAIL, "ecc: DONE_FAIL");
    // the power lost before the header: torn pages, no header; the boot walk does not see them
    torn_op = ops + 3u;
    CHECK(save(0) == TQREC_DONE_FAIL, "torn");
    torn_op = 0;
    power_on();
    CHECK(tqrec_a.blocks == 0u && tqrec_a.next == 1u, "a block without its header is not walked");
    for (uint32_t t = 0; t < 5000u; t++) ms((uint16_t) ((BASE + 9u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(save(0) == TQREC_DONE_OK, "the next Save writes over the torn pages");
    CHECK(tqrec_a.blocks == 1u && H(1)->index == 1u && !tqrec_unsaved(), "written: blocks %u, seq %u", tqrec_a.blocks, H(1)->index);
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
    CHECK((TQREC_AREA_BASE == 0x1000C900u) && (TQREC_AREA_END == 0x10010200u) && (TQREC_AREA_PAGES == 57u), "the bounds as ruled");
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
    uint32_t d = (uint8_t) (tqrec_qw - tqrec_qr);
    if (d > qmax) qmax = d;
    tqrec_main((uint8_t) still);
}

static void t_queue_depth(void)
{
    // the passes (ms): 1 the usual (tqrec_main's own worst 940 cycles = 0.03 ms, tqrec_cost.py); 2 ebike_app_controller's
    // every 25 ms; 5 diag_store's checksum pass (code-review-m18, 4 to 5 ms); 1 + 10 masked a page (diag_store.h: 7 erase,
    // 10 program); 11 the longest pass diag_store.h names; 31 the drain-to-drain bound without a page (two watchdog gaps,
    // 30.5 ms: 31 ticks); with a page the service before it shortens the open part (15.26 - 7 + 15.26 at most: 9 + 15)
    static const struct { const char *name; uint32_t still; uint32_t edge; } scenes[] = {
        { "outing 1 STROKES riding", 0, 60 }, { "STROKES stopped (paused)", 1, 0 } };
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
        CHECK(qmax <= 31u && !tqrec.lost && !tqrec_qlost, "%s: depth %u, lost %u", scenes[s].name, qmax, tqrec.lost);
        if (tqrec_unsaved() && rec_fits()) {
            CHECK(save(0) == TQREC_DONE_OK && !(H(1)->flags & TQREC_F_LOST), "%s: the block unmarked (flags %02x)", scenes[s].name, H(1)->flags);
        }
    }
    // forced: one 33 ms pass (the watchdog would reset the controller first): lost, the block marked (riding: STROKES
    // keeps no segment at a standstill)
    erase_all();
    power_on();
    for (uint32_t t = 0; t < 500u; t++) pass_ms(1, 0, 0, 60);
    pass_ms(33, 0, 0, 60);
    for (uint32_t t = 0; t < 500u; t++) pass_ms(1, 0, 0, 60);
    CHECK(tqrec.lost == 1u, "a 33 ms pass: lost");
    CHECK(save(0) == TQREC_DONE_OK && (H(1)->flags & TQREC_F_LOST), "a 33 ms pass: the block marked (flags %02x)", H(1)->flags);
}

// ============================================================================================================ K
// the boot reading with the code pages present: the area page erased (ready: empty), torn (not ready), whole (valid)
static void t_boot_code(void)
{
    erase_all();
    power_on();
    CHECK(code_intact() && tqrec_a.area == TQREC_EMPTY && tqrec_a.blocks == 0u && tqrec_a.epoch == 1u, "code present, area page erased: empty (%u blocks)", tqrec_a.blocks);
    for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 5u) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0);
    CHECK(tqrec_unsaved() && rec_fits(), "empty: ready, the block fits");
    CHECK(save(0) == TQREC_DONE_OK && code_intact(), "the first Save after the code pages: written, the code untouched");
    uint8_t whole[256];
    memcpy(whole, AREA, 256);
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 1u && tqrec_a.next > 1u, "whole area page: valid (%u blocks)", tqrec_a.blocks);
    // torn: the area page's programming cut short - its first 16, 100, 253 bytes written, the rest still erased
    static const uint32_t cut[] = { 16u, 100u, 253u };
    for (uint32_t k = 0; k < 3u; k++) {
        memset(AREA, 0xFF, 256);
        memcpy(AREA, whole, cut[k]);
        power_on();
        CHECK(tqrec_a.area == TQREC_NOT_READY && pfree() == 0u && !rec_fits() && code_intact(), "torn area page (%u B): not ready (area %u)", cut[k], tqrec_a.area);
    }
    // a single programmed byte at its end only (the rest erased): not ready either
    memset(AREA, 0xFF, 256);
    AREA[255] = 0x00;
    power_on();
    CHECK(tqrec_a.area == TQREC_NOT_READY, "one byte programmed: not ready");
    memcpy(AREA, whole, 256);
    power_on();
    CHECK(tqrec_a.area == TQREC_VALID && code_intact(), "restored: valid");
}

// ============================================================================================================ S
// small rules: two pause windows before one Save, each in time order (the main loop's rotation of the first before
// the second resumes); the gap between page operations; the queue
static void t_small(void)
{
    erase_all();
    power_on();
    uint32_t t = 0;
    // ride 2 s, stand 3.55 s, ride 0.5 s, stand 3.55 s, ride 0.5 s, stand 1 s: two windows that went round
    for (; t < 11150u; t++) {
        uint32_t ride = (t < 2000u) || ((t >= 5550u) && (t < 6050u)) || ((t >= 9600u) && (t < 10100u));
        ms((uint16_t) ((BASE + 1u + (t / 100u) % 250u) << 2), (ride && ((t % 50u) == 0u)) ? TQREC_EV_EDGE : 0u, !ride);
    }
    uint32_t ops0 = ops;
    CHECK(save(0) == TQREC_DONE_OK, "save");
    uint32_t len = block(1, blk), np = len / 28u, down = 0, last = 0;
    for (uint32_t i = 0; i < np; i++) {
        uint32_t per = blk[i * 28u] - 1u;
        if (i && (per <= last)) { if (down++ < 3) printf("  two pauses: period %u after %u\n", per, last); }
        last = per;
    }
    CHECK(down == 0 && np > 60u, "two pause windows, each in time order: %u out of order of %u periods", down, np);
    uint32_t gap = 99999;
    for (uint32_t i = ops0 + 1u; i < ops; i++) if (op_ms[i] - op_ms[i - 1u] < gap) gap = op_ms[i] - op_ms[i - 1u];
    CHECK(ops - ops0 >= 3u && gap >= DIAG_SAVE_PAGE_GAP_MS, "the gap between page operations: %u ms (at least %u)", gap, DIAG_SAVE_PAGE_GAP_MS);
    // Q: the queue (the cost ruling (A)): 32 ms queued between two passes are formatted in order, nothing lost; the 33rd
    // and later are not kept and the segment is marked lost (the block's flags bit 2); the next segment starts unmarked
    // (G1-0: STROKES, riding; the ms g carries t8 = g + 1, so the 10 ms word w holds the mean 10 w + 5 when every ms
    // came in order; the ms the full queue drops carry 250, which would show in a word)
    erase_all();
    power_on();
#define QRAW(g) ((uint16_t) ((BASE + (g) + 1u) << 2))
    for (uint32_t i = 0; i < TQREC_Q; i++) tqrec_tick(QRAW(i), 0);
    tqrec_main(0);
    CHECK(tqrec_qr == tqrec_qw && tqrec.po == 6u && tqrec.ms10 == 2u && !tqrec.lost, "32 ms between passes: all formatted (word %u, ms %u), lost %u",
          tqrec.po / 2u, tqrec.ms10, tqrec.lost);
    uint32_t bad = 0;
    for (uint32_t i = 0; i < 3u; i++) if (tqrec.rec[2u * i] != 10u * i + 5u) bad++;
    CHECK(bad == 0, "the queue in order: %u words wrong", bad);
    for (uint32_t i = 0; i < TQREC_Q + 8u; i++) tqrec_tick((i < TQREC_Q) ? QRAW(TQREC_Q + i) : (uint16_t) ((BASE + 250u) << 2), 0);
    tqrec_main(0);
    CHECK(tqrec_qr == tqrec_qw && tqrec.po == 12u && tqrec.ms10 == 4u && tqrec.lost == 1u, "40 ms between passes: 32 kept (word %u, ms %u), lost %u",
          tqrec.po / 2u, tqrec.ms10, tqrec.lost);
    for (uint32_t g = 2u * TQREC_Q; g < 2u * TQREC_Q + 100u; g++) ms(QRAW(g), 0, 0);
    CHECK(save(0) == TQREC_DONE_OK && (H(1)->flags & TQREC_F_LOST) && block(1, blk) == TQREC_PERIOD, "the block marked lost: flags %02x, %u B", H(1)->flags, H(1)->data_len);
    bad = 0;
    for (uint32_t i = 0; i < 10u; i++) if ((blk[2u * i] != 10u * i + 5u) || (blk[2u * i + 1u] != 15u)) bad++;
    CHECK(bad == 0, "the block: the ms in order, the 8 dropped not in it (%u words wrong)", bad);
#undef QRAW
    for (uint32_t i = 0; i < 100u; i++) ms((uint16_t) ((BASE + 7u) << 2), 0, 0);
    uint32_t p2 = tqrec_a.next;
    CHECK(save(0) == TQREC_DONE_OK && !(H(p2)->flags & TQREC_F_LOST) && !tqrec.lost, "the next block unmarked: flags %02x", H(p2)->flags);
    // a full queue while a block Save holds the segment, or before the boot zero: not this segment's loss
    for (uint32_t i = 0; i < 100u; i++) ms((uint16_t) ((BASE + 7u) << 2), 0, 0);
    uint32_t n0 = tqrec.n, po0 = tqrec.po, m0 = tqrec.ms10;
    tqrec.hold = 1u;
    for (uint32_t i = 0; i < 40u; i++) tqrec_tick((uint16_t) ((BASE + 7u) << 2), 0);
    tqrec_main(0);
    tqrec.hold = 0;
    CHECK(!tqrec.lost && n0 == TQREC_PERIOD && tqrec.n == n0 && tqrec.po == po0 && tqrec.ms10 == m0 && tqrec_qr == tqrec_qw,
          "a full queue during the freeze: not lost (%u), nothing added (%u B)", tqrec.lost, tqrec.n);
}

// ============================================================================================================== R
static frame_world_t fw(uint8_t state, uint8_t phase, uint8_t still)
{
    frame_world_t w;
    memset(&w, 0, sizeof w);
    w.state = state; w.phase = phase; w.still = still; w.now = now; w.session = 0x1234u; w.passes_on = 1000u;
    return w;
}
static uint8_t X(uint8_t state, uint8_t phase, uint8_t still, uint8_t cmd, uint8_t arg)
{
    frame_world_t w = fw(state, phase, still);
    return new_exec(&w, cmd, arg);
}
static void pedal(uint32_t n) { for (uint32_t t = 0; t < n; t++) ms((uint16_t) ((BASE + 5u + (t % 40u)) << 2), ((t % 60u) == 0u) ? TQREC_EV_EDGE : 0u, 0); }

static tqrec_t snap_r; static tqrec_area_t snap_a; static uint8_t snap_ring[TQREC_RING_BYTES]; static uint8_t snap_flash[DIAG_FLASH_END - DIAG_FLASH_START];
static void snap(void) { snap_r = tqrec; snap_a = tqrec_a; memcpy(snap_ring, tqrec_ring, sizeof snap_ring); memcpy(snap_flash, diag_host_flash, sizeof snap_flash); }
static int same(void)
{
    return !memcmp(&snap_r, &tqrec, sizeof tqrec) && !memcmp(&snap_a, &tqrec_a, sizeof tqrec_a)
        && !memcmp(snap_ring, tqrec_ring, sizeof snap_ring) && !memcmp(snap_flash, diag_host_flash, sizeof snap_flash);
}

// cmd 6 (G1-0: REC_KIND retired) in every state, phase, standstill and argument: answered 4, nothing changed - the
// recorder, the ring, the flash, diag.c's state and phase, no Save, no seal
static uint32_t cmd6_bad(void)
{
    static const uint8_t phases[] = { 0, 1, 2, 3 };
    uint32_t bad = 0;
    snap();
    for (uint32_t a = 0; a < 256u; a++)
        for (uint32_t s = 0; s < 8u; s++)
            for (uint32_t p = 0; p < sizeof phases; p++) {
                frame_world_t w = fw((uint8_t) s, phases[p], (uint8_t) (a & 1u));
                if ((new_exec(&w, 6, (uint8_t) a) != 4u) || (w.state != s) || (w.phase != phases[p]) || w.save_calls || w.seal_calls) bad++;
            }
    return bad + (same() ? 0u : 1u);
}

static void t_frame(void)
{
    erase_all();
    power_on();
    // ---- 469's text: cmd 6 unknown, always
    uint32_t bad = 0;
    for (uint32_t a = 0; a < 256u; a++)
        for (uint32_t s = 0; s < 8u; s++) {
            frame_world_t w = fw((uint8_t) s, 0, (uint8_t) (a & 1u));
            if ((ref_exec(&w, 6, (uint8_t) a) != 4u) || (w.state != s) || w.save_calls || w.seal_calls) bad++;
        }
    CHECK(bad == 0, "469: cmd 6 answered other than 4 in %u cases", bad);
    // ---- cmd 6 (G1-0): 4 as 469, the ring empty and with a segment held
    CHECK(!tqrec_unsaved(), "empty");
    snap();
    bad = cmd6_bad();
    CHECK(bad == 0, "cmd 6, the ring empty: %u cases not answered 4 or changing something", bad);
    pedal(3000);
    CHECK(tqrec_unsaved(), "a segment after pedalling");
    snap();
    bad = cmd6_bad();
    CHECK(bad == 0 && tqrec_unsaved(), "cmd 6, a segment held: %u cases not answered 4 or changing something, the segment kept", bad);
    // ---- SAVE arg 2: 2 -> 3 -> 5 -> 1
    CHECK(X(5, 0, 0, 4, 2) == 2 && X(0, 1, 0, 4, 2) == 2 && X(0, 3, 0, 4, 2) == 2 && same(), "SAVE 2 busy: 2 first");
    CHECK(X(0, 0, 0, 4, 2) == 1 && same(), "SAVE 2 moving, a segment held, the area ready: 1, nothing written");
    // ---- an accepted block Save through diag_task's block; guarantees (a) and (b)
    {
        frame_world_t w = fw(6, 0, 1);
        uint32_t b0 = tqrec_a.blocks, nx0 = tqrec_a.next, n0 = tqrec.n;
        uint32_t ops0 = ops;
        CHECK(new_exec(&w, 4, 2) == 0 && w.state == 5 && w.phase == new_rec_phase() && w.save_calls == 0 && w.seal_calls == 0,
              "SAVE 2 accepted: state 5, the block phase, no ride-record Save, no seal");
        uint32_t passes = 0, b_bad = 0, a_ok = 0, busy_bad = 0, reached_bad = 0;
        while ((w.state == 5) && (passes < 2000u)) {
            frame_world_t q = w;
            if ((new_exec(&q, 4, 0) != 2) || (new_exec(&q, 4, 2) != 2) || (new_exec(&q, 6, 3) != 4) || q.save_calls) busy_bad++;
            w.now = ++now;
            if (new_task(&w) != 0u) reached_bad++;      // the record's Save code waits
            passes++;
            if (w.state == 5) { if ((tqrec_a.blocks != b0) || (tqrec_a.next != nx0) || !tqrec_unsaved()) b_bad++; }
            else a_ok = (w.state == 6) && (tqrec_a.blocks == b0 + 1u) && (tqrec_a.next > nx0) && !tqrec_unsaved() && (H(nx0)->data_len == n0)
                        && (H(nx0)->index == b0 + 1u) && (w.phase == 0u);
        }
        CHECK(a_ok, "guarantee (a): in the pass that set state %u: blocks %u (was %u), next %u (was %u), the block %u B (the segment %u)",
              w.state, tqrec_a.blocks, b0, tqrec_a.next, nx0, H(nx0)->data_len, n0);
        CHECK(b_bad == 0 && passes > 3u, "guarantee (b): %u of %u passes in state 5 showed the block count or the append point moved", b_bad, passes);
        CHECK(busy_bad == 0 && reached_bad == 0, "during the block Save: every Save busy and cmd 6 unknown (%u), the record's Save code not reached (%u)", busy_bad, reached_bad);
        CHECK(w.save_calls == 0 && w.seal_calls == 0 && ops > ops0, "a block Save: nothing of the ride record (%d Save calls, %d seals)", w.save_calls, w.seal_calls);
        CHECK(new_task(&w) == 1u, "after the block Save: diag_task goes on to the record's code");
        snap();
        CHECK(X(0, 0, 0, 4, 2) == 3 && X(0, 0, 1, 4, 2) == 3 && same(), "SAVE 2 with the ring empty after a block: 3 (moving or still)");
        CHECK(X(0, 0, 0, 6, 3) == 4 && X(0, 0, 1, 6, 3) == 4 && same(), "cmd 6 with nothing unsaved: 4 (moving or still), nothing changed");
    }
    // ---- a block Save that fails (the bike moves): state 7 in the same pass, the segment kept
    {
        pedal(3000);
        frame_world_t w = fw(0, 0, 1);
        uint32_t b0 = tqrec_a.blocks, nx0 = tqrec_a.next;
        CHECK(new_exec(&w, 4, 2) == 0, "SAVE 2 accepted");
        uint32_t passes = 0;
        while ((w.state == 5) && (passes < 2000u)) { w.now = ++now; w.still = (passes < 70u); new_task(&w); passes++; }
        CHECK(w.state == 7 && w.phase == 0 && tqrec_a.blocks == b0 && tqrec_a.next == nx0 && !tqrec.hold && tqrec_unsaved(),
              "failed: state %u, blocks %u (was %u), the segment kept", w.state, tqrec_a.blocks, b0);
    }
    // ---- 5: the area not ready (the first boot over an old capture header), then full
    erase_all();
    memset(AREA, 0, 64);
    power_on();
    pedal(3000);
    uint32_t ops0 = ops;
    snap();
    CHECK(X(0, 0, 0, 4, 2) == 5 && ops == ops0 && same(), "SAVE 2 on a not-ready area: 5 before 1, nothing written, nothing changed");
    CHECK(X(0, 1, 0, 4, 2) == 2, "SAVE 2 busy before 5");
    // ---- every other command and argument: 469's answer and action, the recorder untouched
    erase_all();
    power_on();
    pedal(3000);
    static const uint8_t states[] = { 0, 4, 5, 6, 7 }, phases[] = { 0, 1, 2 };
    static const uint32_t pass[] = { 0, DIAG_SUM_MIN_ON_PASSES - 1u, DIAG_SUM_MIN_ON_PASSES };
    uint32_t diffs = 0, cases = 0;
    snap();
    for (uint32_t c = 0; c < 256u; c++)
        for (uint32_t a = 0; a < 256u; a++) {
            if ((c == 4u) && (a == 2u)) continue;
            if ((c > 8u) && (a > 3u)) continue;
            for (uint32_t s = 0; s < sizeof states; s++)
                for (uint32_t p = 0; p < sizeof phases; p++)
                    for (uint32_t st = 0; st < 2u; st++)
                        for (uint32_t k = 0; k < 3u; k++) {
                            frame_world_t r = fw(states[s], phases[p], (uint8_t) st), n;
                            r.passes_on = pass[k];
                            n = r;
                            uint8_t ar = ref_exec(&r, (uint8_t) c, (uint8_t) a), an = new_exec(&n, (uint8_t) c, (uint8_t) a);
                            cases++;
                            if ((ar != an) || memcmp(&r, &n, sizeof r)) {
                                if (diffs++ < 5u) printf("  differs: cmd %u arg %u state %u phase %u still %u passes %u: 469 %u, guided-rec %u\n", c, a, states[s], phases[p], st, pass[k], ar, an);
                            }
                        }
        }
    CHECK(diffs == 0 && same(), "every command but SAVE 2 (%u cases, cmd 6 and SAVE arg 0 among them): guided-rec answers and acts as 469 (%u differ), the recorder and the area untouched", cases, diffs);
}

// ---- guarantee (d), tq_rec.c's side (G1-0: on the recorder's state, page 5 retired): during a block Save the block
// count, the append point and the pages free keep their pre-Save values in every step, from an EMPTY area (the step
// that writes the area page: EMPTY -> VALID) and from a VALID one, through a multi-page block, and change only in the
// step that ends the Save
typedef struct { uint32_t blocks, next, pfree; } area_view_t;
static area_view_t area_view(void) { area_view_t a = { tqrec_a.blocks, tqrec_a.next, pfree() }; return a; }
static void t_save_timing(void)
{
    area_view_t v, w;
    erase_all();
    power_on();
    for (uint32_t pass = 0; pass < 2u; pass++) {
        for (uint32_t t = 0; t < 9000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), ((t % 47u) == 0u) ? TQREC_EV_EDGE : 0u, t >= 8800u);
        CHECK(tqrec_unsaved(), "(d) a segment");
        v = area_view();
        uint8_t was = tqrec_a.area;
        tqrec_save_start(now, 0x1234u);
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
    // the pages still free at a boundary (the hub's ruling on D4): 32 pages free, a block of a few pages
    {
        for (uint32_t t = 0; t < 3000u; t++) ms((uint16_t) ((BASE + 1u + (t % 200u)) << 2), ((t % 47u) == 0u) ? TQREC_EV_EDGE : 0u, t >= 2800u);
        CHECK(tqrec_unsaved() && tqrec_a.next <= TQREC_AREA_PAGES - 32u, "(d) a segment, the append point %u", tqrec_a.next);
        tqrec_a.next = TQREC_AREA_PAGES - 32u;  // (the pages skipped stay erased): 32 free
        v = area_view();
        CHECK(v.pfree == 32u, "(d) 32 pages free: %u", v.pfree);
        tqrec_save_start(now, 0x1234u);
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
        CHECK(w.pfree == 32u - tqrec_a.sv_np && tqrec_a.sv_np > 1u, "(d) %u pages free after the block of %u pages", w.pfree, tqrec_a.sv_np);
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
    uint8_t next0 = tqrec_a.next;
    // a refusal: nothing written, the area as it was, the mailbox zeroed, the answer and its reason
#define REFUSED(why, ...) do { uint32_t o0 = ops; pass_poll(still, saving); \
        CHECK(ops == o0 && !memcmp(area_copy, AREA, sizeof area_copy) && code_intact() && mbox_clear() \
              && tqrec_mbox.answer == (TQREC_ERASE_ANS | (why)) && tqrec_a.area == TQREC_VALID && tqrec_a.next == next0, __VA_ARGS__); } while (0)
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
        CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.blocks == 2u && tqrec_a.next == next0, "after FAILED (the page unchanged): the area as it was");
    }
    // the page operation reports success but the page does not read back erased: FAILED
    {
        req(c, NM, M);
        lie_op = ops + 1u;
        uint32_t o1 = ops; pass_poll(1, 0);
        lie_op = 0;
        CHECK(ops == o1 + 1u && mbox_clear() && tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_FAILED) && !memcmp(area_copy, AREA, sizeof area_copy),
              "the page not erased although the operation said so: FAILED (answer %04X)", tqrec_mbox.answer);
        CHECK(tqrec_a.area == TQREC_VALID && tqrec_a.next == next0 && tqrec_a.blocks == 2u, "after it: the area as it was");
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
        CHECK(tqrec_a.area == TQREC_EMPTY && tqrec_a.next == 1u && tqrec_a.blocks == 0u && tqrec_a.epoch == ep + 1u, "accepted: an empty area, epoch %u (was %u)", tqrec_a.epoch, ep);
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
        CHECK(ops == o3 + 1u && !rec_fits() && tqrec_mbox.key, "after the page operation: no Save fits until the page is read");
        tqrec_erase_poll(0, 1);
        CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE) && rec_fits(), "then DONE, whatever moves meanwhile");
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
              && tqrec_a.area == TQREC_EMPTY && tqrec_a.next == 1u && !tqrec_a.blocks, __VA_ARGS__); } while (0)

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

// ============================================================================================================== L
// THE REPLY LEVEL (the hub's ten stand-in assumptions, research/code-review-display-rec-torque-2026-12-09.md, round 2,
// check 3): diag.c's own diag_frame / diag_page / diag_seq_check (tqrec_frame_tu.c, 465's text) between the display's
// frames and the main loop's passes. The display (Color_LCD_860C rec-torque, common/src/diag.c): one DIAG frame at most
// every second 100 ms tick = every 200 ms, page 5 in every frame while Record is open; a QUERY carries the last
// command's number, a command the next. The motor: one main-loop pass a ms (tqrec_tick, then diag_task's recorder
// block: the erase mailbox, tqrec_main, a block Save's step), the frame formed in the controller's pass.
// G1-0: page 5 is ten zeros in every reply (counted in rep_p5_bad); each reply also takes the recorder's state at the
// moment it is formed (area / blocks / next / the segment), which is what page 5 used to show
static frame_world_t M;
static uint8_t dseq;
static uint32_t replies, rep_p5_bad, rep_len_bad, rep_echo_bad, rep_ops_bad;
static uint32_t st_change_ms;               // the ms the state last left 5 (a Save's end)
typedef struct { uint8_t st, an, pg, seq, gen; int16_t v[10]; uint8_t area, blocks, next, pfree; uint16_t n; } rep_t;

static rep_t frame(uint8_t cmd, uint8_t arg, uint8_t seq)
{
    uint8_t rx[4] = { cmd, arg, seq, 5u }, tx[32];
    memset(tx, 0xEE, sizeof tx);
    M.now = now;
    uint32_t o = ops;
    uint8_t n = new_frame(&M, rx, 7u, tx);
    rep_t r;
    r.seq = tx[0]; r.st = tx[1] & 15u; r.an = tx[1] >> 4; r.pg = tx[2]; r.gen = tx[3];
    for (uint32_t i = 0; i < 10u; i++) r.v[i] = (int16_t) (uint16_t) (tx[4u + 2u * i] | (tx[5u + 2u * i] << 8));
    r.area = tqrec_a.area; r.blocks = tqrec_a.blocks; r.next = tqrec_a.next; r.pfree = (uint8_t) pfree(); r.n = tqrec.n;
    replies++;
    if (n != 24u) rep_len_bad++;
    if ((r.pg != 5u) || (r.seq != seq)) rep_echo_bad++;
    for (uint32_t i = 0; i < 10u; i++) if (r.v[i] != 0) { rep_p5_bad++; break; }
    if (ops != o) rep_ops_bad++;            // (10): no page operation inside a reply
    return r;
}
static rep_t Q(void) { return frame(0u, 0u, dseq); }
static rep_t C(uint8_t cmd, uint8_t arg) { return frame(cmd, arg, ++dseq); }

// n ms of the motor; pedalling: the cranks turn (an edge every 60 ms, not at a standstill)
static void mms(uint32_t n, uint32_t pedalling)
{
    for (uint32_t i = 0; i < n; i++) {
        if (pedalling) {
            tqrec_tick((uint16_t) ((BASE + 5u + (now % 40u)) << 2), (uint8_t) (((now % 60u) == 0u) ? TQREC_EV_EDGE : 0u));
            M.still = 0;
        } else {
            tqrec_tick((uint16_t) ((BASE + 3u) << 2), 0u);
            M.still = 1u;
        }
        uint8_t s0 = M.state;
        M.now = now;
        new_task(&M);
        if ((s0 == 5u) && (M.state != 5u)) st_change_ms = now;
        now++;
    }
}

static void motor_boot(uint8_t ready)
{
    power_on();
    new_reset();
    M = fw(0, 0, 1);
    M.sys_state = ready ? 0u : 1u;          // ERROR_NOT_INIT
    dseq = 0;
    if (ready) (void) Q();                  // the first frame since ready: the reference
}

static void prn(const char *what, const rep_t *r)
{
    printf("    %-34s state %u answer %u | area %u blocks %u next %u segment %u periods\n",
           what, r->st, r->an, r->area, r->blocks, r->next, r->n / TQREC_PERIOD);
}
// the area as page 5 showed it (P5.2 - P5.4, P5.7): the blocks, the append point, the pages free (an EMPTY area turns
// VALID at a Save's first page, the area page, with the same blocks, append point and pages free)
static int area_same(const rep_t *a, const rep_t *b) { return (a->pfree == b->pfree) && (a->blocks == b->blocks) && (a->next == b->next); }

// a block Save from the display at a standstill: the accepting reply, then a QUERY every 200 ms until the state leaves
// 5. (c): the accepting reply carries 5; (b) / (d): the area's state (blocks, the append point, the pages free) in it
// and in every reply in 5 as in the reply before. move_ms: the bike moves from that ms after the acceptance (0: never). Returns the replies in 5 after
// the accepting one; *end: the first reply past 5; *ms: the ms from the acceptance to the state's change; *nops: pages
static uint32_t wire_save(rep_t *pre, rep_t *acc, rep_t *end, uint32_t move_ms, uint32_t *ms, uint32_t *nops, int verbose)
{
    *pre = Q();
    uint32_t t0 = now, o0 = ops, n5 = 0, bad = 0;
    *acc = C(4u, 2u);
    if (verbose) { prn("the reply before", pre); prn("SAVE 2 (accepting)", acc); }
    if (acc->an != 0u) return 0;
    CHECK(acc->st == 5u, "(c) the reply accepting a Save carries state %u, not 5", acc->st);
    if (!area_same(acc, pre)) bad++;
    st_change_ms = 0;
    for (;;) {
        for (uint32_t i = 0; i < 200u; i++) mms(1, move_ms && (now - t0 >= move_ms));
        rep_t r = Q();
        if (r.st != 5u) { *end = r; break; }
        if (verbose) prn("QUERY", &r);
        n5++;
        if (!area_same(&r, pre)) bad++;
        if (n5 > 200u) { CHECK(0, "a Save that never ends"); break; }
    }
    if (verbose) prn("QUERY (the first past 5)", end);
    CHECK(bad == 0, "(b)/(d) during the Save: the area's state changed in %u replies in state 5", bad);
    *ms = st_change_ms - t0;
    *nops = ops - o0;
    return n5;
}

// F1 (the review of 465) in G1-0's form: cmd 6 through diag_frame with the motor's ms between the asks. REC_KIND is
// retired: every ask, whatever is held, is answered 4 and changes no byte (the ring, the segment, the state); a segment
// held is never thrown away - it is saved whole after the asks.
static uint8_t f1_ring[TQREC_RING_BYTES];
static void t_f1_matrix(void)
{
    static const char *const held_name[] = { "nothing", "standing 2 s", "pedalling 1.5 s + standing 0.3 s", "standing 1 s, pedalling 1.5 s, standing 2 s" };
    static const uint8_t asks[] = { 0u, 1u, 2u, 3u, 4u, 255u };
    uint32_t cases = 0, bad = 0;
    for (uint32_t held = 0; held < 4u; held++) {
        erase_all();
        motor_boot(1);
        mms(300, 0);
        if (held == 1u) mms(2000, 0);
        if (held >= 2u) { if (held == 3u) mms(1000, 0); mms(1500, 1); mms(held == 3u ? 2000u : 300u, 0); }
        uint32_t keep = tqrec_unsaved();
        CHECK(keep == (held >= 2u), "F1: %s: a segment held %u", held_name[held], keep);
        for (uint32_t i = 0; i < sizeof asks; i++) {
            uint16_t n0 = tqrec.n;
            uint8_t st0 = M.state;
            memcpy(f1_ring, tqrec_ring, sizeof f1_ring);
            rep_t a = C(6u, asks[i]);
            cases++;
            if ((a.an != 4u) || (a.st != st0) || (M.state != st0) || (tqrec.n != n0) || memcmp(f1_ring, tqrec_ring, sizeof f1_ring)) {
                if (bad++ < 5u) printf("  F1: %s, cmd 6 %u: answer %u state %u, the segment %s\n", held_name[held], asks[i], a.an, a.st,
                                       (tqrec.n == n0) ? "kept" : "CHANGED");
            }
            mms(26, 0);
        }
        if (keep) {                         // the segment is still there: it is saved whole
            rep_t pre, acc, end;
            uint32_t ms_, nops;
            uint16_t n1 = tqrec.n;
            (void) wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
            CHECK(acc.an == 0u && end.st == 6u && H(1)->data_len >= n1 && n1, "F1: %s: the segment saved after the asks: answer %u, state %u, %u B (held %u)",
                  held_name[held], acc.an, end.st, H(1)->data_len, n1);
        }
    }
    CHECK(bad == 0, "F1: %u of %u cmd 6 asks not answered 4 or changing something", bad, cases);
    printf("tqrec_test: F1 cmd 6 on the wire (4 held states x %u arguments, the motor's ms between the asks): %u asks, each answered 4, nothing changed\n",
           (uint32_t) sizeof asks, cases);
}

static void t_reply(void)
{
    rep_t pre, acc, end, r;
    uint32_t ms_, nops, n5;
    // ---------------------------------------------------------------- (1) (2) (6): Saves on the wire, the durations
    printf("tqrec_test: (6) a block Save on the wire (a QUERY every 200 ms; the page operations' masked 7 ... 10 ms each not on the ms clock):\n");
    const char *full_name = "STROKES full (28.3 s)";
    uint32_t worst_ms = 0;
    for (uint32_t valid = 0; valid < 2u; valid++) {
        erase_all();
        motor_boot(1);
        if (valid) {                    // a valid area: a small STROKES block first
            mms(400, 1); mms(300, 0);
            n5 = wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
            CHECK(end.st == 6u && nops == 3u, "the small block on an empty area: state %u, %u pages", end.st, nops);
        }
        mms(30000u, 1); mms(500u, 0);
        n5 = wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
        uint32_t want_ops = 32u + (valid ? 0u : 1u);
        CHECK(acc.an == 0u && end.st == 6u && nops == want_ops && !H(pre.next)->flags,
              "%s: answer %u, state %u, %u pages (want %u), flags %02x", full_name, acc.an, end.st, nops, want_ops, H(pre.next)->flags);
        // (2): by the reply that first carries 6 the recorder holds the new block
        CHECK(end.blocks == pre.blocks + 1u && end.next == pre.next + 32u && end.area == TQREC_VALID && end.n == 0u && H(pre.next)->data_len == TQREC_STROKES_CAP,
              "(a) %s: the first reply in 6: blocks %u (was %u), next %u (was %u), the segment %u B", full_name, end.blocks, pre.blocks, end.next, pre.next, end.n);
        double lo = (ms_ + 7.0 * nops) / 1000.0, hi = (ms_ + 10.0 * nops) / 1000.0;
        if (ms_ + 10u * nops > worst_ms) worst_ms = ms_ + 10u * nops;
        printf("    %-22s %-13s %2u pages, %2u replies in state 5 after the accepting one, %4u ms on the ms clock, %.2f ... %.2f s\n",
               full_name, valid ? "valid area" : "empty area", nops, n5, ms_, lo, hi);
        CHECK(hi < 10.0, "(6) %s: %.2f s, not under the display's 10 s", full_name, hi);
    }
    // the shortest: one page on a valid area - the Save ends in the 4th pass after the acceptance (the checksum step,
    // then the page's three passes: the first page waits for no gap), before the next reply
    erase_all();
    motor_boot(1);
    mms(400, 1); mms(300, 0);
    (void) wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
    mms(300, 1); mms(300, 0);
    n5 = wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
    printf("    %-22s %-13s %2u pages, %2u replies in state 5 after the accepting one, %4u ms on the ms clock, %.3f ... %.3f s\n",
           "one page (0.6 s)", "valid area", nops, n5, ms_, (ms_ + 7.0 * nops) / 1000.0, (ms_ + 10.0 * nops) / 1000.0);
    CHECK(nops == 1u && n5 == 0u && ms_ == 3u && end.st == 6u, "(6) the shortest Save: %u pages, %u replies in 5, ended %u ms after the accepting pass: state 6 in the first reply after the accepting one", nops, n5, ms_);
    printf("    the longest: %.2f s with 10 ms a page (the display's limit 10 s)\n", worst_ms / 1000.0);
    // (1) (c) from state 6 and from 7, and a FAILED Save on the wire
    mms(5000, 1); mms(300, 0);
    printf("tqrec_test: (6) a FAILED block Save on the wire (the bike moves 300 ms after the acceptance), frame by frame:\n");
    n5 = wire_save(&pre, &acc, &end, 300u, &ms_, &nops, 1);
    CHECK(pre.st == 6u && acc.st == 5u, "(c) from state 6: the accepting reply carries %u", acc.st);
    CHECK(end.st == 7u && area_same(&end, &pre) && end.n >= acc.n && acc.n && tqrec_unsaved() && !tqrec.hold,
          "(2) the failed Save: state %u, the area's state unchanged (blocks %u next %u), the segment kept (%u -> %u B)", end.st, end.blocks, end.next, acc.n, end.n);
    mms(300, 0);
    n5 = wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
    CHECK(pre.st == 7u && acc.st == 5u && end.st == 6u && end.blocks == pre.blocks + 1u, "(c) from state 7: accepting %u, then %u", acc.st, end.st);
    // the area page itself failing (an empty area): what the page then holds decides, in the same reply as state 7 -
    // not programmed at all (still erased): the area stays empty; torn (part written): not ready, no page free
    for (uint32_t torn = 0; torn < 2u; torn++) {
        erase_all();
        motor_boot(1);
        mms(3000, 1); mms(300, 0);
        if (torn) torn_op = ops + 1u; else fail_op = ops + 1u;
        n5 = wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
        fail_op = torn_op = 0;
        prn(torn ? "area page torn: first past 5" : "area page not written: first past 5", &end);
        CHECK(end.st == 7u && nops == 1u && pre.area == TQREC_EMPTY && pre.blocks == 0u
              && (torn ? ((end.area == TQREC_NOT_READY) && (pfree() == 0u) && !rec_fits()) : ((end.area == TQREC_EMPTY) && (end.next == pre.next) && (pfree() == TQREC_AREA_PAGES - 1u))),
              "(2) the area page %s: state %u area %u blocks %u, %u pages free", torn ? "torn" : "not written", end.st, end.area, end.blocks, pfree());
    }

    // ---------------------------------------------------------------- (3) cmd 6 on the wire: 4, nothing changed
    static const uint8_t args6[] = { 1u, 2u, 3u, 0u, 255u };
    for (uint32_t used = 0; used < 2u; used++) {
        erase_all();
        motor_boot(1);
        if (used) {
            mms(30000, 1); mms(500, 0);
            (void) wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
            CHECK(nops == 33u && end.next == 33u, "a full STROKES block: %u pages, next %u", nops, end.next);
        }
        mms(1500, 1); mms(300, 0);         // a segment held
        for (uint32_t i = 0; i < sizeof args6; i++) {
            rep_t before = Q();
            snap();
            r = C(6u, args6[i]);
            CHECK(r.an == 4u && r.st == before.st && area_same(&r, &before) && r.n == before.n && same(),
                  "(3) cmd 6 %u (%s): answer %u (want 4), state %u -> %u, nothing changed", args6[i], used ? "32 of 56 pages used" : "an empty area", r.an, before.st, r.st);
        }
    }

    // ---------------------------------------------------------------- (4) page 5 ten zeros in every state (and in every reply)
    erase_all();
    motor_boot(0);
    for (uint32_t i = 0; i < 5u; i++) { mms(200, 0); r = Q(); }
    CHECK(r.st == 0u && rep_p5_bad == 0u, "(4) not initialised: state %u, page 5 not zeros in %u replies", r.st, rep_p5_bad);
    M.sys_state = 0;
    mms(3000, 1); mms(300, 0);
    // the automatic ride-record save (diag_sv.phase 1, the state left alone): busy (cmd 6: unknown), the state nibble NOT 5
    M.state = 6u; M.phase = 1u;
    snap();
    rep_t a1 = C(4u, 2u), a2 = C(6u, 2u), a3 = C(4u, 0u), a4 = Q();
    CHECK(same() && a1.an == 2u && a2.an == 4u && a3.an == 2u && a4.an == 2u && a1.st == 6u && a4.st == 6u && M.save_calls == 0,
          "(4)/(5) during the automatic save: answers %u %u %u, state %u (not 5)", a1.an, a2.an, a3.an, a1.st);
    prn("the automatic save, SAVE 2:", &a1);
    // the erase mailbox: refused while the automatic save runs, served at rest
    uint16_t cv = diag_crc(diag_crc(0xFFFF, AREA + 128, 128u), AREA, 128u);
    tqrec_mbox.crc = cv; tqrec_mbox.answer = 0; tqrec_mbox.key = TQREC_ERASE_KEY;
    mms(1, 0);
    r = Q();
    CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_SAVING), "(4) the mailbox while the automatic save runs: %04x", tqrec_mbox.answer);
    M.phase = 0u;
    (void) wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);           // a block, so that the erase has something to empty
    cv = diag_crc(diag_crc(0xFFFF, AREA + 128, 128u), AREA, 128u);
    tqrec_mbox.crc = cv; tqrec_mbox.answer = 0; tqrec_mbox.key = TQREC_ERASE_KEY;
    rep_t b4 = Q();
    mms(3, 0);         // (the mailbox's three passes)
    r = Q();
    CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE) && b4.blocks == 1u && b4.area == TQREC_VALID && r.area == TQREC_EMPTY && r.blocks == 0u && r.next == 1u,
          "(4) the mailbox served: %04x, blocks %u -> %u, area %u -> %u", tqrec_mbox.answer, b4.blocks, r.blocks, b4.area, r.area);
    CHECK(rep_p5_bad == 0u, "(4) page 5 ten zeros in every reply so far: %u of %u replies not", rep_p5_bad, replies);

    // ---------------------------------------------------------------- (5) the first DIAG frames after a reset
    printf("tqrec_test: (5) after a reset (the configuration at 0 ms; ERROR_NOT_INIT clears 40 control cycles of 26 ms later, ebike_app.c; the boot zero at 3 s), frame by frame:\n");
    erase_all();
    app_ready = 0;
    motor_boot(0);
    uint32_t t0 = now, ready_at = 1040u, n_before = 0;
    for (uint32_t f = 0; f < 22u; f++) {
        mms(200, f >= 2u);                  // pedalling from 400 ms on
        if (!M.sys_state || (now - t0 >= ready_at)) M.sys_state = 0;
        if (now - t0 >= 3000u) app_ready = 1;
        const char *what = "QUERY";
        if (f == 3u) { r = C(4u, 2u); what = "SAVE 2 (new seq)"; }
        else if (f == 5u) { r = C(6u, 3u); what = "cmd 6 arg 3 (new seq; 1st frame since ready)"; }
        else if (f == 8u) { r = C(4u, 2u); what = "SAVE 2 (new seq)"; }
        else r = Q();
        char lab[64];
        snprintf(lab, sizeof lab, "%4u ms %s%s", now - t0, M.sys_state ? "not init " : "", what);
        prn(lab, &r);
        if (f == 0u) CHECK(r.st == 0u && r.an == 0u && r.n == 0u, "(5) the first reply: state %u answer %u", r.st, r.an);
        if (f == 3u) CHECK(r.an == 2u && r.st == 0u && !M.save_calls && !tqrec_a.sv_np, "(5) a command before ready: answer %u, not run", r.an);
        if (f == 4u) CHECK(r.an == 2u, "(5) a QUERY after it keeps answer %u", r.an);
        if (f == 4u) CHECK(M.sys_state != 0u, "(5) 1000 ms: still not initialised");
        if (f == 5u) CHECK(!M.sys_state && r.an == 2u, "(5) the first frame since ready, a new command: answer %u, not run", r.an);
        if (f == 8u) CHECK(r.an == 3u && r.st == 0u, "(5) the next new command runs: SAVE 2 before the boot zero answered %u (3: nothing recorded)", r.an);
        if ((now - t0 < 3000u) && ((r.n != 0u) || tqrec_unsaved())) n_before++;
    }
    CHECK(n_before == 0u, "(5) nothing recorded before the boot zero (%u replies with a segment)", n_before);
    app_ready = 1;
    // the display's restart (the firmware-version frame): its seq starts again at 0; a QUERY 0 then a command 1 runs
    new_seq_reset();
    dseq = 0;
    r = Q();
    rep_t r2 = C(6u, 1u);
    CHECK(r2.an == 4u, "(5) after the firmware-version frame a new command runs (cmd 6: answer %u, want 4)", r2.an);

    // ---------------------------------------------------------------- (7) the standstill refusal
    erase_all();
    motor_boot(1);
    mms(3000, 1);
    snap();
    r = C(4u, 2u);
    CHECK(r.an == 1u && r.st == 0u && same(), "(7) SAVE 2 moving, a segment held: answer %u, state %u, nothing changed", r.an, r.st);
    r = C(6u, 2u);
    CHECK(r.an == 4u && same(), "(7) cmd 6 arg 2, moving, a segment unsaved: answer %u (4, not 1: unknown first)", r.an);
    r = C(6u, 1u);
    CHECK(r.an == 4u && same(), "(7) cmd 6 arg 1, moving: answer %u", r.an);
    mms(300, 0);
    (void) wire_save(&pre, &acc, &end, 0, &ms_, &nops, 0);
    mms(100, 1);
    snap();
    r = C(6u, 2u);
    CHECK(r.an == 4u && same(), "cmd 6 moving after riding: answer %u", r.an);

    // ---------------------------------------------------------------- (8) a cut block and the area filling, frame by frame
    printf("tqrec_test: (8) the area filling: a full STROKES block, then a cut one, then full - frame by frame:\n");
    erase_all();
    motor_boot(1);
    mms(30000, 1); mms(500, 0);
    (void) wire_save(&pre, &acc, &end, 0, &ms_, &nops, 1);
    mms(30000, 1); mms(500, 0);
    n5 = wire_save(&pre, &acc, &end, 0, &ms_, &nops, 1);
    CHECK(acc.an == 0u && end.st == 6u && (H(pre.next)->flags & TQREC_F_CUT) && end.blocks == 2u && end.next == TQREC_AREA_PAGES && pfree() == 0u && nops == 24u,
          "(8) the cut: answer %u, state %u, flags %02x, blocks %u, next %u, %u pages", acc.an, end.st, H(pre.next)->flags, end.blocks, end.next, nops);
    mms(2000, 1); mms(300, 0);
    r = Q(); prn("QUERY (a new segment)", &r);
    uint32_t o8 = ops;
    snap();
    r = C(4u, 2u); prn("SAVE 2", &r);
    CHECK(r.an == 5u && r.st == 6u && same() && ops == o8 && tqrec_unsaved(), "(8) the next SAVE 2: answer %u, state %u, nothing written, the segment kept", r.an, r.st);
    r = Q(); prn("QUERY", &r);
    CHECK(r.an == 5u && same(), "(8) after: answer %u", r.an);
    r = C(6u, 2u); prn("cmd 6 arg 2", &r);
    CHECK(r.an == 4u && same(), "(8) cmd 6 with the segment unsaved and the area full: answer %u", r.an);

    // ---------------------------------------------------------------- (9) SAVE arg 0 with nothing to record
    erase_all();
    motor_boot(1);
    mms(3000, 1); mms(300, 0);
    M.passes_on = DIAG_SUM_MIN_ON_PASSES - 1u;
    snap();
    r = C(4u, 0u);
    CHECK(r.an == 3u && r.st == 0u && same() && M.save_calls == 0 && M.seal_calls == 0, "(9) SAVE 0 with %u drive-on passes: answer %u, nothing touched",
          M.passes_on, r.an);
    M.passes_on = DIAG_SUM_MIN_ON_PASSES;
    r = C(4u, 0u);
    CHECK(r.an == 0u && r.st == 5u && same() && M.save_calls == 1 && M.save_args[0] == 1u && M.save_args[3] == 1u,
          "(9) SAVE 0 with 2 s of drive-on time: the ride record's Save (answer %u, state %u), the ring and the area untouched", r.an, r.st);
    M.state = 0; M.phase = 0;

    // ---------------------------------------------------------------- (10) every reply formed in its own call
    erase_all();
    motor_boot(1);
    mms(3000, 1); mms(300, 0);
    uint32_t moved = 0, nq = 0;
    acc = C(4u, 2u);
    for (uint32_t i = 0; (i < 3000u) && (M.state == 5u); i++) {
        mms(1, 0);
        snap();
        uint32_t o = ops;
        r = Q();
        nq++;
        if (!same() || (ops != o)) moved++;
    }
    CHECK(moved == 0u && nq > 50u, "(10) a QUERY of page 5 in every ms of a block Save: the recorder, the ring and the flash unchanged (%u of %u)", moved, nq);
    CHECK(rep_len_bad == 0u && rep_echo_bad == 0u && rep_ops_bad == 0u && rep_p5_bad == 0u,
          "(10) every reply: 24 bytes %u, page 5 and seq echoed %u, no page operation inside %u, page 5 not ten zeros %u (of %u replies)",
          rep_len_bad, rep_echo_bad, rep_ops_bad, rep_p5_bad, replies);
    printf("tqrec_test: the reply level: %u replies, each formed in its own diag_frame call (24 bytes, page 5 ten zeros, no page operation)\n", replies);
}

// ============================================================================================================== Z
// what p free pages hold (the hub's ruling on D4: the pages still free; the contract's conversion, never an
// over-estimate) and the smallest Save (a page free always accepted, cut to fit): with a FULL ring and every
// p = 1 ... 56 on a valid area, the block SAVE 2 writes, through diag.c's own command code and diag_task's block.
//   data that fit in p pages: D(p) = 256 p - 64 (the header; the rest of the last page padding)
//   STROKES 28 B a 0.1 s:      min(283, floor(D / 28)) tenths of a second - exact
static tqrec_t cap_r; static uint8_t cap_ring[TQREC_RING_BYTES];
static void t_capacity(void)
{
    printf("tqrec_test: what p free pages hold (a full ring; every p from 1 to 56):\n");
    erase_all();
    power_on();
    pedal(31000);
    for (uint32_t i = 0; i < 300u; i++) ms((uint16_t) ((BASE + 3u) << 2), 0, 1);
    cap_r = tqrec; memcpy(cap_ring, tqrec_ring, sizeof cap_ring);
    uint32_t held = tqrec.n, bad = 0, first_full = 0;
    for (uint32_t p = 1; p <= TQREC_AREA_PAGES - 1u; p++) {
        tqrec = cap_r; memcpy(tqrec_ring, cap_ring, sizeof cap_ring);
        tqrec_a.area = TQREC_VALID; tqrec_a.next = (uint8_t) (TQREC_AREA_PAGES - p); tqrec_a.blocks = 0;
        uint32_t free0 = pfree();
        frame_world_t w = fw(0, 0, 1);
        uint8_t an = new_exec(&w, 4u, 2u);
        uint32_t pg = tqrec_a.next, passes = 0;
        while ((w.state == 5u) && (passes++ < 100000u)) { w.now = ++now; new_task(&w); }
        uint32_t D = 256u * p - TQREC_HDR, len = H(pg)->data_len, ok = 1;
        if ((free0 != p) || (an != 0u) || (w.state != 6u)) ok = 0;
        else {
            uint32_t cut = H(pg)->flags & TQREC_F_CUT;
            block(pg, blk);
            ok = (len == ((held < D) ? held : (D / 28u) * 28u)) && (len / 28u >= ((D / 28u < NPER) ? D / 28u : NPER));
            ok = ok && (cut == (held > D));
            if (!first_full && !cut) first_full = p;
        }
        if (!ok) { if (bad++ < 3) printf("  p %u: %u pages free, answer %u state %u len %u (D %u, held %u)\n", p, free0, an, w.state, len, D, held); }
        if (p == 1u) printf("    %-28s p = 1: answer %u, a block of %u B in 1 page (cut %u)\n", "STROKES", an, len, H(pg)->flags & TQREC_F_CUT);
    }
    printf("    %-28s the ring held %u B; written whole from p = %u; every p checked: %s\n", "STROKES", held, first_full, bad ? "WRONG" : "ok");
    CHECK(bad == 0 && held == TQREC_STROKES_CAP, "STROKES: %u values of p wrong (the ring held %u B)", bad, held);
    // the boundary: 0 pages free is answered 5, nothing written; a not-ready area too
    erase_all();
    power_on();
    pedal(3000);
    tqrec_a.area = TQREC_VALID; tqrec_a.next = TQREC_AREA_PAGES;
    uint32_t o = ops;
    CHECK(pfree() == 0u && X(0, 0, 1, 4, 2) == 5 && ops == o, "0 pages free: %u, answer 5, nothing written", pfree());
    tqrec_a.area = TQREC_NOT_READY;
    CHECK(pfree() == 0u && X(0, 0, 1, 4, 2) == 5 && ops == o, "not ready: %u pages free, answer 5", pfree());
}

int main(int argc, char **argv)
{
    now = 1000;
    t_strokes();
    t_strokes_pause();
    t_wrap();
    t_complete();
    t_cut_and_full();
    t_not_ready_and_epoch();
    t_old_area();
    t_store_refuses();
    t_failures();
    t_f2_failed_paused_save();
    t_small();
    t_frame();
    t_boot_code();
    t_queue_depth();
    t_save_timing();
    t_erase_mailbox();
    t_erase_check_values();
    t_reply();
    t_f1_matrix();
    t_capacity();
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
