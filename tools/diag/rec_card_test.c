// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings' CARD on the host: the REAL rec_engine.c, rec_ring.c and rec_store.c with diag.c's own command
 * and reply code (tqrec_frame_tu.c, extracted verbatim), against a simulated flash. The ring and the area alone are
 * tqrec_test.c's. ebike-docs specs/recording-cards-contract.md, sections 1 to 4.
 *
 *   ./rec_card_test     ALL OK, exit 0
 *
 *   W  the wire: the long request's length, the retired commands, every command 0 - 6 as 469 answers it, a repeated seq
 *   A  REC_ARM: the refusals' order, every parameter byte's every value
 *   S  the states of a whole card, page 6 in each, the block's header and data; every length
 *   P  PENDING and SAVING: the standstill, another Save, the bike moving and a page failing at every page
 *   D  REC_DROP in every state; L what a recording loses; R the ride record's automatic save after a self-save
 *   M  in lockstep with the display's stand-in for a card motor (recmodel/, a copy): the same answers, the same page 6
 */
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#define DIAG_REG_VARIANT 1
#define DIAG_REG_REL 1
#include "diag_store.h"
#include "rec_engine.h"
#include "rec_ring.h"
#include "tqrec_frame.h"
#include "recmodel/recmodel.h"
#include "crc16_extract.inc"
#include "diag_crc_extract.inc"
#include "diag_auto_extract.inc"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { if (fails++ < 40) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

// ---- the flash, the firmware's hooks
uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START] __attribute__((aligned(256)));
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE] __attribute__((aligned(256)));
#define AREA (&diag_host_flash[TQREC_AREA_BASE - DIAG_FLASH_START])
static uint32_t now, ops, fail_op, gap_bytes, gap_bad, still_bad, hole;
static frame_world_t M;
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    ops++;
    if (hole) rec_ring_hole();
    if (!M.still) still_bad++;                          // never a page while the bike moves
    if (gap_bytes) gap_bad++;                           // C5: the pass of a page holds no checksum
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END) || (addr & 255u)) { CHECK(0, "a page outside the area: %08x", addr); return false; }
    if (ops == fail_op) return false;
    uint8_t *p = &diag_host_flash[addr - DIAG_FLASH_START];
    if (src) memcpy(p, src, 256); else memset(p, 0xFF, 256);
    return true;
}
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }
// diag_store.c's real diag_slice (C5): its callers are held to 1 ... 256 B a call
#define DIAG_PASS(n) do { if (!(n) || ((n) > 256u)) gap_bad++; gap_bytes += (n); } while (0)
#include "diag_slice_extract.inc"
static uint32_t app_ready = 1;
uint32_t tqrec_status_vals(void) { return 0x0A0B0Cu; }
uint32_t tqrec_app_values(tqrec_hdr_t *h) { h->off_raw = 239; h->off_clamp = 241; h->vbat = 3650; h->level = 7; h->mode = 1; return app_ready; }
#define BASE 225u
static const tqrec_hdr_t *H(uint32_t page) { return (const tqrec_hdr_t *) (const void *) DIAG_FLASH_PTR(TQREC_AREA_BASE + page * 256u); }

// ---- the bike: a ms of it. t8 of the ms: what the recording must hold
static uint32_t t8_of(uint32_t t) { return (t / 10u) % 250u; }
static uint32_t reached;            // the passes that went on to the ride record's Save code
static uint32_t wire_ms;            // the ride record's own Save, in the model's time (0: none)
static uint32_t own_bad;            // a self-save's pass that did go on, or another's that did not
static void ms(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        tqrec_tick((uint16_t) ((BASE + t8_of(now)) << 2), 0u);
        now++;
        M.now = now;
        gap_bytes = 0;
        uint8_t on = new_task(&M);
        if (gap_bytes > 256u) gap_bad++;
        if (on == (rec_card.state == REC_SAVING)) own_bad++;
        reached += on;
        if (wire_ms && !--wire_ms) { M.state = 6u; M.phase = 0u; }
    }
}

// ---- the wire
static uint8_t seq, rp[32];
typedef struct { uint8_t st, an; int16_t v[10]; } rep_t;
static rep_t frame(const uint8_t *rx, uint32_t n)
{
    rep_t r;
    M.now = now;
    uint32_t o = ops;
    memset(rp, 0xEE, sizeof rp);
    uint8_t len = new_frame(&M, rx, (uint8_t) (3u + n), rp);
    CHECK(len == 24u && rp[0] == rx[2] && rp[2] == rx[3] && ops == o, "the reply: %u bytes, seq %u, page %u", len, rp[0], rp[2]);
    r.st = rp[1] & 15u; r.an = rp[1] >> 4;
    for (uint32_t i = 0; i < 10u; i++) r.v[i] = (int16_t) (uint16_t) (rp[4u + 2u * i] | (rp[5u + 2u * i] << 8));
    return r;
}
static rep_t Q(void) { uint8_t rx[4] = { 0, 0, seq, 6 }; return frame(rx, 4); }
static rep_t C(uint8_t cmd, uint8_t arg, const uint8_t *p, uint32_t n)
{
    uint8_t rx[24] = { cmd, arg, ++seq, 6 };
    if (n) memcpy(&rx[4], p, n);
    return frame(rx, 4u + n);
}
static uint8_t P[16];
static const uint8_t *card(uint8_t id, uint8_t delay, uint8_t len)
{
    const uint8_t b[16] = { id, delay, 0x2C, 0x01, 1, 0, 0, len, 0, 0, 0, 0, 0, 0, 0, 0 };
    memcpy(P, b, 16);
    return P;
}
static rep_t arm(uint8_t id, uint8_t delay, uint8_t len) { return C(REC_CMD_ARM, 0, card(id, delay, len), 16); }

static void power_on(void)
{
    memset(&rec_card, 0, sizeof rec_card);
    memset(&tqrec, 0, sizeof tqrec);
    memset(&tqrec_a, 0, sizeof tqrec_a);
    memset(&M, 0, sizeof M);
    M.still = 1; M.passes_on = 1000u; M.session = 0x1234u;
    tqrec_qr = tqrec_qw; tqrec_qlost = 0;
    rec_boot(0x1234u);
    new_reset();
    seq = 0; wire_ms = 0; fail_op = 0; hole = 0; app_ready = 1;
    (void) Q();                     // the first frame since ready: the reference
}
static void fresh(void) { memset(diag_host_flash, 0xFF, sizeof diag_host_flash); memset(diag_host_low, 0xFF, sizeof diag_host_low); power_on(); }
// the ms until the card leaves the state s (at most max)
static uint32_t leave(uint32_t s, uint32_t max) { uint32_t i = 0; while ((rec_card.state == s) && (i < max)) { ms(1); i++; } return i; }

// the block at page p is a STROKES card's: its header, its data the ms from t0 on
static void block_ok(uint32_t p, uint8_t id, uint32_t t0, uint32_t n, uint8_t flags, uint8_t index)
{
    const tqrec_hdr_t *h = H(p);
    const uint8_t *d = (const uint8_t *) h + 64;
    CHECK(h->magic == TQREC_BLOCK_MAGIC && h->form == 3u && h->hdr_len == 64u && h->recipe == 1u && h->source == 2u && !h->frame && !h->period && !h->nsig, "the block's form at page %u", p);
    CHECK(h->card == id && h->index == index && h->session == 0x1234u && h->minutes == 300u && h->epoch == tqrec_a.epoch && h->build == 509u, "card %u index %u minutes %u", h->card, h->index, h->minutes);
    CHECK(h->flags == flags && h->data_len == 28u * n && h->dur == n && !h->pre_n && !h->trig_sig && !h->trig_mode, "flags %02x (want %02x), %u B, dur %u (want %u records)", h->flags, flags, h->data_len, h->dur, n);
    CHECK(h->vbat == 3650u && h->level == 7u && h->mode == 1u && h->off_raw == 239u && h->off_clamp == 241u, "the bike's values");
    CHECK(diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, 62), d, h->data_len) == h->crc, "the block's crc");
    if (flags & TQREC_F_LOST) return;
    uint32_t dt = h->trig_ms - t0, bad = 0;
    CHECK(dt <= 1u, "trig_ms %u, the start %u", h->trig_ms, t0);
    for (uint32_t i = 0; i < n; i++)
        for (uint32_t w = 0; w < 10u; w++) {
            uint32_t sum = 0;
            for (uint32_t m = 0; m < 10u; m++) sum += t8_of(t0 + i * 100u + w * 10u + m);
            if (d[28u * i + 2u * w] != sum / 10u) bad++;
        }
    CHECK(!bad, "the block's data: %u of %u words wrong", bad, 10u * n);
}

// ============================================================================================================== W
static void t_wire(void)
{
    fresh();
    rep_t r = Q();
    CHECK(r.v[0] == 1 && r.v[1] == 0 && r.v[2] == 3 && r.v[3] == 0 && r.v[4] == 0 && r.v[5] == 0 && r.v[6] == 0 && r.v[7] == 56 && r.v[8] == 0x1234 && r.v[9] == 0, "page 6 at rest");
    card(5, 3, 20);
    for (uint32_t n = 0; n <= 20u; n++) {
        if (n == 16u) continue;
        CHECK(C(7, 0, P, n).an == 4u && rec_card.state == REC_IDLE, "ARM of %u parameter bytes: 4", n);
        if (n) CHECK(C(8, 0, P, n).an == 4u, "DROP of %u parameter bytes: 4", n);
    }
    for (uint32_t a = 1; a < 256u; a++) CHECK(C(7, (uint8_t) a, P, 16).an == 4u && rec_card.state == REC_IDLE, "ARM arg %u: 4", a);
    for (uint32_t c = 9; c < 256u; c++) CHECK(C((uint8_t) c, 0, P, 5).an == 4u && C((uint8_t) c, 0, P, 16).an == 4u && rec_card.state == REC_IDLE, "cmd %u: 4", c);
    for (uint32_t a = 0; a < 256u; a++) CHECK(C(6, (uint8_t) a, P, 0).an == 4u, "cmd 6 (retired): 4");
    for (uint32_t b = 0; b < 2u; b++) { M.phase = (uint8_t) b; CHECK(C(4, 2, P, 0).an == 4u && M.state == 0u, "SAVE arg 2 (retired): 4, a Save running or not"); }
    M.phase = 0;
    M.passes_on = 0u; CHECK(C(4, 0, P, 0).an == 3u && !M.save_calls, "SAVE 0 with nothing to save: 3"); M.passes_on = 1000u;
    // a short request is a QUERY of page 0; a QUERY may be long
    uint8_t lq[20] = { 0, 0, seq, 6 };
    CHECK(frame(lq, 20).v[0] == 1, "a long QUERY");
    // a repeated seq is not run again; the first frame after a reset never
    CHECK(arm(5, 3, 20).an == 0u && rec_card.state == REC_DELAY, "ARM accepted");
    CHECK(C(8, 0, P, 0).an == 0u && rec_card.state == REC_IDLE, "DROP");
    uint8_t rx[20] = { 7, 0, seq, 6 };
    memcpy(&rx[4], card(5, 3, 20), 16);
    (void) frame(rx, 20);
    CHECK(rec_card.state == REC_IDLE, "a seq already seen: not run");
    new_reset();
    rx[2] = ++seq;
    CHECK(frame(rx, 20).an == 2u && rec_card.state == REC_IDLE, "the first frame after a reset: 2, not run");
    M.sys_state = 1; rx[2] = ++seq;
    CHECK(frame(rx, 20).an == 2u && rec_card.state == REC_IDLE, "not initialised: 2");
    M.sys_state = 0;
    // page 5: ten zeros (an old display: no recorder), page 6's neighbours too
    for (uint32_t pg = 3; pg < 256u; pg++) {
        if (pg == 6u) continue;
        uint8_t q[4] = { 0, 0, seq, (uint8_t) pg };
        r = frame(q, 4);
        for (uint32_t i = 0; i < 10u; i++) CHECK(!r.v[i], "page %u: zeros", pg);
    }
    // every command 0 ... 6, whatever its length says, as 469 answers it; the card, the area untouched
    static const uint8_t states[] = { 0, 4, 5, 6, 7 }, phases[] = { 0, 1, 2 };
    static const uint32_t pass[] = { 0, DIAG_SUM_MIN_ON_PASSES - 1u, DIAG_SUM_MIN_ON_PASSES };
    uint32_t diffs = 0, cases = 0;
    rec_t c0 = rec_card; tqrec_area_t a0 = tqrec_a;
    for (uint32_t c = 0; c <= 6u; c++)
        for (uint32_t a = 0; a < 256u; a++)
            for (uint32_t s = 0; s < sizeof states; s++)
                for (uint32_t p = 0; p < sizeof phases; p++)
                    for (uint32_t st = 0; st < 2u; st++)
                        for (uint32_t k = 0; k < 3u; k++) {
                            frame_world_t x, n;
                            memset(&x, 0, sizeof x);
                            x.state = states[s]; x.phase = phases[p]; x.still = (uint8_t) st; x.now = now; x.session = 0x1234u; x.passes_on = pass[k];
                            n = x;
                            uint8_t ax = ref_exec(&x, (uint8_t) c, (uint8_t) a), an = new_exec(&n, (uint8_t) c, (uint8_t) a);
                            cases++;
                            if ((c == 4u) && (a == 2u)) { if ((an != 4u) || (n.state != states[s]) || n.save_calls) diffs++; }
                            else if ((ax != an) || memcmp(&x, &n, sizeof x)) diffs++;
                        }
    CHECK(!diffs && !memcmp(&c0, &rec_card, sizeof c0) && !memcmp(&a0, &tqrec_a, sizeof a0), "%u of %u cases of cmd 0 - 6 not as 469", diffs, cases);
}

// ============================================================================================================== A
static void t_arm(void)
{
    // the refusals' order: every combination of the six reasons, the first of them answered; nothing changed
    static const uint8_t order[6] = { 8, 2, 1, 5, 7, 5 };
    for (uint32_t c = 0; c < 64u; c++) {
        fresh();
        ms(3);
        if (c & 1u) rec_card.state = REC_PENDING;
        if (c & 2u) M.phase = 1u;
        if (c & 4u) M.still = 0u;
        if (c & 8u) tqrec_a.area = TQREC_NOT_READY;
        card(9, 2, (c & 16u) ? 0u : 100u);
        if (c & 32u) { if (!(c & 8u)) tqrec_a.area = TQREC_VALID; tqrec_a.next = (uint8_t) (TQREC_AREA_PAGES - ((c & 16u) ? 0u : 11u)); }  // 100 records: 12 pages
        uint32_t want = 0;
        for (uint32_t i = 0; i < 6u; i++) if (c & (1u << i)) { want = order[i]; break; }
        rec_t k = rec_card;
        rep_t r = C(7, 0, P, 16);
        CHECK(r.an == want, "ARM, reasons %02x: answer %u, not %u", c, r.an, want);
        if (want) CHECK(!memcmp(&k, &rec_card, sizeof k) && !tqrec.on, "ARM refused (%02x): nothing changed", c);
        else CHECK(rec_card.state == REC_DELAY, "ARM accepted");
    }
    for (uint32_t s = 0; s < 8u; s++) {         // the state alone
        fresh();
        rec_card.state = (uint8_t) s;
        CHECK(arm(1, 1, 10).an == (((s >= 1u) && (s <= 5u)) ? 8u : 0u), "ARM in state %u", s);
    }
    fresh();
    tqrec_a.area = TQREC_VALID; tqrec_a.next = TQREC_AREA_PAGES - 12u;
    CHECK(arm(9, 2, 100).an == 0u, "exactly the pages free: accepted");
    fresh();
    tqrec_a.area = TQREC_VALID; tqrec_a.index = 255u;
    CHECK(arm(9, 2, 10).an == 5u, "255 blocks in this session: 5");
    fresh();
    app_ready = 0;
    CHECK(arm(9, 2, 10).an == 2u, "before the torque's zero is known: 2");
    M.state = 5u;                               // the display's Save running (its state alone)
    app_ready = 1;
    CHECK(arm(9, 2, 10).an == 2u, "state 5: 2");
    // the sampled recipes: not yet
    for (uint32_t rc = 2; rc <= 8u; rc++)
        for (uint32_t x = 0; x < 256u; x++) {
            fresh();
            card(9, 2, 20);
            P[4] = (uint8_t) rc; P[5] = (uint8_t) x;
            CHECK(C(7, 0, P, 16).an == 7u, "recipe %u, period %u: 7", rc, x);
        }
    // every value of every parameter byte (E3: STROKES, no trigger)
    for (uint32_t b = 0; b < 16u; b++)
        for (uint32_t x = 0; x < 256u; x++) {
            fresh();
            card(9, 2, 100);
            P[b] = (uint8_t) x;
            uint32_t ok = 1;
            if (b == 4u) ok = (x == 1u);                                    // the recipe
            else if ((b == 5u) || (b == 6u) || (b == 8u) || (b == 9u) || (b == 15u)) ok = (x == 0u);
            else if (b == 7u) ok = (x != 0u);
            uint32_t an = C(7, 0, P, 16).an;
            CHECK(an == (ok ? 0u : 7u), "P%u = %u: answer %u", b, x, an);
            if (!an) CHECK(!memcmp(rec_card.arm, P, 16), "P%u = %u: kept as sent", b, x);
        }
}

// ============================================================================================================== S
static void whole_card(uint8_t id, uint8_t delay, uint8_t len)
{
    uint32_t p = tqrec_a.next, index = tqrec_a.index + 1u, t = now, np = (64u + 28u * len + 255u) / 256u, o0 = ops, empty = (tqrec_a.area == TQREC_EMPTY);
    uint8_t q0 = tqrec_qw;
    rep_t r = arm(id, delay, len);
    CHECK(r.an == 0u && r.v[1] == (delay ? 1 : 3) && r.v[3] == id && r.v[6] == 0, "ARM: answer %u, the reply's page 6 already in state %u", r.an, r.v[1]);
    if (delay) {
        CHECK(r.v[4] == delay, "the delay left %d", r.v[4]);
        ms(1);
        CHECK(Q().v[4] == delay, "rounded up");
        ms(999);
        CHECK(Q().v[4] == delay - 1 || delay == 1u, "a second later %d", Q().v[4]);
        uint32_t d = leave(REC_DELAY, 300000u) + 1000u;
        if (delay == 1u) d = 1000u;
        CHECK(d == delay * 1000u, "the delay: %u ms", d);
        CHECK(tqrec_qw == q0, "the delay queues nothing");
        t += delay * 1000u;
    }
    r = Q();
    CHECK(r.v[1] == 3 && r.v[4] == (len + 9) / 10 && r.v[5] == 0, "RECORDING: state %d, %d s left", r.v[1], r.v[4]);
    uint32_t d = leave(REC_RECORDING, 60000u);
    CHECK(d == len * 100u, "RECORDING: %u ms of %u", d, len * 100u);
    r = Q();
    CHECK(r.v[1] == 4 && r.v[4] == 0 && r.v[6] == 0 && ops == o0 && !tqrec.on, "PENDING");
    q0 = tqrec_qw;
    d = leave(REC_PENDING, 60000u);
    CHECK(d == 500u && rec_card.state == REC_SAVING, "PENDING at a standstill: %u ms", d);
    r = Q();
    CHECK(r.v[1] == 5 && (r.v[2] & 4) && r.st == 0u && r.v[7] == (int) (TQREC_AREA_PAGES - p), "SAVING: page 6 says a Save runs, the status nibble stays %u", r.st);
    CHECK(C(4, 0, P, 0).an == 2u && C(8, 1, P, 0).an == 2u && arm(1, 0, 1).an == 8u, "SAVING: SAVE and DROP 2, ARM 8");
    d = leave(REC_SAVING, 60000u);
    r = Q();
    CHECK(r.v[1] == 6 && r.v[6] == (int) index && r.v[8] == 0x1234 && r.v[3] == id && !(r.v[2] & 4) && r.v[7] == (int) (TQREC_AREA_PAGES - p - np), "SAVED: state %d, result %d, %d pages free", r.v[1], r.v[6], r.v[7]);
    CHECK(ops - o0 == np + empty && tqrec_a.next == p + np && M.phase == 0u, "%u page operations for %u pages", ops - o0, np);
    block_ok(p, id, t, len, 0, (uint8_t) index);
    CHECK(tqrec_qw == q0, "PENDING and SAVING queue nothing");
    d = leave(REC_SAVED, 60000u);
    CHECK(d == 5000u && rec_card.state == REC_IDLE, "SAVED: %u ms", d);
    r = Q();
    CHECK(r.v[1] == 0 && r.v[6] == (int) index && r.v[3] == id, "IDLE keeps the result and the card");
    ms(50);
    CHECK(tqrec_qw == q0, "IDLE queues nothing");
}
static void t_states(void)
{
    fresh();
    whole_card(5, 3, 20);
    whole_card(250, 0, 37);
    whole_card(1, 1, 1);
    power_on();
    CHECK(tqrec_a.blocks == 3u && tqrec_a.index == 3u && Q().v[1] == 0 && Q().v[6] == 0, "a power-on: idle, 3 blocks, the index goes on");
    whole_card(2, 255, 12);
    for (uint32_t len = 1; len <= 255u; len++) {
        fresh();
        M.now = now;
        uint32_t t = now;
        (void) arm(3, 0, (uint8_t) len);
        uint32_t d = leave(REC_RECORDING, 60000u);
        (void) leave(REC_PENDING, 1000u);
        (void) leave(REC_SAVING, 60000u);
        CHECK(d == len * 100u && rec_card.state == REC_SAVED && tqrec.n == 28u * len, "length %u: %u ms, %u B", len, d, tqrec.n);
        block_ok(1, 3, t, len, 0, 1);
    }
    // ARM from SAVED and from FAILED
    (void) leave(REC_SAVED, 3000u);
    CHECK(rec_card.state == REC_SAVED && arm(4, 0, 5).an == 0u && Q().v[6] == 0, "ARM from SAVED: the result cleared");
    // page 6's flags: not ready; the gap in 0.1 ms
    fresh();
    tqrec_a.area = TQREC_NOT_READY;
    CHECK(Q().v[7] == -1 && Q().v[2] == 1, "not ready: v7 %d, v2 %d", Q().v[7], Q().v[2]);
    rec_card.gap = 328;
    CHECK(Q().v[9] == 100, "a gap of 328 watchdog cycles: %d (10.0 ms)", Q().v[9]);
    rec_card.gap = 500;
    CHECK(Q().v[9] == 152, "500: %d (15.2 ms)", Q().v[9]);
    // the gap of a self-save: from its start to its end, not what was before or after
    fresh();
    rec_gap = 400;
    (void) arm(3, 0, 5);
    (void) leave(REC_RECORDING, 60000u);
    (void) leave(REC_PENDING, 60000u);
    CHECK(rec_gap == 0u, "the gap cleared at the save's start");
    rec_gap = 77;
    (void) leave(REC_SAVING, 60000u);
    rec_gap = 300;
    CHECK(Q().v[9] == 23, "the save's own worst gap: %d", Q().v[9]);
}

// ============================================================================================================== P
static uint32_t to_pending(uint8_t len) { fresh(); uint32_t t = now; (void) arm(7, 0, len); (void) leave(REC_RECORDING, 60000u); return t; }
static void t_pending(void)
{
    // SAVING: the first page at once
    (void) to_pending(5);
    (void) leave(REC_PENDING, 5000u);
    uint32_t first = ops, first_ms = 0;
    while ((ops == first) && (first_ms < 100u)) { ms(1); first_ms++; }
    CHECK(first_ms <= 5u, "the first page after %u ms", first_ms);
    // PENDING: the standstill without a break for 0.5 s, no other Save running
    (void) to_pending(5);
    M.still = 0; ms(3000);
    CHECK(rec_card.state == REC_PENDING, "moving: PENDING holds");
    M.still = 1; ms(499); M.still = 0; ms(1); M.still = 1;
    CHECK(leave(REC_PENDING, 5000u) == 500u, "0.5 s again after a break");
    (void) to_pending(5);
    M.phase = 1u; ms(3000);
    CHECK(rec_card.state == REC_PENDING, "another Save running: PENDING holds");
    M.phase = 0u;
    CHECK(leave(REC_PENDING, 5000u) == 500u, "0.5 s after the other Save");
    // SAVING: the bike moves before each page: PENDING, the window kept, then the same block with RETRIED
    for (uint32_t k = 0; k < 8u; k++) {
        uint32_t t = to_pending(60);                        // 60 records: 7 pages + the area page
        (void) leave(REC_PENDING, 5000u);
        uint32_t o0 = ops;
        while ((rec_card.state == REC_SAVING) && (ops - o0 < k)) ms(1);
        M.still = 0;
        uint32_t o1 = ops;
        (void) leave(REC_SAVING, 5000u);
        CHECK(rec_card.state == REC_PENDING && ops == o1 && M.phase == 0u && tqrec.n == 28u * 60u && Q().v[7] == 56, "moved before page %u: PENDING (%u)", k, rec_card.state);
        ms(1000);
        CHECK(C(8, 0, P, 0).an == 8u && rec_card.state == REC_PENDING, "DROP arg 0 of a window not saved: 8");
        M.still = 1;
        (void) leave(REC_PENDING, 5000u);
        (void) leave(REC_SAVING, 60000u);
        CHECK(rec_card.state == REC_SAVED && Q().v[6] == 1, "then saved");
        block_ok(1, 7, t, 60, TQREC_F_RETRIED, 1);
    }
    // five moves do not make a failure
    uint32_t t = to_pending(60);
    for (uint32_t i = 0; i < 5u; i++) { M.still = 1; (void) leave(REC_PENDING, 5000u); ms(60); M.still = 0; (void) leave(REC_SAVING, 5000u); }
    M.still = 1; (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_SAVED, "five moves, then saved");
    block_ok(1, 7, t, 60, TQREC_F_RETRIED, 1);
    // a page that fails, at each of them: twice and then saved; three times: FAILED
    for (uint32_t k = 2; k <= 8u; k++)
        for (uint32_t n = 1; n <= 3u; n++) {
            t = to_pending(60);
            for (uint32_t i = 0; i < n; i++) {
                (void) leave(REC_PENDING, 5000u);
                fail_op = ops + ((i && (k == 8u)) ? 7u : k);    // (the first attempt writes the area page too)
                (void) leave(REC_SAVING, 60000u);
                CHECK(rec_card.state == ((i == 2u) ? REC_FAILED : REC_PENDING), "page %u failed %u times: state %u", k, i + 1u, rec_card.state);
            }
            fail_op = 0;
            if (n < 3u) {
                (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
                CHECK(rec_card.state == REC_SAVED, "then saved");
                block_ok(1, 7, t, 60, TQREC_F_RETRIED, 1);
            } else {
                rep_t r = Q();
                CHECK(r.v[1] == 7 && r.v[6] == -3 && r.v[7] == 56 && M.phase == 0u, "FAILED: result %d, %d pages free", r.v[6], r.v[7]);
                CHECK(leave(REC_FAILED, 60000u) == 10000u && rec_card.state == REC_IDLE && Q().v[6] == -3, "FAILED for 10 s");
                CHECK(arm(8, 0, 5).an == 0u && Q().v[6] == 0, "ARM after it");
            }
        }
    to_pending(60);
    for (uint32_t i = 0; i < 3u; i++) { (void) leave(REC_PENDING, 5000u); fail_op = ops + 3u; (void) leave(REC_SAVING, 60000u); }
    CHECK(rec_card.state == REC_FAILED && arm(8, 0, 5).an == 0u, "ARM from FAILED");
    // the failures and the retries of one card are not the next one's
    fail_op = 0;
    (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); fail_op = ops + 1u; (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_PENDING, "the next card's first failure");
    (void) C(8, 1, P, 0);
    (void) arm(9, 0, 5); (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_SAVED && !H(1)->flags, "the card after it: flags %02x", H(1)->flags);
    // a page that fails because it did not land, the area page itself: torn = not ready
    to_pending(5);
    (void) leave(REC_PENDING, 5000u);
    fail_op = ops + 1u; AREA[7] = 0;
    (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_PENDING && Q().v[7] == -1, "a torn area page: %d", Q().v[7]);
}

// ============================================================================================================== D / L / R
static void t_drop(void)
{
    // a command past DROP: unknown at every length (a card running)
    fresh();
    (void) arm(6, 0, 50);
    for (uint32_t c = 9; c < 256u; c++)
        for (uint32_t n = 0; n <= 16u; n += 16u) CHECK(C((uint8_t) c, 0, P, (uint8_t) n).an == 4u && rec_card.state == REC_RECORDING, "cmd %u, %u B more", c, n);
    for (uint32_t s = 0; s < 8u; s++)
        for (uint32_t a = 0; a < 4u; a++) {
            fresh();
            (void) arm(6, 0, 50);
            ms(250);
            rec_card.state = (uint8_t) s;
            rec_card.result = 11;
            rep_t r = C(8, (uint8_t) a, P, 0);
            uint32_t want = (a > 1u) ? 4u : ((s == 5u) ? 2u : (((s == 4u) && !a) ? 8u : 0u)), drops = !want && (s >= 1u) && (s <= 4u);
            CHECK(r.an == want && r.v[1] == (int) (drops ? 0u : s) && r.v[6] == (drops ? -1 : 11), "DROP arg %u in state %u: answer %u, state %d, result %d", a, s, r.an, r.v[1], r.v[6]);
            if (drops) { uint8_t q0 = tqrec_qw; ms(20); CHECK(!tqrec.on && tqrec_qw == q0, "dropped: nothing recorded"); }
        }
    fresh();
    M.still = 0;
    CHECK(C(8, 0, P, 0).an == 0u, "DROP while moving");
}
static void t_lost(void)
{
    // a page operation of another unit while the card records; before and after it: not lost
    for (uint32_t k = 0; k < 4u; k++) {
        fresh();
        uint32_t t = now;
        if (k == 0u) rec_ring_hole();
        (void) arm(6, 0, 30);
        ms(500);
        if (k == 1u) rec_ring_hole();
        (void) leave(REC_RECORDING, 60000u);
        if (k == 2u) rec_ring_hole();
        hole = 1;
        (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
        hole = 0;
        block_ok(1, 6, t, 30, (k == 1u) ? TQREC_F_LOST : 0u, 1);
    }
    // the main loop away for 60 ms: 28 ms lost; the recording ends by the clock
    fresh();
    (void) arm(6, 0, 30);
    ms(500);
    for (uint32_t i = 0; i < 60u; i++) { tqrec_tick(0, 0); now++; }
    uint32_t d = leave(REC_RECORDING, 60000u) + 560u;
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(d > 3000u && d <= 3101u, "a recording with a loss ends at %u ms", d);
    block_ok(1, 6, 0, H(1)->dur, TQREC_F_LOST, 1);
    CHECK(H(1)->dur == 30u, "its records: %u", H(1)->dur);
    // a loss too long to make up: whole records of what there is
    fresh();
    (void) arm(6, 0, 30);
    ms(500);
    for (uint32_t i = 0; i < 1000u; i++) { tqrec_tick(0, 0); now++; }
    d = leave(REC_RECORDING, 60000u) + 1500u;
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(d == 3100u && H(1)->dur == 21u && H(1)->data_len == 21u * 28u, "a long loss: ends at %u ms, %u records, %u B", d, H(1)->dur, H(1)->data_len);
    // the live norms staged before the card are not its
    fresh();
    for (uint32_t i = 0; i < 3u; i++) tqrec_stage_live(55u);
    (void) arm(6, 0, 5);
    (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    const uint8_t *st = (const uint8_t *) H(1) + 64 + 20;
    CHECK(!(st[0] >> 5) && st[4] == 0xFFu && st[7] == 0xFFu, "no live norm of before the card: %u of them", st[0] >> 5);
}
// the ride record's automatic save (diag_store.c's own diag_auto_due, asked as diag_task asks it: not in a self-save's
// passes) still falls due, 5 s after the stop, when a self-save ran in between
static void t_auto(void)
{
    for (uint32_t rec = 0; rec < 2u; rec++) {
        uint32_t t0 = 0, due = 0;
        diag_auto_t a;
        memset(&a, 0, sizeof a);
        (void) to_pending(255);
        M.still = 0; ms(100);
        if (!rec) (void) C(8, 1, P, 0);
        (void) diag_auto_due(&a, now, 0, 100000u);
        M.still = 1; t0 = now;
        for (uint32_t i = 0; (i < 20000u) && !due; i++) {
            uint32_t r0 = reached;
            ms(1);
            if ((reached != r0) && diag_auto_due(&a, now, M.still, 100000u)) due = now - t0;
        }
        CHECK(due >= DIAG_AUTO_STILL_MS && due <= DIAG_AUTO_STILL_MS + 5u && (rec == 0u || rec_card.state == REC_SAVED), "the automatic save %s a self-save: due %u ms after the stop", rec ? "with" : "without", due);
    }
}
// the erase mailbox during a card: the area emptied, the window kept and saved into it
static void t_mailbox(void)
{
    fresh();
    whole_card(5, 0, 20);
    uint32_t t = now;
    (void) arm(6, 0, 30);
    ms(500);
    tqrec_mbox.crc = diag_crc(diag_crc(0xFFFF, AREA + 128, 128u), AREA, 128u); tqrec_mbox.answer = 0; tqrec_mbox.key = TQREC_ERASE_KEY;
    ms(5);
    CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE) && Q().v[7] == 56, "the mailbox in a recording: %04x", tqrec_mbox.answer);
    (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u);
    tqrec_mbox.crc = diag_crc(diag_crc(0xFFFF, AREA + 128, 128u), AREA, 128u); tqrec_mbox.answer = 0; tqrec_mbox.key = TQREC_ERASE_KEY;
    ms(5);
    CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_SAVING), "the mailbox in a self-save: SAVING (%04x)", tqrec_mbox.answer);
    (void) leave(REC_SAVING, 60000u);
    block_ok(1, 6, t, 30, 0, 2);
    CHECK(H(1)->epoch == 2u, "in the new epoch: %u", H(1)->epoch);
}

// ============================================================================================================== M
static uint32_t rnd_s = 1;
static uint32_t rnd(uint32_t n) { rnd_s = rnd_s * 1103515245u + 12345u; return (rnd_s >> 16) % n; }
static void t_model(void)
{
    uint32_t seen[8] = { 0 }, asked = 0;
    for (uint32_t run = 0; run < 60u; run++) {
        rm_t m;
        rm_in_t in = { true, false };
        uint8_t mrp[24];
        rnd_s = 1000u + run;
        fresh();
        rm_init(&m, 1, 56);
        m.session = 0x1234;
        uint8_t q0[4] = { 0, 0, seq, 6 };
        rm_request(&m, q0, 4, &in, mrp);
        uint32_t s_m = 0, s_r = 0, off = 0;
        for (uint32_t step = 0; step < 400u; step++) {
            // the motor's SAVING and the model's take different times, so do the ms a command falls into: a command only where both agree
            uint32_t n = 5u * (1u + rnd(60));
            if (rnd(12) == 0u) n = 5000u + 5u * rnd(1500);
            for (uint32_t t = 0; t < n; t += 5u) { ms(5); rm_pass(&m, &in); }
            if (m.state != rec_card.state) { if (++off > 12u) { CHECK(0, "run %u: the model in %u, the motor in %u", run, m.state, rec_card.state); break; } continue; }
            off = 0;
            if (((m.state == 5u) || (m.state == 6u)) != 0) { s_m = m.t_ms; s_r = now - rec_card.t0; (void) s_m; (void) s_r; }
            uint8_t rx[24] = { 0, 0, seq, 6 };
            uint32_t k = rnd(10), len = 4;
            if (k < 2u) {
                rx[0] = 7; rx[2] = ++seq; len = 20;
                memcpy(&rx[4], card((uint8_t) (1u + rnd(250)), (uint8_t) rnd(5), (uint8_t) (1u + rnd(40))), 16);
                if (rnd(8) == 0u) rx[4 + 9] = (uint8_t) (1u + rnd(255));        // a trigger's mode with no trigger
                if (rnd(8) == 0u) len = 4u + rnd(16);
            } else if (k == 2u) { rx[0] = 8; rx[1] = (uint8_t) rnd(3); rx[2] = ++seq; }
            else if (k == 3u) { in.still = !in.still; M.still = in.still; }
            else if ((k == 4u) && !rnd(4)) { rx[0] = 4; rx[1] = rnd(2) ? 2u : 0u; rx[2] = ++seq; }
            rep_t r = frame(rx, len);
            if ((rx[0] == 4u) && !rx[1] && !r.an) wire_ms = 600;
            rm_request(&m, rx, (uint8_t) len, &in, mrp);
            asked++;
            seen[rec_card.state & 7u]++;
            CHECK(r.an == mrp[1] >> 4, "run %u step %u: cmd %u arg %u in state %u: the motor answers %u, the model %u", run, step, rx[0], rx[1], rec_card.state, r.an, mrp[1] >> 4);
            for (uint32_t i = 0; i < 9u; i++) {
                int x = (int16_t) (uint16_t) (mrp[4u + 2u * i] | (mrp[5u + 2u * i] << 8));
                if ((i == 4u) && (abs(x - r.v[i]) <= 1)) continue;             // seconds: a pass's difference
                CHECK(x == r.v[i], "run %u step %u: page 6 v%u in state %u: the motor %d, the model %d", run, step, i, rec_card.state, r.v[i], x);
            }
        }
    }
    printf("rec_card_test: %u requests in lockstep with the model; in states 0-7: %u %u %u %u %u %u %u %u\n", asked, seen[0], seen[1], seen[2], seen[3], seen[4], seen[5], seen[6], seen[7]);
    CHECK(seen[0] && seen[1] && seen[3] && seen[4] && seen[6], "the lockstep runs meet the states");
}

int main(void)
{
    now = 1000;
    t_wire();
    t_arm();
    t_states();
    t_pending();
    t_drop();
    t_lost();
    t_auto();
    t_mailbox();
    t_model();
    CHECK(!gap_bad, "C5: passes over 256 B of checksum, or a page with one: %u", gap_bad);
    CHECK(!still_bad, "page operations while the bike moved: %u", still_bad);
    CHECK(!own_bad, "the passes of a self-save alone keep the ride record's Save out: %u wrong", own_bad);
    if (fails) { printf("rec_card_test: %d of %d checks FAILED\n", fails, checks); return 1; }
    printf("rec_card_test: ALL OK (%d checks)\n", checks);
    return 0;
}
