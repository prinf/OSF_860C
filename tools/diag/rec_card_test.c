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
 *   T  the trigger: the pass against its rule, whole triggered cards, the window's records, the give-up; the hub's sizing rows
 *   F  the sampled recipes: whole cards, every frame's bytes, the trigger, the full ring, a main loop that is away
 *   L  page 7 and DELETE on the wire
 *   M  in lockstep with the display's stand-in for a card motor (recmodel/, a copy): the same answers, the same pages 6 and 7
 */
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include <stdint.h>
#include <stdbool.h>
#define DIAG_REG_VARIANT 1
#define DIAG_REG_REL 1
#include "diag_store.h"
#include "rec_catalogue.h"
#include "rec_engine.h"
#include "rec_ring.h"
#include "rec_sample.h"
#include "rec_pwm.h"
#include "rec_signals_host.h"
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
typedef char rm_area_check[(RM_AREA == TQREC_AREA_PAGES) ? 1 : -1];   // the display's model on this tree's area (Makefile)
#define FREE0 ((int) TQREC_AREA_PAGES - 1)       // an empty area's free pages (57 pages: 56; image 3's 52: 51)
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
// the first page behind the last block (the area's end: none free behind it), from the store's own map
static uint32_t nxt(void)
{
    uint32_t e = 1;
    for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) if ((tqrec_a.at[p >> 5] >> (p & 31u)) & 1u) e = p + rec_pages(H(p)->data_len);
    return e;
}
// one block over every page but the last `left`
static void occupy(uint32_t left)
{
    memset(tqrec_a.at, 0, sizeof tqrec_a.at);
    if (left + 1u >= TQREC_AREA_PAGES) return;
    tqrec_a.at[0] = 2u;
    ((tqrec_hdr_t *) (void *) &AREA[256])->data_len = (uint16_t) ((TQREC_AREA_PAGES - 1u - left) * 256u - TQREC_HDR);
}

// the signals the catalogue names (rec_signals_host.h)
uint16_t ui16_motor_speed_erps, ui16_g_duty_cycle, ui16_adc_torque_filtered, ui16_adc_pedal_torque_delta, ui16_wheel_speed_x10, ui16_battery_voltage_filtered_x1000, ui16_adc_voltage;
uint8_t sig8[16] = { [1] = 0xAA, [3] = 0xAA, [5] = 0xAA, [7] = 0xAA, [9] = 0xAA, [11] = 0xAA, [13] = 0xAA, [15] = 0xAA };
uint16_t motor_isr[8], lead_trim_obs[8], pw_host_level;
int32_t fw_lead_offset_q8_8;
uint32_t ui32_ms_counter;
uint16_t ui16_lead_total_q8_8;
// the lead the 200 Hz pass at ms t makes, after pw_pass (systick.c update_lead_angle): a value of its own every pass
// FEED mode (--feed, tools/foc_host/fit_gen.py): the cycles and the lead are a model's, card by card
#define FEED_MAX 60000u             // cycles a card at most (3.1 s)
typedef struct { uint16_t lead, erps, zero[3], vbus; uint32_t n; uint16_t (*rec)[7]; } feed_seg_t;   // rec: u v w angle duty lead bus
static uint16_t feed_buf[FEED_MAX][7];
static uint32_t pw_cyc;             // (a tentative definition: pw_lead reads it; defined with the PWM world below)
static feed_seg_t *feed;            // the card being recorded (NULL: the test patterns)
static uint32_t feed_c0, feed_over; // its first cycle; cycles asked past its end
static uint16_t feed_val(uint32_t c, uint32_t k)
{
    uint32_t i = c - feed_c0;
    if (i >= feed->n) { feed_over++; i = feed->n - 1u; }
    return feed->rec[i][k];
}
static uint16_t pw_lead(uint32_t t) { return feed ? feed_val(pw_cyc, 5) : (uint16_t) (0x1234u + 13u * t); }   // feed: the lead in force at the cycle
uint8_t diag_standstill(void) { return M.still; }

// ---- the bike: a ms of it. t8 of the ms: what the recording must hold
static uint32_t t8_of(uint32_t t) { return (t / 10u) % 250u; }
static uint32_t reached;            // the passes that went on to the ride record's Save code
static uint32_t wire_ms;            // the ride record's own Save, in the model's time (0: none)
static uint32_t own_bad;            // a self-save's pass that did go on, or another's that did not
static uint32_t world;              // the signals move by themselves (sig_val)
static void signals(void);
// the PWM cycles (recipe 6): about 19.05 a ms before each SysTick ms, ISR0 then ISR1 (motor.c). Cycle c's readings and
// what its ISR0 leaves are functions of c alone, so that a record says which cycle it is (pw_cyc_ok)
static uint32_t pw_cyc, pw_acc, pw_fires[4], pw_fire_ms[4], pw_nf;  // pw_fires: the cycles done at each pass that set a freeze
static uint32_t pw_i(uint32_t c, uint32_t k) { return feed ? feed_val(c, k) : ((c * (k ? 7u * k : 1u)) + k * 1000u) & 0xFFFu; }
static uint32_t pw_angle(uint32_t c) { return feed ? feed_val(c, 3) : (c * 37u + 5u) & 0xFFFFu; }
static uint32_t pw_duty(uint32_t c) { return feed ? feed_val(c, 4) : (c * 3u) & 0xFFu; }
static void pw_cycle(void)
{
    if (pw_on) pw_isr0(pw_angle(pw_cyc), pw_duty(pw_cyc), pw_cyc % 6u + 1u, feed ? 1u : pw_cyc & 1u);
    pw_isr1(pw_i(pw_cyc, 0), pw_i(pw_cyc, 1), pw_i(pw_cyc, 2));
    pw_cyc++;
}
static void pwm_ms(void)
{
    for (pw_acc += 19048u; pw_acc >= 1000u; pw_acc -= 1000u) pw_cycle();
}
// the engine's rec_pwm_poll between its read of `post` and its take (REC_HOST_BETWEEN): with pw_race, ISR0 makes the freeze
// there, as it can on the chip (L3's race), once the card's RECORDING is pw_race ms old (0: never)
static uint32_t pw_race, pw_raced;
void rec_host_between(void)
{
    if (!pw_race || (now - rec_card.t0 < pw_race) || !pw_on || !PW->post) return;
    while (pw_on && PW->post) pw_cycle();
    pw_raced++;
}
// SysTick's ms: the trigger's pass in the 5 ms's last tick, a sampled frame in the first of the next (systick.c)
static void systick(void)
{
    pwm_ms();
    if (world) signals();
    if (((now % 5u) == 1u) && (tqrec.on == REC_RING_FRAMES)) rec_frame();
    tqrec_tick((uint16_t) ((BASE + t8_of(now)) << 2), 0u);
    if (tqrec.cap && (tqrec.w + tqrec.f > tqrec.cap)) CHECK(0, "the ring's next slot leaves the ring: %u of %u", tqrec.w, tqrec.cap);
    ui32_ms_counter = now;
    if (!(now % 5u) && (rec_trig.on == REC_TRIG_WAITS)) rec_pass();
    if (!(now % 5u) && (tqrec.on == REC_RING_PWM)) { pw_pass(); if (PW->post == PW_POST) { pw_fire_ms[pw_nf & 3u] = now; pw_fires[pw_nf++ & 3u] = pw_cyc; } }
    if (!(now % 5u) || feed) ui16_lead_total_q8_8 = pw_lead(now);    // (feed: every ms, so a moment's lead is in force within a ms of the model's)
    if (feed) ui16_adc_voltage = feed_val(pw_cyc, 6);               // (feed: the bus of the cycle, every ms: a moment's bus may differ)
    now++;
}
static void ms(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        systick();
        M.now = now;
        gap_bytes = 0;
        uint32_t deleting = rec_deleting();
        uint8_t on = new_task(&M);
        if (gap_bytes > 256u) gap_bad++;
        if (on == (rec_card.state == REC_SAVING || deleting)) own_bad++;
        reached += on;
        if (wire_ms && !--wire_ms) { M.state = 6u; M.phase = 0u; }
    }
}

// ---- the wire
static uint8_t seq, rp[32];
static const uint8_t *tcard(uint8_t id, uint8_t pre, uint8_t len, uint8_t sig, uint8_t mode, uint16_t level, uint8_t hold, uint8_t arm_t, uint8_t give);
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
static rep_t Q7(uint8_t n) { uint8_t rx[4] = { 0, n, seq, 7 }; return frame(rx, 4); }
static uint8_t P[20];           // (the wire test sends up to 20 of them)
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
    memset(&rec_trig, 0, sizeof rec_trig);
    ui8_pedal_cadence_RPM = 0;
    memset(&tqrec_a, 0, sizeof tqrec_a);
    memset(&M, 0, sizeof M);
    M.still = 1; M.passes_on = 1000u; M.session = 0x1234u;
    tqrec.qr = tqrec.qw; tqrec.qlost = 0;
    rec_boot(0x1234u);
    new_reset();
    seq = 0; wire_ms = 0; fail_op = 0; hole = 0; app_ready = 1;
    (void) Q();                     // the first frame since ready: the reference
}
static void fresh(void) { memset(diag_host_flash, 0xFF, sizeof diag_host_flash); memset(diag_host_low, 0xFF, sizeof diag_host_low); power_on(); }
// the ms until the card leaves the state s (at most max)
static uint32_t leave(uint32_t s, uint32_t max) { uint32_t i = 0; while ((rec_card.state == s) && (i < max)) { ms(1); i++; } return i; }

// the data of the block at page p: the words that are not the ms from t0 on
static uint32_t data_bad(uint32_t p, uint32_t t0, uint32_t n)
{
    const uint8_t *d = (const uint8_t *) H(p) + 64;
    uint32_t bad = 0;
    for (uint32_t i = 0; i < n; i++)
        for (uint32_t w = 0; w < 10u; w++) {
            uint32_t sum = 0;
            for (uint32_t m = 0; m < 10u; m++) sum += t8_of(t0 + i * 100u + w * 10u + m);
            if (d[28u * i + 2u * w] != sum / 10u) bad++;
        }
    return bad;
}

// the block at page p is a STROKES card's: its header, its data the ms from t0 on
static void block_ok(uint32_t p, uint8_t id, uint32_t t0, uint32_t n, uint8_t flags, uint8_t index)
{
    const tqrec_hdr_t *h = H(p);
    const uint8_t *d = (const uint8_t *) h + 64;
    CHECK(h->magic == TQREC_BLOCK_MAGIC && h->form == 3u && h->hdr_len == 64u && h->recipe == 1u && h->source == 2u && !h->frame && !h->period && !h->nsig, "the block's form at page %u", p);
    if (h->magic != TQREC_BLOCK_MAGIC || h->data_len != 28u * n) { CHECK(0, "no block of %u records at page %u: %u B", n, p, h->data_len); return; }    // (nothing below reads past it)
    CHECK(h->card == id && h->index == index && h->session == 0x1234u && h->minutes == 300u && h->epoch == tqrec_a.epoch && h->build == DIAG_BUILD_ID, "card %u index %u minutes %u", h->card, h->index, h->minutes);
    CHECK(h->flags == flags && h->data_len == 28u * n && h->dur == n && !h->pre_n && !h->trig_sig && !h->trig_mode, "flags %02x (want %02x), %u B, dur %u (want %u records)", h->flags, flags, h->data_len, h->dur, n);
    CHECK(h->vbat == 3650u && h->level == 7u && h->mode == 1u && h->off_raw == 239u && h->off_clamp == 241u, "the bike's values");
    CHECK(diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, 62), d, h->data_len) == h->crc, "the block's crc");
    if (flags & TQREC_F_LOST) return;
    uint32_t dt = h->trig_ms - t0, bad = data_bad(p, t0, n);
    CHECK(dt <= 1u, "trig_ms %u, the start %u", h->trig_ms, t0);
    CHECK(!bad, "the block's data: %u of %u words wrong", bad, 10u * n);
}

// ============================================================================================================== W
// in a child process: what the sanitizer would stop is a named check's failure here
static int survives(void (*f)(void))
{
    int st = 1;
    fflush(stdout);
    pid_t p = fork();
    if (!p) { f(); _exit(0); }
    return (p > 0) && (waitpid(p, &st, 0) == p) && !st;
}
static uint32_t sig_hi(void)           // the catalogue's highest signal (19 in version 2, 21 in 3)
{
    uint32_t hi = 0;
#define X(id, a, w, s) if ((id) > hi) hi = (id);
    REC_SIGNALS(X)
#undef X
    return hi;
}
static void arm_unknown(void)
{
    for (uint32_t s = sig_hi() + 1u; s < 256u; s++) {
        tcard(6, 5, 10, (uint8_t) s, 1, 100, 0, 0, 0);
        if (C(7, 0, P, 16).an != 7u) _exit(2);
    }
}
static void t_wire(void)
{
    fresh();
    CHECK(survives(arm_unknown), "an ARM of a signal the catalogue does not have: 7, its kind never read");
    fresh();
    rep_t r = Q();
    CHECK(r.v[0] == REC_LEVEL && r.v[1] == 0 && r.v[2] == 3 && r.v[3] == 0 && r.v[4] == 0 && r.v[5] == 0 && r.v[6] == 0 && r.v[7] == FREE0 && r.v[8] == 0x1234 && r.v[9] == 0, "page 6 at rest");
    card(5, 3, 20);
    for (uint32_t n = 0; n <= 20u; n++) {
        if (n == 16u) continue;
        CHECK(C(7, 0, P, n).an == 4u && rec_card.state == REC_IDLE, "ARM of %u parameter bytes: 4", n);
        if (n) CHECK(C(8, 0, P, n).an == 4u, "DROP of %u parameter bytes: 4", n);
    }
    for (uint32_t a = 1; a < 256u; a++) CHECK(C(7, (uint8_t) a, P, 16).an == 4u && rec_card.state == REC_IDLE, "ARM arg %u: 4", a);
    for (uint32_t c = 10; c < 256u; c++) CHECK(C((uint8_t) c, 0, P, 5).an == 4u && C((uint8_t) c, 0, P, 16).an == 4u && rec_card.state == REC_IDLE, "cmd %u: 4", c);
    for (uint32_t a = 0; a < 256u; a++) CHECK(C(6, (uint8_t) a, P, 0).an == 4u, "cmd 6 (retired): 4");
    for (uint32_t b = 0; b < 2u; b++) { M.phase = (uint8_t) b; CHECK(C(4, 2, P, 0).an == 4u && M.state == 0u, "SAVE arg 2 (retired): 4, a Save running or not"); }
    M.phase = 0;
    M.passes_on = 0u; CHECK(C(4, 0, P, 0).an == 3u && !M.save_calls, "SAVE 0 with nothing to save: 3"); M.passes_on = 1000u;
    // a short request is a QUERY of page 0; a QUERY may be long
    uint8_t lq[20] = { 0, 0, seq, 6 };
    CHECK(frame(lq, 20).v[0] == REC_LEVEL, "a long QUERY");
    // a repeated seq is not run again; the first frame after a reset never
    CHECK(arm(5, 3, 20).an == 0u && rec_card.state == REC_DELAY, "ARM accepted");
    CHECK(rec_card.row.recipe && (rec_card.row.recipe->id == 1u), "the accepted card's row is kept");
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
        if (pg == 6u || pg == 7u) continue;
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
        if (c & 32u) { if (!(c & 8u)) tqrec_a.area = TQREC_VALID; occupy((c & 16u) ? 0u : 11u); }  // 100 records: 12 pages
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
    tqrec_a.area = TQREC_VALID; occupy(12u);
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
    // the sampled recipes: every period; 2 s
    for (uint32_t rc = 2; rc <= 8u; rc++)
        for (uint32_t x = 0; x < 256u; x++) {
            fresh();
            card(9, 2, 20);
            P[4] = (uint8_t) rc; P[5] = (uint8_t) x;
            // the sampled recipes of the catalogue (2, 4; with version 3 also 5 and 7); 6 (PWM-RAW) is refused until its
            // source is in the image (rec_engine.c), 3 is reserved, 8 is none
            uint32_t ok = ((rc == 2u) || (rc == 4u) || ((REC_CATALOGUE_VERSION >= 3u) && ((rc == 5u) || (rc == 7u)))) && x, an = C(7, 0, P, 16).an;
            CHECK(an == (ok ? 0u : 7u), "recipe %u, period %u: %u", rc, x, an);
        }
    // the minutes' ends
    static const struct { uint16_t m; uint8_t an; } mins[] = { { 0, 0 }, { 1439, 0 }, { 1440, 7 }, { 0x7FFF, 7 }, { 0xFFFE, 7 }, { 0xFFFF, 0 } };
    for (uint32_t i = 0; i < sizeof mins / sizeof mins[0]; i++) {
        fresh();
        card(9, 2, 20);
        P[2] = (uint8_t) mins[i].m; P[3] = (uint8_t) (mins[i].m >> 8);
        CHECK(C(7, 0, P, 16).an == mins[i].an, "minutes %u", mins[i].m);
    }
    // every value of every parameter byte (STROKES; no trigger)
    for (uint32_t b = 0; b < 16u; b++)
        for (uint32_t x = 0; x < 256u; x++) {
            fresh();
            card(9, 2, 100);
            P[b] = (uint8_t) x;
            uint32_t ok = 1;
            if (b == 0u) ok = (x >= 1u) && (x <= 250u);                     // the card
            else if (b == 3u) ok = ((x << 8 | 0x2Cu) <= 1439u);             // the minutes
            else if (b == 4u) ok = (x == 1u);                               // the recipe (2 and 4: not with period 0)
            else if ((b == 5u) || (b == 6u) || (b == 8u) || (b == 9u) || (b == 15u)) ok = (x == 0u);      // (8: a trigger without a comparison)
            else if (b == 7u) ok = (x != 0u);
            uint32_t an = C(7, 0, P, 16).an;
            CHECK(an == (ok ? 0u : 7u), "P%u = %u: answer %u", b, x, an);
            if (!an) CHECK(!memcmp(rec_card.arm, P, 16), "P%u = %u: kept as sent", b, x);
        }
}

// ============================================================================================================== S
static void whole_card(uint8_t id, uint8_t delay, uint8_t len)
{
    uint32_t np = (64u + 28u * len + 255u) / 256u, p = rec_runs(np) & 255u, index = tqrec_a.index + 1u, t = now, o0 = ops, empty = (tqrec_a.area == TQREC_EMPTY);
    uint8_t q0 = tqrec.qw;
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
        CHECK(tqrec.qw == q0, "the delay queues nothing");
        t += delay * 1000u;
    }
    r = Q();
    CHECK(r.v[1] == 3 && r.v[4] == (len + 9) / 10 && r.v[5] == 0, "RECORDING: state %d, %d s left", r.v[1], r.v[4]);
    uint32_t d = leave(REC_RECORDING, 60000u);
    CHECK(d == len * 100u, "RECORDING: %u ms of %u", d, len * 100u);
    r = Q();
    CHECK(r.v[1] == 4 && r.v[4] == 0 && r.v[6] == 0 && ops == o0 && !tqrec.on, "PENDING");
    q0 = tqrec.qw;
    d = leave(REC_PENDING, 60000u);
    CHECK(d == 500u && rec_card.state == REC_SAVING, "PENDING at a standstill: %u ms", d);
    r = Q();
    CHECK(r.v[1] == 5 && (r.v[2] & 4) && r.st == 0u && r.v[7] == (int) rec_free() && (empty ? r.v[7] == FREE0 : 1), "SAVING: page 6 says a Save runs, the status nibble stays %u", r.st);
    CHECK(C(4, 0, P, 0).an == 2u && C(8, 1, P, 0).an == 2u && arm(1, 0, 1).an == 8u, "SAVING: SAVE and DROP 2, ARM 8");
    d = leave(REC_SAVING, 60000u);
    r = Q();
    CHECK(r.v[1] == 6 && r.v[6] == (int) index && r.v[8] == 0x1234 && r.v[3] == id && !(r.v[2] & 4) && r.v[7] == (int) (TQREC_AREA_PAGES - nxt()), "SAVED: state %d, result %d, %d pages free", r.v[1], r.v[6], r.v[7]);
    CHECK(ops - o0 == np + empty && ((tqrec_a.at[p >> 5] >> (p & 31u)) & 1u) && M.phase == 0u, "%u page operations for %u pages", ops - o0, np);
    block_ok(p, id, t, len, 0, (uint8_t) index);
    CHECK(tqrec.qw == q0, "PENDING and SAVING queue nothing");
    d = leave(REC_SAVED, 60000u);
    CHECK(d == 5000u && rec_card.state == REC_IDLE, "SAVED: %u ms", d);
    r = Q();
    CHECK(r.v[1] == 0 && r.v[6] == (int) index && r.v[3] == id, "IDLE keeps the result and the card");
    ms(50);
    CHECK(tqrec.qw == q0, "IDLE queues nothing");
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
        CHECK(rec_card.state == REC_PENDING && ops == o1 && M.phase == 0u && tqrec.n == 28u * 60u && Q().v[7] == FREE0, "moved before page %u: PENDING (%u)", k, rec_card.state);
        ms(1000);
        CHECK(C(8, 0, P, 0).an == 8u && rec_card.state == REC_PENDING, "DROP arg 0 of a window not saved: 8");
        M.still = 1;
        (void) leave(REC_PENDING, 5000u);
        (void) leave(REC_SAVING, 60000u);
        CHECK(rec_card.state == REC_SAVED && Q().v[6] == 1, "then saved");
        block_ok(1, 7, t, 60, TQREC_F_RETRIED, 1);
    }
    // DROP in SAVING: 2, and the save goes on, whatever its argument
    for (uint32_t a = 0; a < 2u; a++) {
        uint32_t t = to_pending(60);
        (void) leave(REC_PENDING, 5000u);
        ms(30);
        rep_t r = C(8, (uint8_t) a, P, 0);
        CHECK(r.an == 2u && r.v[1] == 5 && rec_card.state == REC_SAVING, "DROP arg %u in SAVING: answer %u, state %u", a, r.an, rec_card.state);
        if (rec_card.state != REC_SAVING) continue;
        (void) leave(REC_SAVING, 60000u);
        CHECK(rec_card.state == REC_SAVED, "the save goes on after DROP: state %u", rec_card.state);
        block_ok(1, 7, t, 60, 0, 1);
    }
    // three moves in SAVING: PENDING, no failed page counted
    (void) to_pending(60);
    for (uint32_t i = 1; i <= 3u; i++) {
        M.still = 1; (void) leave(REC_PENDING, 5000u); ms(60);
        M.still = 0; (void) leave(REC_SAVING, 5000u);
        CHECK(rec_card.state == REC_PENDING && rec_card.tries == 0u, "move %u in SAVING: state %u, %u failed pages counted", i, rec_card.state, rec_card.tries);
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
                CHECK(r.v[1] == 7 && r.v[6] == -3 && r.v[7] == FREE0 && M.phase == 0u, "FAILED: result %d, %d pages free", r.v[6], r.v[7]);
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
    // a page that fails because it did not land, the area page itself, no block yet: still empty, and the retry saves
    to_pending(5);
    (void) leave(REC_PENDING, 5000u);
    fail_op = ops + 1u; AREA[7] = 0;
    (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_PENDING && Q().v[7] == FREE0, "a torn area page: %d", Q().v[7]);
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_SAVED, "its retry: state %u", rec_card.state);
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
            if (drops) { uint8_t q0 = tqrec.qw; ms(20); CHECK(!tqrec.on && tqrec.qw == q0, "dropped: nothing recorded"); }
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
    CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_DONE) && Q().v[7] == FREE0, "the mailbox in a recording: %04x", tqrec_mbox.answer);
    (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u);
    tqrec_mbox.crc = diag_crc(diag_crc(0xFFFF, AREA + 128, 128u), AREA, 128u); tqrec_mbox.answer = 0; tqrec_mbox.key = TQREC_ERASE_KEY;
    ms(5);
    CHECK(tqrec_mbox.answer == (TQREC_ERASE_ANS | TQREC_ERASE_SAVING), "the mailbox in a self-save: SAVING (%04x)", tqrec_mbox.answer);
    (void) leave(REC_SAVING, 60000u);
    block_ok(1, 6, t, 30, 0, 2);
    CHECK(H(1)->epoch == 2u, "in the new epoch: %u", H(1)->epoch);
}

// ============================================================================================================== T
static uint32_t rnd_s = 1;
static uint32_t rnd(uint32_t n) { rnd_s = rnd_s * 1103515245u + 12345u; return (rnd_s >> 16) % n; }
static const uint8_t *tcard(uint8_t id, uint8_t pre, uint8_t len, uint8_t sig, uint8_t mode, uint16_t level, uint8_t hold, uint8_t arm_t, uint8_t give)
{
    const uint8_t b[16] = { id, 0, 0x2C, 0x01, 1, 0, pre, len, sig, mode, (uint8_t) level, (uint8_t) (level >> 8), hold, arm_t, give, 0 };
    memcpy(P, b, 16);
    return P;
}
static void set_sig(uint32_t id, int32_t x)
{
    switch (id) {
        case 1: ui16_motor_speed_erps = (uint16_t) x; break;
        case 2: ui16_g_duty_cycle = (uint16_t) x; break;
        case 3: ((uint8_t *) motor_isr)[2] = (uint8_t) x; break;
        case 4: ui8_controller_adc_battery_current_target = (uint8_t) x; break;
        case 5: ui16_adc_torque_filtered = (uint16_t) x; break;
        case 6: ui16_adc_pedal_torque_delta = (uint16_t) x; break;
        case 7: ui8_throttle_adc_in = (uint8_t) x; break;
        case 8: ui8_pedal_cadence_RPM = (uint8_t) x; break;
        case 9: ui16_wheel_speed_x10 = (uint16_t) x; break;
        case 10: ui16_battery_voltage_filtered_x1000 = (uint16_t) x; break;
        case 11: ui8_motor_enabled = (uint8_t) x; break;
        case 12: ui8_brake_state = (uint8_t) x; break;
        case 13: lead_trim_obs[2] = (uint16_t) x; break;
        case 14: lead_trim_obs[3] = (uint16_t) x; break;
        case 15: fw_lead_offset_q8_8 = x; break;
        case 16: ui8_m_system_state = (uint8_t) x; break;
        case 17: ui8_duty_cycle_target = (uint8_t) x; break;
        case 18: ui8_riding_mode_parameter = (uint8_t) x; break;
        case 20: ui16_adc_voltage = (uint16_t) x; break;
        case 21: ((uint8_t *) motor_isr)[3] = (uint8_t) x; break;
        default: M.still = (uint8_t) x; break;
    }
}
static int cmp_of(uint32_t c, int32_t x, int32_t l) { return (c == 1u) ? (x > l) : (c == 2u) ? (x < l) : (c == 3u) ? (x != l) : ((x & l) != 0); }

static void t_trigger_rule(void)
{
    // every signal, its width and sign, every comparison, at the level's two sides
    static const uint8_t wide[] = { 1, 2, 5, 6, 9, 10, 13, 14, 15 };
    for (uint32_t id = 1; id <= 19u; id++) {
        uint32_t w = 0, sg = (id >= 13u) && (id <= 15u);
        for (uint32_t i = 0; i < sizeof wide; i++) if (wide[i] == id) w = 1;
        for (uint32_t k = 0; k < 400u; k++) {
            uint32_t c = 1u + rnd(4);
            uint32_t raw = rnd(0x10000), lv = rnd(3) ? raw + rnd(3) - 1u : rnd(0x10000);
            if (id == 19u) { raw &= 1u; lv &= 1u; } else if (!w) { raw &= 0xFFu; lv &= 0xFFu; }
            int32_t x = sg ? (int32_t) (int16_t) raw : (int32_t) raw, l = sg ? (int32_t) (int16_t) lv : (int32_t) (uint16_t) lv;
            for (uint32_t j = 1; j <= 19u; j++) set_sig(j, (int32_t) rnd(0x10000));
            set_sig(id, x);
            rec_trig_set(tcard(1, 0, 5, (uint8_t) id, (uint8_t) c, (uint16_t) lv, 0, 0, 0));
            rec_pass();
            CHECK(rec_trig.on == (cmp_of(c, x, l) ? REC_TRIG_FIRED : REC_TRIG_WAITS), "signal %u %d, comparison %u with %d: on %u", id, x, c, l, rec_trig.on);
        }
    }
    // AND without a common bit: false, a signed signal too (no sign bias in it)
    for (uint32_t id = 1; id <= 18u; id++) {
        set_sig(id, 1);
        rec_trig_set(tcard(1, 0, 5, (uint8_t) id, REC_CMP_AND, 2, 0, 0, 0));
        rec_pass();
        CHECK(rec_trig.on == REC_TRIG_WAITS, "signal %u: 1 AND 2 is true", id);
        set_sig(id, 2);
        rec_pass();
        CHECK(rec_trig.on == REC_TRIG_FIRED, "signal %u: 2 AND 2 is false", id);
        set_sig(id, 0);
    }
    // the arming and the hold: random passes; the rule, in words, over the whole history: it fires at pass f + H for the
    // smallest f that is armed and has the condition at every pass f ... f + H
    static uint8_t cond[6000], still[6000];
    for (uint32_t run = 0; run < 3000u; run++) {
        uint32_t arming = rnd(3), H = (rnd(2) || (arming == 2u)) ? 0u : rnd(60), T = rnd(3), N = T * 20u, n = 1200u, late = rnd(2) ? 0u : rnd(300);
        uint32_t pc = 1u + rnd(80), ps = 1u + rnd(120), want = n, v = rnd(2), sv = rnd(2);
        for (uint32_t i = 0; i < n; i++) {
            if (!rnd(pc)) v ^= 1u;
            if (!rnd(ps)) sv ^= 1u;
            cond[i] = (uint8_t) v; still[i] = (uint8_t) sv;
        }
        (void) late;
        for (uint32_t f = 0; (f < n) && (want == n); f++) {
            uint32_t armed = (arming == 0u), hold = 1;
            if (arming == 1u) {
                armed = (N == 0u);
                for (uint32_t i = 0, m = 0; (i < f) && !armed; i++) { m = cond[i] ? 0u : m + 1u; armed = (m >= N); }
            } else if (arming == 2u) {
                uint32_t m = N ? N : 1u;
                armed = (f >= m);
                for (uint32_t i = 1; armed && (i <= m); i++) if (!still[f - i]) armed = 0;
            }
            for (uint32_t i = f; (i <= f + H) && hold; i++) if ((i >= n) || !cond[i]) hold = 0;
            if (armed && hold) want = f + H;
        }
        rec_trig_set(tcard(1, 0, 5, 8, (uint8_t) (1u | (arming << 3)), 0, (uint8_t) H, (uint8_t) T, 0));
        uint32_t got = n;
        for (uint32_t i = 0; (i < n) && (got == n); i++) {
            ui8_pedal_cadence_RPM = cond[i];
            M.still = still[i];
            tqrec.ms = 7u * i;
            ui32_ms_counter = 5u * i + 3u;
            rec_pass();
            if (rec_trig.on == REC_TRIG_FIRED) got = i;
        }
        CHECK(got == want, "arming %u T %u hold %u: fired at pass %u, not %u", arming, T, H, got, want);
        if ((got == want) && (got < n)) CHECK(rec_trig.at == 7u * (got - H) && rec_trig.at_ms == 5u * (got - H) + 3u, "the instant is the hold's first pass");
    }
}

// a card waiting for the cadence (signal 8 > 0), the condition true from `wait` ms on; then saved
static void triggered(uint8_t pre, uint8_t len, uint32_t wait, uint8_t hold, uint32_t hole_at, uint32_t flags)
{
    fresh();
    now = now / 5u * 5u;                // (a pass in the ring's first ms)
    uint32_t t = now;
    tcard(6, pre, len, 8, 1u | (REC_ARM_AFTER_FALSE << 3), 0, hold, 1, 0);
    rep_t r = C(7, 0, P, 16);
    CHECK(r.an == 0u && r.v[1] == 2 && r.v[4] == 0 && r.v[5] == 300, "ARM with a trigger: answer %u, state %d, the give-up %d", r.an, r.v[1], r.v[5]);
    for (uint32_t i = 0; i < wait; i++) { if (hole_at && (now - t == hole_at)) rec_ring_hole(); ms(1); }
    r = Q();
    CHECK(r.v[1] == 2 && r.v[4] == (int) (wait / 1000u) && r.v[5] == (int) (300u - wait / 1000u), "WAITING %u ms: %d s waited, %d s left", wait, r.v[4], r.v[5]);
    ui8_pedal_cadence_RPM = 60;
    uint32_t d = leave(REC_WAITING, 5000u);
    CHECK(d <= hold * 5u + 6u && rec_card.state == REC_RECORDING, "the trigger: %u ms, state %u", d, rec_card.state);
    uint32_t at = wait + (5u - wait % 5u) % 5u, k = at / 100u, np = (k < pre) ? k : pre, n = np + len;
    if (hole_at > wait) { ms(hole_at - wait); rec_ring_hole(); }
    (void) leave(REC_RECORDING, 60000u);
    uint32_t end = (k + len) * 100u;
    if (end < at + hold * 5u) end = at + hold * 5u;
    CHECK(now - t >= end && now - t <= end + 2u, "RECORDING ends %u ms after the start (the trigger %u)", now - t, at);
    (void) leave(REC_PENDING, 5000u);
    (void) leave(REC_SAVING, 60000u);
    const tqrec_hdr_t *h = H(1);
    CHECK(rec_card.state == REC_SAVED && h->data_len == 28u * n && h->dur == n && h->pre_n == np, "pre %u length %u at %u ms: %u B, dur %u, pre_n %u (want %u, %u)", pre, len, wait, h->data_len, h->dur, h->pre_n, n, np);
    CHECK(h->flags == flags, "flags %02x, not %02x (the loss at %u, the trigger at %u)", h->flags, flags, hole_at, at);
    CHECK(h->trig_ms == t + at && h->trig_sig == 8u && h->trig_mode == 9u && !h->trig_level && h->hold == hold && h->arm_t == 1u, "the header's trigger: ms %u (want %u)", h->trig_ms - t, at);
    uint32_t bad = data_bad(1, t + (k - np) * 100u, n);
    CHECK(!bad, "pre %u length %u at %u ms, hold %u: %u words wrong", pre, len, wait, hold, bad);
}

static void t_trigger(void)
{
    static const struct { uint16_t recipe, p5, pre, len, frames, bytes, pages, seven; } rows[] = {
#include "rec_sizing.inc"
    };
    // a row of a recipe this build's catalogue does not hold (8: level 3, the loop image; this host build is level
    // REC_LEVEL) is answered 7 here; its acceptance by 557 itself: loop_cards.py, through the elf's rec_command
    static const uint8_t held[] = {
#define X(id, name, source, frame, bps, pmin, pmax, nsig) id,
        REC_RECIPES(X)
#undef X
    };
    uint32_t higher = 0;
#define ROW_SEVEN(r) ((r).seven || !memchr(held, (int) (r).recipe, sizeof held))
    for (uint32_t i = 0; i < sizeof rows / sizeof rows[0]; i++)
        for (uint32_t less = 0; less < 2u; less++) {
            uint32_t pg = rows[i].pages;
            if (!rows[i].seven && (pg <= less || pg > 56u)) continue;
            fresh();
            tqrec_a.area = TQREC_VALID;
            if (!rows[i].seven) occupy(pg - less);
            tcard(1, (uint8_t) rows[i].pre, (uint8_t) rows[i].len, 8, 1, 0, 0, 0, 0);
            P[4] = (uint8_t) rows[i].recipe; P[5] = (uint8_t) rows[i].p5;
            uint32_t an = C(7, 0, P, 16).an, want = ROW_SEVEN(rows[i]) ? 7u : (less ? 5u : 0u);
            higher += !rows[i].seven && ROW_SEVEN(rows[i]);
            CHECK(an == want, "the hub's sizing row %u, the pages %u short: answer %u, not %u", i, less, an, want);
        }
    // the model's copy is the catalogue the engine is generated from: its recipes, and its sizing on the hub's rows
    static const struct { uint32_t id, source, frame, bps, pmin, pmax; } cat[] = {
#define X(id, name, source, frame, bps, pmin, pmax, nsig) { id, source, frame, bps, pmin, pmax },
        REC_RECIPES(X)
#undef X
    };
    CHECK(rm_nrecipes == sizeof cat / sizeof cat[0], "the model has %u recipes, the catalogue %u", rm_nrecipes, (unsigned) (sizeof cat / sizeof cat[0]));
    for (uint32_t i = 0; (i < rm_nrecipes) && (i < sizeof cat / sizeof cat[0]); i++)
        CHECK(rm_recipes[i].id == cat[i].id && rm_recipes[i].source == cat[i].source && rm_recipes[i].frame_or_bps == (cat[i].frame ? cat[i].frame : cat[i].bps)
              && rm_recipes[i].pmin == cat[i].pmin && rm_recipes[i].pmax == cat[i].pmax, "the model's recipe %u is not the catalogue's", i);
    for (uint32_t i = 0; i < sizeof rows / sizeof rows[0]; i++)
        for (uint32_t less = 0; less < 2u; less++) {
            rm_t m;
            rm_in_t in = { true, false };
            uint8_t mrp[24], rx[20] = { 7, 0, 1, 6 }, q0[4] = { 0, 0, 0, 6 };
            if (!rows[i].seven && rows[i].pages <= less) continue;
            rm_init(&m, (int16_t) REC_LEVEL, (int16_t) (rows[i].pages - less));
            rm_request(&m, q0, 4, &in, mrp);
            tcard(1, (uint8_t) rows[i].pre, (uint8_t) rows[i].len, 8, 1, 0, 0, 0, 0);
            P[4] = (uint8_t) rows[i].recipe; P[5] = (uint8_t) rows[i].p5;
            memcpy(&rx[4], P, 16);
            rm_request(&m, rx, 20, &in, mrp);
            CHECK(mrp[1] >> 4 == (ROW_SEVEN(rows[i]) ? 7u : (less ? 5u : 0u)), "the model on the hub's sizing row %u, the pages %u short: %u", i, less, mrp[1] >> 4);
        }
#undef ROW_SEVEN
    {
        // only level 3's recipe (8, the loop image's) may be missing from this build's catalogue: a recipe of level 1 or 2
        // that dropped out would be answered 7 too and pass above. The count: each such row at 0 and 1 page short
        uint32_t want = 0;
        for (uint32_t i = 0; i < sizeof rows / sizeof rows[0]; i++) {
            uint32_t in = memchr(held, (int) rows[i].recipe, sizeof held) != NULL;
            CHECK(in || (rows[i].recipe == 8u && REC_LEVEL < 3u), "the hub's sizing row %u: recipe %u is not in this build's catalogue", i, rows[i].recipe);
            want += (!in && !rows[i].seven) ? 2u : 0u;
        }
        CHECK(higher == want && (REC_LEVEL >= 3u || want > 0u), "the rows of a recipe above level %u: %u ARMs, not %u", (unsigned) REC_LEVEL, higher, want);
    }
    printf("rec_card_test: the hub's sizing rows of a recipe above level %u (answered 7 here): %u ARMs\n", (unsigned) REC_LEVEL, (unsigned) higher);
    CHECK(sizeof rows / sizeof rows[0] >= 27u, "the hub's sizing rows");
    // the trigger's parameters: every comparison, arming, end flag and signal
    for (uint32_t x = 0; x < 256u; x++)
        for (uint32_t sig = 0; sig < 256u; sig++) {
            fresh();
            uint32_t c = x & 7u, a = (x >> 3) & 3u, ok = sig ? ((c >= 1u) && (c <= 4u) && (a <= 1u) && !(x >> 5) && (sig <= sig_hi())) : !x;        // (arming 2 with a hold: 7)
            uint32_t an = C(7, 0, tcard(1, 0, 5, (uint8_t) sig, (uint8_t) x, 0x1234, 5, 5, 5), 16).an;
            CHECK(an == (ok ? 0u : 7u), "signal %u, mode %02x: answer %u", sig, x, an);
            if (!an) CHECK(rec_card.state == (sig ? REC_WAITING : REC_RECORDING), "state %u", rec_card.state);
        }
    fresh();
    CHECK(C(7, 0, tcard(1, 5, 0, 8, 1, 0, 0, 0, 0), 16).an == 7u, "time before the trigger alone");
    for (uint32_t pre = 0; pre < 2u; pre++) { fresh(); CHECK(C(7, 0, tcard(1, (uint8_t) pre, 5, 0, 0, 0, 0, 0, 0), 16).an == (pre ? 7u : 0u), "pre %u without a trigger", pre); }
    // whole cards: the trigger at every ms of a record; less pre than asked; round the ring; the hold longer than the window
    for (uint32_t w = 1200; w < 1310u; w++) triggered(10, 15, w, 0, 0, 0);
    triggered(10, 15, 400, 0, 0, TQREC_F_CUT);
    triggered(10, 15, 999, 0, 0, 0);            // (the pass at 1,000 ms)
    triggered(10, 15, 990, 0, 0, TQREC_F_CUT);
    triggered(0, 15, 990, 0, 0, 0);
    triggered(100, 183, 95123, 3, 0, 0);
    triggered(28, 255, 57007, 0, 0, 0);
    for (uint32_t len = 1; len < 15u; len++) for (uint32_t h = 0; h < 256u; h += 51u) triggered(8, (uint8_t) len, 33337, (uint8_t) h, 0, 0);
    triggered(8, 1, 27537, 255, 0, 0);          // (cut back over the ring's start)
    // the record of the trigger's own ms, the last one queued: the pass on a record's last ms
    fresh();
    now = now / 5u * 5u + 1u;
    (void) C(7, 0, tcard(6, 5, 10, 8, 1, 0, 0, 0, 0), 16);
    ms(1195);
    ui8_pedal_cadence_RPM = 1;
    ms(6);
    CHECK(rec_card.state == REC_RECORDING && rec_trig.at == 1200u && rec_card.trig == 11u, "the trigger at the ms %u: record %u", rec_trig.at, rec_card.trig);
    // the header's level; without a trigger its fields are 0, whatever the request's bytes hold
    for (uint32_t on = 0; on < 2u; on++) {
        fresh();
        ui16_motor_speed_erps = 0x0200u;
        tcard(6, 0, 5, on ? 1u : 0u, on ? 1u : 0u, 0x0123, 3, 4, 0);
        (void) C(7, 0, P, 16);
        (void) leave(REC_WAITING, 60000u); (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
        const tqrec_hdr_t *h = H(1);
        CHECK(rec_card.state == REC_SAVED && h->trig_level == (on ? 0x0123u : 0u) && h->hold == (on ? 3u : 0u) && h->arm_t == (on ? 4u : 0u) && h->trig_sig == on && h->trig_mode == on,
              "the header's trigger %u: level %04x, hold %u, arming time %u", on, h->trig_level, h->hold, h->arm_t);
        ui16_motor_speed_erps = 0;
    }
    // what is lost: a page operation long before the window, in it, in its first and its last record
    triggered(10, 15, 20050, 0, 3000, 0);
    triggered(10, 15, 20050, 0, 18700, 0);
    triggered(10, 15, 20050, 0, 19050, TQREC_F_LOST);
    triggered(10, 15, 20050, 0, 19950, TQREC_F_LOST);
    triggered(10, 15, 20050, 0, 21390, TQREC_F_LOST);
    // the main loop away in WAITING: the ms it lost do not move the window
    fresh();
    now = now / 5u * 5u;
    (void) C(7, 0, tcard(6, 5, 10, 8, 1, 0, 0, 0, 0), 16);
    ms(1000);
    for (uint32_t i = 0; i < 400u; i++) { tqrec_tick(0, 0); now++; }
    ms(2000);
    uint32_t at = tqrec.ms;
    CHECK(at < 3100u, "ms were lost (%u)", at);
    ui8_pedal_cadence_RPM = 1;
    ms(6);
    CHECK(rec_card.state == REC_RECORDING && rec_card.trig == (at + 4u) / 100u, "the trigger's record %u, the ms queued %u", rec_card.trig, at);
    (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(H(1)->pre_n == 5u && H(1)->dur == 15u && !H(1)->flags, "a loss before the window: pre_n %u, dur %u, flags %02x", H(1)->pre_n, H(1)->dur, H(1)->flags);
    // the delay, then WAITING: a condition of the delay does not count; the trigger's arming 2, the start card
    fresh();
    now = now / 5u * 5u;
    tcard(6, 10, 15, 11, 1u | (REC_ARM_AFTER_STOP << 3), 0, 0, 10, 0);
    P[1] = 2;
    ui8_motor_enabled = 0;
    (void) C(7, 0, P, 16);
    ms(1000);
    ui8_motor_enabled = 1; ms(100); ui8_motor_enabled = 0;
    (void) leave(REC_DELAY, 5000u);
    CHECK(rec_card.state == REC_WAITING && !tqrec.cnt && !tqrec.n, "the delay's end: WAITING, an empty ring");
    ms(800);
    M.still = 0; ui8_motor_enabled = 1; ms(300);
    CHECK(rec_card.state == REC_WAITING, "a start after 0.8 s of standstill: not armed");
    ui8_motor_enabled = 0; M.still = 1; ms(1100);
    M.still = 0; ui8_motor_enabled = 1; ms(6);
    CHECK(rec_card.state == REC_RECORDING, "a start after 1.1 s: the pass the standstill ends in");
    ui8_motor_enabled = 0;
    // arming 2: with no hold
    for (uint32_t h = 0; h < 256u; h++)
        for (uint32_t c = 1; c <= 4u; c++) {
            fresh();
            uint32_t an = C(7, 0, tcard(6, 10, 15, 11, (uint8_t) (c | (REC_ARM_AFTER_STOP << 3)), 0, (uint8_t) h, 10, 0), 16).an;
            CHECK(an == (h ? 7u : 0u) && rec_card.state == (h ? REC_IDLE : REC_WAITING), "arming 2, hold %u: answer %u", h, an);
        }
    // the give-up: 10 s units, 0 = 30; a hold not finished does not save it; the trigger in the last pass does
    for (uint32_t g = 0; g < 4u; g++) {
        fresh();
        (void) C(7, 0, tcard(6, 10, 15, 8, 1, 0, 0, 0, (uint8_t) g), 16);
        uint32_t d = leave(REC_WAITING, 400000u), q0 = tqrec.qw;
        rep_t r = Q();
        CHECK(d == (g ? g : 30u) * 10000u && r.v[1] == 7 && r.v[6] == -2 && r.v[4] == 0 && r.v[5] == 0, "the give-up %u: %u ms, state %d, result %d", g, d, r.v[1], r.v[6]);
        ui8_pedal_cadence_RPM = 9;
        ms(50);
        CHECK(tqrec.qw == (uint8_t) q0 && !tqrec.on && !rec_trig.on && rec_card.state == REC_FAILED, "nothing runs after it");
    }
    fresh();
    (void) C(7, 0, tcard(6, 10, 15, 8, 1, 0, 200, 0, 1), 16);
    ms(9500); ui8_pedal_cadence_RPM = 9; (void) leave(REC_WAITING, 60000u);
    CHECK(rec_card.state == REC_FAILED, "a hold not finished at the give-up");
    // DROP in WAITING: nothing runs; a trigger after it does nothing
    fresh();
    (void) C(7, 0, tcard(6, 10, 15, 8, 1, 0, 0, 0, 0), 16);
    ms(500);
    CHECK(C(8, 0, P, 0).an == 0u && Q().v[6] == -1 && !rec_trig.on && !tqrec.on, "DROP in WAITING");
    ui8_pedal_cadence_RPM = 9; ms(50);
    CHECK(rec_card.state == REC_IDLE, "dropped");
    // moving is no reason not to wait, nor to fire; the save waits for the stop
    fresh();
    (void) C(7, 0, tcard(6, 10, 15, 8, 1, 0, 0, 0, 0), 16);
    M.still = 0; ms(5000); ui8_pedal_cadence_RPM = 9; ms(5000);
    CHECK(rec_card.state == REC_PENDING, "triggered on the move: PENDING");
}

// ============================================================================================================== F
static const uint8_t sig_wide[] = { 1, 2, 5, 6, 9, 10, 13, 14, 15, 20 };
static uint32_t is_wide(uint32_t id) { for (uint32_t i = 0; i < sizeof sig_wide; i++) if (sig_wide[i] == id) return 1; return 0; }
// the world's signal `id` in the ms t; the trigger's signal (10, the voltage, in no recipe) and the standstill: the test's
static uint32_t sig_val(uint32_t id, uint32_t t)
{
    uint32_t x = (t * 2654435761u) ^ (id * 40503u);
    x = (x ^ (x >> 13)) * 1274126177u;
    x = (x >> 11) & 0xFFFFu;
    return is_wide(id) ? x : (x & 0xFFu);
}
static void signals(void) { for (uint32_t id = 1; id <= 21u; id++) if ((id != 10u) && (id != 19u)) set_sig(id, (int32_t) sig_val(id, now)); }
static const uint8_t drive[] = { 1, 2, 3, 4, 5, 7, 8, 9, 11 }, drive_start[] = { 1, 2, 3, 4, 5, 14, 8, 11, 12 };      // the contract's
static const uint8_t drive_id[] = { 1, 2, 3, 4, 5, 14, 13, 8, 11, 12 }, stop[] = { 1, 2, 20, 14, 13, 21, 11, 12, 4 };   // catalogue 3
// a sampled recipe's signals in frame order, their count and the frame's bytes (the review of 545, F3: 5 and 7 too)
static const uint8_t *rc_ids(uint32_t r, uint32_t *ns, uint32_t *fb)
{
    const uint8_t *ids = (r == 2u) ? drive : (r == 4u) ? drive_start : (r == 5u) ? drive_id : stop;
    *ns = (r == 5u) ? sizeof drive_id : (r == 7u) ? sizeof stop : 9u;
    *fb = 0;
    for (uint32_t j = 0; j < *ns; j++) *fb += 1u + is_wide(ids[j]);
    return ids;
}

// a sampled card: the ring from the ms t on; the trigger (NONE: no trigger) in the pass of the ms t + wait; `away`: the
// main loop stands still that long once RECORDING has begun; a loss at t + hole_at. Saved, and all of it checked
#define NONE 0xFFFFFFFFu
static void sampled(uint8_t recipe, uint8_t period, uint8_t pre, uint8_t len, uint32_t wait, uint8_t hold, uint32_t away, uint32_t hole_at, uint32_t flags)
{
    fresh();
    now = now / 5u * 5u + rnd(5);
    world = 1;
    ui16_battery_voltage_filtered_x1000 = 0;
    uint32_t t = now, tick = 5u * period, npre = pre * 100u / tick, nlen = len * 100u / tick, trig = (wait != NONE);
    tcard(6, pre, len, trig ? 10u : 0u, trig ? 1u : 0u, 100, trig ? hold : 0u, 0, 0);
    P[4] = recipe; P[5] = period;
    uint32_t an = C(7, 0, P, 16).an;
    CHECK(an == 0u && rec_card.state == (trig ? REC_WAITING : REC_RECORDING), "recipe %u period %u pre %u length %u: answer %u", recipe, period, pre, len, an);
    if (an) { world = 0; return; }
    uint32_t s0 = t, at_ms = t;
    while ((s0 % 5u) != 1u) s0++;                                   // the first frame's ms; the k-th: s0 + k * tick
    uint32_t at = 0;
    if (trig) {
        while (now < t + wait) { if (hole_at && (now - t == hole_at)) rec_ring_hole(); ms(1); }
        at_ms = now;
        while (at_ms % 5u) at_ms++;
        ui16_battery_voltage_filtered_x1000 = 200;
        (void) leave(REC_WAITING, 3000u);
        at = (at_ms < s0) ? 0u : (at_ms - s0) / tick + 1u;          // the frames sampled before the trigger's pass
    }
    CHECK(rec_card.state == REC_RECORDING, "recipe %u: RECORDING, state %u", recipe, rec_card.state);
    for (uint32_t i = 0; i < away; i++) systick();
    if (hole_at > wait) { while (now - t < hole_at) ms(1); rec_ring_hole(); }
    (void) leave(REC_RECORDING, 300000u);
    uint32_t first = (at > npre) ? at - npre : 0u, n = at + nlen - first;
    uint32_t done = s0 + (at + nlen - 1u) * tick;                   // the last frame's ms
    if (!away && (hold * 5u < nlen * tick)) CHECK(now >= done + 1u && now <= done + 2u, "recipe %u period %u: recorded until %u, its last frame at %u", recipe, period, now - t, done - t);
    world = 0;
    (void) leave(REC_PENDING, 5000u);
    (void) leave(REC_SAVING, 60000u);
    const tqrec_hdr_t *h = H(1);
    uint32_t ns, fb;
    const uint8_t *d = (const uint8_t *) h + 64, *ids = rc_ids(recipe, &ns, &fb);
    CHECK(rec_card.state == REC_SAVED && h->form == 3u && h->recipe == recipe && !h->source && h->frame == fb && h->period == period && h->nsig == ns, "recipe %u: state %u, source %u, frame %u, period %u, nsig %u", recipe, rec_card.state, h->source, h->frame, h->period, h->nsig);
    for (uint32_t i = 0; i < 16u; i++) CHECK(h->sig[i] == ((i < ns) ? ids[i] : 0u), "recipe %u: sig[%u] = %u", recipe, i, h->sig[i]);
    CHECK(h->data_len == fb * n && h->pre_n == at - first && h->dur == n * tick / 100u, "recipe %u period %u pre %u length %u at %u: %u B (want %u), pre_n %u (want %u), dur %u", recipe, period, pre, len, wait, h->data_len, fb * n, h->pre_n, at - first, h->dur);
    CHECK(h->flags == flags, "recipe %u period %u: flags %02x, not %02x", recipe, period, h->flags, flags);
    CHECK((h->trig_ms >= at_ms) && (h->trig_ms <= at_ms + (trig ? 0u : 1u)), "recipe %u: trig_ms %u, not %u", recipe, h->trig_ms - t, at_ms - t);
    CHECK(h->trig_sig == (trig ? 10u : 0u) && h->trig_mode == trig && h->trig_level == (trig ? 100u : 0u) && h->hold == (trig ? hold : 0u), "recipe %u: the header's trigger", recipe);
    CHECK(diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, 62), d, h->data_len) == h->crc, "recipe %u: the block's crc", recipe);
    if (h->data_len != fb * n) return;
    uint32_t bad = 0;
    for (uint32_t k = 0; k < n; k++) {
        uint32_t fm = s0 + (first + k) * tick;
        for (uint32_t j = 0; j < ns; j++) {
            uint32_t x = sig_val(ids[j], fm), got = *d++;
            if (is_wide(ids[j])) got |= (uint32_t) *d++ << 8;
            if (got != x) bad++;
        }
    }
    CHECK(!bad, "recipe %u period %u pre %u length %u at %u: %u values wrong", recipe, period, pre, len, wait, bad);
}

static void t_frames(void)
{
    for (uint32_t rc = 2; rc <= 4u; rc += 2u) {
        uint8_t c = (uint8_t) rc;
        // no trigger: every period
        for (uint32_t p = 1; p < 256u; p++) sampled(c, (uint8_t) p, 0, (p < 3u) ? 20u : 60u, NONE, 0, 0, 0, 0);
        // the trigger in every ms of some frames; none, some, all of the time before it
        for (uint32_t w = 1; w < 60u; w++) sampled(c, 1, 5, 10, w, 0, 0, 0, TQREC_F_CUT);
        for (uint32_t w = 505; w < 560u; w++) sampled(c, 3, 5, 10, w, 0, 0, 0, 0);
        sampled(c, 1, 0, 10, 333, 0, 0, 0, 0);
        // the ring full to its last whole frame (610 of 13 B, 7,930 of 7,936), round and round; one frame more: refused
        sampled(c, 2, 20, 41, 20000, 0, 0, 0, 0);
        sampled(c, 2, 0, 61, NONE, 0, 0, 0, 0);
        sampled(c, 1, 10, 20, 45003, 0, 0, 0, 0);
        fresh(); tcard(6, 20, 42, 10, 1, 100, 0, 0, 0); P[4] = c; P[5] = 2;
        CHECK(C(7, 0, P, 16).an == 7u, "620 frames: 7");
        // a length that makes no frame: 0.1 s of frames a 105 ms, alone and with time before it; a 100 ms: one
        for (uint32_t i = 0; i < 4u; i++) {
            fresh(); tcard(6, (i & 1u) ? 20 : 0, 1, 10, 1, 100, 0, 0, 0); P[4] = c; P[5] = (i & 2u) ? 20 : 21;
            CHECK(C(7, 0, P, 16).an == ((i & 2u) ? 0u : 7u), "no frame in the length (%u)", i);
        }
        // a hold, shorter and longer than the window
        sampled(c, 1, 5, 10, 7001, 20, 0, 0, 0);
        sampled(c, 1, 5, 3, 7001, 255, 0, 0, 0);
        sampled(c, 1, 5, 3, 33333, 255, 0, 0, 0);       // (cut back over the ring's start)
        // the main loop away while the card records: the window ends by itself
        sampled(c, 1, 5, 10, 3000, 0, 20000, 0, 0);
        sampled(c, 2, 20, 41, 20000, 0, 60000, 0, 0);
        // a page operation (SysTick away): before the window, in it
        sampled(c, 1, 10, 15, 20050, 0, 0, 3000, 0);
        sampled(c, 1, 10, 15, 20050, 0, 0, 19900, TQREC_F_LOST);
        sampled(c, 1, 10, 15, 20050, 0, 0, 21000, TQREC_F_LOST);
        for (uint32_t i = 0; i < 300u; i++) {           // at random
            uint32_t p = 1u + rnd(9), all = 1u + rnd(30u * p), pre = rnd(all), len = all - pre;
            if (len > 255u || pre > 255u || (pre * 100u / (5u * p) + len * 100u / (5u * p)) > 610u || !(len * 100u / (5u * p))) continue;
            sampled(c, (uint8_t) p, (uint8_t) pre, (uint8_t) len, pre * 100u + 60u + rnd(9000), (uint8_t) rnd(30), 0, 0, 0);
        }
    }
    // catalogue 3's DRIVE-ID (15 B) and STOP (14 B, signals 20 and 21): every value of every frame, as for 2 and 4 (the
    // review of 545, F3: until now their sizes and cycles alone were tested)
    for (uint32_t rc = 5; rc <= 7u; rc += 2u) {
        uint8_t c = (uint8_t) rc;
        for (uint32_t p = 1; p < 12u; p++) sampled(c, (uint8_t) p, 0, (p < 3u) ? 20u : 60u, NONE, 0, 0, 0, 0);
        for (uint32_t w = 1; w < 30u; w++) sampled(c, 1, 5, 10, w, 0, 0, 0, TQREC_F_CUT);
        for (uint32_t w = 505; w < 515u; w++) sampled(c, 3, 5, 10, w, 0, 0, 0, 0);
        sampled(c, 2, 10, 40, 20000, 0, 0, 0, 0);       // (500 frames of 10 ms; the ring holds 529 of 15 B, 566 of 14)
        fresh(); tcard(6, 20, 41, 10, 1, 100, 0, 0, 0); P[4] = c; P[5] = 2;
        CHECK(C(7, 0, P, 16).an == 7u, "recipe %u: 610 frames: 7", rc);
        sampled(c, 1, 10, 15, 20050, 0, 0, 19900, TQREC_F_LOST);
    }
    // STROKES after a sampled card, and a sampled one after STROKES: nothing of the other
    sampled(2, 1, 5, 10, 3000, 0, 0, 0, 0);
    (void) leave(REC_SAVED, 60000u);
    uint32_t t = now, pg = nxt();
    (void) arm(3, 0, 12);
    (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    block_ok(pg, 3, t, 12, 0, 2);
    CHECK(!H(pg)->sig[0] && !H(pg)->sig[8], "STROKES: no signal of the card before");
    // the sampled card's time left, its DROP
    fresh();
    card(6, 0, 20); P[4] = 2; P[5] = 1;
    (void) C(7, 0, P, 16);
    ms(700);
    CHECK(Q().v[1] == 3 && Q().v[4] == 2 && C(8, 0, P, 0).an == 0u && !tqrec.on, "a sampled card dropped");
    uint32_t c0 = tqrec.cnt;
    ms(50);
    CHECK(tqrec.cnt == c0, "and nothing more sampled");
}

// ============================================================================================================== M
static void t_model(void)
{
    uint32_t seen[8] = { 0 }, asked = 0, dels = 0, moved = 0, rows = 0, holes = 0;
    for (uint32_t run = 0; run < 60u; run++) {
        rm_t m;
        rm_in_t in = { true, false };
        uint8_t mrp[24];
        rnd_s = 1000u + run;
        fresh();
        rm_init(&m, (int16_t) REC_LEVEL, FREE0);
        rm_g2(&m);
        m.session = 0x1234;
        uint8_t q0[4] = { 0, 0, seq, 6 };
        rm_request(&m, q0, 4, &in, mrp);
        uint32_t off = 0;
        for (uint32_t step = 0; step < 400u; step++) {
            // the motor's SAVING and the model's take different times, so do the ms a command falls into: a command only where both agree
            uint32_t n = 5u * (1u + rnd(60));
            if (rnd(12) == 0u) n = 5000u + 5u * rnd(1500);
            for (uint32_t t = 0; t < n; t += 5u) { ms(5); rm_pass(&m, &in); }
            if (m.state != rec_card.state) { if (++off > 12u) { CHECK(0, "run %u: the model in %u, the motor in %u", run, m.state, rec_card.state); break; } continue; }
            // a delete's end, too: a pass of it already done in the motor alone is not one the bike's moving can stop
            if (!m.del_ms != !rec_deleting() || (rec_deleting() && tqrec_a.del_n)) { if (++off > 12u) { CHECK(0, "run %u: a delete, the model's %u ms, the motor's page %u", run, m.del_ms, rec_deleting()); break; } continue; }
            off = 0;
            if (m.cut && m.nblk && (m.nblk == rec_blocks()) && (m.blk[m.nblk - 1u].index == rec_nth(0)->index)) {      // its pages and place, and how long
                rm_block_t *b = &m.blk[m.nblk - 1u];
                b->pages = (uint8_t) rec_pages(rec_nth(0)->data_len);
                b->at = (uint8_t) (((uintptr_t) rec_nth(0) - (uintptr_t) H(0)) / 256u);
                b->dur = rec_nth(0)->dur;
            }
            if (m.cut && (m.state != 4u) && (m.state != 5u) && (m.free >= 0)) { CHECK((int) rec_free() >= m.free, "a cut window takes no more pages"); m.free = (int16_t) rec_free(); }   // (the model saves the pre it did not have)
            uint8_t rx[24] = { 0, 0, seq, 6 };
            uint32_t k = rnd(10), len = 4, hit = 0;
            uint32_t old_crc = 0;
            rm_block_t old = { 0 };
            if (k < 2u) {
                rx[0] = 7; rx[2] = ++seq; len = 20;
                memcpy(&rx[4], card((uint8_t) (1u + rnd(250)), (uint8_t) rnd(5), (uint8_t) (1u + rnd(40))), 16);
                if (rnd(8) == 0u) rx[4 + 9] = (uint8_t) (1u + rnd(255));        // a trigger's mode with no trigger
                else if (rnd(2)) {                                              // a trigger: the cadence > 0
                    rx[4 + 8] = 8; rx[4 + 9] = (uint8_t) (1u | (rnd(3) << 3));
                    rx[4 + 6] = (uint8_t) rnd(40); rx[4 + 13] = (uint8_t) rnd(4); rx[4 + 14] = (uint8_t) (1u + rnd(2));
                    rx[4 + 12] = (uint8_t) (((rx[4 + 9] >> 3 == REC_ARM_AFTER_STOP) && rnd(4)) ? 0u : rnd(30));
                }
                if (rnd(8) == 0u) len = 4u + rnd(16);
            } else if (k == 2u) { rx[0] = 8; rx[1] = (uint8_t) rnd(3); rx[2] = ++seq; }
            else if (k == 3u) { in.still = !in.still; M.still = in.still; }
            else if (k == 5u) { in.cond = !in.cond; ui8_pedal_cadence_RPM = in.cond; }
            else if ((k >= 6u) && m.nblk) {                                     // DELETE: one of them, a part of its identity wrong, a wrong length
                uint32_t n7 = rnd(m.nblk), wrong = rnd(16);
                const tqrec_hdr_t *h = rec_nth(n7);
                if (h) {
                    old = m.blk[m.nblk - 1u - n7];
                    old_crc = h->crc;
                    const uint8_t b[5] = { (uint8_t) h->session, (uint8_t) (h->session >> 8), h->index, (uint8_t) h->crc, (uint8_t) (h->crc >> 8) };
                    rx[0] = 9; rx[2] = ++seq; len = 9;
                    memcpy(&rx[4], b, 5);
                    if (wrong < 5u) rx[4u + wrong] ^= (uint8_t) (1u << rnd(8));
                    else if (wrong == 5u) len = 4u + rnd(5);
                    else if (wrong == 6u) rx[1] = (uint8_t) (1u + rnd(255));
                    else hit = 1;
                }
            }
            else if ((k == 4u) && !rnd(4)) { rx[0] = 4; rx[1] = rnd(2) ? 2u : 0u; rx[2] = ++seq; }
            rep_t r = frame(rx, len);
            if ((rx[0] == 4u) && !rx[1] && !r.an) wire_ms = 600;
            if (rx[0] == 9u) {               // (the model's crc is its own: the motor's difference kept)
                uint32_t x = (rx[7] | (uint32_t) rx[8] << 8) ^ old_crc ^ old.crc;
                rx[7] = (uint8_t) x; rx[8] = (uint8_t) (x >> 8);
            }
            rm_request(&m, rx, (uint8_t) len, &in, mrp);
            asked++;
            if ((rx[0] == 9u) && !r.an) { dels++; CHECK(hit, "a DELETE with a wrong part is accepted"); }
            seen[rec_card.state & 7u]++;
            CHECK(r.an == mrp[1] >> 4, "run %u step %u: cmd %u arg %u in state %u: the motor answers %u, the model %u", run, step, rx[0], rx[1], rec_card.state, r.an, mrp[1] >> 4);
            for (uint32_t i = 0; i < 9u; i++) {
                int x = (int16_t) (uint16_t) (mrp[4u + 2u * i] | (mrp[5u + 2u * i] << 8));
                if (((i == 4u) || (i == 5u)) && (abs(x - r.v[i]) <= 1)) continue;             // seconds: a pass's difference
                CHECK(x == r.v[i], "run %u step %u: page 6 v%u in state %u: the motor %d, the model %d", run, step, i, rec_card.state, r.v[i], x);
            }
            if ((rx[0] == 9u) && !r.an) {            // a command before the delete's first pass: a DELETE again, a DROP (no SAVE: main.c runs
                                                     // diag_task behind the frame in the same pass, so none is read here on the bike)
                static const uint8_t cmds[2] = { 9, 8 };
                rx[0] = cmds[rnd(2)]; rx[2] = ++seq; len = (rx[0] == 9u) ? 9u : 4u;
                uint32_t an = frame(rx, len).an;
                rm_request(&m, rx, (uint8_t) len, &in, mrp);
                CHECK(an == mrp[1] >> 4, "run %u step %u: cmd %u in a delete: the motor answers %u, the model %u", run, step, rx[0], an, mrp[1] >> 4);
                rx[0] = 9u;
            }
            if ((rx[0] == 9u) && !r.an && !rnd(6)) { in.still = !in.still; M.still = in.still; moved++; }        // the bike moves before the page
            // page 7, every row and one past the last, while page 6 does not say "saving" (but v3 and v7: the model's recipe and crc are its own)
            if (r.v[2] & 4) continue;
            for (uint32_t n7 = 0; n7 <= m.nblk; n7++) {
                int16_t w[10];
                rep_t r7 = Q7((uint8_t) n7);
                rm_page7(&m, (uint8_t) n7, w);
                for (uint32_t i = 0; i < 10u; i++)
                    if ((i != 3u) && (i != 7u)) CHECK(w[i] == r7.v[i], "run %u step %u: page 7, row %u, v%u: the motor %d, the model %d", run, step, n7, i, r7.v[i], w[i]);
                rows++;
            }
            if (rec_free() + 1u < TQREC_AREA_PAGES) { uint32_t sum = 0; for (uint32_t n7 = 0; n7 < m.nblk; n7++) sum += rec_pages(rec_nth(n7)->data_len); if (sum + rec_free() < 56u) holes++; }
        }
    }
    printf("rec_card_test: %u requests in lockstep with the model; in states 0-7: %u %u %u %u %u %u %u %u\n", asked, seen[0], seen[1], seen[2], seen[3], seen[4], seen[5], seen[6], seen[7]);
    printf("rec_card_test: %u deletes (the bike moved at %u), %u rows of page 7, %u times with a hole\n", dels, moved, rows, holes);
    CHECK(dels > 300u && moved > 40u && rows > 5000u && holes > 300u, "the lockstep runs meet the deletes");
    CHECK(seen[0] && seen[1] && seen[2] && seen[3] && seen[4] && seen[6], "the lockstep runs meet the states");
}

// a sampled block for rec_decode_test.py: the ring gone round, the trigger in the pass at 20,050 ms
static int dump(uint8_t recipe, const char *fn)
{
    sampled(recipe, 1, 5, 10, 20050, 0, 0, 0, 0);
    FILE *f = fopen(fn, "wb");
    if (!f || (fwrite(diag_host_flash, 1, sizeof diag_host_flash, f) != sizeof diag_host_flash)) { printf("cannot write %s\n", fn); return 2; }
    fclose(f);
    return 0;
}

// ============================================================================================================== L
static rep_t D(uint16_t session, uint8_t index, uint16_t crc)
{
    const uint8_t b[5] = { (uint8_t) session, (uint8_t) (session >> 8), index, (uint8_t) crc, (uint8_t) (crc >> 8) };
    return C(9, 0, b, 5);
}
static rep_t DP(uint32_t p) { return D(H(p)->session, H(p)->index, H(p)->crc); }

static void t_list(void)
{
    fresh();
    rep_t r = Q7(0);
    for (uint32_t i = 0; i < 9u; i++) CHECK(!r.v[i], "an empty area: page 7 v%u %d", i, r.v[i]);
    CHECK(r.v[9] == FREE0, "an empty area: %d pages free", r.v[9]);
    whole_card(5, 0, 20);               // 3 pages
    whole_card(250, 0, 1);              // 1
    whole_card(7, 0, 40);               // 5
    (void) leave(REC_SAVED, 6000u);
    uint32_t pg[3] = { 5, 4, 1 };
    for (uint32_t n = 0; n < 256u; n++) {
        r = Q7((uint8_t) n);
        CHECK(r.v[8] == 3 && r.v[9] == FREE0 - 9, "page 7, block %u: %d blocks, %d free", n, r.v[8], r.v[9]);
        if (n >= 3u) { for (uint32_t i = 0; i < 8u; i++) CHECK(!r.v[i], "past the list (%u): v%u %d", n, i, r.v[i]); continue; }
        const tqrec_hdr_t *h = H(pg[n]);
        CHECK(r.v[0] == 0x1234 && r.v[1] == (int) (3u - n) && r.v[2] == h->card && h->card == ((n == 0u) ? 7u : (n == 1u) ? 250u : 5u) && r.v[3] == 1, "block %u: session %d index %d card %d recipe %d", n, r.v[0], r.v[1], r.v[2], r.v[3]);
        CHECK(r.v[4] == ((n == 0u) ? 5 : (n == 1u) ? 1 : 3) && r.v[5] == h->dur && h->dur && (uint16_t) r.v[6] == h->minutes && (uint16_t) r.v[7] == h->crc, "block %u: %d pages, dur %d, minutes %d, crc %04x", n, r.v[4], r.v[5], r.v[6], (uint16_t) r.v[7]);
    }
    // every length but 5; each part of the identity
    for (uint32_t n = 0; n <= 16u; n++) if (n != 5u) CHECK(C(9, 0, P, n).an == 4u, "DELETE of %u parameter bytes: 4", n);
    for (uint32_t n = 1; n < 256u; n++) CHECK(C(9, n, P, 5).an == 4u, "DELETE with an arg: 4");
    const tqrec_hdr_t *h = H(4);
    CHECK(D(h->session ^ 1u, h->index, h->crc).an == 9u && D(h->session, (uint8_t) (h->index + 7u), h->crc).an == 9u && D(h->session, h->index, h->crc ^ 0x100u).an == 9u && !rec_deleting(), "no such block: 9");
    // the refusals' order: a card in flight, a Save, not still, no such block
    for (uint32_t c = 0; c < 16u; c++) {
        rec_card.state = (c & 1u) ? REC_WAITING : REC_IDLE;
        M.phase = (c & 2u) ? 1u : 0u;
        M.still = (c & 4u) ? 0u : 1u;
        r = D(0x1234u, (c & 8u) ? 99u : 2u, h->crc);
        CHECK(r.an == ((c & 1u) ? 8u : (c & 2u) ? 2u : (c & 4u) ? 1u : (c & 8u) ? 9u : 0u), "DELETE, reasons %x: %u", c, r.an);
        tqrec_a.del = 0;
    }
    M.phase = 0; M.still = 1;
    for (uint32_t s = 0; s < 8u; s++) {
        rec_card.state = (uint8_t) s;
        CHECK(DP(4).an == (((s >= 1u) && (s <= 5u)) ? 8u : 0u), "DELETE in state %u", s);
        tqrec_a.del = 0;
    }
    rec_card.state = REC_IDLE;
    // accepted: busy at once, "saving" while it runs; the other Saves out; done: the list without it
    ms(200);
    uint32_t o0 = ops, busy = 0, on = 0;
    CHECK(DP(4).an == 0u && ops == o0 && (Q().v[2] & 4), "accepted, nothing erased yet: saving");
    CHECK(DP(1).an == 2u && arm(3, 0, 5).an == 2u && rec_card.state == REC_IDLE, "a DELETE and an ARM at once: 2");
    uint32_t dl = rec_deleting();
    CHECK(dl == 4u && C(8, 0, P, 0).an == 0u && C(8, 1, P, 0).an == 0u && rec_deleting() == dl, "a DROP in a delete: 0, the delete goes on");
    for (uint32_t i = 0; rec_deleting() && i < 1000u; i++) {
        uint32_t re = reached;
        systick();
        M.now = now;
        gap_bytes = 0;
        (void) new_task(&M);
        on += reached - re;
        if (!rec_deleting()) break;
        CHECK((Q().v[2] & 4) && DP(1).an == 2u && arm(3, 0, 5).an == 2u && C(4, 0, P, 0).an == 2u, "while it runs: saving, 2, 2, 2");
        busy++;
    }
    CHECK(busy && !on && ops == o0 + 1u && rec_card.state == REC_IDLE && !wire_ms, "one page, %u passes", busy);
    ms(2);
    CHECK(!(Q().v[2] & 4) && Q7(0).v[8] == 2 && Q7(0).v[2] == 7 && Q7(1).v[2] == 5 && Q7(0).v[9] == FREE0 - 9 && Q().v[7] == FREE0 - 9 && H(4)->magic == 0xFFFFFFFFu, "gone");
    // the bike moves before the page: nothing
    CHECK(DP(5).an == 0u, "accepted");
    M.still = 0;
    ms(50);
    M.still = 1;
    CHECK(!rec_deleting() && ops == o0 + 1u && Q7(0).v[8] == 2, "the bike moved: the block stays");
    // a card's SAVED time goes on round a delete; the next card into the hole
    whole_card(9, 0, 1);
    CHECK(H(4)->card == 9u, "the next one-page block goes into the hole");
    rec_card.state = REC_SAVED; rec_card.t0 = now;
    CHECK(DP(4).an == 0u, "DELETE in SAVED");
    ms(6000);
    CHECK(rec_card.state == REC_IDLE && Q7(0).v[8] == 2, "SAVED ended, the block gone");
    // the room an ARM is asked against is the longest run: FREE0 - 9 free behind; now 12 and the rest round a block
    occupy(0);
    tqrec_a.area = TQREC_VALID;
    memset(tqrec_a.at, 0, sizeof tqrec_a.at);
    ((tqrec_hdr_t *) (void *) &AREA[256 * 13])->data_len = 33u * 256u - TQREC_HDR;
    tqrec_a.at[0] = 1u << 13;           // 12 pages free, 33 covered, 11 free
    CHECK(Q().v[7] == 12 && Q7(0).v[9] == 12 && arm(9, 2, 100).an == 0u && C(8, 0, P, 0).an == 0u && arm(9, 2, 110).an == 5u, "23 pages free, 12 in one run: 12 fit, 13 do not");
    tqrec_a.area = TQREC_NOT_READY;
    CHECK(Q7(0).v[9] == -1 && Q().v[7] == -1, "not ready: -1 free");
}

// ============================================================================================================== PWM
// recipe 6, PWM-RAW (contract section 9.2; rec_pwm.h)
static void pw_rec_of(uint32_t c, uint32_t w[2])       // the record of cycle c, as ISR0 packs it
{
    uint32_t d = pw_duty(c);
    w[0] = ((c % 6u + 1u) << 12) | ((d & 0x80u) << 8) | ((c & 1u) << 28) | ((d & 0x70u) << 25) | pw_i(c, 0) | (pw_i(c, 1) << 16);
    w[1] = ((d & 0x0Fu) << 12) | (pw_angle(c) << 16) | pw_i(c, 2);
}
// window k of data d (2,080 B): its 256 records the cycles c0 ... c0 + 255 in order; returns the bad ones
static uint32_t pw_win_bad(const uint8_t *d, uint32_t c0)
{
    uint32_t bad = 0, w[2], r[2];
    for (uint32_t i = 0; i < PW_N; i++) {
        memcpy(r, d + PW_EVT + i * PW_REC, 8);
        pw_rec_of(c0 + i, w);
        if ((r[0] != w[0]) || (r[1] != w[1])) bad++;
    }
    return bad;
}
static const uint8_t *pwcard(uint8_t period, uint8_t pre, uint8_t len, uint8_t sig, uint8_t mode, uint16_t level)
{
    const uint8_t *p = tcard(19, pre, len, sig, mode, level, 0, 0, 3);
    P[4] = 6; P[5] = period;
    return p;
}
static rep_t pwarm(uint8_t period, uint8_t pre, uint8_t len, uint8_t sig, uint8_t mode, uint16_t level)
{
    return C(REC_CMD_ARM, 0, pwcard(period, pre, len, sig, mode, level), 16);
}
// a saved PWM-RAW block at page p, n windows, the first fire at the cycle f0 (the second at f1), the first fire's ms
static void pw_block_ok(uint32_t p, uint32_t n, uint32_t f0, uint32_t f1, uint32_t ms0, uint8_t flags)
{
    const tqrec_hdr_t *h = H(p);
    const uint8_t *d = (const uint8_t *) h + 64;
    CHECK(h->magic == TQREC_BLOCK_MAGIC && h->recipe == 6u && h->source == 3u && h->frame == 8u && !h->period && !h->nsig
          && h->pre_n == 129u && h->dur == n && h->card == 19u, "PWM: the header: recipe %u source %u frame %u period %u nsig %u pre_n %u dur %u",
          h->recipe, h->source, h->frame, h->period, h->nsig, h->pre_n, h->dur);
    if (h->data_len != n * PW_WIN) { CHECK(0, "PWM: %u B, want %u windows", h->data_len, n); return; }
    CHECK(rec_pages(h->data_len) == (n == 2u ? 17u : 9u), "PWM: %u pages", rec_pages(h->data_len));
    CHECK(h->flags == flags && h->trig_ms == ms0 && h->trig_sig == 1u, "PWM: flags %02x (want %02x), trig_ms %u (want %u)", h->flags, flags, h->trig_ms, ms0);
    CHECK(diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, 62), d, h->data_len) == h->crc, "PWM: the block's crc");
    for (uint32_t k = 0; k < n; k++) {
        const pw_evt_t *e = (const pw_evt_t *) (const void *) (d + k * PW_WIN);
        uint32_t f = k ? f1 : f0, bad = pw_win_bad(d + k * PW_WIN, f - 130u);     // 129 records before the pass, 127 after
        CHECK(!bad, "PWM: window %u: %u of 256 records not the cycles %u ... %u", k, bad, f - 130u, f + 125u);
        uint32_t at = ms0 + (uint16_t) (e->ms - (uint16_t) ms0);        // the fire's whole ms (the first: the header's)
        CHECK(e->window == k && e->erps == 300u && e->bias_u == 2041u && e->bias_v == 2042u && e->bias_w == 2043u && e->cordic == 128u
              && e->level == 77u && e->id_mean == -12 && e->iq_mean == 345 && e->iq_prev == 345 && e->seq == 0x0008u && e->vbus == 577u
              && (k || (at == ms0)) && !(at % 5u) && (!k || (at >= ms0 + 20u)),
              "PWM: window %u's state: erps %u bias %u %u %u cordic %u level %u id %d iq %d prev %d seq %u vbus %u ms %u", k, e->erps, e->bias_u, e->bias_v,
              e->bias_w, e->cordic, e->level, e->id_mean, e->iq_mean, e->iq_prev, e->seq, e->vbus, e->ms);
        CHECK(e->lead == pw_lead(at - 5u) && e->lead_next == pw_lead(at), "PWM: window %u's leads %04x %04x, want the pass before's %04x and "
              "the fire's own pass's %04x", k, e->lead, e->lead_next, pw_lead(at - 5u), pw_lead(at));
    }
    if (n == 2u) CHECK(f1 - f0 >= 20u * 19u, "PWM: the second fire %u cycles after the first", f1 - f0);
}
static void pw_world(uint16_t erps)
{
    motor_isr[3] = 2041u; motor_isr[4] = 2042u; motor_isr[5] = 2043u; ((uint8_t *) motor_isr)[0] = 128u;
    pw_host_level = 77u; lead_trim_obs[0] = 8u; lead_trim_obs[1] = 9u; lead_trim_obs[2] = (uint16_t) -12; lead_trim_obs[3] = 345u;
    ui16_motor_speed_erps = erps;
    ui16_adc_voltage = 577u;
}
static void t_pwm(void)
{
    // ARM's rules: P5 0, P6 0, a trigger; room for 17 pages
    fresh(); pw_world(0);
    CHECK(pwarm(1, 0, 10, 1, 1, 200).an == REC_ANS_PARAM, "PWM: P5 1 is not refused");
    CHECK(pwarm(0, 1, 10, 1, 1, 200).an == REC_ANS_PARAM, "PWM: P6 1 is not refused");
    CHECK(pwarm(0, 0, 10, 0, 0, 0).an == REC_ANS_PARAM, "PWM: no trigger is not refused");
    CHECK(!pw_on && (tqrec.on == REC_RING_OFF), "PWM: a refused ARM started the ring");
    tqrec_a.area = TQREC_VALID; occupy(16u);
    CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_FULL, "PWM: 16 free pages are not refused");
    fresh(); pw_world(0); occupy(17u);
    CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_OK, "PWM: 17 free pages are refused");
    (void) C(REC_CMD_DROP, 0, 0, 0);
    CHECK(!pw_on && rec_card.state == REC_IDLE, "PWM: the drop left the ring on (%u) or the card in %u", pw_on, rec_card.state);

    // two windows: erps over 200 at once; the trigger only after ring 0 is whole (14 ms), the second 20 ms after the first
    fresh(); pw_world(300); pw_nf = 0;
    memset(tqrec_ring, 0x5A, TQREC_RING_BYTES);    // an earlier card's bytes: what the card does not write must not show
    uint32_t t0 = now;
    CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_OK, "PWM: the ARM is refused");
    CHECK(pw_on && rec_card.state == REC_WAITING, "PWM: the ring does not run, state %u", rec_card.state);
    (void) leave(REC_WAITING, 1000u);
    uint32_t ms0 = rec_trig.at_ms;
    CHECK(rec_card.state == REC_RECORDING && ms0 - t0 >= PW_FILL_MS && ms0 - t0 <= PW_FILL_MS + 6u, "PWM: the first fire %u ms after the ARM", ms0 - t0);
    (void) leave(REC_RECORDING, 2000u);
    CHECK(rec_card.state == REC_PENDING && !pw_on && pw_nf == 2u, "PWM: state %u after RECORDING, ring %u, fires %u", rec_card.state, pw_on, pw_nf);
    CHECK(now - ms0 < 60u, "PWM: RECORDING took %u ms (the second window ends it)", now - ms0);
    {   // no ring runs after the second window (contract 9.2): the ring's bytes past the PWM state never written
        uint32_t w = 0;
        for (uint32_t i = PW_STATE_AT + sizeof(pw_t); i < TQREC_RING_BYTES; i++) w += tqrec_ring[i] != 0x5Au;
        CHECK(!w, "PWM: %u bytes past the PWM state written (a third ring)", w);
    }
    uint32_t f0 = pw_fires[0], f1 = pw_fires[1];
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_SAVED, "PWM: not saved: state %u result %d", rec_card.state, rec_card.result);
    pw_block_ok(1, 2, f0, f1, ms0, 0);
    // no ISR write after the card: the ring's bytes stay
    uint8_t keep[64]; memcpy(keep, tqrec_ring, sizeof keep); ms(50);
    CHECK(!memcmp(keep, tqrec_ring, sizeof keep) && !pw_on, "PWM: the ring was written after the card");

    // one window: the speed falls after the first fire, the length (0.3 s) ends it
    fresh(); pw_world(300); pw_nf = 0;
    CHECK(pwarm(0, 0, 3, 1, 1, 200).an == REC_ANS_OK, "PWM: the ARM is refused");
    (void) leave(REC_WAITING, 1000u);
    ms0 = rec_trig.at_ms; ui16_motor_speed_erps = 100u;
    uint32_t n = leave(REC_RECORDING, 2000u);
    ui16_motor_speed_erps = 300u;
    CHECK(rec_card.state == REC_PENDING && pw_nf == 1u && n >= 295u && n <= 305u, "PWM: one window: state %u, fires %u, %u ms", rec_card.state, pw_nf, n);
    f0 = pw_fires[0];
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    pw_block_ok(1, 1, f0, 0, ms0, 0);
    // (the fire's state: the speed as the fire saw it; the world's erps 300 again for the check above)

    // the length (0.1 s) runs out while the second window's freeze is still coming (its fire about 95 ms after the
    // first, the freeze 127 records = 6.7 ms later): RECORDING waits for it, and the block has both windows
    fresh(); pw_world(300); pw_nf = 0;
    CHECK(pwarm(0, 0, 1, 1, 1, 200).an == REC_ANS_OK, "PWM: the ARM is refused");
    (void) leave(REC_WAITING, 1000u);
    ms0 = rec_trig.at_ms; ui16_motor_speed_erps = 100u;
    while (now < ms0 + 94u) ms(1);
    ui16_motor_speed_erps = 300u;
    (void) leave(REC_RECORDING, 2000u);
    CHECK(rec_card.state == REC_PENDING && pw_nf == 2u && pw_fires[1] > pw_fires[0] + 90u * 19u,
          "PWM: the length ran out with a freeze coming: state %u, fires %u (%u cycles apart)", rec_card.state, pw_nf, pw_fires[1] - pw_fires[0]);
    f0 = pw_fires[0]; f1 = pw_fires[1];
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    pw_block_ok(1, 2, f0, f1, ms0, 0);

    // a Save broken off (the bike moves after its first page operation) and retried: the windows were turned once, at
    // the first Save's start (pw_turn, a standstill), and not again - the block holds every record in order, RETRIED
    fresh(); pw_world(300); pw_nf = 0;
    CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_OK, "PWM: the ARM is refused");
    (void) leave(REC_WAITING, 1000u);
    ms0 = rec_trig.at_ms;
    (void) leave(REC_RECORDING, 2000u);
    f0 = pw_fires[0]; f1 = pw_fires[1];
    (void) leave(REC_PENDING, 5000u);
    {
        uint32_t o0 = ops;
        while ((rec_card.state == REC_SAVING) && (ops - o0 < 1u)) ms(1);
    }
    M.still = 0;
    (void) leave(REC_SAVING, 5000u);
    CHECK(rec_card.state == REC_PENDING, "PWM: moved in the Save: PENDING (%u)", rec_card.state);
    M.still = 1;
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_SAVED, "PWM: the retried Save: state %u result %d", rec_card.state, rec_card.result);
    pw_block_ok(1, 2, f0, f1, ms0, TQREC_F_RETRIED);

    // a page operation while it records: the block says lost
    fresh(); pw_world(300); pw_nf = 0;
    CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_OK, "PWM: the ARM is refused");
    (void) leave(REC_WAITING, 1000u);
    ms0 = rec_trig.at_ms; rec_ring_hole();
    (void) leave(REC_RECORDING, 2000u); f0 = pw_fires[0]; f1 = pw_fires[1];
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    pw_block_ok(1, 2, f0, f1, ms0, TQREC_F_LOST);

    // no fire: give-up (P14 3 = 30 s) says "no trigger"; the ring stops
    fresh(); pw_world(100);
    CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_OK, "PWM: the ARM is refused");
    n = leave(REC_WAITING, 40000u);
    CHECK(rec_card.state == REC_FAILED && rec_card.result == REC_R_NO_TRIGGER && !pw_on && n >= 29990u && n <= 30010u,
          "PWM: no fire: state %u result %d ring %u after %u ms", rec_card.state, rec_card.result, pw_on, n);

    // a sampled card never turns the PWM ring on
    fresh(); pw_world(300);
    CHECK(C(REC_CMD_ARM, 0, tcard(9, 0, 5, 1, 1, 200, 0, 0, 3), 16).an == REC_ANS_OK, "PWM: a STROKES card is refused");
    for (uint32_t i = 0; (i < 3000u) && (rec_card.state != REC_IDLE) && (rec_card.state != REC_SAVED); i++) { ms(1); CHECK(!pw_on, "PWM: the ring runs for a STROKES card"); if (pw_on) break; }
}

// 549's review, M1: a card with a trigger that ends normally leaves the trigger FIRED; the next card's begin must not
// take it. A STROKES card (trigger erps > 200) to SAVED, then card 19's ARM at each ms of the 5 ms pass: WAITING lasts
// at least ring 0's filling, both windows come, the block is whole and SAVED. And a card with no trigger after it.
static void t_pwm_after(void)
{
    for (uint32_t ph = 0; ph < 5u; ph++) {
        fresh(); pw_world(300); pw_nf = 0;
        CHECK(C(REC_CMD_ARM, 0, tcard(3, 0, 10, 1, 1, 200, 0, 0, 3), 16).an == REC_ANS_OK, "M1 phase %u: the STROKES card is refused", ph);
        (void) leave(REC_WAITING, 1000u); (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
        CHECK(rec_card.state == REC_SAVED && rec_trig.on == REC_TRIG_FIRED, "M1 phase %u: the first card: state %u, trigger %u (the case "
              "needs a card that ends with its trigger FIRED)", ph, rec_card.state, rec_trig.on);
        uint32_t blocks = rec_blocks();
        while ((now % 5u) != ph) ms(1);
        uint32_t t0 = now; pw_nf = 0;
        CHECK(pwarm(0, 0, 10, 1, 1, 200).an == REC_ANS_OK, "M1 phase %u: card 19's ARM is refused", ph);
        uint32_t w = leave(REC_WAITING, 1000u);
        CHECK(w >= PW_FILL_MS, "M1 phase %u: WAITING lasted %u ms, not ring 0's filling (%u)", ph, w, PW_FILL_MS);
        (void) leave(REC_RECORDING, 2000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
        const tqrec_hdr_t *h = rec_nth(0);
        CHECK(rec_card.state == REC_SAVED && pw_nf == 2u && rec_blocks() == blocks + 1u && h && h->recipe == 6u && h->data_len == 2u * PW_WIN
              && h->dur == 2u && h->flags == 0u && h->trig_ms >= t0 + PW_FILL_MS,
              "M1 phase %u: state %u, %u fires, %u blocks (before %u), the newest: recipe %u, %u B, dur %u, flags %02x, trig_ms %u (the ARM at %u)",
              ph, rec_card.state, pw_nf, rec_blocks(), blocks, h ? h->recipe : 0u, h ? h->data_len : 0u, h ? h->dur : 0u, h ? h->flags : 0u,
              h ? h->trig_ms : 0u, t0);
    }
    // L3: the length runs out while a freeze is coming (a hold of 19 passes: the fire 95 ms after the hold began, the length
    // 100 ms, the freeze 6.7 ms after the fire), and ISR0 makes the freeze between the engine's two reads: the trigger is
    // never armed again once the length ran out (before the cure it was, for one poll: the next one cleared it, and a hold
    // that long cannot fire in 1 ms; a main loop held 15 ms or more could have taken a third fire), one window is saved
    fresh(); pw_world(300); pw_nf = 0; pw_raced = 0;
    (void) pwcard(0, 0, 1, 1, 1, 200);
    P[12] = 19u;
    CHECK(C(REC_CMD_ARM, 0, P, 16).an == REC_ANS_OK, "L3: the card (length 1, hold 19) is refused");
    (void) leave(REC_WAITING, 1000u);
    pw_race = 100u;                     // (the length: the stop)
    uint32_t again = 0;
    for (uint32_t i = 0; (i < 2000u) && (rec_card.state == REC_RECORDING); i++) { ms(1); again |= (rec_trig.on == REC_TRIG_WAITS) && (now - rec_card.t0 >= 100u); }
    pw_race = 0;
    CHECK(pw_raced == 1u && rec_card.state == REC_PENDING && rec_trig.on == 0u && !again && rec_card.trig == 1u,
          "L3: the race met %u times; state %u, the trigger %u after RECORDING, %u windows", pw_raced, rec_card.state, rec_trig.on, rec_card.trig);
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_card.state == REC_SAVED && pw_nf == 1u && rec_nth(0) && rec_nth(0)->data_len == PW_WIN && rec_nth(0)->dur == 1u,
          "L3: state %u, %u fires, the block %u B", rec_card.state, pw_nf, rec_nth(0) ? rec_nth(0)->data_len : 0u);

    // a card with no trigger after a triggered one: its begin leaves no trigger set
    fresh(); pw_world(300);
    (void) C(REC_CMD_ARM, 0, tcard(3, 0, 10, 1, 1, 200, 0, 0, 3), 16);
    (void) leave(REC_WAITING, 1000u); (void) leave(REC_RECORDING, 60000u); (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    CHECK(rec_trig.on == REC_TRIG_FIRED, "M1: the first card left its trigger %u", rec_trig.on);
    CHECK(arm(7, 0, 10).an == REC_ANS_OK, "M1: the card with no trigger is refused");
    (void) leave(REC_DELAY, 1000u);
    CHECK(rec_card.state == REC_RECORDING && rec_trig.on == 0u, "M1: a card with no trigger began in state %u with the trigger %u", rec_card.state, rec_trig.on);
}

// a PWM-RAW block of two windows for rec_decode_test.py: the area, and each window's first cycle (record 0 of window k
// is cycle c0[k]; its readings and what its ISR0 left are pw_i / pw_angle / pw_duty of the cycle, the hall c % 6 + 1,
// the enable c & 1 - pw_rec_of), then each fire's ms and the two leads it must hold (pw_lead: the pass before's, its own)
static int dump_pwm(const char *fn, const char *cyc)
{
    fresh(); pw_world(300); pw_nf = 0;
    if (pwarm(0, 0, 10, 1, 1, 200).an != REC_ANS_OK) { printf("dump_pwm: the ARM is refused\n"); return 2; }
    (void) leave(REC_WAITING, 1000u);
    (void) leave(REC_RECORDING, 2000u);
    uint32_t f0 = pw_fires[0], f1 = pw_fires[1];
    (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
    if ((rec_card.state != REC_SAVED) || (pw_nf != 2u)) { printf("dump_pwm: state %u, %u fires\n", rec_card.state, pw_nf); return 2; }
    FILE *f = fopen(fn, "wb");
    if (!f || (fwrite(diag_host_flash, 1, sizeof diag_host_flash, f) != sizeof diag_host_flash)) { printf("cannot write %s\n", fn); return 2; }
    fclose(f);
    f = fopen(cyc, "w");
    if (!f || (fprintf(f, "%u %u %u %u %u %u %u %u\n", f0 - 130u, f1 - 130u, pw_fire_ms[0], pw_fire_ms[1], pw_lead(pw_fire_ms[0] - 5u),
                       pw_lead(pw_fire_ms[0]), pw_lead(pw_fire_ms[1] - 5u), pw_lead(pw_fire_ms[1])) < 0)) { printf("cannot write %s\n", cyc); return 2; }
    fclose(f);
    return 0;
}

// FEED mode: the cards of a model's file, each to SAVED, one after the other; the area written to OUT
static int run_feed(const char *fn, const char *out, uint16_t session)
{
    FILE *f = fopen(fn, "r");
    if (!f) { printf("run_feed: cannot read %s\n", fn); return 2; }
    fresh();
    if (session != 0x1234u) { M.session = session; rec_boot(session); }      // a dump of its own (default: the tests' 0x1234)
    uint32_t cards = 0;
    feed_seg_t sg;
    unsigned lead, erps, z0, z1, z2, vb, n;
    while (fscanf(f, " S %u %u %u %u %u %u %u", &lead, &erps, &z0, &z1, &z2, &vb, &n) == 7) {
        sg.lead = (uint16_t) lead; sg.erps = (uint16_t) erps; sg.zero[0] = (uint16_t) z0; sg.zero[1] = (uint16_t) z1;
        sg.zero[2] = (uint16_t) z2; sg.vbus = (uint16_t) vb; sg.n = n;
        sg.rec = feed_buf;
        if (!n || (n > FEED_MAX)) { printf("run_feed: card %u: %u cycles (1 ... %u)\n", cards, n, FEED_MAX); return 2; }
        for (uint32_t i = 0; i < n; i++) {
            unsigned a[7];
            if (fscanf(f, "%u %u %u %u %u %u %u", a, a + 1, a + 2, a + 3, a + 4, a + 5, a + 6) != 7) { printf("run_feed: card %u: record %u unreadable\n", cards, i); return 2; }
            for (int k = 0; k < 7; k++) sg.rec[i][k] = (uint16_t) a[k];
        }
        feed = &sg; feed_c0 = pw_cyc; feed_over = 0; pw_nf = 0;
        motor_isr[3] = sg.zero[0]; motor_isr[4] = sg.zero[1]; motor_isr[5] = sg.zero[2]; ((uint8_t *) motor_isr)[0] = 128u;
        ui16_adc_voltage = sg.vbus; ui16_motor_speed_erps = sg.erps; ui16_lead_total_q8_8 = sg.lead;
        uint32_t blocks = rec_blocks();
        rep_t an = pwarm(0, 0, 10, 1, 1, (uint16_t) (sg.erps / 2u));
        if (an.an != REC_ANS_OK) { printf("run_feed: card %u: the ARM is refused (answer %u; the area holds %u blocks)\n", cards, an.an, rec_blocks()); return 2; }
        (void) leave(REC_WAITING, 2000u); (void) leave(REC_RECORDING, 4000u);
        uint32_t used = pw_cyc - feed_c0;
        feed = NULL;                    // (the Save's ms: no card cycles needed; the ring is off)
        (void) leave(REC_PENDING, 5000u); (void) leave(REC_SAVING, 60000u);
        if ((rec_card.state != REC_SAVED) || (pw_nf != 2u) || (rec_blocks() != blocks + 1u) || feed_over) {
            printf("run_feed: card %u: state %u, %u fires, %u blocks (before %u), %u cycles asked past its %u\n", cards, rec_card.state,
                   pw_nf, rec_blocks(), blocks, feed_over, n);
            return 2;
        }
        printf("run_feed: card %u: SAVED, %u of its %u cycles used; the fires at cycles %u and %u\n", cards, used, n,
               pw_fires[0] - feed_c0, pw_fires[1] - feed_c0);
        cards++;
        ms(100);
    }
    if (!feof(f) || !cards) { printf("run_feed: %s: %u cards, then not a card's line\n", fn, cards); return 2; }
    fclose(f);
    f = fopen(out, "wb");
    if (!f || (fwrite(diag_host_flash, 1, sizeof diag_host_flash, f) != sizeof diag_host_flash)) { printf("cannot write %s\n", out); return 2; }
    fclose(f);
    printf("run_feed: %u cards, the area in %s\n", cards, out);
    return 0;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);       // (a failed check is out before the sanitizer ends the run)
    now = 1000;
    if (((argc == 4) || (argc == 5)) && !strcmp(argv[1], "--feed")) {
        char *e = NULL;
        unsigned long s = (argc == 5) ? strtoul(argv[4], &e, 0) : 0x1234ul;
        if ((argc == 5) && ((e == argv[4]) || *e || !s || (s > 0xFFFFul))) { printf("--feed: the session %s is not 1 ... 65535\n", argv[4]); return 2; }
        return run_feed(argv[2], argv[3], (uint16_t) s);
    }
    if ((argc > 4) && (dump(2, argv[1]) || dump(4, argv[2]) || dump(5, argv[3]) || dump(7, argv[4]))) return 2;
    if ((argc > 6) && dump_pwm(argv[5], argv[6])) return 2;
    t_wire();
    t_arm();
    t_states();
    t_pending();
    t_drop();
    t_lost();
    t_auto();
    t_mailbox();
    t_trigger_rule();
    t_trigger();
    t_frames();
    t_list();
    t_model();
    t_pwm();
    t_pwm_after();
    CHECK(!gap_bad, "C5: passes over 256 B of checksum, or a page with one: %u", gap_bad);
    CHECK(!still_bad, "page operations while the bike moved: %u", still_bad);
    CHECK(!own_bad, "the passes of a self-save alone keep the ride record's Save out: %u wrong", own_bad);
    if (fails) { printf("rec_card_test: %d of %d checks FAILED\n", fails, checks); return 1; }
    printf("rec_card_test: ALL OK (%d checks)\n", checks);
    return 0;
}
