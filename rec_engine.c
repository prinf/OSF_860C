// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: the card (rec_engine.h has the states, the rules and the border). Linked into
 * VARIANT=reg-rel-tqrec alone (509, 537); tools/diag/rec_card_test.c runs this file on the host.
 */
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#include <stddef.h>
#include <string.h>
#include "rec_catalogue.h"
#include "rec_engine.h"
#include "rec_ring.h"
#include "rec_sample.h"
#include "rec_pwm.h"

// the code pages (linker.ld's .tqrec_code): this unit is cold, what fits goes there
#ifdef DIAG_HOST
#define TQREC_CODE
#else
#define TQREC_CODE __attribute__((section(".tqrec_code")))
#endif
#if REC_ONLY_L3                                 // 557' (the count's #3): recipe 6's side out leaves the code pages room
#define REC_WARM TQREC_CODE __attribute__((noinline))
#define REC_COLD TQREC_CODE
#else
#define REC_WARM __attribute__((noinline))      // in the main flash: the code pages have no room for it
#define REC_COLD
#endif
#define REC_DELETE_BYTES 5u

rec_t rec_card;
uint16_t rec_gap;
#define R (&rec_card)

static const rec_recipe_t rec_recipes[] = {
#define X(id, name, source, frame, bps, pmin, pmax, nsig) { id, source, (frame) ? (frame) : (bps) / 10u, pmin, pmax, nsig, REC_SIG_LIST_##name },
    REC_RECIPES(X)
#undef X
};
typedef char rec_trig_check[((offsetof(tqrec_hdr_t, trig_mode) == offsetof(tqrec_hdr_t, trig_sig) + 1u) && (offsetof(tqrec_hdr_t, trig_level) == offsetof(tqrec_hdr_t, trig_sig) + 2u)
                             && (offsetof(tqrec_hdr_t, hold) == offsetof(tqrec_hdr_t, trig_sig) + 4u) && (offsetof(tqrec_hdr_t, arm_t) == offsetof(tqrec_hdr_t, trig_sig) + 5u)) ? 1 : -1];
#define REC_FORMATTER_MS 100u           // a formatter's frame: the catalogue's bytes a second / 10
#define REC_PASS_MS     5u              // the 200 Hz pass: a sampled recipe's frame is `period` of them
#if DIAG_ACT                    // L2 (573): the ring is smaller than the catalogue's; the ARM judges the real one
typedef char rec_ring_check[((REC_RING_BYTES >= TQREC_RING_BYTES) && (REC_HDR_BYTES == TQREC_HDR)) ? 1 : -1];
#else
typedef char rec_ring_check[((REC_RING_BYTES == TQREC_RING_BYTES) && (REC_HDR_BYTES == TQREC_HDR)) ? 1 : -1];
#endif

TQREC_CODE static void rec_enter(uint32_t state, uint32_t now_ms)
{
    R->state = (uint8_t) state;
    R->t0 = now_ms;
}

// frames in ds tenths of a second, whole ones
TQREC_CODE static uint32_t rec_frames(uint32_t ds, uint32_t tick) { return ds * 100u / tick; }

// the card is a PWM-RAW one (rec_pwm.h): its windows are the PWM ring's, R->trig the windows taken, R->end 1 once the
// trigger is armed again for the second
// (557', REC_ONLY_L3: recipe 6 is not in the catalogue, so never; the constant lets the compiler leave its side out)
static uint32_t rec_pwm(void) { return !REC_ONLY_L3 && (R->row.recipe->source == REC_SRC_PWMRING); }

// the window an ARM's parameters ask for, in bytes (the contract's sizing: whole frames, rounded down); 0: not valid.
// w: the recipe's row, all there is to know of it
__attribute__((noinline)) TQREC_CODE static uint32_t rec_window(const uint8_t *p, rec_row_t *w)    // (a function: the tools call it)
{
    uint32_t mode = p[9], cmp = mode & 7u, minutes = p[2] | ((uint32_t) p[3] << 8);
    if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;
    if (p[8]) {                         // a trigger: a comparison, an arming, no end flag
        if (!cmp || (cmp > REC_CMP_AND) || (mode > (REC_ARM_AFTER_STOP << 3 | 7u)) || !rec_sig_known(p[8])) return 0;
        if (((mode >> 3) == REC_ARM_AFTER_STOP) && p[12]) return 0;     // (with a hold: its first pass is over the cost bound)
    } else if (mode || p[6]) {          // none: no comparison, no arming, no time before it
        return 0;
    }
    for (uint32_t i = 0; i < sizeof rec_recipes / sizeof rec_recipes[0]; i++) {
        const rec_recipe_t *r = &rec_recipes[i];
        if ((r->id != p[4]) || (p[5] < r->pmin) || (p[5] > r->pmax)) continue;
        w->recipe = r;
        if (r->source == REC_SRC_PWMRING) {             // section 9.2: no period, no pre, a trigger; room for both windows
            w->tick = 0;
            return (p[5] || p[6] || !p[8]) ? 0u : PW_WINDOWS * PW_WIN;
        }
        w->tick = (r->source == REC_SRC_FORMATTER) ? REC_FORMATTER_MS : p[5] * REC_PASS_MS;
        uint32_t len = rec_frames(p[7], w->tick), n = (rec_frames(p[6], w->tick) + len) * r->frame;
        return (len && (n <= TQREC_RING_BYTES)) ? n : 0u;   // (a length that makes no frame: not valid; 573: its ring)
    }
    return 0;
}

// RECORDING: the trigger was in frame `trig`, at the ms `at_ms`. The block's header, as the bike is at this instant
TQREC_CODE static void rec_record(uint32_t trig, uint32_t at_ms)
{
    const uint8_t *p = R->arm;
    const rec_recipe_t *r = R->row.recipe;
    tqrec_hdr_t *h = rec_save_hdr(R->session);
    (void) tqrec_app_values(h);
    h->card = p[0];
    h->minutes = (uint16_t) (p[2] | (p[3] << 8));
    h->recipe = p[4];
    h->source = r->source;
    h->period = p[5];
    h->nsig = r->nsig;
    if (r->nsig || (r->source == REC_SRC_PWMRING)) h->frame = r->frame;
    memcpy(h->sig, r->sig, sizeof r->sig);
    h->trig_ms = at_ms;
    if (p[8]) memcpy(&h->trig_sig, &p[8], 6);       // P8 ... P13: the signal, the mode, the level, the hold, the arming time
    if (rec_pwm()) {
        R->trig = 0;
        R->end = 0;
    } else {
        R->trig = trig;
        R->end = trig + rec_frames(p[7], R->row.tick);
        rec_ring_until(R->end);
    }
    rec_enter(REC_RECORDING, at_ms);
}

// the delay is over: the ring starts, and the trigger if there is one
TQREC_CODE static void rec_begin(uint32_t now_ms)
{
    tqrec_hdr_t *h = rec_save_hdr(R->session);
    (void) tqrec_app_values(h);
    if (rec_pwm()) {                    // the trigger once ring 0 is whole (rec_poll)
        pw_start();
        rec_enter(REC_WAITING, now_ms);
        return;
    }
    rec_frame_set(R->arm[4], R->arm[5]);
    rec_ring_start(R->row.recipe->nsig ? R->row.recipe->frame : 0u, h->off_clamp);
    if (R->arm[8]) {
        rec_trig_set(R->arm);
        rec_enter(REC_WAITING, now_ms);
    } else {
        rec_trig.on = 0;                // the card before's trigger: a card that ended normally leaves it FIRED (549's review, M1;
                                        // pw_start clears it for a PWM-RAW card, rec_trig_set for a card with a trigger)
        rec_record(0, now_ms);
    }
}

// neither the ring nor the trigger runs
TQREC_CODE static void rec_stop(void)
{
    rec_trig.on = 0;
    pw_stop();
    rec_ring_stop();
}

// the window is whole (or its time over): frozen, and what the header says of it
static void rec_freeze(void)
{
    tqrec_hdr_t *h = rec_hdr();
    uint32_t pre = rec_frames(R->arm[6], R->row.tick), trig = R->trig, first = rec_ring_window((trig > pre) ? trig - pre : 0u, R->end);
    uint32_t bytes = rec_ring_bytes(), kept = trig - first;
    h->data_len = (uint16_t) bytes;
    h->dur = (uint16_t) (bytes / R->row.recipe->frame * R->row.tick / 100u);
    h->pre_n = (uint16_t) kept;
    h->flags = (uint8_t) (((kept < pre) ? TQREC_F_CUT : 0u) | (rec_ring_lost(first) ? TQREC_F_LOST : 0u));
}

// a PWM-RAW card's n windows (1, 2), turned: the block's data from the ring's start (tqrec_seg reads it so)
TQREC_CODE static void rec_freeze_pwm(uint32_t n)
{
    tqrec_hdr_t *h = rec_hdr();
    uint32_t bytes = n * PW_WIN;
    rec_ring_stop();
    tqrec.cap = TQREC_RING_BYTES;
    tqrec.w = (uint16_t) bytes;
    tqrec.n = (uint16_t) bytes;
    h->data_len = (uint16_t) bytes;
    h->dur = (uint16_t) n;              // the windows saved (contract 9.5 item 4, agreed 2026-12-12): not 0.1 s, which 13.4 ms is not
    h->pre_n = PW_N - PW_POST;
    h->flags = rec_ring_lost(0) ? TQREC_F_LOST : 0u;
}

#ifdef DIAG_HOST
void rec_host_between(void);            // rec_card_test: ISR0 between the two reads below (the race of 549's review, L3)
#define REC_HOST_BETWEEN() rec_host_between()
#else
#define REC_HOST_BETWEEN() ((void) 0)
#endif
// one pass of a PWM-RAW card's RECORDING (t: since the first fire)
TQREC_CODE static void rec_pwm_poll(uint32_t now_ms, uint32_t t)
{
    uint32_t stop = (R->trig >= PW_WINDOWS) || (t >= R->arm[7] * 100u);
    if (stop) rec_trig.on = 0;          // no fire after this
    REC_FENCE();
    uint32_t coming = PW->post;         // a freeze set and not yet made (read BEFORE the take: 0 = every fire's is made)
    REC_FENCE();
    REC_HOST_BETWEEN();
    R->trig = pw_take(R->trig);
    if (stop && !coming) {
        pw_stop();
        rec_freeze_pwm(R->trig);
        rec_enter(REC_PENDING, now_ms);
    } else if (!stop && (R->trig == 1u) && !R->end && (t >= PW_REARM_MS)) {     // (never once the length ran out: 549's review, L3)
        R->end = 1u;
        pw_rearm(R->arm);
    }
}

static uint32_t rec_giveup_ms(void) { return (R->arm[14] ? R->arm[14] : 30u) * 10000u; }

static uint32_t rec_in_flight(void) { return (R->state >= REC_DELAY) && (R->state <= REC_SAVING); }

TQREC_CODE static uint32_t rec_arm(const volatile uint8_t *rx, uint32_t now_ms, uint8_t still, uint8_t saving)
{
    uint8_t p[REC_ARM_BYTES];
    tqrec_hdr_t h;
    rec_row_t row;
    for (uint32_t i = 0; i < REC_ARM_BYTES; i++) p[i] = rx[4u + i];
    if (rec_in_flight()) return REC_ANS_CARD;
    if (saving || !tqrec_app_values(&h)) return REC_ANS_BUSY;           // (the torque's zero: the first 3 s)
    if (!still) return REC_ANS_NOT_STILL;
    if (!rec_ready()) return REC_ANS_FULL;
    uint32_t bytes = rec_window(p, &row);
    if (!bytes) return REC_ANS_PARAM;
    if (!rec_fits(rec_pages(bytes))) return REC_ANS_FULL;
    memcpy(R->arm, p, sizeof p);
    R->row = row;
    R->result = 0;
    R->tries = 0;
    R->retried = 0;
    if (p[1]) rec_enter(REC_DELAY, now_ms);
    else rec_begin(now_ms);
    return REC_ANS_OK;
}

TQREC_CODE static uint32_t rec_drop(uint32_t arg, uint32_t now_ms)
{
    uint32_t s = R->state;
    if (arg > 1u) return REC_ANS_UNKNOWN;
    if (s == REC_SAVING) return REC_ANS_BUSY;
    if ((s == REC_PENDING) && !arg) return REC_ANS_CARD;
    if ((s >= REC_DELAY) && (s <= REC_PENDING)) {
        rec_stop();
        R->result = REC_R_DROPPED;
        rec_enter(REC_IDLE, now_ms);
    }
    return REC_ANS_OK;
}

// accepted: the page is erased in the passes after (rec_poll)
REC_WARM static uint32_t rec_del(const volatile uint8_t *p, uint8_t still, uint8_t saving)
{
    if (rec_in_flight()) return REC_ANS_CARD;
    if (saving) return REC_ANS_BUSY;
    if (!still) return REC_ANS_NOT_STILL;
    return rec_delete(p[0] | ((uint32_t) p[1] << 8), p[2], p[3] | ((uint32_t) p[4] << 8)) ? REC_ANS_OK : REC_ANS_NO_BLOCK;
}

REC_WARM uint8_t rec_command(const volatile uint8_t *rx, uint32_t n, uint32_t now_ms, uint8_t still, uint8_t saving)
{
    uint32_t a = REC_ANS_UNKNOWN;
    if (rec_deleting()) saving = 1u;
    if ((rx[0] == REC_CMD_ARM) && (n == 4u + REC_ARM_BYTES) && !rx[1]) a = rec_arm(rx, now_ms, still, saving);
    else if ((rx[0] == REC_CMD_DROP) && (n == 4u)) a = rec_drop(rx[1], now_ms);
    else if ((rx[0] == REC_CMD_DELETE) && (n == 4u + REC_DELETE_BYTES) && !rx[1]) a = rec_del(&rx[4], still, saving);
    return (uint8_t) a;
}

TQREC_CODE void rec_boot(uint16_t session)
{
    R->session = session;
    rec_store_boot(session);
}

// PENDING -> SAVING
TQREC_CODE static void rec_save(uint32_t now_ms)
{
    if (R->retried) rec_hdr()->flags |= TQREC_F_RETRIED;
    else if (rec_pwm()) pw_turn(R->trig);       // the windows turned once, at the first Save's start (a standstill)
    rec_gap = 0;
    rec_save_start(now_ms);
    rec_enter(REC_SAVING, now_ms);
}

// one pass of the self-save
TQREC_CODE static void rec_saving(uint32_t now_ms, uint8_t still)
{
    uint32_t a = rec_save_step(now_ms, still), s = REC_PENDING;
    if (a == TQREC_RUNNING) return;
    R->gap = rec_gap;
    R->retried = 1u;
    if (a == TQREC_DONE_OK) {
        R->result = rec_index();
        s = REC_SAVED;
    } else if ((a == TQREC_DONE_FAIL) && (++R->tries >= REC_SAVE_TRIES)) {
        R->result = REC_R_FLASH;
        s = REC_FAILED;
    }
    rec_enter(s, now_ms);
}

TQREC_CODE uint8_t rec_poll(uint32_t now_ms, uint8_t still, uint8_t saving)
{
    uint32_t s = R->state, t = now_ms - R->t0;
    rec_ring_poll();
    if (rec_delete_step(now_ms, still)) return 1u;
    if (s == REC_DELAY) {
        if (t >= R->arm[1] * 1000u) rec_begin(now_ms);
    } else if (s == REC_WAITING) {
        if (rec_pwm() && (rec_trig.on == REC_TRIG_OFF) && (t >= PW_FILL_MS)) {
            rec_trig_set(R->arm);
        } else if (rec_trig.on == REC_TRIG_FIRED) {
            rec_record(rec_ring_frame_at(rec_trig.at), rec_trig.at_ms);
        } else if (t >= rec_giveup_ms()) {
            rec_stop();
            R->result = REC_R_NO_TRIGGER;
            rec_enter(REC_FAILED, now_ms);
        }
    } else if ((s == REC_RECORDING) && rec_pwm()) {
        rec_pwm_poll(now_ms, t);
    } else if (s == REC_RECORDING) {
        // the window is whole; or ms were lost (the LOST flag) and its time is over
        if ((rec_ring_count() >= R->end) || (rec_ring_count() && (t >= R->arm[7] * 100u + 100u))) {
            rec_freeze();
            rec_enter(REC_PENDING, now_ms);
        }
    } else if (s == REC_PENDING) {
        if (!still || saving) R->t0 = now_ms;
        else if (t >= REC_STILL_MS) rec_save(now_ms);
    } else if (s == REC_SAVING) {
        rec_saving(now_ms, still);
    } else if (((s == REC_SAVED) && (t >= REC_SAVED_MS)) || ((s == REC_FAILED) && (t >= REC_FAILED_MS))) {
        rec_enter(REC_IDLE, now_ms);
    }
    return (R->state == REC_SAVING) ? 1u : 0u;
}

static int16_t rec_room(void) { return (int16_t) (rec_ready() ? (int32_t) rec_free() : -1); }

REC_COLD void rec_page6(int16_t v[10], uint32_t now_ms, uint8_t saving)
{
    uint32_t s = R->state, t = now_ms - R->t0, ready = rec_ready(), of = 0, at = 4u;
    v[0] = REC_LEVEL;
    v[1] = (int16_t) s;
    v[2] = (int16_t) (1u | (ready << 1) | ((saving || rec_deleting()) ? 4u : 0u));
    v[3] = R->arm[0];
    v[5] = 0;
    if (s == REC_DELAY) of = R->arm[1] * 1000u;
    else if (s == REC_RECORDING) of = R->arm[7] * 100u;
    else if (s == REC_WAITING) {
        v[4] = (int16_t) (t / 1000u);
        of = rec_giveup_ms();
        at = 5u;
    }
    v[at] = (int16_t) ((t < of) ? (of - t + 999u) / 1000u : 0u);       // the whole seconds left, rounded up
    v[6] = R->result;
    v[7] = rec_room();
    v[8] = (int16_t) R->session;
    v[9] = (int16_t) ((R->gap * 5000u) >> 14);          // watchdog clock cycles (32,768 Hz) to 0.1 ms
}

TQREC_CODE void rec_page7(int16_t v[10], uint32_t n)
{
    const tqrec_hdr_t *h = rec_nth(n);
    memset(v, 0, 10u * sizeof *v);
    if (h) {
        v[0] = (int16_t) h->session;
        v[1] = h->index;
        v[2] = h->card;
        v[3] = h->recipe;
        v[4] = (int16_t) rec_pages(h->data_len);
        v[5] = (int16_t) h->dur;
        v[6] = (int16_t) h->minutes;
        v[7] = (int16_t) h->crc;
    }
    v[8] = (int16_t) rec_blocks();
    v[9] = rec_room();
}
