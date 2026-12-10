// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: the card (rec_engine.h has the states, the rules and the border). Linked into
 * VARIANT=reg-rel-tqrec alone (509); tools/diag/rec_card_test.c runs this file on the host.
 */
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#include <string.h>
#include "rec_catalogue.h"
#include "rec_engine.h"
#include "rec_ring.h"
#include "rec_sample.h"

// the code pages (linker.ld's .tqrec_code): this unit is cold, what fits goes there
#ifdef DIAG_HOST
#define TQREC_CODE
#else
#define TQREC_CODE __attribute__((section(".tqrec_code")))
#endif

rec_t rec_card;
uint16_t rec_gap;
#define R (&rec_card)

static const struct { uint8_t id, source, frame, pmin, pmax; } rec_recipes[] = {
#define X(id, name, source, frame, bps, pmin, pmax, nsig) { id, source, (frame) ? (frame) : (bps) / 10u, pmin, pmax },
    REC_RECIPES(X)
#undef X
};
typedef char rec_ring_check[((REC_RING_BYTES == TQREC_RING_BYTES) && (REC_HDR_BYTES == TQREC_HDR)) ? 1 : -1];

TQREC_CODE static void rec_enter(uint32_t state, uint32_t now_ms)
{
    R->state = (uint8_t) state;
    R->t0 = now_ms;
}

// 0.1 s in records (rounded down)
#define REC_RECORDS(ds) ((ds) * 100u / 100u)

// the window an ARM's parameters ask for, in bytes (the contract's sizing: whole frames, rounded down); 0: not valid
TQREC_CODE static uint32_t rec_window(const uint8_t *p)
{
    uint32_t mode = p[9], cmp = mode & 7u;
    if (p[15] || !p[7]) return 0;
    if (p[8]) {                         // a trigger: a comparison, an arming, no end flag
        if (!cmp || (cmp > REC_CMP_AND) || (mode > (REC_ARM_AFTER_STOP << 3 | 7u)) || !rec_sig_known(p[8])) return 0;
    } else if (mode || p[6]) {          // none: no comparison, no arming, no time before it
        return 0;
    }
    for (uint32_t i = 0; i < sizeof rec_recipes / sizeof rec_recipes[0]; i++) {
        uint32_t src = rec_recipes[i].source, f = rec_recipes[i].frame;
        if ((rec_recipes[i].id != p[4]) || (p[5] < rec_recipes[i].pmin) || (p[5] > rec_recipes[i].pmax)) continue;
        if (src != REC_SRC_FORMATTER) return 0;                         // E4: STROKES alone
        uint32_t n = REC_RECORDS(p[6]) + REC_RECORDS(p[7]);
        return (n * f <= TQREC_RING_BYTES) ? n * f : 0u;
    }
    return 0;
}

// RECORDING: the trigger was in record `trig`, at the ms `at_ms`. The block's header, as the bike is at this instant
TQREC_CODE static void rec_record(uint32_t trig, uint32_t at_ms)
{
    const uint8_t *p = R->arm;
    tqrec_hdr_t *h = rec_save_hdr(R->session);
    (void) tqrec_app_values(h);
    h->card = p[0];
    h->minutes = (uint16_t) (p[2] | (p[3] << 8));
    h->recipe = p[4];
    h->source = REC_SRC_FORMATTER;
    h->period = p[5];
    h->trig_ms = at_ms;
    if (p[8]) {
        h->trig_sig = p[8];
        h->trig_mode = p[9];
        h->trig_level = (uint16_t) (p[10] | (p[11] << 8));
        h->hold = p[12];
        h->arm_t = p[13];
    }
    R->trig = trig;
    R->end = trig + REC_RECORDS(p[7]);
    rec_enter(REC_RECORDING, at_ms);
}

// the delay is over: the ring starts, and the trigger if there is one
TQREC_CODE static void rec_begin(uint32_t now_ms)
{
    tqrec_hdr_t *h = rec_save_hdr(R->session);
    (void) tqrec_app_values(h);
    rec_ring_start(h->off_clamp);
    if (R->arm[8]) {
        rec_trig_set(R->arm);
        rec_enter(REC_WAITING, now_ms);
    } else {
        rec_record(0, now_ms);
    }
}

// neither the ring nor the trigger runs
TQREC_CODE static void rec_stop(void)
{
    rec_trig.on = 0;
    rec_ring_stop();
}

// the window is whole (or its time over): frozen, and what the header says of it
static void rec_freeze(void)
{
    tqrec_hdr_t *h = &tqrec_a.hdr;
    uint32_t pre = REC_RECORDS(R->arm[6]), trig = R->trig, first = rec_ring_window((trig > pre) ? trig - pre : 0u, R->end);
    uint32_t n = tqrec.n / TQREC_PERIOD, kept = trig - first;
    h->data_len = tqrec.n;
    h->dur = (uint16_t) n;
    h->pre_n = (uint16_t) kept;
    h->flags = (uint8_t) (((kept < pre) ? TQREC_F_CUT : 0u) | ((tqrec.hole > first) ? TQREC_F_LOST : 0u));
}

static uint32_t rec_giveup_ms(void) { return (R->arm[14] ? R->arm[14] : 30u) * 10000u; }

TQREC_CODE static uint32_t rec_arm(const volatile uint8_t *rx, uint32_t now_ms, uint8_t still, uint8_t saving)
{
    uint8_t p[REC_ARM_BYTES];
    tqrec_hdr_t h;
    for (uint32_t i = 0; i < REC_ARM_BYTES; i++) p[i] = rx[4u + i];
    if ((R->state >= REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;
    if (saving || !tqrec_app_values(&h)) return REC_ANS_BUSY;           // (the torque's zero: the first 3 s)
    if (!still) return REC_ANS_NOT_STILL;
    if (tqrec_a.area == TQREC_NOT_READY) return REC_ANS_FULL;
    uint32_t bytes = rec_window(p);
    if (!bytes) return REC_ANS_PARAM;
    if (!rec_fits(rec_pages(bytes))) return REC_ANS_FULL;
    memcpy(R->arm, p, sizeof p);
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

TQREC_CODE uint8_t rec_command(const volatile uint8_t *rx, uint32_t n, uint32_t now_ms, uint8_t still, uint8_t saving)
{
    uint32_t a = REC_ANS_UNKNOWN;
    if ((rx[0] == REC_CMD_ARM) && (n == 4u + REC_ARM_BYTES) && !rx[1]) a = rec_arm(rx, now_ms, still, saving);
    else if ((rx[0] == REC_CMD_DROP) && (n == 4u)) a = rec_drop(rx[1], now_ms);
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
    if (R->retried) tqrec_a.hdr.flags |= TQREC_F_RETRIED;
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
        R->result = tqrec_a.index;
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
    if (s == REC_DELAY) {
        if (t >= R->arm[1] * 1000u) rec_begin(now_ms);
    } else if (s == REC_WAITING) {
        if (rec_trig.on == REC_TRIG_FIRED) {           // (its ms is the last of those counted)
            rec_record((rec_trig.at ? rec_trig.at - 1u : 0u) / 100u, rec_trig.at_ms);
        } else if (t >= rec_giveup_ms()) {
            rec_stop();
            R->result = REC_R_NO_TRIGGER;
            rec_enter(REC_FAILED, now_ms);
        }
    } else if (s == REC_RECORDING) {
        // the window is whole; or ms were lost (the LOST flag) and its time is over
        if ((tqrec.cnt >= R->end) || (tqrec.cnt && (t >= R->arm[7] * 100u + 100u))) {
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

void rec_page6(int16_t v[10], uint32_t now_ms, uint8_t saving)
{
    uint32_t s = R->state, t = now_ms - R->t0, ready = (tqrec_a.area != TQREC_NOT_READY), of = 0, at = 4u;
    v[0] = REC_LEVEL;
    v[1] = (int16_t) s;
    v[2] = (int16_t) (1u | (ready << 1) | (saving ? 4u : 0u));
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
    v[7] = (int16_t) (ready ? (int32_t) rec_free() : -1);
    v[8] = (int16_t) R->session;
    v[9] = (int16_t) ((R->gap * 5000u) >> 14);          // watchdog clock cycles (32,768 Hz) to 0.1 ms
}
