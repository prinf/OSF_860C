// SPDX-License-Identifier: GPL-3.0-only
/*
 * The recorder: the ring and the STROKES formatter (tq_rec.h has the formats and the rules; rec_store.c the area).
 * Linked into VARIANT=reg-rel-tqrec alone (509); tools/diag/tqrec_test.c runs this file on the host against a
 * simulated flash.
 */
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#include <stddef.h>
#include <string.h>
#include "diag_store.h"     // DIAG_FLASH_PTR, diag_flash_page, diag_crc, DIAG_SAVE_PAGE_GAP_MS
#include "tq_rec.h"

tqrec_t tqrec;
#ifdef DIAG_HOST
uint8_t tqrec_ring[TQREC_RING_BYTES];
#else
uint8_t tqrec_ring[TQREC_RING_BYTES] __attribute__((section(".l2_ram"), aligned(8)));     // NOLOAD (linker.ld)
#endif
// the code pages (tq_rec.h): the cold functions in linker.ld's .tqrec_code at TQREC_CODE_BASE
#ifdef DIAG_HOST
#define TQREC_CODE
#else
#define TQREC_CODE __attribute__((section(".tqrec_code")))
#endif
volatile uint16_t tqrec_q[TQREC_Q];
volatile uint8_t tqrec_qb[TQREC_Q];
volatile uint8_t tqrec_qw, tqrec_qr, tqrec_qlost;

// the segment's byte at o (0 = its oldest): the n bytes before w, round the ring
uint32_t tqrec_seg(uint32_t o)
{
    o += (uint32_t) tqrec.w + TQREC_STROKES_CAP - tqrec.n;
    while (o >= TQREC_STROKES_CAP) o -= TQREC_STROKES_CAP;
    return tqrec_ring[o];
}

// the segment's oldest period dropped
static void tqrec_drop(void)
{
    tqrec.n = (uint16_t) (tqrec.n - TQREC_PERIOD);
}

// =====================================================================================
// the ms's formatting (the main loop, from the queue SysTick fills)
// =====================================================================================
// q / 4, erps / 2, the target (tqrec_status_vals) into p[0 ... 2]
static void tqrec_vals(uint8_t *p)
{
    uint32_t v = tqrec_status_vals();
    p[0] = (uint8_t) v;
    p[1] = (uint8_t) (v >> 8);
    p[2] = (uint8_t) (v >> 16);
}

// the slot of the pause window (pw + k periods, round the ring)
static uint32_t tqrec_slot(uint32_t k)
{
    uint32_t w = tqrec.pw + k * TQREC_PERIOD;
    return (w >= TQREC_STROKES_CAP) ? w - TQREC_STROKES_CAP : w;
}

// n periods more in the segment (at most the whole ring)
static void tqrec_grow(uint32_t k)
{
    uint32_t n = tqrec.n + k * TQREC_PERIOD;
    if (n >= TQREC_STROKES_CAP) n = TQREC_STROKES_CAP;
    tqrec.n = (uint16_t) n;
}

static void tqrec_strokes(tqrec_t *r, uint32_t t8, uint32_t ev)
{
    uint32_t m = r->ms10, e = r->eidx;
    r->sum = (uint16_t) (r->sum + t8);
    r->wfl |= (uint8_t) ev;
    if (ev & TQREC_EV_EDGE) {
        if (r->edge_ms == 15u) r->edge_ms = (uint8_t) m;
        if (++e >= 20u) e = 0;
        r->resume = 1u;
    }
    if (ev & TQREC_EV_RESET) e = 0;
    r->eidx = (uint8_t) e;
    if (!r->still) r->resume = 1u;
    r->ms10 = (uint8_t) ++m;
    if (m < 10u) return;
    // the 10 ms word
    uint32_t po = r->po;
    uint8_t *p = r->rec;                // staged: the ring only ever holds COMPLETE records
    p[po] = (uint8_t) ((r->sum * 6554u) >> 16);        // sum / 10 (sum <= 2550: exact)
    p[po + 1u] = (uint8_t) (r->edge_ms | ((e & 3u) << 4) | ((r->wfl & (TQREC_EV_RESET | TQREC_EV_BRAKE)) << 5));
    r->sum = 0;
    r->ms10 = 0;
    r->edge_ms = 15u;
    r->wfl = 0;
    po += 2u;
    r->po = (uint8_t) po;
    if (po < 20u) return;
    r->po = 0;
    // the status: the period is complete
    uint32_t lw = r->live_w, cnt = (uint8_t) (lw - r->live_r);
    if (cnt > 4u) cnt = 4u;
    r->live_r = (uint8_t) lw;
    p[20] = (uint8_t) (e | (cnt << 5));
    tqrec_vals(&p[21]);
    for (uint32_t i = 0; i < 4u; i++) p[24u + i] = (i < cnt) ? r->live[(lw - cnt + i) & 7u] : 0xFFu;
    memcpy(&tqrec_ring[r->w], p, TQREC_PERIOD);
    // where the next period goes: slot s of the window from pw (not paused: the period after this one)
    uint32_t k = 0, s, was = r->paused;
    if (!was) {
        r->pw = r->w;
        k = s = 1u;
        r->pwin = 0;
        r->pfull = 0;
        r->still_per = r->resume ? 0u : (uint8_t) (r->still_per + 1u);
        if (r->still_per >= TQREC_PAUSE_AFTER) r->paused = 1u;
    } else if (r->resume) {
        // the window ends with this period: in time order from (pwin + 1) when it went round (the main loop turns it)
        k = r->pwin + 1u;
        if (r->pfull) { r->rot_base = r->pw; r->rot_k = (uint8_t) k; r->rot = (k < TQREC_WINDOW); k = TQREC_WINDOW; }
        s = k;
        r->paused = 0;
        r->still_per = 0;
    } else {
        if (++r->pwin >= TQREC_WINDOW) { r->pwin = 0; r->pfull = 1u; }
        s = r->pwin;
    }
    tqrec_grow(k);
    r->w = (uint16_t) tqrec_slot(s);
    if (!was || !r->paused) r->pw = r->w;
    r->resume = 0;
}

// SysTick: the ms queued; a full queue keeps nothing and says so (the main loop marks the segment lost)
void tqrec_tick(uint16_t raw12, uint8_t ev)
{
    uint32_t w = tqrec_qw;
    if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) { tqrec_qlost = 1u; return; }
    tqrec_q[w & (TQREC_Q - 1u)] = raw12;
    tqrec_qb[w & (TQREC_Q - 1u)] = ev;
    tqrec_qw = (uint8_t) (w + 1u);
}

static void tqrec_ms(uint16_t raw12, uint8_t ev)
{
    tqrec_t *r = &tqrec;
    if (r->hold || !r->go) return;
    int32_t d = (int32_t) (raw12 >> 2) - (int32_t) r->base;
    uint32_t t8 = (d < 0) ? 0u : ((d > 255) ? 255u : (uint32_t) d);
    tqrec_strokes(r, t8, ev);
}

// =====================================================================================
// the main loop
// =====================================================================================
// (the norm is clamped to ADC_TORQUE_SENSOR_RANGE_TARGET, 160, where it is computed)
void tqrec_stage_live(uint16_t norm)
{
    uint32_t w = tqrec.live_w;
    tqrec.live[w & 7u] = (uint8_t) norm;
    tqrec.live_w = (uint8_t) (w + 1u);
}

// the ring empty (nothing is formatted meanwhile: frozen, or the main loop itself); it starts paused (its window at 0)
static void tqrec_empty(void)
{
    tqrec_t *r = &tqrec;
    memset(r, 0, offsetof(tqrec_t, go));
    memset(&r->w, 0, offsetof(tqrec_t, base) - offsetof(tqrec_t, w));
    r->edge_ms = 15u;
    r->paused = 1u;
    r->live_r = r->live_w;
}

// put the pause window in time order: rotated left by k periods (three reversals, round the ring)
static void tqrec_rev(uint32_t a, uint32_t b)
{
    while (a + 1u < b) {
        b--;
        uint32_t i = a + tqrec.rot_base, j = b + tqrec.rot_base;
        if (i >= TQREC_STROKES_CAP) i -= TQREC_STROKES_CAP;
        if (j >= TQREC_STROKES_CAP) j -= TQREC_STROKES_CAP;
        uint8_t t = tqrec_ring[i]; tqrec_ring[i] = tqrec_ring[j]; tqrec_ring[j] = t;
        a++;
    }
}
static void tqrec_rotate(void)
{
    uint32_t m = tqrec.rot_k * TQREC_PERIOD, all = TQREC_WINDOW * TQREC_PERIOD;
    tqrec_rev(0, m);
    tqrec_rev(m, all);
    tqrec_rev(0, all);
    tqrec.rot = 0;
}

void tqrec_main(uint8_t still)
{
    tqrec_t *r = &tqrec;
    r->still = still;
    if (!r->go) {
        tqrec_hdr_t h;
        if (tqrec_app_values(&h)) {
            r->base = (uint16_t) ((h.off_clamp > 16u) ? (h.off_clamp - 16u) : 0u);
            r->go = 1u;
        }
    }
    // the queue: a full one marks the segment (a ms of a Save's freeze, or before the boot zero, was not to be kept)
    if (tqrec_qlost) {
        tqrec_qlost = 0;
        if (r->go && !r->hold) r->lost = 1u;
    }
    while (tqrec_qr != tqrec_qw) {
        uint32_t i = tqrec_qr & (TQREC_Q - 1u);
        tqrec_ms(tqrec_q[i], tqrec_qb[i]);
        tqrec_qr = (uint8_t) (tqrec_qr + 1u);
    }
    // the ring goes on behind the window (it reaches it again only after the whole ring, 28.3 s)
    if (r->rot) tqrec_rotate();
}

TQREC_CODE uint8_t tqrec_unsaved(void)
{
    return tqrec.n ? 1u : 0u;
}

// the area's scan (the session: the ride record's, for the blocks' index), the ring empty
void tqrec_boot(uint16_t session)
{
    tqrec_empty();
    rec_store_boot(session);
}

TQREC_CODE void tqrec_save_start(uint32_t now_ms, uint16_t session)
{
    tqrec_t *r = &tqrec;
    r->hold = 1u;
    if (r->rot) tqrec_rotate();
    // review F2: a FAILED Save gives the segment back as it was (tqrec_save_step): n before the window and the cut;
    // a window that went round stays one, now in time order (its newest period, the one being written, in slot 9)
    r->sv_n0 = r->n;
    r->sv_undo = (uint8_t) (r->paused & r->pfull);
    if (r->paused) {
        // the window's complete periods (the one being written, and when the window went round its oldest, not)
        uint32_t c = r->pwin;
        if (r->pfull) {
            c = TQREC_WINDOW - 1u;
            r->rot_base = r->pw;
            r->rot_k = (uint8_t) (r->pwin + 1u);
            tqrec_rotate();
        }
        tqrec_grow(c);
        r->w = (uint16_t) tqrec_slot(c);
    }
    // the newest part that fits (whole periods)
    uint32_t cut = 0, len;
    while (rec_pages(len = r->n) > rec_free()) { tqrec_drop(); cut = 1u; }
    tqrec_hdr_t *h = rec_save_hdr(session);
    (void) tqrec_app_values(h);
    h->recipe = TQREC_STROKES;
    h->source = TQREC_SRC_STROKES;
    h->flags = (uint8_t) ((cut ? TQREC_F_CUT : 0u) | (r->lost ? TQREC_F_LOST : 0u));
    h->data_len = (uint16_t) len;
    h->dur = (uint16_t) (len / TQREC_PERIOD);
    h->trig_ms = now_ms - h->dur * 100u;        // (E2: the data's start by its length; E3's states know the instant)
    rec_save_start(now_ms);
}

// one main-loop pass of the Save: the store's, then the ring freed (or given back as it was)
TQREC_CODE uint8_t tqrec_save_step(uint32_t now_ms, uint8_t still)
{
    tqrec_t *r = &tqrec;
    uint8_t a = rec_save_step(now_ms, still);
    if (a == TQREC_DONE_OK) {
        tqrec_empty();
    } else if (a == TQREC_DONE_FAIL) {
        r->n = r->sv_n0;
        if (r->sv_undo) r->pwin = TQREC_WINDOW - 1u;
    }
    if (a != TQREC_RUNNING) r->hold = 0;
    return a;
}
