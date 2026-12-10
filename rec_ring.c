// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: the ring and the STROKES formatter (rec_ring.h has the formats, the rules and the border).
 * Linked into VARIANT=reg-rel-tqrec alone (509); tools/diag/tqrec_test.c runs this file on the host.
 */
#ifndef DIAG_HOST
#include "main.h"
#include "diag.h"
#endif
#include <stddef.h>
#include <string.h>
#include "rec_ring.h"

tqrec_t tqrec;
#ifdef DIAG_HOST
uint8_t tqrec_ring[TQREC_RING_BYTES];
#else
uint8_t tqrec_ring[TQREC_RING_BYTES] __attribute__((section(".l2_ram"), aligned(8)));     // NOLOAD (linker.ld)
#endif
volatile uint16_t tqrec_q[TQREC_Q];

// the window's byte at o (0 = its oldest): the n bytes before w, round the ring
uint32_t tqrec_seg(uint32_t o)
{
    o += (uint32_t) tqrec.w + TQREC_STROKES_CAP - tqrec.n;
    while (o >= TQREC_STROKES_CAP) o -= TQREC_STROKES_CAP;
    return tqrec_ring[o];
}

// q / 4, erps / 2, the target (tqrec_status_vals) into p[0 ... 2]
static void tqrec_vals(uint8_t *p)
{
    uint32_t v = tqrec_status_vals();
    p[0] = (uint8_t) v;
    p[1] = (uint8_t) (v >> 8);
    p[2] = (uint8_t) (v >> 16);
}

// the ms's formatting (the main loop, from the queue)
static void tqrec_strokes(tqrec_t *r, uint32_t t8, uint32_t ev)
{
    uint32_t m = r->ms10, e = r->eidx;
    r->sum = (uint16_t) (r->sum + t8);
    r->wfl |= (uint8_t) ev;
    if (ev & TQREC_EV_EDGE) {
        if (r->edge_ms == 15u) r->edge_ms = (uint8_t) m;
        if (++e >= 20u) e = 0;
    }
    if (ev & TQREC_EV_RESET) e = 0;
    r->eidx = (uint8_t) e;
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
    // the status: the record is complete
    uint32_t lw = r->live_w, cnt = (uint8_t) (lw - r->live_r);
    if (cnt > 4u) cnt = 4u;
    r->live_r = (uint8_t) lw;
    p[20] = (uint8_t) (e | (cnt << 5));
    tqrec_vals(&p[21]);
    for (uint32_t i = 0; i < 4u; i++) p[24u + i] = (i < cnt) ? r->live[(lw - cnt + i) & 7u] : 0xFFu;
    uint32_t w = r->w;
    memcpy(&tqrec_ring[w], p, TQREC_PERIOD);
    w += TQREC_PERIOD;
    r->w = (uint16_t) ((w >= TQREC_STROKES_CAP) ? 0u : w);
    if (r->n < TQREC_STROKES_CAP) r->n = (uint16_t) (r->n + TQREC_PERIOD);
    r->cnt++;
}

// (the norm is clamped to ADC_TORQUE_SENSOR_RANGE_TARGET, 160, where it is computed)
void tqrec_stage_live(uint16_t norm)
{
    uint32_t w = tqrec.live_w;
    tqrec.live[w & 7u] = (uint8_t) norm;
    tqrec.live_w = (uint8_t) (w + 1u);
}

void rec_ring_start(uint16_t off_clamp)
{
    tqrec_t *r = &tqrec;
    r->on = 0;
    tqrec.qr = tqrec.qw;                // (nothing of a window before)
    tqrec.qlost = 0;
    memset(&r->po, 0, offsetof(tqrec_t, live) - offsetof(tqrec_t, po));
    r->edge_ms = 15u;
    r->live_r = r->live_w;
    r->base = (uint16_t) ((off_clamp > 16u) ? (off_clamp - 16u) : 0u);
    r->on = 1u;
}

void rec_ring_poll(void)
{
    tqrec_t *r = &tqrec;
    if (!r->on) return;
    if (tqrec.qlost) { tqrec.qlost = 0; rec_ring_hole(); }
    while (tqrec.qr != tqrec.qw) {
        uint32_t i = tqrec.qr & (TQREC_Q - 1u);
        uint32_t q = tqrec_q[i], ev = q >> 12;
        int32_t d = (int32_t) ((q & 0xFFFu) >> 2) - (int32_t) r->base;
        tqrec.qr = (uint8_t) (tqrec.qr + 1u);
        tqrec_strokes(r, (d < 0) ? 0u : ((d > 255) ? 255u : (uint32_t) d), ev);
    }
}

void rec_ring_stop(void)
{
    tqrec.on = 0;
}

uint32_t rec_ring_window(uint32_t first, uint32_t end)
{
    tqrec_t *r = &tqrec;
    uint32_t cnt = r->cnt, oldest = cnt - r->n / TQREC_PERIOD, w = r->w;
    r->on = 0;
    if (end > cnt) end = cnt;
    if (first < oldest) first = oldest;
    if (first > end) first = end;
    for (uint32_t i = end; i < cnt; i++) w = (w ? w : TQREC_STROKES_CAP) - TQREC_PERIOD;     // the records after the window
    r->w = (uint16_t) w;
    r->n = (uint16_t) ((end - first) * TQREC_PERIOD);
    return first;
}
