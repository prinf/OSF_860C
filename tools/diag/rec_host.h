// SPDX-License-Identifier: GPL-3.0-only
// rec_host.h - the ring and the store driven by hand, without the card (rec_engine.c): for the host tools that want a
// block of a scripted ride (tqrec_test.c, tqrec_reply_gen.c). The ring is always recording but during a Save
#ifndef REC_HOST_H_
#define REC_HOST_H_
#include "rec_catalogue.h"
#include "rec_ring.h"
#define RH_SESSION 0x1234u
#define RH_OFF     241u
static void rh_boot(void) { rec_store_boot(RH_SESSION); rec_ring_start(0, RH_OFF); }
static void rh_save_start(uint32_t now_ms)
{
    tqrec_hdr_t *h = rec_save_hdr(RH_SESSION);
    rec_ring_stop();
    (void) tqrec_app_values(h);
    h->recipe = TQREC_STROKES;
    h->source = REC_SRC_FORMATTER;
    h->flags = tqrec.hole ? TQREC_F_LOST : 0u;
    h->data_len = tqrec.n;
    h->dur = (uint16_t) (tqrec.n / TQREC_PERIOD);
    h->trig_ms = now_ms - h->dur * 100u;
    rec_save_start(now_ms);
}
// done: a new window; failed: the window as it was, still frozen
static uint8_t rh_save_step(uint32_t now_ms, uint8_t still)
{
    uint8_t a = rec_save_step(now_ms, still);
    if (a == TQREC_DONE_OK) rec_ring_start(0, RH_OFF);
    return a;
}
#endif
