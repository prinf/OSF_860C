// SPDX-License-Identifier: GPL-3.0-only
// tqrec_reply_gen.c - M48 (the road-read catch): STROKES blocks written by the REAL recorder (rec_ring.c and rec_store.c, DIAG_HOST) from a
// scripted ride whose motor reply is known, for tqrec_decode.py --reply's test (tqrec_reply_test.py).
//   tqrec_reply_gen OUT.img SPEC ...       one block per SPEC, into an empty area; OUT.img = the region (as tqrec_test's)
//   tqrec_reply_gen --from IN.img OUT.img SPEC ...   485 (the hub's ruling of 2026-12-10): the flash at power-on is IN.img
//                                          (an area another build wrote); the boot walks it and the blocks are appended
//   Built as tqrec_reply_gen (the repo's recorder, -DDIAG_BUILD_ID=537) and as tqrec_reply_gen473 (tqrec473/: the bike's)
//   SPEC  start:LAG:RISE:PHASE[:HOLD]             stand 3 s (+ PHASE ms), a start from rest, ride HOLD ms (3000), stop
//         repush:LAG:RISE:COAST:LAG2:RISE2:PHASE[:DROP]  as start, then coast COAST ms (cranks still, no target) and
//                                                 re-push; DROP (2026-12-10, outing 2's 2 s coasts): the target and the
//                                                 reply stay up for the coast's first DROP ms (the firmware's drop when
//                                                 pedalling stops, Part A: 149-285 ms), then 0
//         none:HOLD                               stand 3 s, pedal HOLD ms with the target never leaving 0, stop
//         kind:K                                  (473's recorder only, tqrec473/: G1-0's has no kinds) the kind K armed
//                                                 (1 STROKES, 2 RAW, 3 EDGES), stand 3 s, a start held 2 s, stop: the
//                                                 decoder test's three-kind image (G1-0, the hub's ruling (a) of 2026-12-10)
//         inpush:HOLD1:COAST:LAG2:RISE2           the delta review's D1: stand 3 s, a start (LAG 20, RISE 190) held HOLD1
//                                                 ms, a coast of COAST ms, a re-push held 3 s: with HOLD1 over the ring
//                                                 (29.1 s) the block is a wrapped ring that STARTS inside the first push
// The scripted reply of each push: the battery target 0 -> 80 at t0 (150 ms after the push and the first PAS edge);
// q (counts / 4) 0 until t0 + LAG, then linear to its plateau 200 over RISE ms; erps / 2 the same shape to 120. So the
// true catch (q at 95 % of its plateau, from t0) is LAG + 0.95 RISE ms. Each push is held 3 s after t0 (start: HOLD).
// Every ms goes through tqrec_tick and the main loop's drain, as SysTick and the main loop; the status values come from
// tqrec_status_vals (here: the script).
#define DIAG_HOST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "diag_store.h"
#ifdef REC_GEN473                    // the bike's recorder (tqrec473/)
#include "tq_rec.h"
#else
#include "rec_host.h"
#endif
#include "crc16_extract.inc"
#include "diag_crc_extract.inc"
#ifdef REC_STORE_H_                 // the repo's recorder (form 3); without it 473's (tqrec473/)
#define TQREC_BOOT() rh_boot()
#define TQREC_MAIN(still) ((void) (still), rec_ring_poll())
#define TQREC_HELD() (tqrec.n != 0u)
#define TQREC_START(now) rh_save_start(now)
#define TQREC_STEP(now) rh_save_step(now, 1)
#define TQREC_FITS() rec_fits(1u)
#define DIAG_PASS(n) do { if (!(n) || ((n) > 256u)) { printf("FAIL: a checksum of %u B in one call\n", (unsigned) (n)); exit(1); } } while (0)
#include "diag_slice_extract.inc"
#else
#define TQREC_BOOT() (tqrec_boot(), tqrec_main(1))
#define TQREC_MAIN(still) tqrec_main((uint8_t) (still))
#define TQREC_HELD() tqrec_unsaved()
#define TQREC_START(now) tqrec_save_start(now, 0x1234u)
#define TQREC_STEP(now) tqrec_save_step(now, 1)
#define TQREC_FITS() tqrec_fits()
#endif
#ifndef DIAG_BUILD_ID
#define DIAG_BUILD_ID 473           // as tq_rec.c's own default (tqrec_reply_gen is built with -DDIAG_BUILD_ID=537)
#endif

uint8_t diag_host_flash[DIAG_FLASH_END - DIAG_FLASH_START] __attribute__((aligned(256)));
uint8_t diag_host_low[DIAG_FLASH_START - DIAG_LOW_BASE] __attribute__((aligned(256)));
bool diag_flash_page(uint32_t addr, const uint32_t *src)
{
    if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END) || (addr & 255u)) return false;
    uint8_t *p = &diag_host_flash[addr - DIAG_FLASH_START];
    if (src) memcpy(p, src, 256); else memset(p, 0xFF, 256);
    return true;
}
void diag_flash_read_begin(void) { }
bool diag_flash_read_ok(void) { return true; }

static uint32_t q4, erps2, target;
uint32_t tqrec_status_vals(void) { return q4 | (erps2 << 8) | (target << 16); }
uint32_t tqrec_app_values(tqrec_hdr_t *h)
{
    h->off_raw = 241; h->off_clamp = 241; h->mode = 1;
#ifdef REC_STORE_H_
    h->vbat = 3650; h->level = 7;
#else
    h->off_set = 230; h->range = 160; h->assist = 7;
#endif
    return 1;
}
#define REST10 241u         // the torque at rest (raw 10 bits: the boot zero)
#define PUSH10 301u         // an ordinary push

static uint32_t now = 1000;
static void ms(uint32_t raw10, uint32_t ev, uint32_t still)
{
    tqrec_tick((uint16_t) (raw10 << 2), (uint8_t) ev);
    TQREC_MAIN(still);
    now++;
}
static void stand(uint32_t n, uint32_t still)
{
    q4 = erps2 = target = 0;
    for (uint32_t i = 0; i < n; i++) ms(REST10, 0, still);
}
// a push: 150 ms of pedalling before t0, then the reply, held 3 s after t0
static uint32_t no_target;
#ifndef TQREC_EV_CAD
#define TQREC_EV_CAD 0u             // G1-0's recorder has no cadence bit (473's, tqrec473/, has: STROKES ignores it)
#endif
static void push(uint32_t lag, uint32_t rise, uint32_t hold)
{
    for (uint32_t i = 0; i < 150u + hold; i++) {
        uint32_t ev = TQREC_EV_CAD | (((i % 50u) == 0u) ? TQREC_EV_EDGE : 0u);
        if (i < 150u) { target = 0; q4 = erps2 = 0; }
        else {
            uint32_t t = i - 150u;
            target = no_target ? 0u : 80u;
            uint32_t f = (t <= lag) ? 0u : ((t - lag >= rise) ? 1000u : ((t - lag) * 1000u) / rise);
            q4 = no_target ? 0u : (200u * f) / 1000u;
            erps2 = no_target ? 0u : (120u * f) / 1000u;
        }
        ms(PUSH10, ev, 0);
    }
}
static int save(void)
{
    if (!TQREC_HELD() || !TQREC_FITS()) return 0;
    TQREC_START(now);
    for (uint32_t i = 0; i < 100000u; i++) {
        now++;
        uint8_t r = TQREC_STEP(now);
        if (r != TQREC_RUNNING) return r == TQREC_DONE_OK;
    }
    return 0;
}

int main(int argc, char **argv)
{
    memset(diag_host_flash, 0xFF, sizeof diag_host_flash);
    if ((argc >= 3) && !strcmp(argv[1], "--from")) {
        FILE *g = fopen(argv[2], "rb");
        if (!g || (fread(diag_host_flash, 1, sizeof diag_host_flash, g) != sizeof diag_host_flash)) { printf("cannot read %s\n", argv[2]); return 2; }
        fclose(g);
        argc -= 2;
        argv += 2;
    }
    if (argc < 3) { printf("usage: tqrec_reply_gen [--from IN.img] OUT.img SPEC ...\n"); return 2; }
    memset(&tqrec, 0, sizeof tqrec);
    memset(&tqrec_a, 0, sizeof tqrec_a);
    TQREC_BOOT();
    for (int a = 2; a < argc; a++) {
        unsigned lag, rise, coast = 0, lag2 = 0, rise2 = 0, phase, hold = 3000u, drop = 0;
        int rp = 0, n;
        no_target = 0;
        if (((n = sscanf(argv[a], "start:%u:%u:%u:%u", &lag, &rise, &phase, &hold)) == 3) || (n == 4)) rp = 0;
        else if (sscanf(argv[a], "none:%u", &hold) == 1) { lag = rise = phase = 0; no_target = 1; }
        else if (((n = sscanf(argv[a], "repush:%u:%u:%u:%u:%u:%u:%u", &lag, &rise, &coast, &lag2, &rise2, &phase, &drop)) == 6) || (n == 7)) rp = 1;
        else if (sscanf(argv[a], "inpush:%u:%u:%u:%u", &hold, &coast, &lag2, &rise2) == 4) { lag = 20u; rise = 190u; phase = 0; rp = 1; }
#ifdef TQREC_EDGES
        else if ((sscanf(argv[a], "kind:%u", &phase) == 1) && (phase >= TQREC_STROKES) && (phase <= TQREC_EDGES)) {
            tqrec_arm((uint8_t) phase);
            lag = 20u; rise = 190u; phase = 0; hold = 2000u;
        }
#endif
        else { printf("tqrec_reply_gen: bad spec %s\n", argv[a]); return 2; }
        stand(3000u + phase, 1);                // at rest: the ring pauses after 2 s and keeps the last second
        push(lag, rise, hold);
        if (rp) {
            if (drop > coast) drop = coast;
            for (uint32_t i = 0; i < drop; i++) ms(REST10, 0, 0);   // DROP: the reply still up (q4 / erps2 / target held)
            stand(coast - drop, 0);             // the coast: rolling (not still), cranks still, no target
            push(lag2, rise2, 3000u);
        }
        stand(500u, 0);                         // stop pedalling, roll to a stop
        stand(300u, 1);
        if (!save()) { printf("tqrec_reply_gen: the Save of %s failed\n", argv[a]); return 1; }
    }
    FILE *f = fopen(argv[1], "wb");
    if (!f || (fwrite(diag_host_flash, 1, sizeof diag_host_flash, f) != sizeof diag_host_flash)) { printf("cannot write %s\n", argv[1]); return 2; }
    fclose(f);
    printf("tqrec_reply_gen (build %d): %d blocks into %s\n", DIAG_BUILD_ID, argc - 2, argv[1]);
    return 0;
}
