// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: THE CARD (rec_engine.c; TQ_WAVE_REC builds alone). ebike-docs specs/recording-cards-contract.md
 * sections 2 to 4 are the contract; research/g1-engine-design-2026-12-10.md the design.
 *
 * THE BORDER. This unit owns the card: its state, the commands REC_ARM, REC_DROP and REC_DELETE, pages 6 and 7, the
 * delay, the self-save's start and its retries. Main loop alone. It drives the ring (rec_ring.c), the trigger (rec_sample.c) and the store
 * (rec_store.c), and calls nothing else but tqrec_app_values(). It writes no flash itself, knows no flash address, and knows nothing of the display: a
 * card is the 16 bytes of an ARM. What it must know of the firmware it is told by its caller (diag.c): the ms clock, the
 * standstill, whether another Save runs. It never locks the drive.
 *
 * THE STATES (the contract's section 4):
 *   0 IDLE      1 DELAY     2 WAITING (a trigger)    3 RECORDING
 *               WAITING: the ring runs round; the trigger -> 3, the give-up -> 7
 *   4 PENDING   "stop to save": the window frozen; 0.5 s at a standstill with no Save running -> 5
 *   5 SAVING    a page a pass at most, the standstill checked before each page; moved or a page failed -> 4, the third
 *               failed page -> 7
 *   6 SAVED     5 s     7 FAILED 10 s
 */
#ifndef REC_ENGINE_H_
#define REC_ENGINE_H_

#include <stdint.h>
#include "rec_catalogue.h"

#define REC_CMD_ARM             7u
#define REC_CMD_DROP            8u
#define REC_CMD_DELETE          9u
#define REC_PAGE                6u      // the DIAG page
#define REC_LIST_PAGE           7u      // the blocks, one a request
#define REC_ARM_BYTES           16u     // the ARM's parameters, after the four bytes of every request

// the answers (the DIAG frame's: diag.c's ANS_* are the same numbers, checked there)
#define REC_ANS_OK              0u
#define REC_ANS_NOT_STILL       1u
#define REC_ANS_BUSY            2u
#define REC_ANS_UNKNOWN         4u
#define REC_ANS_FULL            5u      // the area not ready, or no room
#define REC_ANS_PARAM           7u
#define REC_ANS_CARD            8u      // a card in flight; a recorded window needs DROP arg 1
#define REC_ANS_NO_BLOCK        9u

enum { REC_IDLE, REC_DELAY, REC_WAITING, REC_RECORDING, REC_PENDING, REC_SAVING, REC_SAVED, REC_FAILED };

#define REC_STILL_MS            500u    // PENDING -> SAVING
#define REC_SAVED_MS            5000u
#define REC_FAILED_MS           10000u
#define REC_SAVE_TRIES          3u      // pages that fail before FAILED

#define REC_R_DROPPED           (-1)
#define REC_R_NO_TRIGGER        (-2)
#define REC_R_FLASH             (-3)

typedef struct { uint8_t id, source, frame, pmin, pmax, nsig, sig[REC_NSIG_USED]; } rec_recipe_t;       // the catalogue's
typedef struct { const rec_recipe_t *recipe; uint32_t tick; } rec_row_t;        // an ARM's recipe, its frame's ms

typedef struct {
    uint8_t  state;
    uint8_t  tries;             // pages failed in this card's saves
    uint8_t  retried;
    uint8_t  arm[REC_ARM_BYTES];    // the last accepted ARM: P0 the card id ...
    int16_t  result;            // page 6 v6
    uint16_t session;           // of this power-on
    uint16_t gap;               // the last self-save's worst watchdog gap, watchdog clock cycles
    rec_row_t row;              // the last accepted ARM's recipe
    uint32_t t0;                // the ms the state began (PENDING: the standstill; RECORDING: the trigger)
    uint32_t trig, end;         // the window, in frames since the ring's start: the trigger's frame, the end
} rec_t;
extern rec_t rec_card;
extern uint16_t rec_gap;        // the worst watchdog gap since it was cleared (diag.h diag_wdt_service)

void rec_boot(uint16_t session);            // before the watchdog: the area's scan
// one main-loop pass. saving: another Save runs. Returns 1 while the card's own save runs (the caller keeps every other
// Save out for that long)
uint8_t rec_poll(uint32_t now_ms, uint8_t still, uint8_t saving);
// a fresh command (7, 8 or 9): rx the request's payload (cmd, arg, seq, page, parameters), n its bytes; returns the answer
uint8_t rec_command(const volatile uint8_t *rx, uint32_t n, uint32_t now_ms, uint8_t still, uint8_t saving);
// page 6's ten values
void rec_page6(int16_t v[10], uint32_t now_ms, uint8_t saving);
// page 7's: the n-th block, 0 the newest
void rec_page7(int16_t v[10], uint32_t n);

#endif /* REC_ENGINE_H_ */
