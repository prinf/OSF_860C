#pragma once
/*
 * recmodel: a stand-in for a motor with recording cards, at the level of the DIAG frame (ebike-docs
 * specs/recording-cards-contract.md sections 1-4, G1: REC_ARM, REC_DROP, page 6, the generic trigger, the states with
 * every transition, the self-save).
 *
 * Module border: request payload bytes in, the reply payload out, and a clock of 5 ms passes - nothing of the display
 * and nothing of the motor's code. The display's simulator links it (tools/ui-2026-12-06/sim.c, the steps "cards..."),
 * its own harness proves it against the contract's section 4 row by row (tools/recmodel/run.sh), and a motor host test
 * may link it as the other side of the wire. It does not know signals: each pass is told whether the bike stands still
 * and whether the armed card's trigger condition holds (the caller evaluates the comparison).
 *
 * The answer's precedence for ARM is the model's (4 form, 8 in flight, 2 a Save runs, 1 not still, 5 area not ready,
 * 7 a parameter, 5 no room): the contract names each code, not their order; the display treats each code alone.
 */
#include <stdint.h>
#include <stdbool.h>

#define RM_CMD_QUERY 0
#define RM_CMD_SAVE  4
#define RM_CMD_KIND  6
#define RM_CMD_ARM   7
#define RM_CMD_DROP  8
#define RM_CMD_DEL   9

typedef struct {
  // the image
  int16_t level;            // the recorder level (v0); 0: a motor without cards (page 6 ten zeros, 7-9 answered 4)
  int16_t free;             // the free area pages (v7); -1 the area not ready
  // the wire
  bool ref;                 // the first frame after the reset is only the reference (its seq stored, never run)
  uint8_t seen;             // the last command seq taken
  uint8_t ans;              // the answer to the last command (status high nibble)
  // a Save of the ride record: the status low nibble 5 / 6 / 7, and the ms it still runs (a multiple of 5). SAVE arg 0
  // starts one; a test starts the motor's automatic one by setting save_ms (when the motor makes it is its own rule)
  uint8_t save_state;
  uint16_t save_ms;
  // the card
  uint8_t state;            // 0-7 (contract section 4)
  uint8_t card, delay, recipe, period, pre, length, sig, mode, hold, arm_t, giveup, p1;
  uint16_t level_cmp;       // P10-11
  uint16_t pages;           // the armed window's pages
  uint32_t t_ms;            // in the state: since it began
  uint32_t false_ms, still_ms, hold_n; // WAITING: the condition false / the standstill without a break; the hold so far
  bool armed, prev_still, cut;
  uint8_t page_i, fails;    // SAVING: the page written next, the read-back failures of this window
  bool stop_needed;         // G1: always (flags bit 0)
  int16_t result, session, block, wd_gap;
  // what the test injects
  uint8_t fail_next;        // the next n page writes do not read back
  int moved_saves;          // counts 5 -> 4 (the bike moved while saving)
} rm_t;

typedef struct {
  bool still;               // diag_standstill() in this pass
  bool cond;                // the armed card's comparison holds in this pass
} rm_in_t;

void rm_init(rm_t *m, int16_t level, int16_t free_pages);
// one DIAG request (rq: payload bytes 0 .. n-1: cmd, arg, seq, page, then P0 ...): writes the 24 reply payload bytes
// (seq echo, status, page, gen, ten int16 LE) and returns 24
uint8_t rm_request(rm_t *m, const uint8_t *rq, uint8_t n, const rm_in_t *in, uint8_t *reply);
// one 5 ms pass
void rm_pass(rm_t *m, const rm_in_t *in);
// page 6 as the motor holds it now
void rm_page6(const rm_t *m, int16_t v[10]);
// the recipe table the model checks ARM against (its harness compares it with the catalogue copy, tools/cards)
typedef struct { uint8_t id; uint8_t source; uint16_t frame_or_bps; uint8_t pmin, pmax; } rm_recipe_t; // source 0 pass200, 2 formatter
extern const rm_recipe_t rm_recipes[];
extern const uint8_t rm_nrecipes;
