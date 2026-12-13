#pragma once
/*
 * recmodel: a stand-in for a motor with recording cards, at the level of the DIAG frame (ebike-docs
 * specs/recording-cards-contract.md sections 1-4, G1: REC_ARM, REC_DROP, page 6, the generic trigger, the states with
 * every transition, the self-save; section 8, G2: REC_DELETE, page 7).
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

// G2: one block in the area
typedef struct { uint16_t session, crc, dur, minutes; uint8_t index, card, recipe, pages, at; } rm_block_t;
// the area's pages, page 0 its own: 57 on motors 537 / 545; a build may set it (the motor's lockstep test for 549:
// -DRM_AREA=52, 2026-12-12)
#ifndef RM_AREA
#define RM_AREA 57
#endif

typedef struct {
  // the image
  int16_t level;            // the recorder level (v0); 0: a motor without cards (page 6 ten zeros, 7-9 answered 4)
  int16_t free;             // the free area pages (v7); -1 the area not ready
  uint8_t only;             // 0: every recipe of its level; else the one recipe it carries, every other ARM answered 7
                            // (contract 10.6: the shadow image 561, level 3, recipe 8 alone; no wire bit for it)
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
  uint8_t windows;          // a recipe sized by its windows: the windows recorded so far (RECORDING)
  uint8_t page_i, fails;    // SAVING: the page written next (the area page last), the read-back failures of this window
  bool stop_needed;         // G1: always (flags bit 0)
  int16_t result, session, block, wd_gap;
  // G2 (rm_g2): page 7 and REC_DELETE (section 8); .free is then the longest run of free pages
  bool g2;
  rm_block_t blk[RM_AREA];  // by age, the newest last
  uint8_t nblk;
  uint16_t minutes;         // the armed card's P2-3
  uint32_t del_ms;          // a delete taken: the erase still to come; 0: none
  uint8_t del_i;
  // what the test injects
  uint32_t erase_ms;        // how long a delete takes
  bool arm2_hold;           // arming 2 with a hold taken (a later phase's; G1 refuses it)
  uint8_t fail_next;        // the next n page writes do not read back
  int moved_saves;          // counts 5 -> 4 (the bike moved while saving)
} rm_t;

typedef struct {
  bool still;               // diag_standstill() in this pass
  bool cond;                // the armed card's comparison holds in this pass
} rm_in_t;

void rm_init(rm_t *m, int16_t level, int16_t free_pages);
void rm_g2(rm_t *m);       // it has page 7 and REC_DELETE, its area empty
bool rm_block(rm_t *m, uint8_t card, uint8_t pages, uint16_t dur, uint16_t minutes); // one more block saved; false: no room
// one DIAG request (rq: payload bytes 0 .. n-1: cmd, arg, seq, page, then P0 ...): writes the 24 reply payload bytes
// (seq echo, status, page, gen, ten int16 LE) and returns 24
uint8_t rm_request(rm_t *m, const uint8_t *rq, uint8_t n, const rm_in_t *in, uint8_t *reply);
// one 5 ms pass
void rm_pass(rm_t *m, const rm_in_t *in);
// page 6 as the motor holds it now
void rm_page6(const rm_t *m, int16_t v[10]);
// page 7: the n-th block, newest first
void rm_page7(const rm_t *m, uint8_t n, int16_t v[10]);
// the recipe table the model checks ARM against (its harness compares it with the catalogue copy, tools/cards)
// source 0 pass200, 2 formatter, 3 pwmring; level: the recorder level that knows it (catalogue version 3's recipes: 2);
// windows_max > 0: sized by its windows of window_bytes, not by time (contract 9.2 / 9.4: no pre, a trigger needed)
typedef struct { uint8_t id; uint8_t source; uint16_t frame_or_bps; uint8_t pmin, pmax, level; uint16_t window_bytes; uint8_t windows_max; } rm_recipe_t;
extern const rm_recipe_t rm_recipes[];
extern const uint8_t rm_nrecipes;
