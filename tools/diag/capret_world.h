// SPDX-License-Identifier: GPL-3.0-only
// M33: what the type-5 frame's code reads and changes (capret_frame_tu.c, capret_test.c)
#ifndef CAPRET_WORLD_H_
#define CAPRET_WORLD_H_
#include <stdint.h>
typedef struct {
    uint8_t  state, answer, gen;
    uint8_t  phase, slot_valid[2];
    uint8_t  stored_seq, base_taken;
    uint32_t passes_on;
    uint8_t  still, calib, sys;
    uint16_t sectors[6], hall_err, irq0, irq1, stack;
    uint32_t ms;
    int      seal_calls, save_calls;
    uint8_t  save_args[4];          // do_summary, do_capture, slot, manual of the last diag_save_start
    int8_t   cur_place;             // gen commit: the place of this power-on's newest record (-1 none) and its gen
    uint32_t cur_gen;
} capret_world_t;
void    ref_put(const capret_world_t *w);
void    ref_take(capret_world_t *w);
uint8_t ref_frame(const uint8_t *rx, uint8_t len, uint8_t *tx);
void    new_put(const capret_world_t *w);
void    new_take(capret_world_t *w);
uint8_t new_frame(const uint8_t *rx, uint8_t len, uint8_t *tx);
#endif
