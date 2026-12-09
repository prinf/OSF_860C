// SPDX-License-Identifier: GPL-3.0-only
// M48: the world tqrec_frame_tu.c's two builds (ref = 469's diag.c text, new = 465's) read and write
#ifndef TQREC_FRAME_H_
#define TQREC_FRAME_H_
#include <stdint.h>

typedef struct {
    uint8_t state, phase, still;
    uint8_t sys_state;          // ebike_app.c's ui8_m_system_state (bit 0 ERROR_NOT_INIT)
    uint32_t passes_on, now, session;
    int seal_calls, save_calls;
    uint8_t save_args[4];
} frame_world_t;

uint8_t ref_exec(frame_world_t *w, uint8_t cmd, uint8_t arg);
uint8_t new_exec(frame_world_t *w, uint8_t cmd, uint8_t arg);
uint8_t ref_task(frame_world_t *w);
uint8_t new_task(frame_world_t *w);
uint32_t new_rec_phase(void);
uint8_t new_frame(frame_world_t *w, const uint8_t *rx, uint8_t len, uint8_t *tx);
void new_reset(void);
void new_seq_reset(void);
#endif
