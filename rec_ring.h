// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: THE RING AND THE STROKES FORMATTER (rec_ring.c; TQ_WAVE_REC builds, VARIANT=reg-rel-tqrec,
 * alone). ebike-docs specs/recording-cards-contract.md; research/g1-engine-design-2026-12-10.md is the design.
 *
 * THE BORDER. This unit owns the window's data in RAM: the ms queue SysTick fills, the formatter that makes records of
 * it, the ring they go into. It knows no state, no command, no flash address. The engine (rec_engine.c) starts it,
 * polls it and stops it; rec_store.c reads the bytes to save through tqrec_seg(). It calls nothing but the two hooks the
 * firmware provides (below). Recording only: nothing here changes what the motor does.
 *
 * THE QUEUE (the hub's cost ruling (A), 2026-12-09): while a window is being recorded SysTick queues each ms (tqrec_tick:
 * the 12 ADC bits and the events) in a 32-entry FIFO; the main loop (rec_ring_poll, every pass) takes them out in order
 * and formats them. Otherwise SysTick tests one byte. A ms that finds the queue full is not kept: the window is marked
 * LOST (the block's flags bit 1), never silently; so is a page operation in the window (rec_ring_hole: SysTick masked).
 *
 * THE RING (RAM, 7,936 B in the NOLOAD section .l2_ram behind .bss) holds COMPLETE records only. STROKES: a record of
 * 100 ms = ten 16-bit words (one per 10 ms: bits 0-7 the mean torque t8, 8-11 the ms 0-9 of a reference PAS edge in the
 * 10 ms, 15 = none, 12-13 the PAS index mod 4, 14 a 0x80 reset, 15 the brake) and an 8 B status (0: the PAS index 0-19
 * since the window began or the last reset | the count of live norms << 5; 1: q in counts / 4; 2: erps / 2; 3: the
 * battery target; 4-7: get_pedal_torque's live norms of the 25 ms cycles in the record, 0xFF none). 283 records.
 *   t8 = clamp(raw10 - base, 0, 255), base = the boot zero (offset_init clamped to offset_set +- 60, as the report
 *   path) - 16.
 */
#ifndef REC_RING_H_
#define REC_RING_H_

#include <stdint.h>
#include "rec_store.h"    // tqrec_hdr_t (tqrec_app_values)

#define TQREC_STROKES           1u                      // the recipe id
#define TQREC_RING_BYTES        7936u                   // the contract's ring
#define TQREC_PERIOD            28u                     // STROKES: 10 words + the status = 100 ms
#define TQREC_STROKES_CAP       (283u * TQREC_PERIOD)   // 7,924 B (28.3 s)

// the ms events SysTick hands over (systick.c)
#define TQREC_EV_EDGE           0x01u   // a reference edge (ui8_pas_new_transition = 1)
#define TQREC_EV_RESET          0x02u   // a 0x80 reset (back-pedal or the stop timeout)
#define TQREC_EV_BRAKE          0x04u   // the brake

typedef struct {
    // the bytes first: Thumb-1 reaches a byte field at most 31 B from the base in one load
    volatile uint8_t on;        // a window is being recorded: SysTick queues, the formatter runs
    volatile uint8_t live_w;    // get_pedal_torque's live norms (the main loop's staging)
    uint8_t  live_r;
    uint8_t  lost;              // a ms of this window was not kept
    uint8_t  po;                // the byte in the record
    uint8_t  ms10;              // the ms in the 10 ms
    uint8_t  edge_ms;           // the edge's ms, 15 = none
    uint8_t  wfl;               // reset / brake in the 10 ms
    uint8_t  eidx;              // the PAS index (0-19)
    uint16_t w;                 // where the next record goes
    uint16_t n;                 // bytes held: the window is the n bytes before w
    uint16_t sum;               // the 10 ms sum
    uint16_t base;              // t8's zero
    volatile uint8_t live[8];
    uint8_t  rec[TQREC_PERIOD]; // the record being written (complete: into the ring)
} tqrec_t;
extern tqrec_t tqrec;
extern uint8_t tqrec_ring[TQREC_RING_BYTES];

// the queue: SysTick writes q / qb at qw, the main loop reads them at qr (both indexes run mod 256, the entry mod 32)
#define TQREC_Q                 32u
extern volatile uint16_t tqrec_q[TQREC_Q];
extern volatile uint8_t tqrec_qb[TQREC_Q];
extern volatile uint8_t tqrec_qw, tqrec_qr, tqrec_qlost;

// SysTick, every ms (systick.c), after the torque reading and the brake
void tqrec_tick(uint16_t raw12, uint8_t ev);
// provided by systick.c (the host tests: their own): q / 4 | erps / 2 << 8 | target << 16, each clamped to 255
uint32_t tqrec_status_vals(void);
// the main loop's staging (ebike_app.c): get_pedal_torque's live norm
void tqrec_stage_live(uint16_t norm);
// provided by ebike_app.c (the host tests: their own): the header's off_raw, off_clamp, vbat, level, mode; returns 1
// once the boot zero is taken (3 s)
uint32_t tqrec_app_values(tqrec_hdr_t *h);

// the engine's side (the main loop)
void rec_ring_start(uint16_t off_clamp);    // an empty ring, recording from the next ms
void rec_ring_poll(void);                   // every pass: the queued ms formatted
void rec_ring_stop(void);                   // frozen: the window stays as it is
static inline void rec_ring_hole(void) { tqrec.lost |= tqrec.on; }     // a page operation (diag.c): SysTick is masked

#endif /* REC_RING_H_ */
