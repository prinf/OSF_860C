// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: THE RING AND THE STROKES FORMATTER (rec_ring.c; TQ_WAVE_REC builds, VARIANT=reg-rel-tqrec,
 * alone). ebike-docs specs/recording-cards-contract.md; research/g1-engine-design-2026-12-10.md is the design.
 *
 * THE BORDER. This unit owns the window's data in RAM: the ring of frames, and for STROKES the ms queue SysTick fills
 * and the formatter that makes frames of it. It knows no state, no command, no flash address. The engine (rec_engine.c)
 * starts it, polls it and stops it; the sampler (rec_sample.c) puts its frames in; rec_store.c reads the bytes to save
 * through tqrec_seg(). It calls nothing but the two hooks the firmware provides (below). Recording only: nothing here
 * changes what the motor does.
 *
 * TWO WRITERS, one at a time (`on`): the formatter in the main loop (STROKES), or the sampler in SysTick, which writes
 * its frame straight into the ring. The main loop reads what they write only where one load is enough (the count), or
 * after it has set `on` to 0.
 *
 * THE QUEUE (STROKES; the hub's cost ruling (A), 2026-12-09): while a window is being recorded SysTick queues each ms
 * (tqrec_tick: the 12 ADC bits and the events) in a 32-entry FIFO; the main loop (rec_ring_poll, every pass) takes them
 * out in order and formats them. Otherwise SysTick tests one byte. A ms that finds the queue full is not kept: the window is marked
 * LOST (the block's flags bit 1), never silently; so is a page operation in it (rec_ring_hole: SysTick masked).
 *
 * THE RING (RAM, 7,936 B in the NOLOAD section .l2_ram behind .bss) holds COMPLETE frames only, as many whole ones as
 * fit, so none lies across its end. STROKES: a frame is a record of 100 ms = ten 16-bit words (one per 10 ms: bits 0-7 the mean torque t8, 8-11 the ms 0-9 of a reference PAS edge in the
 * 10 ms, 15 = none, 12-13 the PAS index mod 4, 14 a 0x80 reset, 15 the brake) and an 8 B status (0: the PAS index 0-19
 * since the window began or the last reset | the count of live norms << 5; 1: q in counts / 4; 2: erps / 2; 3: the
 * battery target; 4-7: get_pedal_torque's live norms of the 25 ms cycles in the record, 0xFF none). 283 records.
 *   t8 = clamp(raw10 - base, 0, 255), base = the boot zero (offset_init clamped to offset_set +- 60, as the report
 *   path) - 16.
 */
#ifndef REC_RING_H_
#define REC_RING_H_

#include <stdint.h>

#define REC_FENCE() __asm volatile ("" ::: "memory")       // the compiler's order: what SysTick
                                                        // needs is written before `on` is set, what it writes is read after `on` is 0
#include "rec_store.h"    // tqrec_hdr_t (tqrec_app_values)

#define TQREC_STROKES           1u                      // the recipe id
#if DIAG_ACT
#define TQREC_RING_BYTES        7504u                   // L2 (573) ALONE (the hub's re-ruling (alpha), 2026-12-13): 250 frames of
                                                        // recipe 8 (cards 26, 27 whole); a larger window is refused at the ARM
#else
#define TQREC_RING_BYTES        7936u                   // the contract's ring
#endif
#define TQREC_PERIOD            28u                     // STROKES: 10 words + the status = 100 ms
#define TQREC_STROKES_CAP       (283u * TQREC_PERIOD)   // 7,924 B (28.3 s)
enum { REC_RING_OFF, REC_RING_STROKES, REC_RING_FRAMES, REC_RING_PWM };        // `on`: who writes (PWM: rec_pwm.h)

// the ms events SysTick hands over (systick.c)
#define TQREC_EV_EDGE           0x01u   // a reference edge (ui8_pas_new_transition = 1)
#define TQREC_EV_RESET          0x02u   // a 0x80 reset (back-pedal or the stop timeout)
#define TQREC_EV_BRAKE          0x04u   // the brake

typedef struct {
    // the bytes first: Thumb-1 reaches a byte field at most 31 B from the base in one load
    volatile uint8_t on;        // REC_RING_*
    uint8_t  f;                 // a frame's bytes
    volatile uint8_t live_w;    // get_pedal_torque's live norms (the main loop's staging)
    uint8_t  live_r;
    volatile uint8_t qw, qr;    // the queue: SysTick writes at qw, the main loop reads at qr
    volatile uint8_t qlost;     // a ms found it full
    uint8_t  po;                // the byte in the record (rec_ring_start clears from here to live)
    uint8_t  ms10;              // the ms in the 10 ms
    uint8_t  edge_ms;           // the edge's ms, 15 = none
    uint8_t  wfl;               // reset / brake in the 10 ms
    uint8_t  eidx;              // the PAS index (0-19)
    uint16_t w;                 // where the next frame goes
    uint16_t n;                 // bytes held: the n bytes before w
    uint16_t cap;               // the ring's bytes in whole frames
    uint16_t sum;               // the 10 ms sum
    uint16_t base;              // t8's zero
    volatile uint32_t ms;       // STROKES: the ms queued since the start (SysTick)
    uint32_t cnt;               // the frames completed since the start
    uint32_t end;               // the sampler: no frame from this one on
    uint32_t hole;              // 0, or: ms were lost in frame hole - 2 or hole - 1 (the latest loss)
    volatile uint8_t live[8];
    uint8_t  rec[TQREC_PERIOD]; // the record being written (complete: into the ring)
} tqrec_t;
extern tqrec_t tqrec;
extern uint8_t tqrec_ring[TQREC_RING_BYTES] __attribute__((aligned(8)));     // (as defined: the PWM ring's words)

// the queue's entries: the 12 ADC bits | TQREC_EV_* << 12 (tqrec.qw / qr run mod 256, the entry mod 32)
#define TQREC_Q                 32u
extern volatile uint16_t tqrec_q[TQREC_Q];

// SysTick, every ms (systick.c), after the torque reading and the brake: the ms queued while a window is recorded; a full
// queue keeps nothing and says so. Inline: its cycles are counted (tqrec_cost.py)
static inline void tqrec_tick(uint32_t raw12, uint32_t ev)
{
    tqrec_t *r = &tqrec;
    if (r->on != REC_RING_STROKES) return;
    uint32_t w = r->qw;
    if ((uint8_t) (w - r->qr) >= TQREC_Q) { r->qlost = 1u; return; }
    tqrec_q[w & (TQREC_Q - 1u)] = (uint16_t) (raw12 | (ev << 12));
    r->qw = (uint8_t) (w + 1u);
    r->ms++;
}
// provided by systick.c (the host tests: their own): q / 4 | erps / 2 << 8 | target << 16, each clamped to 255
uint32_t tqrec_status_vals(void);
// the main loop's staging (ebike_app.c): get_pedal_torque's live norm
void tqrec_stage_live(uint16_t norm);
// provided by ebike_app.c (the host tests: their own): the header's off_raw, off_clamp, vbat, level, mode; returns 1
// once the boot zero is taken (3 s)
uint32_t tqrec_app_values(tqrec_hdr_t *h);

// the engine's side (the main loop)
// an empty ring, recording from the next ms: frames of `frame` bytes from the sampler; 0: STROKES' records
void rec_ring_start(uint32_t frame, uint16_t off_clamp);
static inline void rec_ring_until(uint32_t end) { tqrec.end = end; }    // the window ends before this frame
void rec_ring_poll(void);                   // every pass: the queued ms formatted
// a frame's writer: where it goes; it is written. The sampler asks first if the window takes one more: past its end the
// slot is a full window's oldest frame (STROKES: the pass that formats the last record stops the ring). Inline: cycles counted
static inline uint32_t rec_ring_room(void) { return tqrec.cnt < tqrec.end; }
static inline uint8_t *rec_ring_slot(void) { return &tqrec_ring[tqrec.w]; }
static inline void rec_ring_put(void)
{
    tqrec_t *r = &tqrec;
    uint32_t f = r->f, cap = r->cap, w = r->w + f, n = r->n + f;
    r->w = (uint16_t) ((w >= cap) ? 0u : w);
    r->n = (uint16_t) ((n > cap) ? cap : n);
    r->cnt++;
}
void rec_ring_stop(void);                   // frozen: the window stays as it is
// frozen, the window the frames first ... end - 1 (counted from the start): what the ring still holds of them. Returns
// the window's first frame
uint32_t rec_ring_window(uint32_t first, uint32_t end);
// what the ring holds, for the engine: the frames completed since the start; the bytes kept (after rec_ring_window: the
// window's); ms were lost in the window from frame `first` on; the instant now; the frame
// the instant `at` belongs to: STROKES the record of the ms (1 = the first queued), else the next frame to be sampled
static inline uint32_t rec_ring_count(void) { return tqrec.cnt; }
static inline uint32_t rec_ring_bytes(void) { return tqrec.n; }
static inline uint32_t rec_ring_lost(uint32_t first) { return tqrec.hole > first; }
static inline uint32_t rec_ring_now(void) { return (tqrec.on == REC_RING_FRAMES) ? tqrec.cnt : tqrec.ms; }
static inline uint32_t rec_ring_frame_at(uint32_t at) { return (tqrec.on == REC_RING_FRAMES) ? at : (at ? at - 1u : 0u) / 100u; }
// ms are lost here: a page operation (diag.c, SysTick is masked), a full queue
static inline void rec_ring_hole(void) { if (tqrec.on) tqrec.hole = tqrec.cnt + 2u; }

#endif /* REC_RING_H_ */
