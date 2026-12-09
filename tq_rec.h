// SPDX-License-Identifier: GPL-3.0-only
/*
 * M48: the torque recorder (TQ_WAVE_REC; build 473 alone; 465 its first, archived). ebike-docs specs/display-motor-contract.md, "DIAG type 5:
 * the torque recorder" (the link: cmd 6, SAVE arg 2, page 5, answers 5 / 6) and research/foc/m48-torque-recorder-note-
 * 2026-12-09.md (the design). Recording only: nothing here changes what the motor does.
 *
 * THE QUEUE (the hub's cost ruling (A), 2026-12-09): SysTick only queues each ms (tqrec_tick: the 12 ADC bits and the
 * events) in a 32-entry FIFO; the main loop (tqrec_main, every pass) takes them out in order and formats them. A ms
 * that finds the queue full is not kept: the segment's LOST flag is set (the block's flags bit 2), never silently.
 *
 * THE RING (RAM, 8 KB in the NOLOAD section .l2_ram behind .bss). The main loop writes the armed kind, ms by ms from the
 * queue:
 *   STROKES  a period of 100 ms = ten 16-bit words (one per 10 ms: bits 0-7 the mean torque t8, 8-11 the ms 0-9 of a
 *            reference PAS edge in the 10 ms, 15 = none, 12-13 the PAS index mod 4, 14 a 0x80 reset, 15 the brake) and
 *            an 8 B status (0: the PAS index 0-19 | the count of live norms << 5; 1: q in counts / 4; 2: erps / 2;
 *            3: the battery target; 4-7: get_pedal_torque's live norms of the 25 ms cycles in the period, 0xFF none).
 *            291 periods (8,148 B, 29.1 s). After 2 s at a standstill the ring PAUSES: the next periods go round a
 *            window of 10 periods (1 s) until a PAS edge or a start; the window is then put in time order by the main
 *            loop (tqrec_main), so the second before the first edge is kept. A segment starts paused (empty).
 *   EDGES    one 4 B record per reference PAS edge k, written at edge k+1: (0) the ms from k to k+1, 1-254 (254 = 254 or
 *            more), (1) the norm new_torque_sample stored at edge k+1, the interval's CLOSING edge (0xFF: none seen;
 *            473: was "for edge k", which the records do not hold - tools/diag/tqbench.py), (2) the mean t8 of the ms
 *            after k up to k+1, (3) their minimum. After every 20th edge a 5 B status: (0) 0, (1) the turns since the last
 *            reset | the brake << 5, (2) q / 4, (3) erps / 2, (4) the target. A reset (back-pedal 1, the stop timeout
 *            2) or a brake change (3 on, 4 off) while an interval is open: (0) 0xFF, (1) the reason, (2) t8 now, (3)
 *            the ms since the edge / 4. Nothing while the cranks stand. 8,160 B (96 turns); when the ring is full the
 *            oldest WHOLE records are dropped, so the block starts at a record.
 *   RAW      2 B a ms: bits 0-11 the ADC's 12 bits, 12 a reference edge, 13 a 0x80 reset, 14 the brake, 15 the half.
 *            Half A (bit 15 = 0) at a standstill, half B (1) while the cadence is above 0; each keeps its last second
 *            (2,000 B). In the block: half A, then half B, each in time order.
 *   t8 = clamp(raw10 - base, 0, 255), base = the boot zero (offset_init clamped to offset_set +- 60, as the report
 *   path) - 16. Nothing is recorded before the boot zero is known (the first 3 s).
 *
 * THE CODE PAGES (flash 0x1000C000 ... 0x1000C3FF, 4 pages; linker.ld's section .tqrec_code, 473 only): the cold part
 * of this file's code (the block Save, page 5; TQREC_CODE in tq_rec.c), so that the image fits (hub ruling (b),
 * 2026-12-09). Nothing writes them at run time: tqrec_flash refuses every address below the area.
 * THE AREA (flash TQREC_AREA_BASE ... 0x100101FF, the retired capture slots behind the code pages: 62 pages from
 * 0x1000C400; the base is ONE constant, the page count follows from it). Page 0 = the area page (magic,
 * epoch, build, form, crc16 at 254). Blocks from page 1, appended, each a 32 B header (below) and its data, padded to
 * whole pages with 0xFF. A block is written with its first page (the header) LAST, after a gap of
 * DIAG_SAVE_PAGE_GAP_MS before every page, each page re-checked at a standstill, then read back. The boot walk finds
 * the append point. An ERASED area page = an empty area: the first block writes the area page (epoch = one above
 * every epoch in the old headers). Any other area page that does not check = NOT READY (P5.2 = -1, SAVE arg 2
 * answered 5). Nothing here erases or writes outside the area (tqrec_flash refuses it); nothing but the probe step
 * (the hub's hubmon2 patch, through the mailbox below) empties it.
 *
 * THE ERASE MAILBOX (the hub's ruling of 2026-12-09: the FIRMWARE erases the area page, never the probe's loader).
 * tqrec_mbox, 8 B of .bss (zero at every boot; not NOLOAD). hubmon2 writes the request as two aligned words, the
 * second FIRST: +4 the check value of the area page as the hub's kept dump holds it, with +6 answer 0; then +0 the
 * key, TQREC_ERASE_KEY = the magic in its high half and the magic's complement in its low half. The main loop
 * (tqrec_erase_poll, every pass, before anything else of the recorder) acts on a non-zero key only, once: it refuses
 * unless the key is right (answer BAD: a wrong magic or a wrong complement), the bike stands with the drive off
 * (NOT_STILL), no Save of any kind runs (SAVING), and the check value recomputed FROM FLASH NOW equals the request's
 * (CHANGED); then it erases exactly the area page through tqrec_flash (its guard), reads it back erased (else FAILED)
 * and starts an empty area (a new epoch: next 1, blocks 0) without touching the ring. Every use, accepted or refused,
 * zeroes the key and the check value and leaves the answer word: TQREC_ERASE_ANS | the reason (below), read back by
 * hubmon2.
 * THE CHECK VALUE = diag_crc(diag_crc(0xFFFF, page + 128, 128), page, 128): the crc of the page with its halves
 * swapped. Not the crc of the 256 B in order: a valid area page ends in its own crc, and a crc over a message with its
 * crc appended is 0 for EVERY valid page (found by the host test), so it would not tell one epoch's page from another.
 */
#ifndef TQ_REC_H_
#define TQ_REC_H_

#include <stdint.h>

#define TQREC_STROKES           1u
#define TQREC_RAW               2u
#define TQREC_EDGES             3u

#define TQREC_RING_BYTES        8192u
#define TQREC_PERIOD            28u                     // STROKES: 10 words + the status = 100 ms
#define TQREC_STROKES_CAP       (291u * TQREC_PERIOD)   // 8,148 B: a full ring and its header fit 32 pages
#define TQREC_EDGES_CAP         8160u                   // 96 turns of 85 B
#define TQREC_RAW_HALF          2000u                   // 1 s
#define TQREC_WINDOW            10u                     // periods of the pause window (1 s)
#define TQREC_PAUSE_AFTER       20u                     // periods at a standstill before the ring pauses (2 s)

// the ms events SysTick hands over (systick.c)
#define TQREC_EV_EDGE           0x01u   // a reference edge (ui8_pas_new_transition = 1)
#define TQREC_EV_RESET          0x02u   // a 0x80 reset (back-pedal or the stop timeout)
#define TQREC_EV_BRAKE          0x04u   // the brake
#define TQREC_EV_CAD            0x08u   // the cadence reading is above 0
#define TQREC_EV_BACK           0x10u   // the reset is a back-pedal

#define TQREC_CODE_BASE         0x1000C000u                                     // linker.ld's TQCODE (473 only)
#define TQREC_AREA_BASE         0x1000C400u                                     // THE one place of the area's start
#define TQREC_AREA_END          0x10010200u                                     // exclusive: the ride summary's page
#define TQREC_AREA_PAGES        ((TQREC_AREA_END - TQREC_AREA_BASE) / 256u)     // 62 (page 0 the area page)
#define TQREC_AREA_MAGIC        0x41525154u     // "TQRA"
#define TQREC_BLOCK_MAGIC       0x42525154u     // "TQRB"
#define TQREC_FORM              1u
#define TQREC_HDR               32u
#define TQREC_AREA_CRC          254u

// the block header (32 B, little-endian; every field at its own alignment)
typedef struct {
    uint32_t magic;             //  0: TQREC_BLOCK_MAGIC
    uint8_t  kind;              //  4
    uint8_t  flags;             //  5: bit 0 wrapped, bit 1 cut, bit 2 lost (a ms the queue could not take), 4-7 the form
    uint16_t seq;               //  6: the block number since the area was made ready (P5.7)
    uint16_t epoch;             //  8
    uint16_t len;               // 10: data bytes after the header
    uint16_t session;           // 12: the ride record's power-on session (low 16 bits)
    uint16_t end_ms[2];         // 14: ui32_ms_counter at the Save
    uint16_t dur;               // 18: the block's length, 0.1 s (P5.9)
    uint16_t off_raw;           // 20: offset_init
    uint16_t off_clamp;         // 22: offset_init clamped to offset_set +- 60 (base = this - 16)
    uint16_t off_set;           // 24
    uint16_t range;             // 26
    uint8_t  assist;            // 28: ui8_riding_mode_parameter
    uint8_t  mode;              // 29: the riding mode
    uint16_t crc;               // 30: crc16 (0xFFFF start) over bytes 0-29 and the data (not the padding)
} tqrec_hdr_t;
#define TQREC_H_CRC             30u
typedef char tqrec_hdr_check[(sizeof(tqrec_hdr_t) == TQREC_HDR) ? 1 : -1];

// the area page: magic u32 at 0, epoch u16 at 4, build id u16 at 6, the form u8 at 8, 0xFF to 253, crc16 at 254
#define TQREC_A_EPOCH           4u

// area states
#define TQREC_NOT_READY         0u
#define TQREC_EMPTY             1u
#define TQREC_VALID             2u

// P5.8
#define TQREC_RES_NONE          0u
#define TQREC_RES_WRITTEN       1u
#define TQREC_RES_CUT           2u
#define TQREC_RES_FULL          3u
#define TQREC_RES_FAILED        4u

// tqrec_save_step
#define TQREC_RUNNING           0u
#define TQREC_DONE_OK           1u
#define TQREC_DONE_FAIL         2u

typedef struct {
    // ---- the ring's formatting (the main loop, from the queue); the bytes first: Thumb-1 reaches a byte field at most
    //      31 B from the base in one load
    uint8_t  wrapped;           // the ring went round: its oldest bytes were dropped
    uint8_t  po;                // STROKES: the byte in the period
    uint8_t  ms10;              // STROKES: the ms in the 10 ms
    uint8_t  edge_ms;           // STROKES: the edge's ms, 15 = none
    uint8_t  wfl;               // STROKES: reset / brake in the 10 ms
    uint8_t  eidx;              // the PAS index since the last reset (0-19)
    uint8_t  turns;             // EDGES: turns since the last reset
    uint8_t  paused, pwin, pfull, still_per, resume;     // STROKES: the pause window
    uint8_t  mn, dt, open, brk; // EDGES
    uint8_t  smp_seen, live_r;
    uint8_t  rot_k, rot;        // STROKES: a window for the main loop to put in time order (rotated left by rot_k
                                //   periods from rot_base); rot: pending
    uint8_t  lost;              // the queue was full in this segment (the block's flags bit 2)
    // ---- the recorder's state ----
    volatile uint8_t kind;      // the armed kind
    volatile uint8_t go;        // the boot zero is known: recording
    volatile uint8_t hold;      // a block Save holds the segment (the queue's ms are not formatted)
    volatile uint8_t still;     // diag_standstill(), every main-loop pass
    volatile uint8_t smp_w, smp_val;        // new_torque_sample's norm (EDGES)
    volatile uint8_t live_w;                // get_pedal_torque's live norms (STROKES)
    // ---- the ring's 16-bit fields ----
    uint16_t w[2];              // the next byte (STROKES: the period being written); RAW: [0] half A, [1] half B
    uint16_t n[2];              // bytes held: the segment is the n bytes before w ([1]: RAW's half B)
    uint16_t sum;               // STROKES: the 10 ms sum; EDGES: the interval's sum
    uint16_t pw;                // STROKES: the pause window's first period
    uint16_t rot_base;
    uint16_t base;              // t8's zero: the boot zero - 16
    uint32_t held_ms;           // EDGES: the ms the held edge records span (96 turns of up to 254 ms an edge: > 16 bits)
    volatile uint8_t live[8];
} tqrec_t;

// the area and the block Save (the main loop's alone)
typedef struct {
    uint8_t  area;              // TQREC_NOT_READY / EMPTY / VALID
    uint8_t  next;              // the append page (1 ... 62)
    uint8_t  blocks;            // held since the area was made ready (P5.2, P5.7)
    uint8_t  last_res;          // P5.8
    uint8_t  sv_step, sv_np, sv_cut;
    uint8_t  sv_undo;           // STROKES: what a FAILED Save gives back (review F2): 1 n[0], 2 the window went round
    uint16_t last_len;          // P5.9
    uint16_t epoch;
    uint16_t sv_crc;
    uint16_t sv_n0;             // STROKES: n[0] before the Save took the pause window in and cut
    uint32_t sv_last_ms;
    tqrec_hdr_t hdr;            // the block being saved
} tqrec_area_t;

extern tqrec_t tqrec;
extern tqrec_area_t tqrec_a;
extern uint8_t tqrec_ring[TQREC_RING_BYTES];

// the queue: SysTick writes q / qb at qw, the main loop reads them at qr (both indexes run mod 256, the entry mod 32)
#define TQREC_Q                 32u
extern volatile uint16_t tqrec_q[TQREC_Q];
extern volatile uint8_t tqrec_qb[TQREC_Q];
extern volatile uint8_t tqrec_qw, tqrec_qr, tqrec_qlost;

// SysTick, every ms (systick.c), after the torque reading and the brake: queues the ms, nothing else
void tqrec_tick(uint16_t raw12, uint8_t ev);
// provided by systick.c (the host tests: their own): q / 4 | erps / 2 << 8 | target << 16, each clamped to 255
uint32_t tqrec_status_vals(void);
// the main loop's staging (ebike_app.c): new_torque_sample's norm, get_pedal_torque's live norm
void tqrec_stage_sample(uint16_t norm);
void tqrec_stage_live(uint16_t norm);
// provided by ebike_app.c (the host tests: their own): the header's off_raw ... mode; returns 1 once the boot zero is
// taken (3 s)
uint32_t tqrec_app_values(tqrec_hdr_t *h);

// the main loop (diag.c)
void tqrec_boot(void);                      // the area walk; STROKES armed, the ring empty
void tqrec_main(uint8_t still);             // every pass: the standstill, the boot zero, the queue's ms formatted, a
                                            //   window put in order
uint8_t tqrec_unsaved(void);                // the ring holds a segment (P5.5 > 0)
uint8_t tqrec_fits(void);                   // the area is ready and has a free page
void tqrec_arm(uint8_t kind);               // cmd 6: the kind, the ring empty (or the armed kind again: nothing)
void tqrec_save_start(uint32_t now_ms, uint16_t session);
uint8_t tqrec_save_step(uint32_t now_ms, uint8_t still);   // TQREC_RUNNING / DONE_OK / DONE_FAIL
void tqrec_page5(int16_t v[10]);
uint8_t tqrec_flash(uint32_t addr, const uint32_t *src);    // every page operation of the recorder: the area only

// the erase mailbox (above)
typedef struct {
    uint32_t key;           // +0 TQREC_ERASE_KEY: the trigger, written last
    uint16_t crc;           // +4 the area page's check value (above) as the hub's dump holds it
    uint16_t answer;        // +6 TQREC_ERASE_ANS | reason after a use; 0 = none since the request
} tqrec_mbox_t;
extern volatile tqrec_mbox_t tqrec_mbox;
#define TQREC_ERASE_MAGIC       0x5EA7u
#define TQREC_ERASE_KEY         ((TQREC_ERASE_MAGIC << 16) | (~TQREC_ERASE_MAGIC & 0xFFFFu))   // 0x5EA7A158
#define TQREC_ERASE_ANS         0xE500u
#define TQREC_ERASE_DONE        1u      // the area page erased and read back erased: an empty area
#define TQREC_ERASE_BAD         2u      // the key wrong (the magic or its complement): nothing done
#define TQREC_ERASE_NOT_STILL   3u      // the bike moves, or the drive is on
#define TQREC_ERASE_SAVING      4u      // a Save runs (the block Save or the ride record's)
#define TQREC_ERASE_CHANGED     5u      // the area page in flash is not the one the request names
#define TQREC_ERASE_FAILED      6u      // the page operation failed, or the page does not read back erased
void tqrec_erase_poll(uint8_t still, uint8_t saving);      // every main-loop pass (diag.c)

#endif /* TQ_REC_H_ */
