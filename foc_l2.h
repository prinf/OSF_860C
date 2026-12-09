// SPDX-License-Identifier: GPL-3.0-only
/*
 * foc_l2.h - M42, the recording image for the fast-loop plan (L2; ebike-docs research/foc/fast-loop-record-design-
 * 2026-12-09.md as revised after critique round 4 and the hub's rulings of 2026-12-09). RECORDING ONLY: nothing here
 * is read by the drive.
 *
 * R, the raw event: every PWM cycle ISR0, after its three compare writes, writes one 8-byte record (the 2026-12-04
 *    capture format, diag_rec_t) into the running one of two 384-record rings: ISR1's three readings of the previous
 *    period with the angle, duty step, hall pattern and enable the previous ISR0 left (kept packed in meta_w); the 5 ms pass scores each pass (the pass mean Iq minus the last pass's, in the
 *    law's counts) and, when a qualifying pass beats the best so far, sets the freeze: 190 more records, then ISR0 flips
 *    the rings. The frozen ring is the best event of this power-on; it is saved to capture slot 0 at the next Save
 *    (and to slot 1 when it beats the score slot 1 holds).
 * A, the rate histogram: |the pass mean Iq minus the last pass's| by speed band, current band and bin, same conditions
 *    as the trigger without the floor.
 * (H, the hall cure's would-fire counters, is image 2 since the hub's split of 2026-12-09: foc_l2h.h, builds 425 / 429.)
 *
 * Everything lives in one struct in a NOLOAD section of its own (l2_ram, the heap bank; not cleared by start-up), with
 * a marker: a watchdog reset keeps it, a power-on (no marker) clears it.
 *
 * Who writes what (single writer per field):
 *   ISR1:      lat[3]                                  (three stores, every cycle)
 *   ISR0:      ring records, meta_w, r_idx, r_run, frz_idx  (r_post: counts it down; the pass writes it only while 0)
 *   5 ms pass: everything else; r_post when 0 -> 190, written LAST as one 16-bit store, so ISR0 sees no freeze or a
 *              complete one
 *   main loop: the Save reads a frozen ring and the header; it sets save_busy while its capture phase runs
 */
#ifndef FOC_L2_H_
#define FOC_L2_H_

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define L2_RING_N           384u        // records per ring (20.2 ms at 19,048 Hz)
#define L2_POST             190u        // records kept after the trigger pass (about 10 ms)
#define L2_PRE              (L2_RING_N - L2_POST)   // 194 before it
#define L2_MARKER           0x4C32A55Au // "L2" and a pattern
#define L2_FLOOR_DEFAULT    150u        // counts (the law's: the 15-bit mean / 8); l2_t.floor, 16 bits, written over the
                                        // probe on the stand (20). (The spec's "link byte x 4" cannot hold 150: M42)
#define L2_ERPS_LO          60u
#define L2_ERPS_HI          220u        // 60 <= erps < 220
#define L2_ON_PASSES        100u        // more than 0.5 s since the drive started (5 ms passes)
#define L2_REARM_MS         25u         // a new trigger only 25 ms after the last freeze: the running ring is then wholly new
#define L2_SPEED_BANDS      4u          // 60-100, 100-140, 140-180, 180-220 erps
#define L2_CURR_BANDS       3u          // the pass mean: < 200, 200-500, >= 500 counts
#define L2_BINS             16u

typedef struct {
    uint16_t i1_hall;
    uint16_t i2_en;
    uint16_t i3;
    uint16_t angle;
} l2_rec_t;                             // = diag_rec_t (diag_analysis.h): the same 8 bytes, the same packing

// the event header: written by the pass at the trigger (frz_idx by ISR0 at the freeze); 32 bytes
typedef struct {
    int16_t  score;         // 0: counts (the pass mean Iq minus the last pass's, / 8)
    uint16_t erps;          // 2: ui16_motor_speed_erps at the trigger pass
    uint32_t pass;          // 4: the pass number (5 ms passes since the power-on)
    uint32_t ms;            // 8: ui32_ms_counter at the trigger pass
    int16_t  id_mean;       // 12: the pass's mean Id, 15-bit (lead_trim_obs.id_corr: the host recomputes it from the ring)
    int16_t  iq_mean;       // 14: the pass's mean Iq, 15-bit
    int16_t  iq_prev;       // 16: the previous pass's mean Iq, 15-bit
    uint16_t level;         // 18: the law's level in force (tq_lim.level_used), counts
    uint16_t frz_idx;       // 20: r_idx when ISR0 froze the ring = its oldest record (the ring's chronological start)
    uint16_t over_floor;    // 22: qualifying passes over the floor this power-on, up to this event
    uint8_t  duty;          // 24: the duty step at the trigger pass
    uint8_t  target;        // 25: the battery current target
    uint8_t  floor_lo;      // 26: the floor in force, counts (low byte; the floor is 150 at power-on, 20 on the stand)
    uint8_t  ring;          // 27: which ring (0 / 1)
    uint32_t poweron;       // 28: the power-on count (l2_ram.poweron)
} l2_evt_t;

// the counts that go with the event into the slot's header page (bytes 200 ... 253 of the capture header)
typedef struct {
    l2_evt_t evt;           // 200: the saved event
    uint16_t cnt_duty;      // 232: passes that met every condition and the floor except the duty clause
    uint16_t cnt_target;    // 234: passes kept as candidates although the battery target rose (the old clause)
    uint16_t missed;        // 236: triggers that would have frozen during a Save's capture phase or within 25 ms
    uint16_t kept_rej;      // 238: kept records rejected at a start since the last power-on (l2_boot: marker intact, a
                            //      selector out of range; the record was re-initialised as at a power-on)
    uint16_t reserved[6];   // 240: 0 (the hall cure's counters before the split; image 2 saves them in its trip page)
    uint16_t form;          // 252: L2_SLOT_FORM
} __attribute__((packed)) l2_slot_tail_t;   // 54 bytes; the header's checksum follows at 254
#define L2_SLOT_FORM        0x4C32u
#define L2_SLOT_FORM_OFFSET 252u        // in the slot's header page
#define L2_TRIG             5u          // the header's trigger field: an L2 event (capture triggers are 1 ... 4)
#define L2_RING_PAGES       12u         // one ring, 3,072 B
#define L2_DATA_PAGES       14u         // the ring's 12 pages and the histogram's 2 (hist and hist_pad, 512 B)

typedef struct {
    // what ISR0 / ISR1 touch every cycle first: short offsets (a halfword's reach is 62 bytes, a byte's 31), no
    // literal-pool load per field
    volatile uint16_t lat[3];           // 0: ISR1: the three raw readings of its cycle
    volatile uint16_t r_idx;            // 6: ISR0: the next record's index in the running ring
    volatile uint16_t r_post;           // 8: records still to write before the freeze (0 = none)
    volatile uint16_t frz_idx;          // 10: ISR0: r_idx at the freeze
    volatile uint8_t  r_run;            // 12: ISR0: the running ring (0 / 1)
    volatile uint8_t  frz_done;         // 13: ISR0: 1 at the freeze (the pass clears it)
    uint16_t pad0;                      // 14
    volatile uint32_t meta_w[2];        // 16: ISR0: what this ISR0 left for the next record, packed as diag_rec_t
                                        //     without the currents (hall, enable, duty step; angle << 16)
    uint32_t marker;                    // 24: L2_MARKER while valid
    uint32_t poweron;                   // 28: power-ons seen (incremented at each start without a marker... and with one)
    l2_rec_t ring[2][L2_RING_N];        // 6,144 B (8-aligned: a flash page's source)
    l2_evt_t evt[2];                    // the event header of each ring
    uint16_t hist[L2_SPEED_BANDS][L2_CURR_BANDS][L2_BINS];   // 384 B; saved as two pages with the pad
    uint16_t hist_pad[64];              // 128 B of zeros: the second page's rest
    // the 5 ms pass's own state
    uint32_t pass;
    uint32_t last_freeze_ms;
    uint16_t on_passes;                 // passes since the drive started (saturates)
    int16_t  iq_prev;                   // the last pass's mean Iq (15-bit)
    uint8_t  iq_prev_ok;                // iq_prev is from the last pass, with the drive on
    uint8_t  duty_h[2];                 // the duty step one and two passes ago
    uint8_t  target_h[2];               // the battery target one and two passes ago
    uint8_t  pending;                   // a freeze is set and not yet done
    uint8_t  best;                      // the ring that holds the best event (0 / 1), 0xFF = none yet
    uint8_t  best_saved;                // the best has been saved to slot 0 (and slot 1 decided)
    uint16_t floor;                     // counts (power-on: L2_FLOOR_DEFAULT; the stand writes 20 over the probe)
    uint8_t  save_busy;                 // the main loop: a Save's capture phase is running
    uint8_t  frozen_any;                // a freeze has happened in this power-on (last_freeze_ms is valid)
    int16_t  best_score;                // the best event's score (valid while best != 0xFF)
    int16_t  pending_score;             // the score of the event being frozen
    uint16_t over_floor;
    uint16_t cnt_duty, cnt_target, missed;
    // the main loop's Save (diag.c): the slot's header page, made at the start of the capture phase
    uint32_t hdr_w[64];                 // 256 B: diag_header_t
    int16_t  slot1_score;               // slot 1's saved score (valid while slot1_ok; read from flash at every boot)
    uint8_t  slot1_ok;                  // slot 1 holds a valid L2 event
    uint8_t  cap_slot;                  // the slot this Save's capture phase writes (0 / 1)
    uint8_t  cap_ring;                  // the ring it writes (the best when it started)
    uint8_t  cap_prep;                  // the header page is made (the capture phase may start)
    uint16_t kept_rej;                  // starts whose kept record l2_boot rejected (marker intact, a selector out of
                                        // range), since the last power-on; into the slot tail
} l2_t;
typedef char l2_layout_check[((offsetof(l2_t, frz_done) <= 31u) && (offsetof(l2_t, meta_w) <= 60u) && (offsetof(l2_t, ring) == 32u)
                              && ((offsetof(l2_t, ring) & 7u) == 0u) && ((offsetof(l2_t, hist) & 3u) == 0u)
                              && (offsetof(l2_t, hist_pad) == offsetof(l2_t, hist) + 384u)) ? 1 : -1];

// ---- ISR1: the latch (motor.c, after the three reads): three stores, no test ----
__attribute__((always_inline)) static inline void l2_isr1_latch(volatile l2_t *L, uint16_t I1, uint16_t I2, uint16_t I3)
{
    L->lat[0] = I1;
    L->lat[1] = I2;
    L->lat[2] = I3;
}

// ---- ISR0: the record (motor.c, after the three compare writes, before the irq0_max reading). The record pairs ISR1's
// readings of the previous period (lat) with what the previous ISR0 left (meta_w): the angle ISR1 used for them, the
// duty step, the hall pattern, the enable - the same values the record read at ISR0's start before the hub's ruling
// of 2026-12-09 (the enable: read at the previous ISR0's end, about 35 us earlier). Then this ISR0's values go into
// meta_w for the next record: angle = ui16_angle_for_id_prev_q8_8 as just published (:911), duty = the step just
// written (diag_isr0_duty), hall = ui8_curr_hall_pattern as just updated, en = ui8_motor_enabled ----
__attribute__((always_inline)) static inline void l2_isr0_record(volatile l2_t *L, uint32_t angle, uint32_t duty,
                                                                uint32_t hall, uint32_t en)
{
    uint32_t idx = L->r_idx;
    if (idx >= L2_RING_N) idx = 0u;                 // the index checked BEFORE the store (critic, round 4)
    volatile uint32_t *r = (volatile uint32_t *) (volatile void *) &L->ring[L->r_run & 1u][idx];
    r[0] = L->meta_w[0] | L->lat[0] | ((uint32_t) L->lat[1] << 16);
    r[1] = L->meta_w[1] | L->lat[2];
    L->meta_w[0] = (hall << 12) | ((duty & 0x80u) << 8) | ((en & 1u) << 28) | ((duty & 0x70u) << 25);
    L->meta_w[1] = ((duty & 0x0Fu) << 12) | (angle << 16);
    idx++;
    if (idx >= L2_RING_N) idx = 0u;
    L->r_idx = (uint16_t) idx;
    uint32_t post = L->r_post;
    if (post) {
        post--;
        if (!post) {                                // the freeze: the running ring becomes the frozen one
            L->frz_idx = (uint16_t) idx;            // its oldest record
            L->r_run = (uint8_t) (L->r_run ^ 1u);
            L->frz_done = 1u;
        }
        L->r_post = (uint16_t) post;
    }
}

// ---- power-on / watchdog reset (diag_boot): a marker keeps the rings ----
// The kept record's fields used as an index, a pointer offset or a state selector (the image reviewer's finding of
// 2026-12-09: r_run was used unmasked as evt[]'s index). Each is checked here at every start that finds the marker;
// one out of range rejects the whole record (re-initialised as at a power-on, counted in kept_rej). The use sites mask
// or bound them as well (l2_isr0_record, l2_pass, l2_cap_evt, l2_cap_ring), so that no single missed check can reach
// outside the record. The other kept fields are counts or data (no memory use: any value is safe) or are set below
// before anything reads them.
static inline uint32_t l2_kept_ok(const l2_t *L)
{
    if (L->r_run > 1u) return 0u;                       // evt[] / ring[] index
    if (L->r_idx >= L2_RING_N) return 0u;               // ring[][] index
    if (L->best_saved > 1u) return 0u;                  // a state selector (l2_save_pick)
    if ((L->cap_slot > 1u) || (L->cap_ring > 1u)) return 0u;   // the Save's slot and ring (set again before use)
    if (L->best != 0xFFu) {
        if (L->best > 1u) return 0u;                    // evt[] / ring[] index (the Save)
        if (L->evt[L->best].ring != L->best) return 0u; // the best's header was written for its ring
        if (L->evt[L->best].frz_idx >= L2_RING_N) return 0u;   // the read-out's ring start (decode.py)
    }
    return 1u;
}

static inline void l2_boot(l2_t *L, uint8_t *cleared)
{
    if ((L->marker != L2_MARKER) || !l2_kept_ok(L)) {
        uint32_t rej = 0u;
        if (L->marker == L2_MARKER) {                   // a kept record rejected: counted (a power-on clears the count)
            rej = (uint32_t) L->kept_rej + 1u;
            if (rej > 0xFFFFu) rej = 0xFFFFu;
        }
        uint8_t *p = (uint8_t *) L;
        for (uint32_t i = 0; i < sizeof(*L); i++) p[i] = 0;
        L->best = 0xFFu;
        L->marker = L2_MARKER;
        L->kept_rej = (uint16_t) rej;
        *cleared = 1u;
    } else {
        *cleared = 0u;
        // a watchdog reset: the frozen ring and the counts stay; the running state starts again
        L->r_post = 0u;                         // a freeze cut short: the old best stays the best
        L->pending = 0u;
        L->frozen_any = 0u;
        L->frz_done = 0u;
        L->save_busy = 0u;
        L->cap_prep = 0u;
        L->on_passes = 0u;
        L->iq_prev_ok = 0u;
        if (L->best != 0xFFu) L->r_run = (uint8_t) ((L->best ^ 1u) & 1u);   // a reset inside the flip: never run on the best
    }
    L->poweron++;
    L->floor = L2_FLOOR_DEFAULT;
}

// ---- the 5 ms pass ----
typedef struct {
    int16_t  iq;            // lead_trim_obs.iq_corr (the 64-cycle mean, 15-bit)
    int16_t  id;            // lead_trim_obs.id_corr
    uint8_t  fresh;         // the mean is new since the last pass
    uint16_t erps;          // ui16_motor_speed_erps
    uint8_t  enabled;       // ui8_motor_enabled
    uint8_t  brake;         // ui8_brake_state
    uint8_t  target;        // ui8_controller_adc_battery_current_target ("assist asked" = target > 0)
    uint8_t  duty;          // ui16_g_duty_cycle >> 8
    uint16_t level;         // tq_lim.level_used
    uint32_t ms;            // ui32_ms_counter
} l2_in_t;

// the spec's 16 bins list 15 lower edges (0 ... 512 "and over"); the 16th edge is 768 (M42): 512-767, 768 and over
static const uint16_t l2_bin_lo[L2_BINS] = { 0, 4, 8, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512, 768 };

static inline uint32_t l2_bin(uint32_t d)
{
    uint32_t b = 0;
    while ((b < (L2_BINS - 1u)) && (d >= l2_bin_lo[b + 1u])) b++;
    return b;                                   // bin 15 = 768 and over
}

// returns 1 when this pass set a freeze
static inline uint32_t l2_pass(l2_t *L, const l2_in_t *in)
{
    L->pass++;
    if (L->frz_done) {                          // ISR0 froze the pending ring
        uint8_t ring = (uint8_t) ((L->r_run ^ 1u) & 1u);   // masked at the use (image reviewer, 2026-12-09)
        L->evt[ring].frz_idx = L->frz_idx;
        L->best = ring;                         // the old best's ring is now the running one
        L->best_score = L->pending_score;
        L->best_saved = 0u;
        L->frozen_any = 1u;
        L->pending = 0u;
        L->last_freeze_ms = in->ms;
        L->frz_done = 0u;
    }
    uint32_t on = in->enabled && in->fresh;
    if (!in->enabled) L->on_passes = 0u;
    else if (L->on_passes < 0xFFFFu) L->on_passes++;
    uint32_t prev_ok = L->iq_prev_ok;
    int16_t iq_prev = L->iq_prev;
    uint8_t d1 = L->duty_h[0], d2 = L->duty_h[1], t2 = L->target_h[1];
    L->duty_h[1] = d1; L->duty_h[0] = in->duty;
    L->target_h[1] = L->target_h[0]; L->target_h[0] = in->target;
    L->iq_prev = in->iq;
    L->iq_prev_ok = (uint8_t) on;
    (void) d1;
    if (!on || !prev_ok) return 0;
    // the conditions (the trigger's and the histogram's): drive on, assist asked, no brake, 60 <= erps < 220, the
    // drive on for more than 0.5 s
    if (!in->target || in->brake || (in->erps < L2_ERPS_LO) || (in->erps >= L2_ERPS_HI) || (L->on_passes <= L2_ON_PASSES))
        return 0;
    int32_t dq = (int32_t) in->iq - iq_prev;    // 15-bit
    int32_t score = dq / 8;                     // the law's counts
    // A: the histogram (no floor, no duty clause)
    {
        uint32_t a = (uint32_t) ((score < 0) ? -score : score);
        uint32_t sb = (uint32_t) (in->erps - L2_ERPS_LO) / 40u;
        int32_t m = in->iq / 8;
        uint32_t cb = (m < 200) ? 0u : ((m < 500) ? 1u : 2u);
        uint16_t *h = &L->hist[sb][cb][l2_bin(a)];
        // not while a Save's capture phase runs: its two pages are written from here (counted in a pass that the
        // Save's next page ends anyway: a pass that counts has the drive on, and a page needs the standstill)
        if (!L->save_busy && (*h != 0xFFFFu)) (*h)++;
    }
    uint32_t floor = L->floor;
    if (score < (int32_t) floor) return 0;
    // the duty clause (critic, round 4): the duty has not risen by more than one step over this pass and the last
    if ((int32_t) in->duty - (int32_t) d2 > 1) {
        if (L->cnt_duty != 0xFFFFu) L->cnt_duty++;
        return 0;
    }
    if (in->target > t2) {                      // the old clause would have stopped it: counted, still a candidate
        if (L->cnt_target != 0xFFFFu) L->cnt_target++;
    }
    if (L->over_floor != 0xFFFFu) L->over_floor++;
    if ((L->best != 0xFFu) && (score <= L->best_score)) return 0;
    if (L->pending || L->save_busy || (L->frozen_any && ((uint32_t) (in->ms - L->last_freeze_ms) < L2_REARM_MS))) {
        if (L->missed != 0xFFFFu) L->missed++;
        return 0;
    }
    // a new best: the header for the running ring, then the freeze (r_post LAST, one 16-bit store)
    uint8_t ring = (uint8_t) (L->r_run & 1u);
    l2_evt_t *e = &L->evt[ring];
    e->score = (int16_t) score;
    e->erps = in->erps;
    e->pass = L->pass;
    e->ms = in->ms;
    e->id_mean = in->id;
    e->iq_mean = in->iq;
    e->iq_prev = iq_prev;
    e->level = in->level;
    e->frz_idx = 0xFFFFu;                       // set at the freeze
    e->over_floor = L->over_floor;
    e->duty = in->duty;
    e->target = in->target;
    e->floor_lo = (uint8_t) L->floor;
    e->ring = ring;
    e->poweron = L->poweron;
    L->pending_score = (int16_t) score;         // the best stays the old one until ISR0 has frozen this ring
    L->pending = 1u;
    L->r_post = (uint16_t) L2_POST;
    return 1;
}

// ---- the Save (diag.c, main loop): which slot this Save writes. 0: none; 1: slot 0 (the best not yet saved);
// 2: slot 1 (the best is saved in slot 0 and beats slot 1's score, or slot 1 holds none). One slot per Save ----
static inline uint32_t l2_save_pick(const l2_t *L)
{
    if (L->best > 1u) return 0u;
    if (!L->best_saved) return 1u;
    if (!L->slot1_ok || (L->best_score > L->slot1_score)) return 2u;     // (once written, slot 1's score is the best's)
    return 0u;
}
// the Save's capture phase (diag.c): its start, and the ring and event header it writes - the index masked at the use
static inline uint32_t l2_cap_begin(l2_t *L)        // 0: nothing to write; else the slot + 1
{
    uint32_t pick = l2_save_pick(L);
    if (!pick) return 0u;
    L->save_busy = 1u;                              // from here no freeze (a trigger is counted as missed)
    L->cap_slot = (uint8_t) (pick - 1u);
    L->cap_prep = 0u;
    return pick;
}
static inline const l2_evt_t *l2_cap_evt(const l2_t *L) { return &L->evt[L->cap_ring & 1u]; }
static inline const uint8_t *l2_cap_ring(const l2_t *L) { return (const uint8_t *) (const void *) L->ring[L->cap_ring & 1u]; }
// a capture phase that ended with the slot verified
static inline void l2_save_done(l2_t *L)
{
    if (L->cap_slot == 0u) {
        L->best_saved = 1u;
    } else {
        L->slot1_ok = 1u;
        L->slot1_score = L->best_score;
    }
}

#endif /* FOC_L2_H_ */
