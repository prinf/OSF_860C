// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: RECIPE 6, PWM-RAW, the PWM ring (rec_pwm.c; DIAG_REC_PWM, build 549 alone). ebike-docs
 * specs/recording-cards-contract.md section 9.2 is its contract. RECORDING ONLY: the drive reads nothing of it.
 *
 * Every PWM cycle, while a PWM-RAW card is WAITING or RECORDING (pw_on), ISR0 puts one 8 B record into the running ring
 * after its three compare writes: ISR1's three current readings of the cycle before (pw_isr1, three stores), with the
 * angle, the duty, the hall pattern and the enable the ISR0 before had left for it. The packing is M42's (foc_l2.h
 * l2_isr0_record; decode.py rr_slot). 256 records = 13.4 ms.
 *
 * THE RINGS live in the recorder's ring (tqrec_ring), as the windows they become:
 *   window k (0, 1) at k x 2,080: its 32 B state (pw_evt_t), then its ring of 256 records. The contract keeps the
 *   zero levels and the CORDIC offset in the first window's spare bytes: each window has them, as at its own fire
 *   pw_t at 4,160: ISR0 / ISR1's state (valid while pw_on; the other recipes' frames may use these bytes otherwise)
 * Ring 0 runs from the start. A fire (the 200 Hz pass, pw_pass) writes the window's state and sets the freeze: 127 more
 * records, then ISR0 freezes the ring (129 records before the pass, 127 after it) and ring 1 runs. The second fire
 * freezes ring 1, and ISR0 stops. The contract's "three rings: one runs, two keep a window" is these two: no ring runs
 * after the second window, because RECORDING ends there. The engine (main loop) notes each frozen ring's oldest record
 * (pw_take) and, at the Save (a standstill), turns each ring so that it comes first (pw_turn): the two windows are then
 * the block's data as they stand, 4,160 B from the ring's start.
 *
 * Who writes what (one writer per field, as foc_l2.h):
 *   ISR1:      lat[3] (while pw_on)
 *   ISR0:      the running ring's records, meta_w, idx, run, ring, frz, frz_idx (post: counts it down)
 *   the pass:  the window's pw_evt_t but its oldest index, iq_prev, fired, late; post when 0 -> 127, written LAST;
 *              at the next pass the window's lead_next (ISR0 then writes that window's records, never its state)
 * THE LEAD: ISR0 applies ui16_lead_total_q8_8, which the 200 Hz pass makes after pw_pass (systick.c update_lead_angle).
 * The lead read at the fire is the pass before's, in force for about the 95 records before the fire; lead_next is the
 * fire's own pass's, in force for about the 95 after it. Records 0 ... 33 and 225 ... 255 have no lead in the block.
 *   the engine (main loop): pw_on, the start; fired back to 0 (the trigger stopped first); the turned rings
 * pw_on is a byte of its own in RAM (BSS_TAIL 09): when it is 0 nothing here writes anything.
 */
#ifndef REC_PWM_H_
#define REC_PWM_H_

#include <stdint.h>
#include "rec_ring.h"     // tqrec_ring

#define PW_N            256u        // records per ring
#define PW_REC          8u          // a record's bytes
#define PW_POST         127u        // records after the pass that fires
#define PW_EVT          32u         // a window's state
#define PW_WIN          (PW_EVT + PW_N * PW_REC)        // 2,080: the catalogue's window_bytes
#define PW_WINDOWS      2u          // the catalogue's windows_max
#define PW_STATE_AT     (PW_WINDOWS * PW_WIN)           // 4,160: pw_t
#define PW_REARM_MS     20u         // from a fire to the trigger's next arming: the running ring is then wholly new
#define PW_FILL_MS      14u         // from the start to the trigger's first arming: ring 0 is then wholly written

typedef struct {                    // 32 B, at the start of each window (ride_ring.h rr_evt_t's offsets)
    uint16_t bias_u;                // 0: ADC_Bias_Iu at the fire (the zero level, 12-bit)
    uint16_t erps;                  // 2
    uint16_t seq;                   // 4: lead_trim_obs.seq's low 16 bits: the 64-cycle mean that id / iq are
    uint16_t lead;                  // 6: ui16_lead_total_q8_8 at the fire: the pass before's lead, in force for the records
                                    //    about 34 ... 128 (PW_LEAD_SPANS)
    uint16_t ms;                    // 8: the fire's ms, its low 16 bits (the block header's trig_ms is the first fire's whole)
    uint16_t lead_next;             // 10: ui16_lead_total_q8_8 at the next pass (5 ms on, before the freeze at 6.7 ms): the
                                    //    fire's own pass's lead, in force for the records about 129 ... 224
    int16_t  id_mean;               // 12: lead_trim_obs.id_corr
    int16_t  iq_mean;               // 14: lead_trim_obs.iq_corr
    int16_t  iq_prev;               // 16: the pass before's
    uint16_t level;                 // 18: tq_lim.level_used
    uint16_t oldest;                // 20: the record ISR0 froze at = the ring's oldest (the Save turns it to the front)
    uint16_t bias_v;                // 22: ADC_Bias_Iv
    uint8_t  duty;                  // 24: ui16_g_duty_cycle / 256
    uint8_t  target;                // 25
    uint8_t  cordic;                // 26: the CORDIC offset (motor_isr's m_cordic_offset)
    uint8_t  window;                // 27: 0, 1
    uint16_t bias_w;                // 28: ADC_Bias_Iw
    uint16_t vbus;                  // 30: ui16_adc_voltage at the fire (10-bit steps; signal 20)
} pw_evt_t;

typedef struct {                    // at tqrec_ring + PW_STATE_AT
    volatile uint16_t lat[3];       // 0: ISR1
    volatile uint16_t idx;          // 6: the next record's index in the running ring
    volatile uint16_t post;         // 8: records to write before the freeze; 0: none set
    volatile uint8_t  run;          // 10: the running ring (0, 1); 2: none (after the second freeze)
    volatile uint8_t  frz;          // 11: freezes done (0, 1, 2)
    volatile uint16_t frz_idx[2];   // 12: idx at each freeze = that ring's oldest record
    volatile uint8_t  fired;        // 16: the pass took this fire (the engine clears it, the trigger stopped)
    uint8_t  late;                  // 17: the window whose lead_next the next pass writes, + 1; 0: none
    int16_t  iq_prev;               // 18: the pass's Iq, for the next pass
    volatile uint32_t meta_w[2];    // 20: what this ISR0 left for the next record
    uint32_t *volatile ring;        // 28: the running ring's first record (ISR0 moves it on at a freeze)
} pw_t;                             // 32 B (the host: 40)
typedef char pw_layout_check[((sizeof(pw_evt_t) == PW_EVT) && ((sizeof(void *) != 4u) || (sizeof(pw_t) == 32u)) && (sizeof(pw_t) <= 40u) && (PW_WIN == 2080u)
                              && ((PW_STATE_AT & 7u) == 0u)) ? 1 : -1];

extern volatile uint8_t pw_on;      // BSS_TAIL 09: 1 while ISR0 / ISR1 write
#define PW      ((pw_t *) (void *) &tqrec_ring[PW_STATE_AT])

// ISR1, right after its three readings (motor.c). Inline: three stores while pw_on
__attribute__((always_inline)) static inline void pw_isr1(uint32_t I1, uint32_t I2, uint32_t I3)
{
    if (!pw_on) return;
    volatile uint16_t *l = PW->lat;
    l[0] = (uint16_t) I1;
    l[1] = (uint16_t) I2;
    l[2] = (uint16_t) I3;
}
// ISR0, after its three compare writes (motor.c), while pw_on: the record. Inlined into ISR0 (its one caller), so it
// runs from RAM as ISR0 does: no call, no frame of its own, no flash wait state (from the code pages it was 123 cycles
// before wait states, about 12 us at 3; as a .ram_code function ISR0's stack grew 28 B and RAM 16 B more)
__attribute__((always_inline)) static inline void pw_isr0(uint32_t angle, uint32_t duty, uint32_t hall, uint32_t en)
{
    pw_t *L = PW;
    __asm volatile ("" : "+l" (L));                 // one base register, the fields at small offsets from it
    // what this ISR0 leaves for the next record (first: the arguments are then dead)
    uint32_t m0 = (hall << 12) | ((duty & 0x80u) << 8) | ((en & 1u) << 28) | ((duty & 0x70u) << 25);
    uint32_t m1 = ((duty & 0x0Fu) << 12) | (angle << 16);
    __asm volatile ("" : "+l" (m0), "+l" (m1));     // (made here: else the compiler sinks them and spills the arguments)
    uint32_t run = L->run, idx = L->idx & (PW_N - 1u);
    if (run >= PW_WINDOWS) return;                  // (after the second freeze; the index is checked BEFORE the store)
    volatile uint32_t *r = L->ring + 2u * idx;
    r[0] = L->meta_w[0] | L->lat[0] | ((uint32_t) L->lat[1] << 16);
    r[1] = L->meta_w[1] | L->lat[2];
    L->meta_w[0] = m0;
    L->meta_w[1] = m1;
    idx = (idx + 1u) & (PW_N - 1u);
    L->idx = (uint16_t) idx;
    uint32_t post = L->post;
    if (post) {
        post--;
        if (!post) {                                // the freeze: the running ring is window `run`, the next one runs
            L->frz_idx[run] = (uint16_t) idx;       // its oldest record
            L->ring = L->ring + PW_WIN / 4u;
            L->run = (uint8_t) (run + 1u);
            L->frz = (uint8_t) (run + 1u);
        }
        L->post = (uint16_t) post;
    }
}
// the 200 Hz pass, after rec_pass, while tqrec.on is REC_RING_PWM
void pw_pass(void);

// the engine's side (the main loop)
void pw_start(void);                // the rings cleared, ring 0 runs from the next PWM cycle
void pw_stop(void);                 // nothing runs
uint32_t pw_take(uint32_t taken);   // the freezes not yet taken: their oldest record noted; returns the windows frozen
void pw_turn(uint32_t n);           // windows 0 .. n-1 turned, the oldest record first: once, at the Save (a standstill;
                                    // the hub 2026-12-12 05:19: the 7,243 cycles of the turn no longer run while riding)
void pw_rearm(const uint8_t *arm); // the trigger armed again for the next window (the ARM's P8 ... P13)

#endif /* REC_PWM_H_ */
