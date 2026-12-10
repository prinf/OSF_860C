// SPDX-License-Identifier: GPL-3.0-only
/*
 * The guided recordings: THE 200 HZ PASS'S SIDE OF A CARD (rec_sample.c; TQ_WAVE_REC builds, VARIANT=reg-rel-tqrec,
 * alone). ebike-docs specs/recording-cards-contract.md section 3 is the contract of the trigger, section 6 of the
 * sampled recipes.
 *
 * THE BORDER. This unit owns the trigger: which signal, its comparison, the arming and the hold, and the instant it
 * fired. SysTick calls it once per 200 Hz pass while a card WAITS (rec_pass; otherwise SysTick tests one byte). It
 * reads the signals the catalogue names and writes its own variables and the ring's frames (rec_ring.h) alone: it knows
 * no state of the card, no flash, and changes nothing the motor does. The engine (rec_engine.c) sets it (rec_trig_set),
 * reads `on`, stops it.
 *
 * THE FRAMES of a sampled recipe: SysTick calls rec_frame() once per 200 Hz pass while the ring takes them
 * (REC_RING_FRAMES), in ANOTHER ms than the trigger's: the trigger in the ms of the pass, the frame in the next one
 * (update_lead_angle's early return). So no ms pays for both; tqrec_cost.py holds that.
 *
 * The signal is resolved when the card is armed (address, width, sign), so that the pass itself walks no table.
 */
#ifndef REC_SAMPLE_H_
#define REC_SAMPLE_H_

#include <stdint.h>

// P9: the comparison (bits 0-2) and the arming (bits 3-4)
enum { REC_CMP_NONE, REC_CMP_GT, REC_CMP_LT, REC_CMP_NE, REC_CMP_AND };
enum { REC_ARM_AT_ONCE, REC_ARM_AFTER_FALSE, REC_ARM_AFTER_STOP };

// REC_TRIG_WAITS: SysTick runs the pass. REC_TRIG_FIRED: at / at_ms are the trigger's instant (written before it)
enum { REC_TRIG_OFF, REC_TRIG_WAITS, REC_TRIG_FIRED };

typedef struct {
    volatile uint8_t on;        // REC_TRIG_*
    uint8_t  kind;              // REC_K_*
    uint8_t  cmp, hold;
    uint8_t  run;               // passes the condition has held (0: not)
    uint8_t  still;             // the standstill, as of the pass (kind REC_K_STOP: read when it is asked for)
    uint16_t bias;              // a signed value's: 0x8000, value and level then compare unsigned (REC_CMP_AND: 0)
    uint16_t arm_t, arm_n;      // the arming's passes: wanted, still to come (0: armed)
    uint32_t level;
    const volatile void *sig;
    uint32_t at, at_ms;         // the first pass of the hold: the window's ms (tqrec.ms), the ms clock
} rec_trig_t;
#define REC_K_WIDE      1u      // 2 B (aligned)
#define REC_K_SIGNED    2u
#define REC_K_STOP      4u      // the standstill is read: the signal diag_standstill, or the arming after a standstill
#define REC_K_KNOWN     8u
#define REC_K_AFTER_STOP 16u    // the arming after a standstill
extern rec_trig_t rec_trig;

void rec_pass(void);                        // SysTick, the 200 Hz pass, while rec_trig.on is REC_TRIG_WAITS
// the main loop: the trigger of an ARM's 16 parameter bytes (P8 a signal), from the next pass on
void rec_trig_set(const uint8_t *p);
uint32_t rec_sig_known(uint32_t id);        // the catalogue has the signal

void rec_frame(void);                       // SysTick, while tqrec.on is REC_RING_FRAMES
// the main loop, before the ring starts: the recipe, a frame every `period` passes
void rec_frame_set(uint32_t recipe, uint32_t period);

#endif /* REC_SAMPLE_H_ */
