// SPDX-License-Identifier: GPL-3.0-only
/*
 * loop_act_hook.h - the acting image's side of the loop (L2, image 573, STAND-ONLY): ISR0's pass (inline here) and SysTick's
 * ms (loop_act_hook.c). Linked into 573 alone. Design: ebike-docs research/foc/l2-acting-plan-2026-12-13.md 12a-c, 12h,
 * 13b H-1 / H-3 / H-4, 13c M-1, 13d, 14; the hub's rulings of 2026-12-13 (STAND-ONLY, the run choice, (b), Stand A's sum
 * check 2 A / 20 passes).
 *
 * WHO WRITES WHAT:
 *   ISR1 (569's, untouched)  diag_latch: the raw readings, ISR0's angle, lead, duty; FULL last; only while WANTED
 *   ISR0, a pass cycle       reads the latch (FULL), releases it (WANTED), runs loop_act_pass on the published set, writes
 *                            ui16_g_duty_cycle and ui16_lead_total_q8_8 (the two ISR0 turns; SysTick's writers of them are
 *                            out under ACT); the sum check and the 60 V stop (their answer at once, here); the overrun check;
 *                            H-3's two latches; the frozen set at the first cycle that sees the drive off
 *   SysTick, every ms        act_ms: S first, then the run engine and the guards (protect), then the set for the pass,
 *                            published by one index store (control); then the recorder (observe; it yields)
 * ISR0 pre-empts SysTick, never the reverse: a pass reads one published set to its end; SysTick writes only the other one.
 */
#ifndef LOOP_ACT_HOOK_H_
#define LOOP_ACT_HOOK_H_

#include <stdint.h>
#include "loop.h"
#include "loop_act.h"
#include "loop_stand.h"
#include "loop_guard.h"

#define ACT_PASS_EVERY      4u          // the pass every 4th PWM cycle (4.76 kHz)
#define ACT_MOVES_MAX       2u          // a pass moved past a hall-event cycle at most twice; then skipped: a stale set (M-1)
#define ACT_SUM_FLOOR_CNT   400         // Stand A's sum floor, 2 A (the hub's ruling; NOT for Stand B or the road)
#define ACT_SUM_PASSES      20u         // Stand A's persistence, 20 passes running (4.2 ms), the same note
#define ACT_V60_RAW         704u        // the 60 V stop: the bus result >> 2 at this or over (12h, 13c M-11)
#define ACT_ADC_TRIG        1679u       // slice 3's compare that triggers the ADC, counting up (cycfg_peripherals.c:931)
#define ACT_E_VALID_EDGES   10u         // the speed is a speed from the 10th hall edge since the enable
#define ACT_LOWER_BY        700         // Stand A's trip, 28 A: phase_trip.lower_by's .data initial value (1,400 - 700 counts
                                        // at 25 counts / A); the identity names it

// the run table the image is frozen in (the hub: the 5-level table is the main form; "Num assist levels" is Ivan's
// setting, and the image is frozen in the form Ivan answers). 5 or 3; the identity names it
#ifndef ACT_LEVELS
#define ACT_LEVELS          5
#endif
#if ACT_LEVELS == 5
#define STAND_TABLE         stand_table5
#elif ACT_LEVELS == 3
#define STAND_TABLE         stand_table3
#else
#error "ACT_LEVELS: 5 or 3"
#endif

// the causes ISR0 writes (the dump names them; SysTick's run engine reads act_isr.cause as a guard)
#define ACT_CAUSE_SUM       1u
#define ACT_CAUSE_V60       2u
#define ACT_CAUSE_OVERRUN   3u

typedef struct {                        // published by SysTick, read by ISR0's pass
    loop_act_set_t k;
    int32_t e_q8;                       // the PLL's speed, erps x 256 (SysTick's; one ms old at most)
    uint8_t e_valid;                    // 10 hall edges since the enable
    uint8_t pad[3];
} act_set_t;

typedef struct {                        // ISR0's records (the dump: every field named in loop_act_hook.c's identity list)
    uint8_t  cause;                     // ACT_CAUSE_*, the first since the enable (0: none)
    uint8_t  sum_n;                     // the sum check's run of passes over its line
    uint8_t  moved, div;                // the cadence
    uint8_t  was_on, held_taken, overrun_run, pad;
    uint16_t edges;                     // hall edges since the enable (saturates)
    uint16_t entry_max;                 // H-3: slice 3's timer at ISR0's entry, the largest (counts, 64 MHz)
    uint16_t end_max;                   // H-3: at the end of a pass cycle, the largest (counting up; 0xFFFF: ended counting down)
    uint16_t pad2;
    uint32_t passes, stale, vec_err, overruns, sum_fires, v60_fires;
    uint32_t big_max;                   // the largest |reading| of the passes since SysTick last took it (counts): stage 2's
    int32_t  sum_max;                   // the largest sum (three-phase form) since recipe 8's last publish (counts) ...
    uint32_t sum_duty;                  // ... and the duty at it (q8.8)
    loop_act_out_t last;                // the pass's last output
    loop_act_out_t held;                // the last output, frozen by the first ISR0 that saw the drive off (13d)
    loop_act_state_t held_s;
} act_isr_t;

// what a watchdog or fault reset leaves (the hub's ruling of 2026-12-13, (ii)(a)): NOLOAD (.act_keep, linker.ld), so
// start-up neither clears nor copies it. SysTick rewrites it every ms once a run has started in this power-on, so after
// a reset it still holds the last power-on's until a new run starts. Valid when magic and check agree (act_keep_ok).
// ISR0 writes one field alone, its first cause, as c | ~c << 8 (valid by itself), so a stop ISR0 makes is kept even
// when SysTick no longer runs
#define ACT_KEEP_MAGIC      0x5045454Bu     // "KEEP"
typedef struct {
    uint32_t magic;
    uint32_t ms;                        // ui32_ms_counter at the last write
    uint32_t overruns, sum_fires, v60_fires, stale, vec_err;
    uint16_t runs, refusals;            // the stand's runs and refusals of the power-on
    uint16_t entry_max, end_max;        // H-3's latches, the largest of the power-on
    uint8_t  running, level, step, end_cause;       // the run now (level, step), the last run's end
    uint8_t  end_level, end_step, guard_kind, stage2_by;
    uint8_t  resets;                    // resets met with this block valid (start-up's count; 0 when written this power-on)
    uint8_t  isr_cause;                 // act_isr.cause at the last write
    uint8_t  pad[2];
    uint32_t check;                     // over the words before it (act_keep_ok)
    uint16_t isr_cause_k;               // ISR0's first cause of the run, c | ~c << 8 (0xFF00: none)
    uint16_t pad2;
} act_keep_t;                           // 56 bytes
extern act_keep_t act_keep;

// SysTick's records (act_ms; the dump reads them by these offsets: tools/diag/act_read.py)
#define ACT_GUARD_AT_ONCE   1u          // the kinds of a guard's stop (the dump)
#define ACT_GUARD_VCHECK    2u

typedef struct {                        // the dump (the identity names it): the engine, the guards, the answer
    stand_t st;
    vcheck_t vc;
    stage_t sg;
    uint8_t guard_kind;                 // ACT_GUARD_*, the run's first
    uint8_t isr_cause;                  // act_isr.cause as the run ended
    uint8_t stage2_by;                  // 1 the fallback, 2 at rest
    uint8_t at_rest;
    uint16_t rest_ms;                   // ms since the last hall edge (saturates)
    uint16_t stage2_ms;                 // stage 1's length when stage 2 fired
    uint16_t edges_run0;                // act_isr.edges at the run's start
    uint16_t lower_by_saved;            // phase_trip.lower_by before a planted step (restored after it)
    uint8_t hall_in, frames_seen, lowered, pad;
    int32_t vbus_mv;                    // the bus this ms (mV; recipe 8's bus)
} act_rec_t;
extern act_rec_t act_rec;

extern volatile uint8_t act_pub;        // which of act_set[] the pass reads (SysTick's one store)
extern volatile uint8_t act_rx4, act_rx5, act_frames, act_throttle;     // ebike_app.c leaves them (the main loop)
extern act_set_t act_set[2];
extern loop_act_state_t act_s;
extern act_isr_t act_isr;

void act_boot(void);                    // main, before the interrupts
uint8_t act_isr0_pass(void);            // ISR0, a pass cycle (FLASH): the stop's cause, 0 for none (ISR0 answers it)
void act_isr0_freeze(void);             // ISR0, the first cycle that sees the drive off (FLASH): the frozen set (13d)
void act_ms(void);                      // SysTick, every ms (its order: protect, control; the recorder after it)
uint8_t act_drive(void);                // the main loop's enable term: a run asks for the drive (STAND-ONLY: the only demand)
uint8_t act_at_rest(void);              // the main loop's enable term: no hall edge for 50 ms (the PLL's timeout, 13b H-1)
void act_publish(void);                 // SysTick, the 200 Hz pass (569's loop_publish's place): recipe 8's frame (loop_obs)
void act_ride_words(uint32_t w[6]);     // the saved ride record's peak_count[0..5] (diag.c): an acting run's summary

#endif
