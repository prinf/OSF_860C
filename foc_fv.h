// SPDX-License-Identifier: GPL-3.0-only
/*
 * foc_fv.h - M46, the fixed-vector step at standstill, half 1 (build 457, VARIANT=reg-rel-fv, STAND ONLY): the types,
 * the constants and the interface. Specification: ebike-docs research/foc/fixed-vector-step-design-2026-12-09.md as
 * closed (X1-X8, N1-N4, R1-R3, G, A1-A3). The sequencer is foc_fv.c (compiled into 457 alone).
 *
 * This header is host-safe (stdint only): tools/diag/fvrace/fv_seq.h includes it, so the race harness, the stand-in
 * and the firmware's sequencer share ONE definition of fv_t.
 *
 * Who writes what:
 *   ISR0:      fv.pulse_n (counts it down while fv_drive); reads fv_drive, fv.angle, fv.hold_duty, fv.pulse_duty,
 *              fv.ceiling - under fv_drive only (X5); in 493 (FV_HOLD) also fv.hold_n (counts it down while no pulse
 *              runs) and fv_hold_exp (sets it when the hold's count is out)
 *   the hub:   fv.token (one aligned 16-bit store), fv.stop (one byte)
 *   5 ms pass: everything else (fv_pass)
 */
#ifndef FOC_FV_H_
#define FOC_FV_H_

#include <stdint.h>

enum { FV_IDLE = 0, FV_ARMING, FV_RAMP, FV_ALIGN, FV_LEVELS, FV_PULSES, FV_REST, FV_DONE, FV_ABORTED };
enum { FV_RUN_A = 1, FV_RUN_D, FV_RUN_Q, FV_RUN_KA, FV_RUN_KB, FV_RUN_KC };
#define FV_KEY              0xA5u
#define FV_TRIP_LOW         400u              // counts: the phase trip while the test may drive (X4)
#define FV_TRIP_LOW_LEVEL2  160000u           // 400 squared: what the 1 ms service writes (motor.c:366)
#define FV_CAP_COMPILED     37u               // the hub's ruling: never above 37 steps, whatever RAM says

// the results table: one row per ramp knee, alignment, level, pulse and step (fv.res); 12 bytes
enum { FV_ROW_DB = 1, FV_ROW_ALIGN, FV_ROW_LEVEL, FV_ROW_PULSE, FV_ROW_STEP };
#define FV_ROW_CAPPED       0x01u             // the ceiling cut this row's duty: never read as a full step (round 12)
#define FV_ROW_HALL         0x02u             // a hall transition was counted during it: left out of the fit
#define FV_ROW_HOLE         0x04u             // 493: the arm ended by abort 15 (a hold had a hole): never read as a measurement

// 493 (the hub's ruling of 2026-12-10, image review F1): a held duty has a second owner outside the pass. ISR0 applies
// the hold only while fv.hold_n > 0 and counts it down (cycles without a pulse); every pass that leaves fv_drive 1
// reloads it. A pass that does not come for FV_HOLD_N cycles (192 x 52.5 us = 10.08 ms) leaves the bridge at duty 0,
// and ISR0 sets fv_hold_exp (sticky): the next pass ends the arm with abort 15 (ends the session), its rows FV_ROW_HOLE.
// 497 (the delta review's D1): the flag is also read by the pass's end (no reload once it is set; the arm ends in that
// pass) and by fv_exit after the switch (any end becomes 15); ARMING never clears it: the gate refuses 17 until a power-off
#define FV_HOLD_N           192u
#define FV_ABORT_HOLE       15u
typedef struct {
    uint8_t  kind;          // 0: FV_ROW_*
    uint8_t  k;             // 1: the level's k (db + k), the pulse's / step's number (0, 1, 2)
    uint8_t  asked;         // 2: the duty step the sequencer asked
    uint8_t  applied;       // 3: what ISR0 applies: min(asked, the ceiling, 37)
    uint8_t  flags;         // 4: FV_ROW_*
    uint8_t  angle;         // 5: the LUT index (ISR0's ui8_lut_index) of this row's vector
    int16_t  iq;            // 6: the 64-cycle mean along the vector at its end, 15-bit (ISR1's Iq; counts = / 8)
    int16_t  id;            // 8: across it, 15-bit
    uint16_t t_ms;          // 10: ms into the arm at its end
} fv_row_t;
#define FV_ROWS             16u

// a copied pulse or step: the 32 ring records from its start (l2_rec_t / diag_rec_t: 8 bytes each)
#define FV_COPY_N           32u
typedef struct {
    uint16_t w[4];
} fv_rec_t;

typedef struct {
    // ---- the names the race harness reads (tools/diag/fvrace/fv_seq.h) ----
    volatile uint8_t  state;        // FV_IDLE ... FV_ABORTED
    volatile uint8_t  abort;        // the last exit's code (0 = a normal end)
    volatile uint8_t  refused;      // the last token's refusal (0 = accepted)
    volatile uint8_t  ended;        // the session ended (aborts 3, 5, 8, 9, 10, 12, 13, 14; 15 with FV_HOLD): every arm refused (13)
    volatile uint8_t  stop;         // the hub's fv stop (one byte, 1)
    volatile uint8_t  trip_low;     // the 1 ms service holds the trip at 400 (X4)
    volatile uint8_t  run;          // the arm: FV_RUN_*
    uint8_t  vbat_40;      // M46 (hub, 2026-12-09): the pack at the arm's token, (mV - 46000) / 40 clamped 0 ... 255
    volatile uint16_t token;        // the hub's one aligned 16-bit write: FV_KEY << 8 | run
    // read by ISR0 under fv_drive only (X5)
    volatile uint16_t hold_duty;    // the duty between pulses and in the levels (0 while waiting: R3)
    volatile uint16_t pulse_duty;   // a pulse's duty
    volatile uint16_t ceiling;      // the cap in RAM: 3.75 V of fundamental in steps (31 ... 36)
    volatile uint8_t  pulse_n;      // cycles left in a pulse: written LAST by the pass, counted down by ISR0 (X6)
    volatile uint8_t  hold_n;       // 493: hold cycles left: reloaded by the pass (FV_HOLD_N), counted down by ISR0 (F1)
    volatile uint16_t angle;        // the test angle, q8.8: ISR0's LUT index is its high byte; ISR1's Park uses it
    // ---- the read-out (the hub reads them by name; written by the pass) ----
    uint8_t  axis;          // the A axis this arm uses (a phase axis: 0, 43, 85, 128, 171, 213)
    uint8_t  axis_kept;     // 1: kept from the last completed arm; 0: chosen from the sector
    uint8_t  axis_sector;   // the sector the axis was chosen from
    uint8_t  db;            // this arm's db (arm A, K) or db_D (arms D, Q)
    uint8_t  halls_align;   // hall transitions in this arm's alignment(s)
    int8_t   first_dir;     // the session's first alignment: the first transition's direction (+1 fwd, -1 back, 0 none)
    uint8_t  halls_after;   // hall transitions after the alignment
    uint8_t  arms;          // arms started this power-on
    uint16_t rest_ms;       // the rest left (0 = over)
    uint16_t arm_ms;        // ms into this arm
    uint8_t  rows;          // rows written in res[]
    uint8_t  copies;        // records copied (pulses / steps) in pulse[]
    uint8_t  frz_ring;      // the ring this arm froze (0 / 1; 0xFF = none)
    uint8_t  frz_asked;     // the duty step at the frozen step
    uint16_t frz_idx;       // the frozen ring's oldest record (l2_ram.frz_idx at the freeze)
    uint16_t frz_ms;        // ms into the arm when the freeze was set
    uint16_t hall_count;    // hall transitions since the power-on (the ring, every record)
    uint8_t  hall_pat;      // the last pattern seen
    uint8_t  frz_set;       // a freeze of this arm is pending
    int16_t  ramp_iq[40];   // every ramp step's mean along the vector, 15-bit (index = the duty step; arm D's knee)
    fv_row_t res[FV_ROWS];
    uint8_t  copy_angle[3]; // each copy's LUT index
    uint8_t  copy_applied[3];   // each copy's applied duty
    uint16_t copy_idx[3];   // the ring index of each copy's first record
    fv_rec_t pulse[3][FV_COPY_N];
} fv_t;

extern volatile uint8_t fv_drive;   // the one switch (X5): set only by the sequencer, cleared first by fv_exit
extern volatile uint8_t fv_hold_exp;    // 493: ISR0 sets it when the hold's count ran out under fv_drive; the pass reads it
extern fv_t fv;

void fv_pass(void);                 // every 5 ms (update_lead_angle's pass), after the means
uint8_t fv_app_duty_held(void);     // read FIRST in update_duty_cycle: 1 -> it writes 0 and returns (R1)
void fv_tick(void);                 // every 1 ms after update_duty_cycle: the app's duty 0 (the belt)
uint8_t fv_trip_low(void);          // read by the 1 ms trip service: min(level, 400)

#endif /* FOC_FV_H_ */
