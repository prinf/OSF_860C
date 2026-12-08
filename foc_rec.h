// SPDX-License-Identifier: GPL-3.0-only
/*
 * Record of the Id regulator's runs (hub task M17 item 1, 2026-12-04; ebike-docs
 * research/foc/stage1-design-analysis-2026-12-04, section 5). STAND VARIANT ONLY (DIAG_FOC_REC,
 * diag.h); the ride and trim images do not contain it. OBSERVE ONLY: nothing reads it back.
 *
 * One set of cells in RAM, no flash format. The hub reads it over the debug link at the end of a
 * block and clears it:  write cmd = 2 (freeze) -> wait for state bit 0 -> read the struct ->
 * write cmd = 1 (clear: cells and counters to 0, `clears` + 1, running again).
 * The firmware takes a command within 5 ms (once per 200 Hz pass) and writes cmd back to 0.
 *
 * CELLS: speed band (170-229, 230-259, 260-289, 290-329, 330-369, 370+ erps) x load band by the
 * 64-cycle mean of the corrected-frame Iq (under 100 counts, 100-300, above 300; negative = under
 * 100). One sample per millisecond with the drive enabled (the FOC shadow's sample), 170 erps and
 * above. A cell stops at 65 535 samples (65 s in one cell) with all its sums, so its means stay right.
 *
 * COUNTERS since the last clear: runs started, runs ended by cause, passes held by cause, aborts by
 * cause (the cause numbers are foc_act.h's), phase-current trips with what was cutting the duty.
 *
 * No hardware access and no globals: tools/diag/rec_test.c compiles this file and foc_rec.c as they are.
 */
#ifndef FOC_REC_H_
#define FOC_REC_H_

#include <stdint.h>

#define FOC_REC_SPEED_BANDS     6u
#define FOC_REC_LOAD_BANDS      3u
#define FOC_REC_ERPS            { 170, 230, 260, 290, 330, 370 }    // lower edge of each speed band
#define FOC_REC_IQ_1_15B        800         // 100 counts x 8: load band 1 from here ...
#define FOC_REC_IQ_2_15B        2400        // ... to here (300 counts) inclusive; above: band 2
#define FOC_REC_DUTY_PIN        244u        // "samples with the duty at 244 or above"
#define FOC_REC_CELL_MAX        0xFFFFu

#define FOC_REC_CMD_NONE        0u
#define FOC_REC_CMD_CLEAR       1u          // everything to 0 (not `clears`), then running
#define FOC_REC_CMD_FREEZE      2u          // nothing is added until a clear or a run
#define FOC_REC_CMD_RUN         3u          // running again without a clear
#define FOC_REC_STATE_FROZEN    0x01u

#define FOC_REC_EXITS           14u         // causes 0 ... 13 (foc_act.h: FOC_ACT_WHY_*); a larger number counts in 13
#define FOC_REC_HOLDS           10u         // causes 0 ... 9 (foc_act.h: FOC_ACT_HOLD_*); 0 is not counted (8 until build 131)
#define FOC_REC_ABORTS          8u          // causes 0 ... 7 (foc_act.h: FOC_ACT_ABORT_*)

// what was taking the duty down in the 128 ... 256 ms before a phase-current trip
#define FOC_REC_CUT_PHASE_RMS   0x01u       // the 1/8-per-ms cut of the phase RMS check (systick_security_checks)
#define FOC_REC_CUT_MOTOR_RMS   0x02u       // the same of the motor RMS check
#define FOC_REC_CUT_BATT_SLOW   0x04u       // the same of the slow battery-current limit
#define FOC_REC_CUT_OVERSHOOT   0x08u       // the battery-current overshoot cutback (1/8 per ms)
#define FOC_REC_CUT_DUTY_TARGET 0x10u       // normal ramp-down: the duty target is below the duty (release, no assist)
#define FOC_REC_CUT_BATT_TARGET 0x20u       // normal ramp-down: battery reading above its target
#define FOC_REC_CUT_OTHER       0x40u       // normal ramp-down: phase-current estimate above its limit, or pack voltage low
#define FOC_REC_CUT_BRAKE       0x80u       // normal ramp-down: brake

typedef struct {
    uint16_t n;                 // 0: samples
    uint16_t at_bound;          // 2: samples with the regulator's angle at a bound in force
    uint16_t pinned;            // 4: samples with the duty step at FOC_REC_DUTY_PIN or above
    uint16_t acting;            // 6: samples with the regulator's angle applied
    uint32_t erps_sum;          // 8: mean speed = erps_sum / n
    int32_t  id_sum, iq_sum;    // 12, 16: rotor-frame currents of the shadow's sample, raw counts (rounded from x 8)
    int32_t  vd_sum, vq_sum;    // 20, 24: the applied vector, rotor frame, compare counts (rounded from c16)
    uint32_t batt_sum;          // 28: battery reading, steps
    int32_t  applied_sum;       // 32: the regulator's applied angle, 65536 = 360 deg
    int32_t  wanted_sum;        // 36: the regulator's wanted angle (in dry mode: what it would apply)
} foc_rec_cell_t;               // 40 bytes

// RAM, address from the map. cmd is written by the hub; everything else by the firmware.
typedef struct {
    uint8_t  cmd;               // 0: FOC_REC_CMD_*; the firmware writes it back to 0
    uint8_t  state;             // 1: FOC_REC_STATE_FROZEN
    uint8_t  clears;            // 2: clears done since power-on (wraps): the hub sees its clear has happened
    uint8_t  trips;             // 3: phase-current trips since the clear (stops at 255)
    uint8_t  trip_cut_last;     // 4: FOC_REC_CUT_* at the last trip
    uint8_t  trip_cut_or;       // 5: FOC_REC_CUT_* of all trips since the clear
    uint8_t  trip_state_last;   // 6: the regulator's state at the last trip (FOC_ACT_STATE_*)
    uint8_t  reserved;          // 7
    uint16_t entries;           // 8: runs started (dry or act)
    uint16_t passes;            // 10: 200 Hz passes since the clear (stops at 65535 = 327 s)
    uint16_t exits[FOC_REC_EXITS];      // 12: runs ended, by the cause shown in the pass they ended
    uint16_t holds[FOC_REC_HOLDS];      // 40: passes held while running, by cause
    uint8_t  aborts[FOC_REC_ABORTS];    // 60: latched aborts, by cause (56 until build 131)
    foc_rec_cell_t cell[FOC_REC_SPEED_BANDS][FOC_REC_LOAD_BANDS];   // 68 (64 until build 131)
} foc_rec_t;                    // 788 bytes
typedef char foc_rec_cell_check[(sizeof(foc_rec_cell_t) == 40) ? 1 : -1];
typedef char foc_rec_size_check[(sizeof(foc_rec_t) == 788) ? 1 : -1];

// one sample (1 kHz, drive enabled)
typedef struct {
    uint16_t erps;
    int16_t  iq_mean;           // 64-cycle mean of the corrected-frame Iq, raw count x 8: picks the load band
    int16_t  id, iq;            // the sample's rotor-frame currents, raw count x 8
    int16_t  vd, vq;            // the applied vector, c16
    int16_t  applied, wanted;   // the regulator's angles, 65536 = 360 deg
    uint8_t  battery;
    uint8_t  duty;
    uint8_t  at_bound;
    uint8_t  acting;
} foc_rec_in_t;

void foc_rec_sample(foc_rec_t *r, const foc_rec_in_t *in);
// once per 200 Hz pass, after the regulator's: takes the hub's command, then counts. States are
// FOC_ACT_STATE_* (1 = dry, 2 = act are "running"); why / hold / abort are the regulator's of this pass.
void foc_rec_pass(foc_rec_t *r, uint32_t state_before, uint32_t state, uint32_t why, uint32_t hold,
                  uint32_t abort_before, uint32_t abort);
// a phase-current trip has just been counted
void foc_rec_trip(foc_rec_t *r, uint32_t cut_flags, uint32_t state);

// ---- STAND PROBES FOR THE RELEASE CURE (M19d; stand image only; ebike-docs research/foc/release-cure-review-2026-12-05).
// RAM `probe_rel` (systick.c), address from the map, written by the hub. THESE ACT ON THE DRIVE. Start values (0) =
// today's drive. Three bytes of byte alignment: they sit in a 3-byte hole that alignment leaves in the stand image,
// which has no other RAM (with them 4 bytes are free, as before).
//   (1) ramp_inv: the duty's ramp-down for a falling TARGET (duty target or battery-current target, nothing else
//       asking for less) is never faster than this inverse step: step = the slower of the controller's and this one.
//       0 ... 9 = 9 = today (no effect: the controller's step is never faster than 9); above 73 = 73. The brake, low
//       voltage, the phase-current estimate, the overshoot cutback and the 1/8 cuts are untouched.
//   (2) lead_deg: a NEGATIVE lead offset, whole degrees, 0 ... -25 (other values are limited and written back), added
//       to the total lead. The applied offset (lead_qd, quarter degrees) walks toward it by a quarter degree every
//       fifth 200 Hz pass (25 ms: 1 deg per 100 ms) while: the drive is enabled, a target > 0, no brake, duty step 244
//       or above, the PLL's filtered speed 250 erps or above. Anything else: the setting is cleared to 0 and the
//       offset walks back to 0 at the same rate (at once to 0 with the drive off). While the offset is below 0 field
//       weakening does not grow. For the probe: the regulator off (foc_act.mode 0), the lead trim in mode 1.
typedef struct {
    uint8_t  ramp_inv;          // 0: SETTING (1)
    int8_t   lead_deg;          // 1: SETTING (2), whole degrees
    int8_t   lead_qd;           // 2: the offset applied, quarter degrees (-100 = -25 deg)
} rel_probe_t;                  // 3 bytes, byte alignment
typedef char rel_probe_size_check[(sizeof(rel_probe_t) == 3) ? 1 : -1];
#define REL_PROBE_RAMP_MIN      9u      // PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN (systick.c checks they agree)
#define REL_PROBE_RAMP_MAX      73u     // PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT (the same)
#define REL_PROBE_LEAD_MIN_DEG  (-25)
#define REL_PROBE_ERPS_MIN      250u
#define REL_PROBE_DUTY_MIN      244u    // FW_DUTY_LOW

#endif /* FOC_REC_H_ */
