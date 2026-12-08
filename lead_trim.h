// SPDX-License-Identifier: GPL-3.0-only
/*
 * Corrected lead trim (hub task M5, 2026-12-04; ebike-docs
 * research/foc/regulator-second-analysis-2026-12-04, sections 4.1-4.5).
 *
 * The 200 Hz lead trim of update_lead_angle() (systick.c) steers the measured Id to 0.
 * The firmware computes Id / Iq in a frame that is turned against the rotor's; mode 2
 * turns the 64-cycle means into the rotor frame before the trim's dead band. Nothing
 * else of the trim changes: dead band, slew, +-7 deg clamp, low-speed zeroing,
 * field-weakening freeze, 0-45 deg clamp of the total lead. One integrator, one path
 * to ui16_lead_total_q8_8. Nothing in the PWM interrupts belongs to this.
 * (Since M13, 2026-12-04: the low-speed zeroing is a step in modes 0 and 1 only; in
 * modes 2, 3 and 4 the correction goes to zero at the slew there - systick.c.)
 *
 * ALL CONSTANTS OF THE CORRECTION ARE HERE.
 */
#ifndef LEAD_TRIM_H_
#define LEAD_TRIM_H_

#include <stdint.h>

// ---- frame --------------------------------------------------------------------------
// Source: ebike-docs research/foc/shadow-second-analysis-2026-12-04 (fit of four captures)
// and regulator-second-analysis-2026-12-04, both 2026-12-04. Channel assignment B.
// Rotor q axis = firmware q axis + delta + (half a PWM step) x electrical speed.
//   delta = 33.0 deg (fit; 27-36 deg over the variations tried). Not a measurement.
//   The half step is the time between the stored angle (taken at the start of the PWM
//   cycle) and the current sample (in its middle): 0.5 x 52.5 us x 360 deg = 0.00945 deg
//   per erps. It is the convention the fit of delta used.
//   NOT to be confused with the "1.5 PWM steps" of the same analyses: that is the age of
//   the applied VOLTAGE at the sampling instant (1 step from the compare transfer + this
//   half step) and has no place in turning measured currents. Open range of that timing:
//   1.5-2.5 steps, i.e. this half step may be up to 1.5 steps (0.028 deg per erps).
// No current scale is needed: Id = 0 does not depend on counts per amp.
#define LEAD_TRIM_COS_DELTA_Q15     27482   // cos(33.0 deg) x 32768
#define LEAD_TRIM_SIN_DELTA_Q15     17847   // sin(33.0 deg) x 32768
// speed term as a small angle: eps [rad, Q15] = (PLL velocity x 661) >> 13
//   PLL velocity = 67 units per erps (as FW_TAPER_VEL_* in systick.c);
//   0.00945 deg/erps = 1.6493e-4 rad/erps = 5.4046 Q15/erps = 0.08067 Q15 per velocity unit
#define LEAD_TRIM_EPS_MUL           661
#define LEAD_TRIM_EPS_SHIFT         13

// ---- envelope of mode 2 (report 4.3; proposed stand values, 2026-12-04) ----------------
#define LEAD_TRIM_VEL_PER_ERPS      67
#define LEAD_TRIM_ERPS_ENGAGE       60      // acts from here up ...
#define LEAD_TRIM_ERPS_RELEASE      50      // ... once engaged, down to here
// No upper speed edge and no duty edge (M5c, 2026-12-04; builds 13-20 stopped acting above
// 180 erps and above duty 200). Stand, build 17, 190-225 erps, 3-5 A, duty 185-210: with
// the present trim at its -7 deg stop the corrected Id was -10...-70 counts, with no trim
// -115...-227. So ramping to "no trim" up there is worse than the daily firmware. Mode 2
// now keeps acting: with the corrected Id negative it goes to the same -7 deg stop the
// present trim sits at, through the slew, without an edge.
// Field weakening: its offset is non-zero only with the display's switch on, above 180
// erps, at duty 250 or more and with current to spare. While it is 1.25 deg or more,
// update_lead_angle() freezes the correction - for the present trim and, unchanged, for
// the corrected one (a trim that seeks Id = 0 would wind to -7 deg against the offset).
// Mode 2 therefore has no exit of its own for it any more, and the freeze comes before
// mode 2's ramp to zero: with a "why not" code shown while the offset is 1.25 deg or more
// the correction is held, not ramped (M8b; lead_trim_obs.acting reads 0 then). Mode 1
// ("no trim") ramps regardless.
// "Corrected Id larger than Iq for 0.5 s" no longer latches the trim off: at 220 erps and
// light load that is the normal state, and the +-7 deg clamp bounds the trim anyway.
// Battery reading above which mode 2 stops acting, 0.16 A steps. It is a RAM byte
// (lead_trim_battery_max) so that it can be raised over the debug link on the stand; these
// are its start values. Once above the limit, mode 2 comes back only below limit - 6 steps
// (about 1 A): normal riding crosses any such limit all the time, and without the gap
// every crossing would ramp the correction down and up again.
#define LEAD_TRIM_BATTERY_ADC_MAX       50  // ride and stand variants: 8.0 A nominal (report 4.3, 2026-12-04)
#define LEAD_TRIM_BATTERY_ADC_MAX_TRIM  255 // trim variant: no effective limit. Hub, 2026-12-04, stand, build 21: above the
                                            // limit "no trim" was worse than acting at every point measured. (80 in build
                                            // 24; 143 = the firmware's battery ceiling then, in builds 26-50. The ceiling
                                            // is 149 steps since M10 - battery_scale.h - so 255 keeps "no limit" true.)
#define LEAD_TRIM_BATTERY_HYST          6
#define LEAD_TRIM_I_MIN_15B         160     // mean |I| in the firmware's 15-bit units = 20 raw counts
#define LEAD_TRIM_HOLDOFF_PASSES    100     // back inside the envelope for 0.5 s before acting again
#define LEAD_TRIM_AT_STOP_PASSES    200     // correction at +-7 deg for more than 1 s: a flag, nothing else

// ---- modes (one RAM byte, lead_trim_mode) ----------------------------------------------
#define LEAD_TRIM_MODE_PRESENT      0u      // the present trim, unchanged
#define LEAD_TRIM_MODE_OFF          1u      // no trim: the correction ramps to 0 at the slew and stays
#define LEAD_TRIM_MODE_CORRECTED    2u      // corrected trim; while a "why not" code is shown, ramp to 0
#define LEAD_TRIM_MODE_CORRIDOR     3u      // M9: as 2, with the speed-dependent corridor, the pinned-duty rule, the
                                            // settable step and the holds (lead_trim_cfg below)
#define LEAD_TRIM_MODE_MANUAL       4u      // M9: the correction goes at the slew to lead_trim_cfg.manual_x10, inside the
                                            // corridor (plant measurement on the stand). Never a variant's start value.
// any other value is treated as LEAD_TRIM_MODE_OFF

// ---- modes 3 and 4 (hub task M9, 2026-12-04; ebike-docs
// research/foc/lead-trim-second-analysis-2026-12-04, sections 1, 2, 4, 5) ------------------
// The corridor: limits of the correction against speed, in whole degrees at 60 / 100 / 150 /
// 200 / 250 erps, linear between them, constant outside. Start values = the analysis's table
// (section 2, 2026-12-04; from its fitted model and the stand data of builds 17-34): wider
// where the trim needs room (+10 deg at low speed, -12 deg at high speed), narrower where a
// trim wound to its stop by a wrong measurement does harm (negative at low speed, positive
// at high speed). Whatever the bytes say, a limit is never taken outside
// LEAD_TRIM_UPPER_MAX_DEG / LEAD_TRIM_LOWER_MIN_DEG and never on the wrong side of 0.
#define LEAD_TRIM_CORRIDOR_POINTS   5u
#define LEAD_TRIM_CORRIDOR_ERPS     { 60, 100, 150, 200, 250 }
#define LEAD_TRIM_UPPER_DEFAULT     { 10, 10, 7, 3, 1 }
#define LEAD_TRIM_LOWER_DEFAULT     { -4, -4, -8, -10, -12 }
#define LEAD_TRIM_UPPER_MAX_DEG     12      // hard bounds of the bytes (the analysis rejects "-15...+12 everywhere";
#define LEAD_TRIM_LOWER_MIN_DEG     (-15)   // these only stop a wrong write over the link)
// Step: step per pass = step_gain x |Id| / max(|Iq|, floor), between the firmware's smallest
// step and step_max. Start values x 1 = the firmware's (15 = 0.08 deg, 16 deg/s); the
// analysis recommends x 2, to be set on the stand. Never taken above twice the firmware's.
#define LEAD_TRIM_STEP_DEFAULT      15u     // LEAD_STEP_MAX_Q8_8 (systick.c; checked there)
#define LEAD_TRIM_STEP_LIMIT        30u
#define LEAD_TRIM_IQ_FLOOR_DEFAULT  25u     // x 8 counts = 200 counts (analysis 1: under about 2 A the ratio's gain runs away)
// Pinned duty (analysis 4): at duty >= duty_pin (release 8 below) no angle gives Id = 0 while
// driving; negative-going steps are blocked and a correction below -7 deg is brought up to it.
#define LEAD_TRIM_DUTY_PIN_DEFAULT  244u
#define LEAD_TRIM_DUTY_PIN_RELEASE  8u
// Holds (the correction stays where it is for the pass):
#define LEAD_TRIM_HOLD_BATT_STEPS   20u     // "|Id| > |Iq| for 0.5 s" holds only above 3 A (20 steps of 0.148 A)
#define LEAD_TRIM_HOLD_PASSES       100u
#define LEAD_TRIM_OPT_PINNED        0x01u   // opts: the pinned-duty rule
#define LEAD_TRIM_OPT_RAIL          0x02u   //       hold in a pass with a phase channel at a rail
#define LEAD_TRIM_OPT_ID_GT_IQ      0x04u   //       hold while |Id_corr| > |Iq_corr| for 0.5 s above 3 A
#define LEAD_TRIM_OPT_DEFAULT       0x07u

// 16 bytes in RAM right behind lead_trim_mode and lead_trim_battery_max, the same address in
// every variant. Used by modes 3 and 4 only.
typedef struct {
    int8_t  upper[LEAD_TRIM_CORRIDOR_POINTS];   // 0: degrees
    int8_t  lower[LEAD_TRIM_CORRIDOR_POINTS];   // 5
    uint8_t step_gain;                          // 10: 65536 = 360 deg, per unit of |Id| / |Iq|
    uint8_t step_max;                           // 11: largest step per 5 ms pass, same unit
    uint8_t iq_floor_x8;                        // 12: x 8 raw counts
    uint8_t duty_pin;                           // 13
    uint8_t opts;                               // 14: LEAD_TRIM_OPT_*
    int8_t  manual_x10;                         // 15: mode 4: the correction wanted, 0.1 deg
} lead_trim_cfg_t;
#define LEAD_TRIM_CFG_DEFAULT { LEAD_TRIM_UPPER_DEFAULT, LEAD_TRIM_LOWER_DEFAULT, LEAD_TRIM_STEP_DEFAULT, LEAD_TRIM_STEP_DEFAULT, \
                                LEAD_TRIM_IQ_FLOOR_DEFAULT, LEAD_TRIM_DUTY_PIN_DEFAULT, LEAD_TRIM_OPT_DEFAULT, 0 }
// what "the same as mode 2" is (host check S0): corridor +-7 deg, step x 1, no floor, no rule, no hold
#define LEAD_TRIM_CFG_AS_MODE_2 { { 7, 7, 7, 7, 7 }, { -7, -7, -7, -7, -7 }, LEAD_TRIM_STEP_DEFAULT, LEAD_TRIM_STEP_DEFAULT, 0, 255, 0, 0 }
#define LEAD_TRIM_HOLD_NONE         0u
#define LEAD_TRIM_HOLD_RAIL         1u
#define LEAD_TRIM_HOLD_ID_GT_IQ     2u
#define LEAD_TRIM_HOLD_OUTSIDE      3u      // the corridor moved past the correction: it is being brought in at the slew
#define LEAD_TRIM_HOLD_FOC_ACT      4u      // build 107 only (stand): the first acting step held the correction. From build 127
                                            // the regulator has the trim in mode 1 instead (foc_act.h); not shown any more

// ---- "why not" codes (lead_trim_obs.why): 0 = the corrected trim may act -----------------
#define LEAD_TRIM_WHY_OK            0u
#define LEAD_TRIM_WHY_DRIVE_OFF     1u
#define LEAD_TRIM_WHY_FAULT         2u      // a hard trip is latched
#define LEAD_TRIM_WHY_BRAKE         3u
#define LEAD_TRIM_WHY_NO_TARGET     4u      // no current asked for: throttle released, pedals stopped, level 0, error
#define LEAD_TRIM_WHY_VOLTAGE_LOW   5u      // pack below the cut-off
#define LEAD_TRIM_WHY_SPEED_LOW     6u
#define LEAD_TRIM_WHY_SPEED_HIGH    7u      // builds 9-20 only; never shown from build 21 on
#define LEAD_TRIM_WHY_DUTY          8u      // builds 9-20 only
#define LEAD_TRIM_WHY_BATTERY       9u
#define LEAD_TRIM_WHY_FW            10u     // builds 9-20 only (field-weakening offset not zero)
#define LEAD_TRIM_WHY_HALL          11u     // hall error counter moved: off until the drive has been off
#define LEAD_TRIM_WHY_CURRENT_LOW   12u     // mean |I| under 20 counts
#define LEAD_TRIM_WHY_IMPLAUSIBLE   13u     // builds 9-20 only
#define LEAD_TRIM_WHY_HOLDOFF       14u
#define LEAD_TRIM_WHY_GENERATING    15u     // corrected Iq not positive: the motor is not driving (with Iq
                                            // negative the angle moves Id the other way round)

// Read by address over the debug link, in every mode (in modes 0 and 1 it shows what the
// corrected trim would see and whether it could act). seq is odd while it is written.
typedef struct {
    uint32_t seq;           // 0
    int16_t  id_corr;       // 4: 64-cycle mean Id in the corrected frame, 15-bit units (raw count x 8)
    int16_t  iq_corr;       // 6: same for Iq
    int16_t  corr_q8_8;     // 8: the trim's correction, 65536 = 360 deg (the firmware's lead_corr)
    int16_t  eps_q15;       // 10: the speed term of the rotation, rad x 32768
    uint8_t  mode;          // 12: the mode in use (0 ... 4)
    uint8_t  why;           // 13: LEAD_TRIM_WHY_*
    uint8_t  acting;        // 14: 1 = this pass the correction followed the corrected Id (or was held by the
                            //     field-weakening freeze, as the present trim is); 2 = it ramped to 0
    uint8_t  at_stop;       // 15: 1 = the correction has been at a limit in force for more than 1 s
    // M9 (24 bytes; 16 before build 59):
    int16_t  limit_lo;      // 16: the limits of the correction in force this pass, 65536 = 360 deg
    int16_t  limit_hi;      // 18: (modes 0-2: -7 / +7 deg; modes 3, 4: the corridor at this speed)
    uint8_t  pinned;        // 20: 1 = the pinned-duty rule is in force (mode 3)
    uint8_t  hold;          // 21: LEAD_TRIM_HOLD_* (mode 3)
    uint16_t hall_latches;  // 22: times the hall latch (why 11) has been set since power-on
} lead_trim_obs_t;
typedef char lead_trim_obs_check[(sizeof(lead_trim_obs_t) == 24) ? 1 : -1];
typedef char lead_trim_cfg_check[(sizeof(lead_trim_cfg_t) == 16) ? 1 : -1];

extern volatile uint8_t lead_trim_mode;
extern volatile uint8_t lead_trim_battery_max;  // the byte after lead_trim_mode
extern volatile lead_trim_cfg_t lead_trim_cfg;  // the 16 bytes after that
extern lead_trim_obs_t lead_trim_obs;

// the mode a build starts with: 0 in the ride and stand variants, 2 only in "trim".
// A host build (the simulation harnesses) is always 0.
#if defined(__arm__)
#include "diag_variant.h"
#define LEAD_TRIM_MODE_DEFAULT      DIAG_TRIM_MODE_DEFAULT
#else
#define LEAD_TRIM_MODE_DEFAULT      LEAD_TRIM_MODE_PRESENT
#endif
#define LEAD_TRIM_BATTERY_DEFAULT   ((LEAD_TRIM_MODE_DEFAULT == LEAD_TRIM_MODE_CORRECTED) ? LEAD_TRIM_BATTERY_ADC_MAX_TRIM : LEAD_TRIM_BATTERY_ADC_MAX)

#endif /* LEAD_TRIM_H_ */
