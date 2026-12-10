// SPDX-License-Identifier: GPL-3.0-only
/*
 * THE TORQUE AXIS, T1 - THE LIMIT LAW ON THE MEASURED CURRENT (hub tasks M26 / M27, 2026-12-06): reg-rel only.
 * Plan: ebike-docs research/foc/torque-axis-plan-2026-12-06/README.md, with agreement-motor-session.md (it rules where
 * the two differ). M26: the law computed and counted (mode 1, dry). M27 (step c): MODE 2 ACTS - systick.c's duty
 * controller takes the step from here (tq_lim_down below and the ramp-up's min) and field weakening's growth and the
 * regulator's give-back wait while the law acts at or over its level (tq_lim_holding; M32: was "binds"). Mode 0 at power-on: the drive as without the law.
 * M28 (T2, STAND ONLY): MODE 3 acts as mode 2 with the level scaled by the throttle lever: in force only in a 25 ms cycle
 * in which the ADC lever set the battery target (ebike_app.c's tq_lim_thr_cmd: pedal assist, the virtual throttle and the
 * lever at rest are not limited); level x demand / 256, the demand = the curve (tq_lim_thr_curve) of the lever's position
 * on its 10-bit reading (tq_lim_thr_pos), its rise limited per pass, its fall at once.
 * M29 (review M1 / M2 of M28): NO START VALUE in mode 3 while the lever commands, decided from the mode byte and the
 * lever's bit, not from a pass: the duty rises from where it is by the up-step (the law's or today's). In mode 2 the
 * start value is a link setting (start2, 0 ... 30 at the read, 30 at power-on = today; 0 = none): tq_lim_start.
 * (257 lowered it to 18 after a pass with ACT: from rest that pass came too late in about 4 starts of 5, and at a held
 * wheel the start value could throw the duty back up after the law's ramp-down.)
 *
 * Per 200 Hz pass (tq_lim_step, called by systick.c after the release regime's pass):
 *   SETTINGS  written over the link into the struct; the firmware cannot refuse a write, so the bounds are applied
 *             where they are read, every pass: mode above TQ_LIM_MODE_TOP (3) -> off, flag IGNORED; level clamped to TQ_LIM_LEVEL_MIN ... TQ_LIM_LEVEL_MAX (settable
 *             downward only from the compiled 900, the start value); gain clamped to TQ_LIM_GAIN_MIN ... TQ_LIM_GAIN_DEFAULT;
 *             path: 2 = TQ_LIM_PATH_FF, anything else = TQ_LIM_PATH_RAMP; ff_k clamped to 0 ... TQ_LIM_FF_K_MAX;
 *             ff_max clamped to 0 ... TQ_LIM_FF_MAX_MAX.
 *   QUANTITY  q = Iq of the mean (lead_trim_obs.iq_corr, the trim's frame) at TQ_LIM_AMP_ERPS and above; below, the
 *             amplitude of the mean vector sqrt(Id^2 + Iq^2), so that a wrong angle at a stall cannot hide current.
 *             Raw units as the means (count x 8). Taken on a fresh mean in every pass with mode >= 1.
 *   IN FORCE  mode >= 1; drive enabled; no brake; the duty target at its top (not walk, cruise, lube, calibration);
 *             a riding mode 1 ... 5 and not the testing mode (`mode_ok`, the caller's); below the speed edge; the
 *             release regime's ZONE and ACTIVE flags clear.
 *   EDGE      the speed is min(hall, filtered): in force below TQ_LIM_ERPS_IN, out at TQ_LIM_ERPS_OUT and above
 *             (hysteresis; kept in every mode, so it is right when the law is switched on).
 *   STEP      ((level x 8 - q) x gain) / 512, TRUNCATED TOWARD ZERO (C division; not an arithmetic >> 9, which would
 *             floor a negative step one unit further down - review m5 of M26), in duty / 65536 a ms (ui16_g_duty_cycle
 *             units; gain 21: 0.33 a count, the design's Ki at 47 V);
 *             TQ_LIM_NO_LIMIT when not in force. Not fresh: the last step is kept for that pass and counted (stale).
 *   WOULD BIND  step < the duty controller's ramp-up step (the law would set the step: down, or a smaller up-step);
 *             DOWN: step < 0. Counted in modes 1 and 2 alike (in mode 2 it does set the step: flag ACT).
 *   ACTING    mode 2 and in force: flag ACT; the duty controller then reads `step` (tq_lim_act_step) every ms:
 *             - step < 0: one more ramp-down reason (the agreed hook, both paths): alone, the step taken is
 *               min(today's ramp-down step, -step); beside another reason the duty controller runs as today. The
 *               release regime's floor is not entered for the law's reason alone.
 *             - 0 <= step < the ramp-up step: the up-step is the step (0: no ramp-up). The start value and top as today.
 *             - step <= 0 while acting (M32; M27 had ACT and BIND): no growth of field weakening, no give-back by the
 *               regulator (tq_lim_holding).
 *   FEED-FORWARD (path 2; M27 REVIEW POINT, Ivan's requirement "never more power than the limit", hub ruling
 *             2026-12-06): in a pass in which the law ACTS, with q >= level - TQ_LIM_FF_BAND counts and the filtered
 *             speed lower than in the last pass, the duty also comes down by ff_k x (the fall, erps), at most ff_max / 8
 *             duty steps, ON TOP of any ramp: the duty then follows a speed fall (back EMF) instead of the ramp-down's
 *             fixed rate. Only ever down, only for a fall, only in force near the level, bounded per pass. Handed to
 *             the duty controller as `ff_due` (it stays the only writer of the duty) and taken once. ff_k 220 =
 *             0.86 duty steps per erps (the S1 fit, research/m27-s1-replay-2026-12-06/feed-forward.md).
 *   FALL      the largest drop of the filtered speed between two passes while binding (erps / 5 ms; the previous
 *             speed is the caller's, clamped to 255): shows a speed fall the ramp could not follow (cap 1 covers about
 *             1.5 erps / 5 ms at today's default ramp-down, 0.26 duty / ms against 0.86 duty / erps [calc, S1 fit]).
 * Mode 0: nothing is computed or counted (the record stays 0); only the edge state and the trip count are followed.
 * No hardware access and no globals here: tools/diag compiles it on the host (tq_test.c).
 */
#ifndef TQ_LIM_H_
#define TQ_LIM_H_
#include <stdint.h>

// ---- the law's constants. TQ_LIM_MODE_TOP may be set from outside for the HOST test only
#if !defined(DIAG_HOST) && defined(TQ_LIM_MODE_TOP)
#error "TQ_LIM_MODE_TOP is the image's highest mode: not to be set from outside a host test"
#endif
#ifndef TQ_LIM_MODE_TOP
#define TQ_LIM_MODE_TOP         3u      // M28: 3 = acting with the level scaled by the lever (T2)
#endif
#define TQ_LIM_MODE_OFF         0u
#define TQ_LIM_MODE_DRY         1u      // computes and counts, does not act
#define TQ_LIM_MODE_ACT         2u      // acts (M27)
#define TQ_LIM_MODE_ACT_SCALED  3u      // acts with the level scaled by the throttle lever (M28, T2; stand only)
#define TQ_LIM_LEVEL_MAX        900u    // counts: the compiled level, the start value and the upper bound of a level set over the link
#define TQ_LIM_LEVEL_MIN        300u    // counts
#define TQ_LIM_GAIN_DEFAULT     21u     // the start value and the upper bound
#define TQ_LIM_GAIN_MIN         5u
#define TQ_LIM_ERPS_IN          220u    // in force below ...
#define TQ_LIM_ERPS_OUT         230u    // ... out at or above
#define TQ_LIM_AMP_ERPS         50u     // below: q is the amplitude of the mean vector
#define TQ_LIM_TRIP_PASSES      50u     // 250 ms: a phase trip this soon after a binding pass counts in trips_bind
#define TQ_LIM_NO_LIMIT         32767   // the step when not in force
#define TQ_LIM_OVER_0           500u    // counts: the record's three levels, counted at once whatever level is set
#define TQ_LIM_OVER_2           900u
#define TQ_LIM_PATH_RAMP        1u      // path setting: the agreed hook (start value; any value but 2 reads as this)
#define TQ_LIM_PATH_FF          2u      // path setting: the agreed hook + the speed feed-forward
#define TQ_LIM_FF_K_DEFAULT     220u    // duty / 65536 per erps of fall (0.86 duty steps): the start value
#define TQ_LIM_FF_K_MAX         240u    // the upper bound (0.94 duty steps per erps) of a value set over the link
#define TQ_LIM_FF_MAX_DEFAULT   16u     // 1/8 duty steps a pass (2 duty steps): the start value
#define TQ_LIM_FF_MAX_MAX       32u     // the upper bound (4 duty steps a pass)
#define TQ_LIM_FF_BAND          100u    // counts: the term acts from q >= level - this (M29: or level / 2 if less - mode 3's
                                        // small levels; the link's levels are >= 300, unchanged)
// M28 (T2): the throttle lever's demand in mode 3 (all on the 10-bit reading; the settings are bytes bounded at the read)
#define TQ_LIM_THR_HALF_DEFAULT 128u    // the curve: the output at half lever, /256: M29 LINEAR at power-on (the hub's
                                        // measurement of 2026-12-06: the lever itself reads 33-36 % of its span at half
                                        // travel; M28 had 96 = 37.5 % on top of that). Settable 64 ... 128
#define TQ_LIM_THR_HALF_MIN     64u     // 25 % (the steepest progressive curve the Bezier allows)
#define TQ_LIM_THR_HALF_MAX     128u    // 50 % = linear (nothing regressive)
#define TQ_LIM_THR_RISE_DEFAULT 4u      // the demand's rise, /256 a pass: full scale in 64 passes (320 ms)
#define TQ_LIM_THR_RISE_MIN     1u
#define TQ_LIM_THR_RISE_MAX     64u
// M29: the duty controller's start value (duty steps): today's (PWM_DUTY_CYCLE_STARTUP, checked equal in systick.c); in
// mode 2 the setting start2, never above today's
#define TQ_LIM_START_TODAY      30u
// M34: pedal assist on torque (Power mode; research/m34-pedal-assist-2026-12-07/design.md in the hub). The pedals' demand
// = level value x pedal torque unit x TQ_LIM_PED_K / 2048 counts, computed by ebike_app.c's Power mode, at most
// TQ_LIM_LEVEL_MAX: 330 / 2048 = 0.1611 = the second analysis's 0.1533 counts per (level value x unit) + 5 %. In modes
// 1 and 3 the law's level is the larger of it and the lever's, capped at TQ_LIM_CAP_BASE + TQ_LIM_CAP_SLOPE x erps
// (500 counts, about 20 A, at rest; 900 from 57 erps): the standstill limit for the gear (decision 4, the hub's ruling)
#define TQ_LIM_PED_K            330u
#define TQ_LIM_CAP_BASE         500u    // counts
#define TQ_LIM_CAP_SLOPE        7u      // counts per erps
// M34 commit 2 (form B, the setting z_tq_up, 0 at power-on): below 80 rpm Power mode's battery target is ALSO computed
// with the cadence in its product taken as min(cadence + 12, 80) - a copy, the cadence itself untouched - and that
// larger target is used while the law may act on the pedals (tq_lim_raise_ok); 80 rpm and up: today's formula exactly
#define TQ_PED_RAISE_RPM        80u
#define TQ_PED_RAISE_ADD        12u
// M41 (reg-rel-limit-ped, the hub's ruling of 2026-12-08: one new acting behaviour per ride): TQ_LIM_THR_FIXED 1 = in
// mode 3 the ADC lever's command is the set level itself (not level x the lever's curve, not under the cap) and a lever
// start takes mode 2's start value - with the lever the law is 373's plain ceiling; the pedals are mode 3's. "The larger
// of lever and pedals" still holds (the pedals are bounded by the level), so nothing is cut at a hand-over. 0 = M28's
// torque throttle, every other image. From DIAG_TQ_BOOT (diag_variant.h via diag.h, read before this file: systick.c
// checks the two agree); a host test may set it
#ifndef TQ_LIM_THR_FIXED
#if defined(DIAG_TQ_BOOT) && ((DIAG_TQ_BOOT == 4) || (DIAG_TQ_BOOT == 5))     // M41: 409, 413
#define TQ_LIM_THR_FIXED        1
#else
#define TQ_LIM_THR_FIXED        0
#endif
#endif
// M47 (cure 3 of the hub's research/foc/pedal-start-delay-433-2026-12-09.md, the hub's ruling of 2026-12-09: the
// response first, never slower than 373 / 369): TQ_LIM_EXCESS 1 = in mode 3 while the pedals command (the lever does
// not) the law LIMITS ONLY THE EXCESS - (i) a step >= 0 does not slow the duty's rise (today's up-step), the law only
// ramps down (step < 0: q more than 3 counts over the ceiling); (ii) the feed-forward only at q >= the ceiling (band 0);
// (iii) the start value today's 30, but none after the law has ramped down in the same assist run (systick.c: from
// the ramp-down until the battery target is 0 or the motor off), so a start against a held wheel does not cycle
// between 30 and the ramp-down. The ceiling = the demand + TQ_LIM_EXCESS_MARGIN (below). Below the ceiling the duty is
// then mode 0's (369), ms by ms (glue_rel_m47). The original lines are untouched: each point is a line added before.
// 1 in build 461 alone (VARIANT=reg-rel-limit-excess: DIAG_EXCESS, diag.h; every file using the law includes diag.h
// first), 0 in every other image (host tests: -DTQ_LIM_EXCESS=0 / 1)
#ifndef TQ_LIM_EXCESS
#if defined(DIAG_EXCESS) && DIAG_EXCESS
#define TQ_LIM_EXCESS           1
#else
#define TQ_LIM_EXCESS           0
#endif
#endif
// M47 (critique Round 15, adopted by the hub 2026-12-09): the ceiling is the demand + this margin (counts; bounded by the
// level setting, then the cap 500 + 7 x erps), and the feed-forward is armed only at or over that ceiling - at the first
// level 373's steady current sits 2-10 counts under the demand while the pass mean moves 8-56 counts from pass to pass;
// a ceiling at the demand would trim at every pedal stroke. 60 by the hub's ruling of 2026-12-09 (40 / 60 from the host
// runs: at 60 no down or feed-forward pass at a firm first-level push at 12 km/h; the reply first). Used only with
// TQ_LIM_EXCESS (a host test may set it); diag.c's identity for 461 names it (variant_chain checks)
#ifndef TQ_LIM_EXCESS_MARGIN
#define TQ_LIM_EXCESS_MARGIN    60u
#endif
// M47 F1 (the review of 461, the hub's ruling of 2026-12-09): TQ_LIM_EXCESS_373 1 = the drive obeys the LOWER of 373's
// law (mode 2: the plain ceiling at the level setting) and the excess ceiling: on a rise the up-step is at most 373's
// step at the level setting (tq_lim_step373), and the feed-forward is armed where 373 arms it as well (q >= the level
// setting - its band) - so the drive is never less protective than 373 and equals 373 below the ceiling. With
// TQ_LIM_EXCESS only; 0 in 461 (bit-identical), set by its successor's variant
#ifndef TQ_LIM_EXCESS_373
#if defined(DIAG_EXCESS) && (DIAG_EXCESS >= 2)
#define TQ_LIM_EXCESS_373       1
#else
#define TQ_LIM_EXCESS_373       0
#endif
#endif

// ---- flags (tq_lim_t.flags, this pass)
#define TQ_LIM_F_IN_FORCE       0x01u
#define TQ_LIM_F_BIND           0x02u   // in force and step < the ramp-up step: the law would set the step
#define TQ_LIM_F_DOWN           0x04u   // in force and step < 0: the law would ramp down
#define TQ_LIM_F_BELOW_EDGE     0x08u   // the edge's state (kept from pass to pass)
#define TQ_LIM_F_AMP            0x10u   // q is the amplitude (below TQ_LIM_AMP_ERPS)
#define TQ_LIM_F_STALE          0x20u   // in force without a fresh mean: the last step kept
#define TQ_LIM_F_IGNORED        0x40u   // the mode byte was above TQ_LIM_MODE_TOP and read as off
#define TQ_LIM_F_ACT            0x80u   // mode 2 or 3 and in force: the duty controller takes `step` (M27, M28)

typedef struct {
    // ---- settings, written over the link (bounds applied at the read, above); start values in systick.c
    uint8_t  mode;          // 0: 0 off, 1 dry, 2 act, 3 act with the level scaled by the lever (M28)
    uint8_t  gain;          // 1: 5 ... 21
    uint16_t level;         // 2: counts, 300 ... 900 (900 at power-on); in mode 3 the level at full lever
    // ---- this pass (for the hub's poll)
    int16_t  step;          // 4: duty / 65536 a ms; TQ_LIM_NO_LIMIT when not in force
    int16_t  q;             // 6: raw (count x 8), the last fresh value; amplitude clamped to 32767
    uint8_t  flags;         // 8: TQ_LIM_F_*
    uint8_t  since_bind;    // 9: passes since the last binding pass, stops at 255 (255 also: none)
    uint8_t  trips_seen;    // 10: the phase-trip count at the last pass
    uint8_t  seq;           // 11: passes with mode >= 1 (wraps): the poll sees the law running
    // ---- the record of this power-on: saved behind the release record in the trip page (bytes 12 ... 47 -> page 140 ... 175)
    uint32_t in_force;      // 12: passes in force
    uint32_t bind;          // 16: passes in force in which the law would set the step (TQ_LIM_F_BIND)
    uint32_t down;          // 20: passes in force in which it would ramp down (TQ_LIM_F_DOWN)
    uint32_t over_0;        // 24: passes in force with q >= 500 counts
    uint16_t thr_on;        // 28: M28: passes in mode 3 with the lever in command (stops at 65535) (M27: over[1])
    uint16_t thr_dem;       // 30: M28: the lever's demand after the curve and the rise limit, 0 ... 256 (working); M31: out of command q x 32 / level
    uint32_t over_2;        // 32: passes in force with q >= 900 counts
    uint16_t q_max;         // 36: the largest q in force (raw), and where:
    uint8_t  q_max_erps;    // 38: min(hall, filtered speed) (< 230 in force)
    uint8_t  thr_rise;      // 39: M28 setting: the demand's rise /256 a pass, 1 ... 64 (4) (M27: q_max_duty)
    uint16_t stale;         // 40: passes in force without a fresh mean (stops at 65535)
    uint8_t  thr_half;      // 42: M28 setting: the curve's output at half lever /256, 64 ... 128 (96) (M27: edge_out)
    uint8_t  start2;        // 43: M29 setting: the start value in mode 2, duty steps, 0 ... 30 at the read (30 = today;
                            //     0 = none). (M28: thr_start, mode 3's lowered start value, removed)
    uint8_t  trips_bind;    // 44: phase trips within TQ_LIM_TRIP_PASSES after a binding pass (stops at 255)
    uint8_t  trips_in;      // 45: phase trips in a pass in force (stops at 255)
    uint16_t level_used;    // 46: the level (counts) in force at the last pass in force: the one `bind` and `down` used
                            //     (mode 3: the scaled level)
    // ---- M27 (the record continues)
    uint32_t acted;         // 48: ms in which the law set the duty's step (mode 2): it alone ramped down, or it cut or
                            //     stopped a ramp-up
    uint32_t ff_taken;      // 52: the duty the feed-forward took, in duty / 65536 (path 2)
    uint16_t ff_passes;     // 56: passes in which the feed-forward took duty (stops at 65535)
    uint8_t  fall_max;      // 58: the largest speed drop between two binding passes (erps / 5 ms, filtered speed)
    // ---- M27 settings, written over the link (bounds applied at the read); inside the saved block, so the page shows them
    uint8_t  path;          // 59: 1 the agreed hook, 2 + the speed feed-forward (any other value reads 1)
    uint8_t  ff_k;          // 60: duty / 65536 per erps of fall, 0 ... 240 (220 at power-on)
    uint8_t  ff_max;        // 61: 1/8 duty steps a pass, 0 ... 32 (16 at power-on)
    // ---- working
    uint16_t ff_due;        // 62: duty / 65536 to take in the duty controller's next ms (set every pass, taken once)
} tq_lim_t;                 // 64 bytes
typedef char tq_lim_size_check[(sizeof(tq_lim_t) == 64u) ? 1 : -1];
#define TQ_LIM_RECORD_OFFSET    12u     // the record: bytes 12 ... 61 (M26: 12 ... 47)
#define TQ_LIM_RECORD_BYTES     50u

typedef struct {
    int16_t  id, iq;        // lead_trim_obs.id_corr, iq_corr (raw, count x 8)
    uint16_t erps, erps_f;  // hall speed, filtered speed
    uint16_t up_step;       // the duty controller's ramp-up step (ui16_controller_duty_cycle_ramp_up_step)
    uint8_t  fresh;         // a new mean this pass
    uint8_t  enabled;       // ui8_motor_enabled
    uint8_t  brake;         // ui8_brake_state
    uint8_t  duty_top;      // the duty target at its top (ui8_controller_duty_cycle_target == ui8_pwm_duty_cycle_max)
    uint8_t  mode_ok;       // riding mode 1 ... 5 and the normal running mode
    uint8_t  rel_flags;     // foc_rel.flags (ZONE 0x01, ACTIVE 0x02: foc_rel.h)
    uint8_t  trips;         // phase_trip.count
    uint8_t  spd_prev;      // the filtered speed of the previous pass, clamped to 255 (the caller keeps it)
    uint8_t  thr_cmd;       // M28: the ADC lever set the battery target in the last 25 ms cycle (ebike_app.c)
    uint16_t thr_raw;       // M28: the lever's 10-bit reading (ui16_adc_throttle)
    uint8_t  thr_lo, thr_hi;    // M28: the lever's stored min and max, 8-bit scale (ebike_app.c's settings)
    uint16_t ped_dem;           // M34: the pedals' demand, counts (tq_ped_dem: ebike_app.c's Power mode, else 0)
} tq_lim_in_t;
#define TQ_LIM_REL_OUT          0x03u   // = FOC_REL_F_ZONE | FOC_REL_F_ACTIVE (checked in systick.c)

// ---- M29 (item 5, as the hub ruled after the review of 2026-12-06, S1): THE STALL RULE - the blocked-motor stop (E04)
// also on the current's amplitude, in every mode of the law (reg-rel), as I^2 x t. Today's E04 needs > 2.96 A of BATTERY
// current for 1 s; at a held wheel the battery gives only the losses (0.9 A at q 900 on the stand, 2026-12-06). That rule
// is kept exactly as it is, with its own counter (ebike_app.c); this one runs beside it, in check_system, every 4th
// main-loop cycle (a "tick": nominally 100 ms; the reviewer measured 104 ms).
// GATE: "the speed reads 0" - ui16_motor_speed_erps under MOTOR_BLOCKED_ERPS_THRESHOLD, which in this firmware means
// under 20 erps or before the 10th hall edge after a stop (pll_get_erps reads 0 there and jumps to 20 and more): about
// 0.6 ... 4.3 km/h by gear. Not "under 10 erps".
// SUM: a = the amplitude of the 200 Hz mean currents (lead_trim_obs id_corr / iq_corr, raw = counts x 8) in counts. In a
// tick with the speed reading 0 and a over the floor (250 counts), the sum grows by a^2 - 250^2 (counts^2); in any
// other tick it falls by TQ_STALL_RATE = 900^2 - 250^2 (the rate at which it grows at 900 counts: a full sum empties in
// the setting's time at rest), not below 0. E04 in a growing tick in which the sum reaches the budget
// T x 10 x TQ_STALL_RATE: T seconds at 900 counts; about 61 s at 400, 20 s at 600, 6.4 s at 1000, never at 250 or under
// (T = 8). T: tq_lim_stall, a byte over the link, read as 2 ... 20 s - NO off value; 8 s at power-on (tq_lim_boot).
// CLEAR: only an E04 that this rule set (`why`; the battery rule's and any other stay until power-off, as today): when
// the command is released - the app's battery-current target ui8_adc_battery_current_target is 0, i.e. no lever, no
// pedal-torque or cadence assist, no walk assist, no cruise asking for current - AND the motor is off
// (ui8_motor_enabled 0), both for TQ_STALL_CLEAR_TICKS ticks in a row (3 s), E04 is cleared. Any tick with the command
// held restarts the 3 s, so it cannot clear (and re-arm) while the lever or the pedals still ask for current. The display
// shows E04 from the live state byte meanwhile, and the warning goes when the bit clears (no frame change).
#define TQ_LIM_STALL_DEFAULT    8u      // s at 900 counts: the power-on setting (tq_lim_stall)
#define TQ_LIM_STALL_MIN        2u
#define TQ_LIM_STALL_MAX        20u
#define TQ_STALL_FLOOR          250u    // counts: nothing grows at or under it
#define TQ_STALL_FULL           900u    // counts: the budget's reference amplitude (the law's level)
#define TQ_STALL_FLOOR2         (TQ_STALL_FLOOR * TQ_STALL_FLOOR)                   // 62 500
#define TQ_STALL_RATE           (TQ_STALL_FULL * TQ_STALL_FULL - TQ_STALL_FLOOR2)   // 747 500 counts^2 a tick
#define TQ_STALL_TICKS_S        10u     // ticks a second (nominal)
#define TQ_STALL_SUM_MAX        (TQ_LIM_STALL_MAX * TQ_STALL_TICKS_S * TQ_STALL_RATE)   // 149 500 000 (the largest budget)
#define TQ_STALL_CLEAR_TICKS    30u     // released and the motor off: 3 s
#define TQ_STALL_SET            1u      // tq_stall_tick's results: set E04
#define TQ_STALL_CLEAR          2u      //                          clear E04
typedef struct {
    uint32_t sum;           // 0: counts^2 x ticks over the floor (above)
    uint8_t  why;           // 4: 1 = the E04 in force was set by this rule (it may clear it); 0 otherwise
    uint8_t  off;           // 5: ticks in a row released with the motor off, while this rule's E04 is in force
    uint8_t  fired;         // 6: times this rule set E04 in this power-on (stops at 255)
    uint8_t  res;           // 7
} tq_stall_t;               // 8 bytes
// the setting as read, in seconds at 900 counts
static inline uint32_t tq_stall_secs(uint32_t set)
{
    return (set < TQ_LIM_STALL_MIN) ? TQ_LIM_STALL_MIN : ((set > TQ_LIM_STALL_MAX) ? TQ_LIM_STALL_MAX : set);
}
// one tick. e04: the E04 bit now (after the battery rule's tick); slow: the speed reads 0; id / iq raw (counts x 8);
// released: the app's battery target is 0; motor_off: the motor is not enabled. Returns TQ_STALL_SET, TQ_STALL_CLEAR or 0
static inline uint32_t tq_stall_tick(tq_stall_t *st, uint32_t e04, uint32_t slow, int32_t id, int32_t iq, uint32_t set,
                                     uint32_t released, uint32_t motor_off)
{
    uint32_t a2 = ((uint32_t) (id * id) + (uint32_t) (iq * iq)) >> 6;    // counts^2 (each square <= 2^30)
    uint32_t sum = st->sum;
    uint32_t grow = slow && (a2 > TQ_STALL_FLOOR2);
    if (grow) {
        sum += a2 - TQ_STALL_FLOOR2;                                        // (<= 149.5 M + 33.5 M: no wrap)
        if (sum > TQ_STALL_SUM_MAX) sum = TQ_STALL_SUM_MAX;
    } else {
        sum = (sum > TQ_STALL_RATE) ? sum - TQ_STALL_RATE : 0u;
    }
    st->sum = sum;
    if (e04) {
        if ((st->why == 1u) && released && motor_off) {
            if (++st->off >= TQ_STALL_CLEAR_TICKS) {
                st->why = 0u;
                st->off = 0u;
                return TQ_STALL_CLEAR;
            }
        } else {
            st->off = 0u;
        }
        return 0u;
    }
    st->why = 0u;
    st->off = 0u;
    if (grow && (sum >= tq_stall_secs(set) * (TQ_STALL_TICKS_S * TQ_STALL_RATE))) {
        st->why = 1u;
        if (st->fired < 255u) st->fired++;
        return TQ_STALL_SET;
    }
    return 0u;
}

// ---- M30 (T3; hub rulings of review m30a, 2026-12-06 23:50): THE LATCH. While the law acts (mode 2 or 3), the SECOND
// phase trip of the power-on that comes within TQ_LIM_TRIP_PASSES after a binding pass (trips_bind grows to 2 or more:
// the regulator's own "second trip" rule) switches it to mode 0 FOR THE POWER-ON. The first is only counted (trips_bind)
// and the law stays on. The stall rule is NOT a trigger (the hub's ruling M1: its E04 is no evidence against the law).
// systick.c writes mode 0 before every pass from then on, so a link write of 1, 2 or 3 is never used. Kept in
// z_tq_grade.tq_latch (saved in the trip page; the page is written for it). Not a regulator state: REG / R_ON do not
// show it. A link write of 0 to tq_latch clears it: a hub-only action (the stand plan says so).
// M49 (469's delta review D4 (c), the hub's dispatch of 2026-12-10): with DIAG_LATCH373 the latched state is MODE 2 at the
// level setting - 373's law - instead of mode 0, so "never less protective than 373" holds after the latch as well.
// tq_latch keeps its byte and its value 1; it now reads "the law at 373's". (In 481, on 373's law, the latch keeps mode 2.)
#if defined(DIAG_LATCH373) && DIAG_LATCH373
#define TQ_LIM_MODE_LATCHED     TQ_LIM_MODE_ACT
#else
#define TQ_LIM_MODE_LATCHED     TQ_LIM_MODE_OFF
#endif
#define TQ_LIM_LATCH_TRIP       1u      // the second phase trip within 250 ms of a binding pass
#define TQ_LIM_LATCH_TRIPS      2u      // ... counted in trips_bind
static inline uint32_t tq_lim_latch(uint32_t latch, uint32_t mode, uint32_t bind_trip, uint32_t trips_bind)
{
    if (latch || (mode < TQ_LIM_MODE_ACT) || !bind_trip) return latch;
    return (trips_bind >= TQ_LIM_LATCH_TRIPS) ? TQ_LIM_LATCH_TRIP : 0u;
}

// ---- THE GRADED PHASE-ESTIMATE RAMP-DOWN (M29 item 6 recorded it; M31 item 2: it ACTS) (research/foc/speed-follow-
// second-analysis-2026-12-06, the hub's dispatch): while the phase estimate (ui16_adc_motor_phase_current) is over its
// limit in force (ui16_adc_motor_phase_current_max: 187 at the largest battery-current setting, LOWER with a lower
// current or power setting - ebike_app.c) at 50 hall erps and above, in the duty controller's ramp-down, the step taken
// = today's step + gain x (estimate steps over), at most 540 (inverse 9, the fastest step the ride uses) and never less
// than today's. Every riding mode (it is the existing limiter made proportional). gain: a byte over the link, read as
// 0 ... 16, 0 at power-on (.bss): gain 0 returns today's step exactly - the duty controller as before. The record
// goes to the trip page (page bytes 191 ... 202 from M31b) at every gain. M31b (review n1): not at or above the base
// speed (R's zone edge, 250 erps, and R's hysteresis): there the step is today's at every gain, counted in ms_above.
#define TQ_GRADE_ERPS_MIN       50u     // hall erps: not below (starts: one battery step is 8.5 estimate steps at duty 30)
#define TQ_GRADE_GAIN_MAX       16u     // duty / 65536 a ms per estimate step over (the analysis: 8 or 16, never above 16)
#define TQ_GRADE_STEP_MAX       540u    // duty / 65536 a ms: ramp-down inverse 9 (checked in systick.c)
#define TQ_GRADE_RECORD_BYTES   12u     // bytes 0 ... 11 below, into the trip page (M30: + the latch; M31b: + ms_above)
typedef struct {
    uint32_t ms_over;       // 0: ms in the ramp-down at >= 50 erps with the estimate over its limit (stops at 2^32 - 1)
    uint16_t over_max;      // 4: the largest overage, estimate steps
    uint16_t step_max;      // 6: the largest step the graded rule took, duty / 65536 a ms (today's at gain 0) (M29: would take)
    uint8_t  gain;          // 8: the setting (above)
    uint8_t  tq_latch;      // 9: M30 (T3): the torque law's latch for this power-on - TQ_LIM_LATCH_* (0 = none); saved
    uint16_t ms_above;      // 10: M31b (review n1): of ms_over, the ms ABOVE THE BASE SPEED (R's zone edge), where the
                            //     graded part does not act - whether the case exists on the road (stops at 65535)
} tq_grade_t;               // 12 bytes
static inline uint32_t tq_grade_gain(const tq_grade_t *g)
{
    return (g->gain > TQ_GRADE_GAIN_MAX) ? TQ_GRADE_GAIN_MAX : g->gain;
}
// one ms of the duty controller's ramp-down: est / lim = the phase estimate and its limit, erps = the hall speed,
// today = the step taken in this ms; at or above the base speed = R's zone edge by R's test (hall >= 250 erps and the
// filtered speed vel_f >= 250 x 67) or R's zone / active flags (rel_flags: its hysteresis). Returns the step taken: today's when it does not act, and
// ALWAYS today's above the base speed whatever the gain (M31b, review n1: the duty is the wrong actuator there - field
// weakening's region); the record counts there too, and ms_above says how much of it was there
#define TQ_GRADE_BASE_ERPS      250u    // M31b: the base speed = R's zone edge (FOC_REL_ERPS_MIN; systick.c checks they agree)
#define TQ_GRADE_BASE_VEL       (250 * 67)  // the same on the PLL's filtered speed (x LEAD_TRIM_VEL_PER_ERPS; checked)
#define TQ_GRADE_REL_FLAGS      0x03u   // R's zone / active flags (FOC_REL_F_ZONE | FOC_REL_F_ACTIVE; checked)
static inline uint32_t tq_grade_ms(tq_grade_t *g, uint32_t est, uint32_t lim, uint32_t erps, uint32_t today, int32_t vel_f,
                                   uint32_t rel_flags)
{
    if ((est <= lim) || (erps < TQ_GRADE_ERPS_MIN)) return today;
    uint32_t over = est - lim;                                  // < 65536
    uint32_t want = today;
    if (((erps >= TQ_GRADE_BASE_ERPS) && (vel_f >= TQ_GRADE_BASE_VEL)) || (rel_flags & TQ_GRADE_REL_FLAGS)) {
        if (g->ms_above != 0xFFFFu) g->ms_above++;
    } else {
        want = today + tq_grade_gain(g) * over;
        if (want > TQ_GRADE_STEP_MAX) want = (today > TQ_GRADE_STEP_MAX) ? today : TQ_GRADE_STEP_MAX;
    }
    if (g->ms_over != 0xFFFFFFFFu) g->ms_over++;
    if (over > g->over_max) g->over_max = (uint16_t) over;
    if (want > g->step_max) g->step_max = (uint16_t) want;    // (want <= max(today, 540) <= 65535)
    return want;
}

// M34 commit 2 (the motor's condition 2c): the raised battery target may be used only while the law's INPUTS say it may
// act on the pedals - the setting on, mode 3 (the raw byte: any other byte reads as another mode or off), not latched,
// below the edge (the pass's own 220 / 230 erps state) and R neither in its zone nor active - not on its acting flag
// (which needs the duty target at its top, i.e. a battery target: circular). The riding mode and the testing mode are
// the caller's: it applies the raise only in a cycle in which Power mode wrote a pedal demand
static inline uint32_t tq_lim_raise_ok(const tq_lim_t *s, uint32_t setting, uint32_t latch, uint32_t rel_flags)
{
    return (setting != 0u) && (s->mode == TQ_LIM_MODE_ACT_SCALED) && (latch == 0u) && (s->flags & TQ_LIM_F_BELOW_EDGE)
        && !(rel_flags & TQ_LIM_REL_OUT);
}

// ---- M37 commit 2: THE PEDAL LEG'S RECORD ("how hard"), reg-rel-limit-rec only (TQ_PED_REC, diag_store.h): what the
// gate before the first acting pedal ride needs (hub research/road-experiments-second-look-2026-12-08.md, "the gate",
// item 2) - how far the current runs above the pedals' demand, how often the law would ramp down on the pedals, and
// whether a demand outlives the cranks. Recording only: nothing here is read by the drive. Per 200 Hz pass in modes 1
// and 3 (the modes in which the pedals' demand is the law's level), after tq_lim_step:
//   PEDAL PASS   in force with the pedals commanding (no lever: TQ_LIM_F_IN_FORCE without thr_cmd, so ped_dem > 0);
//                ped_in counts them, ped_down / ped_bind those with TQ_LIM_F_DOWN / TQ_LIM_F_BIND.
//   OVERSHOOT    in a pedal pass with a fresh mean, TQ_PED_START_PASSES (1 s) or more after the hall speed was last 0
//                (a start from rest): d = q / 8 - level_used (counts; the demand as the law used it, capped); the
//                largest d per speed band (min(hall, filtered) under / from TQ_LIM_AMP_ERPS), and the passes with
//                d > TQ_PED_DQ_OVER. A band's maximum stays 0 when q never ran above the demand there.
//   AFTER THE CRANKS  in every pass with the pedals' demand > 0, no brake and a riding mode (mode_ok): `since` = ms from
//                the last FORWARD crank edge (systick.c's cadence decoder; not the cadence reading, which times out
//                only 341 ... 4270 ms after the cranks stop); dem_still counts the passes with since >
//                TQ_PED_STILL_MS (the cranks still, e.g. feet resting with weight), dem_cad0 those with the cadence
//                reading 0 ("assist without pedal rotation"), hold_max = the largest since (ms, stops at 65535).
//                M37 review M2 (build 405, form 0x36): free_still counts every pass with no brake, a riding mode and
//                since > TQ_PED_STILL_MS, demand or not - the chances the measure had (coasting or standing with the
//                cranks still and the brake released). 0 = NOT MEASURED: dem_still, dem_cad0 and hold_max at 0 then say
//                nothing (a real stop is braked, and the brake gates the measure out).
//   passes       every pass in modes 1 / 3 since power-on: with the trip page's session it says the record is the
//                whole power-on's up to its save.
#define TQ_PED_START_PASSES     200u    // 1 s: the first second of a start from rest is left out of the overshoot
#define TQ_PED_DQ_OVER          100u    // counts: the gate's bound for q above the demand
#define TQ_PED_STILL_MS         250u    // ms without a forward crank edge: the cranks still (the gate's 0.25 s)
#define TQ_PED_RECORD_BYTES     32u     // bytes 0 ... 31 below, into the trip page (diag_store.h: page 203 ... 234; M37
                                        // review M2: 30 to 232 in build 389, form 0x33)
typedef struct {
    uint32_t passes;        // 0: passes in mode 1 or 3 (the record's own pass count)
    uint32_t ped_in;        // 4: pedal passes in force
    uint32_t ped_down;      // 8: of them, the law would ramp down (step < 0)
    uint32_t ped_bind;      // 12: of them, the law would set the step (step < the ramp-up step)
    uint32_t dq_over;       // 16: pedal passes, outside starts, with q above the demand by more than TQ_PED_DQ_OVER
    int16_t  dq_max_lo;     // 20: the largest q - demand (counts) outside starts, under TQ_LIM_AMP_ERPS
    int16_t  dq_max_hi;     // 22: ... from TQ_LIM_AMP_ERPS to the edge
    uint16_t dem_still;     // 24: passes with a demand and no forward crank edge for > TQ_PED_STILL_MS (stops at 65535)
    uint16_t dem_cad0;      // 26: passes with a demand and the cadence reading 0 (stops at 65535)
    uint16_t hold_max;      // 28: the longest a demand stood after the last forward crank edge, ms (stops at 65535)
    uint16_t free_still;    // 30: M37 review M2: passes with no brake, a riding mode and no forward crank edge for >
                            //     TQ_PED_STILL_MS, demand or not (stops at 65535): 0 = the three above not measured
    // ---- working
    uint8_t  from_rest;     // 32: passes since the hall speed was 0 (stops at 255)
    uint8_t  res[3];        // 33
} tq_ped_t;                 // 36 bytes
typedef char tq_ped_size_check[(sizeof(tq_ped_t) == 36u) ? 1 : -1];

#ifndef TQ_LIM_ISQRT
uint32_t diag_isqrt32(uint32_t v);      // diag_analysis.c (non-static in reg-rel): floor(sqrt(v))
#define TQ_LIM_ISQRT(v)         diag_isqrt32(v)
#endif

#ifndef TQ_LIM_DECL_ONLY
// the settings as read (bounds applied); the struct is not written back
static inline uint32_t tq_lim_mode(const tq_lim_t *s)
{
    return (s->mode <= TQ_LIM_MODE_TOP) ? s->mode : TQ_LIM_MODE_OFF;
}
#if TQ_LIM_EXCESS
// M47: the law limits only the excess - mode 3, the pedals commanding (a demand), the lever not (bit 0)
static inline uint32_t tq_lim_excess(const tq_lim_t *s, uint32_t thr_cmd, uint32_t ped)
{
    return (tq_lim_mode(s) == TQ_LIM_MODE_ACT_SCALED) && !(thr_cmd & 1u) && ped;
}
#if TQ_LIM_EXCESS_373
static int16_t tq_lim_step373 = 32767;  // M47 F1: 373's step at the level setting, from the last fresh pass in force (read only then)
#endif
#endif
static inline uint32_t tq_lim_level(const tq_lim_t *s)
{
    uint32_t l = s->level;
    return (l < TQ_LIM_LEVEL_MIN) ? TQ_LIM_LEVEL_MIN : ((l > TQ_LIM_LEVEL_MAX) ? TQ_LIM_LEVEL_MAX : l);
}
static inline uint32_t tq_lim_path(const tq_lim_t *s)
{
    return (s->path == TQ_LIM_PATH_FF) ? TQ_LIM_PATH_FF : TQ_LIM_PATH_RAMP;
}
static inline uint32_t tq_lim_ff_k(const tq_lim_t *s)
{
    return (s->ff_k > TQ_LIM_FF_K_MAX) ? TQ_LIM_FF_K_MAX : s->ff_k;
}
static inline uint32_t tq_lim_ff_max(const tq_lim_t *s)
{
    return ((s->ff_max > TQ_LIM_FF_MAX_MAX) ? TQ_LIM_FF_MAX_MAX : s->ff_max) * 32u;   // in duty / 65536
}
// the step the duty controller takes this ms: the law's (mode 2, in force), else TQ_LIM_NO_LIMIT. All-zero (.bss before
// the first pass) reads as no limit
static inline int32_t tq_lim_act_step(const tq_lim_t *s)
{
    return (s->flags & TQ_LIM_F_ACT) ? (int32_t) s->step : TQ_LIM_NO_LIMIT;
}
// the law acts and is at or over its level (its step <= 0): field weakening's growth and the regulator's give-back wait.
// M32 (the pedal-torque second analysis, 2026-12-07): was "acts and binds" (M27) - binding is step < the ramp-up step,
// i.e. q within 79 ... 616 counts UNDER the level (gain 21, ramp-up inverse 186 ... 24), and at the duty's top an
// unused up-step still reads as binding; that froze field weakening between 180 and 230 erps at any load near the
// level. Now it waits only where the law itself ramps down or stands still (q within 3 counts of the level or over it).
// Never more than M27's: step <= 0 is always binding (the up-step is >= 19). F_BIND, bind, since_bind, trips_bind and
// the latch are unchanged.
static inline uint32_t tq_lim_holding(const tq_lim_t *s)
{
    return (s->flags & TQ_LIM_F_ACT) && (s->step <= 0);
}
// the ramp-down step in a ms in which the law's step is < 0: `today` = the duty controller's step for this ms, `other` =
// another reason is cutting too. Alone: min(today, -step); beside another reason: today's (the agreed hook)
static inline uint32_t tq_lim_down(uint32_t today, int32_t step, uint32_t other)
{
    uint32_t want = (uint32_t) -step;                       // step >= -TQ_LIM_NO_LIMIT
    return (other || (want > today)) ? today : want;
}
// M28: the settings of the lever's demand, bounded at the read
static inline uint32_t tq_lim_thr_half(const tq_lim_t *s)
{
    uint32_t v = s->thr_half;
    return (v < TQ_LIM_THR_HALF_MIN) ? TQ_LIM_THR_HALF_MIN : ((v > TQ_LIM_THR_HALF_MAX) ? TQ_LIM_THR_HALF_MAX : v);
}
static inline uint32_t tq_lim_thr_rise(const tq_lim_t *s)
{
    uint32_t v = s->thr_rise;
    return (v < TQ_LIM_THR_RISE_MIN) ? TQ_LIM_THR_RISE_MIN : ((v > TQ_LIM_THR_RISE_MAX) ? TQ_LIM_THR_RISE_MAX : v);
}
// M28: the lever's position 0 ... 256 on the 10-bit reading: 0 up to the stored min x 4 (the bottom dead zone as today);
// 256 from the top of the span less span / 64 (1.6 %: full lever is certainly 256). A span under 64 counts reads 0
static inline uint32_t tq_lim_thr_pos(uint32_t raw, uint32_t lo, uint32_t hi)
{
    lo *= 4u; hi *= 4u;
    if (hi < lo + 64u) return 0u;
    uint32_t top = (hi - lo) - ((hi - lo) >> 6);
    if (raw <= lo) return 0u;
    raw -= lo;
    return (raw >= top) ? 256u : (raw * 256u) / top;
}
// M28: the curve (the curve proposal's shape): the quadratic Bezier through (0, 0) and (1, 1) with its control point at
// half travel, y = x^2 + (4h - 1) x (1 - x), h = the output at half lever; rises everywhere for h in 1/4 ... 1/2, 0 -> 0,
// 256 -> 256. x, y in /256
static inline uint32_t tq_lim_thr_curve(uint32_t x, uint32_t half)
{
    uint32_t a = half * 4u - 256u;                          // 0 ... 256
    return (x * (a * (256u - x) + 256u * x)) >> 16;         // <= 256 x 65536 >> 16
}
// M29 (review M1 / M2 of M28): the start value of the duty controller's ramp-up, duty steps (0 = none), from the mode
// byte, the lever's bit (bit 0 of tq_lim_thr_cmd) and a setting only - all in place before the first target of a start
// reaches the duty controller (ebike_app.c commits the bit in the cycle that enables the motor; the targets follow one
// cycle later) - so it holds from the first ramp-up ms, needs no pass, and does not depend on the law's step in that ms.
//   outside the riding modes in which the law can be in force (mode_ok: riding mode 1 ... 5, not the testing mode - so
//   not walk, cruise, calibration, chain lube; the hub's ruling m6 of 2026-12-06): today's 30;
//   mode 3, the lever commanding: start3 (z_tq_start3, a byte over the link), bounded 0 ... 18 at the read, 0 at
//   power-on (.bss) - for the stand to find the largest value under the dead time (the hub's ruling S2); 0 = none;
//   mode 2: start2, bounded 0 ... 30 at the read (30 at power-on: today's; the hub's ruling of 2026-12-06);
//   otherwise today's 30. Never above today's: never a higher duty than mode 0.
#define TQ_LIM_START3_MAX       18u     // duty steps: about the inverter's dead time (18 of 254, 2026-04-23)
//   M34: in mode 3 also while the pedals command (ped: tq_ped_dem != 0, written in the same 25 ms cycle as the targets)
static inline uint32_t tq_lim_start(const tq_lim_t *s, uint32_t thr_cmd, uint32_t start3, uint32_t mode_ok, uint32_t ped)
{
    uint32_t m = tq_lim_mode(s);
    if (!mode_ok) return TQ_LIM_START_TODAY;
#if TQ_LIM_THR_FIXED
    if ((m == TQ_LIM_MODE_ACT_SCALED) && (thr_cmd & 1u)) return (s->start2 < TQ_LIM_START_TODAY) ? s->start2 : TQ_LIM_START_TODAY;
#endif
#if TQ_LIM_EXCESS
    if ((m == TQ_LIM_MODE_ACT_SCALED) && !(thr_cmd & 1u)) return TQ_LIM_START_TODAY;     // M47: the pedals start at 30
#endif
    if (m == TQ_LIM_MODE_ACT_SCALED) return ((thr_cmd & 1u) || ped) ? ((start3 < TQ_LIM_START3_MAX) ? start3 : TQ_LIM_START3_MAX) : TQ_LIM_START_TODAY;
    if (m == TQ_LIM_MODE_ACT) return (s->start2 < TQ_LIM_START_TODAY) ? s->start2 : TQ_LIM_START_TODAY;
    return TQ_LIM_START_TODAY;
}
static inline uint32_t tq_lim_gain(const tq_lim_t *s)
{
    uint32_t g = s->gain;
    return (g < TQ_LIM_GAIN_MIN) ? TQ_LIM_GAIN_MIN : ((g > TQ_LIM_GAIN_DEFAULT) ? TQ_LIM_GAIN_DEFAULT : g);
}

// one 200 Hz pass; returns the step (TQ_LIM_NO_LIMIT when not in force). Defined here (static), included only by
// systick.c in the reg-rel image and by the host test.
static int32_t tq_lim_step(tq_lim_t *s, const tq_lim_in_t *in)
{
    uint32_t mode = tq_lim_mode(s);
    uint32_t f = (s->flags & TQ_LIM_F_BELOW_EDGE) | ((s->mode != mode) ? TQ_LIM_F_IGNORED : 0u);
    uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;
    if (erps < TQ_LIM_ERPS_IN) f |= TQ_LIM_F_BELOW_EDGE;
    else if (erps >= TQ_LIM_ERPS_OUT) f &= ~TQ_LIM_F_BELOW_EDGE;
    uint32_t trip = (uint8_t) (in->trips - s->trips_seen) != 0u;
    s->trips_seen = in->trips;
    int32_t step = TQ_LIM_NO_LIMIT;
    if (mode == TQ_LIM_MODE_OFF) {              // nothing computed, nothing counted
#if TQ_LIM_EXCESS_373 && defined(DIAG_LATCH373) && DIAG_LATCH373
        tq_lim_step373 = (int16_t) TQ_LIM_NO_LIMIT; // M49 (G1): as 373's s->step in mode 0
#endif
        s->since_bind = 255u;
        s->ff_due = 0;
        s->step = (int16_t) step;
        s->flags = (uint8_t) f;
        return step;
    }
    s->seq++;
    if (in->fresh) {                            // the quantity, in every pass with mode >= 1
        int32_t q = in->iq;
        if (erps < TQ_LIM_AMP_ERPS) {
            uint32_t a = TQ_LIM_ISQRT((uint32_t) ((int32_t) in->id * in->id) + (uint32_t) ((int32_t) in->iq * in->iq));
            q = (a > 32767u) ? 32767 : (int32_t) a;
            f |= TQ_LIM_F_AMP;
        }
        s->q = (int16_t) q;
    } else {
        f |= (s->flags & TQ_LIM_F_AMP);         // (the kept q's kind)
    }
    uint32_t level = tq_lim_level(s);
    uint32_t in_force = in->enabled && !in->brake && in->duty_top && in->mode_ok && (f & TQ_LIM_F_BELOW_EDGE)
        && !(in->rel_flags & TQ_LIM_REL_OUT);
    // M28 (T2): the lever scales the level. M34: modes 1 and 3 - the level is the larger of the pedals' demand and the
    // lever's, capped at 500 + 7 x erps; in force only while the lever or the pedals command. Mode 1 records it, mode 3
    // acts on it (mode 2: the plain ceiling at the level, unchanged)
    if ((mode == TQ_LIM_MODE_ACT_SCALED) || (mode == TQ_LIM_MODE_DRY)) {
        uint32_t dem = 0;
        uint32_t ped = in->ped_dem;
        if (ped > level) ped = level;                   // (the level setting, 300 ... 900, bounds the pedals too)
        if (in->thr_cmd) {
#if TQ_LIM_THR_FIXED
            dem = 256u;                                 // M41: the lever's command is the set level (mode 2's ceiling)
            if (in_force && (s->thr_on < 65535u)) s->thr_on++;
#else
            uint32_t y = tq_lim_thr_curve(tq_lim_thr_pos(in->thr_raw, in->thr_lo, in->thr_hi), tq_lim_thr_half(s));
            uint32_t r = tq_lim_thr_rise(s);
            dem = s->thr_dem;                           // (a poked value above 256: y <= it, so it falls to y)
            // the fall at once, the rise limited - and only in force (M29, review m3): with the brake, the motor off, the
            // duty target under its top, above the edge or in R's zone the demand is held (or falls), it does not grow
            // toward a pull the law is not limiting, and thr_on counts passes limited only
            if (y <= dem) dem = y;
            else if (in_force) dem = ((y - dem) > r) ? dem + r : y;
            if (in_force && (s->thr_on < 65535u)) s->thr_on++;
#endif
        } else {
            if (!ped) in_force = 0;                     // the virtual throttle, the lever at rest, no pedal demand: no limit
            // M31 item 3 (M4 of the M28 review): out of command the demand FOLLOWS THE PRESENT CURRENT - q as a share of
            // the level (x 256, at most 256; q is raw, counts x 8, the level counts: q x 32 / level) - so when the lever takes command (from pedal assist) the demand falls at once
            // to the lever's value if that is lower, and otherwise rises from where the current already is: no cut to 0
            // for the rise time, and a command bit toggling between near-equal targets re-enters at the present current.
            // (The level is 300 ... 900 at the read: the division is safe. Until M30 the demand was 0 out of command.)
            int32_t q = s->q;
            dem = (q > 0) ? (((uint32_t) q << 5) / level) : 0u;      // (q <= 32767: no overflow)
            if (dem > 256u) dem = 256u;
        }
        s->thr_dem = (uint16_t) dem;
        uint32_t lev = in->thr_cmd ? ((level * dem) >> 8) : 0u;
#if TQ_LIM_EXCESS
        if (tq_lim_excess(s, in->thr_cmd, in->ped_dem))     // M47 (Round 15): the ceiling = the demand + the margin
            ped = ((ped + TQ_LIM_EXCESS_MARGIN) < level) ? ped + TQ_LIM_EXCESS_MARGIN : level;
#endif
        level = (ped > lev) ? ped : lev;
        uint32_t cap = TQ_LIM_CAP_BASE + TQ_LIM_CAP_SLOPE * erps;
#if TQ_LIM_THR_FIXED
        if (!in->thr_cmd)                               // M41: the lever's ceiling is not capped (373's is not)
#endif
        if (level > cap) level = cap;
    }
    if (in_force && (mode >= TQ_LIM_MODE_ACT)) f |= TQ_LIM_F_ACT;
    uint32_t spd = (in->erps_f > 255u) ? 255u : in->erps_f;
    uint32_t fall = (in->spd_prev > spd) ? in->spd_prev - spd : 0u;
    uint32_t ff = 0;
    uint32_t since = s->since_bind;
    if (in_force) {
        f |= TQ_LIM_F_IN_FORCE;
        if (in->fresh) {
            step = (((int32_t) level * 8 - s->q) * (int32_t) tq_lim_gain(s)) / 512;
            if (step > TQ_LIM_NO_LIMIT) step = TQ_LIM_NO_LIMIT;
            if (step < -TQ_LIM_NO_LIMIT) step = -TQ_LIM_NO_LIMIT;
            if (s->q > (int32_t) s->q_max) {
                s->q_max = (uint16_t) s->q;
                s->q_max_erps = (uint8_t) erps;     // (< TQ_LIM_ERPS_OUT in force)
            }
        } else {
            step = s->step;                         // the last step kept (TQ_LIM_NO_LIMIT if there was none)
            f |= TQ_LIM_F_STALE;
            if (s->stale < 65535u) s->stale++;
        }
        s->in_force++;
        if (s->q >= (int32_t) (TQ_LIM_OVER_0 * 8u)) s->over_0++;
        if (s->q >= (int32_t) (TQ_LIM_OVER_2 * 8u)) s->over_2++;
        if (step < (int32_t) in->up_step) {
            f |= TQ_LIM_F_BIND; s->bind++;
            if (fall > s->fall_max) s->fall_max = (uint8_t) fall;
        }
        // the speed feed-forward (path 2, acting, near the level, a fall): bounded per pass
#if TQ_LIM_EXCESS
        if (tq_lim_excess(s, in->thr_cmd, in->ped_dem) && (s->q < (int32_t) (level * 8u))
#if TQ_LIM_EXCESS_373
                && (s->q < (int32_t) (tq_lim_level(s) - (((tq_lim_level(s) >> 1) < TQ_LIM_FF_BAND) ? (tq_lim_level(s) >> 1) : TQ_LIM_FF_BAND)) * 8)
                                                    // M47 F1: and under 373's band at the level setting
#endif
                ) fall = 0u;  // M47: band 0 (fall: no later use)
#endif
        if ((f & TQ_LIM_F_ACT) && (tq_lim_path(s) == TQ_LIM_PATH_FF) && fall
                && ((int32_t) s->q >= ((int32_t) level - (int32_t) (((level >> 1) < TQ_LIM_FF_BAND) ? (level >> 1) : TQ_LIM_FF_BAND)) * 8)) {
            uint32_t lim = tq_lim_ff_max(s);
            ff = fall * tq_lim_ff_k(s);
            if (ff > lim) ff = lim;
            if (ff) {
                s->ff_taken += ff;
                if (s->ff_passes < 65535u) s->ff_passes++;
            }
        }
#if TQ_LIM_EXCESS_373
        {   // M47 F1: 373's step (mode 2, the level setting, uncapped) from the same q; kept when q is not fresh, as the step
            int32_t l3 = (int32_t) tq_lim_level(s);
            if (in->fresh) {
                int32_t s3 = ((l3 * 8 - s->q) * (int32_t) tq_lim_gain(s)) / 512;
                if (s3 > TQ_LIM_NO_LIMIT) s3 = TQ_LIM_NO_LIMIT;
                if (s3 < -TQ_LIM_NO_LIMIT) s3 = -TQ_LIM_NO_LIMIT;
                tq_lim_step373 = (int16_t) s3;
            }
        }
#endif
        if (step < 0) { f |= TQ_LIM_F_DOWN; s->down++; }
        s->level_used = (uint16_t) level;
        if (trip && (s->trips_in < 255u)) s->trips_in++;
    }
#if TQ_LIM_EXCESS_373 && defined(DIAG_LATCH373) && DIAG_LATCH373
    else {
        tq_lim_step373 = (int16_t) TQ_LIM_NO_LIMIT; // M49 (469's delta review G1): out of force 373's own kept step is
    }                                               // NO_LIMIT again (its s->step below): so is its copy here
#endif
    since = (f & TQ_LIM_F_BIND) ? 0u : ((since < 255u) ? since + 1u : 255u);
    if (trip && (since <= TQ_LIM_TRIP_PASSES) && (s->trips_bind < 255u)) s->trips_bind++;
    s->since_bind = (uint8_t) since;
    s->step = (int16_t) step;
    s->ff_due = (uint16_t) ff;                      // (<= 32 x 32 = 1024)
    s->flags = (uint8_t) f;
    return step;
}

// M37 commit 2: one pass of the pedal leg's record (above), after tq_lim_step. mode = the law's mode of this pass (as
// read before the step); now_ms / edge_ms = the ms counter and the last forward crank edge's ms; cad_ticks = the
// cadence period the reading is made from (0 = the reading is 0)
static inline void tq_ped_step(tq_ped_t *r, const tq_lim_t *s, const tq_lim_in_t *in, uint32_t mode, uint32_t now_ms,
                               uint32_t edge_ms, uint32_t cad_ticks)
{
    if ((mode != TQ_LIM_MODE_DRY) && (mode != TQ_LIM_MODE_ACT_SCALED)) return;
    r->passes++;
    r->from_rest = (in->erps == 0u) ? 0u : ((r->from_rest < 255u) ? (uint8_t) (r->from_rest + 1u) : 255u);
    if ((s->flags & TQ_LIM_F_IN_FORCE) && !in->thr_cmd) {
        r->ped_in++;
        if (s->flags & TQ_LIM_F_DOWN) r->ped_down++;
        if (s->flags & TQ_LIM_F_BIND) r->ped_bind++;
        if (in->fresh && (r->from_rest >= TQ_PED_START_PASSES)) {
            int32_t d = (int32_t) s->q / 8 - (int32_t) s->level_used;
            uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;
            int16_t *m = (erps < TQ_LIM_AMP_ERPS) ? &r->dq_max_lo : &r->dq_max_hi;
            if (d > *m) *m = (int16_t) d;                       // (|d| < 4096 + 900)
            if (d > (int32_t) TQ_PED_DQ_OVER) r->dq_over++;
        }
    }
    if (!in->brake && in->mode_ok) {
        uint32_t since = now_ms - edge_ms;
        if ((since > TQ_PED_STILL_MS) && (r->free_still < 65535u)) r->free_still++;    // M37 review M2: a chance
        if (in->ped_dem) {
            if ((since > TQ_PED_STILL_MS) && (r->dem_still < 65535u)) r->dem_still++;
            if ((cad_ticks == 0u) && (r->dem_cad0 < 65535u)) r->dem_cad0++;
            if (since > r->hold_max) r->hold_max = (uint16_t) ((since > 65535u) ? 65535u : since);
        }
    }
}
#endif /* TQ_LIM_DECL_ONLY */
#endif /* TQ_LIM_H_ */
