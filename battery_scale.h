// SPDX-License-Identifier: GPL-3.0-only
/*
 * Scale of the battery-current reading (hub task M10, 2026-12-04; Ivan: "apply 8%").
 *
 * The firmware took one step of the battery reading as 0.16 A. Against the BMS the
 * reading is high: display = about 1.12 x BMS + 0.4 A (Ivan's readings on a ride and two
 * stand pairs, ebike-docs docs/power_and_current_limits.txt, notes of 2026-12-04). The
 * 0.4 A is the channel's zero (battery_zero.h). Of the 10-13 % gain a cautious 8 % is
 * taken: under-correcting is the safe side - the firmware must not read less current
 * than flows.
 *
 *     real amps = steps x 0.16 x 25 / 27          (27 / 25 = 1.08 exactly)
 *
 * WHERE IT IS APPLIED (ebike_app.c, nowhere else):
 *   - amps from the display -> steps: the battery-current limit, the limit derived from
 *     the power limit, the test-mode current target; and the firmware's own ceiling,
 *     which is 149 steps = 22.0 A real now (BATTERY_CURRENT_MAX_STEPS)
 *   - steps -> amps for the display: the battery current and the limit in force
 * WHERE IT IS NOT:
 *   - the E07 threshold is "limit + 50 steps" as before, but never above 193 steps
 *     (BATTERY_OVERCURRENT_MAX_STEPS): it must not rise above what it was at the old ceiling.
 *   - anything defined in steps stays in steps: the over-current margin of 50 steps (E07),
 *     the overshoot cutback margins, the field-weakening margin, the chain-lube cap, the
 *     lead trim's battery limit and the bands of the ride record, the lead angle's
 *     current term. In real amps each of these is 8 % smaller than its nominal figure.
 *   - the fast over-current trip and the slow derate (systick.h, from 13 A nominal): their
 *     step values are unchanged, so in real amps they do not move.
 *   - the phase-current limit of the start-up limiter (ui16_adc_motor_phase_current_max):
 *     it is derived from the battery limit, and is still derived from the limit converted
 *     the OLD way (0.16 A per step, ceiling 143), so it is the same number as before.
 *   - the assist current targets computed from pedal power (power and hybrid mode): left
 *     as they were (hub ruling 2026-12-04), so every assist level keeps the current of
 *     the ridden builds; they are 8 % lower in real amps than their formula says, as before.
 *   - E04 "motor blocked" (more than 3.0 A below 10 erps for a second): it compared the
 *     display value, which M10 scaled, so it acted from 22 steps where it had acted from
 *     20. Since M12 it compares the reading converted the OLD way again: from 20 steps
 *     (2.96 A real), the same step count as before M10.
 *   - phase-current values shown on the display (motor current, Iq): not battery current.
 * No hardware access: tools/diag/scale_test.c compiles this file as it is.
 */
#ifndef BATTERY_SCALE_H_
#define BATTERY_SCALE_H_

#include <stdint.h>

#define BATTERY_SCALE_NUM               25u     // real amps = nominal amps x 25 / 27   (2026-12-04, Ivan / hub)
#define BATTERY_SCALE_DEN               27u
#define BATTERY_STEP_NOMINAL_X100       16u     // 0.16 A per step, the firmware's old figure (main.h)

// The firmware's ceiling for the battery current, in steps of the reading: 149 steps = 22.0 A
// real (hub ruling 2026-12-04: Ivan was told "about 22 A"; under-correcting is the safe
// side, and 13 steps stay to the slow derate at 162). It was 143 steps
// (ADC_10_BIT_BATTERY_CURRENT_MAX) = 21.2 A real; the old ceiling scaled in full would be 154.
#define BATTERY_CURRENT_MAX_STEPS       149u
// The E07 threshold (battery limit + 50 steps) never goes above this: 193 steps = 28.6 A real,
// its value at the old ceiling of 143 (hub ruling 2026-12-04; the BMS's discharge limit is 30 A).
#define BATTERY_OVERCURRENT_MAX_STEPS   193u
// the same ceiling the old way; only the phase-current limit is still derived from it
#define BATTERY_CURRENT_MAX_STEPS_NOMINAL 143u

// real amps x 100 -> steps of the reading (rounds down: a limit never comes out higher than asked)
static inline uint32_t battery_amps_x100_to_steps(uint32_t amps_x100)
{
    return (amps_x100 * BATTERY_SCALE_DEN) / (BATTERY_STEP_NOMINAL_X100 * BATTERY_SCALE_NUM);
}

// steps of the reading -> real amps x 5 (0.2 A per unit, the display's unit)
static inline uint32_t battery_steps_to_amps_x5(uint32_t steps)
{
    return (steps * BATTERY_STEP_NOMINAL_X100 * BATTERY_SCALE_NUM) / (20u * BATTERY_SCALE_DEN);
}

// battery limit in steps -> E07 threshold in steps
static inline uint32_t battery_overcurrent_steps(uint32_t limit_steps, uint32_t extra_steps)
{
    uint32_t t = limit_steps + extra_steps;
    return (t > BATTERY_OVERCURRENT_MAX_STEPS) ? BATTERY_OVERCURRENT_MAX_STEPS : t;
}

// the old conversion, kept for the phase-current limit only
static inline uint32_t battery_amps_x100_to_steps_nominal(uint32_t amps_x100)
{
    return amps_x100 / BATTERY_STEP_NOMINAL_X100;
}

// steps -> amps x 5 the old way (0.16 A per step), kept for E04 "motor blocked" only
static inline uint32_t battery_steps_to_amps_x5_nominal(uint32_t steps)
{
    return (steps * BATTERY_STEP_NOMINAL_X100) / 20u;
}

#endif /* BATTERY_SCALE_H_ */
