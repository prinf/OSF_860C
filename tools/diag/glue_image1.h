// SPDX-License-Identifier: GPL-3.0-only
// glue_image1.h - image 1's two parts in the glue's closed loop (glue_m47.h, glue_m47w.h), each on or off at run time:
//   i1_effort  ebike_app.c's power_effort() (in m47w_torque_extract.inc) in place of the whole turn's mean
//   i1_catch   ebike_app.c's catch_up_erps() (i1_catch_extract.inc), with systick.c's own catch_up_pass / duty_up_step
// Here, from ebike_app.c's loop: the cycles since the target left 0. Built as glue_rel_image1 (GLUE_IMAGE1):
//   ./glue_rel_image1 sweep N   M47's own sweep and checks, all three builds with variant N of i1_vars (0 = G2 ... 4 = both)
//   ./glue_rel_image1 kerb      how often a kerb trips (1,400 counts), the kerb at 70 moments of the crank's turn
//   ./glue_rel_image1 light     kerb, the pushes 15 to 40 Nm in place of 40 to 60
//   ./glue_rel_image1 early     the same 0.05 to 1 s after the push began, the wheel's reading left at 12 km/h
//   ./glue_rel_image1 slip      the chain slips for 150 to 700 ms, then bites
//   ./glue_rel_image1 rest      a start, a held wheel, help after a pause, jerks: with and without each part
//   ./glue_rel_image1 lag       the help's delay behind 373's, M47's guard, against 373 without image 1
// M47_FREE_A=8 / 16 in the environment: the rotor's spread (glue_m47.h)
static int i1_effort = 1, i1_catch = 1;
static double i1_kmh = -1.0;            // the wheel's reading, if not the scene's (it reads on for seconds after a stop)
static int i1_pulse = 1;                // a wheel pulse in the last 1.6 s
static uint8_t ui8_pedal_cadence_RPM, ui8_target_cycles;
static uint16_t ui16_wheel_speed_x10;
// the motor's speed as the chip reads it (motor.c's pll): the time of the last sixth of a turn, 0 for the first 10 fronts
// after 50 ms without one, 0 under 20 erps, kept between two fronts
static uint32_t i1_erps, i1_fronts;
static double i1_turned, i1_front_at;
static void i1_hall(double m, uint32_t t)
{
    double before = i1_turned, step = (m > 0.0) ? m * 6.0 / 1000.0 : 0.0;
    i1_turned += step;
    for (double f = floor(before) + 1.0; f <= i1_turned; f += 1.0) {
        double at = t - 1.0 + (f - before) / step, dt = at - i1_front_at;
        i1_front_at = at;
        if (i1_fronts < 10u) { i1_fronts++; i1_erps = 0; }
        else i1_erps = (dt > 1000.0 / 6.0 / 20.0) ? 0u : (uint32_t) (1000.0 / 6.0 / dt);
    }
    if (t - i1_front_at > 50.0) { i1_erps = 0; i1_fronts = 0; i1_front_at = t; }
}
#include "i1_catch_extract.inc"
// ebike_app.c's order: the cycles from the last cycle's target, then Power mode, then the hand-over
static void i1_cycle(uint32_t cad, double kmh, uint32_t target_before, uint32_t target)
{
    if (!target_before) ui8_target_cycles = 0;
    else if (ui8_target_cycles < 255u) ui8_target_cycles++;
    ui8_pedal_cadence_RPM = (uint8_t) cad;
    ui16_wheel_speed_x10 = (uint16_t) (((i1_kmh >= 0.0) ? i1_kmh : kmh) * 10.0);
    ui32_wheel_last_pwm_ticks = 0; ui32_pwm_ticks = i1_pulse ? 0u : 40000u;
    ui16_controller_catch_up_erps = (i1_catch && cad && target) ? catch_up_erps() : 0u;
}
