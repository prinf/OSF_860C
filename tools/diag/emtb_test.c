// SPDX-License-Identifier: GPL-3.0-only
// D3 (next base): eMTB mode's two divisors can not be 0 - ebike_app.c's own apply_emtb_assist (emtb.inc, cut out by the
// Makefile). Every received parameter x every cadence x both kinds of eMTB, a set of pedal torques:
//   1. no division by 0 (the sanitizer stops the test; the control, DIAG_RX_BOUNDS 0, must be stopped)
//   2. the target is inside the battery cap, and 255 gives what 254 gives
#include <stdint.h>
#include <stdio.h>

static uint8_t ui8_assist_without_pedal_rotation_enabled, ui8_pedal_cadence_RPM, ui8_assist_without_pedal_rotation_threshold;
static uint8_t ui8_assist_with_error_enabled, ui8_startup_assist_adc_battery_current_target, ui8_riding_mode_parameter;
static uint8_t ui8_eMTB_based_on_power, ui8_adc_battery_current_max = 149, ui8_adc_battery_current_target, ui8_startup_assist_flag;
static uint8_t ui8_duty_cycle_target, ui8_pwm_duty_cycle_max = 254;
static uint16_t ui16_adc_pedal_torque_delta;
static uint16_t torque_assist_linearize(uint16_t x) { return x; }
static void set_motor_ramp(void) { }
#include "emtb.inc"

static unsigned target(unsigned p, unsigned rpm, unsigned delta, unsigned power)
{
    ui8_riding_mode_parameter = (uint8_t) p; ui8_pedal_cadence_RPM = (uint8_t) rpm;
    ui16_adc_pedal_torque_delta = (uint16_t) delta; ui8_eMTB_based_on_power = (uint8_t) power;
    ui8_adc_battery_current_target = 0;
    apply_emtb_assist();
    return ui8_adc_battery_current_target;
}

int main(void)
{
    static const uint16_t deltas[] = { 1, 2, 10, 40, 100, 160, 400, 1000 };
    long n = 0, bad = 0;
    for (unsigned power = 0; power < 2; power++)
        for (unsigned p = 0; p < 256; p++)
            for (unsigned rpm = 1; rpm < 256; rpm++)
                for (unsigned d = 0; d < sizeof deltas / sizeof deltas[0]; d++, n++) {
                    unsigned t = target(p, rpm, deltas[d], power);
                    if (t > ui8_adc_battery_current_max || (p == 255 && t != target(254, rpm, deltas[d], power))) bad++;
                }
    printf("emtb_test: %s - %ld cases, %ld bad\n", bad ? "FAIL" : "OK", n, bad);
    return bad != 0;
}
