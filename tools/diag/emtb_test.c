// SPDX-License-Identifier: GPL-3.0-only
// D3 (next base), two of the received values' bounds on the host. eMTB mode's two divisors can not be 0 - ebike_app.c's own apply_emtb_assist (emtb.inc, cut out by the
// Makefile). Every received parameter x every cadence x both kinds of eMTB, a set of pedal torques:
//   1. no division by 0 (the sanitizer stops the test; the control, DIAG_RX_BOUNDS 0, must be stopped)
//   2. the target is inside the battery cap, and 255 gives what 254 gives
// The low cut-off (cutoff.inc, its own lines): over every value sent, the shutdown is never under the floor's; the control
// (no bound) must have values under it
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

static uint8_t ui8_rx_buffer[5];
static uint16_t ui16_battery_low_voltage_cut_off_x10, ui16_adc_voltage_cut_off, ui16_adc_voltage_shutdown;
static unsigned shutdown(unsigned sent)
{
    ui8_rx_buffer[3] = (uint8_t) sent; ui8_rx_buffer[4] = (uint8_t) (sent >> 8);
#include "cutoff.inc"
    return ui16_adc_voltage_shutdown;
}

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
    long n = 0, bad = 0, low = 0;
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (unsigned v = 0; v < 65536u; v++) low += (shutdown(v) < shutdown(390));
    printf("emtb_test: the cut-off: %s - %ld of 65536 values below the floor's shutdown, %u\n", low ? "FAIL" : "OK", low, shutdown(390));
    for (unsigned rpm = 1; rpm < 8; rpm++) n += (target(255, rpm, 30, 0) != target(254, rpm, 30, 0));
    printf("emtb_test: 255 acts as 254: %s\n", n ? "FAIL" : "OK");
    bad = n + low; n = 0;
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
