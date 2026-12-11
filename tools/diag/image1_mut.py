#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""image1_mut.py - the mutants of image 1's effort and catch-up, with rail_latch_mut.py's runner: each is built as an image and
image1_test.py must FAIL on it; the unmutated copy runs first and must pass.

usage: MTB_SHARED=... image1_mut.py OLD.elf     (OLD.elf: an image with the whole turn's mean)
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

E = 'ebike_app.c'
S = 'systick.c'
MUTANTS = [
    ('effort-off', 'diag.h', '#define DIAG_EFFORT             (DIAG_START_SAFE && !DIAG_FV)', '#define DIAG_EFFORT             0'),
    ('none-held-not-today', E, 'if (!held) return ui16_adc_pedal_torque_delta;', 'if (!held) held = 1u;'),
    ('window-not-rounded', E, 'uint32_t n = (rpm + 3u) / 6u;', 'uint32_t n = rpm / 6u;'),
    ('window-from-1', E, 'if (n < 2u) n = 2u;', 'if (n < 1u) n = 1u;'),
    ('window-to-11', E, 'if (n > 10u) n = 10u;', 'if (n > 11u) n = 11u;'),
    ('window-past-the-held', E, 'if (n > held) n = held;', ''),
    ('window-one-late', E, 'uint32_t sum = 0, pos = ui8_TSamplesPos;', 'uint32_t sum = 0, pos = (ui8_TSamplesPos + 1u) % 20u;'),
    ('window-no-wrap', E, 'pos = pos ? (pos - 1u) : 19u;', 'pos = pos ? (pos - 1u) : 20u;'),
    ('the-turn', E, 'sum / n));', 'ui16_TSum / held));'),
    ('push-without-the-crank', E, '(ui32_ms_counter - moved) < 100u', '1'),
    ('push-to-99', E, '(ui32_ms_counter - moved) < 100u', '(ui32_ms_counter - moved) < 99u'),
    ('push-to-100', E, '(ui32_ms_counter - moved) < 100u', '(ui32_ms_counter - moved) <= 100u'),
    ('push-never', E, 'if (push > effort) effort = push;', ''),
    ('push-alone', E, 'if (push > effort) effort = push;', 'effort = push;'),
    ('push-divided-first', E, '((uint32_t) assist_curve(ui16_push_norm) << 8) / (307u + ((rpm - 30u) * 77u) / 30u)',
     'assist_curve((ui16_push_norm << 8) / (307u + ((rpm - 30u) * 77u) / 30u))'),
    ('push-over-1', E, '(307u + ((rpm', '(256u + ((rpm'),
    ('push-over-1.5-everywhere', E, '(307u + ((rpm - 30u) * 77u) / 30u)', '384u'),
    ('push-from-29-rpm', E, 'if (rpm < 30u) rpm = 30u;', 'if (rpm < 20u) rpm = 20u;'),
    ('push-to-61-rpm', E, 'if (rpm > 60u) rpm = 60u;', 'if (rpm > 75u) rpm = 75u;'),
    ('push-one-reading', E, '(ui16_TorqueDeltaADC_norm + ui16_norm_last) >> 1', 'ui16_TorqueDeltaADC_norm'),
    ('push-last-reading-kept', E, '\tui16_norm_last = ui16_TorqueDeltaADC_norm;', ''),
    ('effort-for-the-screen', E, 'torque_report_linearize(ui16_adc_pedal_torque_filtered_noExpo);\n', 'power_effort();\n'),
    ('effort-in-emtb', E, 'case eMTB_ASSIST_MODE: apply_emtb_assist(); break;',
     'case eMTB_ASSIST_MODE: ui16_adc_pedal_torque_delta = power_effort(); apply_emtb_assist(); break;'),
    ('catch-up-off', 'diag.h', '#define DIAG_CATCH_UP           (DIAG_START_SAFE && !DIAG_FV)', '#define DIAG_CATCH_UP           0'),
    ('no-cadence-guard', E, '(ui8_pedal_cadence_RPM < 20u) || ', ''),
    ('cadence-over-20', E, 'ui8_pedal_cadence_RPM < 20u', 'ui8_pedal_cadence_RPM <= 20u'),
    ('no-pulse-guard', E, '(ui32_pwm_ticks - pulse) >= (PWM_CYCLES_SECOND * 8U) / 5U', '0'),
    ('pulse-one-later', E, '(ui32_pwm_ticks - pulse) >= (PWM', '(ui32_pwm_ticks - pulse) > (PWM'),
    ('no-speed-guard', E, ' || (ui16_wheel_speed_x10 < 50u)', ''),
    ('speed-over-5', E, '(ui16_wheel_speed_x10 < 50u)', '(ui16_wheel_speed_x10 <= 50u)'),
    ('no-first-second', E, '(ui8_target_cycles >= 40u) || ', ''),
    ('first-second-41', E, 'ui8_target_cycles >= 40u', 'ui8_target_cycles > 40u'),
    ('to-0.9', E, '(ui8_pedal_cadence_RPM * 518u) >> 8', '(ui8_pedal_cadence_RPM * 583u) >> 8'),
    ('with-the-throttle', E, 'ui16_catch_up_erps = 0;         // (the virtual throttle too)', '; // (the virtual throttle too)'),
    ('with-the-startup-assist', E, 'if (!ui8_startup_assist_flag) ui16_catch_up_erps', 'ui16_catch_up_erps'),
    ('kept-over-the-cycle', E, '\tui16_catch_up_erps = 0;\n', '\n'),
    ('kept-by-the-reset', E, '\t\tui16_controller_catch_up_erps = 0;', ''),
    ('not-handed-over', E, 'ui16_controller_catch_up_erps = ui16_catch_up_erps;', ''),
    ('ramp-while-slowing', S, ' && (erps >= last) &&', ' &&'),
    ('ramp-only-rising', S, '(erps >= last)', '(erps > last)'),
    ('top-left-out', S, ' && (erps >= (top - (top >> 3)));', ';'),
    ('top-a-quarter', S, '(top >> 3)', '(top >> 2)'),
    ('top-a-sixteenth', S, '(top >> 3)', '(top >> 4)'),
    ('top-kept', S, 'if (!up_to || (erps > top)) top = up_to ? erps : 0u;', 'if (erps > top) top = erps;'),
    ('ramp-up-to-it', S, '(erps < up_to)', '(erps <= up_to)'),
    ('ramp-last-kept', S, '    last = erps;\n', ''),
    ('pass-left-out', S, '    catch_up_pass();\n', ''),
    ('the-duty-left-out', S, 'DUTY_UP_STEP_MAX : ui16', 'ui16_controller_duty_cycle_ramp_up_step : ui16'),
    ('the-law-left-out', S, 'in.up_step = duty_up_step();', 'in.up_step = ui16_controller_duty_cycle_ramp_up_step;'),
    ('drop-off', E, '\tif (ui16_adc_pedal_torque_filtered_noExpo < ui16_TSum / held) {', '\tif (0) {'),
    ('drop-to-zero', E, '\t\tui8_effort_samples = 0;\n\t\treturn ui16_adc_pedal_torque_delta;', '\t\tui8_effort_samples = 0;\n\t\treturn 0;'),
    ('drop-on-the-mean', E, '(ui16_adc_pedal_torque_filtered_noExpo < ui16_TSum / held)', '(ui16_adc_pedal_torque_filtered_noExpo <= ui16_TSum / held)'),
    ('old-samples-count-again', E, '\t\tui8_effort_samples = 0;\n', ''),
    ('one-old-sample-counts-again', E, '\t\tui8_effort_samples = 0;\n', '\t\tui8_effort_samples = 1;\n'),
    ('one-new-push-alone', E, 'if (n > held) n = held;', 'if (n > held) n = held; if (ui8_effort_samples && (n > ui8_effort_samples)) n = ui8_effort_samples;'),
    ('the-count-comes-round', E, 'if (ui8_effort_samples < 20u) ui8_effort_samples++;', 'ui8_effort_samples++;'),
    ('cleared-at-a-pedal-stop', E, '    if (ui8_pas_new_transition & 0x80) {', '    if (ui8_pas_new_transition & 0x80) {\n        ui8_effort_samples = 0; ui16_adc_pedal_torque_filtered_noExpo = 0;'),
    ('samples-never-again', E, 'if (ui8_effort_samples < 20u) ui8_effort_samples++;', ''),
    ('effort-after-the-boost', E, '\tif (ui8_startup_boost_enabled) {\n\t\tapply_startup_boost();\n\t}\n#endif\n\t\n\tif ((ui8_pedal_cadence_RPM)||(ui8_startup_assist',
     '\tif (ui8_startup_boost_enabled) {\n\t\tapply_startup_boost();\n\t}\n#endif\n\tui16_adc_pedal_torque_delta = power_effort();\n\tif ((ui8_pedal_cadence_RPM)||(ui8_startup_assist'),
    ('effort-before-the-assist-without-rotation', E, '\n\tuint8_t ui8_power_assist_multiplier_x50 = ui8_riding_mode_parameter;',
     '\n\tuint8_t ui8_power_assist_multiplier_x50 = ui8_riding_mode_parameter; ui16_adc_pedal_torque_delta = power_effort();'),
    ('a-wheel-that-reads-on-is-a-pulse', E, 'uint32_t pulse = ui32_wheel_last_pwm_ticks;', 'uint32_t pulse = ui16_wheel_speed_sensor_ticks ? ui32_pwm_ticks : ui32_wheel_last_pwm_ticks;'),
    ('no-new-first-second-after-the-brake', E, '\tif (!ui8_controller_adc_battery_current_target) ui8_target_cycles = 0;',
     '\tstatic uint8_t braked; if (ui8_brake_state) braked = 1; else if (ui8_controller_adc_battery_current_target) braked = 0;\n\tif (!ui8_controller_adc_battery_current_target && !braked) ui8_target_cycles = 0;'),
    ('the-edge-every-ms', S, '    ui32_ms_counter++;  // used to detect timeout', '    ui32_ms_counter++; ui32_last_cadence_ms = ui32_ms_counter;'),
    ('the-edge-by-a-backward-code', S, 'if (ui8_cadence_reverse_cnt < 255) ui8_cadence_reverse_cnt++;', 'if (ui8_cadence_reverse_cnt < 255) ui8_cadence_reverse_cnt++; ui32_last_cadence_ms = ui32_ms_counter;'),
    ('the-edge-by-the-same-code', S, 'ui8_cadence_reverse_cnt = 0;\n            ui32_ref_cadence_tick_seen =', 'ui8_cadence_reverse_cnt = 0; ui32_last_cadence_ms = ui32_ms_counter;\n            ui32_ref_cadence_tick_seen ='),
]

if __name__ == '__main__':
    if len(sys.argv) != 2 or not os.path.exists(sys.argv[1]):
        sys.exit(__doc__)
    sys.exit(rail_latch_mut.main('image1_mut', MUTANTS, ['tools/diag/image1_test.py', '--old', os.path.abspath(sys.argv[1])]))
