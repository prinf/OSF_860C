#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rx_path_mut.py - the mutants of the retired temperature path (next base, B3) and the bounds on received bytes (D3) and the riding modes that are out (G2), with rail_latch_mut.py's runner: each is
built as an image and rx_path.py must FAIL on it; the unmutated copy runs first and must pass.

usage: MTB_SHARED=... rx_path_mut.py OLD.elf     (OLD.elf: an image with the path, rx_path.py's control)
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

ONE = 'if (ui8_optional_ADC_function != THROTTLE_CONTROL) ui8_optional_ADC_function = 0;'
MUTANTS = [
    ('any-kept', 'ebike_app.c', ONE, ''),
    ('one-kept', 'ebike_app.c', ONE, ONE.replace('!= THROTTLE_CONTROL', '> THROTTLE_CONTROL')),
    ('above-two-kept', 'ebike_app.c', ONE, ONE.replace('!= THROTTLE_CONTROL', '< THROTTLE_CONTROL')),
    ('two-is-none', 'ebike_app.c', ONE, ONE.replace('!= THROTTLE_CONTROL', '!= 0u')),
    ('the-reply-without-a-throttle', 'ebike_app.c', '(ui8_optional_ADC_function == THROTTLE_CONTROL) ? ui8_throttle_adc_in : 0u', 'ui8_throttle_adc_in'),
    ('the-reply-never', 'ebike_app.c', '(ui8_optional_ADC_function == THROTTLE_CONTROL) ? ui8_throttle_adc_in : 0u', '0u'),
    ('no-throttle-min', 'ebike_app.c', 'ui8_throttle_min = ui8_rx_buffer[12];', ''),
    ('max-from-min', 'ebike_app.c', 'ui8_throttle_max = ui8_rx_buffer[13];', 'ui8_throttle_max = ui8_rx_buffer[12];'),
    ('d3-speed-0-kept', 'ebike_app.c', '(uint8_t) (ui8_wheel_speed_max - 1u) > 98u', 'ui8_wheel_speed_max > 99u'),
    ('d3-speed-100-kept', 'ebike_app.c', '(uint8_t) (ui8_wheel_speed_max - 1u) > 98u', '(uint8_t) (ui8_wheel_speed_max - 1u) > 99u'),
    ('d3-speed-99-bounded', 'ebike_app.c', '(uint8_t) (ui8_wheel_speed_max - 1u) > 98u', '(uint8_t) (ui8_wheel_speed_max - 1u) > 97u'),
    ('d3-cut-off-389-kept', 'ebike_app.c', '_cut_off_x10 - 390u) > 277u', '_cut_off_x10 - 389u) > 278u'),
    ('d3-cut-off-390-bounded', 'ebike_app.c', '_cut_off_x10 - 390u) > 277u', '_cut_off_x10 - 391u) > 276u'),
    ('d3-cut-off-667-bounded', 'ebike_app.c', '_cut_off_x10 - 390u) > 277u', '_cut_off_x10 - 390u) > 276u'),
    ('d3-cut-off-668-kept', 'ebike_app.c', '_cut_off_x10 - 390u) > 277u', '_cut_off_x10 - 390u) > 278u'),
    ('d3-cut-off-no-ceiling', 'ebike_app.c', '(ui16_battery_low_voltage_cut_off_x10 - 390u) > 277u', 'ui16_battery_low_voltage_cut_off_x10 < 390u'),
    ('d3-cut-off-420', 'ebike_app.c', 'ui16_battery_low_voltage_cut_off_x10 = 422;', 'ui16_battery_low_voltage_cut_off_x10 = 420;'),
    ('d3-perimeter-749-kept', 'ebike_app.c', '(ui16_wheel_perimeter - 750u) > 2250u', '(ui16_wheel_perimeter - 749u) > 2251u'),
    ('d3-perimeter-3001-kept', 'ebike_app.c', '(ui16_wheel_perimeter - 750u) > 2250u', '(ui16_wheel_perimeter - 750u) > 2251u'),
    ('d3-perimeter-to-the-low-end', 'ebike_app.c', 'ui16_wheel_perimeter = 3000;', 'ui16_wheel_perimeter = 750;'),
    ('d3-range-0-kept', 'ebike_app.c', 'if (ui16_adc_pedal_torque_range < 50u) ', 'if (0) '),
    ('d3-range-49-kept', 'ebike_app.c', 'ui16_adc_pedal_torque_range < 50u', 'ui16_adc_pedal_torque_range < 49u'),
    ('d3-range-50-bounded', 'ebike_app.c', 'ui16_adc_pedal_torque_range < 50u', 'ui16_adc_pedal_torque_range <= 50u'),
    ('d3-range-0-is-1', 'ebike_app.c', 'ui16_adc_pedal_torque_range = 65535;', 'ui16_adc_pedal_torque_range = 1;'),
    ('d3-emtb-255-kept', 'ebike_app.c', 'if (ui8_riding_mode_parameter > 254u) ui8_riding_mode_parameter = 254;', ''),
    ('d3-emtb-254-bounded', 'ebike_app.c', 'if (ui8_riding_mode_parameter > 254u) ui8_riding_mode_parameter = 254;', 'if (ui8_riding_mode_parameter > 253u) ui8_riding_mode_parameter = 253;'),
    ('d3-delay-3', 'ebike_app.c', 'static const uint8_t ui8_battery_overcurrent_delay = 2;', 'static const uint8_t ui8_battery_overcurrent_delay = 3;'),
    ('d3-delay-from-the-byte', 'ebike_app.c', None, None),
    ('g2-torque-kept', 'ebike_app.c', '(ui8_rx_riding_mode == POWER_ASSIST_MODE) ||', '(ui8_rx_riding_mode <= TORQUE_ASSIST_MODE) ||'),
    ('g2-emtb-off', 'ebike_app.c', ' || (ui8_rx_riding_mode == eMTB_ASSIST_MODE))', ')'),
    ('g2-hybrid-kept', 'ebike_app.c', '(ui8_rx_riding_mode == eMTB_ASSIST_MODE))', '(ui8_rx_riding_mode >= eMTB_ASSIST_MODE))'),
    ('g2-none', 'diag.h', '#define DIAG_PAIR_ONLY          DIAG_START_SAFE', '#define DIAG_PAIR_ONLY          0'),
    ('d3-none', 'diag.h', '#define DIAG_RX_BOUNDS          DIAG_START_SAFE', '#define DIAG_RX_BOUNDS          0'),
]

if __name__ == '__main__':
    if len(sys.argv) != 2 or not os.path.exists(sys.argv[1]):
        sys.exit(__doc__)
    sys.exit(rail_latch_mut.main('rx_path_mut', MUTANTS, ['tools/diag/rx_path.py', '--old', os.path.abspath(sys.argv[1])]))
