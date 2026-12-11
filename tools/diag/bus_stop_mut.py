#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bus_stop_mut.py - the mutants of S, the bus stop (bus_rec.h, diag.c, systick.c, ebike_app.c), with rail_latch_mut.py's
runner: each is built as an image (545, reg-rel-tqrec-m44) and bus_stop_test.py must FAIL on it; the unmutated copy runs
first and must pass. (The image has no flash to spare: a mutant that adds code would not link, so none adds code.)

usage: MTB_SHARED=... bus_stop_mut.py
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

B = 'bus_rec.h'
D = 'diag.c'
MUTANTS = [
    ('not-in-systick', 'systick.c', '    diag_bus_stop_ms();     // image 2, S', '    (void) 0;     // image 2, S'),
    ('no-take', 'ebike_app.c', '\t\tdiag_bus_stop_take(ui16_adc_battery_voltage_filtered);', '\t\t(void) 0;'),
    ('take-a-zero', 'ebike_app.c', '\t\tdiag_bus_stop_take(ui16_adc_battery_voltage_filtered);', '\t\tdiag_bus_stop_take(0);'),
    ('take-at-every-enable', D, '    if (!diag_bus_stop_line) diag_bus_stop_line = bus_stop_line(filtered);', '    diag_bus_stop_line = bus_stop_line(filtered);'),
    ('add-17', B, '#define BUS_STOP_ADD        18u', '#define BUS_STOP_ADD        17u'),
    ('add-19', B, '#define BUS_STOP_ADD        18u', '#define BUS_STOP_ADD        19u'),
    ('no-cap', B, '    return (uint16_t) ((l > BUS_REC_V57) ? BUS_REC_V57 : l);', '    return (uint16_t) l;'),
    ('cap-at-60', B, '    return (uint16_t) ((l > BUS_REC_V57) ? BUS_REC_V57 : l);', '    return (uint16_t) ((l > BUS_REC_V60) ? BUS_REC_V60 : l);'),
    ('at-the-line', B, '(volt > line)', '(volt >= line)'),
    ('with-any-target', B, '(target == 0u) && ', ''),
    ('with-the-drive-off', B, '(enabled != 0u) && ', ''),
    ('with-no-line', B, '(line != 0u) && ', ''),
    ('no-cut', D, '        motor_disable_pwm();\n        ui8_motor_enabled = 0;', '        ui8_motor_enabled = 0;'),
    ('flag-kept', D, '        motor_disable_pwm();\n        ui8_motor_enabled = 0;', '        motor_disable_pwm();'),
    ('count-wraps', D, '        if (diag_bus_stops != 255u) diag_bus_stops++;', '        diag_bus_stops++;'),
    ('no-count', D, '        if (diag_bus_stops != 255u) diag_bus_stops++;\n', ''),
    ('target-ignored', D, 'bus_stop_fires(diag_bus_stop_line, ui8_motor_enabled, ui8_controller_adc_battery_current_target, ui16_adc_voltage)',
     'bus_stop_fires(diag_bus_stop_line, ui8_motor_enabled, 0u, ui16_adc_voltage)'),
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('bus_stop_mut', MUTANTS, ['tools/diag/bus_stop_test.py'], names=('reg-rel-tqrec',)))
