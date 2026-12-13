#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bus_stop_mut.py - the mutants of S, the bus stop (bus_rec.h, diag.c, systick.c, ebike_app.c), with rail_latch_mut.py's
runner: each is built as an image (545, reg-rel-tqrec-m44) and bus_stop_test.py must FAIL on it; the unmutated copy runs
first and must pass. With the review of 767fabb (B1, B2, B4, and its three versions that lived: S before the reading, S only
with the duty over 0; the decoder's scale is bus_mut's).

usage: MTB_SHARED=... bus_stop_mut.py
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

B = 'bus_rec.h'
D = 'diag.c'
F = 'bus_stop_fires(diag_bus_stop_line, en, target, ui8_brake_state, ui16_adc_voltage)'
R = '    ui16_adc_voltage = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , VADC_VDC_RESULT_REG ) & 0x0FFF) >> 2;'
MUTANTS = [
    ('not-in-systick', 'systick.c', '    diag_bus_stop_ms();\n#else', '    (void) 0;\n#else'),
    ('no-take', 'ebike_app.c', '\t\tdiag_bus_stop_take(ui16_adc_battery_voltage_filtered);', '\t\t(void) 0;'),
    ('take-a-zero', 'ebike_app.c', '\t\tdiag_bus_stop_take(ui16_adc_battery_voltage_filtered);', '\t\tdiag_bus_stop_take(0);'),
    ('take-at-every-enable', D, '    if (!diag_bus_stop_line) diag_bus_stop_line = bus_stop_line(filtered);', '    diag_bus_stop_line = bus_stop_line(filtered);'),
    # (since b3119d7, 2026-12-12 02:07: the scale's static check refuses them; at 3dcde1a they ran and were killed)
    ('add-17', B, '#define BUS_STOP_ADD        18u', '#define BUS_STOP_ADD        17u', 'refused:bus_rec_scale_check'),
    ('add-19', B, '#define BUS_STOP_ADD        18u', '#define BUS_STOP_ADD        19u', 'refused:bus_rec_scale_check'),
    ('no-cap', B, '    return (uint16_t) ((l > BUS_REC_V57) ? BUS_REC_V57 : l);', '    return (uint16_t) l;'),
    ('cap-at-60', B, '    return (uint16_t) ((l > BUS_REC_V57) ? BUS_REC_V57 : l);', '    return (uint16_t) ((l > BUS_REC_V60) ? BUS_REC_V60 : l);'),
    ('at-the-line', B, '(volt > line)', '(volt >= line)'),
    ('with-any-target', B, '((target == 0u) || (brake != 0u)) && ', ''),
    ('with-the-drive-off', B, '(enabled != 0u) && ', ''),
    ('with-no-line', B, '(line != 0u) && ', ''),
    ('no-cut', D, '        motor_disable_pwm();\n        ui8_motor_enabled = 0;', '        ui8_motor_enabled = 0;'),
    ('flag-kept', D, '        motor_disable_pwm();\n        ui8_motor_enabled = 0;', '        motor_disable_pwm();'),
    ('count-wraps', D, '        if (diag_bus_stops != 255u) diag_bus_stops++;', '        diag_bus_stops++;'),
    ('no-count', D, '        if (diag_bus_stops != 255u) diag_bus_stops++;\n', ''),
    ('target-ignored', D, F, F.replace(', target,', ', 0u,')),
    # B1: the brake
    ('brake-ignored', B, '((target == 0u) || (brake != 0u))', '(target == 0u)'),
    ('brake-alone', B, '((target == 0u) || (brake != 0u))', '(brake != 0u)'),
    ('brake-not-passed', D, F, F.replace('ui8_brake_state', '0u')),
    # B2: armed
    ('never-disarmed-check', D, 'if (diag_bus_stop_armed && bus_stop_fires(', 'if (bus_stop_fires('),
    ('take-keeps-armed', D, '    diag_bus_stop_armed = 0;\n}', '}'),
    ('stop-keeps-armed', D, '        diag_bus_stop_armed = 0;\n        if (diag_bus_stops', '        if (diag_bus_stops'),
    ('arms-with-the-drive-off', D, '    if (en && target) diag_bus_stop_armed = 1;', '    if (target) diag_bus_stop_armed = 1;'),
    ('arms-at-any-target', D, '    if (en && target) diag_bus_stop_armed = 1;', '    if (en) diag_bus_stop_armed = 1;'),
    # B4 and the review's two that lived: where S runs in the ms
    ('in-the-frame-ms', 'systick.c', '        rec_frame();\n        LOOP_MS();\n        return;\n    }\n    diag_bus_stop_ms();',
     '        rec_frame();\n        LOOP_MS();\n    }\n    diag_bus_stop_ms();'),     # (LOOP_MS since 561, 60d289c: the text not found until 565's audit)
    ('before-the-reading', 'systick.c', R, '    diag_bus_stop_ms();\n' + R),
    ('only-with-duty', D, 'if (diag_bus_stop_armed && bus_stop_fires(', 'if (diag_bus_stop_armed && (ui16_g_duty_cycle >> 8) && bus_stop_fires('),
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('bus_stop_mut', MUTANTS, ['tools/diag/bus_stop_test.py'], names=('reg-rel-tqrec',)))
