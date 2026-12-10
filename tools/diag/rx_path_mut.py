#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rx_path_mut.py - the mutants of the retired temperature path (next base, B3), with rail_latch_mut.py's runner: each is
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
]

if __name__ == '__main__':
    if len(sys.argv) != 2 or not os.path.exists(sys.argv[1]):
        sys.exit(__doc__)
    sys.exit(rail_latch_mut.main('rx_path_mut', MUTANTS, ['tools/diag/rx_path.py', '--old', os.path.abspath(sys.argv[1])]))
