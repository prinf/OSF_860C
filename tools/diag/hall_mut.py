#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""hall_mut.py - the mutants of the hall counters (hall_count.h and where the images call it), with rail_latch_mut.py's runner:
each is built as an image and hall_test.py must FAIL on it; the unmutated copy runs first and must pass.

usage: MTB_SHARED=... hall_mut.py BASE.elf    (an image without the counters: 469)
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

H = 'hall_count.h'
M = 'hall_count_ms.h'
MUTANTS = [
    ('not-in-the-image', 'diag.h', '#define DIAG_HALL_COUNT         (DIAG_START_SAFE && !DIAG_FV)', '#define DIAG_HALL_COUNT         0'),
    ('queue-of-8', H, '#define HALL_COUNT_QUEUE    16u', '#define HALL_COUNT_QUEUE    8u'),
    ('five-a-ms', H, '#define HALL_COUNT_A_MS     4u', '#define HALL_COUNT_A_MS     5u'),
    ('the-flags-byte-read', 'motor.c', '(hall_isr_sample_local.raw & 0x00FFFFFFu)', 'hall_isr_sample_local.raw'),
    ('the-drive-always-on', 'motor.c', '(uint32_t) ui8_motor_enabled << 31)', 'HALL_COUNT_DRIVE)'),
    ('the-start-not-said', 'motor.c', '        hall_count_put(&hall_count, HALL_COUNT_START | (uint32_t) ui8_prev_hall_pattern << 16);\n', ''),
    ('the-start-without-a-pattern', 'motor.c', 'HALL_COUNT_START | (uint32_t) ui8_prev_hall_pattern << 16', 'HALL_COUNT_START | 5u << 16'),
    ('kind-backward-off', M, '((pattern - 1u < 6u) && (expected_pattern_table[pattern] == prev))', '(0)'),
    ('kind-zero-is-backward', M, '((pattern - 1u < 6u) && (expected_pattern_table[pattern] == prev))', '(expected_pattern_table[pattern] == prev)'),
    ('fast-at-700', M, 'dt < HALL_COUNT_FAST_US', 'dt < 700u'),
    ('fast-without-the-pll', M, '(v && (dt < HALL_COUNT_FAST_US))', '(dt < HALL_COUNT_FAST_US)'),
    ('fast-never', M, 'else if (v && (dt < HALL_COUNT_FAST_US)) kind = HALL_FAST;', ''),
    ('the-first-after-a-start-counts', M, 'else if (!H->valid) v = 0;', 'else if (0) v = 0;'),
    ('the-first-after-a-start-for-the-cure', M, 'else if (!H->valid) v = 0;', 'else if (!H->valid) ;'),
    ('a-repeat-moves-the-mark', M, 'if (pattern != prev) {\n            H->pattern', 'if (1) {\n            H->pattern'),
    ('valid-never', M, '            H->valid = 1;\n', ''),
    ('valid-kept-over-a-start', M, '        if (w & HALL_COUNT_START) {\n            H->valid = 0;', '        if (w & HALL_COUNT_START) {'),
    ('the-hold-kept-over-a-start', M, '            hall_shadow_resync(&R->sh, (uint8_t) pattern, H->ticks);\n', ''),
    ('state-the-drive-off-as-on', M, '(w & HALL_COUNT_DRIVE) ? on : HALL_OFF', 'on'),
    ('the-regulator-not-told', 'diag.c', '((foc_act.state == FOC_ACT_STATE_ACT) ? HALL_REGULATOR : HALL_ASSIST)', 'HALL_ASSIST'),
    ('the-target-not-told', 'diag.c', '!ui8_controller_adc_battery_current_target ? HALL_NO', '0 ? HALL_NO'),
    ('assist-not-told-to-the-cure', M, 'R->sh.assist = (uint8_t) (on >> 1);', 'R->sh.assist = 0;'),
    ('the-speed-of-now', M, 'v = H->vel;\n', 'v = vel;\n'),
    ('the-speed-kept', M, '    H->vel = vel;\n', ''),
    ('rule-4-not-between', M, 'else if (!waiting) hall_count_held(&R->sh, now, v);', ''),
    ('rule-4-not-before-an-event', M, '        hall_count_held(&R->sh, w, v);', '        ;'),
    ('late-from-the-cure-s-mark', M, 'at = 4u * (uint16_t) (H->ticks - s->prev_ticks)', 'at = 4u * (uint16_t) (s->prev_ticks - H->ticks)'),
    ('late-in-thirds', M, 'at = 4u * (uint16_t)', 'at = 3u * (uint16_t)'),
    ('late-one-up', M, '(at >= (q + 1u) * sector)', '(at >= q * sector)'),
    ('late-the-pattern-left-out', M, '    if (cure != H->pattern) q = 4u;\n    else if', '    if'),
    ('late-every-front', M, 'else if (!at) return;', ''),
    ('late-untracked-too', M, 'if ((r != HS_PASS) || !vel) return;', 'if (r != HS_PASS) return;'),
    ('late-assist-left-out', M, 'R->late[s->assist][q]', 'R->late[0][q]'),
    ('lost-not-said', M, '        R->lost = 1;\n', ''),
    ('lost-in-a-loop', M, '        H->out += (uint8_t) (waiting - HALL_COUNT_QUEUE);\n', ''),
    ('rule-2-off', 'hall_shadow.h', '(uint32_t) dt * vel < HALL_SHADOW_K)) {\n        hall_shadow_count(s, HS_RULE2);', '0)) {\n        hall_shadow_count(s, HS_RULE2);'),
    ('in-a-save-too', 'diag.c', '    if (diag_save_holds_ride(&diag_sv)) return;\n    uint32_t on', '    if (diag_sv.phase == 9u) return;\n    uint32_t on'),
    ('the-tick-not-called', 'systick.c', '    hall_count_tick();  ', '    //hall_count_tick();  '),
    ('the-duty-up-at-pattern-7', 'motor.c', '#if DIAG_BUILD && DIAG_HALL_COUNT\n    if (hall_event_pending_local)', '#if DIAG_BUILD && DIAG_HALL_COUNT\n    if (hall_event_pending_local && ((hall_isr_sample_local.raw >> 16) & 7u) == 7u) ui16_g_duty_cycle += 256u;\n    if (hall_event_pending_local)'),
    ('a-start-takes-the-next-sector', 'motor.c', '        hall_count_put(&hall_count, HALL_COUNT_START |', '        ui8_curr_sector ^= 1u;\n        hall_count_put(&hall_count, HALL_COUNT_START |'),
    ('the-drive-of-the-tick', M, '(w & HALL_COUNT_DRIVE) ? on', 'ui8_motor_enabled ? on'),
    ('a-count-wraps', M, 'if (*c != 0xFFFFu) (*c)++;', '(*c)++;'),
    ('decode-the-wrong-cell-out', 'tools/diag/decode.py', 'backward = 0 if doubt else kind[1]', 'backward = 0 if doubt else kind[0]'),
    ('decode-never-in-doubt', 'tools/diag/decode.py', 'doubt = kind[3] or cure[0] or cure[2] ', 'doubt = 0 '),
    ('decode-537-left-out', 'tools/diag/decode.py', 'HALL_IDS = (529, 533, 537)', 'HALL_IDS = (529, 533)'),
    ('decode-the-backward-cell', 'tools/diag/decode.py', 'h[8:18], h[18:]', 'h[8:18], h[17:]'),
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('hall_mut', MUTANTS, ['tools/diag/hall_test.py', '--base', os.path.abspath(sys.argv[1])]))
