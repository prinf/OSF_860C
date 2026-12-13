#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bus_mut.py - the mutants of the bus record (bus_rec.h and where the image calls it), with rail_latch_mut.py's runner:
each is built as an image (545, reg-rel-tqrec-m44) and bus_test.py must FAIL on it; the unmutated copy runs first and must pass.

usage: MTB_SHARED=... bus_mut.py
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

B = 'bus_rec.h'
D = 'diag.c'
MUTANTS = [
    # (re-pointed 2026-12-12, the dead-mutant audit: since 07f648f, 549's A3, an image without the bus record stopped at
    # diag.c's #error, the regulator page's pass and save disagreeing; the mutant now keeps them agreeing, as 549's rule)
    ('not-in-the-image', 'diag.h', '#define DIAG_BUS_REC            (DIAG_START_SAFE && TQ_WAVE_REC && !DIAG_FV)',
     '#define DIAG_BUS_REC            0\n#define DIAG_REGP_PASS          0'),
    ('not-called', D, '#if DIAG_BUS_REC\n    diag_bus_main();\n#endif\n', '#if DIAG_BUS_REC\n    diag_bus_last_ms++;\n#endif\n'),   # (with no use at all the tail member is dropped and linker.ld's ASSERT (f) stops the link)
    # 57-at-670 and 60-at-703 (here until 2026-12-12): bus_rec.h's bus_rec_scale_check now refuses them at compile time
    # ("size of array 'bus_rec_scale_check' is negative", run 2026-12-12 against the B7 commit)
    ('under-at-minus-31', B, '#define BUS_REC_NEG         (-32)', '#define BUS_REC_NEG         (-31)'),
    ('vmax-at-equal', B, 'if (v > b->vmax) {', 'if (v >= b->vmax) {'),
    ('vmax-erps-not-kept', B, '        b->vmax_erps = in->erps;\n', ''),
    ('vmax-state-not-kept', B, '        b->vmax_state = in->state;\n', ''),
    ('first57-moves', B, 'if (b->n57 == 0u) b->first57_ms = in->ms;', 'b->first57_ms = in->ms;'),
    ('first60-moves', B, 'if (b->n60 == 0u) b->first60_ms = in->ms;', 'b->first60_ms = in->ms;'),
    ('n57-wraps', B, 'if (b->n57 != 0xFFFFFFFFu) b->n57++;', 'b->n57++;'),
    # (not a mutant: n60 counted outside the 57 V test is EQUIVALENT - 704 >= 669, the nesting only saves a compare)
    ('neg-wraps', B, 'if (b->neg_ms != 0xFFFFFFFFu) b->neg_ms++;', 'b->neg_ms++;'),
    ('the-zero-not-taken-off', B, '((int32_t) in->batt_raw << 5) - (int32_t) in->zero_15b', '((int32_t) in->batt_raw << 5) - 0'),
    ('the-reading-in-steps', B, '((int32_t) in->batt_raw << 5) - (int32_t) in->zero_15b', '((int32_t) in->batt_raw << 5) - ((int32_t) in->zero_15b << 5)'),
    ('imin-at-equal', B, 'if (i < b->imin) {', 'if (i <= b->imin) {'),
    ('imin-state-not-kept', B, '            b->imin_state = in->state;\n', ''),
    ('raw-low-not-plus-one', B, '(in->batt_raw < 254u) ? in->batt_raw + 1u : 255u', '(in->batt_raw < 254u) ? in->batt_raw : 255u'),
    ('raw-low-at-the-top-wraps', B, '(in->batt_raw < 254u) ? in->batt_raw + 1u : 255u', '(uint8_t) (in->batt_raw + 1u)'),
    ('raw-low-the-highest', B, 'if ((b->raw_low == 0u) || (low < b->raw_low))', 'if ((b->raw_low == 0u) || (low > b->raw_low))'),
    ('every-call', D, 'if ((ms == diag_bus_last_ms) || diag_save_holds_ride(&diag_sv)) return;', 'if (diag_save_holds_ride(&diag_sv)) return;'),
    ('in-a-save-too', D, 'if ((ms == diag_bus_last_ms) || diag_save_holds_ride(&diag_sv)) return;', 'if (ms == diag_bus_last_ms) return;'),
    ('ms-the-last-one', D, '    bi.ms = ms;\n', '    bi.ms = ms - 1u;\n'),
    ('the-brake-not-told', D, '(ui8_brake_state ? BUS_REC_S_BRAKE : 0u)', '0u'),
    ('the-target-not-told', D, '(ui8_controller_adc_battery_current_target ? BUS_REC_S_TARGET : 0u)', '0u'),
    ('the-standstill-not-told', D, '(diag_standstill() ? BUS_REC_S_STILL : 0u)', '0u'),
    ('the-filtered-reading', D, '    bi.batt_raw = ui8_adc_battery_current_raw;\n', '    bi.batt_raw = ui8_adc_battery_current_filtered;\n'),
    ('decode-545-left-out', 'tools/diag/decode.py', 'BUS_IDS = (545, 549, 553, 557, 561, 565, 569, 573)', 'BUS_IDS = (549, 553, 557, 561, 565, 569, 573)', 'tool'),
    ('decode-the-wrong-place', 'tools/diag/decode.py', 'struct.unpack_from(BUS_FMT, sb, 464)', 'struct.unpack_from(BUS_FMT, sb, 460)', 'tool'),
    ('decode-scale-087', 'tools/diag/decode.py', 'V_PER_STEP = 0.0852\n', 'V_PER_STEP = 0.087\n', 'tool'),    # the review of 767fabb, A2
    ('decode-line-unscaled', 'tools/diag/decode.py', 'line, line * V_PER_STEP,', 'line, line * 0.087,', 'tool'),
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('bus_mut', MUTANTS, ['tools/diag/bus_test.py'], names=('reg-rel-tqrec',)))
