#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_cost_mut.py - the mutants of the sampled recordings' ms (E5), with rail_latch_mut.py's runner: 501 and 509 are
built from each and tqrec_cost.py must FAIL on the pair; the unmutated copy runs first and must pass. From L1 (the
hub's ruling of 2026-12-12 14:59): 553 alone, against itself, as make tqrec_cost runs it.

usage: MTB_SHARED=... tqrec_cost_mut.py
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

# The line in S's branch (systick.c, DIAG_BUS_STOP: on in every recorder image since 545). The #else line these mutants
# patched until L1 is not compiled there: from 545 to L1 they changed nothing in the image they tested, and passed
# (L2, 573: its ACT branch has the same test, so the line is named with the next one, which is S's alone)
AT = 'if ((tick_5ms == 1) && (tqrec.on == REC_RING_FRAMES)) {\n        rec_frame();'
MUTANTS = [
    ('sample-in-the-triggers-ms', 'systick.c', AT, AT.replace('== 1', '== 5')),
    ('sample-every-ms', 'systick.c', AT, AT.replace('(tick_5ms == 1) && ', '')),
    ('sample-without-a-card', 'systick.c', AT, AT.replace('tqrec.on == REC_RING_FRAMES', 'tqrec.on != REC_RING_STROKES')),
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('tqrec_cost_mut', MUTANTS, ['tools/diag/tqrec_cost.py', '--allow', 'RECORDING, recipe 6; the pass=257'],
                                 ('reg-rel-tqrec',)))
