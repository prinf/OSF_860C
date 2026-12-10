#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_cost_mut.py - the mutants of the sampled recordings' ms (E5), with rail_latch_mut.py's runner: 501 and 509 are
built from each and tqrec_cost.py must FAIL on the pair; the unmutated copy runs first and must pass.

usage: MTB_SHARED=... tqrec_cost_mut.py
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

AT = 'if ((tick_5ms == 1) && (tqrec.on == REC_RING_FRAMES)) rec_frame();'
MUTANTS = [
    ('sample-in-the-triggers-ms', 'systick.c', AT, AT.replace('== 1', '== 5')),
    ('sample-every-ms', 'systick.c', AT, AT.replace('(tick_5ms == 1) && ', '')),
    ('sample-without-a-card', 'systick.c', AT, AT.replace('tqrec.on == REC_RING_FRAMES', 'tqrec.on != REC_RING_STROKES')),
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('tqrec_cost_mut', MUTANTS, ['tools/diag/tqrec_cost.py'], ('reg-rel-limit-excess373', 'reg-rel-tqrec')))
