#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""isr1_store.py - isr_cycles.py with the loop image's ISR1 store taken by SysTick before every cycle (loop_isr.due 0), so that every 16th cycle stores: the handlers' cost WITH the store (the review of 557, L10). Arguments as isr_cycles.py's."""
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.dont_write_bytecode = True
import isr_cycles as ic
orig = ic.Img.run
def run(self, which, t0_us):
    if which == 1 and self.has('loop_isr'):
        self.w('loop_isr', 11, 1, 0)        # SysTick took the set: every 16th cycle stores
    return orig(self, which, t0_us)
ic.Img.run = run
sys.exit(ic.main(['isr_cycles.py'] + sys.argv[1:]))
