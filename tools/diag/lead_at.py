#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""lead_at.py - where in the 200 Hz pass the new lead is written, against where pw_pass fires (the 553 recheck's N1).

A PWM-RAW window's lead (rec_pwm.h, THE LEAD) is ui16_lead_total_q8_8 as pw_pass reads it at the fire: the pass before's.
lead_next is the fire's own pass's. Each comes into force when its pass WRITES it (systick.c:1638), some time after
pw_pass ran at the top of that pass (systick.c:1146). That time, in records (PWM cycles of 52.5 us), is where the
decoder's spans (rec_decode.py pw_lead) must begin.

Measured on the image's REAL SysTick_Handler on m0emu (tqrec_cost.pwm's scenario: recipe 6, the trigger armed, two
fires): the cycles from pw_pass's first instruction to the store into ui16_lead_total_q8_8, and how many of those
instructions run from flash. Then the wall time on the bike [calc]:
    32 MHz; each flash instruction up to WS wait states (an upper bound, no prefetch);
    the PWM handlers preempt it: in every 52.5 us PWM cycle (1,680 cycles) ISR0 and ISR1 take their most cycles with
    the ring on (measured here, no wait state: they run from RAM) + 2 x 16 cycles of entry and exit + PREEMPT_EXTRA;
    SysTick gets what is left.
    records = cycles' wall time / 52.5 us, rounded up; and the pass's start jitter (SysTick's own entry behind the
    handlers): one record either way.

    python3 -I lead_at.py IMAGE.elf          prints the figures and the spans' margins it implies; exit 1 if the
                                             decoder's PW_LEAD_START is under them
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tqrec_cost as tc        # noqa: E402
import rec_decode as D         # noqa: E402

CLK = 32e6
PWM_CYC = CLK * D.PW_US * 1e-6             # 1,680 cycles of 32 MHz a PWM cycle
ENTRY_EXIT = 2 * 16                         # a handler's entry and exit (Cortex-M0: 16 cycles each way, about)
PREEMPT_EXTRA = 0.10                        # [est] a share of the PWM cycle for POSIF and the rest, over the two handlers


def measure(elf):
    O = tc.offsets()
    seen = []                               # (cycles, flash instructions) from pw_pass to the lead's store, each pass
    P = None

    class Hook:
        pass
    h = Hook()

    def scenario():
        nonlocal P
        P = tc.pwm(elf, elf, O)
        return P

    # wrap the emulator of image B once tqrec_cost has made it: Img is built inside pwm(), so patch Emu's class methods
    Emu = tc.ic.Emu
    step0, wr0 = Emu.step, Emu.wr
    state = {'at': None, 'pp': None, 'lead': None, 'passes': 0}

    def step(self):
        if state['pp'] is not None and self.r[15] == state['pp']:
            state['at'] = (self.cycles, self.flash_instr)
            state['passes'] += 1
        return step0(self)

    def wr(self, a, n, v):
        if state['at'] is not None and state['lead'] is not None and (a & 0xFFFFFFFF) == state['lead']:
            seen.append((self.cycles - state['at'][0], self.flash_instr - state['at'][1]))
            state['at'] = None
        return wr0(self, a, n, v)

    img = tc.ic.Img(elf)
    state['pp'] = img.elf.sym('pw_pass') & ~1
    state['lead'] = img.addr('ui16_lead_total_q8_8')
    Emu.step, Emu.wr = step, wr
    try:
        scenario()
    finally:
        Emu.step, Emu.wr = step0, wr0
    isr = max(P.isr.get((1, 0, 1), 0), P.isr.get((1, 0, 0), 0)), max(P.isr.get((1, 1, 1), 0), P.isr.get((1, 1, 0), 0))
    return seen, isr, state['passes']


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    seen, (i0, i1), passes = measure(argv[1])
    if not seen or passes < 10:
        print('lead_at: FAIL: %d passes, %d stores seen (a check that cannot run fails)' % (passes, len(seen)))
        return 1
    cyc = max(c for c, f in seen)
    cmin = min(c for c, f in seen)
    fl = max(f for c, f in seen)
    busy = (i0 + i1 + 2 * ENTRY_EXIT) / PWM_CYC + PREEMPT_EXTRA
    left = 1 - busy
    lo_us = cmin / CLK / 1e-6
    hi_us = (cyc + tc.WS * fl) / CLK / left / 1e-6
    lo_r, hi_r = lo_us / D.PW_US, hi_us / D.PW_US
    start = math.ceil(hi_r) + 1                       # + 1: the pass's start jitter
    end = max(0, math.floor(lo_r) - 1)
    print('lead_at: %s' % os.path.basename(argv[1]))
    print('  %d passes with pw_pass, %d of them with the lead stored after it' % (passes, len(seen)))
    print('  pw_pass -> the lead stored: %d .. %d cycles, of them up to %d instructions from flash' % (cmin, cyc, fl))
    print('  the PWM handlers with the ring on: ISR0 %d, ISR1 %d cycles (+ %d entry / exit) of %d a PWM cycle, + %.0f %% [est]: SysTick gets %.0f %%'
          % (i0, i1, 2 * ENTRY_EXIT, PWM_CYC, PREEMPT_EXTRA * 100, left * 100))
    print('  on the bike [calc]: %.1f us (no wait state, no preemption) .. %.1f us (%d wait states, preempted) = %.1f .. %.1f records'
          % (lo_us, hi_us, tc.WS, lo_r, hi_r))
    print('  a lead comes into force between %d and %d records after its pass\'s pw_pass, the jitter one record either way:'
          % (math.floor(lo_r), math.ceil(hi_r)))
    print('    the spans must start %d records after a pass (decoder: %d) and may end %d records after the next (decoder: %d)'
          % (start, D.PW_LEAD_START, end, D.PW_LEAD_END))
    ok = D.PW_LEAD_START >= start and D.PW_LEAD_END <= end
    print('lead_at: %s' % ('OK' if ok else 'FAIL: the decoder\'s spans are not inside what the pass allows'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
