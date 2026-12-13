#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""cordic_timeout.py - 561 (the review of 557, L4; the hub's proof list of 2026-12-12 20:40): the shadow pass's bounded
CORDIC wait (loop_hook.c, LOOP_CORDIC_TURNS) on the built image, on m0emu.py. The busy bit FORCED on for the whole pass:
  - the result register (CORRX) is never read (a read while busy waits on the unit);
  - loop_ride.cordic_max becomes all ones (the ride record shows it);
  - loop_vlen keeps its value; the pass returns (a bounded number of instructions);
  - nothing but the loop's own objects changes in RAM (the drive's variables untouched), and no peripheral but the MATH
    unit is written.
CONTROL: the same pass with the emulator's unit (busy 31 cycles after CORDX is written) must see the busy bit set at
least once (the wait turns: a bound too small to cover the unit's time aborts the pass, and the control fails), read
CORRX once, leave cordic_max not all ones and write loop_vlen. (cordic_max itself is timed by SysTick's counter, which
the emulator does not run: 0 there; on the chip it is the wait in cycles.)

    cordic_timeout.py LOOP.elf          exit 1 on any failure
"""
import os
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic             # noqa: E402
from loop_base import LOOP_OWN      # noqa: E402  (the loop's own RAM objects)
import loop_set as LS               # noqa: E402  (the set where the image takes it: 561 loop_isr, 565 diag_latch)

MATH_BASE, STATC, CORRX = 0x40030000, 0x40030040, 0x40030054


def one(elf, forced):
    I = ic.Img(elf)
    I.emu.call(I.elf.sym('loop_boot'), I.sp - 64, limit=200000)
    # a set as ISR1 stores it: currents off the middle (multiples of 8, as ISR1's are), an angle, a duty
    LS.put_set(I, 2144, 2000, 1944, 0x4000, 0x0800, 200)
    I.w('loop_vlen', 0, 4, 0x5A5A5A5A)
    I.w('loop_ride', 8, 4, 0)
    reads, busy = [], []
    orig = I.p.read

    def read(a, n, emu):
        if a == CORRX: reads.append(a)
        if forced and a == STATC: return 1           # the busy bit, forced: the unit never finishes
        v = orig(a, n, emu)
        if a == STATC and v & 1: busy.append(a)
        return v
    I.p.read = read
    objs = ic.objects(I)
    before = {k: bytes(I.emu.ram[a - 0x20000000:a - 0x20000000 + s]) for k, (a, s) in objs.items()}
    I.p.log = []
    i0 = I.emu.instr
    I.emu.call(I.elf.sym('loop_pass'), I.sp - 64, limit=20000)
    steps = I.emu.instr - i0
    changed = sorted(k.split('#')[0] for k, (a, s) in objs.items()
                     if bytes(I.emu.ram[a - 0x20000000:a - 0x20000000 + s]) != before[k])
    other_writes = [hex(a) for a, n, v in I.p.log if a >> 12 != MATH_BASE >> 12]
    return dict(reads=len(reads), busy=len(busy), cmax=I.r('loop_ride', 8, 4), vlen=I.r('loop_vlen', 0, 4), steps=steps,
                changed=changed, other=other_writes)


def main(argv):
    if len(argv) != 2:
        print(__doc__); return 2
    bad = []
    c = one(argv[1], False)
    print('cordic_timeout: CONTROL (the emulator\'s unit, busy 31 cycles): the busy bit seen set %d time(s), CORRX read %d '
          'time(s), cordic_max %d, loop_vlen %s, %d instructions'
          % (c['busy'], c['reads'], c['cmax'], 'written' if c['vlen'] != 0x5A5A5A5A else 'NOT written', c['steps']))
    if not (c['busy'] >= 1 and c['reads'] == 1 and c['cmax'] != 0xFFFFFFFF and c['vlen'] != 0x5A5A5A5A):
        bad.append('the control: the harness does not see a normal pass')
    f = one(argv[1], True)
    print('cordic_timeout: the busy bit forced: CORRX read %d time(s), cordic_max 0x%08X, loop_vlen %s, %d instructions; '
          'RAM changed: %s; other peripherals written: %s'
          % (f['reads'], f['cmax'], 'kept' if f['vlen'] == 0x5A5A5A5A else 'CHANGED', f['steps'], ', '.join(f['changed']) or 'none',
             ', '.join(f['other']) or 'none'))
    if f['reads']: bad.append('CORRX read while busy')
    if f['cmax'] != 0xFFFFFFFF: bad.append('cordic_max not all ones')
    if f['vlen'] != 0x5A5A5A5A: bad.append('loop_vlen changed')
    if f['other']: bad.append('a peripheral other than MATH written: %s' % f['other'])
    stray = [k for k in f['changed'] if k not in LOOP_OWN]
    if stray: bad.append('RAM outside the loop\'s objects changed: %s' % stray)
    for x in bad: print('cordic_timeout: FAIL: ' + x)
    print('cordic_timeout: %s' % ('FAIL' if bad else 'ALL OK - a CORDIC that never finishes: no read, cordic_max all ones, the drive untouched'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
