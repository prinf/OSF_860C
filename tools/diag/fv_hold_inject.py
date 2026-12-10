#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_hold_inject.py - 497 (the delta review of 493, D1): an expiry of ISR0's hold count is never silent, shown at the
INSTRUCTION level in the image's own fv_pass on m0emu.

The reviewer's window: ISR0's count runs out INSIDE a pass, after the pass has tested fv_hold_exp. In 493 the pass then
ended an arm as if nothing had happened (abort 0 / 7 / 1, no row marked) or, mid-arm, reloaded the count and held for
one more pass with the flag set. 497 reads the flag again at the pass's end (no reload once it is set; fv_exit(15)) and
in fv_exit after the switch (any end becomes 15).

The cases (each from the image's RAM as loaded; an arm running: fv_drive 1, fv.state LEVELS, 3 rows; the pass 10 ms
late: fv.hold_n 0, the flag 0 - the count is out but ISR0's expiring cycle has not run yet):
  mid     nothing ends the arm in this pass (the reference run: fv_drive 1 after it, the count reloaded)
  stop    the hub's fv stop pending (the reference run: abort 7)
  lever   a lever (the reference run: abort 1)
At EVERY instruction boundary of fv_pass (and the functions it calls) where ISR0 could expire - fv_drive 1 and the
count 0 - a copy of the state gets ISR0's expiring cycle (fv_hold_exp = 1; its duty is 0) and runs to the pass's end.
Each copy must end the arm IN THAT PASS: fv_drive 0, fv.abort 15, fv.ended 1, every row FV_ROW_HOLE. Counted on each
copy, from the injection until fv_drive is 0: the instructions and cycles during which ISR0 would apply a duty again
with the flag set (fv.hold_n above 0, or fv.pulse_n above 0) - "one more pass of hold with the flag set" in 493.
A boundary with PRIMASK 1 is skipped and counted.

usage: fv_hold_inject.py ELF [--expect-fail]
  --expect-fail   a mutant image: exit 0 only if some case FAILS
exit 1 on a failure (without --expect-fail).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from m0emu import Elf, Emu, Halt                                     # noqa: E402
from fv_belt_inject import Periph, done, snap, restore, run_to_end, SP0   # noqa: E402

FV_LEVELS, FV_RUN_A, FV_ROW_HOLE, FV_ABORT_HOLE = 4, 1, 0x04, 15
OFF_STATE, OFF_ABORT, OFF_ENDED, OFF_STOP, OFF_RUN = 0, 1, 3, 4, 6
OFF_PULSE_N, OFF_HOLD_N, OFF_ROWS, OFF_RES, ROW_SIZE, ROW_FLAGS = 16, 17, 32, 124, 12, 4
PWM_CYCLES = 1680                       # 52.5 us at 32 MHz: one ISR0 cycle to the next


def main():
    args = [x for x in sys.argv[1:] if not x.startswith('--')]
    expect_fail = '--expect-fail' in sys.argv
    if len(args) != 1:
        print(__doc__)
        return 2
    elf = Elf(args[0])
    need = ('fv_pass', 'fv', 'fv_drive', 'fv_hold_exp', 'ui8_motor_enabled', 'ui8_brake_state', 'ui8_m_system_state', 'motor_isr')
    for n in need:
        if n not in elf.syms:
            raise SystemExit('fv_hold_inject: %s has no symbol %s (not 493 / 497?)' % (os.path.basename(args[0]), n))
    a = {n: elf.sym(n) for n in need}
    F = a['fv']
    print('fv_hold_inject: %s - ISR0\'s expiring cycle at every instruction boundary of fv_pass where it can run'
          % os.path.basename(args[0]))

    def setup(e, kind):
        e.wr(a['ui8_motor_enabled'], 1, 1)
        e.wr(a['ui8_m_system_state'], 1, 0)           # no error (the image's initial value is ERROR_NOT_INIT)
        e.wr(a['motor_isr'] + 56, 4, 160000)          # the lowered trip in force (motor_isr.m_trip_level2), as in an arm
        e.wr(F + 5, 1, 1)                             # fv.trip_low
        e.wr(a['fv_drive'], 1, 1)
        e.wr(F + OFF_STATE, 1, FV_LEVELS)
        e.wr(F + OFF_RUN, 1, FV_RUN_A)
        e.wr(F + OFF_ROWS, 1, 3)
        e.wr(F + OFF_HOLD_N, 1, 0)
        e.wr(a['fv_hold_exp'], 1, 0)
        if kind == 'stop':
            e.wr(F + OFF_STOP, 1, 1)
        if kind == 'lever':
            e.wr(a['ui8_brake_state'], 1, 1)

    def start(e):
        e.r = [0] * 16
        e.r[13], e.r[14], e.r[15] = SP0, Emu.EXC_RETURN, a['fv_pass'] & ~1

    def ends_15(e):
        rows = e.rd(F + OFF_ROWS, 1)
        hole = all(e.rd(F + OFF_RES + ROW_SIZE * i + ROW_FLAGS, 1) & FV_ROW_HOLE for i in range(min(rows, 16)))
        return (not e.rd(a['fv_drive'], 1) and e.rd(F + OFF_ABORT, 1) == FV_ABORT_HOLE and e.rd(F + OFF_ENDED, 1) == 1
                and hole), rows, hole

    tot_k = tot_inj = tot_fail = tot_masked = 0
    worst = (0, 0, '')
    firsts = []
    for kind, want_ref in (('mid', None), ('stop', 7), ('lever', 1)):
        e = Emu(elf, Periph())
        setup(e, kind)
        start(e)
        ref = snap(e)
        run_to_end(e)
        rd, rab = e.rd(a['fv_drive'], 1), e.rd(F + OFF_ABORT, 1)
        ref_ok = (rd == 1 and e.rd(F + OFF_HOLD_N, 1) > 0) if want_ref is None else (rd == 0 and rab == want_ref)
        restore(e, ref)
        k = inj = fails = masked = 0
        first = '' if ref_ok else '%s: the reference run (no expiry) ends with fv_drive %d, abort %d' % (kind, rd, rab)
        if not ref_ok:
            fails += 1
        while True:
            k += 1
            if e.rd(a['fv_drive'], 1) and e.rd(F + OFF_HOLD_N, 1) == 0 and not e.rd(a['fv_hold_exp'], 1):
                if e.primask:
                    masked += 1
                else:
                    inj += 1
                    at = e.r[15]
                    s = snap(e)
                    e.wr(a['fv_hold_exp'], 1, 1)                     # ISR0's expiring cycle: duty 0, the flag
                    win_i = win_c = 0
                    while not done(e):
                        if e.rd(a['fv_drive'], 1) and (e.rd(F + OFF_HOLD_N, 1) or e.rd(F + OFF_PULSE_N, 1)):
                            c0 = e.cycles
                            e.step()
                            win_i += 1
                            win_c += e.cycles - c0
                        else:
                            e.step()
                    ok, rows, hole = ends_15(e)
                    if win_c > worst[0]:
                        worst = (win_c, win_i, '%s at %08x' % (kind, at))
                    if not ok:
                        fails += 1
                        if not first:
                            first = ('%s: the expiry at %08x (boundary %d): after the pass fv_drive %d, abort %d, ended %d, '
                                     'rows %d %s' % (kind, at, k, e.rd(a['fv_drive'], 1), e.rd(F + OFF_ABORT, 1),
                                                     e.rd(F + OFF_ENDED, 1), rows, 'all HOLE' if hole else 'NOT all HOLE'))
                    restore(e, s)
            if done(e):
                break
            e.step()
        print('  %-6s %5d boundaries, the expiry injected at %d, %d masked, failed %d' % (kind, k, inj, masked, fails))
        tot_k += k; tot_inj += inj; tot_fail += fails; tot_masked += masked
        if first:
            firsts.append(first)
        if inj == 0:
            tot_fail += 1
            firsts.append('%s: no boundary where ISR0 could expire (the check is blind)' % kind)
    print('fv_hold_inject: %d boundaries, the expiry injected at %d, %d masked, %d failed' % (tot_k, tot_inj, tot_masked, tot_fail))
    print('fv_hold_inject: after an injected expiry, ISR0 would see a duty again (fv.hold_n or fv.pulse_n above 0 with '
          'fv_drive 1) for at most %d instructions = %d cycles [sim, no wait states] (%s); one ISR0 cycle to the next is %d: '
          '%s' % (worst[1], worst[0], worst[2] or '-', PWM_CYCLES,
                  'no further ISR0 cycle can apply it' if worst[0] < PWM_CYCLES else 'AN ISR0 CYCLE CAN FALL INSIDE IT'))
    for f in firsts[:3]:
        print('  first: ' + f)
    if expect_fail:
        print('fv_hold_inject: --expect-fail: %s' % ('the mutant FAILS (killed)' if tot_fail else 'the mutant PASSES (survived)'))
        return 0 if tot_fail else 1
    print('fv_hold_inject: %s' % ('FAILED' if tot_fail else 'ALL OK'))
    return 1 if tot_fail else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Halt as x:
        print('fv_hold_inject: the emulator stopped: %s' % x)
        sys.exit(1)
