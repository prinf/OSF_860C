#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""trip_latency.py - the loop image's protections against the base's, on a latch-fill cycle (565: the hub's ruling of
2026-12-13 02:52: diag_latch is filled BEFORE the phase trip and the Idc stop, in 553's place; what "protections
first" protects is their latency, so the loop image's may be no later than the base's):

  the trip       the level written 0 and the last cycle above it set to this one's tick (motor_isr.m_trip_level2,
                 m_trip_tick: motor.h 56 / 60), the drive on: the second cycle above, ISR1 cuts the PWM
  the Idc stop   the battery current reading at 4095 (over IDC_FAST_TRIP), the trip not forced
each measured as the cycles from ISR1's entry to its first slice stop (a CCU8 slice's TCCLR write, StopClearTimer), on
a cycle in which diag_latch is WANTED (the image fills it in this cycle: its dearest), after 20 ordinary cycles, the
phase readings 2400 / 1900 / 1800. Both latencies of B (the loop image) must be no greater than A's (the base, 553).
CONTROL: the same measure with the images swapped (A the loop image) must fail - the check can see a later stop; and
each measure must find its stop (a forced case that does not cut fails).

usage: python3 -I trip_latency.py BASE.elf LOOP.elf        exit 1 on any failure
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import isr_cycles as ic             # noqa: E402

TRIP_LEVEL2, TRIP_TICK = 56, 60     # motor.h: motor_isr.m_trip_level2 / m_trip_tick
TCCLR = 0x10                        # CCU8_CC8_TypeDef.TCCLR; slices CC80..CC83 at 0x50000100 + 0x100 k


def latency(path, what):
    I = ic.Img(path)
    I.w('ui8_motor_enabled', 0, 1, 1)
    I.w('hall_calib_state', 0, 1, 5)
    I.w('ui16_g_duty_cycle', 0, 2, 160 << 8)
    I.p.adc = (2400, 1900, 1800)
    for k in range(20):
        I.run(0, k * ic.T_PWM)
        I.run(1, k * ic.T_PWM + ic.ISR1_AT)
    I.w('ui8_motor_enabled', 0, 1, 1)
    if I.has('diag_latch'):
        I.w('diag_latch', 11, 1, 0)                     # WANTED: this ISR1 fills it
    if what == 'trip':
        I.w('motor_isr', TRIP_LEVEL2, 4, 0)
        I.w('motor_isr', TRIP_TICK, 4, I.r('ui32_pwm_ticks', 0, 4))
    else:
        I.p.idc = 4095
    stamps, w0 = [], I.p.write

    def write(a, n, v, emu):
        stamps.append((emu.cycles, a))
        return w0(a, n, v, emu)
    I.p.write = write
    c0 = I.emu.cycles
    I.run(1, 20 * ic.T_PWM + ic.ISR1_AT)
    st = [c - c0 for c, a in stamps if 0x50000100 <= a < 0x50000500 and (a & 0xFF) == TCCLR]
    filled = I.r('diag_latch', 11, 1) == 1 if I.has('diag_latch') else None
    return (st[0] if st else None), filled


def compare(a, b, quiet=False):
    bad = []
    for what in ('trip', 'Idc stop'):
        (la, fa), (lb, fb) = latency(a, what), latency(b, what)
        if la is None or lb is None:
            bad.append('%s: no stop found (A %s, B %s)' % (what, la, lb))
        elif lb > la:
            bad.append('%s: B %d cycles, later than A\'s %d' % (what, lb, la))
        if fb is False:
            bad.append('%s: B\'s latch not filled in the measured cycle' % what)
        if not quiet:
            print('trip_latency: %-9s A %s, B %s cycles from ISR1\'s entry to the slice stop (B\'s latch filled: %s)%s'
                  % (what, la, lb, fb, '' if (la and lb and lb <= la) else '  <- FAIL'))
    return bad


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    base, loop = argv[1:]
    bad = compare(base, loop)
    ctl = compare(loop, base, quiet=True)
    print('trip_latency: CONTROL (the images swapped): %s' % ('; '.join(ctl) + ', as it must' if ctl else
                                                             'NO FAILURE  <- FAIL: the check cannot see a later stop'))
    if not ctl:
        bad.append('the control')
    print('trip_latency: %s' % ('FAIL: ' + '; '.join(bad) if bad else
                                'ALL OK - on a fill cycle the loop image\'s trip and Idc stop cut the PWM no later than the base\'s'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
