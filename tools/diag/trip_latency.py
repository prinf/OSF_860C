#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""trip_latency.py - the loop image's protections against the base's (565: the hub's ruling of 2026-12-13 02:52, as
corrected at 03:53 on the true 553: diag_latch is filled BEFORE the phase trip and the Idc stop, in 553's place).

THE BASE RUNS AS IT RUNS: 553's latch was filled once at boot and is never released, so 553 does not fill it in the
measured cycle. (Until 2026-12-13 03:53 this tool wrote WANTED into every image with a diag_latch, 553 included: the
baseline filled the latch too, 24 cycles 553 never spends, and the stops looked 24 cycles earlier than they are.)
The bounds the hub accepted, B (the loop image) against A (553):
  on a fill cycle (B's latch WANTED: B fills it in that cycle; once a ms): the trip at most 1 cycle later, the Idc stop
                 at most 13 cycles later;
  on an ordinary cycle (B's latch FULL, nothing filled): both no later than A's.

  the trip       the level written 0 and the last cycle above it set to this one's tick (motor_isr.m_trip_level2,
                 m_trip_tick: motor.h 56 / 60), the drive on: the second cycle above, ISR1 cuts the PWM
  the Idc stop   the battery current reading at 4095 (over IDC_FAST_TRIP), the trip not forced
each measured as the cycles from ISR1's entry to its first slice stop (a CCU8 slice's TCCLR write, StopClearTimer),
after 20 ordinary cycles, the phase readings 2400 / 1900 / 1800; each measure must find its stop.
CONTROLS: (1) the images swapped must fail; (2) --mutant: the loop image rebuilt in a copy of the tree with 8 NOPs (8
cycles) before the trip's test (the reviewer's L15 fault, which passed the first form of this tool) must fail.

usage: python3 -I trip_latency.py BASE.elf LOOP.elf [--mutant]        exit 1 on any failure
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import isr_cycles as ic             # noqa: E402

TRIP_LEVEL2, TRIP_TICK = 56, 60     # motor.h: motor_isr.m_trip_level2 / m_trip_tick
TCCLR = 0x10                        # CCU8_CC8_TypeDef.TCCLR; slices CC80..CC83 at 0x50000100 + 0x100 k


BOUND = {('fill', 'trip'): 1, ('fill', 'Idc stop'): 13, ('ordinary', 'trip'): 0, ('ordinary', 'Idc stop'): 0}


def latency(path, what, fill):
    I = ic.Img(path)
    I.w('ui8_motor_enabled', 0, 1, 1)
    I.w('hall_calib_state', 0, 1, 5)
    I.w('ui16_g_duty_cycle', 0, 2, 160 << 8)
    I.p.adc = (2400, 1900, 1800)
    for k in range(20):
        I.run(0, k * ic.T_PWM)
        I.run(1, k * ic.T_PWM + ic.ISR1_AT)
    I.w('ui8_motor_enabled', 0, 1, 1)
    before = I.r('diag_latch', 11, 1) if I.has('diag_latch') else None
    if fill:
        I.w('diag_latch', 11, 1, 0)                     # WANTED: this ISR1 fills it (the loop image only)
    elif I.has('diag_latch') and I.r('diag_latch', 11, 1) != 1:
        raise SystemExit('trip_latency: %s: the latch is not FULL after 20 cycles: not the image as it runs' % path)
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
    # as asked: a fill cycle filled the latch (WANTED -> FULL); an ordinary one had it FULL already (nothing to fill)
    as_asked = (I.r('diag_latch', 11, 1) == 1) if fill else (before == 1)
    return (st[0] if st else None), as_asked


def compare(a, b, quiet=False):
    """A as it runs (never forced); B on a fill cycle and on an ordinary one"""
    bad = []
    for cyc in ('fill', 'ordinary'):
        for what in ('trip', 'Idc stop'):
            (la, _), (lb, fb) = latency(a, what, False), latency(b, what, cyc == 'fill')
            lim = BOUND[(cyc, what)]
            ok = la is not None and lb is not None and lb - la <= lim and fb
            if not ok:
                bad.append('%s, %s cycle: A %s, B %s (B at most %d later; the cycle as asked: %s)' % (what, cyc, la, lb, lim, fb))
            if not quiet:
                print('trip_latency: %-9s %-8s cycle: 553 %s, the loop image %s cycles from ISR1\'s entry to the slice stop '
                      '(%+d; at most %+d)%s' % (what, cyc, la, lb, (lb - la) if la and lb else 0, lim, '' if ok else '  <- FAIL'))
    return bad


def mutant_elf(loop):
    """the loop image rebuilt in a copy of the tree (git ls-files) with 8 NOPs before the trip's test"""
    import glob
    import shutil
    import subprocess
    import tempfile
    repo = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
    d = tempfile.mkdtemp(dir=os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate'), prefix='trip_latency_mut_')
    for f in subprocess.run(['git', '-C', repo, 'ls-files'], capture_output=True, text=True, check=True).stdout.splitlines():
        os.makedirs(os.path.dirname(os.path.join(d, f)), exist_ok=True)
        shutil.copy2(os.path.join(repo, f), os.path.join(d, f))
    p = os.path.join(d, 'motor.c')
    src = open(p).read()
    old = '    uint32_t ui32_trip_level2 = motor_isr.m_trip_level2;\n'
    if src.count(old) != 1:
        raise SystemExit('trip_latency: FAIL: motor.c does not hold the trip\'s level read once')
    open(p, 'w').write(src.replace(old, '    __asm volatile ("nop\\n nop\\n nop\\n nop\\n nop\\n nop\\n nop\\n nop");   // MUTANT: 8 cycles\n' + old))
    r = subprocess.run(['bash', os.path.join(d, 'tools/images.sh'), 'mut', '--cache', '1', '--jobs', '1', '--specs',
                        'reg-rel-tqrec::1:1:1'], cwd=d, capture_output=True, text=True)
    e = glob.glob(os.path.join(d, 'build/images/mut.keep/*-reg-rel-tqrec-m44-loop.elf'))
    if len(e) != 1:
        raise SystemExit('trip_latency: FAIL: the mutant did not build (%s): %s' % (d, (r.stdout + r.stderr)[-400:]))
    return e[0]


def main(argv):
    if len(argv) not in (3, 4) or argv[3:] not in ([], ['--mutant']):
        print(__doc__)
        return 2
    base, loop = argv[1:3]
    bad = compare(base, loop)
    ctl = compare(loop, base, quiet=True)
    print('trip_latency: CONTROL (the images swapped): %s' % ('; '.join(ctl) + ', as it must' if ctl else
                                                             'NO FAILURE  <- FAIL: the check cannot see a later stop'))
    if not ctl:
        bad.append('the control')
    if argv[3:] == ['--mutant']:
        m = compare(base, mutant_elf(loop), quiet=True)
        print('trip_latency: CONTROL (8 NOPs before the trip\'s test, the review\'s L15): %s' % (
            '; '.join(m[:2]) + ', as it must' if m else 'NO FAILURE  <- FAIL: the check cannot see 8 cycles'))
        if not m:
            bad.append('the mutant control')
    print('trip_latency: %s' % ('FAIL: ' + '; '.join(bad) if bad else
                                'ALL OK - against 553 as it runs: on a fill cycle the trip at most 1 cycle and the Idc stop at '
                                'most 13 later, on every other cycle both no later'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
