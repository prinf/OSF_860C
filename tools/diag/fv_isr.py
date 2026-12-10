#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_isr.py - M46 A1 and the ISR cost: build 457's REAL ISR0 and ISR1 (the built elf, on m0emu.py's Cortex-M0, as
isr_cycles.py runs them) with the fixed-vector test ON, PWM cycle after PWM cycle, the test's inputs written between
cycles as the 1 ms pass writes them - every value, also ones the pass never writes (duty and ceiling up to 0xFFFF).

Checked in every ISR0 run (the expected duty d computed here from fv's fields as the run found them):
  - fv_drive 1: d = min(pulse_n ? pulse_duty : hold_duty, ceiling, 37); diag_isr0_duty == d <= 37;
    the three compare writes are exactly MIDDLE + ((LUT[i] * d) >> 8) with i = (fv.angle >> 8) + 171 / + 0 / + 85
    (LUT = i16_LUT_SINUS read from the elf), in the order U, V, W, on the three slices' CR1S;
    motor_isr.m_angle_for_id == fv.angle (what ISR1's Park and the ring use);
    pulse_n one lower if it was > 0, else unchanged (a pulse ends by itself, counted in ISR0: X6);
  - fv_drive 0: d = (ui16_g_duty_cycle + 0x80) >> 8 (0 in motor_just_starting's run) whatever fv holds, pulse_n not touched, the angle the modulator's.
Scenarios: the wait (hold 0, no pulse: d 0, the three compares MIDDLE); a pulse of N cycles left to end by itself (N
runs at its duty, then the hold, with nothing written in between); a fuzz of every field; the exit (fv_drive 0 with
the duty the app holds at 0, then the app's duty); the base's drive under the test's leftovers.

The cost: ISR0's and ISR1's cycles with the test on and off (the handler's own instructions plus entry and exit,
16 cycles each; flash instructions without the wait states, counted apart), and their sum in us at 32 MHz against
the 39 us bound.

    python3 fv_isr.py 457.elf [--cycles N] [--seed S]        exit 1 on any failure
    python3 fv_isr.py --repo REPO [--variant V]                (make test) the newest 457 elf, newer than its sources
                                                               (--variant reg-rel-fv-m44: 489's)
                                                               and then the check's own controls (below)

The controls: ISR0's fixed-vector code patched in the emulator's RAM (the handler runs from RAM), each patch on its
own - the cap 37 -> 38, the ceiling ignored, the pulse's / hold's duty ignored, the count not decremented: the check
must FAIL on each. The patch sites are found by their instruction pattern in 457's ISR0 (strb pulse_n; ldrh ceiling;
uxth; cmp #37; bls; movs #37; cmp; bls; movs); a rebuild that moves it stops the controls instead of passing them.
"""
import glob
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic                 # noqa: E402
from m0emu import Halt                  # noqa: E402

CAP = 37                                # FV_CAP_COMPILED (foc_fv.h)
MIDDLE = 840                            # MIDDLE_SVM_TABLE: PWM_COUNTER_MAX / 2
BOUND_US = 39.0                         # the hub's ISR sum bound
SOURCES = ['motor.c', 'foc_fv.c', 'foc_fv.h', 'foc_l2.h', 'systick.c', 'Makefile']
# fv_t (foc_fv.h): the fields ISR0 reads, offsets as the ARM compiler lays them out; checked against the header below
OFF = {'state': 0, 'stop': 4, 'token': 8, 'hold_duty': 10, 'pulse_duty': 12, 'ceiling': 14, 'pulse_n': 16, 'angle': 18}
FV_SIZE = 1096
ANGLE_FOR_ID = 14                       # motor_isr.m_angle_for_id (motor.h's layout comment)
TRIP_LEVEL2 = 56                        # motor_isr.m_trip_level2


def check_layout(repo):
    """the offsets above against foc_fv.h, by the toolchain: a moved field stops the check instead of misreading it"""
    import subprocess
    import tempfile
    gcc = '/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/arm-none-eabi-gcc'
    src = '#include <stddef.h>\n#include <stdint.h>\n#include "foc_fv.h"\n'
    src += ''.join('const unsigned off_%s = offsetof(fv_t, %s);\n' % (k, k) for k in OFF)
    src += 'const unsigned size_fv = sizeof(fv_t);\n'
    with tempfile.TemporaryDirectory(dir=os.path.join(repo, 'build')) as d:
        c = os.path.join(d, 'l.c')
        open(c, 'w').write(src)
        asm = subprocess.run([gcc, '-mcpu=cortex-m0', '-mthumb', '-O1', '-DDIAG_BUILD=1', '-DDIAG_FV=1', '-I', repo,
                              '-S', '-o', '-', c], capture_output=True, text=True, check=True).stdout
    got, cur = {}, None
    for ln in asm.splitlines():
        if ln.endswith(':') and not ln.startswith('.'):
            cur = ln[:-1]
        elif cur and ('.word' in ln or '.space' in ln):
            got[cur] = int(ln.split()[-1], 0) if '.word' in ln else 0
            cur = None
    want = {'off_' + k: v for k, v in OFF.items()}
    want['size_fv'] = FV_SIZE
    bad = {k: (v, got.get(k)) for k, v in want.items() if got.get(k) != v}
    if bad:
        raise SystemExit('fv_isr: FAIL: fv_t moved (field: (assumed, compiled)): %s' % bad)


class T:
    def __init__(self, elf):
        self.I = ic.Img(elf)
        I = self.I
        for n in ('fv', 'fv_drive', 'diag_isr0_duty', 'i16_LUT_SINUS', 'motor_isr'):
            if not I.has(n):
                raise SystemExit('fv_isr: FAIL: %s not in %s (not build 457?)' % (n, os.path.basename(elf)))
        if I.elf.syms['fv'][1] != FV_SIZE:
            raise SystemExit('fv_isr: FAIL: fv is %d bytes in the elf, %d in foc_fv.h' % (I.elf.syms['fv'][1], FV_SIZE))
        lut = I.addr('i16_LUT_SINUS')
        self.lut = [self.s16(I.emu.rd(lut + 2 * i, 2)) for i in range(256)]
        exp = [I.r('expected_pattern_table', i, 1) for i in range(8)]
        seq = [1]
        while len(seq) < 6:
            seq.append(exp[seq[-1]])
        self.seq = seq
        I.w('ui8_motor_enabled', 0, 1, 1)
        I.w('motor_just_starting', 0, 1, 1)
        I.w('hall_calib_state', 0, 1, 5)
        I.w('ui16_g_duty_cycle', 0, 2, 0)
        I.w('hall_irq_sample', 0, 4, seq[0] << 16)
        I.w('motor_isr', TRIP_LEVEL2, 4, 1400 * 1400)     # the level at its maximum: the trip never cuts here
        self.k = 0
        self.fails = []
        self.cyc = {('on', 0): [], ('on', 1): [], ('off', 0): [], ('off', 1): []}
        self.cr = None                  # the three CR1S addresses, learnt from the first run at d 0
        self.runs = 0

    @staticmethod
    def s16(v):
        return v - 0x10000 if v & 0x8000 else v

    def fvw(self, f, v):
        n = 1 if f in ('state', 'stop', 'pulse_n') else 2
        self.I.w('fv', OFF[f], n, v)

    def fvr(self, f):
        return self.I.r('fv', OFF[f], 1 if f in ('state', 'stop', 'pulse_n') else 2)

    def fail(self, what):
        if len(self.fails) < 20:
            self.fails.append('cycle %d: %s' % (self.k, what))
        else:
            self.fails.append(None)

    def cycle(self, note=''):
        """one PWM cycle: ISR0, then ISR1; ISR0's duty, compares, angle and count checked"""
        I, k = self.I, self.k
        t0 = k * ic.T_PWM
        if k % 40 == 0:                 # a rotor turning slowly (the test holds it: a front now and then)
            I.w('hall_irq_sample', 0, 4, (int(t0) & 0xFFFF) | (self.seq[(k // 40) % 6] << 16))
            I.w('hall_event_pending', 0, 1, 1)
        if k % 19 == 0:
            I.w('diag_latch', 11, 1, 0)
        th = 2 * math.pi * 3.0 * (t0 + ic.ISR1_AT) / 1e6
        I.p.adc = tuple(int(2048 + 60 * math.cos(th - c * 2 * math.pi / 3)) for c in range(3))
        on = I.r('fv_drive', 0, 1)
        n0, pd, hd, ce, ang = self.fvr('pulse_n'), self.fvr('pulse_duty'), self.fvr('hold_duty'), self.fvr('ceiling'), self.fvr('angle')
        g = I.r('ui16_g_duty_cycle', 0, 2)
        js = I.r('motor_just_starting', 0, 1)      # ISR0's start: the app's duty taken to 0 in this run
        try:
            c0, _, log0 = I.run(0, t0)
            c1, _, _ = I.run(1, t0 + ic.ISR1_AT)
        except Halt as e:
            self.fail('the emulator halted: %s' % e)
            return
        self.runs += 1
        key = 'on' if on else 'off'
        self.cyc[(key, 0)].append(c0 + 32)
        self.cyc[(key, 1)].append(c1 + 32)
        d = I.r('diag_isr0_duty', 0, 1)
        if on:
            want = min(pd if n0 else hd, ce, CAP)
            if d != want or d > CAP:
                self.fail('%s duty %d, want %d (pulse_n %d pulse %d hold %d ceiling %d)' % (note, d, want, n0, pd, hd, ce))
            if self.fvr('pulse_n') != (n0 - 1 if n0 else 0):
                self.fail('%s pulse_n %d -> %d' % (note, n0, self.fvr('pulse_n')))
            if I.r('motor_isr', ANGLE_FOR_ID, 2) != ang:
                self.fail('%s the angle %#x, fv.angle %#x' % (note, I.r('motor_isr', ANGLE_FOR_ID, 2), ang))
            idx = ang >> 8
        else:
            want = 0 if js else ((g + 0x80) >> 8) & 0xFF
            if d != want:
                self.fail('%s (test off) duty %d, want %d from the app\'s %#x' % (note, d, want, g))
            if self.fvr('pulse_n') != n0:
                self.fail('%s (test off) pulse_n %d -> %d' % (note, n0, self.fvr('pulse_n')))
            idx = None
        w32 = [(a, v) for a, n, v in log0 if n == 4 and 0x50000000 <= a < 0x50004000]
        if self.cr is None and on and d == 0:
            self.cr = [a for a, v in w32 if v == MIDDLE][:3]
        if self.cr and len(self.cr) == 3:
            got = [v for a, v in w32 if a in self.cr]
            order = [a for a, v in w32 if a in self.cr]
            if order != self.cr:
                self.fail('%s the compare writes in order %s, want %s' % (note, [hex(a) for a in order], [hex(a) for a in self.cr]))
            elif idx is not None:
                exp = [(MIDDLE + ((self.lut[(idx + o) & 0xFF] * d) >> 8)) & 0xFFFFFFFF for o in (171, 0, 85)]
                if got != exp:
                    self.fail('%s compares %s, want %s (index %d duty %d)' % (note, got, exp, idx, d))
        self.k += 1

    def set_on(self, hold=0, pulse=0, n=0, ceiling=36, angle=0):
        self.fvw('hold_duty', hold); self.fvw('pulse_duty', pulse); self.fvw('ceiling', ceiling); self.fvw('angle', angle)
        self.fvw('pulse_n', n)          # written last, as the pass does
        self.I.w('fv_drive', 0, 1, 1)


# (name, halfword index in PATTERN, new halfword)
PATTERN = [0x7403, 0x89c0, 0xb283, 0x2825, 0xd900, 0x2325, 0x428b, 0xd900, 0x000b]
MUTANTS = [('the cap 37 -> 38', [(3, 0x2826), (5, 0x2326)]),
           ('the ceiling ignored (min(duty, 37))', [(2, 0x2325)]),
           ('the duty ignored (min(ceiling, 37))', [(8, 0x46c0)]),
           ('pulse_n not decremented', [(0, 0x46c0)])]


def patch(t, edits):
    I = t.I
    a0, size = I.elf.syms['CCU80_0_IRQHandler'][:2]
    a0 &= ~1
    hw = [I.emu.rd(a0 + 2 * i, 2) for i in range(size // 2)]
    at = [i for i in range(len(hw) - len(PATTERN) + 1) if hw[i:i + len(PATTERN)] == PATTERN]
    if len(at) != 1:
        raise SystemExit('fv_isr: FAIL: the controls\' pattern found %d times in ISR0 (457 rebuilt? update PATTERN)' % len(at))
    for i, v in edits:
        I.emu.wr(a0 + 2 * (at[0] + i), 2, v)


def main(argv):
    if '--control' in argv:             # internal: one mutant, quietly
        return run(argv[:argv.index('--control')] + argv[argv.index('--control') + 2:], MUTANTS[int(argv[argv.index('--control') + 1])])
    rc = run(argv, None)
    if rc or '--no-controls' in argv:
        return rc
    bad = []
    from concurrent.futures import ProcessPoolExecutor       # one control per core
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    import runbudget
    with ProcessPoolExecutor(runbudget.jobs(len(MUTANTS))) as ex:
        rs = list(ex.map(run, [argv + ['--cycles', '3000']] * len(MUTANTS), MUTANTS, [True] * len(MUTANTS)))
    for (name, _), r in zip(MUTANTS, rs):
        print('  control %-38s %s' % (name, 'caught (FAIL)' if r else 'NOT CAUGHT'))
        if not r:
            bad.append(name)
    if bad:
        print('fv_isr: FAIL: the check misses %s' % ', '.join(bad))
        return 1
    print('fv_isr: the controls: %d of %d caught' % (len(MUTANTS), len(MUTANTS)))
    return 0


def run(argv, mutant, quiet=False):
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, '..', '..'))
    if '--repo' in argv:
        repo = os.path.abspath(argv[argv.index('--repo') + 1])
        rel = os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release')
        v = argv[argv.index('--variant') + 1] if '--variant' in argv else 'reg-rel-fv-m43'     # 457; 489: reg-rel-fv-m44
        f = sorted(glob.glob(os.path.join(rel, 'tsdz8-fw-*_*-%s.elf' % v)))
        if not f:
            print('fv_isr: FAIL: no %s elf (build it first)' % v); return 1
        if os.path.getmtime(f[-1]) < max(os.path.getmtime(os.path.join(repo, s)) for s in SOURCES):
            print('fv_isr: FAIL: %s is older than the sources (build it again)' % os.path.basename(f[-1])); return 1
        elf = f[-1]
    else:
        elf = argv[1]
    cycles = int(argv[len(argv) - 1 - argv[::-1].index('--cycles') + 1]) if '--cycles' in argv else 20000
    rnd = random.Random(int(argv[argv.index('--seed') + 1]) if '--seed' in argv else 457)
    check_layout(repo)
    t = T(elf)
    I = t.I
    if mutant:
        patch(t, mutant[1])
    out = (lambda *a: None) if quiet else print
    out('fv_isr: %s' % os.path.basename(elf))
    # 1. the drive before any test (the app's duty), warm
    I.w('ui16_g_duty_cycle', 0, 2, 20 << 8)
    for _ in range(200):
        t.cycle('warm')
    # 2. the wait: hold 0, no pulse - duty 0, the compares at MIDDLE, at every angle
    I.w('ui16_g_duty_cycle', 0, 2, 0)          # fv_app_duty_held: the app's duty is 0 while the test runs
    for a in range(0, 0x10000, 0x0F01):
        t.set_on(angle=a)
        t.cycle('wait')
    if not t.cr:
        t.fail('the three compare writes at MIDDLE not found')
    # 3. a pulse ends by itself: N cycles at its duty, then the hold - nothing written in between
    for n, pd, hold in ((1, 20, 0), (3, 30, 0), (32, 36, 0), (255, 37, 0), (5, 25, 10)):
        t.set_on(hold=hold, pulse=pd, n=n, ceiling=36, angle=0x5500)
        seen = []
        for _ in range(n + 4):
            t.cycle('pulse %d' % n)
            seen.append(I.r('diag_isr0_duty', 0, 1))
        want = [min(pd, 36)] * n + [hold] * 4
        if seen != want:
            t.fail('pulse of %d at %d: duties %s..., want %s...' % (n, pd, seen[:n + 4][-6:], want[-6:]))
    # 4. the fuzz: every field anywhere (also beyond what the pass writes), now and then a pulse left to run
    for i in range(cycles):
        if i % 7 == 0:
            t.set_on(hold=rnd.choice([0, 0, rnd.randrange(0, 40), rnd.randrange(0, 0x10000)]),
                     pulse=rnd.choice([rnd.randrange(0, 40), rnd.randrange(0, 0x10000)]),
                     n=rnd.choice([0, rnd.randrange(1, 10), rnd.randrange(0, 256)]),
                     ceiling=rnd.choice([rnd.randrange(31, 37), rnd.randrange(0, 0x10000), 0]),
                     angle=rnd.randrange(0, 0x10000))
        t.cycle('fuzz')
    # 5. the exit: fv_drive 0 first (fv_exit), the app's duty held at 0, a pulse still counted in fv: nothing of it acts
    t.set_on(hold=30, pulse=37, n=200, ceiling=36, angle=0x2B00)
    t.cycle('before exit')
    I.w('fv_drive', 0, 1, 0)
    for _ in range(50):
        t.cycle('after exit')
        if I.r('diag_isr0_duty', 0, 1) != 0:
            t.fail('after the exit, duty %d (the app holds 0)' % I.r('diag_isr0_duty', 0, 1))
            break
    # 6. the base's drive under the test's leftovers: the app's duty, any fv contents
    for i in range(2000):
        if i % 11 == 0:
            I.w('ui16_g_duty_cycle', 0, 2, rnd.randrange(0, 0x10000))
            t.fvw('pulse_n', rnd.randrange(0, 256)); t.fvw('hold_duty', rnd.randrange(0, 0x10000))
            t.fvw('pulse_duty', rnd.randrange(0, 0x10000)); t.fvw('ceiling', rnd.randrange(0, 0x10000))
            t.fvw('angle', rnd.randrange(0, 0x10000))
        t.cycle('test off')
    fails = [f for f in t.fails if f]
    more = len(t.fails) - len(fails)
    out('  %d PWM cycles, ISR0 + ISR1 each; the compares on %s' % (t.runs, ', '.join(hex(a) for a in t.cr or [])))
    out('  cycles (with entry and exit, 32; flash wait states not counted: %d flash instructions run)' % I.emu.flash_instr)
    worst = {}
    for key in ('off', 'on'):
        a, b = t.cyc[(key, 0)], t.cyc[(key, 1)]
        worst[key] = max(a) + max(b)
        out('    test %-3s  ISR0 mean %6.1f max %4d   ISR1 mean %6.1f max %4d   the maxima summed %4d = %.2f us'
              % (key, sum(a) / len(a), max(a), sum(b) / len(b), max(b), worst[key], worst[key] / 32.0))
    out('    test on - off, the maxima: ISR0 %+d, ISR1 %+d' % (max(t.cyc[('on', 0)]) - max(t.cyc[('off', 0)]),
                                                                 max(t.cyc[('on', 1)]) - max(t.cyc[('off', 1)])))
    if worst['on'] / 32.0 > BOUND_US:
        fails.append('the sum %.2f us > %.0f us' % (worst['on'] / 32.0, BOUND_US))
    for f in fails:
        out('  FAIL ' + f)
    if more:
        out('  ... and %d more' % more)
    if fails:
        out('fv_isr: FAIL (%d)' % (len(fails) + more))
        return 1
    out('fv_isr: OK - the duty min(pulse or hold, ceiling, 37) and its compares in every run with the test on, the '
          'app\'s with it off, a pulse ends by itself, the sum %.2f us <= %.0f' % (worst['on'] / 32.0, BOUND_US))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
