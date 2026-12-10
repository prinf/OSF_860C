#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_belt_inject.py - M44 in the fixed-vector image (489, 493, now 497): the belt (start_safe_belt) counts no event inside fv's own
stops, shown at the INSTRUCTION level in the image's own code on m0emu (the hub's request of 2026-12-10: fv_race's
"belt events 0 everywhere" also inside fv_exit and X2's idle pass, with SysTick injected between every pair of
instructions).

The cases (each from the image's RAM as loaded; the drive on: ui8_motor_enabled 1, slice U running):
  exit-C      fv_exit(C) called alone, C = 0 ... 14 (fv_drive 1)
  pass-X2     fv_pass with fv_drive 0 (X2: "every pass that does not ask for the drive forces it off")
  pass-abort  fv_pass with fv_drive 1 and the lever pulled in an arm (fv_exit(1) reached from the pass)

At EVERY instruction boundary of the case's call (the boundary before each instruction, and after its return) the
state is copied and, on the copy, SysTick is injected in its most permissive form: start_safe_belt, then the main loop's
marker (start_safe_main = 1, as main.c's first statement), then start_safe_belt again - two ticks with a main-loop pass
between, which is what makes an event. The copy then runs the call to its end, and once more the marker and the belt.
Each copy must end with no belt event (start_safe_n bits 0-7 = 0), slice U stopped and the flag 0. The control: fv_exit
entered with the flag already 0 and U running (the state the order-swap mutant leaves) must FAIL. The real source
mutants (foc_fv.c: the flag written before motor_disable_pwm in fv_exit, and in X2) were built and fail (--expect-fail).
Also counted at every
boundary: the belt's own predicate "the flag 0 and slice U running" (must never hold: the timers stop before the flag
is written 0). A boundary inside a masked section (PRIMASK 1) is skipped and counted - none is expected.

The call graph [code, the image's disassembly]: fv_exit's only reference is a BL in fv_pass, fv_pass's only one a BL in
update_lead_angle, update_lead_angle's only one a BL in SysTick_Handler, and none of the four addresses is stored as a
word (no function pointer). The belt runs in the same SysTick_Handler: so on the real chip SysTick CANNOT interrupt
fv_exit or X2 (a handler does not preempt itself). The injection is a guard against a later move of fv_pass out of
SysTick, not a model of today's timing.

usage: fv_belt_inject.py ELF [--expect-fail]
  --expect-fail   a mutant image: exit 0 only if some case FAILS (the check that the injection can see the gap)
exit 1 on a failure (without --expect-fail).
"""
import os
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from m0emu import Elf, Emu, Halt      # noqa: E402

CCU80_CC80_TCST = 0x50000100 + 0x08    # slice 0 (U): the timer status, bit 0 = running (as start_mask_cycles.py)
CCU80_CC80_TCCLR = 0x50000100 + 0x10   # slice 0's stop / clear (motor_disable_pwm)
SCU_CCUCON = 0x40010000 + 0x30
SP0 = 0x20003F00
NM = '/home/myself/toolchains/arm-gnu-toolchain-15.2.rel1-x86_64-arm-none-eabi/bin/arm-none-eabi-objdump'


class Periph:
    def __init__(self):
        self.running, self.hi = 1, 0

    def read(self, a, n, emu):
        if a == CCU80_CC80_TCST:
            return self.running
        if a == SCU_CCUCON:
            return self.hi
        return 0

    def write(self, a, n, v, emu):
        if a == CCU80_CC80_TCCLR:
            self.running = 0
        elif a == SCU_CCUCON:
            self.hi = 1 if (v & 0x100) else 0


def done(e):
    return (e.r[15] | 1) == Emu.EXC_RETURN or e.r[15] == (Emu.EXC_RETURN & ~1)


def snap(e):
    return (bytes(e.ram), list(e.r), (e.n, e.z, e.c, e.v), e.primask, e.periph.running, e.periph.hi, e.cycles, e.instr)


def restore(e, s):
    e.ram[:] = s[0]
    e.r = list(s[1])
    e.n, e.z, e.c, e.v = s[2]
    e.primask, e.periph.running, e.periph.hi, e.cycles, e.instr = s[3], s[4], s[5], s[6], s[7]


def sub_call(e, addr):
    """an interrupt at this boundary: the handler's call on a stack below the interrupted one; the registers and the
    flags come back as the exception return restores them"""
    regs, flags = list(e.r), (e.n, e.z, e.c, e.v)
    sp = ((regs[13] - 0x80) & ~7)
    e.call(addr, sp, limit=20000)
    e.r, (e.n, e.z, e.c, e.v) = regs, flags


def run_to_end(e, limit=200000):
    n = 0
    while not done(e):
        e.step()
        n += 1
        if n > limit:
            raise Halt('no return after %d instructions' % limit)


class Img:
    def __init__(self, path):
        self.elf = Elf(path)
        s = self.elf.syms
        for need in ('fv_exit', 'fv_pass', 'start_safe_belt', 'start_safe_n', 'start_safe_main', 'ui8_motor_enabled',
                     'fv_drive', 'fv', 'ui8_brake_state'):
            if need not in s:
                raise SystemExit('fv_belt_inject: %s has no symbol %s (not a START_SAFE fixed-vector image?)'
                                 % (os.path.basename(path), need))
        self.a = {k: self.elf.sym(k) for k in ('fv_exit', 'fv_pass', 'start_safe_belt', 'start_safe_n',
                                                'start_safe_main', 'ui8_motor_enabled', 'fv_drive', 'fv',
                                                'ui8_brake_state')}

    def emu(self):
        return Emu(self.elf, Periph())

    def belt_events(self, e):
        return e.rd(self.a['start_safe_n'], 2) & 0xFF


def case(img, name, setup, func, r0=0, want_exit=None):
    """returns (boundaries, masked, predicate hits, failures, first failure text)"""
    a = img.a
    e = img.emu()
    e.wr(a['ui8_motor_enabled'], 1, 1)
    e.wr(a['start_safe_n'], 2, 0)
    e.wr(a['start_safe_main'], 1, 0)
    setup(e, a)
    e.r = [0] * 16
    e.r[0], e.r[13], e.r[14], e.r[15] = r0, SP0, Emu.EXC_RETURN, func & ~1
    # the reference run: the end state, and the call reaches what it must
    ref = snap(e)
    seen_exit = [False]
    n_ref = 0
    while not done(e):
        if e.r[15] == (a['fv_exit'] & ~1):
            seen_exit[0] = True
        e.step()
        n_ref += 1
        if n_ref > 200000:
            raise Halt('%s: no return' % name)
    fails, first = 0, ''
    if e.periph.running or e.rd(a['ui8_motor_enabled'], 1) or e.rd(a['fv_drive'], 1):
        fails += 1
        first = '%s: the reference run ends with U %s, the flag %d, fv_drive %d' % (
            name, 'running' if e.periph.running else 'stopped', e.rd(a['ui8_motor_enabled'], 1), e.rd(a['fv_drive'], 1))
    if want_exit is not None and (not seen_exit[0] or e.rd(a['fv'] + 1, 1) != want_exit):
        fails += 1
        first = first or '%s: fv_exit %s, fv.abort %d (want %d)' % (name, 'reached' if seen_exit[0] else 'never reached',
                                                                    e.rd(a['fv'] + 1, 1), want_exit)
    restore(e, ref)
    k = masked = pred = 0
    while True:
        k += 1
        at = e.r[15]
        if e.primask:
            masked += 1
        else:
            if not e.rd(a['ui8_motor_enabled'], 1) and e.periph.running:
                pred += 1
            s = snap(e)
            sub_call(e, a['start_safe_belt'])
            e.wr(a['start_safe_main'], 1, 1)
            sub_call(e, a['start_safe_belt'])
            run_to_end(e)
            e.wr(a['start_safe_main'], 1, 1)
            sub_call(e, a['start_safe_belt'])
            ev = img.belt_events(e)
            bad = ev or e.periph.running or e.rd(a['ui8_motor_enabled'], 1)
            if bad:
                fails += 1
                if not first:
                    first = '%s: SysTick at %08x (boundary %d): %d belt event(s), U %s, the flag %d at the end' % (
                        name, at, k, ev, 'running' if e.periph.running else 'stopped', e.rd(a['ui8_motor_enabled'], 1))
            restore(e, s)
        if done(e):
            break
        e.step()
    return k, masked, pred, fails, first


def callgraph(path, elf):
    """every reference to the four functions: a BL from the one caller named, and no stored address"""
    want = [('fv_exit', 'fv_pass'), ('fv_pass', 'update_lead_angle'), ('update_lead_angle', 'SysTick_Handler'),
            ('start_safe_belt', 'SysTick_Handler')]
    r = subprocess.run([NM, '-d', path], capture_output=True, text=True)
    if r.returncode != 0:
        raise SystemExit('fv_belt_inject: objdump failed: ' + r.stderr[-500:])
    out, bad = [], 0
    funcs = sorted((v[0] & ~1, v[1], n) for n, v in elf.syms.items() if v[2] == 2 and v[1])
    def owner(addr):
        for lo, sz, n in funcs:
            if lo <= addr < lo + sz:
                return n
        return '?'
    flash = b''.join(d for v, p, d, m in elf.segs if 0x10000000 <= v < 0x10040000)
    for callee, caller in want:
        refs = []
        for ln in r.stdout.splitlines():
            if ('<%s>' % callee) in ln and ':' in ln and not ln.rstrip().endswith('>:'):
                pc = int(ln.split(':')[0].strip(), 16)
                f = ln.split('\t')                      # address:, the bytes, the mnemonic, the operands
                refs.append((pc, f[2].strip() if len(f) > 3 else '?', owner(pc)))
        word = struct.pack('<I', elf.sym(callee) | 1)
        stored = flash.count(word)
        ok = len(refs) >= 1 and all(o == caller and ins.startswith('bl') for _, ins, o in refs) and stored == 0
        if not ok:
            bad += 1
        out.append('  %-17s referenced %d time(s): %s; stored as a word %d time(s)%s' % (
            callee, len(refs), ', '.join('%s at %08x in %s' % (ins, pc, o) for pc, ins, o in refs), stored,
            '' if ok else '   NOT AS EXPECTED (only %s, by BL)' % caller))
    return bad, out


def belt_seen(elf):
    """the belt's static seen: seen.0 in m37's images; on next-base (B1) the seen.N inside linker.ld's .bss.0_tail
    (another file has a static seen too)"""
    if '__bss_tail_start' not in elf.syms:
        return elf.sym('seen.0')
    t0, t1 = elf.sym('__bss_tail_start'), elf.sym('__bss_tail_end')
    c = [v[0] for n, v in elf.syms.items() if n.split('.')[0] == 'seen' and t0 <= v[0] < t1]
    if len(c) != 1:
        raise SystemExit('fv_belt_inject: %d seen symbols in the tail, want 1' % len(c))
    return c[0]


def belt_cost(img):
    """the belt's own cycles per SysTick (m0emu, no wait states), in each of its states: the most it adds to a tick"""
    a, out = img.a, []
    for name, flag, run, seen, mainp in (('the drive on (flag 1)', 1, 1, 0, 0), ('stopped, flag 0', 0, 0, 0, 0),
                                         ('flag 0, U running, 1st tick', 0, 1, 0, 0),
                                         ('flag 0, U running, no main pass', 0, 1, 1, 0),
                                         ('flag 0, U running, the event', 0, 1, 1, 1)):
        e = img.emu()
        e.periph.running = run
        e.wr(a['ui8_motor_enabled'], 1, flag)
        e.wr(belt_seen(img.elf), 1, seen)
        e.wr(a['start_safe_main'], 1, mainp)
        out.append((name, e.call(a['start_safe_belt'], SP0)))
    return out


def main():
    args = [x for x in sys.argv[1:] if not x.startswith('--')]
    expect_fail = '--expect-fail' in sys.argv
    if len(args) != 1:
        print(__doc__)
        return 2
    img = Img(args[0])
    a = img.a
    print('fv_belt_inject: %s - SysTick (the belt, the main-loop marker, the belt) at every instruction boundary'
          % os.path.basename(args[0]))
    gbad, glines = callgraph(args[0], img.elf)
    print('the call graph [code]:')
    for ln in glines:
        print(ln)

    def drive_on(e, a):
        e.wr(a['fv_drive'], 1, 1)
        e.wr(a['fv'], 1, 4)                     # FV_LEVELS: an arm running

    def idle_on(e, a):                          # the bridge on without fv_drive (fv_race's cut (a), the app's race)
        e.wr(a['fv_drive'], 1, 0)
        e.wr(a['fv'], 1, 0)

    def lever(e, a):
        drive_on(e, a)
        e.wr(a['ui8_brake_state'], 1, 1)

    bc = belt_cost(img)
    print('the belt\'s cost per SysTick [sim, no wait state]: ' + '; '.join('%s %d' % x for x in bc)
          + ' cycles - at most %d cycles = %.2f us' % (max(c for _, c in bc), max(c for _, c in bc) / 32.0))
    hold = img.elf.syms.get('fv_hold_exp') is not None          # 493: abort 15 and the pass that takes it

    def hole(e, a):
        drive_on(e, a)
        e.wr(img.elf.sym('fv_hold_exp'), 1, 1)
    cases = [('exit-%d' % c, drive_on, a['fv_exit'], c, None) for c in range(16 if hold else 15)]
    cases += [('pass-X2', idle_on, a['fv_pass'], 0, None), ('pass-abort', lever, a['fv_pass'], 0, 1)]
    if hold:
        cases += [('pass-hole', hole, a['fv_pass'], 0, 15)]
    tot = {'k': 0, 'masked': 0, 'pred': 0, 'fails': 0}
    firsts = []
    for name, setup, fn, r0, want in cases:
        k, masked, pred, fails, first = case(img, name, setup, fn, r0, want)
        print('  %-11s %4d boundaries, %d masked, the predicate (flag 0, U running) at %d, failed %d' % (
            name, k, masked, pred, fails))
        tot['k'] += k; tot['masked'] += masked; tot['pred'] += pred; tot['fails'] += fails
        if first:
            firsts.append(first)
    print('fv_belt_inject: %d boundaries in %d cases, %d masked, the predicate held at %d, %d failed'
          % (tot['k'], len(cases), tot['masked'], tot['pred'], tot['fails']))

    # the control (the check is not blind): fv_exit entered with the flag already 0 and U running - the state the
    # order-swap mutant (the flag written before motor_disable_pwm) leaves at its stop; the injection must find events
    def flag_first(e, a):
        drive_on(e, a)
        e.wr(a['ui8_motor_enabled'], 1, 0)
    ck, _, cpred, cfails, cfirst = case(img, 'control', flag_first, a['fv_exit'], 1, None)
    ctl_ok = cfails > 0 and cpred > 0
    print('  control: the flag 0 before fv_exit\'s stop: %d boundaries, the predicate at %d, failed %d - %s'
          % (ck, cpred, cfails, 'caught' if ctl_ok else 'NOT CAUGHT (the check is blind)'))
    for f in firsts[:3]:
        print('  first: ' + f)
    bad = tot['fails'] or tot['pred'] or tot['masked'] or gbad or not ctl_ok
    if expect_fail:
        print('fv_belt_inject: --expect-fail: %s' % ('the mutant FAILS (killed)' if (tot['fails'] or tot['pred'])
                                                     else 'the mutant PASSES (survived)'))
        return 0 if (tot['fails'] or tot['pred']) else 1
    print('fv_belt_inject: %s' % ('FAILED' if bad else 'ALL OK'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
