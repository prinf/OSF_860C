#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""standstill_c1.py - next-base C1 (E2) on the built images: diag_standstill() also asks that slice U's timer is stopped
(the drive off as M44's zero learning reads it), in the START_SAFE images only. Runs the COMPILED diag_standstill and
diag_auto_due of each image on m0emu (m0emu.py), with slice U's TCST (0x50000108, bit 0 = running) from the case.

  standstill_c1.py ELF:new|old ...     new = C1 expected (the timer counts), old = the timer ignored (a control)

1. The truth table: the flag x the timer x erps x the wheel speed (16 cases each).
2. The automatic save at a stop (the main loop's pass every 25 ms; diag_auto_due re-asked every pass, as diag.c:1357):
   A an ordinary stop (the flag 0 and the timer stopped in one pass, ebike_app.c:799; erps 0 later, the wheel later):
     due at the same pass with and without C1;
   B the timer still running with the flag 0 for 400 ms after the wheel's 0: due 400 ms later under C1 (the main
     loop re-asks; no rider), unchanged in a control;
   C the timer running with the flag 0 throughout: never due under C1.
A save is refused through its `still` argument, which every save path takes from diag_standstill() [diag.c:995,
:1198-:1217]: a 0 here is a page refused (the save harnesses' moving cases).
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m0emu

TCST = 0x50000108
STILL_MS, PASS_MS = 5000, 25


class Periph:
    def __init__(self):
        self.running = 0

    def read(self, a, n, emu):
        return self.running if a == TCST else 0

    def write(self, a, n, v, emu):
        pass


def check(path, c1):
    elf = m0emu.Elf(path)
    p = Periph()
    e = m0emu.Emu(elf, p)
    sp = 0x20003E00
    en, erps, wheel = elf.sym('ui8_motor_enabled'), elf.sym('ui16_motor_speed_erps'), elf.sym('ui16_wheel_speed_x10')
    fail = 0

    def still(f, t, r, w):
        e.wr(en, 1, f); e.wr(erps, 2, r); e.wr(wheel, 2, w); p.running = t
        e.call(elf.sym('diag_standstill'), sp)
        return e.r[0] & 0xFF

    for f in (0, 1):
        for t in (0, 1):
            for r in (0, 5):
                for w in (0, 3):
                    want = int(f == 0 and r == 0 and w == 0 and (t == 0 or not c1))
                    got = still(f, t, r, w)
                    if got != want:
                        print('  FAIL truth: flag %d timer %d erps %d wheel %d: %d, want %d' % (f, t, r, w, got, want))
                        fail += 1
    a = elf.sym('diag_auto')

    def run(script, end_ms=12000):
        """script(ms) -> (flag, timer, erps, wheel); returns the ms of the first due pass, or None"""
        for i in range(12):
            e.wr(a + i, 1, 0)
        for ms in range(0, end_ms, PASS_MS):
            s = still(*script(ms))
            e.call(elf.sym('diag_auto_due'), sp, {0: a, 1: ms, 2: s, 3: 100000})
            if e.r[0] & 0xFF:
                return ms
        return None

    def stop(ms, t_run_until=None, always=False):
        flag = 1 if ms < 1000 else 0
        timer = 1 if (ms < 1000 or always or (t_run_until is not None and ms < t_run_until)) else 0
        return flag, timer, (5 if ms < 1200 else 0), (3 if ms < 1500 else 0)

    a_due = run(lambda ms: stop(ms))
    b_due = run(lambda ms: stop(ms, t_run_until=1900))
    c_due = run(lambda ms: stop(ms, always=True))
    want_a = 1500 + STILL_MS
    want_b = (1900 + STILL_MS) if c1 else want_a
    want_c = None if c1 else want_a
    for name, got, want in (('A ordinary stop', a_due, want_a), ('B timer +400 ms', b_due, want_b),
                            ('C timer never stops', c_due, want_c)):
        ok = got == want
        print('  %-22s due at %s ms (want %s) %s' % (name, got, want, 'OK' if ok else 'FAIL'))
        fail += 0 if ok else 1
    return fail


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    bad = 0
    for arg in sys.argv[1:]:
        path, kind = arg.rsplit(':', 1)
        print('%s (%s)' % (os.path.basename(path), 'C1' if kind == 'new' else 'control: the timer ignored'))
        bad += check(path, kind == 'new')
    print('standstill_c1: %s' % ('ALL OK' if not bad else '%d FAILED' % bad))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
