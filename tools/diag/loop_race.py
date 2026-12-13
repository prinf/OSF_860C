#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""loop_race.py - L1 (the hub's rulings of 2026-12-12 14:13): the loop image's shadow pass (loop_pass, SysTick) against
the PWM handlers that cut into it, on m0emu.py, the built elf.

  1. STANDING: no PWM handler writes a CORDIC register (STATC, CON, CORDX/Y/Z: 0x40030040-0x40030050), over 600
     cycles with hall events (ISR0 divides at each). CONTROL: the same count over loop_pass gives its 5. The pass's vectoring is unmasked because it has no other user; a
     CORDIC brought back into a handler fails here by name.
  2. THE RACE: ISR0 (a hall event, the next pattern in sequence: the PLL's division, with no critical section) and ISR1
     injected, each alone, at every instruction boundary of loop_pass where the interrupts are not masked (PRIMASK as
     XMCLib's critical sections set it: m0emu's primask_msr). At each:
       - the pass's results (loop_acc, the last Iq, the vector's length, the sum check) equal those of the pass run
         alone, or of the handler run first and the pass after it (a handler may change what the pass reads before it
         reads it: the PLL's speed);
       - the handler's own writes (its peripheral writes and the RAM it changes) equal those of the handler run alone
         from the same RAM with the MATH block idle (the pass has touched nothing of it then).
  3. CONTROL: ISR0 injected inside the pass's divide (XMCLib's __aeabi_idiv), between the DVS write and the QUOT read,
     the mask IGNORED: ISR0's own division overwrites the quotient, so the pass's results must come out wrong. If they
     do not, the test cannot see a race, and it fails.

The divider is modelled as the emulator's other tools have it (a result at the DVS write; here signed or unsigned by
DIVCON.USIGN), the CORDIC as the manual has it (7.3 / 7.4: busy for 62 kernel clocks = 31 MCLK; while busy a start or a
CON write has no effect; a result read while busy waits): DIV and CORDIC are independent units with their own registers
(manual 7.4, p. 7-22), coupled only by result chaining (GLBCON, 0 in this firmware).

    loop_race.py LOOP.elf          exit 1 on any failure
"""
import math
import os
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic                         # noqa: E402
import loop_set as LS                           # noqa: E402  (561: loop_isr; 565: diag_latch, M4)
from m0emu import Emu, Halt                     # noqa: E402

MATH = 0x40030000
CORDIC_W = range(MATH + 0x40, MATH + 0x54)      # STATC, CON, CORDX, CORDY, CORDZ
SYST_VAL, SYST_LOAD = 0xE000E018, 0xE000E014
STACK = 0x20003000                              # the pass's stack (any RAM the image does not use at these addresses)


def s32(x):
    x &= 0xFFFFFFFF
    return x - (1 << 32) if x >> 31 else x


class Periph(ic.Periph):
    """isr_cycles' world plus the SysTick timer and the MATH block as the manual has it"""
    def __init__(self):
        super().__init__()
        self.cord_busy_until = -1

    def read(self, a, n, emu):
        if a == SYST_VAL:
            return 31999 - (emu.cycles % 32000)
        if a == SYST_LOAD:
            return 31999
        if a in (MATH + 0x54, MATH + 0x58, MATH + 0x5C) and emu.cycles < self.cord_busy_until:
            emu.cycles = self.cord_busy_until           # a result read while busy: the bus waits (manual 7.4)
        return super().read(a, n, emu)

    def write(self, a, n, v, emu):
        busy = emu.cycles < self.cord_busy_until
        if a in (MATH + 0x44, MATH + 0x48) and busy:    # CON, or a start (CORDX, ST_MODE 0) while busy: no effect
            self.log.append((a, n, v))
            return
        if a == MATH + 0x48:
            self.log.append((a, n, v))
            self.mem[a] = v
            con = self.mem.get(MATH + 0x44, 0)
            x, y, z = s32(v), s32(self.mem.get(MATH + 0x4C, 0)), s32(self.mem.get(MATH + 0x50, 0))
            k = 1.6467602581 / (1 << ((con >> 6) & 3))           # the gain over MPS
            if con & 0x8:                                       # rotation
                t = z / 2147483648.0 * math.pi
                xr, yr, zr = k * (x * math.cos(t) - y * math.sin(t)), k * (y * math.cos(t) + x * math.sin(t)), 0
            else:                                               # vectoring
                xr, yr, zr = k * math.hypot(x, y), 0, z + math.atan2(y, x) / math.pi * 2147483648.0
            for off, r in ((0x54, xr), (0x58, yr), (0x5C, zr)):
                self.mem[MATH + off] = int(max(-2 ** 31, min(2 ** 31 - 1, r))) & 0xFFFFFF00
            self.cord_busy_until = emu.cycles + 31
            return
        if a == MATH + 0x24:                                    # DVS: signed or unsigned by DIVCON.USIGN (bit 2)
            self.log.append((a, n, v))
            self.mem[a] = v
            dvd = self.mem.get(MATH + 0x20, 0)
            if self.mem.get(MATH + 0x34, 0) & 4:
                q = (dvd // v) & 0xFFFFFFFF if v else 0xFFFFFFFF
            else:
                q = (ic.sdiv(dvd, v)[0] & 0xFFFFFFFF) if v else 0xFFFFFFFF
            self.mem[MATH + 0x28] = q
            return
        super().write(a, n, v, emu)


def snap(e):
    return (bytes(e.ram), list(e.r), (e.n, e.z, e.c, e.v), e.primask, e.cycles, e.instr,
            dict(e.periph.mem), e.periph.cord_busy_until)


def restore(e, s):
    e.ram[:] = s[0]
    e.r = list(s[1])
    e.n, e.z, e.c, e.v = s[2]
    e.primask, e.cycles, e.instr = s[3], s[4], s[5]
    e.periph.mem = dict(s[6])
    e.periph.cord_busy_until = s[7]


def done(e):
    return (e.r[15] | 1) == Emu.EXC_RETURN or e.r[15] == (Emu.EXC_RETURN & ~1)


class Rig:
    def __init__(self, path):
        self.I = ic.Img(path)
        I = self.I
        for need in ('loop_pass', 'loop_boot', 'loop_isr', 'loop_acc', 'loop_iq_last', 'loop_vlen', 'loop_vbus_mv',
                     'hall_irq_sample', 'hall_event_pending', 'expected_pattern_table', '__aeabi_idiv'):
            if need not in I.elf.syms:
                raise SystemExit('loop_race: FAIL: %s has no symbol %s (not the loop image?)' % (os.path.basename(path), need))
        I.p = Periph()
        I.emu.periph = I.p
        I.emu.primask_msr = True
        e = I.emu
        exp = [I.r('expected_pattern_table', i, 1) for i in range(8)]
        self.seq = [1]
        while len(self.seq) < 6:
            self.seq.append(exp[self.seq[-1]])
        I.w('ui8_motor_enabled', 0, 1, 1); I.w('hall_calib_state', 0, 1, 5); I.w('ui16_g_duty_cycle', 0, 2, 160 << 8)
        e.call(I.elf.sym('loop_boot'), STACK, limit=200000)
        # a turning rotor: ISR0 / ISR1 for 300 cycles, a front every 13 cycles (about 210 erps), the readings a sine
        self.k, self.front = 0, 0
        for _ in range(300):
            self.cycle()
        self.ram_skip = self.skips()

    def skips(self):
        """RAM bytes that hold a handler's own duration (irq0_max / irq1_max and their marks): they follow the clock"""
        I, out = self.I, set()
        for name in ('irq0_max',):
            if name in I.elf.syms:
                a, sz = I.elf.syms[name][0], I.elf.syms[name][1]
                out.update(range(a - 0x20000000, a - 0x20000000 + sz))
        off = ic.irq1_max_offset(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
        a = I.addr('motor_isr') + off - 0x20000000
        out.update(range(a, a + 2))
        return out

    def adc(self, t_us):
        th = 2 * math.pi * 210 * t_us / 1e6
        self.I.p.adc = tuple(int(2048 + 1200 * math.cos(th - c * 2 * math.pi / 3)) for c in range(3))

    def arm_front(self):
        """the next hall front, in sequence, for the next ISR0 (it divides then)"""
        I = self.I
        self.front += 1
        I.w('hall_irq_sample', 0, 4, (int(self.k * ic.T_PWM) & 0xFFFF) | (self.seq[self.front % 6] << 16))
        I.w('hall_event_pending', 0, 1, 1)

    def cycle(self):
        I = self.I
        t0 = self.k * ic.T_PWM
        if self.k % 13 == 0:
            self.arm_front()
        self.adc(t0 + ic.ISR1_AT)
        I.run(0, t0)
        I.run(1, t0 + ic.ISR1_AT)
        self.k += 1

    def handler(self, which):
        """the handler on a stack below the interrupted one; registers and flags back as the exception return does"""
        e = self.I.emu
        regs, flags, pm = list(e.r), (e.n, e.z, e.c, e.v), e.primask
        self.I.p.log = []
        self.I.p.t0_us = self.k * ic.T_PWM + (ic.ISR1_AT if which else 0)
        self.I.p.c0 = e.cycles
        e.call(self.I.isr0 if which == 0 else self.I.isr1, ((regs[13] - 0x80) & ~7), limit=20000)
        e.r, (e.n, e.z, e.c, e.v), e.primask = regs, flags, pm
        return list(self.I.p.log)

    def outputs(self):
        I = self.I
        return (bytes(I.emu.ram[I.addr('loop_acc') - 0x20000000:][:32]), I.r('loop_iq_last', 0, 4), I.r('loop_vlen', 0, 4),
                I.r('loop_isr', 16, 4), I.r('loop_isr', 13, 1))

    def start_pass(self):
        e = self.I.emu
        e.r = [0] * 16
        e.r[13], e.r[14], e.r[15] = STACK, Emu.EXC_RETURN, self.I.elf.sym('loop_pass') & ~1
        e.primask = 0

    def run_to_end(self, limit=20000):
        e, n = self.I.emu, 0
        while not done(e):
            e.step()
            n += 1
            if n > limit:
                raise Halt('loop_pass: no return')

    def handler_effect(self, which, s):
        """the handler run alone from state s with the MATH block idle: (its writes, the RAM after it)"""
        e = self.I.emu
        restore(e, s)
        e.periph.cord_busy_until = -1
        w = self.handler(which)
        return w, bytes(e.ram)

    def ram_diff(self, a, b):
        return [i for i in range(len(a)) if a[i] != b[i] and i not in self.ram_skip and i < STACK - 0x20000000 - 0x400]


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    R = Rig(argv[1])
    I, e = R.I, R.I.emu
    bad = []
    # 1. no handler writes a CORDIC register
    cw, divs = 0, 0
    for _ in range(600):
        I.p.log = []
        t0 = R.k * ic.T_PWM
        if R.k % 13 == 0:
            R.arm_front()
        R.adc(t0 + ic.ISR1_AT)
        for which, t in ((0, t0), (1, t0 + ic.ISR1_AT)):
            _, _, log = I.run(which, t)
            cw += sum(1 for a, n, v in log if a in CORDIC_W)
            divs += sum(1 for a, n, v in log if a == MATH + 0x24)
        R.k += 1
    print('loop_race: 1. 600 PWM cycles, %d hall fronts: the handlers wrote %d CORDIC registers%s; ISR0 divided %d times'
          % (600 // 13, cw, '' if not cw else '  <- FAIL', divs))
    if cw:
        bad.append('a handler writes the CORDIC')
    if divs < 20:
        bad.append('ISR0 divided %d times: the fronts did not reach the PLL, the race below would not see the divider' % divs)
    # 2. the race. A set as ISR1 stores it, the bus, and the next ISR0 with a hall front (it divides)
    box = LS.mailbox(I)
    print('loop_race: the set is taken from %s' % box)
    LS.put_set(I, 3000, -1000, -1904, 12345, 1000, 230)
    if box == 'loop_isr':
        I.w('loop_isr', 12, 1, 0x20)        # ISR1's count: no store of its own in the injected cycle (565: the latch is FULL)
    I.w('loop_vbus_mv', 0, 4, 48000)
    R.adc(R.k * ic.T_PWM + ic.ISR1_AT)
    R.start_pass()
    s0 = snap(e)
    I.p.log = []
    R.run_to_end()
    alone = R.outputs()
    own = sum(1 for a, _, _ in I.p.log if a in CORDIC_W)
    print('loop_race: 1. CONTROL: the same count over loop_pass itself: %d CORDIC writes%s'
          % (own, ' (STATC, CON, CORDZ, CORDY, CORDX), as it must' if own == 5 else '  <- FAIL: check 1 cannot see a CORDIC write'))
    if own != 5:
        bad.append('check 1\'s control')
    res = {}
    for which in (0, 1):
        restore(e, s0)
        if which == 0:
            R.arm_front()
        w_first = R.handler(which)
        R.run_to_end()
        first = R.outputs()
        restore(e, s0)
        if which == 0:
            R.arm_front()
        s1 = snap(e)
        n = masked = fails = 0
        text = ''
        divided = sum(1 for a, _, _ in w_first if a == MATH + 0x24)
        while not done(e):
            if e.primask:
                masked += 1
            else:
                n += 1
                s = snap(e)
                w_alone, ram_alone = R.handler_effect(which, s)
                restore(e, s)
                w = R.handler(which)
                ram_after = bytes(e.ram)
                R.run_to_end()
                out = R.outputs()
                ok_pass = out in (alone, first)
                ok_h = (w == w_alone) and not R.ram_diff(ram_after, ram_alone)
                if not (ok_pass and ok_h):
                    fails += 1
                    text = text or 'at pc %08x: the pass %s, the handler %s' % (
                        s[1][15], 'right' if ok_pass else 'WRONG %s (alone %s, handler first %s)' % (out[1:], alone[1:], first[1:]),
                        'right' if ok_h else 'WRONG (writes %s, RAM bytes %s)' % (w == w_alone, R.ram_diff(ram_after, ram_alone)[:6]))
                restore(e, s)
            e.step()
        res[which] = (n, masked, fails)
        print('loop_race: 2. ISR%d%s at each of %d unmasked boundaries of loop_pass (%d masked, in the divide): %s'
              % (which, ' (a hall front: it divides, %d DVS write)' % divided if which == 0 else '', n, masked,
                 'both results right at every one' if not fails else '%d WRONG, first %s  <- FAIL' % (fails, text)))
        if fails:
            bad.append('ISR%d race' % which)
        if n < 100:
            bad.append('ISR%d: only %d boundaries: the pass did not run' % (which, n))
        if which == 0 and not divided:
            bad.append('ISR0 did not divide in the race: the race cannot reach the divider')
    if not res[0][1]:
        bad.append('no masked boundary: the pass made no divide, the control below cannot run')
    # 4. the handshake: ISR1 due to store at each unmasked boundary (561: count 0x1F; 565: every cycle while the latch is
    # WANTED). Ready at the pass's start (561 due 1, 565 FULL): ISR1 stores only after the release, so every result is
    # right and ISR1 stores at some boundaries. CONTROL: not ready at the start (as a pass that released before its
    # copy): some boundary tears the set
    def walk(due0):
        restore(e, s0)
        if box == 'loop_isr':
            I.w('loop_isr', 12, 1, 0x1F)
        (LS.ready if due0 else LS.take)(I)
        sa = snap(e)
        R.run_to_end()
        al = R.outputs()
        restore(e, sa)
        R.handler(1)
        R.run_to_end()
        fi = R.outputs()
        restore(e, sa)
        n = stored = wrong = 0
        while not done(e):
            if not e.primask:
                s = snap(e)
                n += 1
                was = bytes(e.ram[I.addr(box) - 0x20000000:][:11])
                R.handler(1)
                stored += bytes(e.ram[I.addr(box) - 0x20000000:][:11]) != was
                R.run_to_end()
                wrong += R.outputs() not in (al, fi)
                restore(e, s)
            e.step()
        return n, stored, wrong
    n4, st4, w4 = walk(1)
    print('loop_race: 4. ISR1 due to store at each of %d unmasked boundaries, ready at the start: it stored at %d, %s'
          % (n4, st4, 'every result right' if not w4 else '%d WRONG  <- FAIL' % w4))
    if w4 or not st4 or n4 < 100:
        bad.append('the handshake (%d boundaries, %d stores, %d wrong)' % (n4, st4, w4))
    n4c, st4c, w4c = walk(0)
    print('loop_race: 4. CONTROL: not ready at the start (the release before the copy): %d of %d boundaries WRONG%s'
          % (w4c, n4c, ', as they must be' if w4c else '  <- FAIL: the test cannot see a torn set'))
    if not w4c:
        bad.append('check 4\'s control')
    # 5. loop_publish's means at about 60 V: a voltage's mean of 33,000 mV saturates (no wrap into a negative); a mean
    # under the limit (32,000) and a current pass as they are
    restore(e, s0)
    for k, v in enumerate((5 * 1234, 0, 0, 0, 5 * 33000, -5 * 33000, 0)):
        I.w('loop_acc', 4 * k, 4, v & 0xFFFFFFFF)
    I.w('loop_acc', 28, 4, 5)
    e.call(I.elf.sym('loop_publish'), STACK, limit=20000)
    sx = lambda v: v - 65536 if v >= 32768 else v
    got5 = [sx(I.r('loop_obs', o, 2)) for o in (0, 8, 10)]
    for k, v in enumerate((0, 0, 0, 0, 5 * 32000, -5 * 32000, 0)):
        I.w('loop_acc', 4 * k, 4, v & 0xFFFFFFFF)
    I.w('loop_acc', 28, 4, 5)
    e.call(I.elf.sym('loop_publish'), STACK, limit=20000)
    got5c = [sx(I.r('loop_obs', o, 2)) for o in (8, 10)]
    ok5 = got5 == [1234, 32767, -32768] and got5c == [32000, -32000]
    print('loop_race: 5. the means at about 60 V: id %d, vd %d, vq %d (33,000 / -33,000 mV saturated); at 32,000: %s%s'
          % (got5[0], got5[1], got5[2], got5c, '' if ok5 else '  <- FAIL'))
    if not ok5:
        bad.append('the means at 60 V')
    restore(e, s0)
    # 3. CONTROL: ISR0 inside the pass's divide, between DVS and the QUOT read, the mask ignored
    restore(e, s0)
    R.arm_front()
    lo, hi = I.elf.sym('__aeabi_idiv') & ~1, (I.elf.sym('__aeabi_idiv') & ~1) + I.elf.syms['__aeabi_idiv'][1]
    hit, wrong = 0, 0
    dvs_done = False
    while not done(e):
        if lo <= e.r[15] < hi and e.primask and dvs_done and not hit:
            hit = 1
            R.handler(0)
            R.run_to_end()
            wrong = R.outputs() not in (alone, first)
            break
        before = len(I.p.log)
        e.step()
        if any(a == MATH + 0x24 for a, _, _ in I.p.log[before:]):
            dvs_done = True
    print('loop_race: 3. CONTROL: ISR0 between the pass\'s DVS write and its QUOT read, the mask ignored: %s'
          % ('not reached  <- FAIL' if not hit else 'the pass\'s results WRONG, as they must be' if wrong
             else 'the results still right  <- FAIL: the test cannot see a race'))
    if not (hit and wrong):
        bad.append('the control')
    if bad:
        print('loop_race: FAIL: %s' % '; '.join(bad))
        return 1
    print('loop_race: ALL OK - no handler touches the CORDIC; ISR0 (dividing) and ISR1 at every unmasked boundary of the '
          'pass: both results right; the control (a cut inside the divide\'s mask) corrupts the quotient; ISR1 storing '
          'at every boundary tears no set, and its control (due cleared first) does')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
