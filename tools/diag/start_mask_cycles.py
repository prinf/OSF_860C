#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""start_mask_cycles.py - M44: the masked sections of motor_enable_pwm (START_SAFE: one per try, and the clean-up with
the last), MEASURED on m0emu in the image's own code: the cycles from each CPSID to the MSR PRIMASK that ends it (both
counted), the LONGEST of the call, in each case that matters -

  start      the timers start at the first pulse (every ordinary start)
  late-k     the timers start at the k-th pulse (k = 2 ... 11: inside the retry)
  never      slice U never starts: 11 pulses, the clean-up (motor_disable_pwm), the fatal error - the worst case
  refused    the flag read 0 under the mask (a cut before it): the clean-up only
  belt3      the belt's 3rd event before: the enable refused at once

The wait-state estimate's basis: m0emu has no flash timing (no wait states, no prefetch buffer), so every flash ACCESS
inside the masked step is counted - each instruction fetched from flash (m0emu's flash_instr) plus each data read from
flash (literal-pool loads, counted here) - and each is charged 1 ... 3 extra cycles. An UPPER estimate: the XMC1300's
flash delivers more than one 16-bit instruction per access through its prefetch, which m0emu does not model; the
peripheral reads (CCU8 TCST, SCU CCUCON) and RAM reads are not flash and take no wait state.

and, for the same image, every other masked section in the main loop's and SysTick's code is NOT counted here (they are
the base's). m0emu counts no flash wait states (motor_enable_pwm runs from flash): the real time is given as an
ESTIMATE at 1 ... 3 wait states per flash access (basis below). 32 MHz.

usage: start_mask_cycles.py ELF           exit 1 if the image has no START_SAFE code or a case does not end as ruled
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from m0emu import Elf, Emu, Halt      # noqa: E402

CCU80_CC80_TCST = 0x50000100 + 0x08    # slice 0 (U): the timer status, bit 0 = running (XMC1300 reference manual)
SCU_CCUCON = 0x40010000 + 0x30
PWM_COUNTER_MAX = 1680                 # main.h (checked against the repository's main.h in main())
ONE_BUDGET = 23                        # us: the hub's rule of 2026-12-10: irq1_max at most 23 us (irq0_max is the shorter's rest)
BOTH_BUDGET, UNSEEN = 39, 4.5          # us: and both handlers' spans together at most 39 us, + entry / exit the spans do not see
                                       # (the review of 477, 2026-12-10, section 3.3: 43.5 us of the 52.5 us period)


class Periph:
    def __init__(self, start_at):
        self.start_at, self.pulses, self.hi = start_at, 0, 0
        self.running = 0
        self.writes = []

    def read(self, a, n, emu):
        if a == CCU80_CC80_TCST:
            return self.running
        if a == SCU_CCUCON:
            return self.hi
        return 0

    def write(self, a, n, v, emu):
        self.writes.append((a, v))
        if a == SCU_CCUCON:
            if (v & 0x100) and not self.hi:
                self.hi = 1
            elif not (v & 0x100) and self.hi:
                self.hi = 0
                self.pulses += 1
                if self.start_at and self.pulses >= self.start_at:
                    self.running = 1
        elif a == 0x50000100 + 0x10:                                     # slice 0's TCCLR: stop / clear (motor_disable_pwm)
            self.running = 0


class CountEmu(Emu):
    """m0emu with the flash's DATA reads counted (literal-pool loads: an ldr from flash that is not the fetch of the
    instruction itself); m0emu counts the instructions fetched from flash itself (flash_instr)"""
    def __init__(self, *a):
        super().__init__(*a)
        self.flash_data = 0

    def rd(self, a, n):
        pc = self.r[15]
        if self.FLASH0 <= (a & 0xFFFFFFFF) < self.FLASH0 + self.FLASHSZ and not (pc <= a < pc + 4):
            self.flash_data += 1
        return super().rd(a, n)


def run(elf, case, start_at, flag=1, belt=0):
    p = Periph(start_at)
    e = CountEmu(elf, p)
    def poke(name, size, v, off=0):
        e.wr(elf.sym(name) + off, size, v)
    poke('ui8_motor_enabled', 1, flag)
    poke('motor_isr', 1, 0, 19)             # phase_trip_hold = motor_isr.m_trip_hold, offset 19 (motor.h)
    poke('start_safe_n', 2, belt)
    poke('ui8_m_system_state', 1, 0)
    addr = elf.sym('motor_enable_pwm')
    e.r = [0] * 16
    e.r[13] = 0x20003F00
    e.r[14] = Emu.EXC_RETURN
    e.r[15] = addr & ~1
    spans, c_in, f_in = [], None, 0
    n = 0
    while not ((e.r[15] | 1) == Emu.EXC_RETURN or e.r[15] == (Emu.EXC_RETURN & ~1)):
        pc = e.r[15]
        h = e.rd(pc, 2)
        was_msr = (h & 0xFFE0) == 0xF380 and (e.rd(pc + 2, 2) & 0xFF) == 0x10      # MSR PRIMASK, Rn
        if h == 0xB672 and c_in is None:                                         # CPSID i
            c_in, f_in = e.cycles, e.flash_instr + e.flash_data
        e.step()
        n += 1
        if was_msr and c_in is not None:
            spans.append((e.cycles - c_in, e.flash_instr + e.flash_data - f_in))
            c_in = None
        if n > 100000:
            raise Halt('no return')
    if not spans or c_in is not None:
        raise SystemExit('start_mask_cycles: %s: no CPSID ... MSR PRIMASK in motor_enable_pwm (not a START_SAFE image?)'
                         % case)
    en = e.rd(elf.sym('ui8_motor_enabled'), 1)
    st = e.rd(elf.sym('ui8_m_system_state'), 1)
    cnt = e.rd(elf.sym('start_safe_n'), 2)
    longest = max(spans)
    return longest[0], longest[1], p.pulses, p.running, en, st, cnt, len(spans)


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    mh = os.path.join(HERE, '..', '..', 'main.h')
    import re
    m = re.search(r'^#define PWM_COUNTER_MAX\s+(\d+)', open(mh).read(), re.M)
    if not m or int(m.group(1)) != PWM_COUNTER_MAX:
        print('start_mask_cycles: main.h PWM_COUNTER_MAX is not %d - the period below would be wrong' % PWM_COUNTER_MAX)
        return 1
    elf = Elf(sys.argv[1])
    if 'start_safe_belt' not in elf.syms:
        print('start_mask_cycles: %s has no START_SAFE code' % os.path.basename(sys.argv[1]))
        return 1
    cases = [('start', 1, 1, 0)] + [('late-%d' % k, k, 1, 0) for k in range(2, 12)] + \
            [('never', 0, 1, 0), ('refused', 1, 0, 0), ('belt3', 1, 1, 3)]
    print('start_mask_cycles: %s - motor_enable_pwm\'s masked section (CPSID ... MSR PRIMASK), m0emu' %
          os.path.basename(sys.argv[1]))
    worst = (0, 0, '')
    ordinary = None
    bad = 0
    for name, at, flag, belt in cases:
        cyc, fl, pulses, running, en, st, cnt, nspans = run(elf, name, at, flag, belt)
        us = cyc / 32.0
        est = '%.1f ... %.1f us' % ((cyc + fl) / 32.0, (cyc + 3 * fl) / 32.0)
        print('  %-8s %2d masked steps, the longest %3d cycles = %5.2f us with no wait state; [est] %s at 1 ... 3 wait '
              'states (%d flash accesses); %2d pulses, U %s, the flag %d, fatal %d, counts 0x%04x' % (name, nspans, cyc, us, est, fl, pulses,
                                                                       'running' if running else 'stopped', en,
                                                                       1 if st & 0x20 else 0, cnt))
        want_on = name == 'start' or name.startswith('late-')
        ok = (running and en and not st) if want_on else (not running and not en)
        if name in ('never', 'belt3'):
            ok = ok and (st & 0x20)
        if name == 'never':
            ok = ok and pulses == 11 and cnt == 0x0100
        if not ok:
            bad += 1
            print('    NOT AS RULED')
        if cyc > worst[0]:
            worst = (cyc, fl, name)
        if want_on and (ordinary is None or cyc > ordinary):     # the ordinary start: the longest step of any start that succeeds
            ordinary = cyc
    c, f, n = worst
    # the budget (the critique of 2026-12-10, finding 6; the review of 477, F4 and section 3.3). A masked step delays a PWM
    # handler that falls due inside it by at most its length. The strict bound: every cycle stretched by 3 wait states
    # (x 4; "1 ... 3 per flash access" is an estimate, not a bound: a taken branch discards fetches). The period from
    # main.h (PWM_CYCLES_SECOND = 64 MHz / (2 x PWM_COUNTER_MAX)). A handler is LOST only if it is pending twice: a delay
    # near the period. The chain: both handlers at their budget occupy BOTH_BUDGET + UNSEEN us of the period; a delay
    # beyond the free rest pushes the NEXT period's handler late too, by the excess, and each period then takes back the
    # free rest - the periods it takes are printed
    period = 1e6 * 2 * PWM_COUNTER_MAX / 64e6
    strict = c * 4 / 32.0
    strict_ord = (ordinary if ordinary is not None else c) * 4 / 32.0
    free = period - (BOTH_BUDGET + UNSEEN)
    def carry(d):
        n, x = 0, d - free
        while x > 0:
            n += 1
            x -= free
        return n
    ends = strict + ONE_BUDGET
    print('start_mask_cycles: the worst masked section: %s, %d cycles = %.2f us (no wait state), [est] %.1f ... %.1f us at '
          '1 ... 3 wait states; the strict bound (every cycle at 3 wait states) %.1f us worst, %.1f us ordinary (a start that succeeds, at any pulse)'
          % (n, c, c / 32.0, (c + f) / 32.0, (c + 3 * f) / 32.0, strict, strict_ord))
    print('start_mask_cycles: against the budget [calc]: a PWM handler due in it starts at most %.1f us late (the strict bound) and,'
          ' at the longest the rule allows (irq1_max %d us, irq0_max + irq1_max %d us), ends %.1f us after it fell due; the PWM period is %.1f us: %s'
          % (strict, ONE_BUDGET, BOTH_BUDGET, ends, period, 'no handler lost' if ends < period else 'A HANDLER CAN BE LOST'))
    print('start_mask_cycles: the chain [calc]: both handlers at budget use %.1f of %.1f us (%d + %.1f unseen), %.1f us free;'
          ' a delay of %.1f us (worst) pushes the next %d period(s) late, %.1f us (ordinary) %d - then the backlog is gone'
          % (BOTH_BUDGET + UNSEEN, period, BOTH_BUDGET, UNSEEN, free, strict, carry(strict), strict_ord, carry(strict_ord)))
    return 1 if (bad or ends >= period) else 0


if __name__ == '__main__':
    sys.exit(main())
