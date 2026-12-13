#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""isr_cycles.py - M42: the two PWM interrupt handlers of two images (A: the base, B: the recording image) run side by
side on m0emu.py's Cortex-M0, PWM cycle after PWM cycle, with the same peripheral values: a rotor turning at a set speed
(hall fronts as POSIF0's handler stores them, the capture timer at 1 MHz, three phase currents), the 1 kHz latch asked
for every 19 cycles. Prints, per kind of cycle, the handlers' cycle counts in A and in B and B - A, and checks that
B changes nothing the drive uses:
  - every peripheral write of each handler run (the three compare values, the shadow-transfer request, the CORDIC's
    and the divider's operands, PendSV) is the same in A and B, value and order;
  - every variable in RAM (by name) is the same after each cycle, except the ones B adds or that hold a handler's own
    duration (listed at the end).

    python3 isr_cycles.py A.elf B.elf [--erps 150] [--cycles 6000] [--glitch 40] [--check]

B is image 1 (l2_ram: R and A; --freeze-every sets its r_post) or image 2 (l2h_ram: H; its shadow's counters printed),
found by the symbol. --check: exit 1 unless every peripheral write of every handler run is the same and no RAM
variable of both images ever differs, but irq0_max / irq1_max and their timestamps (the handlers' own durations).

Times: the handler's own instructions (entry and exit, 16 cycles each, not included); "window" = from the first read
of the capture timer to the last (what irq0_max / irq1_max measure, in cycles at 32 MHz).
"""
import argparse
import collections
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from m0emu import Elf, Emu, Halt      # noqa: E402

MCLK = 32e6
T_PWM = 1e6 / 19047.6                   # us (32 MHz / 1680 / 2... the CCU8's 64 MHz, centre-aligned, period 1680)
ISR1_AT = 26.25 + 380 / 64.0            # us after ISR0's trigger (one match): the top at 1680, then 1300 counting down
HALL_TIMER = 0x48040270                 # CCU40_CC41->TIMER (HALL_SPEED_TIMER_HW), 1 MHz
MATH = 0x40030000
VADC_RES = {0x48030B00: 0, 0x48030700: 1, 0x48030B04: 2, 0x48030704: 3}
SEQ = None                              # the forward hall sequence, from expected_pattern_table


def cordic_vec(con, x, y, z):
    """569: the MATH unit's circular vectoring as the manual states it (rm.txt 7.3.2, Table 7-4; 7.3.3: the full range of
    X and Y): X' = K / MPS sqrt(x^2 + y^2), Y' = 0, Z' = z + atan2(y, x). Registers as written: the data in bits 31:8;
    Z with pi = 2^31 in the register (2^23 in the data, S23, wrapped). Each result is the exact value rounded to the
    nearest count of the data: a MODEL from the manual, NOT the chip's bits (the manual gives no bit model: 27 iterations
    on a 35-bit kernel; the chip is within ND 3 of the exact value for (K / MPS) |v| >= 600, Table 7-6). Unproved on the
    chip until 569's read-out (cordic_st). MPS by CON bits 7:6 (1, 2, 4); X_USIGN (bit 5): the length as unsigned, else
    signed and saturated. Returns the CORRX, CORRY, CORRZ register words"""
    if (con >> 1) & 3 != 1:
        raise NotImplementedError('cordic_vec: CON 0x%02X is not circular (MODE bits 2:1): no model' % con)
    mps = (1, 2, 4, 4)[(con >> 6) & 3]
    n = round(1.6467602581 / mps * math.hypot(x / 256.0, y / 256.0))
    n = min(n, 0xFFFFFF) if con & 0x20 else min(n, 0x7FFFFF)
    zd = round(z / 256.0) + round(math.atan2(y, x) / math.pi * 2 ** 23)
    return (n << 8) & 0xFFFFFFFF, 0, (zd << 8) & 0xFFFFFFFF   # (the mask wraps Z in S23: +pi reads -pi)


def sdiv(a, b):
    """32-bit signed division as the MATH divider and C do it: (quotient toward 0, remainder with a's sign), exact"""
    a = a - (1 << 32) if a & 0x80000000 else a
    b = b - (1 << 32) if b & 0x80000000 else b
    q = abs(a) // abs(b)
    q = -q if (a < 0) != (b < 0) else q
    return q, a - q * b


class Periph:
    def __init__(self):
        self.mem = {}
        self.log = []
        self.t0_us = 0.0
        self.c0 = 0
        self.timer_reads = []
        self.cord_busy_until = -1
        self.by_zero = 0                # divisions by 0
        self.adc = (2048, 2048, 2048)
        self.idc = 250                  # about 10 A (24.6 steps an ampere; the fast trip is far above)

    def now_us(self, emu):
        return self.t0_us + (16 + emu.cycles - self.c0) / 32.0

    def read(self, a, n, emu):
        if a == HALL_TIMER:
            self.timer_reads.append(emu.cycles - self.c0)
            return int(self.now_us(emu)) & 0xFFFF
        if a == MATH + 0x40:            # STATC: busy while the CORDIC runs (62 kernel clocks at 64 MHz = 31 MCLK)
            return 1 if emu.cycles < self.cord_busy_until else 0
        if a == MATH + 0x30:            # DIVST: never busy (the code reads 88 cycles after the start)
            return 0
        if a in VADC_RES:               # adc.h: I1 = G1 RES0, I2 = G0 RES0, I3 = G1 RES1, the battery current = G0 RES1
            k = VADC_RES[a]
            return ((self.adc[k] if k < 3 else self.idc) & 0xFFF) | 0x80000000
        return self.mem.get(a & ~3, 0) >> (8 * (a & 3))

    def write(self, a, n, v, emu):
        self.log.append((a, n, v))
        w = self.mem.get(a & ~3, 0)
        sh = 8 * (a & 3)
        w = (w & ~(((1 << (8 * n)) - 1) << sh)) | (v << sh)
        self.mem[a & ~3] = w
        if a == MATH + 0x24:            # DVS: the division; by 0: all ones and the dividend (manual 7.2.2.2)
            # unsigned when DIVCON.USIGN (bit 2) is set, else SIGNED: the quotient toward 0, the remainder with the
            # dividend's sign (XMCLib's __aeabi_idiv clears USIGN). Until L1 this model divided unsigned always
            if not v: self.by_zero += 1
            dvd, dvs = self.mem.get(MATH + 0x20, 0), v
            if not dvs:
                self.mem[MATH + 0x28], self.mem[MATH + 0x2C] = 0xFFFFFFFF, dvd
            elif self.mem.get(MATH + 0x34, 0) & 4:
                self.mem[MATH + 0x28] = (dvd // dvs) & 0xFFFFFFFF
                self.mem[MATH + 0x2C] = (dvd % dvs) & 0xFFFFFFFF
            else:
                q, r = sdiv(dvd, dvs)
                self.mem[MATH + 0x28], self.mem[MATH + 0x2C] = q & 0xFFFFFFFF, r & 0xFFFFFFFF
        if a == MATH + 0x48:            # CORDX: the start
            def s32(x): return x - (1 << 32) if x & 0x80000000 else x
            x, y = s32(v), s32(self.mem.get(MATH + 0x4C, 0))
            con = self.mem.get(MATH + 0x44, 0)
            if con & 8:                 # ROTVEC 1: rotation (CON 0x6A, MPS / 2), gain 1.646760: as before 569, unchanged
                z = s32(self.mem.get(MATH + 0x50, 0)) / 2147483648.0 * math.pi
                k = 1.6467602581 / 2
                xr = k * (x * math.cos(z) - y * math.sin(z))
                yr = k * (y * math.cos(z) + x * math.sin(z))
                self.mem[MATH + 0x54] = int(max(-2**31, min(2**31 - 1, xr))) & 0xFFFFFF00
                self.mem[MATH + 0x58] = int(max(-2**31, min(2**31 - 1, yr))) & 0xFFFFFF00
            else:                       # 569: ROTVEC 0, circular vectoring (cordic_vec; until 569 every start was a rotation)
                self.mem[MATH + 0x54], self.mem[MATH + 0x58], self.mem[MATH + 0x5C] = cordic_vec(con, x, y, s32(self.mem.get(MATH + 0x50, 0)))
            self.cord_busy_until = emu.cycles + 31


class Img:
    def __init__(self, path):
        self.elf = Elf(path)
        self.p = Periph()
        self.emu = Emu(self.elf, self.p)
        self.isr0 = self.elf.sym('CCU80_0_IRQHandler')
        self.isr1 = self.elf.sym('CCU80_1_IRQHandler')
        self.sp = self.elf.sym('__StackTop') if '__StackTop' in self.elf.syms else 0x20000548

    def addr(self, name):
        return self.elf.syms[name][0]

    def w(self, name, off, n, v):
        self.emu.wr(self.addr(name) + off, n, v)

    def r(self, name, off, n):
        return self.emu.rd(self.addr(name) + off, n)

    def has(self, name):
        return name in self.elf.syms

    def run(self, which, t0_us):
        p = self.p
        p.log = []
        p.timer_reads = []
        p.t0_us = t0_us
        p.c0 = self.emu.cycles
        sp0 = self.sp - 64
        cyc = self.emu.call(self.isr0 if which == 0 else self.isr1, sp0)
        win = (p.timer_reads[-1] - p.timer_reads[0]) if len(p.timer_reads) >= 2 else 0
        return cyc, win, list(p.log)


def objects(img):
    """name -> (addr, size) of every RAM object; a name defined twice (static locals) gets a suffix by order"""
    out, seen = {}, collections.Counter()
    for v, s, n in sorted(img.elf.objs):
        if not (0x20000000 <= v < 0x20004000):
            continue
        base = n.split('.')[0]
        seen[base] += 1
        out['%s#%d' % (base, seen[base])] = (v, s)
    return out


# The handlers' own durations, exempt from the RAM comparison (the hub's item 4, 2026-12-09): irq0_max is a variable of
# its own; irq1_max is a FIELD of motor_isr (motor.h), so exactly its two bytes are left out of motor_isr's comparison
# and every other byte of the struct still counts. Its offset is read from motor.h's layout comment ("// 16  irq1_max"),
# so a moved field stops the check instead of hiding a difference.
def irq1_max_offset(repo):
    import re
    src = open(os.path.join(repo, 'motor.h')).read()
    m = re.search(r'uint16_t\s+m_irq1_max;\s*//\s*(\d+)\s+irq1_max', src)
    if not m:
        raise SystemExit('isr_cycles: motor.h no longer states irq1_max\'s offset in motor_isr')
    return int(m.group(1))


EXEMPT_FIELDS = {}          # name -> [(offset, size)], filled in main from motor.h


def ram_equal(name, x, y):
    """x, y: the bytes of one RAM variable in A and B; equal but for the exempt fields"""
    if len(x) != len(y):
        return False
    ex = EXEMPT_FIELDS.get(name, [])
    if not ex:
        return x == y
    x, y = bytearray(x), bytearray(y)
    for off, size in ex:
        x[off:off + size] = bytes(size)
        y[off:off + size] = bytes(size)
    return x == y


def test_exempt(repo):
    """the exemption's own test: irq1_max's two bytes differ -> equal; any other byte of motor_isr -> different"""
    off = irq1_max_offset(repo)
    EXEMPT_FIELDS['motor_isr'] = [(off, 2)]
    base = bytes(range(64))
    bad = []
    for i in range(64):
        y = bytearray(base)
        y[i] ^= 0xFF
        eq = ram_equal('motor_isr', base, bytes(y))
        if (off <= i < off + 2) != eq:
            bad.append(i)
    if ram_equal('other_var', base, bytes(bytearray(base[:16]) + b'\xff' + base[17:])):
        bad.append('other variable')
    print('isr_cycles --test-exempt: irq1_max at motor_isr+%d; %s' % (off, 'OK (its 2 bytes exempt, the other 62 '
                                                                       'and every other variable compared)' if not bad
                                                                       else 'FAIL at %s' % bad))
    return 1 if bad else 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--erps', type=float, default=150.0)
    ap.add_argument('--cycles', type=int, default=6000)
    ap.add_argument('--warm', type=int, default=1500)
    ap.add_argument('--glitch', type=int, default=0, help='every Nth front a glitch (types in turn), 0 = none')
    ap.add_argument('--freeze-every', type=int, default=0, help='B: set l2_ram.r_post = 1 before every Nth ISR0')
    ap.add_argument('--peaks', action='store_true', help='narrow peak windows: some samples take the peak path')
    ap.add_argument('--skew', action='store_true', help='channel c\'s amplitude x (1 + 0.05 c): the three channels differ')
    ap.add_argument('--check', action='store_true', help='exit 1 on any difference the drive could see (the standing check)')
    ap.add_argument('--selftest', action='store_true', help='the check\'s own control: B\'s duty one step up at one cycle '
                    '(the check must then FAIL)')
    if '--test-exempt' in argv:
        return test_exempt(argv[argv.index('--test-exempt') + 1])
    a = ap.parse_args(argv[1:])
    EXEMPT_FIELDS['motor_isr'] = [(irq1_max_offset(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')), 2)]
    A, B = Img(a.a), Img(a.b)
    rec = B.has('l2_ram')               # image 1: l2_t, r_post at offset 8
    shb = B.has('l2h_ram')              # image 2: l2h_t, hall_shadow_t at offset 0 (hold +6, cnt +8, resync_diff +20)
    m43 = B.has('fault_mark')           # M43 (433 / 437): the fault handler only; its handlers must equal the base's
    loop = A.has('diag_peak') and not B.has('diag_peak')    # L1: the loop image (557), the peak-hold out
    global SEQ
    exp = [A.r('expected_pattern_table', i, 1) for i in range(8)]
    SEQ = [1]
    while len(SEQ) < 6:
        SEQ.append(exp[SEQ[-1]])
    for I in (A, B):
        I.w('ui8_motor_enabled', 0, 1, 1)
        I.w('motor_just_starting', 0, 1, 1)
        I.w('hall_calib_state', 0, 1, 5)            # HALL_CALIBRATED: irq0_max / irq1_max are measured
        I.w('ui16_g_duty_cycle', 0, 2, 160 << 8)
        I.w('hall_irq_sample', 0, 4, SEQ[0] << 16)
        if not I.has('diag_peak'):
            continue
        for c in range(3):
            I.w('diag_peak', 8 + 2 * c, 2, 1900 if a.peaks else 0)
            I.w('diag_peak', 14 + 2 * c, 2, 300 if a.peaks else 0xFFFF)
        if a.peaks:
            I.w('diag_peak', 237, 1, 2); I.w('diag_peak', 238, 1, 2)
    oa, ob = objects(A), objects(B)
    common = sorted(set(oa) & set(ob))
    differs = collections.Counter()
    # fronts: every 1/(6 erps) s; glitches every Nth front
    dfront = 1e6 / (6.0 * a.erps)
    fronts = []                         # (t_us, pattern, kind)
    t, j, g = 7.0, 1, 0
    total_t = (a.cycles + 2) * T_PWM
    while t < total_t:
        kind = ''
        if a.glitch and j % a.glitch == 0:
            g += 1
            typ = g % 4
            if typ == 0:                # out of sequence (one pattern skipped), then on as before
                fronts.append((t, SEQ[(j + 1) % 6], 'skip'))
                kind = 'after skip'
            elif typ == 1:              # an early front: the next pattern at 15 % of the interval (inside the quarter
                #                         sector: rule 2 holds it, rule 4 lets it go); the real one then repeats it
                fronts.append((t - 0.85 * dfront, SEQ[j % 6], 'early'))
                kind = 'repeat'
            elif typ == 2:              # a bounce over two PWM cycles: forward, back 60 us later, forward 120 us later
                fronts.append((t, SEQ[j % 6], 'bounce fwd'))
                fronts.append((t + 60, SEQ[(j - 1) % 6], 'bounce back'))
                t2 = t + 120
                fronts.append((t2, SEQ[j % 6], 'bounce again'))
                t += dfront; j += 1
                continue
            else:                       # a late front: 1.6 intervals (a hold expiring: rule 4 in the shadow)
                t += 0.6 * dfront
                kind = 'late'
        fronts.append((t, SEQ[j % 6], kind))
        t += dfront
        j += 1
    fi = 0
    want2 = [0, 0, 0]                   # L1: the largest of the trip's squares, recomputed from the ADC inputs
    rows = {0: collections.defaultdict(list), 1: collections.defaultdict(list)}
    out_diff = 0
    first_out_diff = None
    for k in range(a.cycles):
        t0 = k * T_PWM
        ev = None
        while fi < len(fronts) and fronts[fi][0] <= t0:
            ev = fronts[fi]; fi += 1
        hold_b = B.r('l2h_ram', 6, 1) if shb else 0
        frz = bool(a.freeze_every and k % a.freeze_every == 0 and rec)
        for I in (A, B):
            if ev is not None:
                I.w('hall_irq_sample', 0, 4, (int(ev[0]) & 0xFFFF) | (ev[1] << 16))
                I.w('hall_event_pending', 0, 1, 1)
            if k % 19 == 0:
                I.w('diag_latch', 11, 1, 0)         # the 1 kHz consumer asks for a sample
                if a.peaks and I.has('diag_peak'):
                    I.w('diag_peak', 237, 1, 2)
        if frz:
            B.w('l2_ram', 8, 2, 1)              # r_post
        if a.selftest and k == a.warm + 10:
            B.w('ui16_g_duty_cycle', 0, 2, B.r('ui16_g_duty_cycle', 0, 2) + 256)
        th = 2 * math.pi * a.erps * (t0 + ISR1_AT) / 1e6
        amp = 400 if not a.peaks or k % 37 else 900
        cur = tuple(int(2048 + amp * (1 + 0.05 * c * a.skew) * math.cos(th - c * 2 * math.pi / 3)) for c in range(3))
        A.p.adc = B.p.adc = cur
        try:
            r0a = A.run(0, t0); r0b = B.run(0, t0)
            r1a = A.run(1, t0 + ISR1_AT); r1b = B.run(1, t0 + ISR1_AT)
        except Halt as e:
            print('cycle %d: %s' % (k, e)); return 2
        if loop:
            dv = [((cur[c] - B.r('motor_isr', 6 + 2 * c, 2)) << 3) for c in range(3)]
            avg = ((dv[0] + dv[1] + dv[2]) * 5461) >> 14         # motor.c's DIV_3 / SCALE_DIV_3
            for c in range(3):
                q = ((dv[c] - avg) >> 3) & 0xFFFFFFFF
                q = q - (1 << 32) if q >> 31 else q
                want2[c] = max(want2[c], (q * q) & 0xFFFFFFFF)
        for which, ra, rb in ((0, r0a, r0b), (1, r1a, r1b)):
            if ra[2] != rb[2]:
                out_diff += 1
                if first_out_diff is None:
                    first_out_diff = (k, which, ra[2], rb[2])
        if k >= a.warm:
            cls = 'no event' if ev is None else ('event' + (' (' + ev[2] + ')' if ev[2] else ''))
            if ev is None and hold_b:
                cls = 'no event, B holding'
            if frz:
                cls += ', B freeze'
            for which, ra, rb in ((0, r0a, r0b), (1, r1a, r1b)):
                rows[which][cls].append((ra[0], rb[0], ra[1], rb[1]))
            for name in common:
                va, sa = oa[name]; vb, sb = ob[name]
                if name.split('#')[0] == 'motor_isr' and loop and sb > sa:
                    sb = sa                     # L1: B's struct is A's with a tail (motor.h): the common part compared
                if sa == sb and not ram_equal(name.split('#')[0], A.emu.ram[va - 0x20000000:va - 0x20000000 + sa],
                                              B.emu.ram[vb - 0x20000000:vb - 0x20000000 + sb]):
                    differs[name] += 1
    print('isr_cycles: A %s' % os.path.basename(a.a))
    print('            B %s' % os.path.basename(a.b))
    print('  %.0f erps, %d PWM cycles (the first %d not counted), glitch every %s front, B freeze every %s cycle, peaks %s'
          % (a.erps, a.cycles, a.warm, a.glitch or '-', a.freeze_every or '-', 'on' if a.peaks else 'off'))
    print('  flash instructions run: A %d, B %d (counted without the flash wait states)' % (A.emu.flash_instr, B.emu.flash_instr))
    for which in (0, 1):
        print('  ISR%d                          n    A mean  A max   B mean  B max   B-A min  B-A max   window A max  B max (us)' % which)
        for cls in sorted(rows[which]):
            L = rows[which][cls]
            d = [rb - ra for ra, rb, wa, wb in L]
            print('    %-26s %5d   %6.1f %5d   %6.1f %5d   %6d %7d     %6.2f %6.2f' % (
                cls, len(L), sum(x[0] for x in L) / len(L), max(x[0] for x in L), sum(x[1] for x in L) / len(L),
                max(x[1] for x in L), min(d), max(d), max(x[2] for x in L) / 32.0, max(x[3] for x in L) / 32.0))
    print('  peripheral writes: %s' % ('the same in every handler run (value and order)' if not out_diff else
                                         '%d handler runs DIFFER' % out_diff))
    if first_out_diff:
        k, w, la, lb = first_out_diff
        print('    first: cycle %d ISR%d' % (k, w))
        for i in range(max(len(la), len(lb))):
            x = la[i] if i < len(la) else None; y = lb[i] if i < len(lb) else None
            if x != y:
                print('      #%d A %s  B %s' % (i, x, y))
    if shb:
        c = [B.r('l2h_ram', 8 + 2 * i, 2) for i in range(6)]
        print('  B, the hall shadow\'s counters (rules 1 / 2 / 4, assist not asked): %d / %d / %d, re-sync differences %d'
              % (c[0], c[2], c[4], B.r('l2h_ram', 20, 2)))
    keep_bad = 0
    if loop:
        got = [B.r('motor_isr', 64 + 4 * c, 4) for c in range(3)]
        keep_bad = int(got != want2 or min(want2) == 0)
        print('  B, the largest squares kept (peak_all = their roots): %s, recomputed %s%s'
              % (got, want2, '  <- FAIL' if keep_bad else ''))
    only_b = sorted(set(ob) - set(oa))
    print('  RAM variables in both images that ever differed after a cycle: %s'
          % (', '.join('%s (%d)' % (n, c) for n, c in sorted(differs.items())) or 'none'))
    print('  in B only: %s' % ', '.join(only_b))
    print('  in A only: %s' % (', '.join(sorted(set(oa) - set(ob))) or 'none'))
    if a.check:
        own = {'irq0_max', 'irq1_max'}       # (irq1_max as a variable of its own in older trees; here a field, above)
        if loop and B.has('loop_pass'):
            import loop_set
            if loop_set.mailbox(B) == 'diag_latch':
                own.add('diag_latch')       # 565: the loop's set, refilled whenever released (553: filled once)
        bad = sorted(n for n in differs if n.split('#')[0] not in own)     # (name#k: the k-th object of that name)
        if out_diff or bad or keep_bad or not (rec or shb or m43 or loop):
            print('isr_cycles --check: FAIL (%d handler runs with other peripheral writes; RAM differs: %s%s)'
                  % (out_diff, ', '.join(bad) or 'none', '' if (rec or shb or m43 or loop) else '; B is no recording image'))
            return 1
        print('isr_cycles --check: OK - B drives as A (every peripheral write, every shared RAM variable but %s)'
              % (' / '.join(sorted(differs)) or 'none'))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
