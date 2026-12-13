#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""cordic_st_test.py - 569: the CORDIC's boot self-test (cordic_st.h, z_cordic_st.c) and the emulator's new vectoring
model (isr_cycles.cordic_vec). The hub's conditions of 2026-12-13 (H3 of L2's plan):

  (m) THE MODEL against exact values, computed here another way (cmath.polar, no shared code), over a dense sweep: the
      four quadrants and the axes, |v| from 1 to 2^22 counts, under and over the manual's bound (K / MPS) |v| >= 600,
      MPS 1 / 2 / 4, X_USIGN on and off, Z's start 0 and not 0. The model's own error is its rounding: at most 0.5 count
      of the data (printed). Against the chip it is unproved [sim, model unproved on the chip] until 569's read-out:
      the chip is within ND 3 of the exact value over the bound (rm.txt Table 7-6) and the manual says nothing under it.
      The rotation's path (CON's ROTVEC 1) is the model of before 569, unchanged: a rotation still rotates.
  (t) the table in z_cordic_st.c is cordic_st_gen.py's, line for line.
  (r) THE RUN on the image (m0emu): cordic_selftest called as main calls it: the status CST_RAN (passed), each raw
      result the model's, the turns recorded (the busy bit seen), CON left at main's 0x6A, nothing written but the MATH
      unit and cordic_st. Its cycles, printed.
  CONTROLS, each must FAIL where it should (the tolerance 4: ND 3 with the manual's truncation LSB, rm.txt 7.3.5):
      (c1) the model's angle 5 counts off for one judged vector: that vector's bit, no other; (c1') the length 5 off at
      the bound (vector 12, 627), (c1'') -5 at X = 1: its bit; (c2) the length 5 off for another, and the angle 5 off
      at pi (the wrap): those bits; (c3) a vector under the bound 100 counts off, the angle +4 with the length -4
      (inside), and -1 at pi across the wrap: no bit; (c6) at X = 0 the angle 1000 off: no bit (not judged, Table 7-4),
      (c6') its length 5 off: its bit; (c4) the busy bit forced, every field garbage before: CST_TIMEOUT and
      every vector's bit, the results 0, the test returns (bounded); (c5) every field garbage before a run: the run's own
      values after; (c5') a run stopped after 60 instructions: the status reads 0 ("not run": it is written first).
  (e) THE ELF: main calls cordic_selftest once, before its first NVIC enable and before SysTick_Config; nothing else calls
      it; motor_enable_pwm is called from ebike_app_controller alone (so nothing can enable the drive during the test).
      Every function main reaches before the test (through bl and b) loads neither address, calls through no register
      (it could not be followed), and is not the controller.

usage: python3 -I cordic_st_test.py LOOP.elf          exit 1 on any failure
"""
import cmath
import math
import os
import re
import subprocess
import sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import isr_cycles as ic         # noqa: E402
import cordic_st_gen as gen     # noqa: E402

MATH = 0x40030000
K = 1.6467602581
N = 16
RAN, TIMEOUT = 0x80000000, 0x40000000


def s32(v): return v - (1 << 32) if v & 0x80000000 else v


def model_sweep():
    """(m): the model against cmath.polar; returns (bad, the largest errors in counts: length, angle)"""
    bad, el, ez, n = [], 0.0, 0.0, 0
    mags = [1, 2, 3, 5, 10, 50, 100, 300, 364, 365, 400, 600, 729, 1000, 5000, 20000, 46000, 300000, 2 ** 22]
    for con in (0x02, 0x22, 0x42, 0x62, 0x82, 0xA2):           # MPS 1 / 2 / 4, X_USIGN off / on; circular vectoring
        mps = (1, 2, 4)[(con >> 6) & 3]
        for m in mags:
            for k in range(72):                                 # every 5 degrees, the axes among them
                a = k * math.pi / 36
                x, y = round(m * math.cos(a)), round(m * math.sin(a))
                for z0 in (0, 1000, -2 ** 22):
                    rx, ry, rz = ic.cordic_vec(con, x << 8, y << 8, z0 << 8)
                    r, phi = cmath.polar(complex(x, y))
                    want_n = K / mps * r
                    want_z = z0 + phi / math.pi * 2 ** 23
                    got_n = (rx >> 8) if con & 0x20 else (s32(rx) >> 8)
                    got_z = s32(rz) >> 8
                    dz = (got_z - want_z + 2 ** 23) % 2 ** 24 - 2 ** 23
                    dn = got_n - want_n
                    n += 1
                    el, ez = max(el, abs(dn)), max(ez, abs(dz) if (x or y) else 0.0)
                    if abs(dn) > 0.5 + 1e-6 or ((x or y) and abs(dz) > 0.5 + 1e-6) or ry != 0:
                        bad.append('model con 0x%02X (%d, %d) z0 %d: length %d want %.3f, angle %d want %.3f' % (con, x, y, z0, got_n, want_n, got_z, want_z))
    # the rotation's path is the old one: (1000, 0) turned by a quarter turn
    rx, ry = rot_old(0x6A, 1000 << 8, 0, 1 << 30)
    if abs((s32(ry) >> 8) - round(K / 2 * 1000)) > 1 or abs(s32(rx) >> 8) > 1:
        bad.append('the rotation path does not rotate')
    return bad, el, ez, n


def rot_old(con, x, y, z):
    """the rotation through the emulator's register write, as an image starts it"""
    p = ic.Periph()

    class E: cycles = 0
    p.write(MATH + 0x44, 4, con, E)
    p.write(MATH + 0x50, 4, z, E)
    p.write(MATH + 0x4C, 4, y & 0xFFFFFFFF, E)
    p.write(MATH + 0x48, 4, x & 0xFFFFFFFF, E)
    return p.mem[MATH + 0x54], p.mem[MATH + 0x58]


def table_same():
    src = open(os.path.join(HERE, '..', '..', 'z_cordic_st.c')).read()
    row = r' *\{ *(-?\d+), *(-?\d+), *(\d+), *([01]), *(-?\d+) \},'
    rows = re.findall('^' + row, src, re.M)
    want = [tuple(int(v) for v in re.match(row, l).groups()) for l in gen.table().splitlines()]
    return [tuple(int(v) for v in r) for r in rows] == want, len(rows)


def run(elf, perturb=None, busy=False, garbage=False, limit=20000):
    I = ic.Img(elf)
    vec = ic.cordic_vec
    if perturb:
        def bent(con, x, y, z):
            rx, ry, rz = vec(con, x, y, z)
            d = perturb.get((x >> 8, y >> 8))         # (x, y come signed from the emulator's write)
            if d: rx, rz = (rx + (d[0] << 8)) & 0xFFFFFFFF, (rz + (d[1] << 8)) & 0xFFFFFFFF
            return rx, ry, rz
        ic.cordic_vec = bent
    orig = I.p.read

    def read(a, n, emu):
        if busy and a == MATH + 0x40: return 1
        return orig(a, n, emu)
    I.p.read = read
    if garbage:                         # every field garbage: what the test leaves must be its own
        for k in range(0, 8 + 8 * N, 4): I.w('cordic_st', k, 4, 0xDEADBEEF)
    I.p.log = []
    ram0 = bytes(I.emu.ram)
    try:
        cyc = I.emu.call(I.elf.sym('cordic_selftest'), I.sp - 64, limit=limit)
        halted = False
    except Exception as x:              # the emulator's instruction limit (or a fault): the test did not return
        if limit == 20000:              # (on stdout: the mutation runner reads the verdict there)
            print('cordic_st_test: FAIL: cordic_selftest did not return in 20000 instructions: %s' % x)
            raise SystemExit(1)
        cyc, halted = None, True
    finally:
        ic.cordic_vec = vec
    st, cs = I.addr('cordic_st') - 0x20000000, 8 + 8 * N
    other_ram = [hex(0x20000000 + i) for i in range(len(ram0)) if ram0[i] != I.emu.ram[i] and not (st <= i < st + cs)
                 and i < (I.sp - 64 - 0x200 - 0x20000000)]      # (the stack below the caller's frame left out)
    other_per = sorted({hex(a) for a, n, v in I.p.log if a >> 12 != MATH >> 12})
    r = [(I.r('cordic_st', 8 + 8 * i, 4), I.r('cordic_st', 12 + 8 * i, 4)) for i in range(N)]
    return dict(status=I.r('cordic_st', 0, 4), turns=I.r('cordic_st', 4, 4), r=r, cyc=cyc, con=I.p.mem.get(MATH + 0x44, 0),
                ram=other_ram, per=other_per, halted=halted)


NVIC_ISER, SYST_CSR = 0xE000E100, 0xE000E010


def elf_order(elf):
    """(e) from the disassembly: the callers of each function (through bl, b and b.n to a function's start), main's first
    call of each, main's first load of the NVIC's set-enable register and of SysTick's (both inlined: their addresses
    come from main's literal pool), and, for every function, the literals it loads and whether it calls through a
    register (blx / bx to a register other than lr: not followed)"""
    d = subprocess.run(['arm-none-eabi-objdump', '-d', '--no-show-raw-insn', elf], capture_output=True, text=True).stdout
    fn, calls, first, words, loads, out, lits, reg = None, {}, {}, {}, {}, {}, {}, set()
    for line in d.splitlines():
        m = re.match(r'^([0-9a-f]+) <(\w+)>:$', line)
        if m: fn = m.group(2); continue
        if not fn: continue
        m = re.match(r'^ *([0-9a-f]+):\s+(bl|b|b\.n|b\.w)\s+[0-9a-f]+ <(\w+)>$', line)     # (to a start: no +offset)
        if m and m.group(3) != fn:
            calls.setdefault(m.group(3), []).append(fn)
            out.setdefault(fn, []).append((int(m.group(1), 16), m.group(3)))
            if fn == 'main': first.setdefault(m.group(3), int(m.group(1), 16))
        if re.match(r'^ *[0-9a-f]+:\s+(blx|bx)\s+r\d+', line): reg.add(fn)
        m = re.match(r'^ *([0-9a-f]+):\s+\.word\s+0x([0-9a-f]+)', line)
        if m: words[int(m.group(1), 16)] = int(m.group(2), 16)
        m = re.match(r'^ *([0-9a-f]+):\s+ldr\s+r\d+, \[pc, #\d+\]\s+@ \(([0-9a-f]+)', line)
        if m: loads.setdefault(fn, []).append((int(m.group(1), 16), int(m.group(2), 16)))
    for f, ls in loads.items():
        lits[f] = {words.get(lit) for _, lit in ls}
    for what, value in (('nvic', NVIC_ISER), ('systick', SYST_CSR)):
        at = [i for i, lit in loads.get('main', []) if words.get(lit) == value]
        if at: first[what] = min(at)
    return calls, first, out, lits, reg


def before_test(out, lits, reg, st):
    """the functions main reaches before its call of the test (followed through bl / b), and among them those that load
    the NVIC's set-enable or SysTick's address, those that call through a register (not followed), and whether the
    application's controller (motor_enable_pwm's caller) is among them"""
    seen, todo = set(), [f for a, f in out.get('main', []) if a < st]
    while todo:
        f = todo.pop()
        if f in seen or f == 'main': continue
        seen.add(f)
        todo += [g for _, g in out.get(f, [])]
    hw = sorted(f for f in seen if lits.get(f, set()) & {NVIC_ISER, SYST_CSR})
    return seen, hw, sorted(seen & reg)


def main(argv):
    if len(argv) != 2:
        print(__doc__); return 2
    bad = []
    if 'cordic_selftest' not in ic.Img(argv[1]).elf.syms or 'cordic_st' not in ic.Img(argv[1]).elf.syms:
        print('cordic_st_test: FAIL: no cordic_selftest / cordic_st in %s (the linker keeps them only when main calls the test)' % argv[1])
        return 1
    mb, el, ez, n = model_sweep()
    print('cordic_st_test: (m) the model against cmath.polar, %d cases: the largest error %.3f count (length), %.3f (angle); '
          'its own bound 0.5; the chip\'s, over the bound, ND 3 (unproved on the chip)' % (n, el, ez))
    bad += mb[:5]
    same, rows = table_same()
    print('cordic_st_test: (t) z_cordic_st.c\'s table, %d rows: %s' % (rows, 'cordic_st_gen.py\'s' if same else 'NOT cordic_st_gen.py\'s  <- FAIL'))
    if not same or rows != N: bad.append('the table')
    a = run(argv[1])
    want = [ic.cordic_vec(0x62, x << 8, y << 8, 0) for x, y, _ in gen.VECTORS]
    assert gen.TOL == 4             # (the controls below are written for 4)
    ok = (a['status'] == RAN and all(a['r'][i] == (want[i][0], want[i][2]) for i in range(N)) and (a['turns'] >> 16) >= 1
          and (a['turns'] & 0xFFFF) >= N and a['con'] == 0x6A and not a['ram'] and not a['per'])
    print('cordic_st_test: (r) the run: status 0x%08X, turns %d (the largest %d), %d cycles, CON 0x%02X after, other RAM %s, '
          'other peripherals %s, the results the model\'s: %s%s'
          % (a['status'], a['turns'] & 0xFFFF, a['turns'] >> 16, a['cyc'], a['con'], a['ram'][:4] or 'none', a['per'] or 'none',
             all(a['r'][i] == (want[i][0], want[i][2]) for i in range(N)), '' if ok else '  <- FAIL'))
    if not ok: bad.append('the run')
    V = [(x, y) for x, y, _ in gen.VECTORS]
    for tag, pert, want_bits in (('c1 the angle +5 on vector 4', {V[4]: (0, 5)}, 1 << 4),
                                 ('c2 the length +5 on vector 9', {V[9]: (5, 0)}, 1 << 9),
                                 ('c2\' the angle -5 at pi (vector 2, the wrap)', {V[2]: (0, -5)}, 1 << 2),
                                 ('c1\' vector 12 at the bound (627) +5 on the length', {V[12]: (5, 0)}, 1 << 12),
                                 ('c1\'\' the length -5 on vector 11 (X = 1)', {V[11]: (-5, 0)}, 1 << 11),
                                 ('c3 vector 13 (under the bound) +100', {V[13]: (100, 100)}, 0),
                                 ('c3\' the angle +4 and the length -4 on vector 4 (inside ND 3: 4 counts)', {V[4]: (-4, 4)}, 0),
                                 ('c3\'\' the angle -1 at pi (vector 2): across the wrap, inside', {V[2]: (0, -1)}, 0),
                                 ('c6 X = 0 (vector 1): the angle +1000, not judged', {V[1]: (0, 1000)}, 0),
                                 ('c6\' X = 0 (vector 3): the length +5, judged', {V[3]: (5, 0)}, 1 << 3)):
        c = run(argv[1], perturb=pert)
        got = c['status'] & 0xFFFF
        good = (c['status'] & 0xFFFF0000) == RAN and got == want_bits
        print('cordic_st_test: %s: status 0x%08X (want bits 0x%04X)%s' % (tag, c['status'], want_bits, '' if good else '  <- FAIL'))
        if not good: bad.append(tag)
    c = run(argv[1], busy=True, garbage=True)
    good = c['status'] == (RAN | TIMEOUT | 0xFFFF) and all(r == (0, 0) for r in c['r'])
    print('cordic_st_test: c4 the busy bit forced: status 0x%08X, %d cycles, results all 0: %s%s'
          % (c['status'], c['cyc'], all(r == (0, 0) for r in c['r']), '' if good else '  <- FAIL'))
    if not good: bad.append('c4')
    c = run(argv[1], garbage=True)
    print('cordic_st_test: c5 garbage in every field before the run: status 0x%08X after%s' % (c['status'], '' if c['status'] == RAN else '  <- FAIL'))
    if c['status'] != RAN: bad.append('c5')
    c = run(argv[1], garbage=True, limit=60)
    good = c['halted'] and c['status'] == 0
    print('cordic_st_test: c5\' the run stopped after 60 instructions (a reset in the middle): halted %s, status 0x%08X: '
          '"not run"%s' % (c['halted'], c['status'], '' if good else '  <- FAIL'))
    if not good: bad.append('c5\'')
    calls, first, out, lits, reg = elf_order(argv[1])
    who = calls.get('cordic_selftest', [])
    en = sorted(set(calls.get('motor_enable_pwm', [])))
    st = first.get('cordic_selftest', 1 << 40)
    seen, hw, blind = before_test(out, lits, reg, st)
    every, _, _ = before_test(out, lits, reg, 1 << 40)       # the control: all of main's calls reach the controller
    if 'ebike_app_controller' not in every:
        print('cordic_st_test: (e) CONTROL: main\'s calls followed to the end do not reach ebike_app_controller  <- FAIL')
        bad.append('(e) control')
    print('cordic_st_test: (e) before the test main reaches %d functions: %d load the NVIC set-enable or SysTick address '
          '%s, %d call through a register %s, the controller among them: %s' % (len(seen), len(hw), hw, len(blind), blind,
                                                                            'ebike_app_controller' in seen))
    # (a marker not found fails: a check that cannot run fails)
    order_ok = who == ['main'] and 'nvic' in first and 'systick' in first and st < first['nvic'] and st < first['systick'] \
        and en == ['ebike_app_controller'] and not hw and not blind and 'ebike_app_controller' not in seen
    print('cordic_st_test: (e) cordic_selftest called by %s, at 0x%X; main\'s first load of the NVIC set-enable / SysTick '
          'address at %s / %s; motor_enable_pwm called by %s%s' % (who, st, hex(first.get('nvic', 0)), hex(first.get('systick', 0)),
                                                                  en, '' if order_ok else '  <- FAIL'))
    if not order_ok: bad.append('(e)')
    print('cordic_st_test: %s' % ('FAIL: ' + '; '.join(bad) if bad else 'ALL OK'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
