#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fault_off_test.py - M43a's handler on the emulator (m0emu.py), entered as the processor enters it: the eight words
stacked, LR = EXC_RETURN, IPSR = the exception number. A model of PORT0 records every peripheral access in order.

Checked, per case:
  - the accesses, exactly and in this order: PORT0.IN read; IOCR0 written 0; IOCR8 read, written with its low half 0
    and its high half kept; HWSEL read, written with P0.0-P0.3 / P0.8 / P0.9's fields 0 and the rest kept; at least
    640 cycles (20 us at 32 MHz) after the IOCR8 write, PORT0.IN read again. No other peripheral access;
  - interrupts off (CPSID) before the first access; the release (the IOCR8 write) within 40 cycles of the entry;
  - nothing written to RAM outside the 32-byte mark (no stack use);
  - it ends in a branch to itself;
  - the mark: magic, ~magic, the count (+1 on a valid mark, 1 otherwise), IPSR, the stacked PC / xPSR (0 when the
    stack pointer is outside SRAM; PSP when EXC_RETURN says so), PORT0.IN before and after.
Cases: a HardFault on MSP; the same again (count 2); an invalid mark (count 1); a magic with a wrong complement
(count 1); SP above SRAM; SP below SRAM; a fault on PSP; an unexpected interrupt (IPSR 16 + 25).

usage:
  fault_off_test.py REPO                 the handler assembled alone from REPO/fault_off.S, plus its mutations (each
                                         must FAIL)
  fault_off_test.py REPO --elf IMAGE.elf the handler in a built image (433 / 437): the same cases, no mutations
"""
import os
import random
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m0emu  # noqa: E402
import safe_rm  # noqa: E402  the one way a folder of ours is removed

PORT0 = 0x40040000
IOCR0, IOCR8, IN, HWSEL = PORT0 + 0x10, PORT0 + 0x18, PORT0 + 0x24, PORT0 + 0x74
IOCR0_INIT, IOCR8_INIT, HWSEL_INIT = 0xB8B8A8A8, 0x9080A8A8, 0x005A0AFF
IN_DRIVEN, IN_RELEASED = 0x00000205, 0x00001000
MAGIC = 0x48464D4B

LDS = """
SECTIONS {
  .fault_off_text 0x10001000 : { *(.fault_off_text) }
  .fault_mark 0x20003FDC (NOLOAD) : { *(.fault_mark) }
}
"""


class Port0:
    def __init__(self, emu_ref):
        self.regs = {IOCR0: IOCR0_INIT, IOCR8: IOCR8_INIT, HWSEL: HWSEL_INIT}
        self.log = []
        self.emu = emu_ref

    def read(self, a, n, emu):
        if a == IN:
            released = self.regs[IOCR0] == 0 and (self.regs[IOCR8] & 0xFFFF) == 0
            v = IN_RELEASED if released else IN_DRIVEN
        elif a in self.regs:
            v = self.regs[a]
        else:
            v = 0
        self.log.append(('r', a, v, emu.cycles))
        return v

    def write(self, a, n, v, emu):
        self.log.append(('w', a, v, emu.cycles))
        if a in self.regs:
            self.regs[a] = v


def run_case(elf, handler, mark, case):
    emu = m0emu.Emu(elf, None)
    port = Port0(emu)
    emu.periph = port
    # the mark's prior content
    prior = case.get('mark')
    if prior is not None:
        for i, w in enumerate(prior):
            emu.wr(mark + 4 * i, 4, w)
    sp = case['sp']
    frame = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, case.get('pc', 0x10002345), case.get('xpsr', 0x01000003)]
    stack_ram = case.get('stack_in_ram', True)
    if stack_ram:
        for i, w in enumerate(frame):
            emu.wr(sp + 4 * i, 4, w)
    ram_before = bytes(emu.ram)
    emu.r = [0] * 16
    emu.r[13] = sp if case.get('lr', 0xFFFFFFF9) == 0xFFFFFFF9 else 0x20000800
    emu.r[14] = case.get('lr', 0xFFFFFFF9)
    emu.r[15] = handler & ~1
    emu.sysreg = {5: case['ipsr'], 8: sp if case.get('lr', 0xFFFFFFF9) == 0xFFFFFFF9 else 0x20000800,
                  9: sp if case.get('lr', 0xFFFFFFF9) == 0xFFFFFFFD else 0x20000900}
    first_access_primask = None
    loops = None
    for _ in range(20000):
        pc = emu.r[15]
        n_log = len(port.log)
        emu.step()
        if first_access_primask is None and len(port.log) > n_log:
            first_access_primask = emu.primask if n_log == 0 else first_access_primask
        if emu.r[15] == pc:                    # a branch to itself
            loops = pc
            break
    errs = []
    if loops is None:
        errs.append('does not end in a branch to itself')
    if first_access_primask != 1:
        errs.append('interrupts not off before the first port access')
    exp = [('r', IN), ('w', IOCR0, 0), ('r', IOCR8), ('w', IOCR8, IOCR8_INIT & 0xFFFF0000), ('r', HWSEL),
           ('w', HWSEL, HWSEL_INIT & 0xFFF0FF00), ('r', IN)]
    got = [(k, a) if k == 'r' else (k, a, v) for k, a, v, c in port.log]
    if got != exp:
        errs.append('port accesses %s, expected %s' % ([tuple(hex(x) if isinstance(x, int) else x for x in g) for g in got],
                                                        [tuple(hex(x) if isinstance(x, int) else x for x in e) for e in exp]))
    else:
        t_release = port.log[3][3]
        t_read2 = port.log[6][3]
        if t_release > 40:
            errs.append('the release %d cycles after the entry (over 40)' % t_release)
        if t_read2 - t_release < 640:
            errs.append('the second read %d cycles after the release (under 640)' % (t_read2 - t_release))
        case['t_release'], case['t_settle'] = t_release, t_read2 - t_release
    # RAM: only the mark may change
    ram_after = bytes(emu.ram)
    changed = [i for i in range(len(ram_after)) if ram_after[i] != ram_before[i]]
    outside = [i for i in changed if not (mark - 0x20000000 <= i < mark - 0x20000000 + 32)]
    if outside:
        errs.append('RAM written outside the mark: %d bytes, first at %08x' % (len(outside), 0x20000000 + outside[0]))
    m = [emu.rd(mark + 4 * i, 4) for i in range(8)]
    in_sram = 0x20000000 <= sp <= 0x20003FE0
    exp_count = case['count']
    exp_mark = [MAGIC, (~MAGIC) & 0xFFFFFFFF, exp_count, case['ipsr'],
                frame[6] if in_sram else 0, frame[7] if in_sram else 0, IN_DRIVEN, IN_RELEASED]
    if m != exp_mark:
        errs.append('mark %s, expected %s' % ([hex(x) for x in m], [hex(x) for x in exp_mark]))
    return errs, m


def cases():
    rnd = random.Random(43)
    junk = [rnd.getrandbits(32) for _ in range(8)]
    valid5 = [MAGIC, (~MAGIC) & 0xFFFFFFFF, 5, 0, 0, 0, 0, 0]
    return [
        dict(name='HardFault, MSP, fresh mark (zeros)', sp=0x20000300, ipsr=3, count=1, mark=[0] * 8),
        dict(name='HardFault, MSP, a valid mark with count 5', sp=0x20000300, ipsr=3, count=6, mark=valid5),
        dict(name='random RAM in the mark (a cold power-on)', sp=0x20000300, ipsr=3, count=1, mark=junk),
        dict(name='magic right, complement wrong', sp=0x20000300, ipsr=3, count=1,
             mark=[MAGIC, MAGIC, 9, 0, 0, 0, 0, 0]),
        dict(name='SP above SRAM', sp=0x20003FE4, ipsr=3, count=1, mark=[0] * 8, stack_in_ram=False),
        dict(name='SP below SRAM', sp=0x1FFFFFE0, ipsr=3, count=1, mark=[0] * 8, stack_in_ram=False),
        dict(name='a fault on PSP (EXC_RETURN 0xFFFFFFFD)', sp=0x20000400, ipsr=3, count=1, mark=[0] * 8,
             lr=0xFFFFFFFD),
        dict(name='an unexpected interrupt (IRQ 14, USIC0_5)', sp=0x20000300, ipsr=16 + 14, count=1, mark=[0] * 8),
        dict(name='SVC', sp=0x20000300, ipsr=11, count=2, mark=[MAGIC, (~MAGIC) & 0xFFFFFFFF, 1, 3, 0, 0, 0, 0]),
    ]


def run_all(elf_path, quiet=False):
    elf = m0emu.Elf(elf_path)
    handler = elf.sym('Fault_Off_Handler')
    mark = elf.sym('fault_mark')
    if mark != 0x20003FDC:
        return ['the mark at %08x, not 0x20003FDC' % mark]
    bad = []
    for c in cases():
        errs, m = run_case(elf, handler, mark, c)
        if not quiet:
            print('  %-46s %s%s' % (c['name'], 'ok' if not errs else 'FAIL',
                                    ('  (release at %d cycles, settle %d)' % (c['t_release'], c['t_settle']))
                                    if 't_release' in c and not errs else ''))
        bad += ['%s: %s' % (c['name'], e) for e in errs]
    return bad


def veneers(elf_path):
    """every RAM veneer (startup_XMC1300.S: ldr r0, [pc, #n]; mov pc, r0) and the handler its literal names, as the
    image loads it; none may name Default_handler (the start-up's `b .`)"""
    elf = m0emu.Elf(elf_path)
    emu = m0emu.Emu(elf, None)
    by_addr = {}
    for n, (v, sz, typ) in elf.syms.items():
        if typ == 2 and not n.startswith('$'):
            by_addr.setdefault(v & ~1, []).append(n)
    dflt = elf.sym('Default_handler') & ~1
    fo = elf.syms['Fault_Off_Handler'][0] & ~1 if 'Fault_Off_Handler' in elf.syms else None
    rows, bad = [], []
    for n, (v, sz, typ) in sorted(elf.syms.items(), key=lambda x: x[1][0]):
        v &= ~1
        if not n.endswith('_Veneer') or not 0x2000000C <= v < 0x200000C0:
            continue
        h = emu.rd(v, 2)
        if (h & 0xFF00) != 0x4800 or emu.rd(v + 2, 2) != 0x4687:
            bad.append('%s at %08x is not ldr r0, [pc, #n]; mov pc, r0' % (n, v))
            continue
        lit = ((v + 4) & ~3) + 4 * (h & 0xFF)
        w = emu.rd(lit, 4)
        target = w & ~1
        names = by_addr.get(target, ['?'])
        kind = 'Fault_Off_Handler' if target == fo else ('DEFAULT_HANDLER' if target == dflt else 'own')
        if target == dflt or not w & 1 or names == ['?']:
            bad.append('%s -> %08x (%s)' % (n, w, 'Default_handler' if target == dflt else sorted(names, key=len)[0]))
        rows.append((n, lit, w, kind, sorted(names, key=len)[0]))
    return rows, bad


def build(src_dir, out_dir, text):
    with open(os.path.join(out_dir, 'fault_off.S'), 'w') as f:
        f.write(text)
    with open(os.path.join(out_dir, 'diag_variant.h'), 'w') as f:
        f.write('#define DIAG_FAULT_OFF 1\n')
    with open(os.path.join(out_dir, 'fo.ld'), 'w') as f:
        f.write(LDS)
    o = os.path.join(out_dir, 'fault_off.o')
    e = os.path.join(out_dir, 'fault_off.elf')
    r = subprocess.run(['arm-none-eabi-gcc', '-mcpu=cortex-m0', '-mthumb', '-c', '-I', out_dir, '-o', o,
                        os.path.join(out_dir, 'fault_off.S')], capture_output=True, text=True)
    if r.returncode:
        return None, r.stderr
    r = subprocess.run(['arm-none-eabi-ld', '-T', os.path.join(out_dir, 'fo.ld'), '-o', e, o], capture_output=True,
                       text=True)
    if r.returncode:
        return None, r.stderr
    return e, ''


MUTATIONS = [
    ('interrupts left on', '    cpsid i\n', '    nop\n'),
    ('IN not read before', '    ldr   r4, [r0, #P0_IN]              /* [6]', '    movs  r4, #0  /* [6]'),
    ('IOCR0 written 1', '    movs  r1, #0\n    str   r1, [r0, #P0_IOCR0]', '    movs  r1, #1\n    str   r1, [r0, #P0_IOCR0]'),
    ('IOCR0 at the wrong offset', '    .equ P0_IOCR0,       0x10', '    .equ P0_IOCR0,       0x14'),
    ('IOCR0 not written', '    str   r1, [r0, #P0_IOCR0]', '    nop'),
    ('IOCR8 shift 8', '    lsrs  r1, r1, #16\n    lsls  r1, r1, #16', '    lsrs  r1, r1, #8\n    lsls  r1, r1, #8'),
    ('IOCR8 not written', '    str   r1, [r0, #P0_IOCR8]           /* W', '    nop  /* W'),
    ('IOCR8 cleared whole', '    lsrs  r1, r1, #16\n    lsls  r1, r1, #16', '    movs  r1, #0\n    nop'),
    ('HWSEL mask wrong', '    .equ HWSEL_KEEP,     0xFFF0FF00', '    .equ HWSEL_KEEP,     0xFFFFFF00'),
    ('HWSEL not written', '    str   r1, [r0, #P0_HWSEL]', '    nop'),
    ('settle too short', '    .equ SETTLE_LOOPS,   160', '    .equ SETTLE_LOOPS,   100'),
    ('IN after not read', '    ldr   r5, [r0, #P0_IN]              /* [7]', '    movs  r5, #0  /* [7]'),
    ('PSP / MSP swapped', '    bne   2f\n    mrs   r1, msp', '    beq   2f\n    mrs   r1, msp'),
    ('SRAM top too high', '    .equ SRAM_FRAME_HI,  0x20003FE0', '    .equ SRAM_FRAME_HI,  0x20003FE4'),
    ('SRAM bottom too low', '    .equ SRAM_LO,        0x20000000', '    .equ SRAM_LO,        0x1FFFFFE0'),
    ('stacked PC from the wrong word', '    ldr   r6, [r1, #24]', '    ldr   r6, [r1, #20]'),
    ('count +2', '    adds  r2, r2, #1', '    adds  r2, r2, #2'),
    ('count kept on a bad complement', '    mvns  r3, r3\n    cmp   r3, r1\n    bne   5f', '    mvns  r3, r3\n    cmp   r3, r3\n    bne   5f'),
    ('IPSR not stored', '    str   r3, [r0, #12]', '    nop'),
    ('fields swapped', '    str   r4, [r0, #24]\n    str   r5, [r0, #28]', '    str   r5, [r0, #24]\n    str   r4, [r0, #28]'),
    ('complement not written', '    mvns  r3, r1\n    str   r3, [r0, #4]', '    mvns  r3, r1\n    nop'),
    ('a push (stack use)', '    cpsid i\n', '    cpsid i\n    push  {r4}\n'),
    ('returns instead of looping', '6:  b     6b', '6:  bx    lr'),
]


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    repo = argv[1]
    if '--elf' in argv:
        path = argv[argv.index('--elf') + 1]
        print('fault_off_test: the handler in %s' % os.path.basename(path))
        bad = run_all(path) if 'Fault_Off_Handler' in m0emu.Elf(path).syms else ['no Fault_Off_Handler (not an M43 image)']
        rows, vbad = veneers(path)
        n_fo = sum(1 for r in rows if r[3] == 'Fault_Off_Handler')
        print('  veneers: %d; %d -> Fault_Off_Handler, %d -> own handlers (%s), %d -> Default_handler'
              % (len(rows), n_fo, sum(1 for r in rows if r[3] == 'own'),
                 ', '.join('%s %s' % (r[0][:-7], r[4]) for r in rows if r[3] == 'own'),
                 sum(1 for r in rows if r[3] == 'DEFAULT_HANDLER')))
        bad += ['veneer ' + b for b in vbad]
        for b in bad:
            print('  FAIL ' + b)
        print('fault_off_test (elf): %s' % ('ALL OK' if not bad else 'FAIL'))
        return 1 if bad else 0
    src = open(os.path.join(repo, 'fault_off.S')).read()
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')     # scratch on disk, never in /tmp
    os.makedirs(base, exist_ok=True)
    tmp = tempfile.mkdtemp(prefix='fault_off_test_', dir=base)
    try:
        e, err = build(repo, tmp, src)
        if e is None:
            print('fault_off_test: the source does not assemble:\n' + err)
            return 1
        print('fault_off_test: the handler assembled alone from fault_off.S')
        bad = run_all(e)
        for b in bad:
            print('  FAIL ' + b)
        survived = []
        for name, old, new in MUTATIONS:
            if src.count(old) != 1:
                print('  mutation "%s": its anchor is not unique / missing' % name)
                survived.append(name + ' (anchor)')
                continue
            e2, err = build(repo, tmp, src.replace(old, new))
            if e2 is None:
                continue                       # does not assemble: caught
            if not run_all(e2, quiet=True):
                survived.append(name)
        print('  mutations: %d, caught %d%s' % (len(MUTATIONS), len(MUTATIONS) - len(survived),
                                                ('; SURVIVED: ' + ', '.join(survived)) if survived else ''))
        ok = not bad and not survived
        print('fault_off_test: %s' % ('ALL OK' if ok else 'FAIL'))
        return 0 if ok else 1
    finally:
        safe_rm.remove_tree(tmp, base)          # a refusal or an error is printed (AGENTS.md: never hidden)


if __name__ == '__main__':
    sys.exit(main(sys.argv))
