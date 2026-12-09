#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""m43_diff.py - M43's proof that an image differs from its base only where M43 says (the fault handler, the reset on
lockup at boot, the identity text, the mark's section), by a NORMALISED comparison of the two elfs:

  1. every function (FUNC symbols in .text, .ram_code, .VENEER_Code), disassembled by arm-none-eabi-objdump, with every
     address replaced by the symbol it falls in (symbol + offset), so that code which only moved compares equal. The
     literal pools' words are mapped the same way, and a pc-relative load is compared by the word it loads;
  2. every data object (OBJECT symbols): RAM objects at the same address with the same size; flash objects (rodata)
     with the same bytes, words that are addresses mapped to symbols as above;
  3. the initial RAM images (.data, .ram_code, .VENEER_Code) word by word, normalised the same way.

usage: m43_diff.py BASE.elf IMAGE.elf [--allow NAME[,NAME...]] [--l2-clamp]
  The allowed differences (default: M43's) are printed as ALLOWED; anything else as DIFF, and the exit code is 1.
  The default allowed set: functions main (the lockup reset's store) and Fault_Off_Handler (new); objects diag_ident
  (the identity text) and fault_mark (new). New symbols that are aliases of Fault_Off_Handler (the 27 names) are
  listed, not counted as differences.
"""
import difflib
import re
import subprocess
import sys

OBJDUMP = 'arm-none-eabi-objdump'
NM = 'arm-none-eabi-nm'
DEFAULT_ALLOW = {'Fault_Off_Handler', 'diag_ident', 'fault_mark'}
# T1 (review of M43, 2026-12-09): main may differ ONLY by M43b's store, inserted once, as built in 433 / 437
# (SCU_RESET->RSTSET = LCKEN: 0x400 to 0x40010404), its literal, and the branch offsets that move behind them.
# Without the insertion, or with anything else changed in main, the diff FAILS.
MAIN_INSERT = ['movs r2, #128', 'ldr r3, =0x40010400', 'lsls r2, r2, #3', 'str r2, [r3, #4]']
MAIN_LITERAL = ['.word 0x40010400']
BRANCH_TARGET = re.compile(r'\bmain\+\d+\b')
# the M43 generation's L2 images (441 / 445 against 417 / 421, --l2-clamp): diag_l2_cap_begin may differ ONLY by the
# cap_slot clamp (diag.c: *slot = cap_slot & 1u, the image review's K06), compiled as one 'ands' inserted, an alignment
# nop before the literal pool dropped, and branch offsets inside the function moved behind them
CLAMP_FUNC = 'diag_l2_cap_begin'
CLAMP_INSERT = re.compile(r'^ands r\d, r\d$')
CLAMP_TARGET = re.compile(r'\bdiag_l2_cap_begin\+\d+\b')
# a function holding the L2 slot header's (build id << 16 | version) word (diag.c's L2 capture header, inlined into
# diag_task): it may differ ONLY in that word, from the base's id to the image's, with the low half the same
BUILD_WORD_FUNCS = {'diag_task'}


def check_main(xa, xb):
    """(ok, text): main in BASE (xa) and IMAGE (xb), as normalised instruction lists"""
    ops = [op for op in difflib.SequenceMatcher(None, xa, xb, autojunk=False).get_opcodes() if op[0] != 'equal']
    ins_code = ins_lit = 0
    for tag, i1, i2, j1, j2 in ops:
        if tag == 'insert' and xb[j1:j2] == MAIN_INSERT:
            ins_code += 1
        elif tag == 'insert' and xb[j1:j2] == MAIN_LITERAL:
            ins_lit += 1
        elif tag == 'replace' and (i2 - i1) == (j2 - j1) and all(
                BRANCH_TARGET.search(x) and BRANCH_TARGET.sub('main+N', x) == BRANCH_TARGET.sub('main+N', y)
                for x, y in zip(xa[i1:i2], xb[j1:j2])):
            pass                                    # a branch whose target moved behind the insertion
        else:
            return False, 'main: a difference other than the LCKEN store: %s BASE[%d:%d] %s -> IMAGE[%d:%d] %s' % (
                tag, i1, i2, xa[i1:i2], j1, j2, xb[j1:j2])
    if ins_code != 1 or ins_lit != 1:
        return False, 'main: the LCKEN store inserted %d time(s), its literal %d time(s) (want 1 and 1)' % (ins_code, ins_lit)
    moved = sum(1 for op in ops if op[0] == 'replace')
    return True, 'main: exactly the LCKEN store (4 instructions + its literal), %d branch offset(s) moved' % moved


def check_clamp(xa, xb):
    """(ok, text): diag_l2_cap_begin in BASE (xa) and IMAGE (xb): exactly one 'ands' inserted, at most one nop dropped,
    branch offsets moved; nothing else"""
    ops = [op for op in difflib.SequenceMatcher(None, xa, xb, autojunk=False).get_opcodes() if op[0] != 'equal']
    ins = nops = 0
    for tag, i1, i2, j1, j2 in ops:
        if tag == 'insert' and j2 - j1 == 1 and CLAMP_INSERT.match(xb[j1]):
            ins += 1
        elif tag == 'delete' and xa[i1:i2] == ['nop']:
            nops += 1
        elif tag == 'replace' and (i2 - i1) == (j2 - j1) and all(
                CLAMP_TARGET.search(x) and CLAMP_TARGET.sub('F+N', x) == CLAMP_TARGET.sub('F+N', y)
                for x, y in zip(xa[i1:i2], xb[j1:j2])):
            pass
        else:
            return False, '%s: a difference other than the clamp: %s BASE[%d:%d] %s -> IMAGE[%d:%d] %s' % (
                CLAMP_FUNC, tag, i1, i2, xa[i1:i2], j1, j2, xb[j1:j2])
    if ins != 1 or nops > 1:
        return False, '%s: the clamp\'s ands inserted %d time(s), nops dropped %d (want 1 and at most 1)' % (CLAMP_FUNC, ins, nops)
    # the clamp's operand: the register the ands masks with must hold 1 (movs rN, #1 earlier in the function)
    k = next(j for j, x in enumerate(xb) if CLAMP_INSERT.match(x))
    src = xb[k].split(', ')[1]
    if ('movs %s, #1' % src) not in xb[:k]:
        return False, '%s: the inserted %s masks with %s, which is not set to 1 before it' % (CLAMP_FUNC, xb[k], src)
    return True, '%s: exactly the cap_slot clamp (%s, the mask 1), %d nop dropped' % (CLAMP_FUNC, xb[k], nops)


def clamp_verdict(fa, fb):
    """--l2-clamp (the delta review of 441-453): the clamp is REQUIRED, not only allowed - diag_l2_cap_begin must be
    in both images and differ exactly by it; equal (no clamp) or missing FAILS"""
    if CLAMP_FUNC not in fa or CLAMP_FUNC not in fb:
        return False, '%s: missing in %s, but --l2-clamp REQUIRES the clamp' % (CLAMP_FUNC, 'BASE' if CLAMP_FUNC not in fa else 'IMAGE')
    if fa[CLAMP_FUNC] == fb[CLAMP_FUNC]:
        return False, '%s: the same in both images - the cap_slot clamp is MISSING (--l2-clamp requires it)' % CLAMP_FUNC
    return check_clamp(fa[CLAMP_FUNC], fb[CLAMP_FUNC])


def build_id(img):
    m = re.search(rb'OSF860C-DIAG build=(\d+) ', img.raw)
    return int(m.group(1)) if m else None


def check_build_word(name, xa, xb, ida, idb):
    if len(xa) != len(xb) or ida is None or idb is None:
        return False, None
    num = re.compile(r'0x[0-9a-f]+')
    d = [(x, y) for x, y in zip(xa, xb) if x != y]
    for x, y in d:
        nx, ny = num.findall(x), num.findall(y)
        if num.sub('N', x) != num.sub('N', y) or len(nx) != len(ny):
            return False, None
        for u, v in zip(nx, ny):
            u, v = int(u, 16), int(v, 16)
            if u != v and not (u >> 16 == ida and v >> 16 == idb and (u & 0xFFFF) == (v & 0xFFFF)):
                return False, None
    return True, 'function %s: differs only in the slot header\'s build id word (%d -> %d): %s' % (
        name, ida, idb, '; '.join('[%s] / [%s]' % xy for xy in d))


def selftest_clamp():
    base = ['push {r4, r5, r6, lr}', 'movs r4, r0', 'beq.n diag_l2_cap_begin+36', 'movs r0, #1', 'uxtb r3, r3',
            'strb r3, [r4, #0]', 'pop {r4, r5, r6, pc}', 'nop', '.word 0x1']
    img = ['push {r4, r5, r6, lr}', 'movs r4, r0', 'beq.n diag_l2_cap_begin+38', 'movs r0, #1', 'uxtb r3, r3',
           'ands r3, r0', 'strb r3, [r4, #0]', 'pop {r4, r5, r6, pc}', '.word 0x1']
    return [('clamp as built', base, img, True), ('clamp missing', base, base, False),
            ('clamp twice', base, img[:5] + ['ands r3, r0'] + img[5:], False),
            ('clamp mask not 1', base, [x.replace('movs r0, #1', 'movs r0, #3') for x in img], False),
            ('clamp plus another change', base, [x.replace('strb r3, [r4, #0]', 'strb r3, [r4, #1]') for x in img], False)]


def selftest_main():
    base = ['push {r4, lr}', 'bl foo', 'cmp r0, #0', 'bne.n main+20', 'movs r0, #1', 'b.n main+8', 'pop {r4, pc}',
            '.word 0x12345678']
    img = base[:2] + MAIN_INSERT + ['cmp r0, #0', 'bne.n main+28', 'movs r0, #1', 'b.n main+8', 'pop {r4, pc}',
                                    '.word 0x12345678'] + MAIN_LITERAL
    cases = [('as built', img, True), ('no insertion', base, False),
             ('the store value changed', [x.replace('#128', '#64') for x in img], False),
             ('the store missing its str', [x for x in img if x != 'str r2, [r3, #4]'], False),
             ('inserted twice', img[:2] + MAIN_INSERT + img[2:], False),
             ('the literal missing', img[:-1], False),
             ('another instruction changed', [x.replace('movs r0, #1', 'movs r0, #2') for x in img], False),
             ('a branch condition changed', [x.replace('bne.n', 'beq.n') for x in img], False),
             ('an extra instruction', img[:8] + ['nop'] + img[8:], False)]
    bad = [n for n, x, want in cases if check_main(base, x)[0] != want]
    clamp = selftest_clamp()
    bad += [n for n, xa, xb, want in clamp if check_clamp(xa, xb)[0] != want]
    # the flag REQUIRES the clamp (delta review): an image without it, or without the function, fails
    base_f = clamp[0][1]
    req = [('flag: image without the clamp', {CLAMP_FUNC: base_f}, {CLAMP_FUNC: list(base_f)}, False),
           ('flag: the function missing in the image', {CLAMP_FUNC: base_f}, {}, False),
           ('flag: image with the clamp', {CLAMP_FUNC: base_f}, {CLAMP_FUNC: clamp[0][2]}, True)]
    bad += [n for n, xa, xb, want in req if clamp_verdict(xa, xb)[0] != want]
    clamp = clamp + req
    w = ['ldr r2, =0x1a10002', 'movs r0, #1', '.word 0x1a10002']
    words = [('build word as built', w, [x.replace('0x1a10002', '0x1b90002') for x in w], True),
             ('build word, low half changed', w, [x.replace('0x1a10002', '0x1b90003') for x in w], False),
             ('build word, wrong id', w, [x.replace('0x1a10002', '0x1bd0002') for x in w], False),
             ('build word plus another change', w, [x.replace('0x1a10002', '0x1b90002').replace('#1', '#2') for x in w], False)]
    bad += [n for n, xa, xb, want in words if check_build_word('t', xa, xb, 417, 441)[0] != want]
    n_cases = len(cases) + len(clamp) + len(words)
    print('m43_diff --selftest: %d cases, %s' % (n_cases, 'ALL OK' if not bad else 'FAIL: ' + ', '.join(bad)))
    return 1 if bad else 0
# functions that hold the build id (diag.c: DIAG_BUILD_ID at :235, :661, :716, :743): allowed to differ ONLY in numbers,
# with the same instructions otherwise; every differing pair is printed
BUILD_ID_FUNCS = {'diag_boot', 'diag_ride_seal', 'diag_capture_header', 'diag_regp_init', 'diag_store_header'}
READELF = 'arm-none-eabi-readelf'


class Image:
    def __init__(self, path):
        self.path = path
        self.syms = []          # (addr, size, type, name)
        out = subprocess.run([NM, '-S', '-n', '--defined-only', path], capture_output=True, text=True, check=True).stdout
        for line in out.splitlines():
            f = line.split()
            if len(f) == 4:
                self.syms.append((int(f[0], 16), int(f[1], 16), f[2], f[3]))
            elif len(f) == 3:
                self.syms.append((int(f[0], 16), 0, f[1], f[2]))
        self.by_name = {}
        for a, s, t, n in self.syms:
            self.by_name.setdefault(n, (a, s, t))
        self.sized = sorted([x for x in self.syms if x[1] > 0 and not x[3].startswith('$')])
        self.sections = {}      # the LOADED sections only (CONTENTS): vma, size, file offset
        out = subprocess.run([OBJDUMP, '-h', path], capture_output=True, text=True, check=True).stdout.splitlines()
        for i, line in enumerate(out):
            f = line.split()
            if len(f) >= 7 and f[0].isdigit() and i + 1 < len(out) and 'CONTENTS' in out[i + 1]:
                self.sections[f[1]] = (int(f[3], 16), int(f[2], 16), int(f[5], 16))
        self.func_names = set()
        out = subprocess.run([READELF, '-sW', path], capture_output=True, text=True, check=True).stdout
        for line in out.splitlines():
            f = line.split()
            if len(f) >= 8 and f[3] == 'FUNC':
                self.func_names.add(f[7])
        self.raw = open(path, 'rb').read()
        self.funcs = self._disasm()

    def where(self, addr):
        """symbol + offset of an address, else the address itself as 'abs:0x...' (a constant, compared as is)"""
        best = None
        lo, hi = 0, len(self.sized)
        while lo < hi:
            mid = (lo + hi) // 2
            if self.sized[mid][0] <= addr:
                best = self.sized[mid]
                lo = mid + 1
            else:
                hi = mid
        if best and best[0] <= addr < best[0] + best[1]:
            return '%s+%d' % (best[3], addr - best[0])
        for a, s, t, n in self.syms:       # an exact address of an unsized symbol (a section start, a label)
            if a == addr and not n.startswith('$'):
                return n
        return None

    def norm_word(self, w):
        if 0x10001000 <= w < 0x10011000 or 0x20000000 <= w < 0x20004000:
            n = self.where(w & ~1)
            if n:
                return '&%s%s' % (n, '|1' if w & 1 else '')
            b = self.read(w, 16) if w < 0x20000000 else None
            if b is not None:            # an anonymous constant in flash (a string literal): by its content
                return '&flash[%s]' % (b.split(b'\0')[0] if b'\0' in b else b).hex()
        return '0x%x' % w

    def read(self, addr, n):
        for name, (vma, size, off) in self.sections.items():
            if vma <= addr and addr + n <= vma + size:
                return self.raw[off + addr - vma: off + addr - vma + n]
        return None

    def _disasm(self):
        funcs = {}
        for sec in ('.text', '.ram_code', '.VENEER_Code'):
            if sec not in self.sections:
                continue
            out = subprocess.run([OBJDUMP, '-d', '-j', sec, self.path], capture_output=True, text=True, check=True).stdout
            cur = None
            for line in out.splitlines():
                m = re.match(r'^([0-9a-f]{8}) <(.+)>:$', line)
                if m:
                    cur = m.group(2) if m.group(2) in self.func_names else None
                    if cur is not None:
                        funcs[cur] = []
                    continue
                m = re.match(r'^\s*([0-9a-f]+):\s+((?:[0-9a-f]{4} ?)+|[0-9a-f]{8})\s+(.*)$', line)
                if not m or cur is None:
                    continue
                addr = int(m.group(1), 16)
                text = m.group(3)
                funcs[cur].append(self._norm(addr, m.group(2).replace(' ', ''), text))
        return funcs

    def _norm(self, addr, raw, text):
        text = text.split('\t@')[0] if '\t@' in text else text
        text = re.sub(r'\s+', ' ', text.strip())
        # a .word in a literal pool: its value, mapped
        m = re.match(r'^\.word 0x([0-9a-f]+)', text)
        if m:
            return '.word ' + self.norm_word(int(m.group(1), 16))
        # pc-relative load: compare the loaded word, not the offset
        m = re.match(r'^ldr (r\d+), \[pc, #(\d+)\]', text)
        if m:
            ea = ((addr + 4) & ~3) + int(m.group(2))
            b = self.read(ea, 4)
            w = int.from_bytes(b, 'little') if b else None
            return 'ldr %s, =%s' % (m.group(1), self.norm_word(w) if w is not None else '?')
        # branches / calls / adr: the target as a symbol
        m = re.match(r'^(b\w*|bl|cb\w*|adr) (?:(r\d+), )?([0-9a-f]+) <.*>$', text)
        if m:
            tgt = int(m.group(3), 16)
            return '%s %s%s' % (m.group(1), (m.group(2) + ', ') if m.group(2) else '', self.where(tgt) or ('0x%x' % tgt))
        text = re.sub(r'([0-9a-f]{8}) <[^>]*>', lambda q: self.where(int(q.group(1), 16)) or q.group(1), text)
        return text


def main(argv):
    if '--selftest' in argv:
        return selftest_main()
    if len(argv) < 3:
        sys.exit(__doc__)
    allow = set(DEFAULT_ALLOW)
    if '--allow' in argv:
        allow = set(argv[argv.index('--allow') + 1].split(','))
    a, b = Image(argv[1]), Image(argv[2])
    bad, allowed = [], []
    fa, fb = a.funcs, b.funcs
    fault = b.by_name.get('Fault_Off_Handler')
    aliases = sorted(n for n, (ad, sz, t) in b.by_name.items() if fault and ad == fault[0] and n != 'Fault_Off_Handler')
    same_funcs = 0
    dflt = {a.by_name.get('Default_handler', (None,))[0], b.by_name.get('Default_handler', (None,))[0]}
    fault_path = {n for n, (ad, sz, t) in a.by_name.items() if ad in dflt and ad is not None}
    fault_path |= {n for n, (ad, sz, t) in b.by_name.items() if ad in dflt and ad is not None}
    fault_path |= set(aliases) | {'Default_handler'}
    num = re.compile(r'#?-?(0x[0-9a-f]+|\d+)')
    if '--l2-clamp' in argv and CLAMP_FUNC not in fa and CLAMP_FUNC not in fb:
        bad.append('%s: in neither image, but --l2-clamp REQUIRES the clamp' % CLAMP_FUNC)
    for name in sorted(set(fa) | set(fb)):
        if name in fault_path:
            allowed.append('fault-path name %s (Default_handler in BASE, Fault_Off_Handler in IMAGE)' % name)
            continue
        if name in BUILD_ID_FUNCS and name in fa and name in fb and fa[name] != fb[name] and len(fa[name]) == len(fb[name]):
            d = [(x, y) for x, y in zip(fa[name], fb[name]) if x != y]
            if all(num.sub('N', x) == num.sub('N', y) for x, y in d):
                allowed.append('function %s: differs only in %d number(s), the build id: %s' % (
                    name, len(d), '; '.join('[%s] / [%s]' % xy for xy in d)))
                continue
        if name == CLAMP_FUNC and '--l2-clamp' in argv:
            ok, msg = clamp_verdict(fa, fb)
            (allowed if ok else bad).append(msg)
            continue
        if name in BUILD_WORD_FUNCS and name in fa and name in fb and fa[name] != fb[name]:
            ok, msg = check_build_word(name, fa[name], fb[name], build_id(a), build_id(b))
            if ok:
                allowed.append(msg)
                continue
        if name == 'main' and name in fa and name in fb:
            ok, msg = check_main(fa[name], fb[name])
            (allowed if ok else bad).append(msg)
            continue
        if name not in fb:
            (allowed if name in allow else bad).append('function only in BASE: %s' % name)
        elif name not in fa:
            (allowed if name in allow else bad).append('function only in IMAGE: %s (%d instructions)' % (name, len(fb[name])))
        elif fa[name] != fb[name]:
            ops = [op for op in difflib.SequenceMatcher(None, fa[name], fb[name], autojunk=False).get_opcodes()
                   if op[0] != 'equal']
            parts = []
            for tag, i1, i2, j1, j2 in ops:
                parts.append('%s BASE[%d:%d] %s -> IMAGE[%d:%d] %s' % (tag, i1, i2, fa[name][i1:i2], j1, j2, fb[name][j1:j2]))
            msg = 'function %s: %d vs %d instructions; %s' % (name, len(fa[name]), len(fb[name]), ' | '.join(parts))
            (allowed if name in allow else bad).append(msg)
        else:
            same_funcs += 1
    # objects
    same_obj = 0
    oa = {n: (ad, s) for ad, s, t, n in a.sized if n not in a.func_names}      # every sized symbol that is not code
    ob = {n: (ad, s) for ad, s, t, n in b.sized if n not in b.func_names}
    for name in sorted(set(oa) | set(ob)):
        if name not in ob:
            (allowed if name in allow else bad).append('object only in BASE: %s' % name)
            continue
        if name not in oa:
            (allowed if name in allow else bad).append('object only in IMAGE: %s at 0x%x, %d B' % (name, ob[name][0], ob[name][1]))
            continue
        (ad1, s1), (ad2, s2) = oa[name], ob[name]
        if s1 != s2:
            (allowed if name in allow else bad).append('object %s: size %d vs %d' % (name, s1, s2))
            continue
        if ad1 >= 0x20000000 and ad1 != ad2:
            (allowed if name in allow else bad).append('RAM object %s moved: 0x%x -> 0x%x' % (name, ad1, ad2))
            continue
        x, y = a.read(ad1, s1), b.read(ad2, s2)
        if x is None and y is None:          # NOLOAD (.bss): address and size are all there is
            same_obj += 1
            continue
        if (x is None) != (y is None):
            bad.append('object %s: loaded in one image only' % name)
            continue
        if s1 % 4 == 0 and ad1 % 4 == 0 and ad2 % 4 == 0:
            nx = [a.norm_word(int.from_bytes(x[i:i + 4], 'little')) for i in range(0, s1, 4)]
            ny = [b.norm_word(int.from_bytes(y[i:i + 4], 'little')) for i in range(0, s2, 4)]
            eq = nx == ny
        else:
            eq = x == y
        if eq:
            same_obj += 1
        else:
            (allowed if name in allow else bad).append('object %s: content differs' % name)
    for line in allowed:
        print('ALLOWED  ' + line)
    for line in bad:
        print('DIFF     ' + line)
    print('aliases of Fault_Off_Handler in IMAGE: %d (%s)' % (len(aliases), ' '.join(aliases)))
    print('functions equal after normalisation: %d; objects equal: %d; allowed differences: %d; other differences: %d'
          % (same_funcs, same_obj, len(allowed), len(bad)))
    print('m43_diff: %s' % ('OK' if not bad else 'FAIL'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
