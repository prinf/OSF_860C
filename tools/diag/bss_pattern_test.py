#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bss_pattern_test.py - the review of next-base B1, F1 / F2: linker.ld's .bss statement, linked on its own.

linker.ld's `.bss (NOLOAD) : { ... } > SRAM` statement and its ASSERT (f) lines are taken VERBATIM and linked (with
the build's toolchain) around one object that holds, in a scrambled input order: a plain .bss variable, a compiler-style
.bss.<name>, the names the old pattern let escape (.bss.1x, .bss.9, the bare ".bss."), and three tail members
.bss.0_tail.03 / .01 / .02. It must hold:
  - every variable lies inside [__bss_start, __bss_end) (the start-up zeroes that range), and no output section but
    .bss is named .bss*;
  - the tail members are the end of .bss, at rising addresses in the order of their numbers, after every other one.
Controls (each must FAIL): the old pattern (F1's hole), the tail not sorted by name (F2), the old tail name.
usage: bss_pattern_test.py      exit 1 on a failure
"""
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # python3 -I: the tool's own folder
import osftools  # noqa: E402

WORK = os.path.join(osftools.HERE, 'bsspattern_build')    # overwritten by each run, never removed (*_build/ is ignored)
LD = osftools.LINKER_LD
NEW_PATTERN = '* (.bss.[!0-9]* .bss[!.]* .bss.[1-9]* .bss.);'
NEW_TAIL = '* (SORT_BY_NAME(.bss.0*));'
CONTROLS = (
    ('the old pattern (F1)', NEW_PATTERN, '* (.bss.[!0-9]* .bss[!.]*);'),
    ('the tail not sorted (F2)', NEW_TAIL, '* (.bss.0*);'),
    ('the old tail name', NEW_TAIL, '* (.bss.0_tail);'),
)
# (section, symbol, size) in the object's order: the tail's members deliberately out of their numbers' order
VARS = (('.bss.0_tail.03', 't03', 1), ('.bss.zz_name', 'v_name', 4), ('.bss.0_tail.01', 't01', 2), ('.bss.1x', 'v_1x', 4),
        ('.bss.9', 'v_9', 4), ('.bss.', 'v_bare', 4), ('.bss.0_tail.02', 't02', 1), ('.bss', 'v_plain', 4))


def script_parts(text):
    i = text.index('    .bss (NOLOAD) :')
    j = text.index('} > SRAM', i) + len('} > SRAM')
    asserts = re.findall(r'^    ASSERT\([^;]*?"next base \(f\)[^"]*"\)$', text, re.M | re.S)
    if not asserts:
        raise SystemExit('bss_pattern_test: no ASSERT (f) in linker.ld')
    return text[i:j], asserts


def link(work, bss, asserts):
    asm = os.path.join(work, 'v.s')
    with open(asm, 'w') as f:
        for sec, sym, size in VARS:
            f.write('    .section "%s","aw",%%nobits\n    .global %s\n%s:\n    .space %d\n' % (sec, sym, sym, size))
    obj, elf, ld = (os.path.join(work, n) for n in ('v.o', 'v.elf', 'v.ld'))
    subprocess.run([osftools.tool('arm-none-eabi-as'), '-mcpu=cortex-m0', '-mthumb', '-o', obj, asm], check=True)
    with open(ld, 'w') as f:
        f.write('MEMORY { SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x4000 }\nSECTIONS\n{\n%s\n%s\n}\n'
                % (bss, '\n'.join(asserts)))
    r = subprocess.run([osftools.tool('arm-none-eabi-ld'), '-T', ld, '-o', elf, obj], capture_output=True, text=True)
    return elf if r.returncode == 0 else 'the link fails: ' + r.stderr.strip().splitlines()[-1]


def verdict(elf):
    sec = [l.split(']', 1)[1].split()[0] for l in osftools.run('arm-none-eabi-readelf', ['-SW', elf]).splitlines()
           if l.strip().startswith('[') and ']' in l and l.split(']', 1)[1].split()]
    extra = [n for n in sec if n.startswith('.bss') and n != '.bss']
    if extra:
        return 'output section(s) %s outside .bss (not zeroed)' % ', '.join(extra)
    s = osftools.nm_syms(elf)
    b0, b1, t0 = s['__bss_start'].addr, s['__bss_end'].addr, s['__bss_tail_start'].addr
    out = [sym for _, sym, _ in VARS if not (b0 <= s[sym].addr < b1)]
    if out:
        return '%s outside [__bss_start, __bss_end)' % ', '.join(out)
    tail = [s['t01'].addr, s['t02'].addr, s['t03'].addr]
    if not (t0 <= tail[0] < tail[1] < tail[2]):
        return 'the tail members are not at rising addresses in their numbers\' order: %s' % ', '.join('0x%08X' % a for a in tail)
    others = [sym for _, sym, _ in VARS if not sym.startswith('t') and s[sym].addr >= t0]
    if others:
        return '%s inside the tail' % ', '.join(others)
    return None


def run(text, tag):
    bss, asserts = script_parts(text)
    work = os.path.join(WORK, tag)
    os.makedirs(work, exist_ok=True)
    r = link(work, bss, asserts)
    return r if not r.endswith('.elf') else verdict(r)


def main():
    text = open(LD).read()
    for need in (NEW_PATTERN, NEW_TAIL):
        if text.count(need) != 1:
            raise SystemExit('bss_pattern_test: FAIL: linker.ld does not hold %r once' % need)
    bad = 0
    r = run(text, 'as-is')
    print('  linker.ld as it is          %s' % ('ok: every variable inside .bss, the tail last and in order' if r is None else 'FAIL: ' + r))
    bad += r is not None
    for k, (what, old, new) in enumerate(CONTROLS):
        r = run(text.replace(old, new), 'control%d' % k)
        print('  control: %-24s %s' % (what, 'caught (%s)' % r if r else 'NOT CAUGHT'))
        bad += r is None
    print('bss_pattern_test: %s' % ('ALL OK' if not bad else '%d FAILED' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
