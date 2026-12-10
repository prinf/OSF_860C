#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""ram_equal.py - no RAM symbol of a base image moves in its successor, except by a stated shift (the review of
next-base B1, F4: the proof of B1's claim kept as a check, not as a hand-made table; C5 and G1 need the same check).

usage: ram_equal.py BASE.elf NEW.elf [--shift FROM:DELTA ...] [--new NAME ...] [--gone NAME ...] [--show]
  - every data symbol in RAM (nm kinds b B d D, 0x20000000 ... 0x20003FFF, not the linker script's own) of BASE
    exists in NEW, paired by name (a static's ".N" suffix dropped; several of one name paired in address order);
  - its NEW address is its BASE address + DELTA of the last --shift whose FROM <= the BASE address (none: 0);
  - a symbol only in NEW is allowed when it is a BSS_TAIL member (bss_tail.py's table) or named by --new;
    a symbol only in BASE is a failure, unless named by --gone (which then fails on a symbol that is still there).
--show prints the deltas found (address ranges and counts), to state a pair's shift from data.
exit 1 on a failure.
"""
import argparse
import collections
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # python3 -I: the tool's own folder
import osftools  # noqa: E402
import bss_tail  # noqa: E402

RAM = (0x20000000, 0x20004000)
LD = osftools.LINKER_LD
# the linker script's own symbols (Heap_Bank1_Start, ...): places, not variables - read from linker.ld, not listed here
SCRIPT_SYMS = set(re.findall(r'^\s*(\w+)\s*=', open(LD).read(), re.M))


def ram_syms(elf):
    g = collections.defaultdict(list)
    for name, s in osftools.nm_syms(elf).items():
        if s.kind in 'bBdD' and RAM[0] <= s.addr < RAM[1] and name not in SCRIPT_SYMS and not name.startswith('__'):
            g[re.sub(r'\.\d+$', '', name)].append(s.addr)
    return {n: sorted(a) for n, a in g.items()}


def compare(base, new, shifts, allowed_new, gone=()):
    b, n = ram_syms(base), ram_syms(new)
    fails, deltas = [], collections.Counter()
    for name in gone:
        if name not in b or name in n:
            fails.append('%s: --gone, but %s' % (name, 'not in the base' if name not in b else 'still in the new image'))
    for name, addrs in sorted(b.items()):
        if name in gone:
            continue
        got = n.get(name, [])
        if len(got) != len(addrs):
            fails.append('%s: %d in the base, %d in the new image' % (name, len(addrs), len(got)))
            continue
        for a, a2 in zip(addrs, got):
            want = a + ([d for f, d in shifts if f <= a] or [0])[-1]
            deltas[a2 - a] += 1
            if a2 != want:
                fails.append('%s: 0x%08X -> 0x%08X (want 0x%08X)' % (name, a, a2, want))
    extra = sorted(set(n) - set(b) - set(allowed_new))
    fails += ['%s: only in the new image (not a BSS_TAIL member, not --new)' % e for e in extra]
    return fails, deltas, sum(len(v) for v in b.values())


def main():
    ap = argparse.ArgumentParser(usage=__doc__)
    ap.add_argument('base')
    ap.add_argument('new')
    ap.add_argument('--shift', action='append', default=[], help='FROM:DELTA (hex or decimal)')
    ap.add_argument('--new', action='append', default=[], dest='allowed')
    ap.add_argument('--gone', action='append', default=[])
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args()
    shifts = sorted((int(f, 0), int(d, 0)) for f, d in (s.split(':') for s in a.shift))
    allowed = [m[1] for m in bss_tail.TAIL] + a.allowed
    fails, deltas, count = compare(a.base, a.new, shifts, allowed, a.gone)
    name = '%s -> %s' % (os.path.basename(a.base), os.path.basename(a.new))
    if a.show:
        print('  deltas: %s' % ', '.join('%+d x %d' % (d, c) for d, c in sorted(deltas.items())))
    for f in fails[:12]:
        print('  FAIL: ' + f)
    if len(fails) > 12:
        print('  ... %d more' % (len(fails) - 12))
    print('ram_equal: %s: %s' % (name, ('ALL OK - %d RAM symbols, %s' % (count, ', '.join('%+d x %d' % (d, c)
                                         for d, c in sorted(deltas.items())))) if not fails else '%d FAILED' % len(fails)))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
