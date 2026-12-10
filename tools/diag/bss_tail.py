#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bss_tail.py - next base (477-F3, the hub's ruling of 2026-12-10): M44's start-path variables are the END of .bss.

linker.ld places the section .bss.0_tail last in .bss, between __bss_tail_start and __bss_tail_end, and its
ASSERT (f) fails the link otherwise. This repeats the check on the built images, by their symbol tables:
  - a START_SAFE image: the tail holds exactly start_safe_n, start_safe_main and the belt's static seen (seen.N), no
    other symbol lies at or above __bss_tail_start inside .bss, and ALIGN(__bss_tail_end, 4) == __bss_end;
  - any other image: the tail is empty and none of the three exists.
usage: bss_tail.py ELF [ELF ...]     exit 1 on a failure
"""
import os
import re
import subprocess
import sys

NM = '/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/arm-none-eabi-nm'
NAMES = ('start_safe_n', 'start_safe_main')


def syms(elf):
    out = subprocess.run([NM, '-S', elf], capture_output=True, text=True, check=True).stdout
    d = {}
    for line in out.split('\n'):
        f = line.split()
        if len(f) == 4:
            d[f[3]] = (int(f[0], 16), int(f[1], 16), f[2])
        elif len(f) == 3:
            d[f[2]] = (int(f[0], 16), 0, f[1])
    return d


def check(elf):
    s = syms(elf)
    for k in ('__bss_start', '__bss_end', '__bss_tail_start', '__bss_tail_end'):
        if k not in s:
            return 'no %s (linker.ld without the tail?)' % k
    b0, b1, t0, t1 = (s[k][0] for k in ('__bss_start', '__bss_end', '__bss_tail_start', '__bss_tail_end'))
    if ((t1 + 3) & ~3) != b1:
        return 'the tail ends at 0x%08X, .bss at 0x%08X: something follows the tail' % (t1, b1)
    data = {n: v for n, v in s.items() if v[2] in 'bBdD' and b0 <= v[0] < b1 and not n.startswith('__')}   # not the script's own
    in_tail = sorted(n for n, v in data.items() if v[0] >= t0)
    safe = 'start_safe_n' in s
    if not safe:
        if t1 != t0 or in_tail or 'start_safe_main' in s:
            return 'not a START_SAFE image, yet the tail holds %d B (%s)' % (t1 - t0, ', '.join(in_tail) or '-')
        return None
    want = set(NAMES)
    seen = [n for n in in_tail if re.fullmatch(r'seen(\.\d+)?', n)]
    if set(in_tail) != want | set(seen) or len(seen) != 1:
        return 'the tail holds %s, want start_safe_n, start_safe_main and one seen' % (', '.join(in_tail) or 'nothing')
    for n in in_tail:
        a, z, _ = data[n]
        if a + z > t1:
            return '%s at 0x%08X + %d runs past the tail\'s end 0x%08X' % (n, a, z, t1)
    below = [n for n, v in data.items() if v[0] < t0 and v[0] + v[1] > t0]
    if below:
        return '%s overlaps the tail' % ', '.join(below)
    return 'ok: the tail 0x%08X-0x%08X (%d B): %s' % (t0, t1, t1 - t0, ', '.join(
        '%s 0x%08X' % (n, data[n][0]) for n in sorted(in_tail, key=lambda n: data[n][0])))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    bad = 0
    for e in sys.argv[1:]:
        r = check(e)
        ok = r is None or r.startswith('ok')
        bad += not ok
        print('  %-52s %s' % (os.path.basename(e), 'ok: no tail (not a START_SAFE image)' if r is None else r if ok else 'FAIL: ' + r))
    print('bss_tail: %s' % ('ALL OK' if not bad else '%d FAILED' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
