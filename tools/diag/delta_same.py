#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""delta_same.py - 569 (the hub's ruling of 2026-12-13: "the drive untouched and proved so"): two built images, the base
(565, frozen at 14be74b4) and the delta (569), section by section from the ELF's bytes.

  EQUAL (must be, byte for byte, at the same address and size): .ram_code (ISR0, ISR1, POSIF, the RAM veneers),
      .VENEER_Code, .data.
  PLACED (no contents: the same address and size): .bss, .l2_ram (the ring, whose address ISR1 holds), Stack,
      .fault_mark, .no_init.
  LISTED (may differ, every differing 4-byte word printed with its symbol): .text (the vector table at its start among
      them) and .tqrec_code. The reader judges the list. A listed section may GROW AT ITS END (printed); it fails when its
      start moved or it shrank, and .text fails when its size changed at all (the rodata ISR0 reads follows the code).
  New sections in the delta are printed with their address and size.

usage: python3 -I delta_same.py BASE.elf DELTA.elf          exit 1 on any failure
"""
import bisect
import subprocess
import sys

EQUAL = ('.ram_code', '.VENEER_Code', '.data')
PLACED = ('.bss', '.l2_ram', 'Stack', '.fault_mark', '.no_init')
LISTED = ('.text', '.tqrec_code')
FIXED_SIZE = ('.text',)


def sections(elf):
    """name -> (addr, size, bytes) for every allocated section (bytes b'' for one without contents)"""
    out = subprocess.run(['arm-none-eabi-objdump', '-h', elf], capture_output=True, text=True, check=True).stdout.splitlines()
    sec = {}
    for i, l in enumerate(out):
        f = l.split()
        if len(f) >= 7 and f[0].isdigit():
            flags = out[i + 1]
            if 'ALLOC' in flags:
                sec[f[1]] = (int(f[3], 16), int(f[2], 16), 'CONTENTS' in flags)
    res = {}
    for name, (addr, size, contents) in sec.items():
        if not contents:
            res[name] = (addr, size, b'')
            continue
        b = subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', '--only-section=' + name, elf, '/dev/stdout'],
                           capture_output=True, check=True).stdout
        res[name] = (addr, size, b)
    return res


def symbols(elf):
    out = subprocess.run(['arm-none-eabi-nm', '-n', elf], capture_output=True, text=True, check=True).stdout.splitlines()
    s = []
    for l in out:
        f = l.split()
        if len(f) == 3 and f[1] in 'tTdDrRbB':
            s.append((int(f[0], 16), f[2]))
    return [a for a, _ in s], [n for _, n in s]


def where(syms, a):
    i = bisect.bisect_right(syms[0], a) - 1
    return '%s+0x%X' % (syms[1][i], a - syms[0][i]) if i >= 0 else '?'


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    A, B = sections(argv[1]), sections(argv[2])
    sb = symbols(argv[2])
    bad = []
    for n in EQUAL + PLACED + LISTED:                       # a check that cannot run fails
        if n not in A or n not in B:
            print('delta_same: %-13s missing in %s  <- FAIL' % (n, 'base' if n not in A else 'delta'))
            bad.append(n)
    seen = [n for n in EQUAL + PLACED if n in A and n in B]
    for n in seen:
        a, b = A.get(n), B.get(n)
        same = a is not None and b is not None and a == b
        print('delta_same: %-13s %s' % (n, ('EQUAL (0x%08X, %d B)' % a[:2]) if same else
                                        'DIFFERS: base %s, delta %s  <- FAIL' % (a and a[:2], b and b[:2])))
        if not same:
            bad.append(n)
    for n in LISTED:
        a, b = A.get(n), B.get(n)
        if a is None or b is None:
            continue
        if a[0] != b[0] or b[1] < a[1] or (n in FIXED_SIZE and b[1] != a[1]):
            print('delta_same: %-13s MOVED or RESIZED: base 0x%08X %d B, delta 0x%08X %d B  <- FAIL' % ((n,) + a[:2] + b[:2]))
            bad.append(n)
            continue
        diff = [o for o in range(0, a[1], 4) if a[2][o:o + 4] != b[2][o:o + 4]]
        grew = '' if b[1] == a[1] else '; GROWN AT ITS END by %d B (0x%08X ... 0x%08X, from %s)' % (
            b[1] - a[1], a[0] + a[1], a[0] + b[1] - 1, where(sb, a[0] + a[1]))
        print('delta_same: %-13s same start (0x%08X), the base\'s %d B: %d word(s) differ%s%s'
              % (n, a[0], a[1], len(diff), grew, ':' if diff else ''))
        for o in diff:
            print('    0x%08X %-36s %s -> %s' % (a[0] + o, where(sb, a[0] + o), a[2][o:o + 4].hex(), b[2][o:o + 4].hex()))
    for n in sorted(set(B) - set(A)):
        print('delta_same: %-13s NEW in the delta: 0x%08X, %d B' % ((n,) + B[n][:2]))
    print('delta_same: %s' % ('FAIL: ' + ', '.join(bad) if bad else 'ALL OK (the listed words are for the reader)'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
