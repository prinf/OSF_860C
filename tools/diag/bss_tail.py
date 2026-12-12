#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bss_tail.py - next base (477-F3; the review of B1, F1 / F2 / F3): the variables defined with diag.h's BSS_TAIL(nn) are
the END of .bss, in the order of their numbers, and nothing named .bss* leaves .bss.

linker.ld sorts the sections .bss.0_tail.nn by name last in .bss, between __bss_tail_start and __bss_tail_end; its
ASSERT (f) checks each member is inside. This repeats the check on the built images, by their symbol tables:
  - TAIL below is THE list of members (number, name, group). A group is all or nothing in an image; the tail holds
    exactly the members of the groups the image has, at rising addresses in the order of their numbers, no other
    symbol lies at or above __bss_tail_start inside .bss, and ALIGN(__bss_tail_end, 4) == __bss_end;
  - an image with no group: the tail is empty;
  - no output section but .bss itself has a name starting with ".bss" (F1: an input section the pattern missed becomes
    a section of its own after .bss, which the start-up never zeroes).
A new member: one line in TAIL, its BSS_TAIL(nn) in the source, its line in linker.ld's ASSERT (f).
usage: bss_tail.py ELF [ELF ...]     exit 1 on a failure
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # python3 -I: the tool's own folder
import osftools  # noqa: E402

# (number, name, group): the number is BSS_TAIL's; members are appended with the next number
TAIL = (
    ('01', 'start_safe_n', 'START_SAFE'),
    ('02', 'start_safe_seen', 'START_SAFE'),
    ('03', 'start_safe_main', 'START_SAFE'),
    ('04', 'rail_n', 'RAIL_LATCH'),
    ('05', 'diag_bus_last_ms', 'BUS_REC'),
    ('06', 'diag_bus_stop_line', 'BUS_STOP'),
    ('07', 'diag_bus_stops', 'BUS_STOP'),
    ('08', 'diag_bus_stop_armed', 'BUS_STOP'),
    ('09', 'pw_on', 'REC_PWM'),
)


def bss_sections(elf):
    out = osftools.run('arm-none-eabi-readelf', ['-SW', elf])
    names = []
    for line in out.splitlines():
        line = line.strip()
        if line.startswith('[') and ']' in line:
            f = line.split(']', 1)[1].split()
            if f and f[0].startswith('.bss'):
                names.append(f[0])
    return names


def check(elf):
    extra = [n for n in bss_sections(elf) if n != '.bss']
    if extra:
        return 'output section(s) %s outside .bss: not zeroed by the start-up (a .bss* input the pattern missed)' % ', '.join(extra)
    s = osftools.nm_syms(elf)
    for k in ('__bss_start', '__bss_end', '__bss_tail_start', '__bss_tail_end'):
        if k not in s:
            return 'no %s (linker.ld without the tail?)' % k
    b0, b1, t0, t1 = (s[k].addr for k in ('__bss_start', '__bss_end', '__bss_tail_start', '__bss_tail_end'))
    if ((t1 + 3) & ~3) != b1:
        return 'the tail ends at 0x%08X, .bss at 0x%08X: something follows the tail' % (t1, b1)
    groups = {}
    for num, name, g in TAIL:
        groups.setdefault(g, []).append(name)
    have = []
    for g, names in groups.items():
        present = [n for n in names if n in s]
        if present and len(present) != len(names):
            return 'group %s only in part: %s missing' % (g, ', '.join(n for n in names if n not in s))
        if present:
            have.append(g)
    want = [name for num, name, g in TAIL if g in have]
    data = {n: v for n, v in s.items() if v.kind in 'bBdD' and b0 <= v.addr < b1 and not n.startswith('__')}
    in_tail = sorted((n for n, v in data.items() if v.addr >= t0), key=lambda n: data[n].addr)
    if not want:
        if t1 != t0 or in_tail:
            return 'no tail member in this image, yet the tail holds %d B (%s)' % (t1 - t0, ', '.join(in_tail) or '-')
        return None
    if in_tail != want:
        return 'the tail holds %s, want %s (in this order)' % (', '.join(in_tail) or 'nothing', ', '.join(want))
    for n in in_tail:
        if data[n].addr + data[n].size > t1:
            return '%s at 0x%08X + %d runs past the tail\'s end 0x%08X' % (n, data[n].addr, data[n].size, t1)
    below = [n for n, v in data.items() if v.addr < t0 < v.addr + v.size]
    if below:
        return '%s overlaps the tail' % ', '.join(below)
    return 'ok: the tail 0x%08X-0x%08X (%d B, %s): %s' % (t0, t1, t1 - t0, ', '.join(have), ', '.join(
        '%s 0x%08X' % (n, data[n].addr) for n in in_tail))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    bad = 0
    for e in sys.argv[1:]:
        r = check(e)
        ok = r is None or r.startswith('ok')
        bad += not ok
        print('  %-52s %s' % (os.path.basename(e), 'ok: no tail (no member in this image)' if r is None else r if ok else 'FAIL: ' + r))
    print('bss_tail: %s' % ('ALL OK' if not bad else '%d FAILED' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
