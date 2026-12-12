#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""decode_ids_test.py - decode.py's build-id lists against the images (the hub 2026-12-12 11:13: the lists stopped at 545,
so a 549 / 553 record decoded without its rail, hall and bus lines). Every image in REL is read by its own identity
string (ident.py), and each feature it names must put its id in decode.py's list:

  " halls"                     HALL_IDS  (hall_count.h: the hall counters in the ride record)
  " bus" / " bus stop"         BUS_IDS   (bus_rec.h: the bus record, S's count and line)
  "start_safe", not "STAND"    RIDE_IDS  (M44's start path, diag_standstill C1, C5's watchdog gap; the rail latch)

and no id may stand in a list whose feature its identity lacks. Then, for each image in REL with all three (553, 557): a
record sealed by the image itself (diag_ride_seal on m0emu) decodes with its rail, hall, bus (the 57 / 60 V counts, S's
line) and watchdog-gap lines; the same record with its id set to 529 (halls, no bus) must lose the bus lines (a control). The frozen ids this tree no longer builds are checked from
FROZEN (their identities read from their branches: 545 image3, 549 image4). A CONTROL: the same check with 553 taken out of
HALL_IDS must fail, or the test cannot see a stale list.

    decode_ids_test.py REL_DIR        exit 1 on any failure
"""
import glob
import os
import re
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import contextlib                   # noqa: E402
import io                           # noqa: E402
import struct                       # noqa: E402
import decode                       # noqa: E402
import isr_cycles                   # noqa: E402
import ident                        # noqa: E402

FROZEN = {545: {'HALL_IDS', 'BUS_IDS', 'RIDE_IDS'}, 549: {'HALL_IDS', 'BUS_IDS', 'RIDE_IDS'}}


def features(text):
    f = set()
    if ' halls' in text:
        f.add('HALL_IDS')
    if re.search(r' bus( stop)?( |$)', text):
        f.add('BUS_IDS')
    if 'start_safe' in text and 'STAND' not in text:
        f.add('RIDE_IDS')
    return f


def check(images, lists):
    bad = []
    for bid, feat in sorted(images.items()):
        for name in ('HALL_IDS', 'BUS_IDS', 'RIDE_IDS'):
            if (name in feat) != (bid in lists[name]):
                bad.append('%d: %s %s' % (bid, 'missing from' if name in feat else 'wrongly in', name))
    return bad


NEED = ('  rail_samples = ', '  hall, ', '  bus: at or over 57 V: ', '  bus: S: ', '  wdt_gap_nopage_max = ')


def sealed_lines(elf, as_id=None):
    I = isr_cycles.Img(elf)
    if I.emu.call(I.elf.sym('diag_ride_seal'), I.sp - 64, limit=200000) is None:
        return None
    sb = bytearray(I.emu.ram[I.addr('diag_ride') - 0x20000000:][:I.elf.syms['diag_ride'][1]])
    if as_id is not None:
        struct.pack_into('<H', sb, 6, as_id)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        decode.decode_summary(bytes(sb))
    return out.getvalue().split('\n')


def has(lines, prefix):
    return any(l.startswith(prefix) for l in lines)


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    images = dict(FROZEN)
    hexes = sorted(glob.glob(os.path.join(argv[1], 'tsdz8-fw-*.hex')))
    full = []                           # (id, elf) of the images with all three
    for h in hexes:
        m = re.search(rb'OSF860C-DIAG [\x20-\x7e]*', ident.image_bytes(h))
        if not m:
            print('decode_ids_test: FAIL: no identity in %s' % h)
            return 1
        text = m.group(0).decode()
        bid = int(re.search(r'build=(\d+)', text).group(1))
        images[bid] = features(text)
        if len(images[bid]) == 3:
            full.append((bid, h[:-4] + '.elf'))
    if len(hexes) < 20 or 553 not in images:
        print('decode_ids_test: FAIL: %d images in %s, 553 %s: the check cannot run' % (len(hexes), argv[1], 'in' if 553 in images else 'NOT in'))
        return 1
    lists = {n: getattr(decode, n) for n in ('HALL_IDS', 'BUS_IDS', 'RIDE_IDS')}
    bad = check(images, lists)
    for b in bad:
        print('decode_ids_test: FAIL: %s' % b)
    ctl = dict(lists)
    ctl['HALL_IDS'] = tuple(i for i in lists['HALL_IDS'] if i != 553)
    cbad = check(images, ctl)
    print('decode_ids_test: CONTROL (553 out of HALL_IDS): %s' % (cbad or 'passes  <- FAIL: the test cannot see a stale list'))
    for bid, elf in full:
        lines = sealed_lines(elf)
        miss = [n for n in NEED if lines is None or not has(lines, n)]
        ctl_lines = sealed_lines(elf, 529)
        ctl_ok = ctl_lines is not None and not has(ctl_lines, '  bus: ')
        print('decode_ids_test: %d, a record sealed by its image: %s; CONTROL (the id 529): %s'
              % (bid, ('MISSING %s  <- FAIL' % miss) if miss else 'rail, hall, bus and watchdog-gap lines all there',
                 'no bus lines, as it must' if ctl_ok else 'bus lines still there  <- FAIL: the check cannot see the id'))
        bad += miss + ([] if ctl_ok else ['control %d' % bid])
    if not full:
        bad.append('no image with all three features in REL: the sealed-record check cannot run')
        print('decode_ids_test: FAIL: %s' % bad[-1])
    if bad or not cbad:
        return 1
    print('decode_ids_test: ALL OK - %d images (%d from REL, %s frozen): every id in exactly the lists its identity names (%s)'
          % (len(images), len(hexes), '/'.join(map(str, FROZEN)),
             '; '.join('%s %s' % (n, ','.join(str(i) for i in sorted(images) if n in images[i])) for n in ('HALL_IDS', 'BUS_IDS', 'RIDE_IDS'))))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
