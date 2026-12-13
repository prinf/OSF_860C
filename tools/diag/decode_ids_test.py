#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""decode_ids_test.py - decode.py's build-id lists against the images (the hub 2026-12-12 11:13: the lists stopped at 545,
so a 549 / 553 record decoded without its rail, hall and bus lines). Every image in REL is read by its own identity
string (ident.py), and each feature it names must put its id in decode.py's list:

  " halls"                     HALL_IDS  (hall_count.h: the hall counters in the ride record)
  " bus" / " bus stop"         BUS_IDS   (bus_rec.h: the bus record, S's count and line)
  "start_safe", not "fixed_vector=STAND"    RIDE_IDS  (M44's start path, diag_standstill C1, C5's watchdog gap; the rail latch)
  " loop=SHADOW(" or " loop=ACT"  LOOP_IDS  (L1: the ride record's peak_count[0..2] are the shadow's three numbers, cycles)

and no id may stand in a list whose feature its identity lacks. Then, for each image in REL with all three (553, 557): a
record sealed by the image itself (diag_ride_seal on m0emu) decodes with its rail, hall, bus (the 57 / 60 V counts, S's
line) and watchdog-gap lines; the same record with its id set to 529 (halls, no bus) must lose the bus lines (a control). The frozen ids this tree no longer builds are checked from
FROZEN (their identities read from their branches: 545 image3, 549 image4). A CONTROL: the same check with 553 taken out of
HALL_IDS must fail, or the test cannot see a stale list.

The hub 2026-12-12 13:46 (contract 10.2): nobody may read a count as a time. For each loop image in REL, loop_ride is set
to three known values before the seal: they must decode as loop_pass_min / loop_pass_max / loop_cordic_wait_max with
those cycles, and no peak_count line; the same record with the id 553 (a CONTROL) must decode as peak_count, no loop line.

573 (L2, the hub's ruling of 2026-12-13 (ii)(b)): its record's peak_count[0..5] are the acting power-on's summary
(act_ride_words). Known values are planted in act_rec / act_isr (their offsets from the firmware's compiler) before the
seal: they must decode as decode.py's act_ lines, with no loop_ line; the same record with the id 569 (a CONTROL) must
decode as the shadow's loop_ lines, no act_ line.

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
import tempfile                     # noqa: E402

FROZEN = {545: {'HALL_IDS', 'BUS_IDS', 'RIDE_IDS'}, 549: {'HALL_IDS', 'BUS_IDS', 'RIDE_IDS'}}
# CUT-1 (2026-12-13): the 29 ids of loop-569 this branch no longer builds, their features read from their identities
# (loop-569's own images, archived in ~/backups/osf-860c-images/closed-569/). BUILT: the ids this tree builds (act-1: 573 too).
FROZEN.update({
    282: set(),
    283: set(),
    284: set(),
    289: set(),
    293: set(),
    369: set(),
    373: set(),
    381: set(),
    385: set(),
    401: set(),
    405: set(),
    409: set(),
    413: set(),
    417: set(),
    421: set(),
    425: set(),
    429: set(),
    433: set(),
    437: set(),
    441: set(),
    445: set(),
    449: set(),
    453: set(),
    457: set(),
    461: set(),
    469: set(),
    513: set(),
    529: {'HALL_IDS', 'RIDE_IDS'},
    533: {'HALL_IDS', 'RIDE_IDS'},
})
BUILT = (553, 569, 573)


def features(text):
    f = set()
    if ' halls' in text:
        f.add('HALL_IDS')
    if re.search(r' bus( stop)?( |$)', text):
        f.add('BUS_IDS')
    if 'start_safe' in text and 'fixed_vector=STAND' not in text:     # act-1: 573's "STAND-ONLY" keeps the ride record
        f.add('RIDE_IDS')
    if ' loop=SHADOW(' in text or ' loop=ACT' in text:                # 573: the loop image's record (the peak-hold out)
        f.add('LOOP_IDS')
    if ' loop=ACT' in text:                                           # 573: peak_count[0..5] the acting summary
        f.add('ACT_IDS')
    return f


LISTS = ('HALL_IDS', 'BUS_IDS', 'RIDE_IDS', 'LOOP_IDS', 'ACT_IDS')
BASE = {'HALL_IDS', 'BUS_IDS', 'RIDE_IDS'}


def check(images, lists):
    bad = []
    for bid, feat in sorted(images.items()):
        for name in LISTS:
            if (name in feat) != (bid in lists[name]):
                bad.append('%d: %s %s' % (bid, 'missing from' if name in feat else 'wrongly in', name))
    return bad


NEED = ('  rail_samples = ', '  hall, ', '  bus: at or over 57 V: ', '  bus: S: ', '  wdt_gap_nopage_max = ')


# 573's planted values: (symbol, the field's offset expression, bytes, value) and the lines they must decode as
ACT_PLANT = [('act_rec', 'offsetof(act_rec_t, st.runs)', 2, 7), ('act_rec', 'offsetof(act_rec_t, st.end_cause)', 1, 8),
             ('act_rec', 'offsetof(act_rec_t, st.end_level)', 1, 3), ('act_rec', 'offsetof(act_rec_t, st.end_step)', 1, 2),
             ('act_rec', 'offsetof(act_rec_t, isr_cause)', 1, 1), ('act_rec', 'offsetof(act_rec_t, guard_kind)', 1, 1),
             ('act_rec', 'offsetof(act_rec_t, stage2_by)', 1, 2), ('act_rec', 'offsetof(act_rec_t, vc.res_max_mv)', 4, (-1234) & 0xFFFFFFFF),
             ('act_isr', 'offsetof(act_isr_t, entry_max)', 2, 900), ('act_isr', 'offsetof(act_isr_t, end_max)', 2, 1500),
             ('act_isr', 'offsetof(act_isr_t, overruns)', 4, 4), ('act_isr', 'offsetof(act_isr_t, sum_fires)', 4, 5),
             ('act_isr', 'offsetof(act_isr_t, v60_fires)', 4, 6)]
ACT_WANT = ("  act_runs = 7; the last run's end: released (8), at level 3 step 2",
            "  act_stop: ISR0's the sum check (1); the guard at once (1); stage 2 at rest",
            "  act_h3: ISR0's entry at most 900 counts; a pass cycle's end at most 1500 counts (the ADC trigger at 1679); 4 overruns (stops at 255)",
            "  act_checks: the sum check fired 5 times, the 60 V check 6; the voltage check's largest residual -1234 mV")


def act_offsets():
    import div_paths
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    with tempfile.TemporaryDirectory(dir=base, prefix='decode_ids_act_') as d:
        return div_paths.arm_sizeof(d, 'loop_act_hook.h', [p[1] for p in ACT_PLANT], ['-DLOOP_HOST'], expr=True)


def sealed_lines(elf, as_id=None, ride=None, plant=None):
    I = isr_cycles.Img(elf)
    for k, v in enumerate(ride or ()):
        I.w('loop_ride', 4 * k, 4, v)
    for (sym, _, n, v), off in (plant or ()):
        I.w(sym, off, n, v)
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
    nloop = nact = 0
    for h in hexes:
        m = re.search(rb'OSF860C-DIAG [\x20-\x7e]*', ident.image_bytes(h))
        if not m:
            print('decode_ids_test: FAIL: no identity in %s' % h)
            return 1
        text = m.group(0).decode()
        bid = int(re.search(r'build=(\d+)', text).group(1))
        images[bid] = features(text)
        if BASE <= images[bid]:
            full.append((bid, h[:-4] + '.elf'))
    built = [i for i in BUILT if i in images and i not in FROZEN]
    if len(built) != len(BUILT):
        print('decode_ids_test: FAIL: %d images in %s, built here %s of %s: the check cannot run' % (len(hexes), argv[1], built, BUILT))
        return 1
    lists = {n: getattr(decode, n) for n in LISTS}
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
        if 'ACT_IDS' in images[bid]:
            plant = list(zip(ACT_PLANT, act_offsets()))
            ll = sealed_lines(elf, plant=plant) or []
            amiss = [w for w in ACT_WANT if w not in ll] + (['a loop_ line'] if has(ll, '  loop_') else [])
            cl = sealed_lines(elf, 569, plant=plant) or []
            actl = has(cl, '  loop_pass_min = ') and not has(cl, '  act_')
            print('decode_ids_test: %d, the acting summary planted before the seal: %s; CONTROL (the id 569): %s'
                  % (bid, ('WRONG %s  <- FAIL' % amiss) if amiss else 'decoded as the act_ lines, no loop_ line',
                     'read as the shadow\'s loop_ lines, as it must' if actl else 'not read as loop_  <- FAIL: the check cannot see the id'))
            bad += amiss + ([] if actl else ['act control %d' % bid])
            nact += 1
        elif 'LOOP_IDS' in images[bid]:
            want = ('  loop_pass_min = 1111 cycles', '  loop_pass_max = 2222 cycles', '  loop_cordic_wait_max = 333 cycles')
            ll = sealed_lines(elf, ride=(1111, 2222, 333)) or []
            lmiss = [w for w in want if not has(ll, w)] + (['a peak_count line'] if has(ll, '  peak_count = ') else [])
            cl = sealed_lines(elf, 553, ride=(1111, 2222, 333)) or []
            lctl = has(cl, '  peak_count = 1111 2222 333 ') and not has(cl, '  loop_')
            print('decode_ids_test: %d, the shadow\'s three numbers set to 1111 / 2222 / 333 before the seal: %s; CONTROL (the id 553): %s'
                  % (bid, ('WRONG %s  <- FAIL' % lmiss) if lmiss else 'named as cycles, no peak_count line',
                     'the same words as peak_count, as they must' if lctl else 'not read as peak_count  <- FAIL: the check cannot see the id'))
            bad += lmiss + ([] if lctl else ['loop control %d' % bid])
            nloop += 1
    if 573 in BUILT and not nact:
        bad.append('no acting image (573) in REL: the check of its summary cannot run')
        print('decode_ids_test: FAIL: %s' % bad[-1])
    if not full:
        bad.append('no image with all three features in REL: the sealed-record check cannot run')
        print('decode_ids_test: FAIL: %s' % bad[-1])
    if not nloop:
        bad.append('no loop image in REL: the check of the shadow\'s three numbers cannot run')
        print('decode_ids_test: FAIL: %s' % bad[-1])
    if bad or not cbad:
        return 1
    print('decode_ids_test: ALL OK - %d images (%d from REL, %s frozen): every id in exactly the lists its identity names (%s)'
          % (len(images), len(hexes), '/'.join(map(str, FROZEN)),
             '; '.join('%s %s' % (n, ','.join(str(i) for i in sorted(images) if n in images[i])) for n in LISTS)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
