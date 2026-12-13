#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""loop_base.py - L1 (the hub's rulings of 2026-12-12 14:24 / 14:30): 557's SysTick against its true bases, on the built
elfs (tqrec_cost.py).

The base, "557-noloop", is a TEST-ONLY build, never an image id: the tree copied (git ls-files, as rail_latch_mut.py),
loop_hook.h's LOOP_CALLS default turned to 0 (the loop's calls compiled out: main's loop_boot, SysTick's loop_tick_ms /
loop_pass / loop_publish; 561 also ISR1's store. In 565 ISR1's diag_latch fill stays: never released, it fills once, as
in 553), built by tools/images.sh in the copy. The copy must hold the text once.

  (b) 557-noloop against 557: B's own are the MATH-block writes of loop_* (the pass, the rules' and the publish's
      divides) and the loop's RAM (LOOP_OWN); every other peripheral write, MATH's too, and every RAM variable the same
      in every ms. tqrec_cost arms only B, so (b)'s B - A is the loop's cost AND the card's work.
  (b0) 557-noloop against itself, the same scenarios: B - A is the card's work alone.
  THE LOOP'S OWN COST, a ms: (b)'s B less (b0)'s B at the same ms of the same scenario: both armed alike, both A the
      same unarmed 557-noloop. The emulator is deterministic, so the ms line up; held, not assumed: A's cycles and the
      row's kind must be equal at every ms, or FAIL. (The recorder's bound is make tqrec_cost's self-pair; the hub's
      ruling of 2026-12-12 14:59. An earlier (b) alone, reported as the loop's own cost, held the card's work too.)

usage: MTB_SHARED=... loop_base.py LOOP.elf [--lower ELF]      (the build about 2 minutes, each pair about 10)
"""
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
SWITCH = ('loop_hook.h', '#define LOOP_CALLS 1\n', '#define LOOP_CALLS 0\n')
LOOP_OWN = ('loop_isr', 'diag_latch', 'loop_acc', 'loop_obs', 'loop_ride', 'loop_vlen', 'loop_par', 'loop_s', 'loop_turn', 'loop_vbus_mv',
            'loop_vbus0_mv', 'loop_iq_now', 'loop_iq_last', 'lr')


def build():
    """the base's elf, or exit"""
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    d = tempfile.mkdtemp(dir=base, prefix='loop_base_')
    for f in subprocess.run(['git', '-C', REPO, 'ls-files'], capture_output=True, text=True, check=True).stdout.splitlines():
        os.makedirs(os.path.dirname(os.path.join(d, f)), exist_ok=True)
        shutil.copy2(os.path.join(REPO, f), os.path.join(d, f))
    fn, old, new = SWITCH
    p = os.path.join(d, fn)
    s = open(p).read()
    if s.count(old) != 1:
        raise SystemExit('loop_base: FAIL: %s does not hold %r once' % (fn, old.strip()))
    open(p, 'w').write(s.replace(old, new))
    r = subprocess.run(['bash', os.path.join(d, 'tools/images.sh'), 'noloop', '--cache', '1', '--jobs', '1',
                        '--specs', 'reg-rel-tqrec::1:1:1'], cwd=d, capture_output=True, text=True)
    e = glob.glob(os.path.join(d, 'build/images/noloop.keep/*-reg-rel-tqrec-m44-loop.elf'))
    if len(e) != 1:
        raise SystemExit('loop_base: FAIL: the base did not build (%s): %s' % (d, (r.stdout + r.stderr)[-400:]))
    print('loop_base: the base built in %s' % d, flush=True)
    return e[0]


def pair(title, a, b, args):
    print('loop_base: %s' % title, flush=True)
    r = subprocess.run([sys.executable, '-I', os.path.join(HERE, 'tqrec_cost.py'), a, b] + args, capture_output=True, text=True)
    sys.stdout.write(r.stdout + r.stderr)
    return r.returncode


def main(argv):
    if len(argv) not in (2, 4) or (len(argv) == 4 and argv[2] != '--lower') or not os.environ.get('MTB_SHARED'):
        print(__doc__)
        return 2
    loop = argv[1]
    lower = argv[2:]                    # --lower ELF: tqrec_cost's control for an image holding its level alone (561)
    base = build()
    if open(base, 'rb').read() == open(loop, 'rb').read():
        print('loop_base: FAIL: the base is the loop image itself: the switch did nothing')
        return 1
    d = os.path.dirname(base)
    db, d0 = os.path.join(d, 'b.json'), os.path.join(d, 'b0.json')
    rb = pair('(b) 557-noloop against 557: writes and RAM; the loop and the card', base, loop,
              ['--bound', 'none', '--math-by', 'loop_*', '--own', ','.join(LOOP_OWN), '--dump', db] + lower)
    r0 = pair('(b0) 557-noloop against itself: the card alone', base, base, ['--bound', 'none', '--dump', d0] + lower)
    bad = [x for x, r in (('(b)', rb), ('(b0)', r0)) if r]
    if not bad:
        bad += own_cost(json.load(open(db)), json.load(open(d0)))
    print('loop_base: %s' % ('ALL OK' if not bad else 'FAIL: %s' % ', '.join(bad)))
    return 1 if bad else 0


def own_cost(b, b0):
    """the loop's own cycles a ms: (b)'s B less (b0)'s B, the ms lined up (A's cycles and the row equal at each)"""
    bad, rows, worst, n = [], {}, (-10 ** 9, ''), 0
    for sc in sorted(b):
        x, y = b[sc], b0[sc]
        if len(x) != len(y):
            bad.append('%s: %d ms against %d' % (sc, len(x), len(y)))
            continue
        for (ms, kind, a, bb), (ms0, kind0, a0, b0b) in zip(x, y):
            if (ms, kind, a) != (ms0, kind0, a0):
                bad.append('%s ms %d: not lined up ((b) %s %d, (b0) %s %d)' % (sc, ms, kind, a, kind0, a0))
                break
            v = bb - b0b
            n += 1
            r = rows.setdefault(kind, [10 ** 9, -10 ** 9, 0])
            r[0], r[1], r[2] = min(r[0], v), max(r[1], v), r[2] + 1
            worst = max(worst, (v, '%s, %s ms %d' % (kind, sc, ms)))
    print('loop_base: the loop\'s own cost, (b) less (b0), %d ms lined up (A and the row equal at each)%s'
          % (n, '' if not bad else ': NOT LINED UP  <- FAIL (%s)' % bad[0]))
    if not bad:
        print('  %-58s %6s %7s %7s' % ('row', 'n', 'min', 'max'))
        for kind in sorted(rows):
            r = rows[kind]
            print('  %-58s %6d %7d %7d' % (kind[:58], r[2], r[0], r[1]))
        print('  the worst ms: +%d cycles (%s)' % worst)
    if n < 1000:
        bad.append('only %d ms lined up' % n)
    return ['the alignment'] if bad else []


if __name__ == '__main__':
    sys.exit(main(sys.argv))
