#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""isr_equal.py - M42, the standing check (hub, 2026-12-09): every recording image drives as its base. For each
recording image - 417 / 421 (reg-rel-l2, image 1) and 425 / 429 (reg-rel-l2h, image 2) - the newest elf of it and of
its base (409 reg-rel-limit-ped, 373 reg-rel-limit-on) in the build folder run through isr_cycles.py --check: both PWM
handlers, cycle after cycle at 150 erps with a hall glitch every 7th front (and a freeze every 211th cycle in image 1),
every peripheral write of every handler run the same in value and order, every shared RAM variable the same but
irq0_max. Then the check's own control (--selftest: B's duty one step up at one cycle) must FAIL.

The elfs are not built here: build them first (make build CONFIG=Release VARIANT=... in the top folder). A missing elf
fails the check, and so does a base or image elf older than motor.c / foc_l2.h / foc_l2h.h / hall_shadow.h.

usage: isr_equal.py <repo> [--cycles N]       exit 1 on any failure
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import osftools                     # noqa: E402
from concurrent.futures import ThreadPoolExecutor

PAIRS = [('reg-rel-limit-ped', 'reg-rel-l2-409'), ('reg-rel-limit-on', 'reg-rel-l2-373'),
         ('reg-rel-limit-ped', 'reg-rel-l2h-409'), ('reg-rel-limit-on', 'reg-rel-l2h-373'),
         ('reg-rel-limit-ped', 'reg-rel-limit-ped-m43'), ('reg-rel-limit-on', 'reg-rel-limit-on-m43'),     # M43: 433 / 437
         ('reg-rel-limit-ped', 'reg-rel-l2-409-m43'), ('reg-rel-limit-on', 'reg-rel-l2-373-m43'),          # 441 / 445
         ('reg-rel-limit-ped', 'reg-rel-l2h-409-m43'), ('reg-rel-limit-on', 'reg-rel-l2h-373-m43'),        # 449 / 453
         ('reg-rel-l2-409-m43', 'reg-rel-fv-m43'),   # M46: 457 against 441, the test off (ISR0 +16 cycles: the fv_drive test)
         ('reg-rel-limit-ped-m43', 'reg-rel-limit-excess-m43'),
         ('reg-rel-limit-excess-m43', 'reg-rel-limit-excess373-m43'),   # M47 F1: 469 against 461 (update_duty_cycle / tq_lim_pass only)     # M47: 461 against 433 (M47 is in update_duty_cycle only)
         ('reg-rel-limit-excess373-m43', 'reg-rel-tqrec-m43'),          # M48: 473 against 469 (the recorder: SysTick and the main loop)
         ('reg-rel-limit-excess373-m44', 'reg-rel-tqrec-m44'),          # 485 against 477 (the recorder, the capture phase out)
         ('reg-rel-limit-excess373-m43', 'reg-rel-limit-excess373-m44'),   # M44 + M49: 477 against 469 (the start path: the main
         ('reg-rel-limit-on-m43', 'reg-rel-limit-on-m44'),              # loop and SysTick; the latch: SysTick) / 481 against 437
         ('reg-rel-fv-m43', 'reg-rel-fv-m44')]                          # M46 on M44: 497 against 457 (the start path; with the test off ISR0 / ISR1 drive as 457: the hold count is under fv_drive)
SOURCES = ['motor.c', 'foc_l2.h', 'foc_l2h.h', 'hall_shadow.h', 'hall_count.h', 'fault_off.S', 'main.c']


def newest(rel, name):
    return osftools.newest_elf(name, rel)       # an ARCHIVED variant (473 on guided-rec): the hub's image, md5 checked


def main():
    repo = os.path.abspath(sys.argv[1])
    cycles = sys.argv[sys.argv.index('--cycles') + 1] if '--cycles' in sys.argv else '3000'
    here = os.path.dirname(os.path.abspath(__file__))
    rel = os.path.join(os.environ.get('OSF_REL') or os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'))
    src_t = max(os.path.getmtime(os.path.join(repo, s)) for s in SOURCES)
    bad = []
    jobs = []
    for base, img in PAIRS:
        a, b = newest(rel, base), newest(rel, img)
        for n, f in ((base, a), (img, b)):
            if f is None:
                bad.append('%s: no elf (build it first)' % n)
            elif n not in osftools.ARCHIVED and os.path.getmtime(f) < src_t:
                bad.append('%s: %s is older than the sources (build it again)' % (n, os.path.basename(f)))
        if a and b:
            extra = ['--freeze-every', '211'] if '-l2-' in img else []
            jobs.append((img, [sys.executable, os.path.join(here, 'isr_cycles.py'), a, b, '--erps', '150', '--cycles', cycles,
                               '--warm', '200', '--glitch', '7', '--check'] + extra))
    jobs.append(('exempt', [sys.executable, os.path.join(here, 'isr_cycles.py'), '--test-exempt', repo]))
    if jobs:
        img0, cmd0 = jobs[0]
        jobs.append(('selftest', cmd0[:cmd0.index('--erps')] + ['--cycles', '400', '--warm', '100', '--check', '--selftest']))
    with ThreadPoolExecutor(max_workers=5) as ex:
        res = list(ex.map(lambda j: (j[0], subprocess.run(j[1], capture_output=True, text=True)), jobs))
    for name, r in res:
        last = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip()[-200:]
        if name == 'selftest':
            ok = r.returncode == 1 and 'FAIL' in last
            print('  %-16s %s' % (name, 'the check fails on a changed duty, as it must' if ok else 'DID NOT FAIL: ' + last))
        else:
            ok = r.returncode == 0
            print('  %-16s %s' % (name, last))
        if not ok:
            bad.append(name)
    if bad:
        print('isr_equal: FAIL: ' + '; '.join(bad))
        return 1
    print('isr_equal (M42 standing check): ALL OK - 417 / 421 / 425 / 429, 433 / 437 (M43) and 441 / 445 / 449 / 453 drive as 409 / 373 in the emulator')
    return 0


if __name__ == '__main__':
    sys.exit(main())
