#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rail_isr1.py - 561 (the review of 557, M1; the hub's proof list of 2026-12-12 20:40): the loop image counts the rail
latch (rail_n) in ISR1 itself, the peak-hold being out. On the built image, on m0emu.py: ISR1 run with each channel
in turn at every value around both rails (diag_peak.h: DIAG_AT_RAIL, at a rail = 8 or under, 4087 or over), the other
two quiet, with the drive on and off; rail_n must grow by exactly one for each run at a rail with the drive on, and by
nothing otherwise. The image's peak-hold must be absent (else this is not the loop image's path).
CONTROL: the drive on and a channel at 0 must count (the harness can see a count at all).

    rail_isr1.py LOOP.elf          exit 1 on any failure
"""
import os
import re
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic             # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))


def rails():
    """DIAG_PEAK_RAIL_LOW / _HIGH from diag_peak.h (a moved definition stops the tool)"""
    s = open(os.path.join(REPO, 'diag_peak.h')).read()
    lo = re.search(r'#define DIAG_PEAK_RAIL_LOW\s+(\d+)u', s)
    hi = re.search(r'#define DIAG_PEAK_RAIL_HIGH\s+(\d+)u', s)
    if not (lo and hi): raise SystemExit('rail_isr1: diag_peak.h no longer states the rails')
    return int(lo.group(1)), int(hi.group(1))


def main(argv):
    if len(argv) != 2:
        print(__doc__); return 2
    I = ic.Img(argv[1])
    bad = []
    if I.has('diag_peak') or I.has('diag_isr_peak'):
        bad.append('the image has the peak-hold: not the loop image\'s path')
    lo, hi = rails()
    values = sorted({0, 1, lo - 1, lo, lo + 1, lo + 2, 2048, hi - 2, hi - 1, hi, hi + 1, 4095})
    n_runs = n_counted = 0
    t = 0.0
    for on in (1, 0):
        for ch in range(3):
            for v in values:
                cur = [2048, 2048, 2048]
                cur[ch] = v
                I.p.adc = tuple(cur)
                I.w('ui8_motor_enabled', 0, 1, on)
                before = I.r('rail_n', 0, 4)
                I.run(1, t)
                t += ic.T_PWM
                got = (I.r('rail_n', 0, 4) - before) & 0xFFFFFFFF
                want = 1 if (on and (v <= lo or v >= hi)) else 0
                n_runs += 1; n_counted += got
                if got != want:
                    bad.append('channel %d at %d, the drive %s: rail_n grew by %d, not %d' % (ch + 1, v, 'on' if on else 'off', got, want))
    # the control
    I.p.adc = (0, 2048, 2048); I.w('ui8_motor_enabled', 0, 1, 1)
    before = I.r('rail_n', 0, 4); I.run(1, t)
    ctl = I.r('rail_n', 0, 4) - before
    print('rail_isr1: CONTROL (channel 1 at 0, the drive on): %s' % ('counted' if ctl == 1 else 'NOT COUNTED  <- FAIL: the harness cannot see the count'))
    if ctl != 1: bad.append('the control')
    print('rail_isr1: %d ISR1 runs (3 channels x %d values x the drive on / off; rails %d / %d), %d counted'
          % (n_runs, len(values), lo, hi, n_counted))
    for x in bad[:20]: print('rail_isr1: FAIL: ' + x)
    print('rail_isr1: %s' % ('FAIL' if bad else 'ALL OK - ISR1 counts exactly the samples at a rail with the drive on'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
