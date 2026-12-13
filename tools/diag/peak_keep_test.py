#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""peak_keep_test.py - L1 item 1 (the hub's ruling of 2026-12-12 11:08: the peak-hold out of the loop image, two keeps in the
ride record) on the built image, on m0emu: diag_ride_seal run with known values in RAM, the record's fields read back.

  peak_all          the roots of ISR1's three squares (motor_isr.m_peak2), each written over what the record held
  peak_rail_count   the rail latch's count (rail_n)
  the hold's fields peak_ringed, peak_updated, peak_count[6], peak_pair[6], peak_rail_pair and the two splits: 0, but
                    peak_count[0..2]: loop_ride's pass_min / pass_max / cordic_max (contract 10.2), known values set
  peak_zero         the zero levels in use (motor_isr's biases)
  decode.py         on the sealed record: names the build's peak-hold as not in it, peak_rail_count as the latch's count
  (ISR1's keep itself: isr_cycles.py --skew, the squares recomputed from the ADC inputs)

    peak_keep_test.py LOOP_ELF --control ELF      the control (553: the peak-hold in) must FAIL the same checks; exit 1 on any failure
"""
import contextlib
import io
import math
import os
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles                   # noqa: E402
import decode                       # noqa: E402

SQ = (889 * 889, 700 * 700 + 5, 2047 * 2047)     # 889: the largest read on the bike (of the 1,400 trip); 2047: the ADC's end
RAIL = 123456
BIAS = (2041, 2050, 2047)
RIDE = (1111, 2222, 333)                            # loop_ride: pass_min, pass_max, cordic_max


def run(path):
    """the failures of one image ([] = all checks pass)"""
    I = isr_cycles.Img(path)
    w, r = I.w, I.r
    bad = []
    if not I.has('diag_ride_seal'):
        return ['no diag_ride_seal in the elf']
    for c in range(3):
        w('motor_isr', 6 + 2 * c, 2, BIAS[c])
        w('diag_ride', 304 + 2 * c, 2, 9999)                    # what an earlier keep left: written over
    loop = I.elf.syms['motor_isr'][1] >= 76
    if loop:
        for c in range(3):
            w('motor_isr', 64 + 4 * c, 4, SQ[c])
    w('rail_n', 0, 4, RAIL)
    ride = I.has('loop_ride')
    if ride:
        for k, v in enumerate(RIDE):
            w('loop_ride', 4 * k, 4, v)
    for off in range(310, 384, 2):                              # the hold's fields: anything
        if off not in (376, 378, 380):
            w('diag_ride', off, 2, 0x5A5A)
    if I.emu.call(I.elf.sym('diag_ride_seal'), I.sp - 64, limit=200000) is None:
        return ['diag_ride_seal did not return']
    want = [math.isqrt(v) for v in SQ]
    got = [r('diag_ride', 304 + 2 * c, 2) for c in range(3)]
    if got != want:
        bad.append('peak_all %s, not the roots %s' % (got, want))
    if r('diag_ride', 368, 4) != RAIL:
        bad.append('peak_rail_count %d, not rail_n %d' % (r('diag_ride', 368, 4), RAIL))
    hold = [r('diag_ride', o, 4) for o in [312, 316] + list(range(320, 368, 4)) + [372]] + [r('diag_ride', 310, 2), r('diag_ride', 382, 2)]
    if ride:
        if hold[2:5] != list(RIDE):
            bad.append('peak_count[0..2] %s, not loop_ride\'s %s (contract 10.2)' % (hold[2:5], list(RIDE)))
        hold = hold[:2] + hold[5:]
    if any(hold):
        bad.append('the hold\'s fields not all 0: %s' % hold)
    zero = [r('diag_ride', 376 + 2 * c, 2) for c in range(3)]
    if zero != list(BIAS):
        bad.append('peak_zero %s, not the biases %s' % (zero, list(BIAS)))
    sb = bytes(I.emu.ram[I.addr('diag_ride') - 0x20000000:][:I.elf.syms['diag_ride'][1]])
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        decode.decode_summary(sb)
    text = out.getvalue()
    for line in ('  peak_all = %d %d %d' % tuple(want), '  peak_rail_count = %d' % RAIL):
        if line not in text.split('\n'):
            bad.append('decode.py: no line "%s"' % line)
    if not any('peak-hold: NOT IN THIS BUILD (%d' % i in text for i in decode.LOOP_IDS) or 'peak_ringed' in text.replace('peak_ringed, peak_updated', ''):
        bad.append('decode.py does not name the peak-hold as out of this build (or prints its fields)')
    return bad


def main(argv):
    if len(argv) != 4 or argv[2] != '--control':
        print(__doc__)
        return 2
    bad = run(argv[1])
    for b in bad:
        print('peak_keep_test: FAIL: %s' % b)
    ctl = run(argv[3])
    print('peak_keep_test: CONTROL %s: %d check(s) fail%s' % (os.path.basename(argv[3]), len(ctl),
                                                             '' if ctl else '  <- FAIL: the test cannot see a build without the keeps'))
    for b in ctl:
        print('    (control) %s' % b)
    if bad or not ctl:
        return 1
    print('peak_keep_test: ALL OK - peak_all the roots of ISR1\'s squares (%s), peak_rail_count the latch\'s %d, the hold\'s '
          'fields 0, peak_zero the biases; decode.py says the peak-hold is not in the build' % (', '.join(str(math.isqrt(v)) for v in SQ), RAIL))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
