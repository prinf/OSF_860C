#!/usr/bin/env python3
"""M42: checks what decode.py printed for the L2 slot that store_test_l2 wrote (l2st/region_l2.bin; its content is
set in store_test_l2.h part 4): the event and the counts, the ring in time order (record k of the time order carries
hall 1 + k % 6, duty k & 0xFF, angle k x 2000), the pairing (the ring's mean Iq at shift 0 is the 1600 the currents
were made from, and no other shift gives it), the histogram (count i x 3 at index i).

usage: l2_decode_check.py <dir>     (<dir>/decoded_l2.txt, <dir>/dec/slot0_l2_ring.csv); exit 1 on a mismatch
"""
import csv
import os
import re
import sys


def main():
    d = sys.argv[1]
    txt = open(os.path.join(d, 'decoded_l2.txt')).read()
    bad = []
    for want in ('valid: YES',
                 'L2 EVENT (form 0x4C32): build 417  trigger 5',
                 'score 211 counts',
                 'erps 150  duty step 99  battery target 20',
                 'pass 4321 (21.61 s after the power-on)  ms 98765  power-on 3  floor 150 (low byte)  over the floor before it 7'
                 '  ring 0 frz_idx 100',
                 'numbered -194 ... +189: record -1 is the last one before the trigger pass',
                 'counts: duty clause failed 11  target rose (kept) 12  missed (pending / Save / 25 ms) 13',
                 'rule 1 (out of sequence) 100 / 101  rule 2 (early front) 110 / 111  rule 4 (hold expired) 120 / 121'
                 '  re-syncs that differed 5'):
        if want not in txt:
            bad.append('not printed: %r' % want)
    shifts = dict((int(m.group(1)), (float(m.group(2)), float(m.group(3))))
                  for m in re.finditer(r'angle from record ([-+]\d): Iq +(-?[\d.]+)  Id +(-?[\d.]+)', txt))
    if sorted(shifts) != [-2, -1, 0, 1, 2]:
        bad.append('pairing lines: %s' % sorted(shifts))
    else:
        # the table's 256 steps (1.4 deg) leave up to about 1.4 % of the vector in the other axis
        iq0, id0 = shifts[0]
        if abs(iq0 - 1600) > 25 or abs(id0 + 320) > 25:
            bad.append('shift 0 gives Iq %.1f Id %.1f, the currents were made from 1600 / -320' % (iq0, id0))
        for k in (-2, -1, 1, 2):
            if abs(shifts[k][0] - 1600) + abs(shifts[k][1] + 320) < 100:
                bad.append('shift %d also gives Iq %.1f Id %.1f: the check cannot tell the pairing' % (k, *shifts[k]))
        if 'nearest to the header\'s means: angle from record +0\n' not in txt:
            bad.append('decode.py does not name shift 0 as the nearest')
    rows = list(csv.DictReader(open(os.path.join(d, 'dec', 'slot0_l2_ring.csv'))))
    if len(rows) != 384:
        bad.append('%d ring rows' % len(rows))
    for i, r in enumerate(rows):
        k = int(r['k'])
        if (k != i - 194 or int(r['hall']) != 1 + i % 6 or int(r['duty_step']) != i & 0xFF
                or int(r['angle_q8_8']) != (i * 2000) & 0xFFFF or int(r['drive_enabled']) != 1):
            bad.append('ring row %d: %s' % (i, dict(r)))
            break
    hist = [l for l in txt.splitlines() if re.match(r'\s+\d+-\d+ erps ', l)]
    want_last = ' '.join('%5d' % (3 * i) for i in range(176, 192))
    if len(hist) != 12 or not hist[-1].rstrip().endswith(want_last):
        bad.append('histogram rows: %d, last %r' % (len(hist), hist[-1] if hist else None))
    if bad:
        for b in bad:
            print('l2_decode_check: ' + b)
        return 1
    print('l2_decode_check: decode.py reads the L2 slot as written (event, counts, ring order, pairing at shift 0, '
          'histogram)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
