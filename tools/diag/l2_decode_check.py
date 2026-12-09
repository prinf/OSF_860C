#!/usr/bin/env python3
"""M42: checks what decode.py printed for the L2 slot that store_test_l2 wrote (l2st/region_l2.bin; its content is
set in store_test_l2.h part 4): the event and the counts, the ring in time order (record k of the time order carries
hall 1 + k % 6, duty k & 0xFF, angle k x 516), the pairing (the header's means made by the firmware's own lines,
l2_pair_fw.h: shift 0 meets them, every other shift is at least 20 counts away; and in l2st/region_l2_shift.bin, made
with each record's currents at the angle of the record before, decode.py names -1), the histogram (count i x 3 at
index i).

usage: l2_decode_check.py <dir>     (<dir>/decoded_l2.txt, <dir>/decoded_l2_shift.txt, <dir>/dec/slot0_l2_ring.csv); exit 1 on a mismatch
"""
import csv
import os
import re
import struct
import subprocess
import sys


def wrong_aux_case(d):
    """the hub (2026-12-09): region_l2.bin with its slot 0's trig_aux changed (193 for 194) and the CRC made good again:
    decode.py must print WRONG before the valid line and say valid: NO."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import decode
    b = bytearray(open(os.path.join(d, 'region_l2.bin'), 'rb').read())
    off = decode.HDR_V2_OFFSET + struct.calcsize(decode.HDR_V2_FMT) - 2      # trig_aux, the format's last H
    if struct.unpack_from('<H', b, off)[0] != decode.L2_PRE:
        return ['wrong trig_aux case: slot 0 trig_aux is %d before the change' % struct.unpack_from('<H', b, off)[0]]
    struct.pack_into('<H', b, off, decode.L2_PRE - 1)
    end = decode.PAGE * (1 + decode.L2_DATA_PAGES)
    struct.pack_into('<H', b, decode.CRC_OFFSET, decode.crc16(bytes(b[decode.PAGE:end]), decode.crc16(bytes(b[:decode.CRC_OFFSET]))))
    p = os.path.join(d, 'region_l2_aux.bin')
    open(p, 'wb').write(b)
    r = subprocess.run([sys.executable, '-I', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'decode.py'), p,
                        '--out', os.path.join(d, 'dec_aux')], capture_output=True, text=True)
    open(os.path.join(d, 'decoded_l2_aux.txt'), 'w').write(r.stdout + r.stderr)
    lines = r.stdout.splitlines()
    i0 = next((i for i, l in enumerate(lines) if l.startswith('slot 0 ')), None)
    if i0 is None:
        return ['wrong trig_aux case: no slot 0 in decode.py\'s output']
    w = next((i for i in range(i0, len(lines)) if 'WRONG: an L2 slot' in lines[i]), None)
    v = next((i for i in range(i0, len(lines)) if lines[i].strip().startswith('valid: ')), None)
    if w is None or v is None or w > v or not lines[v].strip().startswith('valid: NO') or '193 before' not in lines[w]:
        return ['wrong trig_aux case: WRONG line %s, valid line %s (%r)' % (w, v, lines[v] if v is not None else None)]
    return []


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
                 'kept record rejected at a start (since the power-on): 2  LOOK',
                 'hall cure counters: not in this image (the hub\'s split, 2026-12-09: builds 425 / 429 save them in the'
                 ' trip page)\n'):
        if want not in txt:
            bad.append('not printed: %r' % want)
    pat = r'angle from record ([-+]\d): Iq +(-?\d+)  Id +(-?\d+) .*distance +([\d.]+)'
    shifts = dict((int(m.group(1)), float(m.group(4))) for m in re.finditer(pat, txt))
    if sorted(shifts) != [-2, -1, 0, 1, 2]:
        bad.append('pairing lines: %s' % sorted(shifts))
    else:
        # the header's means were made by the firmware's own lines (l2_pair_fw.h) from these records: shift 0 meets them
        # exactly, a neighbour's angle (2.8 deg at 150 erps) misses by about 50 counts
        if shifts[0] > 1.0:
            bad.append('shift 0 is %.1f from the firmware\'s means: the tool\'s frame or window is not the firmware\'s' % shifts[0])
        for k in (-2, -1, 1, 2):
            if shifts[k] < 20.0:
                bad.append('shift %d is only %.1f from the means: the check cannot tell the pairing' % (k, shifts[k]))
        if 'nearest to the header\'s means: angle from record +0\n' not in txt:
            bad.append('decode.py does not name shift 0 as the nearest')
    # the second slot: ISR1 given the angle of the record before - decode.py must name -1
    tsh = open(os.path.join(d, 'decoded_l2_shift.txt')).read()
    sh2 = dict((int(m.group(1)), float(m.group(4))) for m in re.finditer(pat, tsh))
    if 'nearest to the header\'s means: angle from record -1  - NOT the record\'s own angle' not in tsh or sh2.get(-1, 99) > 1.0:
        bad.append('the slot whose means were made one cycle off: decode.py does not name -1 (%s)' % sh2)
    rows = list(csv.DictReader(open(os.path.join(d, 'dec', 'slot0_l2_ring.csv'))))
    if len(rows) != 384:
        bad.append('%d ring rows' % len(rows))
    for i, r in enumerate(rows):
        k = int(r['k'])
        if (k != i - 194 or int(r['hall']) != 1 + i % 6 or int(r['duty_step']) != i & 0xFF
                or int(r['angle_q8_8']) != (i * 516) & 0xFFFF or int(r['drive_enabled']) != 1):
            bad.append('ring row %d: %s' % (i, dict(r)))
            break
    hist = [l for l in txt.splitlines() if re.match(r'\s+\d+-\d+ erps ', l)]
    want_last = ' '.join('%5d' % (3 * i) for i in range(176, 192))
    if len(hist) != 12 or not hist[-1].rstrip().endswith(want_last):
        bad.append('histogram rows: %d, last %r' % (len(hist), hist[-1] if hist else None))
    bad += wrong_aux_case(d)
    if bad:
        for b in bad:
            print('l2_decode_check: ' + b)
        return 1
    print('l2_decode_check: decode.py reads the L2 slot as written (event, counts, ring order, the pairing against the '
          'firmware\'s own means at shift 0 and a one-cycle shift named -1, histogram; a wrong trig_aux: WRONG before "valid: NO")')
    return 0


if __name__ == '__main__':
    sys.exit(main())
