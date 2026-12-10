#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rx_path.py - a display's frame through a built image's OWN receive path (communications_controller: the checksum, the
decode, the reply), on m0emu. B3: the motor-temperature path is out.

  rx_path.py NEW.elf [NEW.elf ...] --old OLD.elf
    NEW: an image without the temperature path (501 / 505 / 509 / 513); OLD: one that has it, the control
  temp      every value of the periodic frame's byte 10 (the optional input): any but 2 (the throttle) leaves every byte
            of RAM but the received frame as 0 does, and the reply is 0's; the reply's byte 10 is the throttle for a 2,
            else 0. OLD must FAIL the first (a 1, "temperature", is kept there)
  limits    the configuration's bytes 12 / 13 are the throttle's limits, and nothing else in RAM follows them in NEW
exit 1 on a failure. Its mutants: rx_path_mut.py (builds images; not in make test)
"""
import argparse
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic  # noqa: E402

# a periodic and a configuration frame of the display's defaults (its generator's, the hub's D3 set), without the checksum
P0 = bytes.fromhex('590e02000000140001190000000a')
C0 = bytes.fromhex('595603a601340810850096140000050500000000000000000000000000000000000000000000000000000000000000000000'
                   '141424061423530200000203240300000000000000000000000096009600020a00431400')


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


class Rx:
    def __init__(self, path):
        self.I = ic.Img(path)
        self.fn = self.I.elf.sym('communications_controller')
        self.ob = ic.objects(self.I)
        self.start = bytes(self.I.emu.ram)

    def reset(self):
        self.I.emu.ram[:] = self.start
        self.I.p.mem = {}

    def frame(self, body, bad=False):
        """body: the frame without its checksum. Returns the reply's buffer"""
        I = self.I
        c = crc16(body) ^ (1 if bad else 0)
        for i, b in enumerate(body + bytes((c & 255, c >> 8))):
            I.w('ui8_rx_buffer', i, 1, b)
        I.w('ui8_received_package_flag', 0, 1, 1)
        I.emu.call(self.fn, I.sp - 64, limit=400000)
        return bytes(I.r('ui8_tx_buffer', i, 1) for i in range(self.size('ui8_tx_buffer')))

    def size(self, name):
        return self.ob[name + '#1'][1]

    def ram(self, *skip):
        """every object of RAM but `skip` and the stack: name -> bytes"""
        return {n: bytes(self.I.emu.ram[a - 0x20000000:a - 0x20000000 + s]) for n, (a, s) in self.ob.items()
                if n.split('#')[0] not in skip}


def with_byte(body, at, v):
    b = bytearray(body)
    b[at] = v
    return bytes(b)


RX = ('ui8_rx_buffer', 'ui16_crc_rx')


def differ(a, b): return sorted(n for n in a if a[n] != b[n])


def temp(R):
    """the failures"""
    bad, got = [], {}
    for v in range(256):
        R.reset()
        R.I.w('ui8_throttle_adc_in', 0, 1, 77)
        tx = R.frame(with_byte(P0, 10, v))
        fn = R.I.r('ui8_optional_ADC_function', 0, 1)
        got[v] = (R.ram(*RX), tx)
        want = 2 if v == 2 else 0
        if fn != want: bad.append('byte 10 = %d: the function is %d, not %d' % (v, fn, want))
        if tx[10] != (77 if v == 2 else 0): bad.append('byte 10 = %d: the reply says %d' % (v, tx[10]))
        if v not in (0, 2) and (got[v] != got[0]): bad.append('a %d is not a 0: %s' % (v, differ(got[0][0], got[v][0]) or 'the reply'))
    if not differ(got[0][0], got[2][0]): bad.append('the control: a 2 is a 0')
    return bad


def limits(R):
    bad, seen = [], set()
    R.reset(); R.frame(C0)
    base = R.ram(*RX)
    for at, name in ((12, 'ui8_throttle_min'), (13, 'ui8_throttle_max')):
        for v in (0, 1, 65, 255):
            R.reset(); R.frame(with_byte(C0, at, v))
            if R.I.r(name, 0, 1) != v: bad.append('byte %d = %d: %s is %d' % (at, v, name, R.I.r(name, 0, 1)))
            seen |= set(n.split('#')[0] for n in differ(base, R.ram(*RX)))
    extra = seen - {'ui8_throttle_min', 'ui8_throttle_max'}
    if extra: bad.append('bytes 12 / 13 reach %s' % ', '.join(sorted(extra)))
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('new', nargs='+')
    ap.add_argument('--old', required=True)
    a = ap.parse_args()
    fails = 0
    for path in a.new:
        R = Rx(path)
        # the path itself: a good frame is taken, one with a wrong checksum is not
        R.frame(with_byte(P0, 9, 33)); one = R.I.r('ui8_wheel_speed_max', 0, 1)
        R.frame(with_byte(P0, 9, 44), bad=True); two = R.I.r('ui8_wheel_speed_max', 0, 1)
        bad = ['the receive path: the speed limit %d, then %d' % (one, two)] if (one, two) != (33, 33) else []
        bad += temp(R) + limits(R)
        for b in bad[:6]: print('  FAIL ' + b)
        print('rx_path: %s: %s' % (os.path.basename(path), '%d FAILED' % len(bad) if bad else
              'OK - the optional input is the throttle or nothing; bytes 12 / 13 are the throttle\'s alone'))
        fails += len(bad)
    R = Rx(a.old)
    t, l = temp(R), limits(R)
    ok = any('a 1 is not a 0' in x for x in t) and any('reach' in x for x in l)
    print('rx_path: the control %s %s' % (os.path.basename(a.old), 'fails both, as it must' if ok else 'does NOT fail: %s %s' % (t[:3], l[:3])))
    return 1 if fails or not ok else 0


if __name__ == '__main__':
    sys.exit(main())
