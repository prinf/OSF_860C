#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bus_test.py - the bus record (bus_rec.h; image 2, record (b)) on the built image: the main loop's diag_task as the chip runs
it, on m0emu, its inputs written where the firmware keeps them, against the record worked out HERE a second time.

  edges     668 / 669 and 703 / 704 steps; the signed current at -32 (not under) and -33; the reading 254 and 255 (raw_low)
  random    2,000 ms of random inputs: every field after every call; a second call in the same ms changes nothing
  first     first57_ms / first60_ms the FIRST ms, not moved later; the highest / lowest keep their first ms
  stops     the counters at 0xFFFFFFFF stay there
  held      while a save holds the record (diag_sv.phase 1) nothing of it changes
  decode    decode.py's words for a record
  control   an image without the record (no " bus" in its identity) must not pass: run it with --control ELF

usage: bus_test.py ELF [--control ELF]       exit 1 on any failure
"""
import os
import random
import struct
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decode                       # noqa: E402
import isr_cycles                   # noqa: E402

BUS = 464                           # diag_ride_t: bus (diag_ride.h)
PHASE = 48                          # diag_save_t: phase (diag_store.h; the test checks it: a held pass is not counted)
FMT = '<7I2HhH4BBBH'                # bus_rec_t, 44 B
NAMES = ['vmax_ms', 'n57', 'n60', 'first57_ms', 'first60_ms', 'neg_ms', 'imin_ms', 'vmax', 'vmax_erps', 'imin', 'imin_erps',
         'vmax_duty', 'vmax_state', 'imin_duty', 'imin_state', 'raw_low', 'stops', 'line']
assert struct.calcsize(FMT) == 44
V57, V60, NEG = 669, 704, -32


class Chip:
    def __init__(self, path):
        self.I = isr_cycles.Img(path)

    def put(self, x):
        w = self.I.w
        w('ui16_adc_voltage', 0, 2, x['volt'])
        w('ui16_motor_speed_erps', 0, 2, x['erps'])
        w('motor_isr', 3, 1, x['raw'])
        w('motor_isr', 12, 2, x['zero'])
        w('ui16_g_duty_cycle', 0, 2, x['duty'] << 8)
        w('ui8_motor_enabled', 0, 1, x['en'])
        w('ui8_brake_state', 0, 1, x['brake'])
        w('ui8_controller_adc_battery_current_target', 0, 1, x['target'])
        w('ui16_wheel_speed_x10', 0, 2, x['wheel'])
        w('ui32_ms_counter', 0, 4, x['ms'])
        w('diag_bus_stops', 0, 1, x['stops'])           # S's count and line (bus_stop_test.py tests S): copied as they are
        w('diag_bus_stop_line', 0, 2, x['line'])

    def tick(self, x):
        self.put(x)
        still = self.I.emu.call(self.I.elf.sym('diag_standstill'), self.I.sp - 64, limit=5000) is not None and self.I.emu.r[0] & 1
        self.cyc = self.I.emu.call(self.I.elf.sym('diag_bus_main'), self.I.sp - 64, limit=5000)
        return still

    def rec(self):
        b = bytes(self.I.emu.rd(self.I.addr('diag_ride') + BUS + i, 1) for i in range(44))
        return dict(zip(NAMES, struct.unpack(FMT, b)))

    def poke(self, name, v):
        off = {'n57': 4, 'n60': 8, 'neg_ms': 20}[name]
        self.I.w('diag_ride', BUS + off, 4, v)


class Model:
    def __init__(self): self.r = dict.fromkeys(NAMES, 0)

    def step(self, x, still):
        npass = x['ms']
        r = self.r
        r['stops'], r['line'] = x['stops'], x['line']
        st = (1 if x['en'] else 0) | (2 if x['brake'] else 0) | (4 if x['target'] else 0) | (8 if still else 0)
        v = x['volt']
        if v > r['vmax']: r.update(vmax=v, vmax_ms=npass, vmax_erps=x['erps'], vmax_duty=x['duty'], vmax_state=st)
        if v >= V57:
            if r['n57'] == 0: r['first57_ms'] = x['ms']
            r['n57'] = min(r['n57'] + 1, 0xFFFFFFFF)
            if v >= V60:
                if r['n60'] == 0: r['first60_ms'] = x['ms']
                r['n60'] = min(r['n60'] + 1, 0xFFFFFFFF)
        low = min(x['raw'], 254) + 1
        if r['raw_low'] == 0 or low < r['raw_low']: r['raw_low'] = low
        i = x['raw'] * 32 - x['zero']
        if i < NEG:
            r['neg_ms'] = min(r['neg_ms'] + 1, 0xFFFFFFFF)
            if i < r['imin']: r.update(imin=i, imin_ms=npass, imin_erps=x['erps'], imin_duty=x['duty'], imin_state=st)


def inputs(rnd, ms, **k):
    x = dict(volt=rnd.choice([rnd.randrange(400, 760), rnd.randrange(660, 712)]), erps=rnd.choice([0, rnd.randrange(0, 400)]),
             raw=rnd.choice([rnd.randrange(0, 8), rnd.randrange(0, 256)]), zero=rnd.choice([0, 96, rnd.randrange(0, 193)]),
             duty=rnd.randrange(0, 256), en=rnd.randrange(2), brake=int(rnd.random() < 0.2), target=rnd.choice([0, 0, rnd.randrange(256)]),
             wheel=rnd.choice([0, 0, 150]), ms=ms, stops=rnd.choice([0, rnd.randrange(256)]), line=rnd.choice([0, rnd.randrange(400, 670)]))
    x.update(k)
    return x


def run(path):
    bad = []
    C, M = Chip(path), Model()
    if 'diag_bus_main' not in C.I.elf.syms: return ['no diag_bus_main in the image'], dict.fromkeys(NAMES, 0)
    rnd = random.Random(545)
    ms, seen_still = 1000, 0

    def one(x, what):
        nonlocal seen_still
        still = C.tick(x)
        seen_still += still
        M.step(x, still)
        got = C.rec()
        diff = [k for k in NAMES if got[k] != M.r[k]]
        if diff and len(bad) < 12: bad.append('%s: %s: image %s, model %s; inputs %s' % (what, diff, [got[k] for k in diff], [M.r[k] for k in diff], x))
        C.tick(dict(x, volt=1023, raw=0, zero=192, stops=x['stops'] ^ 1, line=x['line'] ^ 1))   # the same ms again: nothing may change
        got = C.rec()
        diff = [k for k in NAMES if got[k] != M.r[k]]
        if diff and len(bad) < 12: bad.append('%s: %s: image %s, model %s; inputs %s' % (what, diff, [got[k] for k in diff], [M.r[k] for k in diff], x))

    # wired: the main loop's diag_task calls it (the first ms of all, through diag_task)
    C.put(dict(volt=650, erps=0, raw=4, zero=96, duty=0, en=0, brake=0, target=0, wheel=0, ms=ms, stops=0, line=0))
    C.I.emu.call(C.I.elf.sym('diag_task'), C.I.sp - 64, limit=400000)
    if C.rec()['vmax'] != 650: bad.append('diag_task does not take the bus record: %s' % C.rec())
    M.step(dict(volt=650, erps=0, raw=4, zero=96, duty=0, en=0, brake=0, target=0, wheel=0, ms=ms, stops=0, line=0), C.rec()['vmax_state'] & 8)
    # edges, in an order that makes each one the first of its kind
    base = dict(volt=600, erps=10, raw=3, zero=96, duty=50, en=1, brake=0, target=5, wheel=150, stops=3, line=640)
    for v in (668, 669, 670, 703, 704, 705, 669):
        ms += 1; one(dict(base, volt=v, ms=ms), 'the voltage edge %d' % v)
    for raw, zero in ((3, 128), (3, 129), (2, 97), (0, 192), (0, 192), (255, 0), (254, 0), (5, 0)):
        ms += 1; one(dict(base, raw=raw, zero=zero, ms=ms), 'the current edge %d / %d' % (raw, zero))
    if C.rec()['n57'] == 0 or C.rec()['n60'] == 0 or C.rec()['imin'] >= 0: bad.append('the edges were not taken at all: %s' % C.rec())
    # random runs; the standstill must be seen
    for k in range(2000):
        ms += 1
        x = inputs(rnd, ms) if k % 7 else inputs(rnd, ms, en=0, erps=0, wheel=0)
        one(x, 'random pass %d' % k)
    if not seen_still: bad.append('the standstill never came: the state bit 8 is untested')
    # the counters stop
    for name in ('n57', 'n60', 'neg_ms'):
        C.poke(name, 0xFFFFFFFF); M.r[name] = 0xFFFFFFFF
    ms += 1; one(dict(base, volt=740, raw=0, zero=150, ms=ms), 'the counters at their end')
    # held by a save (diag_sv.phase 1; diag_ride_tick read at this offset shows it is the phase: its pass is not counted)
    before = C.rec()
    p0 = C.I.r('diag_ride', 12, 4)
    C.I.w('diag_sv', PHASE, 1, 1)
    C.I.emu.call(C.I.elf.sym('diag_ride_tick'), C.I.sp - 64, regs={0: 0, 1: 0}, limit=50000)
    if C.I.r('diag_ride', 12, 4) != p0: bad.append('diag_sv.phase at offset %d is not the save phase (diag_ride_tick counted its pass)' % PHASE)
    C.put(dict(base, volt=1000, raw=0, zero=192, ms=ms + 1))
    C.I.emu.call(C.I.elf.sym('diag_bus_main'), C.I.sp - 64, limit=5000)
    if C.rec() != before: bad.append('a save holds the record, and the bus record changed: %s' % C.rec())
    C.I.w('diag_sv', PHASE, 1, 0)
    ms += 2; one(dict(base, volt=600, ms=ms), 'after the save: the ms counted again')
    # decode.py's words
    sb = bytearray(768)
    struct.pack_into(FMT, sb, BUS, *[M.r[k] for k in NAMES])
    words = '\n'.join(decode.bus_words(bytes(sb)))
    r = M.r
    for want in ('highest %d steps' % r['vmax'], 'at or over 57 V: %d ms' % r['n57'], 'at or over 60 V: %d ms' % r['n60'],
                 'lowest %d (15-bit units' % r['imin'], 'under the zero: %d ms' % r['neg_ms'], 'lowest battery reading before the zero: %d steps' % (r['raw_low'] - 1),
                 'S: %d stops, line %d steps' % (r['stops'], r['line'])):
        if want not in words: bad.append('decode.py: "%s" not in its words:\n%s' % (want, words))
    if 545 not in decode.BUS_IDS: bad.append("decode.py's BUS_IDS: %s" % (decode.BUS_IDS,))
    # the volts (the review of 767fabb, A2 / B7): the scale is bus_rec.h's, read from the header; 704 steps and the line 669
    import re
    uv = int(re.search(r'#define BUS_REC_UV_PER_STEP\s+(\d+)u', open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'bus_rec.h')).read()).group(1))
    sb2 = bytearray(768)
    struct.pack_into(FMT, sb2, BUS, *[dict(M.r, vmax=704, stops=3, line=669)[k] for k in NAMES])
    w2 = '\n'.join(decode.bus_words(bytes(sb2)))
    for want in ('highest 704 steps (%.1f V at %.1f mV a step)' % (704 * uv / 1e6, uv / 1e3), 'line 669 steps (%.1f V)' % (669 * uv / 1e6)):
        if want not in w2: bad.append('decode.py: "%s" not in its words (the scale, bus_rec.h %d uV):\n%s' % (want, uv, w2))
    return bad, C.rec()


def main(argv):
    if len(argv) < 2: print(__doc__); return 2
    bad, rec = run(argv[1])
    print('bus_test: %s: %s' % (os.path.basename(argv[1]), ', '.join('%s %s' % (k, rec[k]) for k in NAMES)))
    if '--control' in argv:
        cbad, _ = run(argv[argv.index('--control') + 1])
        if not cbad: bad.append('the control (an image without the record) passes: the test sees nothing')
        else: print('bus_test: the control FAILS as it must (%d findings; the first: %s)' % (len(cbad), cbad[0][:160]))
    for b in bad: print('  FAIL ' + b)
    print('bus_test: ' + ('FAIL' if bad else 'ALL OK'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
