#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rx_path.py - a display's frame through a built image's OWN receive path (communications_controller: the checksum, the
decode, the reply), on m0emu. B3: the motor-temperature path is out.

  rx_path.py NEW.elf [NEW.elf ...] --old OLD.elf
    NEW: an image without the temperature path (529 / 533 / 537 / 513); OLD: one that has it, the control
  temp      every value of the periodic frame's byte 10 (the optional input): any but 2 (the throttle) leaves every byte
            of RAM but the received frame as 0 does, and the reply is 0's; the reply's byte 10 is the throttle for a 2,
            else 0. OLD must FAIL the first (a 1, "temperature", is kept there)
  divide    D3: a pass divides by 0 for no received value; eMTB's 255 acts as its 254
  e07       D3: E07 trips after the passes OLD trips after with the display's 2, over every pattern of eight passes
  bounds    D3: every value of each bounded byte or pair of bytes, and what the motor then holds; a value inside the
            range as sent. OLD must fail every one of them
  --frames FILE [--base ELF]: the display's own frames (its tools/frames-*, "H" / "P" lines; the ONE file FRAMES_OF
            names), each settings' frames one after the other: NEW[0] holds every bounded value as sent. With BASE (the
            same image before a change that the display must not see: D3, G2's removals): it does with every frame what
            BASE does, in every byte of RAM, but for the variable of a value the frame itself sends past its range (named
            and counted). --ride (with BASE): after every periodic frame also what the application's 25 ms pass does, three
            of them on pedals, cadence, speed, lever and battery drawn at random, the writes to the peripherals too; every
            8th setting with the coaster brake's bit set; every setting's start frames once before any configuration; and
            two controls that must differ (Torque mode's number, and eMTB's parameter 10)
  modes     G2: byte 8 asks for Power (1) or eMTB (4); 9 keeps the mode (the lube request); any other is OFF
  limits    the configuration's bytes 12 / 13 are the throttle's limits, and nothing else in RAM follows them in NEW
exit 1 on a failure. Its mutants: rx_path_mut.py (builds images; not in make test)
"""
import argparse
import hashlib
import os
import random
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
        self.start = self.cold = bytes(self.I.emu.ram)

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


# D3: (what, the frame, the byte, how many, the variable, the value held for a sent one)
BOUNDS = [
    ('the speed limit', P0, 9, 1, 'ui8_wheel_speed_max', lambda v: v if 1 <= v <= 99 else 25),
    ('the cut-off', C0, 3, 2, 'ui16_adc_voltage_cut_off', lambda v: (v if 390 <= v <= 667 else 422) * 100 // 87),
    ('the perimeter', C0, 5, 2, 'ui16_wheel_perimeter', lambda v: v if 750 <= v <= 3000 else 3000),
    ('the torque range', C0, 78, 2, 'ui16_adc_pedal_torque_range', lambda v: 65535 if v < 50 else v),
]

OUTSIDE = [lambda v: not 1 <= v <= 99, lambda v: not 390 <= v <= 667, lambda v: not 750 <= v <= 3000, lambda v: v < 50]
# what a value past its range may move
MOVES = [['ui8_wheel_speed_max'], ['ui16_adc_voltage_cut_off', 'ui16_adc_voltage_shutdown'], ['ui16_wheel_perimeter'], ['ui16_adc_pedal_torque_range']]


def bounds(R, fast=False):
    bad = []
    for what, body, at, n, name, want in BOUNDS:
        first = None
        edges = (0, 1, 2, 49, 50, 51, 98, 99, 100, 101, 254, 255, 256, 388, 389, 390, 391, 422, 667, 668, 748, 749, 750, 751, 2999, 3000, 3001, 32768, 65236, 65535)
        values = range(256) if n == 1 else edges + tuple(range(0, 65536, 4099 if fast else 257))
        for v in values:
            R.reset()
            R.frame(with_byte(body, at, v) if n == 1 else with_byte(with_byte(body, at, v & 255), at + 1, v >> 8))
            got = R.I.r(name, 0, n)
            if got != want(v) and first is None: first = '%s: %d sent, %d held, not %d' % (what, v, got, want(v))
        if first: bad.append(first)
    # the shutdown: never under the floor's (the edges and the band where a high one wraps; every value: emtb_test.c)
    R.reset(); R.frame(with_byte(with_byte(C0, 3, 390 & 255), 4, 390 >> 8))
    floor, low = R.I.r('ui16_adc_voltage_shutdown', 0, 2), []
    for v in (0, 86, 87, 88, 389, 390, 667, 668, 57015, 57016, 57103, 57104, 57105, 57250, 57354, 57406, 57407, 65535):
        R.reset(); R.frame(with_byte(with_byte(C0, 3, v & 255), 4, v >> 8))
        if R.I.r('ui16_adc_voltage_shutdown', 0, 2) < floor: low.append(v)
    if low: bad.append('the shutdown under the floor\'s %d: %s sent' % (floor, low))
    # E07's delay: no byte
    seen = []
    for v in (0, 1, 2, 5, 6, 255):
        R.reset(); R.frame(with_byte(C0, 57, v)); seen.append(R.ram(*RX))
    moved = set(sum((differ(seen[0], s) for s in seen[1:]), []))
    if moved: bad.append("E07's delay: byte 57 reaches %s" % ', '.join(sorted(moved)))
    return bad


# the display's frames, the one file this is said of: its tools/frames-2026-12-10 at this commit
FRAMES_OF = ('c27dfaa4', 'a3b7152ff9b8800621994b125d4f89f8b69e9e61a726d4320339d3e1acf70bd3')     # the display frozen for image 2 (rec-redraw; firmware b1127104); its frames.sha256 since 70f96589


POT = 0x48030B1C        # the throttle pin's result register (VADC group 1, register 7)


def warm(R):
    """the state a record starts from: the display's defaults received, the pedal's zero taken (3 s)"""
    R.reset(); R.frame(C0); R.frame(P0)
    for k in range(160):
        if k % 8 == 0: R.frame(P0)                              # (no frame for 40 passes is an error)
        ride(R, ui16_adc_torque_filtered=R.I.r('ui16_adc_pedal_torque_offset_set', 0, 2), ui16_adc_voltage=600)
    assert R.I.r('ui8_m_motor_init_state', 0, 1) and not R.I.r('ui8_m_system_state', 0, 1), 'rx_path: the warm state has an error'
    R.start = bytes(R.I.emu.ram)


DRIVEN = [0] * 10       # by riding mode: the compared passes whose current reached the motor's controller


def passes(N, B, same, seed, f, n=4):
    """what differs after n passes of the application in both images, on the same drawn inputs. f: the frame received. The
    first pass as it comes; before each other one the errors are cleared but the brake's, and the drive is put on by hand
    (its start needs the timers, which the emulator has not): so the controller's outputs are compared. Before the third,
    f again in a drawn mode (OFF, Power, eMTB, 9) and drawn bits (walk, cruise, startup assist)"""
    for k in range(n):
        g, log = random.Random(seed * 8 + k), []
        v = dict(ui16_cadence_sensor_ticks=g.choice((0, 520, 700, 1000, 1600, 6000)), ui16_wheel_speed_sensor_ticks=g.choice((0, 900, 2000, 6000)),
                 ui16_adc_voltage=g.choice((430, 520, 600)))
        batt = g.choice((0, 40, 110))
        push, pot, hall = g.choice((0, 0, 15, 30, 60, 120, 240)), g.choice((0, 700, 1500, 3500)), g.choice((0, 0, 5000000, 23000000, 50000000))      # 0, 22, 101, 221 erps
        drawn = with_byte(with_byte(with_byte(f, 8, g.choice((0, 1, 4, 9))), 3, g.choice((21, 60, 254))), 5, g.choice((4, 6, 12, 0x14, 0x24, 0x64, 0x8C)))
        wheel = g.choice((0, 30, 120, 250))
        for R in (N, B):
            if k == 2:
                R.I.w('ui16_wheel_speed_x10', 0, 2, wheel); R.frame(drawn)
            if k:
                R.I.w('ui8_m_system_state', 0, 1, R.I.r('ui8_m_system_state', 0, 1) & 2); R.I.w('ui8_motor_enabled', 0, 1, 1)
            R.I.p.mem[POT] = pot
            R.I.w('pll', 12, 4, hall)
            R.I.w('motor_isr', 2, 1, batt)      # (the filtered battery current)
            ride(R, ui16_adc_torque_filtered=R.I.r('ui16_adc_pedal_torque_offset_set', 0, 2) + push, log=log, **v)
        if log[0] != log[1]: return ['the peripherals']
        if N.I.r('ui8_controller_adc_battery_current_target', 0, 1): DRIVEN[N.I.r('ui8_riding_mode', 0, 1)] += 1
    na, nb = N.ram(), B.ram()
    return [x for x in same if na[x] != nb[x]]


def unconfigured(N, B, same, path):
    """the first periodic frames of every setting, before its configurations arrive"""
    bad, rec, n = [], '', 0
    keep = [(R, R.start) for R in (N, B)]
    for R in (N, B): R.start = R.cold
    for line in open(path):
        w = line.split()
        if w[:1] == ['R']:
            rec = line.strip()[:70]
            for R in (N, B): R.reset()
        elif w[:1] == ['P'] and not bad[10:]:
            f = bytes.fromhex(w[-1])[:-2]
            n += 1
            if N.frame(f) != B.frame(f): bad.append(rec + ' | unconfigured: the reply')
            d = passes(N, B, same, n, f, 1)
            if d: bad.append('%s | unconfigured: %s' % (rec, ', '.join(d)))
    for R, s in keep: R.start = s
    print('rx_path: %d periodic frames before any configuration' % n)
    return bad


def controls(N, B, same):
    """the comparison sees a mode that is out, and a parameter that is no longer scaled"""
    bad = []
    for what, f in (("Torque mode's 2", with_byte(with_byte(P0, 8, 2), 3, 90)), ("eMTB's parameter 10", with_byte(with_byte(P0, 8, 4), 3, 10))):
        for R in (N, B): R.reset(); R.frame(f)
        if not any('ui8_adc_battery_current_target#1' in passes(N, B, same, s, f, 2) for s in range(40)): bad.append('the control: %s does not differ' % what)
    return bad


def modes(R):
    bad = []
    for v in range(256):
        R.reset(); R.frame(with_byte(P0, 8, 4)); R.frame(with_byte(P0, 8, v))
        got = R.I.r('ui8_riding_mode', 0, 1)
        want = v if v in (1, 4) else 4 if v == 9 else 0
        if got != want: bad.append('byte 8 = %d: the mode is %d, not %d' % (v, got, want))
    return bad


def frames(new, base, path, ride_too=False):
    """the display's frames through two images: the records, the frames and the first differences"""
    if not os.path.exists(path) or hashlib.sha256(open(path, 'rb').read()).hexdigest() != FRAMES_OF[1]:
        raise SystemExit('rx_path: FAIL: %s is not the frames file of the display at %s' % ((path,) + FRAMES_OF[:1]))
    N, B = Rx(new), Rx(base or new)
    both = (N, B) if base else (N,)
    if ride_too:
        for R in both: warm(R)
    rec, bad, count, records = '', [], 0, 0
    past, outside = [False] * len(BOUNDS), [set() for _ in BOUNDS]
    start = {n: (a, b) for (n, a), b in zip(sorted(N.ram().items()), [B.ram().get(n) for n in sorted(N.ram())])}
    same = [n for n, (a, b) in start.items() if a == b and n.split('#')[0] not in RX]
    for line in open(path):
        w = line.split()
        if not w: continue
        if w[0] == 'R':
            rec = line.strip(); records += 1
            past = [False] * len(BOUNDS)
            for R in both: R.reset()
            continue
        if w[0] not in ('H', 'P'): raise SystemExit('rx_path: an unknown line: ' + line[:60])
        f = bytes.fromhex(w[-1])
        if crc16(f[:-2]) != f[-2] | (f[-1] << 8): raise SystemExit('rx_path: a wrong checksum: ' + line[:60])
        count += 1
        if ride_too and records % 8 == 0 and f[2] == C0[2] and len(f) > 80: f = with_byte(f, 80, f[80] | 4)
        a = N.frame(f[:-2])
        b = B.frame(f[:-2]) if base else a
        for what, body, at, n, name, _ in BOUNDS:
            v = int.from_bytes(f[at:at + n], 'little')
            want = v * 100 // 87 & 0xFFFF if name == 'ui16_adc_voltage_cut_off' else v
            if f[2] == body[2] and N.I.r(name, 0, n) != want:
                bad.append('%s | %s: %s: %d sent, %d held' % (rec[:70], ' '.join(w[:-1]), what, v, N.I.r(name, 0, n)))
        na, nb = (N.ram(), B.ram()) if base else ({}, {})
        for i, (what, body, at, n, _, _) in enumerate(BOUNDS):      # a value this frame sends past its range
            if f[2] == body[2]: past[i] = OUTSIDE[i](int.from_bytes(f[at:at + n], 'little'))
        ok = sum((MOVES[i] for i in range(len(BOUNDS)) if past[i]), [])
        if f[2] == BOUNDS[0][1][2] and past[0]: outside[0].add(rec)
        for i in range(1, len(BOUNDS)):
            if past[i]: outside[i].add(rec)
        if w[0] == 'H': ok = ok + ['ui8_lead_angle_to_display']      # (G2: configurations [81] not read; the next periodic frame's [13])
        d = [n for n in same if na[n] != nb[n] and n.split('#')[0] not in ok] if base else []
        if d or a != b: bad.append('%s | %s: %s' % (rec[:70], ' '.join(w[:-1]), ', '.join(d) or 'the reply'))
        if ride_too and f[2] == P0[2]:
            d = passes(N, B, same, count, f[:-2])
            if d: bad.append('%s | %s, the passes after it: %s' % (rec[:70], ' '.join(w[:-1]), ', '.join(d)))
    if ride_too: bad += unconfigured(N, B, same, path) + controls(N, B, same)
    return records, count, bad, [n for n in start if n not in same], outside


def ride(R, log=None, **v):
    """one 25 ms pass of the application; v: variables set first; log: what it writes to the peripherals, appended"""
    for name, x in v.items(): R.I.w(name, 0, R.size(name), x)
    R.I.emu.call(R.I.elf.sym('ebike_app_controller'), R.I.sp - 64, limit=400000)
    if log is not None: log.append([x for x in R.I.p.log if x[0] >> 12 != ic.MATH >> 12])     # (the divider drives nothing)
    R.I.p.log = []


def divide(R):
    """D3: no received value makes a pass divide by 0: the torque range; eMTB's 255 acts as its 254 (a level made of either)"""
    bad, I = [], R.I
    R.reset(); R.frame(with_byte(with_byte(C0, 78, 0), 79, 0)); I.p.by_zero = 0
    for _ in range(3): ride(R, ui16_adc_torque_filtered=900)
    if I.p.by_zero: bad.append('the torque range 0: a pass divides by 0')
    got = {}
    for v in (253, 254, 255):
        R.reset(); R.frame(C0); R.frame(P0)
        for _ in range(130): ride(R, ui16_adc_torque_filtered=I.r('ui16_adc_pedal_torque_offset_set', 0, 2), ui16_adc_voltage=600)      # (3 s: the pedal's zero)
        for _ in range(40):
            ride(R, ui16_adc_torque_filtered=I.r('ui16_adc_pedal_torque_offset_set', 0, 2) + 24, ui16_adc_voltage=600, ui8_riding_mode=4,
                 ui8_riding_mode_parameter=v, ui8_assist_with_error_enabled=1, ui8_eMTB_based_on_power=0)
        got[v] = I.r('ui8_adc_battery_current_target', 0, 1)
    if not got[253] < got[254]: bad.append('eMTB: the test reaches no target: %s' % got)
    if got[255] != got[254]: bad.append('eMTB: 255 acts not as 254: %s' % got)
    return bad


OVERCURRENT = 64        # ERROR_BATTERY_OVERCURRENT, ebike_app.h


def e07(R, byte):
    """for every pattern of eight passes over / under E07's line: the passes after which it has tripped. byte: the frame's [57]"""
    out = []
    for p in range(256):
        R.reset(); R.frame(with_byte(C0, 57, byte)); R.frame(P0)
        for k in range(8):
            R.I.w('motor_isr', 2, 1, 250 if p >> k & 1 else 0)
            ride(R)
            out.append((R.I.r('ui8_m_system_state', 0, 1) & OVERCURRENT, R.I.r('ui8_error_battery_overcurrent_counter', 0, 1)))
    return out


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
    ap.add_argument('--old')
    ap.add_argument('--frames')
    ap.add_argument('--base')
    ap.add_argument('--ride', action='store_true')
    a = ap.parse_args()
    if a.frames:
        records, count, bad, other, outside = frames(a.new[0], a.base, a.frames, a.ride and a.base)
        for b in bad[:20]: print('  FAIL ' + b)
        print('rx_path: %d settings, %d frames: %s' % (records, count, '%d frames DIFFER' % len(bad) if bad else 'OK - ' + ('the same in every byte of RAM' + (', and after the passes' if a.ride else '') if a.base else 'every bounded value held as sent')))
        for (what, *_), o in zip(BOUNDS, outside): print('  %s past its range in %d settings%s' % (what, len(o), ', e.g. ' + sorted(o)[0][:90] if o else ''))
        if a.ride: print('  passes whose current reached the controller, by riding mode: %s' % ', '.join('%d: %d' % x for x in enumerate(DRIVEN) if x[1]))
        if a.base: print('  not compared (not in both, or not the same before the first frame): %s' % (', '.join(other) or 'none'))
        return 1 if bad or not count or (a.ride and not all(DRIVEN[m] for m in (1, 4, 6, 7))) else 0
    if not a.old: raise SystemExit('rx_path: --old is missing')
    fails = 0
    timing = e07(Rx(a.old), 2)                          # (the passes to a trip with the display's 2, where the byte still counts)
    if e07(Rx(a.old), 6) == timing or not any(x for x, _ in timing): raise SystemExit('rx_path: the control of E07\'s timing')
    for path in a.new:
        R = Rx(path)
        # the path itself: a good frame is taken, one with a wrong checksum is not
        R.frame(with_byte(P0, 9, 33)); one = R.I.r('ui8_wheel_speed_max', 0, 1)
        R.frame(with_byte(P0, 9, 44), bad=True); two = R.I.r('ui8_wheel_speed_max', 0, 1)
        bad = ['the receive path: the speed limit %d, then %d' % (one, two)] if (one, two) != (33, 33) else []
        bad += temp(R) + limits(R) + bounds(R) + divide(R) + modes(R)
        if e07(R, 6) != timing: bad.append("E07's delay: not two passes")
        for b in bad[:6]: print('  FAIL ' + b)
        print('rx_path: %s: %s' % (os.path.basename(path), '%d FAILED' % len(bad) if bad else
              'OK - the optional input is the throttle or nothing; bytes 12 / 13 are the throttle\'s alone; the bounds hold'))
        fails += len(bad)
    R = Rx(a.old)
    t, l, o = temp(R), limits(R), bounds(R, fast=True) + divide(R) + modes(R)
    ok = any('a 1 is not a 0' in x for x in t) and any('reach' in x for x in l) and len(o) == len(BOUNDS) + 4 + 3      # (3: the modes 2, 3 and 5)
    print('rx_path: the control %s %s' % (os.path.basename(a.old), 'fails every one, as it must' if ok else 'does NOT fail: %s %s %s' % (t[:3], l[:3], o)))
    return 1 if fails or not ok else 0


if __name__ == '__main__':
    sys.exit(main())
