#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rail_latch.py - the rail latch (next base, D2) on the built image: no sample with a phase channel at a rail is lost to
the drive. On m0emu; the interleaved part is the reviewer's model, tools/railmodel/interleaved.py (its hash below).

  rail_latch.py NEW.elf --old OLD.elf [--quick] [--card waiting|recording|sampling]
    NEW: an image with the latch (517 / 521 / 525); OLD: one without (the control: each part must FAIL on it)
  rule      the real ISR1 over all 4,096 readings of each channel, the drive on and off: rail_n counts by the peak-hold's
            own limits (diag_peak.h), with the peak-hold's budget full and used up
  lost      one rail sample in the first ISR1 of the long ms, SysTick's start at 70 places of the PWM period, at several
            interrupt loads (interleaved.py): it must reach the regulator in every one
  places    one rail sample in each of the 19 PWM cycles of each of 5 ms, at 400 and at 900 counts of phase current
  trim      the lead trim in mode 3 holds in the pass after the sample (its own reader of the count), and in that one alone
  acting    the same 70 places with the Id regulator acting: in the pass after the sample the regulator HOLDS, so the
            applied angle differs from the ride without the sample - and the compare values ISR0 writes with it. It holds in
            exactly ONE pass: the hold ends
  record    the ride record's bytes 738-739 are the count, 65535 at most (the image's own diag_ride_seal)
The OLD image is the control of all but `rule`: samples must be lost in it (or the model proves nothing).
exit 1 on a failure.
"""
import argparse
import sys
sys.dont_write_bytecode = True

import hashlib
import importlib.util
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
import isr_cycles as ic  # noqa: E402
import tqrec_cost as tc  # noqa: E402

MODEL = os.path.join(HERE, '..', 'railmodel', 'interleaved.py')
MODEL_SHA = '1fe86315a38cecc2dcbf321ac07f249dc80be392768a1d729843524ded9dc6cb'
# the loads: cycles added to each of the two PWM handlers. 397 = the interrupt budget's limit (43.5 us = 1,392 cycles a
# pair; this ride's pair is 597)
PADS = (0, 250, 397)
tc.CCU8_U_TCST = getattr(tc, 'CCU8_U_TCST', 0x50000108)


def load_model():
    src = open(MODEL, 'rb').read()
    if hashlib.sha256(src).hexdigest() != MODEL_SHA:
        raise SystemExit('rail_latch: FAIL: tools/railmodel/interleaved.py is not the reviewer\'s model (its SHA-256 differs)')
    spec = importlib.util.spec_from_file_location('interleaved', MODEL)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def offsets():
    """the model's field offsets"""
    return tc.offsets()


M = load_model()


class Sim(M.Sim):
    """the model, with a hook on every handler run: which sample gets the rail, the compare values, the regulator"""
    def __init__(self, path, O, pad=0, amp=400, act=False):
        self.act = False
        super().__init__(ic, tc, path, O, pad)
        self.amp, self.wait, self.shot = amp, None, False
        self.ccu = []
        real, I, p = self.e.call, self.I, self.p

        def call(f, sp, **kw):
            if f == I.isr1:
                if self.amp != 400:
                    p.adc = tuple(2048 + (x - 2048) * self.amp // 400 for x in p.adc)
                if self.wait == 0:
                    p.adc = (4090,) + tuple(p.adc[1:])
                    self.shot = True
                if self.wait is not None:
                    self.wait -= 1
            c = real(f, sp, **kw)
            if f == I.isr0:
                self.ccu.append(tuple(x for x in p.log if (x[0] >> 16) == 0x5000))
            return c
        self.e.call = call
        self.act = act

    def card(self, kind):
        """(the model's own sets E3's fields) a card as an accepted ARM begins it: WAITING with a hold that runs in every
        pass, RECORDING a 25 s STROKES card, or SAMPLING recipe 4 every 5 ms"""
        for what, was in tc.arm(self.I, self.field, self.O, **{'waiting': dict(sig=3, mode=3, hold=255), 'recording': {},
                                                              'sampling': dict(recipe=4, period=1, length=30)}[kind]):
            if not was:
                raise SystemExit('rail_latch: FAIL: not so: ' + what)
        if kind == 'waiting':
            self.field('rec_trig.level', 4, 0x1234567)      # (the condition true in every pass)

    def start(self, what):
        super().start(what)
        if what == 'st' and self.act:
            I = self.I
            for name, off, n, v in (('ui8_controller_adc_battery_current_target', 0, 1, 60), ('ui16_adc_voltage_cut_off', 0, 2, 0), ('i32_pll_velocity_filt_q8_8X1024', 0, 4, 150 * 67),
                                    ('ui16_motor_speed_erps', 0, 2, 150), ('ui8_brake_state', 0, 1, 0), ('ui16_g_duty_cycle', 0, 2, 160 << 8),
                                    ('motor_isr', 1, 1, 0), ('motor_isr', 24, 4, 64 * 600), ('motor_isr', 28, 4, 64 * 1600)):
                I.w(name, off, n, v)

    def arm(self):
        """the Id regulator as a ride has it: switched on, its hold-off over (foc_act_t: foc_act.h)"""
        I = self.I
        for off, n, v in ((4, 1, 2), (19, 1, 2), (18, 1, 1), (32, 1, 2), (50, 1, 100), (39, 1, 1), (20, 2, 0), (24, 4, 0), (55, 1, 0), (34, 1, 0)):
            I.w('foc_act', off, n, v)
        I.w('foc_act', 40, 2, I.r('hall_pattern_error_counter', 0, 2))
        I.w('foc_act', 38, 1, I.r('phase_trip', 4, 1))

    def rails_seen(self):
        return self.I.r(self.s_act, 0, 4)


def ready(path, O, pad=0, amp=400, act=False, card=None):
    """8 ms of the ride, the card, 8 ms more; then at the end of a 200 Hz pass. Returns the sim"""
    S = Sim(path, O, pad, amp)
    S.run_ms(8)
    if card:
        S.card(card)
    S.act = act
    S.run_ms(8)
    if act:
        S.arm()
        S.run_ms(10)
        S.arm()
    heavy = max(range(len(S.st_wall) - 5, len(S.st_wall)), key=lambda i: S.st_wall[i])
    S.run_ms((heavy - len(S.st_wall)) % 5)          # the next ms is a pass
    return S


def lost(path, O, pad, card=None, step=24):
    """phases in which no pass of the regulator got the sample"""
    S = ready(path, O, pad, card=card)
    base, r0, n = S.snap(), S.rails_seen(), 0
    places = range(0, M.PER, step)
    for d in places:
        S.restore(base)
        S.next_st += d
        S.inject_ms = S.ms
        S.run_ms(8)
        n += (S.rails_seen() == r0)
    return n, len(places)


def places(path, O, amp):
    S = ready(path, O, 0, amp)
    base, r0, n = S.snap(), S.rails_seen(), 0
    for k in range(95):
        S.restore(base)
        S.wait = k
        S.run_ms(12)
        if not S.shot:
            raise SystemExit('rail_latch: the sample was never put in')
        n += (S.rails_seen() != r0)
    return n


def acting(path, O, step=24):
    """(phases in which the sample changed nothing the drive does, phases; the regulator's angle without a sample)"""
    S = ready(path, O, act=True)
    base = S.snap()
    h = open(os.path.join(REPO, 'foc_act.h')).read()
    rail = int(re.search(r'#define FOC_ACT_HOLD_RAIL\s+(\d+)u', h).group(1))
    same = n = once = 0
    for d in range(0, M.PER, step):
        runs = []
        for sample in (False, True):
            S.restore(base)
            S.next_st += d
            S.inject_ms = S.ms if sample else -1
            deltas, holds, S.ccu = [], [], []
            for _ in range(22):
                S.run_ms(1)
                deltas.append(S.I.r('foc_act', 20, 2))
                holds.append(S.I.r('foc_act', 36, 1) == rail)
            runs.append((deltas, S.ccu))
        (d0, c0), (d1, c1) = runs
        if len(set(d0)) < 2:
            return None, (d0, S.I.r('foc_act', 33, 1), S.I.r('foc_act', 36, 1)), 0
        n += 1
        same += (d0 == d1 and c0 == c1)
        once += (sum(holds) == 5)                      # (the sample's run) one pass = 5 ms
        if (d0 == d1) != (c0 == c1):
            print('  (phase %d: the angle %s, the compare values %s)' % (d, 'same' if d0 == d1 else 'differs', 'same' if c0 == c1 else 'differ'))
    return same, n, once


def trim(path, O):
    """the lead trim in corridor mode (3), which the reg images leave unless it is written: passes of 8 ms after a rail sample that
    it held for the rail, at 14 places"""
    S = ready(path, O, act=True)
    I = S.I
    hold = [n for n in I.elf.syms if n.startswith('holdoff.')]
    n = once = 0

    def drive():
        for h in hold:
            I.w(h, 0, 1, 0)
        I.w('foc_act', 4, 1, 0); I.w('foc_act', 19, 1, 0); I.w('foc_act', 35, 1, 0); I.w('foc_act', 32, 1, 0)
        I.w('lead_trim_mode', 0, 1, 3)
        for k in range(5):
            I.w('lead_trim_cfg', 5 + k, 1, 0)       # the lower corridor 0 (the emulator's divider is unsigned)
    for _ in range(20):
        drive(); S.run_ms(1)
    base = S.snap()
    for d in range(0, M.PER, 120):
        S.restore(base); S.next_st += d; S.inject_ms = S.ms
        got = 0
        for _ in range(18):
            drive(); S.run_ms(1)
            got += I.r('lead_trim_obs', 21, 1) == 1
        n += bool(got)
        once += (got == 5)
    return n, once, I.r('lead_trim_obs', 12, 1), I.r('lead_trim_obs', 13, 1)


def rule(path):
    h = open(os.path.join(REPO, 'diag_peak.h')).read()
    low, high = (int(re.search(r'#define DIAG_PEAK_RAIL_%s\s+(\d+)u' % k, h).group(1)) for k in ('LOW', 'HIGH'))
    I = ic.Img(path)
    I.w('hall_calib_state', 0, 1, 5); I.w('motor_just_starting', 0, 1, 1)
    I.emu.call(I.elf.sym('diag_peak_set_zero'), I.sp - 64, regs={0: I.addr('diag_peak'), 1: 2048, 2: 2048, 3: 2048})
    ram = bytes(I.emu.ram)
    bad = runs = 0
    for c in range(3):
        for raw in range(4096):
            adc = [2048] * 3
            adc[c] = raw
            for on in (1, 0):
                for budget in ((2, 0) if min(abs(raw - low), abs(raw - high)) < 4 else (0,)):
                    I.emu.ram[:] = ram
                    I.w('ui8_motor_enabled', 0, 1, on)
                    I.w('diag_peak', 237, 1, budget)
                    I.p.adc = tuple(adc)
                    I.run(1, 25.0)
                    want = int(on and (raw <= low or raw >= high))
                    runs += 1
                    got = I.r('rail_n', 0, 4)
                    if got != want:
                        bad += 1
                        if bad < 4:
                            print('  rule: channel %d, reading %d, the drive %s: rail_n %d, wanted %d' % (c, raw, 'on' if on else 'off', got, want))
    I.emu.ram[:] = ram
    I.w('ui8_motor_enabled', 0, 1, 1)
    I.p.adc = (4095, 2048, 2048)
    for n in (255, 65535):                      # the word is wide enough
        I.w('rail_n', 0, 4, n)
        I.run(1, 25.0)
        runs += 1
        if I.r('rail_n', 0, 4) != n + 1:
            bad += 1
            print('  rule: after %d the count is %d' % (n, I.r('rail_n', 0, 4)))
    return bad, runs


def record(path):
    """(rail_n, the record's bytes 738-739) for a few counts"""
    I, got = ic.Img(path), []
    for n in (0, 300, 65535, 65536, 0x12345):
        I.w('rail_n', 0, 4, n)
        I.emu.call(I.elf.sym('diag_ride_seal'), I.sp - 64)
        got.append((n, I.r('diag_ride', 738, 2)))
    return got


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('new')
    ap.add_argument('--old')
    ap.add_argument('--card', action='append', choices=('waiting', 'recording', 'sampling'), default=[])
    ap.add_argument('--first', action='store_true', help='stop at the first failure (the mutants)')
    ap.add_argument('--quick', action='store_true', help='fewer places (make test)')
    a = ap.parse_args()
    O, fails, step = offsets(), [], (120 if a.quick else 24)

    def say(ok, text):
        print('  %s  %s' % ('ok  ' if ok else 'FAIL', text), flush=True)
        if not ok:
            fails.append(text)
            if a.first:
                print('rail_latch: FAIL (the first)')
                sys.exit(1)
    print('rail_latch: %s%s' % (os.path.basename(a.new), ', the control ' + os.path.basename(a.old) if a.old else ''))
    # (a reader that does not keep the count it saw holds for ever, and the compiler drops its word)
    syms, gone = ic.Img(a.new).elf.syms, False
    for w, who in (('rails_seen.', 'the regulator'), ('seen.', 'the trim')):
        kept = any(x.startswith(w) for x in syms)
        say(kept, 'readers: %s keeps the count it saw last' % who)
        gone |= not kept
    if gone:
        print('rail_latch: FAIL')               # (the rest reads these words)
        return 1
    got = record(a.new)
    say(all(r == min(n, 65535) for n, r in got), 'record: (count, bytes 738-739) %s' % got)
    bad, n = rule(a.new)
    say(not bad, 'rule: %d readings through ISR1, %d wrong' % (n, bad))
    for card in [None] + a.card:
        for pad in PADS:
            k, n = lost(a.new, O, pad, card, step)
            say(k == 0, 'lost: a rail sample lost at %d of %d places (%s, %d cycles more per PWM handler)' % (k, n, 'a card ' + card.upper() if card else 'no card', pad))
    for amp in (400, 900):
        k = places(a.new, O, amp)
        say(k == 95, 'places: seen at %d of 95 (%d counts)' % (k, amp))
    k, n, once = acting(a.new, O, step)
    say(k is not None, 'acting: the regulator acts in a ride without a sample' + ('' if k is not None else ' (angle %s, why %d, hold %d)' % n))
    if k is None:
        print('rail_latch: FAIL')               # (nothing to compare)
        return 1
    say(k == 0, 'acting: the drive does the same with and without the sample at %d of %d places' % (k, n))
    say(once == n, 'acting: the regulator holds in exactly one pass at %d of %d places' % (once, n))
    k, once, mode, why = trim(a.new, O)
    say(k == 14 and mode == 3 and why == 0, 'trim: held for the rail at %d of 14 places (mode %d, why %d)' % (k, mode, why))
    say(once == 14, 'trim: in exactly one pass at %d of 14' % once)
    if a.old:
        k, n = lost(a.old, O, 0, None, step)
        say(k > 0, 'the control: lost at %d of %d places' % (k, n))
        k = places(a.old, O, 900)
        say(k < 95, 'the control: seen at %d of 95 (900 counts)' % k)
        k, n, _ = acting(a.old, O, step)
        say(k is not None and 0 < k < n, 'the control: the drive does the same with and without the sample at %s of %s places' % (k, n))
        k, _, mode, why = trim(a.old, O)
        say(k < 14 and mode == 3 and why == 0, 'the control: the trim held at %d of 14 places' % k)
    print('rail_latch: %s' % ('ALL OK' if not fails else 'FAIL (%d)' % len(fails)))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
