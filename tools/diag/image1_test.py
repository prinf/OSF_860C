#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""image1_test.py - image 1's effort and catch-up, on built images' own code (m0emu), whole 25 ms passes of the application.

  image1_test.py NEW.elf [NEW.elf ...] --old OLD.elf
    OLD: an image with the whole turn's mean (469, or 501 / 509): the push's curve and "as before" are taken from it
  effort    Power mode's effort is the rule written HERE a second time, at 0 to 20 samples held, 7 to 120 rpm, any push,
            the last crank edge 0 to 150 ms ago; with none held it is OLD's
  slip      the crank turned by the chip's own new_torque_sample, strokes of any height, and the push gone from any place of the
            turn for 0.15 or 0.6 s (a chain that slips), or a foot lifted in the first turn: where OLD drops the help the effort
            is OLD's number, and until a push is back nothing of before the drop counts. Also after a pedal stop (the code
            0x80), and over 300 places with no stop
  order     after "assist without rotation" has looked at OLD's number, before the startup boost
  edges     SysTick's own time of the last crank edge: a forward edge of another code, nothing else
  stopped   a crank that stops under a hard push: the effort is back at the mean within 0.1 s
  catch_up  the speed it may act up to: each guard one under, on and one over its line; the first 40 passes after the target
            left 0; never with the throttle, the startup assist, another mode, the brake
  ramp      the 200 Hz pass and the duty's ms: 202 a ms under that speed and not slowing, else today's
  others    eMTB, OFF, walk, cruise: what reaches the motor is OLD's pass by pass; in Power the screen's torque is
  OLD itself must FAIL effort (the control)
"""
import argparse
import math
import os
import random
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rx_path as rx  # noqa: E402

OUT = ('ui8_controller_adc_battery_current_target', 'ui8_controller_duty_cycle_target', 'ui8_controller_duty_cycle_ramp_up_inverse_step',
       'ui8_controller_duty_cycle_ramp_down_inverse_step', 'tq_ped_dem', 'ui16_adc_pedal_torque_delta_no_boost', 'ui8_motor_enabled')


class Bike:
    def __init__(self, path):
        self.R = rx.Rx(path)
        rx.warm(self.R)

    def get(self, name): return self.R.I.r(name, 0, self.R.size(name))

    def put(self, **v):
        for n, x in v.items(): self.R.I.w(n, 0, self.R.size(n), x)

    def samples(self, held, pos, values):
        for i, v in enumerate(values): self.R.I.w('ui16_TSamples', 2 * i, 2, v)
        if 'ui8_effort_samples' in self.R.I.elf.syms: self.put(ui8_effort_samples=20)
        self.put(ui8_TSamplesNum=held, ui8_TSamplesPos=pos, ui16_TSum=sum(values[(pos - 1 - k) % 20] for k in range(held)))

    def ride(self, push=0, rpm=60, now=100000, edge=0, **v):
        """a pass: the sensor's reading over its zero, the crank's speed, the time and the last edge's age"""
        self.put(ui32_ms_counter=now, ui8_motor_enabled=1, **v)         # (the drive's start needs the timers: put on by hand)
        if 'ui32_last_cadence_ms' in self.R.I.elf.syms: self.put(ui32_last_cadence_ms=now - edge)
        rx.ride(self.R, ui16_adc_torque_filtered=self.get('ui16_adc_pedal_torque_offset_set') + push,
                ui16_cadence_sensor_ticks=57142 // rpm if rpm else 0, ui16_adc_voltage=600)

    def norm(self, push): return min(160, push * 160 // self.get('ui16_adc_pedal_torque_range'))

    def effort(self): return self.get('ui16_adc_pedal_torque_delta')

    def dropped(self):
        """today's push is under its own turn's mean"""
        return self.get('ui16_adc_pedal_torque_filtered_noExpo') < self.get('ui16_TSum') // self.get('ui8_TSamplesNum')

    def sample(self, push):
        """one of the 20 places of a turn passed, by the chip's own code"""
        self.put(ui16_adc_torque_filtered=self.get('ui16_adc_pedal_torque_offset_set') + push, ui8_pas_new_transition=1)
        self.R.I.emu.call(self.R.I.elf.sym('new_torque_sample'), self.R.I.sp - 64, limit=4000)

    def mode(self, m, level=50, **v):
        self.R.reset()
        self.put(ui8_riding_mode=m, ui8_riding_mode_parameter=level, ui8_startup_boost_enabled=0, **v)


def curve(O):
    """the push's curve (kilograms, then expo), reading by reading, out of OLD: one sample held is its own mean"""
    O.mode(1)
    c = []
    for v in range(161):
        O.samples(1, 1, [v] + [0] * 19)
        O.ride(push=300)
        c.append(O.effort())
    assert c[0] == 0 and c[160] > c[40] > c[10] > 0, 'image1_test: the curve of OLD: %s' % c[::20]
    return c


def rule(c, rpm, held, pos, values, push, edge, new=20):
    """new: how many samples are from after the drop; those before it count as 0"""
    n = min(max(2, min(10, (rpm + 3) // 6)), held)
    mean = c[sum(values[(pos - 1 - k) % 20] for k in range(min(n, new))) // n]
    over = 307 + (max(30, min(60, rpm)) - 30) * 77 // 30
    return max(mean, c[push] * 256 // over) if edge < 100 else mean


def effort(N, O, c, n, seed=1):
    bad, g, met = [], random.Random(seed), dict(push=0, mean=0)
    for k in range(n):
        held = g.choice((0, 1, 2, 3, 9, 10, 11, 19, 20))
        pos, rpm, edge = g.randrange(20), g.choice((7, 15, 19, 20, 29, 30, 31, 45, 59, 60, 61, 75, 90, 120)), g.choice((0, 24, 99, 100, 150))
        top = g.choice((20, 60, 160))
        values, a, b = [g.randrange(top + 1) for _ in range(20)], g.randrange(300), g.randrange(1, 300)
        for B in (N, O):
            B.mode(1)
            B.ride(push=a, rpm=rpm)
            B.samples(held, pos, values)
            B.put(ui16_TSampleOld=values[pos])
            B.ride(push=b, rpm=rpm, edge=edge)
        read = N.get('ui8_pedal_cadence_RPM')
        push = (N.norm(a) + N.norm(b)) >> 1
        whole = not held or O.dropped()
        want = O.effort() if whole else rule(c, read, held, pos, values, push, edge)
        if not whole: met['push' if want != rule(c, read, held, pos, values, push, 100) else 'mean'] += 1
        if N.effort() != want and len(bad) < 6: bad.append('%d held, %d rpm, edge %d ms ago, readings %d %d: the effort is %d, not %d' % (held, read, edge, a, b, N.effort(), want))
        if N.get('ui16_adc_pedal_torque_delta_no_boost') != O.get('ui16_adc_pedal_torque_delta_no_boost'): bad.append("the screen's torque is not OLD's")
    if min(met.values()) < n // 10: bad.append('the test does not reach both: %s' % met)
    return bad


def turned(N, O, what, cycles, push, gone, rest, stop=None):
    """60 rpm, 25 ms cycles, a place of the turn every other cycle; push(place): the reading; gone: the cycles it is at `rest`.
    stop: the cycle of a pedal stop. While OLD's push is under its turn's mean the effort is OLD's; after it the rule's, without the samples from before"""
    for B in (N, O):
        B.mode(1)
        B.put(ui8_TSamplesNum=0, ui16_TSum=0, ui8_TSamplesPos=0, ui16_adc_pedal_torque_filtered_noExpo=0)
    new, drops, over, before = 20, 0, None, 0
    for k in range(cycles):
        v = rest if k in gone else push((k // 2) % 20)
        for B in (N, O):
            if k == stop:
                B.put(ui8_pas_new_transition=0x80); B.R.I.emu.call(B.R.I.elf.sym('new_torque_sample'), B.R.I.sp - 64, limit=4000)
                if B.get('ui8_TSamplesNum'): return '%s: the pedal stop leaves samples' % what, 0
            elif k % 2 == 0: B.sample(v)
            B.ride(push=v, rpm=60, ui8_assist_level_flag=1)
        if k % 2 == 0 and k != stop: new = min(20, new + 1)
        held = N.get('ui8_TSamplesNum')
        dropped = held > 0 and O.dropped()
        if dropped: new = 0
        drops += dropped and k in gone
        want = O.effort() if dropped or not held else rule(O.c, N.get('ui8_pedal_cadence_RPM'), held, N.get('ui8_TSamplesPos'), [N.R.I.r('ui16_TSamples', 2 * i, 2) for i in range(20)],
                                               (N.norm(v) + N.norm(before)) >> 1, 0, new)
        before = v
        if not over and N.effort() != want: over = '%s, cycle %d, %d samples held, %d of them new: the effort is %d, not %d' % (what, k, held, new, N.effort(), want)
    return over, drops


def slip(N, O, c):
    bad, dropped = [], 0
    O.c = c
    for peak in (60, 120, 180, 240, 290):           # readings over the zero; the rest reads 28 (the bike's)
        wave = lambda place: 28 + int((peak - 28) * abs(math.sin(math.pi * place / 10)))
        for at in range(0, 20, 3):
            for ms in (150, 600):
                over, n = turned(N, O, 'a slip of %d ms at place %d, strokes to %d' % (ms, at, peak), 100 + 2 * at + ms // 25, wave, range(80 + 2 * at, 80 + 2 * at + ms // 25), 28)
                dropped += n
                if over: bad.append(over)
    for held in range(1, 19):                        # a foot lifted in the first turn, the sensor at its zero
        over, n = turned(N, O, 'a foot lifted after %d places' % held, 2 * held + 12, lambda place: 150, range(2 * held, 2 * held + 12), 0)
        dropped += n
        if not n: bad.append('a foot lifted after %d places: OLD does not drop the help' % held)
        if over: bad.append(over)
    wave = lambda place: 28 + int(150 * abs(math.sin(math.pi * place / 10)))
    for stop in (61, 62, 70, 76):                   # a pedal stop, and the pedals on (a stop between two places: no sample yet)
        over, n = turned(N, O, 'a pedal stop', 110, wave, (), 0, stop)
        if over: bad.append(over)
    over, n = turned(N, O, '300 places', 600, wave, (), 0)
    if over: bad.append(over)
    return bad if dropped > 100 else bad + ['the slip: OLD drops the help in %d cycles only' % dropped]


def order(N, O, c):
    bad, zero = [], [0] * 20
    for m, want in ((60, 60), (30, 30)):            # the boost: its table at + 100 % everywhere
        N.mode(1); N.samples(20, 0, [m] * 20)
        N.put(ui16_TSampleOld=m, ui8_startup_boost_enabled=1, ui8_startup_boost_at_zero=0, ui16_startup_boost_factor_0=100, ui8_startup_boost_cadence_step=0)
        N.ride(push=m * 280 // 160, rpm=60)
        if N.effort() != 2 * c[want]: bad.append('the startup boost of + 100 %%: the effort is %d, not %d' % (N.effort(), 2 * c[want]))
    for what, ring, cadence in (("the turn's mean low, the last two places hard", zero[:18] + [160, 160], 0), ("the turn's mean high, the last two places none", [160] * 18 + [0, 0], 5)):
        for B in (N, O):
            B.mode(1); B.samples(20, 0, ring)
            B.put(ui16_TSampleOld=0, ui8_assist_without_pedal_rotation_enabled=1, ui8_assist_without_pedal_rotation_threshold=70)
            B.ride(push=0, rpm=0, edge=1000, ui8_assist_level_flag=1)
            if B.get('ui8_pedal_cadence_RPM') != cadence: bad.append('assist without rotation, %s: a cadence of %d, not %d' % (what, B.get('ui8_pedal_cadence_RPM'), cadence))
    return bad


BRAKE_OFF = {0x40040024: 0xFFFFFFFF}                # (port 0's inputs: the brake lever is not pulled)


def edges(N):
    bad, I = [], N.R.I
    if 'ui32_last_cadence_ms' not in I.elf.syms: return ["the crank's last edge: not in this image"]
    N.mode(1)
    I.p.mem.update(BRAKE_OFF)
    N.put(ui32_ms_counter=100000, ui32_last_cadence_ms=99000, ui8_motor_enabled=0)
    last, ticks, met = 99000, 1000000, 0
    # (the ms after the last line's, the code 0 to 3 forward or 4 backward, does it count)
    for wait, code, counts in [(30, k % 4, True) for k in range(12)] + [(20, 3, False), (90, 3, False), (10, 4, False), (10, 0, True), (30, 4, False), (20, 4, False), (120, None, False), (5, 1, True), (60, None, False)]:
        for ms in range(wait):
            ticks += 19
            if ms == wait - 1 and code is not None: I.w('ui32_cadence_last_ticks', 4 * code, 4, ticks)
            N.put(ui32_pwm_ticks=ticks)
            I.emu.call(I.elf.sym('SysTick_Handler'), I.sp - 64, limit=400000)
            I.p.log = []
            now = N.get('ui32_ms_counter')
            if ms == wait - 1 and counts: last = now; met += 1
            if N.get('ui32_last_cadence_ms') != last:
                bad.append("the last edge's time %d ms after code %s: %d ms ago, not %d" % (ms + 1, code, now - N.get('ui32_last_cadence_ms'), now - last)); return bad
    return bad if met > 10 else ['edges: only %d seen' % met]


def stopped(N, c):
    """30 rpm on 10 kg's mean; the crank stops under a hard push: the passes 0, 25, ... ms after the last edge"""
    N.mode(1); N.samples(20, 0, [40] * 20)
    got = []
    for t in range(0, 226, 25):
        N.ride(push=300, rpm=30, now=100000 + t, edge=t)
        got.append(N.effort())
    if any(x != c[40] for x in got[4:]): return ['a stopped crank: the effort stays at %s, the mean is %d' % (got, c[40])]
    return [] if got[1] > 2 * c[40] else ['a stopped crank: the push is never seen: %s' % got]


PULSE = 64000000 // (1680 * 2) * 8 // 5         # 1.6 s of PWM cycles


def catch_up(N):
    bad = []

    def case(what, want, passes=1, m=1, then=None, at=None, **v):
        """two passes with no target, then `passes` with a push, the last (or number `at`) with `then` over its settings; v over a case that acts (30 rpm, 8 km/h, a fresh pulse)"""
        w = dict(push=200, rpm=30, speed=80, age=0, ticks=0, ui8_riding_mode=m, ui8_m_system_state=0, ui8_brake_state=0, ui8_assist_level_flag=1, ui8_adc_battery_current_max=100)
        w.update(v)
        N.mode(m, 100)
        out = []
        for k in range(2 + passes):
            x = dict(w)
            speed, age, ticks = x.pop('speed'), x.pop('age'), x.pop('ticks')
            if k < 2: x['push'] = 0
            if then and k == (1 + passes if at is None else 2 + at): x.update(then)
            N.samples(20, 0, [40] * 20 if x['push'] else [0] * 20)
            N.put(ui16_wheel_speed_x10=speed + 1, ui16_wheel_speed_sensor_ticks=ticks, ui32_pwm_ticks=5000000, ui32_wheel_last_pwm_ticks=5000000 - age)  # (a pass takes 0.1 km/h off)
            N.ride(**x)
            out.append(N.get('ui16_controller_catch_up_erps'))
        if out[2:] != want: bad.append('catch-up, %s: %s, not %s' % (what, out[2:], want))

    on = lambda rpm: [N_rpm(rpm) * 518 >> 8]
    N_rpm = lambda rpm: min(120, 57142 // (57142 // rpm))
    for rpm in (20, 21, 30, 60, 120): case('%d rpm' % rpm, on(rpm), rpm=rpm)
    for rpm in (0, 7, 19): case('%d rpm' % rpm, [0], rpm=rpm)
    for speed in (50, 51, 250): case('%.1f km/h' % (speed / 10), on(30), speed=speed)
    for speed in (0, 49): case('%.1f km/h' % (speed / 10), [0], speed=speed)
    for age in (1, PULSE - 1): case('a pulse %d cycles ago' % age, on(30), age=age)
    for age in (PULSE, 4000000): case('a pulse %d cycles ago' % age, [0], age=age)
    ticks = N.get('ui16_wheel_perimeter') * 684 // 80      # (the last time between two pulses, at 8 km/h: the reading stays on for seconds)
    case('the wheel reads on, a fresh pulse', on(30), ticks=ticks)
    case('the wheel reads on, no pulse', [0], ticks=ticks, age=PULSE)
    case('50 passes', on(30) * 40 + [0] * 10, passes=50)
    case('the brake touched after the first second', on(30) * 40 + [0] * 3 + on(30) * 2, passes=45, then=dict(ui8_brake_state=1), at=42)
    for what, v in (('the virtual throttle', dict(ui8_throttle_feature_enabled=1, ui8_throttle_virtual=250)), ('the startup assist', dict(ui8_startup_assist_flag=1)),
                    ('the brake', dict(ui8_brake_state=1)), ('no level', dict(ui8_assist_level_flag=0)), ('an error', dict(ui8_m_system_state=64)),
                    ('eMTB', dict(m=4)), ('walk', dict(m=6)), ('cruise', dict(m=7)), ('the testing mode', dict(ui8_test_mode_flag=1))):
        case(what, [0], **v)
        if 'm' in v: v = dict(ui8_riding_mode=v['m'])
        case(what + ', after a pass that acted', on(30) + [0], passes=2, then=v)
    return bad


def ramp(N):
    bad, I = [], N.R.I
    step = lambda inv: (64000000 // (1680 * 2) // 1000 << 8) // inv
    hall = lambda erps: next(x for x in range(erps * 55 << 12, (erps * 55 + 200) << 12, 1 << 12) if ((x >> 12) * 1187 >> 16) == erps)
    for up_to, seen in ((0, (0, 0)), (0, (50, 50)), (60, (0, 0)), (60, (50, 50)), (60, (40, 59)), (60, (60, 60)), (60, (59, 60)), (60, (50, 49)), (60, (80, 59)), (1, (0, 0)), (60, (0, 59)),
                        (60, (50, 0, 0)), (60, (21, 0, 0)), (60, (48, 41, 41)), (60, (48, 42, 42)), (60, (48, 0, 30)), (60, (0, 0, 30))):
        last, now, top = seen[-2], seen[-1], max(seen)      # (an eighth under the fastest seen: 48 -> 42)
        fast = now < up_to and now >= last and now >= top - (top >> 3)
        N.mode(1)
        N.put(ui8_motor_enabled=1, ui8_controller_adc_battery_current_target=100, ui8_controller_duty_cycle_target=N.get('ui8_pwm_duty_cycle_max'), ui16_g_duty_cycle=60 << 8,
              ui8_controller_duty_cycle_ramp_up_inverse_step=186, ui16_controller_catch_up_erps=up_to, ui16_adc_motor_phase_current=0, ui16_adc_voltage=600, ui8_brake_state=0,
              ui8_riding_mode=1, tq_lim_fresh=1, tq_ped_dem=400, ui16_motor_speed_erps=now)
        I.w('motor_isr', 2, 1, 0); I.w('foc_rel', 0, N.R.size('foc_rel'), 0) if N.R.size('foc_rel') <= 4 else None
        I.emu.call(I.elf.sym('update_duty_cycle'), I.sp - 64, limit=4000)       # (the ramp's step taken over)
        for e in seen:
            I.w('tq_lim', 0, 4, 2 | 10 << 8 | 900 << 16)                        # the law's step: (900 x 8 - 2,080) x 10 / 512 = 100
            I.w('lead_trim_obs', 4, 4, 2080 << 16)                              # (Id 0, Iq)
            I.w('pll', 12, 4, hall(e) if e else 0)
            N.put(tq_lim_fresh=1)
            I.emu.call(I.elf.sym('tq_lim_pass'), I.sp - 64, limit=4000)
        flags = I.r('tq_lim', 8, 1)
        d = N.get('ui16_g_duty_cycle')
        I.emu.call(I.elf.sym('update_duty_cycle'), I.sp - 64, limit=4000)
        got, want = N.get('ui16_g_duty_cycle') - d, 100 if fast else step(186)  # (the law alone would give 100: it must bind only when the ramp is above)
        if not flags & 1: bad.append('the ramp: the law is not in force, the test does not see it')
        if bool(flags & 2) != fast or got != want:
            bad.append('the ramp, up to %d erps, %s: %d a ms, not %d; the law says binding: %s' % (up_to, seen, got, want, bool(flags & 2)))
        I.w('tq_lim', 0, 1, 0); I.emu.call(I.elf.sym('tq_lim_pass'), I.sp - 64, limit=4000)     # (the same without the law)
        d = N.get('ui16_g_duty_cycle')
        I.emu.call(I.elf.sym('update_duty_cycle'), I.sp - 64, limit=4000)
        got, want = N.get('ui16_g_duty_cycle') - d, step(24) if now < up_to and now >= top - (top >> 3) else step(186)     # (this pass is not slower than the last)
        if got != want: bad.append('the ramp, up to %d erps, %d steady: %d a ms, not %d' % (up_to, now, got, want))
        for limit in (0, 60):                                                   # (the target gone, then back: the fastest begins again)
            N.put(ui16_controller_catch_up_erps=limit, ui16_motor_speed_erps=20)
            I.w('pll', 12, 4, hall(20)); I.emu.call(I.elf.sym('tq_lim_pass'), I.sp - 64, limit=4000)
        d = N.get('ui16_g_duty_cycle')
        I.emu.call(I.elf.sym('update_duty_cycle'), I.sp - 64, limit=4000)
        if N.get('ui16_g_duty_cycle') - d != step(24): bad.append('the ramp, after %s: not the quickest from a new target' % (seen,))
    return bad


# (the mode, what is set, the pushes): eMTB, OFF, walk, cruise; Power with the feet off and the virtual throttle, and the lever
OTHERS = [(4, {}, (0, 15, 60, 120, 240)), (0, {}, (0, 120)), (6, {}, (0, 120)), (7, {}, (0, 120)),
          (1, dict(ui8_throttle_feature_enabled=1, ui8_throttle_virtual=90), (0,)), (1, dict(ui8_throttle_feature_enabled=1, ui8_optional_ADC_function=2, ui8_throttle_min=40, ui8_throttle_max=180), (0,))]


def others(N, O, n):
    bad, met = [], [0] * len(OTHERS)
    for i, (m, v, pushes) in enumerate(OTHERS):
        g = random.Random(i)
        for B in (N, O): B.mode(m, 120, ui8_assist_level_flag=1, ui16_wheel_speed_x10=100)
        for k in range(n):
            w = dict(push=g.choice(pushes), rpm=g.choice((0, 7, 20, 45, 60, 90)), edge=g.choice((0, 50, 200)), ui16_wheel_speed_sensor_ticks=g.choice((2000, 6000)),
                     ui8_riding_mode=m, ui8_m_system_state=0, ui8_assist_level_flag=1, **v)
            s = (g.choice((0, 1, 10, 20)), g.randrange(20), [g.randrange(1, 120) if w['push'] else 0 for _ in range(20)])
            pot = g.choice((700, 1500, 3500))
            for B in (N, O):
                B.R.I.p.mem[rx.POT] = pot
                B.samples(*s)
                B.ride(**w)
            a, b = [[B.get(x) for x in OUT] for B in (N, O)]
            met[i] += a[0] > 0
            if a != b:
                bad.append('mode %d %s, pass %d: %s' % (m, v, k, [(x, p, q) for x, p, q in zip(OUT, a, b) if p != q])); break
    if not all(met[:1] + met[2:]): bad.append('others: a mode reaches no target: %s' % met)
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('new', nargs='+')
    ap.add_argument('--old', required=True)
    ap.add_argument('--n', type=int, default=400)
    a = ap.parse_args()
    O = Bike(a.old)
    c, fails = curve(O), 0
    for path in a.new:
        N = Bike(path)
        if 'ui16_controller_catch_up_erps' not in N.R.I.elf.syms: print('image1_test: FAILED: %s has no catch-up' % path); return 1
        bad = effort(N, O, c, a.n) + slip(N, O, c) + order(N, O, c) + edges(N) + stopped(N, c) + catch_up(N) + ramp(N) + others(N, O, 40)
        for b in bad[:8]: print('  FAIL ' + b)
        print('image1_test: %s: %s' % (os.path.basename(path), '%d FAILED' % len(bad) if bad else 'OK - the effort is the rule, a push that is gone is gone, a stopped crank falls back, the catch-up acts where it may, the other modes are as before'))
        fails += len(bad)
    if not effort(O, O, c, 40): fails += 1; print('image1_test: the control does NOT fail')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
