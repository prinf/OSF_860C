#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""act_out_side.py - L1 item 3 (the hub's ruling of 2026-12-12 11:08 / 11:38): the loop image (557) has no Id regulator
(foc_act); its drive must do what 553 does WITH THE REGULATOR OFF, on the built images, on m0emu.py, side by side.

"553 with foc_act off" (the hub 11:38): 553 standing through its arming (1 s after the start: foc_act.start ARMED, mode 2),
then its mode byte written 0 as the hub would write it over the link (start becomes HUB; R treats HUB as ARMED). 557: its
start rule alone (ARMED), R's frame the constant 16, no angle, no hold of the trim.

  F  the display's frames: every frame of the display's file (rx_path.FRAMES_OF), through each image's own receive path
     (communications_controller), and after each periodic frame the application's 25 ms passes on drawn inputs
     (rx_path.passes); both images start in the state after the arming. Every reply and every shared RAM variable equal
  R  a ride (the Hill dump of 2026-12-11 s34 i2, compressed): 1.2 s standing (the arming), then the lever: the battery
     target 21.5 A, the reading 10.5 A at full duty (under the battery cap of the display's configuration frame C0, 69
     steps: over it the overshoot cut acts in both), the speed 111 -> 326 erps; the lever eased to 9 A at speed (the reading over the target: R walks down); the lever released (326 -> 0 erps); pedalling at 150 erps with the brake pulled twice. Each ms: the PWM handlers 19 or
     20 times (isr_cycles' rotor and currents), SysTick, every 25th ms the application's pass (its battery target and duty
     target replaced by the ride's afterwards: the lever's), every 100th ms a periodic frame. Every peripheral write of every handler run and every shared
     RAM variable equal, ms after ms
  met    the ride is what it says: the trim acting in mode 2 (why OK) for passes, field weakening over 0, R under 0,
         A's start HUB and its regulator idle, B's start ARMED
  CONTROL  R again with 553's regulator left ON (its mode byte as armed): the drive must differ (the comparison sees the
         regulator), and F's controls (rx_path.controls) must differ

What differs and is not compared: the objects of one image only (A: foc_act, foc_poll, foc_cut_pass / _trip, rails_seen,
the peak-hold's; B: foc_start_code and the loop's shadow, loop_*),
motor_isr's tail in B (item 1's), the handlers' own durations (irq0_max, irq1_max).

    act_out_side.py 553.elf 557.elf [--frames FILE] [--ride-s S] [--skip-frames]     exit 1 on any failure
    act_out_side.py 553.elf 557.elf --trace [--ride-s S]     the ride alone, 557's drive printed every 250 ms
"""
import argparse
import math
import os
import re
import sys
import time
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic             # noqa: E402
import rx_path as rx                # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
PORT0_IN, BRAKE_BIT = 0x40040024, 1 << 10       # the brake pin, low = braking (tqrec_cost.py)
VADC_G1_RES6, PACK = 0x48030B18, 559            # the pack's reading (bus_stop_test.py): 559 steps = 47.6 V, the Hill run's
STEPS_A = 1 / 0.16                              # battery target steps an ampere
ONLY_A = ('foc_act', 'foc_poll', 'foc_cut_pass', 'foc_cut_trip', 'rails_seen', 'diag_peak', 'diag_peak_ring', 'diag_peak_last_tick')
ONLY_B = ('foc_start_code',
          # L1's shadow (loop_hook.c, loop_rules.c): it acts on nothing, so the drive compared above must not see it
          'loop_isr', 'loop_acc', 'loop_obs', 'loop_ride', 'loop_vlen', 'loop_par', 'loop_s', 'loop_turn', 'loop_vbus_mv',
          'loop_vbus0_mv', 'loop_iq_now', 'loop_iq_last', 'lr')
OWN = ('irq0_max',)
APP_OUT = ('ui8_controller_adc_battery_current_target', 'ui8_controller_duty_cycle_target', 'ui8_m_system_state', 'ui8_motor_enabled')


def layout(header, field):
    """a field's offset from its header's layout comment ("uint8_t  mode;  // 4: ..."): a moved field stops the tool"""
    m = re.search(r'\b%s;\s*//\s*(\d+):' % re.escape(field), open(os.path.join(REPO, header)).read())
    if not m:
        raise SystemExit('act_out_side: %s no longer states %s\'s offset' % (header, field))
    return int(m.group(1))


MODE, START, STATE = layout('foc_act.h', 'mode'), layout('foc_act.h', 'start'), layout('foc_act.h', 'state')
WHY, R_Q88 = layout('lead_trim.h', 'why'), layout('foc_rel.h', 'r_q8_8')


class Side:
    """the two images, A (553) and B (557), as rx_path's Rx (the receive path and the application) plus the handlers"""

    def __init__(self, a, b):
        self.A, self.B = rx.Rx(a), rx.Rx(b)
        ic.EXEMPT_FIELDS['motor_isr'] = [(ic.irq1_max_offset(REPO), 2)]
        oa, ob = ic.objects(self.A.I), ic.objects(self.B.I)
        self.common = sorted(n for n in set(oa) & set(ob) if n.split('#')[0] not in OWN)
        self.oa, self.ob = oa, ob
        self.only = (sorted(set(oa) - set(ob)), sorted(set(ob) - set(oa)))
        for n in self.only[0]:
            if n.split('#')[0] not in ONLY_A: raise SystemExit('act_out_side: %s is in 553 only and not named here' % n)
        for n in self.only[1]:
            if n.split('#')[0] not in ONLY_B: raise SystemExit('act_out_side: %s is in 557 only and not named here' % n)

    def both(self):
        return (self.A, self.B)

    def differ(self):
        """the shared RAM variables that differ now (motor_isr: its common part, without irq1_max)"""
        out = []
        for n in self.common:
            va, sa = self.oa[n]; vb, sb = self.ob[n]
            if n.split('#')[0] == 'motor_isr':
                sb = sa = min(sa, sb)
            x = self.A.I.emu.ram[va - 0x20000000:va - 0x20000000 + sa]
            y = self.B.I.emu.ram[vb - 0x20000000:vb - 0x20000000 + sb]
            if sa != sb or not ic.ram_equal(n.split('#')[0], x, y):
                out.append(n)
        return out


def frames_part(a, b, path, bad, act=False):
    """F: the display's frames through both receive paths, from the state after the arming; act: 553's regulator left ACT
    (the control: the replies' REG must differ). Returns the frames run"""
    import hashlib
    if not os.path.exists(path) or hashlib.sha256(open(path, 'rb').read()).hexdigest() != rx.FRAMES_OF[1]:
        bad.append('F: %s is not the display\'s frames file of %s: the check cannot run' % (path, rx.FRAMES_OF[0]))
        return 0
    S = Side(a, b)
    A, B = S.A, S.B
    # the state after the arming: 553 start HUB and mode 0 (act: start ARMED, mode ACT); 557 its start rule's ARMED
    A.I.w('foc_act', START, 1, 1 if act else 3); A.I.w('foc_act', MODE, 1, 2 if act else 0)
    B.I.w('foc_start_code', 0, 1, 1)
    for R in S.both():
        R.start = R.cold = bytes(R.I.emu.ram)
        rx.warm(R)
    pre = [x for x in S.differ() if x.split('#')[0] not in rx.RX]
    if pre and not act:
        bad.append('F: shared variables differ before the first frame: %s' % ', '.join(pre))
        return 0
    # rx.passes compares whole objects: motor_isr (557's is 12 B longer) is compared by S.differ after each frame instead
    same = [n for n in S.common if n.split('#')[0] not in rx.RX + ('motor_isr',)]
    n, recs, nbad = 0, 0, len(bad)
    for line in open(path):
        w = line.split()
        if not w: continue
        if w[0] == 'R':
            recs += 1
            for R in S.both(): R.reset()
            continue
        f = bytes.fromhex(w[-1])[:-2]
        n += 1
        ra, rb = A.frame(f), B.frame(f)
        if act:
            if ra != rb: return n                           # (the control: a difference is what it wants)
            continue
        dd = [x for x in S.differ() if x.split('#')[0] not in rx.RX]
        if ra != rb or dd:
            bad.append('F: %s: %s' % (' '.join(w[:-1])[:60], 'the reply %s / %s' % (ra.hex(), rb.hex()) if ra != rb else ', '.join(dd)))
        if f[2] == rx.P0[2]:
            d = rx.passes(A, B, same, n, f) + [x for x in S.differ() if x.split('#')[0] == 'motor_isr']
            if d: bad.append('F: %s, the passes after it: %s' % (' '.join(w[:-1])[:60], ', '.join(d)))
        if len(bad) - nbad > 20: break
    if act: return 0
    print('act_out_side: F: %d records, %d frames through both (and the application\'s passes after each periodic one): %s'
          % (recs, n, 'every reply and shared variable equal' if len(bad) == nbad else '%d DIFFERENCES' % (len(bad) - nbad)))
    return n


# ---- R: the ride
T_PWM_US = ic.T_PWM


def profile(t):
    """(erps, battery target A, battery reading A, brake, drive on) at t seconds"""
    if t < 1.2: return 0.0, 0.0, 0.0, False, False                         # standing: the arming
    t -= 1.2
    if t < 0.3: return 0.0, 0.0, 0.0, False, True
    t -= 0.3
    if t < 4.0: return 111 + (326 - 111) * t / 4.0, 21.5, 10.5, False, True          # the lever: 21.5 A, 111 -> 326 erps
    t -= 4.0
    if t < 0.6: return 326.0, 9.0, 10.5, False, True                        # the lever eased at speed: the reading over R's target
    t -= 0.6
    if t < 1.0: return 326.0, 21.5, 10.5, False, True
    t -= 1.0
    if t < 1.5: return max(0.0, 326 - 254 * t - 72 * max(0.0, t - 1.0) * 2), 0.0, 0.0, False, True    # released
    t -= 1.5
    if t < 3.0: return 150.0, 8.0, 7.0, (0.8 < t < 1.1) or (2.0 < t < 2.2), True        # pedalling, the brake twice
    return 150.0, 8.0, 7.0, False, True


TRACE = ('ui16_g_duty_cycle', 'ui16_motor_speed_erps', 'ui8_controller_adc_battery_current_target', 'ui8_controller_duty_cycle_target', 'ui8_motor_enabled',
         'ui8_m_system_state', 'fw_lead_offset_q8_8', 'ui8_field_weakening_enabled', 'ui16_adc_motor_phase_current',
         'ui16_adc_motor_phase_current_max', 'ui8_adc_battery_current_filtered', 'i32_pll_velocity_filt_q8_8X1024',
         'debug_duty_limit_active_cnt', 'debug_overshoot_cut_cnt', 'ui8_overshoot_ref_cap', 'ui8_adc_battery_current_max', 'duty_limit_active')


def ride_part(a, b, secs, off, bad, quiet=False, trace=False):
    """R; returns (ms run, the met conditions, the first difference)"""
    S = Side(a, b)
    A, B = S.A, S.B
    exp = [A.I.r('expected_pattern_table', i, 1) for i in range(8)]
    seq = [1]
    while len(seq) < 6: seq.append(exp[seq[-1]])
    for R in S.both():
        R.I.w('diag_reset_reason', 0, 2, 0x0001)            # a power-on reset: the start rule arms (foc_act.h)
        R.I.w('hall_calib_state', 0, 1, 5)
        R.I.w('hall_irq_sample', 0, 4, seq[0] << 16)
        R.I.p.mem[PORT0_IN] = BRAKE_BIT
        R.I.p.mem[VADC_G1_RES6] = 0x80000000 | (PACK << 2)
        R.frame(rx.C0); R.frame(rx.P0)
    met = dict(trim_ok=0, fw=0, r_neg=0, a_hub=False, a_idle=True, b_armed=False, ms=0, off_at=None)
    first, drive, wrote, ang, front_t, j, ticks = None, None, False, 0.0, None, 1, 0.0
    t_wall = time.time()
    for ms in range(int(secs * 1000)):
        t = ms / 1000.0
        erps, tgt, rd, brake, on = profile(t)
        n = int(ticks + 19.0476) - int(ticks)             # PWM cycles in this ms (19,047.6 Hz)
        ticks += 19.0476
        amp = min(1800, 25 * 1.25 * tgt) if on else 0
        # the battery's current follows the duty (the phase current x duty): the reading the ride gives at full duty
        rd_now = rd * min(1.0, (B.I.r('ui16_g_duty_cycle', 0, 2) >> 8) / 254.0)
        for k in range(n):
            t0 = ms * 1000.0 + k * T_PWM_US
            ev = None
            if erps > 1:
                step = 1e6 / (6.0 * erps)
                if front_t is None: front_t = t0
                while front_t <= t0:
                    ev = (front_t, seq[j % 6]); front_t += step; j += 1
            else:
                front_t = None
            th = ang + 2 * math.pi * erps * (ic.ISR1_AT / 1e6)
            cur = tuple(int(2048 + amp * math.cos(th + math.pi / 2 - c * 2 * math.pi / 3)) for c in range(3))
            ang += 2 * math.pi * erps * T_PWM_US / 1e6
            logs = []
            for R in S.both():
                R.I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
                if ev is not None:
                    R.I.w('hall_irq_sample', 0, 4, (int(ev[0]) & 0xFFFF) | (ev[1] << 16))
                    R.I.w('hall_event_pending', 0, 1, 1)
                R.I.p.adc = cur
                R.I.p.idc = int(rd_now * 24.6)
                logs.append(R.I.run(0, t0)[2] + R.I.run(1, t0 + ic.ISR1_AT)[2])
            if logs[0] != logs[1] and drive is None:
                drive = 'ms %d, the PWM handlers\' peripheral writes (the drive)' % ms
                first = first or drive
        # SysTick, the application every 25 ms (its target then replaced by the ride's), a frame every 100 ms
        logs, own = [], []
        for R in S.both():
            R.I.p.mem[PORT0_IN] = 0 if brake else BRAKE_BIT
            R.I.p.log = []
            # the drive held on by hand (its start needs the timers, which the emulator has not: rx_path.passes)
            R.I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
            R.I.emu.call(R.I.elf.sym('SysTick_Handler'), R.I.sp - 64, limit=400000)
            if ms % 25 == 24:
                R.I.w('ui8_m_system_state', 0, 1, R.I.r('ui8_m_system_state', 0, 1) & 2)
                R.I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
                R.I.emu.call(R.I.elf.sym('ebike_app_controller'), R.I.sp - 64, limit=400000)
                # what the application computed itself, compared before the ride's values replace it
                own.append(tuple(R.I.r(n, 0, 1) for n in APP_OUT))
                R.I.w('ui8_controller_adc_battery_current_target', 0, 1, int(tgt * STEPS_A))
                R.I.w('ui8_controller_duty_cycle_target', 0, 1, 254 if tgt else 0)     # (the lever's: the duty's ceiling)
            logs.append([x for x in R.I.p.log if x[0] >> 12 != ic.MATH >> 12])
            R.I.p.log = []
        # the hub writes 553's mode byte 0 in the ms its start rule armed it (start -> HUB), before any frame
        if off and not wrote and A.I.r('foc_act', START, 1) == 1:
            A.I.w('foc_act', MODE, 1, 0)
            wrote, met['off_at'] = True, ms
        if ms % 100 == 99:
            ra, rb = A.frame(rx.P0), B.frame(rx.P0)
            if ra != rb and first is None: first = 'ms %d: the reply %s / %s' % (ms, ra.hex(), rb.hex())
        if logs[0] != logs[1] and first is None:
            first = 'ms %d, SysTick / the application: their peripheral writes' % ms
        if own and own[0] != own[1] and first is None:
            first = 'ms %d, the application\'s own targets %s: %s / %s' % (ms, APP_OUT, own[0], own[1])
        d = S.differ()
        if d and first is None:
            first = 'ms %d: %s' % (ms, ', '.join(d[:6]))
        if drive and not off:
            break                                           # (the control: the drive differs: enough)
        if ms % 5 == 4:
            met['trim_ok'] += B.I.r('lead_trim_obs', WHY, 1) == 0 and on and erps > 200
            met['fw'] += B.I.r('fw_lead_offset_q8_8', 0, 4) != 0
            met['r_neg'] += (B.I.r('foc_rel', R_Q88, 2) & 0x8000) != 0
        if wrote:
            met['a_idle'] &= A.I.r('foc_act', STATE, 1) == 0
        met['ms'] = ms + 1
        if trace and ms % 250 == 249:
            I = B.I
            print('trace %5d ms erps %5.1f: %s; trim mode %d why %d; filtered %d; r %d' % (ms + 1, erps, ' '.join('%s=%d' % (n.split('_', 1)[1], I.r(n, 0, B.size(n))) for n in TRACE if I.has(n)),
                  I.r('lead_trim_obs', WHY - 1, 1), I.r('lead_trim_obs', WHY, 1), I.r('motor_isr', 2, 1), I.r('foc_rel', R_Q88, 2)), flush=True)
        if not quiet and ms % 1000 == 999:
            print('act_out_side: R: %d ms (%.0f s wall)%s' % (ms + 1, time.time() - t_wall, '; first difference: ' + first if first else ''), flush=True)
    met['a_hub'] = A.I.r('foc_act', START, 1) == 3
    met['b_armed'] = B.I.r('foc_start_code', 0, 1) == 1
    return met, (first if off else drive)


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--frames', default=os.environ.get('DISPLAY_FRAMES', ''))
    ap.add_argument('--ride-s', type=float, default=12.0)
    ap.add_argument('--skip-frames', action='store_true')
    ap.add_argument('--trace', action='store_true')
    o = ap.parse_args(argv[1:])
    bad = []
    # the control first: 553's regulator left on must make a difference
    if o.trace:
        ride_part(o.a, o.b, o.ride_s, True, bad, quiet=True, trace=True)
        return 0
    met, first = ride_part(o.a, o.b, o.ride_s, False, bad, quiet=True)
    print('act_out_side: CONTROL (553\'s regulator left on): %s' % ('the drive differs at ' + first if first else 'NO DIFFERENCE  <- FAIL: the comparison cannot see the regulator'))
    if not first: bad.append('the control')
    met, first = ride_part(o.a, o.b, o.ride_s, True, bad)
    want = dict(trim_ok=lambda v: v >= 50, fw=lambda v: v >= 20, r_neg=lambda v: v >= 5, a_hub=bool, a_idle=bool, b_armed=bool)
    for k, f in want.items():
        if not f(met[k]): bad.append('R: the ride is not what it says: %s = %s' % (k, met[k]))
    print('act_out_side: R: %d ms, %s; the ride: trim acting (mode 2, why OK) %d passes, field weakening over 0 %d, R under 0 %d, '
          '553 start HUB %s (its mode byte written 0 at ms %s) and its regulator idle %s, 557 start ARMED %s'
          % (met['ms'], 'every peripheral write and shared variable equal' if not first else 'FIRST DIFFERENCE ' + first,
             met['trim_ok'], met['fw'], met['r_neg'], met['a_hub'], met['off_at'], met['a_idle'], met['b_armed']))
    if first: bad.append('R: ' + first)
    if not o.skip_frames:
        c = []
        k = frames_part(o.a, o.b, o.frames, c, act=True)
        print('act_out_side: F CONTROL (553\'s regulator left ACT): %s' % ('the reply differs at frame %d' % k if k else 'NO DIFFERENCE  <- FAIL: the comparison cannot see the reply\'s REG'))
        if not k: bad.append('F: the control' + (': ' + c[0] if c else ''))
        frames_part(o.a, o.b, o.frames, bad)
    for x in bad[:30]:
        print('act_out_side: FAIL: %s' % x)
    print('act_out_side: %s' % ('FAIL' if bad else 'ALL OK - 557 drives as 553 with its regulator off'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
