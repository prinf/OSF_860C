#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""drive_same.py - 561 (the hub's rulings of 2026-12-12 20:26 / 20:40): a shadow image leaves the drive EXACTLY as 553
rides it, its Id regulator ARMED. The built images side by side on m0emu.py (act_out_side.py's harness, which compared 557
with 553's regulator written off: the review of 557, H1, showed that is not the ride).

  R  a ride: 1.2 s standing (both start rules arm: a power-on reset), the lever (21.5 A, 111 -> 326 erps), eased at speed,
     released; then COAST: 300 erps (R's zone), the lever at 1 A and the battery reading 2 A over it (R's DOWN asks for
     reading > target and Iq > 0 in the regulator's frame), the currents an Iq of 200 counts with an Id sweeping -90 ...
     -10 counts over 2.5 s. The trim's frame (lead_trim_obs, R's input) is turned about 90 degrees from these (an Id of
     -200 reads as an iq_corr near -1,600: measured on 561), so the Id sweep moves R's Iq through 0, where R's frame
     decides that sign test (the review's m1, frame 17 for 16, was not seen by act_out_side); then pedalling at 150 erps with the brake pulled twice. Each ms: the PWM handlers 19 or 20
     times, SysTick, every 25th ms the application's pass, every 100th ms a periodic frame. Every peripheral write of every
     handler run, every reply, every shared RAM variable and the application's own targets equal, ms after ms
  met  the ride is what it says: the regulator in ACT with an angle applied, field weakening over 0, R under 0, R's own
     Iq (the trim's, turned by the frame in force) inside +-40 counts in at least 20 coast passes, both start rules ARMED
  F  the display's frames through both receive paths from the state after the arming (start ARMED, mode ACT): every reply
     and shared variable equal
  CONTROLS (first; each must make the comparison differ):
     561's regulator written off (mode 0) at its arming: the drive differs (the comparison sees the regulator)
     561's R frame written 17 (frame_x16; the review's m1) at its arming: the drive or the replies differ (the coast)
     F with 561's mode 0: the reply's REG differs

Not compared: the objects of one image only (553: the peak-hold's; 561: the loop's shadow, loop_*; 569: cordic_st, the boot self-test's), motor_isr's tail in
561, the handlers' own durations (irq0_max, irq1_max), the MATH unit's writes (the shadow's CORDIC and divides).

    drive_same.py 553.elf 561.elf [--frames FILE] [--ride-s S] [--skip-frames] [--latch-every] [--ride trip]     exit 1 on any failure
      --ride trip     the review of 561's L11 ride (10 s): two current spikes over the trip's level, 3 PWM cycles each,
                      at 2.75 s (218 erps, the regulator acting) and 4.59 s (297 erps, phase U at the ADC's rail); the drive
                      held off 0.6 s after each cut; the speed to 476 erps, down to 40 with help asked, a brake pull. Must
                      hold: two cuts, both counted, the regulator ACT at the first, a rail sample, 450+ erps, 100+ ms under
                      50 erps with help. CONTROL: B's regulator latched at the first trip (the review's mutant n8)
      --latch-every   B's diag_latch set WANTED before every ISR1, so that ISR1 fills it every cycle (565's dearest
                      case; the hub's condition (d) of 2026-12-13): the drive must still be 553's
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
ONLY_A = ('diag_peak', 'diag_peak_ring', 'diag_peak_last_tick')
ONLY_B = ('loop_isr', 'loop_acc', 'loop_obs', 'loop_ride', 'loop_vlen', 'loop_par', 'loop_s', 'loop_turn', 'loop_vbus_mv',
          'loop_vbus0_mv', 'loop_iq_now', 'loop_iq_last', 'lr',
          'cordic_st')     # 569: the CORDIC boot self-test's results, written once in main before any handler, read by none
LATCH_EVERY = False             # --latch-every: B's diag_latch WANTED before every ISR1 (565: it fills every cycle)
OWN = ('irq0_max', 'diag_latch')    # diag_latch: 565's loop set (M4), re-armed by SysTick every ms; 553 fills it once
APP_OUT = ('ui8_controller_adc_battery_current_target', 'ui8_controller_duty_cycle_target', 'ui8_m_system_state', 'ui8_motor_enabled')
ACT = 2                                         # foc_act.h FOC_ACT_MODE_ACT / the armed mode


def layout(header, field):
    """a field's offset from its header's layout comment ("uint8_t  mode;  // 4: ..."): a moved field stops the tool"""
    m = re.search(r'\b%s;\s*//\s*(\d+):' % re.escape(field), open(os.path.join(REPO, header)).read())
    if not m:
        raise SystemExit('drive_same: %s no longer states %s\'s offset' % (header, field))
    return int(m.group(1))


MODE, START, STATE, FRAME = (layout('foc_act.h', f) for f in ('mode', 'start', 'state', 'frame_x16'))
DELTA = layout('foc_act.h', 'delta_q8_8')
R_Q88 = layout('foc_rel.h', 'r_q8_8')
ID_CORR, IQ_CORR = layout('lead_trim.h', 'id_corr'), layout('lead_trim.h', 'iq_corr')


def define(header, name):
    """a number #defined in a header (a moved definition stops the tool)"""
    m = re.search(r'#define %s\s+(\d+)u?\b' % name, open(os.path.join(REPO, header)).read())
    if not m:
        raise SystemExit('drive_same: %s no longer defines %s' % (header, name))
    return int(m.group(1))


FRAME_ERPS, FRAME_MUL = define('foc_rel.h', 'FOC_REL_FRAME_ERPS'), define('foc_rel.h', 'FOC_REL_FRAME_MUL')


def r_iq(I):
    """R's Iq as its DOWN test sees it (foc_rel.c: the trim's Iq turned by the frame in force, foc_rel.h's constants)"""
    s16 = lambda v: v - 65536 if v >= 32768 else v
    erps, frame = I.r('ui16_motor_speed_erps', 0, 2), I.r('foc_act', FRAME, 1)
    iq = s16(I.r('lead_trim_obs', IQ_CORR, 2))
    if erps > FRAME_ERPS and frame:
        e = min(((erps - FRAME_ERPS) * frame * FRAME_MUL) >> 8, 16384)
        iq -= (s16(I.r('lead_trim_obs', ID_CORR, 2)) * e) >> 15
    return iq


class Side:
    """553 (A) and 561 (B), each as rx_path's Rx (the receive path and the application) plus the handlers"""

    def __init__(self, a, b):
        self.A, self.B = rx.Rx(a), rx.Rx(b)
        ic.EXEMPT_FIELDS['motor_isr'] = [(ic.irq1_max_offset(REPO), 2)]
        oa, ob = ic.objects(self.A.I), ic.objects(self.B.I)
        self.common = sorted(n for n in set(oa) & set(ob) if n.split('#')[0] not in OWN)
        self.oa, self.ob = oa, ob
        for n in sorted(set(oa) - set(ob)):
            if n.split('#')[0] not in ONLY_A: raise SystemExit('drive_same: %s is in 553 only and not named here' % n)
        for n in sorted(set(ob) - set(oa)):
            if n.split('#')[0] not in ONLY_B: raise SystemExit('drive_same: %s is in 561 only and not named here' % n)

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


def frames_part(a, b, path, bad, ctl=False):
    """F from the state after the arming; ctl: 561's mode written 0 (the reply's REG must differ). Returns the frames run,
    or for the control the frame where the replies first differ (0: none)"""
    import hashlib
    if not os.path.exists(path) or hashlib.sha256(open(path, 'rb').read()).hexdigest() != rx.FRAMES_OF[1]:
        bad.append('F: %s is not the display\'s frames file of %s: the check cannot run' % (path, rx.FRAMES_OF[0]))
        return 0
    S = Side(a, b)
    A, B = S.A, S.B
    for R in S.both():
        R.I.w('foc_act', START, 1, 1); R.I.w('foc_act', MODE, 1, ACT)
    if ctl:
        B.I.w('foc_act', MODE, 1, 0)
    for R in S.both():
        R.start = R.cold = bytes(R.I.emu.ram)
        rx.warm(R)
    pre = [x for x in S.differ() if x.split('#')[0] not in rx.RX]
    if pre and not ctl:
        bad.append('F: shared variables differ before the first frame: %s' % ', '.join(pre))
        return 0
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
        if ctl:
            if ra != rb: return n
            continue
        dd = [x for x in S.differ() if x.split('#')[0] not in rx.RX]
        if ra != rb or dd:
            bad.append('F: %s: %s' % (' '.join(w[:-1])[:60], 'the reply %s / %s' % (ra.hex(), rb.hex()) if ra != rb else ', '.join(dd)))
        if f[2] == rx.P0[2]:
            d = rx.passes(A, B, same, n, f) + [x for x in S.differ() if x.split('#')[0] == 'motor_isr']
            if d: bad.append('F: %s, the passes after it: %s' % (' '.join(w[:-1])[:60], ', '.join(d)))
        if len(bad) - nbad > 20: break
    if ctl: return 0
    print('drive_same: F: %d records, %d frames through both (and the application\'s passes after each periodic one): %s'
          % (recs, n, 'every reply and shared variable equal' if len(bad) == nbad else '%d DIFFERENCES' % (len(bad) - nbad)))
    return n


# ---- R: the ride
T_PWM_US = ic.T_PWM
COAST = (7.3, 2.5)          # the coast's start and length, s


# the trip ride (the review of 561, L11): two phase-current spikes over the trip's level with the regulator acting, the
# second at the ADC's rail; the speed to 476 erps, down to 40 with help asked, a brake pull
TRIP_SPIKES = {2750: (1600, -800, -800), 4590: (2047, -1023, -1024)}     # ms -> the three phases' offsets, 3 PWM cycles
TRIP_OFF_MS = 600                                   # the drive held off after a cut (the trip service blocks 0.5 s)
LATCH = layout('foc_act.h', 'latch')
TRIP_COUNT = layout('phase_trip.h', 'count')
ABORT_TRIP2 = define('foc_act.h', 'FOC_ACT_ABORT_TRIP2')


def profile_trip(t):
    """profile()'s form, for the trip ride"""
    if t < 1.2: return 0.0, 0.0, 0.0, False, False, None
    if t < 1.5: return 0.0, 0.0, 0.0, False, True, None
    if t < 3.0: return 111 + (240 - 111) * (t - 1.5) / 1.5, 21.5, 10.5, False, True, None     # 218 erps at 2.75 s
    if t < 4.6: return 240 + (297 - 240) * (t - 3.0) / 1.6, 21.5, 10.5, False, True, None     # 297 erps at 4.6 s
    if t < 5.6: return 297 + (476 - 297) * (t - 4.6), 21.5, 10.5, False, True, None
    if t < 6.0: return 476.0, 9.0, 8.0, False, True, None
    if t < 8.5: return 476 - (476 - 40) * (t - 6.0) / 2.5, 8.0, 7.0, False, True, None        # down to 40, help asked
    if t < 9.2: return 40.0, 8.0, 7.0, 8.7 < t < 8.9, True, None                               # a brake pull
    return 0.0, 0.0, 0.0, False, True, None


def profile(t):
    """(erps, battery target A, battery reading A, brake, drive on, (id, iq) counts or None: the lever's Iq)"""
    if t < 1.2: return 0.0, 0.0, 0.0, False, False, None                     # standing: the arming
    t -= 1.2
    if t < 0.3: return 0.0, 0.0, 0.0, False, True, None
    t -= 0.3
    if t < 4.0: return 111 + (326 - 111) * t / 4.0, 21.5, 10.5, False, True, None      # the lever: 21.5 A, 111 -> 326 erps
    t -= 4.0
    if t < 0.6: return 326.0, 9.0, 10.5, False, True, None                    # eased at speed: the reading over R's target
    t -= 0.6
    if t < 1.2: return 326.0 - 26 * t / 1.2, 21.5, 10.5, False, True, None
    t -= 1.2
    if t < COAST[1]:                                                          # COAST: Iq through 0 against Id -200
        return 300.0, 1.0, 2.0, False, True, (-90.0 + 80.0 * t / COAST[1], 200.0)
    t -= COAST[1]
    if t < 1.5: return max(0.0, 300 - 230 * t - 70 * max(0.0, t - 1.0) * 2), 0.0, 0.0, False, True, None   # released
    t -= 1.5
    if t < 3.0: return 150.0, 8.0, 7.0, (0.8 < t < 1.1) or (2.0 < t < 2.2), True, None     # pedalling, the brake twice
    return 150.0, 8.0, 7.0, False, True, None


def ride_part(a, b, secs, bad, ctl=None, quiet=False, ride='R'):
    """R; ctl: None (the comparison), 'off' (561's mode 0 at its arming) or 'frame' (561's frame_x16 17 at its arming);
    ride 'trip': the trip ride, ctl 'n8' (B's regulator latched at the FIRST trip: the review's mutant n8).
    Returns (met, the first difference; for a control the first difference of the PWM handlers' writes)"""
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
    met = dict(act=0, fw=0, r_neg=0, coast=0, a_armed=False, b_armed=False, ms=0, ctl_at=None,
               trips=0, act_at_trip=[], erps_max=0.0, help_low=0)
    off_until = -1
    first, drive, wrote, ang, front_t, j, ticks = None, None, False, 0.0, None, 1, 0.0
    t_wall = time.time()
    for ms in range(int(secs * 1000)):
        t = ms / 1000.0
        erps, tgt, rd, brake, on, dq = (profile_trip if ride == 'trip' else profile)(t)
        if ms < off_until:
            on = False                                  # after a cut: as the trip service's block holds it
        met['erps_max'] = max(met['erps_max'], erps)
        met['help_low'] += on and tgt > 0 and 0 < erps < 50
        spike = TRIP_SPIKES.get(ms) if ride == 'trip' else None
        n = int(ticks + 19.0476) - int(ticks)             # PWM cycles in this ms (19,047.6 Hz)
        ticks += 19.0476
        idq = dq if (dq and on) else (0.0, min(1800, 25 * 1.25 * tgt) if on else 0.0)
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
            # the phase currents of a vector (id, iq) at the rotor angle (act_out_side's pure Iq when id = 0)
            cur = tuple(int(round(2048 + idq[1] * math.cos(th + math.pi / 2 - c * 2 * math.pi / 3)
                                  + idq[0] * math.cos(th - c * 2 * math.pi / 3))) for c in range(3))
            ang += 2 * math.pi * erps * T_PWM_US / 1e6
            if spike and k < 3 and on:
                cur = tuple(min(4095, max(0, 2048 + d)) for d in spike)
            logs = []
            for R in S.both():
                R.I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
                if ev is not None:
                    R.I.w('hall_irq_sample', 0, 4, (int(ev[0]) & 0xFFFF) | (ev[1] << 16))
                    R.I.w('hall_event_pending', 0, 1, 1)
                R.I.p.adc = cur
                R.I.p.idc = int(rd_now * 24.6)
                if LATCH_EVERY and R is B:
                    R.I.w('diag_latch', 11, 1, 0)           # WANTED: ISR1 fills it in this cycle (565's dearest case)
                logs.append(R.I.run(0, t0)[2] + R.I.run(1, t0 + ic.ISR1_AT)[2])
            if logs[0] != logs[1] and drive is None:
                drive = 'ms %d, the PWM handlers\' peripheral writes (the drive)' % ms
                first = first or drive
            if on and A.I.r('ui8_motor_enabled', 0, 1) == 0:       # ISR1 cut the PWM (the trip or the Idc stop)
                met['trips'] += 1
                met['act_at_trip'].append(A.I.r('foc_act', STATE, 1))
                on, off_until = False, ms + TRIP_OFF_MS
                if ctl == 'n8' and not wrote:
                    B.I.w('foc_act', LATCH, 1, ABORT_TRIP2)        # the review's n8: latched at the first trip
                    wrote, met['ctl_at'] = True, ms
        logs, own = [], []
        for R in S.both():
            R.I.p.mem[PORT0_IN] = 0 if brake else BRAKE_BIT
            R.I.p.log = []
            R.I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
            R.I.emu.call(R.I.elf.sym('SysTick_Handler'), R.I.sp - 64, limit=400000)
            if ms % 25 == 24:
                R.I.w('ui8_m_system_state', 0, 1, R.I.r('ui8_m_system_state', 0, 1) & 2)
                R.I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
                R.I.emu.call(R.I.elf.sym('ebike_app_controller'), R.I.sp - 64, limit=400000)
                own.append(tuple(R.I.r(x, 0, 1) for x in APP_OUT))
                R.I.w('ui8_controller_adc_battery_current_target', 0, 1, int(tgt * STEPS_A))
                R.I.w('ui8_controller_duty_cycle_target', 0, 1, 254 if tgt else 0)
            logs.append([x for x in R.I.p.log if x[0] >> 12 != ic.MATH >> 12])
            R.I.p.log = []
        # a control: 561 changed in the ms its start rule arms it
        if ctl in ('off', 'frame') and not wrote and B.I.r('foc_act', START, 1) == 1:
            if ctl == 'off': B.I.w('foc_act', MODE, 1, 0)
            else: B.I.w('foc_act', FRAME, 1, 17)
            wrote, met['ctl_at'] = True, ms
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
        if ctl and drive:
            break                                           # (a control: the DRIVE differing is what it wants)
        if ms % 5 == 4:
            met['act'] += A.I.r('foc_act', STATE, 1) != 0 and A.I.r('foc_act', DELTA, 2) != 0
            met['fw'] += B.I.r('fw_lead_offset_q8_8', 0, 4) != 0
            met['r_neg'] += (B.I.r('foc_rel', R_Q88, 2) & 0x8000) != 0
            met['coast'] += dq is not None and abs(r_iq(B.I)) < 40
        met['ms'] = ms + 1
        if not quiet and ms % 1000 == 999:
            print('drive_same: R: %d ms (%.0f s wall)%s' % (ms + 1, time.time() - t_wall, '; first difference: ' + first if first else ''), flush=True)
    met['trip_count'] = (A.I.r('phase_trip', TRIP_COUNT, 1), B.I.r('phase_trip', TRIP_COUNT, 1))
    met['rail'] = (A.I.r('rail_n', 0, 4), B.I.r('rail_n', 0, 4))
    met['latch'] = (A.I.r('foc_act', LATCH, 1), B.I.r('foc_act', LATCH, 1))
    met['a_armed'] = A.I.r('foc_act', START, 1) == 1
    met['b_armed'] = B.I.r('foc_act', START, 1) == 1
    return met, (drive if ctl else first)


def trip_main(o):
    """the trip ride (the review of 561, L11): CONTROL n8 first, then the comparison and what the ride must hold"""
    bad = []
    secs = min(o.ride_s, 10.0)
    met, first = ride_part(o.a, o.b, secs, bad, ctl='n8', quiet=True, ride='trip')
    print('drive_same: TRIP CONTROL (B\'s regulator latched at the first trip, at ms %s: the review\'s n8): %s'
          % (met['ctl_at'], 'the drive differs at ' + first if first else 'THE DRIVE NO DIFFERENT  <- FAIL'))
    if not first: bad.append('the trip control')
    met, first = ride_part(o.a, o.b, secs, bad, ride='trip')
    print('drive_same: TRIP: %d ms, %s; cuts %d (the regulator\'s state at each: %s), trips counted %s, rail samples %s, '
          'the regulator\'s latch %s; the speed to %.0f erps; %d ms under 50 erps with help asked'
          % (met['ms'], 'every peripheral write, reply and shared variable equal' if not first else 'FIRST DIFFERENCE ' + first,
             met['trips'], met['act_at_trip'], met['trip_count'], met['rail'], met['latch'], met['erps_max'], met['help_low']))
    if first: bad.append('TRIP: ' + first)
    want = [('two cuts', met['trips'] == 2), ('both counted as trips', met['trip_count'] == (2, 2)),
            ('the regulator acting at the first', met['act_at_trip'][:1] == [2]),
            ('a rail sample counted', met['rail'][0] > 0), ('476 erps', met['erps_max'] >= 450),
            ('under 50 erps with help', met['help_low'] >= 100)]
    for what, ok in want:
        if not ok: bad.append('TRIP: the ride is not what it says: %s' % what)
    for x in bad[:30]:
        print('drive_same: FAIL: %s' % x)
    print('drive_same: %s' % ('FAIL' if bad else 'ALL OK - the trip ride: the loop image drives as 553 through two trips'))
    return 1 if bad else 0


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--frames', default=os.environ.get('DISPLAY_FRAMES', ''))
    ap.add_argument('--ride-s', type=float, default=15.0)
    ap.add_argument('--skip-frames', action='store_true')
    ap.add_argument('--latch-every', action='store_true')
    ap.add_argument('--ride', choices=('R', 'trip'), default='R')
    o = ap.parse_args(argv[1:])
    global LATCH_EVERY
    LATCH_EVERY = o.latch_every
    if LATCH_EVERY:
        print('drive_same: B\'s diag_latch WANTED before every ISR1: ISR1 fills it every cycle (565, M4 (d))')
    bad = []
    if o.ride == 'trip':
        return trip_main(o)
    for ctl, what in (('off', '561\'s regulator written off at its arming'), ('frame', '561\'s R frame written 17 at its arming (the review\'s m1)')):
        met, first = ride_part(o.a, o.b, o.ride_s, bad, ctl=ctl, quiet=True)
        print('drive_same: CONTROL (%s): %s' % (what, 'the drive differs at ' + first if first else 'THE DRIVE NO DIFFERENT  <- FAIL: the comparison cannot see it'))
        if not first: bad.append('the control: ' + what)
    met, first = ride_part(o.a, o.b, o.ride_s, bad)
    want = dict(act=lambda v: v >= 50, fw=lambda v: v >= 20, r_neg=lambda v: v >= 5, coast=lambda v: v >= 20, a_armed=bool, b_armed=bool)
    for k, f in want.items():
        if not f(met[k]): bad.append('R: the ride is not what it says: %s = %s' % (k, met[k]))
    print('drive_same: R: %d ms, %s; the ride: the regulator acting %d passes, field weakening over 0 %d, R under 0 %d, '
          'the coast with R\'s Iq inside 40 counts of 0 %d passes; both start rules ARMED %s / %s'
          % (met['ms'], 'every peripheral write, reply and shared variable equal' if not first else 'FIRST DIFFERENCE ' + first,
             met['act'], met['fw'], met['r_neg'], met['coast'], met['a_armed'], met['b_armed']))
    if first: bad.append('R: ' + first)
    if not o.skip_frames:
        c = []
        k = frames_part(o.a, o.b, o.frames, c, ctl=True)
        print('drive_same: F CONTROL (561\'s mode 0): %s' % ('the reply differs at frame %d' % k if k else 'NO DIFFERENCE  <- FAIL: the comparison cannot see the reply\'s REG'))
        if not k: bad.append('F: the control' + (': ' + c[0] if c else ''))
        frames_part(o.a, o.b, o.frames, bad)
    for x in bad[:30]:
        print('drive_same: FAIL: %s' % x)
    print('drive_same: %s' % ('FAIL' if bad else 'ALL OK - 561 drives as 553 with its regulator armed'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
