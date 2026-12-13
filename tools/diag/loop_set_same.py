#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""loop_set_same.py - 565 (M4 of 561's review): the set the loop's pass takes from diag_latch, rebuilt in SysTick as
(raw - bias) << 3, against ISR1's own (i32_Iu + i_avg, as 561's ISR1 stored it in loop_isr), over a ride, bit for bit.
The hub's condition (b) of 2026-12-13.

Two images, the same inputs every PWM cycle (m0emu, isr_cycles.Img): A = 561 (loop-reg), B = 565. Before each ISR1,
A's store is steered to the cycle in which B's latch fills (B WANTED: A's count set so that this cycle stores; else
not), so both passes take the set of the same cycle: A's with ISR1's own values, B's rebuilt. The bias moves as on the
bike: main's capture_3_phase_current_offset every 11 ms (main.c: "> 10" ms), at a cycle that moves through the ms (so
it falls between a fill and its pass too), in both images; it filters only with the drive off (motor.c,
`if (drive_off)` / `if (ui8_motor_enabled == 0)`). The ADC's readings drift (the zero moves 40 counts), so the bias
does move. The drive: off 0-0.4 s, on to 1.6 s, off to 2.1 s, on to 3.0 s, off to 3.3 s; on: an Id / Iq vector at a
turning angle, hall fronts at 150 erps.

Checked at each pass (SysTick's ms with B's latch FULL):
  the set       B's (raw - bias_now) << 3 (int16), angle, lead, duty  ==  A's loop_isr iu, iv, iw, ang, lead, duty
  the outputs   after the pass, A == B: loop_iq_last, loop_vlen, loop_acc, loop_isr.sum_max / sum_duty, loop_obs
And: the bias equal in A and B at every pass; A had no set pending when B's latch was WANTED (the two in step).
Counted apart: passes whose set was filled with the drive on and taken with it on (the hub's claim: equal); the
enable's (filled with the drive off, taken with it on: in each enable's ms main's bias filter runs at cycle 9 and the
drive goes on at cycle 10, as main.c runs the filter and then the application; a set off by at most one ADC step, 8
counts, is reported, accepted by the hub for the shadow image; more fails; the case must run); and the
others (the drive off at the fill or at the pass: the bias may have moved between; a difference there is reported with
its size, and is not a failure unless the drive was on at both; after such a pass B's loop state, the outputs above,
is copied from A's, so that the passes after it are compared from equal states).
CONTROL: the same ride to 0.7 s, B's bias U written +1 between a fill and its pass (the drive on): the set and the
outputs must differ.

usage: python3 -I loop_set_same.py 561.elf 565.elf        exit 1 on any failure
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import isr_cycles as ic             # noqa: E402
import loop_set as LS               # noqa: E402

RESD = {0x48030B80: 0, 0x48030780: 1, 0x48030B84: 2}       # the readings' debug views (RES + 0x80), main's bias filter
CNT = 12
K_ON = 10                           # the enable's ms: the drive switched on at this cycle, main's bias filter just before
OUTS = (('loop_iq_last', 0, 4), ('loop_vlen', 0, 4), ('loop_acc', 0, 32), ('loop_isr', 16, 4), ('loop_isr', 13, 1))


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def img(path):
    I = ic.Img(path)
    rd = I.p.read

    def read(a, n, emu):
        if a in RESD:
            return (I.p.adc[RESD[a]] & 0xFFF) | 0x80000000
        return rd(a, n, emu)
    I.p.read = read
    for need in ('loop_pass', 'loop_boot', 'loop_isr', 'diag_latch', 'motor_isr', 'capture_3_phase_current_offset'):
        if need not in I.elf.syms:
            raise SystemExit('loop_set_same: FAIL: %s has no %s' % (os.path.basename(path), need))
    I.emu.call(I.elf.sym('loop_boot'), I.sp - 64, limit=200000)
    return I


def on_at(t):
    return 0.4 <= t < 1.6 or 2.1 <= t < 3.0


def ride(pa, pb, secs, ctl_ms=None):
    A, B = img(pa), img(pb)
    if LS.mailbox(A) != 'loop_isr' or LS.mailbox(B) != 'diag_latch':
        raise SystemExit('loop_set_same: FAIL: A must take its set from loop_isr (561), B from diag_latch (565): %s, %s'
                         % (LS.mailbox(A), LS.mailbox(B)))
    exp = [A.r('expected_pattern_table', i, 1) for i in range(8)]
    seq = [1]
    while len(seq) < 6: seq.append(exp[seq[-1]])
    for I in (A, B):
        I.w('hall_calib_state', 0, 1, 5)
        I.w('hall_irq_sample', 0, 4, seq[0] << 16)
    st = dict(on_on=0, edge=0, edge_diff=0, edge_max=0, bias=set(), other=0, other_diff=0, other_max=0, bad=[], ctl_set=False, ctl_out=False)
    fill = None                     # (the drive at the fill, A's own set) of B's latch in force
    ticks, ang, front_t, j, cap_k = 0.0, 0.0, None, 1, 0
    for ms in range(int(secs * 1000)):
        t = ms / 1000.0
        on = on_at(t)
        n = int(ticks + 19.0476) - int(ticks)
        ticks += 19.0476
        zero = 2048 + int(40 * math.sin(2 * math.pi * t / 1.7))       # the readings' zero drifts
        amp = 300 if on else 0
        cap = ms % 11 == 0
        edge = on and not on_at(t - 0.001)          # the enable's ms (as main: the bias filter, then the enable)
        for k in range(n):
            onk = on and not (edge and k < K_ON)
            t0 = ms * 1000.0 + k * ic.T_PWM
            ev = None
            if onk:
                step = 1e6 / (6.0 * 150)
                if front_t is None: front_t = t0
                while front_t <= t0:
                    ev = (front_t, seq[j % 6]); front_t += step; j += 1
            else:
                front_t = None
            ang += 2 * math.pi * 150 * ic.T_PWM / 1e6
            cur = tuple(zero + int(round((amp if onk else 0) * math.cos(ang + 0.4 - c * 2 * math.pi / 3))) + (c - 1) * 3 for c in range(3))
            filling = B.r('diag_latch', LS.LATCH_STATE, 1) == LS.LATCH_WANTED
            if filling and A.r('loop_isr', LS.DUE, 1):
                st['bad'].append('ms %d: B fills while A still holds a set (the two out of step)' % ms)
            A.w('loop_isr', CNT, 1, 0x0F if filling else 0x00)
            for I in (A, B):
                I.w('ui8_motor_enabled', 0, 1, 1 if onk else 0)
                if ev is not None:
                    I.w('hall_irq_sample', 0, 4, (int(ev[0]) & 0xFFFF) | (ev[1] << 16))
                    I.w('hall_event_pending', 0, 1, 1)
                I.p.adc = cur
                I.run(0, t0)
                I.run(1, t0 + ic.ISR1_AT)
            if filling:
                fill = (onk, [s16(A.r('loop_isr', 2 * c, 2)) for c in range(3)] + [A.r('loop_isr', 6, 2), A.r('loop_isr', 8, 2),
                                                                                     A.r('loop_isr', 10, 1)])
            if (cap and k == cap_k) or (edge and k == K_ON - 1):    # main's bias filter, between two cycles of this ms
                for I in (A, B):
                    I.emu.call(I.elf.sym('capture_3_phase_current_offset'), I.sp - 64, limit=200000)
        if cap:
            cap_k = (cap_k + 7) % 19
        if ctl_ms is not None and ms >= ctl_ms and fill and fill[0] and not st.get('ctl_done'):
            B.w('motor_isr', LS.BIAS, 2, B.r('motor_isr', LS.BIAS, 2) + 1)
            st['ctl_done'] = True
            ctl_now = True
        else:
            ctl_now = False
        full = B.r('diag_latch', LS.LATCH_STATE, 1) == LS.LATCH_FULL
        if full:
            ba = [A.r('motor_isr', LS.BIAS + 2 * c, 2) for c in range(3)]
            st['bias'].add(tuple(ba))
            bb = [B.r('motor_isr', LS.BIAS + 2 * c, 2) for c in range(3)]
            if ba != bb and not ctl_now:
                st['bad'].append('ms %d: the bias differs, A %s, B %s' % (ms, ba, bb))
            rebuilt = [s16((B.r('diag_latch', 2 * c, 2) - bb[c]) << 3) for c in range(3)] + [
                B.r('diag_latch', 6, 2), B.r('diag_latch', 8, 2), B.r('diag_latch', 10, 1)]
            same = fill is not None and rebuilt == fill[1]
            resync = False
            if ctl_now:
                st['ctl_set'] = not same
            elif fill is not None and not fill[0] and on:     # filled with the drive off, taken with it on
                st['edge'] += 1
                st['edge_diff'] += not same
                if not same:
                    st['edge_max'] = max(st['edge_max'], max(abs(x - y) for x, y in zip(rebuilt[:3], fill[1][:3])))
                    resync = True
            elif fill is not None and fill[0] and on:
                st['on_on'] += 1
                if not same:
                    st['bad'].append('ms %d (the drive on at the fill and the pass): rebuilt %s, ISR1 own %s' % (ms, rebuilt, fill[1]))
            else:
                st['other'] += 1
                if not same and fill is not None:
                    st['other_diff'] += 1
                    resync = True
                    st['other_max'] = max(st['other_max'], max(abs(x - y) for x, y in zip(rebuilt[:3], fill[1][:3])))
        for I in (A, B):
            I.w('ui8_motor_enabled', 0, 1, 1 if on else 0)
            I.emu.call(I.elf.sym('SysTick_Handler'), I.sp - 64, limit=400000)
        if full:
            oa = [bytes(A.emu.ram[A.addr(x) + o - 0x20000000:][:n]) for x, o, n in OUTS]
            ob = [bytes(B.emu.ram[B.addr(x) + o - 0x20000000:][:n]) for x, o, n in OUTS]
            sa, sb = A.addr('loop_obs') - 0x20000000, B.addr('loop_obs') - 0x20000000
            size = A.elf.syms['loop_obs'][1]
            oa.append(bytes(A.emu.ram[sa:sa + size])); ob.append(bytes(B.emu.ram[sb:sb + size]))
            if ctl_now:
                st['ctl_out'] = oa != ob
                break
            if resync:                      # a drive-off pass took another set: B's loop state from A's, so that later
                for x, o, n in OUTS + (('loop_obs', 0, size),):      # passes are compared from equal states
                    ra, rb = A.addr(x) + o - 0x20000000, B.addr(x) + o - 0x20000000
                    B.emu.ram[rb:rb + n] = A.emu.ram[ra:ra + n]
            elif oa != ob:
                names = [x for (x, o, n), p, q in zip(OUTS + (('loop_obs', 0, size),), oa, ob) if p != q]
                st['bad'].append('ms %d: after the pass A and B differ in %s' % (ms, ', '.join(names)))
                if len(st['bad']) > 8: break
        if len(st['bad']) > 8: break
    return st


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    bad = []
    c = ride(argv[1], argv[2], 0.7, ctl_ms=500)
    ok_c = c.get('ctl_done') and c['ctl_set'] and c['ctl_out']
    print('loop_set_same: CONTROL (B\'s bias U +1 between a fill and its pass, the drive on): the set %s, the outputs %s%s'
          % ('DIFFERS' if c['ctl_set'] else 'the same', 'DIFFER' if c['ctl_out'] else 'the same',
             ', as they must' if ok_c else '  <- FAIL: the test cannot see a moved bias'))
    if not ok_c:
        bad.append('the control')
    s = ride(argv[1], argv[2], 3.3)
    for b in s['bad']:
        print('loop_set_same: %s  <- FAIL' % b)
    bad += s['bad']
    print('loop_set_same: %d passes with the drive on at the fill and at the pass: the set rebuilt equals ISR1\'s own, '
          'and A and B leave the same outputs%s' % (s['on_on'], '' if not s['bad'] else ' - NOT at every one'))
    print('loop_set_same: %d passes with the drive off at the fill or at the pass: %d sets differ (at most %d in a current, '
          '15-bit counts: the bias moved between the fill and the pass)' % (s['other'], s['other_diff'], s['other_max']))
    print('loop_set_same: %d passes filled with the drive off and taken with it on (the enable\'s ms: the bias filter, then '
          'the enable): %d sets differ, at most %d in a current (the hub accepted this for the shadow image, 2026-12-13)'
          % (s['edge'], s['edge_diff'], s['edge_max']))
    print('loop_set_same: the bias took %d values over the ride' % len(s['bias']))
    if s['edge'] < 2 or len(s['bias']) < 3:
        bad.append('the edge or the bias did not run')
        print('loop_set_same: the enable\'s case ran %d times, the bias %d values  <- FAIL (the ride did not test them)'
              % (s['edge'], len(s['bias'])))
    if s['edge_max'] > 8:
        bad.append('an edge set %d off' % s['edge_max'])
        print('loop_set_same: an edge set more than one ADC step off  <- FAIL')
    if s['on_on'] < 1000:
        bad.append('only %d passes with the drive on' % s['on_on'])
        print('loop_set_same: only %d passes with the drive on  <- FAIL (the ride did not run)' % s['on_on'])
    print('loop_set_same: %s' % ('FAIL' if bad else 'ALL OK - the rebuilt set is ISR1\'s own, bit for bit, with the drive on'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
