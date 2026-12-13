#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_cost.py - M46 item 6: fv_pass counted - 457's REAL fv_pass (the built elf, on m0emu.py's Cortex-M0) run pass
after pass through whole arms, its cycles counted per pass and per state; then the hall scan's bound (a ring of 384
records, a transition in every one, scanned in one pass).

The world between passes, as the image's other code would leave it (written here, not run): the gate's inputs at
rest (reset reason 0x001, the current zero, a hall pattern, 52 V, nothing asked), the app's enable while fv_drive is 1
(the clause), the trip level the 1 ms service writes (160000 while fv.trip_low), 95 ring records per pass with the
hall pattern now (ISR0), and the pass's mean along the vector from fv_race's plant: 30 counts a step above 20 steps
of the duty ISR0 applies (min(hold, ceiling, 37)), 15-bit. During the alignment the rotor turns backward one sector
(the page: arm A's first transition backward). Flash wait states are not counted (m0emu); the count is the
handler's own instructions, at 32 MHz.

    python3 fv_cost.py IMAGE.elf          prints the passes' cycles per state and arm, the scan's bound
    python3 fv_cost.py --repo REPO [--variant V]   (make test) the newest 457 (--variant reg-rel-fv-m44: 497); exit 1 if a pass exceeds BOUND_US or an arm
                                          does not reach its end (DONE, abort 0)
"""
import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic                 # noqa: E402
import osftools                         # noqa: E402

FV_KEY = 0xA5
STATES = ['IDLE', 'ARMING', 'RAMP', 'ALIGN', 'LEVELS', 'PULSES', 'REST', 'DONE', 'ABORTED']
RUNS = {'A': 1, 'D': 2, 'Q': 3, 'Ka': 4, 'Kb': 5, 'Kc': 6}
OFF = {'state': 0, 'abort': 1, 'refused': 2, 'ended': 3, 'stop': 4, 'trip_low': 5, 'token': 8, 'hold_duty': 10,
       'pulse_duty': 12, 'ceiling': 14, 'pulse_n': 16}
IDLE_MAX = 400                          # cycles: the idle pass without a ring scan (ruling (i)); a scan of even 20 records
                                        # costs more
BOUND_US = 500.0                        # a pass inside SysTick's 1 ms with room for the rest of the tick
PASS_RECORDS = 96                       # what one pass scans: the records ISR0 wrote in 5 ms (95 / 96 cycles; the pass
                                        # runs in SysTick every 5 ms, so a whole ring only after 20 ms without a pass)
L2_RING_N, RING_OFF = 384, 32           # foc_l2.h: the ring at l2_t + 32, records of 8 bytes; r_idx +6, r_run +12
SEQ = [1, 3, 2, 6, 4, 5]                # the forward hall sequence (expected_pattern_table)


class World:
    def __init__(self, elf):
        self.I = ic.Img(elf)
        I = self.I
        self.fv_pass = I.elf.syms['fv_pass'][0] & ~1
        I.w('diag_reset_reason', 0, 2, 0x0001)
        I.w('motor_isr', 12, 2, 1234)                       # ui16_adc_battery_current_zero_15b (motor.h +12)
        I.w('ui16_battery_voltage_filtered_x1000', 0, 2, 52000)
        I.w('motor_isr', 56, 4, 1400 * 1400)
        self.hall = 1
        I.w('ui8_curr_hall_pattern', 0, 1, self.hall)
        I.w('ui8_motor_enabled', 0, 1, 0)
        I.w('ui8_m_system_state', 0, 1, 0)            # no error (abort 10 otherwise)
        self.cost = {}
        self.max_pass = (0, '')
        self.rotated = False
        self.hold = I.has('fv_hold_exp')                     # 493: ISR0's hold count (reloaded by every driving pass)
        self.hold_seen, self.hold_bad = 0, []

    def fvr(self, f):
        return self.I.r('fv', OFF[f], 2 if f in ('token', 'hold_duty', 'pulse_duty', 'ceiling') else 1)

    def records(self, n):
        I = self.I
        idx, run = I.r('l2_ram', 6, 2), I.r('l2_ram', 12, 1) & 1
        for _ in range(n):
            a = RING_OFF + (run * L2_RING_N + idx) * 8
            I.w('l2_ram', a, 2, (self.hall << 12) | 0x800)
            I.w('l2_ram', a + 2, 2, 0x800 | (1 << 12))
            I.w('l2_ram', a + 4, 2, 0x800)
            idx = (idx + 1) % L2_RING_N
        I.w('l2_ram', 6, 2, idx)

    def one_pass(self, label):
        I = self.I
        drive = I.r('fv_drive', 0, 1)
        I.w('ui8_motor_enabled', 0, 1, 1 if drive else 0)                     # the app's clause (X1: fv_drive)
        I.w('motor_isr', 56, 4, 160000 if self.fvr('trip_low') else 1400 * 1400)   # the 1 ms service
        d = min(self.fvr('hold_duty'), self.fvr('ceiling'), 37) if drive else 0
        counts = 30 * max(0, d - 20)
        I.w('fv_in_iq', 0, 4, (counts << 3) & 0xFFFFFFFF)
        I.w('fv_in_id', 0, 4, 0)
        st = STATES[self.fvr('state')] if self.fvr('state') < len(STATES) else '?'
        if st == 'ALIGN' and drive and not self.rotated and d > 22:
            self.hall = SEQ[(SEQ.index(self.hall) - 1) % 6]                    # one sector backward
            I.w('ui8_curr_hall_pattern', 0, 1, self.hall)
            self.rotated = True
        self.records(95)
        if self.hold and drive:
            I.w('fv', 17, 1, 96)                     # fv.hold_n as ISR0 leaves it 5 ms after a reload (96 cycles)
        cyc = I.emu.call(self.fv_pass, I.sp - 64)
        if self.hold and I.r('fv_drive', 0, 1):     # 493: a pass that leaves the drive on reloads the count, the flag 0
            self.hold_seen += 1
            if I.r('fv', 17, 1) != 192 or I.r('fv_hold_exp', 0, 1):
                self.hold_bad.append('%s %s: hold_n %d, fv_hold_exp %d after the pass'
                                     % (label, st, I.r('fv', 17, 1), I.r('fv_hold_exp', 0, 1)))
        key = (label, st)
        n, mx, tot = self.cost.get(key, (0, 0, 0))
        self.cost[key] = (n + 1, max(mx, cyc), tot + cyc)
        if cyc > self.max_pass[0]:
            self.max_pass = (cyc, '%s %s' % (label, st))
        return cyc

    def arm(self, name):
        I = self.I
        for _ in range(250):                                   # 1.25 s at rest: the target quiet for 1 s
            self.one_pass('rest')
        self.rotated = False
        I.w('fv', OFF['token'], 2, (FV_KEY << 8) | RUNS[name])
        for k in range(14000):                                 # up to 70 s
            self.one_pass(name)
            if (self.fvr('state') in (7, 8) and k > 2) or (self.fvr('state') == 0 and self.fvr('refused')):
                break
        res = (STATES[self.fvr('state')], self.fvr('abort'), self.fvr('refused'))
        for _ in range(6200):                                  # the rest after an arm (rest_ms, 30 s) runs out
            self.one_pass('rest')
            if self.fvr('state') == 0:
                break
        return res

    def scan_bound(self, transitions=True, n=L2_RING_N):
        """the hall scan over n records, a transition in every one (forward, backward in turn), in the arm's first pass
        (ARMING): since ruling (i) (hub, 2026-12-09) the ring is scanned only in ARMING and while an arm runs"""
        I = self.I
        I.w('fv', OFF['token'], 2, (FV_KEY << 8) | RUNS['A'])
        self.one_pass('token')                         # the gate: IDLE -> ARMING, the scan started at the index now
        assert STATES[self.fvr('state')] == 'ARMING', (self.fvr('state'), self.fvr('refused'))
        I.w('motor_isr', 56, 4, 160000)                # the 1 ms service: the lowered trip read back
        idx, run = I.r('l2_ram', 6, 2), I.r('l2_ram', 12, 1) & 1
        n = min(n, L2_RING_N - 1)              # (a start equal to the index now scans nothing)
        I.w('fva_scan', 0, 2, (idx - n) % L2_RING_N); I.w('fva_scan', 2, 1, run); I.w('fva_scan', 3, 1, 1)
        for k in range(n):
            a = RING_OFF + (run * L2_RING_N + (idx - n + k) % L2_RING_N) * 8
            I.w('l2_ram', a, 2, ((SEQ[k % 2] if transitions else self.hall) << 12) | 0x800)
        I.w('ui8_motor_enabled', 0, 1, 0)
        return I.emu.call(self.fv_pass, I.sp - 64)


def one_arm(elf, name):
    w = World(elf)
    res = w.arm(name)
    return res, w.cost, w.max_pass, (w.hold, w.hold_seen, w.hold_bad[:3])


def two_arms(elf):
    """arm A, its 30 s rest (the ring written over many times), then arm D in the same world: the second arm's first pass
    must scan only what ISR0 wrote since its token (ruling (i): the scan restarted there), not the ring since arm A"""
    w = World(elf)
    res = [w.arm('A'), w.arm('D')]
    first = max(v[1] for (lab, st), v in w.cost.items() if lab == 'D' and st == 'ARMING')
    return res, first


def scans(elf, transitions, n=L2_RING_N):
    w = World(elf)
    for _ in range(250):                               # the target quiet for 1 s (refusal 6)
        w.one_pass('rest')
    return w.scan_bound(transitions, n)


def main(argv):
    if '--repo' in argv:
        repo = os.path.abspath(argv[argv.index('--repo') + 1])
        v = argv[argv.index('--variant') + 1] if '--variant' in argv else 'reg-rel-fv-m43'     # 457; 497: reg-rel-fv-m44
        f = [e for e in [osftools.newest_elf(v, os.environ.get('OSF_REL') or os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'))] if e]
        srcs = [os.path.join(repo, x) for x in ('foc_fv.c', 'foc_fv.h', 'systick.c', 'motor.c', 'Makefile')]
        if not f or (not osftools.is_archived(f[-1]) and os.path.getmtime(f[-1]) < max(os.path.getmtime(x) for x in srcs)):
            print('fv_cost: FAIL: no %s elf newer than the sources' % v); return 1
        elf = f[-1]
    else:
        elf = argv[1]
    print('fv_cost: %s' % os.path.basename(elf))
    from concurrent.futures import ProcessPoolExecutor
    names = ('A', 'D', 'Q', 'Ka', 'Kb', 'Kc')
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    import runbudget
    with ProcessPoolExecutor(runbudget.jobs(len(names) + 3)) as ex:
        futs = [ex.submit(one_arm, elf, n) for n in names] + [ex.submit(scans, elf, True), ex.submit(scans, elf, False),
                                                           ex.submit(scans, elf, True, PASS_RECORDS), ex.submit(two_arms, elf)]
        got = [f.result() for f in futs]
    two_res, two_first = got[9]
    w = World.__new__(World)
    w.cost, w.max_pass, ends = {}, (0, ''), {}
    hold_rows = []
    for name, (res, cost, mp, hs) in zip(names, got[:6]):
        ends[name] = res
        hold_rows.append((name,) + hs)
        for k, v in cost.items():
            n, mx, tot = w.cost.get(k, (0, 0, 0))
            w.cost[k] = (n + v[0], max(mx, v[1]), tot + v[2])
        if mp[0] > w.max_pass[0]:
            w.max_pass = mp
    scan, scan_quiet, scan_pass = got[6], got[7], got[8]
    rows = sorted(w.cost.items(), key=lambda x: (x[0][0] != 'rest', x[0][0], STATES.index(x[0][1]) if x[0][1] in STATES else 99))
    print('  passes            state       n   mean   max cycles  (max us at 32 MHz)')
    for (lab, st), (n, mx, tot) in rows:
        print('    %-6s %-14s %6d %6.0f %6d   %6.1f' % (lab, st, n, tot / n, mx, mx / 32.0))
    print('  the arms ended: %s' % ', '.join('%s %s abort %d refused %d' % (k, v[0], v[1], v[2]) for k, v in ends.items()))
    print('  the heaviest pass: %d cycles = %.1f us (%s); the scan over 384 records with a transition in each: %d cycles '
          '= %.1f us; without a transition: %d cycles = %.1f us' % (w.max_pass[0], w.max_pass[0] / 32.0, w.max_pass[1], scan,
                                                              scan / 32.0, scan_quiet, scan_quiet / 32.0))
    bad = []
    print('  the scan as a pass meets it: %d records, a transition in each: %d cycles = %.1f us (the bound tested; the '
          '384 above only if passes stop for 20 ms)' % (PASS_RECORDS, scan_pass, scan_pass / 32.0))
    worst = max(w.max_pass[0], scan_pass) / 32.0
    if worst > BOUND_US:
        bad.append('a pass of %.1f us (> %.0f)' % (worst, BOUND_US))
    if '--repo' in argv:
        bad += ['arm %s ended %s abort %d refused %d' % (k, v[0], v[1], v[2]) for k, v in ends.items()
                if v[0] != 'DONE' or v[1] or v[2]]
    idle = [v for (lab, st), v in w.cost.items() if lab == 'rest' and st == 'IDLE']
    idle_max = max(v[1] for v in idle)
    idle_mean = sum(v[2] for v in idle) / sum(v[0] for v in idle)
    print('  the idle pass (no arm, between arms; ruling (i): the pattern compared, no ring scan): mean %.0f, max %d cycles '
          '= %.1f us' % (idle_mean, idle_max, idle_max / 32.0))
    print('  two arms in one world (A, its rest, D): %s; D\'s first pass (ARMING) %d cycles = %.1f us (the scan from its '
          'token: at most one pass of records)' % (', '.join('%s abort %d refused %d' % r for r in two_res), two_first,
                                                   two_first / 32.0))
    if any(h for _, h, _, _ in hold_rows):
        print('  493: the hold count reloaded to 192 (fv_hold_exp 0) after every pass that left fv_drive 1: %s'
              % ', '.join('%s %d passes%s' % (n, k, '' if not b else ' - %d WRONG' % len(b)) for n, _, k, b in hold_rows))
        for n, _, k, b in hold_rows:
            bad += b
            if k == 0:
                bad.append('arm %s: no pass with fv_drive 1 seen (the reload never checked)' % n)
    if idle_max > IDLE_MAX:
        bad.append('the idle pass %d cycles (> %d: a ring scan between arms?)' % (idle_max, IDLE_MAX))
    if two_first > scan_pass:
        bad.append('the second arm\'s first pass %d cycles (> the %d-record scan %d: the scan not restarted at the token?)'
                   % (two_first, PASS_RECORDS, scan_pass))
    if '--repo' in argv:
        bad += ['two arms: %s abort %d refused %d' % r for r in two_res if r[0] != 'DONE' or r[1] or r[2]]
    for x in bad:
        print('  FAIL ' + x)
    print('fv_cost: %s' % ('FAIL' if bad else 'OK - every pass of every arm and the scan bound under %.0f us' % BOUND_US))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
