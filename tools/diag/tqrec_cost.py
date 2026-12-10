#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_cost.py - the recordings' cost in SysTick, MEASURED (the hub's cost ruling (A): SysTick only queues the ms, and
only in RECORDING; the main loop's rec_poll formats the queue, its cycles a pass printed apart): the REAL SysTick_Handler
of the base (A: 501) and of the recorder's image (B: 509),
the built elfs on m0emu.py's Cortex-M0, run ms after ms side by side with the same inputs; per ms the cycles of A, of B
and B - A, per kind and per kind of ms. And B records only: every peripheral write of every ms the same in A and B (value
and order), every RAM variable of both the same after every ms, but the ms counter's neighbours none (listed).

The world, written here before each ms (both images alike): the pedals as POSIF's capture writes them
(ui32_cadence_last_ticks[k % 4] = the PWM tick, as tools/feel_sim/harness.c does; a reference edge every 4th
transition), the torque ADC result (VADC G0 RES7) a pedal wave, the brake pin (P0.10, low = on) in the scenarios
that brake, ui32_pwm_ticks at 19,047.6 Hz. B's main loop: rec_poll(now, still, 0) run between the ms (its cycles printed as
the main loop's, not SysTick's), the standstill as diag_standstill would give it (no cadence and no wheel: here the
scenario's). Flash wait states are not counted (m0emu); 32 MHz.

Scenarios: the card IDLE (1 s standing, 2 s at 60 rpm); WAITING, the pass a trigger fires in, and for two that do not: a 16-bit signed signal
with arming 2, the longest pass (1 s standing, 2 s at 60 rpm), and a hold that runs (1 s at 60 rpm); RECORDING a STROKES card (1 s standing, 6 s at 60 rpm, 1 s with
the brake in it); PENDING (the bike moving: 0.2 s).

    python3 -I tqrec_cost.py A.elf B.elf             the table; exit 1 if the worst ms adds more than BOUND cycles or
                                                     anything but the recorder's own RAM differs
"""
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic                 # noqa: E402

BOUND = 200                             # cycles a ms may add (the hub's M48 brief)
PWM_HZ = 19047.6
VADC_G0_RES7 = 0x48030700 + 7 * 4       # adc.h VADC_TORQUE_RESULT_REG 7 (isr_cycles.py: G0 RES0 at 0x48030700)
PORT0_IN = 0x40040024                   # XMC1300.h PORT0->IN
CCU8_U_TCST = 0x50000108               # XMC1300.h CCU80_CC80->TCST, bit 0: slice U runs
BRAKE_BIT = 1 << 10                     # cycfg_pins.h IN_BRAKE_PIN 10, low = braking
OWN_B = ('tqrec', 'tqrec_a', 'tqrec_ring', 'tqrec_ev', 'rec_card', 'rec_trig')
FIELDS = ('tqrec.n', 'tqrec.w', 'tqrec_a.hdr.data_len', 'rec_card.state', 'rec_card.arm', 'rec_card.end', 'rec_card.row.tick', 'rec_card.row.frame', 'rec_card.t0', 'rec_trig.on', 'rec_trig.level')
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))


def offsets():
    """FIELDS' offsets and tqrec_t's size, from the headers on the host (the same ILP32-compatible layout: u8 / u16 / u32)"""
    c = '#include <stdio.h>\n#include <stddef.h>\n#include "rec_engine.h"\n#include "rec_ring.h"\n#include "rec_sample.h"\ntqrec_t tqrec; tqrec_area_t tqrec_a; rec_t rec_card; rec_trig_t rec_trig;\nint main(void){printf("size %u\\n",(unsigned)sizeof(tqrec_t));' + \
        ''.join('printf("%s %%u\\n",(unsigned)((const char *)&%s-(const char *)&%s));' % (f, f, f.split('.')[0]) for f in FIELDS) + \
        'printf("ring %u\\n",(unsigned)TQREC_RING_BYTES);return 0;}\n'
    # its scratch under ~/.cache/osf-mutate like every tool's (the hub's rule: one place, no exceptions)
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    os.makedirs(base, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=base, prefix='tqrec_cost_') as d:
        open(os.path.join(d, 'o.c'), 'w').write(c)
        subprocess.run(['gcc', '-O0', '-I', REPO, '-o', os.path.join(d, 'o'), os.path.join(d, 'o.c')], check=True)
        out = subprocess.run([os.path.join(d, 'o')], capture_output=True, text=True, check=True).stdout
    return {k: int(v) for k, v in (l.split() for l in out.splitlines())}


class Pair:
    def __init__(self, a, b, O):
        self.A, self.B, self.O = ic.Img(a), ic.Img(b), O
        self.st = [self.A.elf.sym('SysTick_Handler'), self.B.elf.sym('SysTick_Handler')]
        self.main = self.B.elf.sym('rec_poll')
        self.oa, self.ob = ic.objects(self.A), ic.objects(self.B)
        size = [s for (v, s) in [self.ob.get('tqrec#1', (0, 0))]][0]
        if size != O['size']:
            raise SystemExit('tqrec_cost: tqrec is %d B in the elf, %d B in rec_ring.h' % (size, O['size']))
        self.common = sorted(set(self.oa) & set(self.ob))
        self.ms = 0
        self.ticks = 0.0
        self.trans = 0
        self.rows = {}
        self.main_max = (0, '')
        self.diff_w = 0
        self.diff_ram = {}
        self.worst = (0, '')
        for I in (self.A, self.B):
            I.p.mem[PORT0_IN] = BRAKE_BIT          # the brake off
            I.w('ui16_motor_speed_erps', 0, 2, 0)

    def field(self, f, n, v=None, i=0):
        a = self.B.addr(f.split('.')[0]) + self.O[f] + i * n
        if v is None:
            return self.B.emu.rd(a, n)
        self.B.emu.wr(a, n, v)

    def one(self, label, raw12, brake, transition, still, main=True):
        self.ticks += PWM_HZ / 1000.0
        for I in (self.A, self.B):
            I.w('ui32_pwm_ticks', 0, 4, int(self.ticks))
            if transition:
                I.w('ui32_cadence_last_ticks', 4 * (self.trans % 4), 4, int(self.ticks))
            I.p.mem[VADC_G0_RES7] = 0x80000000 | (raw12 & 0xFFF)
            I.p.mem[PORT0_IN] = 0 if brake else BRAKE_BIT
        if transition:
            self.trans += 1
        cyc, logs = [], []
        for k, I in enumerate((self.A, self.B)):
            I.p.log = []
            cyc.append(I.emu.call(self.st[k], I.sp - 64, limit=400000))
            logs.append(list(I.p.log))
        if logs[0] != logs[1]:
            self.diff_w += 1
        for name in self.common:
            if name.split('#')[0] in OWN_B:
                continue
            va, sa = self.oa[name]
            vb, sb = self.ob[name]
            if sa == sb and self.A.emu.ram[va - 0x20000000:va - 0x20000000 + sa] != self.B.emu.ram[vb - 0x20000000:vb - 0x20000000 + sb]:
                self.diff_ram[name] = self.diff_ram.get(name, 0) + 1
        d = cyc[1] - cyc[0]
        kind = label
        r = self.rows.setdefault(kind, [0, 0, 0, 0, 0, 10 ** 9, -10 ** 9])
        r[0] += 1; r[1] += cyc[0]; r[2] = max(r[2], cyc[0]); r[3] += cyc[1]; r[4] = max(r[4], cyc[1])
        r[5] = min(r[5], d); r[6] = max(r[6], d)
        if d > self.worst[0]:
            self.worst = (d, '%s, ms %d' % (label, self.ms))
        if main:
            c = self.B.emu.call(self.main, self.B.sp - 64, regs={0: self.B.emu.rd(self.B.addr('ui32_ms_counter'), 4), 1: 1 if still else 0, 2: 0})
            if c > self.main_max[0]:
                self.main_max = (c, '%s, ms %d' % (label, self.ms))
        self.ms += 1

    def wave(self, t):
        """a pedal wave: 12-bit counts, about 960 (the offset) + up to 600 at 1 Hz (60 rpm's two strokes)"""
        x = (t % 500) / 500.0
        return 960 + int(600 * (1 - abs(2 * x - 1)))


def ride(P, label, ms, rpm, brake_every=0, still=False, main=True):
    """ms milliseconds; rpm > 0: a transition every 60000 / (rpm * 80) ms (20 reference edges a turn)"""
    per = 60000.0 / (rpm * 80) if rpm else 0
    nxt = per
    for t in range(ms):
        tr = False
        if rpm and t >= nxt:
            tr = True
            nxt += per
        brake = bool(brake_every and (t // brake_every) % 2)
        P.one(label, P.wave(P.ms) if rpm else 964, brake, tr, still, main)


def strokes(a, b, O):
    P = Pair(a, b, O)
    ride(P, 'IDLE standing', 1000, 0, still=True)
    ride(P, 'IDLE 60 rpm', 2000, 60)
    # WAITING, as rec_begin leaves it: (signal, mode, hold)
    def waiting(sig, mode, hold):
        for i, v in ((8, sig), (9, mode), (10, 0), (11, 0), (12, hold), (13, 2), (14, 0)):
            P.field('rec_card.arm', 1, v, i)
        P.field('rec_card.t0', 4, P.B.emu.rd(P.B.addr('ui32_ms_counter'), 4))
        P.field('rec_card.state', 1, 2)
        P.B.emu.call(P.B.elf.sym('rec_ring_start'), P.B.sp - 64, regs={0: 241})
        P.B.emu.call(P.B.elf.sym('rec_trig_set'), P.B.sp - 64, regs={0: P.B.addr('rec_card') + P.O['rec_card.arm']})
    # the drive off in both images, so that DIAG_STANDSTILL walks its whole length (the flag, slice U's TCST, the speeds)
    def drive(on):
        for I in (P.A, P.B):
            I.w('ui8_motor_enabled', 0, 1, on)
            I.p.mem[CCU8_U_TCST] = on
    drive(0)
    waiting(13, 4 | 2 << 3, 0)                          # (x & 0) != 0: never
    ride(P, 'WAITING standing, arming 2', 1000, 0, still=True)
    ride(P, 'WAITING 60 rpm, arming 2', 2000, 60)
    drive(0)
    # the pass a trigger fires in, with every other cost in it: a signed value != a level, armed by the standstill; in
    # each of the five 200 Hz passes of the 25 ms cycle (310 ms a turn: 10 ms on in the cycle)
    v = P.B.emu.rd(P.B.addr('lead_trim_obs') + 4, 2)
    P.fired = []
    for k in range(5):
        P.field('rec_trig.on', 1, 0)
        waiting(13, 3 | 2 << 3, 0)
        P.field('rec_trig.level', 4, v ^ 0x8000)
        ride(P, 'WAITING standing, arming 2, !=', 300, 0, still=True)
        quiet = P.field('rec_trig.on', 1) == 1
        P.field('rec_trig.level', 4, v ^ 0x8001)
        ride(P, 'WAITING standing, the trigger', 10, 0, still=True, main=False)
        P.fired.append(quiet and P.field('rec_trig.on', 1) == 2)
    drive(1)
    P.field('rec_trig.on', 1, 0)
    waiting(3, 3, 255)                                  # duty cycle target != 0: the pass's count of a hold
    ride(P, 'WAITING 60 rpm, a hold', 1000, 60)
    P.waited = P.field('rec_card.state', 1) == 2 and P.field('rec_trig.on', 1) == 1
    P.field('rec_trig.on', 1, 0)
    # RECORDING, as an ARM of a 25 s card with no delay leaves it
    P.field('rec_card.arm', 1, 1, 0)
    P.field('rec_card.arm', 1, 250, 7)
    P.field('rec_card.end', 4, 250)
    P.field('rec_card.row.tick', 2, 100)                # STROKES' row
    P.field('rec_card.row.frame', 1, 28)
    P.field('rec_card.t0', 4, P.B.emu.rd(P.B.addr('ui32_ms_counter'), 4))
    P.field('rec_card.state', 1, 3)
    P.B.emu.call(P.B.elf.sym('rec_ring_start'), P.B.sp - 64, regs={0: 241})
    ride(P, 'RECORDING standing', 1000, 0, still=True)
    ride(P, 'RECORDING 60 rpm', 6000, 60)
    ride(P, 'RECORDING 60 rpm, the brake', 1000, 60, brake_every=100)
    P.recorded = P.field('tqrec.n', 2)
    P.field('rec_card.end', 4, P.recorded // 28)
    ride(P, 'PENDING 60 rpm', 200, 60)
    P.ended = P.field('rec_card.state', 1)
    return P


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    O = offsets()
    from concurrent.futures import ProcessPoolExecutor
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    import runbudget
    with ProcessPoolExecutor(runbudget.jobs(1)) as ex:
        got = [f.result() for f in [ex.submit(fn, argv[1], argv[2], O) for fn in (strokes,)]]
    print('tqrec_cost: A %s' % os.path.basename(argv[1]))
    print('            B %s' % os.path.basename(argv[2]))
    print('  SysTick_Handler, cycles a ms         n   A mean  A max   B mean  B max   B-A min  B-A max')
    worst, wbad, rbad, mm = (0, ''), 0, {}, (0, '')
    for P in got:
        for k, r in P.rows.items():
            print('    %-34s %5d   %6.0f %5d   %6.0f %5d   %6d %7d' % (k, r[0], r[1] / r[0], r[2], r[3] / r[0], r[4], r[5], r[6]))
        worst = max(worst, P.worst)
        wbad += P.diff_w
        for n, c in P.diff_ram.items():
            rbad[n] = rbad.get(n, 0) + c
        mm = max(mm, P.main_max)
    print('  the worst ms: B - A = %d cycles = %.2f us (%s); bound %d' % (worst[0], worst[0] / 32.0, worst[1], BOUND))
    print('  the main loop\'s rec_poll (the queue formatted): at most %d cycles = %.1f us a pass (%s)'
          % (mm[0], mm[0] / 32.0, mm[1]))
    print('  peripheral writes: %s' % ('the same in every ms (value and order)' if not wbad else '%d ms DIFFER' % wbad))
    print('  RAM variables in both that ever differed after a ms: %s' % (', '.join('%s (%d)' % x for x in sorted(rbad.items())) or 'none'))
    # the scenarios were what they say: 80 records of 100 ms in RECORDING, PENDING at the end, five triggers and no other
    met = all((P.recorded, P.ended, P.waited, P.fired) == (80 * 28, 4, True, [True] * 5) for P in got)
    if not met: print('FAIL: the scenarios: %s' % [(P.recorded, P.ended, P.waited, P.fired) for P in got])
    ok = met and worst[0] <= BOUND and not wbad and not rbad
    print('tqrec_cost: %s' % ('OK - the recorder adds at most %d cycles to a ms (bound %d) and changes nothing else'
                              % (worst[0], BOUND) if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
