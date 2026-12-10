#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""interleaved.py - ISR0, ISR1, SysTick and PendSV of a built image run TOGETHER on m0emu (the reviewer's model of
2026-12-10; README.md beside this file has the reference output and what is not modelled).

SysTick_Handler and PendSV_Handler (priority 3) are stepped instruction by instruction; the two PWM handlers (priority
2) are nested into them every PWM period (1,680 cycles; ISR1 isr_cycles.ISR1_AT after ISR0), each with 32 cycles of
exception entry and exit. One rail sample (4090 on I1) is put into the first ISR1 after the start of a 200 Hz pass's ms
(the long SysTick); SysTick's start is moved through the PWM period in steps. Per image and card state it prints whether
PendSV counted the sample, and in which later ms the Id regulator's pass got act_in.rail = 1 (its static rails_seen
moved) and the lead trim's rail test saw it (its static seen moved); then image A against each state of image B.

    python3 -I interleaved.py TOOLS_DIAG A.elf B.elf [--step 24] [--isr-pad 0]

TOOLS_DIAG  the motor repo's tools/diag of the SAME tree the elfs were built from (m0emu.py, isr_cycles.py,
            tqrec_cost.py are imported from it; tqrec_cost.offsets() compiles against that tree's headers)
--step      cycles between two phases of SysTick's start (24 = 70 phases)
--isr-pad   cycles added to every PWM handler run (a heavier interrupt load, or flash wait states, by hand)
Writes its scratch where tqrec_cost.offsets() does (~/.cache/osf-mutate); nothing else.
"""
import copy
import math
import sys

ICSR, PER, EXC = 0xE000ED04, 1680, 32


class Sim:
    def __init__(self, ic, tc, path, O, pad):
        self.ic, self.tc, self.pad = ic, tc, pad
        self.I = ic.Img(path); self.e = self.I.emu; self.p = self.I.p; self.O = O
        I = self.I
        self.st = I.elf.sym('SysTick_Handler'); self.pv = I.elf.sym('PendSV_Handler')
        self.poll = I.elf.sym('rec_poll') if I.has('rec_poll') else None
        self.s_act = next(n for n in I.elf.syms if n.startswith('rails_seen.'))    # systick.c, the Id regulator's static
        self.s_trim = next(n for n in I.elf.syms if n.startswith('seen.'))         # systick.c lead_trim_rail_seen's static
        self.extra = 0; self.k = 0; self.ms = 0
        self.next0 = 0; self.next1 = int(round(ic.ISR1_AT * 32)); self.next_st = 700
        self.low = None; self.low_log = []; self.pend = False
        self.inject_ms = -1; self.inj_state = 0; self.inj_at = None
        self.obs = []; self.st_wall = []; self.st_start = 0; self.wr_st = []; self.isr_cyc = 0; self.isr_n = 0; self.wait_max = 0; self.pend_at = None
        exp = [I.r('expected_pattern_table', i, 1) for i in range(8)]
        self.SEQ = [1]
        while len(self.SEQ) < 6:
            self.SEQ.append(exp[self.SEQ[-1]])
        # the ride of isr_cycles.py: the drive enabled, halls calibrated, 150 erps
        I.w('ui8_motor_enabled', 0, 1, 1); I.w('motor_just_starting', 0, 1, 1); I.w('hall_calib_state', 0, 1, 5)
        I.w('ui16_g_duty_cycle', 0, 2, 160 << 8); I.w('hall_irq_sample', 0, 4, self.SEQ[0] << 16)
        self.p.mem[tc.PORT0_IN] = tc.BRAKE_BIT; self.p.mem[tc.CCU8_U_TCST] = 1
        # the peak-hold on, as diag.c's task does it: the zero levels, then refill = budget = 2 (diag_peak_t 238, 237)
        self.e.call(I.elf.sym('diag_peak_set_zero'), I.sp - 64, regs={0: I.addr('diag_peak'), 1: 2048, 2: 2048, 3: 2048})
        I.w('diag_peak', 237, 1, 2); I.w('diag_peak', 238, 1, 2)
        self.dfront = 1e6 / 900.0 * 32; self.tfront = 224.0; self.j = 1

    def wall(self):
        return self.e.cycles + self.extra

    def isr(self, which, t):
        I, p, e = self.I, self.p, self.e
        saved = (list(e.r), e.n, e.z, e.c, e.v) if self.low else None
        sp = ((e.r[13] - 40) & ~7) if self.low else I.sp - 64
        if which == 0:
            if self.tfront <= t:
                I.w('hall_irq_sample', 0, 4, (int(self.tfront / 32) & 0xFFFF) | (self.SEQ[self.j % 6] << 16)); I.w('hall_event_pending', 0, 1, 1)
                self.tfront += self.dfront; self.j += 1
        else:
            th = 2 * math.pi * 150.0 * (t / 32e6)
            cur = [int(2048 + 400 * math.cos(th - c * 2 * math.pi / 3)) for c in range(3)]
            if self.k == 5:
                cur[0] = 2748               # one sample above level 0 early: the window is then +-650 and the ride is quiet
            if self.inj_state == 1:
                cur[0] = 4090; self.inj_state = 2; self.inj_at = self.wall() - self.st_start
            p.adc = tuple(cur); self.k += 1
        p.log = []; p.timer_reads = []; p.t0_us = t / 32.0; p.c0 = e.cycles
        self.extra += EXC + self.pad
        c = e.call(I.isr0 if which == 0 else I.isr1, sp); self.isr_cyc += c; self.isr_n += 1
        if p.mem.get(ICSR, 0) & (1 << 28):
            if not self.pend: self.pend_at = self.wall()
            self.pend = True; p.mem[ICSR] = 0
        if saved:
            e.r, e.n, e.z, e.c, e.v = list(saved[0]), saved[1], saved[2], saved[3], saved[4]
        p.log = self.low_log if self.low else []

    def start(self, what):
        e, I = self.e, self.I
        e.r = [0] * 16; e.r[13] = I.sp - 64; e.r[14] = e.EXC_RETURN; e.r[15] = (self.st if what == 'st' else self.pv) & ~1
        self.low = what; self.low_log = []; self.p.log = self.low_log; self.extra += EXC
        if what == 'st':
            self.st_start = self.wall(); self.p.mem[self.tc.VADC_G0_RES7] = 0x80000000 | 964; I.w('ui8_motor_enabled', 0, 1, 1)
            if self.ms == self.inject_ms:
                self.inj_state = 1
        else:
            self.pend = False
            self.wait_max = max(self.wait_max, self.wall() - self.pend_at)

    def run_ms(self, n):
        e, I = self.e, self.I
        end_ms = self.ms + n
        while True:
            w = self.wall()
            if self.low:
                if w >= self.next0: self.isr(0, self.next0); self.next0 += PER; continue
                if w >= self.next1: self.isr(1, self.next1); self.next1 += PER; continue
                if (e.r[15] | 1) == e.EXC_RETURN:
                    if self.low == 'st':
                        self.st_wall.append(self.wall() - self.st_start); self.ms += 1
                        self.wr_st.append([x for x in self.low_log if (x[0] & ~3) != ICSR])
                        # foc_act_t: hold +36, state +32; lead_trim_obs_t: hold +21 (offsetof on d3a55b6's headers)
                        self.obs.append((I.r(self.s_act, 0, 4), I.r(self.s_trim, 0, 4), I.r('foc_act', 36, 1), I.r('foc_act', 32, 1), I.r('lead_trim_obs', 21, 1)))
                    self.low = None
                    continue
                e.step(); continue
            if self.pend: self.start('pv'); continue
            if self.ms >= end_ms: return
            t = min(self.next0, self.next1, self.next_st)
            if w < t: self.extra += t - w
            if t == self.next0: self.isr(0, t); self.next0 += PER
            elif t == self.next1: self.isr(1, t); self.next1 += PER
            else:
                if self.poll:               # the main loop's rec_poll, at thread level: its time is not the handlers'
                    c0 = e.cycles; e.call(self.poll, I.sp - 64, regs={0: I.r('ui32_ms_counter', 0, 4), 1: 0, 2: 0}); self.extra -= e.cycles - c0
                self.next_st += 32000; self.start('st')

    def snap(self):
        e, p = self.e, self.p
        d = {k: v for k, v in self.__dict__.items() if k not in ('I', 'e', 'p', 'O', 'ic', 'tc')}
        return copy.deepcopy((d, bytes(e.ram), list(e.r), (e.n, e.z, e.c, e.v, e.cycles, e.instr), dict(p.mem), (p.t0_us, p.c0, p.cord_busy_until, p.adc)))

    def restore(self, s):
        e, p = self.e, self.p
        self.__dict__.update(copy.deepcopy(s[0]))
        e.ram[:] = s[1]; e.r = list(s[2]); e.n, e.z, e.c, e.v, e.cycles, e.instr = s[3]
        p.mem = dict(s[4]); p.t0_us, p.c0, p.cord_busy_until, p.adc = s[5]; p.log = []

    def field(self, f, n, v=None, i=0):
        a = self.I.addr(f.split('.')[0]) + self.O[f] + i * n
        if v is None: return self.e.rd(a, n)
        self.e.wr(a, n, v)

    def card(self, kind):
        """a card as tqrec_cost.py sets it: WAITING with a hold running in every pass, or RECORDING a 25 s STROKES card"""
        I, e = self.I, self.e
        if kind == 'waiting':
            for i, v in ((8, 3), (9, 3), (10, 0), (11, 0), (12, 255), (13, 2), (14, 0)): self.field('rec_card.arm', 1, v, i)
            self.field('rec_card.t0', 4, I.r('ui32_ms_counter', 0, 4)); self.field('rec_card.state', 1, 2)
            e.call(I.elf.sym('rec_ring_start'), I.sp - 64, regs={0: 241})
            e.call(I.elf.sym('rec_trig_set'), I.sp - 64, regs={0: I.addr('rec_card') + self.O['rec_card.arm']})
            self.field('rec_trig.level', 4, 0x1234567)
        elif kind == 'recording':
            self.field('rec_card.arm', 1, 1, 0); self.field('rec_card.arm', 1, 250, 7); self.field('rec_card.end', 4, 250)
            if 'rec_card.row.tick' in self.O:
                self.field('rec_card.row.tick', 2, 100); self.field('rec_card.row.frame', 1, 28)
            self.field('rec_card.t0', 4, I.r('ui32_ms_counter', 0, 4)); self.field('rec_card.state', 1, 3)
            e.call(I.elf.sym('rec_ring_start'), I.sp - 64, regs={0: 241})


def rails(S):
    return sum(S.I.r('diag_peak', 212 + 4 * c, 4) for c in range(3))        # diag_peak_t rail_count[3]


def main(argv):
    if len(argv) < 4:
        print(__doc__); return 2
    step = int(argv[argv.index('--step') + 1]) if '--step' in argv else 24
    pad = int(argv[argv.index('--isr-pad') + 1]) if '--isr-pad' in argv else 0
    sys.path.insert(0, argv[1])
    import isr_cycles as ic
    import tqrec_cost as tc
    a, b = argv[2], argv[3]
    O = tc.offsets()
    cfgs = [('A', a, None), ('B, no card', b, None)]
    if ic.Img(b).has('rec_card'):
        cfgs += [('B, WAITING', b, 'waiting'), ('B, RECORDING', b, 'recording')]
    print('interleaved: A %s\n             B %s\n             step %d, isr-pad %d' % (a.split('/')[-1], b.split('/')[-1], step, pad))
    res = {}
    for name, path, kind in cfgs:
        S = Sim(ic, tc, path, O, pad); S.run_ms(8)
        if kind: S.card(kind)
        S.run_ms(8)
        long_ms = max(S.st_wall)
        heavy = [i for i, w in enumerate(S.st_wall) if w > 0.7 * long_ms]
        base = S.snap(); out = []
        for d in range(0, PER, step):
            S.restore(base); S.next_st += d
            S.inject_ms = next(m for m in range(S.ms, S.ms + 6) if (m - heavy[-1]) % 5 == 0)
            S.obs = []; S.st_wall = []; S.wr_st = []; S.wait_max = 0; m0 = S.ms
            S.run_ms(S.inject_ms - S.ms + 13)
            i = S.inject_ms - m0
            saw_act = tuple(j - i for j in range(1, len(S.obs)) if S.obs[j][0] != S.obs[j - 1][0])
            saw_trim = tuple(j - i for j in range(1, len(S.obs)) if S.obs[j][1] != S.obs[j - 1][1])
            out.append((d, rails(S), S.st_wall[i], S.inj_at, saw_act, saw_trim, [(o[2], o[3], o[4]) for o in S.obs[i:]], S.wr_st[i:], S.wait_max))
        res[name] = out
        lost = [o[0] for o in out if not o[1]]
        print('%-13s PWM handlers %d cycles a pair; the long ms %d..%d cycles wall; the longest wait for PendSV %d cycles = %.2f PWM periods; the rail sample LOST at %d of %d phases'
              % (name, 2 * S.isr_cyc // max(1, S.isr_n), min(o[2] for o in out), max(o[2] for o in out), max(o[8] for o in out), max(o[8] for o in out) / PER, len(lost), len(out)))
        print('              kept: the regulator got rail = 1 in ms %s after the sample\'s, the trim saw it in %s; lost: %s, %s; (foc_act.hold, .state, lead_trim_obs.hold) met: %s'
              % (sorted(set(o[4] for o in out if o[1])), sorted(set(o[5] for o in out if o[1])), sorted(set(o[4] for o in out if not o[1])), sorted(set(o[5] for o in out if not o[1])),
                 sorted(set(h for o in out for h in o[6]))), flush=True)
    A = res['A']
    for name in [c[0] for c in cfgs[1:]]:
        B = res[name]
        z = list(zip(A, B))
        print('A against %-13s phases: lost in B only %d, in A only %d; the regulator\'s rail input differs %d; the trim\'s %d; a hold byte differs %d; a SysTick peripheral write differs %d (of %d)'
              % (name + ':', sum(1 for x, y in z if x[1] and not y[1]), sum(1 for x, y in z if y[1] and not x[1]), sum(1 for x, y in z if x[4] != y[4]),
                 sum(1 for x, y in z if x[5] != y[5]), sum(1 for x, y in z if x[6] != y[6]), sum(1 for x, y in z if x[7] != y[7]), len(z)), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
