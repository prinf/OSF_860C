#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_cost.py - the recordings' cost in SysTick, MEASURED (the hub's cost ruling (A): SysTick only queues the ms, and
or samples a frame, only while a card records or waits; the main loop's rec_poll formats the queue, its cycles a pass printed apart): the REAL SysTick_Handler
of the base (A: 529) and of the recorder's image (B: 537),
the built elfs on m0emu.py's Cortex-M0, run ms after ms side by side with the same inputs; per ms the cycles of A, of B
and B - A, per kind and per kind of ms. And B records only: every peripheral write of every ms the same in A and B (value
and order), every RAM variable of both the same after every ms, but the ms counter's neighbours none (listed).

The world, written here before each ms (both images alike): the pedals as POSIF's capture writes them
(ui32_cadence_last_ticks[k % 4] = the PWM tick, as tools/feel_sim/harness.c does; a reference edge every 4th
transition), the torque ADC result (VADC G0 RES7) a pedal wave, the brake pin (P0.10, low = on) in the scenarios
that brake, ui32_pwm_ticks at 19,047.6 Hz. B's main loop: rec_poll(now, still, 0) run between the ms (its cycles printed as
the main loop's, not SysTick's), the standstill as diag_standstill would give it (no cadence and no wheel: here the
scenario's). Flash wait states are not counted (m0emu); 32 MHz.

Scenarios: the card IDLE (1 s standing, 2 s at 60 rpm); a STROKES card WAITING (arming 2 standing and riding; the pass a
trigger fires in, at each of the five passes of the 25 ms cycle; a hold), RECORDING (1 s standing, 6 s at 60 rpm, 1 s
with the brake in it) and PENDING; the sampled cards (every pass200 recipe of the tree's catalogue: 2 and 4; with catalogue 3 also 5 and 7; a frame every 5 ms) WAITING and RECORDING, the
ring going round its end: in no ms both the trigger's pass and a frame; and pedalling BACKWARD past the stop timeout
(the dearest ms: the stop twice in a ms the ring wraps in). Every card is begun by the image's own
rec_window and rec_begin from its 16 ARM bytes.
An image whose recorder level holds ONLY its own recipes (rec_catalogue.ONLY: 561, level 3, recipe 8 alone): the sampled
cards of its level, the trigger's forms on its own recipe (Loop's ARM: 100 ms, 25 s), and every lower live recipe's ARM
REFUSED by its rec_window (the ARMs that the lower level's images accept in the strokes, frames and PWM-RAW scenarios);
the strokes card and PWM-RAW are not run there.
Then the trigger's pass ALONE (rec_pass): every arming x hold x width and sign x comparison an ARM accepts, in each
state a pass can find it in; the dearest of them in the whole SysTick.

    python3 -I tqrec_cost.py IMAGE.elf [options]     THE RECORDER'S BOUND (make tqrec_cost, from L1, the hub's ruling of
                                                     2026-12-12 14:59): the image against ITSELF. Only B is armed, so B - A
                                                     is the card's work and nothing else; and A, never armed, must never
                                                     take a frame. (A base without the recorder differs in more than the
                                                     recorder: excess373's Id regulator hid the recorder's cost both ways)
    python3 -I tqrec_cost.py A.elf B.elf [options]   two images: the writes and RAM against a base (make tqrec_cost_base,
                                                     --bound none), or the loop's own cost (loop_base.py)
      [--bound N]       the bound (default BOUND); "none": B - A is reported, not bounded (L1: the loop's own cost)
      [--own a,b,...]   RAM objects B may differ in too, named (L1: the loop's; the regulator's against excess373)
      [--allow ROW=N]   the row (its kind, as the table prints it) may add up to N, and the bound holds for every other
                        row (L1: 553's fire's pass, RECORDING, recipe 6; the pass, +257 accepted by the hub,
                        research/image3-553-post-review-2026-12-12.md L1). Its own figure is printed and checked
      [--dump FILE]     every ms's (ms, row, A's cycles, B's cycles) of each scenario, as JSON (loop_base.py's (b))
      [--math-by f,g*]  MATH-block writes made in, or called from, the functions named (g*: a prefix) are left out of the
                        comparison and counted; every other write, MATH's too, is compared (L1: the loop's, loop_*, in
                        557; the Id regulator's, foc_act_step and its corridor, lead_trim_corridor, in excess373)
      [--lower ELF]     an image holding its level alone (561): the lower level's image, on which every ARM refused
                        must be accepted (the control)
      [--loop-due]      an image with the loop's store (loop_set.py: 561 loop_isr, 565 diag_latch): a zero set ready before every ms, as ISR1 sets one on
                        the bike (561: every 16th PWM cycle, about 1.2 a ms; 565: the first cycle after the pass), so that
                        every ms runs the loop's pass (the review of
                        557, L1: the per-ms figures without the pass)
"""
import json
import os
import struct
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles as ic                 # noqa: E402
import loop_set as LS                   # noqa: E402

BOUND = 200                             # cycles a ms may add (the hub's M48 brief)
IRQ0_BOUND = 144                        # cycles recipe 6 may add to an ISR0: the contract's +4.5 us (section 9.2) at 32 MHz
PWM_HZ = 19047.6
WS = 1                                  # flash wait states an instruction from flash, at most (an upper bound: no prefetch):
                                        # the manual's fixed scheme, NVMCONF.WS 1 (XMC1300 RM 9.4.2.1; 3 before L1, 2026-12-12)
VADC_G0_RES7 = 0x48030700 + 7 * 4       # adc.h VADC_TORQUE_RESULT_REG 7 (isr_cycles.py: G0 RES0 at 0x48030700)
PORT0_IN = 0x40040024                   # XMC1300.h PORT0->IN
CCU8_U_TCST = 0x50000108               # XMC1300.h CCU80_CC80->TCST, bit 0: slice U runs
BRAKE_BIT = 1 << 10                     # cycfg_pins.h IN_BRAKE_PIN 10, low = braking
OWN_B = ('tqrec', 'tqrec_a', 'tqrec_ring', 'tqrec_ev', 'rec_card', 'rec_trig', 'rec_smp', 'pw_on',
         'tqrec_q')     # (the strokes card's ms queue: only B is armed here, so only B's fills; L1, where A has one too)
FIELDS = ('tqrec.on', 'tqrec.n', 'tqrec.w', 'tqrec.cap', 'tqrec.f', 'tqrec.cnt', 'tqrec.end', 'tqrec_a.hdr.data_len', 'rec_card.state', 'rec_card.arm', 'rec_card.row', 'rec_card.end', 'rec_card.t0',
          'rec_trig.on', 'rec_trig.level', 'rec_trig.run', 'rec_trig.arm_n', 'rec_trig.arm_t', 'rec_trig.hold', 'rec_trig.still', 'pw.post', 'pw.frz')
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))


def has(objs, name):
    return any(n.split('#')[0] == name for n in objs)


def offsets():
    """FIELDS' offsets and tqrec_t's size, from the headers"""
    c = '#include <stddef.h>\n#include "rec_engine.h"\n#include "rec_ring.h"\n#include "rec_sample.h"\n#include "rec_pwm.h"\ntypedef pw_t T_pw; typedef tqrec_t T_tqrec; typedef tqrec_area_t T_tqrec_a; typedef rec_t T_rec_card; typedef rec_trig_t T_rec_trig;\nconst unsigned O[] = { sizeof(tqrec_t), TQREC_RING_BYTES, PW_STATE_AT' + \
        ''.join(', offsetof(T_%s, %s)' % tuple(f.split('.', 1)) for f in FIELDS) + ' };\n'
    # its scratch under ~/.cache/osf-mutate like every tool's (the hub's rule: one place, no exceptions)
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    os.makedirs(base, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=base, prefix='tqrec_cost_') as d:
        p = os.path.join(d, 'o')
        open(p + '.c', 'w').write(c)
        # the firmware's compiler: a pointer in a struct has the chip's size
        subprocess.run(['arm-none-eabi-gcc', '-mcpu=cortex-m0', '-mthumb', '-DDIAG_HOST', '-I', REPO, '-c', '-o', p + '.o', p + '.c'], check=True)
        subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', '-j', '.rodata', p + '.o', p + '.bin'], check=True)
        v = [x[0] for x in struct.iter_unpack('<I', open(p + '.bin', 'rb').read())]
    if len(v) != 3 + len(FIELDS): raise SystemExit('tqrec_cost: %d offsets, not %d' % (len(v), 3 + len(FIELDS)))
    return dict(zip(('size', 'ring', 'pw') + FIELDS, v))


REC_RING_FRAMES = 2         # rec_ring.h: enum { REC_RING_OFF, REC_RING_STROKES, REC_RING_FRAMES, REC_RING_PWM }


def arm(I, field, O, **p):
    """a card begun as an accepted ARM begins it: the image's own rec_window and rec_begin on the 16 bytes.
    Returns [(what, whether it was so)]"""
    dr, dp = (8, 20) if O.get('only') else (1, 0)      # the default ARM: the strokes card; Loop's on an ONLY image
    b = [1, 0, 0xFF, 0xFF, p.get('recipe', dr), p.get('period', dp), p.get('pre', 0), p.get('length', 250), p.get('sig', 0),
         p.get('mode', 0), p.get('level', 0) & 255, p.get('level', 0) >> 8, p.get('hold', 0), p.get('arm_t', 0), 0, 0]
    e, card = I.emu, I.addr('rec_card')
    field('rec_trig.on', 1, 0)
    for i, v in enumerate(b): field('rec_card.arm', 1, v, i)
    e.call(I.elf.sym('rec_window'), I.sp - 64, regs={0: card + O['rec_card.arm'], 1: card + O['rec_card.row']})
    met = [('the ARM %s is accepted' % p, 0 < e.r[0] <= 7936)]
    e.call(I.elf.sym('rec_begin'), I.sp - 64, regs={0: e.rd(I.addr('ui32_ms_counter'), 4)})
    return met + [('the card %s begins' % p, field('rec_card.state', 1) == (2 if b[8] else 3))]


class MathBy:
    """a Periph's write, less the MATH-block writes made in, or called from, the functions named (at the pc, or at the
    return address: XMCLib's divides; 'g*' a prefix), counted in n. A class, not a closure: the Pair comes back from its
    worker process pickled"""
    def __init__(self, I, names):
        self.p, self.w0, self.names, self.n = I.p, I.p.write, tuple(names), 0
        self.fn = sorted((v[0] & ~1, nm) for nm, v in I.elf.syms.items() if v[1] > 0 and v[0] < 0x20004000 and nm[0] != '.')
        self.at = [x[0] for x in self.fn]

    def named(self, pc):
        import bisect
        j = bisect.bisect_right(self.at, pc & ~1) - 1
        f = self.fn[j][1] if j >= 0 else ''
        return any(f.startswith(x[:-1]) if x.endswith('*') else f == x for x in self.names)

    def __call__(self, a, n, v, emu):
        self.w0(a, n, v, emu)
        if a >> 12 == ic.MATH >> 12 and (self.named(emu.r[15]) or self.named(emu.r[14])):
            self.p.log.pop()
            self.n += 1


class Pair:
    def __init__(self, a, b, O):
        self.A, self.B, self.O = ic.Img(a), ic.Img(b), O
        ic.EXEMPT_FIELDS['motor_isr'] = [(ic.irq1_max_offset(REPO), 2)]     # (here: each scenario's own process)
        self.st = [self.A.elf.sym('SysTick_Handler'), self.B.elf.sym('SysTick_Handler')]
        self.main = self.B.elf.sym('rec_poll')
        self.oa, self.ob = ic.objects(self.A), ic.objects(self.B)
        size = [s for (v, s) in [self.ob.get('tqrec#1', (0, 0))]][0]
        if size != O['size']:
            raise SystemExit('tqrec_cost: tqrec is %d B in the elf, %d B in rec_ring.h' % (size, O['size']))
        self.common = sorted(set(self.oa) & set(self.ob))
        # image 2 (A3): where B has no regulator pass (its only state, diag_regp_prev, is gone), B's page stands still and
        # A's moves: the page is B's own difference, not the recorder's (and only then)
        self.own = OWN_B + tuple(O.get('own', ())) + (('diag_regp',) if (has(self.oa, 'diag_regp_prev') and not has(self.ob, 'diag_regp_prev')) else ())
        self.mb = [None, None]
        self.self_pair = O.get('self', False)
        self.a_framed = 0               # the self-pair: ms in which the never-armed A took a frame
        self.frames = self.same_ms = self.close = 0     # B's frames; with the trigger's pass in their ms; < 5 ms apart
        self.last_frame = None
        self.dump = [] if O.get('dump') else None
        self.rf = [(I.elf.sym('rec_frame') & ~1) if 'rec_frame' in I.elf.syms else None for I in (self.A, self.B)]   # (no recorder: none)
        for I in (self.A, self.B):      # a recorder (tqrec) without rec_frame would switch the check off: refused
            if 'tqrec' in I.elf.syms and 'rec_frame' not in I.elf.syms:
                raise SystemExit('tqrec_cost: side %s has tqrec but no rec_frame symbol: the frame checks cannot run' % ('A' if I is self.A else 'B'))
        self.stray = [0, 0]             # ms in which a side entered rec_frame with its ring not FRAMES (A, B)
        self.phase = 0                  # B's frames in a ms not begun at tick_5ms 0 (the frame's ms is tick 1)
        if O.get('math_by'):
            for k, I in enumerate((self.A, self.B)):
                self.math_by(k, I, O['math_by'])
        self.ms = 0
        self.ticks = 0.0
        self.trans = 0
        self.rows = {}
        self.main_max = (0, '')
        self.diff_w = 0
        self.diff_ram = {}
        self.diff_at = {}                # name -> the byte offsets that differed
        self.st_ws = [(0, ''), (0, '')]  # A, B: SysTick's dearest pass with WS wait states a flash instruction
        self.worst = (0, '')
        self.met = []                   # (what, whether it was so): the scenarios are what they say
        for I in (self.A, self.B):
            I.p.mem[PORT0_IN] = BRAKE_BIT          # the brake off
            I.w('ui16_motor_speed_erps', 0, 2, 0)

    def math_by(self, k, I, names):
        """I's MATH-block writes from the functions named leave I's log as they are made (MathBy), counted"""
        I.p.write = self.mb[k] = MathBy(I, names)

    def field(self, f, n, v=None, i=0):
        a = self.B.addr(f.split('.')[0]) + self.O[f] + i * n
        if v is None:
            return self.B.emu.rd(a, n)
        self.B.emu.wr(a, n, v)

    def arm(self, **p):
        self.last_frame = None
        self.met += arm(self.B, self.field, self.O, **p)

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
        was = (self.field('tqrec.cnt', 4), self.field('rec_trig.run', 1), self.field('rec_trig.on', 1), self.field('rec_trig.arm_n', 2))
        tick0 = self.B.emu.rd(self.B.addr('tick_5ms'), 2)
        for k, I in enumerate((self.A, self.B)):
            on0 = I.emu.rd(I.addr('tqrec') + self.O['tqrec.on'], 1) if self.rf[k] is not None else 0
            if self.O.get('loop_due') and I.has('loop_isr'):
                LS.put_set(I, 0, 0, 0, 0, 0, 0)              # as ISR1's store: a zero set, ready (561 loop_isr due 1, 565 diag_latch FULL)
            I.emu.trace = []
            I.p.log = []
            f0 = I.emu.flash_instr
            cyc.append(I.emu.call(self.st[k], I.sp - 64, limit=400000))
            logs.append(list(I.p.log))
            if self.rf[k] is not None and self.rf[k] in I.emu.trace and on0 != REC_RING_FRAMES:
                self.stray[k] += 1
            I.emu.trace = None
            ws = cyc[-1] + WS * (I.emu.flash_instr - f0)     # the pass with every flash instruction's wait states
            if ws > self.st_ws[k][0]: self.st_ws[k] = (ws, label)
        if logs[0] != logs[1]:
            self.diff_w += 1
        for name in self.common:
            if name.split('#')[0] in self.own:
                continue
            va, sa = self.oa[name]
            vb, sb = self.ob[name]
            # (ic.ram_equal: the handlers' own durations exempt, as isr_cycles' - recipe 6 runs the real ISR0 / ISR1 here)
            x, y = self.A.emu.ram[va - 0x20000000:va - 0x20000000 + sa], self.B.emu.ram[vb - 0x20000000:vb - 0x20000000 + sb]
            if sa == sb and not ic.ram_equal(name.split('#')[0], x, y):
                self.diff_ram[name] = self.diff_ram.get(name, 0) + 1
                self.diff_at.setdefault(name, set()).update(i for i in range(sa) if x[i] != y[i])
        if self.self_pair and (self.A.emu.rd(self.A.addr('tqrec') + self.O['tqrec.cnt'], 4)
                               or self.A.emu.rd(self.A.addr('rec_card') + self.O['rec_card.state'], 1)):
            self.a_framed += 1
        d = cyc[1] - cyc[0]
        self.did = (self.field('tqrec.cnt', 4) != was[0], (self.field('rec_trig.run', 1), self.field('rec_trig.on', 1), self.field('rec_trig.arm_n', 2)) != was[1:])
        kind = label + (('; a frame' if self.did[0] else '; the pass' if self.did[1] else '; else') if 'recipe' in label else '')
        if self.did[0]:
            self.frames += 1
            self.same_ms += self.did[1]
            self.phase += tick0 != 0
            self.close += self.last_frame is not None and self.ms - self.last_frame < 5
            self.last_frame = self.ms
        if self.dump is not None:
            self.dump.append((self.ms, kind, cyc[0], cyc[1]))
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
    # the drive off in both images, so that DIAG_STANDSTILL walks its whole length (the flag, slice U's TCST, the speeds)
    def drive(on):
        for I in (P.A, P.B):
            I.w('ui8_motor_enabled', 0, 1, on)
            I.p.mem[CCU8_U_TCST] = on
    drive(0)
    P.arm(sig=13, mode=4 | 2 << 3, arm_t=2)             # (x & 0) != 0: never
    ride(P, 'WAITING standing, arming 2', 1000, 0, still=True)
    ride(P, 'WAITING 60 rpm, arming 2', 2000, 60)
    drive(0)
    # the pass a trigger fires in, with every other cost in it: a signed value != a level, armed by the standstill; in
    # each of the five 200 Hz passes of the 25 ms cycle (310 ms a turn: 10 ms on in the cycle)
    v = P.B.emu.rd(P.B.addr('lead_trim_obs') + 4, 2)
    fired = []
    for k in range(5):
        P.arm(sig=13, mode=3 | 2 << 3, arm_t=2)
        P.field('rec_trig.level', 4, v ^ 0x8000)
        ride(P, 'WAITING standing, arming 2, !=', 300, 0, still=True)
        quiet = P.field('rec_trig.on', 1) == 1
        P.field('rec_trig.level', 4, v ^ 0x8001)
        ride(P, 'WAITING standing, the trigger', 10, 0, still=True, main=False)
        fired.append(quiet and P.field('rec_trig.on', 1) == 2)
    drive(1)
    P.met.append(('the five triggers', fired == [True] * 5))
    P.arm(sig=13, mode=3, level=0x1234, hold=255)                                  # a value != the level: the pass counts the hold
    ride(P, 'WAITING 60 rpm, a hold', 1000, 60)
    P.met.append(('the hold: %d passes' % P.field('rec_trig.run', 1), P.field('rec_card.state', 1) == 2 and P.field('rec_trig.run', 1) >= 190))
    P.arm(length=250)
    ride(P, 'RECORDING standing', 1000, 0, still=True)
    ride(P, 'RECORDING 60 rpm', 6000, 60)
    ride(P, 'RECORDING 60 rpm, the brake', 1000, 60, brake_every=100)
    P.met.append(('80 records', P.field('tqrec.n', 2) == 80 * 28))
    P.field('rec_card.end', 4, 80)
    ride(P, 'PENDING 60 rpm', 200, 60)
    P.met.append(('PENDING', P.field('rec_card.state', 1) == 4))
    return P


def image_level(I):
    """the image's recorder level as it answers it (page 6 v0, rec_page6 run on the elf): 2 for 553, 3 for 557"""
    v = I.sp - 256
    I.emu.call(I.elf.sym('rec_page6'), I.sp - 64, regs={0: v, 1: 0, 2: 0})
    return I.emu.rd(v, 2)


def sampled(level, only=False):
    """{recipe: frame bytes} of the sampled recipes (source pass200) of the tree's catalogue (tools/diag/rec_catalogue.json)
    that an image of this recorder level has: 2 and 4 in catalogue 2; 5 (15 B) and 7 (14 B) from catalogue 3; 8 (30 B,
    level 3: the loop image only) from catalogue 4"""
    import rec_catalogue
    c = json.load(open(os.path.join(REPO, 'tools', 'diag', 'rec_catalogue.json')))
    return {r['id']: r['frame_bytes'] for r in c['recipes'] if r['source'] == 'pass200' and not r['retired']
            and (rec_catalogue.LEVEL_OF[r['since']] == level if only else rec_catalogue.LEVEL_OF[r['since']] <= level)}


# one ARM each of the lower levels' live recipes, as their images accept it in this tool's scenarios (strokes: the default;
# the sampled cards: frames(); PWM-RAW: pwm())
LOWER_ARMS = {1: dict(recipe=1, period=0, length=250), 6: dict(recipe=6, period=0, pre=0, length=10, sig=1, mode=1, level=200)}
for _r in (2, 4, 5, 7):
    LOWER_ARMS[_r] = dict(recipe=_r, period=1, pre=5, length=20, sig=13, mode=3, level=0x1234, hold=255)


def refused(a, b, O):
    """an ONLY image (561): every lower live recipe's ARM refused by its rec_window"""
    import rec_catalogue
    P = Pair(a, b, O)
    lv = image_level(P.B)
    c = json.load(open(os.path.join(REPO, 'tools', 'diag', 'rec_catalogue.json')))
    lower = sorted(r['id'] for r in c['recipes'] if not r['retired'] and rec_catalogue.LEVEL_OF[r['since']] < lv)
    P.met.append(('the lower live recipes %s each have an ARM here' % lower, lower and set(lower) <= set(LOWER_ARMS)))
    for r in lower:
        took = arm(P.B, P.field, O, **LOWER_ARMS[r])[0][1]
        P.met.append(('recipe %d\'s ARM refused by this image (level %d alone)' % (r, lv), not took))
    # the CONTROL: the same ARMs ACCEPTED by the lower level's image (--lower), each on a fresh image (else a refusal
    # here could be the ARM's own fault, not the level's)
    P.met.append(('the control image (--lower) given', bool(O.get('lower'))))
    for r in (lower if O.get('lower') else ()):
        L = Pair(O['lower'], O['lower'], O)
        took = arm(L.B, L.field, O, **LOWER_ARMS[r])[0][1]
        P.met.append(('CONTROL: recipe %d\'s ARM accepted by %s' % (r, os.path.basename(O['lower'])), took))
    P.refused = lower
    return P


def frames(a, b, O):
    """the sampled cards: the trigger's passes and the frames, never in one ms"""
    P = Pair(a, b, O)
    lv = image_level(P.B)
    rs = sampled(lv, O.get('only'))
    P.met.append(('the sampled recipes of level %d: %s' % (lv, sorted(rs)), (rs == {8: 30}) if O.get('only') else (lv >= 2 and {2, 4} <= set(rs))))
    for recipe, fb in sorted(rs.items()):
        # a hold that runs (255 passes: the pass counts in every one of them) while the frames are sampled; then the trigger.
        # The window (pre 0.5 s + length) must fit the ring: 2 s for frames up to 13 B, 0.8 s for recipe 8's 30 B (L1)
        ln = min(20, O['ring'] // (20 * fb) - 5)
        P.arm(recipe=recipe, period=1, pre=5, length=ln, sig=13, mode=3, level=0x1234, hold=255)
        both = framed = passed = 0
        for i in range(1300):
            ride(P, 'WAITING, recipe %d' % recipe, 1, 60, main=False)
            both += all(P.did); framed += P.did[0]; passed += P.did[1]
        P.met.append(('recipe %d: the trigger\'s pass and a frame in one ms: %d ms' % (recipe, both), not both))
        P.met.append(('recipe %d: %d frames, %d passes' % (recipe, framed, passed), framed == 260 and passed >= 255))
        ride(P, 'the trigger\'s poll, recipe %d' % recipe, 1, 60)
        P.met.append(('recipe %d: triggered' % recipe, P.field('rec_card.state', 1) == 3))
        P.field('rec_card.t0', 4, P.B.emu.rd(P.B.addr('ui32_ms_counter'), 4))
        ride(P, 'RECORDING, recipe %d' % recipe, 3000, 60)
        P.met.append(('recipe %d: PENDING, %d B' % (recipe, P.field('tqrec.n', 2)), P.field('rec_card.state', 1) == 4 and P.field('rec_card.end', 4) in (20 * ln, 20 * ln + 1) and P.field('tqrec.n', 2) == fb * P.field('rec_card.end', 4)))     # (the hold began at the first pass: all before it, and ln x 0.1 s)
        # every phase of the 5 ms, a ring gone round its end: a frame a 5 ms, no window's end
        P.arm(recipe=recipe, period=1, length=min(30, O['ring'] * 10 // (200 * fb)))     # the longest window the ring holds, at most 3 s
        P.field('tqrec.end', 4, 0xFFFFFFFF)
        ride(P, 'RECORDING, recipe %d, round the ring' % recipe, 3500, 60, main=False)
        P.met.append(('recipe %d: round the ring (%d frames, %d B)' % (recipe, P.field('tqrec.cnt', 4), P.field('tqrec.n', 2)), P.field('tqrec.cnt', 4) == 700 and P.field('tqrec.n', 2) == (O['ring'] // fb) * fb))
        at = 0
        for t in range(2700):                           # pedalling backward: a reverse code in every frame's ms, past the ring's end
            if (t - at) % 5 == 0:
                for I in (P.A, P.B): I.w('ui32_cadence_last_ticks', 16, 4, int(P.ticks + PWM_HZ / 1000.0))
            P.one('RECORDING backward, recipe %d, round the ring' % recipe, P.wave(t), False, False, False, main=False)
            if P.did[0]: at = t
        P.met.append(('recipe %d: backward, round the ring again (%d frames)' % (recipe, P.field('tqrec.cnt', 4)), P.field('tqrec.cnt', 4) == 1240))
        P.field('tqrec.on', 1, 0)                       # the ring off with room in it, as a stopped card may leave it: no frame
        ride(P, 'OFF after recipe %d' % recipe, 20, 60, main=False)
        P.met.append(('recipe %d: no frame with the ring off' % recipe, P.field('tqrec.cnt', 4) == 1240))
    return P


def pwm(a, b, O):
    """image 3, recipe 6 (PWM-RAW): WAITING (the trigger armed after 14 ms by the main loop), the fire's pass, RECORDING
    with the second arming and fire, PENDING. Between the ms the REAL ISR0 and ISR1 of both images run 19 or 20 times as
    the PWM would (isr_cycles' peripherals; the writer is inlined in B's ISR0): their cycles are ISR0's, not SysTick's,
    printed apart as B - A per ISR0 with the ring running (the writer's whole cost in the handler)"""
    P = Pair(a, b, O)
    P.pw, P.pw_off = (0, 0), (-10 ** 9, 0)
    if not has(P.ob, 'pw_on'):
        return P
    I, e = P.B, P.B.emu
    st = I.addr('tqrec_ring') + O['pw']
    P.pw_calls = 0
    P.isr, P.isr1 = {}, (-10 ** 9, 0)      # (ring on, handler, A / B) -> the most cycles; ISR1's B - A, the worst

    def pwm_ms():
        n = int(P.ticks + PWM_HZ / 1000.0) - int(P.ticks)
        for k in range(n):
            on = e.rd(I.addr('pw_on'), 1)
            t_us = (P.ms * 1000.0) + k * 1e6 / PWM_HZ
            c = [J.run(0, t_us)[0] for J in (P.A, P.B)]
            c1 = [J.run(1, t_us)[0] for J in (P.A, P.B)]
            for i in range(2):              # each handler's own cycles, A and B, ring on / off (the budget, item 1)
                for h, x in ((0, c[i]), (1, c1[i])):
                    P.isr[(on, h, i)] = max(P.isr.get((on, h, i), 0), x)
            P.isr1 = max(P.isr1, (c1[1] - c1[0], on))
            if on:
                P.pw = max(P.pw, (c[1] - c[0], P.ms))
                P.pw_calls += 1
            else:
                P.pw_off = max(P.pw_off, (c[1] - c[0], P.ms))
    for J in (P.A, P.B):
        J.w('ui16_motor_speed_erps', 0, 2, 100)
    P.arm(recipe=6, period=0, pre=0, length=10, sig=1, mode=1, level=200)
    P.met.append(('recipe 6: the ring runs', e.rd(I.addr('pw_on'), 1) == 1))
    for t in range(40):                             # WAITING: the trigger is armed after 14 ms (rec_poll)
        pwm_ms(); ride(P, 'WAITING, recipe 6', 1, 60)
    P.met.append(('recipe 6: the trigger armed after 14 ms', P.field('rec_trig.on', 1) == 1))
    for J in (P.A, P.B):
        J.w('ui16_motor_speed_erps', 0, 2, 300)
    fired = 0
    for t in range(200):                            # the fire's pass, RECORDING, the second arming and fire, PENDING
        pwm_ms(); ride(P, 'RECORDING, recipe 6', 1, 60)
        fired += e.rd(st + O['pw.post'], 2) == 127
    P.met.append(('recipe 6: two windows, PENDING (state %d, %d freezes, %d B)' % (P.field('rec_card.state', 1), e.rd(st + O['pw.frz'], 1), P.field('tqrec_a.hdr.data_len', 2)),
                  P.field('rec_card.state', 1) == 4 and e.rd(st + O['pw.frz'], 1) == 2 and P.field('tqrec_a.hdr.data_len', 2) == 4160))
    P.met.append(('recipe 6: %d fires seen in their pass' % fired, fired == 2))
    P.met.append(('recipe 6: the ring stopped (%d ISR0 records)' % P.pw_calls, e.rd(I.addr('pw_on'), 1) == 0 and P.pw_calls > 1000))
    # standing until the Save begins: its first pass turns the two windows (pw_turn) - at a standstill, apart from the
    # passes while riding (the hub 2026-12-12 05:19); the scenario ends as SAVING begins (its page operations are c5_fw's)
    ride_max, P.main_max = P.main_max, (0, '')
    for t in range(3000):
        ride(P, 'PENDING standing, recipe 6: the Save\'s first pass (the turn)', 1, 0, still=True)
        if P.field('rec_card.state', 1) != 4: break
    P.save_max, P.main_max = P.main_max, ride_max
    P.met.append(('recipe 6: the Save begins standing (state %d after %d ms)' % (P.field('rec_card.state', 1), t + 1), P.field('rec_card.state', 1) == 5))
    return P


# the signals of each kind: 16 bits, 16 signed, 8 bits, the standstill (computed)
KINDS = ((1, 'u16'), (13, 's16'), (8, 'u8'), (19, 'standstill'))


def passes(a, b, O):
    """rec_pass alone, over everything an ARM may ask for; then the dearest one in SysTick"""
    P = Pair(a, b, O)
    I, e = P.B, P.B.emu
    pas = I.elf.sym('rec_pass')
    for J in (P.A, P.B):                                # (the standstill's longest walk)
        J.w('ui8_motor_enabled', 0, 1, 0)
        J.p.mem[CCU8_U_TCST] = 0
    P.combos, dear = 0, (0, None)
    for arming in (0, 1, 2):
        for hold in ((0,) if arming == 2 else (0, 9)):
            for sig, _ in KINDS:
                for cmp_ in (1, 2, 3, 4):
                    P.arm(sig=sig, mode=cmp_ | arming << 3, hold=hold, arm_t=2)
                    P.combos += 1
                    for left in (0, 1, 7):
                        for run in ((0, 1, hold) if hold else (0,)):
                            for still in (0, 1):
                                for level in (0, 1, 2, 0x7FFF, 0x8000, 0x8001, 0xFFFF):
                                    I.w('ui16_wheel_speed_x10', 0, 2, 0 if still else 5)
                                    P.field('rec_trig.on', 1, 1)
                                    P.field('rec_trig.arm_n', 2, left)
                                    P.field('rec_trig.run', 1, run)
                                    P.field('rec_trig.level', 4, level)
                                    c = e.call(pas, I.sp - 64)
                                    if c > dear[0]: dear = (c, (sig, cmp_, arming, hold, left, run, still, level, P.field('rec_trig.on', 1)))
    P.dear = dear
    # ... as each of the five passes of 25 ms finds it, its state put there before every ms
    sig, cmp_, arming, hold, left, run, still, level, _ = dear[1]
    P.arm(sig=sig, mode=cmp_ | arming << 3, hold=hold, arm_t=2)
    ran = 0
    for ms in range(200):
        for J in (P.A, P.B): J.w('ui16_wheel_speed_x10', 0, 2, 0 if still else 5)
        P.field('rec_trig.on', 1, 1)
        P.field('rec_trig.arm_n', 2, left)
        P.field('rec_trig.run', 1, run)
        P.field('rec_trig.level', 4, level)
        P.field('rec_trig.arm_t', 2, 40)
        ride(P, 'the dearest pass', 1, 60, main=False)
        ran += P.did[1]
    P.met.append(('the dearest pass ran %d times' % ran, ran >= 35 or dear[1][8] == 1))
    P.met.append(('%d forms of a trigger' % P.combos, P.combos == 80))
    return P


def main(argv):
    bound, extra = BOUND, {}
    if len(argv) >= 2 and (len(argv) == 2 or argv[2].startswith('--')):
        argv = argv[:2] + argv[1:]          # the self-pair: B is A's own elf
        extra['self'] = True
    try:
        rest = argv[3:]
        while rest:
            k = rest.pop(0)
            if k == '--bound':
                v = rest.pop(0)
                bound = None if v == 'none' else int(v)
            elif k == '--own':
                extra['own'] = [x for x in rest.pop(0).split(',') if x]
            elif k == '--loop-due':
                extra['loop_due'] = True
            elif k == '--lower':
                extra['lower'] = rest.pop(0)
            elif k == '--allow':
                row, n = rest.pop(0).rsplit('=', 1)
                extra.setdefault('allow', {})[row] = int(n)
            elif k == '--dump':
                extra['dump'] = rest.pop(0)
            elif k == '--math-by':
                extra['math_by'] = [x for x in rest.pop(0).split(',') if x]
            else:
                raise ValueError(k)
    except (IndexError, ValueError):
        print(__doc__)
        return 2
    if len(argv) < 3:
        print(__doc__)
        return 2
    O = offsets()
    O.update(extra)
    import rec_catalogue
    O['only'] = image_level(ic.Img(argv[2])) in rec_catalogue.ONLY
    from concurrent.futures import ProcessPoolExecutor
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    import runbudget
    with ProcessPoolExecutor(runbudget.jobs(2)) as ex:
        fns = (refused, frames, passes) if O['only'] else (strokes, frames, passes, pwm)
        got = [f.result() for f in [ex.submit(fn, argv[1], argv[2], O) for fn in fns]]
    print('tqrec_cost: A %s' % os.path.basename(argv[1]))
    print('            B %s' % os.path.basename(argv[2]))
    print('  SysTick_Handler, cycles a ms                     n   A mean  A max   B mean  B max   B-A min  B-A max')
    worst, wbad, rbad, mm = (0, ''), 0, {}, (0, '')
    rest_worst, allowed = (0, ''), {}
    for P in got:
        for k, r in P.rows.items():
            print('    %-46s %5d   %6.0f %5d   %6.0f %5d   %6d %7d' % (k, r[0], r[1] / r[0], r[2], r[3] / r[0], r[4], r[5], r[6]))
        worst = max(worst, P.worst)
        for kind, r in P.rows.items():
            if kind not in extra.get('allow', {}):
                rest_worst = max(rest_worst, (r[6], kind))
            else:
                allowed[kind] = max(allowed.get(kind, -10 ** 9), r[6])
        wbad += P.diff_w
        for n, c in P.diff_ram.items():
            rbad[n] = rbad.get(n, 0) + c
        mm = max(mm, P.main_max)
    print('  the worst ms: B - A = %d cycles = %.2f us (%s); %s' % (worst[0], worst[0] / 32.0, worst[1], 'bound %d' % bound if bound is not None else 'not bounded (--bound none)'))
    print('  the main loop\'s rec_poll (the queue formatted): at most %d cycles = %.1f us a pass (%s)'
          % (mm[0], mm[0] / 32.0, mm[1]))
    sv = [P.save_max for P in got if hasattr(P, 'save_max')]
    if sv:
        print('                     standing, the PWM-RAW Save\'s first pass (the turn): at most %d cycles = %.1f us' % (sv[0][0], sv[0][0] / 32.0))
    print('  peripheral writes: %s%s' % ('the same in every ms (value and order)' if not wbad else '%d ms DIFFER' % wbad,
                                       '' if not extra.get('math_by') else ' but the MATH writes of %s (left out: A %d, B %d)'
                                       % (', '.join(extra['math_by']), sum(P.mb[0].n for P in got), sum(P.mb[1].n for P in got))))
    if extra.get('own'):
        print('  named as B\'s own (--own): %s' % ', '.join(extra['own']))
    at = {}
    for P in got:
        for n, o in P.diff_at.items():
            at.setdefault(n, set()).update(o)
    print('  RAM variables in both that ever differed after a ms: %s' % (', '.join('%s (%d; bytes %s)' % (x[0], x[1], sorted(at.get(x[0], ()))[:8]) for x in sorted(rbad.items())) or 'none'))
    pw = ([P for P in got if hasattr(P, 'pw')] or [None])[0]
    if O['only']:
        print('  recipes refused by this image (it holds level %d alone): %s' % (image_level(got[1].B), got[0].refused))
    sw = [max((P.st_ws[k] for P in got), key=lambda x: x[0]) for k in (0, 1)]
    print('  SysTick\'s dearest pass with %d wait states a flash instruction (an upper bound): A %d cycles = %.0f us (%s), B %d = %.0f us (%s)'
          % (WS, sw[0][0], sw[0][0] / 32.0, sw[0][1], sw[1][0], sw[1][0] / 32.0, sw[1][1]))
    if pw and pw.pw[0]:
        print('  recipe 6: ISR0 with the ring running, B - A: at most %d cycles = %.2f us a PWM cycle (ms %d; the writer in RAM, as ISR0)' % (pw.pw[0], pw.pw[0] / 32.0, pw.pw[1]))
        print('            the same with the ring off (PENDING): at most %d cycles' % pw.pw_off[0])
        print('            ISR1, B - A: at most %d cycles (%s)' % (pw.isr1[0], 'the ring on' if pw.isr1[1] else 'the ring off'))
        for on in (1, 0):
            print('            the most cycles, ring %-3s: ISR0 A %d, B %d; ISR1 A %d, B %d (no preemption, no wait state)'
                  % (('on', 'off')[1 - on], pw.isr.get((on, 0, 0), 0), pw.isr.get((on, 0, 1), 0), pw.isr.get((on, 1, 0), 0), pw.isr.get((on, 1, 1), 0)))
    d = [P for P in got if hasattr(P, 'dear')][0]
    print('  the trigger\'s pass alone: at most %d cycles over %d forms (signal, comparison, arming, hold, arm_n, run, still, level, on after: %s)' % (d.dear[0], d.combos, d.dear[1]))
    if extra.get('self'):
        af = sum(P.a_framed for P in got)
        print('  the self-pair: the never-armed A %s' % ('took no frame and left its card idle in every ms' if not af
                                                         else 'took a frame or its card was not idle in %d ms  <- FAIL' % af))
        if af:
            P0 = got[0]
            P0.met.append(('the never-armed A took no frame', False))
    F = got[1]          # frames(): the sampled cards (the contract: the trigger and a frame never share a ms; 200 Hz)
    print('  the sampled frames: %d, %d in a ms with the trigger\'s pass, %d not at tick_5ms 1, %d less than 5 ms after '
          'the one before%s' % (F.frames, F.same_ms, F.phase, F.close, '' if F.frames and not (F.same_ms or F.phase or F.close) else '  <- FAIL'))
    F.met.append(('the sampled frames alone in their ms, at tick 1, 5 ms apart', F.frames > 0 and not (F.same_ms or F.phase or F.close)))
    st = [sum(P.stray[k] for P in got) for k in (0, 1)]
    print('  rec_frame entered with the ring not FRAMES: A in %d ms, B in %d%s' % (st[0], st[1], '' if not any(st) else '  <- FAIL'))
    F.met.append(('rec_frame only with a frames card', not any(st)))
    if extra.get('dump'):
        with open(extra['dump'], 'w') as f:
            json.dump({n: P.dump for n, P in zip(('refused' if O['only'] else 'strokes', 'frames', 'passes', 'pwm'), got)}, f)
    no = [w for P in got for w, was in P.met if not was]
    met = not no
    for w in no: print('FAIL: not so: ' + w)
    if pw and pw.pw[0] > IRQ0_BOUND:
        print('FAIL: recipe 6 adds %d cycles to an ISR0, bound %d (+4.5 us)' % (pw.pw[0], IRQ0_BOUND))
    allow = extra.get('allow', {})
    for kind, n in sorted(allow.items()):
        print('  allowed (--allow): %s: B - A at most %s cycles, allowed %d%s' % (
            kind, allowed.get(kind, 'NONE: the row never ran'), n, '' if kind in allowed and allowed[kind] <= n else '  <- FAIL'))
    if allow:
        print('  every other row: B - A at most %d cycles (%s); bound %s' % (rest_worst[0], rest_worst[1], bound))
        worst = rest_worst
    allow_ok = all(kind in allowed and allowed[kind] <= n for kind, n in allow.items())
    ok = met and allow_ok and (bound is None or worst[0] <= bound) and not wbad and not rbad and (not pw or pw.pw[0] <= IRQ0_BOUND)
    print('tqrec_cost: %s' % (('OK - B adds at most %d cycles to a ms (%s) and changes nothing else%s'
                               % (worst[0], 'bound %d' % bound if bound is not None else 'not bounded',
                                  ' but what is named as its own' if extra else '')) if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
