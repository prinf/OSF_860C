#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""hall_test.py - the hall counters (hall_count.h) on built images: ISR0 and hall_count_tick as the chip runs them, hall events
of every kind at their real times, against the counts worked out HERE a second time.

  kinds     forward, backward, a skip, 0 and 7, a repeat, too fast; the drive off and on, with and without a target, the
            regulator acting or not; a start between them: each kind in each state, and the cure's rules 1, 2 and 4
  alone     hall_count_tick writes the counters and nothing else; while a save writes the record it writes nothing
  wired     SysTick calls it; decode.py's words
  drives    ISR0 and ISR1 as in the base, an image without the counters: every peripheral write, every RAM variable, with 0
            and 7, steps back, repeats and starts among the events
  full      a count stays at 65,535
  storm     more events than the queue holds: "lost" says so, and what is counted is not more than what came
  cost      ISR0's and the tick's cycles, the dearest (printed)

usage: hall_test.py ELF... --base ELF       exit 1 on any failure
"""
import collections
import math
import os
import random
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decode                       # noqa: E402
import isr_cycles                   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REC = 384                           # diag_ride_t: hall
OFF, NO_ASSIST, ASSIST, REGULATOR = range(4)
REPEAT, BACKWARD, OTHER, FAST = range(4)
FORWARD = [1, 3, 2, 6, 4, 5]        # the rotor's six patterns
K = 2791667                         # a quarter of a sector, us x the PLL's speed


def field(path, struct, name):
    """the byte offset that the layout comment of a struct's field gives"""
    import re
    m = re.search(r'\b%s;\s*//\s*(\d+):' % name, open(os.path.join(HERE, '..', '..', path)).read().split('} %s;' % struct)[0].split('typedef struct')[-1])
    if not m: raise SystemExit('hall_test: no offset of %s in %s' % (name, struct))
    return int(m.group(1))


class Chip:
    def __init__(self, path):
        self.I = isr_cycles.Img(path)
        self.t = 7.0
        self.state = field('foc_act.h', 'foc_act_t', 'state')
        self.ram = dict(isr_cycles.objects(self.I))
        self.dear = collections.Counter()
        I = self.I
        for name, n, v in (('hall_calib_state', 1, 5), ('ui16_g_duty_cycle', 2, 20 << 8)): I.w(name, 0, n, v)

    def call(self, name):
        I = self.I
        I.p.log, I.p.t0_us, I.p.c0 = [], self.t, I.emu.cycles
        c = I.emu.call(I.elf.sym(name), I.sp - 64, limit=20000)
        self.dear[name] = max(self.dear[name], c)
        return I.emu.r[0]

    def isr0(self, pattern=None, start=False):
        I = self.I
        if start: I.w('motor_just_starting', 0, 1, 1)
        if pattern is not None:
            I.w('hall_irq_sample', 0, 4, int(self.t) & 0xFFFF | pattern << 16 | 0xA5000000)
            I.w('hall_event_pending', 0, 1, 1)
        self.t += isr_cycles.T_PWM
        self.call('CCU80_0_IRQHandler')

    def drive(self, on, target, regulator):
        self.I.w('ui8_motor_enabled', 0, 1, on)
        self.I.w('ui8_controller_adc_battery_current_target', 0, 1, target)
        self.I.w('foc_act', self.state, 1, 2 if regulator else 1)

    def counts(self):
        r = lambda o: self.I.r('diag_ride', REC + o, 2)
        return dict(kind=[[r(48 + 8 * s + 2 * k) for k in range(4)] for s in range(4)], cure=[[r(8 + 4 * u + 2 * a) for a in range(2)] for u in range(3)],
                    resync=r(20), late=[[r(26 + 10 * a + 2 * q) for q in range(5)] for a in range(2)], lost=r(24))

    def memory(self): return {n: bytes(self.I.emu.ram[a - 0x20000000:a - 0x20000000 + s]) for n, (a, s) in self.ram.items()}


class Count:
    """the rule a second time: what the record must hold"""
    def __init__(self):
        self.kind = [[0] * 4 for _ in range(4)]
        self.cure = [[0, 0] for _ in range(3)]
        self.late = [[0] * 5 for _ in range(2)]
        self.resync = 0
        self.last, self.held, self.mine = None, None, (0, 0)    # ISR0's last (pattern, time); the cure's held event and last one
        self.before = 0             # the pattern ISR0 compares with; None in self.last: the one before is no time mark

    def start(self, pattern):
        self.before, self.last, self.held, self.mine = pattern, None, None, (pattern, self.mine[1])
        self.isr = (pattern, self.isr_time())

    def isr_time(self): return self.isr[1] if hasattr(self, 'isr') else 0

    def late_hold(self, now, v, assist):
        if self.held and not (v and ((now - self.held[1]) & 0xFFFF) * v < K):
            self.cure[2][assist] += 1
            self.mine, self.held = self.held, None

    def event(self, pattern, us, state, v, assist):
        us &= 0xFFFF
        nxt = dict(zip(FORWARD, FORWARD[1:] + FORWARD[:1])); nxt.update({0: 3, 7: 1})
        before, at = self.isr
        dt = (us - at) & 0xFFFF
        if pattern == before: self.kind[state][REPEAT] += 1
        elif self.last is not None:
            if pattern != nxt[before]: self.kind[state][BACKWARD if pattern in FORWARD and nxt[pattern] == before else OTHER] += 1
            elif v and dt < 416: self.kind[state][FAST] += 1
        else: v = 0
        self.late_hold(us, v, assist)
        if not v:
            self.held = None
            self.mine = self.isr if pattern == before else (pattern, us)
        elif pattern == self.mine[0]: self.held = None
        elif pattern != nxt[self.mine[0]]: self.cure[0][assist] += 1; self.held = (pattern, us)
        elif self.last is not None and ((us - self.mine[1]) & 0xFFFF) * v < K: self.cure[1][assist] += 1; self.held = (pattern, us)
        else:
            if before != self.mine[0]: self.resync += 1; self.late[assist][4] += 1
            elif at != self.mine[1]:
                self.resync += 1
                self.late[assist][min(3, 4 * ((at - self.mine[1]) & 0xFFFF) // max(1, (us - self.mine[1]) & 0xFFFF))] += 1
            self.held, self.mine = None, (pattern, us)
        if pattern != before: self.isr, self.last = (pattern, us), us
        return v


def kinds(path, seed, cycles):
    """cycles PWM cycles; a tick every 19th"""
    C, R, g, bad = Chip(path), Count(), random.Random(seed), []
    I = C.I
    R.isr = (0, 0)
    speed, next_front, queue, v, on, target, reg, mode, soon = 60.0, 100.0, [], 0, 0, 0, 0, 1, False
    pattern = FORWARD[0]
    turn = 0
    for k in range(cycles):
        if k % 1900 == turn:        # about every 0.1 s, anywhere in a ms, another state, speed and way of turning
            turn = g.randrange(1900)
            was = on
            on, target, reg = g.choice(((0, 0, 0), (1, 0, 0), (1, 80, 0), (1, 80, 1)))
            speed, mode = g.choice((12, 60, 150, 390)), g.choice((1, 1, 1, 1, -1))
            if mode < 0: speed = 12.0
            C.drive(on, target, reg)
            if on and not was or k == 0:
                C.isr0(start=True)
                queue.append(('start', 0, 0))
        now = C.t
        if now >= next_front:
            what = 'bounce' if soon else g.choice(('go',) * 12 + ('skip', 'none', 'bounce', 'repeat', 'early', 'nudge', 'soon'))
            soon = what == 'soon'
            step = 1e6 / (6 * speed)
            p = pattern
            i = FORWARD.index(pattern)
            hold = step
            if what == 'go': p = pattern = FORWARD[(i + mode) % 6]
            elif what == 'skip': p = pattern = FORWARD[(i + 2) % 6]
            elif what == 'none': p = g.choice((0, 7))
            elif what == 'bounce': p = FORWARD[(i - mode) % 6]; hold = 60 + g.random() * step * 0.8     # (the next one is the return)
            elif what == 'early': p = pattern = FORWARD[(i + 1) % 6]
            elif what in ('nudge', 'soon'): hold = step * 0.1; p = pattern = FORWARD[(i + 1) % 6]
            if what == 'bounce': pattern = p
            next_front = now + max(60.0, hold)
            C.isr0(p)
            queue.append((p, int(now) & 0xFFFF, on))
        else:
            C.isr0()
        if k % 19 == 18:
            take, queue = queue[:4], queue[4:]
            C.call('pll_hall_cure_velocity')
            new = I.emu.r[0]
            if g.random() < 0.03: I.w('hall_count', 0, 4, 0); v = 0       # the PLL has just lost the speed
            before = C.memory() if k % (19 * 40) == 18 else None
            C.call('hall_count_tick')
            if not take: R.late_hold(int(C.t + (16 + I.p.timer_reads[-1]) / 32) & 0xFFFF, v, int(target > 0))      # (the timer as the tick read it)
            if before:
                after = C.memory()
                for n in before:
                    if before[n] != after[n]:
                        ok = n.startswith('hall_count#') or (n.startswith('diag_ride#') and before[n][:REC] == after[n][:REC] and before[n][REC + 80:] == after[n][REC + 80:])
                        if not ok: bad.append('hall_count_tick wrote %s' % n)
            state = (REGULATOR if reg else ASSIST) if target else NO_ASSIST
            for p, us, drive in take:
                if p == 'start': R.start(START)
                else: v = R.event(p, us, state if drive else OFF, v, int(target > 0))
            v = new
            got, want = C.counts(), dict(kind=R.kind, cure=R.cure, resync=R.resync, late=R.late, lost=0)
            if got != want:
                bad.append('seed %d, ms %d: %s' % (seed, k // 19, ', '.join('%s %s, not %s' % (n, got[n], want[n]) for n in got if got[n] != want[n])))
                break
    return bad, C, R


def drives(path, base):
    """the two PWM interrupts of the image and of the base, side by side"""
    A, B, bad = Chip(base), Chip(path), []
    if 'hall_count' in A.I.elf.syms: return ['%s: the base has the counters itself' % os.path.basename(base)]
    both = sorted(n for n in A.ram if n in B.ram and A.ram[n][1] == B.ram[n][1])
    if set(A.ram) & set(B.ram) - set(both) - {'diag_sv#1'}: bad.append('the drive: of another size: %s' % (set(A.ram) & set(B.ram) - set(both)))
    g = random.Random(5)
    place, front, met = 0, 100.0, collections.Counter()
    for k in range(9000):
        now, p, start, what = A.t, None, k == 0, ''
        if k % 1500 == 0:
            speed, state = (60, 150, 390)[k // 1500 % 3], g.choice(((1, 0, 0), (1, 80, 0), (1, 80, 1)))
            for C in (A, B): C.drive(*state)
        if now >= front:
            what = g.choice(('go',) * 8 + ('zero', 'seven', 'back', 'repeat', 'skip', 'start'))
            met[what] += 1
            if what != 'repeat': place = (place + dict(back=-1, skip=2).get(what, 1)) % 6
            p, start = dict(zero=0, seven=7).get(what, FORWARD[place]), what == 'start'
            front = now + 1e6 / (6 * speed)
        th = 2 * math.pi * k / 127
        logs = []
        for C in (A, B):
            C.I.p.adc = tuple(int(2048 + 400 * math.cos(th - c * 2.094)) for c in range(3))
            if k % 95 == 0: C.I.w('motor_isr', 1, 1, 64)       # (the averaging window: m_id_iq_counter)
            C.isr0(p, start)
            logs.append(C.I.p.log)
            C.call('CCU80_1_IRQHandler')
            logs.append(C.I.p.log)
        if logs[:2] != logs[2:]: return ['the drive: cycle %d, %s: other outputs than the base' % (k, what)]
        if what or k % 50 == 0:
            a, b = A.memory(), B.memory()
            n = [n for n in both if not n.startswith('irq0_max#') and not isr_cycles.ram_equal(n.split('#')[0], a[n], b[n])]
            if n: return ['the drive: cycle %d, %s: not as in the base: %s' % (k, what, ', '.join(n))]
    if min(met[x] for x in ('zero', 'seven', 'back', 'repeat', 'skip', 'start')) < 3: bad.append('the drive: events left out: %s' % met)
    return bad


def full(path):
    """every count at 65,534: two more and it stays at 65,535"""
    C, bad = Chip(path), []
    C.isr0(start=True); C.call('hall_count_tick')
    for p in FORWARD:
        C.t += 3000; C.isr0(p); C.call('hall_count_tick')
    for o in range(48, 80, 2): C.I.w('diag_ride', REC + o, 2, 0xFFFE)
    for state, st in (((0, 0, 0), OFF), ((1, 0, 0), NO_ASSIST), ((1, 80, 0), ASSIST), ((1, 80, 1), REGULATOR)):
        C.drive(*state)
        for p in (5, 5, 5, 4, 5, 4, 5, 4, 2, 5, 2, 5):         # repeats, steps back (and forward), others
            C.t += 3000; C.isr0(p); C.call('hall_count_tick')
        got = C.counts()['kind'][st]
        if got != [0xFFFF] * 3 + [0xFFFE]: bad.append('state %d, from 65,534 each: %s' % (st, got))
    return bad


START = 0


def start_pattern(path):
    """what read_hall_pattern reads in the emulator: the pattern a start begins from"""
    C = Chip(path)
    C.isr0(start=True)
    return C.I.r(next(n for n in C.I.elf.syms if n.startswith('ui8_prev_hall_pattern.')), 0, 1)     # (ISR0's own, not the word it queued)


def storm(path):
    C, bad = Chip(path), []
    C.drive(1, 80, 0)
    C.isr0(start=True); C.call('hall_count_tick')
    for k in range(40): C.isr0(g_storm(k))
    for k in range(30): C.call('hall_count_tick')
    c = C.counts()
    if c['lost'] != 1: bad.append('40 events in 2 ms: "lost" is %d' % c['lost'])
    if not 0 < sum(map(sum, c['kind'])) <= 16: bad.append('40 events in 2 ms, room for 16: %d counted' % sum(map(sum, c['kind'])))
    C = Chip(path)                  # 16 in one ms: room for all
    C.isr0(start=True); C.call('hall_count_tick')
    for k in range(16): C.isr0(g_storm(k))
    for k in range(5): C.call('hall_count_tick')
    c = C.counts()
    if c['lost']: bad.append('16 events in one ms: "lost"')
    if sum(map(sum, c['kind'])) < 15: bad.append('16 events in one ms: %s counted' % c['kind'])
    return bad


def g_storm(k): return (1, 2, 1, 4)[k % 4]


def saving(path):
    """while a save writes the record (phase 1) nothing counts; it goes on after it"""
    C, bad = Chip(path), []
    C.isr0(start=True); C.call('hall_count_tick')
    for phase in (1, 0):
        C.I.w('diag_sv', PHASE, 1, phase)
        for k in range(8): C.isr0(g_storm(k))
        a = C.memory()
        for k in range(4): C.call('hall_count_tick')
        b = C.memory()
        if phase and a != b: bad.append('a save runs: hall_count_tick wrote %s' % [n for n in a if a[n] != b[n]])
        if not phase and not sum(map(sum, C.counts()['kind'])): bad.append('after the save nothing counts')
    return bad


def wired(path):
    """SysTick calls the tick; decode.py reads the record; the drive's own count is as before"""
    C, bad = Chip(path), []
    I = C.I
    I.p.mem[0x40040024] = 0xFFFFFFFF    # (port 0's inputs: the brake lever is not pulled)
    C.drive(0, 0, 0)
    C.isr0(start=True); I.emu.call(I.elf.sym('SysTick_Handler'), I.sp - 64, limit=400000)
    for p in (1, 3, 2, 3, 1, 5, 5, 2):  # three steps backward, a repeat, another error
        C.t += 3000; C.isr0(p); I.emu.call(I.elf.sym('SysTick_Handler'), I.sp - 64, limit=400000)
    c = C.counts()['kind']
    if c != [[1, 3, 1, 0], [0] * 4, [0] * 4, [0] * 4]: bad.append('through SysTick: counted %s' % c)
    if I.r('hall_pattern_error_counter', 0, 2) != 5: bad.append("the drive's own count is %d, not 5" % I.r('hall_pattern_error_counter', 0, 2))
    at = I.addr('diag_ride') - 0x20000000
    for too_fast, errors, word in ((0, 2, ' (no error)'), (1, 5, '')):      # (a false signal at speed: nothing is taken out)
        I.w('diag_ride', REC + 48 + 2 * FAST, 2, too_fast)
        words = decode.hall_words(bytes(I.emu.ram[at:at + 768]), 5)
        for line in ("  hall_errors = %d" % errors, "  hall, the drive off:                           1 repeats, 3 backward%s, 1 other, %d too fast" % (word, too_fast)):
            if line not in words: bad.append('decode.py: no "%s" in %s' % (line, words))
        if any('told apart' in x for x in words) != bool(too_fast): bad.append('decode.py: %s' % words)
    if set(decode.HALL_IDS) != {529, 533, 537}: bad.append("decode.py's HALL_IDS: %s" % (decode.HALL_IDS,))
    return bad


PHASE = 0


def main():
    global START, PHASE
    if len(sys.argv) < 4 or sys.argv[-2] != '--base': sys.exit(__doc__)
    bad, base = [], sys.argv[-1]
    isr_cycles.EXEMPT_FIELDS['motor_isr'] = [(isr_cycles.irq1_max_offset(os.path.join(HERE, '..', '..')), 2)]
    for path in sys.argv[1:-2]:
        name = os.path.basename(path)
        I = isr_cycles.Img(path)
        if not {'hall_count', 'hall_count_tick'} <= set(I.elf.syms):
            bad.append('%s: no hall counters, or nothing calls them' % name)
            continue
        # the phase's place: the byte of diag_sv the tick reads first
        reads = []
        rd = I.emu.rd
        a, s = isr_cycles.objects(I)['diag_sv#1']
        I.emu.rd = lambda x, n: (reads.append(x - a) if a <= x < a + s else None, rd(x, n))[1]
        I.emu.call(I.elf.sym('hall_count_tick'), I.sp - 64, limit=20000)
        if len(reads) != 1:
            bad.append('%s: hall_count_tick reads %s of diag_sv' % (name, reads))
            continue
        PHASE = reads[0]
        START = start_pattern(path)
        bad += ['%s: %s' % (name, x) for x in storm(path) + saving(path) + wired(path) + full(path) + drives(path, base)]
        total = [[0] * 4 for _ in range(4)]
        cure, late, dear = [0, 0, 0], [0] * 5, collections.Counter()
        for seed in range(3):
            b, C, R = kinds(path, seed, 60000)
            bad += ['%s: %s' % (name, x) for x in b]
            for s_ in range(4):
                for k in range(4): total[s_][k] += R.kind[s_][k]
            for u in range(3): cure[u] += sum(R.cure[u])
            for q in range(5): late[q] += R.late[0][q] + R.late[1][q]
            for n, c in C.dear.items(): dear[n] = max(dear[n], c)
            if b: break
        if not bad and (min(map(min, total)) < 5 or min(cure) < 5 or min(late) < 2):
            bad.append('%s: the test does not reach every count: %s %s %s' % (name, total, cure, late))
        print('hall_test: %s: kinds (state x kind) %s, the cure %s, late %s; the dearest: %s' % (name, total, cure, late, dict(dear)))
    for x in bad[:12]: print('FAIL  ' + x)
    print('hall_test: %s' % ('FAIL' if bad else 'OK - every kind in every state as counted here, nothing else written, the drive as in the base, a storm is said'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
