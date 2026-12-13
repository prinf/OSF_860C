#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""loop_cards.py - L1: the two LOOP cards as they ship (contract 10.3, as corrected 2026-12-12 16:02; the hub's ruling of
16:05), run whole on the loop image's elf (m0emu), as a self-pair (tqrec_cost.Pair: the same image twice, only B armed).

  "Loop, ride"    recipe 8, period 20 (100 ms), length 250 (25 s), no trigger           250 frames, 7,500 B, 30 pages
  "Loop, steady"  recipe 8, period 8 (40 ms), length 100 (10 s), erps (1) > 150, hold 20, arming 1 after 0.5 s:  the same

Each ms both sides get the same inputs: a set where the image takes it (loop_set.py: 561 loop_isr due 1, 565 diag_latch
FULL; the currents multiples of 8, as ISR1's are), except in the 200 Hz pass's ms (so
the publish's ms adds no pass); the drive on, help asked, the speed, the bus (no hall readings: six is
compared as a copy).

Checked, every frame of B's ring, against its span (the passes since the frame before):
  id, iq, rd, rq, vd, vq    the mean of loop_fast_shadow's outputs, computed by the HOST build of loop_fast.c on each
                            pass's set, the image's own loop_par and sin_table (the host's struct sizes checked against
                            the elf);
                            truncated toward 0 and saturated to int16, as C does. Each pass's iq also against the
                            image's loop_iq_last (the host build and the image agree pass by pass)
  pll                       the mean of e_q8 >> 4 (e_q8 = pll_get_velocity() x 3913 >> 10, run on the image)
  sum, duty                 the largest |iu + iv + iw| of the sets injected in the span, and its duty
  gfac, floor               the smallest k_q12 / the largest floor_ma of loop_s after each ms of the span
  gref, cap, bus, stop      loop_s at the publish's ms (ref_q8 >> 4, cap_q8 >> 4, vbf_mv8 >> 3, state)
  six                       lr.six at the publish's ms (a copy: the turn's mean is not recomputed here)
And: the frames 100 / 40 ms apart, 250 of them, tqrec.n 7,500, 30 pages, PENDING at the end, the publish once a frame
in the ms before it; the ms cost B - A of each card's states (the recorder's bound, 200; the frame of recipe 8).
CONTROL: every frame against its span with the span's last pass left out: frames must differ (the test can see a span
one pass short).

usage: python3 -I loop_cards.py LOOP.elf     (LOOP_CARDS_DUMP=DIR: each card's frames, 30 B each as taken, to DIR/<card>.bin)
"""
import ctypes
import math
import os
import struct
import subprocess
import sys
import tempfile
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tqrec_cost as tq  # noqa: E402
import loop_set as LS    # noqa: E402  (the set where the image takes it: 561 loop_isr, 565 diag_latch)

REPO = tq.REPO
VADC_G1_RES6 = 0x48030B18       # adc.h VADC_VDC_RESULT_REG 6 of group 1 (G0's RES0 at 0x48030700, G1 0x400 above): the bus
PLL_STEP = 12                   # motor.c pll_t: ui32_hall_step_q8_24 (pll_get_velocity reads it; only ISR0 writes it)
WARM = 50                       # ms before the ARM: the first frame's span begins at a publish seen here
NAMES = 'id iq rd rq vd vq pll six gref gfac cap bus floor sum duty stop'.split()
LOOP_T = {'ref_q8': 0, 'k_q12': 8, 'cap_q8': 12, 'floor_ma': 24, 'vbf_mv8': 40, 'state': 52}     # loop.h loop_t (checked below)
LR = {'six': 0, 'gref': 2, 'gfac_min': 4, 'cap': 6, 'bus': 8, 'floor_max': 10, 'stop': 12}      # loop_hook.c's lr, natural layout
SHIM = r'''
#include <stdint.h>
#include "loop.h"
unsigned shim_par_size(void) { return sizeof(loop_par_t); }
unsigned shim_t_off(int k) { static const unsigned o[] = { __builtin_offsetof(loop_t, ref_q8), __builtin_offsetof(loop_t, k_q12),
    __builtin_offsetof(loop_t, cap_q8), __builtin_offsetof(loop_t, floor_ma), __builtin_offsetof(loop_t, vbf_mv8),
    __builtin_offsetof(loop_t, state) }; return o[k]; }
void shim(const void *par, int16_t iu, int16_t iv, int16_t iw, uint16_t ang, uint16_t lead, uint8_t duty, int32_t e, int32_t vbus, int32_t *o)
{
    loop_fast_in_t in; loop_fast_out_t out;
    in.iu = iu; in.iv = iv; in.iw = iw; in.ang_q16 = ang; in.lead_q16 = lead; in.duty = duty; in.e_q8 = e; in.vbus_mv = vbus;
    loop_fast_shadow((const loop_par_t *) par, &in, &out);
    o[0] = out.id_ma; o[1] = out.iq_ma; o[2] = out.rd_mv; o[3] = out.rq_mv; o[4] = out.vd_mv; o[5] = out.vq_mv;
}
'''


def host_lib(d):
    open(os.path.join(d, 'shim.c'), 'w').write(SHIM)
    # the Park's table: the IMAGE's own sin_table, copied in from the elf before the first pass (run below)
    open(os.path.join(d, 'table.c'), 'w').write('#include <stdint.h>\nint16_t sin_table[256];\n')
    so = os.path.join(d, 'shim.so')
    subprocess.run(['gcc', '-O2', '-shared', '-fPIC', '-I', REPO, '-I', os.path.join(REPO, 'tools', 'foc_host'), '-o', so,
                    os.path.join(d, 'shim.c'), os.path.join(d, 'table.c'), os.path.join(REPO, 'loop_fast.c'), os.path.join(REPO, 'loop_rules.c'), '-lm'], check=True)
    L = ctypes.CDLL(so)
    L.shim.argtypes = [ctypes.c_char_p] + [ctypes.c_int16] * 3 + [ctypes.c_uint16] * 2 + [ctypes.c_uint8, ctypes.c_int32,
                                                                                         ctypes.c_int32, ctypes.POINTER(ctypes.c_int32)]
    L.shim_t_off.argtypes = [ctypes.c_int]
    return L


def mean16(s, n):
    if not n:
        return 0
    m = int(s / n)                  # C's division: toward 0
    return max(-32768, min(32767, m))


def s16(v):
    return v - 65536 if v >= 32768 else v


class Card:
    def __init__(self, name, arm, period_ms, inputs):
        self.name, self.armp, self.period_ms, self.inputs = name, arm, period_ms, inputs


def run(elf, card, L, O):
    P = tq.Pair(elf, elf, dict(O, self=True))
    A, B = P.A, P.B
    bad = []
    for I in (A, B):                # main's loop_boot (the image's RAM starts as the elf has it: no boot has run)
        I.emu.call(I.elf.sym('loop_boot'), I.sp - 64)
    par = bytes(B.emu.ram[B.addr('loop_par') - 0x20000000:][:L.shim_par_size()])
    if B.elf.syms['loop_par'][1] != L.shim_par_size():
        return ['loop_par: %d B in the elf, %d B on the host' % (B.elf.syms['loop_par'][1], L.shim_par_size())], None
    for k, f in enumerate(('ref_q8', 'k_q12', 'cap_q8', 'floor_ma', 'vbf_mv8', 'state')):
        if L.shim_t_off(k) != LOOP_T[f]:
            return ['loop_t.%s at %d on the host, %d here' % (f, L.shim_t_off(k), LOOP_T[f])], None
    tab = (ctypes.c_int16 * 256).in_dll(L, 'sin_table')
    a = B.elf.sym('sin_table')
    for i in range(256):
        tab[i] = s16(B.emu.rd(a + 2 * i, 2))
    out = (ctypes.c_int32 * 6)()
    pll_fn = B.elf.sym('pll_get_velocity')

    def put(I, name, off, n, v):
        I.emu.wr(I.addr(name) + off, n, v & ((1 << (8 * n)) - 1))

    span = []                       # this span's passes: (o[6], e >> 4, |sum|, duty) in order
    ext = [None, None]              # the span's smallest k_q12, largest floor_ma
    frames, ms_frames, ms_pub, raws = [], [], [], []
    iq_bad = passes = 0
    ctl_diff = 0
    tq_on = O['tqrec.on']
    t = 0
    examples = []
    while True:
        t += 1
        if t > 60000:
            bad.append('no PENDING in 60 s')
            break
        if t == WARM:
            P.arm(**card.armp)
            frames, ms_frames = [], []
        x = card.inputs(t)
        tick0 = B.emu.rd(B.addr('tick_5ms'), 2)
        pass_ms = tick0 == 4                        # this ms is the 200 Hz pass's (tick 5)
        for I in (A, B):
            put(I, 'ui8_motor_enabled', 0, 1, 1)
            put(I, 'ui8_controller_adc_battery_current_target', 0, 1, 40)
            put(I, 'ui16_motor_speed_erps', 0, 2, x['erps'])
            I.p.mem[VADC_G1_RES6] = 0x80000000 | ((x['vbus'] << 2) & 0xFFF)
            put(I, 'pll', PLL_STEP, 4, x['erps'] * 225600)  # 200 erps: e_q8 about 51,200
            if not pass_ms:
                LS.put_set(I, x['iu'], x['iv'], x['iw'], x['ang'], x['lead'], x['duty'])
        cnt0 = B.emu.rd(B.addr('tqrec') + O['tqrec.cnt'], 4)
        w0 = B.emu.rd(B.addr('tqrec') + O['tqrec.w'], 2)
        acc_n0 = B.emu.rd(B.addr('loop_acc') + 28, 4)
        P.one(card.name, 960, False, False, False)
        # the pass, if one ran: the host's outputs on the same set; the image's e and bus of this ms
        if not pass_ms:
            B.emu.call(pll_fn, B.sp - 64)                   # loop_e_q8(): (uint32) (velocity x 3913) >> 10
            e = s32(((B.emu.r[0] * 3913) & 0xFFFFFFFF) >> 10)
            passes += 1
            vbus = s32(B.emu.rd(B.addr('loop_vbus_mv'), 4))
            L.shim(par, x['iu'], x['iv'], x['iw'], x['ang'], x['lead'], x['duty'], e, vbus, out)
            o = list(out)
            if s32(B.emu.rd(B.addr('loop_iq_last'), 4)) != o[1]:
                iq_bad += 1
            span.append((o, e >> 4, abs(x['iu'] + x['iv'] + x['iw']), x['duty']))
        ls = B.addr('loop_s')
        k, fl = s32(B.emu.rd(ls + LOOP_T['k_q12'], 4)), s32(B.emu.rd(ls + LOOP_T['floor_ma'], 4))
        ext = [k if ext[0] is None else min(ext[0], k), fl if ext[1] is None else max(ext[1], fl)]
        acc_n1 = B.emu.rd(B.addr('loop_acc') + 28, 4)
        if acc_n0 and not acc_n1:                   # the publish ran this ms: its reference, from this span
            ms_pub.append(t)
            n = len(span)
            ref = [mean16(sum(p[0][i] for p in span), n) for i in range(6)] + [mean16(sum(p[1] for p in span), n)]
            ctl = [mean16(sum(p[0][i] for p in span[:-1]), n - 1) for i in range(6)] if n > 1 else ref[:6]
            sm = max(span, key=lambda p: p[2]) if span else (0, 0, 0, 0)
            gref = s32(B.emu.rd(ls + LOOP_T['ref_q8'], 4)) >> 4
            cap = s32(B.emu.rd(ls + LOOP_T['cap_q8'], 4)) >> 4
            bus = s32(B.emu.rd(ls + LOOP_T['vbf_mv8'], 4)) >> 3
            stop = B.emu.rd(ls + LOOP_T['state'], 1)
            six = B.emu.rd(B.addr('lr') + LR['six'], 2)
            want = ref[:7] + [six & 0xFFFF, gref & 0xFFFF, ext[0] & 0xFFFF, cap & 0xFFFF, bus & 0xFFFF, ext[1] & 0xFFFF,
                              min(sm[2], 65535), sm[3], stop]
            pend = (want, ctl, n)
            span, ext = [], [None, None]
        cnt1 = B.emu.rd(B.addr('tqrec') + O['tqrec.cnt'], 4)
        if cnt1 != cnt0:
            ms_frames.append(t)
            ring = B.addr('tqrec_ring')
            raw = bytes(B.emu.ram[ring - 0x20000000 + w0:][:30])
            v = list(struct.unpack('<7h7H2B', raw))
            frames.append((t, v, pend if ms_pub and ms_pub[-1] == t - 1 else None))
            raws.append(raw)
        if B.emu.rd(B.addr('rec_card') + O['rec_card.state'], 1) == 4:
            break
    if os.environ.get('LOOP_CARDS_DUMP'):       # the frames as taken, for loop_frames_same (565 against 561, M4 (c))
        with open(os.path.join(os.environ['LOOP_CARDS_DUMP'], card.name.replace(', ', '_').replace(' ', '_') + '.bin'), 'wb') as f:
            f.write(b''.join(raws))
    # the frames against their spans
    wrong, first = 0, ''
    for t_f, v, pend in frames:
        if pend is None:
            wrong += 1
            first = first or 'frame at ms %d: no publish in the ms before it' % t_f
            continue
        want, ctl, n = pend
        if v != want:
            wrong += 1
            first = first or 'frame at ms %d (%d passes)' % (t_f, n)
            if len(examples) < 3:
                examples.append('ms %d: %s' % (t_f, ', '.join('%s %d (want %d)' % (NAMES[i], v[i], want[i])
                                                                for i in range(16) if v[i] != want[i])))
        if v[:6] != ctl:
            ctl_diff += 1
    gaps = sorted(set(b - a for a, b in zip(ms_frames, ms_frames[1:])))
    n_b = B.emu.rd(B.addr('tqrec') + O['tqrec.n'], 2)
    pages = (64 + n_b + 255) // 256
    st = B.emu.rd(B.addr('rec_card') + O['rec_card.state'], 1)
    moved = [len(set(f[1][i] for f in frames)) for i in range(16)]
    print('loop_cards: %s: %d frames, %d B, %d pages, state %d; frames %s ms apart; %d publishes; %d passes checked pass by pass '
          '(iq against loop_iq_last: %d differ)' % (card.name, len(frames), n_b, pages, st, gaps, len(ms_pub), passes, iq_bad))
    print('  every frame against its span: %s' % ('all %d right' % len(frames) if not wrong else '%d WRONG, first %s  <- FAIL' % (wrong, first)))
    for x_ in examples:
        print('    ' + x_)
    held = n_b // 30
    print('  the ring holds %d frames (%d taken, the ones while WAITING included)' % (held, len(frames)))
    print('  the values seen (distinct per field: id iq rd rq vd vq pll six gref gfac cap bus floor sum duty stop): %s' % moved)
    print('  CONTROL: the span less its last pass: %d of %d frames differ%s' % (ctl_diff, len(frames), '' if ctl_diff > len(frames) // 2 else '  <- FAIL'))
    print('  the ms cost, B - A (only B armed):')
    for kind, r in sorted(P.rows.items()):
        print('    %-56s n %6d  B - A %5d .. %5d' % (kind[:56], r[0], r[5], r[6]))
    if wrong: bad.append('%d frames wrong' % wrong)
    if iq_bad: bad.append('the host and the image differ in %d passes' % iq_bad)
    if held != 250: bad.append('%d frames held, not 250' % held)
    if gaps != [card.period_ms]: bad.append('frames %s ms apart, not %d' % (gaps, card.period_ms))
    if n_b != 7500 or pages != 30: bad.append('%d B, %d pages, not 7500 / 30' % (n_b, pages))
    if st != 4: bad.append('state %d at the end, not PENDING' % st)
    if ctl_diff <= len(frames) // 2: bad.append('the control')
    weak = [NAMES[i] for i in (0, 1, 2, 3, 4, 5, 6, 11, 13, 14) if moved[i] < 10]
    if weak: bad.append('values that hardly move (%s): the value test is weak there' % ', '.join(weak))
    worst = max((r[6], k) for k, r in P.rows.items())
    if worst[0] > tq.BOUND: bad.append('B - A %d in %s, over %d' % (worst[0], worst[1], tq.BOUND))
    return bad, worst


def s32(v):
    return v - (1 << 32) if v >= (1 << 31) else v


def inputs_for(trigger):
    def f(t):
        th = 2 * math.pi * t / 37.0                     # the set's angle: a turn every 37 ms (not a multiple of a span)
        amp = 3000 + 1500 * math.sin(2 * math.pi * t / 4100.0)
        off = int(60 * math.sin(2 * math.pi * t / 913.0)) + (400 if t % 977 == 0 else 0)
        iu, iv = 8 * int(amp * math.cos(th) / 8), 8 * int(amp * math.cos(th - 2 * math.pi / 3) / 8)    # ISR1's are x 8
        iw = -iu - iv + 8 * (off // 8)
        if trigger:
            erps = 0 if t < 700 else min(220, (t - 700) // 3)     # 0.7 s at 0 (the arming's 0.5 s), then over 150
        else:
            erps = 200 + int(40 * math.sin(2 * math.pi * t / 3100.0))    # the ride: 160 ... 240 erps, not a span's multiple
        return {'iu': iu, 'iv': iv, 'iw': iw, 'ang': int(t * 1771) & 0xFFFF, 'lead': 1500 + (t % 300),
                'duty': 120 + (t * 7) % 120, 'erps': erps, 'vbus': 552 + int(25 * math.sin(2 * math.pi * t / 2900.0))}
    return f


CARDS = [
    Card('Loop, ride', dict(recipe=8, period=20, pre=0, length=250), 100, inputs_for(False)),
    Card('Loop, steady', dict(recipe=8, period=8, pre=0, length=100, sig=1, mode=1 | 1 << 3, level=150, hold=20, arm_t=5), 40,
         inputs_for(True)),
]


def area_consts():
    """TQREC_AREA_BASE, TQREC_AREA_PAGES, TQREC_HDR, tqrec_area_t.at's and tqrec_hdr_t.data_len's offsets, as the
    firmware's compiler has them"""
    import div_paths
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    with tempfile.TemporaryDirectory(dir=base, prefix='loop_cards_area_') as d:
        return div_paths.arm_sizeof(d, ['rec_engine.h', 'rec_ring.h', 'rec_store.h'], ['TQREC_AREA_BASE', 'TQREC_AREA_PAGES', 'TQREC_HDR',
                                    'offsetof(tqrec_area_t, at)', 'offsetof(tqrec_hdr_t, data_len)'], expr=True)


def arm_one(elf, toff, area, recipe, p5, pre, ln, left=None):
    """one ARM through the image's own rec_command, as the display sends it (rec_card_test.c's tcard: card id 1, 300
    minutes, trigger signal 8 mode 1), the area VALID; left: the free pages (rec_card_test.c's occupy: one block from
    page 1 holds the rest), None: all free. Returns the answer"""
    base, pages, hdr, at_off, len_off = area
    I = tq.ic.Img(elf)
    I.emu.call(I.elf.sym('rec_boot'), I.sp - 64, regs={0: 0x1234})
    A = I.addr('tqrec_a')
    I.emu.wr(A, 1, 2)                                     # tqrec_area_t.area (its first byte) = TQREC_VALID
    I.emu.wr(I.addr('toffset_cycle_counter'), 1, toff)    # the torque's zero taken (3 s after power-on): else BUSY
    if left is not None and left + 1 < pages:
        I.emu.wr(A + at_off, 4, 2)                        # a block begins at page 1 ...
        o = base + 256 - 0x10000000 + len_off             # ... and its header says it holds every page but `left`
        I.emu.flash[o:o + 2] = ((pages - 1 - left) * 256 - hdr).to_bytes(2, 'little')
    rx = [7, 0, 1, 6, 1, 0, 0x2C, 0x01, recipe, p5, pre, ln, 8, 1, 0, 0, 0, 0, 0, 0]
    X = I.sp - 512
    for i, v in enumerate(rx):
        I.emu.wr(X + i, 1, v)
    I.emu.wr(I.sp - 64, 4, 0)                             # the fifth argument, saving, on the stack: 0
    I.emu.call(I.elf.sym('rec_command'), I.sp - 64, regs={0: X, 1: len(rx), 2: 1000, 3: 1}, limit=2000000)
    return I.emu.r[0] & 0xFF


def arm_rows(elf):
    """the hub's sizing rows of recipe 8 (rec_sizing.inc) ARMed through the image's own rec_command: the area free, 0
    (accepted) unless the row says 7; a row that fits also with exactly its pages free (0) and one page short (5).
    CONTROL: recipe 9 (no catalogue has it) must be answered 7. Returns the failures"""
    import re
    rows = [tuple(int(x) for x in m) for m in re.findall(r'\{\s*' + r',\s*'.join([r'(\d+)'] * 8) + r'\s*\}',
                                                         open(os.path.join(HERE, 'rec_sizing.inc')).read())]
    rows = [r for r in rows if r[0] == 8] + [(9, 1, 0, 100, 0, 0, 0, 1)]
    m = re.findall(r'#define TOFFSET_CYCLES (\d+)', open(os.path.join(REPO, 'ebike_app.c')).read())
    if len(m) != 1:
        return ['TOFFSET_CYCLES: %d definitions in ebike_app.c, not 1' % len(m)]
    toff, area = int(m[0]), area_consts()
    bad = []
    for recipe, p5, pre, ln, frames, nb, pages, seven in rows:
        cases = [(None, 7 if seven else 0)] + ([] if seven else [(pages, 0), (pages - 1, 5)])
        got = [(left, arm_one(elf, toff, area, recipe, p5, pre, ln, left), want) for left, want in cases]
        print('  the ARM of recipe %d, P5 %d, pre %d, length %d (%s): %s' % (
            recipe, p5, pre, ln, 'the control' if recipe == 9 else '%d frames, %d pages' % (frames, pages),
            ', '.join('%s free: %d%s' % ('all' if left is None else left, an, '' if an == want else ' (not %d)  <- FAIL' % want)
                      for left, an, want in got)))
        bad += ['the ARM of recipe %d, P5 %d, length %d, %s pages free: %d, not %d' % (recipe, p5, ln, left, an, want)
                for left, an, want in got if an != want]
    if len(rows) < 6:
        bad.append('%d recipe-8 sizing rows' % (len(rows) - 1))
    return bad


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    print('loop_cards: the hub\'s recipe-8 sizing rows, ARMed on %s (rec_command):' % os.path.basename(argv[1]))
    armbad = arm_rows(argv[1])
    O = tq.offsets()
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    with tempfile.TemporaryDirectory(dir=base, prefix='loop_cards_') as d:
        L = host_lib(d)
        out = []
        for c in CARDS:
            bad, worst = run(argv[1], c, L, O)
            out.append((c.name, bad, worst))
    allbad = ['%s: %s' % (n, '; '.join(b)) for n, b, _ in out if b] + armbad
    print('loop_cards: %s' % ('ALL OK - both cards whole: every frame its span\'s means and extremes (the host\'s loop_fast), '
                              '250 frames, 30 pages; the ms cost within the bound; every recipe-8 sizing row answered as the row says' if not allbad else 'FAIL: ' + ' | '.join(allbad)))
    return 1 if allbad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
