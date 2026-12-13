#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""act_cards.py - L2 (573, STAND-ONLY): recipe 8's two cards as they ship, run whole on the ACTING image's elf (m0emu), as a
self-pair (tqrec_cost.Pair: the same image twice, only B armed), with recipe 8's frame filled from the acting pass (the
hub's ruling of 2026-12-13: "573 reads recipe 8's frame differently"; loop_act_hook.c act_publish), and 573's ring of
7,504 B (the hub's re-ruling (alpha)).

ISR0 is not run here. Each ms, before SysTick, both sides get what ISR0's pass would leave (act_isr.last: id, iq, vd, vq;
act_isr.sum_max / sum_duty as act_isr0_pass keeps them), the drive on, the speed (the PLL), the bus (its ADC result and
ui16_adc_voltage). The stand's run engine is not driven (no display frames: no run starts): the run's fields of the frame
are checked as copies of the image's state at the publish's ms; the engine itself is loop_stand_test's and stand_desk's.

Checked, every frame of B's ring, against its span (the ms since the publish before, the publish's ms included):
  id, iq, vd, vq            the mean of the values injected in the span (truncated toward 0, saturated to int16, as C does)
  pll                       the mean of e_q8 >> 4 (e_q8 = pll_get_velocity() x 3913 >> 10, run on the image)
  floor                     the largest bus result >> 2 of the span
  sum, duty                 the largest sum injected in the span, and its duty >> 8
  rd, rq, six, gref, gfac, cap, bus, stop   copies of act_rec / act_set / act_isr at the publish's ms
And: 250 frames, 7,500 B, 30 pages, PENDING; the frames 100 / 40 ms apart.
CONTROL: every frame against its span less its last ms: the frames must differ.
The ARM (condition (i)): the hub's recipe-8 sizing rows through the image's own rec_command: a row over 573's ring
(7,504 B) answered 7 (refused), never accepted and cut short; every row the ring holds accepted. CONTROL: row 37
(260 frames, 7,800 B), which 569's ring takes, must be among the refused.
The decode (the hub's add_dump labels a 573 card by it): the block (the image's own header from tqrec_a + the frames)
through rec_decode.py: its columns must be 573's names (rec_decode BUILD_SIGNALS) and its values the frames'. CONTROL: the
same block with the build set to 569 must decode with the catalogue's names.

usage: python3 -I act_cards.py ACT.elf
"""
import math
import os
import struct
import sys
import tempfile
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tqrec_cost as tq  # noqa: E402
import loop_cards as LC  # noqa: E402  (the cards, the ARM through rec_command, the area's constants)
import rec_decode as RD  # noqa: E402

RING_573 = 7504
NAMES = LC.NAMES
OFF = ['offsetof(act_isr_t, last.id_ma)', 'offsetof(act_isr_t, last.iq_ma)', 'offsetof(act_isr_t, last.vd_mv)',
       'offsetof(act_isr_t, last.vq_mv)', 'offsetof(act_isr_t, sum_max)', 'offsetof(act_isr_t, sum_duty)',
       'offsetof(act_isr_t, cause)', 'offsetof(act_rec_t, st.level)', 'offsetof(act_rec_t, st.step)',
       'offsetof(act_rec_t, st.cap_erps)', 'offsetof(act_rec_t, st.running)', 'offsetof(act_rec_t, vc.res_mv)',
       'offsetof(act_rec_t, vc.lim_mv)', 'offsetof(act_rec_t, vc.fired)', 'offsetof(act_rec_t, guard_kind)',
       'offsetof(act_rec_t, stage2_by)', 'offsetof(act_rec_t, vbus_mv)', 'sizeof(act_set_t)',
       'offsetof(act_set_t, k.iq_ref_ma)', 'offsetof(act_set_t, k.id_ref_ma)', 'sizeof(act_isr_t)', 'sizeof(act_rec_t)']
KEYS = ['id', 'iq', 'vd', 'vq', 'sum_max', 'sum_duty', 'cause', 'level', 'step', 'cap', 'running', 'res', 'lim', 'fired',
        'guard', 'stage2', 'vbus', 'set_size', 'iq_ref', 'id_ref', 'isr_size', 'rec_size']
HDR_DATA_LEN, HDR_BUILD = 14, 60  # rec_decode HDR_FMT: data_len's and build's offsets in the block header
ACC_N = 20                          # act_acc_t (loop_act_hook.c): s[5], then n


def offsets():
    import div_paths
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    with tempfile.TemporaryDirectory(dir=base, prefix='act_cards_') as d:
        return dict(zip(KEYS, div_paths.arm_sizeof(d, 'loop_act_hook.h', OFF, ['-DLOOP_HOST'], expr=True)))


def s32(v):
    return v - (1 << 32) if v >= (1 << 31) else v


def pass_of(x, t):
    """what ISR0's pass would leave this ms (deterministic, moving in every field)"""
    return {'id': x['iu'] // 3 - 200, 'iq': x['iv'] + 1000, 'vd': 900 + int(600 * math.sin(2 * math.pi * t / 2300.0)) + (t * 13) % 70, 'vq': 20000 + x['iw'] // 2,
            'sum': abs(x['iu'] + x['iv'] + x['iw']), 'duty': x['duty'] << 8}


def run(elf, card, K, O):
    P = tq.Pair(elf, elf, dict(O, self=True))
    A, B = P.A, P.B
    bad = []
    for name, size in (('act_isr', K['isr_size']), ('act_rec', K['rec_size'])):
        if B.elf.syms[name][1] != size:
            return ['%s: %d B in the elf, %d B by the compiler' % (name, B.elf.syms[name][1], size)], None
    for I in (A, B):                # main's act_boot (the image's RAM starts as the elf has it: no boot has run)
        I.emu.call(I.elf.sym('act_boot'), I.sp - 64)
    pll_fn = B.elf.sym('pll_get_velocity')
    span, ctl_diff, frames, raws, ms_pub, ms_frames, pend = [], 0, [], [], [], [], None
    t = 0
    while True:
        t += 1
        if t > 60000:
            bad.append('no PENDING in 60 s')
            break
        if t == LC.WARM:
            P.arm(**card.armp)
            frames, ms_frames, raws = [], [], []
        x = card.inputs(t)
        p = pass_of(x, t)
        for I in (A, B):
            I.w('ui8_motor_enabled', 0, 1, 1)
            I.w('ui16_motor_speed_erps', 0, 2, x['erps'])
            I.w('ui16_adc_voltage', 0, 2, x['vbus'])
            I.p.mem[LC.VADC_G1_RES6] = 0x80000000 | ((x['vbus'] << 2) & 0xFFF)
            I.w('pll', LC.PLL_STEP, 4, x['erps'] * 225600)
            ai = I.addr('act_isr')
            for k in ('id', 'iq', 'vd', 'vq'):
                I.emu.wr(ai + K[k], 4, p[k] & 0xFFFFFFFF)
            if p['sum'] > s32(I.emu.rd(ai + K['sum_max'], 4)):          # as act_isr0_pass keeps it
                I.emu.wr(ai + K['sum_max'], 4, p['sum'])
                I.emu.wr(ai + K['sum_duty'], 4, p['duty'])
        B.emu.call(pll_fn, B.sp - 64)
        e = s32(((B.emu.r[0] * 3913) & 0xFFFFFFFF) >> 10)
        span.append((p, e >> 4, x['vbus']))
        acc = B.addr('act_acc')
        n0 = B.emu.rd(acc + ACC_N, 4)
        cnt0 = B.emu.rd(B.addr('tqrec') + O['tqrec.cnt'], 4)
        w0 = B.emu.rd(B.addr('tqrec') + O['tqrec.w'], 2)
        P.one(card.name, 960, False, False, False)
        n1 = B.emu.rd(acc + ACC_N, 4)
        if n0 and not n1:           # the publish ran this ms: its reference, from this span
            ms_pub.append(t)
            n = len(span)
            ref = [LC.mean16(sum(q[0][k] for q in span), n) for k in ('id', 'iq', 'vd', 'vq')] + [LC.mean16(sum(q[1] for q in span), n)]
            ctl = [LC.mean16(sum(q[0][k] for q in span[:-1]), n - 1) for k in ('id', 'iq', 'vd', 'vq')] if n > 1 else ref[:4]
            sm = max(span, key=lambda q: q[0]['sum'])[0]
            ar, ai, rd = B.addr('act_rec'), B.addr('act_isr'), B.emu.rd
            pub = rd(B.addr('act_pub'), 1)
            ks = B.addr('act_set') + pub * K['set_size']
            c16 = lambda v: max(-32768, min(32767, v)) & 0xFFFF          # noqa: E731
            stop = ((rd(ai + K['cause'], 1) & 3) | ((rd(ar + K['guard'], 1) & 3) << 2) | ((rd(ar + K['running'], 1) & 1) << 4)
                    | ((rd(ar + K['fired'], 1) & 1) << 5) | ((rd(ar + K['stage2'], 1) & 3) << 6))
            vbus = s32(rd(ar + K['vbus'], 4))
            want = [ref[0], ref[1], LC.s16(c16(s32(rd(ar + K['res'], 4)))), LC.s16(c16(s32(rd(ar + K['lim'], 4)))), ref[2], ref[3], ref[4],
                    rd(ar + K['level'], 1) | (rd(ar + K['step'], 1) << 8), c16(s32(rd(ks + K['iq_ref'], 4))),
                    c16(s32(rd(ks + K['id_ref'], 4))), (rd(ar + K['cap'], 1) * 16) & 0xFFFF, max(0, min(65535, vbus)),
                    max(q[2] for q in span), min(sm['sum'], 65535), sm['duty'] >> 8, stop]
            pend = (want, ctl, n)
            span = []
        cnt1 = B.emu.rd(B.addr('tqrec') + O['tqrec.cnt'], 4)
        if cnt1 != cnt0:
            ms_frames.append(t)
            raw = bytes(B.emu.ram[B.addr('tqrec_ring') - 0x20000000 + w0:][:30])
            frames.append((t, list(struct.unpack('<7h7H2B', raw)), pend if ms_pub and ms_pub[-1] == t - 1 else None))
            raws.append(raw)
        if B.emu.rd(B.addr('rec_card') + O['rec_card.state'], 1) == 4:
            break
    wrong, first, examples = 0, '', []
    for t_f, v, pd in frames:
        if pd is None:
            wrong += 1
            first = first or 'frame at ms %d: no publish in the ms before it' % t_f
            continue
        want, ctl, n = pd
        if v != want:
            wrong += 1
            first = first or 'frame at ms %d (%d ms)' % (t_f, n)
            if len(examples) < 3:
                examples.append('ms %d: %s' % (t_f, ', '.join('%s %d (want %d)' % (NAMES[i], v[i], want[i]) for i in range(16) if v[i] != want[i])))
        if [v[0], v[1], v[4], v[5]] != ctl:
            ctl_diff += 1
    gaps = sorted(set(b - a for a, b in zip(ms_frames, ms_frames[1:])))
    n_b = B.emu.rd(B.addr('tqrec') + O['tqrec.n'], 2)
    pages = (64 + n_b + 255) // 256
    st = B.emu.rd(B.addr('rec_card') + O['rec_card.state'], 1)
    moved = [len(set(f[1][i] for f in frames)) for i in range(16)]
    print('act_cards: %s: %d frames, %d B, %d pages, state %d; frames %s ms apart; %d publishes' % (
        card.name, len(frames), n_b, pages, st, gaps, len(ms_pub)))
    print('  every frame against its span: %s' % ('all %d right' % len(frames) if not wrong else '%d WRONG, first %s  <- FAIL' % (wrong, first)))
    for x_ in examples:
        print('    ' + x_)
    print('  the values seen (distinct per field: %s): %s' % (' '.join(NAMES), moved))
    print('  CONTROL: the span less its last ms: %d of %d frames differ%s' % (ctl_diff, len(frames), '' if ctl_diff > len(frames) // 2 else '  <- FAIL'))
    if wrong: bad.append('%d frames wrong' % wrong)
    if n_b // 30 != 250: bad.append('%d frames held, not 250' % (n_b // 30))
    if gaps != [card.period_ms]: bad.append('frames %s ms apart, not %d' % (gaps, card.period_ms))
    if n_b != 7500 or pages != 30: bad.append('%d B, %d pages, not 7500 / 30' % (n_b, pages))
    if st != 4: bad.append('state %d at the end, not PENDING' % st)
    if ctl_diff <= len(frames) // 2: bad.append('the control')
    weak = [NAMES[i] for i in (0, 1, 4, 5, 6, 11, 12, 13, 14) if moved[i] < 10]
    if weak: bad.append('values that hardly move (%s): the value test is weak there' % ', '.join(weak))
    h0 = B.addr('tqrec_a') + O['tqrec_a.hdr.data_len'] - HDR_DATA_LEN     # the header's start (data_len at byte 14)
    hdr = bytes(B.emu.ram[h0 - 0x20000000:][:RD.HDR])
    return bad, (hdr, b''.join(raws[-250:]), frames[-250:])


def decode_check(block):
    """the block through rec_decode as add_dump reads it: 573's names, the frames' values; CONTROL: as 569, the catalogue's"""
    hdr, data, frames = block
    bad = []
    img = bytearray(hdr + data)
    if struct.unpack_from('<H', img, HDR_DATA_LEN)[0] != len(data):
        return ['the header says %d B, the ring holds %d' % (struct.unpack_from('<H', img, HDR_DATA_LEN)[0], len(data))]
    h = RD.header(bytes(img), 0)
    if h['build'] != 573 or h['recipe'] != 8:
        return ['the block says build %d recipe %d, not 573 / 8' % (h['build'], h['recipe'])]
    cols, rows = RD.sampled(h)
    want = ['t_ms'] + [RD.signal(573, i)['name'] if RD.signal(573, i)['unit'] in ('', 'raw') else
                       '%s [%s]' % (RD.signal(573, i)['name'], RD.signal(573, i)['unit']) for i in range(22, 38)]
    named = cols == want and 'Iq reference [mA]' in cols and 'governor reference [erps]' not in ' '.join(cols)
    import fractions

    def as_decoded(k, v):           # a frame's field as rec_decode shows it: 573's sign and scale
        sg = RD.signal(573, 22 + k)
        x = (LC.s16(v) if (sg['signed'] and sg['width'] == 2) else v) * fractions.Fraction(sg['scale'])
        return int(x) if x.denominator == 1 else '%.6g' % float(x)
    vals = [r[1:] for r in rows] == [[as_decoded(k, f[1][k]) for k in range(16)] for f in frames]
    print('act_cards: the block through rec_decode (as add_dump reads it): %d rows; columns %s; values %s' % (
        len(rows), "573's names" if named else 'NOT 573\'s: %s  <- FAIL' % cols[:6], 'the frames\'' if vals else 'NOT the frames\'  <- FAIL'))
    struct.pack_into('<H', img, HDR_BUILD, 569)
    c569, _ = RD.sampled(RD.header(bytes(img), 0))
    ctl = 'governor reference [erps]' in c569 and 'Iq reference [mA]' not in c569
    print('act_cards: CONTROL, the same block as build 569: %s' % ("the catalogue's names, as it must" if ctl else 'still 573\'s  <- FAIL'))
    if not named: bad.append("the columns are not 573's")
    if not vals: bad.append("the values are not the frames'")
    if not ctl: bad.append('the decode control')
    return bad


def arm_check(elf):
    """condition (i): over the ring refused (7), within it accepted; CONTROL: row 37 (260 frames) among the refused"""
    import re
    rows = [tuple(int(x) for x in m) for m in re.findall(r'\{\s*' + r',\s*'.join([r'(\d+)'] * 8) + r'\s*\}',
                                                         open(os.path.join(HERE, 'rec_sizing.inc')).read())]
    rows = [r for r in rows if r[0] == 8]
    m = re.findall(r'#define TOFFSET_CYCLES (\d+)', open(os.path.join(LC.REPO, 'ebike_app.c')).read())
    toff, area = int(m[0]), LC.area_consts()
    bad, refused = [], []
    for recipe, p5, pre, ln, frames, nb, pages, seven in rows:
        want = 7 if (seven or nb > RING_573) else 0
        an = LC.arm_one(elf, toff, area, recipe, p5, pre, ln)
        if an == 7:
            refused.append(nb)
        print('  the ARM of recipe 8, P5 %d, pre %d, length %d (%d frames, %d B): %d%s' % (
            p5, pre, ln, frames, nb, an, '' if an == want else ' (not %d)  <- FAIL' % want))
        if an != want:
            bad.append('the ARM of P5 %d length %d: %d, not %d' % (p5, ln, an, want))
    if 7800 not in refused:
        bad.append('CONTROL: row 37 (7,800 B) was not refused')
    print('  CONTROL: row 37 (260 frames, 7,800 B; 569 takes it) %s' % ('refused, as it must' if 7800 in refused else 'NOT refused  <- FAIL'))
    return bad


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    print('act_cards: the hub\'s recipe-8 sizing rows, ARMed on %s (rec_command; the ring %d B):' % (os.path.basename(argv[1]), RING_573))
    allbad = arm_check(argv[1])
    O, K = tq.offsets(), offsets()
    blocks = []
    for c in LC.CARDS:
        bad, block = run(argv[1], c, K, O)
        allbad += ['%s: %s' % (c.name, b) for b in bad]
        blocks.append(block)
    if blocks[0]:
        allbad += decode_check(blocks[0])
    print('act_cards: %s' % ('ALL OK - both cards whole in 573\'s ring, every frame its span\'s, the oversized ARMs refused, '
                             'the block decoded with 573\'s names' if not allbad else 'FAIL: ' + '; '.join(allbad)))
    return 1 if allbad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
