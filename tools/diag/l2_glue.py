#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""l2_glue: the L2 record's glue in diag.c / motor.c / systick.c, EXECUTED on the host (l2_glue_test.c), read back with
decode.py; the reviewer's mutations of the glue and the motor session's own, each of which must be killed; and the
NOLOAD check of .l2_ram on the built images.

usage:
  l2_glue.py run [ID ...]         build and run l2_glue_test for the ids (default: 441 445 449 453 417 421 425 429),
                                  each dump read back with decode.py and compared with what the test says it holds
  l2_glue.py mut                  the mutations (on copies of the sources: the firmware tree is never written)
  l2_glue.py elf [--selftest]     .l2_ram NOLOAD in every recording image's elf: NOBITS, outside .data, .ram_code and
                                  .bss (what the start-up code copies or clears); --selftest: an elf whose .l2_ram is
                                  given contents (as without NOLOAD) must FAIL

The work directories are l2glue/<id>[-<mutation>]/ under tools/diag (generated). The sources are copied into
<dir>/src; the variant header is written there from the Makefile's table (VARIANT=reg-rel-l2 / reg-rel-l2h, L2_BASE,
FAULT_OFF) and the record's lines are extracted from the copies: glue_isr0.inc and glue_isr1.inc (motor.c),
glue_pass_in.inc and glue_pass_l2.inc (systick.c tq_lim_pass), glue_still.inc (ebike_app.c diag_standstill).
"""
import csv
import glob
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
WORK = os.path.join(HERE, 'l2glue')
LINKED = ['diag_store.c', 'diag_ride.c', 'diag_peak.c', 'diag_analysis.c', 'foc_page.c', 'foc_shadow.c']
COPIED = ['diag.c', 'motor.c', 'systick.c', 'ebike_app.c'] + LINKED
TOOLCHAIN = '/home/myself/toolchains/arm-gnu-toolchain-15.2.rel1-x86_64-arm-none-eabi/bin'

# the Makefile's table (VARIANT, L2_BASE, FAULT_OFF) for the eight recording images
VARIANTS = {
    441: dict(l2=1, l2h=0, boot=4, fault_off=1, name='reg-rel-l2-409-m43'),
    445: dict(l2=1, l2h=0, boot=2, fault_off=1, name='reg-rel-l2-373-m43'),
    449: dict(l2=0, l2h=1, boot=4, fault_off=1, name='reg-rel-l2h-409-m43'),
    453: dict(l2=0, l2h=1, boot=2, fault_off=1, name='reg-rel-l2h-373-m43'),
    417: dict(l2=1, l2h=0, boot=4, fault_off=0, name='reg-rel-l2-409'),
    421: dict(l2=1, l2h=0, boot=2, fault_off=0, name='reg-rel-l2-373'),
    425: dict(l2=0, l2h=1, boot=4, fault_off=0, name='reg-rel-l2h-409'),
    429: dict(l2=0, l2h=1, boot=2, fault_off=0, name='reg-rel-l2h-373'),
}


def variant_header(v):
    return '\n'.join([
        '// Written by tools/diag/l2_glue.py from the Makefile\'s table (VARIANT=%s). Host test only.' % v['name'],
        '#ifndef DIAG_VARIANT_H_', '#define DIAG_VARIANT_H_',
        '#define DIAG_DERIVED_WHEEL_SPEED 0', '#define DIAG_TRIM_MODE_DEFAULT 2', '#define DIAG_REG_VARIANT 1',
        '#define DIAG_REG_EDGE 0', '#define DIAG_REG_REL 1', '#define DIAG_TQ_BOOT %d' % v['boot'],
        '#define DIAG_MATH_VARIANT 0', '#define DIAG_KSUM_VARIANT 0', '#define DIAG_L2_REC %d' % v['l2'],
        '#define DIAG_L2H %d' % v['l2h'], '#define DIAG_FAULT_OFF %d' % v['fault_off'],
        '#define DIAG_VARIANT_NAME "%s"' % v['name'], '#endif', ''])


class ExtractError(Exception):
    pass


def func_body(lines, header):
    """the lines of the function whose definition line is exactly `header`, to its closing brace at column 0"""
    idx = [i for i, l in enumerate(lines) if l.rstrip('\n') == header]
    if len(idx) != 1:
        raise ExtractError('%r found %d times' % (header, len(idx)))
    out = []
    for l in lines[idx[0]:]:
        out.append(l)
        if l.startswith('}'):
            return out
    raise ExtractError('no end of %r' % header)


def block(lines, start_pred, what):
    """from the line start_pred accepts (exactly one) through its #endif (nesting counted)"""
    idx = [i for i, l in enumerate(lines) if start_pred(l)]
    if len(idx) != 1:
        raise ExtractError('%s: %d start lines' % (what, len(idx)))
    depth, out = 0, []
    for l in lines[idx[0]:]:
        out.append(l)
        s = l.strip()
        if s.startswith('#if'):
            depth += 1
        elif s.startswith('#endif'):
            depth -= 1
            if depth == 0:
                return out
    raise ExtractError('%s: no #endif' % what)


def extract(src):
    rd = lambda f: open(os.path.join(src, f)).readlines()
    motor, systick, app = rd('motor.c'), rd('systick.c'), rd('ebike_app.c')
    # ISR0: the block after the three compare writes that holds the record call
    i0 = [i for i, l in enumerate(motor) if 'l2_isr0_record(&l2_ram,' in l]
    if len(i0) != 1:
        raise ExtractError('motor.c: l2_isr0_record(&l2_ram, ...) %d times' % len(i0))
    st = max(i for i in range(i0[0]) if motor[i].strip().startswith('#if'))
    isr0 = block(motor[st:], lambda l, first=[True]: first.pop() if first else False, 'motor.c ISR0 record block')
    if not any('l2_isr0_record(&l2_ram,' in l for l in isr0) or not any('DIAG_L2_REC' in l for l in isr0[:1]):
        raise ExtractError('motor.c: the ISR0 record block is not the DIAG_L2_REC one')
    i1 = [l for l in motor if 'l2_isr1_latch(&l2_ram,' in l]
    if len(i1) != 1:
        raise ExtractError('motor.c: l2_isr1_latch(&l2_ram, ...) %d times' % len(i1))
    isr1 = ['#if DIAG_L2_REC\n', i1[0], '#endif\n']
    # the pass: tq_lim_pass's inputs and its L2 / L2H blocks
    tq = func_body(systick, 'static void __attribute__((noinline)) tq_lim_pass(void)')
    pin = [l for l in tq if re.match(r'^\s+uint32_t fresh = tq_lim_fresh;', l)
           or re.match(r'^\s+in\.(id|iq|erps|fresh|enabled|brake) = ', l)]
    if len(pin) != 7:
        raise ExtractError('systick.c tq_lim_pass: %d input lines (want fresh and in.id/iq/erps/fresh/enabled/brake)' % len(pin))
    pin = [l.replace('uint32_t fresh = tq_lim_fresh;', 'uint32_t fresh = tq_lim_fresh; (void) fresh;') for l in pin]
    l2b = block(tq, lambda l: l.strip() == '#if DIAG_L2_REC', 'systick.c tq_lim_pass L2 block')
    l2hb = block(tq, lambda l: l.strip() == '#if DIAG_L2H', 'systick.c tq_lim_pass L2H block')
    if sum('l2_pass(&l2_ram, &li);' in l for l in l2b) != 1 or sum('l2h_pass(&l2h_ram,' in l for l in l2hb) != 1:
        raise ExtractError('systick.c: the L2 / L2H pass blocks changed')
    still = func_body(app, 'uint8_t diag_standstill(void)')
    for name, body in (('glue_isr0.inc', isr0), ('glue_isr1.inc', isr1), ('glue_pass_in.inc', pin),
                       ('glue_pass_l2.inc', l2b + l2hb), ('glue_still.inc', still)):
        open(os.path.join(src, name), 'w').write(''.join(body))


def prepare(ident, tag='', mutation=None):
    d = os.path.join(WORK, '%d%s' % (ident, ('-' + tag) if tag else ''))
    src = os.path.join(d, 'src')
    os.makedirs(src, exist_ok=True)
    for f in glob.glob(os.path.join(REPO, '*.h')) + [os.path.join(REPO, f) for f in COPIED]:
        if os.path.basename(f) == 'diag_variant.h':
            continue
        shutil.copyfile(f, os.path.join(src, os.path.basename(f)))
    open(os.path.join(src, 'diag_variant.h'), 'w').write(variant_header(VARIANTS[ident]))
    if mutation:
        f, old, new = mutation
        p = os.path.join(src, f)
        s = open(p).read()
        if s.count(old) != 1:
            raise ExtractError('mutation: %r found %d times in %s' % (old, s.count(old), f))
        open(p, 'w').write(s.replace(old, new))
    for f in glob.glob(os.path.join(d, '*.bin')) + glob.glob(os.path.join(d, 'glue_expect.txt')):
        os.remove(f)                    # (inside the generated work directory only)
    extract(src)
    return d


def build(d, ident):
    src = os.path.join(d, 'src')
    # the stack's linker symbols (the watermark): at the top of the SRAM the test maps at 0x20000000
    cmd = ['gcc', '-O1', '-g', '-w', '-D__arm__', '-DGLUE_ID=%d' % ident, '-fno-pie', '-no-pie',
           '-Wl,--defsym=__initial_sp=0x20004000', '-Wl,--defsym=stack_size=0x800',
           '-I', src, '-I', HERE, '-I', os.path.join(HERE, 'l2glue_stubs'), '-I', os.path.join(HERE, '..', 'lead_sim', 'stubs'),
           '-o', os.path.join(d, 'l2_glue_test'), os.path.join(HERE, 'l2_glue_test.c')] + [os.path.join(src, f) for f in LINKED]
    r = subprocess.run(cmd, capture_output=True, text=True)
    return r.returncode == 0, r.stderr


# ---- the cycle source (l2_glue_test.c / l2_test.c)
def cur1(c): return c & 0xFFF
def cur2(c): return (c >> 12) & 0xFFF
def cur3(c): return (c * 7 + 3) & 0xFFF
def ang(c): return ((c * 2654435761) & 0xFFFFFFFF) >> 16
def hall_of(c): return 1 + (c * 5) % 7
def en_of(c): return (c >> 1) & 1
def duty_of(c): return (c * 157 + 11) & 0xFF


def slot_text(txt, s):
    m = re.search(r'^slot %d \(flash .*?(?=^={10,}|\Z)' % s, txt, re.S | re.M)
    return m.group(0) if m else ''


def check_dumps(d):
    """decode.py on each dump the test wrote; every expectation compared. Returns a list of mismatches"""
    bad, cur, n = [], None, 0
    exp = open(os.path.join(d, 'glue_expect.txt')).read().splitlines()
    groups = []
    for l in exp:
        w = l.split()
        if w[0] == 'dump':
            groups.append((w[1], cur or []))
            cur = None
        else:
            cur = (cur or []) + [w]
    for name, wants in groups:
        out = os.path.join(d, 'dec_' + name)
        r = subprocess.run([sys.executable, '-I', os.path.join(HERE, 'decode.py'), os.path.join(d, name + '_region.bin'),
                            '--low', os.path.join(d, name + '_low.bin'), '--out', out], capture_output=True, text=True)
        txt = r.stdout + r.stderr
        open(os.path.join(d, 'decoded_%s.txt' % name), 'w').write(txt)
        if r.returncode != 0:
            bad.append('%s: decode.py exit %d' % (name, r.returncode))
            continue
        for w in wants:
            n += 1
            if w[0] == 'noslot':
                st = slot_text(txt, int(w[1]))
                if 'valid: YES' in st:
                    bad.append('%s: slot %s is valid, the test says it was never written' % (name, w[1]))
            elif w[0] == 'slot':
                s, score, erps, duty, target, trig, build = (int(w[i]) for i in (1, 3, 5, 7, 9, 11, 13))
                st = slot_text(txt, s)
                if 'WRONG' in st:
                    bad.append('%s slot %d: decode.py says %r' % (name, s, [l.strip() for l in st.splitlines() if 'WRONG' in l][0]))
                for want in ('valid: YES', 'L2 EVENT (form 0x4C32): build %d  trigger 5' % build,
                             'records 384 (194 up to the trigger pass, 190 after)',
                             'score %d counts' % score, 'erps %d  duty step %d  battery target %d' % (erps, duty, target),
                             'ADC bias Iu/Iv/Iw 2048 2050 2046  cordic_offset 128'):
                    if want not in st:
                        bad.append('%s slot %d: not printed: %r' % (name, s, want))
                ring = os.path.join(out, 'slot%d_l2_ring.csv' % s)
                if not os.path.exists(ring):
                    bad.append('%s slot %d: no ring written' % (name, s))
                    continue
                rows = list(csv.DictReader(open(ring)))
                if len(rows) != 384:
                    bad.append('%s slot %d: %d ring rows' % (name, s, len(rows)))
                    continue
                for i, row in enumerate(rows):
                    c = trig - 193 + i
                    got = tuple(int(row[k]) for k in ('k', 'raw_u', 'raw_v', 'raw_w', 'hall', 'drive_enabled', 'angle_q8_8', 'duty_step'))
                    want = (i - 194, cur1(c), cur2(c), cur3(c), hall_of(c), en_of(c), ang(c), duty_of(c))
                    if got != want:
                        bad.append('%s slot %d ring row %d: (k, u, v, w, hall, en, angle, duty) %s, cycle %d gives %s'
                                   % (name, s, i, got, c, want))
                        break
            elif w[0] == 'trip':
                form = int(w[2], 16)
                c = [int(x) for x in w[4:11]]
                line = ('hall cure, would have fired (assist not asked / asked): rule 1 (out of sequence) %d / %d  rule 2 '
                        '(early front) %d / %d  rule 4 (hold expired) %d / %d  re-syncs that differed %d' % tuple(c))
                if line not in txt:
                    bad.append('%s: the trip page\'s counters not printed as %r' % (name, line))
                if 'trip_valid: YES' not in txt:
                    bad.append('%s: no valid trip page' % name)
                # decode.py prints no form byte (it picks the layout by it: the counters line is printed for 0x37 / 0x38
                # only): byte 190 of a trip page place (the first two pages below the region) must be this image's form
                low = open(os.path.join(d, name + '_low.bin'), 'rb').read()
                forms = [low[k * 256 + 190] for k in (0, 1)]
                if form not in forms:
                    bad.append('%s: no trip page place with form 0x%02X (bytes 190: %s)' % (name, form, ['0x%02X' % x for x in forms]))
    return bad, n


def run_one(ident, tag='', mutation=None, quiet=False):
    try:
        d = prepare(ident, tag, mutation)
    except ExtractError as e:
        return False, 'extraction: %s' % e
    ok, err = build(d, ident)
    if not ok:
        return False, 'build failed: ' + err.strip().splitlines()[-1] if err.strip() else 'build failed'
    r = subprocess.run([os.path.join(d, 'l2_glue_test')], cwd=d, capture_output=True, text=True, timeout=600)
    open(os.path.join(d, 'l2_glue_test.log'), 'w').write(r.stdout + r.stderr)
    fails = [l.strip() for l in r.stdout.splitlines() if 'FAIL' in l]
    if r.returncode != 0:
        return False, 'test: ' + (fails[0] if fails else 'exit %d' % r.returncode)
    bad, n = check_dumps(d)
    if bad:
        return False, 'decode: ' + bad[0] + (' (+%d more)' % (len(bad) - 1) if len(bad) > 1 else '')
    return True, '%d expectations read back' % n


# ---- the mutations: (name, ids, file, old, new). The reviewer's ten (seven in diag.c's glue, three wiring - the third,
# NOLOAD, is the elf check below) and the motor session's own
L2 = (441, 445)
MUTATIONS = [
    ('R1 the slot from pick', L2, 'diag.c', '*slot = (uint8_t) (l2_ram.cap_slot & 1u);',
     '*slot = (uint8_t) (l2_save_pick(&l2_ram) & 1u);'),
    ('R1b K06: cap_slot = pick (foc_l2.h)', L2, 'foc_l2.h', 'L->cap_slot = (uint8_t) (pick - 1u);', 'L->cap_slot = (uint8_t) pick;'),
    ('R2 no wait for a freeze', L2, 'diag.c', '        if (l2_ram.pending || l2_ram.frz_done) return;\n', ''),
    ('R3 save_busy not cleared', L2, 'diag.c', '        l2_ram.save_busy = 0u;\n        l2_ram.cap_prep = 0u;\n',
     '        l2_ram.cap_prep = 0u;\n'),
    ('R4 slot 1\'s score from an invalid slot', L2, 'diag.c', 'if (diag_sv.slot_valid[1] && (*(const volatile uint16_t *)',
     'if (1 && (*(const volatile uint16_t *)'),
    ('R5 the display\'s slot argument', L2, 'diag.c', 'if (do_cap && !diag_l2_cap_begin(&diag_sv.slot)) diag_sv.want_capture = 0u;',
     'uint8_t glue_ign = 0u; if (do_cap && !diag_l2_cap_begin(&glue_ign)) diag_sv.want_capture = 0u;'),
    ('R6 the automatic save without the record', L2, 'diag.c', 'diag_save_start(&diag_sv, 1u, l2_cap, l2_slot, 0u, ui32_ms_counter);',
     'diag_save_start(&diag_sv, 1u, 0u, l2_slot, 0u, ui32_ms_counter);'),
    ('R7 trig_aux', L2, 'diag.c', 'h->trig_aux = L2_PRE;', 'h->trig_aux = L2_POST;'),
    ('W1 motor.c ISR0 arguments swapped (duty / hall)', L2, 'motor.c',
     'l2_isr0_record(&l2_ram, ui16_angle_for_id_prev_q8_8, (uint8_t) temp_duty_cycle, ui8_curr_hall_pattern, ui8_motor_enabled);',
     'l2_isr0_record(&l2_ram, ui16_angle_for_id_prev_q8_8, ui8_curr_hall_pattern, (uint8_t) temp_duty_cycle, ui8_motor_enabled);'),
    ('W2 Id for Iq into the pass', L2, 'systick.c', 'li.iq = in.iq;', 'li.iq = in.id;'),
    # the motor session's own
    ('O1 ISR1 latch I2 / I3 swapped', L2, 'motor.c', 'l2_isr1_latch(&l2_ram, I1, I2, I3);', 'l2_isr1_latch(&l2_ram, I1, I3, I2);'),
    ('O2 ISR0 enable from the app, not the cycle', L2, 'motor.c', '(uint8_t) temp_duty_cycle, ui8_curr_hall_pattern, ui8_motor_enabled);',
     '(uint8_t) temp_duty_cycle, ui8_curr_hall_pattern, 1u);'),
    ('O3 the pass\'s Iq from Id (tq_lim_pass input)', L2, 'systick.c',
     'in.iq = lead_trim_obs.iq_corr;\n    in.erps = ui16_motor_speed_erps;\n    in.erps_f = (uint16_t) erps_f;',
     'in.iq = lead_trim_obs.id_corr;\n    in.erps = ui16_motor_speed_erps;\n    in.erps_f = (uint16_t) erps_f;'),
    ('O4 cap_ring the other ring', L2, 'diag.c', 'l2_ram.cap_ring = l2_ram.best;', 'l2_ram.cap_ring = (uint8_t) (l2_ram.best ^ 1u);'),
    ('O5 l2_save_done never', L2, 'diag.c', 'if (l2_ram.save_busy && (r & DIAG_SAVE_R_CAP_OK)) l2_save_done(&l2_ram);',
     'if (0) l2_save_done(&l2_ram);'),
    ('O6 l2_save_done without CAP_OK', L2, 'diag.c', 'if (l2_ram.save_busy && (r & DIAG_SAVE_R_CAP_OK)) l2_save_done(&l2_ram);',
     'if (l2_ram.save_busy) l2_save_done(&l2_ram);'),
    ('O7 l2_boot not called', L2, 'diag.c', '        l2_boot(&l2_ram, &cleared);', '        cleared = 0u; (void) cleared;'),
    ('O8 the header from ring 0', L2, 'diag.c', 'const l2_evt_t *e = l2_cap_evt(&l2_ram);', 'const l2_evt_t *e = &l2_ram.evt[0];'),
    ('O9 the slot\'s form not written', L2, 'diag.c', '    t->form = L2_SLOT_FORM;\n', ''),
    ('O10 slot 1\'s score read from the wrong field', L2, 'diag.c', '200u + offsetof(l2_evt_t, score)', '200u + offsetof(l2_evt_t, erps)'),
    ('O11 the pass\'s duty', L2, 'systick.c', 'li.duty = (uint8_t) (ui16_g_duty_cycle >> 8);', 'li.duty = (uint8_t) (ui16_g_duty_cycle >> 7);'),
    ('O12 the pass\'s target', L2, 'systick.c', 'li.target = ui8_controller_adc_battery_current_target;', 'li.target = 1u;'),
    ('O13 the pass\'s speed', L2, 'systick.c', 'li.erps = in.erps;', 'li.erps = 100u;'),
    ('O14 the pass\'s enable from the brake', L2, 'systick.c', 'li.enabled = in.enabled;', 'li.enabled = in.brake;'),
    ('O15 the automatic save always slot 0', L2, 'diag.c', 'diag_save_start(&diag_sv, 1u, l2_cap, l2_slot, 0u, ui32_ms_counter);',
     'diag_save_start(&diag_sv, 1u, l2_cap, 0u, 0u, ui32_ms_counter);'),
    ('O16 slot1_ok kept after a cut slot 1 write', L2, 'diag.c',
     '        if (!diag_sv.slot_valid[1]) l2_ram.slot1_ok = 0u;  // a slot 1 write cut short: it holds no score any more\n', ''),
    ('O17 the clamp\'s mask: slot 1 forced', L2, 'diag.c', '*slot = (uint8_t) (l2_ram.cap_slot & 1u);', '*slot = (uint8_t) 1u;'),
    ('H1 the H pass: assist from the brake', (449, 453), 'systick.c',
     'l2h_pass(&l2h_ram, ui8_controller_adc_battery_current_target);', 'l2h_pass(&l2h_ram, ui8_brake_state);'),
    ('H2 the H counters not in the trip page', (449, 453), 'diag_store.c', 'l2h_record(&l2h_ram, t + DIAG_TRIP_L2H_OFFSET);', '(void) t;'),
]
# mutations shown to be equivalent (no reachable behaviour differs): listed with the reason, run, and reported apart
EQUIVALENT = {
    'O16 slot1_ok kept after a cut slot 1 write':
        'slot 1 is written only when the best beats slot 1\'s score (or slot 1 holds none); bests only rise within a '
        'power-on and a start re-reads slot 1 from flash, so a stale slot1_ok with the old, lower score picks slot 1 '
        'again exactly as slot1_ok 0 does',
}


def cmd_run(ids):
    allok = True
    for i in ids:
        ok, msg = run_one(i)
        print('l2_glue %d: %s  %s' % (i, 'OK' if ok else 'FAIL', msg))
        allok &= ok
    print('l2_glue: ALL OK' if allok else 'l2_glue: FAILED')
    return 0 if allok else 1


def cmd_mut():
    for i in sorted({i for m in MUTATIONS for i in m[1]}):
        ok, msg = run_one(i, 'mut')
        if not ok:
            print('l2_glue: the unmutated copy of %d fails: no mutant is run: %s' % (i, msg))
            return 1
    print('l2_glue: CONTROL passes: the unmutated copy of every id', flush=True)
    killed = survived = equiv_survived = errors = 0
    lines = []
    for name, ids, f, old, new in MUTATIONS:
        res = []
        for i in ids:
            ok, msg = run_one(i, 'mut', (f, old, new))
            res.append((i, ok, msg))
        alive = [r for r in res if r[1]]
        if any(r[2].startswith('extraction: mutation:') for r in res):
            errors += 1                 # the mutation was not applied: neither killed nor survived
            lines.append('ERROR     %-48s %s' % (name, res[0][2][:150]))
        elif not alive:
            killed += 1
            lines.append('killed    %-48s %s' % (name, res[0][2][:150]))
        elif name in EQUIVALENT:
            equiv_survived += 1
            lines.append('EQUIV     %-48s survives: %s' % (name, EQUIVALENT[name]))
        else:
            survived += 1
            lines.append('SURVIVED  %-48s on %s' % (name, ', '.join(str(r[0]) for r in alive)))
    for l in lines:
        print(l)
    print('l2_glue mutations: %d killed, %d survived, %d equivalent (named), %d not applied, of %d'
          % (killed, survived, equiv_survived, errors, len(MUTATIONS)))
    return 1 if (survived or errors) else 0


# ---- NOLOAD (the reviewer's third wiring mutation: .l2_ram not NOLOAD) on the elfs
def newest_elf(name):
    c = sorted(glob.glob(os.path.join(os.environ.get('OSF_REL') or os.path.join(REPO, 'build', 'tsdz8_for_GPIO_TEST', 'Release'), 'tsdz8-fw-*_*-%s.elf' % name)))
    return c[-1] if c else None


def elf_check(path):
    sec = subprocess.run([os.path.join(TOOLCHAIN, 'arm-none-eabi-readelf'), '-SW', path], capture_output=True, text=True).stdout
    m = re.search(r'\]\s+\.l2_ram\s+(\S+)\s+([0-9a-f]+)\s+[0-9a-f]+\s+([0-9a-f]+)\s+\S+\s+(\S*)', sec)
    if not m:
        return False, 'no .l2_ram section'
    typ, addr, size, flags = m.group(1), int(m.group(2), 16), int(m.group(3), 16), m.group(4)
    syms = {}
    for l in subprocess.run([os.path.join(TOOLCHAIN, 'arm-none-eabi-nm'), path], capture_output=True, text=True).stdout.splitlines():
        w = l.split()
        if len(w) == 3:
            syms[w[2]] = int(w[0], 16)
    if typ != 'NOBITS':
        return False, '.l2_ram is %s (flags %s), not NOBITS: it would be loaded' % (typ, flags)
    for a, b in (('__data_start', '__data_end'), ('__ram_code_start', '__ram_code_end'), ('__bss_start', '__bss_end')):
        if a not in syms or b not in syms:
            return False, 'no %s / %s' % (a, b)
        if addr < syms[b] and syms[a] < addr + size:
            return False, '.l2_ram 0x%08X+%d overlaps %s ... %s (the start-up code writes it)' % (addr, size, a, b)
    inside = [s for s in ('l2_ram', 'l2h_ram') if s in syms and addr <= syms[s] < addr + size]
    if not inside:
        return False, 'neither l2_ram nor l2h_ram in .l2_ram'
    return True, '.l2_ram NOBITS at 0x%08X, %d bytes, outside .data / .ram_code / .bss; holds %s' % (addr, size, ', '.join(inside))


def cmd_elf(selftest):
    allok = True
    for i, v in sorted(VARIANTS.items()):
        p = newest_elf(v['name'])
        if not p:
            print('l2_glue elf %d: no elf (%s)' % (i, v['name']))
            allok = False
            continue
        ok, msg = elf_check(p)
        print('l2_glue elf %d: %s  %s' % (i, 'OK' if ok else 'FAIL', msg))
        allok &= ok
    if selftest:
        p = newest_elf(VARIANTS[441]['name'])
        os.makedirs(WORK, exist_ok=True)
        t = os.path.join(WORK, 'noload_selftest.elf')
        subprocess.run([os.path.join(TOOLCHAIN, 'arm-none-eabi-objcopy'), '--set-section-flags', '.l2_ram=alloc,load,contents',
                        p, t], check=True, capture_output=True)
        ok, msg = elf_check(t)
        print('l2_glue elf selftest (441 with .l2_ram given contents, as without NOLOAD): %s  %s'
              % ('FAILS as it must' if not ok else 'PASSES - the check is blind', msg))
        allok &= not ok
    print('l2_glue elf: ALL OK' if allok else 'l2_glue elf: FAILED')
    return 0 if allok else 1


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    if argv[0] == 'run':
        return cmd_run([int(x) for x in argv[1:]] or [441, 445, 449, 453, 417, 421, 425, 429])
    if argv[0] == 'mut':
        return cmd_mut()
    if argv[0] == 'elf':
        return cmd_elf('--selftest' in argv)
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
