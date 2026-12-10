#!/usr/bin/env python3
# l2_mut.py - M42 parts R and A: text mutations of foc_l2.h, each built into l2_test ahead of the real header;
# each must fail a check. (Part H's are tools/feel_sim/hall_shadow_mut.py.)
import os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
SRC = open(os.path.join(REPO, 'foc_l2.h')).read()
MUTS = [
    ('K06: cap_slot = pick', '    L->cap_slot = (uint8_t) (pick - 1u);', '    L->cap_slot = (uint8_t) pick;'),
    ('index not checked before the store', '    if (idx >= L2_RING_N) idx = 0u;                 // the index checked BEFORE', '    // (removed)                 // the index checked BEFORE'),
    ('no wrap after the store',  '    idx++;\n    if (idx >= L2_RING_N) idx = 0u;\n', '    idx++;\n'),
    ('freeze one record early',  '#define L2_POST             190u', '#define L2_POST             189u'),
    ('no flip at the freeze',    '            L->r_run = (uint8_t) (L->r_run ^ 1u);\n', ''),
    ('frz_idx before the advance', '            L->frz_idx = (uint16_t) idx;            // its oldest record', '            L->frz_idx = (uint16_t) (idx ? idx - 1u : L2_RING_N - 1u);'),
    ('hall bits shifted',        '(hall << 12)', '(hall << 11)'),
    ('enabled bit dropped',      '((en & 1u) << 28)', '0u'),
    ('duty bits 4-6 shifted',    '((duty & 0x70u) << 25)', '((duty & 0x70u) << 24)'),
    ('duty bit 7 dropped',       '((duty & 0x80u) << 8)', '0u'),
    ('duty bits 0-3 dropped',    '((duty & 0x0Fu) << 12)', '0u'),
    ('angle shifted',            '(angle << 16)', '(angle << 15)'),
    ('currents 2 / 3 swapped',   'L->meta_w[1] | L->lat[2];', 'L->meta_w[1] | L->lat[1];'),
    ('meta word 1 not refreshed', "    L->meta_w[1] = ((duty & 0x0Fu) << 12) | (angle << 16);\n", ''),
    ('this ISR0\'s meta, not the previous one\'s', 'r[0] = L->meta_w[0] |',
     'r[0] = ((hall << 12) | ((duty & 0x80u) << 8) | ((en & 1u) << 28) | ((duty & 0x70u) << 25)) |'),
    ('no brake condition',       'if (!in->target || in->brake ||', 'if (!in->target ||'),
    ('no assist condition',      'if (!in->target || in->brake ||', 'if (in->brake ||'),
    ('erps low edge',            '(in->erps < L2_ERPS_LO)', '(in->erps <= L2_ERPS_LO)'),
    ('erps high edge',           '(in->erps >= L2_ERPS_HI)', '(in->erps > L2_ERPS_HI)'),
    ('0.5 s off by one',         '(L->on_passes <= L2_ON_PASSES)', '(L->on_passes < L2_ON_PASSES)'),
    ('no fresh condition',       'uint32_t on = in->enabled && in->fresh;', 'uint32_t on = in->enabled;'),
    ('no previous-pass condition', '    if (!on || !prev_ok) return 0;', '    if (!on) return 0;'),
    ('floor inclusive',          'if (score < (int32_t) floor) return 0;', 'if (score <= (int32_t) floor) return 0;'),
    ('no duty clause',           'if ((int32_t) in->duty - (int32_t) d2 > 1) {', 'if (0) {'),
    ('duty clause over one pass', 'if ((int32_t) in->duty - (int32_t) d2 > 1) {', 'if ((int32_t) in->duty - (int32_t) d1 > 1) {'),
    ('duty clause allows 2',     'if ((int32_t) in->duty - (int32_t) d2 > 1) {', 'if ((int32_t) in->duty - (int32_t) d2 > 2) {'),
    ('duty failures not counted', '        if (L->cnt_duty != 0xFFFFu) L->cnt_duty++;\n', ''),
    ('rising target not counted', '        if (L->cnt_target != 0xFFFFu) L->cnt_target++;\n', ''),
    ('rising target stops it',   '        if (L->cnt_target != 0xFFFFu) L->cnt_target++;\n    }', '        if (L->cnt_target != 0xFFFFu) L->cnt_target++;\n        return 0;\n    }'),
    ('over-floor not counted',   '    if (L->over_floor != 0xFFFFu) L->over_floor++;\n', ''),
    ('a lower score freezes',    'if ((L->best != 0xFFu) && (score <= L->best_score)) return 0;', 'if (0) return 0;'),
    ('no pending check',         'if (L->pending || L->save_busy ||', 'if (L->save_busy ||'),
    ('no Save check',            'if (L->pending || L->save_busy ||', 'if (L->pending ||'),
    ('no re-arm wait',           '(L->frozen_any && ((uint32_t) (in->ms - L->last_freeze_ms) < L2_REARM_MS))', '0'),
    ('missed not counted',       '        if (L->missed != 0xFFFFu) L->missed++;\n', ''),
    ('best moved at the trigger', '    L->pending_score = (int16_t) score;         // the best stays', '    L->best = (uint8_t) (L->r_run ^ 1u); L->best_score = (int16_t) score; L->pending_score = (int16_t) score;         // the best stays'),
    ('freeze not taken as best', '        L->best = ring;                         // the old best', '        // L->best = ring;                         // the old best'),
    ('score not taken at the freeze', '        L->best_score = L->pending_score;\n', ''),
    ('header: wrong mean',       '    e->iq_mean = in->iq;', '    e->iq_mean = iq_prev;'),
    ('header: no frz_idx',       '        L->evt[ring].frz_idx = L->frz_idx;\n', ''),
    ('fall counted as an event', '    int32_t score = dq / 8;                     // the law\'s counts', '    int32_t score = (dq < 0 ? -dq : dq) / 8;'),
    ('histogram speed band /50', '(uint32_t) (in->erps - L2_ERPS_LO) / 40u', '(uint32_t) (in->erps - L2_ERPS_LO) / 41u'),
    ('histogram current band 199', '(m < 200) ? 0u', '(m < 199) ? 0u'),
    ('histogram band from the old mean', '        int32_t m = in->iq / 8;', '        int32_t m = iq_prev / 8;'),
    ('histogram bin edge',       '192, 256, 384, 512, 768 };', '192, 256, 384, 500, 768 };'),
    ('histogram not saturating', 'if (!L->save_busy && (*h != 0xFFFFu)) (*h)++;', 'if (!L->save_busy) (*h)++;'),
    ('histogram counts during a Save', 'if (!L->save_busy && (*h != 0xFFFFu)) (*h)++;', 'if (*h != 0xFFFFu) (*h)++;'),
    ('pick: an unsaved best not slot 0', '    if (!L->best_saved) return 1u;', '    if (!L->best_saved) return 2u;'),
    ('pick: slot 1 on an equal score', '(L->best_score > L->slot1_score)', '(L->best_score >= L->slot1_score)'),
    ('pick: slot 1 when it holds one', '!L->slot1_ok || (L->best_score', '(L->best_score'),
    ('pick: no best, a slot', '    if (L->best > 1u) return 0u;\n    if (!L->best_saved)', '    if (!L->best_saved)'),
    ('done: slot 0 not marked', '        L->best_saved = 1u;\n    } else {', '    } else {'),
    ('done: slot 1 score not kept', '        L->slot1_score = L->best_score;', ''),
    ('boot: marker not checked', '    if ((L->marker != L2_MARKER) || !l2_kept_ok(L)) {', '    if (1) {'),
    # the image reviewer's finding (2026-12-09): every kept selector checked at boot, every use site masked
    ('THE SHIPPED 830a323: no boot check, freeze unmasked', [('    if ((L->marker != L2_MARKER) || !l2_kept_ok(L)) {', '    if (L->marker != L2_MARKER) {'),
      ('uint8_t ring = (uint8_t) ((L->r_run ^ 1u) & 1u);', 'uint8_t ring = (uint8_t) (L->r_run ^ 1u);')], None),
    ('boot: kept record not checked', '    if ((L->marker != L2_MARKER) || !l2_kept_ok(L)) {', '    if (L->marker != L2_MARKER) {'),
    ('boot: r_run not checked',  '    if (L->r_run > 1u) return 0u;', ''),
    ('boot: r_idx not checked',  '    if (L->r_idx >= L2_RING_N) return 0u;', ''),
    ('boot: best_saved not checked', '    if (L->best_saved > 1u) return 0u;', ''),
    ('boot: cap_slot not checked', '(L->cap_slot > 1u) || (L->cap_ring > 1u)', '(L->cap_ring > 1u)'),
    ('boot: cap_ring not checked', '(L->cap_slot > 1u) || (L->cap_ring > 1u)', '(L->cap_slot > 1u)'),
    ('boot: best not checked',   '        if (L->best > 1u) return 0u;', ''),
    ('boot: best ring field not checked', '        if (L->evt[L->best].ring != L->best) return 0u;', ''),
    ('boot: best frz_idx not checked', '        if (L->evt[L->best].frz_idx >= L2_RING_N) return 0u;', ''),
    ('boot: reject not counted', '            rej = (uint32_t) L->kept_rej + 1u;', '            rej = (uint32_t) L->kept_rej;'),
    ('boot: count lost at a reject', '        L->kept_rej = (uint16_t) rej;\n', ''),
    ('freeze: ring not masked',  'uint8_t ring = (uint8_t) ((L->r_run ^ 1u) & 1u);', 'uint8_t ring = (uint8_t) (L->r_run ^ 1u);'),
    ('Save: event index not masked', '&L->evt[L->cap_ring & 1u]', '&L->evt[L->cap_ring]'),
    ('Save: ring index not masked', 'L->ring[L->cap_ring & 1u]', 'L->ring[L->cap_ring]'),
    ('boot: no running-ring fix', '        if (L->best != 0xFFu) L->r_run = (uint8_t) ((L->best ^ 1u) & 1u);', ''),
    ('boot: pending kept',       '        L->r_post = 0u;                         // a freeze cut short', '        // a freeze cut short'),
    ('boot: floor not set',      '    L->floor = L2_FLOOR_DEFAULT;', ''),
]
out = os.path.join(HERE, 'out_l2mut')
os.makedirs(out, exist_ok=True)
survived = []
for name, a, b in [('CONTROL', [], None)] + MUTS:          # the control first: nothing mutated, and it must pass
    m = SRC
    for x, y in (a if isinstance(a, list) else [(a, b)]):   # a list: several edits together
        if m.count(x) != 1: sys.exit('mutation %r: anchor found %d times' % (name, m.count(x)))
        m = m.replace(x, y)
    open(os.path.join(out, 'foc_l2.h'), 'w').write(m)
    exe = os.path.join(out, 'l2_test')
    r = subprocess.run(['gcc', '-O2', '-w', '-DDIAG_HOST', '-I', out, '-I', REPO, '-I', HERE, '-o', exe,
                        os.path.join(HERE, 'l2_test.c')], capture_output=True, text=True)
    if r.returncode:
        if name == 'CONTROL': sys.exit('l2_mut: the unmutated copy does not build: no mutant is run\n' + r.stderr)
        print('%-36s killed (does not compile)' % name); continue
    p = subprocess.run([exe], capture_output=True, text=True, timeout=120)
    n = p.stdout.count('  FAIL ')
    if name == 'CONTROL':
        if p.returncode or ('PASS:' not in p.stdout): sys.exit('l2_mut: the unmutated copy fails: no mutant is run\n' + p.stdout[-2000:])
        print('l2_mut: CONTROL passes: the unmutated copy', flush=True); continue
    if p.returncode < 0: print('%-36s killed (crashed, signal %d)' % (name, -p.returncode)); continue
    ok = (p.returncode == 0) and ('PASS:' in p.stdout)
    print('%-36s %s' % (name, 'SURVIVED' if ok else 'killed (%d failing checks)' % n))
    if ok: survived.append(name)
sys.exit(1 if survived else 0)
