#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# tqrec_mut.py - M48: the mutants of the torque recorder (tq_rec.c) and of its command code in diag.c, each on a COPY:
# the repo's top-level .c / .h files and tools/diag's recorder test files copied into a new folder (no links), the one
# text replaced, tqrec_test built there by this Makefile's own rule and run, then tqrec_decode_test on its image. Every
# mutant must make one of them fail. The copies live under ~/.cache/osf-mutate (every tool's scratch) and are removed
# through safe_rm.remove_tree, the one way. Run from tools/diag:
#   python3 -I tqrec_mut.py [--keep]
import os, shutil, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm   # the one way a folder of ours is removed (AGENTS.md: resolved, no links, errors shown)
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
BASE = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
OUT = os.path.join(BASE, 'tqrecmut-%s-%d' % (time.strftime('%Y%m%d-%H%M%S'), os.getpid()))
DIAG_FILES = ('Makefile', 'tqrec_test.c', 'tqrec_frame_tu.c', 'tqrec_frame.h', 'tqrec_decode.py', 'tqrec_decode_test.py',
              'tqrec_fpage_test.c')
MUTANTS = [
    # diag.c: cmd 6
    ('kind-busy-after-unsaved', 'diag.c',
     '    if (diag_busy(diag_state)) return ANS_BUSY;\n    // a key never',
     '    if ((arg != tqrec.kind) && tqrec_unsaved()) return ANS_UNSAVED;\n    if (diag_busy(diag_state)) return ANS_BUSY;\n    // a key never'),
    ('kind-throws-segment', 'diag.c', 'if ((arg != tqrec.kind) && tqrec_unsaved() && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;', '(void) 0;'),
    ('kind-still-before-unsaved', 'diag.c',
     '    if ((arg != tqrec.kind) && tqrec_unsaved() && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;\n    if (!diag_standstill()) return ANS_NOT_STILL;',
     '    if (!diag_standstill()) return ANS_NOT_STILL;\n    if ((arg != tqrec.kind) && tqrec_unsaved() && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;'),
    # 473, review F1: RAW's standing half alone does not hold the kind; a pedalling half and every other segment do
    ('f1-no-exception', 'diag.c', ' && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;', ') return ANS_UNSAVED;'),
    ('f1-raw-any-half', 'diag.c', ' && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;', ' && !(tqrec.kind == TQREC_RAW)) return ANS_UNSAVED;'),
    ('f1-any-kind-no-half-b', 'diag.c', ' && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;', ' && !(tqrec.n[1] == 0u)) return ANS_UNSAVED;'),
    ('f1-half-a-not-b', 'diag.c', ' && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;', ' && !((tqrec.kind == TQREC_RAW) && (tqrec.n[0] == 0u))) return ANS_UNSAVED;'),
    ('f1-strokes-not-raw', 'diag.c', ' && !((tqrec.kind == TQREC_RAW) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;', ' && !((tqrec.kind == TQREC_STROKES) && (tqrec.n[1] == 0u))) return ANS_UNSAVED;'),
    ('f1-arm-keeps-ring', 'tq_rec.c', '    if (kind == tqrec.kind) return;         // the armed kind again: nothing\n',
     '    if (kind == tqrec.kind) return;         // the armed kind again: nothing\n    if (tqrec_unsaved()) { tqrec.kind = (uint8_t) kind; return; }\n'),
    ('kind-arg-4', 'diag.c', '(arg > TQREC_EDGES)) return ANS_UNKNOWN;', '(arg > 4u)) return ANS_UNKNOWN;'),
    # diag.c: SAVE arg 2
    ('save2-before-busy', 'diag.c',
     '        if (diag_busy(diag_state)) return ANS_BUSY;\n#if TQ_WAVE_REC\n        if (arg == 2u) return diag_rec_save();',
     '#if TQ_WAVE_REC\n        if (arg == 2u) return diag_rec_save();\n#endif\n        if (diag_busy(diag_state)) return ANS_BUSY;\n#if TQ_WAVE_REC'),
    ('save2-arg-3', 'diag.c', 'if (arg == 2u) return diag_rec_save();', 'if (arg == 3u) return diag_rec_save();'),
    ('save2-empty-accepted', 'diag.c', 'if (!tqrec_unsaved()) return ANS_NO_CAPTURE;', '(void) 0;'),
    ('save2-still-before-full', 'diag.c',
     '    if (!tqrec_fits()) {\n        tqrec_a.last_res = TQREC_RES_FULL;\n        return ANS_FULL;\n    }\n    if (!diag_standstill()) return ANS_NOT_STILL;',
     '    if (!diag_standstill()) return ANS_NOT_STILL;\n    if (!tqrec_fits()) {\n        tqrec_a.last_res = TQREC_RES_FULL;\n        return ANS_FULL;\n    }'),
    ('save2-full-not-shown', 'diag.c', 'tqrec_a.last_res = TQREC_RES_FULL;', '(void) 0;'),
    ('save2-also-ride-record', 'diag.c', '    diag_sv.phase = DIAG_REC_PHASE;\n',
     '    diag_sv.phase = DIAG_REC_PHASE;\n    diag_ride_seal();\n'),
    ('poll-failed-as-saved', 'diag.c', '(r == TQREC_DONE_OK) ? ST_SAVED : ST_SAVE_FAILED', 'ST_SAVED'),
    ('poll-phase-kept', 'diag.c', '    diag_sv.phase = 0u;\n    diag_state = (r == TQREC_DONE_OK)', '    diag_state = (r == TQREC_DONE_OK)'),
    ('task-falls-through', 'diag.c', '        diag_rec_poll();\n        return;\n', '        diag_rec_poll();\n'),
    # tq_rec.c
    ('arm-same-kind-empties', 'tq_rec.c', '    if (kind == tqrec.kind) return;         // the armed kind again: nothing\n', ''),
    ('done-no-block-count', 'tq_rec.c', '        A->blocks++;\n        A->last_len = A->hdr.dur;', '        A->last_len = A->hdr.dur;'),
    ('done-no-result', 'tq_rec.c', '        A->last_res = (uint8_t) (TQREC_RES_WRITTEN + A->sv_cut);', '        (void) 0;'),
    ('done-no-length', 'tq_rec.c', '        A->last_len = A->hdr.dur;\n        A->last_res', '        A->last_res'),
    ('cut-not-flagged', 'tq_rec.c', '{ tqrec_drop(); cut = 1u; }', '{ tqrec_drop(); }'),
    ('epoch-not-above', 'tq_rec.c', '        e = (e + 1u) & 0xFFFFu;', '        e = e & 0xFFFFu;'),
    # 473, review F9: above 0xFFFF the new epoch is 1, never 0
    ('f9-epoch-wraps-to-0', 'tq_rec.c', '        e = (e + 1u) & 0xFFFFu;', '        e = e + 1u;'),
    # 473, review F2: a FAILED STROKES Save gives the segment back as it was
    ('f2-no-undo', 'tq_rec.c', '    if (!ok && u) {', '    if (0) {'),
    ('f2-undo-no-n0', 'tq_rec.c', '        r->n[0] = A->sv_n0;', '        (void) 0;'),
    ('f2-undo-no-window', 'tq_rec.c', '        if (u & 2u) r->pwin = TQREC_WINDOW - 1u;\n', ''),
    ('f2-undo-not-full-window', 'tq_rec.c', '((r->paused & r->pfull) << 1)', '(r->paused << 1)'),
    ('f2-window-reset-instead', 'tq_rec.c', '    if (!ok && u) {', '    if (!ok && u) {\n        r->pw = r->w[0]; r->pwin = 0; r->pfull = 0;\n    }\n    if (0) {'),
    # 473, review F6: diag_flash_page refuses the recorder's code pages (tqrec_fpage_test, diag.c's text)
    ('f6-no-guard', 'diag.c', '    if ((addr >= TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE)) return false;', ''),
    ('f6-one-page-short', 'diag.c', '(addr < TQREC_AREA_BASE)) return false;', '(addr < TQREC_AREA_BASE - 256u)) return false;'),
    ('f6-reaches-the-area', 'diag.c', '(addr < TQREC_AREA_BASE)) return false;', '(addr <= TQREC_AREA_BASE)) return false;'),
    ('f6-starts-late', 'diag.c', '((addr >= TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE))', '((addr > TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE))'),
    ('empty-area-page-skipped', 'tq_rec.c', 'A->sv_step = (A->area == TQREC_EMPTY) ? 0u : 1u;', 'A->sv_step = 1u;'),
    ('no-standstill-between-pages', 'tq_rec.c', '    if (!still) return tqrec_done(0);\n', '    (void) still;\n'),
    ('no-ecc-check', 'tq_rec.c', ', 256u) && diag_flash_read_ok();', ', 256u);'),
    ('guard-end-inclusive', 'tq_rec.c', '(addr >= TQREC_AREA_END) || (addr & 255u)) return 0u;', '(addr > TQREC_AREA_END) || (addr & 255u)) return 0u;'),
    # hub condition (i), 2026-12-09: a mutant on each bound of THE guard (0x1000C3xx accepted; 0x10010200 accepted above)
    ('guard-accepts-C3xx', 'tq_rec.c', 'if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END)', 'if ((addr < TQREC_AREA_BASE - 256u) || (addr >= TQREC_AREA_END)'),
    ('guard-accepts-code-pages', 'tq_rec.c', 'if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END)', 'if ((addr < TQREC_CODE_BASE) || (addr >= TQREC_AREA_END)'),
    # hub condition (iii): the boot reading of the area page
    ('boot-erased-by-first-byte', 'tq_rec.c', '    while ((i < 256u) && (ap[i] == 0xFFu)) i++;', '    if (ap[0] == 0xFFu) i = 256u;'),
    ('boot-area-no-crc', 'tq_rec.c', '                || !tqrec_crc_ok(ap, TQREC_AREA_CRC, ap, 0, a16[TQREC_AREA_CRC / 2u])) return;', '                ) return;'),
    ('walk-any-epoch', 'tq_rec.c', '(h->epoch != A->epoch) || ', ''),
    # the review of 465 (F11): its two surviving mutants
    ('walk-ignores-the-kind', 'tq_rec.c', '                || ((uint32_t) (h->kind - 1u) > 2u) || (p + np', '                || (p + np'),
    ('walk-ignores-the-sequence', 'tq_rec.c', ' || (h->seq != A->blocks + 1u)\n', '\n'),
    ('walk-no-crc', 'tq_rec.c', '                || !tqrec_crc_ok((const uint8_t *) h, TQREC_H_CRC, (const uint8_t *) h + TQREC_HDR, h->len, h->crc)) return;',
     '                ) return;'),
    ('page5-not-ready-0', 'tq_rec.c', '{ b = (uint32_t) -1; v[4] = 100; }', '{ v[4] = 100; }'),
    ('page5-segment-0', 'tq_rec.c', '    else if (!d) d = 1u;', '    else if (0) d = 1u;'),
    ('page5-present-0', 'tq_rec.c', '    v[0] = 1;\n', '    v[0] = (int16_t) (A->sv_step == 0u);\n'),
    ('strokes-pause-late', 'tq_rec.c', '(r->still_per >= TQREC_PAUSE_AFTER)', '(r->still_per >= TQREC_PAUSE_AFTER + 5u)'),
    ('strokes-no-wrap-flag', 'tq_rec.c', '{ n = TQREC_STROKES_CAP; tqrec.wrapped = 1u; }', '{ n = TQREC_STROKES_CAP; }'),
    ('strokes-window-unrotated', 'tq_rec.c', '    if (r->rot) tqrec_rotate();\n}', '}'),
    ('raw-one-half', 'tq_rec.c', 'uint32_t h = (ev & TQREC_EV_CAD) ? 1u : 0u;', 'uint32_t h = 0u;'),
    ('edges-partial-drop', 'tq_rec.c', 'r->n[0] = (uint16_t) (r->n[0] - tqrec_rsz(c));', 'r->n[0] = (uint16_t) (r->n[0] - 4u);'),
    ('edges-held-not-dropped', 'tq_rec.c', '        if ((c != 0u) && (c != 0xFFu)) r->held_ms -= c;\n', ''),
    ('edges-mean-off', 'tq_rec.c', 'for (int32_t i = 7; i >= 0; i--) {', 'for (int32_t i = 7; i >= 1; i--) {'),
    ('queue-lost-not-marked', 'tq_rec.c', '        if (r->go && !r->hold) r->lost = 1u;', '        (void) 0;'),
    ('queue-lost-in-freeze', 'tq_rec.c', '        if (r->go && !r->hold) r->lost = 1u;', '        if (r->go) r->lost = 1u;'),
    ('queue-overwrites', 'tq_rec.c', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) { tqrec_qlost = 1u; return; }', 'if (0) { tqrec_qlost = 1u; return; }'),
    ('queue-one-short', 'tq_rec.c', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) {', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q - 1u) {'),
    ('queue-one-a-pass', 'tq_rec.c', '    while (tqrec_qr != tqrec_qw) {', '    if (tqrec_qr != tqrec_qw) {'),
    ('lost-not-in-header', 'tq_rec.c', ' | (r->lost << 2)', ''),
    ('gap-not-waited', 'tq_rec.c', '(uint32_t) (now_ms - A->sv_last_ms) < DIAG_SAVE_PAGE_GAP_MS)', '(uint32_t) (now_ms - A->sv_last_ms) < 1u)'),
    # guarantee (d): page 5 during a block Save
    ('p5-free-shows-the-save', 'tq_rec.c', 'v[3] = (int16_t) tqrec_free();', 'v[3] = (int16_t) (tqrec_free() - (r->hold ? A->sv_np : 0u));'),
    ('p5-free-per-kind', 'tq_rec.c', 'v[3] = (int16_t) tqrec_free();', 'v[3] = (int16_t) (tqrec_free() / tqrec_pages(tqrec_cap()));'),
    ('p5-free-one-less', 'tq_rec.c', 'v[3] = (int16_t) tqrec_free();', 'v[3] = (int16_t) (tqrec_free() ? tqrec_free() - 1u : 0u);'),
    ('p5-fill-shows-the-save', 'tq_rec.c', '(a == TQREC_VALID) ? A->next - 1u : 0u)', '(a == TQREC_VALID) ? A->next - 1u + (r->hold ? A->sv_step : 0u) : 0u)'),
    # the erase mailbox (the hub's ruling of 2026-12-09, condition 4: the magic, the complement, the check value)
    ('erase-magic-not-checked', 'tq_rec.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key & 0xFFFFu) == (TQREC_ERASE_KEY & 0xFFFFu)) {'),
    ('erase-magic-low-byte', 'tq_rec.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key & 0x00FFFFFFu) == (TQREC_ERASE_KEY & 0x00FFFFFFu)) {'),
    ('erase-complement-not-checked', 'tq_rec.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key >> 16) == TQREC_ERASE_MAGIC) {'),
    ('erase-complement-one-bit', 'tq_rec.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key | 0x8000u) == TQREC_ERASE_KEY) {'),
    ('erase-any-key', 'tq_rec.c', 'if (key == TQREC_ERASE_KEY) {', 'if (key) {'),
    ('erase-check-not-compared', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()', '(ap != 0) && diag_flash_read_ok()'),
    ('erase-check-in-order', 'tq_rec.c', 'diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc', 'diag_crc(0xFFFF, ap, 256u) == m->crc'),
    ('erase-check-half-page', 'tq_rec.c', 'diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc', 'diag_crc(0xFFFF, ap + 128, 128u) == m->crc'),
    ('erase-ecc-ignored', 'tq_rec.c', '128u) == m->crc) && diag_flash_read_ok()) {', '128u) == m->crc)) {'),
    ('erase-not-still', 'tq_rec.c', 'a = !still ? TQREC_ERASE_NOT_STILL :', 'a = (still & 0u) ? TQREC_ERASE_NOT_STILL :'),
    ('erase-while-saving', 'tq_rec.c', '(saving ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED)', '((saving & 0u) ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED)'),
    ('erase-mbox-kept', 'tq_rec.c', '    m->key = 0;\n    m->crc = 0;\n', '    m->crc = 0;\n'),
    ('erase-mbox-kept-on-refusal', 'tq_rec.c', '    m->key = 0;\n    m->crc = 0;\n', '    if (a == TQREC_ERASE_DONE) { m->key = 0; m->crc = 0; }\n'),
    ('erase-check-kept', 'tq_rec.c', '    m->key = 0;\n    m->crc = 0;\n', '    m->key = 0;\n'),
    ('erase-no-readback', 'tq_rec.c', 'if (ok && diag_flash_read_ok() && (A->area == TQREC_EMPTY)) {', 'if (ok) {'),
    ('erase-next-kept', 'tq_rec.c', '                    A->next = 1u;\n                    A->blocks = 0;\n', '                    A->blocks = 0;\n'),
    ('erase-page-1', 'tq_rec.c', 'uint32_t ok = tqrec_flash(TQREC_AREA_BASE, 0);', 'uint32_t ok = tqrec_flash(TQREC_AREA_BASE + 256u, 0);'),
    ('erase-wrong-reason', 'tq_rec.c', '(saving ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED)', '(saving ? TQREC_ERASE_SAVING : TQREC_ERASE_FAILED)'),
    # the hub's ruling of 2026-12-09, item 1: check values 0 and 0xFFFF, an erased and a not-ready page
    ('erase-check-zero-accepted', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '((diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) || !m->crc) && diag_flash_read_ok()'),
    ('erase-check-ffff-accepted', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '((diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) || (m->crc == 0xFFFFu)) && diag_flash_read_ok()'),
    ('erase-check-zero-refused', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && m->crc && diag_flash_read_ok()'),
    ('erase-check-ffff-refused', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && (m->crc != 0xFFFFu) && diag_flash_read_ok()'),
    ('erase-erased-page-refused', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && (A->area != TQREC_EMPTY) && diag_flash_read_ok()'),
    ('erase-not-ready-refused', 'tq_rec.c', '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && (A->area != TQREC_NOT_READY) && diag_flash_read_ok()'),
    ('erase-check-init-0', 'tq_rec.c', 'diag_crc(diag_crc(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc',
     'diag_crc(diag_crc(0, ap + 128, 128u), ap, 128u) == m->crc'),
    # the reply level (the hub's ten stand-in assumptions): diag.c's diag_frame / diag_page, diag_store.c's diag_seq_check
    ('reply-page-before-execute', 'diag.c',
     '    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);\n    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n    int16_t v[DIAG_PAGE_VALUES];\n    diag_page(page, v);\n',
     '    int16_t v[DIAG_PAGE_VALUES];\n    diag_page(page, v);\n    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);\n    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n'),
    ('reply-busy-not-answered', 'diag.c', '    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n', ''),
    ('reply-save-state-not-5', 'diag.c', '    diag_sv.phase = DIAG_REC_PHASE;\n    diag_state = ST_SAVING;\n', '    diag_sv.phase = DIAG_REC_PHASE;\n'),
    ('reply-auto-save-not-busy', 'diag.c', 'return (st == ST_SAVING) || (diag_sv.phase != 0u);     // M33', 'return (st == ST_SAVING);     // M33'),
    ('reply-erase-while-saving', 'diag.c', 'tqrec_erase_poll(diag_standstill(), diag_sv.phase != 0u);', 'tqrec_erase_poll(diag_standstill(), 0u);'),
    ('reply-save0-nothing-accepted', 'diag.c', 'if (!do_sum && !do_cap) return ANS_NO_CAPTURE;', '(void) 0;'),
    ('reply-notready-runs', 'diag_store.c',
     '            q->stored_seq = seq;\n            return DIAG_SEQ_REFUSE;\n        }\n        return DIAG_SEQ_REPEAT;\n    }\n    if (!q->base_taken) {',
     '            q->stored_seq = seq;\n            return DIAG_SEQ_EXECUTE;\n        }\n        return DIAG_SEQ_REPEAT;\n    }\n    if (!q->base_taken) {'),
    ('reply-first-command-runs', 'diag_store.c', 'return is_command ? DIAG_SEQ_REFUSE : DIAG_SEQ_REPEAT;', 'return is_command ? DIAG_SEQ_EXECUTE : DIAG_SEQ_REPEAT;'),
    ('reply-first-page-waits', 'tq_rec.c', 'A->sv_last_ms = now_ms - DIAG_SAVE_PAGE_GAP_MS;', 'A->sv_last_ms = now_ms;'),
]


def run_pg(cmd, timeout):
    """cmd in its OWN process group; on the timeout the whole group is killed (no child left behind) and the result is
    returncode 124 with 'timeout' set. (returncode, stdout, timed_out)"""
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        out, _ = p.communicate(timeout=timeout)
        return p.returncode, out, False
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        out, _ = p.communicate()
        return 124, out, True


def remove(d, root):
    """d removed through safe_rm.remove_tree (inside root, resolved, no links, errors shown); a refusal stops the run"""
    if not safe_rm.remove_tree(d, root):
        raise SystemExit('tqrec_mut: the removal of %s was REFUSED or failed (above): stopped' % d)


def main():
    keep = '--keep' in sys.argv
    jobs = []
    for name, fn, old, new in MUTANTS:
        src = open(os.path.join(REPO, fn)).read()
        if src.count(old) != 1:
            print('tqrec_mut: %s: the text to mutate is found %d times in %s - the mutant list is stale' % (name, src.count(old), fn))
            return 2
    killed, alive = [], []
    # the timeout's own check: a command with a child that would outlive it; after the kill no process of its group is left
    rc, out, to = run_pg(['sh', '-c', 'sleep 120 & echo $!; sleep 120'], 1.0)
    child = int(out.split()[0]) if out.split() else 0
    time.sleep(0.2)
    alive_child = child and os.path.exists('/proc/%d' % child) and open('/proc/%d/stat' % child).read().split()[2] != 'Z'
    if not to or rc != 124 or not child or alive_child:
        print('tqrec_mut: the timeout does not kill the whole process group (child %d alive %s): no mutant is run' % (child, alive_child))
        return 1
    # the timeout per test: a few times the unmutated test's own time (a mutant that loops is CAUGHT, 'killed by timeout')
    base = os.path.join(HERE, 'tqrec_test')
    r = subprocess.run(['make', '-s', '-C', HERE, 'tqrec_test'], capture_output=True, text=True)
    if r.returncode:
        print('tqrec_mut: the unmutated tqrec_test does not build:\n' + (r.stdout + r.stderr)[-2000:])
        return 1
    t0 = time.time()
    rc, out, to = run_pg([base], 600)
    t_base = time.time() - t0
    if rc or to:
        print('tqrec_mut: the unmutated tqrec_test fails (exit %d): no mutant is run' % rc)
        return 1
    TIMEOUT = max(10.0, 5.0 * t_base)
    print('tqrec_mut: the unmutated tqrec_test takes %.1f s; the timeout per test %.0f s' % (t_base, TIMEOUT))
    try:
        return run_mutants(keep, TIMEOUT, killed, alive)
    finally:
        if not keep and os.path.lexists(OUT):
            remove(OUT, BASE)


def run_mutants(keep, TIMEOUT, killed, alive):
    for name, fn, old, new in MUTANTS:
        d = os.path.join(OUT, name)
        remove(d, OUT)
        os.makedirs(os.path.join(d, 'tools', 'diag'))
        for f in os.listdir(REPO):
            p = os.path.join(REPO, f)
            if (f.endswith('.c') or f.endswith('.h')) and os.path.isfile(p) and not os.path.islink(p):
                shutil.copy2(p, d)
        for f in DIAG_FILES:
            shutil.copy2(os.path.join(HERE, f), os.path.join(d, 'tools', 'diag'))
        src = open(os.path.join(d, fn)).read()
        open(os.path.join(d, fn), 'w').write(src.replace(old, new))
        td = os.path.join(d, 'tools', 'diag')
        rc, out, to = run_pg(['make', '-s', '-C', td, 'tqrec_test', 'tqrec_fpage_test1'], 600)
        if rc:
            print('tqrec_mut: %s does not compile:\n%s' % (name, out[-2000:]))
            return 1
        img = os.path.join(td, 'tqrec_test.img')
        # 473: diag_flash_page's guard first (diag.c's text), then the recorder
        rc, out, to = run_pg([os.path.join(td, 'tqrec_fpage_test1')], TIMEOUT)
        why = ['tqrec_fpage_test: ' + l for l in out.splitlines() if l.startswith('FAIL')]
        if rc == 0:
            rc, out, to = run_pg([os.path.join(td, 'tqrec_test'), img], TIMEOUT)
            why = [l for l in out.splitlines() if l.startswith('FAIL')]
        if to:
            why = ['killed by timeout (%.0f s): tqrec_test did not end' % TIMEOUT]
            if os.path.exists(img): os.remove(img)
        if rc == 0 and os.path.exists(img):
            rc, out2, to2 = run_pg([sys.executable, '-I', os.path.join(td, 'tqrec_decode_test.py'), img], TIMEOUT)
            why = ['killed by timeout (%.0f s): tqrec_decode_test did not end' % TIMEOUT] if to2 else \
                  ['tqrec_decode_test: ' + l for l in out2.splitlines() if l.startswith('FAIL')]
        if rc:
            killed.append(name)
            print('tqrec_mut: %-28s killed  (%s)' % (name, (why[0] if why else 'exit %d' % rc)[:130]))
        else:
            alive.append(name)
            print('tqrec_mut: %-28s ALIVE' % name)
        if not keep:
            remove(d, OUT)
    print('tqrec_mut: %d mutants, %d killed%s' % (len(MUTANTS), len(killed), (', ALIVE: ' + ' '.join(alive)) if alive else ''))
    return 1 if alive else 0


if __name__ == '__main__':
    sys.exit(main())
