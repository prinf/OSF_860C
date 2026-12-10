#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# tqrec_mut.py - M48: the mutants of the recorder (tq_rec.c, rec_store.c) and of its command code in diag.c, each on a COPY:
# the repo's top-level .c / .h files and tools/diag's recorder test files copied into a new folder (no links), the one
# text replaced, tqrec_test built there by this Makefile's own rule and run, (the decoders' mutants: make tqrec_mut). Every
# mutant must make it fail. The copies live under ~/.cache/osf-mutate (every tool's scratch) and are removed
# through safe_rm.remove_tree, the one way. Run from tools/diag:
#   python3 -I tqrec_mut.py [--keep]
import os, shutil, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm   # the one way a folder of ours is removed (AGENTS.md: resolved, no links, errors shown)
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
BASE = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
OUT = os.path.join(BASE, 'tqrecmut-%s-%d' % (time.strftime('%Y%m%d-%H%M%S'), os.getpid()))
DIAG_FILES = ('Makefile', 'tqrec_test.c', 'tqrec_frame_tu.c', 'tqrec_frame.h', 'tqrec_fpage_test.c')
MUTANTS = [
    # (G1-0: cmd 6 REC_KIND, RAW, EDGES and page 5 are retired - their 25 mutants went with them)
    # diag.c: SAVE arg 2
    ('save2-before-busy', 'diag.c',
     '        if (diag_busy(diag_state)) return ANS_BUSY;\n#if TQ_WAVE_REC\n        if (arg == 2u) return diag_rec_save();',
     '#if TQ_WAVE_REC\n        if (arg == 2u) return diag_rec_save();\n#endif\n        if (diag_busy(diag_state)) return ANS_BUSY;\n#if TQ_WAVE_REC'),
    ('save2-arg-3', 'diag.c', 'if (arg == 2u) return diag_rec_save();', 'if (arg == 3u) return diag_rec_save();'),
    ('save2-empty-accepted', 'diag.c', 'if (!tqrec_unsaved()) return ANS_NO_CAPTURE;', '(void) 0;'),
    ('save2-also-ride-record', 'diag.c', '    diag_sv.phase = DIAG_REC_PHASE;\n',
     '    diag_sv.phase = DIAG_REC_PHASE;\n    diag_ride_seal();\n'),
    ('poll-failed-as-saved', 'diag.c', '(r == TQREC_DONE_OK) ? ST_SAVED : ST_SAVE_FAILED', 'ST_SAVED'),
    ('poll-phase-kept', 'diag.c', '    diag_sv.phase = 0u;\n    diag_state = (r == TQREC_DONE_OK)', '    diag_state = (r == TQREC_DONE_OK)'),
    ('task-falls-through', 'diag.c', '        diag_rec_poll();\n        return;\n', '        diag_rec_poll();\n'),
    ('save2-still-before-full', 'diag.c',
     '    if (!rec_fits()) return ANS_FULL;\n    if (!diag_standstill()) return ANS_NOT_STILL;',
     '    if (!diag_standstill()) return ANS_NOT_STILL;\n    if (!rec_fits()) return ANS_FULL;'),
    # tq_rec.c: the ring and the Save's two ends
    ('record-half-written', 'tq_rec.c', 'uint8_t *p = r->rec; ', 'uint8_t *p = &tqrec_ring[r->w]; '),
    ('record-a-byte-short', 'tq_rec.c', 'memcpy(&tqrec_ring[r->w], p, TQREC_PERIOD);', 'memcpy(&tqrec_ring[r->w], p, TQREC_PERIOD - 1u);'),
    ('grow-past-the-ring', 'tq_rec.c', 'if (n >= TQREC_STROKES_CAP) n = TQREC_STROKES_CAP;', '(void) 0;'),
    ('f2-undo-no-n0', 'tq_rec.c', '        r->n = r->sv_n0;', '        (void) 0;'),
    ('f2-undo-no-window', 'tq_rec.c', '        if (r->sv_undo) r->pwin = TQREC_WINDOW - 1u;\n', ''),
    ('f2-undo-not-full-window', 'tq_rec.c', '(uint8_t) (r->paused & r->pfull)', 'r->paused'),
    ('f2-ring-freed-on-a-failure', 'tq_rec.c', 'if (a == TQREC_DONE_OK) {', 'if (a != TQREC_RUNNING) {'),
    ('done-ring-kept', 'tq_rec.c', 'if (a == TQREC_DONE_OK) {\n        tqrec_empty();', 'if (a == TQREC_DONE_OK) {\n        (void) 0;'),
    ('done-still-held', 'tq_rec.c', '    if (a != TQREC_RUNNING) r->hold = 0;\n', ''),
    ('cut-not-flagged', 'tq_rec.c', '{ tqrec_drop(); cut = 1u; }', '{ tqrec_drop(); }'),
    ('lost-not-in-header', 'tq_rec.c', '(r->lost ? TQREC_F_LOST : 0u)', '0u'),
    ('flags-swapped', 'tq_rec.c', '((cut ? TQREC_F_CUT : 0u) | (r->lost ? TQREC_F_LOST : 0u))', '((cut ? TQREC_F_LOST : 0u) | (r->lost ? TQREC_F_CUT : 0u))'),
    ('header-no-recipe', 'tq_rec.c', '    h->recipe = TQREC_STROKES;\n', ''),
    ('header-no-source', 'tq_rec.c', '    h->source = TQREC_SRC_STROKES;\n', ''),
    ('header-trig-ms', 'tq_rec.c', 'now_ms - h->dur * 100u;', 'now_ms;'),
    # rec_store.c: the boot scan, the header, the Save
    ('scan-any-form', 'rec_store.c', '(h->form != TQREC_FORM) || ', ''),
    ('scan-any-header-length', 'rec_store.c', ' || (h->hdr_len != TQREC_HDR)\n', '\n'),
    ('scan-any-epoch', 'rec_store.c', '(h->epoch != A->epoch) || ', ''),
    ('scan-any-magic', 'rec_store.c', '    if ((h->magic != TQREC_BLOCK_MAGIC) || ', '    if ('),
    ('scan-past-the-end', 'rec_store.c', '(p + np > TQREC_AREA_PAGES)', '(p + np > TQREC_AREA_PAGES + 1u)'),
    ('scan-last-page-refused', 'rec_store.c', '(p + np > TQREC_AREA_PAGES)', '(p + np >= TQREC_AREA_PAGES)'),
    ('scan-no-crc', 'rec_store.c', 'if (!np || (diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, TQREC_H_CRC), (const uint8_t *) h + TQREC_HDR, h->data_len) != h->crc)', 'if (!np'),
    ('scan-stops-at-a-gap', 'rec_store.c', '{ np = 1u; continue; }', 'break;'),
    ('scan-time-not-bounded', 'rec_store.c', '        if (sum >= TQREC_AREA_PAGES) { A->area = TQREC_NOT_READY; return; }', '        (void) sum;'),
    ('scan-one-bad-header-is-not-ready', 'rec_store.c', 'if (sum >= TQREC_AREA_PAGES)', 'if (sum >= TQREC_AREA_PAGES - 1u)'),
    ('save-no-data', 'rec_store.c', 'if (!A->hdr.data_len || (np', 'if ((np'),
    ('save-more-than-free', 'rec_store.c', '|| (np > rec_free()) ||', '||'),
    ('save-one-page-more', 'rec_store.c', '|| (np > rec_free()) ||', '|| (np > rec_free() + 1u) ||'),
    ('save-not-the-last-page', 'rec_store.c', '|| (np > rec_free()) ||', '|| (np >= rec_free()) ||'),
    ('save-into-not-ready', 'rec_store.c', '|| (np > rec_free()) ||', '|| (np > (uint32_t) (TQREC_AREA_PAGES - A->next)) ||'),
    ('save-no-index-left', 'rec_store.c', ' || (A->index == 255u)) np = 0;', ') np = 0;'),
    ('save-refused-runs', 'rec_store.c', 'if (!A->sv_np || (s >', 'if ((s >'),
    ('save-steps-past-its-end', 'rec_store.c', 'if (!A->sv_np || (s > A->sv_np + 1u)) return', 'if (!A->sv_np) return'),
    ('slice-of-0', 'rec_store.c', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf + TQREC_HDR, rec_fill(0));', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf + TQREC_HDR, rec_fill(0)); (void) diag_slice(0, tqrec_buf, 0u);'),
    ('slice-over-a-page', 'rec_store.c', 'diag_slice(0xFFFF, ap, TQREC_AREA_CRC)', '(diag_slice(0xFFFF, ap, TQREC_AREA_CRC + 3u), diag_slice(0xFFFF, ap, TQREC_AREA_CRC))'),
    ('scan-index-any-session', 'rec_store.c', 'if ((h->session == session) && (h->index > A->index))', '(void) session; if (h->index > A->index)'),
    ('scan-index-the-last', 'rec_store.c', 'if ((h->session == session) && (h->index > A->index))', 'if (h->session == session)'),
    ('area-any-form', 'rec_store.c', ' || (ap[TQREC_A_FORM] != TQREC_FORM)) return;', ') return;'),
    ('area-no-crc', 'rec_store.c', '(diag_slice(0xFFFF, ap, TQREC_AREA_CRC) != a16[TQREC_AREA_CRC / 2u]) || ', ''),
    ('not-ready-fits', 'rec_store.c', '(A->area == TQREC_NOT_READY) ? 0u : ', ''),
    ('index-255-fits', 'rec_store.c', '(rec_free() && (A->index < 255u))', '(rec_free())'),
    ('index-not-kept', 'rec_store.c', '    A->index = A->hdr.index;\n', ''),
    ('append-point-not-moved', 'rec_store.c', '    A->next = (uint8_t) (A->next + A->sv_np);\n', ''),
    ('done-no-block-count', 'rec_store.c', '    A->blocks++;\n        A->index = A->hdr', '    A->index = A->hdr'),
    ('header-no-build', 'rec_store.c', '    h->build = DIAG_BUILD_ID;\n', ''),
    ('no-standstill-between-pages', 'rec_store.c', '        if (!still) return TQREC_DONE_FAIL;\n', '        (void) still;\n'),
    ('data-crc-short', 'rec_store.c', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m);', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m - 1u);'),
    # tq_rec.c and rec_store.c, as the recorder before them
    ('epoch-not-above', 'rec_store.c', '        e = (e + 1u) & 0xFFFFu;', '        e = e & 0xFFFFu;'),
    # 473, review F9: above 0xFFFF the new epoch is 1, never 0
    ('f9-epoch-wraps-to-0', 'rec_store.c', '        e = (e + 1u) & 0xFFFFu;', '        e = e + 1u;'),
    # 473, review F2: a FAILED STROKES Save gives the segment back as it was
    # 473, review F6: diag_flash_page refuses the recorder's code pages (tqrec_fpage_test, diag.c's text)
    ('f6-no-guard', 'diag.c', '    if ((addr >= TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE)) return false;', ''),
    ('f6-one-page-short', 'diag.c', '(addr < TQREC_AREA_BASE)) return false;', '(addr < TQREC_AREA_BASE - 256u)) return false;'),
    ('f6-reaches-the-area', 'diag.c', '(addr < TQREC_AREA_BASE)) return false;', '(addr <= TQREC_AREA_BASE)) return false;'),
    ('f6-starts-late', 'diag.c', '((addr >= TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE))', '((addr > TQREC_CODE_BASE) && (addr < TQREC_AREA_BASE))'),
    ('empty-area-page-skipped', 'rec_store.c', 'A->sv_step = (A->area == TQREC_EMPTY) ? 0u : 1u;', 'A->sv_step = 1u;'),
    ('no-ecc-check', 'rec_store.c', 'tqrec_buf, 256u) || !diag_flash_read_ok()) return', 'tqrec_buf, 256u)) return'),
    ('guard-end-inclusive', 'rec_store.c', '(addr >= TQREC_AREA_END) || (addr & 255u)) return 0u;', '(addr > TQREC_AREA_END) || (addr & 255u)) return 0u;'),
    # hub condition (i), 2026-12-09: a mutant on each bound of THE guard (0x1000C3xx accepted; 0x10010200 accepted above)
    ('guard-accepts-C3xx', 'rec_store.c', 'if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END)', 'if ((addr < TQREC_AREA_BASE - 256u) || (addr >= TQREC_AREA_END)'),
    ('guard-accepts-code-pages', 'rec_store.c', 'if ((addr < TQREC_AREA_BASE) || (addr >= TQREC_AREA_END)', 'if ((addr < TQREC_CODE_BASE) || (addr >= TQREC_AREA_END)'),
    # hub condition (iii): the boot reading of the area page
    ('boot-erased-by-first-byte', 'rec_store.c', '    while ((i < 256u) && (ap[i] == 0xFFu)) i++;', '    if (ap[0] == 0xFFu) i = 256u;'),
    # the review of 465 (F11): its two surviving mutants
    ('strokes-pause-late', 'tq_rec.c', '(r->still_per >= TQREC_PAUSE_AFTER)', '(r->still_per >= TQREC_PAUSE_AFTER + 5u)'),
    ('strokes-window-unrotated', 'tq_rec.c', '    if (r->rot) tqrec_rotate();\n}', '}'),
    ('queue-lost-not-marked', 'tq_rec.c', '        if (r->go && !r->hold) r->lost = 1u;', '        (void) 0;'),
    ('queue-lost-in-freeze', 'tq_rec.c', '        if (r->go && !r->hold) r->lost = 1u;', '        if (r->go) r->lost = 1u;'),
    ('queue-overwrites', 'tq_rec.c', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) { tqrec_qlost = 1u; return; }', 'if (0) { tqrec_qlost = 1u; return; }'),
    ('queue-one-short', 'tq_rec.c', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) {', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q - 1u) {'),
    ('queue-one-a-pass', 'tq_rec.c', '    while (tqrec_qr != tqrec_qw) {', '    if (tqrec_qr != tqrec_qw) {'),
    ('gap-not-waited', 'rec_store.c', '(uint32_t) (now_ms - A->sv_last_ms) < DIAG_SAVE_PAGE_GAP_MS)', '(uint32_t) (now_ms - A->sv_last_ms) < 1u)'),
    # the erase mailbox (the hub's ruling of 2026-12-09, condition 4: the magic, the complement, the check value)
    ('erase-area-kept-ready', 'rec_store.c', '                A->area = TQREC_NOT_READY;\n                return;', '                return;'),
    ('erase-check-kept-over-a-new-request', 'rec_store.c', '        A->er = REC_ER_NONE;            // no request', '        // no request'),
    ('erase-in-one-pass', 'rec_store.c', '                A->er = REC_ER_CHECKED;\n                return;', '                A->er = tqrec_flash(TQREC_AREA_BASE, 0) ? REC_ER_DONE : REC_ER_BAD;\n                A->area = TQREC_NOT_READY;\n                return;'),
    ('erase-answered-done-on-a-failure', 'rec_store.c', '? REC_ER_DONE : REC_ER_BAD;', '? REC_ER_DONE : REC_ER_DONE;'),
    ('save-page-in-the-checksum-pass', 'rec_store.c', '    A->sv_sub = REC_SV_PAGE;\n    return TQREC_RUNNING;\n}', '    A->sv_sub = REC_SV_PAGE;\n    return rec_save_step(now_ms, still);\n}'),
    ('save-pass-failure-not-seen', 'rec_store.c', '        A->sv_sub = REC_SV_BAD;', '        A->sv_sub = REC_SV_CHECK;'),
    ('save-sub-kept', 'rec_store.c', '    A->sv_sub = 0;                       // REC_SV_MAKE\n', ''),
    ('erase-magic-not-checked', 'rec_store.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key & 0xFFFFu) == (TQREC_ERASE_KEY & 0xFFFFu)) {'),
    ('erase-magic-low-byte', 'rec_store.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key & 0x00FFFFFFu) == (TQREC_ERASE_KEY & 0x00FFFFFFu)) {'),
    ('erase-complement-not-checked', 'rec_store.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key >> 16) == TQREC_ERASE_MAGIC) {'),
    ('erase-complement-one-bit', 'rec_store.c', 'if (key == TQREC_ERASE_KEY) {', 'if ((key | 0x8000u) == TQREC_ERASE_KEY) {'),
    ('erase-any-key', 'rec_store.c', 'if (key == TQREC_ERASE_KEY) {', 'if (key) {'),
    ('erase-check-not-compared', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()', '(ap != 0) && diag_flash_read_ok()'),
    ('erase-check-in-order', 'rec_store.c', 'diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc', 'diag_slice(0xFFFF, ap, 256u) == m->crc'),
    ('erase-check-half-page', 'rec_store.c', 'diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc', 'diag_slice(0xFFFF, ap + 128, 128u) == m->crc'),
    ('erase-ecc-ignored', 'rec_store.c', '128u) == m->crc) && diag_flash_read_ok()) {', '128u) == m->crc)) {'),
    ('erase-not-still', 'rec_store.c', 'a = !still ? TQREC_ERASE_NOT_STILL :', 'a = (still & 0u) ? TQREC_ERASE_NOT_STILL :'),
    ('erase-while-saving', 'rec_store.c', '(saving ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED)', '((saving & 0u) ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED)'),
    ('erase-mbox-kept', 'rec_store.c', '    m->key = 0;\n    m->crc = 0;\n', '    m->crc = 0;\n'),
    ('erase-mbox-kept-on-refusal', 'rec_store.c', '    m->key = 0;\n    m->crc = 0;\n', '    if (a == TQREC_ERASE_DONE) { m->key = 0; m->crc = 0; }\n'),
    ('erase-check-kept', 'rec_store.c', '    m->key = 0;\n    m->crc = 0;\n', '    m->key = 0;\n'),
    ('erase-no-readback', 'rec_store.c', 'if ((er == REC_ER_DONE) && diag_flash_read_ok() && (A->area == TQREC_EMPTY)) {', 'if (er == REC_ER_DONE) {'),
    ('erase-next-kept', 'rec_store.c', '            A->next = 1u;\n            A->blocks = 0;\n', '            A->blocks = 0;\n'),
    ('erase-page-1', 'rec_store.c', 'tqrec_flash(TQREC_AREA_BASE, 0) ?', 'tqrec_flash(TQREC_AREA_BASE + 256u, 0) ?'),
    ('erase-wrong-reason', 'rec_store.c', '(saving ? TQREC_ERASE_SAVING : TQREC_ERASE_CHANGED)', '(saving ? TQREC_ERASE_SAVING : TQREC_ERASE_FAILED)'),
    # the hub's ruling of 2026-12-09, item 1: check values 0 and 0xFFFF, an erased and a not-ready page
    ('erase-check-zero-accepted', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '((diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) || !m->crc) && diag_flash_read_ok()'),
    ('erase-check-ffff-accepted', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '((diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) || (m->crc == 0xFFFFu)) && diag_flash_read_ok()'),
    ('erase-check-zero-refused', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && m->crc && diag_flash_read_ok()'),
    ('erase-check-ffff-refused', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && (m->crc != 0xFFFFu) && diag_flash_read_ok()'),
    ('erase-erased-page-refused', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && (A->area != TQREC_EMPTY) && diag_flash_read_ok()'),
    ('erase-not-ready-refused', 'rec_store.c', '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && diag_flash_read_ok()',
     '(diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc) && (A->area != TQREC_NOT_READY) && diag_flash_read_ok()'),
    ('erase-check-init-0', 'rec_store.c', 'diag_slice(diag_slice(0xFFFF, ap + 128, 128u), ap, 128u) == m->crc',
     'diag_crc(diag_crc(0, ap + 128, 128u), ap, 128u) == m->crc'),
    # the reply level (the hub's ten stand-in assumptions): diag.c's diag_frame / diag_page, diag_store.c's diag_seq_check
    # (reply-page-before-execute: no page shows what a command changes until page 6 - E3 brings the mutant back)
    ('reply-busy-not-answered', 'diag.c', '    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n', ''),
    ('reply-save-state-not-5', 'diag.c', '    diag_sv.phase = DIAG_REC_PHASE;\n    diag_state = ST_SAVING;\n', '    diag_sv.phase = DIAG_REC_PHASE;\n'),
    ('reply-auto-save-not-busy', 'diag.c', 'return (st == ST_SAVING) || (diag_sv.phase != 0u);     // M33', 'return (st == ST_SAVING);     // M33'),
    ('reply-erase-while-saving', 'diag.c', 'tqrec_erase_poll(diag_standstill(), diag_sv.phase != 0u);', 'tqrec_erase_poll(diag_standstill(), 0u);'),
    ('reply-save0-nothing-accepted', 'diag.c', 'if (!do_sum && !do_cap) return ANS_NO_CAPTURE;', '(void) 0;'),
    ('reply-notready-runs', 'diag_store.c',
     '            q->stored_seq = seq;\n            return DIAG_SEQ_REFUSE;\n        }\n        return DIAG_SEQ_REPEAT;\n    }\n    if (!q->base_taken) {',
     '            q->stored_seq = seq;\n            return DIAG_SEQ_EXECUTE;\n        }\n        return DIAG_SEQ_REPEAT;\n    }\n    if (!q->base_taken) {'),
    ('reply-first-command-runs', 'diag_store.c', 'return is_command ? DIAG_SEQ_REFUSE : DIAG_SEQ_REPEAT;', 'return is_command ? DIAG_SEQ_EXECUTE : DIAG_SEQ_REPEAT;'),
    ('reply-first-page-waits', 'rec_store.c', 'A->sv_last_ms = now_ms - DIAG_SAVE_PAGE_GAP_MS;', 'A->sv_last_ms = now_ms;'),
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
    # the control first: nothing mutated, in a copy as a mutant's, and it must pass
    for name, fn, old, new in [('CONTROL', MUTANTS[0][1], '', '')] + MUTANTS:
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
        if name == 'CONTROL':
            if rc:
                print('tqrec_mut: the unmutated copy fails: no mutant is run (%s)' % (why[0] if why else 'exit %d' % rc))
                return 1
            print('tqrec_mut: CONTROL passes: the unmutated copy', flush=True)
        elif rc:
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
