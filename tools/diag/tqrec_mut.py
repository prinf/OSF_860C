#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# tqrec_mut.py - the mutants of the guided recordings (rec_ring, rec_engine, rec_store and diag.c's command code), each on a COPY:
# the repo's top-level .c / .h files and tools/diag's recorder test files copied into a new folder (no links), the one
# text replaced, its tests built there by this Makefile's own rules and run (the decoders' mutants: make tqrec_mut). Every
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
DIAG_FILES = ('Makefile', 'tqrec_test.c', 'rec_card_test.c', 'rec_host.h', 'tqrec_frame_tu.c', 'tqrec_frame.h', 'tqrec_fpage_test.c',
              'recmodel/recmodel.c', 'recmodel/recmodel.h', 'recmodel/sha256')
TESTS = ('tqrec_fpage_test1', 'rec_card_test', 'tqrec_test')       # in this order, until one fails (the last takes longest)
# diag_frame: the page after the command's execution (as it is), and before it
PAGE_LAST = "#if TQ_WAVE_REC\n    if ((fresh == DIAG_SEQ_EXECUTE) && (cmd >= REC_CMD_ARM)) {      // the long request: its length is the command's\n        diag_answer = rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_busy(diag_state));\n    } else\n#endif\n    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);\n    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n    int16_t v[DIAG_PAGE_VALUES];\n    diag_page(page, v);\n"
PAGE_FIRST = "    int16_t v[DIAG_PAGE_VALUES];\n    diag_page(page, v);\n#if TQ_WAVE_REC\n    if ((fresh == DIAG_SEQ_EXECUTE) && (cmd >= REC_CMD_ARM)) {      // the long request: its length is the command's\n        diag_answer = rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_busy(diag_state));\n    } else\n#endif\n    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);\n    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n"
MUTANTS = [
    # diag.c: the wire
    ('save2-accepted', 'diag.c', '        if (arg == 2u) return ANS_UNKNOWN; ', '        (void) 0; '),
    ('save2-after-busy', 'diag.c', '#if TQ_WAVE_REC\n        if (arg == 2u) return ANS_UNKNOWN;          // M48\'s block Save, retired: a card saves itself\n#endif\n        if (diag_busy(diag_state)) return ANS_BUSY;\n',
     '        if (diag_busy(diag_state)) return ANS_BUSY;\n        if (arg == 2u) return ANS_UNKNOWN;\n'),
    ('command-run-again', 'diag.c', 'if ((fresh == DIAG_SEQ_EXECUTE) && (cmd >= REC_CMD_ARM)) {', 'if (cmd >= REC_CMD_ARM) {'),
    ('command-cmd-6-too', 'diag.c', '(cmd >= REC_CMD_ARM)) {', '(cmd >= REC_CMD_ARM - 1u)) { if (cmd == 6u) diag_answer = 0u; else'),
    ('command-length-off', 'diag.c', 'rec_command(rx, rx_len - 3u,', 'rec_command(rx, rx_len - 4u,'),
    ('command-no-standstill', 'diag.c', 'rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(),', 'rec_command(rx, rx_len - 3u, ui32_ms_counter, 1u,'),
    ('command-saving-phase-only', 'diag.c', 'rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_busy(diag_state));', 'rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_sv.phase != 0u);'),
    ('page6-as-page-5', 'diag.c', '    case REC_PAGE:\n', '    case REC_PAGE: case 5:\n'),
    ('page6-saving-never', 'diag.c', 'rec_page6(v, ui32_ms_counter, diag_busy(diag_state));', 'rec_page6(v, ui32_ms_counter, 0u);'),
    ('poll-phase-kept', 'diag.c', '    if (own) diag_sv.phase = 0u;\n    return 0u;', '    (void) own;\n    return 0u;'),
    ('poll-phase-not-set', 'diag.c', '        diag_sv.phase = DIAG_REC_PHASE;\n        return 1u;', '        return 1u;'),
    ('poll-phase-cleared-always', 'diag.c', '    if (own) diag_sv.phase = 0u;\n', '    (void) own;\n    diag_sv.phase = 0u;\n'),
    ('poll-other-save-not-seen', 'diag.c', 'diag_standstill(), diag_sv.phase != 0u)) {', 'diag_standstill(), 0u)) {'),
    ('poll-always-still', 'diag.c', 'if (rec_poll(ui32_ms_counter, diag_standstill(),', 'if (rec_poll(ui32_ms_counter, 1u,'),
    # rec_engine.c: ARM and DROP
    ('arm-length', 'rec_engine.c', '(n == 4u + REC_ARM_BYTES) && !rx[1]', '(n >= 4u + REC_ARM_BYTES) && !rx[1]'),
    ('arm-arg', 'rec_engine.c', '(n == 4u + REC_ARM_BYTES) && !rx[1]', '(n == 4u + REC_ARM_BYTES)'),
    ('drop-length', 'rec_engine.c', '(rx[0] == REC_CMD_DROP) && (n == 4u)', '(rx[0] == REC_CMD_DROP) && (n >= 4u)'),
    ('cmd-9-is-drop', 'rec_engine.c', '(rx[0] == REC_CMD_DROP) && (n == 4u)', '(rx[0] >= REC_CMD_DROP) && (n == 4u)'),
    ('arm-from-1', 'rec_engine.c', 'if ((R->state >= REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;', 'if ((R->state > REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;'),
    ('arm-in-saving', 'rec_engine.c', 'if ((R->state >= REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;', 'if ((R->state >= REC_DELAY) && (R->state < REC_SAVING)) return REC_ANS_CARD;'),
    ('arm-not-from-saved', 'rec_engine.c', 'if ((R->state >= REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;', 'if ((R->state >= REC_DELAY) && (R->state <= REC_SAVED)) return REC_ANS_CARD;'),
    ('arm-busy-before-card', 'rec_engine.c', '    if ((R->state >= REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;\n    if (saving', '    if (saving) return REC_ANS_BUSY;\n    if ((R->state >= REC_DELAY) && (R->state <= REC_SAVING)) return REC_ANS_CARD;\n    if (saving'),
    ('arm-before-the-zero', 'rec_engine.c', 'if (saving || !tqrec_app_values(&h)) return', '(void) tqrec_app_values(&h); if (saving) return'),
    ('arm-while-saving', 'rec_engine.c', 'if (saving || !tqrec_app_values(&h)) return', 'if ((saving & 0u) || !tqrec_app_values(&h)) return'),
    ('arm-while-moving', 'rec_engine.c', '    if (!still) return REC_ANS_NOT_STILL;\n', '    (void) still;\n'),
    ('arm-not-ready-late', 'rec_engine.c', '    if (tqrec_a.area == TQREC_NOT_READY) return REC_ANS_FULL;\n', ''),
    ('arm-still-before-busy', 'rec_engine.c', '    if (saving || !tqrec_app_values(&h)) return', '    if (!still) return REC_ANS_NOT_STILL;\n    if (saving || !tqrec_app_values(&h)) return'),
    ('arm-param-before-ready', 'rec_engine.c', '    if (tqrec_a.area == TQREC_NOT_READY) return REC_ANS_FULL;\n    uint32_t bytes = rec_window(p);\n    if (!bytes) return REC_ANS_PARAM;\n', '    uint32_t bytes = rec_window(p);\n    if (!bytes) return REC_ANS_PARAM;\n    if (tqrec_a.area == TQREC_NOT_READY) return REC_ANS_FULL;\n'),
    ('arm-param-after-room', 'rec_engine.c', '    if (!bytes) return REC_ANS_PARAM;\n    if (!rec_fits() || (rec_pages(bytes) > rec_free())) return REC_ANS_FULL;\n', '    if (!rec_fits() || (rec_pages(bytes) > rec_free())) return REC_ANS_FULL;\n    if (!bytes) return REC_ANS_PARAM;\n'),
    ('arm-room-one-page', 'rec_engine.c', '(rec_pages(bytes) > rec_free())) return', '(rec_pages(bytes) > rec_free() + 1u)) return'),
    ('arm-room-exact-refused', 'rec_engine.c', '(rec_pages(bytes) > rec_free())) return', '(rec_pages(bytes) >= rec_free())) return'),
    ('arm-index-255', 'rec_engine.c', 'if (!rec_fits() || (rec_pages(bytes)', 'if ((rec_pages(bytes)'),
    ('arm-result-kept', 'rec_engine.c', '    R->result = 0;\n    R->tries', '    R->tries'),
    ('arm-tries-kept', 'rec_engine.c', '    R->tries = 0;\n', ''),
    ('arm-retried-kept', 'rec_engine.c', '    R->retried = 0;\n', ''),
    ('arm-no-delay', 'rec_engine.c', 'if (p[1]) rec_enter(REC_DELAY, now_ms);', 'if (0) rec_enter(REC_DELAY, now_ms);'),
    ('window-trigger', 'rec_engine.c', 'if (p[8] || mode ||', 'if (mode ||'),
    ('window-mode', 'rec_engine.c', 'if (p[8] || mode ||', 'if (p[8] || (mode & 0u) ||'),
    ('window-pre', 'rec_engine.c', '|| p[6] || p[15] || !p[7]', '|| p[15] || !p[7]'),
    ('window-end-flag', 'rec_engine.c', '|| p[6] || p[15] || !p[7]', '|| p[6] || !p[7]'),
    ('window-any-recipe', 'rec_engine.c', '(rec_recipes[i].id != p[4]) || ', ''),
    ('window-sampled', 'rec_engine.c', '        if (src != REC_SRC_FORMATTER) return 0;                         // E3: STROKES alone\n', '        (void) src;\n'),
    ('window-period', 'rec_engine.c', '(p[5] > rec_recipes[i].pmax)', '(p[5] == 255u)'),
    ('drop-any-arg', 'rec_engine.c', '    if (arg > 1u) return REC_ANS_UNKNOWN;\n', ''),
    ('drop-in-saving', 'rec_engine.c', '    if (s == REC_SAVING) return REC_ANS_BUSY;\n', ''),
    ('drop-pending-arg-0', 'rec_engine.c', '    if ((s == REC_PENDING) && !arg) return REC_ANS_CARD;\n', ''),
    ('drop-pending-never', 'rec_engine.c', '(s == REC_PENDING) && !arg)', '(s == REC_PENDING))'),
    ('drop-recording-kept', 'rec_engine.c', '(s <= REC_PENDING)) {\n        rec_ring_stop', '(s < REC_PENDING)) {\n        rec_ring_stop'),
    ('drop-rings-on', 'rec_engine.c', '        rec_ring_stop();\n        R->result = REC_R_DROPPED;', '        R->result = REC_R_DROPPED;'),
    ('drop-no-result', 'rec_engine.c', '        R->result = REC_R_DROPPED;\n', ''),
    ('drop-of-saved', 'rec_engine.c', '(s <= REC_PENDING)) {\n        rec_ring_stop', '(s <= REC_SAVED)) {\n        rec_ring_stop'),
    # rec_engine.c: the states
    ('delay-a-second-more', 'rec_engine.c', 'if (t >= R->arm[1] * 1000u) rec_begin(now_ms);', 'if (t >= R->arm[1] * 1000u + 1000u) rec_begin(now_ms);'),
    ('delay-a-ms-more', 'rec_engine.c', 'if (t >= R->arm[1] * 1000u) rec_begin(now_ms);', 'if (t > R->arm[1] * 1000u) rec_begin(now_ms);'),
    ('recording-a-record-more', 'rec_engine.c', '(tqrec.n >= R->want)', '(tqrec.n > R->want)'),
    ('recording-no-clock', 'rec_engine.c', ' || (tqrec.n && (t >= R->arm[7] * 100u + 100u))) {', ') {'),
    ('recording-clock-early', 'rec_engine.c', 'R->arm[7] * 100u + 100u))', 'R->arm[7] * 100u - 100u))'),
    ('recording-clock-late', 'rec_engine.c', 'R->arm[7] * 100u + 100u))', 'R->arm[7] * 100u + 200u))'),
    ('recording-not-stopped', 'rec_engine.c', '            rec_ring_stop();\n            rec_enter(REC_PENDING', '            rec_enter(REC_PENDING'),
    ('pending-ring-emptied', 'rec_engine.c', '            rec_ring_stop();\n            rec_enter(REC_PENDING', '            rec_ring_stop(); tqrec.n = 0;\n            rec_enter(REC_PENDING'),
    ('pending-any-standstill', 'rec_engine.c', 'if (!still || saving) R->t0 = now_ms;', 'if (!still || saving) (void) 0;'),
    ('pending-moving', 'rec_engine.c', 'if (!still || saving) R->t0 = now_ms;', 'if (saving) R->t0 = now_ms;'),
    ('pending-over-another-save', 'rec_engine.c', 'if (!still || saving) R->t0 = now_ms;', 'if (!still || (saving & 0u)) R->t0 = now_ms;'),
    ('pending-at-once', 'rec_engine.c', 'else if (t >= REC_STILL_MS) rec_save', 'else if (t >= 1u) rec_save'),
    ('moved-counts', 'rec_engine.c', '} else if ((a == TQREC_DONE_FAIL) && (++R->tries', '} else if ((++R->tries'),
    ('third-failure-tries-on', 'rec_engine.c', '(++R->tries >= REC_SAVE_TRIES)', '(++R->tries > REC_SAVE_TRIES)'),
    ('second-failure-ends', 'rec_engine.c', '(++R->tries >= REC_SAVE_TRIES)', '(++R->tries >= REC_SAVE_TRIES - 1u)'),
    ('failed-no-result', 'rec_engine.c', '        R->result = REC_R_FLASH;\n', ''),
    ('saved-no-result', 'rec_engine.c', '        R->result = tqrec_a.index;\n', ''),
    ('retried-never', 'rec_engine.c', '    R->retried = 1u;\n', ''),
    ('retried-not-flagged', 'rec_engine.c', ' | (R->retried ? TQREC_F_RETRIED : 0u)', ''),
    ('lost-not-flagged', 'rec_engine.c', '((tqrec.lost ? TQREC_F_LOST : 0u)', '(0u'),
    ('saved-for-ever', 'rec_engine.c', '((s == REC_SAVED) && (t >= REC_SAVED_MS))', '0'),
    ('saved-10-s', 'rec_engine.c', '((s == REC_SAVED) && (t >= REC_SAVED_MS))', '((s == REC_SAVED) && (t >= REC_FAILED_MS))'),
    ('failed-5-s', 'rec_engine.c', '((s == REC_FAILED) && (t >= REC_FAILED_MS))', '((s == REC_FAILED) && (t >= REC_SAVED_MS))'),
    ('poll-always-own', 'rec_engine.c', 'return (R->state == REC_SAVING) ? 1u : 0u;', 'return (R->state >= REC_PENDING) ? 1u : 0u;'),
    ('poll-never-own', 'rec_engine.c', 'return (R->state == REC_SAVING) ? 1u : 0u;', 'return 0u;'),
    # rec_engine.c: the header and page 6
    ('header-card', 'rec_engine.c', '    h->card = p[0];\n', ''),
    ('header-minutes', 'rec_engine.c', '(p[2] | (p[3] << 8))', '(p[3] | (p[2] << 8))'),
    ('header-recipe', 'rec_engine.c', '    h->recipe = p[4];\n', ''),
    ('header-source', 'rec_engine.c', '    h->source = REC_SRC_FORMATTER;\n', ''),
    ('header-app-values', 'rec_engine.c', '    (void) tqrec_app_values(h);\n', ''),
    ('header-trig-ms', 'rec_engine.c', '    h->trig_ms = now_ms;\n', ''),
    ('header-len', 'rec_engine.c', '    h->data_len = tqrec.n;\n', '    h->data_len = R->want;\n'),
    ('header-dur', 'rec_engine.c', '(uint16_t) (tqrec.n / TQREC_PERIOD);', '(uint16_t) (tqrec.n / 10u);'),
    ('gap-not-cleared', 'rec_engine.c', '    rec_gap = 0;\n', ''),
    ('gap-not-kept', 'rec_engine.c', '    R->gap = rec_gap;\n', ''),
    ('page6-ready-always', 'rec_engine.c', '(1u | (ready << 1) |', '(1u | 2u |'),
    ('page6-saving-bit', 'rec_engine.c', '(saving ? 4u : 0u))', '(saving ? 0u : 4u))'),
    ('page6-card', 'rec_engine.c', '    v[3] = R->arm[0];\n', '    v[3] = s ? R->arm[0] : 0;\n'),
    ('page6-left-down', 'rec_engine.c', '(ms - t + 999u) / 1000u', '(ms - t) / 1000u'),
    ('page6-left-of-delay', 'rec_engine.c', 'if (s == REC_DELAY) v[4] =', 'if (s == REC_FAILED) v[4] ='),
    ('page6-left-of-recording', 'rec_engine.c', 'else if (s == REC_RECORDING) v[4] = rec_left(R->arm[7] * 100u, t);', ''),
    ('page6-free-not-ready', 'rec_engine.c', '(ready ? (int32_t) rec_free() : -1)', 'rec_free()'),
    ('page6-session', 'rec_engine.c', '    v[8] = (int16_t) R->session;\n', '    v[8] = (int16_t) tqrec_a.hdr.session;\n'),
    ('page6-gap-in-cycles', 'rec_engine.c', '((R->gap * 5000u) >> 14)', '(R->gap)'),
    # rec_ring.c
    ('record-half-written', 'rec_ring.c', 'uint8_t *p = r->rec; ', 'uint8_t *p = &tqrec_ring[r->w]; '),
    ('record-a-byte-short', 'rec_ring.c', 'memcpy(&tqrec_ring[w], p, TQREC_PERIOD);', 'memcpy(&tqrec_ring[w], p, TQREC_PERIOD - 1u);'),
    ('grow-past-the-ring', 'rec_ring.c', 'if (r->n < TQREC_STROKES_CAP) r->n', 'r->n'),
    ('ring-wraps-late', 'rec_ring.c', '(w >= TQREC_STROKES_CAP) ? 0u : w', '(w > TQREC_STROKES_CAP) ? 0u : w'),
    ('ring-from-its-start', 'rec_ring.c', 'o += (uint32_t) tqrec.w + TQREC_STROKES_CAP - tqrec.n;', 'o += 0u;'),
    ('start-old-queue', 'rec_ring.c', '    tqrec_qr = tqrec_qw;                // (nothing of a window before)\n', ''),
    ('start-old-loss', 'rec_ring.c', '    tqrec_qlost = 0;\n    memset', '    memset'),
    ('start-no-edge-15', 'rec_ring.c', '    r->edge_ms = 15u;\n    r->live_r', '    r->live_r'),
    ('start-old-norms', 'rec_ring.c', '    r->live_r = r->live_w;\n', ''),
    ('tick-always', 'rec_ring.c', '    if (!tqrec.on) return;\n', ''),
    ('queue-lost-not-marked', 'rec_ring.c', '{ tqrec_qlost = 0; r->lost = 1u; }', '{ tqrec_qlost = 0; }'),
    ('queue-overwrites', 'rec_ring.c', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) { tqrec_qlost = 1u; return; }', 'if (0) { tqrec_qlost = 1u; return; }'),
    ('queue-one-short', 'rec_ring.c', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q) {', 'if ((uint8_t) (w - tqrec_qr) >= TQREC_Q - 1u) {'),
    ('queue-one-a-pass', 'rec_ring.c', '    while (tqrec_qr != tqrec_qw) {', '    if (tqrec_qr != tqrec_qw) {'),
    ('hole-any-time', 'rec_ring.h', '{ tqrec.lost |= tqrec.on; }', '{ tqrec.lost = 1u; }'),
    ('hole-not-seen', 'rec_ring.h', '{ tqrec.lost |= tqrec.on; }', '{ }'),
    ('moved-is-a-failure', 'rec_store.c', 'if (!still) return TQREC_DONE_MOVED;', 'if (!still) return TQREC_DONE_FAIL;'),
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
    ('data-crc-short', 'rec_store.c', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m);', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m - 1u);'),
    ('epoch-not-above', 'rec_store.c', '        e = (e + 1u) & 0xFFFFu;', '        e = e & 0xFFFFu;'),
    # 473, review F9: above 0xFFFF the new epoch is 1, never 0
    ('f9-epoch-wraps-to-0', 'rec_store.c', '        e = (e + 1u) & 0xFFFFu;', '        e = e + 1u;'),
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
    ('reply-page-before-execute', 'diag.c', PAGE_LAST, PAGE_FIRST),
    ('reply-busy-not-answered', 'diag.c', '    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n', ''),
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
        os.makedirs(os.path.join(d, 'tools', 'diag', 'recmodel'))
        for f in os.listdir(REPO):
            p = os.path.join(REPO, f)
            if (f.endswith('.c') or f.endswith('.h')) and os.path.isfile(p) and not os.path.islink(p):
                shutil.copy2(p, d)
        for f in DIAG_FILES:
            shutil.copy2(os.path.join(HERE, f), os.path.join(d, 'tools', 'diag', f))
        src = open(os.path.join(d, fn)).read()
        open(os.path.join(d, fn), 'w').write(src.replace(old, new))
        td = os.path.join(d, 'tools', 'diag')
        rc, out, to = run_pg(['make', '-s', '-C', td] + list(TESTS), 600)
        if rc:
            print('tqrec_mut: %s does not compile:\n%s' % (name, out[-2000:]))
            if name == 'CONTROL': return 1
            alive.append(name + '(no compile)')
            remove(d, OUT)
            continue
        img = os.path.join(td, 'tqrec_test.img')
        for test in TESTS:
            rc, out, to = run_pg([os.path.join(td, test)] + ([img] if test == 'tqrec_test' else []), TIMEOUT)
            why = [l for l in out.splitlines() if l.startswith('FAIL')]
            if rc: break
        if to:
            why = ['killed by timeout (%.0f s): %s did not end' % (TIMEOUT, test)]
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
