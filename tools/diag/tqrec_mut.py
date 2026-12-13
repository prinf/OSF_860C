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
              'rec_signals_host.h', 'rec_sizing.inc', 'recmodel/recmodel.c', 'recmodel/recmodel.h', 'recmodel/sha256')
TESTS = ('tqrec_fpage_test1', 'rec_card_test', 'tqrec_test')       # in this order, until one fails (the last takes longest)
# diag_frame: the page after the command's execution (as it is), and before it
PAGE7 = "#if TQ_WAVE_REC\n    if (page == REC_LIST_PAGE) rec_page7(v, arg);\n    else\n#endif\n    diag_page(page, v);\n"
PAGE_LAST = "#if TQ_WAVE_REC\n    if ((fresh == DIAG_SEQ_EXECUTE) && (cmd >= REC_CMD_ARM)) {      // the long request: its length is the command's\n        diag_answer = rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_busy(diag_state));\n    } else\n#endif\n    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);\n    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n    int16_t v[DIAG_PAGE_VALUES];\n" + PAGE7
PAGE_FIRST = "    int16_t v[DIAG_PAGE_VALUES];\n" + PAGE7 + "#if TQ_WAVE_REC\n    if ((fresh == DIAG_SEQ_EXECUTE) && (cmd >= REC_CMD_ARM)) {      // the long request: its length is the command's\n        diag_answer = rec_command(rx, rx_len - 3u, ui32_ms_counter, diag_standstill(), diag_busy(diag_state));\n    } else\n#endif\n    if (fresh == DIAG_SEQ_EXECUTE) diag_answer = diag_execute(cmd, arg);\n    else if (fresh == DIAG_SEQ_REFUSE) diag_answer = ANS_BUSY;\n"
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
    ('arm-from-1', 'rec_engine.c', 'return (R->state >= REC_DELAY) && (R->state <= REC_SAVING);', 'return (R->state > REC_DELAY) && (R->state <= REC_SAVING);'),
    ('arm-in-saving', 'rec_engine.c', 'return (R->state >= REC_DELAY) && (R->state <= REC_SAVING);', 'return (R->state >= REC_DELAY) && (R->state < REC_SAVING);'),
    ('arm-not-from-saved', 'rec_engine.c', 'return (R->state >= REC_DELAY) && (R->state <= REC_SAVING);', 'return (R->state >= REC_DELAY) && (R->state <= REC_SAVED);'),
    ('arm-busy-before-card', 'rec_engine.c', '    if (rec_in_flight()) return REC_ANS_CARD;\n    if (saving ||', '    if (saving) return REC_ANS_BUSY;\n    if (rec_in_flight()) return REC_ANS_CARD;\n    if (saving ||'),
    ('arm-before-the-zero', 'rec_engine.c', 'if (saving || !tqrec_app_values(&h)) return', '(void) tqrec_app_values(&h); if (saving) return'),
    ('arm-while-saving', 'rec_engine.c', 'if (saving || !tqrec_app_values(&h)) return', 'if ((saving & 0u) || !tqrec_app_values(&h)) return'),
    ('arm-while-moving', 'rec_engine.c', '    if (!still) return REC_ANS_NOT_STILL;\n    if (!rec_ready', '    (void) still;\n    if (!rec_ready'),
    ('arm-not-ready-late', 'rec_engine.c', '    if (!rec_ready()) return REC_ANS_FULL;\n', ''),
    ('arm-still-before-busy', 'rec_engine.c', '    if (saving || !tqrec_app_values(&h)) return', '    if (!still) return REC_ANS_NOT_STILL;\n    if (saving || !tqrec_app_values(&h)) return'),
    ('arm-param-before-ready', 'rec_engine.c', '    if (!rec_ready()) return REC_ANS_FULL;\n    uint32_t bytes = rec_window(p, &row);\n    if (!bytes) return REC_ANS_PARAM;\n', '    uint32_t bytes = rec_window(p, &row);\n    if (!bytes) return REC_ANS_PARAM;\n    if (!rec_ready()) return REC_ANS_FULL;\n'),
    ('arm-param-after-room', 'rec_engine.c', '    if (!bytes) return REC_ANS_PARAM;\n    if (!rec_fits(rec_pages(bytes))) return REC_ANS_FULL;\n', '    if (!rec_fits(rec_pages(bytes))) return REC_ANS_FULL;\n    if (!bytes) return REC_ANS_PARAM;\n'),
    ('arm-room-not-asked', 'rec_engine.c', '    if (!rec_fits(rec_pages(bytes))) return REC_ANS_FULL;\n', ''),
    ('arm-room-of-a-page', 'rec_engine.c', 'rec_fits(rec_pages(bytes))', 'rec_fits(1u)'),
    ('arm-result-kept', 'rec_engine.c', '    R->result = 0;\n    R->tries', '    R->tries'),
    ('arm-tries-kept', 'rec_engine.c', '    R->tries = 0;\n', ''),
    ('arm-retried-kept', 'rec_engine.c', '    R->retried = 0;\n', ''),
    ('arm-no-delay', 'rec_engine.c', 'if (p[1]) rec_enter(REC_DELAY, now_ms);', 'if (0) rec_enter(REC_DELAY, now_ms);'),
    ('window-any-recipe', 'rec_engine.c', '(r->id != p[4]) || ', ''),
    ('window-period', 'rec_engine.c', '(p[5] > r->pmax)', '(p[5] == 255u)'),
    ('window-period-1', 'rec_engine.c', '(p[5] < r->pmin)', '(p[5] <= r->pmin)'),
    ('drop-any-arg', 'rec_engine.c', '    if (arg > 1u) return REC_ANS_UNKNOWN;\n', ''),
    ('drop-in-saving', 'rec_engine.c', '    if (s == REC_SAVING) return REC_ANS_BUSY;\n', ''),
    ('drop-pending-arg-0', 'rec_engine.c', '    if ((s == REC_PENDING) && !arg) return REC_ANS_CARD;\n', ''),
    ('drop-pending-never', 'rec_engine.c', '(s == REC_PENDING) && !arg)', '(s == REC_PENDING))'),
    ('drop-recording-kept', 'rec_engine.c', '(s <= REC_PENDING)) {\n        rec_stop', '(s < REC_PENDING)) {\n        rec_stop'),
    ('drop-no-result', 'rec_engine.c', '        R->result = REC_R_DROPPED;\n', ''),
    ('drop-of-saved', 'rec_engine.c', '(s <= REC_PENDING)) {\n        rec_stop', '(s <= REC_SAVED)) {\n        rec_stop'),
    # rec_engine.c: the states
    ('recording-clock-early', 'rec_engine.c', 'R->arm[7] * 100u + 100u))', 'R->arm[7] * 100u - 100u))'),
    ('recording-clock-late', 'rec_engine.c', 'R->arm[7] * 100u + 100u))', 'R->arm[7] * 100u + 200u))'),
    ('pending-any-standstill', 'rec_engine.c', 'if (!still || saving) R->t0 = now_ms;', 'if (!still || saving) (void) 0;'),
    ('pending-moving', 'rec_engine.c', 'if (!still || saving) R->t0 = now_ms;', 'if (saving) R->t0 = now_ms;'),
    ('pending-over-another-save', 'rec_engine.c', 'if (!still || saving) R->t0 = now_ms;', 'if (!still || (saving & 0u)) R->t0 = now_ms;'),
    ('pending-at-once', 'rec_engine.c', 'else if (t >= REC_STILL_MS) rec_save', 'else if (t >= 1u) rec_save'),
    ('moved-counts', 'rec_engine.c', '} else if ((a == TQREC_DONE_FAIL) && (++R->tries', '} else if ((++R->tries'),
    ('third-failure-tries-on', 'rec_engine.c', '(++R->tries >= REC_SAVE_TRIES)', '(++R->tries > REC_SAVE_TRIES)'),
    ('second-failure-ends', 'rec_engine.c', '(++R->tries >= REC_SAVE_TRIES)', '(++R->tries >= REC_SAVE_TRIES - 1u)'),
    ('failed-no-result', 'rec_engine.c', '        R->result = REC_R_FLASH;\n', ''),
    ('saved-no-result', 'rec_engine.c', '        R->result = rec_index();\n', ''),
    ('retried-never', 'rec_engine.c', '    R->retried = 1u;\n', ''),
    ('saved-for-ever', 'rec_engine.c', '((s == REC_SAVED) && (t >= REC_SAVED_MS))', '0'),
    ('saved-10-s', 'rec_engine.c', '((s == REC_SAVED) && (t >= REC_SAVED_MS))', '((s == REC_SAVED) && (t >= REC_FAILED_MS))'),
    ('failed-5-s', 'rec_engine.c', '((s == REC_FAILED) && (t >= REC_FAILED_MS))', '((s == REC_FAILED) && (t >= REC_SAVED_MS))'),
    ('poll-always-own', 'rec_engine.c', 'return (R->state == REC_SAVING) ? 1u : 0u;', 'return (R->state >= REC_PENDING) ? 1u : 0u;'),
    ('poll-never-own', 'rec_engine.c', 'return (R->state == REC_SAVING) ? 1u : 0u;', 'return 0u;'),
    # rec_engine.c: the header and page 6
    ('header-card', 'rec_engine.c', '    h->card = p[0];\n', ''),
    ('header-minutes', 'rec_engine.c', '(p[2] | (p[3] << 8))', '(p[3] | (p[2] << 8))'),
    ('header-recipe', 'rec_engine.c', '    h->recipe = p[4];\n', ''),
    ('header-source', 'rec_engine.c', '    h->source = r->source;\n', ''),
    ('header-period', 'rec_engine.c', '    h->period = p[5];\n', ''),
    ('header-nsig', 'rec_engine.c', '    h->nsig = r->nsig;\n', ''),
    ('header-frame', 'rec_engine.c', '    if (r->nsig || (r->source == REC_SRC_PWMRING)) h->frame = r->frame;\n', ''),
    ('header-frame-always', 'rec_engine.c', '    if (r->nsig || (r->source == REC_SRC_PWMRING)) h->frame = r->frame;\n', '    h->frame = r->frame;\n'),
    ('header-sig', 'rec_engine.c', '    memcpy(h->sig, r->sig, sizeof r->sig);\n', ''),
    ('header-sig-short', 'rec_engine.c', 'memcpy(h->sig, r->sig, sizeof r->sig);', 'memcpy(h->sig, r->sig, sizeof r->sig - 1u);'),
    ('header-app-values', 'rec_engine.c', '    (void) tqrec_app_values(h);\n    h->card', '    h->card'),
    ('gap-not-cleared', 'rec_engine.c', '    rec_gap = 0;\n', ''),
    ('gap-not-kept', 'rec_engine.c', '    R->gap = rec_gap;\n', ''),
    ('page6-ready-always', 'rec_engine.c', '(1u | (ready << 1) |', '(1u | ((ready | 1u) << 1) |'),
    ('page6-saving-bit', 'rec_engine.c', '((saving || rec_deleting()) ? 4u : 0u))', '((saving || rec_deleting()) ? 0u : 4u))'),
    ('page6-card', 'rec_engine.c', '    v[3] = R->arm[0];\n', '    v[3] = s ? R->arm[0] : 0;\n'),
    ('page6-left-down', 'rec_engine.c', '(of - t + 999u) / 1000u', '(of - t) / 1000u'),
    ('page6-left-of-delay', 'rec_engine.c', 'if (s == REC_DELAY) of =', 'if (s == REC_FAILED) of ='),
    ('page6-left-of-recording', 'rec_engine.c', 'else if (s == REC_RECORDING) of = R->arm[7] * 100u;', ''),
    ('page6-free-not-ready', 'rec_engine.c', '(rec_ready() ? (int32_t) rec_free() : -1)', 'rec_free()'),
    ('page6-session', 'rec_engine.c', '    v[8] = (int16_t) R->session;\n', '    v[8] = (int16_t) tqrec_a.hdr.session;\n'),
    ('page6-gap-in-cycles', 'rec_engine.c', '((R->gap * 5000u) >> 14)', '(R->gap)'),
    # E4: the window an ARM asks for
    ('window-p15', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (!p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;'),
    ('window-card-0', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (p[15] || !p[7] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;'),
    ('window-card-251', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (p[15] || !p[7] || !p[0] || (p[0] > 251u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;'),
    ('window-card-250', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (p[15] || !p[7] || !p[0] || (p[0] > 249u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;'),
    ('window-minutes-1440', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1440u) && (minutes != 0xFFFFu))) return 0;'),
    ('window-minutes-1439', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1438u) && (minutes != 0xFFFFu))) return 0;'),
    ('window-minutes-none', 'rec_engine.c', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u) && (minutes != 0xFFFFu))) return 0;', 'if (p[15] || !p[7] || !p[0] || (p[0] > 250u) || ((minutes > 1439u))) return 0;'),
    ('window-stop-with-hold', 'rec_engine.c', '== REC_ARM_AFTER_STOP) && p[12]) return 0;', '== REC_ARM_AFTER_STOP) && (p[12] > 1u)) return 0;'),
    ('window-false-with-hold', 'rec_engine.c', 'if (((mode >> 3) == REC_ARM_AFTER_STOP)', 'if (((mode >> 3) >= REC_ARM_AFTER_FALSE)'),
    # (a length of 0 is refused twice, by !p[7] and by len below: taking one out changes nothing; window-no-frame is the test)
    ('window-no-comparison', 'rec_engine.c', 'if (!cmp || (cmp > REC_CMP_AND)', 'if ((cmp > REC_CMP_AND)'),
    ('window-comparison-5', 'rec_engine.c', '(cmp > REC_CMP_AND)', '(cmp > REC_CMP_AND + 1u)'),
    ('window-arming-3', 'rec_engine.c', '(mode > (REC_ARM_AFTER_STOP << 3 | 7u))', '(mode > 31u)'),
    ('window-end-flag', 'rec_engine.c', ' || (mode > (REC_ARM_AFTER_STOP << 3 | 7u))', ' || ((mode & 31u) > (REC_ARM_AFTER_STOP << 3 | 7u))'),
    ('window-any-signal', 'rec_engine.c', ' || !rec_sig_known(p[8])) return 0;', ') return 0;'),
    ('window-mode-no-signal', 'rec_engine.c', '} else if (mode || p[6]) {', '} else if (p[6]) {'),
    ('window-pre-no-signal', 'rec_engine.c', '} else if (mode || p[6]) {', '} else if (mode) {'),
    ('window-without-pre', 'rec_engine.c', '(rec_frames(p[6], w->tick) + len) * r->frame', 'len * r->frame'),
    ('window-no-frame', 'rec_engine.c', '(len && (n <= TQREC_RING_BYTES))', '(n && (n <= TQREC_RING_BYTES))'),
    ('window-period-1-always', 'rec_engine.c', ': p[5] * REC_PASS_MS;', ': REC_PASS_MS;'),
    ('begin-strokes-always', 'rec_engine.c', 'R->row.recipe->nsig ? R->row.recipe->frame : 0u', '0u'),
    ('begin-no-frame-set', 'rec_engine.c', '    rec_frame_set(R->arm[4], R->arm[5]);\n', ''),
    ('record-no-end', 'rec_engine.c', '    rec_ring_until(R->end);\n', ''),
    # E4: the states and the window
    ('delay-a-second-more', 'rec_engine.c', 'if (t >= R->arm[1] * 1000u) rec_begin(now_ms);', 'if (t >= R->arm[1] * 1000u + 1000u) rec_begin(now_ms);'),
    ('delay-a-ms-more', 'rec_engine.c', 'if (t >= R->arm[1] * 1000u) rec_begin(now_ms);', 'if (t > R->arm[1] * 1000u) rec_begin(now_ms);'),
    ('waiting-never', 'rec_engine.c', '    if (R->arm[8]) {\n        rec_trig_set', '    if (0) {\n        rec_trig_set'),
    ('waiting-no-trigger-set', 'rec_engine.c', '        rec_trig_set(R->arm);\n        rec_enter(REC_WAITING, now_ms);\n    } else {', '        rec_enter(REC_WAITING, now_ms);\n    } else {'),
    ('giveup-0-is-0', 'rec_engine.c', '(R->arm[14] ? R->arm[14] : 30u)', '(R->arm[14])'),
    ('giveup-in-seconds', 'rec_engine.c', ': 30u) * 10000u; }', ': 30u) * 1000u; }'),
    ('giveup-no-result', 'rec_engine.c', '            R->result = REC_R_NO_TRIGGER;\n', ''),
    ('giveup-runs-on', 'rec_engine.c', '            rec_stop();\n            R->result = REC_R_NO', '            R->result = REC_R_NO'),
    ('stop-trigger-on', 'rec_engine.c', '    rec_trig.on = 0;\n    pw_stop();\n    rec_ring_stop', '    pw_stop();\n    rec_ring_stop'),
    ('stop-ring-on', 'rec_engine.c', '    rec_trig.on = 0;\n    pw_stop();\n    rec_ring_stop();\n', '    rec_trig.on = 0;\n    pw_stop();\n'),
    ('record-of-the-next-ms', 'rec_ring.h', '(at ? at - 1u : 0u) / 100u', 'at / 100u'),
    ('record-at-now', 'rec_engine.c', 'rec_ring_frame_at(rec_trig.at)', 'rec_ring_frame_at(tqrec.ms)'),
    ('trig-ms-now', 'rec_engine.c', 'rec_ring_frame_at(rec_trig.at), rec_trig.at_ms)', 'rec_ring_frame_at(rec_trig.at), now_ms)'),
    ('header-trig-ms', 'rec_engine.c', '    h->trig_ms = at_ms;\n', ''),
    ('header-trig-always', 'rec_engine.c', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 6);', 'memcpy(&h->trig_sig, &p[8], 6);'),
    ('header-trig-none', 'rec_engine.c', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 6);', ''),
    ('header-trig-from-p9', 'rec_engine.c', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 6);', 'if (p[8]) memcpy(&h->trig_sig, &p[9], 6);'),
    ('header-trig-no-arm-t', 'rec_engine.c', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 6);', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 5);'),
    ('header-trig-no-level', 'rec_engine.c', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 6);', 'if (p[8]) memcpy(&h->trig_sig, &p[8], 2);'),
    ('frames-of-the-second', 'rec_engine.c', 'return ds * 100u / tick;', 'return ds * 99u / tick;'),
    ('window-the-whole-ring', 'rec_engine.c', '(n <= TQREC_RING_BYTES)', '(n < TQREC_RING_BYTES + 28u)'),
    ('arm-refused-row-kept', 'rec_engine.c', 'rec_window(p, &row);', 'rec_window(p, &R->row); row = R->row;'),
    ('arm-row-not-kept', 'rec_engine.c', '    R->row = row;\n', ''),
    ('header-len', 'rec_engine.c', '    h->data_len = (uint16_t) bytes;\n    h->dur = (uint16_t) (bytes', '    h->data_len = (uint16_t) ((R->end - first) * R->row.recipe->frame);\n    h->dur = (uint16_t) (bytes'),
    ('header-dur', 'rec_engine.c', 'bytes / R->row.recipe->frame * R->row.tick / 100u)', 'bytes / R->row.recipe->frame * R->row.tick / 100u + 1u)'),
    ('header-pre-n', 'rec_engine.c', '    h->pre_n = (uint16_t) kept;\n', '    h->pre_n = (uint16_t) pre;\n'),
    ('end-a-record-more', 'rec_engine.c', '(rec_ring_count() >= R->end)', '(rec_ring_count() > R->end)'),
    ('end-without-pre', 'rec_engine.c', 'R->end = trig + rec_frames(p[7], R->row.tick);', 'R->end = rec_frames(p[7], R->row.tick);'),
    ('end-no-clock', 'rec_engine.c', ' || (rec_ring_count() && (t >= R->arm[7] * 100u + 100u))) {', ') {'),
    ('end-not-frozen', 'rec_engine.c', '            rec_freeze();\n', '            (void) rec_freeze;\n'),
    ('first-below-0', 'rec_engine.c', '(trig > pre) ? trig - pre : 0u', 'trig - pre'),
    ('pre-from-the-start', 'rec_engine.c', '(trig > pre) ? trig - pre : 0u', '0u'),
    ('cut-not-flagged', 'rec_engine.c', '((kept < pre) ? TQREC_F_CUT : 0u)', '0u'),
    ('cut-always', 'rec_engine.c', '((kept < pre) ? TQREC_F_CUT : 0u)', '((kept <= pre) ? TQREC_F_CUT : 0u)'),
    ('lost-not-flagged', 'rec_engine.c', '(rec_ring_lost(first) ? TQREC_F_LOST : 0u)', '0u'),
    ('lost-any', 'rec_ring.h', 'return tqrec.hole > first;', 'return tqrec.hole + 0u * first;'),
    ('lost-not-the-first', 'rec_ring.h', 'return tqrec.hole > first;', 'return tqrec.hole > first + 2u;'),
    ('retried-not-flagged', 'rec_engine.c', '    if (R->retried) rec_hdr()->flags |= TQREC_F_RETRIED;\n', '    if (R->retried) (void) 0;\n'),
    ('page6-waited', 'rec_engine.c', '        v[4] = (int16_t) (t / 1000u);\n', ''),
    ('drop-taken-in-saving', 'rec_engine.c', '    if (s == REC_SAVING) return REC_ANS_BUSY;\n    if ((s == REC_PENDING) && !arg) return REC_ANS_CARD;\n    if ((s >= REC_DELAY) && (s <= REC_PENDING)) {', '    if ((s == REC_PENDING) && !arg) return REC_ANS_CARD;\n    if ((s >= REC_DELAY) && (s <= REC_SAVING)) {'),
    ('a-move-is-a-failure', 'rec_engine.c', '(a == TQREC_DONE_FAIL) && (', '('),
    ('page6-giveup', 'rec_engine.c', '        at = 5u;\n', ''),
    # E4: rec_sample.c
    ('sig-first-for-all', 'rec_sample.c', 'rec_sig_at[p[8]];', 'rec_sig_at[1];'),
    ('trig-arm-t-of-at-once', 'rec_sample.c', '(arming ? p[13] * 20u : 0u)', '(p[13] * 20u)'),
    ('trig-arm-n-kept', 'rec_sample.c', '    t->arm_n = t->arm_t;\n    t->run', '    t->run'),
    ('trig-run-kept', 'rec_sample.c', '    t->run = 0;\n    REC_FENCE();\n    t->on = REC_TRIG_WAITS;', '    REC_FENCE();\n    t->on = REC_TRIG_WAITS;'),
    ('trig-arm-t', 'rec_sample.c', 'p[13] * 20u', 'p[13] * 19u'),
    ('trig-stop-T-0', 'rec_sample.c', '    if ((arming == REC_ARM_AFTER_STOP) && !t->arm_t) t->arm_t = 1u; ', '    '),
    ('trig-level-unbiased', 'rec_sample.c', 't->level = level ^ t->bias;', 't->level = level;'),
    ('trig-bias-always', 'rec_sample.c', '? 0x8000u : 0u', '? 0x8000u : 0x8000u'),
    ('trig-bias-never', 'rec_sample.c', '? 0x8000u : 0u', '? 0u : 0u'),
    ('trig-bias-with-and', 'rec_sample.c', ' && (t->cmp != REC_CMP_AND)', ''),
    ('trig-still-not-read', 'rec_sample.c', 'REC_K_STOP | REC_K_AFTER_STOP : 0u', 'REC_K_AFTER_STOP : 0u'),
    ('trig-stop-as-false', 'rec_sample.c', 'REC_K_STOP | REC_K_AFTER_STOP : 0u', 'REC_K_STOP : 0u'),
    ('trig-still-no-signal', 'rec_sample.c', '(kind & REC_K_STOP) ? &t->still', '(kind & REC_K_STOP) ? &t->on'),
    ('pass-byte-as-word', 'rec_sample.c', 'if (kind & REC_K_WIDE) x', 'if (1) x'),
    ('pass-word-as-byte', 'rec_sample.c', 'if (kind & REC_K_WIDE) x', 'if (0) x'),
    ('pass-no-bias', 'rec_sample.c', ' ^ (uint32_t) t->bias;', ';'),
    ('pass-ne-eq', 'rec_sample.c', 'cond = x ^ level;', 'cond = (x == level);'),
    ('pass-and-all', 'rec_sample.c', 'cond = x & level;', 'cond = ((x & level) == level);'),
    ('arm-stop-no-lapse', 'rec_sample.c', '        if (!still) t->arm_n = t->arm_t;\n        else if', '        if (!still) (void) 0;\n        else if'),
    ('arm-stop-this-pass', 'rec_sample.c', '        if (!still) t->arm_n = t->arm_t;\n', '        if (!still) left = t->arm_n = t->arm_t;\n'),
    ('pass-gt-ge', 'rec_sample.c', 'cond = (x > level);', 'cond = (x >= level);'),
    ('pass-lt-le', 'rec_sample.c', 'cond = (x < level);', 'cond = (x <= level);'),
    ('arm-false-not-reset', 'rec_sample.c', '(uint16_t) (cond ? t->arm_t : left - 1u)', '(uint16_t) (cond ? left : left - 1u)'),
    ('arm-false-lapses', 'rec_sample.c', '    } else if (left) {\n', '    } else if (left || (cond && !t->run)) {\n'),
    ('arm-of-this-pass', 'rec_sample.c', 'if (!cond || left) {', 'if (!cond || t->arm_n) {'),
    ('trigger-unarmed', 'rec_sample.c', 'if (!cond || left) {', 'if (!cond) {'),
    ('hold-not-broken', 'rec_sample.c', '        t->run = 0;\n        return;', '        return;'),
    ('hold-a-pass-less', 'rec_sample.c', '(run >= t->hold)', '(run + 1u >= t->hold)'),
    ('hold-a-pass-more', 'rec_sample.c', '(run >= t->hold)', '(run > t->hold)'),
    ('instant-the-last-pass', 'rec_sample.c', '    if (!run) {\n        t->at', '    {\n        t->at'),
    ('pass-of-a-fired-trigger', 'rec_engine.c', 'if (rec_trig.on == REC_TRIG_FIRED) {', 'if (rec_trig.on) {'),
    ('pass-standstill-signal', 'rec_sample.c', '        t->still = (uint8_t) still;\n', ''),
    # rec_ring.c
    ('tick-ms-not-counted', 'rec_ring.h', '    r->ms++;\n', ''),
    ('records-not-counted', 'rec_ring.h', '    r->cnt++;\n', ''),
    ('queue-lost-not-marked', 'rec_ring.c', '{ tqrec.qlost = 0; rec_ring_hole(); }', '{ tqrec.qlost = 0; }'),
    ('hole-any-time', 'rec_ring.h', '{ if (tqrec.on) tqrec.hole', '{ tqrec.hole'),
    ('hole-not-seen', 'rec_ring.h', '{ if (tqrec.on) tqrec.hole = tqrec.cnt + 2u; }', '{ }'),
    ('hole-a-record-early', 'rec_ring.h', 'tqrec.cnt + 2u; }', 'tqrec.cnt; }'),
    ('start-old-counts', 'rec_ring.c', '    memset(&r->po, 0, offsetof(tqrec_t, live) - offsetof(tqrec_t, po));', '    memset(&r->po, 0, offsetof(tqrec_t, ms) - offsetof(tqrec_t, po));'),
    ('cut-end-not-clamped', 'rec_ring.c', '    if (end > cnt) end = cnt;\n', ''),
    # (rec_ring_window's two bounds on `first` are the sampled recipes': E5. STROKES' window cannot reach them)
    ('cut-w-kept', 'rec_ring.c', '    r->w = (uint16_t) w;\n    r->n', '    r->n'),
    ('cut-w-no-wrap', 'rec_ring.c', '(w ? w : r->cap) - f', 'w - f'),
    ('cut-still-on', 'rec_ring.c', '    r->on = REC_RING_OFF;\n    REC_FENCE();\n    uint32_t cnt', '    uint32_t cnt'),
    ('record-half-written', 'rec_ring.c', 'uint8_t *p = r->rec; ', 'uint8_t *p = rec_ring_slot(); '),
    ('record-a-byte-short', 'rec_ring.c', 'memcpy(rec_ring_slot(), p, TQREC_PERIOD);', 'memcpy(rec_ring_slot(), p, TQREC_PERIOD - 1u);'),
    ('grow-past-the-ring', 'rec_ring.h', '(n > cap) ? cap : n', 'n'),
    ('ring-wraps-late', 'rec_ring.h', '(w >= cap) ? 0u : w', '(w > cap) ? 0u : w'),
    ('ring-from-its-start', 'rec_ring.c', 'o += (uint32_t) tqrec.w + cap - tqrec.n;', 'o += 0u;'),
    ('ring-cap-of-strokes', 'rec_ring.c', '    r->cap = (uint16_t) (TQREC_RING_BYTES - TQREC_RING_BYTES % r->f);', '    r->cap = TQREC_STROKES_CAP;'),
    ('ring-cap-the-whole', 'rec_ring.c', '    r->cap = (uint16_t) (TQREC_RING_BYTES - TQREC_RING_BYTES % r->f);', '    r->cap = TQREC_RING_BYTES;'),
    ('sampler-past-the-end', 'rec_sample.c', '    if (!rec_ring_room()) return;\n', ''),
    ('sampler-end-a-frame-more', 'rec_ring.h', 'return tqrec.cnt < tqrec.end;', 'return tqrec.cnt <= tqrec.end;'),
    ('sampler-period-more', 'rec_sample.c', 'if (left > 1u) {', 'if (left > 0u) {'),
    ('sampler-left-kept', 'rec_sample.c', '    rec_smp.left = 0;\n', ''),
    ('sampler-recipe-kept', 'rec_sample.c', '    rec_smp.recipe = (uint8_t) recipe;\n', '    (void) recipe; rec_smp.recipe = 2u;\n'),
    ('sampler-instant-as-ms', 'rec_ring.h', 'return (tqrec.on == REC_RING_FRAMES) ? tqrec.cnt : tqrec.ms; }', 'return tqrec.ms; }'),
    ('sampled-frame-as-a-ms', 'rec_ring.h', '(tqrec.on == REC_RING_FRAMES) ? at : ', ''),
    ('sampled-frame-before', 'rec_ring.h', '(tqrec.on == REC_RING_FRAMES) ? at : ', '(tqrec.on == REC_RING_FRAMES) ? (at ? at - 1u : 0u) : '),
    ('sampled-byte', 'rec_catalogue.h', '        f[9] = (uint8_t) (x >> 8);\n        f[10] = *(const uint8_t *) &ui8_pedal_cadence_RPM;', '        f[9] = (uint8_t) x;\n        f[10] = *(const uint8_t *) &ui8_pedal_cadence_RPM;'),
    ('sampled-signal', 'rec_catalogue.h', 'f[12] = *(const uint8_t *) &ui8_brake_state;      // 12 brake\n        break;\n    case 5:', 'f[12] = *(const uint8_t *) &ui8_motor_enabled;      // 12 brake\n        break;\n    case 5:'),
    ('start-old-queue', 'rec_ring.c', '    r->qr = r->qw;                      // (nothing of a window before)\n', ''),
    ('start-no-edge-15', 'rec_ring.c', '    r->edge_ms = 15u;\n    r->live_r', '    r->live_r'),
    ('start-old-norms', 'rec_ring.c', '    r->live_r = r->live_w;\n', ''),
    ('tick-always', 'rec_ring.h', '    if (r->on != REC_RING_STROKES) return;\n', ''),
    ('queue-overwrites', 'rec_ring.h', 'if ((uint8_t) (w - r->qr) >= TQREC_Q) { r->qlost = 1u; return; }', 'if (0) { r->qlost = 1u; return; }'),
    ('queue-one-short', 'rec_ring.h', 'if ((uint8_t) (w - r->qr) >= TQREC_Q) {', 'if ((uint8_t) (w - r->qr) >= TQREC_Q - 1u) {'),
    ('queue-one-a-pass', 'rec_ring.c', '    while (tqrec.qr != tqrec.qw) {', '    if (tqrec.qr != tqrec.qw) {'),
    ('queue-event-lost', 'rec_ring.h', ' | (ev << 12)', ' | ((ev * 0u) << 12)'),
    ('queue-events-in-the-torque', 'rec_ring.c', '(q & 0xFFFu) >> 2', 'q >> 2'),
    ('queue-a-bit-of-torque', 'rec_ring.c', '(q & 0xFFFu) >> 2', '(q & 0x7FFu) >> 2'),
    ('moved-is-a-failure', 'rec_store.c', 'if (!still) return TQREC_DONE_MOVED;', 'if (!still) return TQREC_DONE_FAIL;'),
    # rec_store.c, rec_engine.c, diag.c: the free pages, the delete, the list (G2)
    ('boot-block-not-marked', 'rec_store.c', '        A->blocks++;\n        rec_at_change(p);\n', '        A->blocks++;\n'),
    ('runs-hole-not-found', 'rec_store.c', 'if ((run == np) && !first) first = p + 1u - run;', 'if (run >= np) first = p + 1u - run;'),
    ('runs-last-hole', 'rec_store.c', 'if ((run == np) && !first) first', 'if (run == np) first'),
    ('runs-a-page-late', 'rec_store.c', 'first = p + 1u - run;', 'first = p + 2u - run;'),
    ('runs-the-total', 'rec_store.c', '            run = 0;\n            continue;', '            continue;'),
    ('runs-last-page-not', 'rec_store.c', 'rec_ready() && (p < TQREC_AREA_PAGES); p++) {\n        if (rec_at', 'rec_ready() && (p < TQREC_AREA_PAGES - 1u); p++) {\n        if (rec_at'),
    ('runs-a-block-is-a-page', 'rec_store.c', 'in = rec_pages(TQREC_HPTR(p)->data_len); ', 'in = 1u; '),
    ('runs-a-block-inside-another', 'rec_store.c', 'if (rec_at(p)) in = rec_pages', 'if (!in && rec_at(p)) in = rec_pages'),
    ('del-not-ready', 'rec_store.c', 'for (uint32_t p = 1u; rec_ready() && (p < TQREC_AREA_PAGES); p++) {\n        const tqrec', 'for (uint32_t p = 1u; p < TQREC_AREA_PAGES; p++) {\n        const tqrec'),
    ('del-any-arg', 'rec_engine.c', '(n == 4u + REC_DELETE_BYTES) && !rx[1])', '(n == 4u + REC_DELETE_BYTES))'),
    ('map-second-word', 'rec_store.c', '    A->at[1] = 0;\n', ''),
    ('map-one-word', 'rec_store.c', 'A->at[p >> 5] ^=', 'A->at[0] ^='),
    ('del-any-session', 'rec_store.c', '(h->session != session) || ', '(session > 0xFFFFu) || '),
    ('del-any-index', 'rec_store.c', ' || (h->index != index)', ' || (index > 255u)'),
    ('del-any-crc', 'rec_store.c', ' || (h->crc != crc)', ' || (crc > 0xFFFFu)'),
    ('del-not-a-block', 'rec_store.c', 'if (!rec_at(p) || (h->session', 'if ((h->session'),
    ('del-moving', 'rec_store.c', '    } else if (!still) {\n        A->del = 0;\n', '    } else if (still > 1u) {\n        A->del = 0;\n'),
    ('del-no-gap', 'rec_store.c', '(uint32_t) (now_ms - A->sv_last_ms) >= DIAG_SAVE_PAGE_GAP_MS) {\n        A->sv_last_ms = now_ms;', '1) {\n        A->sv_last_ms = now_ms;'),
    ('del-gap-not-set', 'rec_store.c', '        A->sv_last_ms = now_ms;\n        A->del_n++;', '        A->del_n++;'),
    ('del-not-read-back', 'rec_store.c', 'if ((erased == 0xFFFFFFFFu) && diag_flash_read_ok()) {', 'if ((erased | 0xFFFFFFFFu) && diag_flash_read_ok()) {'),
    ('del-ecc-ignored', 'rec_store.c', '(erased == 0xFFFFFFFFu) && diag_flash_read_ok()', '(erased == 0xFFFFFFFFu)'),
    ('del-half-read', 'rec_store.c', 'for (uint32_t i = 0; i < 64u; i++) erased', 'for (uint32_t i = 32; i < 64u; i++) erased'),
    ('del-one-try', 'rec_store.c', '>= 2u * REC_DEL_TRIES', '>= 2u'),
    ('del-a-try-more', 'rec_store.c', '>= 2u * REC_DEL_TRIES', '> 2u * REC_DEL_TRIES'),
    ('del-tries-kept', 'rec_store.c', '        A->del_n = 0;\n        return 1u;', '        return 1u;'),
    ('del-map-kept', 'rec_store.c', '            rec_at_change(p);\n            A->blocks--;', '            A->blocks--;'),
    ('del-count-kept', 'rec_store.c', '            A->blocks--;\n', ''),
    ('del-next-page-too', 'rec_store.c', '(void) tqrec_flash(TQREC_PAGE(p), 0);', '(void) tqrec_flash(TQREC_PAGE(p), 0); (void) tqrec_flash(TQREC_PAGE(p + 1u), 0);'),
    ('del-kept-by-the-mailbox', 'rec_store.c', '    A->del = 0;\n}\n\nTQREC_CODE void rec_store_boot', '}\n\nTQREC_CODE void rec_store_boot'),
    ('list-oldest-first', 'rec_store.c', '(rec_age(q) > age)', '(rec_age(q) < age)'),
    ('list-by-place', 'rec_store.c', '(rec_age(q) > age)', '((q > p) && age)'),
    ('del-gap-between-tries', 'rec_store.c', '((uint32_t) (now_ms - A->sv_last_ms) >= DIAG_SAVE_PAGE_GAP_MS) {\n        A->sv_last_ms = now_ms;\n        A->del_n++;', '(A->del_n || ((uint32_t) (now_ms - A->sv_last_ms) >= DIAG_SAVE_PAGE_GAP_MS)) {\n        A->sv_last_ms = now_ms;\n        A->del_n++;'),
    ('del-moved-after-a-try', 'rec_store.c', '    } else if (!still) {\n        A->del = 0;\n', '    } else if (!still) {\n        if (A->del_n) rec_at_change(p);\n        A->del = 0;\n'),
    ('drop-in-a-delete-unknown', 'rec_engine.c', '(rx[0] == REC_CMD_DROP) && (n == 4u)', '(rx[0] == REC_CMD_DROP) && (n == 4u) && !rec_deleting()'),
    ('drop-cancels-a-delete', 'rec_engine.c', 'a = rec_drop(rx[1], now_ms);', '{ a = rec_drop(rx[1], now_ms); tqrec_a.del = 0; }'),
    ('list-no-page', 'rec_store.c', '((uint32_t) h->index << 6) | p;', '((uint32_t) h->index << 6) | (p & 0u);'),
    ('list-no-session', 'rec_store.c', '((uint32_t) h->session << 14) | ', ''),
    ('list-no-index', 'rec_store.c', ' | ((uint32_t) h->index << 6)', ''),
    ('del-in-flight', 'rec_engine.c', '    if (rec_in_flight()) return REC_ANS_CARD;\n    if (saving) return', '    if (saving) return'),
    ('del-in-saved-refused', 'rec_engine.c', '    if (rec_in_flight()) return REC_ANS_CARD;\n    if (saving) return', '    if (R->state >= REC_DELAY) return REC_ANS_CARD;\n    if (saving) return'),
    ('del-in-a-save', 'rec_engine.c', '    if (saving) return REC_ANS_BUSY;\n    if (!still) return REC_ANS_NOT_STILL;\n    return rec_delete', '    if (saving > 1u) return REC_ANS_BUSY;\n    if (!still) return REC_ANS_NOT_STILL;\n    return rec_delete'),
    ('del-not-still', 'rec_engine.c', '    if (!still) return REC_ANS_NOT_STILL;\n    return rec_delete', '    if (still > 1u) return REC_ANS_NOT_STILL;\n    return rec_delete'),
    ('del-long', 'rec_engine.c', '(n == 4u + REC_DELETE_BYTES)', '(n >= 4u + REC_DELETE_BYTES)'),
    ('del-crc-a-byte', 'rec_engine.c', 'p[3] | ((uint32_t) p[4] << 8)', 'p[3]'),
    ('del-a-second-one', 'rec_engine.c', '    if (rec_deleting()) saving = 1u;\n', ''),
    ('del-out-of-the-pass', 'rec_engine.c', 'if (rec_delete_step(now_ms, still)) return 1u;', '(void) rec_delete_step(now_ms, still);'),
    ('page6-not-busy-in-a-delete', 'rec_engine.c', '(saving || rec_deleting()) ? 4u', 'saving ? 4u'),
    ('page7-pages', 'rec_engine.c', 'v[4] = (int16_t) rec_pages(h->data_len);', 'v[4] = (int16_t) (h->data_len >> 8);'),
    ('page7-free', 'rec_engine.c', '    v[9] = rec_room();', '    v[9] = (int16_t) rec_free();'),
    ('page7-not-cleared', 'rec_engine.c', '    memset(v, 0, 10u * sizeof *v);\n', '    memset(v, 1, 10u * sizeof *v);\n'),
    ('page7-the-newest-always', 'diag.c', 'rec_page7(v, arg);', 'rec_page7(v, 0);'),
    # rec_store.c: the boot scan, the header, the Save
    ('scan-any-form', 'rec_store.c', '(h->form != TQREC_FORM) || ', ''),
    ('scan-any-header-length', 'rec_store.c', ' || (h->hdr_len != TQREC_HDR)\n', '\n'),
    ('scan-any-epoch', 'rec_store.c', '(h->epoch != A->epoch) || ', ''),
    ('scan-any-magic', 'rec_store.c', '    if ((h->magic != TQREC_BLOCK_MAGIC) || ', '    if ('),
    ('scan-past-the-end', 'rec_store.c', '(p + np > TQREC_AREA_PAGES)', '(p + np > TQREC_AREA_PAGES + 1u)'),
    ('scan-last-page-refused', 'rec_store.c', '(p + np > TQREC_AREA_PAGES)', '(p + np >= TQREC_AREA_PAGES)'),
    ('scan-no-crc', 'rec_store.c', 'if (!np || (diag_crc(diag_crc(0xFFFF, (const uint8_t *) h, TQREC_H_CRC), (const uint8_t *) h + TQREC_HDR, h->data_len) != h->crc)', 'if (!np'),
    ('scan-stops-at-a-gap', 'rec_store.c', '{ np = 1u; continue; }', 'break;'),
    ('claim-over-a-header', 'rec_store.c', 'if (rec_header(q)) return 0;', '(void) q;'),
    ('claim-a-page-more', 'rec_store.c', 'q < p + np; q++) if (rec_header', 'q <= p + np; q++) if (rec_header'),
    ('claim-a-page-less', 'rec_store.c', 'q = p + 1u; q < p + np; q++)', 'q = p + 2u; q < p + np; q++)'),
    ('save-no-data', 'rec_store.c', 'if (!A->hdr.data_len || !rec_fits', 'if (!rec_fits'),
    ('save-not-asked', 'rec_store.c', ' || !rec_fits(np)) np', ') np'),
    ('save-more-than-free', 'rec_store.c', '(np <= rec_free())', '(np <= rec_free() + 255u)'),
    ('save-one-page-more', 'rec_store.c', '(np <= rec_free())', '(np <= rec_free() + 1u)'),
    ('save-not-the-last-page', 'rec_store.c', '(np <= rec_free())', '(np < rec_free())'),
    ('save-into-not-ready', 'rec_store.c', '(np <= rec_free())', '(np <= 56u)'),
    ('save-refused-runs', 'rec_store.c', 'if (!A->sv_np || (s >', 'if ((s >'),
    ('save-steps-past-its-end', 'rec_store.c', 'if (!A->sv_np || (s > A->sv_np + 1u)) return', 'if (!A->sv_np) return'),
    ('slice-of-0', 'rec_store.c', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf + TQREC_HDR, rec_fill(0));', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf + TQREC_HDR, rec_fill(0)); (void) diag_slice(0, tqrec_buf, 0u);'),
    ('slice-over-a-page', 'rec_store.c', 'diag_slice(0xFFFF, ap, TQREC_AREA_CRC)', '(diag_slice(0xFFFF, ap, TQREC_AREA_CRC + 3u), diag_slice(0xFFFF, ap, TQREC_AREA_CRC))'),
    ('scan-index-any-session', 'rec_store.c', 'if ((h->session == session) && (h->index > A->index))', '(void) session; if (h->index > A->index)'),
    ('scan-index-the-last', 'rec_store.c', 'if ((h->session == session) && (h->index > A->index))', 'if (h->session == session)'),
    ('area-any-form', 'rec_store.c', ' && (ap[TQREC_A_FORM] == TQREC_FORM)', ''),
    ('area-any-magic', 'rec_store.c', '(*(const uint32_t *) (const void *) ap == TQREC_AREA_MAGIC) && ', ''),
    ('area-no-crc', 'rec_store.c', '(diag_slice(0xFFFF, ap, TQREC_AREA_CRC) == a16[TQREC_AREA_CRC / 2u]) && ', ''),
    ('not-ready-fits', 'rec_store.c', 'rec_ready() && (p < TQREC_AREA_PAGES); p++) {\n        if (rec_at', '(p < TQREC_AREA_PAGES); p++) {\n        if (rec_at'),
    ('index-255-fits', 'rec_store.c', ' && (A->index < 255u)', ''),
    ('index-not-kept', 'rec_store.c', '    A->index = A->hdr.index;\n', ''),
    ('saved-block-not-marked', 'rec_store.c', '        rec_at_change(A->sv_p);\n', ''),
    ('done-no-block-count', 'rec_store.c', '    A->blocks++;\n        A->index = A->hdr', '    A->index = A->hdr'),
    ('header-no-build', 'rec_store.c', '    h->build = DIAG_BUILD_ID;\n', ''),
    ('data-crc-short', 'rec_store.c', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m);', 'A->sv_crc = diag_slice(A->sv_crc, tqrec_buf, m - 1u);'),
    ('epoch-not-above', 'rec_store.c', '    e = (e + 1u) & 0xFFFFu;', '    e = e & 0xFFFFu;'),
    # 473, review F9: above 0xFFFF the new epoch is 1, never 0
    ('f9-epoch-wraps-to-0', 'rec_store.c', '    e = (e + 1u) & 0xFFFFu;', '    e = e + 1u;'),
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
    ('boot-erased-by-first-byte', 'rec_store.c', '    for (uint32_t i = 0; e && (i < 256u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n', '    for (uint32_t i = 0; e && (i < 1u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n'),
    ('boot-erased-but-the-last-byte', 'rec_store.c', '    for (uint32_t i = 0; e && (i < 256u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n', '    for (uint32_t i = 0; e && (i < 255u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n'),
    ('boot-blocks-lost', 'rec_store.c', '    for (uint32_t i = 0; e && (i < 256u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n', ''),
    ('boot-old-data-not-ready', 'rec_store.c', '    for (uint32_t i = 0; e && (i < 256u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n', '    for (uint32_t i = 0; (i < 256u); i++) if (ap[i] != 0xFFu) { A->area = TQREC_NOT_READY; return; }\n'),
    ('boot-first-page-not-scanned', 'rec_store.c', '    for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {\n        const', '    for (uint32_t p = 2; p < TQREC_AREA_PAGES; p++) {\n        const'),
    ('boot-last-page-not-scanned', 'rec_store.c', '    for (uint32_t p = 1; p < TQREC_AREA_PAGES; p++) {\n        const', '    for (uint32_t p = 1; p < TQREC_AREA_PAGES - 1u; p++) {\n        const'),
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
    ('erase-next-kept', 'rec_store.c', '            rec_no_block();\n', '            A->blocks = 0;\n'),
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
    # image 3 (549), recipe 6: the PWM ring (rec_pwm.h / rec_pwm.c) and its engine (rec_engine.c)
    ('pw-isr0-readings-swapped', 'rec_pwm.h', 'L->lat[0] | ((uint32_t) L->lat[1] << 16);', 'L->lat[1] | ((uint32_t) L->lat[0] << 16);'),
    ('pw-isr0-meta-of-this-cycle', 'rec_pwm.h', '    r[0] = L->meta_w[0] |', '    L->meta_w[0] = m0;\n    r[0] = L->meta_w[0] |'),
    ('pw-isr0-duty-bit7-lost', 'rec_pwm.h', ' | ((duty & 0x80u) << 8)', ''),
    ('pw-isr0-freeze-a-record-early', 'rec_pwm.h', '        if (!post) {', '        if (post <= 1u) { post = 0;'),
    ('pw-isr0-oldest-off', 'rec_pwm.h', 'L->frz_idx[run] = (uint16_t) idx;', 'L->frz_idx[run] = (uint16_t) (idx - 1u);'),
    ('pw-isr0-third-ring', 'rec_pwm.h', 'if (run >= PW_WINDOWS) return;', 'if (run > PW_WINDOWS) return;'),
    ('pw-isr1-writes-off', 'rec_pwm.h', '    if (!pw_on) return;\n    volatile uint16_t *l = PW->lat;', '    volatile uint16_t *l = PW->lat;'),
    ('pw-pass-post-short', 'rec_pwm.c', 'L->post = (uint16_t) PW_POST;', 'L->post = (uint16_t) (PW_POST - 1u);'),
    ('pw-pass-fires-twice', 'rec_pwm.c', 'if ((rec_trig.on == REC_TRIG_FIRED) && !L->fired) {', 'if (rec_trig.on == REC_TRIG_FIRED) {'),
    ('pw-pass-zero-v-for-w', 'rec_pwm.c', 'e->bias_w = PW_U16(motor_isr, 10);', 'e->bias_w = PW_U16(motor_isr, 8);'),
    ('pw-take-oldest-of-window-0', 'rec_pwm.c', 'pw_evt(taken)->oldest = (uint16_t) (L->frz_idx[taken] & (PW_N - 1u));', 'pw_evt(taken)->oldest = (uint16_t) (L->frz_idx[0] & (PW_N - 1u));'),
    ('pw-turn-a-record-short', 'rec_pwm.c', '        pw_rev(q, o, PW_N);', '        pw_rev(q, o, PW_N - 1u);'),
    ('pw-start-no-clear', 'rec_pwm.c', '    memset(tqrec_ring, 0, PW_STATE_AT + sizeof(pw_t));', '    memset(tqrec_ring + PW_STATE_AT, 0, sizeof(pw_t));'),
    ('pw-turn-on-every-save', 'rec_engine.c', '    else if (rec_pwm()) pw_turn(R->trig);', '    if (rec_pwm()) pw_turn(R->trig);'),
    ('pw-rearm-at-once', 'rec_engine.c', '(R->trig == 1u) && !R->end && (t >= PW_REARM_MS)', '(R->trig == 1u) && !R->end'),
    ('pw-first-arming-at-once', 'rec_engine.c', '(rec_trig.on == REC_TRIG_OFF) && (t >= PW_FILL_MS)', '(rec_trig.on == REC_TRIG_OFF)'),
    ('pw-pre-n-wrong', 'rec_engine.c', 'h->pre_n = PW_N - PW_POST;', 'h->pre_n = PW_POST;'),
    ('pw-lead-next-not-written', 'rec_pwm.c', '        pw_evt(L->late - 1u)->lead_next = ui16_lead_total_q8_8;\n', ''),
    ('pw-lead-next-at-the-fire', 'rec_pwm.c', '            L->late = (uint8_t) (k + 1u);\n', '            L->late = 0; e->lead_next = ui16_lead_total_q8_8;\n'),
    ('pw-lead-next-window-0', 'rec_pwm.c', 'pw_evt(L->late - 1u)->lead_next', 'pw_evt(0)->lead_next'),
    ('pw-lead-next-every-pass', 'rec_pwm.c', '        L->late = 0;\n    }', '    }'),
    ('pw-lead-not-at-fire', 'rec_pwm.c', '            e->lead = ui16_lead_total_q8_8;\n', ''),
    ('pw-vbus-not-written', 'rec_pwm.c', '            e->vbus = ui16_adc_voltage;\n', ''),
    ('begin-keeps-the-trigger', 'rec_pwm.c', '    rec_trig.on = 0;                                // the card before', '    (void) 0;                                       // the card before'),
    ('begin-keeps-the-trigger-sampled', 'rec_engine.c', '        rec_trig.on = 0;                // the card before', '        (void) 0;                       // the card before'),
    ('pw-rearm-after-stop', 'rec_engine.c', '} else if (!stop && (R->trig == 1u)', '} else if ((R->trig == 1u)'),
    ('pw-dur-not-windows', 'rec_engine.c', '    h->dur = (uint16_t) n;', '    h->dur = 0;'),
    ('pw-stop-before-freeze', 'rec_engine.c', '    if (stop && !coming) {', '    if (stop && (coming | 1u)) {'),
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


def stale():
    """the mutants whose text is not found exactly once in the tree (in make test: a list that went stale unseen, nine of them at
    549's freeze); no mutant is built or run"""
    return [(name, fn, open(os.path.join(REPO, fn)).read().count(old)) for name, fn, old, new in MUTANTS
            if open(os.path.join(REPO, fn)).read().count(old) != 1]


def main():
    keep = '--keep' in sys.argv
    if '--stale' in sys.argv:
        if not MUTANTS:
            print('tqrec_mut --stale: FAIL - no mutants listed (the check cannot run)')
            return 1
        bad = stale()
        for name, fn, n in bad:
            print('tqrec_mut --stale: FAIL %s: its text is found %d times in %s' % (name, n, fn))
        print('tqrec_mut --stale: %s - %d mutants, %d stale' % ('FAIL' if bad else 'ALL OK', len(MUTANTS), len(bad)))
        return 1 if bad else 0
    jobs = []
    for name, fn, n in stale():
        print('tqrec_mut: %s: the text to mutate is found %d times in %s - the mutant list is stale' % (name, n, fn))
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
