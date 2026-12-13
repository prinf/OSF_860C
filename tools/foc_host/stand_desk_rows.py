#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# stand_desk_rows.py - the desk's rows for L2 (573) and plan section 14: Stand A's run table on stand_desk (the firmware's
# loop_act.c, loop_stand.c and loop_guard.c on l1w.c's plant). Usage: stand_desk_rows.py PATH_TO_STAND_DESK
#
# THESE PASS LINES PIN THE ROWS SECTION 14d MEASURED (2026-12-13): they were written AFTER the rows were first seen, so they
# are a regression pin with margins, not a prediction. The sum floor is Stand A's 2 A (the hub's ruling) unless a row
# names another. Peaks in A, the true phase current (the plant's), not the readings.
# CONTROLS (each must show the short): the same stop with every end at once (DESK_END_OFF), (a) in section 14c.
import os
import re
import subprocess
import sys

EXE = sys.argv[1]
FLOOR = {'DESK_SUM_FLOOR_A': '2'}
# (name, table, level, frame_err_deg, env, the pass line as a function of the parsed fields, its words)
ROWS = [
    ('level 1 at rest', 5, 1, 0, {}, lambda r: r['end_cause'] == 1 and r['ipeak_on'] < 12, 'done; the peak under 12 A'),
    ('level 2 spin, no fault', 5, 2, 0, {}, lambda r: r['end_cause'] == 1 and r['ipk_off'] < 3, 'done; no short (under 3 A after)'),
    ('level 3 spin, no fault', 5, 3, 0, {}, lambda r: r['end_cause'] == 1 and r['ipk_off'] < 3, 'done; no short'),
    # the planted runs: their abort is the point (the frame step: the voltage check, then (b); the lowered trip: the trip).
    # The 3-level row first read 'done' (written from the desk before the voltage check existed): a wrong row, fixed
    ('3-level table, level 3 = the planted frame run', 3, 3, 0, {}, lambda r: r['guard'] == 2 and r['stage2'] == 'rest' and r['ipk_off'] < 3,
     'aborted by the voltage check; (b) to rest; no short'),
    ('5-level table, level 4 = the planted frame run', 5, 4, 0, {}, lambda r: r['guard'] == 2 and r['stage2'] == 'rest' and r['ipk_off'] < 3,
     'the same'),
    ('5-level table, level 5 = the planted lowered trip (3 A)', 5, 5, 0, {}, lambda r: r['trips'] == 1 and r['ipeak_on'] < 6,
     'the lowered trip fires; the peak under 6 A'),
    ('frame 40 deg, level 2', 5, 2, 40, {}, lambda r: r['guard'] == 2 and r['stage2'] == 'rest' and r['ipk_stage1'] < 4 and r['ipk_off'] < 3,
     'the voltage check; (b) to rest; stage 1 under 4 A; no short'),
    ('frame 40 deg, level 3', 5, 3, 40, {}, lambda r: r['guard'] == 2 and r['stage2'] == 'rest' and r['ipk_off'] < 3, 'the same at 10 A'),
    ('speed reads 150 %, level 2', 5, 2, 0, {'DESK_FAULT': 'speed'}, lambda r: r['end_cause'] == 13 and r['stage2'] == 'rest' and r['ipk_off'] < 3,
     'the speed stop (false); (b) to rest; no short'),
    ('cap ignored, level 2', 5, 2, 0, {'DESK_NOCAP': '1'}, lambda r: r['end_cause'] == 13 and r['ipk_off'] < 1 and r['ipk_stage1'] < 6,
     'the speed stop; stage 1 holds; no short'),
    ('U stuck, level 2', 5, 2, 0, {'DESK_FAULT': 'stuck'}, lambda r: r['guard'] == 3, 'the sum check fires'),
    ('V at 60 %, level 3', 5, 3, 0, {'DESK_FAULT': 'scale'}, lambda r: r['guard'] == 3, 'the sum check fires (2 A floor)'),
    ('V at 60 %, level 3, 12c floor 5 A', 5, 3, 0, {'DESK_FAULT': 'scale', 'DESK_SUM_FLOOR_A': '5'}, lambda r: r['guard'] == 0 and r['end_cause'] == 1,
     'NOT caught at 5 A (why the floor is 2 A)'),
    ('the readings sign-broken, level 2', 5, 2, 0, {'DESK_FAULT': 'broken'}, lambda r: r['trips'] == 1, 'the 28 A trip'),
    ('cap ignored, the pass frozen in stage 1, level 2', 5, 2, 0, {'DESK_NOCAP': '1', 'DESK_S1': 'frozen'},
     lambda r: r['stage2'] == 'fallback' and r['stage2_ms'] <= 20, 'the 20 ms fallback fires'),
    ('frame 40 deg, the pass frozen, level 3', 5, 3, 40, {'DESK_S1': 'frozen'}, lambda r: r['stage2'] == 'fallback' and r['stage2_ms'] <= 20,
     'the fallback'),
    ('speed 150 %, the pass frozen, level 3', 5, 3, 0, {'DESK_FAULT': 'speed', 'DESK_S1': 'frozen'},
     lambda r: r['stage2'] == 'fallback' and r['stage2_ms'] <= 200, 'the fallback (by the rising speed, under 200 ms)'),
    ('cap ignored, the dead time reversed in stage 1, level 2', 5, 2, 0, {'DESK_NOCAP': '1', 'DESK_S1': 'deadtime'},
     lambda r: r['stage2'] == 'fallback' and r['stage2_ms'] <= 20, 'the fallback'),
]
CONTROLS = [
    ('CONTROL cap ignored, every end at once', 5, 2, 0, {'DESK_NOCAP': '1', 'DESK_END_OFF': '1'}, lambda r: r['ipk_off'] > 40, 'the short (over 40 A)'),
    ('CONTROL no fault, every end at once', 5, 2, 0, {'DESK_END_OFF': '1'}, lambda r: r['ipk_off'] > 20, 'the short (over 20 A)'),
]


def run(table, level, ferr, env):
    e = dict(os.environ)
    for k in list(e):
        if k.startswith('DESK_'):
            del e[k]
    e.update(FLOOR)
    e.update(env)
    out = subprocess.run([EXE, str(table), str(level), str(ferr)], env=e, capture_output=True, text=True, timeout=600)
    line = [x for x in out.stdout.splitlines() if x.startswith('table=')]
    if out.returncode != 0 or len(line) != 1:
        return None
    r = {}
    for k, v in re.findall(r'(\w+)=(\S+)', line[0]):
        if k == 'stage2':
            by, ms = v.split('/')
            r['stage2'] = by
            r['stage2_ms'] = int(ms)
        else:
            r[k] = float(v)
    return r


bad = 0
print('stand_desk_rows: Stand A on the desk (section 14d; the sum floor 2 A unless named)')
for name, table, level, ferr, env, ok, words in ROWS + CONTROLS:
    r = run(table, level, ferr, env)
    good = r is not None and ok(r)
    if r is None:
        got = 'DID NOT RUN'
    else:
        got = 'end %d guard %d stage2 %s/%d stage 1 %.1f A, after %.1f A' % (
            r['end_cause'], r['guard'], r['stage2'], r['stage2_ms'], r['ipk_stage1'], r['ipk_off'])
    print('  %s %s: %s [%s]' % ('ok  ' if good else 'FAIL', name, words, got))
    bad += not good
print('stand_desk_rows: %s (%d failures)' % ('FAIL' if bad else 'ALL OK', bad))
sys.exit(1 if bad else 0)
