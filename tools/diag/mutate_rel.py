#!/usr/bin/env python3
"""M22 mutation run: every mutation of the release regime (foc_rel.h) and its hooks (systick.c) must be KILLED by
rel_test or glue_rel_test. Each mutation is applied to a copy of the sources (the repo is never touched); the two tests
are built from that copy and run. A mutation that does not compile is an error of this script, not a kill.
RELEASE.md section 5 item 5 (the 12 + "R on in a brake-held start"), the hub's additions of M22 ("the floor raises the
duty", "the brake zeroes r with the PWM on", "the timer counts progress passes"), and four of our own (marked +).
Usage: python3 mutate_rel.py   (from tools/diag; exit 0 only when every mutation is killed)"""
import os, shutil, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))

# (name, file, [(old, new), ...]) - each old must occur exactly once
M = [
    ('floor applied in the brake branch', 'systick.c',
     [('!(cut_why & (FOC_REC_CUT_OTHER | FOC_REC_CUT_BRAKE))', '!(cut_why & (FOC_REC_CUT_OTHER))')]),
    ('floor applied in a fast-cut ms', 'systick.c',
     [('if (!rel_cut && !(cut_why', 'if (!(cut_why')]),
    ('floor applied in the phase-estimate / low-voltage branch', 'systick.c',
     [('!(cut_why & (FOC_REC_CUT_OTHER | FOC_REC_CUT_BRAKE))', '!(cut_why & (FOC_REC_CUT_BRAKE))')]),
    ('zone test on the larger speed', 'foc_rel.h',
     [('uint32_t erps = (in->erps_f < in->erps) ? in->erps_f : in->erps;', 'uint32_t erps = (in->erps_f > in->erps) ? in->erps_f : in->erps;')]),
    ('Iq without the frame turn', 'foc_rel.h',
     [('iq -= ((int32_t) in->id * eps) >> 15;', '(void) eps;')]),
    ('Iq test dropped', 'foc_rel.h',
     [('(in->reading > in->target) && (iq > 0)) {', '(in->reading > in->target)) {')]),
    ("the step's cap dropped", 'foc_rel.h',
     [('if (st > FOC_REL_STEP) st = FOC_REL_STEP;\n        r -= (int32_t) st;', 'r -= (int32_t) st;')]),
    ('r allowed above 0', 'foc_rel.h',
     [('r += (int32_t) st;\n        if (r > 0) r = 0;', 'r += (int32_t) st;')]),
    ('back-rule sign', 'foc_rel.h',
     [('r += (int32_t) st;\n        if (r > 0) r = 0;', 'r -= (int32_t) st;\n        if (r > 0) r = 0;')]),
    ('the "no growth" gate dropped', 'systick.c',
     [('&& (foc_rel.r_q8_8 >= 0)            // reg-rel (M22): no growth', '&& 1            // reg-rel (M22): no growth')]),
    ('the ramp-up block dropped', 'systick.c',
     [('&& !(foc_rel.flags & FOC_REL_F_ACTIVE)      // reg-rel', '&& 1      // reg-rel')]),
    ('give-up at -25 deg dropped', 'foc_rel.h',
     [('{ r = FOC_REL_MIN; gave = FOC_REL_F_GAVE_UP; hold = 0; if (s->gave_up_min < 255u) s->gave_up_min++; }', '{ r = FOC_REL_MIN; }')]),
    ('the 1 s limit dropped', 'foc_rel.h',
     [('        if (hold >= FOC_REL_HOLD_PASSES) { gave', '        if (0 && (hold >= FOC_REL_HOLD_PASSES)) { gave')]),
    ('R on in a brake-held start', 'foc_rel.h',
     [('if ((start == FOC_REL_START_BRAKE) || (start == FOC_REL_START_RESTART)) s->flags', 'if (start == FOC_REL_START_RESTART) s->flags'),
      ('!((start == FOC_REL_START_ARMED) || (start == FOC_REL_START_HUB))', '!((start == FOC_REL_START_ARMED) || (start == FOC_REL_START_HUB) || (start == FOC_REL_START_BRAKE))')]),
    ('the floor raises the duty (hub)', 'foc_rel.h',
     [('if (duty <= fl) { *at_floor = 1u; return 0u; }', 'if (duty <= fl) { *at_floor = 1u; return (uint32_t) (duty - fl); }')]),
    ('the brake zeroes r with the PWM on (hub)', 'foc_rel.h',
     [('if (brake) return FOC_REL_FREEZE;', 'if (brake) return FOC_REL_ZERO;')]),
    ('the timer counts progress passes (hub)', 'foc_rel.h',
     [('if (zone && floored && !gave && !stepped && (', 'if (zone && floored && !gave && (')]),
    ('+ fw_wants gate dropped (give-back while r != 0)', 'systick.c',
     [('&& (foc_rel.r_q8_8 == 0)            // reg-rel (M22): no give-back', '&& 1            // reg-rel (M22): no give-back')]),
    ('+ trim mode 1 at a brake-held start dropped', 'systick.c',
     [('if (foc_act.start == FOC_ACT_START_BRAKE) mode = LEAD_TRIM_MODE_OFF;', '(void) 0;')]),
    ('+ r left out of the lead sum', 'systick.c',
     [('i32_lead_total_q8_8 += foc_rel.r_q8_8;', ';')]),
    ('+ the floor on the hall speed alone (hub 2026-12-06)', 'foc_rel.h',
     [('if ((vf < v) || (2u * v < vf)) v = vf;', '(void) vf;')]),
    ('the half-speed guard removed (hub 2026-12-06)', 'foc_rel.h',
     [('if ((vf < v) || (2u * v < vf)) v = vf;', 'if (vf < v) v = vf;')]),
    ('+ drive off walks back instead of zeroing', 'foc_rel.h',
     [('if (!enabled) return FOC_REL_ZERO;', 'if (!enabled) return FOC_REL_BACK;')]),
    # ---- the critique's must-fix list (hub rulings 2026-12-06)
    ('M1: the floor for a duty-target reason', 'systick.c',
     [('&& (!(cut_why & FOC_REC_CUT_DUTY_TARGET)', '&& (1')]),
    ('M1: the both-targets-0 case dropped', 'systick.c',
     [('|| ((ui8_controller_duty_cycle_target == 0) && (ui8_controller_adc_battery_current_target == 0)))) {', '|| 0)) {')]),
    ('M3: the target 0 not counted', 'foc_rel.h',
     [('((in->reading > in->target) || (in->target == 0u))) {', '(in->reading > in->target)) {')]),
    ('M3: a pass without the note resets the counter', 'foc_rel.h',
     [('} else if (!floored && (hold > 0u)) hold--;', '} else if (!floored) hold = 0;')]),
    ('M3: a pass without the note does not count down', 'foc_rel.h',
     [('} else if (!floored && (hold > 0u)) hold--;', '}')]),
    ('M3: a down step resets the counter', 'foc_rel.h',
     [('        stepped = 1;\n', '        stepped = 1; hold = 0;\n')]),
    ('M3/M4: not cleared at the time give-up', 'foc_rel.h',
     [('{ gave = FOC_REL_F_GAVE_UP; hold = 0; if (s->gave_up_time', '{ gave = FOC_REL_F_GAVE_UP; if (s->gave_up_time')]),
    ('M3: not cleared at the end of the event', 'foc_rel.h',
     [('{ gave = 0; hold = 0; }', '{ gave = 0; }')]),
    ('M4: the counter not closed at entry', 'foc_rel.h',
     [('if (hold >= FOC_REL_HOLD_PASSES) hold = FOC_REL_HOLD_PASSES - 1u;', ';')]),
    ('M5: the event under way does not keep the zone', 'foc_rel.h',
     [('|| ((s->r_q8_8 < 0) && (in->target == 0u) && (erps >= FOC_REL_ERPS_HOLD))', '|| 0')]),
    ('M5: kept in the zone whatever the target', 'foc_rel.h',
     [('(in->target == 0u) && (erps >= FOC_REL_ERPS_HOLD)', '(erps >= FOC_REL_ERPS_HOLD)')]),
    ('M5: kept in the zone without an event under way', 'foc_rel.h',
     [('((s->r_q8_8 < 0) && (in->target == 0u) && (erps', '((in->target == 0u) && (erps')]),
    ('M6: the target 0 walks back', 'foc_rel.h',
     [('return (target == 0u) ? FOC_REL_FREEZE : FOC_REL_BACK;', 'return FOC_REL_BACK;')]),
    ('M6: a target above 0 frozen too', 'foc_rel.h',
     [('return (target == 0u) ? FOC_REL_FREEZE : FOC_REL_BACK;', 'return FOC_REL_FREEZE;')]),
    ('b2: the low-speed branch jumps after a brake-held start', 'systick.c',
     [('                || (foc_act.start == FOC_ACT_START_BRAKE)   // reg-rel (M22): a brake-held start as after a session latch', '')]),
    ('start code: foc_act.start written every pass (not latched)', 'foc_act.c',
     [('    if (start == FOC_ACT_START_NONE) {\n        mode_raw = FOC_ACT_MODE_OFF;', '    if (in->start != FOC_ACT_START_NONE || start == FOC_ACT_START_NONE) {\n        mode_raw = FOC_ACT_MODE_OFF;')]),
]

def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

def main():
    tmp = tempfile.mkdtemp(prefix='mutate_rel_')
    try:
        src = os.path.join(tmp, 'repo')
        shutil.copytree(REPO, src, ignore=shutil.ignore_patterns('.git', 'build', 'libs', 'rel', '*.o', 'glue_test', 'rel_test', 'glue_rel_test'))
        d = os.path.join(src, 'tools', 'diag')
        r = run('make -s rel_test glue_rel_test >/dev/null 2>&1 && ./rel_test && ./glue_rel_test', d)
        if r.returncode != 0:
            print('ERROR: the unmutated copy does not pass:\n' + r.stdout); return 2
        survivors, errors = [], []
        for name, f, edits in M:
            p = os.path.join(src, f)
            orig = open(p).read()
            s = orig
            for old, new in edits:
                if s.count(old) != 1:
                    errors.append('%s: the text to mutate occurs %d times in %s' % (name, s.count(old), f)); s = None; break
                s = s.replace(old, new)
            if s is None: continue
            open(p, 'w').write(s)
            try:
                b = run('rm -f rel_test glue_rel_test && make -s rel_test glue_rel_test', d)
                if b.returncode != 0:
                    errors.append('%s: does not compile' % name); continue
                t1 = run('./rel_test', d); t2 = run('./glue_rel_test', d)
                killed_by = [n for n, t in (('rel_test', t1), ('glue_rel_test', t2)) if t.returncode != 0]
                print('  %-58s %s' % (name, ('KILLED by ' + ', '.join(killed_by)) if killed_by else 'SURVIVED'))
                if not killed_by: survivors.append(name)
            finally:
                open(p, 'w').write(orig)
        for e in errors: print('  ERROR: ' + e)
        print('mutate_rel: %d mutations, %d killed, %d survived, %d errors: %s' % (
            len(M), len(M) - len(survivors) - len(errors), len(survivors), len(errors),
            'ALL KILLED' if not survivors and not errors else 'NOT ALL KILLED'))
        return 0 if not survivors and not errors else 1
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

if __name__ == '__main__':
    sys.exit(main())
