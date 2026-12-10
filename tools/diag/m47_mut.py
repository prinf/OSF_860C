#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# m47_mut.py - M47 step 1: the mutants of cure 3's code points (TQ_LIM_EXCESS in systick.c / tq_lim.h), each on a COPY
# of the two files (the repo's other headers copied beside them, so that systick.c's quoted includes resolve as from the
# repo; no links), compiled into glue_rel_m47 and run: every mutant must make it fail. Run from tools/diag:
#   python3 -I m47_mut.py [--keep]
import os, shutil, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # python3 -I: the tool's own folder
import safe_rm   # the one way a folder of ours is removed (AGENTS.md: resolved, no links, errors shown)
REPO = os.path.abspath('../..')
OUT = os.path.abspath('m47mut')
MUTANTS = [
    ('i-gone', 'systick.c', 'tq_step = TQ_LIM_NO_LIMIT;   // M47: (i)', '(void) 0;   // MUTANT: the law slows the rise again'),
    ('ii-gone', 'tq_lim.h', ') fall = 0u;  // M47: band 0', ') (void) 0;  // MUTANT: 433\'s band'),
    ('ii-wide', 'tq_lim.h', '(s->q < (int32_t) (level * 8u))\n#if TQ_LIM_EXCESS_373',
     '(s->q < (int32_t) (level * 4u))\n#if TQ_LIM_EXCESS_373'),     # MUTANT: armed from half the ceiling (M47 F1: re-anchored)
    ('iii-start18', 'tq_lim.h', 'return TQ_LIM_START_TODAY;     // M47: the pedals start at 30', 'return start3;     // MUTANT'),
    ('iii-throwback', 'systick.c', ') start = 0;   // M47: (iii) no throw-back', ') start = start;   // MUTANT'),
    ('iii-never-set', 'systick.c', 'tq_excess_down = 1u;     // M47', '(void) 0;     // MUTANT'),
    ('iii-never-cleared', 'systick.c', 'tq_excess_down = 0;   // M47: the assist run ended', '(void) 0;   // MUTANT'),
    ('iii-cleared-motor-off-only', 'systick.c',
     'if (!ui8_motor_enabled || !ui8_controller_adc_battery_current_target) tq_excess_down = 0;',
     'if (!ui8_motor_enabled) tq_excess_down = 0;'),
    ('margin-gone', 'tq_lim.h', 'ped = ((ped + TQ_LIM_EXCESS_MARGIN) < level) ? ped + TQ_LIM_EXCESS_MARGIN : level;',
     'ped = ped;     // MUTANT: the ceiling at the demand'),
    ('margin-not-capped', 'tq_lim.h', 'ped = ((ped + TQ_LIM_EXCESS_MARGIN) < level) ? ped + TQ_LIM_EXCESS_MARGIN : level;',
     'ped = ped + TQ_LIM_EXCESS_MARGIN;     // MUTANT: over the level setting'),
    ('no-ramp-down', 'systick.c',
     '    if (!ui8_motor_enabled || !ui8_controller_adc_battery_current_target) tq_excess_down = 0;',
     '    if ((tq_step < 0) && tq_lim_excess(&tq_lim, tq_lim_thr_cmd, tq_ped_dem)) tq_step = 0;   // MUTANT: no ramp-down\n'
     '    if (!ui8_motor_enabled || !ui8_controller_adc_battery_current_target) tq_excess_down = 0;'),
    # M47 F1 / F4 (the review of 461; build 469): each with the suites that must kill it (SUITES below)
    ('f1-373-step-gone', 'systick.c', 'tq_step = (tq_lim_step373 > 0) ? tq_lim_step373 : 0;', '(void) 0;     // MUTANT: no 373 law on a rise', ['m47_373']),
    ('f1-373-band-gone', 'tq_lim.h', '                && (s->q < (int32_t) (tq_lim_level(s) - (((tq_lim_level(s) >> 1) < TQ_LIM_FF_BAND) ? (tq_lim_level(s) >> 1) : TQ_LIM_FF_BAND)) * 8)',
     '                && 1     /* MUTANT: 373\'s band never arms */', ['m47_373']),
    ('f1-sign-guard-gone', 'systick.c', 'tq_step = (tq_lim_step373 > 0) ? tq_lim_step373 : 0;', 'tq_step = tq_lim_step373;     // MUTANT', ['m47_373']),
    ('f1-373-step-at-ceiling', 'tq_lim.h', '            int32_t l3 = (int32_t) tq_lim_level(s);', '            int32_t l3 = (int32_t) level;     // MUTANT: the ceiling', ['m47_373']),
    ('f4-predicate-ignores-lever', 'tq_lim.h', '(tq_lim_mode(s) == TQ_LIM_MODE_ACT_SCALED) && !(thr_cmd & 1u) && ped;',
     '(tq_lim_mode(s) == TQ_LIM_MODE_ACT_SCALED) && ped;     // MUTANT', ['test_ex', 'test_ex373']),
    ('f4-start30-lever-too', 'tq_lim.h', 'if ((m == TQ_LIM_MODE_ACT_SCALED) && !(thr_cmd & 1u)) return TQ_LIM_START_TODAY;',
     'if (m == TQ_LIM_MODE_ACT_SCALED) return TQ_LIM_START_TODAY;     // MUTANT', ['test_ex', 'test_ex373']),
    ('f4-no-ff-for-pedals', 'tq_lim.h', 'if (tq_lim_excess(s, in->thr_cmd, in->ped_dem) && (s->q < (int32_t) (level * 8u))',
     'if (tq_lim_excess(s, in->thr_cmd, in->ped_dem) && (s->q < (int32_t) 0x7FFFFFFF)', ['m47', 'm47_373']),
    ('f4-margin-120', 'tq_lim.h', '#define TQ_LIM_EXCESS_MARGIN    60u', '#define TQ_LIM_EXCESS_MARGIN    120u', ['m47', 'm47_373']),
    # M49 (build 477; glue_rel_m49): the latch to 373's law, the kept 373-step's reset
    ('m49-latch-mode0', 'tq_lim.h', '#define TQ_LIM_MODE_LATCHED     TQ_LIM_MODE_ACT', '#define TQ_LIM_MODE_LATCHED     TQ_LIM_MODE_OFF', ['m49']),
    ('m49-latch-mode3', 'tq_lim.h', '#define TQ_LIM_MODE_LATCHED     TQ_LIM_MODE_ACT', '#define TQ_LIM_MODE_LATCHED     TQ_LIM_MODE_ACT_SCALED', ['m49']),
    ('m49-latch-site1-only', 'systick.c', '        tq_lim.mode = TQ_LIM_MODE_LATCHED;', '        tq_lim.mode = TQ_LIM_MODE_OFF;     // MUTANT', ['m49']),
    ('m49-latch-site2-only', 'systick.c', '    if (z_tq_grade.tq_latch) tq_lim.mode = TQ_LIM_MODE_LATCHED;', '    if (z_tq_grade.tq_latch) tq_lim.mode = TQ_LIM_MODE_OFF;', ['m49']),
    ('m49-reset-gone', 'tq_lim.h', "        tq_lim_step373 = (int16_t) TQ_LIM_NO_LIMIT; // M49 (469's delta review G1)",
     '        (void) 0; // MUTANT', ['m49']),
    ('m49-reset-mode0-gone', 'tq_lim.h', '        tq_lim_step373 = (int16_t) TQ_LIM_NO_LIMIT; // M49 (G1): as', '        (void) 0; // MUTANT: as', ['m49']),
    ('g1-updated-unfresh', 'tq_lim.h', '            if (in->fresh) {\n                int32_t s3', '            if (1) {\n                int32_t s3', ['m49']),
]
# the harnesses (M47 F1 / F4): m47 = glue_rel_m47 (cure 3), m47_373 = the composition, test_ex(373) = glue_rel_test with the
# switch(es) on. A mutant names its suites (default m47); it is killed when one of them fails - a compile stopped by the
# harness's own pin (the margin's static assert) counts as a kill, any other compile error stops the script
T = ['glue_rel_off.trace', 'glue_rel_305.trace']
SUITES = {'m47': (['-DDIAG_TQ_BOOT=4', '-DGLUE_M47', '-DTQ_LIM_EXCESS=1'], ['out.txt']),
          'm47_373': (['-DDIAG_TQ_BOOT=4', '-DGLUE_M47', '-DTQ_LIM_EXCESS=1', '-DTQ_LIM_EXCESS_373=1'], ['out.txt']),
          'test_ex': (['-DTQ_LIM_EXCESS=1'], T),
          'test_ex373': (['-DTQ_LIM_EXCESS=1', '-DTQ_LIM_EXCESS_373=1'], T),
          'm49': (['-DDIAG_TQ_BOOT=4', '-DGLUE_M47', '-DGLUE_M49', '-DTQ_LIM_EXCESS=1', '-DTQ_LIM_EXCESS_373=1', '-DDIAG_LATCH373=1'], ['m49'])}
def main():
    keep = '--keep' in sys.argv
    if not os.path.exists('glue_ride.o'):
        print('m47_mut: glue_ride.o missing - make glue_test first'); return 1
    killed, alive = [], []
    # the control first: nothing mutated, every suite, and each must pass
    for mu in [('CONTROL', 'tq_lim.h', None, None, list(SUITES))] + MUTANTS:
        name, fn, old, new = mu[:4]
        suites = mu[4] if len(mu) > 4 else ['m47']
        d = os.path.join(OUT, name)
        if not safe_rm.remove_tree(d, OUT): return 1
        os.makedirs(d)
        for h in os.listdir(REPO):
            if h.endswith('.h'): shutil.copy2(os.path.join(REPO, h), d)
        shutil.copy2(os.path.join(REPO, 'systick.c'), d)
        src = open(os.path.join(d, fn)).read()
        if old is not None and src.count(old) != 1:
            print('m47_mut: %s: the text to mutate is found %d times in %s - the mutant list is stale' % (name, src.count(old), fn)); return 1
        if old is not None: open(os.path.join(d, fn), 'w').write(src.replace(old, new))
        cc = os.environ.get('CC', 'gcc').split()
        by = None
        for su in suites:
            flags, args = SUITES[su]
            exe = os.path.join(d, 'h_' + su)
            r = subprocess.run(cc + ['-O1', '-g', '-w', '-DDIAG_HOST'] + flags + ['-I', d, '-I', '../lead_sim/stubs', '-I', REPO, '-o', exe,
                                     'glue_rel_test.c', 'glue_ride.o', '-lm'], capture_output=True, text=True)
            if r.returncode:
                if 'the margin is 60' in r.stderr:
                    by = '%s: the margin pinned (static assert)' % su; break
                print('m47_mut: %s does not compile for %s:\n%s' % (name, su, r.stderr[-2000:])); return 1
            r = subprocess.run([exe] + [os.path.join(d, a) if a == 'out.txt' else a for a in args], capture_output=True, text=True)
            if r.returncode:
                why = [l.strip() for l in r.stdout.splitlines() if 'FAIL' in l or (' broken' in l and ': 0 broken' not in l
                       and ' 0 of ' not in l)][:2]
                by = '%s: %s' % (su, ' / '.join(w[:110] for w in why)); break
        if name == 'CONTROL':
            if by:
                print('m47_mut: the unmutated copy fails: no mutant is run (%s)' % by); return 1
            print('m47_mut: CONTROL passes: the unmutated copy, every suite', flush=True)
        elif by:
            killed.append(name)
            print('m47_mut: %-28s killed  (%s)' % (name, by))
        else:
            alive.append(name)
            print('m47_mut: %-28s ALIVE (%s)' % (name, ' '.join(suites)))
        if not keep and not safe_rm.remove_tree(d, OUT): return 1
    if not keep and not safe_rm.remove_tree(OUT, os.path.dirname(OUT)): return 1
    print('m47_mut: %d mutants, %d killed%s' % (len(MUTANTS), len(killed), (', ALIVE: ' + ' '.join(alive)) if alive else ''))
    return 1 if alive else 0
if __name__ == '__main__':
    sys.exit(main())
