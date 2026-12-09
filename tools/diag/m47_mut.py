#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# m47_mut.py - M47 step 1: the mutants of cure 3's code points (TQ_LIM_EXCESS in systick.c / tq_lim.h), each on a COPY
# of the two files (the repo's other headers copied beside them, so that systick.c's quoted includes resolve as from the
# repo; no links), compiled into glue_rel_m47 and run: every mutant must make it fail. Run from tools/diag:
#   python3 -I m47_mut.py [--keep]
import os, shutil, subprocess, sys
REPO = os.path.abspath('../..')
OUT = os.path.abspath('m47mut')
MUTANTS = [
    ('i-gone', 'systick.c', 'tq_step = TQ_LIM_NO_LIMIT;   // M47: (i)', '(void) 0;   // MUTANT: the law slows the rise again'),
    ('ii-gone', 'tq_lim.h', ') fall = 0u;  // M47: band 0', ') (void) 0;  // MUTANT: 433\'s band'),
    ('ii-wide', 'tq_lim.h', '(s->q < (int32_t) (level * 8u))) fall = 0u;  // M47: band 0',
     '(s->q < (int32_t) (level * 4u))) fall = 0u;  // MUTANT: armed from half the ceiling'),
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
]
def main():
    keep = '--keep' in sys.argv
    if not os.path.exists('glue_ride.o'):
        print('m47_mut: glue_ride.o missing - make glue_test first'); return 1
    killed, alive = [], []
    for name, fn, old, new in MUTANTS:
        d = os.path.join(OUT, name)
        shutil.rmtree(d, ignore_errors=True); os.makedirs(d)
        for h in os.listdir(REPO):
            if h.endswith('.h'): shutil.copy2(os.path.join(REPO, h), d)
        shutil.copy2(os.path.join(REPO, 'systick.c'), d)
        src = open(os.path.join(d, fn)).read()
        if src.count(old) != 1:
            print('m47_mut: %s: the text to mutate is found %d times in %s - the mutant list is stale' % (name, src.count(old), fn)); return 1
        open(os.path.join(d, fn), 'w').write(src.replace(old, new))
        exe = os.path.join(d, 'glue_rel_m47')
        cc = os.environ.get('CC', 'gcc').split()
        r = subprocess.run(cc + ['-O1', '-g', '-w', '-DDIAG_HOST', '-DDIAG_TQ_BOOT=4', '-DGLUE_M47', '-DTQ_LIM_EXCESS=1',
                                 '-I', d, '-I', '../lead_sim/stubs', '-I', REPO, '-o', exe, 'glue_rel_test.c', 'glue_ride.o', '-lm'],
                           capture_output=True, text=True)
        if r.returncode:
            print('m47_mut: %s does not compile:\n%s' % (name, r.stderr[-2000:])); return 1
        r = subprocess.run([exe, os.path.join(d, 'out.txt')], capture_output=True, text=True)
        broken = [l.strip() for l in r.stdout.splitlines() if (' broken' in l and not l.rstrip().endswith(': 0 broken')
                  and ' 0 broken' not in l.split(':')[-1][:9]) or 'FAIL' in l]
        if r.returncode:
            killed.append(name)
            why = [l for l in broken if 'FAIL' not in l][:2] or broken[:1]
            print('m47_mut: %-28s killed  (%s)' % (name, ' / '.join(w[:110] for w in why)))
        else:
            alive.append(name)
            print('m47_mut: %-28s ALIVE' % name)
        if not keep: shutil.rmtree(d, ignore_errors=True)
    if not keep: shutil.rmtree(OUT, ignore_errors=True)
    print('m47_mut: %d mutants, %d killed%s' % (len(MUTANTS), len(killed), (', ALIVE: ' + ' '.join(alive)) if alive else ''))
    return 1 if alive else 0
if __name__ == '__main__':
    sys.exit(main())
