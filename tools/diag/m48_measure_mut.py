#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# m48_measure_mut.py - M48: the mutants of the display contract's measured durations (make m48_measure): the not-ready
# window (notinit_test: ebike_app.c's and main.c's own lines) and the automatic save's busy span (autosave_test: the real
# diag_store.c). Each on a COPY, as tqrec_mut.py: the repo's top-level .c / .h files and tools/diag's files for the two
# tests copied into a new folder under ~/.cache/osf-mutate (no links), the one text replaced, the test built there by
# this Makefile's own rule and run in its own process group with a timeout. Every mutant must make its test fail.
# Removals through safe_rm.remove_tree, the one way.
#   python3 -I m48_measure_mut.py [--keep]
# The boot walk's mutant (boot_walk.py) needs an ARM build of 465 with tq_rec.c mutated; it is not run here. Its proof
# (2026-12-09, M48): tqrec_boot's append point stepped one page further (`A->next = (uint8_t) (p + np + 1u);`), 465
# built by tools/images.sh --cache 0 --specs reg-rel-tqrec::1, boot_walk.py on that elf: FAIL (the research note's
# package names the run).
import os, shutil, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm   # the one way a folder of ours is removed (AGENTS.md: resolved, no links, errors shown)
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
BASE = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
OUT = os.path.join(BASE, 'm48meas-%s-%d' % (time.strftime('%Y%m%d-%H%M%S'), os.getpid()))
DIAG_FILES = ('Makefile', 'notinit_test.c', 'autosave_test.c')
TIMEOUT = 60.0
MUTANTS = [
    # (name, file, old, new, the test that must fail)
    ('notinit-timer-39', 'ebike_app.c', 'm_ui8_got_configurations_timer = 40;', 'm_ui8_got_configurations_timer = 39;', 'notinit_test'),
    ('notinit-config-no-delay', 'ebike_app.c', '\t\tui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_START_DELAY;',
     '\t\tui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_WAIT_DELAY;', 'notinit_test'),
    ('notinit-cadence-25ms', 'main.c', '(temp_ticks - ui32_last_controller_ms)  > 25)', '(temp_ticks - ui32_last_controller_ms)  > 24)', 'notinit_test'),
    ('autosave-gap-51', 'diag_store.h', '#define DIAG_SAVE_PAGE_GAP_MS   52u', '#define DIAG_SAVE_PAGE_GAP_MS   51u', 'autosave_test'),
    ('autosave-old-ext-kept', 'diag_store.c', '                (void) diag_flash_page(DIAG_EXT_ADDR(DIAG_REGP_PLACE), 0);\n',
     '', 'autosave_test'),
]


def run_pg(cmd, timeout):
    """cmd in its OWN process group; on the timeout the whole group is killed. (returncode, output, timed_out)"""
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        out, _ = p.communicate(timeout=timeout)
        return p.returncode, out, False
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        out, _ = p.communicate()
        return 124, out, True


def remove(d, root):
    if not safe_rm.remove_tree(d, root):
        raise SystemExit('m48_measure_mut: the removal of %s was REFUSED or failed (above): stopped' % d)


def main():
    keep = '--keep' in sys.argv
    for name, fn, old, new, test in MUTANTS:
        n = open(os.path.join(REPO, fn)).read().count(old)
        if n != 1:
            print('m48_measure_mut: %s: the text to mutate is found %d times in %s - the mutant list is stale' % (name, n, fn))
            return 2
    for test in ('notinit_test', 'autosave_test'):
        rc, out, to = run_pg(['make', '-s', '-C', HERE, test], 600)
        rc2, out2, to2 = run_pg([os.path.join(HERE, test)], TIMEOUT) if rc == 0 else (rc, out, to)
        if rc or rc2:
            print('m48_measure_mut: the unmutated %s fails: no mutant is run\n%s' % (test, (out + out2)[-2000:]))
            return 1
    try:
        return run_mutants(keep)
    finally:                    # every way out (a mutant that does not compile, an exception) removes the run's folder
        if not keep and os.path.lexists(OUT):
            remove(OUT, BASE)


def run_mutants(keep):
    killed, alive = [], []
    # the control first: nothing mutated, each test in a copy as a mutant's, and each must pass
    for name, fn, old, new, test in [('CONTROL', 'main.c', '', '', t) for t in ('notinit_test', 'autosave_test')] + MUTANTS:
        d = os.path.join(OUT, name)
        remove(d, OUT)
        td = os.path.join(d, 'tools', 'diag')
        os.makedirs(td)
        for f in os.listdir(REPO):
            p = os.path.join(REPO, f)
            if (f.endswith('.c') or f.endswith('.h')) and os.path.isfile(p) and not os.path.islink(p):
                shutil.copy2(p, d)
        for f in DIAG_FILES:
            shutil.copy2(os.path.join(HERE, f), td)
        src = open(os.path.join(d, fn)).read()
        open(os.path.join(d, fn), 'w').write(src.replace(old, new))
        rc, out, to = run_pg(['make', '-s', '-C', td, test], 600)
        if rc:
            print('m48_measure_mut: %s does not compile:\n%s' % (name, out[-2000:]))
            return 1
        rc, out, to = run_pg([os.path.join(td, test)], TIMEOUT)
        why = ['killed by timeout (%.0f s)' % TIMEOUT] if to else [l for l in out.splitlines() if l.startswith('FAIL')]
        if name == "CONTROL":
            if rc:
                print("m48_measure_mut: the unmutated copy fails: no mutant is run: %s" % test)
                return 1
            print("m48_measure_mut: CONTROL passes: the unmutated copy, %s" % test, flush=True)
        elif rc:
            killed.append(name)
            print('m48_measure_mut: %-28s killed  (%s)' % (name, (why[0] if why else 'exit %d' % rc)[:130]))
        else:
            alive.append(name)
            print('m48_measure_mut: %-28s ALIVE' % name)
        if not keep:
            remove(d, OUT)
    print('m48_measure_mut: %d mutants, %d killed%s' % (len(MUTANTS), len(killed), (', ALIVE: ' + ' '.join(alive)) if alive else ''))
    return 1 if alive else 0


if __name__ == '__main__':
    sys.exit(main())
