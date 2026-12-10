#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""start_race: M44's race harness for the START PATH (host only; no firmware file changed).

Extracts, verbatim, ebike_app.c's enable / disable clauses (the base's form: not 457's), and from motor.c
motor_enable_pwm, motor_disable_pwm, start_safe_count / start_safe_belt (START_SAFE), phase_trip_cut /
phase_trip_above (ISR1's phase trip), ISR1's fast battery-current trip block and the VADC overcurrent handler - in
the START_SAFE form (477 / 481) or the base's (469 / 437: the control) - and compiles them with
start_race_test.c. Every access the main loop's code makes is a PREEMPTION point; an interrupt that lands while the
code has masked them is PENDING and runs at the unmask, as on the M0. The scenarios and the sweeps (an interrupt at
every point) are in start_race_test.c.

usage: start_race.py run [--base]      the harness on the START_SAFE code (--base: the control on the base's code,
                                       which must show the window and the hang)
       start_race.py mut [NAME ...]    the mutations of the START_SAFE code: each must be KILLED
exit 1 on a failure.
"""
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
OUT = os.environ.get('STARTRACE_OUT') or os.path.join(HERE, 'startrace_build')
sys.path.insert(0, HERE)
from fv_race import ExtractError, match_brace, resolve_fv, extract_clauses, extract_function, defines   # noqa: E402

SS_IF = '#if DIAG_BUILD && DIAG_START_SAFE'


def resolve_ss(src, ss):
    """keep one branch of each '#if DIAG_BUILD && DIAG_START_SAFE' block (START_SAFE's if ss, else the base's)"""
    out, stack = [], []
    for ln in src.split('\n'):
        t = ln.strip()
        if t.startswith('#if'):
            stack.append([True, False] if t.split('//')[0].strip() == SS_IF else None)
            if stack[-1]:
                continue
        elif t.startswith('#else') and stack and stack[-1]:
            stack[-1][1] = True
            continue
        elif t.startswith('#elif') and stack and stack[-1]:
            raise ExtractError('an #elif in a DIAG_START_SAFE block')
        elif t.startswith('#endif') and stack:
            if stack.pop():
                continue
        if all((e is None) or (e[1] != ss) for e in stack):
            out.append(ln)
    if stack:
        raise ExtractError('an unclosed #if')
    return '\n'.join(out)


def extract_block(src, head, name):
    if src.count(head) != 1:
        raise ExtractError('%s: %r not found once' % (name, head))
    i = src.index(head)
    return src[i:match_brace(src, src.index('{', i)) + 1]


def gen_app(ss):
    app = open(os.path.join(REPO, 'ebike_app.c')).read()
    mot = resolve_ss(open(os.path.join(REPO, 'motor.c')).read(), ss)
    clauses = extract_clauses(resolve_fv(app, False))
    parts = []
    if ss:
        parts += defines(os.path.join(REPO, 'motor.c'), ['START_SAFE_TRIES', 'START_SAFE_BELT_FATAL'])
        parts += [extract_function(mot, 'static void start_safe_count(uint32_t shift)', 'motor.c')]
    parts += [extract_function(mot, 'void motor_enable_pwm(void) {', 'motor.c'),
              extract_function(mot, 'void motor_disable_pwm(void) {', 'motor.c')]
    if ss:
        parts += ['uint8_t start_safe_seen;      // motor.c: BSS_TAIL(02), the belt\'s first tick seen',
                  extract_function(mot, 'void start_safe_belt(void)', 'motor.c')]
        # the belt's main-loop marker (the critique's finding 2): main.c sets it at the top of every main-loop pass
        mn = open(os.path.join(REPO, 'main.c')).read()
        if not re.search(r'while \(1\) // main loop\s*\{\s*#if DIAG_BUILD && DIAG_START_SAFE\s*start_safe_main = 1u;', mn):
            raise ExtractError('main.c: start_safe_main = 1u is not the first statement of the main loop (the belt would never count)')
        # the zero-learning guard (capture_3_phase_current_offset): its "drive off" line verbatim, and both its uses
        cap = extract_function(mot, 'void capture_3_phase_current_offset(){', 'motor.c')
        # next-base C1: the line reads diag.h's DIAG_DRIVE_OFF() (the one definition, shared with diag_standstill), taken
        # verbatim; it must ask the timer
        dd = re.findall(r'^#if DIAG_START_SAFE\n#define DIAG_DRIVE_OFF\(\)\s+(.+?)\n#else\n#define DIAG_DRIVE_OFF\(\)\s+.+?\n#endif$',
                        open(os.path.join(REPO, 'diag.h')).read(), re.M)
        if len(dd) != 1:
            raise ExtractError('diag.h: DIAG_DRIVE_OFF() not found once in its #if DIAG_START_SAFE / #else form')
        if '!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)' not in dd[0]:
            raise ExtractError('diag.h: the START_SAFE DIAG_DRIVE_OFF() does not ask that slice U is stopped')
        parts += ['#define DIAG_DRIVE_OFF() ' + dd[0].strip()]
        m = re.findall(r'^\s*uint8_t drive_off = [^;\n]*;', cap, re.M)
        if len(m) != 1:
            raise ExtractError('motor.c: the zero guard\'s drive_off line not found once')
        if 'batt_zero_step(&batt_zero, ui32_adc_battery_current_15b, drive_off)' not in cap or 'if (drive_off) {' not in cap:
            raise ExtractError('motor.c: the zero guard is not used by both the battery zero and the phase zeros')
        if 'ui8_motor_enabled == 0)' in cap.replace('(ui8_motor_enabled == 0) &&', ''):
            raise ExtractError('motor.c: a zero learning still keyed on the flag alone')
        parts += ['uint8_t sr_drive_off(void)\n{\n' + m[0] + '\n    return drive_off;\n}']
    parts += [extract_function(mot, '__attribute__((noinline)) static void phase_trip_cut(', 'motor.c'),
              extract_function(mot, '__attribute__((noinline)) static void phase_trip_above(', 'motor.c'),
              extract_function(mot, 'void VADC0_G0_0_IRQHandler() {', 'motor.c'),
              'void sr_isr1_idc(void)\n{\n' + extract_block(mot, '    if(ui32_adc_battery_current_15b > IDC_FAST_TRIP) {',
                                                          'motor.c') + '\n}',
              'void sr_isr1_trip(int32_t i)\n{\n    phase_trip_above(i, i, i, 0);\n}']
    d = defines(os.path.join(REPO, 'ebike_app.h'),
                ['ERROR_MOTOR_BLOCKED', 'ERROR_THROTTLE', 'ERROR_FATAL', 'ERROR_BATTERY_OVERCURRENT'])
    d += defines(os.path.join(REPO, 'main.h'), ['ERPS_SPEED_OF_MOTOR_REENABLING'])
    c = ['// generated by start_race.py from ebike_app.c, motor.c, ebike_app.h, main.h (verbatim; motor.c in its %s form)'
         % ('START_SAFE' if ss else 'base'), '#include "sr_env.h"', '#define DIAG_BUILD 1', '#define DIAG_FV 0'] + d + [
        'const uint8_t sr_error_fatal = ERROR_FATAL;      // (ebike_app.h, for the test)',
        'const uint8_t sr_error_ovc = ERROR_BATTERY_OVERCURRENT;      // (ebike_app.h, for the test)',
        'void sr_app_clause(void)', '{', clauses, '}', ''] + parts
    return '\n'.join(c) + '\n'


def build(tag, ss, mutate=None):
    d = os.path.join(OUT, tag)
    if os.path.isdir(d) and not os.path.islink(d):
        shutil.rmtree(d)
    os.makedirs(d)
    app = gen_app(ss)
    if mutate:
        old, new = mutate
        if app.count(old) != 1:
            raise ExtractError('mutation: %r found %d times' % (old[:60], app.count(old)))
        app = app.replace(old, new)
    open(os.path.join(d, 'sr_app.c'), 'w').write(app)
    exe = os.path.join(d, 'start_race')
    cmd = ['gcc', '-O1', '-g', '-std=gnu11', '-Wall', '-Wno-unused-function', '-DSR_SS=%d' % ss,
           '-I', os.path.join(HERE, 'startrace'), '-o', exe, os.path.join(HERE, 'start_race_test.c'),
           os.path.join(d, 'sr_app.c')]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise ExtractError('build: ' + r.stderr[-1500:])
    return exe


def run_exe(exe, args=(), timeout=900):
    r = subprocess.run([exe] + list(args), capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout, r.stderr


def cmd_run(argv):
    if '--base' in argv:
        exe = build('base', 0)
        rc, out, err = run_exe(exe, ['--base'])
    else:
        exe = build('main', 1)
        rc, out, err = run_exe(exe)
    sys.stdout.write(out)
    sys.stderr.write(err)
    return rc


# (name, old, new, what) - each must be KILLED by the START_SAFE run
MUTATIONS = [
    ('no-mask', '        __disable_irq();\n        if (!ui8_motor_enabled', '        if (!ui8_motor_enabled', 'the tries not masked'),
    ('no-retest-flag', '        if (!ui8_motor_enabled || phase_trip_hold) break;', '        if (phase_trip_hold) break;',
     'the flag not read again under the mask'),
    ('no-retest-faults', '        if (fault_idc_fast || fault_phase_current_peak\n', '        if (0\n',
     'the latched trip flags not read again (a trip between the clause\'s tests and its flag write)'),
    ('no-retest-errors', '            || (ui8_m_system_state & (ERROR_MOTOR_BLOCKED | ERROR_BATTERY_OVERCURRENT | ERROR_THROTTLE | ERROR_FATAL))) break;',
     '            ) break;', 'the error bits not read again (the VADC overcurrent between the tests and the flag write)'),
    ('no-retest-flag-hold', '        if (!ui8_motor_enabled || phase_trip_hold) break;', '        if (0) break;',
     'neither the flag nor the hold read again (the phase cut after the flag write)'),
    ('no-retest-hold', '        if (!ui8_motor_enabled || phase_trip_hold) break;', '        if (!ui8_motor_enabled) break;',
     'the hold not read again under the mask'),
    ('retest-once', '        if (!ui8_motor_enabled || phase_trip_hold) break;',
     '        if ((tries == 1u + START_SAFE_TRIES) && (!ui8_motor_enabled || phase_trip_hold)) break;',
     'the flag read again before the first try only (a cut between two tries)'),
    ('unmask-early', """    if (!ok) {                                          // (still masked)""",
     """    __set_PRIMASK(primask);\n    if (!ok) {""", 'the unmask before the failed start is cleaned up'),
    ('retry-uncounted', '        if (!--tries) {', '        if (!tries) {', 'the retry never counts (the hang)'),
    ('retry-short', '    uint32_t tries = 1u + START_SAFE_TRIES;', '    uint32_t tries = START_SAFE_TRIES;',
     'one try fewer than the first start and 10 retries'),
    ('fail-no-fatal', '        if (fatal) ui8_m_system_state |= ERROR_FATAL;', '', 'a failed start without the fatal error'),
    ('fatal-on-cut', '        if (fatal) ui8_m_system_state |= ERROR_FATAL;', '        ui8_m_system_state |= ERROR_FATAL;',
     'the fatal error after a cut too (an ordinary trip would end the ride)'),
    ('fail-no-count', '        if (!--tries) { start_safe_count(8u); fatal = 1; break; }',
     '        if (!--tries) { fatal = 1; break; }', 'a failed start not counted'),
    ('fail-left-on', """        motor_disable_pwm();
        ui8_motor_enabled = 0;
        if (fatal)""", """        ui8_motor_enabled = 0;
        if (fatal)""", 'a failed start leaves the timers as they are'),
    ('belt-no-main', '        } else if (start_safe_main) {', '        } else if (1) {',
     'the belt\'s 2nd tick counted without a main-loop pass (a tail-chained tick in the disable clause\'s gap)'),
    ('belt-one-tick', '        if (!start_safe_seen) {', '        if (0) {', 'the belt on one tick (false events at the disable clause)'),
    ('belt-never', '            motor_disable_pwm();\n            start_safe_count(0u);',
     '            start_safe_count(0u);', 'the belt counts but does not stop the bridge'),
    ('belt-no-count', '            motor_disable_pwm();\n            start_safe_count(0u);', '            motor_disable_pwm();',
     'the belt not counted'),
    ('belt-fatal-4', '(start_safe_n & 0xFFu) >= START_SAFE_BELT_FATAL', '(start_safe_n & 0xFFu) > START_SAFE_BELT_FATAL',
     'the fatal error at the 4th belt event'),
    ('zero-flag-only', '#define DIAG_DRIVE_OFF() ((ui8_motor_enabled == 0u) && !XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW))',
     '#define DIAG_DRIVE_OFF() ((ui8_motor_enabled == 0u))', 'the zero learning (and diag_standstill) on the flag alone'),
    ('count-wrap', "    if (((n >> shift) & 0xFFu) != 0xFFu) start_safe_n", "    if (1) start_safe_n",
     'the counts wrap at 255'),
    # the review of 477 / 481 (2026-12-10): F1 (a), (b); F2; F5 - each survived the harness before its fix
    ('end-masked', '\n    __set_PRIMASK(primask);\n}\n', '\n}\n', 'returns with the interrupts masked for ever (F1 a)'),
    ('end-enabled', '\n    __set_PRIMASK(primask);\n}\n', '\n    __enable_irq();\n}\n',
     'restores the interrupts ENABLED whatever they were on entry (F1 b)'),
    ('retest-before-mask', '''        __disable_irq();
        if (!ui8_motor_enabled || phase_trip_hold) break;           // a cut: the flag is 0 already, the timers stopped''',
     '''        if (!ui8_motor_enabled || phase_trip_hold) break;
        __disable_irq();''', 'the flag and the hold read again BEFORE the mask (F2)'),
    ('no-just-starting', '        motor_just_starting = true;\n', '', 'a try does not set motor_just_starting: a start from the old duty (F5)'),
]


SURVIVE_OK = {
    'no-retest-flag': 'equivalent since the critique\'s finding 1: every interrupt that writes the flag 0 leaves a mark the'
                      ' step reads again (phase_trip_cut the hold, the fast Idc trip fault_idc_fast, the VADC interrupt'
                      ' ERROR_BATTERY_OVERCURRENT); the other writers run in the main loop, not concurrently. Kept as the'
                      ' plan wrote it; no-retest-flag-hold (both gone) must be killed',
    'no-retest-hold': 'equivalent: the hold is set only together with the flag 0 (phase_trip_cut, motor.c), so the flag\'s '
                      're-test under the mask covers it; the hold\'s re-test is kept as the plan wrote it (see'
                      ' no-retest-flag-hold)',
    'unmask-early': 'equivalent in every state the parties can make: a failed or refused start leaves no slice running '
                    '(U never ran; V / W: stopped by motor_disable_pwm in either order), and a cut between the unmask and '
                    'the clean-up writes the same flag 0; kept masked so the clean-up is one step',
}


def mut_one(m):
    name, old, new, what = m
    try:
        exe = build('mut-' + name, 1, mutate=(old, new) if old is not None else None)      # (None: the control)
        rc, out, err = run_exe(exe)
    except ExtractError as e:
        return 'error', 'ERROR     %-16s %s' % (name, e)
    except subprocess.TimeoutExpired:
        return 'killed', 'killed    %-16s %-60s [timeout]' % (name, what)
    if rc != 0:
        first = err.strip().splitlines()
        return 'killed', 'killed    %-16s %-60s %s' % (name, what, first[0][:120] if first else 'rc %d' % rc)
    if name in SURVIVE_OK:
        return 'equiv', 'SURVIVES  %-16s %-50s as named: %s' % (name, what, SURVIVE_OK[name])
    return 'survived', 'SURVIVED  %-16s %s' % (name, what)


def cmd_mut(argv):
    names = [a for a in argv if not a.startswith('-')]
    todo = [m for m in MUTATIONS if not names or m[0] in names]
    from concurrent.futures import ProcessPoolExecutor
    sys.path.insert(0, os.path.join(HERE, '..'))
    import runbudget
    kind, line = mut_one(('control', None, None, 'nothing mutated'))
    if kind != 'survived':
        print('start_race: the unmutated copy fails: no mutant is run\n' + line)
        return 1
    print('start_race: CONTROL passes: the unmutated copy', flush=True)
    n = {'killed': 0, 'survived': 0, 'equiv': 0, 'error': 0}
    with ProcessPoolExecutor(runbudget.jobs(len(todo))) as ex:
        for kind, line in ex.map(mut_one, todo):
            print(line, flush=True)
            n[kind] += 1
    print('start_race mutations: %d killed, %d survived, %d survive as named, %d errors' % (n['killed'], n['survived'],
                                                                                       n['equiv'], n['error']))
    return 1 if n['survived'] or n['error'] else 0


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('run', 'mut'):
        print(__doc__)
        return 2
    try:
        return cmd_run(sys.argv[2:]) if sys.argv[1] == 'run' else cmd_mut(sys.argv[2:])
    except ExtractError as e:
        print('start_race: extraction: %s' % e)
        return 1


if __name__ == '__main__':
    sys.exit(main())
