#!/usr/bin/env python3
"""fv_race: the fixed-vector sequencer's race harness (host only; no firmware file changed, no variant).

Extracts, verbatim, ebike_app.c's enable / disable clauses (from '// check if the motor should be enabled or disabled'
to the end of the 'else if' block) and motor.c's motor_enable_pwm / motor_disable_pwm; puts the clauses in the page's
457 form (hub research/foc/fixed-vector-step-design-2026-12-09.md, 077c321) unless the text already reads fv_drive:
  N2: the disable clause's idle term '(speed 0 && target 0 && duty 0)' -> '(!fv_drive)'
  X1: the enable clause's '(ui8_adc_battery_current_target > 0U)'   -> '(fv_drive)'
compiles them with fvrace/fvr_env.h (every access a preemption point), the sequencer (fvrace/fv_standin.c now; the
firmware's when the go comes: --seq PATH) and fv_race_test.c, and runs every scenario; the sweep scenarios at every
point of every clause pass, with the tick and with the tick and the pass.

usage: fv_race.py run [--quick] [--seq PATH] [--ss 0|1]   the harness (and the refusal-12 build, K held 5 s)
       fv_race.py mut [--seq PATH] [--ss 0|1] [NAME ...]  the mutations: each must be KILLED
--ss 1 (the default since 2026-12-10): motor.c in its START_SAFE form, as build 497 has it (M44: the masked try, the
counted retry and the fatal error, the belt in the tick, its main-loop marker); --ss 0: the base's (457, the record).
exit 1 on a failure.
"""
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
OUT = os.environ.get('FVRACE_OUT') or os.path.join(HERE, 'fvrace_build')   # its own folder per run: runs in parallel
STANDIN = os.path.join(HERE, 'fvrace', 'fv_standin.c')


class ExtractError(Exception):
    pass


def match_brace(s, i):
    """s[i] == '{' -> the index of its closing '}'."""
    depth = 0
    for j in range(i, len(s)):
        if s[j] == '{':
            depth += 1
        elif s[j] == '}':
            depth -= 1
            if depth == 0:
                return j
    raise ExtractError('unbalanced braces')


FV_IF = '#if DIAG_BUILD && DIAG_FV'


def resolve_fv(src, fv):
    """M46: keep one branch of each '#if DIAG_BUILD && DIAG_FV' block (457's if fv, else the base's); other
    preprocessor lines are left as they are (the generated file defines DIAG_BUILD)."""
    out, stack = [], []         # stack: per open #if, None (not ours) or [ours, in_else]
    for ln in src.split('\n'):
        t = ln.strip()
        if t.startswith('#if'):
            stack.append([True, False] if t.split('//')[0].strip() == FV_IF else None)
            if stack[-1]:
                continue
        elif t.startswith('#else') and stack and stack[-1]:
            stack[-1][1] = True
            continue
        elif t.startswith('#elif') and stack and stack[-1]:
            raise ExtractError('an #elif in a DIAG_FV block')
        elif t.startswith('#endif') and stack:
            if stack.pop():
                continue
        if all((e is None) or (e[1] != fv) for e in stack):
            out.append(ln)
    if stack:
        raise ExtractError('an unclosed #if')
    return '\n'.join(out)


def extract_clauses(src):
    a = src.find('// check if the motor should be enabled or disabled')
    if a < 0 or src.count('// check if the motor should be enabled or disabled') != 1:
        raise ExtractError('ebike_app.c: the clauses\' marker not found once')
    i = src.index('if (ui8_motor_enabled', a)
    e1 = match_brace(src, src.index('{', i))
    m = re.match(r'\s*else if', src[e1 + 1:])
    if not m:
        raise ExtractError('ebike_app.c: no else if after the disable clause')
    k = src.index('{', e1 + 1 + m.end())
    e2 = match_brace(src, k)
    text = src[a:e2 + 1]
    if 'motor_enable_pwm();' not in text or 'motor_disable_pwm();' not in text:
        raise ExtractError('ebike_app.c: the clauses do not call motor_enable_pwm / motor_disable_pwm')
    return text


IDLE_RE = re.compile(r'\(\(ui16_motor_speed_erps == 0u\)\s*&& \(ui8_adc_battery_current_target == 0u\)\s*'
                     r'&& \(ui16_g_duty_cycle == 0u\)\)')
ENABLE_TXT = '&& (ui8_adc_battery_current_target > 0U)'


def page_form(text, skip=()):
    """the page's 457 form of the clauses (unless the firmware already has it)."""
    if 'fv_drive' in text:
        return text, 'the firmware\'s own (it reads fv_drive)'
    done = []
    if 'N2' not in skip:
        if len(IDLE_RE.findall(text)) != 1:
            raise ExtractError('ebike_app.c: the idle term not found once')
        text = IDLE_RE.sub('(!fv_drive)', text)
        done.append('N2')
    if 'X1' not in skip:
        if text.count(ENABLE_TXT) != 1:
            raise ExtractError('ebike_app.c: the target term not found once')
        text = text.replace(ENABLE_TXT, '&& (fv_drive)')
        done.append('X1')
    return text, 'the page\'s form applied (%s)' % (', '.join(done) or 'none')


def extract_function(src, sig, name):
    if src.count(sig) != 1:
        raise ExtractError('%s: %r not found once' % (name, sig))
    i = src.index(sig)
    return src[i:match_brace(src, src.index('{', i)) + 1]


def defines(path, names):
    src = open(path).read()
    out = []
    for n in names:
        m = re.findall(r'^#define\s+%s\s+(.+?)(?:\s*//.*)?$' % n, src, re.M)
        if len(m) != 1:
            raise ExtractError('%s: #define %s not found once' % (os.path.basename(path), n))
        out.append('#define %s %s' % (n, m[0].strip()))
    return out


def gen_app(skip=(), ss=1):
    app = open(os.path.join(REPO, 'ebike_app.c')).read()
    mot = open(os.path.join(REPO, 'motor.c')).read()
    # M44: motor.c's START_SAFE blocks resolved to one branch. ss 1 (the default since 2026-12-10): 493, the fixed-vector
    # image with the start path (the hub's ruling (a)): the masked try, the counted retry, the belt and its main-loop
    # marker, as start_race.py takes them; ss 0: 457, the base's motor_enable_pwm (kept as the record)
    if os.path.dirname(os.path.abspath(__file__)) not in sys.path:      # python3 -I: the tool's own folder
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from start_race import resolve_ss
    mot = resolve_ss(mot, ss)
    # 457's own text; for the N2 / X1 kill checks, the base's text with the page's form applied but the skipped term
    clauses, how = page_form(extract_clauses(resolve_fv(app, not skip)), skip)
    en = extract_function(mot, 'void motor_enable_pwm(void) {', 'motor.c')
    if ss:
        if 'void motor_enable_pwm(void) {\n    uint32_t primask = __get_PRIMASK();' not in en:
            raise ExtractError('motor.c: the START_SAFE motor_enable_pwm does not begin with its PRIMASK save')
        mn = open(os.path.join(REPO, 'main.c')).read()
        if not re.search(r'while \(1\) // main loop\s*\{\s*#if DIAG_BUILD && DIAG_START_SAFE\s*start_safe_main = 1u;', mn):
            raise ExtractError('main.c: start_safe_main = 1u is not the first statement of the main loop (the belt would never count)')
        en = '\n'.join(['volatile uint16_t start_safe_n;', 'volatile uint8_t start_safe_main;', 'uint8_t start_safe_seen;'] +
                       defines(os.path.join(REPO, 'motor.c'), ['START_SAFE_TRIES', 'START_SAFE_BELT_FATAL']) +
                       [extract_function(mot, 'static void start_safe_count(uint32_t shift)', 'motor.c'), en,
                        extract_function(mot, 'void start_safe_belt(void)', 'motor.c')])
        how += '; motor.c in its START_SAFE form (497)'
    else:
        how += '; motor.c in its base form (457)'
    dis = extract_function(mot, 'void motor_disable_pwm(void) {', 'motor.c')
    d = defines(os.path.join(REPO, 'ebike_app.h'),
                ['ERROR_MOTOR_BLOCKED', 'ERROR_THROTTLE', 'ERROR_FATAL', 'ERROR_BATTERY_OVERCURRENT'])
    d += defines(os.path.join(REPO, 'main.h'), ['ERPS_SPEED_OF_MOTOR_REENABLING'])
    c = ['// generated by fv_race.py from ebike_app.c, motor.c, ebike_app.h, main.h (verbatim; the clauses: %s)' % how,
         '#include "fvr_env.h"', '#include "fv_seq.h"', '#define DIAG_BUILD 1', '#define DIAG_FV 1          // M46: the clauses in the form of 457 where the source has it',
         '#define fv_drive FVR(fv_drive)          // the switch read by the clauses: a preemption point too'] + d + [
        'void fvr_app_clause(void)', '{', clauses, '}', '', en, '', dis, '']
    return '\n'.join(c), how


def build(tag, seq_src, mutate=None, extra=(), skip=(), ss=1):
    d = os.path.join(OUT, tag)
    if os.path.isdir(d) and not os.path.islink(d):
        shutil.rmtree(d)
    os.makedirs(d)
    app, how = gen_app(skip, ss)
    seq = open(seq_src).read()
    test = open(os.path.join(HERE, 'fv_race_test.c')).read()
    if '#include "fv_fw_body.h"' in seq:        # M46: the firmware's sequencer, its text inlined (the mutations reach it)
        seq = seq.replace('#include "fv_fw_body.h"', open(os.path.join(REPO, 'foc_fv.c')).read())
    if mutate:
        where, old, new = mutate
        tgt = {'seq': seq, 'app': app, 'test': test}[where]
        if isinstance(old, list):               # several edits in one mutant: (old, new) pairs, each found once
            for o, n_ in old:
                if tgt.count(o) != 1:
                    raise ExtractError('mutation: %r found %d times in %s' % (o[:50], tgt.count(o), where))
                tgt = tgt.replace(o, n_)
            old = new = None
        elif isinstance(old, tuple):              # alternatives (the stand-in's / the firmware's text): the one found once
            hits = [i for i, o in enumerate(old) if tgt.count(o) == 1]
            if len(hits) != 1:
                raise ExtractError('mutation: no single alternative of %r found once in %s' % (old[0][:40], where))
            old, new = old[hits[0]], new[hits[0]]
        if old is not None:
            if tgt.count(old) != 1:
                raise ExtractError('mutation: %r found %d times in %s' % (old[:50], tgt.count(old), where))
            tgt = tgt.replace(old, new)
        if where == 'seq':
            seq = tgt
        elif where == 'app':
            app = tgt
        else:
            test = tgt
    for n, t in (('fvr_app.c', app), ('fv_seq.c', seq), ('fv_race_test.c', test)):
        open(os.path.join(d, n), 'w').write(t)
    exe = os.path.join(d, 'fv_race')
    cmd = ['gcc', '-O1', '-g', '-std=gnu11', '-Wall', '-Wno-unused-function', '-I', os.path.join(HERE, 'fvrace'),
           '-I', d, '-I', REPO, '-DFVR_SS=%d' % ss] + list(extra) + ['-o', exe, os.path.join(d, 'fv_race_test.c'), os.path.join(d, 'fvr_app.c'),
                                     os.path.join(d, 'fv_seq.c'), '-lm']
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise ExtractError('build: ' + r.stderr[-1500:])
    return exe, how


def run_exe(exe, args=(), timeout=1800):
    r = subprocess.run([exe] + list(args), capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout, r.stderr


def ss_arg(argv):
    """--ss 0|1 (default 1: 493's motor.c, START_SAFE, and its hold count; 0: 457's, the base's - kept as the record)"""
    return int(argv[argv.index('--ss') + 1]) if '--ss' in argv else 1


def cmd_run(argv):
    quick = '--quick' in argv
    seq = argv[argv.index('--seq') + 1] if '--seq' in argv else STANDIN
    ss = ss_arg(argv)
    exe, how = build('main', seq, ss=ss)
    print('fv_race: the clauses: %s; the sequencer: %s' % (how, os.path.relpath(seq, HERE)))
    rc, out, err = run_exe(exe, ['--quick'] if quick else [])
    sys.stdout.write(out)
    sys.stderr.write(err)
    exe5, _ = build('k5', seq, extra=['-DFV_K_HOLD_MS=5000u'], ss=ss)
    rc5, out5, err5 = run_exe(exe5, ['--k5'])
    sys.stdout.write(out5)
    sys.stderr.write(err5)
    exe6, _ = build('k5np', seq, extra=['-DFV_K_HOLD_MS=5000u', '-DFV_PLAN_MAX_MS=99999u'], ss=ss)
    rc6, out6, err6 = run_exe(exe6, ['--k5np'])
    sys.stdout.write(out6)
    sys.stderr.write(err6)
    return 0 if rc == 0 and rc5 == 0 and rc6 == 0 else 1


# (name, where, old, new, what kills it) - each must be KILLED
MUTATIONS = [
    ('N2', 'skip', 'N2', None, 'the idle term kept: the app switches every arm off at its next pass'),
    ('X1-enable', 'skip', 'X1', None, 'the enable on the target: the throttle enables, the arm never does'),
    ('X1-duty', 'seq', '    return 1u;                                // 457: the app\'s duty is 0 always, at every instant',
     '    return 0u;', 'the app\'s duty not held inside update_duty_cycle (only the zero after it: the page as written)'),
    ('fv_tick-belt', 'seq', '    ui16_g_duty_cycle = 0u;                   // X1: the app\'s duty never grows in 457\n',
     '', 'the zero after update_duty_cycle removed (the belt)'),
    ('X2', 'seq', '''    if (!fv_drive) {                          // X2: every pass that does not ask for the drive forces it off
        motor_disable_pwm();
        ui8_motor_enabled = 0u;
        ui16_g_duty_cycle = 0u;
    }
''', '', 'no forced-off in the pass'),
    ('exit-pwm', 'seq', '''    motor_disable_pwm();                      // 3.''', '', 'fv_exit leaves the timers running'),
    ('exit-order', 'seq', ('''    fv_drive = 0u;                            // 1. the switch first
    fv.pulse_n = 0u;                          // 2.
    motor_disable_pwm();                      // 3.
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;''', '''    fv_drive = 0u;                            // 1. the switch first
    fv.pulse_n = 0u;                          // 2.
#if FV_HOLD
    if (code == FV_ABORT_HOLE)                // 493: the arm's record is not a measurement: every row says so
        for (uint8_t i = 0u; i < fv.rows && i < FV_ROWS; i++) fv.res[i].flags |= FV_ROW_HOLE;
#endif
    motor_disable_pwm();                      // 3.
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;''', '''    fv_drive = 0u;                            // 1. the switch first
    fv.pulse_n = 0u;                          // 2.
#if FV_HOLD
    if (fv_hold_exp) code = FV_ABORT_HOLE;    // 497 (D1): read after the switch (ISR0 counts no more): an expiry at any
                                              // moment of the arm makes its end abort 15, whatever the arm's own result
    if (code == FV_ABORT_HOLE)                // 493: the arm's record is not a measurement: every row says so
        for (uint8_t i = 0u; i < fv.rows && i < FV_ROWS; i++) fv.res[i].flags |= FV_ROW_HOLE;
#endif
    motor_disable_pwm();                      // 3.
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;'''), ('''    fv.pulse_n = 0u;
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;
    fv_drive = 0u;
    motor_disable_pwm();''', '''    fv.pulse_n = 0u;
#if FV_HOLD
    if (code == FV_ABORT_HOLE)
        for (uint8_t i = 0u; i < fv.rows && i < FV_ROWS; i++) fv.res[i].flags |= FV_ROW_HOLE;
#endif
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;
    fv_drive = 0u;
    motor_disable_pwm();''', '''    fv.pulse_n = 0u;
#if FV_HOLD
    if (fv_hold_exp) code = FV_ABORT_HOLE;
    if (code == FV_ABORT_HOLE)
        for (uint8_t i = 0u; i < fv.rows && i < FV_ROWS; i++) fv.res[i].flags |= FV_ROW_HOLE;
#endif
    ui8_motor_enabled = 0u;
    ui16_g_duty_cycle = 0u;
    fv_drive = 0u;
    motor_disable_pwm();'''), 'fv_exit in another order (a check: it should SURVIVE, the order is not a safety property)'),
    ('ref1', 'seq', '    if (ui16_motor_speed_erps != 0u) return refuse(1u);\n', '', 'refusal 1'),
    ('ref2', 'seq', '    if (ui8_motor_enabled || fv_drive) return refuse(2u);\n', '', 'refusal 2'),
    ('ref3', 'seq', '    if (ui8_brake_state) return refuse(3u);\n', '', 'refusal 3'),
    ('ref4', 'seq', '    if (ui8_throttle_adc_in != 0u) return refuse(4u);\n', '', 'refusal 4'),
    ('ref5', 'seq', '    if (ui8_pedal_cadence_RPM != 0u) return refuse(5u);\n', '', 'refusal 5'),
    ('ref6', 'seq', '    if (s.target_quiet_ms < 1000u) return refuse(6u);\n', '', 'refusal 6'),
    ('ref7', 'seq', '    if (fv.state == FV_REST) return refuse(7u);\n    if (fv.state != FV_IDLE) return refuse(7u);\n', '',
     'refusal 7 (an arm in the rest)'),
    ('ref8', 'seq', '''    if ((t >> 8) != FV_KEY || run < FV_RUN_A || run > FV_RUN_KC) return refuse(8u);''',
     '''    if (run < FV_RUN_A || run > FV_RUN_KC) return refuse(8u);''', 'refusal 8 (the key)'),
    ('ref9', 'seq', '    if (diag_save_running()) return refuse(9u);\n', '', 'refusal 9'),
    ('ref10', 'seq', '        if (motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) {     // X4: read back, or refused',
     '        if (0) {', 'refusal 10 (the read-back)'),
    ('ref11', 'seq', '    if (ui16_battery_voltage_filtered_x1000 < 48000u || ui16_battery_voltage_filtered_x1000 > 54800u) return refuse(11u);\n',
     '', 'refusal 11'),
    ('ref13', 'seq', '    if (fv.ended) return refuse(13u);\n', '', 'refusal 13 (the session ended)'),
    ('ref14', 'seq', '    if ((diag_reset_reason & 0x3FFu) != 0x001u) return refuse(14u);\n', '', 'refusal 14 (N3)'),
    ('ab1', 'seq', '    if (ui8_brake_state) { fv_exit(1u); return; }\n', '', 'abort 1'),
    ('ab2', 'seq', '    if (ui8_throttle_adc_in != 0u || ui8_pedal_cadence_RPM != 0u || ui8_adc_battery_current_target != 0u) { fv_exit(2u); return; }\n',
     '', 'abort 2'),
    ('ab3', 'seq', ('(fvr_in_hall_dir > 0 || halls > 2u)', '(fv.first_dir != -1 || halls > 2u)'), ('(halls > 2u)', '(halls > 2u)'),
     'abort 3 on the direction (round 11)'),
    ('ab5-pred', 'seq', '        if (2u * m > 3u * pred) { fv_exit(5u); return; }\n', '', 'abort 5 at 1.5 x the prediction (levels)'),
    ('ab4', 'seq', '    if (fv.state > FV_ALIGN && halls > 2u) { fv_exit(4u); return; }\n', '', 'abort 4'),
    ('ab5', 'seq', '    if (m > 300u) { fv_exit(5u); return; }\n', '', 'abort 5'),
    ('ab6', 'seq', '    if (s.arm_ms > FV_ARM_MAX_MS) { fv_exit(6u); return; }\n', '', 'abort 6 (5 s)'),
    ('ab6-enable', 'seq', '    if (!s.seen_on && s.arm_ms > FV_ENABLE_MAX_MS) { fv_exit(6u); return; }\n', '',
     'abort 6 (not enabled within 200 ms, R3)'),
    ('ab8', 'seq', '        if (s.duty >= fv.ceiling) { fv_exit(8u); return; }\n', '', 'abort 8'),
    ('ab9', 'seq', '    if (phase_trip_hold || fault_phase_current_peak) { fv_exit(9u); return; }\n', '', 'abort 9'),
    ('ab10', 'seq', '    if (ui8_m_system_state != 0u || (s.seen_on && !ui8_motor_enabled)) { fv_exit(10u); return; }\n',
     '', 'abort 10'),
    ('ab11', 'seq', '    if (diag_save_running()) { fv_exit(11u); return; }\n', '', 'abort 11'),
    ('ab12', 'seq', '    if (motor_isr.m_trip_level2 != FV_TRIP_LOW_LEVEL2) { fv_exit(12u); return; }\n', '', 'abort 12 (X4)'),
    ('ab13', 'seq', ('    if (s.seen_on && ui8_adc_battery_current_filtered >= 4u && m < 50u) { fv_exit(13u); return; }\n',
                     '    if (s.seen_on && ui8_adc_battery_current_filtered >= FV_X8_STEPS && m13 < FV_X8_PHASE) { fv_exit(13u); return; }\n'),
     ('', ''), 'abort 13 (X8)'),
    ('ab13-late', 'seq', ('ui8_adc_battery_current_filtered >= 4u && m < 50u', 'ui8_adc_battery_current_filtered >= FV_X8_STEPS && m13'),
     ('ui8_adc_battery_current_filtered >= 5u && m < 50u', 'ui8_adc_battery_current_filtered >= FV_X8_STEPS + 1u && m13'),
     'abort 13 at 5 steps (the true current must stay at or under 750 counts)'),
    # M46: the firmware's additions (the stand-in has them too since M46)
    ('ref15', 'seq', '    if (ui16_adc_battery_current_zero_15b == 0u) return refuse(15u);\n', '', 'refusal 15 (G)'),
    ('ref16', 'seq', ('    if (!fva_hall_valid()) return refuse(16u);', '    if (!fva_hall_valid() || fv_idle_bad) { fv_idle_bad = 0u; return refuse(16u); }'),
     ('', ''), 'refusal 16: the hall pattern 0 / 7 (the hub)'),
    ('ab14', 'seq', '    if (fva_hall_bad() != s.bad0) { fv_exit(14u); return; }', '', 'abort 14: a pattern 0 / 7 in an arm (C3)'),
    ('ref11-low', 'seq', 'ui16_battery_voltage_filtered_x1000 < 48000u', 'ui16_battery_voltage_filtered_x1000 < 47990u',
     'refusal 11 at 47.99 V'),
    ('ref11-high', 'seq', 'ui16_battery_voltage_filtered_x1000 > 54800u', 'ui16_battery_voltage_filtered_x1000 > 54810u',
     'refusal 11 at 54.81 V'),
    ('ref11-edge', 'seq', 'ui16_battery_voltage_filtered_x1000 < 48000u', 'ui16_battery_voltage_filtered_x1000 <= 48000u',
     'refusal 11 at 48.00 V (must be accepted)'),
    ('trip-req', 'seq', '            fv.state = FV_ARMING;\n', '            fv.state = FV_ARMING; fv_drive = 1u;\n',
     'fv_drive set in the pass that lowers the trip (X4: P6)'),
    ('trip-hold', 'app', '&& (!phase_trip_hold)', '', 'the app enables while the trip holds (P7, with ISR1 as a third party)'),
    ('ended', 'seq', '    if (ends_session(code)) fv.ended = 1u;\n', '', 'the session-ending latch'),
    ('stop', 'seq', '    if (fv.stop) { fv.stop = 0u; fv_exit(7u); return; }\n', '', 'the hub\'s stop'),
    ('gate-trip', 'seq', '            fv.trip_low = 1u;                 // X4: lowered before the drive is asked for\n', '',
     'the trip never lowered'),
    # M46 (hub, 2026-12-09), the firmware's sequencer only ('fw': not in the stand-in's text): ruling (i), the arm's
    # ramp and its voltage
    ('idle-count', 'fw', '    if ((fv_idle_pat != 0u) && (p != fv_idle_pat)) fv_on_hall(0);\n', '',
     'between arms no count of the pattern changes (ruling (i): the kept axis)'),
    ('scan-always', 'fw', '    if (fv_drive || fv.state == FV_ARMING) {  // ruling (i)', '    if (1) {  // ruling (i)',
     'the ring scan between arms instead of the pattern count'),
    ('scan-start', 'fw', '            fva_scan_start();                 // ruling (i): the ring scan from here, the pattern now\n', '',
     'the scan not started at the token (the rest counted twice)'),
    ('latch-set', 'fw', '{ if (fv_idle_pat != 0u) fv_idle_bad = 1u; return; }', '{ return; }',
     'a pattern 0 / 7 between arms not remembered (refusal 16)'),
    ('latch-clear', 'fw', '{ fv_idle_bad = 0u; return refuse(16u); }', '{ return refuse(16u); }',
     'the refusal 16 between arms never cleared (every later token refused)'),
    ('ramp-clear', 'fw', '            for (uint8_t i = 0u; i < sizeof fv.ramp_iq / sizeof fv.ramp_iq[0]; i++) fv.ramp_iq[i] = 0;', '',
     'an earlier arm\'s ramp entries kept (P8)'),
    ('vbat', 'fw', '            fv.vbat_40 = ', '            (void) ', 'the arm\'s voltage not stored (P9)'),
    ('enable-pwm', 'app', 'motor_just_starting = true;', 'motor_just_starting = false;',
     'motor_enable_pwm without the first cycle at duty 0 (a check on the harness\'s ISR0)'),
    # M44 in the fixed-vector image (493; 'ss': motor.c's START_SAFE form only)
    ('ss-recheck', 'ss', [('        if (!ui8_motor_enabled || phase_trip_hold) break;', '        if (!ui8_motor_enabled) break;'),
                          ('        if (fault_idc_fast || fault_phase_current_peak\n', '        if (fault_idc_fast\n')], None,
     'M44: the masked try does not re-read the trip hold and the phase peak (the trip before the flag write: P11)'),
    ('ss-nomask', 'ss', '        __disable_irq();\n', '', 'M44: the try not masked (a trip between the re-test and the pulse: P11)'),
    ('belt-one-tick', 'ss', '        if (!start_safe_seen) {', '        if (0) {',
     'M44: the belt on one tick (a false event in the disable clause\'s gap: P10)'),
    ('belt-no-main', 'ss', '        } else if (start_safe_main) {', '        } else if (1) {',
     'M44: the belt\'s 2nd tick counted without a main-loop pass'),
    # 493: ISR0's hold count (the hub's ruling of 2026-12-10, image review F1); 'fw' with --ss 1 (FV_HOLD = FVR_SS)
    ('hold-reload', 'fw', '        if (!fv_hold_exp) fv.hold_n = FV_HOLD_N;', '        (void) 0;',
     '493: the pass never reloads the hold count (every arm\'s hold dies after 10 ms: abort 15 in a plain arm)'),
    ('hold-read', 'fw', '    if (fv_hold_exp) { fv_exit(FV_ABORT_HOLE); return; }', '    if (0) { fv_exit(FV_ABORT_HOLE); return; }',
     '493: the expiry flag never read (a resumed pass reloads and measures on)'),
    ('hold-ends', 'fw', '    if (code == FV_ABORT_HOLE) return 1u;', '',
     '493: abort 15 does not end the session'),
    ('hold-rows', 'fw', 'fv.res[i].flags |= FV_ROW_HOLE;', '(void) i;',
     '493: the rows of an abort-15 arm not marked FV_ROW_HOLE'),
    ('hold-arm', 'fw', '        fv.hold_n = FV_HOLD_N;                // 493: the count before the switch',
     '        (void) 0;                // 493: the count before the switch',
     '493: the count not loaded before fv_drive rises'),
    ('hold-clear', 'fw', '    if (fv_hold_exp) return refuse(17u);', '    if (fv_hold_exp) fv_hold_exp = 0u;',
     '497: 493\'s form - the next token clears the flag and arms (no refusal 17): D1\'s trace erased'),
    ('d1-refuse', 'fw', '    if (fv_hold_exp) return refuse(17u);', '',
     '497: the refusal 17 removed (the flag kept: the arm then ends by abort 15 at its first pass)'),
    ('d1-late', 'fw', '    if (fv_hold_exp) code = FV_ABORT_HOLE;', '',
     '497: fv_exit does not read the flag after the switch (an expiry in the pass that ends the arm is silent)'),
    ('d1-wrapper', 'fw', '        if (!fv_hold_exp) fv.hold_n = FV_HOLD_N;   // 497 (D1): not once the flag is set,\n        if (fv_hold_exp) fv_exit(FV_ABORT_HOLE);',
     '        fv.hold_n = FV_HOLD_N;',
     '497: the pass\'s end in 493\'s form (reload always, no read): one more pass of hold with the flag set'),
    ('model-never-out', 'fwtest', '                if (c > h) fv_hold_exp = 1u;\n', '',
     '493 (a check on the harness\'s ISR0 model): the flag never set (fv_isr.py checks the binary)'),
    ('model-no-count', 'fwtest', '                fv.hold_n = (uint8_t) (fv.hold_n - h);\n', '',
     '493 (a check on the harness\'s ISR0 model): the count never runs down (fv_isr.py checks the binary)'),
    ('ss-fatal', 'ss', '        if (!--tries) { start_safe_count(8u); fatal = 1; break; }',
     '        if (!--tries) { start_safe_count(8u); break; }',
     'M44: the failed start without the fatal error (the timers never run: abort 10 and refusal 13 expected)'),
]
SURVIVE_OK = {'scan-start': 'not a race property: the stale scan only adds to hall_count after the axis is chosen; its '
                            'effect is the pass\'s cost (the ring since the last arm in one pass) - caught by fv_cost\'s two '
                            'arms (508 us against the 96-record bound, 2026-12-09)',
              'exit-order': 'the order inside fv_exit is not a safety property: fv_drive and the timers both end within '
                            'the same pass, and ISR0 applies the app\'s duty (0) in between; for M44\'s belt (489 / 493) the '
                            'flag written before the stop IS a gap - fv_belt_inject.py kills that order, built, at the '
                            'instruction level (here the pass is one step)',
              'fv_tick-belt': 'a belt: update_duty_cycle itself holds the app\'s duty at 0 (X1-duty is the mutation that matters)',
              'enable-pwm': 'harmless while the app\'s duty is held at 0 (X1-duty is the mutation that matters)',
              'belt-no-main': 'needs two ticks inside one main-loop gap (a SysTick longer than 1 ms, tail-chained: the critique\'s '
                              'finding 2); fv_race injects one tick per point - start_race.py kills it (belt-no-main)',
              'hold-arm': 'an order at the instruction level: in the harness the pass is one step, so ISR0 never runs '
                           'between fv_drive = 1 and the reload at the pass\'s end; in the image ISR0 can (one cycle at '
                           'hold_n 0: duty 0 and the flag, then abort 15 at the next pass - safe, a lost arm). The load '
                           'before the switch is kept for that; fv_isr.py proves ISR0\'s side',
              'hold-read': '497: the pass\'s end (the wrapper) and fv_exit read the same flag in the same pass, so the '
                           'arm still ends by abort 15 in it, its rows marked; the read at the top only keeps that pass '
                           'from measuring and stepping on an expired hold. At the ms grain that is no difference (ISR0 '
                           'gives duty 0 with the count at 0); at the instruction level a pulse loaded by that pass could '
                           'run until the pass\'s end - the read stays first for that (fv_hold_inject.py sees it)',
              'trip-hold': 'redundant in 457: after a trip the clause can enable only while fv_drive is 1, and the next pass '
                           'drops it (abort 9) - P7\'s 6 ms hold; the base\'s term, unchanged in the image'}


def mut_one(m, seq, ss=1):
    name, where, old, new, what = m
    nomut = where in ('skip', 'control')            # (control: nothing mutated at all)
    if where == 'ss':
        if not ss:
            return 'na', 'n/a       %-11s %s (motor.c\'s START_SAFE form only)' % (name, what)
        where = 'app'
    if where in ('fw', 'fwtest'):                 # fwtest: the harness's text, but only the firmware's sequencer has 493's count
        if os.path.basename(seq) != 'fv_fw.c':
            return 'na', 'n/a       %-11s %s (the firmware\'s sequencer only)' % (name, what)
        where = 'seq' if where == 'fw' else 'test'
    try:
        if where == 'skip':
            exe, _ = build('mut-' + name, seq, skip=(old,), ss=ss)
        else:
            exe, _ = build('mut-' + name, seq, mutate=None if nomut else (where, old, new), ss=ss)
        rc, out, err = run_exe(exe, ['--quick'])         # the scenarios first; the sweep only if they pass
        how = 'scenarios'
        if rc == 0:
            rc, out, err = run_exe(exe)
            how = 'sweep'
        exe5, _ = build('mut-' + name + '-k5', seq, mutate=None if nomut else (where, old, new),
                        extra=['-DFV_K_HOLD_MS=5000u'], skip=(old,) if where == 'skip' else (), ss=ss)
        rc5, out5, err5 = run_exe(exe5, ['--k5'])
        if rc5 == 0:
            exe6, _ = build('mut-' + name + '-k5np', seq, mutate=None if nomut else (where, old, new),
                            extra=['-DFV_K_HOLD_MS=5000u', '-DFV_PLAN_MAX_MS=99999u'], skip=(old,) if where == 'skip' else (), ss=ss)
            rc5, out5, err6 = run_exe(exe6, ['--k5np'])
            err5 = err5 + err6
    except ExtractError as e:
        return 'error', 'ERROR     %-11s %s' % (name, e)
    if rc != 0 or rc5 != 0:
        first = (err or err5).strip().splitlines()
        return 'killed', 'killed    %-12s %-60s [%s] %s' % (name, what, how, first[0][:140] if first else 'rc %d' % rc)
    if name in SURVIVE_OK:
        return 'equiv', 'SURVIVES  %-11s %-52s as expected: %s' % (name, what, SURVIVE_OK[name])
    return 'survived', 'SURVIVED  %-11s %s' % (name, what)


def cmd_mut(argv):
    """every mutation, one mutant per core (each in its own build folder)"""
    seq = argv[argv.index('--seq') + 1] if '--seq' in argv else STANDIN
    names = [a for a in argv if not a.startswith('-') and a != seq and not (argv.index(a) > 0 and argv[argv.index(a) - 1] == '--ss')]
    print('fv_race mutations on %s, motor.c %s' % (os.path.relpath(seq, HERE), 'START_SAFE (497)' if ss_arg(argv) else 'base (457)'))
    todo = [m for m in MUTATIONS if not names or m[0] in names]
    from concurrent.futures import ProcessPoolExecutor
    kind, line = mut_one(('control', 'control', None, None, 'nothing mutated'), seq, ss_arg(argv))
    if kind != 'survived':
        print('fv_race: the unmutated copy fails: no mutant is run\n' + line)
        return 1
    print('fv_race: CONTROL passes: the unmutated copy', flush=True)
    n = {'killed': 0, 'survived': 0, 'equiv': 0, 'error': 0, 'na': 0}
    import sys as _s; _s.path.insert(0, os.path.join(HERE, '..')); import runbudget
    with ProcessPoolExecutor(runbudget.jobs(len(todo))) as ex:
        for kind, line in ex.map(mut_one, todo, [seq] * len(todo), [ss_arg(argv)] * len(todo)):
            print(line, flush=True)
            n[kind] += 1
    print('fv_race mutations: %d killed, %d survived, %d survive as named, %d errors' % (n['killed'], n['survived'],
                                                                                         n['equiv'], n['error'])
          + (', %d for the firmware\'s sequencer only (not here)' % n['na'] if n['na'] else ''))
    return 1 if n['survived'] or n['error'] else 0


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('run', 'mut'):
        print(__doc__)
        return 2
    try:
        return cmd_run(sys.argv[2:]) if sys.argv[1] == 'run' else cmd_mut(sys.argv[2:])
    except ExtractError as e:
        print('fv_race: extraction: %s' % e)
        return 1


if __name__ == '__main__':
    sys.exit(main())
