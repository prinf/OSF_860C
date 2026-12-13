#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rail_latch_mut.py - the mutants of the rail latch (next base, D2): each is built as an image (tools/images.sh, in a copy
of the tree without git) and rail_latch.py must FAIL on it. The unmutated copy runs first and must pass. A mutant whose
text is not found once, or that does not build, fails by name. A mutant whose built hex equals the control's is DEAD (its
text is not compiled) and fails by name (the hub's ruling of 2026-12-12 15:27).
A mutant may carry a fifth field, its DECLARED class (the hub's ruling of 2026-12-12 20:33):
  'tool'             the file mutated is a tool (tools/...): the image is the control's by design, so the hex is not
                     compared; the check must still FAIL. A tools/ file without the class, or the class on another, fails
  'refused:SYMBOL'   the build must stop on the static check SYMBOL (its name in the build's log): caught by the build;
                     a build that succeeds, or stops on anything else, fails by name

usage: MTB_SHARED=... rail_latch_mut.py     (about 1.5 minutes a mutant; its copy stays under ~/.cache/osf-mutate)
"""
import glob
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
NAMES = ('reg-rel-limit-excess373',)          # (each with M44 and M49: -m44)
CHECK = ['tools/diag/rail_latch.py', '--quick', '--first']

MUTANTS = [
    ('low-limit', 'diag_peak.h', '(DIAG_PEAK_RAIL_LOW + 1u))', '(DIAG_PEAK_RAIL_LOW + 0u))'),
    ('high-limit', 'diag_peak.h', 'DIAG_PEAK_RAIL_LOW - 2u)', 'DIAG_PEAK_RAIL_LOW - 1u)'),
    ('channel-1', 'diag_isr.h', 'DIAG_AT_RAIL(I1) || ', ''),
    ('channel-2', 'diag_isr.h', 'DIAG_AT_RAIL(I2) || ', ''),
    ('channel-3', 'diag_isr.h', ' || DIAG_AT_RAIL(I3)', ''),
    ('drive-off-too', 'diag_isr.h', 'DIAG_AT_RAIL(I3)) && ui8_motor_enabled)', 'DIAG_AT_RAIL(I3)))'),
    ('never-counted', 'diag_isr.h', 'ui8_motor_enabled) rail_n++;', 'ui8_motor_enabled) rail_n = rail_n;'),
    ('behind-the-budget', 'diag_isr.h', None, None),
    ('eight-bits', 'diag_isr.h', 'ui8_motor_enabled) rail_n++;', 'ui8_motor_enabled) rail_n = (uint8_t) (rail_n + 1u);'),
    ('record-not-written', 'diag.c', '    r->shadow_full = (uint16_t) ((rail_n > 0xFFFFu) ? 0xFFFFu : rail_n);', '   '),
    ('record-wraps', 'diag.c', '(uint16_t) ((rail_n > 0xFFFFu) ? 0xFFFFu : rail_n);', '(uint16_t) rail_n;'),
    ('trim-last-seen-dropped', 'systick.c', '    seen = n;\n    return r;', '    return r;'),
    ('trim-last-seen-wrong', 'systick.c', '    seen = n;\n    return r;', '    seen = n + 1u;\n    return r;'),
    ('regulator-last-seen-dropped', 'systick.c', '        rails_seen = rails;\n', ''),
    ('regulator-last-seen-wrong', 'systick.c', '        rails_seen = rails;\n', '        rails_seen = rails + 1u;\n'),
    ('regulator-reads-the-peak-hold', 'systick.c', 'uint32_t rails = DRIVE_RAILS();',
     'uint32_t rails = diag_peak.rail_count[0] + diag_peak.rail_count[1] + diag_peak.rail_count[2];'),
    ('trim-reads-the-peak-hold', 'systick.c', 'uint32_t n = DRIVE_RAILS();',
     'uint32_t n = diag_peak.rail_count[0] + diag_peak.rail_count[1] + diag_peak.rail_count[2];'),
]


def mutate(src, name, old, new):
    if name == 'd3-delay-from-the-byte':    # rx_path_mut.py's: the three places of the one value
        a, b = '#if DIAG_RX_BOUNDS\nstatic const', '#if !DIAG_RX_BOUNDS\n\t\tui8_battery_overcurrent_delay ='
        if src.count(a) != 1 or src.count(b) != 1: return None
        return src.replace(a, a.replace('DIAG_RX_BOUNDS', '0')).replace(b, b.replace('!DIAG_RX_BOUNDS', '1'))
    if name == 'behind-the-budget':         # the latch's three lines after the peak-hold's admission
        a = src.index('#if DIAG_RAIL_LATCH\n    if ((DIAG_AT_RAIL')
        b = src.index('#endif\n', a) + len('#endif\n')
        admit = '    if (!diag_peak_admit(&diag_peak)) return;\n'
        assert src[b:].startswith(admit)
        return src[:a] + admit + src[a:b] + src[b + len(admit):]
    return src.replace(old, new) if src.count(old) == 1 else None


def main(title='rail_latch_mut', mutants=MUTANTS, check=CHECK, names=NAMES, loop=False):
    """check: the tool in the copy, then its arguments after the mutant's elfs (names: the images built; loop: their loop
    images, <name>-m44-loop, 569's cordic_st_mut)"""
    spec, tail = ('%s::1:1:1', '-m44-loop.elf') if loop else ('%s::1:1', '-m44.elf')
    if not os.environ.get('MTB_SHARED'):
        print('%s: MTB_SHARED is not set' % title)
        return 1
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    d = tempfile.mkdtemp(dir=base, prefix='rail_mut_')
    for f in subprocess.run(['git', '-C', REPO, 'ls-files'], capture_output=True, text=True, check=True).stdout.splitlines():
        os.makedirs(os.path.dirname(os.path.join(d, f)), exist_ok=True)
        shutil.copy2(os.path.join(REPO, f), os.path.join(d, f))

    ctl = []

    def run(label, kind=''):
        """'pass', 'fail' (the check's own verdict), 'no verdict' (it stopped), 'no image', 'refused' (kind
        'refused:SYMBOL' and the build stopped on SYMBOL), or 'dead' (the mutant's hex files equal the control's: the mutated
        text is not compiled into any image the check runs on; not asked for a 'tool' mutant)"""
        r = subprocess.run(['bash', os.path.join(d, 'tools/images.sh'), label, '--cache', '1', '--jobs', '1', '--specs', ' '.join(spec % x for x in names)],
                           cwd=d, capture_output=True, text=True)
        e = [x for n in names for x in glob.glob(os.path.join(d, 'build/images/%s.keep/*-%s%s' % (label, n, tail)))]
        if kind.startswith('refused:'):
            logs = ''.join(open(x, errors='replace').read() for x in glob.glob(os.path.join(d, 'build/images/%s.keep/*.log' % label)))
            if len(e) == len(names):
                return 'no verdict', 'it built: the static check %s did not refuse it' % kind[8:]
            if kind[8:] not in logs:
                return 'no image', 'the build stopped, but not on %s: %s' % (kind[8:], (r.stdout + r.stderr)[-200:])
            return 'refused', 'the build stops on %s' % kind[8:]
        if len(e) != len(names):
            return 'no image', r.stdout[-300:] + r.stderr[-300:]
        hx = [open(x[:-4] + '.hex', 'rb').read() for x in e]
        if label == 'control':
            ctl[:] = hx
        elif hx == ctl and kind != 'tool':
            return 'dead', 'the built hex equals the control\'s: the mutated text is not compiled'
        r = subprocess.run([sys.executable, '-I', os.path.join(d, check[0])] + e + check[1:],
                           capture_output=True, text=True)
        last = [x for x in r.stdout.splitlines() if 'FAIL' in x or 'OK' in x]
        if r.returncode == 0:
            return 'pass', ''
        return ('fail', last[0].strip()) if r.returncode == 1 and last else ('no verdict', r.stderr[-300:])

    verdict, text = run('control')
    if verdict != 'pass':
        print('%s: FAIL: the control (no mutation) does not pass: %s %s' % (title, verdict, text))
        return 1
    print('%s: CONTROL passes: the unmutated copy' % title, flush=True)
    killed, bad = 0, []
    for m in mutants:
        name, fn, old, new = m[:4]
        kind = m[4] if len(m) > 4 else ''
        if (kind == 'tool') != fn.startswith('tools/') or not (kind in ('', 'tool') or kind.startswith('refused:')):
            print('  %-32s CLASS %r on %s: a tool mutant is declared \'tool\', and only it' % (name, kind, fn), flush=True)
            bad.append('%s (its class %r does not fit %s)' % (name, kind, fn))
            continue
        path = os.path.join(d, fn)
        keep = open(path).read()
        src = mutate(keep, name, old, new)
        if src is None:
            bad.append(name + ' (its text is not found once)')
            continue
        open(path, 'w').write(src)
        verdict, text = run(name, kind)
        open(path, 'w').write(keep)
        print('  %-32s %s' % (name, ('killed%s: ' % (' (tool)' if kind == 'tool' else '')) + text if verdict == 'fail'
                                 else 'killed by the build: ' + text if verdict == 'refused' else verdict.upper() + ' ' + text), flush=True)
        if verdict in ('fail', 'refused'):
            killed += 1
        else:
            bad.append('%s (%s)' % (name, verdict))
    print('%s: %d mutants, %d killed%s' % (title, len(mutants), killed, '; NOT killed: ' + '; '.join(bad) if bad else ''))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
