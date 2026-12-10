#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""mut_all.py - the mutation RECORD: every mutation tool, one table (the hub's ruling of 2026-12-10: "the record run"
never again means a part - mutate_rel alone has no mutation of tq_rec.c, motor.c or foc_fv.c).

    python3 -I mut_all.py all [--jobs N]              tiers 2 and 3: every tool, every mutant (make mut_all)
    python3 -I mut_all.py touched REF [--jobs N] [--uncovered FILE=REASON ...]
                                                      tier 1: each tool, if a file it mutates differs from REF (or
                                                      includes a changed header); mutate_rel only those files' mutants,
                                                      --first-kill
    python3 -I mut_all.py list [REF]                  what would run; nothing is run

A tool that ends non-zero, prints no mutant, has no line "TOOL: CONTROL passes" (its unmutated copy, by its mutants'
own path, before the first mutant: a harness that fails by itself kills every mutant), or whose own summary disagrees with its lines is a FAILED row. A mutation
target of a Makefile that is not in TOOLS fails the run before it starts.
Module border: owns TOOLS (which tool mutates which file); runs the tools through their own commands, one after the
other, and reads what they print. Their mutants and their scratch are theirs. mutate_rel.py reads other_tools() from here.
"""
import os, re, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from osftools import REPO       # noqa: E402

FEEL = os.path.join(REPO, 'tools', 'feel_sim')
# name: (the folder, the command, the firmware files its mutants change - None: mutate_rel, its own table)
TOOLS = {
    'mutate_rel':       (HERE, ['python3', '-I', 'mutate_rel.py'], None),
    'tqrec_mut':        (HERE, ['make', '-s', 'tqrec_mut'], ('rec_ring.c', 'rec_ring.h', 'rec_sample.c', 'rec_sample.h', 'rec_engine.c', 'rec_engine.h', 'rec_store.c', 'rec_store.h', 'diag.c', 'tools/diag/tqrec_decode.py',
                         'tools/diag/rec_decode.py')),
    'start_race_mut':   (HERE, ['make', '-s', 'start_race_mut'], ('motor.c', 'diag.h')),
    'fv_race_mut':      (HERE, ['make', '-s', 'fv_race_mut'], ('motor.c', 'ebike_app.c')),      # the stand-in's sequencer
    'fv_race_mut_fw':   (HERE, ['make', '-s', 'fv_race_mut_fw'], ('foc_fv.c', 'foc_fv.h', 'motor.c', 'ebike_app.c')),
    'l2_mut':           (HERE, ['make', '-s', 'l2_mut'], ('foc_l2.h',)),
    'l2_glue_mut':      (HERE, ['make', '-s', 'l2_glue_mut'], ('foc_l2.h', 'diag.c', 'systick.c', 'motor.c', 'ebike_app.c', 'diag_store.c')),
    'glue_rel_m47_mut': (HERE, ['make', '-s', 'glue_rel_m47_mut'], ('tq_lim.h', 'systick.c')),
    'capout_mut':       (HERE, ['make', '-s', 'capout_mut'], ('diag_store.c', 'diag_store.h')),
    'c5_mut':           (HERE, ['make', '-s', 'c5_mut'], ('diag_store.c', 'diag_store.h')),
    'm48_measure_mut':  (HERE, ['make', '-s', 'm48_measure_mut'], ('ebike_app.c', 'main.c', 'diag_store.c', 'diag_store.h')),
    'rail_latch_mut':   (HERE, ['make', '-s', 'rail_latch_mut'], ('diag_isr.h', 'diag_peak.h', 'diag.c', 'systick.c')),
    'rx_path_mut':      (HERE, ['make', '-s', 'rx_path_mut'], ('ebike_app.c', 'diag.h')),
    'tqrec_cost_mut':   (HERE, ['make', '-s', 'tqrec_cost_mut'], ('systick.c', 'rec_sample.c', 'rec_ring.h')),
    'hall_cure_mut':    (FEEL, ['make', '-s', 'hall_cure_mut'], ('motor.c',)),
    'hall_shadow_mut':  (FEEL, ['make', '-s', 'hall_shadow_mut'], ('hall_shadow.h',)),
}


def other_tools(f):
    """the tools, mutate_rel apart, that mutate the file"""
    return [n for n, (_, _, files) in TOOLS.items() if files and f in files]


def git(*args):
    return subprocess.run(['git', '-C', REPO] + list(args), capture_output=True, text=True, check=True).stdout.splitlines()


def touched(ref):
    """(the files that differ from ref: commits, the working tree, new files; the files that include a changed header)"""
    changed = set(git('diff', '--name-only', ref) + git('ls-files', '--others', '--exclude-standard'))
    text = {f: open(os.path.join(REPO, f), errors='replace').read() for f in os.listdir(REPO) if f.endswith(('.c', '.h'))}
    users = {u for h in changed if h.endswith('.h') for u, x in text.items() if '#include "%s"' % os.path.basename(h) in x}
    return changed, users


def unknown_targets():
    """the Makefiles' mutation targets that TOOLS does not have"""
    out = []
    for d in (HERE, FEEL):
        for t in re.findall(r'^(\w*_mut\w*|mutate_\w+):', open(os.path.join(d, 'Makefile')).read(), re.M):
            if t not in TOOLS: out.append('%s: %s' % (os.path.relpath(d, REPO), t))
    return out


SUMMARY = re.compile(r'\b\d+ (?:decoder )?(?:mutants|mutations)\b|mutations: \d+')


def read(out):
    """(killed, survived, named, faults) of a tool's output: one line a mutant, the summaries apart (checked against them)"""
    n = {'killed': 0, 'survived': 0, 'named': 0}
    said = 0
    said_any = False
    for line in out.splitlines():
        if SUMMARY.search(line):
            m = re.search(r'(\d+) killed', line)
            if m: said += int(m.group(1)); said_any = True
        elif re.search(r'\bSURVIVES\b|^(EQUIV|equivalent)\b', line): n['named'] += 1
        elif re.search(r'\bSURVIVED\b|\bALIVE\b', line): n['survived'] += 1
        elif re.search(r'\bkilled\b|\bKILLED by\b', line): n['killed'] += 1
    bad = []
    if not n['killed']: bad.append('no mutant killed')
    if not re.search(r'^\S+: CONTROL passes', out, re.M): bad.append('no control: the unmutated copy not shown to pass')
    if said_any and said != n['killed']: bad.append('its summary says %d killed, its lines %d' % (said, n['killed']))
    return n, bad


def main(argv):
    mode = argv[0] if argv else ''
    if mode not in ('all', 'touched', 'list') or (mode == 'touched' and len(argv) < 2):
        print(__doc__, file=sys.stderr)
        return 2
    jobs = argv[argv.index('--jobs') + 1] if '--jobs' in argv else None
    ref = argv[1] if len(argv) > 1 and mode != 'all' and not argv[1].startswith('--') else None
    unknown = unknown_targets()
    if unknown:
        print('mut_all: FAILED: mutation targets not in TOOLS: %s' % ', '.join(unknown))
        return 2
    names, uncovered = list(TOOLS), argv[argv.index('--uncovered') + 1:] if '--uncovered' in argv else []
    if any('=' not in u for u in uncovered):
        print('mut_all: --uncovered wants FILE=REASON')
        return 2
    if ref:
        changed, users = touched(ref)
        names = ['mutate_rel'] + [n for n in names if TOOLS[n][2] and set(TOOLS[n][2]) & (changed | users)]
        for u in uncovered: print('mut_all: no mutation, as given: %s' % u)
    if mode == 'list':
        print('\n'.join('%-18s %s' % (n, ' '.join(TOOLS[n][2] or ('its own table',))) for n in names))
        return 0
    rows, rc = [], 0
    env = dict(os.environ, **({'RUN_JOBS': jobs} if jobs else {}))
    for n in names:
        d, cmd, _ = TOOLS[n]
        cmd = list(cmd)
        if n == 'mutate_rel':
            if jobs: cmd += ['--jobs', jobs]
            if ref:
                cmd += ['--touched', ref, '--first-kill']
                if uncovered: cmd += ['--uncovered'] + [u.split('=')[0] for u in uncovered]
        t = time.time()
        r = subprocess.run(cmd, cwd=d, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace')
        print('---- %s: %s\n%s' % (n, ' '.join(cmd), r.stdout), flush=True)
        c, bad = read(r.stdout)
        if r.returncode: bad.append('exit %d' % r.returncode)
        if c['survived']: bad.append('survivors')
        rc |= bool(bad)
        rows.append((n, sum(c.values()), c['killed'], c['survived'], c['named'], time.time() - t, '; '.join(bad) or 'ok'))
    print('mut_all %s on %s%s' % (' '.join(argv), git('rev-parse', '--short=8', 'HEAD')[0],
                                  ' + uncommitted changes' if git('status', '--porcelain', '--untracked-files=no') else ''))
    print('  %-18s %7s %7s %9s %6s %7s' % ('tool', 'mutants', 'killed', 'survived', 'named', 's'))
    for x in rows: print('  %-18s %7d %7d %9d %6d %7.0f  %s' % x)
    print('mut_all: %s - %d tools of %d, %d mutants, %d killed' % ('FAILED' if rc else 'ALL OK', len(rows), len(TOOLS),
                                                                  sum(x[1] for x in rows), sum(x[2] for x in rows)))
    return rc


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
