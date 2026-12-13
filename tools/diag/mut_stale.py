#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""mut_stale.py - the image-mutation tools' mutants against the tree as it stands, with no build (in make test, about a
second; the mutation audit of 2026-12-13, 565). For every mutant of the seven tools on rail_latch_mut.py's runner:
  - its text is found exactly once in its file (the runner's own mutate(): what a run would do); a mutant whose text
    is gone is a mutant that can no longer run (bus_stop_mut's in-the-frame-ms was so from 561, 60d289c, until 565's
    audit: a change to the file it mutates moved its text);
  - its declared class fits its file: 'tool' on tools/ files only and on every tools/ file; else '' or 'refused:SYMBOL'.
What this cannot see: a mutant whose text is found but no longer compiled into the images it builds (DEAD); only a run
of the tool (its hex against the control's) sees that.
CONTROL: a made-up mutant with a text not in the tree must be reported.

usage: python3 -I mut_stale.py        exit 1 on any stale or misclassed mutant
"""
import importlib
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
TOOLS = ('rail_latch_mut', 'rx_path_mut', 'image1_mut', 'hall_mut', 'bus_mut', 'bus_stop_mut', 'tqrec_cost_mut')


def problems(mutants, mutate):
    bad = []
    for m in mutants:
        name, fn, old, new = m[:4]
        kind = m[4] if len(m) > 4 else ''
        if (kind == 'tool') != fn.startswith('tools/') or not (kind in ('', 'tool') or kind.startswith('refused:')):
            bad.append('%s: the class %r on %s' % (name, kind, fn))
        p = os.path.join(REPO, fn)
        if not os.path.isfile(p):
            bad.append('%s: no file %s' % (name, fn))
        elif mutate(open(p).read(), name, old, new) is None:
            bad.append('%s: its text is not found once in %s' % (name, fn))
    return bad


def main():
    runner = importlib.import_module('rail_latch_mut')
    bad, n = [], 0
    for t in TOOLS:
        ms = importlib.import_module(t).MUTANTS
        n += len(ms)
        bad += ['%s %s' % (t, x) for x in problems(ms, runner.mutate)]
    ctl = problems([('made-up', 'motor.c', 'this text is in no file of the tree', '')], runner.mutate)
    print('mut_stale: CONTROL (a made-up mutant): %s' % ('; '.join(ctl) + ', as it must' if ctl else 'NOT REPORTED  <- FAIL'))
    if not ctl:
        bad.append('the control')
    for x in bad:
        print('mut_stale: FAIL: %s' % x)
    print('mut_stale: %s' % ('%d FAILED' % len(bad) if bad else 'ALL OK - %d mutants of %d tools, each text found once, each class fits its file' % (n, len(TOOLS))))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
