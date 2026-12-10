#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""images_tree_test.py - which tree tools/images.sh builds: its own lines (from "# the tree to build" to "C=${C:-HEAD}"),
run in a small git repository. A tree that differs from HEAD is built or the run stops; HEAD is built only when nothing
differs (2026-12-10: a file added with git add -N made git stash create fail, and HEAD was built and reported equal).
A source that is not staged stops the run (G1-0's review, H4), but for tools/. The control: the line before the fix must build HEAD for that case."""
import os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402
OLD = 'C=$(git stash create); C=${C:-HEAD}\n'


def lines():
    s = open(os.path.join(HERE, '..', 'images.sh')).read()
    a, b = s.index('  # the tree to build'), s.index('  C=${C:-HEAD}\n')
    return s[a:b] + '  C=${C:-HEAD}\n'


def tree(code, d):
    """what the lines choose: 'stop', 'HEAD', or the text of the file a in the commit chosen"""
    r = subprocess.run(['bash', '-c', 'set -u\n' + code + 'echo "C=$C"; git show "$C:a"; git show "$C:b"'], cwd=d, capture_output=True, text=True)
    out = r.stdout.splitlines()
    if not any(l.startswith('C=') for l in out): return 'stop' if r.returncode else 'nothing'
    c = [l for l in out if l.startswith('C=')][0][2:]
    return 'HEAD' if c == 'HEAD' else ' '.join(l for l in out if not l.startswith('C='))


def case(code, kind, d):
    g = lambda *a: subprocess.run(['git', '-c', 'user.name=t', '-c', 'user.email=t@t'] + list(a), cwd=d, check=True, capture_output=True)
    w = lambda f, t: open(os.path.join(d, f), 'w').write(t + '\n')
    os.makedirs(d)
    g('init', '-q'); g('config', 'user.name', 't'); g('config', 'user.email', 't@t')
    w('a', 'one'); w('b', 'one'); g('add', 'a', 'b'); g('commit', '-q', '-m', 'x')
    if kind != 'clean': w('a', 'two')
    if kind == 'staged': w('b', 'new'); g('add', 'b')
    if kind == 'intent': w('c', 'x'); g('add', '-N', 'c')
    if kind == 'untracked': w('new.c', 'x')
    if kind == 'tool': os.makedirs(os.path.join(d, 'tools')); w('tools/new.c', 'x')
    return tree(code, d)


base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
os.makedirs(base, exist_ok=True)
root = tempfile.mkdtemp(prefix='imgtree-', dir=base)
bad = []
try:
    for kind, want in (('clean', ('HEAD',)), ('changed', ('two one',)), ('staged', ('two new',)), ('intent', ('stop', 'two one')),
                       ('untracked', ('stop',)), ('tool', ('two one',))):
        got = case(lines(), kind, os.path.join(root, kind))
        if got not in want: bad.append('%s: builds %r, want %r' % (kind, got, want))
    if case(OLD, 'intent', os.path.join(root, 'old')) != 'HEAD': bad.append('the control: the old line does not build HEAD')
finally:
    safe_rm.remove_tree(root, base)
print('images_tree_test: ' + ('FAIL: ' + '; '.join(bad) if bad else 'ALL OK - the tree or a stop, never HEAD in its place, never without a new source; the old line caught'))
sys.exit(1 if bad else 0)
