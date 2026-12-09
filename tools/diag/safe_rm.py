# SPDX-License-Identifier: GPL-3.0-only
# safe_rm.py - the one way the diag tools remove a folder of their own (the hub's AGENTS.md "Links and deletions",
# 2026-12-09): the path is resolved first and must lie strictly inside the tool's own root (also resolved); nothing
# in it may be a symbolic link (the whole tree is walked first, without following links, and the removal is refused
# if one is found); the tree must not cross a file system; and an error is shown, never hidden. Returns True when
# the folder is gone (or never existed), False when it refused or failed - the reason printed to stderr.
import os
import shutil
import sys


def _say(msg):
    print('safe_rm: ' + msg, file=sys.stderr, flush=True)


def remove_tree(path, root):
    if not os.path.lexists(path):
        return True
    if os.path.islink(path):
        _say('REFUSED, a link: %s' % path)
        return False
    real = os.path.realpath(path)
    top = os.path.realpath(root)
    if real == top or os.path.commonpath([real, top]) != top:
        _say('REFUSED, not strictly inside its root %s: %s' % (top, real))
        return False
    dev = os.lstat(real).st_dev
    for d, dirs, files in os.walk(real, followlinks=False):
        for n in dirs + files:
            p = os.path.join(d, n)
            st = os.lstat(p)
            if os.path.islink(p):
                _say('REFUSED, a link inside: %s' % p)
                return False
            if st.st_dev != dev:
                _say('REFUSED, another file system inside: %s' % p)
                return False
    errors = []
    shutil.rmtree(real, onerror=lambda fn, p, exc: errors.append('%s %s: %s' % (fn.__name__, p, exc[1])))
    for e in errors:
        _say('ERROR ' + e)
    return not errors and not os.path.lexists(real)


def _self_test():
    import tempfile
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    os.makedirs(base, exist_ok=True)
    root = tempfile.mkdtemp(prefix='safe_rm_test_', dir=base)
    bad = []
    try:
        a = os.path.join(root, 'a'); os.makedirs(os.path.join(a, 'b'))
        open(os.path.join(a, 'b', 'f'), 'w').close()
        if not remove_tree(a, root) or os.path.exists(a): bad.append('a plain tree is removed')
        if not remove_tree(os.path.join(root, 'none'), root): bad.append('a missing path is fine')
        if remove_tree(root, root) or not os.path.isdir(root): bad.append('the root itself is refused')
        out = tempfile.mkdtemp(prefix='safe_rm_out_', dir=base)
        try:
            if remove_tree(out, root) or not os.path.isdir(out): bad.append('a path outside the root is refused')
            if remove_tree(os.path.join(root, '..', os.path.basename(out)), root) or not os.path.isdir(out):
                bad.append('a ../ path out of the root is refused')
            # a link: NO link is ever created (AGENTS.md, no exception for tests) - os.path.islink is replaced for
            # these two calls so that one plain file reads as a link; the tree, and that "link" given directly,
            # must then be refused and left whole
            c = os.path.join(root, 'c'); os.makedirs(c)
            fake = os.path.join(c, 'as_if_link'); open(fake, 'w').close()
            real_islink = os.path.islink
            os.path.islink = lambda p: os.path.abspath(p) == os.path.abspath(fake) or real_islink(p)
            try:
                if remove_tree(c, root) or not os.path.exists(fake): bad.append('a tree holding a link is refused')
                if remove_tree(fake, root) or not os.path.exists(fake): bad.append('a link given directly is refused')
            finally:
                os.path.islink = real_islink
            if not remove_tree(c, root) or os.path.exists(c): bad.append('the same tree goes without the link')
        finally:
            if not remove_tree(out, base): bad.append('the outside folder is removed by its own root')
    finally:
        if not remove_tree(root, base): bad.append('the test root is removed')
    for b in bad: print('  FAIL ' + b)
    print('safe_rm: %s' % ('ALL OK' if not bad else 'FAIL'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(_self_test())
