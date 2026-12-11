#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""ref_check.py - tools/images.ref is the list of THIS tree's ids (the review of next-base C1, P1: a commit changed
three ids and left the list behind; a bare rebuild then ended "IDS DIFFER").

For every line of images.ref ("variant md5 [open]"): the newest stamped image of the variant in $OSF_REL (the
Makefile's REL), not older than any firmware source of the tree (the repo's *.c / *.h / *.S, the Makefile, the linker
script), and the md5 of its .hex equal to the line's (images.sh's id). A missing image, a stale one or a differing id
fails. usage: ref_check.py [LIST]   (LIST: another images.ref, for a control)   exit 1 on a failure
"""
import glob
import hashlib
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # python3 -I: the tool's own folder
import osftools  # noqa: E402

REF = os.path.join(osftools.REPO, 'tools', 'images.ref')


def sources():
    r = osftools.REPO
    names = [os.path.relpath(p, r) for ext in ('*.c', '*.h', '*.S') for p in glob.glob(os.path.join(r, ext))]
    names = [n for n in names if n != 'diag_variant.h']     # (generated: images.sh's trees write their own; make test may write this one)
    return sorted(names) + ['Makefile', os.path.relpath(osftools.LINKER_LD, r)]


def main():
    src = sources()
    bad, n = [], 0
    for line in open(sys.argv[1] if len(sys.argv) > 1 else REF):
        f = line.split()
        if len(f) < 2 or f[0].startswith('#'):        # the list's header
            continue
        n += 1
        e = osftools.newest_elf(f[0])
        if not e:
            bad.append('%s: no image in %s' % (f[0], osftools.rel_dir()))
            continue
        old = osftools.stale(e, src)
        if old:
            bad.append('%s: %s is older than %s (build again)' % (f[0], os.path.basename(e), ', '.join(old[:3])))
            continue
        md5 = hashlib.md5(open(e[:-4] + '.hex', 'rb').read()).hexdigest()
        if md5 != f[1]:
            bad.append('%s: the build has %s, images.ref %s%s' % (f[0], md5, f[1], ' (open)' if 'open' in f[2:] else ''))
    for b in bad:
        print('  FAIL: ' + b)
    print('ref_check: %s' % ('ALL OK - %d ids of images.ref equal this tree\'s build in %s' % (n, osftools.rel_dir())
                             if not bad else '%d of %d FAILED' % (len(bad), n)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
