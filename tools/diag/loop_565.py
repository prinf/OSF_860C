#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""loop_565.py - 565 (M4 of 561's review) against the frozen 561, the hub's conditions of 2026-12-13 that need 561:

  561     built from loop-reg's frozen commit (60d289c2, git archive, images.sh --cache 0, its spec reg-rel-tqrec::1:1:1);
          its hex must be the one 60d289c2's images.ref names (0e59e78c...), else FAIL. FROZEN_561_ELF=PATH takes a built
          elf instead (its hex beside it, the same check)
  (b)     loop_set_same.py 561 565: the set rebuilt from diag_latch is ISR1's own, bit for bit, with the drive on
  (c)     loop_cards.py on each, its frames dumped (LOOP_CARDS_DUMP): both runs ALL OK, and every frame of both cards
          byte for byte the same
  (d)     the images' references to diag_latch (literal words inside it, in flash code and in the RAM code's image),
          by function: 565 exactly ISR1 (CCU80_1_IRQHandler, the fill), update_lead_angle (SysTick's ms: LOOP_MS reads
          the state) and loop_pass (the copy, the release); 561 exactly ISR1 (the control: the scan sees ISR1's
          reference in both, and 561's loop_pass holds none). Literal words only: a reference through another object's
          address plus an offset would not be seen (none in these elves: the C names diag_latch directly)

In an export without git (make test's clean run): SKIPPED, said so, exit 0, unless FROZEN_561_ELF names 561's elf.

usage: python3 -I loop_565.py 565.elf        exit 1 on any failure
"""
import glob
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
import isr_cycles as ic             # noqa: E402
import loop_set_same                # noqa: E402

FROZEN, SPEC, NAME = '60d289c2', 'reg-rel-tqrec::1:1:1', 'reg-rel-tqrec-m44-loop'
FROZEN_MD5 = '0e59e78cf25edaf0eb5d1042026925f6'     # 561's hex (60d289c2's images.ref; the hub's archive)
REFS_565 = {'CCU80_1_IRQHandler', 'update_lead_angle', 'loop_pass'}
REFS_561 = {'CCU80_1_IRQHandler'}


def ref_md5():
    if not os.path.isdir(os.path.join(REPO, '.git')) and not os.path.isfile(os.path.join(REPO, '.git')):
        return None                                 # an export: no history to build 561 from
    r = subprocess.run(['git', '-C', REPO, 'show', FROZEN + ':tools/images.ref'], capture_output=True, text=True)
    if r.returncode:
        raise SystemExit('loop_565: FAIL (CANNOT RUN): no commit %s here: %s' % (FROZEN, r.stderr.strip()))
    m = [ln.split()[1] for ln in r.stdout.splitlines() if ln.split()[:1] == [NAME]]
    if len(m) != 1:
        raise SystemExit('loop_565: FAIL: %s\'s images.ref names %s %d times' % (FROZEN, NAME, len(m)))
    if m[0] != FROZEN_MD5:
        raise SystemExit('loop_565: FAIL: %s\'s images.ref names %s, not %s' % (FROZEN, m[0], FROZEN_MD5))
    return m[0]


def frozen_elf():
    want = ref_md5()
    e = os.environ.get('FROZEN_561_ELF')
    if want is None and not e:
        print('loop_565: SKIPPED: no git here (an export of the tree): 561 cannot be built from %s. To run it here, give '
              'FROZEN_561_ELF=PATH (561\'s elf, its hex beside it, md5 %s)' % (FROZEN, FROZEN_MD5))
        raise SystemExit(0)
    want = want or FROZEN_MD5
    if not e:
        base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
        d = tempfile.mkdtemp(dir=base, prefix='loop_565_')
        tar = subprocess.run(['git', '-C', REPO, 'archive', '--format=tar', FROZEN], capture_output=True, check=True).stdout
        subprocess.run(['tar', '-x', '-C', d], input=tar, check=True)
        r = subprocess.run(['bash', os.path.join(d, 'tools/images.sh'), 'f561', '--cache', '0', '--jobs', '1', '--specs', SPEC],
                           cwd=d, capture_output=True, text=True)
        es = glob.glob(os.path.join(d, 'build/images/f561.keep/*-%s.elf' % NAME))
        if len(es) != 1:
            raise SystemExit('loop_565: FAIL: 561 did not build from %s (%s): %s' % (FROZEN, d, (r.stdout + r.stderr)[-400:]))
        e = es[0]
    h = e[:-4] + '.hex'
    got = hashlib.md5(open(h, 'rb').read()).hexdigest()
    print('loop_565: 561 from %s: %s, hex %s (%s\'s images.ref: %s)%s' % (FROZEN, e, got, FROZEN, want, '' if got == want else '  <- FAIL'))
    if got != want:
        raise SystemExit('loop_565: FAIL: the 561 built is not the frozen one')
    return e


def refs(path):
    """function -> offsets into diag_latch of the literal words that point inside it (flash code; RAM code's image)"""
    I = ic.Img(path)
    a0, n0, _ = I.elf.syms['diag_latch']
    out = {}
    # the RAM code's load image in flash (a segment run in RAM, loaded from flash) is the RAM scan's copy: left out
    loads = [(p, p + len(data)) for v, p, data, _ in I.elf.segs if 0x20000000 <= v < 0x20004000 and p != v]
    for mem, base in ((bytes(I.emu.flash), I.emu.FLASH0), (bytes(I.emu.ram), 0x20000000)):
        funcs = sorted((v & ~1, s, n) for n, (v, s, t) in I.elf.syms.items() if t == 2 and base <= v < base + len(mem))
        for k in range(0, len(mem) - 3, 4):
            w = struct.unpack_from('<I', mem, k)[0]
            if a0 <= w < a0 + n0 and not any(p <= base + k < q for p, q in loads):
                at = base + k
                f = [n for v, s, n in funcs if v <= at < v + s]
                out.setdefault(f[0] if f else '0x%08X (no function)' % at, []).append(w - a0)
    return out


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    new = argv[1]
    old = frozen_elf()
    bad = []
    # (d) first: it is quick
    for path, want, who in ((new, REFS_565, '565'), (old, REFS_561, '561 (the control)')):
        r = refs(path)
        ok = set(r) == want
        print('loop_565: (d) %s: diag_latch\'s address held by %s%s' % (who, ', '.join('%s %s' % (f, sorted(set(o))) for f, o in sorted(r.items())),
                                                                   '' if ok else '  <- FAIL: expected exactly %s' % sorted(want)))
        if not ok:
            bad.append('(d) %s' % who)
    # (c) both loop_cards runs at once
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    d = tempfile.mkdtemp(dir=base, prefix='loop_565_cards_')     # kept (the frames, for a look after)
    if True:
        runs = []
        for tag, e in (('561', old), ('565', new)):
            os.mkdir(os.path.join(d, tag))
            env = dict(os.environ, LOOP_CARDS_DUMP=os.path.join(d, tag))
            runs.append((tag, subprocess.Popen([sys.executable, '-I', os.path.join(HERE, 'loop_cards.py'), e], env=env,
                                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)))
        # (b) while they run
        if loop_set_same.main(['loop_set_same', old, new]):
            bad.append('(b) loop_set_same')
        for tag, p in runs:
            o = p.communicate()[0]
            last = o.strip().splitlines()[-1] if o.strip() else '(no output)'
            print('loop_565: (c) loop_cards on %s: %s' % (tag, last[:120]))
            if p.returncode:
                bad.append('(c) loop_cards on %s' % tag)
        files = sorted(os.listdir(os.path.join(d, '565')))
        if sorted(os.listdir(os.path.join(d, '561'))) != files or len(files) != 2:
            bad.append('(c) the dumps: %s' % files)
            print('loop_565: (c) the frame dumps are not two cards each  <- FAIL')
        for f in files:
            x, y = (open(os.path.join(d, t, f), 'rb').read() for t in ('561', '565'))
            same = x == y and len(x) >= 30 * 250 and len(x) % 30 == 0
            print('loop_565: (c) %s: %d frames of 561, %d of 565: %s' % (f, len(x) // 30, len(y) // 30,
                                                                      'byte for byte the same' if same else 'DIFFERENT  <- FAIL'))
            if not same:
                bad.append('(c) %s' % f)
    print('loop_565: %s' % ('FAIL: ' + '; '.join(bad) if bad else
                            'ALL OK - (b) the set is ISR1\'s own, (c) the frames are 561\'s, (d) diag_latch: ISR1, SysTick\'s ms, loop_pass only'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
