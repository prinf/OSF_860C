#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_m43.py - M46: M43's checks on 457. 457 is 441 plus the fixed-vector test, so m43_diff's whole-image diff
against a pre-M43 base does not apply (the test's own differences); what M43 put in must be in 457 as in 441:
  - the fault handler: Fault_Off_Handler equal to 441's after m43_diff's normalisation (addresses as symbols);
  - main equal to 441's (the LCKEN store included; main.c is not changed by M46);
  - the fault mark: fault_mark's size and its initial bytes (if any) equal;
  - the same 27 names aliased to Fault_Off_Handler, and no name left on Default_handler that 441 does not have;
and then fault_off_test.py --elf on 457 (the handler on the emulator in the built image, every case; the veneers), and
on 497 (457 + M44 + M49 + the hold count, never silent: main differs by M44's step, so the handler's run in the image is its check, as 477's).
The check's own control (--selftest): 441 against 433 (Fault_Off_Handler equal, main equal) must pass, and a
handler with one instruction changed (in the comparison) must FAIL.

    python3 fv_m43.py --repo REPO       the newest 457 and 441 elfs (built, newer than the sources)
"""
import glob
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m43_diff                          # noqa: E402
import osftools                          # noqa: E402

SOURCES = ['main.c', 'fault_off.S', 'motor.c', 'foc_fv.c', 'diag.c', 'Makefile']


def newest(rel, name):
    return osftools.newest_elf(name, rel)      # CUT-1: a closed id is ARCHIVED (md5 checked)


def aliases(img):
    f = img.by_name.get('Fault_Off_Handler')
    return sorted(n for n, (ad, sz, t) in img.by_name.items() if f and ad == f[0] and n != 'Fault_Off_Handler')


def on_default(img):
    d = img.by_name.get('Default_handler')
    return sorted(n for n, (ad, sz, t) in img.by_name.items() if d and ad == d[0] and n != 'Default_handler')


def func(img, fn):
    """the disassembly of fn; the handler is listed by objdump under one of its 28 names (the first alias)"""
    names = [fn] + (aliases(img) if fn == 'Fault_Off_Handler' else [])
    got = [img.funcs[n] for n in names if n in img.funcs]
    return got[0] if len(got) == 1 else None


def compare(a, b, mutate=False):
    bad = []
    for fn in ('Fault_Off_Handler', 'main'):
        fa, fb = func(a, fn), func(b, fn)
        if fb is not None and mutate and fn == 'Fault_Off_Handler':
            fb = list(fb); fb[len(fb) // 2] = fb[len(fb) // 2] + ' (changed)'
        if fa is None or fb is None:
            bad.append('%s missing (%s)' % (fn, 'base' if fa is None else 'image'))
        elif fa != fb:
            i = next((k for k in range(min(len(fa), len(fb))) if fa[k] != fb[k]), min(len(fa), len(fb)))
            bad.append('%s differs at instruction %d: %s -> %s' % (fn, i, fa[i] if i < len(fa) else '-', fb[i] if i < len(fb) else '-'))
    ma, mb = a.by_name.get('fault_mark'), b.by_name.get('fault_mark')
    if not ma or not mb or ma[1] != mb[1]:
        bad.append('fault_mark: %s -> %s' % (ma, mb))
    else:
        ra, rb = a.read(ma[0], ma[1]), b.read(mb[0], mb[1])
        if ra != rb:
            bad.append('fault_mark\'s initial bytes differ')
    if aliases(a) != aliases(b) or len(aliases(b)) != 27:
        bad.append('the names on Fault_Off_Handler: %d in the base, %d in the image (want the same 27)' % (len(aliases(a)), len(aliases(b))))
    extra = sorted(set(on_default(b)) - set(on_default(a)))
    if extra:
        bad.append('names on Default_handler in the image only: %s' % ' '.join(extra))
    return bad


def main(argv):
    repo = os.path.abspath(argv[argv.index('--repo') + 1]) if '--repo' in argv else os.path.abspath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
    rel = os.path.join(os.environ.get('OSF_REL') or os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'))
    src_t = max(os.path.getmtime(os.path.join(repo, s)) for s in SOURCES)
    e441, e457, e433 = newest(rel, 'reg-rel-l2-409-m43'), newest(rel, 'reg-rel-fv-m43'), newest(rel, 'reg-rel-limit-ped-m43')
    for n, e in (('441', e441), ('457', e457), ('433', e433)):
        if not e:
            print('fv_m43: FAIL: no %s elf (build it first)' % n); return 1
        if not osftools.is_archived(e) and os.path.getmtime(e) < src_t:
            print('fv_m43: FAIL: %s is older than the sources' % os.path.basename(e)); return 1
    a, b, c = m43_diff.Image(e441), m43_diff.Image(e457), m43_diff.Image(e433)
    # the control first: 441 against 433 passes; a changed handler fails
    ctl_ok = not compare(c, a)
    ctl_bad = bool(compare(a, b, mutate=True))
    print('fv_m43: control: 441 against 433 %s; a changed handler %s' % ('passes' if ctl_ok else 'FAILS (?)',
                                                                         'fails' if ctl_bad else 'PASSES (?)'))
    bad = compare(a, b)
    print('fv_m43: %s against %s: Fault_Off_Handler (%d instructions), main (%d), fault_mark (%d bytes), %d aliases'
          % (os.path.basename(e457), os.path.basename(e441), len(func(b, 'Fault_Off_Handler') or []),
             len(func(b, 'main') or []), (b.by_name.get('fault_mark') or (0, 0))[1], len(aliases(b))))
    for x in bad:
        print('  FAIL ' + x)
    r = subprocess.run([sys.executable, '-I', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fault_off_test.py'),
                        repo, '--elf', e457], capture_output=True, text=True)
    last = (r.stdout.strip().splitlines() or ['?'])[-1]
    print('fv_m43: fault_off_test on 457: %s' % last)
    # 493 (457 + M44 + M49 + the hold count): main differs from 441's by M44's own step (the main-loop marker), so the handler on the
    # emulator in the built image is the check, as 477 / 481 had it
    e489 = newest(rel, 'reg-rel-fv-m44')
    if not e489 or (not osftools.is_archived(e489) and os.path.getmtime(e489) < src_t):
        print('fv_m43: FAIL: no 497 elf newer than the sources (build it first)'); return 1
    r = subprocess.run([sys.executable, '-I', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fault_off_test.py'),
                        repo, '--elf', e489], capture_output=True, text=True)
    last489 = (r.stdout.strip().splitlines() or ['?'])[-1]
    print('fv_m43: fault_off_test on 497 (%s): %s' % (os.path.basename(e489), last489))
    if bad or not ctl_ok or not ctl_bad or last != 'fault_off_test (elf): ALL OK' or last489 != 'fault_off_test (elf): ALL OK':
        print('fv_m43: FAIL')
        return 1
    print('fv_m43: OK - M43 in 457 as in 441 (the handler, main, the mark, the 27 names) and the handler on the emulator'
          ' in 457 and 497')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
