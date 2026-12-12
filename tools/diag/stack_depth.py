#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""stack_depth.py - M46: the stack's worst path, read from the built image (no rebuild): every function's frame from
its prologue (push {...} = 4 per register, sub sp, #N), every call from its bl / b to another function (a veneer
resolved to its target), then the deepest path from each root - main and every exception handler in the vector table.
An indirect call (blx rN / bx rN that is not a return / mov pc) or a cycle is listed and makes the result a LOWER bound
for that root; the tool says so instead of hiding it.

    python3 stack_depth.py IMAGE.elf [--base BASE.elf] [--path NAME]
    python3 stack_depth.py --repo REPO      (make test, M46 item 8) the newest 457 against the newest 441, the newest
                                            497 against 457, 537 against the archived 473 (PAIRS): exit 1 if any root's worst path is deeper
                                            than the pair allows, a new indirect call appears, the Stack section
                                            differs, or the nested worst case (below) grows

The nested worst case: main's path, plus one handler per priority level with its 32 B exception frame - main.c /
diag.c / adc.c / SysTick_Config: level 3 SysTick or PendSV, level 2 CCU80_0 or CCU80_1, level 1 POSIF0_0 (and
VADC0_G1_0, which is Fault_Off_Handler), and a fault on top (32 B and Fault_Off_Handler's own path).

With --base: the same for BASE and the difference per root (what the image adds to the stack's worst path); the
interrupts' share is bounded by the M0's nesting (an exception frame 32 B + the handler's path per priority level;
the levels read from the NVIC_SetPriority calls is not attempted: all handlers are summed, an upper bound).
"""
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import osftools         # noqa: E402

OBJDUMP = 'arm-none-eabi-objdump'
NM = 'arm-none-eabi-nm'
for d in ('/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin',):
    if os.path.exists(os.path.join(d, OBJDUMP)):
        OBJDUMP, NM = os.path.join(d, OBJDUMP), os.path.join(d, NM)


class Image:
    def __init__(self, path):
        self.path = path
        self.funcs = {}             # addr -> name (FUNC symbols, the thumb bit cleared)
        self.names = {}             # name -> addr
        self.sizes = {}
        for line in subprocess.run([NM, '-S', '-n', '--defined-only', path], capture_output=True, text=True, check=True).stdout.splitlines():
            f = line.split()
            if len(f) == 4 and f[2] in 'TtWw':
                a = int(f[0], 16) & ~1
                self.funcs.setdefault(a, f[3])
                self.names[f[3]] = a
                self.sizes[a] = max(self.sizes.get(a, 0), int(f[1], 16))
        self.frame, self.calls, self.indirect = {}, {}, {}
        self._scan()

    def _scan(self):
        out = subprocess.run([OBJDUMP, '-D', '-z', self.path], capture_output=True, text=True, check=True).stdout
        cur = None
        for line in out.splitlines():
            m = re.match(r'^([0-9a-f]{8}) <(.+)>:$', line)
            if m:
                a = int(m.group(1), 16)
                cur = a if a in self.funcs else (cur if cur is not None and a < cur + self.sizes.get(cur, 0) else None)
                if cur is not None:
                    self.frame.setdefault(cur, 0); self.calls.setdefault(cur, set()); self.indirect.setdefault(cur, [])
                continue
            m = re.match(r'^\s*([0-9a-f]+):\s+(?:[0-9a-f]{4} ?)+\s+(\S+)\s*(.*)$', line)
            if not m or cur is None:
                continue
            addr = int(m.group(1), 16)
            if addr >= cur + self.sizes.get(cur, 0):
                cur = None
                continue
            op, args = m.group(2), m.group(3).split('@')[0].split(';')[0].strip()
            if op == 'push':
                self.frame[cur] += 4 * len(args.strip('{}').split(','))
            elif op == 'sub' and args.startswith('sp, #'):
                self.frame[cur] += int(args.split('#')[1], 0)
            elif op == 'add' and re.match(r'sp, #-', args):
                self.frame[cur] += -int(args.split('#')[1], 0)
            elif op in ('bl', 'b', 'b.n', 'b.w') and '<' in args:
                t = int(args.split()[0], 16)
                if t in self.funcs and t != cur:
                    self.calls[cur].add(t)
                elif op == 'bl' and t not in self.funcs and not (cur <= t < cur + self.sizes.get(cur, 0)):
                    self.indirect[cur].append('bl to 0x%x (no symbol)' % t)      # (inside the function: Thumb-1's far jump)
            elif op == 'blx':
                self.indirect[cur].append('blx %s at 0x%x' % (args, addr))

    def depth(self, a, stack=()):
        """(bytes, path, notes) of the deepest path from a"""
        if a in stack:
            return 0, [], ['a cycle through %s' % self.funcs[a]]
        best, bpath, notes = 0, [], list(self.indirect.get(a, []))
        notes = ['%s: %s' % (self.funcs[a], x) for x in notes]
        for c in sorted(self.calls.get(a, ())):
            d, p, n = self.depth(c, stack + (a,))
            notes += n
            if d > best:
                best, bpath = d, p
        return self.frame.get(a, 0) + best, [(self.funcs[a], self.frame.get(a, 0))] + bpath, notes

    def roots(self):
        r = ['main']
        r += sorted(n for n in self.names if (n.endswith('_IRQHandler') or n.endswith('_Handler')) and
                    self.funcs.get(self.names[n]) == n)
        return [x for x in r if x in self.names]


def report(img, only=None):
    res = {}
    for r in img.roots():
        if only and r != only:
            continue
        d, p, n = img.depth(img.names[r])
        res[r] = (d, p, sorted(set(n)))
    return res


LEVELS = [('SysTick_Handler', 'PendSV_Handler'), ('CCU80_0_IRQHandler', 'CCU80_1_IRQHandler'), ('POSIF0_0_IRQHandler',)]


def nested(img):
    d = lambda n: img.depth(img.names[n])[0] if n in img.names else 0
    fault = 32 + d('Fault_Off_Handler')
    return d('main') + sum(32 + max(d(n) for n in lv) for lv in LEVELS) + fault


def stack_section(path):
    out = subprocess.run([OBJDUMP, '-h', path], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        f = line.split()
        if len(f) >= 3 and f[1] == 'Stack':
            return int(f[2], 16), int(f[3], 16)
    return None


# the pairs make test checks (image, its base, the bytes a root may grow by): 457 against 441 - nothing deeper; 497
# against 457 - M44's own +8 B in main's frame (main.c's loop: start_safe_main; as 477 against 469), nothing else; 537
# against 473 (549, then 553 on the same variant) - M44's 8 B and the cards' command in the display's frame handler (diag_frame > rec_command > ...)
PAIRS = [('457', 'reg-rel-fv-m43', '441', 'reg-rel-l2-409-m43', {}),
         ('497', 'reg-rel-fv-m44', '457', 'reg-rel-fv-m43', {'main': 8}),
         ('553', 'reg-rel-tqrec-m44', '473', 'reg-rel-tqrec-m43', {'main': 96})]


def check_pair(rel, srcs, ki, vi, kb, vb, allow):
    import glob
    pick = {}
    for k, v in ((ki, vi), (kb, vb)):
        if v in osftools.ARCHIVED:
            pick[k] = osftools.archived_elf(v); continue
        f = sorted(glob.glob(os.path.join(rel, 'tsdz8-fw-*_*-%s.elf' % v)))
        if not f or os.path.getmtime(f[-1]) < max(os.path.getmtime(x) for x in srcs):
            print('stack_depth: FAIL: no %s elf newer than the sources (build it)' % k); return 1
        pick[k] = f[-1]
    img, base = Image(pick[ki]), Image(pick[kb])
    ri, rb = report(img), report(base)
    bad = []
    for r, (d, p, n) in sorted(ri.items()):
        b = rb.get(r)
        if b is None:
            bad.append('%s: a root not in %s' % (r, kb)); continue
        if d > b[0] + allow.get(r, 0):
            bad.append('%s: %d B, %s %d B%s' % (r, d, kb, b[0], (' (+%d B allowed)' % allow[r]) if r in allow else ''))
        new = sorted(set(x.split(' at ')[0] for x in n) - set(x.split(' at ')[0] for x in b[2]))
        if new:
            bad.append('%s: new indirect calls / cycles: %s' % (r, '; '.join(new)))
    if stack_section(pick[ki]) != stack_section(pick[kb]):
        bad.append('the Stack section: %s, %s %s' % (stack_section(pick[ki]), kb, stack_section(pick[kb])))
    ni, nb = nested(img), nested(base)
    if ni > nb + max(allow.values() or [0]):
        bad.append('the nested worst case %d B, %s %d B' % (ni, kb, nb))
    sz = stack_section(pick[ki])
    print('stack_depth: %s against %s: the worst path per root %s; nested worst case %d B (%s %d B) of the %d B stack'
          % (ki, kb, ', '.join('%s %d (%+d)' % (r.replace('_IRQHandler', '').replace('_Handler', ''), ri[r][0], ri[r][0] - rb[r][0])
                               for r in sorted(ri, key=lambda x: -ri[x][0]) if ri[r][0] and r in rb), ni, kb, nb, sz[0] if sz else 0))
    for x in bad:
        print('  FAIL ' + x)
    if bad:
        print('stack_depth: FAIL'); return 1
    print('stack_depth: OK - %s needs no more stack than %s on any path%s' % (
        ki, kb, (' but ' + ', '.join('%s +%d B at most' % kv for kv in allow.items())) if allow else
        ' (fv_t and the copies are static, not stack)'))
    return 0


def check(repo):
    rel = os.path.join(os.environ.get('OSF_REL') or os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'))
    srcs = [os.path.join(repo, x) for x in ('foc_fv.c', 'systick.c', 'motor.c', 'diag.c', 'ebike_app.c', 'main.c', 'Makefile', 'rec_engine.c', 'rec_store.c', 'rec_ring.c', 'rec_ring.h', 'rec_sample.c')]
    return 1 if any(check_pair(rel, srcs, *p) for p in PAIRS) else 0


def main(argv):
    if '--repo' in argv:
        return check(os.path.abspath(argv[argv.index('--repo') + 1]))
    if len(argv) < 2:
        sys.exit(__doc__)
    img = Image(argv[1])
    base = Image(argv[argv.index('--base') + 1]) if '--base' in argv else None
    only = argv[argv.index('--path') + 1] if '--path' in argv else None
    ri = report(img, only)
    rb = report(base, only) if base else {}
    print('stack_depth: %s%s' % (os.path.basename(argv[1]), (' against ' + os.path.basename(base.path)) if base else ''))
    for r, (d, p, n) in sorted(ri.items(), key=lambda x: -x[1][0]):
        b = rb.get(r)
        print('  %-28s %5d B%s%s' % (r, d, ('   base %5d B  %+d' % (b[0], d - b[0])) if b else '',
                                       '   (LOWER BOUND: %d indirect / cycle)' % len(n) if n else ''))
        if only or r == 'main':
            print('      ' + ' > '.join('%s %d' % x for x in p))
        for x in n[:6] if only else []:
            print('      note: ' + x)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
