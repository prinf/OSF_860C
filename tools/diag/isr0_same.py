"""isr0_same.py A.elf B.elf [HANDLER ...] - a handler and every function it reaches by bl / b (through a veneer to the function its literal names), instruction for instruction:
the opcodes' text equal, every address (a branch target, a literal word) compared by the symbol + offset it names, not by
its number (RAM and flash move between images). Exit 1 on any difference. CONTROL: ISR1 (CCU80_1), which 561 changes (M1's
rail count, the loop's store), must differ."""
import bisect
import re
import subprocess
import sys


def syms(elf):
    out = []
    for l in subprocess.run(['arm-none-eabi-nm', '-n', '-S', elf], capture_output=True, text=True, check=True).stdout.splitlines():
        w = l.split()
        if len(w) == 4: out.append((int(w[0], 16), int(w[1], 16), w[3]))
        elif len(w) == 3 and w[1] in 'tTdDbBrR': out.append((int(w[0], 16), 0, w[2]))
    out.sort()
    return out


def name(S, a):
    i = bisect.bisect_right([s[0] for s in S], a) - 1
    if i < 0: return hex(a)
    base, size, n = S[i]
    if size and a >= base + size and not (0x10000000 <= a < 0x10010000 and n.startswith('$')): return '%s+%d?' % (n, a - base)
    return '%s+%d' % (n, a - base)


def funcs(elf):
    """name -> [(addr, text)] of every function's instructions and literal words"""
    d = subprocess.run(['arm-none-eabi-objdump', '-d', '--no-show-raw-insn', elf], capture_output=True, text=True, check=True).stdout
    F, cur = {}, None
    for l in d.splitlines():
        m = re.match(r'^([0-9a-f]+) <(.+)>:$', l)
        if m: cur = m.group(2); F[cur] = []; continue
        m = re.match(r"^\s*([0-9a-f]+):\s+(.*)$", l)
        if m and cur: F[cur].append((int(m.group(1), 16), m.group(2).split(';')[0].strip()))
    # a zero word that no instruction of its function loads (pc-relative, "@ (addr") is the linker's alignment padding
    for f, ins in F.items():
        used = {int(x, 16) for a, t in ins for x in re.findall(r'@ \(([0-9a-f]+)', t)}
        F[f] = [(a, t) for a, t in ins if not (re.match(r'^\.word\s+0x0+$', t) and a not in used)]
    return F


def norm(S, text):
    t = re.sub(r'<[^>]*>', '', text)
    t = re.sub(r'\b(0x)?([0-9a-f]{7,8})\b', lambda m: name(S, int(m.group(2), 16)), t)
    t = re.sub(r'\b([0-9a-f]+)\s*$', lambda m: name(S, int(m.group(1), 16)) if len(m.group(1)) >= 5 else m.group(1), t)
    return ' '.join(t.split())


def reach(F, S, root):
    seen, todo = [], [root]
    while todo:
        f = todo.pop()
        if f in seen or f not in F: continue
        seen.append(f)
        for a, t in F[f]:
            m = re.match(r'^(bl|b|b[a-z]{2}(\.n|\.w)?|b\.n|b\.w)\s+([0-9a-f]+)', t)
            if m:
                tgt = name(S, int(m.group(3), 16)).split('+')[0]
                if tgt != f: todo.append(tgt)
        if f.endswith('_veneer'):                   # a veneer's literal is the function it jumps to (thumb bit set)
            for a, t in F[f]:
                m = re.match(r'^\.word\s+0x([0-9a-f]+)$', t)
                if m: todo.append(name(S, int(m.group(1), 16) & ~1).split('+')[0])
    return seen


def listing(elf, root):
    S, F = syms(elf), funcs(elf)
    out = []
    for f in reach(F, S, root):
        out.append('== ' + f)
        out += [norm(S, t) for a, t in F[f]]
    return out


def main(a, b, roots):
    bad = 0
    for r in roots:
        x, y = listing(a, r), listing(b, r)
        same = x == y
        print('isr0_same: %s: %d / %d lines (%d functions), %s' % (r, len(x), len(y), sum(l.startswith('== ') for l in x),
                                                                   'EQUAL' if same else 'DIFFER'))
        if not same:
            import difflib
            for l in list(difflib.unified_diff(x, y, lineterm='', n=1))[:12]: print('   ', l)
        bad |= (not same) if r != 'CCU80_1_IRQHandler' else same
    print('isr0_same: %s' % ('FAIL' if bad else 'ALL OK - ISR0 (and what it calls) instruction for instruction; the control ISR1 differs'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2], sys.argv[3:] or ['CCU80_0_IRQHandler', 'POSIF0_0_IRQHandler', 'CCU80_1_IRQHandler']))
