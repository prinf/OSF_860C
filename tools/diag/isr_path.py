#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Longest path through the two PWM interrupt handlers of an image, from its disassembly.

For CCU80_0_IRQHandler (ISR0) and CCU80_1_IRQHandler (ISR1) of an .elf:
  - instructions in the handler, size in bytes
  - the longest path from entry to return, in instructions and in core cycles
    (Cortex-M0 model: load / store 2, taken branch 3, bl 4, push / pop 1 + registers,
    pop with pc 3 + registers, everything else 1; a bl counts as 4, its callee is NOT
    followed - on the paths that matter there is none)
  - for ISR1: the same with the FOC shadow's latch branch forced "not filled" (shadow off
    or sample already taken) and "filled"
  - the part of each handler its own time measurement does not see: exception entry
    (16 cycles), everything before the first read of the 1 MHz timer and after the last
    one, exception return (16 cycles) - what has to be added to irq0_max / irq1_max to
    get the time the handler really occupies. Compare with ISR_UNSEEN_* in motor.h.
32 cycles = 1 us (MCLK 32 MHz).

usage: isr_path.py IMAGE.elf [IMAGE.elf ...]
Needs arm-none-eabi-objdump on the PATH. Plain Python 3.
"""
import re
import subprocess
import sys

sys.setrecursionlimit(20000)
COND = re.compile(r'^b(eq|ne|cs|cc|mi|pl|vs|vc|hi|ls|ge|lt|gt|le)\.n$')
ENTRY = 16
EXIT = 16


def load(elf, fn):
    out = subprocess.check_output(['arm-none-eabi-objdump', '-d', '--disassemble=' + fn, elf]).decode()
    ins = []
    for line in out.split('\n'):
        m = re.match(r'^\s*([0-9a-f]+):\t([0-9a-f ]+)\t(\S+)\s*(.*)$', line)
        if not m or m.group(3) in ('.word', '.short', '.byte'):
            continue
        ins.append((int(m.group(1), 16), m.group(3), m.group(4), len(m.group(2).split()) * 2))
    return ins


def cost(mn, op, taken):
    if mn.startswith('push'):
        return 1 + op.count(',') + 1
    if mn.startswith('pop'):
        n = op.count(',') + 1
        return (3 + n) if 'pc' in op else (1 + n)
    if mn in ('bl', 'blx'):
        return 4
    if mn in ('b.n', 'b', 'bx'):
        return 3
    if COND.match(mn):
        return 3 if taken else 1
    if mn.startswith(('ldr', 'str', 'ldm', 'stm')):
        return 2
    return 1


def successors(ins, idx, i, force):
    a, mn, op, _ = ins[i]
    if (mn.startswith('pop') and 'pc' in op) or mn == 'bx':
        return []
    if mn in ('b.n', 'b'):
        t = int(op.split()[0], 16)
        return [(idx[t], True)] if t in idx else []
    if COND.match(mn):
        t = int(op.split()[0], 16)
        s = []
        if not (force and a in force and not force[a]):
            if t in idx:
                s.append((idx[t], True))
        if not (force and a in force and force[a]):
            if i + 1 < len(ins):
                s.append((i + 1, False))
        return s
    return [(i + 1, False)] if i + 1 < len(ins) else []


def longest_from(ins, start, force=None, stop=None):
    """(instructions, cycles) of the longest path from index start to a return (or to index stop, exclusive)"""
    idx = {a: i for i, (a, _, _, _) in enumerate(ins)}
    memo = {}

    def go(i):
        if i == stop:
            return (0, 0)
        if i in memo:
            return memo[i]
        memo[i] = (-10 ** 9, -10 ** 9)      # a loop would show as a huge negative
        a, mn, op, _ = ins[i]
        succ = successors(ins, idx, i, force)
        if not succ:
            r = (1, cost(mn, op, True))
        else:
            best = None
            for j, taken in succ:
                n, c = go(j)
                cand = (1 + n, cost(mn, op, taken) + c)
                if best is None or cand[1] > best[1]:
                    best = cand
            r = best
        memo[i] = r
        return r
    return go(start)


def timer_reads(ins):
    """indices of the loads of a timer register (offset 0x70 of a CCU4 / CCU8 slice)"""
    return [i for i, (a, mn, op, _) in enumerate(ins) if mn == 'ldr' and re.search(r'\[r\d, #112\]', op)]


def report(elf):
    print(elf)
    for fn, name in (('CCU80_0_IRQHandler', 'ISR0'), ('CCU80_1_IRQHandler', 'ISR1')):
        ins = load(elf, fn)
        if not ins:
            print("  %s: not found" % name)
            continue
        size = ins[-1][0] + ins[-1][3] - ins[0][0]
        n, c = longest_from(ins, 0)
        print("  %s: %d instructions, %d bytes of code; longest path %d instructions, %d cycles = %.1f us (+ %d entry and exit = %.1f us)"
              % (name, len(ins), size, n, c, c / 32.0, ENTRY + EXIT, (c + ENTRY + EXIT) / 32.0))
        if name == 'ISR1':
            latch = None
            for i in range(len(ins) - 3):
                if ins[i][1] == 'ldrb' and '#11]' in ins[i][2]:
                    for j in range(i + 1, min(i + 5, len(ins))):
                        if ins[j][1] == 'bne.n':
                            latch = ins[j][0]
                            break
                    if latch:
                        break
            if latch:
                for forced, text in ((True, "shadow off or sample already taken"), (False, "the cycle that fills the latch")):
                    n, c = longest_from(ins, 0, {latch: forced})
                    print("        %-36s longest path %d instructions, %d cycles = %.1f us" % (text + ":", n, c, c / 32.0))
        tr = timer_reads(ins)
        if tr:
            first, last = tr[0], tr[-1]
            before = longest_from(ins, 0, stop=first)[1] + 2           # up to and including the first read
            after = longest_from(ins, last)[1] - 2                     # after the last read to the return
            unseen = ENTRY + before + after + EXIT
            print("        not seen by its own timing: %d (entry) + %d (before the first timer read) + %d (after the last) + %d (exit) = %d cycles = %.1f us"
                  % (ENTRY, before, after, EXIT, unseen, unseen / 32.0))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    for e in sys.argv[1:]:
        report(e)
