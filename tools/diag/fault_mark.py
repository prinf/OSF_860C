#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fault_mark.py - reads M43's fault mark (433 / 437 and every later M43 image): 32 bytes at 0x20003FDC.

The mark survives a watchdog or lockup reset (NOLOAD RAM; start-up does not clear it). A cold power-on leaves RANDOM
RAM there, so nothing in it is believed unless BOTH the magic 0x48464D4B and its complement 0xB7B9B2B4 match. Even then
a mark can be an old one: the count says how many faults since the mark was last invalid; compare it with the count
read before the test.

Input, either:
  - a binary file of the 32 bytes (J-Link: savebin <file>, 0x20003FDC, 0x20)
  - the text of J-Link's  mem32 0x20003FDC, 8  (pasted into a file, or '-' for stdin): "20003FDC = xxxxxxxx ..."

usage: fault_mark.py FILE [--before FILE]     (--before: the mark read before the test; the count must have gone up)
       fault_mark.py --jlink                  prints the J-Link commands that read it (no write, no reset)
       fault_mark.py --test                   the tool's own cases
"""
import re
import sys

ADDR = 0x20003FDC
MAGIC = 0x48464D4B
NOT_MAGIC = (~MAGIC) & 0xFFFFFFFF
# the six gate pins in PORT0.IN (the bridge-state page's pin map; each leg's two pins in one IOCR register)
PINS = [(0, 'P0.0 U high'), (1, 'P0.1 U low'), (2, 'P0.2 V high'), (3, 'P0.3 V low'), (8, 'P0.8 W high'),
        (9, 'P0.9 W low')]
EXC = {2: 'NMI', 3: 'HardFault', 11: 'SVC', 14: 'PendSV', 15: 'SysTick'}
IRQ = {0: 'SCU_0', 1: 'SCU_1', 2: 'SCU_2', 3: 'ERU0_0', 4: 'ERU0_1', 5: 'ERU0_2', 6: 'ERU0_3', 7: 'MATH0_0',
       9: 'USIC0_0', 10: 'USIC0_1', 11: 'USIC0_2', 12: 'USIC0_3', 13: 'USIC0_4', 14: 'USIC0_5', 15: 'VADC0_C0_0',
       16: 'VADC0_C0_1', 17: 'VADC0_G0_0', 18: 'VADC0_G0_1', 19: 'VADC0_G1_0', 20: 'VADC0_G1_1', 21: 'CCU40_0',
       22: 'CCU40_1', 23: 'CCU40_2', 24: 'CCU40_3', 25: 'CCU80_0', 26: 'CCU80_1', 27: 'POSIF0_0', 28: 'POSIF0_1',
       31: 'BCCU0_0'}

JLINK = """// M43: read the fault mark (8 words at 0x20003FDC). Reads only: no write, no reset, no halt needed.
mem32 0x20003FDC, 8
savebin fault_mark.bin, 0x20003FDC, 0x20
"""


def parse(text_or_bytes):
    if isinstance(text_or_bytes, bytes) and len(text_or_bytes) == 32 and not re.match(rb'^\s*[0-9A-Fa-f]{8}\s*=', text_or_bytes):
        return [int.from_bytes(text_or_bytes[4 * i:4 * i + 4], 'little') for i in range(8)]
    text = text_or_bytes.decode('ascii', 'replace') if isinstance(text_or_bytes, bytes) else text_or_bytes
    words = {}
    for m in re.finditer(r'([0-9A-Fa-f]{8})\s*=\s*((?:[0-9A-Fa-f]{8}[ \t]*)+)', text):
        a = int(m.group(1), 16)
        for i, w in enumerate(m.group(2).split()):
            words[a + 4 * i] = int(w, 16)
    if not all(ADDR + 4 * i in words for i in range(8)):
        raise SystemExit('fault_mark: the 8 words at 0x%08X were not all found in the input' % ADDR)
    return [words[ADDR + 4 * i] for i in range(8)]


def exc_name(ipsr):
    if ipsr >= 16:
        return 'interrupt %d (%s)' % (ipsr - 16, IRQ.get(ipsr - 16, 'not used by the firmware'))
    return EXC.get(ipsr, 'exception %d' % ipsr)


def pins(v):
    return ', '.join('%s %d' % (name, (v >> bit) & 1) for bit, name in PINS)


def decode(w, before=None):
    """returns (lines, valid)"""
    out = ['the mark at 0x%08X: %s' % (ADDR, ' '.join('%08X' % x for x in w))]
    if w[0] != MAGIC or w[1] != NOT_MAGIC:
        out.append('NO VALID MARK: magic %08X (want %08X), complement %08X (want %08X).' % (w[0], MAGIC, w[1], NOT_MAGIC))
        out.append('  No fault reached the handler since this RAM was last random (a cold power-on leaves random RAM')
        out.append('  here), or the mark was being written when the power went. Believe none of the other words.')
        return out, False
    out.append('VALID MARK (magic and complement both match)')
    out.append('  count          %d   (faults since the mark was last invalid)' % w[2])
    if before is not None:
        if before[0] == MAGIC and before[1] == NOT_MAGIC:
            new = w[2] - before[2]
            out.append('  since --before %d new fault(s) (count %d before)%s' % (
                new, before[2], '' if new > 0 else '   *** NO NEW FAULT: this is the old mark ***'))
        else:
            out.append('  since --before the mark before was not valid: this one was written after it')
    out.append('  IPSR           %d = %s' % (w[3], exc_name(w[3])))
    if w[4] == 0 and w[5] == 0:
        out.append('  stacked PC     none (the stack pointer was outside SRAM at the fault)')
    else:
        out.append('  stacked PC     0x%08X   (look it up in the image\'s .map / with addr2line)' % w[4])
        out.append('  stacked xPSR   0x%08X   (exception active then: %d)' % (w[5], w[5] & 0x3F))
    out.append('  PORT0.IN before the release  0x%08X: %s' % (w[6], pins(w[6])))
    out.append('  PORT0.IN ~20 us after it     0x%08X: %s' % (w[7], pins(w[7])))
    return out, True


def selftest():
    bad = []
    good = [MAGIC, NOT_MAGIC, 2, 3, 0x10002345, 0x01000003, 0x205, 0x1000]
    lines, ok = decode(good)
    if not ok or 'HardFault' not in '\n'.join(lines) or 'P0.0 U high 1' not in lines[-2] or 'P0.8 W high 0' not in lines[-1]:
        bad.append('a valid mark')
    for name, w in (('zeros', [0] * 8), ('magic only', [MAGIC, 0] + good[2:]), ('complement only', [0, NOT_MAGIC] + good[2:]),
                    ('magic twice', [MAGIC, MAGIC] + good[2:])):
        lines, ok = decode(w)
        if ok or 'Believe none' not in '\n'.join(lines):
            bad.append(name)
    lines, ok = decode(good, before=good)
    if 'NO NEW FAULT' not in '\n'.join(lines):
        bad.append('the same count before and after')
    lines, ok = decode(good, before=[MAGIC, NOT_MAGIC, 1] + good[3:])
    if '1 new fault' not in '\n'.join(lines):
        bad.append('count +1')
    text = '20003FDC = %s\n20003FEC = %s\n' % (' '.join('%08X' % x for x in good[:4]), ' '.join('%08X' % x for x in good[4:]))
    if parse(text) != good or parse(text.encode()) != good:
        bad.append('the mem32 text')
    if parse(b''.join(x.to_bytes(4, 'little') for x in good)) != good:
        bad.append('the savebin bytes')
    if decode([0, 0, 0, 41, 0, 0, 0, 0])[0][0] and exc_name(41) != 'interrupt 25 (CCU80_0)':
        bad.append('the IRQ names')
    print('fault_mark --test: %s' % ('ALL OK' if not bad else 'FAIL: ' + ', '.join(bad)))
    return 1 if bad else 0


def main(argv):
    if '--test' in argv:
        return selftest()
    if '--jlink' in argv:
        sys.stdout.write(JLINK)
        return 0
    if len(argv) < 2:
        sys.exit(__doc__)
    src = argv[1]
    data = sys.stdin.buffer.read() if src == '-' else open(src, 'rb').read()
    before = None
    if '--before' in argv:
        before = parse(open(argv[argv.index('--before') + 1], 'rb').read())
    lines, ok = decode(parse(data), before)
    print('\n'.join(lines))
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main(sys.argv))
