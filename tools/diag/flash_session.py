#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""flash_session.py - the recording area over the flashes of G1's session (E6): what the NEW image's own boot reading makes
of the flash the bike brings, and what 473's makes of it when 473 is flashed back. Both real images on m0emu, each with the
other's flash under it: a flash writes the image's own bytes and, as assumed here, nothing else.

    python3 -I flash_session.py G1.elf 473.elf 473-AREA.bin     (the hub's archived 473 and its copy of a 473 area)

exit 1 when a state is not the one stated here.
"""
import os
import sys
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import boot_walk as W               # noqa: E402
import isr_cycles                   # noqa: E402
import rec_decode as N              # noqa: E402

OLD = 0x1000C400                    # 473's area
NAMES = ('NOT READY', 'EMPTY', 'VALID')


class Flash:
    """the bike's flash: images and areas written over one another"""
    def __init__(self, elf):
        self.b = bytearray(b'\xff' * isr_cycles.Img(elf).emu.FLASHSZ)

    def put(self, a, data):
        o = a - F0
        self.b[o:o + len(data)] = data
        return self

    def load(self, elf):
        for vaddr, paddr, data, _ in isr_cycles.Img(elf).elf.segs:
            if F0 <= paddr < F0 + len(self.b): self.put(paddr, data)
        return self


def boot(elf, flash, fn, args):
    """(area, the append page, the blocks) after the image's own boot reading; the flash must not change"""
    I = isr_cycles.Img(elf)
    I.emu.flash[:] = flash.b
    I.emu.call(I.elf.sym(fn), I.sp - 64, regs=args, limit=20000000)
    assert bytes(I.emu.flash) == bytes(flash.b)
    return W.store(I)[:3] if fn == 'rec_boot' else tuple(I.emu.rd(I.addr('tqrec_a') + k, 1) for k in range(3))


def main(argv):
    global F0
    if len(argv) != 4:
        print(__doc__)
        return 2
    g1, old, area = argv[1], argv[2], open(argv[3], 'rb').read()
    F0 = isr_cycles.Img(g1).emu.FLASH0
    bad = []

    def case(what, elf, flash, want):
        got = boot(elf, flash, 'rec_boot', {0: W.SESSION}) if elf == g1 else boot(elf, flash, 'tqrec_boot', {})
        ok = got == want
        print('  %s  %-82s %-9s %d blocks' % ('ok  ' if ok else 'FAIL', what, NAMES[got[0]], got[2]))
        if not ok: bad.append('%s: %s, not %s' % (what, got, want))

    noise = bytes((i * 151 + (i >> 8) * 7 + 3) & 0xFF for i in range(62 * 256))
    used = W.image((2, 3), None, W.area_page(5))                # G1's area with two blocks, 5 pages
    torn = bytearray(used); torn[100] = 0
    base = lambda: Flash(g1).load(old)
    print('flash_session: %s over %s' % (os.path.basename(g1), os.path.basename(old)))
    case('473, its area erased', g1, base().load(g1), (1, 1, 0))
    case('473, its area full of old data', g1, base().put(OLD, noise).load(g1), (1, 1, 0))
    case('473 with 4 recordings', g1, base().put(OLD, area).load(g1), (1, 1, 0))
    g = lambda a: base().put(OLD, area).load(g1).put(N.AREA_BASE, a)
    case('G1 with two recordings, the same image flashed again', g1, g(used).load(g1), (2, 6, 2))
    case('G1 with two recordings, its area page damaged', g1, g(torn).load(g1), (0, 1, 0))
    case('G1 with no recording, its area page damaged', g1, g(W.image((), None, bytes(torn[:256]))).load(g1), (1, 1, 0))
    sector = bytearray(used); sector[:0x1000D000 - N.AREA_BASE] = b'\xff' * (0x1000D000 - N.AREA_BASE)
    case('the same, if a probe erased the 4 KB of the code pages whole (the area\'s first %d pages)' % ((0x1000D000 - N.AREA_BASE) // 256), g1, g(sector), (1, 1, 0))
    back = lambda a: g(a).load(old)
    case('back on 473 after G1 recorded', old, back(used), (0, 1, 0))
    blank = b'\xff' * 256
    case('... after the kit emptied 473\'s area page', old, back(used).put(OLD, blank), (1, 1, 0))
    # 473 records again (its area page and n pages of block), then G1 a second time. G1's area page is 473's page OLDP
    # (549: 10; 537 / 545: 5)
    oldp = (N.AREA_BASE - OLD) // 256
    rec = lambda n: back(used).put(OLD, area[:256]).put(OLD + 256, b'TQRB' + bytes(n * 256 - 4))
    case('G1 again after 473 recorded %d pages (none of G1\'s)' % (oldp - 1), g1, rec(oldp - 1).load(g1), (2, 6, 2))
    case('G1 again after 473 recorded over G1\'s area page alone', g1, rec(oldp).load(g1), (0, 1, 0))
    case('G1 again after 473 recorded over all of it', g1, rec(61).load(g1), (1, 1, 0))
    for b in bad: print('FAIL flash_session: ' + b)
    print('flash_session: %s' % ('ALL OK' if not bad else 'FAIL'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
