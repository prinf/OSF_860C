#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""boot_walk.py - M48: the recorder's walk at boot (tq_rec.c tqrec_boot) over a FULL area, in 473's built elf on m0emu (465's before it).

    python3 -I boot_walk.py REPO [ELF | 485]      ELF: default the newest Release reg-rel-tqrec-m43 elf (as isr_equal);
                                                  485: the newest Release reg-rel-tqrec-m44 elf (477 plus the recorder)

The area (0x1000C400 ... 0x100101FF) is filled in the emulator's flash with blocks made here as tqrec_decode.py reads
them (its constants and crc), and tqrec_boot is called. Cases:
  - 61 one-page blocks (the most headers and crc starts);
  - 2 blocks of 32 and 29 pages (the crc over every data byte);
  - as the first, the LAST block's crc broken: the walk must stop there (60 blocks, the append point at page 61);
  - an erased area page with 61 stale headers behind it: an empty area, nothing walked.
Asserted: the blocks counted, the append point and the area state per case; the cycles at most BOUND (the measured
worst, 1,936,703 on build 20261209_2059, plus 3 %). m0emu counts no flash wait states: the real-flash time is an
ESTIMATE from the flash accesses counted (instruction fetches from flash and the area's loads) at 1 ... 3 wait states.
The walk runs before the main loop, so a configuration frame after boot starts the not-ready window after it.
"""
import glob
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import isr_cycles                   # noqa: E402
import tqrec_decode as T            # noqa: E402

BOUND = 2000000                     # cycles at 32 MHz (62.5 ms)
CLOCK = 32e6


def area_page(epoch):
    p = bytearray(b'\xff' * T.PAGE)
    struct.pack_into('<IHHB', p, 0, T.AREA_MAGIC, epoch, 473, T.FORM)
    struct.pack_into('<H', p, T.AREA_CRC, T.crc16(bytes(p[:T.AREA_CRC])))
    return p


def block(kind, seq, epoch, data, bad_crc=False):
    h = bytearray(struct.pack(T.HDR_FMT, T.BLOCK_MAGIC, kind, T.FORM << 4, seq, epoch, len(data), 1, 0, 0,
                              len(data) // T.PERIOD, 241, 241, 230, 160, 7, 1, 0))
    c = T.crc16(bytes(data), T.crc16(bytes(h[:30])))
    struct.pack_into('<H', h, 30, c ^ (1 if bad_crc else 0))
    b = bytes(h) + bytes(data)
    return b + b'\xff' * ((-len(b)) % T.PAGE)


def image(case):
    img = bytearray(b'\xff' * (T.AREA_END - T.AREA_BASE))
    if case == 'erased area page':
        for p in range(1, T.AREA_PAGES):
            img[p * T.PAGE:p * T.PAGE + T.HDR] = block(1, p, 3, b'')[:T.HDR]
        return img
    img[0:T.PAGE] = area_page(5)
    p, seq = 1, 1
    while p < T.AREA_PAGES:
        n = min(32, T.AREA_PAGES - p) if case == '2 blocks, 32 + 29 pages' else 1
        data = bytes((i * 7 + seq) & 0xFF for i in range(n * T.PAGE - T.HDR))
        last = p + n == T.AREA_PAGES
        img[p * T.PAGE:(p + n) * T.PAGE] = block(1, seq, 5, data, bad_crc=last and case.startswith('61 one-page, the last'))
        p += n
        seq += 1
    return img


# case -> (area state, blocks, append point); tq_rec.h: TQREC_EMPTY 1, TQREC_VALID 2
CASES = (('61 one-page blocks', 2, 61, 62),
         ('2 blocks, 32 + 29 pages', 2, 2, 62),
         ('61 one-page, the last crc broken', 2, 60, 61),
         ('erased area page', 1, 0, 1))


def main(argv):
    repo = os.path.abspath(argv[1])
    if len(argv) > 2 and argv[2] != '485':
        elf = argv[2]
    else:
        v, b = ('reg-rel-tqrec-m44', 485) if len(argv) > 2 else ('reg-rel-tqrec-m43', 473)
        f = sorted(glob.glob(os.path.join(os.environ.get('OSF_REL') or os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'), 'tsdz8-fw-*_*-%s.elf' % v)))
        if not f:
            print('boot_walk: no %d elf in Release (build it first)' % b)
            return 1
        elf = f[-1]
    print('boot_walk: tqrec_boot in %s on m0emu' % os.path.basename(elf))
    bad, worst = [], 0
    for name, w_area, w_blocks, w_next in CASES:
        I = isr_cycles.Img(elf)
        img = image(name)
        o = T.AREA_BASE - I.emu.FLASH0
        I.emu.flash[o:o + len(img)] = img
        loads = [0]
        rd0 = I.emu.rd

        def rd(a, n, rd0=rd0, loads=loads):
            if T.AREA_BASE <= (a & 0xFFFFFFFF) < T.AREA_END:
                loads[0] += 1
            return rd0(a, n)
        I.emu.rd = rd
        f0 = I.emu.flash_instr
        cyc = I.emu.call(I.elf.sym('tqrec_boot'), I.sp - 64, limit=20000000)
        fetch = I.emu.flash_instr - f0                  # instructions fetched from flash (m0emu: pc in flash)
        a = I.addr('tqrec_a')
        area, nxt, blocks = I.emu.rd(a, 1), I.emu.rd(a + 1, 1), I.emu.rd(a + 2, 1)
        acc = fetch + loads[0]
        worst = max(worst, cyc)
        ok = (area, blocks, nxt) == (w_area, w_blocks, w_next) and cyc <= BOUND
        if not ok:
            bad.append('%s: area %d blocks %d next %d, %d cycles (want %d %d %d, at most %d)'
                       % (name, area, blocks, nxt, cyc, w_area, w_blocks, w_next, BOUND))
        print('  %-34s area %d, %2d blocks, next %2d: %9d cycles = %5.1f ms with no wait state; [est] %5.1f ... %5.1f ms'
              ' at 1 ... 3 wait states (%d flash fetches, %d area loads)%s'
              % (name, area, blocks, nxt, cyc, cyc / CLOCK * 1e3, (cyc + acc) / CLOCK * 1e3,
                 (cyc + 3 * acc) / CLOCK * 1e3, fetch, loads[0], '' if ok else '  WRONG'))
    for b in bad:
        print('FAIL boot_walk: ' + b)
    print('boot_walk: %s' % ('ALL OK (the walk over a full area: at most %d cycles, bound %d)' % (worst, BOUND)
                             if not bad else 'FAIL'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
