#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""boot_walk.py - the recorder's scan at boot (rec_engine.c rec_boot, rec_store.c rec_store_boot) over a FULL area, in
537's built elf on m0emu. (473's walk and its figures: M48, the git history.)

    python3 -I boot_walk.py REPO [ELF]      ELF: default the newest reg-rel-tqrec-m44 elf

The area (rec_decode.py's: 549 0x1000CE00 ... 0x100101FF, 52 pages, F = 51 free; 0x1000C900 and 57 up to 545; form 3) is
filled in the emulator's flash with blocks made here as rec_decode.py reads them (its constants), and rec_boot is called.
Cases:
  - F one-page blocks (the most headers and crc starts);
  - 2 blocks of 32 and F - 32 pages (the crc over every data byte);
  - as the first, the LAST block's crc broken: it does not count (F - 1 blocks, the append point at page F);
  - as the first, the FIRST block's crc broken: the scan goes on past it (F - 1 blocks, the append point at page F + 1);
  - an erased area page with F stale headers behind it: an empty area, nothing counted;
  - an area page of another form (473's): empty; with blocks of form 3 behind it not ready, nothing counted;
  - a damaged flash (the review of E2, S4): headers that each claim the whole area: no block; no page is read twice.
Asserted: the area state, the blocks counted, the append point and the session's highest index per case; the cycles at
most BOUND. m0emu counts no flash wait states: the real-flash time is an ESTIMATE from the flash accesses counted
(instruction fetches from flash and the area's loads) at 1 ... 3 wait states. The scan runs before the main loop and
before the watchdog's start, so a configuration frame after boot starts the not-ready window after it.
"""
import os
import re
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import isr_cycles                   # noqa: E402
import osftools                     # noqa: E402
import rec_decode as N              # noqa: E402
import tqrec_decode as T            # noqa: E402  (its crc16)

BOUND = 2000000                     # cycles at 32 MHz (62.5 ms)
SESSION = 9                         # the blocks' session, and the boot's
CLOCK = 32e6


def area_page(epoch, form=N.FORM):
    p = bytearray(b'\xff' * N.PAGE)
    struct.pack_into('<IHHB', p, 0, N.AREA_MAGIC, epoch, 537, form)
    struct.pack_into('<H', p, N.AREA_CRC, T.crc16(bytes(p[:N.AREA_CRC])))
    return p


def block(index, epoch, data, bad_crc=False):
    """a STROKES block; the header's fields by name (rec_decode.HDR_NAMES)"""
    f = dict.fromkeys(N.HDR_NAMES, 0)
    f.update(magic=N.BLOCK_MAGIC, form=N.FORM, hdr_len=N.HDR, recipe=1, session=SESSION, index=index, epoch=epoch,
             data_len=len(data), source=2, sig=bytes(16), build=537)
    h = bytearray(struct.pack(N.HDR_FMT, *[f[n] for n in N.HDR_NAMES]))
    c = T.crc16(bytes(data), T.crc16(bytes(h[:N.HDR - 2])))
    struct.pack_into('<H', h, N.HDR - 2, c ^ (1 if bad_crc else 0))
    b = bytes(h) + bytes(data)
    return b + b'\xff' * ((-len(b)) % N.PAGE)


def image(pages, bad, page0):
    """the area: blocks of these lengths in pages, block number `bad` (0: the first) with a wrong crc"""
    img, p = bytearray(b'\xff' * (N.AREA_END - N.AREA_BASE)), 1
    img[0:N.PAGE] = page0
    for k, n in enumerate(pages):
        data = bytes((i * 7 + k) & 0xFF for i in range(n * N.PAGE - N.HDR))
        img[p * N.PAGE:(p + n) * N.PAGE] = block(k + 1, 5, data, k == bad)
        p += n
    return img


def claims(n):
    """a damaged flash: a header of this epoch in each of the first n pages, each claiming every page behind it"""
    img = image((), None, area_page(5))
    for p in range(1, n + 1):
        img[p * N.PAGE:(p + 1) * N.PAGE] = block(p, 5, b'\x55' * ((N.AREA_PAGES - p) * N.PAGE - N.HDR), True)[:N.PAGE]
    return img


F = N.AREA_PAGES - 1                    # the free pages of an empty area (549: 51; 545: 56)
ONES = (1,) * F
NONE = bytes(b'\xff' * N.PAGE)
# (case, the blocks' pages, the broken one, the area page) -> (area state, blocks, append point, index); rec_store.h
CASES = (('%d one-page blocks' % F, ONES, None, area_page(5), (2, F, F + 1, F)),
         ('2 blocks, 32 + %d pages' % (F - 32), (32, F - 32), None, area_page(5), (2, 2, F + 1, 2)),
         ('%d one-page, the last crc broken' % F, ONES, F - 1, area_page(5), (2, F - 1, F, F - 1)),
         ('%d one-page, the first crc broken' % F, ONES, 0, area_page(5), (2, F - 1, F + 1, F)),
         ('an erased area page', ONES, None, NONE, (1, 0, 1, 0)),
         ("473's area page, no block", (), None, area_page(5, 1), (1, 0, 1, 0)),
         ("473's area page over %d blocks" % F, ONES, None, area_page(5, 1), (0, 0, 1, 0)),
         ('a damaged flash: 1 header of it all', 1, None, None, (2, 0, 1, 0)),
         ('a damaged flash: %d such headers' % F, F, None, None, (2, 0, 1, 0)))


def watchdog_after(repo):
    """the scan has no watchdog to meet: main.c starts it (once, and nothing else does) after diag_boot()"""
    code = lambda f: re.sub(r'//[^\n]*', '', open(os.path.join(repo, f)).read())
    main_c = code('main.c')
    gen = code('bsps/TARGET_tsdz8_for_GPIO_TEST/config/GeneratedSource/cycfg_peripherals.c')
    return (main_c.count('diag_boot();') == 1 and main_c.count('XMC_WDT_Start();') == 1 and 'XMC_WDT_Start' not in gen
            and main_c.index('diag_boot();') < main_c.index('XMC_WDT_Start();'))


def store(I):
    """(area, the page behind the last block, the blocks, the index) as the image's own boot left them (rec_store.h tqrec_area_t)"""
    a, e = I.addr('tqrec_a'), 1
    at = I.emu.rd(a + 8, 4) | I.emu.rd(a + 12, 4) << 32
    for p in range(1, N.AREA_PAGES):
        if at >> p & 1:
            e = p + (I.emu.rd(N.AREA_BASE + p * N.PAGE + 14, 2) + N.HDR + N.PAGE - 1) // N.PAGE
    return I.emu.rd(a, 1), e, I.emu.rd(a + 2, 1), I.emu.rd(a + 3, 1)


def main(argv):
    elf = argv[2] if len(argv) > 2 else osftools.newest_elf('reg-rel-tqrec-m44')
    if not elf:
        print('boot_walk: no 545 elf in %s (build it first)' % osftools.rel_dir())
        return 1
    print('boot_walk: rec_boot in %s on m0emu' % os.path.basename(elf))
    bad, worst = [], 0
    if not watchdog_after(os.path.abspath(argv[1])): bad.append('the watchdog is not started once, in main.c, after diag_boot()')
    for name, pages, broken, page0, want in CASES:
        I = isr_cycles.Img(elf)
        img = claims(pages) if isinstance(pages, int) else image(pages, broken, page0)
        o = N.AREA_BASE - I.emu.FLASH0
        I.emu.flash[o:o + len(img)] = img
        loads = [0]
        rd0 = I.emu.rd

        def rd(a, n, rd0=rd0, loads=loads):
            if N.AREA_BASE <= (a & 0xFFFFFFFF) < N.AREA_END:
                loads[0] += 1
            return rd0(a, n)
        I.emu.rd = rd
        f0 = I.emu.flash_instr
        cyc = I.emu.call(I.elf.sym('rec_boot'), I.sp - 64, regs={0: SESSION}, limit=20000000)
        fetch = I.emu.flash_instr - f0                  # instructions fetched from flash (m0emu: pc in flash)
        area, nxt, blocks, index = store(I)
        acc = fetch + loads[0]
        worst = max(worst, cyc)
        got = (area, blocks, nxt, index)
        ok = got == want and cyc <= BOUND
        if not ok:
            bad.append('%s: area / blocks / next / index %s, %d cycles (want %s, at most %d)' % (name, got, cyc, want, BOUND))
        print('  %-34s area %d, %2d blocks, next %2d: %9d cycles = %5.1f ms with no wait state; [est] %5.1f ... %5.1f ms'
              ' at 1 ... 3 wait states (%d flash fetches, %d area loads)%s'
              % (name, area, blocks, nxt, cyc, cyc / CLOCK * 1e3, (cyc + acc) / CLOCK * 1e3,
                 (cyc + 3 * acc) / CLOCK * 1e3, fetch, loads[0], '' if ok else '  WRONG'))
    for b in bad:
        print('FAIL boot_walk: ' + b)
    print('boot_walk: %s' % ('ALL OK (the scan over a full area: at most %d cycles, bound %d)' % (worst, BOUND)
                             if not bad else 'FAIL'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
