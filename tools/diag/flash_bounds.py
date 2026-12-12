#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""flash_bounds.py - the flash bounds of a built image, printed after every build (the top Makefile's POSTBUILD; M37
delta review E2). Plain Python: reads the ELF itself.

    python3 flash_bounds.py IMAGE.elf [VARIANT]      exit 0 = within the real bounds, 1 = not (the build fails, and the
                                                     image's .hex / .bin / .elf are renamed to *.FAILED: a red build
                                                     leaves no file to flash by name; M37 review F3)
    python3 flash_bounds.py --self-test              synthetic images (make test)

THE BOUNDS
- 0x1000BC00, REAL (fails): the end of the linker's FLASH region (linker.ld ORIGIN 0x10001000 + LENGTH 0xAC00, read
  from linker.ld here). Above it are the reg images' trip and regulator pages (diag_store.h DIAG_LOW_BASE), then the
  diagnostics region. The linker refuses an image past it already; this prints the bytes left.
- the identity inside 0x10008600 ... 0x1000AA00, REAL (fails): the hub's pitstop.sh reads `savebin ident.bin
  0x10008600 0x2400` (~/tzdz8test/new-controller-2026-12-03/live/pitstop.sh, 2026-12-06) to tell which build is on the
  bike. An identity string outside that window is not found by it.
- 0x1000C000 ... 0x1000C8FF, REAL (fails), the recorder's image alone: linker.ld's TQCODE region (read from linker.ld
  here), the torque recorder's cold code (tq_rec.c TQREC_CODE). A load segment inside it is checked against its end,
  not against 0x1000BC00; one that starts in it and runs past it fails. The recorder's area follows at 0x1000CE00 (549; 0x1000C900 up to 545).
- 0x1000B000, NOT A LIMIT (printed only): the start of the 4 KB block that also holds the saved pages. It would matter
  only for a flasher that erases 4 KB sectors; the hub's J-Link log of 2026-12-03 shows erase units of 1 KB or less,
  and the saved pages are read out before every flash anyway (diag_store.h, linker.ld comment).
"""
import os
import re
import struct
import sys
import tempfile
import io
import contextlib

HERE = os.path.dirname(os.path.abspath(__file__))
LINKER = os.path.join(HERE, '..', '..', 'bsps', 'TARGET_tsdz8_for_GPIO_TEST', 'TOOLCHAIN_GCC_ARM', 'linker.ld')
TOP_MAKEFILE = os.path.join(HERE, '..', '..', 'Makefile')
# M37 review F2: the hook that runs this after every build (the self-test fails without it)
HOOK = re.compile(r'^POSTBUILD=python3 tools/diag/flash_bounds\.py build/\$\(TARGET\)/\$\(CONFIG\)/\$\(APPNAME\)\.elf \$\(VARIANT\)\s*$', re.M)
IDENT_LO, IDENT_HI = 0x10008600, 0x10008600 + 0x2400     # pitstop.sh's identity read
SECTOR_4K = 0x1000B000
SRAM = 0x20000000


def linker_end(path=LINKER):
    m = re.search(r'FLASH\(RX\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+)\s*,\s*LENGTH\s*=\s*(0x[0-9A-Fa-f]+)', open(path).read())
    if not m:
        raise SystemExit('flash_bounds: ERROR - the FLASH region was not found in %s' % path)
    return int(m.group(1), 16) + int(m.group(2), 16)


def tqcode_region(path=LINKER):
    """(start, end) of linker.ld's TQCODE region (M48), or None"""
    m = re.search(r'TQCODE\(RX\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+)\s*,\s*LENGTH\s*=\s*(0x[0-9A-Fa-f]+)', open(path).read())
    return (int(m.group(1), 16), int(m.group(1), 16) + int(m.group(2), 16)) if m else None


def read_elf(path, tq=None):
    """(the end of the flash image: the highest load address + file size of a PT_LOAD below SRAM, (ident start, size),
    the end of the load segments that start in the TQCODE region tq (None: none))"""
    b = open(path, 'rb').read()
    if b[:4] != b'\x7fELF' or b[4] != 1 or b[5] != 1:
        raise SystemExit('flash_bounds: ERROR - %s is not a 32-bit little-endian ELF' % path)
    (e_phoff, e_shoff) = struct.unpack_from('<II', b, 28)
    (e_phentsize, e_phnum, e_shentsize, e_shnum) = struct.unpack_from('<HHHH', b, 42)
    end, tq_end = 0, None
    for i in range(e_phnum):
        p_type, p_off, p_vaddr, p_paddr, p_filesz = struct.unpack_from('<IIIII', b, e_phoff + i * e_phentsize)
        if p_type == 1 and p_filesz and p_paddr < SRAM:
            if tq and tq[0] <= p_paddr < tq[1]:
                tq_end = max(tq_end or 0, p_paddr + p_filesz)
            else:
                end = max(end, p_paddr + p_filesz)
    ident = None
    secs = [struct.unpack_from('<IIIIIIIIII', b, e_shoff + i * e_shentsize) for i in range(e_shnum)]
    for s in secs:
        if s[1] != 2:                                   # SHT_SYMTAB
            continue
        strtab = secs[s[6]]
        for k in range(s[5] // 16):
            st_name, st_value, st_size = struct.unpack_from('<III', b, s[4] + 16 * k)
            n0 = strtab[4] + st_name
            name = b[n0:b.index(b'\0', n0)]
            if name == b'diag_ident':
                ident = (st_value, st_size)
    return end, ident, tq_end


def check(path, variant, lend, tq=None):
    end, ident, tq_end = read_elf(path, tq)
    bad = []
    left = lend - end
    line = 'flash_bounds %s: image ends 0x%08X, %d B below 0x%08X (the linker\'s limit)' % (variant, end, left, lend)
    if left < 0:
        bad.append('the image ends %d B past the linker\'s limit 0x%08X' % (-left, lend))
    if ident is None:
        bad.append('no diag_ident symbol: pitstop cannot tell the build')
    else:
        a, n = ident
        line += '; identity 0x%08X ... 0x%08X, %d B inside pitstop\'s read (to 0x%08X)' % (a, a + n, IDENT_HI - (a + n), IDENT_HI)
        if a < IDENT_LO or a + n > IDENT_HI:
            bad.append('the identity 0x%08X ... 0x%08X is outside pitstop\'s read 0x%08X ... 0x%08X' % (a, a + n, IDENT_LO, IDENT_HI))
    s = SECTOR_4K - end
    line += '; %d B %s 0x%08X (not a limit: the saved pages\' 4 KB block)' % (abs(s), 'below' if s >= 0 else 'past', SECTOR_4K)
    if tq_end is not None:
        line += '; code pages 0x%08X ... 0x%08X, %d B below 0x%08X (TQCODE\'s end)' % (tq[0], tq_end, tq[1] - tq_end, tq[1])
        if tq_end > tq[1]:
            bad.append('the code pages end %d B past TQCODE\'s end 0x%08X' % (tq_end - tq[1], tq[1]))
    print(line)
    for e in bad:
        print('flash_bounds %s: ERROR - %s' % (variant, e))
    return 1 if bad else 0


def quarantine(path):
    """M37 review F3: the outputs of a build that failed a bound are renamed to *.FAILED"""
    stem = os.path.splitext(path)[0]
    for ext in ('.hex', '.bin', '.elf'):
        p = stem + ext
        if os.path.isfile(p):
            os.replace(p, p + '.FAILED')
            print('flash_bounds: %s renamed to %s.FAILED (not to be flashed)' % (os.path.basename(p), os.path.basename(p)))


def run(path, variant, lend, tq=None):
    rc = check(path, variant, lend, tq)
    if rc:
        quarantine(path)
    return rc


def elf_bytes(load_end, ident, seg2=None):
    """a minimal ELF32: one PT_LOAD at 0x10001000 up to load_end (and seg2 = (start, end): a second one), a symtab with
    diag_ident at ident (or none)"""
    nph = 2 if seg2 else 1
    strtab = b'\0diag_ident\0' if ident else b'\0'
    shstr = b'\0.symtab\0.strtab\0.shstrtab\0'
    sym = b'\0' * 16 + (struct.pack('<IIIBBH', 1, ident[0], ident[1], 0x11, 0, 1) if ident else b'')
    ph_off = 52
    data_off = ph_off + 32 * nph
    sym_off = data_off
    str_off = sym_off + len(sym)
    shs_off = str_off + len(strtab)
    sh_off = (shs_off + len(shstr) + 3) & ~3
    hdr = b'\x7fELF\x01\x01\x01' + b'\0' * 9 + struct.pack('<HHIIIIIHHHHHH', 2, 40, 1, 0x10001000, ph_off, sh_off, 0, 52, 32,
                                                            nph, 40, 4, 3)
    ph = struct.pack('<IIIIIIII', 1, 0, 0x10001000, 0x10001000, load_end - 0x10001000, load_end - 0x10001000, 5, 4)
    if seg2:
        ph += struct.pack('<IIIIIIII', 1, 0, seg2[0], seg2[0], seg2[1] - seg2[0], seg2[1] - seg2[0], 5, 4)
    body = hdr + ph + sym + strtab + shstr
    body += b'\0' * (sh_off - len(body))
    sh = b'\0' * 40
    sh += struct.pack('<IIIIIIIIII', 1, 2, 0, 0, sym_off, len(sym), 2, 1, 4, 16)
    sh += struct.pack('<IIIIIIIIII', 9, 3, 0, 0, str_off, len(strtab), 0, 0, 1, 0)
    sh += struct.pack('<IIIIIIIIII', 17, 3, 0, 0, shs_off, len(shstr), 0, 0, 1, 0)
    return body + sh


def self_test():
    lend = linker_end()
    fails = 0
    if not HOOK.search(open(TOP_MAKEFILE).read()):
        print('flash_bounds self-test: FAIL - the top Makefile has no POSTBUILD line running flash_bounds.py on the image')
        fails += 1
    if lend != 0x1000BC00:
        print('flash_bounds self-test: FAIL - linker.ld\'s FLASH ends 0x%08X, not 0x1000BC00 (diag_store.h DIAG_LOW_BASE)' % lend)
        fails += 1
    tq = tqcode_region()
    if tq != (0x1000C000, 0x1000CE00):
        print('flash_bounds self-test: FAIL - linker.ld\'s TQCODE is %s, not 0x1000C000 ... 0x1000CDFF (rec_store.h; 549: 14 pages)' % (tq,))
        fails += 1
    cases = [  # (load end, ident, exit, text)
        (0x1000AFE4, (0x10009D78, 0x154), 0, '28 B below 0x1000B000'),
        (0x1000B484, (0x1000A19C, 0x120), 0, '1156 B past 0x1000B000'),        # the stand-only math image: allowed
        (0x1000BC00, (0x1000A000, 0x100), 0, '0 B below 0x1000BC00'),
        (0x1000BC01, (0x1000A000, 0x100), 1, 'ERROR - the image ends 1 B past the linker\'s limit'),
        (0x1000A000, (0x10009F00, 0x2B01), 1, 'is outside pitstop\'s read'),
        (0x1000A000, (0x10008500, 0x10), 1, 'is outside pitstop\'s read'),
        (0x1000A000, None, 1, 'no diag_ident symbol'),
        # M48: 465's code pages
        (0x1000BA00, (0x1000A000, 0x100), 0, 'code pages 0x1000C000 ... 0x1000CD88, 120 B below 0x1000CE00', (0x1000C000, 0x1000CD88)),
        (0x1000BA00, (0x1000A000, 0x100), 0, '0 B below 0x1000CE00', (0x1000C000, 0x1000CE00)),
        (0x1000BA00, (0x1000A000, 0x100), 1, 'the code pages end 1 B past TQCODE\'s end', (0x1000C000, 0x1000CE01)),
        (0x1000BA00, (0x1000A000, 0x100), 1, 'ERROR - the image ends 528 B past the linker\'s limit', (0x1000BE00, 0x1000BE00 + 0x10)),
    ]
    with tempfile.TemporaryDirectory(prefix='flash_bounds.') as d:
        for c in cases:
            end, ident, want, text = c[:4]
            p = os.path.join(d, 't.elf')
            open(p, 'wb').write(elf_bytes(end, ident, c[4] if len(c) > 4 else None))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = check(p, 'test', lend, tq)
            if rc != want or text not in out.getvalue():
                print('flash_bounds self-test: FAIL - end 0x%08X ident %s: exit %d (want %d)\n%s' % (end, ident, rc, want, out.getvalue()))
                fails += 1
        # F3: a failing image's outputs are renamed, a passing one's are left
        for end, want in ((0x1000BC01, 1), (0x1000A000, 0)):
            stem = os.path.join(d, 'img%d' % want)
            open(stem + '.elf', 'wb').write(elf_bytes(end, (0x1000A000 - 0x200, 0x100)))
            open(stem + '.hex', 'w').write(':00000001FF\n')
            with contextlib.redirect_stdout(io.StringIO()):
                rc = run(stem + '.elf', 'test', lend)
            gone = all(not os.path.exists(stem + e) and os.path.isfile(stem + e + '.FAILED') for e in ('.elf', '.hex'))
            kept = all(os.path.isfile(stem + e) and not os.path.exists(stem + e + '.FAILED') for e in ('.elf', '.hex'))
            if rc != want or not (gone if want else kept):
                print('flash_bounds self-test: FAIL - F3: end 0x%08X exit %d, outputs %s' % (end, rc, 'renamed' if gone else 'kept' if kept else 'mixed'))
                fails += 1
    print('flash_bounds self-test (M37 delta review E2, review F2 / F3): %s' % ('ALL OK' if not fails else '%d FAILED' % fails))
    return 1 if fails else 0


def main(argv):
    if len(argv) == 2 and argv[1] == '--self-test':
        return self_test()
    if len(argv) not in (2, 3):
        print(__doc__)
        return 2
    return run(argv[1], argv[2] if len(argv) == 3 else os.path.basename(argv[1]), linker_end(), tqcode_region())


if __name__ == '__main__':
    sys.exit(main(sys.argv))
