#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""border_proof.py - image 3 (549) flashed over the recordings of the images before it (the hub's condition 1 of
2026-12-11 22:56): 537 and 545 keep their area at 0x1000C900, 57 pages; 549's is at 0x1000CE00, 52 pages - its area page
is their page 5, its pages 1 ... are their pages 6 ... Both are form 3: their blocks carry 549's own block magic.
What 549's own boot reading (rec_boot, the real image on m0emu) makes of the flash: EMPTY or NOT READY, NEVER one of
their blocks; and EMPTY again once 549's own area page is erased (its mailbox erase, or a probe's).

    python3 -I border_proof.py 549.elf 545.elf FLASH.bin ...    (FLASH: a probe's 64 KB dump from 0x10001000, the bike
                                                                 on 537: the four dumps of 2026-12-11, by md5 below)

Each real dump is read first by 545's own boot (the same area, the same form as 537's): VALID with its blocks, or EMPTY
where the kit erased the area page - the control that the flash holds real recordings. Then the same for 545-shaped
areas built here (boot_walk's builders at 545's base), 545's own boot again the control. exit 1 when a state is not
the one stated here, or 549 ever counts a block.
"""
import hashlib
import os
import sys
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import boot_walk as W               # noqa: E402
import flash_session as S           # noqa: E402
import isr_cycles                   # noqa: E402
import rec_decode as N              # noqa: E402
import tqrec_decode as T            # noqa: E402  (its crc16)

OLD = 0x1000C900                    # 537's and 545's area
NEW = 0x1000CE00                    # 549's
DUMP0 = 0x10001000
NAMES = ('NOT READY', 'EMPTY', 'VALID')
ELF_545 = '1291dd0ec5b1af816ca3e85ed0dee6b1'      # image 2's frozen elf (hex 645e1c6c), beside the hex in the motor's cache
# the bike's flash on 537 (Ivan's dumps, ~/tzdz8test/mini-dumps/<stamp>/flash.bin): md5 -> (the stamp, what it holds)
DUMPS = {'e5e23c5211365d287b45ec7a0bd17432': ('2026-12-11_200651', 'session 35'),
         'b42af32594d810dd932c218f9d230f8b': ('2026-12-11_201718', 'session 36'),
         '8f608630036ccdb680e4ea405ec80550': ('2026-12-11_203640', 'session 37'),
         '7b86ff2a77d1477c402db501469d8688': ('2026-12-11_203648', 'session 37, after the kit\'s empty step')}


def boot(elf, flash, base):
    """(area, blocks, epoch) after the image's own boot reading at its area base; the flash must not change"""
    N.use_area(base)
    try:
        I = isr_cycles.Img(elf)
        I.emu.flash[:] = flash.b
        I.emu.call(I.elf.sym('rec_boot'), I.sp - 64, regs={0: W.SESSION}, limit=20000000)
        assert bytes(I.emu.flash) == bytes(flash.b), 'the boot reading wrote flash'
        a = I.addr('tqrec_a')
        return I.emu.rd(a, 1), I.emu.rd(a + 2, 1), I.emu.rd(a + 6, 2)
    finally:
        N.use_area(NEW)


def kit_empty(elf, flash, still=1):
    """the kit's way to EMPTY (the hub's ruling of 2026-12-12 05:10): 549 flashed, powered on (its boot); the mailbox
    request as hubmon2 writes it (+4 the check value of the area page as flash holds it, +6 answer 0; then +0 the key);
    the main loop's passes (tqrec_erase_poll, the bike still, no Save) until the answer. diag_flash_page is the
    emulator's page operation (c5_fw). -> (the area before, the answer, the page operations, the flash after)"""
    import c5_fw
    R = c5_fw.Run(elf, [])
    e, I = R.e, R.I
    e.flash[:] = flash.b
    R.call('rec_boot', r0=W.SESSION)
    before = I.emu.rd(I.addr('tqrec_a'), 1)
    o = NEW - e.FLASH0
    page = bytes(e.flash[o:o + 256])
    check = T.crc16(page[:128], T.crc16(page[128:]))         # rec_store.h: the page's halves swapped
    m = I.addr('tqrec_mbox')
    e.wr(m + 4, 4, check)                                    # the second word first: the check value, answer 0
    e.wr(m, 4, 0x5EA7A158)                                   # then the key (TQREC_ERASE_KEY)
    ops = 0
    for _ in range(10):
        R.call('tqrec_erase_poll', r0=still, r1=0)
        ops += R.ops
        if e.rd(m + 6, 2): break
    return before, e.rd(m + 6, 2), ops, bytes(e.flash)


def epochs(flash, base, pages):
    """the epochs of every block magic at a page start of that area"""
    o = base - S.F0
    return [int.from_bytes(flash.b[o + p * 256 + 12:o + p * 256 + 14], 'little') for p in range(1, pages)
            if int.from_bytes(flash.b[o + p * 256:o + p * 256 + 4], 'little') == N.BLOCK_MAGIC]


def main(argv):
    if len(argv) < 4:
        print(__doc__)
        return 2
    new, old = argv[1], argv[2]
    if hashlib.md5(open(old, 'rb').read()).hexdigest() != ELF_545:
        print('border_proof: FAIL - %s is not the frozen 545 (elf md5 %s)' % (old, ELF_545))
        return 1
    S.F0 = isr_cycles.Img(new).emu.FLASH0
    assert N.AREAS[OLD] == 57 and N.AREAS[NEW] == 52 and N.AREA_BASE == NEW
    bad, seen = [], set()

    def case(what, elf, flash, want, base):
        got = boot(elf, flash, base)
        ok = got[:2] == want
        if elf == new and got[0] == 1:          # EMPTY: its epoch above every block it could meet
            ep = epochs(flash, NEW, N.AREAS[NEW])
            ok = ok and all(got[2] > e for e in ep)
            note = 'epoch %d (blocks there: %s)' % (got[2], max(ep) if ep else 'none')
        else:
            note = 'epoch %d' % got[2] if got[0] == 2 else ''
        if elf == new and got[1]:
            ok = False
            note += ' - 549 COUNTS A BLOCK'
        print('  %s  %-4s %-78s %-9s %d blocks  %s' % ('ok  ' if ok else 'FAIL', '549' if elf == new else '545', what,
                                                        NAMES[got[0]], got[1], note))
        if not ok: bad.append('%s: %s, not %s' % (what, got, want))

    print('border_proof: %s over %s\'s and 537\'s area (0x%08X, 57 pages; 549: 0x%08X, 52)'
          % (os.path.basename(new), os.path.basename(old), OLD, NEW))
    on = lambda d: S.Flash(new).put(DUMP0, d)
    erase = lambda f, a, n: f.put(a, b'\xff' * n)
    for path in argv[3:]:
        d = open(path, 'rb').read()
        m = hashlib.md5(d).hexdigest()
        if m not in DUMPS or len(d) != 0x10000:
            bad.append('%s: not one of the four dumps (md5 %s)' % (path, m))
            continue
        stamp, what = DUMPS[m]
        seen.add(m)
        o = OLD - DUMP0
        valid = int.from_bytes(d[o:o + 4], 'little') == N.AREA_MAGIC
        nb = len(epochs(on(d), OLD, 57))
        print(' the bike on 537, %s (%s): %d blocks in 537\'s area, its area page %s'
              % (stamp, what, nb, 'valid' if valid else 'erased'))
        case('reads its own kind of area (the control)', old, on(d).load(old), (2, nb) if valid else (1, 0), OLD)
        case('549 flashed over it', new, on(d).load(new), (0, 0), NEW)
        case('... 549\'s area page erased by hand', new, erase(on(d).load(new), NEW, 256), (1, 0), NEW)
        case('... a probe erased the 4 KB sector 0x1000C000 whole', new, erase(on(d), 0x1000C000, 0x1000).load(new), (1, 0), NEW)
        case('... 537\'s whole area erased before the flash', new, erase(on(d), OLD, 57 * 256).load(new), (1, 0), NEW)
        # the kit's sequence: dump on the old image, flash 549, power on (NOT READY), the mailbox erase, power off and on
        f = on(d).load(new)
        was, ans, ops, after = kit_empty(new, f, still=0)
        ok = (was, ans, ops) == (0, 0xE503, 0) and after == bytes(f.b)
        print('  %s  549  the kit\'s erase with the wheel turning: refused %04X, %d page operations, the flash unchanged'
              % ('ok  ' if ok else 'FAIL', ans, ops))
        if not ok: bad.append('%s: the erase not refused as NOT_STILL: %s' % (stamp, (was, hex(ans), ops)))
        was, ans, ops, after = kit_empty(new, f)
        g = S.Flash(new); g.b[:] = after
        changed = [k for k in range(0, len(after), 256) if after[k:k + 256] != bytes(f.b[k:k + 256])]
        ok = (was, ans, ops) == (0, 0xE501, 1) and changed == [NEW - S.F0] and after[NEW - S.F0:NEW - S.F0 + 256] == b'\xff' * 256
        print('  %s  549  the kit\'s erase: NOT READY before, answer %04X, %d page operation, the pages changed: %s'
              % ('ok  ' if ok else 'FAIL', ans, ops, ', '.join('0x%08X' % (S.F0 + k) for k in changed)))
        if not ok: bad.append('%s: the kit\'s erase: %s, pages %s' % (stamp, (was, hex(ans), ops), changed))
        case('... power off and on after the kit\'s erase', new, g, (1, 0), NEW)
    for m in sorted(set(DUMPS) - seen):
        bad.append('the dump %s (%s) not given' % DUMPS[m])

    # 545-shaped areas (boot_walk's builders at 545's base): blocks of these lengths in pages from page 1
    print(' 545-shaped areas at 0x%08X (built here)' % OLD)
    N.use_area(OLD)
    shapes = [('2 blocks in pages 1-4 (549\'s area page erased)', (2, 2), (1, 0)),
              ('1 block, pages 1-5 (549\'s area page: its data; no block magic in 549\'s area)', (5,), (1, 0)),
              ('a block header AS 549\'s area page (blocks in pages 1-4, 5-8): page 0 is not scanned', (4, 4), (1, 0)),
              ('a block header at 549\'s page 1 (blocks in pages 1-5, 6-9)', (5, 4), (0, 0)),
              ('56 one-page blocks', (1,) * 56, (0, 0))]
    areas = [(w, W.image(p, None, W.area_page(5)), len(p), want) for w, p, want in shapes]
    N.use_area(NEW)
    base = lambda img: S.Flash(new).load(old).put(OLD, img)
    for w, img, nb, want in areas:
        case(w + ', on 545', old, base(img), (2, nb), OLD)
        case(w + ', 549 flashed over it', new, base(img).load(new), want, NEW)
    print('border_proof: %s' % ('ALL OK' if not bad else 'FAIL\n  ' + '\n  '.join(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
