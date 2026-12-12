#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""c5_fw.py - C5 on the built images (its review's K2): the image's own save run pass by pass on m0emu, and in every
pass counted: the checksum bytes (calls of crc16), the bytes compared (memcmp's length), the page operations, the cycles
(no flash wait states). No pass holds more than 256 B, a pass with a page operation holds nothing else, and no pass
takes more than PASS_CYCLES.

    python3 -I c5_fw.py ELF ...      exit 0 = ALL OK; an image that cannot be run fails

The ride record's save (diag_boot, diag_save_start, diag_save_run), with every regulator and trip place holding a page
of this magic (so that each pick reads its whole page) and a trip in the log; in the recorder's image also a block Save
(rec_save_start / rec_save_step). diag_flash_page is replaced: the emulator's flash gets the page.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import isr_cycles, tqrec_cost       # noqa: E402

PASS_CYCLES = 48000                 # 1.5 ms at 32 MHz: the worst measured is a block Save's page of data made and summed


def addrs():
    """the regulator's and the trip's places, from diag_store.h on the host"""
    import subprocess, tempfile
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    os.makedirs(base, exist_ok=True)
    import safe_rm
    d = tempfile.mkdtemp(prefix='c5fw-', dir=base)
    try:
        c = os.path.join(d, 'a.c')
        open(c, 'w').write('#include <stdio.h>\n#include "diag_store.h"\nint main(void) { for (unsigned p = 0; p < DIAG_REGP_PLACES; p++) '
                           'printf("%u %u\\n", DIAG_REGP_ADDR(p), DIAG_REGP_MAGIC); for (unsigned p = 0; p < DIAG_TRIP_PLACES; p++) '
                           'printf("%u %u\\n", DIAG_TRIP_ADDR(p), DIAG_TRIP_MAGIC); printf("%u\\n", DIAG_TRIP_COUNT_OFFSET); return 0; }\n')
        subprocess.run(['gcc', '-DDIAG_HOST', '-DDIAG_REG_VARIANT=1', '-DDIAG_REG_REL=1', '-DTQ_PED_REC=1', '-DDIAG_START_SAFE=1', '-DDIAG_CAP_PHASE_OUT=1',
                        '-I', tqrec_cost.REPO, '-I', HERE, '-o', os.path.join(d, 'a'), c], check=True)
        out = subprocess.run([os.path.join(d, 'a')], capture_output=True, text=True, check=True).stdout.split('\n')
    finally:
        safe_rm.remove_tree(d, base)
    rows = [tuple(map(int, l.split())) for l in out if l]
    return [r for r in rows if len(r) == 2], rows[-1][0]


class Run:
    def __init__(self, elf, places):
        self.I = isr_cycles.Img(elf)
        e, sy = self.I.emu, self.I.elf.sym
        self.e, self.sy = e, sy
        self.hook = {sy('diag_flash_page') & ~1: self.page, sy('crc16') & ~1: self.crc, sy('memcmp') & ~1: self.cmp}
        if len(self.hook) != 3: raise SystemExit('c5_fw: %s: its three routines are not three' % elf)
        step = e.step

        def hooked():
            h = self.hook.get(e.r[15])
            if h is None or not h(): step()
        e.step = hooked
        for a, magic in places:
            o = a - e.FLASH0
            e.flash[o:o + 256] = magic.to_bytes(4, 'little') + bytes(252)
        self.bytes = self.ops = 0

    def page(self):
        a, src = self.e.r[0], self.e.r[1]
        self.ops += 1
        o = a - self.e.FLASH0
        self.e.flash[o:o + 256] = bytes(self.e.rd(src + k, 1) for k in range(256)) if src else b'\xff' * 256
        self.e.r[0] = 1
        self.e.r[15] = self.e.r[14] & ~1
        return True

    def crc(self): self.bytes += 1
    def cmp(self): self.bytes += self.e.r[2]

    def call(self, name, **regs):
        self.bytes = self.ops = 0
        c = self.e.call(self.sy(name), self.I.sp - 64, regs={int(k[1]): v for k, v in regs.items()}, limit=20000000)
        return c, self.e.r[0] & 0xFF

    def passes(self, what, one, done):
        rows, now = [], 1000
        for _ in range(200):
            c, r = one(now)
            rows.append((self.bytes, self.ops, c))
            now += 60
            if done(r): break
        else: return ['%s: no end' % what]
        ops, worst, cyc = sum(o for _, o, _ in rows), max(b for b, _, _ in rows), max(c for _, _, c in rows)
        print('  %-18s %2d passes, %2d page operations, at most %3d B and %5d cycles in a pass, the end %02x' % (what, len(rows), ops, worst, cyc, r))
        bad = ['%s pass %d: %d B, %d page operations, %d cycles' % ((what, k) + x) for k, x in enumerate(rows)
               if x[0] > 256 or x[1] > 1 or (x[0] and x[1]) or x[2] > PASS_CYCLES]
        if worst < 200 or not ops: bad.append('%s: the counts do not count (%d B, %d page operations)' % (what, worst, ops))
        return bad, r, ops


def image(elf):
    places, count = addrs()
    print('c5_fw: %s' % os.path.basename(elf))
    R = Run(elf, places)
    syms = R.I.elf.syms
    R.call('diag_boot')
    R.I.w('trip_page_ram', count, 1, 3)
    sv, ride = R.sy('diag_sv'), R.sy('diag_ride')

    def run(now):
        sp = R.I.sp - 64                # the 5th and 6th arguments (hdr, buf) on the stack: 0
        R.e.wr(sp, 4, 0); R.e.wr(sp + 4, 4, 0)
        return R.call('diag_save_run', r0=sv, r1=now, r2=1, r3=ride)
    sp = R.I.sp - 64
    R.e.wr(sp, 4, 0); R.e.wr(sp + 4, 4, 1000)                           # manual, now_ms
    R.call('diag_save_start', r0=sv, r1=1, r2=0, r3=0)
    got = R.passes('the ride record', run, lambda r: r & 0x80)
    if len(got) == 1: return got
    bad, r, ops = got
    want = 9 if 'diag_regp' in syms else 8     # (549, A3's other half: no regulator page; store_test_noregp proves the places)
    if r != 0x81 or ops != want: bad.append('the ride record: ended %02x with %d page operations (want 81, %d)' % (r, ops, want))
    if 'rec_save_step' in syms:
        O = tqrec_cost.offsets()
        n = 20 * 28
        R.call('rec_ring_start', r0=0, r1=0)            # (a Save's window is one the ring began)
        for f in ('tqrec.n', 'tqrec.w'): R.I.w('tqrec', O[f], 2, n)
        R.call('rec_save_hdr', r0=7)
        R.I.w('tqrec_a', O['tqrec_a.hdr.data_len'], 2, n)
        R.call('rec_save_start', r0=1000)
        got = R.passes('a block Save', lambda now: R.call('rec_save_step', r0=now, r1=1), lambda r: r != 0)
        if len(got) == 1: return bad + got
        bad += got[0]
        if got[1] != 1 or got[2] != 4: bad.append('a block Save: ended %d with %d page operations (want 1, 4)' % (got[1], got[2]))
    return bad


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    bad = []
    for elf in argv[1:]: bad += image(elf)
    for b in bad: print('FAIL c5_fw: ' + b)
    print('c5_fw: %s' % ('FAIL' if bad else 'ALL OK'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
