#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""c5_run.py - C5's proof on the real diag_store.c (c5_test.c): the save in passes of at most one page (DIAG_SAVE_SLICE 1,
the next-base generation) against the machine before it (0): the same flash, byte for byte, in every case.

    python3 -I c5_run.py REPO [--mutants] [--elf ELF ...]      exit 0 = ALL OK

--elf: one page's checksum (256 B) on each image, in core cycles at zero wait states (m0emu): at most PAGE_CYCLES.
--mutants: diag_store.c mutated, SLICE 1 run again: each must fail a check or differ from SLICE 0's transcript.
"""
import os, subprocess, sys, tempfile, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import m0emu, safe_rm      # noqa: E402  (safe_rm: the one way to remove)

PAGE_CYCLES = 32000     # 1.0 ms; 31,400 measured on 473's twin (2026-12-10): 122 a byte

FLAGS = ['-O2', '-g', '-Wall', '-Wextra', '-Wno-unused-parameter', '-Dmemcmp=c5_memcmp', '-DDIAG_HOST', '-DDIAG_REG_VARIANT=1',
         '-DDIAG_REG_REL=1', '-DTQ_PED_REC=1', '-DDIAG_START_SAFE=1', '-DDIAG_CAP_PHASE_OUT=1']
MUTANTS = [     # (name, old, new): old once in diag_store.c (the last one: in diag_store.h)
    ('pick-two-a-pass', '    if (++diag_part.sub >= n) diag_part.sub = DIAG_PICKED;',
     '    if (++diag_part.sub >= n) diag_part.sub = DIAG_PICKED; else if (diag_part.sub == 1u) diag_pick_pass(sv, addr, n, magic, session, crc_off, len);'),
    ('pick-magic-last', '(rd32(a) == magic) && (diag_slice(0xFFFF, DIAG_FLASH_PTR(a), len) == rd16(a + crc_off))',
     '(diag_slice(0xFFFF, DIAG_FLASH_PTR(a), len) == rd16(a + crc_off))'),
    ('pick-no-crc', '(rd32(a) == magic) && (diag_slice(0xFFFF, DIAG_FLASH_PTR(a), len) == rd16(a + crc_off))', '(rd32(a) == magic)'),
    ('pick-later-session', '    if (s > session) s = 0;\n    if (s == session) { diag_part.best', '    if (s == session) { diag_part.best'),
    ('pick-own-not-taken', 'if (s == session) { diag_part.best = diag_part.sub; diag_part.sub = DIAG_PICKED; return; }', ''),
    ('pick-equal-takes-the-later', 'if (s < diag_part.best_s) {', 'if (s <= diag_part.best_s) {'),
    ('pick-not-started', '    if (diag_part.sub == 0u) { diag_part.best = 0; diag_part.best_s = 0xFFFFFFFFu; }\n', ''),
    ('pick-one-place-short', 'if (++diag_part.sub >= n) diag_part.sub', 'if (++diag_part.sub >= n - 1u) diag_part.sub'),
    ('regp-place-kept', '            sv->regp_place = diag_part.best;', ''),
    ('trip-place-kept', '            sv->trip_place = diag_part.best;', ''),
    ('regp-sub-kept', '            diag_part.sub = 0;\n            sv->regp_place', '            sv->regp_place'),
    # (the trip's own diag_part.sub = 0 is not here: without it a re-seal after a late trip keeps the pick just made, the same one)
    ('seal-crc-restarts', 'diag_slice(o ? sv->crc : 0xFFFFu, (', 'diag_slice(0xFFFFu, ('),
    ('seal-one-page-short', '            if (++diag_part.sub < DIAG_SUM_PAGES) return 0;\n            diag_part.sub = 0;\n            ride->crc',
     '            if (++diag_part.sub < DIAG_SUM_PAGES - 1u) return 0;\n            diag_part.sub = 0;\n            ride->crc'),
    ('seal-sub-kept', '            diag_part.sub = 0;\n            ride->crc = sv->crc;', '            ride->crc = sv->crc;'),
    ('start-sub-kept', '#if DIAG_SAVE_SLICE\n    diag_part.sub = 0;\n#endif\n', ''),
    ('readback-first-page-alone', 'if (!bad && (++diag_part.sub < DIAG_SUM_PAGES)) return 0;', ''),
    ('readback-whole', 'uint32_t bad = memcmp(DIAG_FLASH_PTR(base + o), (const uint8_t *) ride + o, DIAG_PAGE_BYTES)',
     'uint32_t bad = memcmp(DIAG_FLASH_PTR(base), ride, DIAG_RIDE_BYTES)'),
    ('readback-sub-kept', '            diag_part.sub = 0;\n            if (bad) {', '            if (bad) {'),
    ('readback-page-0-thrice', 'memcmp(DIAG_FLASH_PTR(base + o), (const uint8_t *) ride + o, DIAG_PAGE_BYTES)', 'memcmp(DIAG_FLASH_PTR(base), ride, DIAG_PAGE_BYTES)'),
    ('m12-gone', '        if ((step >= 2u * DIAG_SUM_PAGES + 2u) && !still) return diag_save_next(sv);', '       '),
    ('m12-before-the-record', 'if ((step >= 2u * DIAG_SUM_PAGES + 2u) && !still)', 'if ((step >= 2u * DIAG_SUM_PAGES + 1u) && !still)'),
    ('slice-not-cut', '(uint16_t) ((n > DIAG_PAGE_BYTES) ? DIAG_PAGE_BYTES : n)', '(uint16_t) n'),
    ('seal-in-the-pick-pass', '                diag_pick_pass(sv, regp_addr, DIAG_REGP_PLACES, DIAG_REGP_MAGIC, ride->session, DIAG_REGP_CRC_OFFSET, DIAG_REGP_CRC_OFFSET);\n                return 0;',
     '                diag_pick_pass(sv, regp_addr, DIAG_REGP_PLACES, DIAG_REGP_MAGIC, ride->session, DIAG_REGP_CRC_OFFSET, DIAG_REGP_CRC_OFFSET);\n                if (diag_part.sub != DIAG_PICKED) return 0;'),
    ('hold-dropped', 'diag_save_holds_ride(const diag_save_t *sv) { return sv->phase == 1u; }', 'diag_save_holds_ride(const diag_save_t *sv) { return sv->phase == 9u; }'),
]


def build(repo, src, root, name, sl):
    exe = os.path.join(root, name)
    r = subprocess.run(['gcc'] + FLAGS + ['-DDIAG_SAVE_SLICE=%d' % sl, '-I', os.path.dirname(src), '-I', repo, '-I', HERE, '-o', exe, os.path.join(HERE, 'c5_test.c'), src, '-lm'],
                       capture_output=True, text=True)
    if r.returncode: raise SystemExit('c5_run: %s does not build\n%s' % (name, r.stderr[:2000]))
    return exe


def run(exe):
    try:
        r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
    except subprocess.TimeoutExpired:
        return 1, 'timeout'
    return r.returncode, r.stdout


class NoPeripherals:
    def read(self, a, n, emu): return 0
    def write(self, a, n, v, emu): pass


def page_cycles(path):
    elf = m0emu.Elf(path)
    return m0emu.Emu(elf, NoPeripherals()).call(elf.sym('diag_crc'), 0x20003E00, {0: 0xFFFF, 1: 0x10001000, 2: 256}, limit=10 ** 7)


def body(out): return [l for l in out.splitlines() if not l.startswith(('pass', 'c5_test'))]


def main(argv):
    repo = os.path.abspath(argv[1])
    cache = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    os.makedirs(cache, exist_ok=True)
    root = tempfile.mkdtemp(prefix='c5-%s-' % time.strftime('%Y%m%d-%H%M%S'), dir=cache)
    src = os.path.join(repo, 'diag_store.c')
    try:
        (r0, o0), (r1, o1) = run(build(repo, src, root, 't0', 0)), run(build(repo, src, root, 't1', 1))
        b0, b1 = body(o0), body(o1)
        diff = [(x, y) for x, y in zip(b0, b1) if x != y]
        print('\n'.join(l for l in (o0 + o1).splitlines() if l.startswith(('pass worst', 'c5_test', 'FAIL'))))
        if r0 or r1 or diff or len(b0) != len(b1) or not b0:
            print('c5_run: FAIL (exit %d / %d, %d of %d lines differ) %s' % (r0, r1, len(diff), len(b0), diff[:1]))
            return 1
        print('c5_run: the same flash, fields and result in %d saves (%d distinct)' % (len(b0), len(set(l.split(': ', 1)[1] for l in b0))))
        alive = []
        for e in argv[argv.index('--elf') + 1:] if '--elf' in argv else []:
            c = page_cycles(e)
            print('c5_run: %s: one page\'s checksum %d cycles (at most %d)' % (os.path.basename(e), c, PAGE_CYCLES))
            if c > PAGE_CYCLES: alive.append('page-cycles')
        if '--mutants' in argv:
            text = {f: open(os.path.join(repo, f)).read() for f in ('diag_store.c', 'diag_store.h')}
            for i, (name, old, new) in enumerate(MUTANTS):
                n = {f: t.count(old) for f, t in text.items()}
                if sum(n.values()) != 1:
                    print('c5_run: mutant %s: its text is found %d times - the list is stale' % (name, sum(n.values())))
                    return 2
                d = os.path.join(root, 'm%d' % i)
                os.makedirs(d)
                for f, t in text.items(): open(os.path.join(d, f), 'w').write(t.replace(old, new))
                rm, om = run(build(repo, os.path.join(d, 'diag_store.c'), d, 't', 1))
                why = 'a check' if rm else ('the flash differs' if body(om) != b0 else '')
                print('c5_run: mutant %-28s %s' % (name, 'killed (%s)' % why if why else 'ALIVE'))
                if not why: alive.append(name)
            print('c5_run: %d mutants, %d killed' % (len(MUTANTS), len(MUTANTS) - len(alive)))
        print('c5_run: %s' % ('FAIL: ALIVE ' + ' '.join(alive) if alive else 'ALL OK'))
        return 1 if alive else 0
    finally:
        safe_rm.remove_tree(root, cache)


if __name__ == '__main__':
    sys.exit(main(sys.argv))
