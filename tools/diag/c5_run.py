#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""c5_run.py - C5's proof on the real diag_store.c (c5_test.c): the save in passes of at most one page (DIAG_SAVE_SLICE 1,
the next-base generation) against the machine before it (0): the same flash, byte for byte, in every case.

    python3 -I c5_run.py REPO [--mutants]      exit 0 = ALL OK

The image's own save, pass by pass: c5_fw.py.
--mutants: diag_store.c mutated, SLICE 1 run again: each must fail a check or differ from SLICE 0's transcript.
"""
import os, subprocess, sys, tempfile, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_rm      # noqa: E402  (safe_rm: the one way to remove)

FLAGS = ['-O2', '-g', '-Wall', '-Wextra', '-Wno-unused-parameter', '-Dmemcmp=c5_memcmp', '-DDIAG_HOST', '-DDIAG_REG_VARIANT=1',
         '-DDIAG_REG_REL=1', '-DTQ_PED_REC=1', '-DDIAG_START_SAFE=1', '-DDIAG_CAP_PHASE_OUT=1']
MUTANTS = [     # (name, old, new): old once in diag_store.c (the last one: in diag_store.h)
    ('pick-two-a-pass', '    if (++sv->sub >= n) sv->sub = DIAG_PICKED;',
     '    if (++sv->sub >= n) sv->sub = DIAG_PICKED; else if (sv->sub == 1u) diag_pick_pass(sv, addr, n, magic, session, crc_off);'),
    ('pick-magic-last', '(rd32(a) == magic) && (((magic', '(((magic'),
    ('pick-no-crc', '== rd16(a + crc_off))) s = rd32', '!= 0x10000u)) s = rd32'),
    ('pick-trip-crc-as-regp', '((magic == DIAG_TRIP_MAGIC) ? diag_slice_trip(fp) : diag_slice(0xFFFF, fp, crc_off))', 'diag_slice(0xFFFF, fp, crc_off)'),
    ('pick-later-session', '    if (s > session) s = 0;\n    if (s == session) { sv->pk_best', '    if (s == session) { sv->pk_best'),
    ('pick-own-not-taken', '    if (s == session) { sv->pk_best = sv->sub; sv->sub = DIAG_PICKED; return; }\n', ''),
    ('pick-equal-takes-the-later', '(s < (sv->pk_old ?', '(s <= (sv->pk_old ?'),
    ('pick-not-started', '(sv->sub == 0u) || (s < (sv->pk_old', '(s < (sv->pk_old'),
    ('pick-old-not-told', 'sv->pk_old = (s != 0u);', 'sv->pk_old = 0;'),
    ('pick-bad-page-session', '(sv->pk_old ? rd32(addr[sv->pk_best] + 4u) : 0u)', 'rd32(addr[sv->pk_best] + 4u)'),
    ('pick-one-place-short', '    if (++sv->sub >= n) sv->sub', '    if (++sv->sub >= n - 1u) sv->sub'),
    ('regp-place-kept', '            sv->regp_place = sv->pk_best;', ''),
    ('trip-place-kept', '            sv->trip_place = sv->pk_best;', ''),
    ('regp-sub-kept', '            sv->sub = 0;\n            sv->regp_place', '            sv->regp_place'),
    # (the trip's own sv->sub = 0 is not here: without it a re-seal after a late trip keeps the pick just made, the same one)
    ('seal-crc-restarts', 'diag_slice(o ? sv->crc : 0xFFFFu, (', 'diag_slice(0xFFFFu, ('),
    ('seal-one-page-short', '            if (++sv->sub < DIAG_SUM_PAGES) return 0;\n            sv->sub = 0;\n            ride->crc',
     '            if (++sv->sub < DIAG_SUM_PAGES - 1u) return 0;\n            sv->sub = 0;\n            ride->crc'),
    ('seal-sub-kept', '            sv->sub = 0;\n            ride->crc = sv->crc;', '            ride->crc = sv->crc;'),
    # (diag_save_start's sub = 0 is not here: since K1 no save ends with sub other than 0; the line stays as the start's own)
    ('readback-first-page-alone', 'if (!bad && (++sv->sub < DIAG_SUM_PAGES)) return 0;', ''),
    ('readback-whole', 'uint32_t bad = memcmp(DIAG_FLASH_PTR(base + o), (const uint8_t *) ride + o, DIAG_PAGE_BYTES)',
     'uint32_t bad = memcmp(DIAG_FLASH_PTR(base), ride, DIAG_RIDE_BYTES)'),
    ('readback-sub-kept', '            sv->sub = 0;\n            if (bad) {', '            if (bad) {'),
    ('readback-page-0-thrice', 'memcmp(DIAG_FLASH_PTR(base + o), (const uint8_t *) ride + o, DIAG_PAGE_BYTES)', 'memcmp(DIAG_FLASH_PTR(base), ride, DIAG_PAGE_BYTES)'),
    ('still-ends-a-seal', '        } else if (step == 2u * DIAG_SUM_PAGES + 2u) {', '        } else if ((step == 2u * DIAG_SUM_PAGES + 2u) && !still) { return diag_save_next(sv);\n        } else if (step == 2u * DIAG_SUM_PAGES + 2u) {'),
    ('still-ends-a-pick', '            if (sv->sub != DIAG_PICKED) {\n                diag_pick_pass(sv, regp_addr', '            if (!still) return diag_save_next(sv);\n            if (sv->sub != DIAG_PICKED) {\n                diag_pick_pass(sv, regp_addr'),
    ('seal-call-not-cut', '(DIAG_RIDE_CRC_OFFSET - o > DIAG_PAGE_BYTES) ? DIAG_PAGE_BYTES : (DIAG_RIDE_CRC_OFFSET - o)', 'DIAG_RIDE_CRC_OFFSET - o'),
    ('seal-in-the-pick-pass', '                diag_pick_pass(sv, regp_addr, DIAG_REGP_PLACES, DIAG_REGP_MAGIC, ride->session, DIAG_REGP_CRC_OFFSET);\n                return 0;',
     '                diag_pick_pass(sv, regp_addr, DIAG_REGP_PLACES, DIAG_REGP_MAGIC, ride->session, DIAG_REGP_CRC_OFFSET);\n                if (sv->sub != DIAG_PICKED) return 0;'),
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
        if '--mutants' in argv:
            print('c5_run: CONTROL passes: the unmutated form, above')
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
