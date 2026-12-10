#!/usr/bin/env python3
# hall_shadow_mut.py - M42 part H: text mutations of the image's hall_shadow.h. Each mutated copy is built into the
# harness (hall_cure_harness.c, case 11 and the per-cycle comparison) ahead of the real header; each must fail a check.
import os, re, subprocess, sys
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = open(os.path.join(REPO, 'hall_shadow.h')).read()
MUTS = [
    ('rule 1 inverted',        'if (pat != expected[s->prev_pattern]) {', 'if (pat == expected[s->prev_pattern]) {'),
    ('rule 2 inverted',        '((uint32_t) dt * vel < HALL_SHADOW_K)', '((uint32_t) dt * vel >= HALL_SHADOW_K)'),
    ('rule 2 without valid',   'if (blk_valid && ((uint32_t) dt', 'if (((uint32_t) dt'),
    ('rule 4 inverted',        '(uint32_t) (uint16_t) (now - s->held_ticks) * vel < HALL_SHADOW_K', '(uint32_t) (uint16_t) (now - s->held_ticks) * vel >= HALL_SHADOW_K'),
    ('rule 4 not on tracking', 'if (tracking && ((uint32_t)', 'if (((uint32_t)'),
    ('rule 4 no re-anchor',    '    s->prev_pattern = s->held_pattern;\n    s->prev_ticks = s->held_ticks;\n', ''),
    ('no clear on a repeat',   '    if (pat == s->prev_pattern) {\n        s->hold = 0u;', '    if (pat == s->prev_pattern) {\n'),
    ('no clear on a valid front', '    s->hold = 0u;\n    s->prev_pattern = pat;\n    s->prev_ticks = ticks;\n    return HS_PASS;', '    s->prev_pattern = pat;\n    s->prev_ticks = ticks;\n    return HS_PASS;'),
    ('no re-sync when not tracking', '        hall_shadow_resync(s, pat, ticks);\n        return HS_PASS;', '        return HS_PASS;'),
    ('re-sync ignores the drop', '        if (pat == blk_pattern) {', '        if (0) {'),
    ('no re-sync difference count', '        if (s->resync_diff != 0xFFFFu) s->resync_diff++;', ''),
    ('re-sync difference always', '    if ((blk_pattern != s->prev_pattern) || (blk_ticks != s->prev_ticks)) {', '    {'),
    ('K halved',               '#define HALL_SHADOW_K   2791667u', '#define HALL_SHADOW_K   1395833u'),
    ('tracking at 5',          '((p).hall_transition_count >= 10u)', '((p).hall_transition_count >= 5u)'),
    ('assist ignored',         "&s->cnt[rule][s->assist ? 1u : 0u]", "&s->cnt[rule][0]"),
    ('counter not saturating', '    if (*c != 0xFFFFu) (*c)++;', '    (*c)++; if (!*c) (*c) = 1u;'),
]
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'shmut')
os.makedirs(out, exist_ok=True)
survived = []
for name, a, b in [('CONTROL', SRC, SRC)] + MUTS:          # the control first: nothing mutated, and it must pass
    if SRC.count(a) != 1: sys.exit('mutation %r: anchor found %d times' % (name, SRC.count(a)))
    open(os.path.join(out, 'hall_shadow.h'), 'w').write(SRC.replace(a, b))
    exe = os.path.join(out, 'sim')
    r = subprocess.run(['cc', '-O1', '-I', out, '-I', 'stubs', '-I', REPO, '-o', exe, 'hall_cure_harness.c', '-lm'],
                       capture_output=True, text=True)
    if r.returncode: sys.exit('mutation %r: build failed\n%s' % (name, r.stderr))
    p = subprocess.run([exe], capture_output=True, text=True)
    n = p.stdout.count('    FAIL:')
    if name == 'CONTROL':
        if n or p.returncode or not p.stdout: sys.exit('hall_shadow_mut: the unmutated copy fails: no mutant is run\n' + p.stdout[-2000:])
        print('hall_shadow_mut: CONTROL passes: the unmutated copy', flush=True); continue
    print('%-30s %s' % (name, 'killed (%d failing checks)' % n if n else 'SURVIVED'))
    if not n: survived.append(name)
sys.exit(1 if survived else 0)
