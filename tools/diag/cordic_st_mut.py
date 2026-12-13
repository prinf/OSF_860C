#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""cordic_st_mut.py - 569: the mutants of the CORDIC's boot self-test (z_cordic_st.c, cordic_st.h, main.c's call), with
rail_latch_mut.py's runner: each is built as the loop image (reg-rel-tqrec-m44-loop) and cordic_st_test.py must FAIL on it;
the unmutated copy runs first and must pass.

usage: MTB_SHARED=... cordic_st_mut.py
"""
import os
import sys
sys.dont_write_bytecode = True

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rail_latch_mut  # noqa: E402

C, H = 'z_cordic_st.c', 'cordic_st.h'
DZ = '            int32_t dz = v->angle ? (int32_t) (rz - ((uint32_t) v->z << 8)) >> 8 : 0;   // the angle\'s difference, wrapped in S23'
JUDGE = '            if ((dl < -CST_TOL) || (dl > CST_TOL) || (dz < -CST_TOL) || (dz > CST_TOL)) bad |= 1u << i;'
MUTANTS = [
    ('not-called', 'main.c', '    cordic_selftest();  // 569', '    (void) 0;  // 569'),
    ('rotation-not-vectoring', H, '#define CST_CON         0x62u', '#define CST_CON         0x6Au'),
    ('mps-1', H, '#define CST_CON         0x62u', '#define CST_CON         0x22u'),
    ('nd-4', H, '#define CST_ND          3 ', '#define CST_ND          4 '),     # (the tolerance 5)
    ('nd-2', H, '#define CST_ND          3 ', '#define CST_ND          2 '),     # (the tolerance 3)
    ('judges-all', H, '#define CST_JUDGED      600u', '#define CST_JUDGED      0u'),
    ('judges-from-628', H, '#define CST_JUDGED      600u', '#define CST_JUDGED      628u'),
    ('wait-unbounded', C, '(n < CST_TURNS)', '(1)'),
    ('wait-of-1', H, '#define CST_TURNS       64u', '#define CST_TURNS       1u'),
    ('angle-not-wrapped', C, DZ, '            int32_t dz = v->angle ? ((int32_t) rz >> 8) - v->z : 0;'),
    ('x0-angle-judged', C, DZ, DZ.replace('v->angle ?', '1 ?')),
    ('no-angle-judged', C, DZ, DZ.replace('v->angle ?', '0 ?')),
    ('tol-without-truncation', H, '#define CST_TOL         (CST_ND + 1)', '#define CST_TOL         (CST_ND)'),
    ('table-x0-flag', C, '    {      0,  20000, 16468, 0,   4194304 },', '    {      0,  20000, 16468, 1,   4194304 },'),
    ('length-not-judged', C, JUDGE, JUDGE.replace('(dl < -CST_TOL) || (dl > CST_TOL) || ', '')),
    ('angle-not-judged', C, JUDGE, JUDGE.replace(' || (dz < -CST_TOL) || (dz > CST_TOL)', '')),
    ('angle-one-side', C, JUDGE, JUDGE.replace('(dz < -CST_TOL) || ', '')),
    ('wrong-bit', C, JUDGE, JUDGE.replace('bad |= 1u << i;', 'bad |= 1u << (i + 1u);')),
    ('status-not-zeroed-first', C, '    cordic_st.status = 0u;              // "not run" until the end\n', ''),
    ('timeout-results-kept', C, '            cordic_st.r[i][0] = 0u;\n            cordic_st.r[i][1] = 0u;\n', ''),
    ('timeout-not-flagged', C, '            bad |= CST_TIMEOUT | (1u << i);', '            bad |= (1u << i);'),
    ('con-not-restored', C, '    MATH->CON = 0x6Au;', '    (void) 0;'),
    ('turns-not-kept', C, '    cordic_st.turns = (most << 16) | (total & 0xFFFFu);\n', ''),
    ('ran-not-set', C, '    cordic_st.status = CST_RAN | bad;', '    cordic_st.status = bad;'),
    ('table-angle-off', C, '    {  14142,  14142, 16467, 1,   2097152 },', '    {  14142,  14142, 16467, 1,   2097156 },'),
    ('table-length-off', C, '    {  20000,      0, 16468, 1,         0 },', '    {  20000,      0, 16472, 1,         0 },'),
    # the tool's own: the model (a rotation for every start, as before 569; MPS)
    ('model-rotates-always', 'tools/diag/isr_cycles.py', '            if con & 8:                 # ROTVEC 1', '            if True:                    # ROTVEC 1', 'tool'),
    ('model-mps-ignored', 'tools/diag/isr_cycles.py', '    mps = (1, 2, 4, 4)[(con >> 6) & 3]', '    mps = 2', 'tool'),
    # (a 'model-no-wrap' mutant lived at the first run: the register's mask wraps Z, the wrap line was redundant: removed)
]

if __name__ == '__main__':
    sys.exit(rail_latch_mut.main('cordic_st_mut', MUTANTS, ['tools/diag/cordic_st_test.py'], names=('reg-rel-tqrec',), loop=True))
