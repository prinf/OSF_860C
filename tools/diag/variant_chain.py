#!/usr/bin/env python3
"""M37 review m6: the chain the hub relies on to know what is on the bike.

    VARIANT name (the top Makefile)  ->  diag_variant.h (DIAG_TQ_BOOT, DIAG_KSUM_VARIANT, ...)
    ->  diag.h (DIAG_BUILD_ID, TQ_PED_REC, TQ_KSUM)  ->  diag.c's identity text (diag_ident)
    ->  the boot level the identity names (systick.c TQ_LIM_LEVEL_BOOT_650 / tq_lim.h TQ_LIM_LEVEL_MAX)
    ->  diag_store.h's own copies of TQ_PED_REC / TQ_KSUM (diag_store.c does not include diag.h) and the trip page form
        (and its checksummed length) each image writes; with both switches forced on, diag_store.h must not compile

For every variant the Makefile knows, this runs the Makefile's own variant block (copied out of the top Makefile, so a
change there is tested as written) in a scratch folder, compiles diag.h and diag.c's identity block on the host against
the diag_variant.h it wrote, and compares what comes out with the pinned table below. The repo's own diag_variant.h is
not touched (diag.h is copied next to the scratch one, so its #include "diag_variant.h" finds that one).

Usage: variant_chain.py <repo>      prints "variant_chain (M37 review m6): ALL OK" or exits 1
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

L2_TEXT = ' l2_record=RECORDING(raw ring 2x384 around the worst current jump, floor 150; rate histogram; capture slots 0/1)'
M43_TEXT = ' fault_off=M43(any fault: the six gate pins released, mark at 0x20003FDC; reset on lockup)'
FV_TEXT = (' fixed_vector=STAND ONLY(half 1; NO ASSIST: levers and pedals give nothing; arms A D Q K by the hub\'s'
           ' token; trip 400 while armed; cap 37)')
TQREC_TEXT = ' torque_rec=GUIDED(area form 3; catalogue 2)'
SS_TEXT = (' start_safe=M44(each try masked, the flag and the trips re-tested; 10 counted tries, then fatal; zero learning'
           ' with the timers stopped; belt 2 ticks with a main-loop pass, fatal at the enable after the 3rd)')
TEMP_TEXT = ' temperature_limit=OUT'
IMAGE1_TEXT = ' effort ramp halls'  # image 1's parts (diag.c)
HOLD_TEXT = ' fv_hold=ISR0(192 cycles = 10 ms without a pass: duty 0, sticky flag until a power-off; the arm ends by abort 15, the session ended; refusal 17)'
L2H_TEXT = ' l2h_record=RECORDING(hall cure rules 1/2/4 would-fire counters; trip page form 0x%02x)'

# variant: (build id, DIAG_TQ_BOOT, TQ_PED_REC, TQ_KSUM, trip page form (0: no torque-law page), its checksummed
#           record bytes, the torque-law / sums text the identity must end with, or None)
TABLE = {
    'ride':              (282, 0, 0, 0, 0x00, 0, None),
    'stand':             (283, 0, 0, 0, 0x00, 0, None),
    'trim':              (284, 0, 0, 0, 0x00, 0, None),
    'reg-hold':          (289, 0, 0, 0, 0x00, 0, None),
    'reg-edge':          (293, 0, 0, 0, 0x00, 0, None),
    'reg-rel-limit-off': (369, 0, 0, 0, 0x32, 71, ' torque_law=mode-0-at-power-on'),
    'reg-rel-limit-rec': (405, 1, 1, 0, 0x36, 103, ' torque_law=mode-1-RECORDING-at-power-on(never acts)'),
    'reg-rel-limit-on':  (373, 2, 0, 0, 0x32, 71, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)'),
    'reg-rel-limit-650': (385, 3, 0, 0, 0x32, 71, ' torque_law=MODE-2-AT-POWER-ON(path 2, LEVEL 650; latch)'),
    'reg-rel-limit-ped': (409, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                   ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                   ' ped_record=RECORDING(form 0x36)'),
    'reg-rel-limit-ped0': (413, 5, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                    ' start3 0, raise off; lever: plain ceiling, level 900; latch)'
                                                    ' ped_record=RECORDING(form 0x36)'),
    'reg-rel-limit-k':   (401, 0, 0, 1, 0x35, 120, ' torque_law=mode-0-at-power-on k_sums=power-on(form 0x35; a Save'
                                                   ' freezes, kept)'),
    'reg-rel-math':      (381, 0, 0, 0, 0x32, 71, ' torque_law=mode-0-at-power-on'),
    # M42: one Makefile variant, two images (L2_BASE): the base's text, then the record's
    'reg-rel-l2-409':    (417, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                   ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                   ' ped_record=RECORDING(form 0x36)' + L2_TEXT),
    'reg-rel-l2-373':    (421, 2, 0, 0, 0x32, 71, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)'
                                                  + L2_TEXT),
    # M42 image 2 (the hub's split, 2026-12-09): the base's text, then the hall cure's counters; the trip page form
    # 0x37 / 0x38 = the base's form plus the 14 counter bytes
    'reg-rel-l2h-409':   (425, 4, 1, 0, 0x37, 117, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                   ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                   ' ped_record=RECORDING(form 0x36)' + L2H_TEXT % 0x37),
    'reg-rel-l2h-373':   (429, 2, 0, 0, 0x38, 85, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)'
                                                  + L2H_TEXT % 0x38),
    # M43 (the hub's rulings 2026-12-09): the base's text, then the fault handler's; FAULT_OFF=1 pinned per id
    'reg-rel-limit-ped-m43': (433, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                       ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                       ' ped_record=RECORDING(form 0x36)' + M43_TEXT),
    'reg-rel-limit-on-m43':  (437, 2, 0, 0, 0x32, 71, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders;'
                                                      ' latch)' + M43_TEXT),
    # the M43 generation's recording images (the hub's ruling 2026-12-09): 417 / 421 / 425 / 429's text, then M43's
    'reg-rel-l2-409-m43':  (441, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                     ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                     ' ped_record=RECORDING(form 0x36)' + L2_TEXT + M43_TEXT),
    'reg-rel-l2-373-m43':  (445, 2, 0, 0, 0x32, 71, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)'
                                                    + L2_TEXT + M43_TEXT),
    'reg-rel-l2h-409-m43': (449, 4, 1, 0, 0x37, 117, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                     ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                     ' ped_record=RECORDING(form 0x36)' + L2H_TEXT % 0x37 + M43_TEXT),
    'reg-rel-l2h-373-m43': (453, 2, 0, 0, 0x38, 85, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders; latch)'
                                                    + L2H_TEXT % 0x38 + M43_TEXT),
    # M46 (the hub's ruling 2026-12-09): 457 = 441's text, then the fixed-vector step's (STAND ONLY)
    'reg-rel-fv-m43':      (457, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                     ' start3 18, raise off; lever: plain ceiling, level 900; latch)'
                                                     ' ped_record=RECORDING(form 0x36)' + L2_TEXT + M43_TEXT + FV_TEXT),
    # M46 on M44 (the hub's ruling (a) of 2026-12-10): 489 = 457 plus M44 + M49 (the latch to 373's law, as 477's text);
    # 493 (the hub's ruling of 2026-12-10, image review F1) = 489 plus ISR0's hold count; 497 (the delta review's D1) =
    # 493 with the expiry never silent (489 / 493 archived, never flashed)
    # next base (OPEN ids, diag.h; the hub's ruling of 2026-12-10): 513 = 497 / 501 = 477 / 505 = 481 / 509 = 485, with
    # image 1 (the hub's ruling of 2026-12-11): 501 / 505 / 509 become 529 / 533 / 537;
    # B1 (the tail section: no text) and B2 ("start value 30" after "latch to 373's law")
    'reg-rel-fv-m44':      (513, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals, cap 500+7erps,'
                                                     ' start3 18, raise off; lever: plain ceiling, level 900; latch to'
                                                     ' 373\'s law, start value 30) ped_record=RECORDING(form 0x36)' + L2_TEXT + M43_TEXT
                                                     + FV_TEXT + SS_TEXT + TEMP_TEXT + HOLD_TEXT),
    # M47 (the hub's ruling 2026-12-09): 461 = 433 with the pedals' law limiting only the excess (TQ_LIM_EXCESS)
    'reg-rel-limit-excess-m43': (461, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals: only the'
                                                          ' excess over demand+60 limited, start 30, cap 500+7erps, raise'
                                                          ' off; lever: plain ceiling, level 900; latch)'
                                                          ' ped_record=RECORDING(form 0x36)' + M43_TEXT),
    # M47 F1 (the review of 461, the hub's ruling 2026-12-09): 469 = 461, the drive never above 373's law (TQ_LIM_EXCESS_373)
    'reg-rel-limit-excess373-m43': (469, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals: only the'
                                                             ' excess over demand+60 limited, never above 373\'s law at'
                                                             ' the level setting, start 30, cap 500+7erps, raise off;'
                                                             ' lever: plain ceiling, level 900; latch)'
                                                             ' ped_record=RECORDING(form 0x36)' + M43_TEXT),
    # M44 + M49 (the hub's dispatch of 2026-12-10): 477 = 469 / 481 = 437, the latch to 373's law and the start path
    'reg-rel-limit-excess373-m44': (529, 4, 1, 0, 0x36, 103, ' torque_law=MODE-3-AT-POWER-ON(Power-mode pedals: only the'
                                                             ' excess over demand+60 limited, never above 373\'s law at'
                                                             ' the level setting, start 30, cap 500+7erps, raise off;'
                                                             ' lever: plain ceiling, level 900; latch to 373\'s law,'
                                                             ' start value 30) ped_record=RECORDING(form 0x36)' + M43_TEXT
                                                             + SS_TEXT + TEMP_TEXT + IMAGE1_TEXT),
    'reg-rel-limit-on-m44':  (533, 2, 0, 0, 0x32, 71, ' torque_law=MODE-2-AT-POWER-ON(path 2, level 900: placeholders;'
                                                      ' latch keeps mode 2)' + M43_TEXT + SS_TEXT + TEMP_TEXT + IMAGE1_TEXT),
    # 485 (the hub's ruling of 2026-12-10): 477 plus 473's recorder, the Save's capture phase out; its law NAMED (REFS)
    # image 2 (branch image3): 537 + the bus record and S (bus_rec.h) + catalogue 3 = 545; 537 stays on branch image1
    # image 3 (branch image4): 545 (frozen on image3 at 2d9762c) + recipe 6 (rec_pwm.c) + A3's other half = 549;
    # after its review (branch image4-post): 549 + M1, L3, L7, dur = the windows, the window state's leads and bus = 553
    'reg-rel-tqrec-m44': (553, 4, 0, 0, 0x32, 71, ' torque_law=AS-529(excess over demand+60, never above 373\'s law;'
                                                   ' latch to 373\'s law, start value 30; start_safe M44) ped_record=NONE' + TQREC_TEXT + M43_TEXT + TEMP_TEXT + IMAGE1_TEXT + ' bus stop'),
}
# M48 (the hub's ruling of 2026-12-09, the main image's room): an image whose identity names its base's torque law as
# "torque_law=AS-<the base's build id>(...)" instead of repeating it. The reference is checked against the build: the
# base's row pins the same boot, sums and (but PED_OFF) pedal record, trip form and record bytes, and the image is stamped with the
# base's DIAG_EXCESS; the checks that read the law's text (RECORDING, the level) read the base's text in its place
REFS = {'reg-rel-tqrec-m44': 'reg-rel-limit-excess373-m44'}
# the hub's room ruling of 2026-12-10: its base's image without the pedal leg's record (trip page form 0x32, not 0x36), said in
# the identity
PED_OFF = ('reg-rel-tqrec-m44',)
PED_TEXT = ' ped_record=RECORDING(form 0x36)'
# M42: the images of one Makefile variant with a make argument: (the Makefile's name, its arguments); DIAG_L2_REC 1
# (reg-rel-l2) or DIAG_L2H 1 (reg-rel-l2h)
MAKE_AS = {'reg-rel-l2-409': ('reg-rel-l2', ['L2_BASE=409']), 'reg-rel-l2-373': ('reg-rel-l2', ['L2_BASE=373']),
           'reg-rel-l2h-409': ('reg-rel-l2h', ['L2_BASE=409']), 'reg-rel-l2h-373': ('reg-rel-l2h', ['L2_BASE=373']),
           'reg-rel-limit-ped-m43': ('reg-rel-limit-ped', ['FAULT_OFF=1']),
           'reg-rel-limit-on-m43': ('reg-rel-limit-on', ['FAULT_OFF=1']),
           'reg-rel-l2-409-m43': ('reg-rel-l2', ['L2_BASE=409', 'FAULT_OFF=1']),
           'reg-rel-l2-373-m43': ('reg-rel-l2', ['L2_BASE=373', 'FAULT_OFF=1']),
           'reg-rel-l2h-409-m43': ('reg-rel-l2h', ['L2_BASE=409', 'FAULT_OFF=1']),
           'reg-rel-l2h-373-m43': ('reg-rel-l2h', ['L2_BASE=373', 'FAULT_OFF=1']),
           'reg-rel-fv-m43': ('reg-rel-fv', ['FAULT_OFF=1']),
           'reg-rel-limit-excess-m43': ('reg-rel-limit-excess', ['FAULT_OFF=1']),
           'reg-rel-limit-excess373-m43': ('reg-rel-limit-excess373', ['FAULT_OFF=1']),
           'reg-rel-limit-excess373-m44': ('reg-rel-limit-excess373', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1']),
           'reg-rel-limit-on-m44': ('reg-rel-limit-on', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1']),
           'reg-rel-tqrec-m44': ('reg-rel-tqrec', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1', 'CAP_PHASE_OUT=1']),
           'reg-rel-fv-m44': ('reg-rel-fv', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1'])}
EXCESS_ON = ('reg-rel-limit-excess', 'reg-rel-tqrec-')      # the images with DIAG_EXCESS 1 or 2 (537 is 529 plus the recorder)
EXCESS_2 = ('reg-rel-limit-excess373-', 'reg-rel-tqrec-')   # DIAG_EXCESS 2: 469, 529 and 537
L2_ON = ('reg-rel-l2-', 'reg-rel-fv-')     # the images with DIAG_L2_REC 1 (457 is 441 plus the fixed-vector step)

CHAIN_C = r'''
#include <stdio.h>
#include "diag.h"
#include "ident.inc"
int main(void)
{
    printf("build=%d\nboot=%d\nped=%d\nksum=%d\nl2=%d\nl2h=%d\nfault_off=%d\nfv=%d\nexcess=%d\ntqrec=%d\nss=%d\nl373=%d\ncap=%d\n",
           (int) DIAG_BUILD_ID, (int) DIAG_TQ_BOOT, (int) TQ_PED_REC, (int) TQ_KSUM, (int) DIAG_L2_REC, (int) DIAG_L2H,
           (int) DIAG_FAULT_OFF, (int) DIAG_FV, (int) DIAG_EXCESS, (int) TQ_WAVE_REC, (int) DIAG_START_SAFE, (int) DIAG_LATCH373,
           (int) DIAG_CAP_PHASE_OUT);
    printf("ident=%s\n", diag_ident);
    return 0;
}
'''

# diag_store.h as diag_store.c sees it: under DIAG_HOST it does not include diag_variant.h itself
STORE_C = r'''
#include <stdio.h>
#include "diag_variant.h"
#include "diag_store.h"
#ifndef DIAG_TRIP_TQ_FORM
#define DIAG_TRIP_TQ_FORM 0u
#define DIAG_TRIP_REC_BYTES 0u
#endif
int main(void)
{
    printf("s_ped=%d\ns_ksum=%d\nform=%u\nrec=%u\n", (int) TQ_PED_REC, (int) TQ_KSUM, (unsigned) DIAG_TRIP_TQ_FORM,
           (unsigned) DIAG_TRIP_REC_BYTES);
    return 0;
}
'''


def fail(msg):
    print('variant_chain: FAIL: ' + msg)
    sys.exit(1)


def main():
    if len(sys.argv) != 2:
        fail('usage: variant_chain.py <repo>')
    repo = os.path.abspath(sys.argv[1])
    mk = open(os.path.join(repo, 'Makefile')).read()
    diag_c = open(os.path.join(repo, 'diag.c')).read()
    systick = open(os.path.join(repo, 'systick.c')).read()
    tq_lim_h = open(os.path.join(repo, 'tq_lim.h')).read()

    # every variant the Makefile maps must be in the table, and no other
    names = re.findall(r'^(?:else )?ifeq \(\$\(VARIANT\),([a-z0-9-]+)\)', mk, re.M)
    pinned = sorted(set(MAKE_AS.get(v, (v,))[0] for v in TABLE))
    if sorted(names) != pinned:
        fail('the Makefile maps %s, the table pins %s' % (sorted(names), pinned))

    # the Makefile's variant block, as written: from 'VARIANT ?=' up to the stamp's use
    m = re.search(r'^VARIANT \?=.*?(?=^ifeq \(\$\(DIAG_VARIANT_STAMP\),\)$)', mk, re.M | re.S)
    if not m:
        fail('the variant block was not found in the top Makefile')
    block = m.group(0) + 'all:\n\t@echo stamp=$(DIAG_VARIANT_STAMP)\n'

    # diag.c's identity block: from DIAG_STR2 to the #endif after the last 'lead_trim=' branch
    m = re.search(r'^#define DIAG_STR2\(x\) #x$.*?lead_trim=present\(mode 0\)";\n#endif\n', diag_c, re.M | re.S)
    if not m:
        fail("diag.c's identity block was not found")
    ident_inc = m.group(0)

    # the boot levels the identity texts name, from the code that sets them
    m650 = re.search(r'^#define TQ_LIM_LEVEL_BOOT_650\s+(\d+)u', systick, re.M)
    mmax = re.search(r'^#define TQ_LIM_LEVEL_MAX\s+(\d+)u', tq_lim_h, re.M)
    mmar = re.search(r'^#define TQ_LIM_EXCESS_MARGIN\s+(\d+)u', tq_lim_h, re.M)
    if not mmar:
        fail('tq_lim.h TQ_LIM_EXCESS_MARGIN was not found')
    margin = int(mmar.group(1))
    if not (m650 and mmax):
        fail('the boot levels were not found (systick.c TQ_LIM_LEVEL_BOOT_650, tq_lim.h TQ_LIM_LEVEL_MAX)')
    boot_level = {2: int(mmax.group(1)), 3: int(m650.group(1)), 4: int(mmax.group(1)), 5: int(mmax.group(1))}
    if not re.search(r'#if DIAG_TQ_BOOT == 3\n\s+tq_lim\.level = TQ_LIM_LEVEL_BOOT_650;.*?#else\n\s+tq_lim\.level = '
                     r'TQ_LIM_LEVEL_MAX;', systick, re.S):
        fail("systick.c's tq_lim_boot no longer sets level 650 for boot 3 and TQ_LIM_LEVEL_MAX otherwise")

    cc = os.environ.get('HOSTCC', 'gcc')
    errors = []
    ids = {}
    stamped = {}
    with tempfile.TemporaryDirectory(prefix='variant_chain.') as d:
        open(os.path.join(d, 'v.mk'), 'w').write(block)
        shutil.copy(os.path.join(repo, 'diag.h'), d)
        shutil.copy(os.path.join(repo, 'diag_store.h'), d)
        open(os.path.join(d, 'ident.inc'), 'w').write(ident_inc)
        open(os.path.join(d, 'chain.c'), 'w').write(CHAIN_C)
        open(os.path.join(d, 'store.c'), 'w').write(STORE_C)
        exe = os.path.join(d, 'chain')
        sexe = os.path.join(d, 'store')
        inc = ['-DDIAG_HOST', '-w', '-I', d, '-I', repo, '-I', os.path.join(repo, 'tools', 'lead_sim', 'stubs')]
        for v in sorted(TABLE):
            mv, margs = MAKE_AS.get(v, (v, []))
            r = subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=' + mv] + margs, cwd=d, capture_output=True, text=True)
            if r.returncode != 0:
                errors.append('%s: make: %s' % (v, (r.stderr or r.stdout).strip()[:200]))
                continue
            r = subprocess.run([cc] + inc + ['-o', exe, os.path.join(d, 'chain.c')], capture_output=True, text=True)
            r2 = subprocess.run([cc] + inc + ['-o', sexe, os.path.join(d, 'store.c')], capture_output=True, text=True)
            if r.returncode != 0 or r2.returncode != 0:
                errors.append('%s: compile: %s' % (v, (r.stderr + r2.stderr).strip()[:300]))
                continue
            out = subprocess.run([exe], capture_output=True, text=True).stdout
            out += subprocess.run([sexe], capture_output=True, text=True).stdout
            got = dict(line.split('=', 1) for line in out.splitlines() if '=' in line)
            build, boot, ped, ksum, form, rec, law = TABLE[v]
            want = {'build': str(build), 'boot': str(boot), 'ped': str(ped), 'ksum': str(ksum),
                    's_ped': str(ped), 's_ksum': str(ksum), 'form': str(form), 'rec': str(rec),
                    'l2': '1' if v.startswith(L2_ON) else '0', 'l2h': '1' if v.startswith('reg-rel-l2h-') else '0',
                    'fault_off': '1' if v.endswith(('-m43', '-m44')) else '0',
                    'ss': '1' if v.endswith('-m44') else '0', 'l373': '1' if v.endswith('-m44') else '0', 'fv': '1' if v.startswith('reg-rel-fv-') else '0',
                    'excess': '2' if v.startswith(EXCESS_2) else ('1' if v.startswith('reg-rel-limit-excess-') else '0'),
                    'tqrec': '1' if v.startswith('reg-rel-tqrec-') else '0',
                    'cap': '1' if v == 'reg-rel-tqrec-m44' else '0'}
            for key, val in want.items():
                if got.get(key) != val:
                    errors.append('%s: %s is %s, pinned %s' % (v, key, got.get(key), val))
            ident = got.get('ident', '')
            stamped[v] = got
            law_text = ident        # the text the law's checks read: a reference replaced by its base's law (REFS)
            ref = re.search(r' torque_law=AS-(\d+)\([^)]*\)', ident)
            if bool(ref) != (v in REFS):
                errors.append('%s: "torque_law=AS-N(...)" in the identity does not follow REFS' % v)
            elif ref:
                base = REFS[v]
                if int(ref.group(1)) != TABLE[base][0]:
                    errors.append('%s: the identity names AS-%s, its base %s is build %d'
                                  % (v, ref.group(1), base, TABLE[base][0]))
                same = [0, 2] if v in PED_OFF else range(5)     # (boot, sums; and the pedal record, form, record bytes)
                if [TABLE[base][1:6][i] for i in same] != [TABLE[v][1:6][i] for i in same]:
                    errors.append('%s: boot / ped / ksum / form / record bytes differ from its base %s' % (v, base))
                law_text = ident.replace(ref.group(0), TABLE[base][6].replace(M43_TEXT, '').replace(PED_TEXT, '' if v in PED_OFF else PED_TEXT))
            if (' ped_record=NONE' in ident) != (v in PED_OFF):
                errors.append('%s: ped_record=NONE in the identity does not follow PED_OFF' % v)
            head = 'OSF860C-DIAG build=%d variant=%s ' % (build, v)
            if not ident.startswith(head):
                errors.append('%s: the identity starts %r, not %r' % (v, ident[:60], head))
            if law is None:
                if 'torque_law=' in ident or 'k_sums=' in ident:
                    errors.append('%s: the identity names a torque law or sums: %r' % (v, ident))
            elif not ident.endswith(law):
                errors.append('%s: the identity ends %r, not %r' % (v, ident[-len(law) - 10:], law))
            if ('k_sums=' in ident) != bool(ksum):
                errors.append('%s: k_sums in the identity does not follow TQ_KSUM' % v)
            if (' l2_record=' in ident) != v.startswith(L2_ON):
                errors.append('%s: l2_record in the identity does not follow DIAG_L2_REC' % v)
            if (' l2h_record=' in ident) != v.startswith('reg-rel-l2h-'):
                errors.append('%s: l2h_record in the identity does not follow DIAG_L2H' % v)
            if (' fixed_vector=STAND ONLY(' in ident) != v.startswith('reg-rel-fv-'):
                errors.append('%s: fixed_vector in the identity does not follow DIAG_FV' % v)
            if (' start_safe=M44(' in law_text) != v.endswith('-m44'):      # 485: through its base's text (REFS)
                errors.append('%s: start_safe in the identity does not follow DIAG_START_SAFE' % v)
            if ('latch to 373' in ident or 'latch keeps mode 2' in ident) != v.endswith('-m44'):
                errors.append('%s: the latch in the identity does not follow DIAG_LATCH373' % v)
            if (TEMP_TEXT in ident) != v.endswith('-m44'):
                errors.append('%s: temperature_limit in the identity does not follow DIAG_TEMP_OUT' % v)
            if (' fault_off=' in ident) != v.endswith(('-m43', '-m44')):
                errors.append('%s: fault_off in the identity does not follow DIAG_FAULT_OFF' % v)
            if ('RECORDING' in re.sub(r' l2h?_record=RECORDING\(.*?\)(?=$| )', '', law_text.replace(L2_TEXT, ''))) != bool(ped):
                errors.append('%s: RECORDING in the identity does not follow TQ_PED_REC' % v)
            # M47: the margin the identity names is tq_lim.h's (TQ_LIM_EXCESS_MARGIN), in 461, 469 and 465 alone (465:
            # in its own, shorter text)
            dm = re.search(r'demand\+(\d+)', ident)
            if bool(dm) != v.startswith(EXCESS_ON):
                errors.append('%s: "demand+N" in the identity does not follow DIAG_EXCESS' % v)
            elif dm and int(dm.group(1)) != margin:
                errors.append('%s: the identity names demand+%s, tq_lim.h sets %d' % (v, dm.group(1), margin))
            if (' torque_rec=' in ident) != v.startswith('reg-rel-tqrec-'):
                errors.append('%s: torque_rec in the identity does not follow TQ_WAVE_REC' % v)
            lv = re.search(r'(?i)level (\d+)', law_text)
            if boot in boot_level:
                if not lv or int(lv.group(1)) != boot_level[boot]:
                    errors.append('%s: boot %d sets level %d, the identity says %s'
                                  % (v, boot, boot_level[boot], lv.group(0) if lv else 'none'))
            elif lv:
                errors.append('%s: boot %d acts at no level, the identity names %s' % (v, boot, lv.group(0)))
            if build in ids:
                errors.append('%s: build id %d is also %s' % (v, build, ids[build]))
            ids[build] = v
            print('  %-18s build %d  boot %d  ped %d  ksum %d  form 0x%02x  %s' % (v, build, boot, ped, ksum, form,
                  'ok' if not [e for e in errors if e.startswith(v + ':')] else 'WRONG'))
        # M48: an image that names its base's law is stamped as its base (DIAG_EXCESS, the boot) - the reference can
        # not drift from the build
        for v, base in sorted(REFS.items()):
            for key in ('excess', 'boot') + (() if v in PED_OFF else ('ped', 'form')):
                if (v in stamped) and (base in stamped) and stamped[v].get(key) != stamped[base].get(key):
                    errors.append('%s: stamped %s=%s, its base %s %s' % (v, key, stamped[v].get(key), base,
                                                                         stamped[base].get(key)))
            if (v not in stamped) or (base not in stamped):
                errors.append('%s: it or its base %s was not built' % (v, base))
        print('  the identities that name their base (%s): %s' % (', '.join('%s AS %s' % (v, b) for v, b in
              sorted(REFS.items())), 'ok' if not [e for e in errors if 'base' in e] else 'WRONG'))
        # the k sums and the pedal leg's record share the trip page's bytes 203...: both on must not compile
        for v in ('reg-rel-limit-k', 'reg-rel-limit-rec'):
            subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=' + v], cwd=d, capture_output=True, text=True)
            r = subprocess.run([cc] + inc + ['-DTQ_PED_REC=1', '-DTQ_KSUM=1', '-o', sexe, os.path.join(d, 'store.c')],
                               capture_output=True, text=True)
            if r.returncode == 0 or 'do not both fit in the trip page' not in r.stderr:
                errors.append('%s: diag_store.h compiles with TQ_PED_REC and TQ_KSUM both on' % v)
        # M43: FAULT_OFF=1 has ids for 409's and 373's variants and their L2 / L2H images only (441 ... 453); any other
        # variant, or a value but 0 / 1, stops make
        for v, arg in [(x, 'FAULT_OFF=1') for x in sorted(set(MAKE_AS.get(t, (t,))[0] for t in TABLE))
                       if x not in ('reg-rel-limit-ped', 'reg-rel-limit-on', 'reg-rel-l2', 'reg-rel-l2h', 'reg-rel-fv',
                                    'reg-rel-limit-excess', 'reg-rel-limit-excess373', 'reg-rel-tqrec')] + [('reg-rel-limit-ped', 'FAULT_OFF=2'),
                      ('reg-rel-fv', 'FAULT_OFF=0'),       # M46: 457 is built on 441 only
                      ('reg-rel-limit-excess', 'FAULT_OFF=0'),      # M47: 461 is built on 433 only
                      ('reg-rel-limit-excess373', 'FAULT_OFF=0'),   # M47 F1: 469 is built on 461 only
                      ('reg-rel-tqrec', 'FAULT_OFF=0')]:            # 537 is built on 529 only
            r = subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=' + v, arg], cwd=d, capture_output=True, text=True)
            if r.returncode == 0 or 'FAULT_OFF' not in r.stderr:
                errors.append('%s %s: make accepts it (or stops for another reason)' % (v, arg))
        # M44 + M49: START_SAFE / LATCH373 together, on FAULT_OFF=1, for 469's and 437's variants only
        for v, args in [('reg-rel-tqrec', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1']),
                        ('reg-rel-limit-ped', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1']),
                        ('reg-rel-limit-excess373', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=0']),
                        ('reg-rel-limit-excess373', ['FAULT_OFF=1', 'START_SAFE=0', 'LATCH373=1']),
                        ('reg-rel-limit-on', ['START_SAFE=1', 'LATCH373=1'])]:
            r = subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=' + v] + args, cwd=d, capture_output=True, text=True)
            if r.returncode == 0 or 'START_SAFE' not in r.stderr:
                errors.append('%s %s: make accepts START_SAFE / LATCH373 there' % (v, ' '.join(args)))
        # 485: CAP_PHASE_OUT=1 only with reg-rel-tqrec START_SAFE=1 LATCH373=1 FAULT_OFF=1, and that build needs it
        for v, args in [('reg-rel-tqrec', ['FAULT_OFF=1', 'CAP_PHASE_OUT=1']),
                        ('reg-rel-limit-excess373', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1', 'CAP_PHASE_OUT=1']),
                        ('reg-rel-limit-on', ['FAULT_OFF=1', 'CAP_PHASE_OUT=1']),
                        ('reg-rel-tqrec', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1', 'CAP_PHASE_OUT=0']),
                        ('reg-rel-tqrec', ['FAULT_OFF=1', 'START_SAFE=1', 'LATCH373=1', 'CAP_PHASE_OUT=2'])]:
            r = subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=' + v] + args, cwd=d, capture_output=True, text=True)
            if r.returncode == 0 or 'CAP_PHASE_OUT' not in r.stderr:
                errors.append('%s %s: make accepts CAP_PHASE_OUT there' % (v, ' '.join(args)))
        # G1-0's review, H1: the closed id 473 (the recorder without START_SAFE) is refused by make, and by diag.h when
        # the make's stamp is got round
        r = subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=reg-rel-tqrec', 'FAULT_OFF=1'], cwd=d, capture_output=True, text=True)
        if r.returncode == 0 or 'closed build 473' not in r.stderr:
            errors.append('reg-rel-tqrec FAULT_OFF=1: make accepts the closed id 473')
        subprocess.run(['make', '-s', '-f', 'v.mk', 'VARIANT=reg-rel-tqrec'] + MAKE_AS['reg-rel-tqrec-m44'][1], cwd=d, capture_output=True, text=True)
        vh = os.path.join(d, 'diag_variant.h')
        txt, n = re.subn(r'(#define DIAG_(?:START_SAFE|LATCH373|CAP_PHASE_OUT) )1', r'\g<1>0', open(vh).read())
        for want, body in ((True, txt), (False, txt.replace('#define TQ_WAVE_REC 1', '#define TQ_WAVE_REC 0'))):    # (the control builds)
            open(vh, 'w').write(body)
            r = subprocess.run([cc] + inc + ['-o', exe, os.path.join(d, 'chain.c')], capture_output=True, text=True)
            if n != 3 or (r.returncode != 0 and 'closed build 473' in r.stderr) != want or (not want and r.returncode):
                errors.append('diag.h: the closed id 473 %s (%d defines, exit %d)' % ('compiles' if want else 'control fails', n, r.returncode))
        print('  the closed id 473 (the recorder without START_SAFE) refused by make and by diag.h: %s'
              % ('ok' if not [e for e in errors if 'closed id 473' in e] else 'WRONG'))
        print('  CAP_PHASE_OUT=1 for 485 alone, and 485 needs it: %s'
              % ('ok' if not [e for e in errors if 'CAP_PHASE_OUT there' in e] else 'WRONG'))
        print('  START_SAFE / LATCH373 refused apart, without FAULT_OFF=1 and on any other variant: %s'
              % ('ok' if not [e for e in errors if 'START_SAFE / LATCH373 there' in e] else 'WRONG'))
        print('  FAULT_OFF=1 refused for every other variant, FAULT_OFF=2 refused: %s'
              % ('ok' if not [e for e in errors if 'make accepts it' in e] else 'WRONG'))
    if errors:
        for e in errors:
            print('  ' + e)
        fail('%d mismatches' % len(errors))
    print('variant_chain (M37 review m6): ALL OK')


if __name__ == '__main__':
    main()
