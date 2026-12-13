#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""act_read_test.py - act_read.py on RAM dumps the acting image (573) makes itself (m0emu: its own act_boot and act_ms):

  1. a run's records planted in act_rec / act_isr (runs 3, the last end "released" at level 2 step 4, overruns 5, H-3's
     latches 812 / 1517), then one act_ms: act_ms itself writes act_keep; the dump must read them back, act_keep valid
  2. a reset: act_isr / act_rec cleared (start-up's .bss), act_boot run again: act_keep must still be valid, with 1 reset
     met and the same run; then an act_ms in this power-on (no run started) must NOT rewrite it (its ms unchanged)
  3. ISR0's own word: c | ~c << 8 planted for the 60 V check (2): read as "the 60 V check (2)"
  CONTROL: the dump of 2 with one byte of act_keep changed (its overruns) must read "NOT VALID"

    act_read_test.py ACT.elf        exit 1 on any failure
"""
import os
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import act_read                     # noqa: E402
import isr_cycles                   # noqa: E402

RECO = {'runs': (2, 3), 'end_cause': (1, 8), 'end_level': (1, 2), 'end_step': (1, 4)}
ISRO = {'overruns': (4, 5), 'entry_max': (2, 812), 'end_max': (2, 1517)}


def dump(I):
    return bytes(I.emu.ram[:0x4000])


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    K = act_read.offsets()
    I = isr_cycles.Img(argv[1])
    bad = []
    I.emu.call(I.elf.sym('act_boot'), I.sp - 64)
    for f, (n, v) in RECO.items():
        I.w('act_rec', K[f], n, v)
    for f, (n, v) in ISRO.items():
        I.w('act_isr', K[f], n, v)
    I.w('ui32_ms_counter', 0, 4, 4321)
    I.emu.call(I.elf.sym('act_ms'), I.sp - 64, limit=400000)
    l1, ok1 = act_read.read(dump(I), I.elf.syms, K)
    want1 = ['act_keep: valid; written at ms 4321 of its power-on; 0 resets met since',
             "  runs 3 (refused 0); no run on; the last end: released (8) at level 2 step 4"]
    m1 = [w for w in want1 if w not in l1] + ([] if any('entry at most 812 counts, a pass cycle\'s end at most 1517 counts; overruns 5' in x
                                                          for x in l1) else ['the H-3 line'])
    print('act_read_test 1, a run written by act_ms: %s' % ('read back, act_keep valid' if not m1 and ok1 else 'WRONG %s  <- FAIL' % m1))
    for x in l1:
        print('    ' + x)
    bad += m1 + ([] if ok1 else ['1: not valid'])

    # 2: a reset (start-up clears .bss: act_isr, act_rec), then act_boot and an act_ms with no run in this power-on
    for name in ('act_isr', 'act_rec'):
        a, size = I.elf.syms[name][0], I.elf.syms[name][1]
        I.emu.ram[a - 0x20000000:a - 0x20000000 + size] = bytes(size)
    I.emu.call(I.elf.sym('act_boot'), I.sp - 64)
    I.w('ui32_ms_counter', 0, 4, 77)
    I.emu.call(I.elf.sym('act_ms'), I.sp - 64, limit=400000)
    l2, ok2 = act_read.read(dump(I), I.elf.syms, K)
    want2 = ['act_keep: valid; written at ms 4321 of its power-on; 1 resets met since',
             "  runs 3 (refused 0); no run on; the last end: released (8) at level 2 step 4"]
    m2 = [w for w in want2 if w not in l2] + ([] if any(x.startswith('act_rec (this power-on): runs 0 ') for x in l2) else ['act_rec not cleared'])
    print('act_read_test 2, after a reset and an act_ms with no run: %s' % (
        'the last power-on\'s run kept, 1 reset met, not rewritten' if not m2 and ok2 else 'WRONG %s  <- FAIL' % m2))
    for x in l2:
        print('    ' + x)
    bad += m2 + ([] if ok2 else ['2: not valid'])

    # 3: ISR0's own word
    I.w('act_keep', K['keep_cause_k'], 2, 2 | (0xFD << 8))
    l3, _ = act_read.read(dump(I), I.elf.syms, K)
    ok3 = "act_keep: ISR0's first cause of the run (its own word): the 60 V check (2)" in l3
    print('act_read_test 3, ISR0\'s word 0xFD02: %s' % ('the 60 V check (2)' if ok3 else 'WRONG  <- FAIL'))
    bad += [] if ok3 else ['3']

    # CONTROL: one byte of act_keep changed
    d = bytearray(dump(I))
    a = I.elf.syms['act_keep'][0] - 0x20000000 + 8          # overruns (act_keep_t: magic, ms, overruns)
    d[a] ^= 1
    lc, okc = act_read.read(bytes(d), I.elf.syms, K)
    ctl = (not okc) and lc[0].startswith('act_keep: NOT VALID')
    print('act_read_test CONTROL, one byte of act_keep changed: %s' % ('NOT VALID, as it must' if ctl else 'still valid  <- FAIL: the check sees nothing'))
    bad += [] if ctl else ['the control']
    print('act_read_test: %s' % ('ALL OK - act_keep written by act_ms, kept across a reset, ISR0\'s word read alone, a changed byte refused'
                                 if not bad else 'FAIL: %s' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
