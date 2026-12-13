#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""act_read.py - L2 (573, STAND-ONLY): what a RAM dump (mini's ram.bin, 16 KB of SRAM from 0x20000000) holds of the
acting image's runs, read by 573's elf (its symbols; the layouts from the firmware's compiler, loop_act_hook.h):

  act_keep   what a watchdog or fault reset leaves (NOLOAD; the hub's ruling of 2026-12-13 (ii)(a)): valid when its magic
             and check agree; its resets count says how many resets it has met since it was written; ISR0's first cause
             of the run in its own self-checking word (c | ~c << 8)
  act_isr    ISR0's records of THIS power-on (cleared by every reset): H-3's latches, the overruns, the passes, the stops
  act_rec    SysTick's records of this power-on: the run engine (the run, its end, the refusals), the guards, stage 2

A dump taken after a reset: act_keep holds the last power-on's run until a new run starts; act_isr / act_rec hold this
power-on's (after a reset, nothing). A dump after a power-off: nothing here survives (the saved ride record keeps the
summary: decode.py act_summary).

    act_read.py RAM.bin ACT.elf
"""
import os
import struct
import sys
import tempfile
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m0emu                        # noqa: E402  (the elf's symbols)

RAM_BASE = 0x20000000
KEEP_MAGIC = 0x5045454B
KEEP_FMT = '<7I4H8B4BIHH'           # act_keep_t (loop_act_hook.h), checked against the compiler's offsets below
KEEP_NAMES = ('magic ms overruns sum_fires v60_fires stale vec_err runs refusals entry_max end_max running level step '
              'end_cause end_level end_step guard_kind stage2_by resets isr_cause pad0 pad1 check isr_cause_k pad2').split()
OFF = ['sizeof(act_keep_t)', 'offsetof(act_keep_t, check)', 'offsetof(act_keep_t, isr_cause_k)', 'offsetof(act_keep_t, resets)',
       'offsetof(act_isr_t, cause)', 'offsetof(act_isr_t, entry_max)', 'offsetof(act_isr_t, end_max)',
       'offsetof(act_isr_t, passes)', 'offsetof(act_isr_t, overruns)', 'offsetof(act_isr_t, sum_fires)',
       'offsetof(act_isr_t, v60_fires)', 'offsetof(act_isr_t, stale)', 'offsetof(act_isr_t, vec_err)',
       'offsetof(act_rec_t, st.runs)', 'offsetof(act_rec_t, st.running)', 'offsetof(act_rec_t, st.level)',
       'offsetof(act_rec_t, st.step)', 'offsetof(act_rec_t, st.end_cause)', 'offsetof(act_rec_t, st.end_level)',
       'offsetof(act_rec_t, st.end_step)', 'offsetof(act_rec_t, st.refusals)', 'offsetof(act_rec_t, guard_kind)',
       'offsetof(act_rec_t, stage2_by)', 'offsetof(act_rec_t, vc.res_max_mv)']
KEYS = ('keep_size keep_check keep_cause_k keep_resets cause entry_max end_max passes overruns sum_fires v60_fires stale '
        'vec_err runs running level step end_cause end_level end_step refusals guard_kind stage2_by res_max').split()
END = {1: "done", 2: "the link", 3: "level 0", 4: "bit 5", 5: "walk", 6: "startup", 7: "the level changed", 8: "released",
       9: "the lever", 10: "a guard", 11: "the drive lost", 12: "4 edges", 13: "the speed", 14: "the backstop"}
CAUSE = {0: "none", 1: "the sum check", 2: "the 60 V check", 3: "an overrun"}
GUARD = {0: "none", 1: "at once", 2: "the voltage check"}


def offsets():
    import div_paths
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    with tempfile.TemporaryDirectory(dir=base, prefix='act_read_') as d:
        return dict(zip(KEYS, div_paths.arm_sizeof(d, 'loop_act_hook.h', OFF, ['-DLOOP_HOST'], expr=True)))


def keep_sum(b, check_off):
    """loop_act_hook.c act_keep_sum: over the words before check"""
    c = 0x4B454550
    for i in range(check_off // 4):
        c = (((c ^ struct.unpack_from('<I', b, 4 * i)[0]) * 0x01000193) + i) & 0xFFFFFFFF
    return c


def read(ram, syms, K):
    """the lines a dump's RAM gives, and whether act_keep is valid"""
    def at(name, n):
        a, size = syms[name][0], syms[name][1]
        return ram[a - RAM_BASE:a - RAM_BASE + size], size

    out = []
    kb, ks = at('act_keep', 0)
    if ks != K['keep_size'] or struct.calcsize(KEEP_FMT) != ks or K['keep_check'] != 48 or K['keep_cause_k'] != 52:
        return ['act_read: act_keep is %d B in the elf, %d by the compiler, %d here: STOP' % (ks, K['keep_size'], struct.calcsize(KEEP_FMT))], None
    k = dict(zip(KEEP_NAMES, struct.unpack(KEEP_FMT, kb)))
    ok = k['magic'] == KEEP_MAGIC and k['check'] == keep_sum(kb, K['keep_check'])
    c, nc = k['isr_cause_k'] & 0xFF, k['isr_cause_k'] >> 8
    cause_ok = (c ^ 0xFF) == nc
    if not ok:
        out.append('act_keep: NOT VALID (magic %08x, check %s): no run kept (none since it was last cleared, or a power-off)'
                   % (k['magic'], 'agrees' if k['check'] == keep_sum(kb, K['keep_check']) else 'does not agree'))
    else:
        out.append('act_keep: valid; written at ms %d of its power-on; %d resets met since' % (k['ms'], k['resets']))
        out.append('  runs %d (refused %d); %s; the last end: %s (%d) at level %d step %d' % (
            k['runs'], k['refusals'], 'a run was ON (level %d step %d)' % (k['level'], k['step']) if k['running'] else 'no run on',
            END.get(k['end_cause'], 'cause') if k['end_cause'] else 'none', k['end_cause'], k['end_level'], k['end_step']))
        out.append('  ISR0\'s cause %s (%d) at the write; the guard %s; stage 2 %s' % (
            CAUSE.get(k['isr_cause'], '?'), k['isr_cause'], GUARD.get(k['guard_kind'], '?'),
            {0: 'not used', 1: 'the fallback', 2: 'at rest'}.get(k['stage2_by'], '?')))
        out.append('  H-3: entry at most %d counts, a pass cycle\'s end at most %s; overruns %d; the sum check fired %d, the 60 V '
                   'check %d; stale sets %d; CORDIC errors %d' % (
                       k['entry_max'], 'ENDED COUNTING DOWN' if k['end_max'] == 0xFFFF else '%d counts' % k['end_max'],
                       k['overruns'], k['sum_fires'], k['v60_fires'], k['stale'], k['vec_err']))
    out.append('act_keep: ISR0\'s first cause of the run (its own word): %s' % (
        ('%s (%d)' % (CAUSE.get(c, '?'), c)) if cause_ok else 'not valid (0x%04x)' % k['isr_cause_k']))
    ib, _ = at('act_isr', 0)
    rb, _ = at('act_rec', 0)
    u = lambda b, o, n: int.from_bytes(b[o:o + n], 'little')         # noqa: E731
    out.append('act_isr (this power-on): cause %s; passes %d; H-3 entry %d, end %s; overruns %d; sum fired %d, 60 V %d; stale %d; '
               'CORDIC errors %d' % (CAUSE.get(u(ib, K['cause'], 1), '?'), u(ib, K['passes'], 4), u(ib, K['entry_max'], 2),
                                     'DOWN' if u(ib, K['end_max'], 2) == 0xFFFF else u(ib, K['end_max'], 2),
                                     u(ib, K['overruns'], 4), u(ib, K['sum_fires'], 4), u(ib, K['v60_fires'], 4),
                                     u(ib, K['stale'], 4), u(ib, K['vec_err'], 4)))
    rm = u(rb, K['res_max'], 4)
    out.append('act_rec (this power-on): runs %d (refused %d), %s, the last end %s at level %d step %d; the guard %s; stage 2 %s; '
               'the voltage check\'s largest residual %d mV' % (
                   u(rb, K['runs'], 2), u(rb, K['refusals'], 2), 'a run on' if u(rb, K['running'], 1) else 'no run on',
                   END.get(u(rb, K['end_cause'], 1), 'none'), u(rb, K['end_level'], 1), u(rb, K['end_step'], 1),
                   GUARD.get(u(rb, K['guard_kind'], 1), '?'), {0: 'not used', 1: 'the fallback', 2: 'at rest'}.get(u(rb, K['stage2_by'], 1), '?'),
                   rm - (1 << 32) if rm >> 31 else rm))
    return out, ok


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    ram = open(argv[1], 'rb').read()
    if len(ram) != 0x4000:
        print('act_read: %s is %d B, not the 16 KB of SRAM' % (argv[1], len(ram)))
        return 1
    elf = m0emu.Elf(argv[2])
    if 'act_keep' not in elf.syms:
        print('act_read: %s has no act_keep: not the acting image (573)' % argv[2])
        return 1
    lines, _ = read(ram, elf.syms, offsets())
    print('\n'.join(lines))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
