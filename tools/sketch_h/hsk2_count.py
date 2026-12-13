"""The throwaway H sketch 2 (hsk2) on m0emu: cycles from H's first instruction to the trip done, to the compares and
the transfer request done, to the edge work done, to H's end without the pass, and with the pass at its tail (which
stands for P in PendSV). Cases: plain, hall edge, pass, and each with the diagnostics capture RECORDING. Scratch.
usage: hsk2_count.py ELF"""
import math
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, '/home/myself/.cache/osf-mutate/a1/tools/diag')
import isr_cycles as ic   # noqa: E402

I = ic.Img(sys.argv[1])
E = I.emu
L = {n: I.elf.sym(n) & ~1 for n in ('hsk_trip_done', 'hsk_cmp_done', 'hsk_edge_done', 'hsk_pass_done',
                                    'act_isr0_pass', 'hsk_t_batt', 'hsk_t_rms', 'hsk_t_wheel', 'hsk_t_clarke', 'hsk_t_passblk')}
mark = None
orig = E.step


def step():
    if mark is not None:
        pc = E.r[15]
        for n, a in L.items():
            if pc == a and n not in mark:
                mark[n] = E.cycles
    orig()


E.step = step
E.call(I.elf.sym('act_boot'), I.sp - 64)


def prep(t, hall, rec):
    I.w('ui8_motor_enabled', 0, 1, 1)
    I.w('hall_event_pending', 0, 1, 0)
    for k in range(3):
        I.w('motor_isr', 6 + 2 * k, 2, 2048)
    I.w('motor_isr', 56, 4, 1400 * 1400)
    th = 2 * math.pi * t / 37.0
    I.p.adc = tuple(2048 + int(200 * math.cos(th - 2 * math.pi * k / 3)) for k in range(3))
    I.w('act_isr', 4, 1, 1)
    I.w('diag_latch', 11, 1, 1)
    I.w('diag_isr_mode', 0, 1, 2 if rec else 0)     # DIAG_ISR_RECORDING (diag.h:657) or OFF
    if hall:
        pat = I.r('ui8_curr_hall_pattern', 0, 1)
        nxt = I.r('expected_pattern_table', pat, 1)
        I.w('hall_irq_sample', 0, 4, (nxt << 16) | ((t * 900) & 0xFFFF))
        I.w('hall_event_pending', 0, 1, 1)


def tick0():
    return I.r('ui32_pwm_ticks', 0, 4)


rows = {}
tails = {}
SEG = ['hsk_edge_done', 'hsk_t_batt', 'hsk_t_rms', 'hsk_t_wheel', 'hsk_t_clarke', 'hsk_t_passblk']
t0 = tick0()
N = 160
for t in range(N):
    hall = (t % 8) == 5
    rec = t >= N // 2
    prep(t, hall, rec)
    mark = {}
    c0 = E.cycles
    tot, _, _ = I.run(1, 1000.0 + 52.5 * t + 26)
    m = {n: v - c0 for n, v in mark.items()}
    mark = None
    for n in ('hsk_trip_done', 'hsk_cmp_done', 'hsk_edge_done', 'hsk_pass_done'):
        assert n in m, (t, n, m)
    passed = 'act_isr0_pass' in m
    if not hall and 'act_isr0_pass' not in m and not rec and t > 4:
        tails[t] = [m[SEG[i+1]] - m[SEG[i]] for i in range(len(SEG)-1)]
    k = ('hall' if hall else 'plain') + (' +pass' if passed else '') + (' REC' if rec else '')
    rows.setdefault(k, []).append((m['hsk_trip_done'], m['hsk_cmp_done'], m['hsk_edge_done'],
                                   m.get('act_isr0_pass', -1), m['hsk_pass_done'], tot))
assert tick0() - t0 == N, ('ui32_pwm_ticks: one a period', tick0() - t0, N)
for k, v in sorted(rows.items()):
    f = lambda i: '%d..%d' % (min(x[i] for x in v), max(x[i] for x in v))
    print('%-18s n=%3d  trip %s | cmp+GCSS %s | edge done %s | pass entered %s | tail done %s | whole %s'
          % (k, len(v), f(0), f(1), f(2), f(3), f(4), f(5)))
SEG = ['hsk_edge_done', 'hsk_t_batt', 'hsk_t_rms', 'hsk_t_wheel', 'hsk_t_clarke', 'hsk_t_passblk']
print('tail segments (cycles between labels, plain no-pass):')
print('  ' + ' | '.join('%s->%s %s' % (SEG[i][6:], SEG[i+1][6:], sorted(set(tails[k][i] for k in tails))) for i in range(len(SEG)-1)))
print('ui32_pwm_ticks: %d increments in %d periods' % (tick0() - t0, N))
