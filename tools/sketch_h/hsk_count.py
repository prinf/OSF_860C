"""The throwaway H sketch (hsk) on m0emu: cycles from H's first instruction to the trip done, to the compares and the
transfer request done, to H's end without the pass, and with the pass. Scratch. usage: hsk_count.py ELF"""
import math
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, '/home/myself/.cache/osf-mutate/a1/tools/diag')
import isr_cycles as ic   # noqa: E402

I = ic.Img(sys.argv[1])
E = I.emu
L = {n: I.elf.sym(n) & ~1 for n in ('hsk_trip_done', 'hsk_cmp_done', 'hsk_pass_done')}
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


def prep(t, hall):
    I.w('ui8_motor_enabled', 0, 1, 1)
    I.w('hall_event_pending', 0, 1, 0)
    for k in range(3):
        I.w('motor_isr', 6 + 2 * k, 2, 2048)
    I.w('motor_isr', 56, 4, 1400 * 1400)
    th = 2 * math.pi * t / 37.0
    I.p.adc = tuple(2048 + int(200 * math.cos(th - 2 * math.pi * k / 3)) for k in range(3))
    I.w('act_isr', 4, 1, 1)
    I.w('diag_latch', 11, 1, 1)
    if hall:
        pat = I.r('ui8_curr_hall_pattern', 0, 1)
        nxt = I.r('expected_pattern_table', pat, 1)
        I.w('hall_irq_sample', 0, 4, (nxt << 16) | ((t * 900) & 0xFFFF))
        I.w('hall_event_pending', 0, 1, 1)


rows = {}
for t in range(80):
    hall = (t % 8) == 5
    prep(t, hall)
    mark = {}
    c0 = E.cycles
    tot, _, _ = I.run(1, 1000.0 + 52.5 * t + 26)
    m = {n: v - c0 for n, v in mark.items()}
    mark = None
    passed = (tot - m['hsk_pass_done']) < 0 or (m['hsk_pass_done'] - m['hsk_cmp_done'] > 400)
    k = ('hall' if hall else 'plain') + (' +pass' if passed else '')
    rows.setdefault(k, []).append((m['hsk_trip_done'], m['hsk_cmp_done'], m['hsk_pass_done'], tot))
for k, v in sorted(rows.items()):
    f = lambda i: '%d..%d' % (min(x[i] for x in v), max(x[i] for x in v))
    print('%-12s n=%2d  to the trip done %s | to the compares + GCSS %s | to the pass done %s | whole %s'
          % (k, len(v), f(0), f(1), f(2), f(3)))
