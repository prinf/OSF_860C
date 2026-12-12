#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""f2b.py DIR [DEAD_DIR]: F2b's runs (`F2_SUM=4,0.001,0.0001 [F2_RETRY=1] out/f2 f2b N N+1 > DIR/N.txt`, N = 0 ... 19;
the dead reading's with F2_ONLY=dead F2_BLIND=600,recompute) against the lines written before them
(ebike-docs research/f2b-2026-12-11.md, section 1). DEAD_DIR: the dead reading, with the short window (F2_BLIND)"""
import collections
import glob
import statistics
import sys

KEYS = 'V kc mm L R Vdt form J angle ev erps amps drive pre stray peak swing back idmax fired why ok jump hands at at100'.split()
JUDGED = ('up', 'down', 'zero', 'slip15', 'slip150', 'slipgone', 'false', 'ramp')


def rows(d, want):
    files = sorted(glob.glob(d + '/*.txt'))
    n = 0
    for f in files:
        for line in open(f):
            v = line.strip().split(',')
            if len(v) not in (len(KEYS), len(KEYS) + 2):
                sys.exit('%s: a line of %d values' % (f, len(v)))
            r = {k: x if k in ('ev', 'drive') else float(x) for k, x in zip(KEYS + ['off', 'offwhy'], v)}
            r.setdefault('off', -1.0); r.setdefault('offwhy', 0.0)
            if not r['ok']:
                sys.exit('%s: a run failed: %s' % (f, line))
            n += 1
            yield r
    if n != want * len(files):
        sys.exit('%s: %d runs of %d files, %d each expected' % (d, n, len(files), want))
    print(d, len(files), 'motors,', n, 'runs')


def pairs(d, want):
    today, loop = {}, []
    case = lambda r: tuple(r[k] for k in ('V', 'kc', 'L', 'form', 'J', 'ev', 'erps', 'amps'))
    for r in rows(d, want):
        if r['drive'] == 'today':
            today[case(r)] = r
        else:
            loop.append(r)
    return [(r, today[case(r)]) for r in loop]


def worse(r, t):
    w, at = set(), r['at']
    trip, ttrip, ramp = r['peak'] > 56, t['peak'] > 56, r['ev'] == 'ramp'
    if trip and not ttrip: w.add('W1')
    if r['peak'] > t['peak'] + 2 and r['peak'] > 30: w.add('W2')
    if r['offwhy'] and r['offwhy'] != 3:      # the retry's off: counted as such, not again as a stray (a trip is W1's)
        return w
    if ramp:
        if r['jump'] > 3 and r['jump'] > t['jump'] + 1.5: w.add('WR')
    else:
        if at and abs(r['stray']) > 2 and abs(r['stray']) > abs(t['stray']) + 1: w.add('W3')
        if r['swing'] > 2 and r['swing'] > t['swing'] + 1: w.add('W4')
        if at and r['erps'] <= 150 and abs(r['pre'] - r['amps']) > 0.05 * r['amps']: w.add('W5')
    return w


def line(name, L):
    n = len(L)
    if not n: return
    c = collections.Counter(x for r, t, w in L for x in w)
    ot = sum(bool(w - {'W1'}) for r, t, w in L)
    sure = [w & {'W2', 'W3', 'W4'} for r, t, w in L if t['peak'] <= 56]       # the page's second count: W2-W4 without today's trips
    hands = collections.Counter(min(int(r['hands']), 5) for r, t, w in L)
    off = collections.Counter(int(r['offwhy']) for r, t, w in L if r['offwhy'])
    print('%-34s %6d  W1 %d (%.2f %%)  worse %d (%.2f %%; W2-W4 without today\'s trips %.2f %%) %s hand-overs %s  today trips %d, loop %d; the loop drove at the event %.0f %%, 100 ms after %.0f %%; off: rule %d, border %d, trip %d (today trips %d)'
          % (name, n, c['W1'], 100 * c['W1'] / n, ot, 100 * ot / n, 100 * sum(bool(w) for w in sure) / max(1, len(sure)), dict(c), dict(sorted(hands.items())),
             sum(t['peak'] > 56 for r, t, w in L), sum(r['peak'] > 56 for r, t, w in L), 100 * sum(r['at'] for r, t, w in L) / n, 100 * sum(r['at100'] for r, t, w in L) / n, off[1], off[2], off[3], sum(t['offwhy'] == 3 for r, t, w in L)))


def main(d, dead=None):
    P = [(r, t, worse(r, t)) for r, t in pairs(d, 12936)]
    for kc in (25, 10):
        for mm in (0.92, 1.0):
            A = [x for x in P if x[0]['kc'] == kc and x[0]['mm'] == mm]
            J = [x for x in A if x[0]['ev'] in JUDGED]
            print('\n=== drivetrain %d, margin %.2f' % (kc, mm))
            line('all', J)
            M = [x for x in J if x[0]['L'] == 212 and x[0]['J'] == 3 and x[0]['angle'] == 0]
            line('the middle motor', M)
            for f in (0, 1, 2, 3): line('  ripple %d' % f, [x for x in M if x[0]['form'] == f])
            for k in ('ev', 'V', 'amps', 'erps'):
                for v in dict.fromkeys(x[0][k] for x in J):
                    line('%s %s' % (k, v), [x for x in J if x[0][k] == v])
                    if k == 'ev': line('   middle motor', [x for x in M if x[0][k] == v])
            for e in ('up', 'slip15', 'slip150', 'slipgone'):
                S = [x for x in J if x[0]['ev'] == e]
                for name, T in (('all', S), ('the loop drove at the event', [x for x in S if x[0]['at']])):
                    print('stray %-8s %-28s middle %.2f for %.2f; peak %.1f for %.1f' % ((e, name) + tuple(statistics.median(abs(x[i][k]) for x in T) for k in ('stray', 'peak') for i in (0, 1))))
            for e in ('up', 'down', 'still', 'ramp', 'false', 'wrong30', 'slip15', 'slip150', 'slipgone'):
                S = [x[0] for x in A if x[0]['ev'] == e]
                print('the rule, %-8s of %d runs (the loop drove at the event in %d): fired %d, before the event %d, within 20 ms %d; off: rule %d, border %d, trip %d' % (e, len(S), sum(r['at'] for r in S), sum(r['why'] > 0 for r in S), sum(r['fired'] == -2 for r in S), sum(0 <= r['fired'] <= 20 for r in S), *(sum(r['offwhy'] == k for r in S) for k in (1, 2, 3))))
    if dead:
        D = [x for x in pairs(dead, 1176) if x[0]['at'] and x[0]['kc'] == 25]
        for mm in (0.92, 1.0):
            for v in (42, 46, 50, 54):
                print('dead, margin %.2f, %d V:' % (mm, v), ' '.join('%.0f:%.0f/%.0f(%d of %d not seen, %.0f ms)' % (e, max(x[0]['peak'] for x in S), max(x[1]['peak'] for x in S), sum(not x[0]['why'] for x in S), len(S), max(x[0]['fired'] for x in S))
                      for e in (60, 100, 150, 180, 200, 230, 260) for S in [[x for x in D if x[0]['mm'] == mm and x[0]['V'] == v and x[0]['erps'] == e]] if S))


main(*sys.argv[1:])
