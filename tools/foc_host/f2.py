#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""f2.py DIR [DRIVE]: F2's runs (`out/f2 f2 N N+1 > DIR/N.txt`, N = 0 ... 647) against the lines written before them
(ebike-docs research/f2-loop-2026-12-11.md, section 1). DRIVE: loop9 (judged) or loop19"""
import collections
import glob
import statistics
import sys

JUDGED = ('up', 'down', 'zero', 'slip15', 'slip150', 'false')
KEYS = 'L R Vdt form J angle ev erps amps drive pre stray peak swing back idmax fired why ok'.split()


def rows(d):
    files = glob.glob(d + '/*.txt')
    n = 0
    for f in files:
        for line in open(f):
            v = line.strip().split(',')
            if len(v) != len(KEYS):
                sys.exit('%s: a line of %d values' % (f, len(v)))
            r = dict(zip(KEYS, v))
            for k in KEYS:
                if k not in ('ev', 'drive'):
                    r[k] = float(r[k])
            if not r['ok']:
                sys.exit('%s: a run failed: %s' % (f, line))
            n += 1
            yield r
    print(len(files), 'motors,', n, 'runs')


def main(d, drive='loop9'):
    today, loop = {}, []
    for r in rows(d):
        m = (r['L'], r['R'], r['Vdt'], r['form'], r['J'])
        if r['drive'] == 'today':
            today[m, r['ev'], r['erps'], r['amps']] = r
        elif r['drive'] == drive:
            loop.append((m, r))
    groups = collections.defaultdict(collections.Counter)
    by = {k: collections.Counter() for k in ('L', 'R', 'Vdt', 'form', 'J', 'angle', 'ev', 'erps', 'amps')}
    stray = collections.defaultdict(lambda: ([], [], [], []))
    rule = collections.defaultdict(list)
    for m, r in loop:
        if r['ev'] in ('still', 'wrong30', 'dead') or (r['ev'] in ('up', 'down')):
            if r['erps'] <= 200:
                rule[r['ev']].append(r)
        if r['ev'] not in JUDGED + ('slipgone',):
            continue
        t = today[m, r['ev'], r['erps'], r['amps']]
        s, ts = abs(r['stray']), abs(t['stray'])
        trip, ttrip = r['peak'] > 56, t['peak'] > 56
        w = set()
        if trip and not ttrip: w.add('W1')
        if not ttrip:
            if r['peak'] > t['peak'] + 2 and r['peak'] > 30: w.add('W2')
            if s > 2 and s > ts + 1: w.add('W3')
        if r['swing'] > 2 and r['swing'] > t['swing'] + 1 and not ttrip: w.add('W4')
        if r['erps'] <= 150 and abs(r['pre'] - r['amps']) > 0.05 * r['amps']: w.add('W5')
        w2 = bool(w - {'W1'})
        judged = r['ev'] in JUDGED and r['amps'] >= 15 and 60 <= r['erps'] <= 200
        into = ['%s%.0f erps %.0f A' % ('slipgone ' if r['ev'] == 'slipgone' else '', r['erps'], r['amps'])] if not judged else ['all'] + (["the fits' band"] if 168 <= r['L'] <= 224 else []) + (['the middle motor'] if m[:3] + m[4:] == (212, 68, 1.8, 3) and r['angle'] == 0 else [])
        for g in into:
            c = groups[g]
            c['n'] += 1; c.update(w); c['W2-5'] += w2; c['trips'] += trip; c['today trips'] += ttrip
            if r['ev'] == 'slip150': c['slip trips'] += trip; c['slip today'] += ttrip; c['slip n'] += 1
            c['stray'] += s; c['tstray'] += ts
        if judged:
            for k in by:
                by[k][r[k], 'n'] += 1
                by[k][r[k], 'W1'] += 'W1' in w
                by[k][r[k], 'W2-5'] += w2
            a = stray[r['ev']]
            a[0].append(s); a[1].append(ts); a[2].append(r['peak']); a[3].append(t['peak'])
    for g, c in sorted(groups.items()):
        n = c['n'] or 1
        print('%-18s %6d  W1 %d (%.2f %%)  W2-5 %d (%.2f %%) [W2 %d W3 %d W4 %d W5 %d]  trips %d, today %d; the 150 ms slip %d, today %d of %d; mean stray %.2f, today %.2f' % (g, c['n'], c['W1'], 100 * c['W1'] / n, c['W2-5'], 100 * c['W2-5'] / n, c['W2'], c['W3'], c['W4'], c['W5'], c['trips'], c['today trips'], c['slip trips'], c['slip today'], c['slip n'], c['stray'] / n, c['tstray'] / n))
    for k, c in by.items():
        print(k, ' '.join('%s:%.2f/%.1f%%' % (v, 100 * c[v, 'W1'] / c[v, 'n'], 100 * c[v, 'W2-5'] / c[v, 'n']) for v in dict.fromkeys(x[0] for x in c) if c[v, 'n']))
    print('stray and peak, middle (worst): loop against today')
    for e, a in stray.items():
        print('  %-8s %.2f (%.1f) | %.2f (%.1f)   peak %.1f (%.1f) | %.1f (%.1f)' % ((e,) + sum(((statistics.median(x), max(x)) for x in a), ())))
    for e, L in rule.items():
        f = [r for r in L if r['why']]
        q = [r for r in f if 0 <= r['fired'] <= 20]
        print('rule %-8s %d runs, fired %d, before %d, within 20 ms %d, why %s' % (e, len(L), len(f), sum(r['fired'] == -2 for r in L), len(q), dict(collections.Counter(int(r['why']) for r in f))))


main(*sys.argv[1:])
