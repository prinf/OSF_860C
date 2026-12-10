#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rec_catalogue.py - E1: the recording cards' catalogue -> the firmware's rec_catalogue.h (GENERATED).

    python3 -I rec_catalogue.py write          rec_catalogue.h from the committed copy, tools/diag/rec_catalogue.json; rec_sizing.inc from the hub's vectors
    python3 -I rec_catalogue.py check [ELF]    the header is the one the copy generates; the copy is the hub's file; with
                                               ELF: every signal's symbol exists there and holds the bytes read
    python3 -I rec_catalogue.py selftest       the faults load() must refuse, each refused

Module border: reads the copy, the hub's specs/recording-catalogue.json (osftools.hub_dir()) and an elf; owns and
writes rec_catalogue.h alone. Knows the catalogue's form (specs/recording-cards-contract.md, sections 5 and 6), nothing
of the engine. The header declares no variable: the file that includes it has the declarations.
"""
import copy, hashlib, json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import osftools     # noqa: E402

COPY = os.path.join(HERE, 'rec_catalogue.json')
HEADER = os.path.join(osftools.REPO, 'rec_catalogue.h')
SIZING = os.path.join(HERE, 'rec_sizing.inc')      # the hub's sizing rows, for the host tests
HUB = os.path.join('specs', 'recording-catalogue.json')
NSIG_MAX = 16       # the block header's sig[16]
VERSION = 2         # the catalogue this generator was written for
VECTORS = os.path.join('specs', 'recording-catalogue-vectors')        # the hub's shared test vectors
KEYS = {'signals': ('id', 'name', 'width', 'signed', 'retired'), 'recipes': ('id', 'name', 'source', 'signals', 'period_min', 'period_max', 'retired')}
SOURCES = ('pass200', 'queue1ms', 'formatter')


def faults(c):
    """what is wrong with the catalogue, as a list (empty: good)"""
    if c.get('version') != VERSION: return ['old version: %r, only %d is accepted' % (c.get('version'), VERSION)]
    bad = ['a missing key: the catalogue has no "%s"' % k for k in ('signals', 'recipes', 'sources', 'arm') if k not in c]
    bad += ['a missing key: %s %s has no "%s"' % (t[:-1], x.get('id', '?'), k) for t in KEYS for x in c.get(t, []) for k in KEYS[t] if k not in x]
    bad += ['a missing key: recipe %s has no "frame_bytes"' % r.get('id', '?') for r in c.get('recipes', [])
            if r.get('source') != 'formatter' and 'frame_bytes' not in r]
    if bad: return bad
    sig = {s['id']: s for s in c['signals']}
    rec = {r['id']: r for r in c['recipes']}
    if len(sig) != len(c['signals']): bad.append('a signal id twice')
    if len(rec) != len(c['recipes']): bad.append('a recipe id twice')
    for s in c['signals']:
        if not 1 <= s['id'] <= 255: bad.append('signal %d: the id is not 1-255' % s['id'])
        if s['signed'] not in (0, 1): bad.append('signal %d: signed %r' % (s['id'], s['signed']))
        if s['width'] not in (1, 2): bad.append('signal %d: width %d' % (s['id'], s['width']))
        if ('symbol' in s) == ('computed' in s): bad.append('signal %d: a symbol or a computed name, one of them' % s['id'])
        if s.get('offset', 0) % s['width']: bad.append('signal %d: an odd offset of a 2 B read' % s['id'])
    for r in c['recipes']:
        n = 'recipe %d %s' % (r['id'], r['name'])
        if str(r['id']) in c.get('recipe_ids_reserved', {}): bad.append(n + ': a reserved id')
        if r['source'] not in SOURCES or r['source'] not in c['sources']: bad.append(n + ': the source ' + r['source'])
        if r['source'] == 'formatter':
            if r['signals'] or r['period_max'] != 0: bad.append(n + ': a formatter has no signals and period 0')
            continue
        if not 1 <= r['period_min'] <= r['period_max'] <= 255: bad.append(n + ': the period range')
        if not 1 <= len(r['signals']) <= NSIG_MAX: bad.append(n + ': %d signals' % len(r['signals']))
        lost = [i for i in r['signals'] if i not in sig]
        if lost:
            bad.append(n + ': unknown signals %s' % lost)
            continue
        gone = [i for i in r['signals'] if sig[i]['retired']]
        if gone and not r['retired']: bad.append(n + ': a live recipe with retired signals %s' % gone)
        off = 0
        for i in r['signals']:
            if off % sig[i]['width']: bad.append(n + ': signal %d (2 B) at the odd frame offset %d' % (i, off))
            off += sig[i]['width']
        if off != r['frame_bytes']: bad.append(n + ': frame_bytes %d, its signals add up to %d' % (r['frame_bytes'], off))
    a = c['arm']
    if a['P4_recipe'] != [min(rec), max(rec)]: bad.append('arm P4_recipe %s is not the recipe ids\' range' % a['P4_recipe'])
    if a['P8_trig_sig'] != [0, max(sig)]: bad.append('arm P8_trig_sig %s is not 0 ... the highest signal' % a['P8_trig_sig'])
    return bad


def load(data):
    c = json.loads(data)
    bad = faults(c)
    if bad:
        raise SystemExit('rec_catalogue: REFUSED:\n  ' + '\n  '.join(bad))
    return c


def source(s):
    """the address a signal is read from, as a C expression"""
    return '((const uint8_t *) &%s + %d)' % (s['symbol'], s['offset']) if s['offset'] else '&%s' % s['symbol']


def header(data):
    """rec_catalogue.h's text for the catalogue file's bytes"""
    c = load(data)
    sig = {s['id']: s for s in c['signals']}
    o = ['// SPDX-License-Identifier: GPL-3.0-only',
         '// rec_catalogue.h - GENERATED by tools/diag/rec_catalogue.py from tools/diag/rec_catalogue.json: not edited by hand',
         '// the catalogue: version %d, sha256 %s' % (c['version'], hashlib.sha256(data).hexdigest()),
         '// Owns the recording cards\' signal rows, recipe rows, ARM ranges and one frame copy per sampled recipe. It declares',
         '// no variable: the sampler defines REC_COPY_FRAMES and includes it after the headers of the variables it copies.',
         '#ifndef REC_CATALOGUE_H_', '#define REC_CATALOGUE_H_', '#include <stdint.h>', '',
         '#define REC_CATALOGUE_VERSION %du' % c['version'], '#define REC_LEVEL             %du     // page 6 v0' % c['recorder_level'],
         '#define REC_RING_BYTES        %du' % c['ring_bytes'], '#define REC_HDR_BYTES         %du' % c['header_bytes'],
         '#define REC_PAGE_BYTES        %du' % c['page_bytes'], '#define REC_NSIG_MAX          %du' % NSIG_MAX, '',
         '// REC_ARM\'s ranges (what the engine checks beyond them: the catalogue\'s arm_rules)']
    for k, (lo, hi) in c['arm'].items():
        o += ['#define REC_%s_MIN %du' % (k.upper(), lo), '#define REC_%s_MAX %du' % (k.upper(), hi)]
    o += ['', '// the sources, as the block header numbers them']
    o += ['#define REC_SRC_%s %du' % (n.upper(), s['header_source']) for n, s in c['sources'].items()]
    o += ['', '// X(id, the address read (0: computed by the sampler), width, signed)', '#define REC_SIGNALS(X) \\']
    live = [s for s in c['signals'] if not s['retired']]
    o += ['    X(%d, %s, %d, %d)%s' % (s['id'], source(s) if 'symbol' in s else '0', s['width'], s['signed'],
                                      ' \\' if s is not live[-1] else '') for s in live]
    for s in live:
        if 'computed' in s: o.append('#define REC_SIG_%s %du' % (s['computed'].upper(), s['id']))
    o += ['', '// X(id, name, source, frame bytes (0: a formatter), bytes a second (a formatter), period min, max, nsig)',
          '#define REC_RECIPES(X) \\']
    rl = [r for r in c['recipes'] if not r['retired']]
    for r in rl:
        o.append('    X(%d, %s, REC_SRC_%s, %d, %d, %d, %d, %d)%s' % (
            r['id'], r['name'].replace('-', '_'), r['source'].upper(), r.get('frame_bytes', 0), r.get('bytes_per_s', 0),
            r['period_min'], r['period_max'], len(r['signals']), ' \\' if r is not rl[-1] else ''))
    o += ['', '#define REC_FRAME_MAX %du' % max([r.get('frame_bytes', 0) for r in rl] + [0])]
    sm = [r for r in rl if r['source'] != 'formatter']
    # the signals every sampled recipe begins with
    same = 0
    while sm and all(len(r['signals']) > same and r['signals'][same] == sm[0]['signals'][same] for r in sm): same += 1

    def copies(ids, off):
        t = []
        for i in ids:
            s = sig[i]
            if 'computed' in s: raise SystemExit('rec_catalogue: a computed signal (%d) in a frame is not supported' % i)
            if s['width'] == 2:
                t += ['x = *(const volatile uint16_t *) %s;      // %d %s' % (source(s), i, s['name']), 'f[%d] = (uint8_t) x;' % off,
                      'f[%d] = (uint8_t) (x >> 8);' % (off + 1)]
            else:
                t.append('f[%d] = *(const uint8_t *) %s;      // %d %s' % (off, source(s), i, s['name']))
            off += s['width']
        return t
    o += ['', '// each recipe\'s signal ids in frame order (the block header\'s sig[]; a formatter: none)',
          '#define REC_NSIG_USED %d' % max([len(r['signals']) for r in rl] + [1])]
    o += ['#define REC_SIG_LIST_%s { %s }' % (r['name'].replace('-', '_'), ', '.join(map(str, r['signals'])) or '0') for r in rl]
    o += ['', '#ifdef REC_COPY_FRAMES', '// one frame of a sampled recipe copied to f, at any address, each value read once',
          'static inline void rec_copy_frame(uint32_t recipe, uint8_t *f)', '{', '    uint32_t x;']
    o += ['    ' + t for t in copies(sm[0]['signals'][:same] if sm else [], 0)]
    o.append('    switch (recipe) {')
    for r in sm:
        o += ['    %s    // %s' % ('default:' if r is sm[-1] else 'case %d:' % r['id'], r['name'])]
        o += ['        ' + t for t in copies(r['signals'][same:], sum(sig[i]['width'] for i in r['signals'][:same]))] + ['        break;']
    o += ['    }', '}']
    return '\n'.join(o + ['', '#endif', '', '#endif', ''])


def check(elf=None):
    data = open(COPY, 'rb').read()
    c = load(data)
    bad = []
    if not os.path.isfile(HEADER) or open(HEADER).read() != header(data):
        bad.append('rec_catalogue.h is not the one tools/diag/rec_catalogue.json generates (run: rec_catalogue.py write)')
    hub = os.path.join(osftools.hub_dir(), HUB)
    if not os.path.isfile(hub): bad.append('the hub\'s catalogue is missing: %s (HUB_DIR)' % hub)
    elif open(hub, 'rb').read() != data: bad.append('the copy tools/diag/rec_catalogue.json is not the hub\'s %s' % hub)
    if not os.path.isfile(SIZING) or open(SIZING).read() != sizing():
        bad.append('rec_sizing.inc is not the hub\'s sizing rows (run: rec_catalogue.py write)')
    if elf:
        syms = osftools.nm_syms(elf, strip=True)
        for s in c['signals']:
            if 'symbol' not in s: continue
            y = syms.get(s['symbol'])
            if not y: bad.append('signal %d: no symbol %s in %s' % (s['id'], s['symbol'], os.path.basename(elf)))
            elif s['offset'] + s['width'] > y.size or (y.addr + s['offset']) % s['width']:
                bad.append('signal %d: %s + %d, %d B, does not fit its %d B at 0x%08X' % (
                    s['id'], s['symbol'], s['offset'], s['width'], y.size, y.addr))
    for b in bad: print('  FAIL: ' + b)
    print('rec_catalogue: %s' % ('%d FAILED' % len(bad) if bad else 'ALL OK - version %d, %d signals, %d recipes%s' % (
        c['version'], len(c['signals']), len(c['recipes']), ', the symbols in ' + os.path.basename(elf) if elf else '')))
    return 1 if bad else 0


# the hub's rule (index.json) -> what this generator's message says
RULES = {'frame_bytes equals the sum of the recipe\'s signal widths': 'add up to', 'a 2 B signal lies at an even offset in the frame': 'odd frame offset',
         'a signal id is never reused': 'signal id twice', 'a recipe id is never reused': 'recipe id twice',
         'only the version the generator was written for is accepted (2)': 'old version', 'a live recipe names no retired signal': 'retired signals',
         'a missing key is refused by name, not by a traceback': 'missing key', 'a recipe names only signals of the catalogue': 'unknown signals',
         'a reserved recipe id is not used': 'reserved id'}


def sizing():
    """rec_sizing.inc's text: the hub's sizing rows"""
    rows = json.load(open(os.path.join(osftools.hub_dir(), VECTORS, 'index.json')))['sizing']['rows']
    keys = ('recipe', 'P5_period', 'P6_pre', 'P7_length', 'frames', 'bytes', 'pages', 'answer_7')
    return '// GENERATED by rec_catalogue.py write from the hub\'s recording-catalogue-vectors/index.json: ' + ', '.join(keys) + '\n' + \
        ''.join('    { %s },\n' % ', '.join(str(int(r[k])) for k in keys) for r in rows)


def vectors():
    """(the fault files, the failures): the hub's shared vectors; a file or a rule this does not know is a failure"""
    d = os.path.join(osftools.hub_dir(), VECTORS)
    rd = lambda f: open(os.path.join(d, f), 'rb').read()
    ix, bad = json.loads(rd('index.json')), 0
    try: load(rd(ix['good']['file']))
    except SystemExit as e: print('  FAIL: the hub\'s good vector: %s' % e); bad += 1
    if hashlib.sha256(open(COPY, 'rb').read()).hexdigest() != ix['good']['catalogue_sha256']: print('  FAIL: the vectors are another catalogue\'s'); bad += 1
    for f in ix['faults']:
        got = faults(json.loads(rd(f['file'])))
        want = RULES.get(f['rule'])
        if not want or not any(want in g for g in got):
            print('  FAIL: %s: not refused for "%s": %s' % (f['file'], f['rule'], got)); bad += 1
    if not ix['faults']: print('  FAIL: the hub\'s vectors hold no fault'); bad += 1
    return len(ix['faults']), bad


def selftest():
    """each fault alone, on a catalogue that is good without it"""
    good = {'version': VERSION, 'signals': [{'id': 1, 'name': 'a', 'signed': 0, 'retired': False, 'width': 2, 'symbol': 'a', 'offset': 0},
                        {'id': 2, 'name': 'b', 'signed': 1, 'retired': False, 'width': 1, 'symbol': 'b', 'offset': 0}],
            'recipes': [{'id': 1, 'name': 'F', 'source': 'formatter', 'retired': False, 'signals': [], 'period_min': 0, 'period_max': 0},
                        {'id': 2, 'name': 'S', 'source': 'pass200', 'retired': False, 'signals': [1, 2], 'frame_bytes': 3, 'period_min': 1, 'period_max': 255}],
            'recipe_ids_reserved': {'3': 'x'}, 'sources': {'pass200': {}, 'formatter': {}},
            'arm': {'P4_recipe': [1, 2], 'P8_trig_sig': [0, 2]}}
    s0, s1, r0, r1 = ('signals', 0), ('signals', 1), ('recipes', 0), ('recipes', 1)
    cases = [(r1, 'frame_bytes', 4, 'add up to 3'), (r1, 'signals', [2, 1], 'odd frame offset'), (r1, 'signals', [1, 9], 'unknown signals'),
             (r1, 'id', 1, 'recipe id twice'), (r1, 'id', 3, 'reserved'), (r1, 'source', 'isr', 'the source'), (r1, 'period_min', 0, 'period range'),
             (r1, 'signals', [2] * 17, '17 signals'), (r0, 'period_max', 1, 'a formatter has'), (s1, 'id', 1, 'signal id twice'),
             (s1, 'id', 256, 'not 1-255'), (s0, 'width', 4, 'width 4'), (s0, 'offset', 1, 'odd offset'), (s1, 'computed', 'c', 'one of them'),
             (s0, 'signed', 2, 'signed 2'), (s1, 'retired', True, 'retired signals'), (('version', None), None, 1, 'old version'),
             (('arm', None), 'P4_recipe', [1, 4], 'P4_recipe'), (('arm', None), 'P8_trig_sig', [0, 9], 'P8_trig_sig')]
    bad = 0 if not faults(good) else 1
    if bad: print('  FAIL: the good catalogue is refused: %s' % faults(good))
    for (top, i), key, val, want in cases:
        c = copy.deepcopy(good)
        if key is None: c[top] = val
        else: (c[top] if i is None else c[top][i])[key] = val
        if not any(want in f for f in faults(c)):
            bad += 1
            print('  FAIL: %s %s = %r is not refused for "%s": %s' % (top, key, val, want, faults(c)))
    n, b = vectors()
    bad += b
    print('rec_catalogue selftest: %s' % ('%d FAILED' % bad if bad else 'ALL OK - %d faults and the hub\'s %d vectors, each refused for its rule' % (len(cases), n)))
    return 1 if bad else 0


def main(argv):
    if argv[:1] == ['write'] and len(argv) == 1:
        text = header(open(COPY, 'rb').read())
        rows = sizing()
        open(HEADER, 'w').write(text)
        open(SIZING, 'w').write(rows)
        return 0
    if argv[:1] == ['check'] and len(argv) <= 2: return check(*argv[1:])
    if argv == ['selftest']: return selftest()
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
