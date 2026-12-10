#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""ride_check.py - a ride's read-out as pass / fail lines, straight from a pitstop dump (M37, after the E round: the hub's
ruling of 2026-12-08). Each ride page's table "What the read-out must show for the ride to count" is one line per item.

    python3 ride_check.py DUMPDIR --ride 385|405|401|409|413|373|417|421|425|429|433|437|441|445|449|453|461|469|473|477|481|485 [--session N] [--stand-session N | --no-stand] [--base-irq B0,B1]

DUMPDIR: a folder pitstop.sh wrote (ident.bin, flash_region.bin, flash_low.bin). The flash is decoded by decode.py (run
here, its text parsed), so every value is the one the hub would read in decoded_*.txt. Each line starts with
    PASS / FAIL   an item the record decides (the page's rule, printed after "must:")
    LOOK          a value above everything seen before (hall errors): look at it, not a fail
    ASK           an item only the rider's notes decide (the Save's answer, the BMS Ah, the stops ...)
    READ          a value the hub reads; no rule (results such as k, or the 373 ride's chain slips)
and the last line says whether the record items let the ride count. Exit 0 = every PASS / FAIL item passes, 1 = one
fails, 2 = the dump cannot be read.

The ride pages: ebike-docs research/m37-rides-2026-12-08 (ride-385-limit-650.md, ride-405-pedal-record.md,
ride-401-k-sums.md, ride-409-pedals-act.md; M42: ride-l2-image1.md for 417 / 421, ride-l2-image2.md for 425 / 429 -
the base's rows (409's, or 373's as a ride with a table), the interrupt maxima against the stand's pass rule, and the
recording's own rows). The 373 ride of 2026-12-08 has no such table: --ride 373 prints what the hub's notes ask for
(research/foc/ride-build373-2026-12-08, the chain slips about 11:08) with the stand's counts of that morning taken out
(research/foc/stand-build373-2026-12-08: in force 19.9 s, binding 53, acted 262 ms, feed-forward 40 passes / 43.8 duty
steps), and PASS / FAIL only for what Ivan reported: no cut-out (no phase trip), no error, the law not latched.
That the stand and the ride were one power-on is checked as far as the record can: exactly one 373 power-on with 3 h or
more powered, and it is the stand's. Otherwise the first and the second-to-last lines say NOT VERIFIED, and every value
with the stand's counts taken out is marked GROSS OR NET UNKNOWN.

The ride's power-on: the newest one that saved a ride record (the read-out's own power-on saves none unless the drive was
on 10 s), or --session. For 401: the two FROZEN k pages, Part 1 the lower session.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
DECODE = os.path.join(HERE, 'decode.py')
KFIT = os.path.join(HERE, 'kfit.py')
MARK = b'OSF860C-DIAG '
PASS_S = 0.005
TRIP_FORM_OFFSET = 190
EXPECT = {385: 'reg-rel-limit-650', 405: 'reg-rel-limit-rec', 401: 'reg-rel-limit-k', 373: 'reg-rel-limit-on',
          409: 'reg-rel-limit-ped', 413: 'reg-rel-limit-ped0',
          417: 'reg-rel-l2-409', 421: 'reg-rel-l2-373', 425: 'reg-rel-l2h-409', 429: 'reg-rel-l2h-373',
          433: 'reg-rel-limit-ped-m43', 437: 'reg-rel-limit-on-m43',
          441: 'reg-rel-l2-409-m43', 445: 'reg-rel-l2-373-m43', 449: 'reg-rel-l2h-409-m43', 453: 'reg-rel-l2h-373-m43',
          461: 'reg-rel-limit-excess-m43',     # M47: 433 with the law limiting only the excess
          469: 'reg-rel-limit-excess373-m43',  # M47 F1: 461, never above 373's law
          473: 'reg-rel-tqrec-m43',            # M48: 469 plus the torque recorder (465 archived, never flashed)
          477: 'reg-rel-limit-excess373-m44',  # M44 + M49: 469 with the safe start path and the latch to 373's law
          485: 'reg-rel-tqrec-m44',            # 477 plus 473's recorder (the Save's capture phase out)
          481: 'reg-rel-limit-on-m44'}         # M44 + M49: 437 with the same (its latch keeps mode 2)
FORM = {385: 0x32, 405: 0x36, 401: 0x35, 373: 0x32, 409: 0x36, 413: 0x36, 417: 0x36, 421: 0x32, 425: 0x37, 429: 0x38,
        433: 0x36, 437: 0x32, 441: 0x36, 445: 0x32, 449: 0x37, 453: 0x38, 461: 0x36, 469: 0x36, 473: 0x36, 477: 0x36, 481: 0x32, 485: 0x36}
# M43 (433 = 409 + M43, 437 = 373 + M43): their power-on's reset reason is labelled. RSTSTAT bits 0 ... 7 (decode.py's
# names); bit 10 = LCKEN, the reset on lockup armed by M43b - it reads 1 after any reset but a power-on, and names no
# cause. A power-on that began with a watchdog or a lockup reset is a LOOK: a fault or a hang ended the one before.
M43_BUILDS = (433, 437, 441, 445, 449, 453, 461, 469, 473, 477, 481, 485)
SS_BUILDS = (477, 481, 485)      # M44: the start path's counts in the extension page's last free field (offset 252)
RESET_NAMES = ['power-on', 'master reset', 'software', 'LOCKUP', 'flash ECC', 'WATCHDOG', 'clock loss', 'RAM parity']


def reset_label(v):
    names = [RESET_NAMES[i] for i in range(8) if v & (1 << i)]
    txt = '0x%04X: %s' % (v, ', '.join(names) if names else 'no cause recorded')
    if v & 0x400:
        txt += '; bit 10 = reset on lockup armed (M43b; set after any reset but a power-on, not a cause)'
    return txt, bool(v & 0x28)
# M42: the recording images' pass rules (the hub's ruling after the critic's round 8, 2026-12-09; re-set from the
# timing chain, research/foc/l2-isr-budget-2026-12-09.md): against the BASE's own maxima read on the stand the same day
# (--base-irq), us; the two handlers' sum inside one period; the watchdog gap; the free stack
# the image review's addendum (research/code-review-m42-2026-12-09.md, 2026-12-09), for every recording image (417 ...
# 429 and the M43 generation's 441 ... 453): whole us, as the readings are. irq0_max at most B0 + 5, exactly B0 + 5 a
# LOOK (the workload once more on both, noted), from B0 + 6 a FAIL; irq1_max at most B1 + 1 for both images; B0 / B1
# read on the base after two workloads
IRQ0_ADD_L2 = 5
IRQ1_ADD_L2 = 1
IRQ_SUM_L2 = 39             # irq0_max + irq1_max at most 39
IRQ0_HALL_L2 = 21.4         # image 1, a glitch-preempted hall front with a freeze (the hub): up to this with hall errors
                            # in the ride is expected, a LOOK, not a fail
WDT_GAP_L2 = 392            # the longest watchdog gap: the value at most 392 cycles of 30.5 us (11.96 ms)
STACK_FREE_L2 = 300         # bytes
# the M43 generation's recording images: 441 / 445 = L2 on 433 / 437, 449 / 453 = L2H on them
L2_M43 = (441, 445, 449, 453)
L2_IMG1 = (417, 421, 441, 445)          # the L2 record (slots); the others carry the hall cure's counters
L2_ON_409 = (417, 425, 441, 449)
# 409 (M41): q above the level 900 by more than 385's margin (650 -> 715) is read as 385's: a margin finding with the
# ramp-down seen and no trip, a fail otherwise [est: the margin is 385's, not measured at 900]
Q_MAX_409 = 965
PED_IN_409 = 6000           # 30 s of pedalling in force: the pedals acted (405's rule)
# the stand of 2026-12-08 08:05 on 373, T-a (research/foc/stand-build373-2026-12-08/README.md)
STAND373 = dict(in_force=3980, bind=53, acted=262, ff_passes=40, ff_taken=round(43.8 * 256), q_max_counts=576.6, fall_max=2)
# hall errors (motor.c hall_pattern_error_counter: a repeated pattern or one out of the forward sequence): no rule, a
# "look at this" mark above every power-on of the 24 pitstop dumps of 2026-12-04 ... 07 (hub ruling 2026-12-08). Road
# 604 ... 3,029 an hour (78's first power-on after its flash 6,523 an hour, but 298 in all), stand 72 ... 339
ERPS_RATIO_MAX = 1.15       # 401: kfit.py's speed-band rule, the same number
# 373: the stand (about 08:05-08:15) and the ride (back 11:29) in one power-on hold three hours or more of powered time
# (review of 9d66d09: "none negative" passes for any real ride, so the one power-on is checked, and said when it is not)
STAND_RIDE_MIN_MS = 3 * 3600 * 1000
NOT_ONE = '*** NOT VERIFIED: STAND AND RIDE MAY BE DIFFERENT POWER-ONS ***'
HALL_LOOK_COUNT = 300
HALL_LOOK_RATE = 3100
E_NAMES = {1: 'motor not init (every power-on)', 2: 'E02 torque sensor', 4: 'E03 cadence sensor', 8: 'E04 motor blocked',
           16: 'E05 throttle', 32: 'fatal / undervoltage', 64: 'E07 overcurrent', 128: 'E08 speed sensor'}


def display_no(gen):
    """the record number the display shows: diag.c diag_gen_byte, ((gen - 1) mod 255) + 1"""
    return ((gen - 1) % 255) + 1 if gen else 0


def ints(v):
    return [int(x) for x in re.findall(r'-?\d+', v)]


class Section:
    def __init__(self, title):
        self.title = title
        self.f = {}
        self.lines = []

    def i(self, key, n=0):
        return ints(self.f[key])[n]

    def has(self, key):
        return key in self.f


def parse(text):
    """decode.py's text -> [Section]: split at its 72 '=' lines; 'key = value' lines (two spaces in) by key, the first
    of each"""
    out, cur = [], None
    for line in text.splitlines():
        if line == '=' * 72:
            cur = None
            continue
        if cur is None:
            cur = Section(line)
            out.append(cur)
            continue
        cur.lines.append(line)
        m = re.match(r'^  ([a-z_0-9]+(?:\[\d+\])*) = (.*)$', line)
        if m and m.group(1) not in cur.f:
            cur.f[m.group(1)] = m.group(2)
        if line.startswith('  trip_valid: '):
            cur.f['trip_valid'] = line.split(': ', 1)[1]
        if line.startswith('  ext_valid: '):
            cur.f['ext_valid'] = line.split(': ', 1)[1]
        if line.startswith('  valid: '):
            cur.f['valid'] = line.split(': ', 1)[1]
    return out


def identity(path):
    b = open(path, 'rb').read()
    k = b.find(MARK)
    if k < 0:
        return None
    e = k
    while e < len(b) and 32 <= b[e] < 127:
        e += 1
    return b[k:e].decode('ascii')


class Report:
    def __init__(self):
        self.fails = []
        self.asks = []
        self.banner = None      # 373: printed first and again before the last line

    def line(self, word, item, value, must=None):
        print('  %-5s %s: %s%s' % (word, item, value, ('  (must: %s)' % must) if must else ''))
        if word == 'FAIL':
            self.fails.append(item)
        if word == 'ASK':
            self.asks.append(item)

    def check(self, ok, item, value, must):
        self.line('PASS' if ok else 'FAIL', item, value, must)
        return ok

    def ask(self, item, value):
        self.line('ASK', item, value)

    def read(self, item, value):
        self.line('READ', item, value)


def load(dumpdir):
    paths = {k: os.path.join(dumpdir, k + '.bin') for k in ('ident', 'flash_region', 'flash_low')}
    missing = [p for p in paths.values() if not os.path.isfile(p)]
    if missing:
        raise SystemExit('ride_check: ERROR - not in the dump: %s' % ', '.join(missing))
    r = subprocess.run([sys.executable, DECODE, paths['flash_region'], '--low', paths['flash_low']],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    low = open(paths['flash_low'], 'rb').read()
    return identity(paths['ident']), r.stdout, parse(r.stdout), low


def summaries(secs):
    """{session: the newest valid ride record of it}"""
    out = {}
    for s in secs:
        if s.title.startswith('ride summary, place') and s.f.get('valid', '').startswith('YES') and s.has('session'):
            k = s.i('session')
            if k not in out or s.i('gen') > out[k].i('gen'):
                out[k] = s
    return out


def trip_pages(secs, low):
    """{session: (trip page section, its form byte)} of the pages that check"""
    out = {}
    for s in secs:
        m = re.match(r'trip page place (\d) ', s.title)
        if m and s.f.get('trip_valid') == 'YES' and s.has('trip_session'):
            out[s.i('trip_session')] = (s, low[256 * int(m.group(1)) + TRIP_FORM_OFFSET])
    return out


def errors_word(state_or, faults_or):
    bad = [E_NAMES[b] for b in sorted(E_NAMES) if b != 1 and state_or & b]
    if faults_or & 1:
        bad.append('latched phase-current fault')
    if faults_or & 2:
        bad.append('fast battery-current trip')
    return bad


def common(rep, ride, ident, summ, sessions):
    want = 'build=%d variant=%s' % (ride, EXPECT[ride])
    rep.check(ident is not None and (want + ' ') in (ident + ' '), 'identity on the controller (ident.bin)',
              ident or 'none found', want)
    for k in sessions:
        r = summ.get(k)
        if r is None:
            rep.check(False, 'ride record of session %d' % k, 'none in the dump', 'present')
            continue
        rep.check(r.i('build_id') == ride, 'record build, session %d' % k, r.i('build_id'), ride)
        if ride in M43_BUILDS:
            txt, fault = reset_label(r.i('reset_reason'))
            rep.line('LOOK' if fault else 'READ', 'reset reason, session %d' % k, txt + (
                ' - this power-on began after a WATCHDOG or LOCKUP reset: read the fault mark (hubmon2.py mark) before'
                ' the power is switched off; not a fail by itself' if fault else ''))
        e = errors_word(r.i('system_state_or'), r.i('faults_or'))
        rep.check(not e, 'errors, session %d' % k, ', '.join(e) or 'none (system_state_or %d, faults_or %d)'
                  % (r.i('system_state_or'), r.i('faults_or')), 'none')
        rep.check(r.i('trip_count') == 0, 'phase trips (ride record), session %d' % k, r.i('trip_count'), 0)
        n, hours = r.i('hall_errors'), r.i('powered_ms') / 3.6e6
        rate = n / hours if hours else 0.0
        look = n > HALL_LOOK_COUNT and rate > HALL_LOOK_RATE
        rep.line('LOOK' if look else 'READ', 'hall errors, session %d' % k, '%d, %.0f an hour over %.1f min powered (past'
                 ' power-ons: road 604 ... 3,029 an hour, stand 72 ... 339; never both above %d and %d an hour%s)'
                 % (n, rate, r.i('powered_ms') / 60000.0, HALL_LOOK_COUNT, HALL_LOOK_RATE,
                    ' - THIS ONE IS: look at it, not a fail' if look else ''))


def start_safe(rep, secs, summ, sessions):
    """M44 (477 / 481): the start path's counts of each session, from its extension page written with the record's Save
    (diag_store.c: ext_start_safe = the belt's events, the failed starts). A count above 0 is never silent: LOOK (a
    failed start or the belt's 3rd event also ends in the fatal error, which the errors row FAILs)"""
    for k in sessions:
        r = summ.get(k)
        pages = [s for s in secs if s.title.startswith('extension page ') and s.f.get('ext_valid') == 'YES'
                 and s.has('ext_session') and s.i('ext_session') == k and s.has('ext_start_safe')]
        if not pages:
            rep.read('start path (M44), session %d' % k, 'no extension page of this session in the dump (the Save writes it'
                     ' at standstill only): the counts are not known - hubmon2 status shows them live')
            continue
        x = max(pages, key=lambda s: s.i('ext_gen'))
        belt, failed = (int(v) for v in x.f['ext_start_safe'].split())
        when = 'at record %d' % display_no(x.i('ext_gen'))
        if r is not None and x.i('ext_gen') != r.i('gen'):
            when += ' (an older Save than the newest record %d)' % display_no(r.i('gen'))
        txt = 'the belt stopped the bridge %d time(s), %d start(s) failed, %s' % (belt, failed, when)
        if belt or failed:
            rep.line('LOOK', 'start path (M44), session %d' % k, txt + ' - THE WINDOW OR A START FAILURE HAPPENED: report'
                     ' it with the dump; not a fail by itself')
        else:
            rep.read('start path (M44), session %d' % k, txt)


def page_common(rep, ride, k, tp):
    if tp is None:
        rep.check(False, 'trip page of session %d' % k, 'none that checks in flash_low', 'form 0x%02X, valid' % FORM[ride])
        return None
    s, form = tp
    rep.check(form == FORM[ride], 'trip page form, session %d' % k, '0x%02X (valid, record number %d on the display)'
              % (form, display_no(s.i('trip_gen'))), '0x%02X' % FORM[ride])
    rep.check(s.i('trip_count') == 0, 'phase trips (trip page), session %d' % k, s.i('trip_count'), 0)
    if s.has('tq_latch'):
        rep.check(s.i('tq_latch') == 0, 'tq_latch, session %d' % k, s.i('tq_latch'), 0)
    return s


def newest(summ, session):
    if session is not None:
        return session
    return max(summ, key=lambda k: summ[k].i('gen')) if summ else None


def ride385(rep, a, ident, summ, trips):
    k = newest(summ, a.session)
    print('ride 385 (reg-rel-limit-650), session %s' % k)
    common(rep, 385, ident, summ, [k])
    s = page_common(rep, 385, k, trips.get(k))
    if s is None:
        return
    rep.check(s.i('tq_level_used') == 650 and s.i('tq_path') == 2, 'level in force, path', 'level %d, path %d'
              % (s.i('tq_level_used'), s.i('tq_path')), 'level 650, path 2 (mode 2: tq_acted above 0, below)')
    bind = s.i('tq_bind')
    rep.check(bind > 0 and s.i('tq_acted') > 0 and s.i('tq_down') > 0, 'tq_bind, tq_acted, tq_down',
              '%d, %d, %d' % (bind, s.i('tq_acted'), s.i('tq_down')), 'each above 0')
    if bind == 0:
        print('        (tq_bind 0 does not count against the image: the pulls stayed under 650 - ride it again with your'
              ' usual hills)')
    q = s.i('tq_q_max') / 8.0
    qv = '%.1f counts (raw %d) at %d erps' % (q, s.i('tq_q_max'), s.i('tq_q_max_erps'))
    # the page (hub ruling 2026-12-08, after 373's read-out): above 715 with the law's ramp-down seen (down > 0) and no
    # phase trip anywhere in the power-on is a margin finding, not a fault - the ride still counts
    rr = summ.get(k)
    no_trip = (s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0 and s.i('trip_count') == 0
               and (rr is None or rr.i('trip_count') == 0))
    if q > 715 and s.i('tq_down') > 0 and no_trip:
        rep.line('LOOK', 'tq_q_max', qv + ' - above 715 with down %d and no phase trip: A MARGIN FINDING (how far a pull'
                 ' ran past 650 before the ramp-down caught it), not a fault; the ride still counts' % s.i('tq_down'))
    else:
        rep.check(q <= 715, 'tq_q_max', qv, '715 or less (above 715 only with down above 0 and no phase trip: LOOK)')
    rep.check(s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0, 'phase trips in force / within 250 ms of binding',
              '%d / %d' % (s.i('tq_trips_in'), s.i('tq_trips_bind')), '0 / 0')
    r = summ.get(k)
    if r is not None:
        p = ints(r.f['peak_all'])
        rep.check(max(p) < 1300, 'phase peaks', ' / '.join(map(str, p)), 'under 1,300')
        rep.ask('the Save at the end', 'the display said "Saved hh:mm" with record %d? (the newest record of session %d);'
                ' drive on %.1f s of %.1f s powered: does it cover the whole ride?'
                % (display_no(r.i('gen')), k, r.i('passes_on') * PASS_S, r.i('powered_ms') / 1000.0))
    rep.ask('the Save pressed while rolling', '"Not saved: hold a brake", and no record number raised by it')
    rep.ask("rider's word", 'smooth')


def ride405(rep, a, ident, summ, trips):
    k = newest(summ, a.session)
    print('ride 405 (reg-rel-limit-rec), session %s' % k)
    common(rep, 405, ident, summ, [k])
    s = page_common(rep, 405, k, trips.get(k))
    if s is None:
        return
    rep.check(s.i('tq_acted') == 0, 'tq_acted (the law only recorded: mode 1)', s.i('tq_acted'), 0)
    r = summ.get(k)
    if r is not None and r.i('gen') == s.i('trip_gen') and r.i('passes'):
        x = s.i('ped_passes') / float(r.i('passes'))
        rep.check(0.9 <= x <= 1.1, 'ped_passes', '%d = %.1f s, %.0f %% of the power-on\'s passes up to the same save'
                  % (s.i('ped_passes'), s.i('ped_passes') * PASS_S, 100 * x), 'about the time with the bike on: 90 ... 110 %')
    else:
        rep.read('ped_passes', '%d = %.1f s (the ride record of another save: compare by hand with the time on)'
                 % (s.i('ped_passes'), s.i('ped_passes') * PASS_S))
    rep.check(s.i('ped_in') > 6000, 'ped_in', '%d (%.1f s pedalling in force)' % (s.i('ped_in'), s.i('ped_in') * PASS_S),
              'above 6,000')
    rep.check(s.i('ped_free_still') > 1000, 'ped_free_still', '%d (%.1f s)' % (s.i('ped_free_still'),
              s.i('ped_free_still') * PASS_S), 'above 1,000; with ped_in it is not yet proof of the stops')
    rep.ask('the five brake-free stops', 'ridden as on the page (a bike parked switched on, no brake, counts in'
            ' ped_free_still too)')
    if r is not None:
        rep.ask('the Save at the end', '"Saved hh:mm" with record %d? (the newest record of session %d)'
                % (display_no(r.i('gen')), k))
    g = [ln.strip() for ln in s.lines if "the gate's item 2" in ln]
    if g:
        rep.read('the gate (results, not conditions)', g[0].split('): ', 1)[-1])


def ride409(rep, a, ident, summ, trips, build=409):
    """M41: 373 with the law in mode 3 at power-on (Power mode's pedals act through it; the lever is 373's ceiling at
    900) and 405's pedal record (form 0x36). The record carries no mode byte: mode 3 for the whole power-on is read from
    ped_passes (counted only in modes 1 / 3) against the ride record's passes up to the same save."""
    k = newest(summ, a.session)
    print('ride %d (%s), session %s' % (build, EXPECT[build], k))
    common(rep, build, ident, summ, [k])
    s = page_common(rep, build, k, trips.get(k))
    if s is None:
        return
    rep.check(s.i('tq_path') == 2 and s.i('tq_level_used') <= 900, 'path, level in force',
              'path %d, level %d at the last pass in force' % (s.i('tq_path'), s.i('tq_level_used')),
              'path 2, level 900 or less (the pedals\' level: min(demand, 900, 500 + 7 x erps); the lever\'s: 900)')
    r = summ.get(k)
    if r is not None and r.i('gen') == s.i('trip_gen') and r.i('passes'):
        x = s.i('ped_passes') / float(r.i('passes'))
        rep.check(0.9 <= x <= 1.1, 'the law in mode 3 all the power-on (ped_passes)', '%d = %.1f s, %.0f %% of the power-on\'s'
                  ' passes up to the same save' % (s.i('ped_passes'), s.i('ped_passes') * PASS_S, 100 * x),
                  '90 ... 110 % (0: not a real power-on - mode 0, the experiment did not run)')
    else:
        rep.read('ped_passes', '%d = %.1f s (the ride record of another save: compare by hand with the time on)'
                 % (s.i('ped_passes'), s.i('ped_passes') * PASS_S))
    rep.check(s.i('ped_in') > PED_IN_409, 'the pedals acted (ped_in)', '%d (%.1f s pedalling in force)'
              % (s.i('ped_in'), s.i('ped_in') * PASS_S), 'above %d (30 s; only in Power mode)' % PED_IN_409)
    q = s.i('tq_q_max') / 8.0
    qv = '%.1f counts (raw %d) at %d erps' % (q, s.i('tq_q_max'), s.i('tq_q_max_erps'))
    no_trip = (s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0 and s.i('trip_count') == 0
               and (r is None or r.i('trip_count') == 0))
    if q > Q_MAX_409 and s.i('tq_down') > 0 and no_trip:
        rep.line('LOOK', 'tq_q_max', qv + ' - above %d with down %d and no phase trip: A MARGIN FINDING, not a fault; the'
                 ' ride still counts' % (Q_MAX_409, s.i('tq_down')))
    else:
        rep.check(q <= Q_MAX_409, 'tq_q_max', qv, '%d or less (above only with down above 0 and no phase trip: LOOK)'
                  % Q_MAX_409)
    rep.check(s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0, 'phase trips in force / within 250 ms of binding',
              '%d / %d' % (s.i('tq_trips_in'), s.i('tq_trips_bind')), '0 / 0')
    if r is not None:
        p = ints(r.f['peak_all'])
        rep.check(max(p) < 1300, 'phase peaks', ' / '.join(map(str, p)), 'under 1,300')
    ped_in = s.i('ped_in')
    rep.read('the law (pedals and lever)', 'in force %.1f s, binding %.1f s, ramping down %.1f s, acted %.3f s; the lever'
             ' in command %.1f s' % (s.i('tq_in_force') * PASS_S, s.i('tq_bind') * PASS_S, s.i('tq_down') * PASS_S,
                                     s.i('tq_acted') / 1000.0, s.i('tq_thr_on') * PASS_S))
    rep.read('the pedals\' leg', 'binding in %d, ramping down in %d of %d pedal passes (%.1f %% / %.2f %%); q above the'
             ' demand at most %d (under 50 erps) / %d counts, %d passes over 100 above'
             % (s.i('ped_bind'), s.i('ped_down'), ped_in, 100.0 * s.i('ped_bind') / ped_in if ped_in else 0,
                100.0 * s.i('ped_down') / ped_in if ped_in else 0, s.i('ped_dq_max_lo'), s.i('ped_dq_max_hi'),
                s.i('ped_dq_over')))
    rep.read('a demand after the cranks', 'with the cranks still over 250 ms %d passes, cadence 0 %d, the longest %d ms after'
             ' the last crank edge; chances (no brake, cranks still) %d passes' % (s.i('ped_dem_still'), s.i('ped_dem_cad0'),
                                                                                    s.i('ped_hold_max'), s.i('ped_free_still')))
    rep.ask('ridden in Power mode', 'the experiment acts only there; and an M click to the other mode felt as 369 (no'
            ' ceiling)?')
    if r is not None:
        rep.ask('the Save at the end', '"Saved hh:mm" with record %d? (the newest record of session %d); drive on %.1f s'
                ' of %.1f s powered' % (display_no(r.i('gen')), k, r.i('passes_on') * PASS_S, r.i('powered_ms') / 1000.0))
    if build == 461:    # M47: the law limits only the excess - the questions of the hub's ride page for 461
        rep.ask("rider's word", 'the push after a coast answered as on 373 (no 1-2 s catch)? level 10 helps? the start kick'
                ' felt (known: as 373)? steady assist weaker than 373?')
    elif build in (469, 473, 477, 485):  # M47 F1: 461's questions, and the protection 373 gave (473: + the recorder; 477: + M44 / M49)
        rep.ask("rider's word", 'the push after a coast answered as on 373 (no 1-2 s catch)? level 10 helps? the start kick'
                ' felt (known: as 373)? steady assist weaker than 373? the kerb / a firm push felt as on 373?')
    else:
        rep.ask("rider's word", 'smooth; steady assist weaker than usual (up to about 15 %) is to be noted, not a fault')


def ride_base373(rep, a, ident, summ, trips, build):
    """M42: 421 / 429 carry 373's law as it was ridden (mode 2 from a power-on, path 2, level 900, the lever a plain
    ceiling): its rows as a ride with a table - 409's, without the pedal leg (373 has no pedal record)."""
    k = newest(summ, a.session)
    print('ride %d (%s), session %s' % (build, EXPECT[build], k))
    common(rep, build, ident, summ, [k])
    s = page_common(rep, build, k, trips.get(k))
    if s is None:
        return
    r = summ.get(k)
    rep.check(s.i('tq_path') == 2 and s.i('tq_level_used') <= 900, 'path, level in force',
              'path %d, level %d at the last pass in force' % (s.i('tq_path'), s.i('tq_level_used')), 'path 2, level 900 or less')
    q = s.i('tq_q_max') / 8.0
    qv = '%.1f counts (raw %d) at %d erps' % (q, s.i('tq_q_max'), s.i('tq_q_max_erps'))
    no_trip = (s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0 and s.i('trip_count') == 0
               and (r is None or r.i('trip_count') == 0))
    if q > Q_MAX_409 and s.i('tq_down') > 0 and no_trip:
        rep.line('LOOK', 'tq_q_max', qv + ' - above %d with down %d and no phase trip: A MARGIN FINDING, not a fault; the'
                 ' ride still counts' % (Q_MAX_409, s.i('tq_down')))
    else:
        rep.check(q <= Q_MAX_409, 'tq_q_max', qv, '%d or less (above only with down above 0 and no phase trip: LOOK)'
                  % Q_MAX_409)
    rep.check(s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0, 'phase trips in force / within 250 ms of binding',
              '%d / %d' % (s.i('tq_trips_in'), s.i('tq_trips_bind')), '0 / 0')
    if r is not None:
        p = ints(r.f['peak_all'])
        rep.check(max(p) < 1300, 'phase peaks', ' / '.join(map(str, p)), 'under 1,300')
    rep.read('the law', 'in force %.1f s, binding %.1f s, ramping down %.1f s, acted %.3f s; the lever in command %.1f s'
             % (s.i('tq_in_force') * PASS_S, s.i('tq_bind') * PASS_S, s.i('tq_down') * PASS_S, s.i('tq_acted') / 1000.0,
                s.i('tq_thr_on') * PASS_S))
    if r is not None:
        rep.ask('the Save at the end', '"Saved hh:mm" with record %d? (the newest record of session %d); drive on %.1f s'
                ' of %.1f s powered' % (display_no(r.i('gen')), k, r.i('passes_on') * PASS_S, r.i('powered_ms') / 1000.0))
    rep.ask("rider's word", 'smooth; it rode as 373')


def l2_slots(secs):
    """M42: the capture slots that hold an L2 event: [(slot number, section, its fields)]"""
    out = []
    for s in secs:
        m = re.match(r'slot (\d) ', s.title)
        if not m:
            continue
        f = {}
        for ln in s.lines:
            x = re.search(r'L2 EVENT \(form 0x4C32\): build (\d+)', ln)
            if x:
                f['build'] = int(x.group(1))
            x = re.search(r'score (-?\d+) counts.*erps (\d+)', ln)
            if x:
                f['score'], f['erps'] = int(x.group(1)), int(x.group(2))
            x = re.search(r'pass (\d+) \(([\d.]+) s after the power-on\)  ms (\d+)  power-on (\d+)', ln)
            if x:
                f['t_s'], f['poweron'] = float(x.group(2)), int(x.group(4))
            x = re.search(r'kept record rejected at a start \(since the power-on\): (\d+)', ln)
            if x:
                f['kept_rej'] = int(x.group(1))
            x = re.search(r'nearest to the header\'s means: angle from record ([-+]\d)', ln)
            if x:
                f['nearest'] = int(x.group(1))
        if 'build' in f:
            out.append((int(m.group(1)), s, f))
    return out


def ride_l2(rep, a, ident, summ, trips, secs, build):
    """M42: the recording images. The base's rows (409's for 417 / 425; 373's for 421 / 429), the interrupt maxima the
    stand's pass rule names, then image 1's L2 slots (417 / 421) or image 2's hall cure counters (425 / 429)."""
    if build in L2_ON_409:
        ride409(rep, a, ident, summ, trips, build)
    else:
        ride_base373(rep, a, ident, summ, trips, build)
    k = newest(summ, a.session)
    r = summ.get(k)
    if r is not None:
        i0, i1 = r.i('irq0_max'), r.i('irq1_max')
        if a.base_irq is None:
            rep.read('irq0_max (us), session %d' % k, i0)
            rep.read('irq1_max (us), session %d' % k, i1)
            rep.ask('the base\'s maxima', 'irq0_max / irq1_max of the base read on the stand that day after two'
                    ' workloads: give --base-irq B0,B1 for the rules (irq0_max <= B0 + %d, B0 + %d a LOOK;'
                    ' irq1_max <= B1 + %d)' % (IRQ0_ADD_L2, IRQ0_ADD_L2, IRQ1_ADD_L2))
        else:
            b0, b1 = a.base_irq
            hall = r.i('hall_errors') if r.has('hall_errors') else 0
            if i0 < b0 + IRQ0_ADD_L2:
                rep.check(True, 'irq0_max (us), session %d' % k, i0, '%d or less (the base\'s %d + %d)'
                          % (b0 + IRQ0_ADD_L2, b0, IRQ0_ADD_L2))
            elif i0 == b0 + IRQ0_ADD_L2:
                rep.line('LOOK', 'irq0_max (us), session %d' % k, '%d = the base\'s %d + %d exactly: run the workload once'
                         ' more on both images and note it (from + %d the base goes back on)'
                         % (i0, b0, IRQ0_ADD_L2, IRQ0_ADD_L2 + 1))
            elif build in L2_IMG1 and hall > 0 and i0 <= IRQ0_HALL_L2:
                rep.line('LOOK', 'irq0_max (us), session %d' % k, '%d with %d hall errors in the ride: a glitch-preempted'
                         ' front with a freeze reads about 21.4 (expected, not a fail)' % (i0, hall))
            else:
                rep.check(False, 'irq0_max (us), session %d' % k, i0, '%d or less (the base\'s %d + %d; from + %d the'
                          ' base goes back on)%s' % (b0 + IRQ0_ADD_L2, b0, IRQ0_ADD_L2, IRQ0_ADD_L2 + 1,
                                                    '; with hall errors up to 21.4' if build in L2_IMG1 else ''))
            rep.check(i1 <= b1 + IRQ1_ADD_L2, 'irq1_max (us), session %d' % k, i1, '%d or less (the base\'s %d + %d)'
                      % (b1 + IRQ1_ADD_L2, b1, IRQ1_ADD_L2))
        rep.check(i0 + i1 <= IRQ_SUM_L2, 'irq0_max + irq1_max (us), session %d' % k, i0 + i1,
                  '%d or less (the two handlers inside one 52.5 us period)' % IRQ_SUM_L2)
        if r.has('wdt_gap_max'):
            rep.check(r.i('wdt_gap_max') <= WDT_GAP_L2, 'watchdog gap, session %d' % k, '%d cycles (%.2f ms)'
                      % (r.i('wdt_gap_max'), r.i('wdt_gap_max') / 32.768), '%d cycles or less' % WDT_GAP_L2)
        else:
            rep.check(False, 'watchdog gap, session %d' % k, 'not in the record', 'wdt_gap_max in the ride record')
        rep.check(r.i('stack_free') >= STACK_FREE_L2, 'stack_free, session %d' % k, '%d bytes' % r.i('stack_free'),
                  '%d or more' % STACK_FREE_L2)
    if build in L2_IMG1:
        slots = l2_slots(secs)
        if not slots:
            rep.read('L2 event', 'none saved: no pass met the trigger above the floor (150), or no Save came after it. The'
                     ' rate histogram is saved only with an event: with none it is in RAM only (l2_ram) - read it'
                     ' before the power-off')
        for n, s, f in slots:
            rep.check(s.f.get('valid', '').startswith('YES') and f['build'] == build, 'L2 slot %d' % n,
                      'build %d, %s' % (f['build'], 'valid' if s.f.get('valid', '').startswith('YES') else 'NOT VALID'),
                      'valid, build %d' % build)
            rep.read('L2 event in slot %d' % n, 'score %d counts at %d erps, %.2f s after power-on %d of the record'
                     % (f.get('score', 0), f.get('erps', 0), f.get('t_s', 0.0), f.get('poweron', 0)))
            kr = f.get('kept_rej')
            rep.line('LOOK' if kr else 'READ', 'kept record rejected, slot %d' % n, 'not printed' if kr is None else
                     ('%d: a start found the marker with a selector out of range; the record was re-initialised' % kr
                      if kr else '0'))
            rep.check(f.get('nearest') == 0, 'the pairing, slot %d' % n, 'nearest shift %+d' % f['nearest']
                      if 'nearest' in f else 'not printed', 'shift +0 (the record\'s own angle nearest the pass means)')
        if slots:
            rep.ask('which ride', 'slot 0 holds the newest power-on\'s best event, slot 1 the best that beat it; is the'
                    ' event this ride\'s? (its time after the power-on against the ride)')
    else:
        tp = trips.get(k)
        hl = [ln for ln in (tp[0].lines if tp else []) if 'hall cure, would have fired' in ln]
        if hl:
            rep.read('hall cure, would have fired', hl[0].split(': ', 1)[1])
            # the hub: no rule-2 count with assist asked on a clean run (no hall error in the ride)
            m2 = re.search(r'rule 2 \(early front\) (\d+) / (\d+)', hl[0])
            hall = r.i('hall_errors') if (r is not None and r.has('hall_errors')) else None
            if m2 and hall == 0:
                rep.check(int(m2.group(2)) == 0, 'rule 2 with assist asked (a clean run: 0 hall errors)', m2.group(2), '0')
            elif m2:
                rep.read('rule 2 with assist asked', '%s (%s hall errors in the ride: the clean-run rule does not apply)'
                         % (m2.group(2), hall if hall is not None else 'no record of'))
            else:
                rep.check(False, 'rule 2 with assist asked', 'not printed', 'decode.py\'s hall cure line')
        else:
            rep.check(False, 'hall cure counters (trip page)', 'not in the page', 'form 0x%02X with its 14 bytes' % FORM[build])


def ride401(rep, a, ident, summ, trips, text):
    frozen = sorted(k for k, (s, form) in trips.items() if form == 0x35 and s.has('k_frozen') and s.i('k_frozen') == 1)
    print('ride 401 (reg-rel-limit-k), frozen k pages of sessions %s' % frozen)
    rep.check(len(trips) == 2 and len(frozen) == 2 and all(f == 0x35 for _, f in trips.values()),
              'trip pages', '%d that check: %s' % (len(trips), ', '.join('session %d form 0x%02X%s' % (
                  k, f, ' FROZEN' if k in frozen else ' not frozen') for k, (s, f) in sorted(trips.items()))),
              'two, form 0x35, both valid, both FROZEN')
    if len(frozen) != 2:
        return
    p1, p2 = frozen
    rep.check(p2 == p1 + 1, 'consecutive sessions', '%d, %d' % (p1, p2), 'consecutive (a power-cycle between the parts)')
    common(rep, 401, ident, summ, [p1, p2])
    sec = {}
    for k, name in ((p1, 'Part 1'), (p2, 'Part 2')):
        s = page_common(rep, 401, k, trips[k])
        sec[k] = s
        n = s.i('k_n')
        rep.check(n >= 6000, '%s k_n' % name, '%d (%.1f s summed)' % (n, n * PASS_S), 'at least 6,000')
        em = s.i('k_s_em')
        rel = 100.0 * s.i('k_s_rel') / em if em else None
        rep.check(rel is not None and abs(rel) < 1.0, '%s s_rel / s_em' % name,
                  '%.2f %%' % rel if rel is not None else 's_em 0', 'under 1 %')
    b = {k: sec[k].i('k_batt_sum') / float(sec[k].i('k_n')) if sec[k].i('k_n') else 0.0 for k in (p1, p2)}
    e = {k: sec[k].i('k_erps_sum') / float(sec[k].i('k_n')) if sec[k].i('k_n') else 0.0 for k in (p1, p2)}
    rep.check(b[p2] > 0 and b[p1] >= 1.3 * b[p2], 'mean battery current', 'Part 1 %.1f, Part 2 %.1f steps (%.2f x)'
              % (b[p1], b[p2], b[p1] / b[p2] if b[p2] else 0), 'Part 1 at least 1.3 x Part 2')
    # kfit's own rule (kfit.py: "the two mean speeds differ by over 15 %"): the faster at most 1.15 x the slower
    # (review of 9d66d09: the rule "within 15 % of Part 1's" let a Part 1 15 ... 17.6 % faster pass where kfit refuses)
    e_lo, e_hi = sorted((e[p1], e[p2]))
    rep.check(e_lo > 0 and e_hi <= ERPS_RATIO_MAX * e_lo, 'mean erps', 'Part 1 %.1f, Part 2 %.1f (the faster %.1f %% above'
              ' the slower)' % (e[p1], e[p2], 100 * (e_hi / e_lo - 1) if e_lo else 0),
              'the faster at most 15 % above the slower (kfit\'s rule)')
    rep.ask('the record numbers', 'noted at "Saved": Part 1 %d, Part 2 %d?' % (display_no(sec[p1].i('trip_gen')),
                                                                            display_no(sec[p2].i('trip_gen'))))
    rep.ask('BMS Ah', 'noted at each point of the page')
    with tempfile.NamedTemporaryFile('w', suffix='.txt', prefix='ride_check.', delete=False) as t:
        t.write(text)
    try:
        r = subprocess.run([sys.executable, KFIT, t.name, '--sessions', str(p1), str(p2)], stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True)
    finally:
        os.unlink(t.name)
    print('  kfit (results, not conditions for the ride):')
    for ln in r.stdout.splitlines():
        print('    ' + ln)


def ride373(rep, a, ident, summ, trips):
    s373 = sorted(k for k, r in summ.items() if r.i('build_id') == 373)
    stand = None if (a.no_stand or not s373) else (a.stand_session if a.stand_session is not None else s373[0])
    # one power-on? exactly one 373 session long enough to hold both, and it is the one the counts come out of
    covering = [k for k in s373 if summ[k].i('powered_ms') >= STAND_RIDE_MIN_MS]
    one = stand is not None and covering == [stand]
    if stand is not None and not one:
        rep.banner = NOT_ONE
        print(NOT_ONE)
    print('ride 373 (reg-rel-limit-on), 2026-12-08: the chain slips about 11:08 (a report: READ lines; PASS / FAIL only'
          ' for what Ivan reported - no cut-out, no error)')
    print('  power-ons in the dump (ride records):')
    for k in sorted(summ):
        r = summ[k]
        print('    session %d: build %d, record %d, powered %.1f min, drive on %.1f min, trips %d, hall errors %d,'
              ' system_state_or %d' % (k, r.i('build_id'), display_no(r.i('gen')), r.i('powered_ms') / 60000.0,
                                      r.i('passes_on') * PASS_S / 60, r.i('trip_count'), r.i('hall_errors'),
                                      r.i('system_state_or')))
    if not s373:
        rep.check(False, 'a ride record of build 373', 'none', 'present')
        return
    if stand is not None:
        print('  the stand\'s power-on: session %d (%s); its counts are taken out of that session\'s law record'
              % (stand, 'given' if a.stand_session is not None else 'ASSUMED: the first 373 power-on in the dump - flashed'
                 ' 08:05, power-cycled once, no power-cycle between the stand and the ride; --stand-session N or'
                 ' --no-stand to change'))
        print('  one power-on for the stand and the ride: %s' % (
            'VERIFIED as far as the record can - session %d is the only 373 power-on with %.1f h or more powered (%.2f h)'
            % (stand, STAND_RIDE_MIN_MS / 3600000.0, summ[stand].i('powered_ms') / 3600000.0) if one else
            'NOT VERIFIED - 373 power-ons with %.1f h or more powered: %s (want exactly session %d); every value with the'
            ' stand taken out is GROSS OR NET UNKNOWN' % (STAND_RIDE_MIN_MS / 3600000.0,
                                                           ', '.join(str(k) for k in covering) or 'none', stand)))
    common(rep, 373, ident, summ, s373)
    for k in s373:
        tp = trips.get(k)
        print('  session %d:' % k)
        s = page_common(rep, 373, k, tp)
        if s is None:
            continue
        sub = STAND373 if k == stand else dict((x, 0) for x in STAND373)
        net = dict(in_force=s.i('tq_in_force') - sub['in_force'], bind=s.i('tq_bind') - sub['bind'],
                   acted=s.i('tq_acted') - sub['acted'], ff_passes=s.i('tq_ff_passes') - sub['ff_passes'],
                   ff_taken=s.i('tq_ff_taken') - sub['ff_taken'])
        if k == stand:
            rep.check(all(v >= 0 for v in net.values()), 'the stand\'s counts inside this record',
                      'net in force %d, bind %d, acted %d, ff passes %d, ff taken %d' % (net['in_force'], net['bind'],
                       net['acted'], net['ff_passes'], net['ff_taken']),
                      'none negative (else this is not the stand\'s power-on)')
        unk = '' if one else ' [GROSS OR NET UNKNOWN]'
        tag = ('' if k != stand else ' (the ride alone: the stand\'s taken out)' if one else
               ' (GROSS OR NET UNKNOWN: the stand\'s taken out, one power-on not verified)')
        rep.read('law in force%s' % tag, '%.1f s; binding %d passes (%.1f s); acted %.3f s; down %d passes'
                 % (net['in_force'] * PASS_S, net['bind'], net['bind'] * PASS_S, net['acted'] / 1000.0, s.i('tq_down')))
        rep.read('feed-forward%s' % tag, '%d passes, %.1f duty steps taken' % (net['ff_passes'], net['ff_taken'] / 256.0))
        o = ints(s.f['tq_over'])
        rep.read('over the bands', 'at or above 500 counts %.1f s (the stand\'s share not recorded); at or above 900'
                 ' (over_2) %.1f s (the stand never reached 900: all the ride\'s)' % (o[0] * PASS_S, o[-1] * PASS_S))
        q = s.i('tq_q_max') / 8.0
        rep.read('q max', '%.1f counts at %d erps%s' % (q, s.i('tq_q_max_erps'),
                 (' - above the stand\'s %.1f: the ride\'s' % STAND373['q_max_counts'] if q > STAND373['q_max_counts']
                  else ' - not above the stand\'s %.1f: may be the stand\'s' % STAND373['q_max_counts']) + unk if k == stand else ''))
        fm = s.i('tq_fall_max')
        rep.read('fall_max', '%d erps in 5 ms%s' % (fm, (' - above the stand\'s %d: the ride\'s' % STAND373['fall_max']
                 if fm > STAND373['fall_max'] else ' - not above the stand\'s %d' % STAND373['fall_max']) + unk if k == stand else ''))
        rep.read('law level used / path', '%d / %d (the level was set back to 900 after the stand)'
                 % (s.i('tq_level_used'), s.i('tq_path')))
        rep.check(s.i('tq_trips_in') == 0 and s.i('tq_trips_bind') == 0, 'phase trips in force / within 250 ms of'
                  ' binding', '%d / %d' % (s.i('tq_trips_in'), s.i('tq_trips_bind')), '0 / 0 (no cut-out reported)')
        if s.has('tq_grade_ms_over'):
            rep.read('graded record (stand and ride)', 'ms_over %d, ms_above %s, over_max %d, step_max %d, gain %d'
                     % (s.i('tq_grade_ms_over'), s.f.get('tq_grade_ms_above', '-'), s.i('tq_grade_over_max'),
                        s.i('tq_grade_step_max'), s.i('tq_grade_gain')))
        if s.has('rel_events'):
            rep.read('release regime', 'events %d, r_min %.1f deg, given up %d / %d' % (s.i('rel_events'),
                     s.i('rel_r_min') * 360.0 / 65536, s.i('rel_gave_up_min'), s.i('rel_gave_up_time')))
        for ln in s.lines:
            m = re.match(r'^  trip_e\[(\d)\] = (\d+) ', ln)
            if m:
                ms = int(m.group(2))
                mins = 8 * 60 + 5 + ms // 60000         # whole minutes: no float truncation
                rep.read('trip log entry %s' % m.group(1), 'at %.3f s since power-on%s' % (ms / 1000.0, (
                    ' (about %02d:%02d if power-on was 08:05)' % (mins // 60, mins % 60)) + unk if k == stand else ''))
        r = summ[k]
        rep.read('phase peaks (stand and ride)', 'peak_all %s; samples per band %s: %s' % (
            r.f['peak_all'], '/'.join(['650-800', '800-1200', '1200-1400', '1400-1600', '1600-1800', '1800+']),
            r.f.get('peak_count', '-')))
        rep.read('volt_max / erps_max', '%d / %d' % (r.i('volt_max'), r.i('erps_max')))


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dumpdir')
    ap.add_argument('--ride', type=int, required=True, choices=sorted(EXPECT))
    ap.add_argument('--session', type=int, help='385 / 405 / 409 / 417 ...: the ride\'s power-on (default: the newest that saved)')
    ap.add_argument('--stand-session', type=int, help='373: the stand\'s power-on (default: the first 373 one)')
    ap.add_argument('--no-stand', action='store_true', help='373: take no stand counts out')
    ap.add_argument('--base-irq', type=lambda v: tuple(int(x) for x in v.split(',')), metavar='B0,B1',
                    help='417 / 421 / 425 / 429 (441 / 445 / 449 / 453: after two workloads): the base\'s irq0_max,irq1_max read on the stand that day')
    a = ap.parse_args(argv[1:])
    ident, text, secs, low = load(a.dumpdir)
    summ = summaries(secs)
    trips = trip_pages(secs, low)
    if not summ:
        print('ride_check: ERROR - no valid ride record in the dump (decode.py said:)')
        print('\n'.join(text.splitlines()[:20]))
        return 2
    rep = Report()
    if a.ride == 385:
        ride385(rep, a, ident, summ, trips)
    elif a.ride == 405:
        ride405(rep, a, ident, summ, trips)
    elif a.ride == 401:
        ride401(rep, a, ident, summ, trips, text)
    elif a.ride in (409, 413, 433, 461, 469, 473, 477, 485):
        ride409(rep, a, ident, summ, trips, a.ride)      # 413: 409 with start3 0, the same rows; 433: 409 + M43; 461: 433 + M47; 469: 461 + F1; 473: 469 + M48; 477: 469 + M44 / M49; 485: 477 + M48
    elif a.ride in (437, 481):
        ride_base373(rep, a, ident, summ, trips, a.ride)  # 437: 373 + M43, 373's law as a ride with a table; 481: 437 + M44 / M49
    elif a.ride in (417, 421, 425, 429) + L2_M43:
        ride_l2(rep, a, ident, summ, trips, secs, a.ride)
    else:
        ride373(rep, a, ident, summ, trips)
    if a.ride in SS_BUILDS:
        start_safe(rep, secs, summ, [newest(summ, a.session)])
    if a.ride == 373:
        if rep.banner:
            print(rep.banner)
        print('ride_check 373: %s' % ('no cut-out, no error, the law not latched, as reported' if not rep.fails else
                                       'NOT AS REPORTED - ' + '; '.join(rep.fails)))
    else:
        print('ride_check %d: %s%s' % (a.ride, 'the record items PASS - the ride counts if the rider\'s items agree'
                                        if not rep.fails else 'DOES NOT COUNT - FAIL: ' + '; '.join(rep.fails),
                                        ('; ASK: ' + '; '.join(rep.asks)) if rep.asks else ''))
    return 1 if rep.fails else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
