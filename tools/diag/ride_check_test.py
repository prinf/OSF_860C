#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""ride_check_test.py - ride_check.py on synthetic dumps (make test). Each dump is built here byte by byte (ride records
version 3 with their checksum, trip pages of form 0x32 / 0x35 / 0x36 with theirs, an identity), decoded by decode.py as a
real one would be; each rule of each ride is driven to PASS and to FAIL. Prints "ride_check_test: ALL OK" or the
failures."""
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from decode import crc16, SUM_MAGIC, TRIP_MAGIC  # noqa: E402

FAILS = []


def record(session, gen, build, powered_ms=1800000, passes=360000, passes_on=200000, hall=40, state_or=1, faults_or=0,
           peaks=(900, 950, 1000), peak_count=(500, 20, 0, 0, 0, 0), trip_count=0):
    b = bytearray(768)
    struct.pack_into('<IHHIII', b, 0, SUM_MAGIC, 3, build, powered_ms, passes, passes_on)
    struct.pack_into('<HHH', b, 48, 530, 585, 330)
    struct.pack_into('<H', b, 292, hall)
    b[301], b[302] = state_or, faults_or
    struct.pack_into('<3H', b, 304, *peaks)
    struct.pack_into('<6I', b, 320, *peak_count)
    struct.pack_into('<IIH', b, 680, session, gen, 1)
    b[707] = trip_count
    struct.pack_into('<H', b, 766, crc16(bytes(b[:766])))
    return bytes(b)


def trip_page(session, gen, form, trips=(), tq=None, ped=None, ksum=None, latch=0, grade=(0, 0, 0, 0, 0), rel=(0, 0, 0, 0, 0)):
    """tq: dict of the law's record (tq_lim.h, the M28 layout at +140); ped: the 0x36 pedal record; ksum: the 0x35 sums"""
    t = dict(in_force=0, bind=0, down=0, o0=0, o2=0, q_max=0, q_erps=0, trips_bind=0, trips_in=0, level=900, acted=0,
             ff_taken=0, ff_passes=0, fall_max=0, path=2)
    t.update(tq or {})
    b = bytearray(256)
    struct.pack_into('<IIIBB', b, 0, TRIP_MAGIC, session, gen, len(trips), len(trips) % 8)
    for i, ms in enumerate(trips):
        struct.pack_into('<HHHBBBBBBbB', b, 16 + 14 * i, ms & 0xFFFF, ms >> 16, 150, 200, 60, 100, 120, 0, 0, 0, 180)
    struct.pack_into('<hBBhHBBBB', b, 128, 0, 0, 0, rel[0], rel[1], rel[2], rel[3], rel[4], 0)
    struct.pack_into('<IIIIHHIHBBHBBBBH', b, 140, t['in_force'], t['bind'], t['down'], t['o0'], 0, 0, t['o2'], t['q_max'],
                     t['q_erps'], 0, 0, 0, 0, t['trips_bind'], t['trips_in'], t['level'])
    struct.pack_into('<IIHBBBB', b, 176, t['acted'], t['ff_taken'], t['ff_passes'], t['fall_max'], t['path'], 21, 16)
    b[190] = form
    struct.pack_into('<IHHB', b, 191, *grade[:4])
    b[200] = latch
    struct.pack_into('<H', b, 201, grade[4])
    end = 203
    if ped is not None:
        p = dict(passes=360000, ped_in=20000, down=100, bind=500, dq_over=0, lo=50, hi=60, still=0, cad0=0, hold=100, free=2000)
        p.update(ped)
        struct.pack_into('<IIIIIhhHHHH', b, 203, p['passes'], p['ped_in'], p['down'], p['bind'], p['dq_over'], p['lo'],
                         p['hi'], p['still'], p['cad0'], p['hold'], p['free'])
        end = 235
    if ksum is not None:
        k = dict(s_in=10 ** 12, s_em=10 ** 11, s_cu=10 ** 12, s_rel=10 ** 8, n=36000, batt=3600000, erps=5400000, frozen=1)
        k.update(ksum)
        struct.pack_into('<QqQqIIII', b, 203, k['s_in'], k['s_em'], k['s_cu'], k['s_rel'], k['n'], k['batt'], k['erps'], 0)
        b[251] = k['frozen']
        end = 252
    struct.pack_into('<H', b, 14, crc16(bytes(b[:14]) + bytes(b[16:128]) + bytes(b[132:end])))
    return bytes(b)


def dump(d, ident, records, pages):
    os.makedirs(d, exist_ok=True)
    i = bytearray(b'\xff' * 0x2400)
    s = ident.encode() + b'\0'
    i[0x1770:0x1770 + len(s)] = s
    open(os.path.join(d, 'ident.bin'), 'wb').write(i)
    r = bytearray(b'\xff' * 0x5000)
    for place, rec in enumerate(records):
        r[0x4200 + 768 * place:0x4200 + 768 * (place + 1)] = rec
    open(os.path.join(d, 'flash_region.bin'), 'wb').write(r)
    low = bytearray(b'\xff' * 0x400)
    for place, pg in enumerate(pages):
        low[256 * place:256 * (place + 1)] = pg
    open(os.path.join(d, 'flash_low.bin'), 'wb').write(low)


def run(d, *args):
    r = subprocess.run([sys.executable, os.path.join(HERE, 'ride_check.py'), d] + list(args), stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, universal_newlines=True)
    return r.returncode, r.stdout


def expect(name, d, args, rc, has=(), hasnot=()):
    got, out = run(d, *args)
    bad = []
    if got != rc:
        bad.append('exit %d (want %d)' % (got, rc))
    bad += ['no line with "%s"' % h for h in has if h not in out]
    bad += ['a line with "%s"' % h for h in hasnot if h in out]
    if bad:
        FAILS.append(name)
        print('FAIL %s: %s\n%s' % (name, '; '.join(bad), out))


def ident(build, variant):
    return 'OSF860C-DIAG build=%d variant=%s wheel_speed=sensor torque_law=x' % (build, variant)


def t385(base):
    good = dict(in_force=40000, bind=3000, down=50, acted=4000, level=650, q_max=700 * 8, q_erps=120)
    def mk(name, tq=None, rec=None, idt=None, latch=0, trips=()):
        d = os.path.join(base, name)
        t = dict(good)
        t.update(tq or {})
        rr = dict(trip_count=len(trips))
        rr.update(rec or {})
        dump(d, idt or ident(385, 'reg-rel-limit-650'), [record(7, 20, 385, **rr), record(6, 18, 385)],
             [trip_page(7, 20, 0x32, trips=trips, tq=t, latch=latch), trip_page(6, 18, 0x32, tq=good)])
        return d
    expect('385 good', mk('g'), ['--ride', '385'], 0, ['PASS  level in force, path: level 650, path 2',
           'PASS  tq_q_max: 700.0 counts', 'ASK   the Save at the end: the display said "Saved hh:mm" with record 20',
           'ride_check 385: the record items PASS'])
    # the page after 373's read-out: above 715 with down > 0 and no trip is a LOOK (margin), the ride counts
    expect('385 q over 715, down, no trip', mk('q', tq=dict(q_max=716 * 8)), ['--ride', '385'], 0,
           ['LOOK  tq_q_max: 716.0 counts', 'A MARGIN FINDING', 'the record items PASS'], ['FAIL  tq_q_max'])
    expect('385 q 715 passes', mk('q715', tq=dict(q_max=715 * 8)), ['--ride', '385'], 0, ['PASS  tq_q_max: 715.0 counts'],
           ['LOOK  tq_q_max'])
    expect('385 q over 715, down 0', mk('q0', tq=dict(q_max=716 * 8, down=0)), ['--ride', '385'], 1,
           ['FAIL  tq_q_max: 716.0'], ['LOOK  tq_q_max'])
    expect('385 q over 715, a trip after binding', mk('qt', tq=dict(q_max=716 * 8, trips_bind=1)), ['--ride', '385'], 1,
           ['FAIL  tq_q_max: 716.0'], ['LOOK  tq_q_max'])
    expect('385 q over 715, a trip in the record', mk('qr', tq=dict(q_max=716 * 8), trips=(5000,)), ['--ride', '385'], 1,
           ['FAIL  tq_q_max: 716.0'], ['LOOK  tq_q_max'])
    expect('385 q over 715, a trip in the ride record only', mk('qrr', tq=dict(q_max=716 * 8), rec=dict(trip_count=1)),
           ['--ride', '385'], 1, ['FAIL  tq_q_max: 716.0'], ['LOOK  tq_q_max'])
    expect('385 level 900', mk('l', tq=dict(level=900)), ['--ride', '385'], 1, ['FAIL  level in force, path: level 900'])
    expect('385 path 1', mk('p', tq=dict(path=1)), ['--ride', '385'], 1, ['FAIL  level in force, path: level 650, path 1'])
    expect('385 no binding', mk('b', tq=dict(bind=0)), ['--ride', '385'], 1, ['FAIL  tq_bind, tq_acted, tq_down: 0,',
           'ride it again with your usual hills'])
    expect('385 down 0', mk('dn', tq=dict(down=0)), ['--ride', '385'], 1, ['FAIL  tq_bind, tq_acted, tq_down: 3000, 4000, 0'])
    expect('385 trip bind', mk('tb', tq=dict(trips_bind=1)), ['--ride', '385'], 1, ['FAIL  phase trips in force / within 250 ms of binding: 0 / 1'])
    expect('385 peak 1300', mk('pk', rec=dict(peaks=(900, 1300, 1000))), ['--ride', '385'], 1, ['FAIL  phase peaks: 900 / 1300 / 1000'])
    expect('385 a trip', mk('tr', trips=(123456,)), ['--ride', '385'], 1, ['FAIL  phase trips (ride record), session 7: 1',
           'FAIL  phase trips (trip page), session 7: 1'])
    expect('385 E04', mk('e4', rec=dict(state_or=1 | 8)), ['--ride', '385'], 1, ['FAIL  errors, session 7: E04 motor blocked'])
    expect('385 E07', mk('e7', rec=dict(state_or=64, faults_or=2)), ['--ride', '385'], 1,
           ['FAIL  errors, session 7: E07 overcurrent, fast battery-current trip'])
    expect('385 latch', mk('la', latch=1), ['--ride', '385'], 1, ['FAIL  tq_latch, session 7: 1'])
    expect('385 identity', mk('id', idt=ident(373, 'reg-rel-limit-on')), ['--ride', '385'], 1,
           ['FAIL  identity on the controller (ident.bin)'])
    expect('385 build 3850 is not 385', mk('id2', idt=ident(3850, 'reg-rel-limit-650')), ['--ride', '385'], 1,
           ['FAIL  identity on the controller'])
    expect('385 hall errors read only', mk('h', rec=dict(hall=1500)), ['--ride', '385'], 0, ['READ  hall errors, session 7: 1500, 3000 an hour'])
    expect('385 hall errors look', mk('h2', rec=dict(hall=1600)), ['--ride', '385'], 0,
           ['LOOK  hall errors, session 7: 1600, 3200 an hour', 'THIS ONE IS: look at it, not a fail', 'the record items PASS'])
    expect('385 hall errors few', mk('h3', rec=dict(hall=300, powered_ms=60000)), ['--ride', '385'], 0,
           ['READ  hall errors, session 7: 300, 18000 an hour'])
    expect('385 --session', mk('s'), ['--ride', '385', '--session', '6'], 0, ['session 6', 'PASS  trip page form, session 6: 0x32'])


def t405(base):
    def mk(name, ped=None, tq=None, form=0x36, rec=None):
        d = os.path.join(base, name)
        dump(d, ident(405, 'reg-rel-limit-rec'), [record(9, 30, 405, **(rec or {}))],
             [trip_page(9, 30, form, tq=dict(dict(level=900), **(tq or {})), ped=dict(ped or {}) if form == 0x36 else None)])
        return d
    expect('405 good', mk('g'), ['--ride', '405'], 0, ['PASS  ped_passes: 360000 = 1800.0 s, 100 %', 'PASS  ped_in: 20000',
           'PASS  ped_free_still: 2000', 'ASK   the five brake-free stops', 'READ  the gate (results, not conditions)',
           'ride_check 405: the record items PASS'])
    expect('405 ped_in 6000', mk('pi', ped=dict(ped_in=6000)), ['--ride', '405'], 1, ['FAIL  ped_in: 6000'])
    expect('405 free_still 1000', mk('fs', ped=dict(free=1000)), ['--ride', '405'], 1, ['FAIL  ped_free_still: 1000'])
    expect('405 acted', mk('ac', tq=dict(acted=5)), ['--ride', '405'], 1, ['FAIL  tq_acted (the law only recorded: mode 1): 5'])
    expect('405 ped_passes short', mk('pp', ped=dict(passes=300000)), ['--ride', '405'], 1, ['FAIL  ped_passes: 300000'])
    expect('405 ped_passes 90 %', mk('p9', ped=dict(passes=324000)), ['--ride', '405'], 0, ['PASS  ped_passes: 324000'])
    expect('405 form 0x32', mk('f', form=0x32), ['--ride', '405'], 1, ['FAIL  trip page form, session 9: 0x32'])


def t409(base):
    good = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)
    def mk(name, ped=None, tq=None, form=0x36, rec=None, latch=0, idt=None, build=409):
        d = os.path.join(base, name)
        dump(d, idt or ident(409, 'reg-rel-limit-ped'), [record(11, 40, build, **(rec or {}))],
             [trip_page(11, 40, form, tq=dict(good, **(tq or {})), latch=latch,
                        ped=dict(ped or {}) if form == 0x36 else None)])
        return d
    expect('409 good', mk('g'), ['--ride', '409'], 0, ['PASS  path, level in force: path 2, level 700',
           'PASS  the law in mode 3 all the power-on (ped_passes): 360000', 'PASS  the pedals acted (ped_in): 20000',
           'PASS  tq_q_max: 880.0 counts', 'READ  the law (pedals and lever): in force 200.0 s',
           "READ  the pedals' leg: binding in 500, ramping down in 100 of 20000", 'READ  a demand after the cranks',
           'ASK   ridden in Power mode', 'ride_check 409: the record items PASS'])
    expect('409 not mode 3 (no power-on reset)', mk('m0', ped=dict(passes=0, ped_in=0)), ['--ride', '409'], 1,
           ['FAIL  the law in mode 3 all the power-on (ped_passes): 0', 'FAIL  the pedals acted (ped_in): 0'])
    expect('409 pedals not in force (not Power mode)', mk('pi', ped=dict(ped_in=6000)), ['--ride', '409'], 1,
           ['FAIL  the pedals acted (ped_in): 6000'])
    expect('409 level 901', mk('l', tq=dict(level=901)), ['--ride', '409'], 1, ['FAIL  path, level in force: path 2, level 901'])
    expect('409 path 1', mk('p', tq=dict(path=1)), ['--ride', '409'], 1, ['FAIL  path, level in force: path 1'])
    expect('409 q 965 passes', mk('q', tq=dict(q_max=965 * 8)), ['--ride', '409'], 0, ['PASS  tq_q_max: 965.0'])
    expect('409 q over 965, down, no trip', mk('q2', tq=dict(q_max=966 * 8)), ['--ride', '409'], 0,
           ['LOOK  tq_q_max: 966.0', 'A MARGIN FINDING'], ['FAIL  tq_q_max'])
    expect('409 q over 965, down 0', mk('q3', tq=dict(q_max=966 * 8, down=0)), ['--ride', '409'], 1, ['FAIL  tq_q_max: 966.0'])
    expect('409 q over 965, a trip in the ride record', mk('q4', tq=dict(q_max=966 * 8), rec=dict(trip_count=1)),
           ['--ride', '409'], 1, ['FAIL  tq_q_max: 966.0'])
    expect('409 trip bind', mk('tb', tq=dict(trips_bind=1)), ['--ride', '409'], 1,
           ['FAIL  phase trips in force / within 250 ms of binding: 0 / 1'])
    expect('409 latch', mk('la', latch=1), ['--ride', '409'], 1, ['FAIL  tq_latch, session 11: 1'])
    expect('409 peak 1300', mk('pk', rec=dict(peaks=(900, 1300, 1000))), ['--ride', '409'], 1, ['FAIL  phase peaks'])
    expect('409 form 0x32', mk('f', form=0x32), ['--ride', '409'], 1, ['FAIL  trip page form, session 11: 0x32'])
    expect('409 identity 405', mk('id', idt=ident(405, 'reg-rel-limit-rec')), ['--ride', '409'], 1,
           ['FAIL  identity on the controller'])
    expect('409 record of 405', mk('rb', build=405), ['--ride', '409'], 1, ['FAIL  record build, session 11: 405'])
    expect('413 good', mk('g413', idt=ident(413, 'reg-rel-limit-ped0'), build=413), ['--ride', '413'], 0,
           ['ride 413 (reg-rel-limit-ped0)', 'PASS  the pedals acted (ped_in): 20000', 'ride_check 413: the record items PASS'])
    expect('413 is not 409', mk('i413'), ['--ride', '413'], 1, ['FAIL  identity on the controller', 'FAIL  record build, session 11: 409'])


def t401(base):
    def mk(name, k1=None, k2=None, s=(4, 5), extra=None):
        d = os.path.join(base, name)
        a = dict(n=36000, batt=3600000, erps=5400000, s_em=10 ** 11, s_rel=10 ** 8)
        b = dict(n=36000, batt=1800000, erps=5300000, s_em=6 * 10 ** 10, s_rel=-10 ** 8)
        a.update(k1 or {})
        b.update(k2 or {})
        dump(d, ident(401, 'reg-rel-limit-k'), [record(s[0], 11, 401), record(s[1], 13, 401)] + (extra or []),
             [trip_page(s[0], 11, 0x35, ksum=a), trip_page(s[1], 13, 0x35, ksum=b)])
        return d
    expect('401 good', mk('g'), ['--ride', '401'], 0, ['PASS  trip pages: 2 that check: session 4 form 0x35 FROZEN, session 5'
           ' form 0x35 FROZEN', 'PASS  consecutive sessions: 4, 5', 'PASS  mean battery current: Part 1 100.0, Part 2 50.0 steps',
           'PASS  mean erps: Part 1 150.0, Part 2 147.2', 'ASK   the record numbers: noted at "Saved": Part 1 11, Part 2 13?',
           'kfit (results, not conditions for the ride):', 'RESULT:', 'ride_check 401: the record items PASS'])
    expect('401 Part 2 not frozen', mk('nf', k2=dict(frozen=0)), ['--ride', '401'], 1, ['FAIL  trip pages: 2 that check:'
           ' session 4 form 0x35 FROZEN, session 5 form 0x35 not frozen'], ['kfit (results'])
    expect('401 sessions apart', mk('gap', s=(4, 6)), ['--ride', '401'], 1, ['FAIL  consecutive sessions: 4, 6'])
    expect('401 ratio 1.2', mk('r', k2=dict(batt=3000000)), ['--ride', '401'], 1, ['FAIL  mean battery current: Part 1 100.0,'
           ' Part 2 83.3 steps (1.20 x)'])
    expect('401 erps 16 % apart', mk('e', k2=dict(erps=4500000)), ['--ride', '401'], 1, ['FAIL  mean erps: Part 1 150.0, Part 2 125.0'])
    # review of 9d66d09: kfit's rule (the faster at most 1.15 x the slower), the old "of Part 1's" passed this one
    expect('401 Part 1 16 % faster', mk('e16', k2=dict(erps=4655172)), ['--ride', '401'], 1,
           ['FAIL  mean erps: Part 1 150.0, Part 2 129.3 (the faster 16.0 % above the slower)', 'two mean speeds differ by over 15'])
    expect('401 Part 2 15 % faster', mk('e15', k2=dict(erps=6210000)), ['--ride', '401'], 0,
           ['PASS  mean erps: Part 1 150.0, Part 2 172.5 (the faster 15.0 % above the slower)'])
    expect('401 k_n short', mk('n', k1=dict(n=5999, batt=599900, erps=899850)), ['--ride', '401'], 1, ['FAIL  Part 1 k_n: 5999'])
    expect('401 s_rel 1 %', mk('sr', k1=dict(s_rel=10 ** 9)), ['--ride', '401'], 1, ['FAIL  Part 1 s_rel / s_em: 1.00 %'])
    expect('401 s_rel -1 %', mk('sr2', k2=dict(s_rel=-6 * 10 ** 8)), ['--ride', '401'], 1, ['FAIL  Part 2 s_rel / s_em: -1.00 %'])
    expect('401 display number', mk('dn', s=(4, 5)), ['--ride', '401'], 0, ['(valid, record number 13 on the display)'])


def t373(base):
    def mk(name, tq=None, trips=(), rec=None, latch=0, extra=(), extra_ids=()):
        d = os.path.join(base, name)
        t = dict(in_force=3980 + 20000, bind=53 + 1000, acted=262 + 3000, ff_passes=40 + 10, ff_taken=11213 + 2560,
                 o0=5000, o2=200, q_max=950 * 8, q_erps=140, fall_max=9, level=600, down=30)
        t.update(tq or {})
        rr = dict(trip_count=len(trips), powered_ms=11500000)
        rr.update(rec or {})
        dump(d, ident(373, 'reg-rel-limit-on'), [record(21, 50, 373, **rr), record(20, 47, 369)] + list(extra),
             [trip_page(21, 50, 0x32, trips=trips, tq=t, latch=latch, grade=(1200, 30, 400, 0, 15), rel=(-3000, 100, 4, 0, 0))]
             + [trip_page(r_s, r_g, 0x32) for r_s, r_g in ((x[0], x[1]) for x in extra_ids)])
        return d
    expect('373 good', mk('g'), ['--ride', '373'], 0, [
        'the stand\'s power-on: session 21 (ASSUMED', 'PASS  the stand\'s counts inside this record',
        'READ  law in force (the ride alone: the stand\'s taken out): 100.0 s; binding 1000 passes (5.0 s); acted 3.000 s; down 30',
        'READ  feed-forward (the ride alone: the stand\'s taken out): 10 passes, 10.0 duty steps taken',
        'at or above 900 (over_2) 1.0 s', 'READ  q max: 950.0 counts at 140 erps - above the stand\'s 576.6: the ride\'s',
        'READ  fall_max: 9 erps in 5 ms - above the stand\'s 2: the ride\'s', 'READ  graded record (stand and ride): ms_over 1200',
        'session 20: build 369', 'ride_check 373: no cut-out, no error, the law not latched, as reported',
        'one power-on for the stand and the ride: VERIFIED as far as the record can - session 21'], ['NOT VERIFIED', 'UNKNOWN'])
    # review of 9d66d09: the one power-on is checked; when it is not shown, said at the top and the bottom, net values marked
    nv = ['NOT VERIFIED: STAND AND RIDE MAY BE DIFFERENT POWER-ONS',
          'READ  law in force (GROSS OR NET UNKNOWN: the stand\'s taken out, one power-on not verified): 100.0 s',
          'READ  feed-forward (GROSS OR NET UNKNOWN', 'the stand\'s 576.6: the ride\'s [GROSS OR NET UNKNOWN]']
    expect('373 stand power-on too short', mk('sh', rec=dict(powered_ms=3 * 3600 * 1000 - 1)), ['--ride', '373'], 0,
           nv + ['with 3.0 h or more powered: none (want exactly session 21)'])
    expect('373 two long 373 power-ons', mk('two', extra=[record(22, 52, 373, powered_ms=11000000)], extra_ids=[(22, 52)]), ['--ride', '373'], 0,
           nv + ['with 3.0 h or more powered: 21, 22 (want exactly session 21)'])
    expect('373 the long one is not the stand\'s', mk('oth', extra=[record(19, 45, 373, powered_ms=600000)], extra_ids=[(19, 45)]),
           ['--ride', '373'], 1, ['with 3.0 h or more powered: 21 (want exactly session 19)', 'NOT VERIFIED: STAND',
                                  'FAIL  the stand\'s counts inside this record'])
    expect('373 given the long one', mk('giv', extra=[record(19, 45, 373, powered_ms=600000)], extra_ids=[(19, 45)]),
           ['--ride', '373', '--stand-session', '21'], 0, ['VERIFIED as far as the record can - session 21'], ['NOT VERIFIED'])
    d = mk('top', rec=dict(powered_ms=1800000))
    got, out = run(d, '--ride', '373')
    ls = out.splitlines()
    if not (ls and ls[0] == '*** NOT VERIFIED: STAND AND RIDE MAY BE DIFFERENT POWER-ONS ***' and len(ls) > 1
            and ls[-2] == ls[0] and out.count(ls[0]) == 2):
        FAILS.append('373 banner first and before the last line')
        print('FAIL 373 banner first and before the last line:\n' + out)
    expect('373 no stand', mk('ns'), ['--ride', '373', '--no-stand'], 0, ['READ  law in force: 119.9 s'],
           ['ASSUMED', 'NOT VERIFIED', 'VERIFIED'])
    expect('373 not the stand\'s power-on', mk('lo', tq=dict(in_force=100)), ['--ride', '373'], 1,
           ['FAIL  the stand\'s counts inside this record'])
    expect('373 a trip at 11:08', mk('t', trips=(10980000,)), ['--ride', '373'], 1,
           ['READ  trip log entry 0: at 10980.000 s since power-on (about 11:08 if power-on was 08:05)',
            'NOT AS REPORTED'])
    expect('373 latch', mk('la', latch=1), ['--ride', '373'], 1, ['FAIL  tq_latch, session 21: 1'])
    expect('373 E07', mk('e7', rec=dict(state_or=65)), ['--ride', '373'], 1, ['FAIL  errors, session 21: E07 overcurrent'])


def main():
    with tempfile.TemporaryDirectory(prefix='ride_check_test.') as base:
        t385(base)
        t405(base)
        t409(base)
        t401(base)
        t373(base)
        expect('missing file', os.path.join(base, 'nothing'), ['--ride', '385'], 1, ['ERROR - not in the dump'])
    print('ride_check_test: %s' % ('ALL OK' if not FAILS else '%d FAILED: %s' % (len(FAILS), '; '.join(FAILS))))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
