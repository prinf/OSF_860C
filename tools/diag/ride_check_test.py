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
from decode import crc16, SUM_MAGIC, TRIP_MAGIC, EXT_MAGIC, EXT_OFFSET  # noqa: E402

FAILS = []


def record(session, gen, build, powered_ms=1800000, passes=360000, passes_on=200000, hall=40, state_or=1, faults_or=0,
           peaks=(900, 950, 1000), peak_count=(500, 20, 0, 0, 0, 0), trip_count=0, irq=(15, 17), stack_free=400, wdt=200, reset=1):
    b = bytearray(768)
    struct.pack_into('<IHHIII', b, 0, SUM_MAGIC, 3, build, powered_ms, passes, passes_on)
    struct.pack_into('<HHH', b, 48, 530, 585, 330)
    struct.pack_into('<HHHH', b, 292, hall, irq[0], irq[1], stack_free)
    b[301], b[302] = state_or, faults_or
    struct.pack_into('<3H', b, 304, *peaks)
    struct.pack_into('<6I', b, 320, *peak_count)
    struct.pack_into('<IIH', b, 680, session, gen, reset)
    b[707] = trip_count
    struct.pack_into('<H', b, 740, wdt)           # wdt_gap_max, cycles of 30.5 us
    struct.pack_into('<H', b, 766, crc16(bytes(b[:766])))
    return bytes(b)


def trip_page(session, gen, form, trips=(), tq=None, ped=None, ksum=None, latch=0, grade=(0, 0, 0, 0, 0), rel=(0, 0, 0, 0, 0),
              l2h=None):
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
    if l2h is not None:                     # M42 image 2: the hall cure's counters behind the base's records
        struct.pack_into('<7H', b, end, *l2h)
        end += 14
    struct.pack_into('<H', b, 14, crc16(bytes(b[:14]) + bytes(b[16:128]) + bytes(b[132:end])))
    return bytes(b)


def ext_page(session, gen, start_safe=0):
    """an extension page (diag_ext_t) with no cells, the start path's counts at 252 (M44: belt low byte, failed high)"""
    b = bytearray(256)
    struct.pack_into('<III', b, 0, EXT_MAGIC, session, gen)
    struct.pack_into('<H', b, 252, start_safe)
    struct.pack_into('<H', b, 254, crc16(bytes(b[:254])))
    return b


def dump(d, ident, records, pages, slots=(), ext=None):
    os.makedirs(d, exist_ok=True)
    i = bytearray(b'\xff' * 0x2400)
    s = ident.encode() + b'\0'
    i[0x1770:0x1770 + len(s)] = s
    open(os.path.join(d, 'ident.bin'), 'wb').write(i)
    r = bytearray(b'\xff' * 0x5000)
    for place, rec in enumerate(records):
        r[0x4200 + 768 * place:0x4200 + 768 * (place + 1)] = rec
    for n, sb in slots:                     # M42: capture slots (33 pages each from 0x1000C000)
        r[n * 33 * 256:n * 33 * 256 + len(sb)] = sb
    if ext is not None:                     # extension place 0 (a reg image's)
        r[EXT_OFFSET:EXT_OFFSET + 256] = ext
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


def t_m43(base):
    """M43: 433 = 409 + M43 (409's rows), 437 = 373 + M43 (421's base rows); the reset reason labelled"""
    good = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)

    def mk(name, build, reset=1, idt=None, form=None):
        v = {433: 'reg-rel-limit-ped-m43', 437: 'reg-rel-limit-on-m43'}[build]
        f = form if form is not None else {433: 0x36, 437: 0x32}[build]
        d = os.path.join(base, name)
        dump(d, idt or ident(build, v), [record(11, 40, build, reset=reset)],
             [trip_page(11, 40, f, tq=dict(good), ped=dict() if f == 0x36 else None)])
        return d
    expect('433 good, a power-on', mk('m433', 433), ['--ride', '433'], 0, [
        'ride 433 (reg-rel-limit-ped-m43)', 'READ  reset reason, session 11: 0x0001: power-on',
        'PASS  path, level in force: path 2, level 700', 'ride_check 433: the record items PASS'], ['LOOK  reset reason'])
    expect('433 after a watchdog (bit 10 set)', mk('m433w', 433, reset=0x0420), ['--ride', '433'], 0, [
        'LOOK  reset reason, session 11: 0x0420: WATCHDOG; bit 10 = reset on lockup armed', 'hubmon2.py mark'])
    expect('433 after a lockup', mk('m433l', 433, reset=0x0408), ['--ride', '433'], 0, [
        'LOOK  reset reason, session 11: 0x0408: LOCKUP; bit 10'])
    expect('433 with 409\'s identity', mk('m433i', 433, idt=ident(409, 'reg-rel-limit-ped')), ['--ride', '433'], 1,
           ['FAIL  identity on the controller'])
    expect('433 record of 409', mk('m433r', 433), ['--ride', '409'], 1, ['FAIL  record build, session 11: 433'])
    expect('437 good', mk('m437', 437), ['--ride', '437'], 0, [
        'ride 437 (reg-rel-limit-on-m43)', 'READ  reset reason, session 11: 0x0001: power-on',
        'PASS  path, level in force: path 2', 'ride_check 437: the record items PASS'], ['ped_in'])
    expect('437 form 0x36', mk('m437f', 437, form=0x36), ['--ride', '437'], 1, ['FAIL  trip page form, session 11: 0x36'])


def t_m47(base):
    """M47: 461 = 433 with the law limiting only the excess - 409's rows, M43's reset reason, its own rider's word; 469 (F1) likewise"""
    good = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)

    def mk(name, idt=None, form=0x36):
        d = os.path.join(base, name)
        dump(d, idt or ident(461, 'reg-rel-limit-excess-m43'), [record(11, 40, 461, reset=1)],
             [trip_page(11, 40, form, tq=dict(good), ped=dict() if form == 0x36 else None)])
        return d
    expect('461 good, a power-on', mk('m461'), ['--ride', '461'], 0, [
        'ride 461 (reg-rel-limit-excess-m43)', 'READ  reset reason, session 11: 0x0001: power-on',
        'PASS  path, level in force: path 2, level 700', 'no 1-2 s catch', 'ride_check 461: the record items PASS'],
        ['LOOK  reset reason', 'up to about 15 %'])
    expect("461 with 433's identity", mk('m461i', idt=ident(433, 'reg-rel-limit-ped-m43')), ['--ride', '461'], 1,
           ['FAIL  identity on the controller'])
    expect('461 form 0x32', mk('m461f', form=0x32), ['--ride', '461'], 1, ['FAIL  trip page form, session 11: 0x32'])

    # M47 F1: 469 = 461, the drive never above 373's law - the same rows, its own rider's word
    def mk9(name, idt=None, form=0x36):
        d = os.path.join(base, name)
        dump(d, idt or ident(469, 'reg-rel-limit-excess373-m43'), [record(11, 40, 469, reset=1)],
             [trip_page(11, 40, form, tq=dict(good), ped=dict() if form == 0x36 else None)])
        return d
    expect('469 good, a power-on', mk9('m469'), ['--ride', '469'], 0, [
        'ride 469 (reg-rel-limit-excess373-m43)', 'READ  reset reason, session 11: 0x0001: power-on',
        'PASS  path, level in force: path 2, level 700', 'no 1-2 s catch', 'the kerb / a firm push felt as on 373',
        'ride_check 469: the record items PASS'],
        ['LOOK  reset reason', 'up to about 15 %'])
    expect("469 with 461's identity", mk9('m469i', idt=ident(461, 'reg-rel-limit-excess-m43')), ['--ride', '469'], 1,
           ['FAIL  identity on the controller'])
    expect('469 form 0x32', mk9('m469f', form=0x32), ['--ride', '469'], 1, ['FAIL  trip page form, session 11: 0x32'])


def t_m48(base):
    """M48: 473 = 469 plus the torque recorder - 469's rows, M43's reset reason, 469's rider's word"""
    good = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)

    def mk(name, idt=None, form=0x36):
        d = os.path.join(base, name)
        dump(d, idt or ident(473, 'reg-rel-tqrec-m43'), [record(11, 40, 473, reset=1)],
             [trip_page(11, 40, form, tq=dict(good), ped=dict() if form == 0x36 else None)])
        return d
    expect('473 good, a power-on', mk('m473'), ['--ride', '473'], 0, [
        'ride 473 (reg-rel-tqrec-m43)', 'READ  reset reason, session 11: 0x0001: power-on',
        'PASS  path, level in force: path 2, level 700', 'no 1-2 s catch', 'the kerb / a firm push felt as on 373',
        'ride_check 473: the record items PASS'],
        ['LOOK  reset reason', 'up to about 15 %'])
    expect("473 with 469's identity", mk('m473i', idt=ident(469, 'reg-rel-limit-excess373-m43')), ['--ride', '473'], 1,
           ['FAIL  identity on the controller'])
    expect('473 form 0x32', mk('m473f', form=0x32), ['--ride', '473'], 1, ['FAIL  trip page form, session 11: 0x32'])


def t_m44(base):
    """M44 + M49: 477 = 469 / 481 = 437 with the safe start path - the base's rows, and the start path's counts from the
    extension page (READ at 0, LOOK above 0, READ when the session has no extension page)"""
    good = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)

    def mk(name, build=477, idt=None, form=None, ss=0, ext=True, ext_gen=40):
        d = os.path.join(base, name)
        var = {477: 'reg-rel-limit-excess373-m44', 481: 'reg-rel-limit-on-m44'}[build]
        form = form or (0x36 if build == 477 else 0x32)
        tq = dict(good) if build == 477 else dict(good, level=900)
        dump(d, idt or ident(build, var), [record(11, 40, build, reset=1)],
             [trip_page(11, 40, form, tq=tq, ped=dict() if form == 0x36 else None)],
             ext=ext_page(11, ext_gen, ss) if ext else None)
        return d
    expect('477 good, counts 0', mk('m477'), ['--ride', '477'], 0, [
        'ride 477 (reg-rel-limit-excess373-m44)', 'READ  reset reason, session 11: 0x0001: power-on',
        'PASS  path, level in force: path 2, level 700', 'the kerb / a firm push felt as on 373',
        'READ  start path (M44), session 11: the belt stopped the bridge 0 time(s), 0 start(s) failed, at record 40',
        'ride_check 477: the record items PASS'], ['LOOK  start path', 'up to about 15 %'])
    expect('477 a belt event', mk('m477b', ss=0x0001), ['--ride', '477'], 0, [
        'LOOK  start path (M44), session 11: the belt stopped the bridge 1 time(s), 0 start(s) failed',
        'ride_check 477: the record items PASS'])
    expect('477 a failed start', mk('m477f', ss=0x0100), ['--ride', '477'], 0, [
        'LOOK  start path (M44), session 11: the belt stopped the bridge 0 time(s), 1 start(s) failed'])
    expect('477 an older Save', mk('m477o', ext_gen=39), ['--ride', '477'], 0, [
        'at record 39 (an older Save than the newest record 40)'])
    expect('477 no extension page', mk('m477n', ext=False), ['--ride', '477'], 0, [
        'READ  start path (M44), session 11: no extension page of this session'])
    expect("477 with 469's identity", mk('m477i', idt=ident(469, 'reg-rel-limit-excess373-m43')), ['--ride', '477'], 1,
           ['FAIL  identity on the controller'])
    expect('477 form 0x32', mk('m477x', form=0x32), ['--ride', '477'], 1, ['FAIL  trip page form, session 11: 0x32'])
    expect('481 good', mk('m481', build=481), ['--ride', '481'], 0, [
        'ride 481 (reg-rel-limit-on-m44)', 'PASS  path, level in force: path 2, level 900',
        'READ  start path (M44), session 11: the belt stopped the bridge 0 time(s)', 'ride_check 481: the record items PASS'])
    expect('481 belt 3, failed 2', mk('m481b', build=481, ss=0x0203), ['--ride', '481'], 0, [
        'LOOK  start path (M44), session 11: the belt stopped the bridge 3 time(s), 2 start(s) failed'])
    expect("481 with 437's identity", mk('m481i', build=481, idt=ident(437, 'reg-rel-limit-on-m43')), ['--ride', '481'], 1,
           ['FAIL  identity on the controller'])
    expect('469 shows no start path row', mk('m469s', idt=ident(469, 'reg-rel-limit-excess373-m43')), ['--ride', '469'], 1,
           [], ['start path (M44)'])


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


L2_REGION = os.path.join(HERE, 'l2st', 'region_l2.bin')     # store_test_l2 part 4's known slot (build 417, frz 100)
L2_REGION_SHIFT = os.path.join(HERE, 'l2st', 'region_l2_shift.bin')  # the same ring, its means made one cycle off


def l2_slot(build=417, means=None, slot=0, region=L2_REGION):
    """store_test_l2's known L2 slot (pairing nearest at shift 0; region L2_REGION_SHIFT: at -1), with another build or
    pass means, its checksum made again"""
    sb = bytearray(open(region, 'rb').read()[:33 * 256])
    struct.pack_into('<H', sb, 6, build)                    # the header: magic, version, build_id at 6 ... slot at 10
    sb[10] = slot
    if means is not None:
        struct.pack_into('<hh', sb, 212, *means)            # l2_evt_t id_mean, iq_mean at page byte 200 + 12
    crc = crc16(bytes(sb[256:256 * 15]), crc16(bytes(sb[:254])))
    struct.pack_into('<H', sb, 254, crc)
    return bytes(sb)


def t_l2_m43(base):
    """the M43 generation's recording images: 441 / 445 (L2 on 433 / 437), 449 / 453 (L2H on them); the addendum's
    whole-us rules (irq0 <= B0 + 5, exactly + 5 a LOOK; irq1 <= B1 + 1; gap <= 392 cycles)"""
    good409 = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)
    good373 = dict(in_force=40000, bind=3000, down=50, acted=4000, level=900, q_max=880 * 8, q_erps=120)
    variant = {441: 'reg-rel-l2-409-m43', 445: 'reg-rel-l2-373-m43', 449: 'reg-rel-l2h-409-m43', 453: 'reg-rel-l2h-373-m43'}
    form = {441: 0x36, 445: 0x32, 449: 0x37, 453: 0x38}

    def mk(name, build, rec=None, slots=None, l2h=(3, 40, 2, 9, 0, 1, 5)):
        d = os.path.join(base, name)
        f = form[build]
        dump(d, ident(build, variant[build]), [record(11, 40, build, **(rec or {}))],
             [trip_page(11, 40, f, tq=dict(good409 if build in (441, 449) else good373), ped={} if f in (0x36, 0x37) else None,
                        l2h=l2h if build in (449, 453) else None)],
             slots=[(0, l2_slot(build))] if (slots is None and build in (441, 445)) else (slots or []))
        return d
    bi = ['--base-irq', '15,17']
    expect('441 good', mk('g441', 441, rec=dict(irq=(19, 18))), ['--ride', '441'] + bi, 0, [
        'ride 441 (reg-rel-l2-409-m43)', 'READ  reset reason, session 11: 0x0001: power-on', 'PASS  the pedals acted (ped_in)',
        'PASS  irq0_max (us), session 11: 19', 'PASS  irq1_max (us), session 11: 18', 'PASS  irq0_max + irq1_max (us), session 11: 37',
        'PASS  watchdog gap, session 11: 200 cycles', 'PASS  stack_free, session 11: 400 bytes', 'PASS  L2 slot 0: build 441, valid',
        'ride_check 441: the record items PASS'])
    expect('441 irq0 exactly B0 + 5', mk('e441', 441, rec=dict(irq=(20, 17))), ['--ride', '441'] + bi, 0, [
        'LOOK  irq0_max (us), session 11: 20 = the base\'s 15 + 5 exactly: run the workload once more'])
    expect('441 irq0 B0 + 6, no hall error', mk('f441', 441, rec=dict(irq=(21, 17), hall=0)), ['--ride', '441'] + bi, 1, [
        'FAIL  irq0_max (us), session 11: 21'])
    expect('441 irq0 B0 + 6 with hall errors', mk('h441', 441, rec=dict(irq=(21, 17), hall=40)), ['--ride', '441'] + bi, 0, [
        'LOOK  irq0_max (us), session 11: 21 with 40 hall errors'])
    expect('441 slot of 417', mk('s441', 441, slots=[(0, l2_slot(417))]), ['--ride', '441'] + bi, 1,
           ['FAIL  L2 slot 0: build 417, valid'])
    expect('445 good', mk('g445', 445), ['--ride', '445'] + bi, 0, ['ride 445 (reg-rel-l2-373-m43)',
           'PASS  L2 slot 0: build 445', 'ride_check 445: the record items PASS'], ['ped_in'])
    expect('445 irq1 B1 + 2', mk('i445', 445, rec=dict(irq=(15, 19))), ['--ride', '445'] + bi, 1, ['FAIL  irq1_max (us), session 11: 19'])
    expect('449 irq1 B1 + 1 (425 had + 0.5)', mk('g449', 449, rec=dict(irq=(15, 18))), ['--ride', '449'] + bi, 0, [
        'ride 449 (reg-rel-l2h-409-m43)', 'PASS  irq1_max (us), session 11: 18', 'READ  hall cure, would have fired',
        'ride_check 449: the record items PASS'])
    expect('453 gap 392', mk('g453', 453, rec=dict(wdt=392)), ['--ride', '453'] + bi, 0, ['PASS  watchdog gap, session 11: 392 cycles'])
    expect('453 gap 393', mk('w453', 453, rec=dict(wdt=393)), ['--ride', '453'] + bi, 1, ['FAIL  watchdog gap, session 11: 393 cycles'])
    expect('453 after a watchdog reset', mk('r453', 453, rec=dict(reset=0x0420)), ['--ride', '453'] + bi, 0, [
        'LOOK  reset reason, session 11: 0x0420: WATCHDOG'])
    expect('453 no base maxima', mk('n453', 453), ['--ride', '453'], 0, ['after two workloads'])


def t_l2(base):
    """M42: 417 / 421 (image 1: the base's rows, the maxima, the L2 slots), 425 / 429 (image 2: the counters)"""
    good409 = dict(in_force=40000, bind=3000, down=50, acted=4000, level=700, q_max=880 * 8, q_erps=120)
    good373 = dict(in_force=40000, bind=3000, down=50, acted=4000, level=900, q_max=880 * 8, q_erps=120)
    variant = {417: 'reg-rel-l2-409', 421: 'reg-rel-l2-373', 425: 'reg-rel-l2h-409', 429: 'reg-rel-l2h-373'}
    form = {417: 0x36, 421: 0x32, 425: 0x37, 429: 0x38}
    def mk(name, build, rec=None, slots=None, l2h=(3, 40, 2, 9, 0, 1, 5), form_=None):
        d = os.path.join(base, name)
        b409 = build in (417, 425)
        f = form_ or form[build]
        dump(d, ident(build, variant[build]), [record(11, 40, build, **(rec or {}))],
             [trip_page(11, 40, f, tq=dict(good409 if b409 else good373), ped={} if f in (0x36, 0x37) else None,
                        l2h=l2h if build in (425, 429) else None)],
             slots=[(0, l2_slot(build))] if (slots is None and build in (417, 421)) else (slots or []))
        return d
    expect('417 good', mk('g417', 417, rec=dict(irq=(19, 18))), ['--ride', '417', '--base-irq', '15,17'], 0, [
        'ride 417 (reg-rel-l2-409)', 'PASS  the pedals acted (ped_in)', 'PASS  irq0_max (us), session 11: 19',
        'PASS  irq1_max (us), session 11: 18', 'PASS  irq0_max + irq1_max (us), session 11: 37',
        'PASS  watchdog gap, session 11: 200 cycles (6.10 ms)', 'PASS  stack_free, session 11: 400 bytes', 'PASS  L2 slot 0: build 417, valid',
        'READ  L2 event in slot 0: score 211 counts at 150 erps, 21.61 s after power-on 3', 'PASS  the pairing, slot 0: nearest shift +0',
        'LOOK  kept record rejected, slot 0: 2: a start found the marker with a selector out of range',
        'ASK   which ride', 'ride_check 417: the record items PASS'])
    expect('417 no base', mk('nb', 417), ['--ride', '417'], 0, ['READ  irq0_max (us), session 11: 15',
           'ASK   the base\'s maxima', 'PASS  irq0_max + irq1_max'])
    expect('417 irq0 21 no hall (B0 + 6)', mk('i0', 417, rec=dict(irq=(21, 17), hall=0)), ['--ride', '417', '--base-irq', '15,17'], 1,
           ['FAIL  irq0_max (us), session 11: 21'])
    expect('417 irq0 20 no hall (B0 + 5: LOOK)', mk('i05', 417, rec=dict(irq=(20, 17), hall=0)), ['--ride', '417', '--base-irq', '15,17'], 0,
           ['LOOK  irq0_max (us), session 11: 20 = the base\'s 15 + 5 exactly'])
    expect('417 irq0 21 hall', mk('i0h', 417, rec=dict(irq=(21, 17))), ['--ride', '417', '--base-irq', '15,17'], 0,
           ['LOOK  irq0_max (us), session 11: 21 with 40 hall errors'])
    expect('417 irq0 22 hall', mk('i0h2', 417, rec=dict(irq=(22, 17))), ['--ride', '417', '--base-irq', '15,17'], 1,
           ['FAIL  irq0_max (us), session 11: 22'])
    expect('417 irq1 19', mk('i1', 417, rec=dict(irq=(19, 19))), ['--ride', '417', '--base-irq', '15,17'], 1,
           ['PASS  irq0_max (us), session 11: 19', 'FAIL  irq1_max (us), session 11: 19'])
    expect('417 sum 40', mk('is', 417, rec=dict(irq=(22, 18))), ['--ride', '417', '--base-irq', '18,17'], 1,
           ['PASS  irq0_max (us), session 11: 22', 'PASS  irq1_max', 'FAIL  irq0_max + irq1_max (us), session 11: 40'])
    expect('417 wdt 400 (12.2 ms)', mk('wd', 417, rec=dict(wdt=400)), ['--ride', '417', '--base-irq', '15,17'], 1, ['FAIL  watchdog gap, session 11: 400 cycles'])
    expect('417 wdt 393 (11.99 ms, under 12 but over 392)', mk('wd3', 417, rec=dict(wdt=393)), ['--ride', '417', '--base-irq', '15,17'], 1,
           ['FAIL  watchdog gap, session 11: 393 cycles'])
    expect('417 stack 296', mk('sk', 417, rec=dict(stack_free=296)), ['--ride', '417', '--base-irq', '15,17'], 1, ['FAIL  stack_free, session 11: 296 bytes'])
    expect('417 no event', mk('ne', 417, slots=[]), ['--ride', '417'], 0, ['READ  L2 event: none saved', 'ride_check 417: the record'],
           ['ASK   which ride'])
    expect('417 pairing off', mk('po', 417, slots=[(0, l2_slot(417, region=L2_REGION_SHIFT))]), ['--ride', '417'], 1,
           ['FAIL  the pairing, slot 0: nearest shift -1'])
    expect('417 slot of 421', mk('sb', 417, slots=[(0, l2_slot(421))]), ['--ride', '417'], 1, ['FAIL  L2 slot 0: build 421, valid'])
    bad = bytearray(l2_slot(417)); bad[256 * 3] ^= 1
    expect('417 slot torn', mk('st', 417, slots=[(0, bytes(bad))]), ['--ride', '417'], 1, ['FAIL  L2 slot 0: build 417, NOT VALID'])
    expect('417 two slots', mk('s2', 417, slots=[(0, l2_slot(417)), (1, l2_slot(417, slot=1))]), ['--ride', '417'], 0,
           ['PASS  L2 slot 0', 'PASS  L2 slot 1', 'PASS  the pairing, slot 1'])
    expect('417 is not 409', mk('i409', 417, rec=dict()), ['--ride', '409'], 1, ['FAIL  identity on the controller'])
    expect('421 good', mk('g421', 421), ['--ride', '421'], 0, [
        'ride 421 (reg-rel-l2-373)', 'PASS  path, level in force: path 2, level 900', 'PASS  L2 slot 0: build 421',
        'ASK   rider\'s word: smooth; it rode as 373', 'ride_check 421: the record items PASS'], ['ped_in'])
    expect('421 form 0x36', mk('f421', 421, form_=0x36), ['--ride', '421'], 1, ['FAIL  trip page form, session 11: 0x36'])
    expect('425 good', mk('g425', 425), ['--ride', '425'], 0, [
        'ride 425 (reg-rel-l2h-409)', 'PASS  trip page form, session 11: 0x37', 'PASS  the pedals acted (ped_in)',
        'READ  hall cure, would have fired: rule 1 (out of sequence) 3 / 40  rule 2 (early front) 2 / 9  rule 4 (hold'
        ' expired) 0 / 1  re-syncs that differed 5', 'READ  rule 2 with assist asked: 9 (40 hall errors in the ride',
        'ride_check 425: the record items PASS'], ['L2 slot'])
    expect('425 irq0 21 hall (no 21.4 allowance in image 2)', mk('h0', 425, rec=dict(irq=(21, 17))), ['--ride', '425', '--base-irq', '15,17'], 1,
           ['FAIL  irq0_max (us), session 11: 21'])
    expect('425 irq1 +1 (the addendum: as image 1)', mk('h1', 425, rec=dict(irq=(15, 18))), ['--ride', '425', '--base-irq', '15,17'], 0,
           ['PASS  irq1_max (us), session 11: 18'])
    expect('425 irq1 +2', mk('h2', 425, rec=dict(irq=(15, 19))), ['--ride', '425', '--base-irq', '15,17'], 1,
           ['FAIL  irq1_max (us), session 11: 19'])
    expect('425 clean, rule 2 asked', mk('hc', 425, rec=dict(hall=0)), ['--ride', '425'], 1,
           ['FAIL  rule 2 with assist asked (a clean run: 0 hall errors): 9'])
    expect('425 clean, no rule 2', mk('hc0', 425, rec=dict(hall=0), l2h=(3, 40, 2, 0, 0, 1, 5)), ['--ride', '425'], 0,
           ['PASS  rule 2 with assist asked (a clean run: 0 hall errors): 0'])
    expect('425 page of 409 (0x36)', mk('h36', 425, l2h=None, form_=0x36), ['--ride', '425'], 1,
           ['FAIL  trip page form, session 11: 0x36', 'FAIL  hall cure counters (trip page)'])
    expect('429 good', mk('g429', 429), ['--ride', '429'], 0, [
        'ride 429 (reg-rel-l2h-373)', 'PASS  trip page form, session 11: 0x38', 'READ  hall cure, would have fired: rule 1',
        'ride_check 429: the record items PASS'])


def main():
    with tempfile.TemporaryDirectory(prefix='ride_check_test.') as base:
        t385(base)
        t405(base)
        t409(base)
        t401(base)
        t373(base)
        t_l2(base)
        t_m43(base)
        t_m47(base)
        t_m48(base)
        t_m44(base)
        t_l2_m43(base)
        expect('missing file', os.path.join(base, 'nothing'), ['--ride', '385'], 1, ['ERROR - not in the dump'])
    print('ride_check_test: %s' % ('ALL OK' if not FAILS else '%d FAILED: %s' % (len(FAILS), '; '.join(FAILS))))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
