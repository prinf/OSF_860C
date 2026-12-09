#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_read_test.py - M46: fv_read.py on SYNTHETIC pitstop RAM dumps (no hardware), and its layouts against 457's DWARF.

    python3 -I fv_read_test.py [--elf ELF] [--map MAP] [--repo REPO]

ELF: 457's elf (default: the newest tsdz8-fw-*_*-reg-rel-fv-m43.elf in REPO/build/tsdz8_for_GPIO_TEST/Release, as
fv_noflash finds it). MAP (optional): 457's real map; its fv / l2_ram / motor_isr / fv_drive are checked against the
elf's symbol table through fv_read's map parser.

1. The layouts: every member offset and the size of fv_t, fv_row_t, fv_rec_t, l2_t, l2_rec_t, l2_evt_t as fv_read.py
   computes them, against the elf's DWARF (objdump --dwarf=info); motor_isr_t's members read and its size; the
   symbols' sizes (nm -S) against the layouts.
2. The dumps: made in a temporary folder at the elf's addresses, with a map in GNU ld's form. fv_t is written at the
   DWARF's offsets (not fv_read's); the ring records by a port of foc_l2.h l2_isr0_record (the record pairs the previous
   call's angle / duty / hall / en with this call's readings; the duty's bits split over the three words), so the
   decoder meets the firmware's packing, not its own. Case A: an aborted arm A with every field set, rows with CAPPED /
   HALL / both flags and negative iq / id, three copies (the third wrapping the ring's end), the frozen ring 1 from
   frz_idx 300 (the wrap at the end); a pitstop folder with ident.bin. Case B: unknown codes everywhere (printed as
   unknown), no freeze, a RAM file given directly. Case C: frz_ring 7 (not decoded). Refusals (exit 2): the map's fv
   a byte short, no l2_ram in the map, a dump too short.
Exit 1 on any failure; the last line "fv_read_test: ALL OK (N checks)".
"""
import argparse
import csv
import glob
import os
import re
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fv_read  # noqa: E402

TOOLDIRS = ('', '/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/')
RAM_BASE, RAM_SIZE = 0x20000000, 0x4000
N = [0]
FAILS = []


def check(ok, what):
    N[0] += 1
    if not ok:
        FAILS.append(what)
        print('  FAIL: %s' % what)


def eq(got, want, what):
    check(got == want, '%s: got %r, want %r' % (what, got, want))


def tool(name, args):
    for pre in TOOLDIRS:
        try:
            return subprocess.check_output([pre + name] + args, stderr=subprocess.DEVNULL).decode(errors='replace')
        except (OSError, subprocess.CalledProcessError):
            continue
    raise SystemExit('fv_read_test: FAIL: %s not found' % name)


# ---------------------------------------------------------------------------------------------------------------------
# DWARF: the typedef's structure, its byte size and its members' offsets
DIE_RE = re.compile(r'^\s*<(\d+)><([0-9a-f]+)>: Abbrev Number: \d+ \((DW_TAG_\w+)\)')
AT_RE = re.compile(r'^\s*<[0-9a-f]+>\s+(DW_AT_\w+)\s*:\s*(.*)$')


def dwarf_structs(elf, names):
    text = tool('arm-none-eabi-objdump', ['--dwarf=info', elf])
    dies, stack = {}, []
    cur = None
    for line in text.splitlines():
        m = DIE_RE.match(line)
        if m:
            depth, off, tag = int(m.group(1)), int(m.group(2), 16), m.group(3)
            cur = {'tag': tag, 'at': {}, 'kids': [], 'off': off}
            dies[off] = cur
            del stack[depth:]
            if stack:
                stack[-1]['kids'].append(cur)
            stack.append(cur)
            continue
        m = AT_RE.match(line)
        if m and cur is not None:
            k, v = m.group(1), m.group(2).strip()
            if k == 'DW_AT_name':
                v = v.split('): ')[-1].strip() if v.startswith('(indirect') else v
            cur['at'][k] = v
    out = {}
    for d in dies.values():
        nm = d['at'].get('DW_AT_name')
        if d['tag'] == 'DW_TAG_typedef' and nm in names and nm not in out:
            t = dies.get(int(d['at']['DW_AT_type'].strip('<>'), 16))
            if t is None or t['tag'] != 'DW_TAG_structure_type':
                continue
            mem = {}
            for kid in t['kids']:
                if kid['tag'] == 'DW_TAG_member':
                    mem[kid['at']['DW_AT_name']] = int(kid['at']['DW_AT_data_member_location'], 0)
            out[nm] = (int(t['at']['DW_AT_byte_size'], 0), mem)
    return out


def layout_checks(elf, dw):
    for st in (fv_read.FV_T, fv_read.FV_ROW_T, fv_read.FV_REC_T, fv_read.L2_T, fv_read.L2_REC_T, fv_read.L2_EVT_T):
        if st.name not in dw:
            check(False, 'DWARF: no %s in %s' % (st.name, elf))
            continue
        size, mem = dw[st.name]
        eq(st.size, size, 'sizeof(%s) against the DWARF' % st.name)
        eq(sorted(st.order), sorted(mem), '%s: the member names against the DWARF' % st.name)
        for name in st.order:
            if name in mem:
                eq(st.offset(name), mem[name], '%s.%s offset against the DWARF' % (st.name, name))
    if 'motor_isr_t' in dw:
        size, mem = dw['motor_isr_t']
        eq(fv_read.MOTOR_ISR_SIZE, size, 'sizeof(motor_isr_t) against the DWARF')
        for name, off in fv_read.MOTOR_ISR_OFF.items():
            eq(off, mem.get(name), 'motor_isr_t.%s offset against the DWARF' % name)
    else:
        check(False, 'DWARF: no motor_isr_t')
    nm = {}
    for line in tool('arm-none-eabi-nm', ['-S', elf]).splitlines():
        p = line.split()
        if len(p) == 4:
            nm[p[3]] = (int(p[0], 16), int(p[1], 16))
    for name, size in (('fv', fv_read.FV_T.size), ('l2_ram', fv_read.L2_T.size), ('motor_isr', fv_read.MOTOR_ISR_SIZE),
                       ('fv_drive', 1)):
        check(name in nm, 'nm: %s in the elf' % name)
        if name in nm:
            eq(nm[name][1], size, 'the elf\'s %s size against the layout' % name)
            check(RAM_BASE <= nm[name][0] and nm[name][0] + size <= RAM_BASE + RAM_SIZE, '%s inside the 16 KB dump' % name)
    return nm


# ---------------------------------------------------------------------------------------------------------------------
# the synthetic map (GNU ld's form: a short section name on one line, a long one wrapped to the next)
def map_text(nm, fv_size=None, drop=()):
    out = ['Memory Configuration', '', 'Linker script and memory map', '']
    for name, (addr, size) in sorted(nm.items(), key=lambda kv: kv[1][0]):
        if name in drop:
            continue
        if name == 'fv' and fv_size is not None:
            size = fv_size
        sec = '.bss.%s' % name if name != 'l2_ram' else '.l2_ram'
        if name == 'motor_isr':
            out.append(' .data.motor_isr')
            out.append('                0x%016x       0x%x /x/motor.o' % (addr, size))
        else:
            if name == 'l2_ram':
                out.append('.l2_ram         0x%016x     0x%x load address 0x000000001000abc0' % (addr, size))
                out.append(' *(.l2_ram)')
            out.append(' %-14s 0x%016x      0x%x /x/foc_fv.o' % (sec, addr, size))
        out.append('                0x%016x                %s' % (addr, name))
        out.append(' *fill*         0x%016x        0x1 ' % (addr + size))
    return '\n'.join(out) + '\n'


# ---------------------------------------------------------------------------------------------------------------------
# the firmware's record, ported (foc_l2.h l2_isr0_record): returns the 4 words this call writes; L holds meta_w / lat
class Isr0:
    def __init__(self):
        self.meta = [0, 0]

    def record(self, lat, angle, duty, hall, en):
        w01 = (self.meta[0] | lat[0] | (lat[1] << 16)) & 0xFFFFFFFF
        w23 = (self.meta[1] | lat[2]) & 0xFFFFFFFF
        self.meta[0] = ((hall << 12) | ((duty & 0x80) << 8) | ((en & 1) << 28) | ((duty & 0x70) << 25)) & 0xFFFFFFFF
        self.meta[1] = (((duty & 0x0F) << 12) | (angle << 16)) & 0xFFFFFFFF
        return (w01 & 0xFFFF, w01 >> 16, w23 & 0xFFFF, w23 >> 16)


def make_records(n, seed):
    """n records in time order: (words, expected decode). Call 0 primes meta_w; records 1 ... n are kept"""
    isr = Isr0()
    prev = None
    out = []
    for j in range(n + 1):
        x = j + seed
        lat = ((x * 97 + 5) & 0xFFF, (x * 151 + 2047) & 0xFFF, (x * 233 + 4000) & 0xFFF)
        angle = (x * 523 + 7) & 0xFFFF
        duty = (x * 37 + 11) & 0xFF
        hall = x % 8
        en = (x // 3) & 1
        w = isr.record(lat, angle, duty, hall, en)
        if prev is not None:
            out.append((w, dict(I1=lat[0], I2=lat[1], I3=lat[2], hall=prev[2], en=prev[3], duty=prev[1], angle=prev[0])))
        prev = (angle, duty, hall, en)
    return out


class Fv:
    """fv_t written at the DWARF's offsets"""

    def __init__(self, ram, addr, dw):
        self.ram, self.addr = ram, addr
        self.size, self.mem = dw['fv_t']
        self.rsize, self.rmem = dw['fv_row_t']

    def put(self, name, fmt, val, i=0, esize=None):
        struct.pack_into('<' + fmt, self.ram, self.addr - RAM_BASE + self.mem[name] + i * (esize or struct.calcsize(fmt)),
                         val)

    def row(self, i, **kw):
        base = self.addr - RAM_BASE + self.mem['res'] + i * self.rsize
        fmts = dict(kind='B', k='B', asked='B', applied='B', flags='B', angle='B', iq='h', id='h', t_ms='H')
        for k, v in kw.items():
            struct.pack_into('<' + fmts[k], self.ram, base + self.rmem[k], v)

    def pulse(self, k, n, words):
        struct.pack_into('<4H', self.ram, self.addr - RAM_BASE + self.mem['pulse'] + (k * 32 + n) * 8, *words)


def ring_put(ram, l2_addr, ring, idx, words):
    struct.pack_into('<4H', ram, l2_addr - RAM_BASE + 32 + (ring * 384 + idx) * 8, *words)


def run(args):
    r = subprocess.run([sys.executable, '-I', os.path.join(HERE, 'fv_read.py')] + args, capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def rcsv(d, name):
    with open(os.path.join(d, name), newline='') as f:
        return list(csv.DictReader(f))


def check_rec(row, want, what):
    for k in ('I1', 'I2', 'I3', 'hall', 'en', 'duty'):
        eq(int(row[k]), want[k], '%s %s' % (what, k))
    eq(int(row['angle_q8_8']), want['angle'], '%s angle' % what)
    eq(int(row['angle_lut']), want['angle'] >> 8, '%s angle LUT' % what)


# ---------------------------------------------------------------------------------------------------------------------
def case_a(tmp, nm, dw, mapf):
    ram = bytearray(RAM_SIZE)
    fva, l2a = nm['fv'][0], nm['l2_ram'][0]
    f = Fv(ram, fva, dw)
    sess = dict(state=8, abort=5, refused=0, ended=1, stop=0, trip_low=1, run=1, token=0, hold_duty=0, pulse_duty=27,
                ceiling=33, pulse_n=0, angle=0x2B00, axis=43, axis_kept=1, axis_sector=2, db=22, halls_align=1,
                first_dir=-1, halls_after=2, arms=3, rest_ms=29875, arm_ms=1840, rows=9, copies=3, frz_ring=1,
                frz_asked=24, frz_idx=300, frz_ms=1205, hall_count=517, hall_pat=5, frz_set=0)
    fmts = dict(token='H', hold_duty='H', pulse_duty='H', ceiling='H', angle='H', rest_ms='H', arm_ms='H', frz_idx='H',
                frz_ms='H', hall_count='H', first_dir='b')
    for k, v in sess.items():
        f.put(k, fmts.get(k, 'B'), v)
    ramp = {d: (d - 8) * 61 - 30 for d in range(8, 23)}
    ramp[39] = -32768
    for d, v in ramp.items():
        f.put('ramp_iq', 'h', v, d)
    rows = [dict(kind=1, k=0, asked=22, applied=22, flags=0, angle=43, iq=171, id=-9, t_ms=300),
            dict(kind=2, k=0, asked=24, applied=24, flags=2, angle=43, iq=1601, id=-77, t_ms=805),
            dict(kind=3, k=1, asked=23, applied=23, flags=0, angle=43, iq=-1234, id=32767, t_ms=905),
            dict(kind=3, k=2, asked=24, applied=24, flags=0, angle=43, iq=2001, id=-32768, t_ms=1105),
            dict(kind=3, k=3, asked=25, applied=25, flags=0, angle=43, iq=-1, id=-8, t_ms=1305),
            dict(kind=4, k=0, asked=27, applied=27, flags=0, angle=43, iq=3000, id=-3001, t_ms=1505),
            dict(kind=4, k=1, asked=34, applied=33, flags=1, angle=86, iq=-2999, id=7, t_ms=1605),
            dict(kind=4, k=2, asked=34, applied=33, flags=3, angle=0, iq=-15, id=15, t_ms=1705),
            dict(kind=5, k=1, asked=27, applied=27, flags=0, angle=255, iq=-4096, id=4095, t_ms=1805)]
    for i, r in enumerate(rows):
        f.row(i, **r)
    # a 10th row past fv.rows: must not be shown
    f.row(9, kind=4, k=9, asked=99, applied=99, flags=0, angle=1, iq=1, id=1, t_ms=1)
    copy_angle, copy_applied, copy_idx = (43, 86, 0), (27, 33, 33), (10, 200, 380)
    crecs = []
    for k in range(3):
        f.put('copy_angle', 'B', copy_angle[k], k)
        f.put('copy_applied', 'B', copy_applied[k], k)
        f.put('copy_idx', 'H', copy_idx[k], k)
        recs = make_records(32, 1000 * (k + 1))
        for n, (w, _) in enumerate(recs):
            f.pulse(k, n, w)
        crecs.append(recs)
    # the frozen ring 1: the oldest record at 300, the wrap at the end (records 300 ... 383, then 0 ... 299)
    frecs = make_records(384, 7)
    for t, (w, _) in enumerate(frecs):
        ring_put(ram, l2a, 1, (300 + t) % 384, w)
    # ring 0 (the running one) filled with other records: must never be read as the frozen one
    for t, (w, _) in enumerate(make_records(384, 5000)):
        ring_put(ram, l2a, 0, t, w)
    struct.pack_into('<HHHBB', ram, l2a - RAM_BASE + 6, 17, 0, 300, 0, 0)
    struct.pack_into('<II', ram, l2a - RAM_BASE + 24, 0x4C32A55A, 4)
    struct.pack_into('<B', ram, nm['fv_drive'][0] - RAM_BASE, 0)
    struct.pack_into('<I', ram, nm['motor_isr'][0] - RAM_BASE + 56, 160000)
    d = os.path.join(tmp, 'ride_a')
    os.makedirs(d)
    open(os.path.join(d, 'ram_all.bin'), 'wb').write(ram)
    open(os.path.join(d, 'ident.bin'), 'wb').write(b'\xff' * 64 + b'OSF860C-DIAG build=457 variant=reg-rel-fv STAND ONLY\x00')
    out = os.path.join(tmp, 'csv_a')
    rc, txt = run([d, '--map', mapf, '--csv', out])
    eq(rc, 0, 'case A exit')
    if rc != 0:
        print(txt)
        return
    for s in ('identity: OSF860C-DIAG build=457 variant=reg-rel-fv STAND ONLY',
              'aborted', 'the current: |q| + |d| above 300 counts', 'arm A', 'backward',
              'kept from the last completed arm', 'left out of every fit (CAPPED / HALL): rows 1, 6, 7',
              'ring 1, time order from its oldest record 300'):
        check(s in txt, 'case A prints %r' % s)
    check('LOOK: not build 457' not in txt, 'case A: no identity LOOK')
    # the session
    sv = {r['key']: r['value'] for r in rcsv(out, 'fv_session.csv')}
    for k, v in sess.items():
        if k in ('token', 'angle'):
            eq(sv[k], '0x%04X' % v, 'case A session %s' % k)
        elif k != 'pad0':
            eq(int(sv[k]), v, 'case A session %s' % k)
    eq(int(sv['m_trip_level2']), 160000, 'case A m_trip_level2')
    eq(int(sv['fv_drive']), 0, 'case A fv_drive')
    # the results: exactly fv.rows rows, each field
    rr = rcsv(out, 'fv_results.csv')
    eq(len(rr), 9, 'case A results rows')
    for i, (got, want) in enumerate(zip(rr, rows)):
        for k in ('kind', 'k', 'asked', 'applied', 'flags', 't_ms'):
            eq(int(got[k]), want[k], 'case A row %d %s' % (i, k))
        eq(int(got['angle_lut']), want['angle'], 'case A row %d angle' % i)
        eq(int(got['iq_15b']), want['iq'], 'case A row %d iq' % i)
        eq(int(got['id_15b']), want['id'], 'case A row %d id' % i)
        eq(float(got['iq_counts']), round(want['iq'] / 8.0, 3), 'case A row %d iq counts' % i)
        eq(float(got['id_counts']), round(want['id'] / 8.0, 3), 'case A row %d id counts' % i)
        eq(int(got['capped']), want['flags'] & 1, 'case A row %d capped' % i)
        eq(int(got['hall']), (want['flags'] >> 1) & 1, 'case A row %d hall' % i)
    eq([r['kind_name'] for r in rr], ['db', 'align', 'level', 'level', 'level', 'pulse', 'pulse', 'pulse', 'step'],
       'case A row kinds')
    check('CAPPED+HALL' in txt, 'case A prints CAPPED+HALL for row 7')
    # the ramp
    rp = rcsv(out, 'fv_ramp.csv')
    eq(len(rp), 40, 'case A ramp entries')
    for d in range(40):
        eq(int(rp[d]['iq_15b']), ramp.get(d, 0), 'case A ramp %d' % d)
    # the copies
    cp = rcsv(out, 'fv_copies.csv')
    eq(len(cp), 96, 'case A copy records')
    for k in range(3):
        for n in range(32):
            row = cp[k * 32 + n]
            eq(int(row['valid']), 1, 'case A copy %d valid' % k)
            eq(int(row['ring_idx']), (copy_idx[k] + n) % 384, 'case A copy %d record %d ring index' % (k, n))
            eq(int(row['copy_applied']), copy_applied[k], 'case A copy %d applied' % k)
            eq(int(row['copy_angle_lut']), copy_angle[k], 'case A copy %d angle' % k)
            check_rec(row, crecs[k][n][1], 'case A copy %d record %d' % (k, n))
    # the frozen ring, in time order
    fz = rcsv(out, 'fv_frozen.csv')
    eq(len(fz), 384, 'case A frozen records')
    for t in range(384):
        eq(int(fz[t]['t']), t, 'case A frozen t')
        eq(int(fz[t]['ring_idx']), (300 + t) % 384, 'case A frozen ring index at t %d' % t)
        eq(int(fz[t]['ring']), 1, 'case A frozen ring')
        check_rec(fz[t], frecs[t][1], 'case A frozen t %d' % t)
    want = min(24, 33, 37)
    t0 = next(t for t in range(384) if frecs[t][1]['duty'] == want)
    check('applied duty %d: t %d' % (want, t0) in txt, 'case A frozen step at t %d' % t0)
    # the duty bits: every bit 0 ... 7 set and clear somewhere in the frozen ring (the split across the three words)
    for b in range(8):
        vals = {(int(r['duty']) >> b) & 1 for r in fz}
        eq(vals, {0, 1}, 'case A duty bit %d both ways' % b)


def case_b(tmp, nm, dw, mapf):
    ram = bytearray(RAM_SIZE)
    f = Fv(ram, nm['fv'][0], dw)
    for k, v in dict(state=12, abort=20, refused=30, ended=2, run=9, axis_kept=4, frz_ring=0xFF, trip_low=3,
                     rows=2).items():
        f.put(k, 'B', v)
    f.put('first_dir', 'b', 5)
    for k in range(3):
        f.put('copy_idx', 'H', 0xFFFF, k)
    f.row(0, kind=9, k=0, asked=1, applied=1, flags=0x06, angle=0, iq=0, id=0, t_ms=0)
    f.row(1, kind=0, k=0, asked=1, applied=1, flags=0x80, angle=0, iq=0, id=0, t_ms=0)
    p = os.path.join(tmp, 'ram_b.bin')
    open(p, 'wb').write(ram)
    out = os.path.join(tmp, 'csv_b')
    rc, txt = run([p, '--map', mapf, '--csv', out])
    eq(rc, 0, 'case B exit')
    sv = {r['key']: r['meaning'] for r in rcsv(out, 'fv_session.csv')}
    for k, want in (('state', 'UNKNOWN code 12'), ('abort', 'UNKNOWN code 20'), ('refused', 'UNKNOWN code 30'),
                    ('ended', 'UNKNOWN value 2'), ('run', 'UNKNOWN code 9'), ('first_dir', 'UNKNOWN value 5'),
                    ('axis_kept', 'UNKNOWN value 4'), ('trip_low', 'UNKNOWN value 3'), ('frz_ring', 'none')):
        eq(sv[k], want, 'case B %s meaning' % k)
    rr = rcsv(out, 'fv_results.csv')
    eq([r['kind_name'] for r in rr], ['UNKNOWN 9', 'UNKNOWN 0'], 'case B row kinds')
    check('HALL+UNKNOWN bits 0x04' in txt, 'case B row 0 flags printed with the unknown bit')
    check('UNKNOWN bits 0x80' in txt, 'case B row 1 flags unknown')
    eq(len(rcsv(out, 'fv_frozen.csv')), 0, 'case B no frozen records')
    check('none (frz_ring 0xFF)' in txt, 'case B prints no freeze')
    check(all(r['valid'] == '0' for r in rcsv(out, 'fv_copies.csv')), 'case B no valid copies')
    check('identity:' not in txt, 'case B: a RAM file, no identity line')


def case_c(tmp, nm, dw, mapf):
    ram = bytearray(RAM_SIZE)
    f = Fv(ram, nm['fv'][0], dw)
    f.put('frz_ring', 'B', 7)
    p = os.path.join(tmp, 'ram_c.bin')
    open(p, 'wb').write(ram)
    rc, txt = run([p, '--map', mapf])
    eq(rc, 0, 'case C exit')
    check('frz_ring 7: UNKNOWN, not decoded' in txt, 'case C: frz_ring 7 not decoded')
    f.put('frz_ring', 'B', 0)
    f.put('frz_idx', 'H', 384)
    open(p, 'wb').write(ram)
    rc, txt = run([p, '--map', mapf])
    eq(rc, 0, 'case C2 exit')
    check('frz_idx 384 is outside the ring' in txt, 'case C2: frz_idx 384 not decoded')


def refusals(tmp, nm):
    ram = os.path.join(tmp, 'ram_r.bin')
    open(ram, 'wb').write(bytes(RAM_SIZE))
    for what, text, want in (('fv a byte short', map_text(nm, fv_size=nm['fv'][1] - 2), 'the map\'s fv is 1094 bytes'),
                             ('no l2_ram', map_text(nm, drop=('l2_ram',)), 'the map has no symbol l2_ram')):
        m = os.path.join(tmp, 'bad.map')
        open(m, 'w').write(text)
        rc, txt = run([ram, '--map', m])
        eq(rc, 2, 'refusal (%s) exit' % what)
        check('REFUSED' in txt and want in txt, 'refusal (%s) says %r' % (what, want))
    good = os.path.join(tmp, 'good.map')
    short = os.path.join(tmp, 'ram_short.bin')
    open(short, 'wb').write(bytes(0x2000))
    rc, txt = run([short, '--map', good])
    eq(rc, 2, 'refusal (dump too short) exit')
    check('outside the dump' in txt, 'refusal (dump too short) says outside the dump')
    rc, txt = run([os.path.join(tmp, 'nothing'), '--map', good])
    eq(rc, 2, 'refusal (no dump) exit')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--elf')
    ap.add_argument('--map')
    ap.add_argument('--repo', default=os.path.normpath(os.path.join(HERE, '..', '..')))
    a = ap.parse_args()
    elf = a.elf
    if not elf:
        f = sorted(glob.glob(os.path.join(a.repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release',
                                          'tsdz8-fw-*_*-reg-rel-fv-m43.elf')))
        if not f:
            print('fv_read_test: FAIL: no reg-rel-fv-m43 elf (build 457 first, or --elf)')
            return 1
        elf = f[-1]
    print('fv_read_test: %s' % elf)
    dw = dwarf_structs(elf, {'fv_t', 'fv_row_t', 'fv_rec_t', 'l2_t', 'l2_rec_t', 'l2_evt_t', 'motor_isr_t'})
    nm = layout_checks(elf, dw)
    if FAILS:
        print('fv_read_test: FAIL (%d of %d checks): the layout' % (len(FAILS), N[0]))
        return 1
    nm = {k: nm[k] for k in ('fv', 'l2_ram', 'motor_isr', 'fv_drive')}
    if a.map:
        ms = fv_read.map_symbols(a.map)
        for k, v in nm.items():
            eq(ms.get(k), v, 'the real map\'s %s against nm' % k)
    with tempfile.TemporaryDirectory(prefix='fv_read_test_') as tmp:
        mapf = os.path.join(tmp, 'good.map')
        open(mapf, 'w').write(map_text(nm))
        eq({k: v for k, v in fv_read.map_symbols(mapf).items() if k in nm}, nm, 'the synthetic map parsed')
        case_a(tmp, nm, dw, mapf)
        case_b(tmp, nm, dw, mapf)
        case_c(tmp, nm, dw, mapf)
        refusals(tmp, nm)
    if FAILS:
        print('fv_read_test: FAIL (%d of %d checks)' % (len(FAILS), N[0]))
        return 1
    print('fv_read_test: ALL OK (%d checks)' % N[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
