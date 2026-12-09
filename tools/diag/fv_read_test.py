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
3. The fits on the host model's arms (tools/foc_host/fv_free.py's plant, REPO/motor.c's LUT; numpy): known Ld / Lq,
   theta_d, Vdt, I0 recovered within the tolerances stated at model_cases (above it); every go / no-go line outside
   its range once (NO-GO), a capped and a HALL case (not judged / left out), the angle without arm D and without
   saliency (not judged).
Exit 1 on any failure; the last line "fv_read_test: ALL OK (N checks)".
"""
import argparse
import cmath
import csv
import glob
import math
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
SQ3 = math.sqrt(3.0)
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


# ---------------------------------------------------------------------------------------------------------------------
# 3. the fits on the host model's arms (tools/foc_host/fv_free.py: h1_model's plant, its dead time Vdt / I0 per leg,
# Ld / Lq in the rotor frame). The rotor is held (stiction 1e9 N m) at a known angle, so theta_d is known exactly; the
# arms follow foc_fv.c's sequence (the ramp from 8 one step a 20 ms to the first mean over 20 counts; A: db + 2 for
# 0.5 s, the levels with the firmware's skip, db between; D: on to db + 4, db + 2 for 0.5 s; the pulse block P at
# db + 5, 23 cycles, 100 ms of 0 around each; Q: the d step on D, the rotor put on A for the q step at A - 64), every
# duty through the firmware's min(asked, ceiling, 37) and every row's CAPPED mark as the firmware sets it. The copied
# records are made from the model's current at ISR1's instant through the inverse of the firmware's Park / Clarke (the
# readings rounded to whole counts) and packed by the l2_isr0_record port. Besides the tolerances against the truth,
# every fit is recomputed with numpy from fv_read's own inputs (its CSV increments, the arm's ramp and rows) to 1e-3.
#
# The tolerances, and why:
#   increments: fv_read's within 2.5 counts of the model's own (record 19 - record 5 of its trace): the readings are
#     whole counts, so each record's Iq is off by at most 2/3 + 1/sqrt(3) = 1.24 counts, an increment by twice that;
#   Lq / Ld (arms D and Q): -15 % ... +12 % of the truth: the page's own model figures read 1.04-1.11 for 1.00, 1.39-1.52
#     for 1.47, 1.91-2.02 for 1.94 (the critic), and this held rotor's pulses read up to 12 % low at 1.94 (the dead
#     time's band at the pulse's start is not a pure L); arm A's ratio is checked only to be reported, not judged;
#   the leftover angle: within 6 deg of the true offset (the page: "within 0-5 deg of the truth wherever there is
#     saliency", plus the whole-count readings);
#   Vdt: within 3 % (seen: -0.7 ... +1.9 %; the model's LUT gives 0.1166-0.1174 V a step against the page's
#     0.55 x pack / 256, and arm D's knee sits R x I0 above the intercept);
#   I0: within 15 % (the knee is found between duty steps 0.12 V apart; the corner step itself is half in the band).
FS = dict(GO='GO', NOGO='NO-GO', NJ='not judged')


def sim_import(repo):
    sys.path.insert(0, os.path.join(repo, 'tools', 'foc_host'))
    import fv_free as F     # noqa
    import h1_model as M    # noqa
    return F, M, M.load_lut(os.path.join(repo, 'motor.c'))


class Arm:
    """one model arm as a RAM image; .exp holds what the fits must recover"""
    CO = 128
    BIAS = (2040, 2052, 2049)

    def __init__(self, sim, run, Ld=180e-6, Lq=265e-6, off=33.0, vdt=1.84, i0=0.39, vdc=54.6, R=0.068, axis=43,
                 hall=(), offq=0.0):
        F, M, lut = sim
        self.F = F
        F.VDT, F.I0 = vdt, i0
        mv = int(round(vdc * 1000))
        self.ceiling = min(37, 1728000 // mv)
        self.run, self.axis, self.vdc, self.mv = run, axis, vdc, mv
        self.rows, self.ramp, self.copies = [], {}, []
        self.model_incs = []
        self.hall = set(hall)
        ap = lambda d: min(d, self.ceiling, 37)
        self.ap = ap
        dax = (axis + 21) & 0xFF
        ax = axis if run == 1 else dax
        self.p = p = F.Plant(lut, R, Ld, Lq, 1e-4, 1e9, vdc, F.deg(axis) + off)
        self.sq = sq = F.Seq(p)
        d = 8
        while True:
            sq.run(ax, ap(d), F.ms(20), 'ramp')
            m = sq.mean64()
            self.ramp[d] = int(round(m * 8))
            if int(m) > 20:
                break
            if d >= self.ceiling:
                raise RuntimeError('model arm: no knee under the cap')
            d += 1
        db = self.db = d
        self.row(1, 0, db, ax, m)
        mean_db = int(m)
        if run == 2:                                     # on to db + 4, db held a second 20 ms
            for dd in [db] + list(range(db + 1, db + 5)):
                sq.run(ax, ap(dd), F.ms(20), 'ramp')
                self.ramp[dd] = int(round(sq.mean64() * 8))
        al = db + (1 if run == 3 else 2)
        sq.run(ax, ap(al), F.ms(500), 'align')
        self.row(2, 0, al, ax, sq.mean64())
        if run == 1:
            ma = int(sq.mean64())
            slope = (ma - mean_db) // 2 if ma > mean_db else 0
            top = max([k for k in range(1, 5) if mean_db + slope * k <= 270] or [0])
            for k in range(1, top + 1):
                sq.run(ax, ap(db + k), F.ms(100), 'level')
                self.row(3, k, db + k, ax, sq.mean64())
                sq.run(ax, ap(db), F.ms(100), 'db')
        if run in (1, 2):
            for k, a in enumerate((ax, (ax + 43) & 0xFF, (ax - 43) & 0xFF)):
                sq.run(a if k == 0 else self.copies[-1][0], 0, F.ms(100), 'zero')
                self.pulse(a, db + 5, 23)
                self.row(4, k, db + 5, a, 0.0)
        else:
            sq.run(ax, 0, F.ms(20), 'zero')
            p.th = p.th0 = math.radians(F.deg(dax) + offq)           # the d step: the rotor on D
            self.pulse(dax, db + 5, 57)
            sq.run(dax, 0, F.ms(50), 'zero')
            self.row(5, 0, db + 5, dax, 0.0)
            p.th = p.th0 = math.radians(F.deg(axis) + offq)          # the second alignment turned it onto A
            sq.run(axis, ap(db + 1), F.ms(500), 'align A')
            self.row(2, 1, db + 1, axis, sq.mean64())
            sq.run(axis, 0, F.ms(20), 'zero')
            qa = (axis - 64) & 0xFF
            self.pulse(qa, db + 5, 57)
            sq.run(qa, 0, F.ms(20), 'zero')
            self.row(5, 1, db + 5, qa, 0.0)
        self.exp = dict(ratio=Lq / Ld, off=off, vdt=vdt, i0=i0, db=db)

    def row(self, kind, k, asked, angle, mean):
        flags = (1 if self.ap(asked) < asked else 0) | (2 if (kind, k) in self.hall else 0)
        self.rows.append(dict(kind=kind, k=k, asked=asked, applied=self.ap(asked), flags=flags, angle=angle,
                              iq=int(round(mean * 8)), id=0, t_ms=0))

    def pulse(self, a, asked, cycles):
        """a pulse / step: the model's 32 cycles from its start (its duty for `cycles`, then 0), as ring records"""
        F = self.F
        duty = self.ap(asked)
        recs, along = [], []
        u = cmath.exp(-1j * math.radians(F.deg(a)))
        ph = 2 * math.pi * ((a + self.CO) & 0xFF) / 256.0
        for n in range(32):
            dn = duty if n < cycles else 0
            z = self.p.cycle(a, dn) * u * F.S
            along.append(z.real)
            iab = complex(z.imag, z.real) * cmath.exp(1j * ph)        # Id + j Iq = I_ab e^(-j phi)
            al, be = iab.real, iab.imag
            ph3 = (al, -al / 2 + SQ3 / 2 * be, -al / 2 - SQ3 / 2 * be)
            raw = tuple(max(0, min(4095, int(round(b + i)))) for b, i in zip(self.BIAS, ph3))
            recs.append((raw, a << 8, dn))
        for _ in range(cycles - 32 if cycles > 32 else 0):
            self.p.cycle(a, duty)
        isr = Isr0()
        isr.record((0, 0, 0), recs[0][1], recs[0][2], 3, 1)           # primes record 0's meta
        words = []
        for n, (raw, ang, dn) in enumerate(recs):
            nxt = recs[n + 1] if n + 1 < len(recs) else (None, ang, 0)
            words.append(isr.record(raw, nxt[1], nxt[2], 3, 1))
        self.copies.append((a, duty, words))
        self.model_incs.append(along[19] - along[5])

    def image(self, nm, dw):
        ram = bytearray(RAM_SIZE)
        f = Fv(ram, nm['fv'][0], dw)
        for k, v in dict(state=7, run=self.run, axis=self.axis, db=self.db, rows=len(self.rows), copies=len(self.copies),
                         frz_ring=0xFF, arms=1).items():
            f.put(k, 'B', v)
        f.put('ceiling', 'H', self.ceiling)
        for d, v in self.ramp.items():
            f.put('ramp_iq', 'h', max(-32768, min(32767, v)), d)
        for i, r in enumerate(self.rows):
            f.row(i, **r)
        for k, (a, duty, words) in enumerate(self.copies):
            f.put('copy_angle', 'B', a, k)
            f.put('copy_applied', 'B', duty, k)
            f.put('copy_idx', 'H', 100 + 40 * k, k)
            for n, w in enumerate(words):
                f.pulse(k, n, w)
        mi = nm['motor_isr'][0] - RAM_BASE
        struct.pack_into('<B', ram, mi, self.CO)
        struct.pack_into('<3H', ram, mi + 6, *self.BIAS)
        struct.pack_into('<I', ram, mi + 56, 160000)
        struct.pack_into('<H', ram, nm[fv_read.VBAT_SYM][0] - RAM_BASE, self.mv)
        return ram


WANT_RC = dict(m1=0, m1a=0, m2=1, m3=1, m4=0, m5=1, m6=1, m7=0, m8=0, m9=1)


def fits_run(tmp, name, arms, nm, dw, mapf):
    paths = []
    for n, arm in enumerate(arms):
        p = os.path.join(tmp, '%s_%d.bin' % (name, n))
        open(p, 'wb').write(arm.image(nm, dw))
        paths.append(p)
    out = os.path.join(tmp, 'csv_' + name)
    rc, txt = run(paths + ['--map', mapf, '--csv', out])
    # the hub's ruling (2026-12-09): a NO-GO line exits 1, 'not judged' alone exits 0 (written per case, not read back)
    eq(rc, WANT_RC[name], '%s exit (1 = a NO-GO line)' % name)
    check(('NO-GO between arms: stop' in txt) == (WANT_RC[name] == 1), '%s: the stop line iff NO-GO' % name)
    if rc != WANT_RC[name]:
        print(txt)
    fits = []
    for n in range(len(arms)):
        d = out if len(arms) == 1 else os.path.join(out, 'dump%d' % (n + 1))
        try:
            fits.append({r['quantity']: r for r in rcsv(d, 'fv_fits.csv')})
        except OSError:
            fits.append({})
    for n, arm in enumerate(arms):
        exact_checks(fits, n, arm, '%s dump %d' % (name, n + 1))
    gng = txt[txt.find('GO / NO-GO'):]
    return fits, gng, txt


def verdict_of(gng, n, name):
    for line in gng.splitlines():
        if line.startswith('  dump %d: %s' % (n, name)):
            return line
    return ''


def val(fits, n, q):
    r = fits[n].get(q)
    return float(r['value']) if r and r['value'] else None


def near(got, want, tol, what, rel=True):
    ok = got is not None and abs(got - want) <= (tol * abs(want) if rel else tol)
    check(ok, '%s: got %s, want %.3f %s %g%s' % (what, got, want, 'within', tol * 100 if rel else tol, ' %' if rel else ''))


def check_incs(fits, n, arm, kind, what):
    for k, mi in enumerate(arm.model_incs):
        r = fits[n].get('increment %s %d' % (kind, k))
        got = float(r['value']) if r and r['value'] else None
        near(got, mi, 2.5, '%s increment %d against the model\'s' % (what, k), rel=False)


def exact_checks(fits, n, arm, what):
    """fv_read's arithmetic against numpy on the same inputs (its CSV increments, the arm's ramp and rows): the fit's
    math exactly, separately from the model's tolerances"""
    import numpy as np
    vs = arm.mv / 1000.0 * 0.55 / 256.0
    if arm.run in (1, 2):
        incs = [fits[n].get('increment pulse %d' % k, {}).get('value') for k in range(3)]
        if all(incs):
            th = [2 * math.radians(c[0] * 360.0 / 256.0) for c in arm.copies]
            m = np.array([[1.0, math.cos(t), math.sin(t)] for t in th])
            c, a, b = np.linalg.solve(m, np.array([float(x) for x in incs]))
            p = math.hypot(a, b)
            q = 'Lq / Ld (arm A, phase axes)' if arm.run == 1 else 'Lq / Ld (arm D)'
            near(val(fits, n, q), (c + p) / (c - p), 1e-3, '%s ratio against numpy' % what, rel=False)
            if arm.run == 1:
                ang = (math.degrees(math.atan2(b, a)) / 2.0 - arm.axis * 360.0 / 256.0 + 90.0) % 180.0 - 90.0
                near(val(fits, n, 'leftover angle (arm A)'), ang, 1e-3, '%s angle against numpy' % what, rel=False)
    if arm.run == 1:
        lv = [r for r in arm.rows if r['kind'] == 3 and not r['flags']]
        if len(lv) >= 2:
            sl, ic = np.polyfit([r['applied'] for r in lv], [r['iq'] / 8.0 for r in lv], 1)
            near(val(fits, n, 'Vdt a leg (arm A, intercept x 3/4)'), -ic / sl * vs * 0.75, 1e-3,
                 '%s Vdt against numpy' % what, rel=False)
    if arm.run == 2:
        top = min(arm.ceiling, 37)
        fl = [d for d in range(8, arm.db) if d <= top]
        st = [d for d in range(arm.db, arm.db + 5) if d <= top]
        bf, af = np.polyfit(fl, [arm.ramp[d] / 8.0 for d in fl], 1)
        bs, as_ = np.polyfit(st, [arm.ramp[d] / 8.0 for d in st], 1)
        dk = (af - as_) / (bs - bf)
        near(val(fits, n, 'Vdt a leg (arm D, knee x sqrt(3)/2)'), dk * vs * SQ3 / 2, 1e-3,
             '%s Vdt against numpy' % what, rel=False)
        near(val(fits, n, 'I0 (arm D)'), (af + bf * dk) * SQ3 / 2 / 25.0, 1e-3, '%s I0 against numpy' % what, rel=False)


def says(line, word, what):
    if word == 'GO':
        ok = bool(re.search(r'\sGO(\s|$)', line)) and 'NO-GO' not in line
    else:
        ok = FS[word] in line
    check(ok, '%s says %s: %r' % (what, FS[word], line.strip() or '(no such line)'))


def model_cases(tmp, nm, dw, mapf, repo):
    sim = sim_import(repo)
    A = 'leftover angle (arm A)'
    RD = 'Lq / Ld (arm D)'
    VA = 'Vdt a leg (arm A, intercept x 3/4)'
    VD = 'Vdt a leg (arm D, knee x sqrt(3)/2)'
    # M1: everything inside its line; A, D and Q together
    a1, d1 = Arm(sim, 1, off=33.0), Arm(sim, 2, off=33.0)
    q1 = Arm(sim, 3, offq=0.0)
    fits, gng, txt = fits_run(tmp, 'm1', [a1, d1, q1], nm, dw, mapf)
    check_incs(fits, 0, a1, 'pulse', 'M1 arm A')
    check_incs(fits, 1, d1, 'pulse', 'M1 arm D')
    check_incs(fits, 2, q1, 'step', 'M1 arm Q')
    r = val(fits, 1, RD)
    check(r is not None and 0.85 * d1.exp['ratio'] <= r <= 1.12 * d1.exp['ratio'],
          'M1 arm D Lq / Ld %s within -15 / +12 %% of %.3f' % (r, d1.exp['ratio']))
    check(val(fits, 0, 'Lq / Ld (arm A, phase axes)') is not None, 'M1 arm A ratio reported')
    near(val(fits, 0, A), 33.0, 6.0, 'M1 leftover angle', rel=False)
    near(val(fits, 0, VA), 1.84, 0.03, 'M1 Vdt arm A')
    near(val(fits, 1, VD), 1.84, 0.03, 'M1 Vdt arm D')
    near(val(fits, 1, 'I0 (arm D)'), 0.39, 0.15, 'M1 I0')
    rq = val(fits, 2, 'Lq / Ld (arm Q)')
    check(rq is not None and 0.85 * q1.exp['ratio'] <= rq <= 1.12 * q1.exp['ratio'],
          'M1 arm Q Lq / Ld %s within -15 / +12 %% of %.3f' % (rq, q1.exp['ratio']))
    says(verdict_of(gng, 1, A), 'GO', 'M1 angle')
    says(verdict_of(gng, 1, VA), 'GO', 'M1 Vdt A')
    says(verdict_of(gng, 2, VD), 'GO', 'M1 Vdt D')
    says(verdict_of(gng, 3, 'Lq / Ld (arm Q)'), 'GO', 'M1 arm Q against D')
    check('rests on: level rows' in txt and 'rests on: pulses 0 / 1 / 2 at LUT 43 / 86 / 0' in txt,
          'M1 prints what the fits rest on')
    check('no NO-GO line' in gng, 'M1 has no NO-GO line')
    # the angle alone, without arm D: not judged
    fits, gng, _ = fits_run(tmp, 'm1a', [a1], nm, dw, mapf)
    says(verdict_of(gng, 1, A), 'NJ', 'M1 angle without arm D')
    check('no arm D dump' in verdict_of(gng, 1, A), 'M1 angle without arm D says why')
    # M2 / M3: the leftover angle outside -12 ... +70 (the rotor held at +80 / -30 deg)
    for name, off in (('m2', 80.0), ('m3', -30.0)):
        a = Arm(sim, 1, off=off)
        fits, gng, _ = fits_run(tmp, name, [a, d1], nm, dw, mapf)
        near(val(fits, 0, A), off, 6.0, '%s leftover angle' % name.upper(), rel=False)
        says(verdict_of(gng, 1, A), 'NOGO', '%s angle %+.0f' % (name.upper(), off))
    # M4: no saliency (Lq = Ld): arm D's ratio under 1.15, the angle not judged
    a4, d4 = Arm(sim, 1, Lq=180e-6), Arm(sim, 2, Lq=180e-6)
    fits, gng, _ = fits_run(tmp, 'm4', [a4, d4], nm, dw, mapf)
    r = val(fits, 1, RD)
    check(r is not None and 0.95 <= r <= 1.12, 'M4 arm D ratio %s near 1.00' % r)
    says(verdict_of(gng, 1, A), 'NJ', 'M4 angle without saliency')
    check('no saliency' in verdict_of(gng, 1, A), 'M4 says no saliency')
    # M5: Vdt 1.0 V (under 1.2) on both arms; M6: 2.7 V (above 2.5) on arm D (arm A's ramp would pass the cap)
    a5, d5 = Arm(sim, 1, vdt=1.0), Arm(sim, 2, vdt=1.0)
    fits, gng, _ = fits_run(tmp, 'm5', [a5, d5], nm, dw, mapf)
    near(val(fits, 0, VA), 1.0, 0.03, 'M5 Vdt arm A')
    near(val(fits, 1, VD), 1.0, 0.03, 'M5 Vdt arm D')
    says(verdict_of(gng, 1, VA), 'NOGO', 'M5 Vdt A 1.0 V')
    says(verdict_of(gng, 2, VD), 'NOGO', 'M5 Vdt D 1.0 V')
    d6 = Arm(sim, 2, vdt=2.7)
    fits, gng, _ = fits_run(tmp, 'm6', [d6], nm, dw, mapf)
    near(val(fits, 0, VD), 2.7, 0.03, 'M6 Vdt arm D')
    says(verdict_of(gng, 1, VD), 'NOGO', 'M6 Vdt D 2.7 V')
    # M7: the cap: Vdt 2.4 V puts db at 28 of 31 steps: level +4 (32) and the pulses (33) CAPPED
    a7 = Arm(sim, 1, vdt=2.4)
    check(a7.db + 5 > a7.ceiling and any(r['flags'] & 1 for r in a7.rows if r['kind'] == 3),
          'M7 model arm: db %d, ceiling %d: a capped level and capped pulses' % (a7.db, a7.ceiling))
    fits, gng, txt = fits_run(tmp, 'm7', [a7, d1], nm, dw, mapf)
    says(verdict_of(gng, 1, A), 'NJ', 'M7 angle with capped pulses')
    check('CAPPED (applied %d of %d)' % (a7.ceiling, a7.db + 5) in verdict_of(gng, 1, A), 'M7 angle names the cap')
    capped_rows = [n for n, r in enumerate(a7.rows) if r['kind'] == 3 and r['flags'] & 1]
    vr = fits[0].get(VA, {}).get('rests_on', '')
    check(all('row %d (CAPPED)' % n in vr for n in capped_rows), 'M7 Vdt leaves the capped level out: %r' % vr)
    near(val(fits, 0, VA), 2.4, 0.03, 'M7 Vdt arm A from the uncapped levels')
    # M8: a HALL-flagged level (+2) and pulse (1): the level left out of Vdt, the block not judged
    a8 = Arm(sim, 1, hall=((3, 2), (4, 1)))
    fits, gng, _ = fits_run(tmp, 'm8', [a8, d1], nm, dw, mapf)
    n2 = [n for n, r in enumerate(a8.rows) if r['kind'] == 3 and r['k'] == 2][0]
    vr = fits[0].get(VA, {}).get('rests_on', '')
    check('row %d (HALL)' % n2 in vr and ('rows %s ' % n2) not in vr, 'M8 Vdt leaves the HALL level out: %r' % vr)
    near(val(fits, 0, VA), 1.84, 0.03, 'M8 Vdt arm A without the HALL level')
    says(verdict_of(gng, 1, A), 'NJ', 'M8 angle with a HALL pulse')
    check('pulse 1: HALL' in verdict_of(gng, 1, A), 'M8 names the HALL pulse')
    # M9: arm Q against arm D outside 15 % (Q's motor Lq 350, D's 265)
    q9 = Arm(sim, 3, Lq=350e-6)
    fits, gng, _ = fits_run(tmp, 'm9', [d1, q9], nm, dw, mapf)
    says(verdict_of(gng, 2, 'Lq / Ld (arm Q)'), 'NOGO', 'M9 arm Q against arm D')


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
    vb = nm.get(fv_read.VBAT_SYM)
    check(vb is not None and vb[1] == 2, 'nm: %s, 2 bytes, in the elf' % fv_read.VBAT_SYM)
    nm = {k: nm[k] for k in ('fv', 'l2_ram', 'motor_isr', 'fv_drive')}
    nm_f = dict(nm)
    nm_f[fv_read.VBAT_SYM] = vb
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
        mapf_f = os.path.join(tmp, 'fits.map')
        open(mapf_f, 'w').write(map_text(nm_f))
        model_cases(tmp, nm_f, dw, mapf_f, a.repo)
    if FAILS:
        print('fv_read_test: FAIL (%d of %d checks)' % (len(FAILS), N[0]))
        return 1
    print('fv_read_test: ALL OK (%d checks)' % N[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
