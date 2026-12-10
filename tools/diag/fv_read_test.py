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
3. The fits on the host model's arms (tools/foc_host/fv_free.py's plant, REPO/motor.c's LUT; numpy), split as round 14
   ruled: (a) the pass / fail - fv_read's numbers against stored reference values (REF) to 1e-3, every number
   recomputed with numpy from the raw readings to 1e-3, every verdict, flag and exit code (each go / no-go line
   outside its range once, each flag once, capped / HALL / no arm D / no saliency not judged, the clamp's k, a refused
   --clamp); (b) the method's bias against the model's truth, printed as a table (METHOD), never judged.
   --dump-ref prints case m1's numbers in REF's form.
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
                frz_asked=24, frz_idx=300, frz_ms=1205, hall_count=517, hall_pat=5, frz_set=0, vbat_40=163)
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
              'kept from the last completed arm', 'left out of every fit (CAPPED / HALL / HOLE): rows 1, 6, 7',
              'ring 1, time order from its oldest record 300'):
        check(s in txt, 'case A prints %r' % s)
    check('LOOK: not build 457, 489, 493 or 497' not in txt, 'case A: no identity LOOK')
    # the session
    sv = {r['key']: r['value'] for r in rcsv(out, 'fv_session.csv')}
    for k, v in sess.items():
        if k in ('token', 'angle'):
            eq(sv[k], '0x%04X' % v, 'case A session %s' % k)
        else:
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
    f.row(0, kind=9, k=0, asked=1, applied=1, flags=0x0A, angle=0, iq=0, id=0, t_ms=0)   # 0x04 is HOLE since 493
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
    check('HALL+UNKNOWN bits 0x08' in txt, 'case B row 0 flags printed with the unknown bit')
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
# Ld / Lq in the rotor frame). The rotor is held (stiction 1e9 N m) at a known angle; the arms follow foc_fv.c's
# sequence (the ramp from 8 one step a 20 ms to the first mean over 20 counts; A: db + 2 for 0.5 s, the levels with
# the firmware's skip, db between, the ring frozen around the step to the top level (64 records before, 320 after);
# D: on to db + 4, db + 2 for 0.5 s; the pulse block P at db + 5, 23 cycles, 100 ms of 0 around each; Q: the d step on
# D, the rotor put on A for the q step at A - 64; K: the ramp, db + 2 for 0.5 s, the level +2 / +3 / +4 held - 0.2 s
# here, the model is steady long before the firmware's 2 s), every duty through the firmware's min(asked, ceiling, 37)
# and every row's CAPPED mark as the firmware sets it. The records are made from the model's current at ISR1's instant
# through the inverse of the firmware's Park / Clarke (the readings rounded to whole counts) and packed by the
# l2_isr0_record port.
#
# Round 14 split the tolerances in two:
#   (a) THE TOOL'S TEST (pass / fail): fv_read's numbers on these fixed synthetic dumps against REF, stored from this
#       version's output and checked by hand (the check: each was recomputed with numpy from the records' raw readings
#       by its own Park - exact_checks below, run on every case too - and lies where the model's truth puts it), to
#       1e-3 of the value or 1e-3 absolute; and every verdict word, flag and exit code;
#   (b) THE METHOD'S BIAS in this held-rotor model: printed as a table (METHOD, truth against read), NOT a pass
#       criterion; it is on the design page. Neither is the bike's accuracy: that is known only from arm A's two runs.
# REF moves when the model, motor.c's LUT or the sequence changes: then re-check by hand and store it again.
FS = dict(GO='GO', NOGO='NO-GO', NJ='not judged', FLAG='FLAG')


def sim_import(repo):
    sys.path.insert(0, os.path.join(repo, 'tools', 'foc_host'))
    import fv_free as F     # noqa
    import h1_model as M    # noqa
    return F, M, M.load_lut(os.path.join(repo, 'motor.c'))


def encode(seq):
    """[(raw (I1, I2, I3), angle q8.8, duty)] in time order -> the ring's words (l2_isr0_record port: record n carries
    call n's readings and call n - 1's angle / duty / hall / en)"""
    isr = Isr0()
    isr.record((0, 0, 0), seq[0][1], seq[0][2], 3, 1)
    out = []
    for n, (raw, ang, dn) in enumerate(seq):
        nxt = seq[n + 1] if n + 1 < len(seq) else (None, ang, 0)
        out.append(isr.record(raw, nxt[1], nxt[2], 3, 1))
    return out


class Arm:
    """one model arm as a RAM image; .exp holds the model's truth (for the method table only)"""
    CO = 128
    BIAS = (2040, 2052, 2049)
    FRZ_IDX = 250

    def __init__(self, sim, run, Ld=180e-6, Lq=265e-6, off=33.0, vdt=1.84, i0=0.39, vdc=54.6, R=0.068, axis=43,
                 hall=(), offq=0.0, bump=None, ring=True, v40=None, rest_mv=None):
        F, M, lut = sim
        self.F = F
        F.VDT, F.I0 = vdt, i0
        mv = int(round(vdc * 1000))
        self.ceiling = min(37, 1728000 // mv)
        self.run, self.axis, self.vdc = run, axis, vdc
        # fv.vbat_40 at the token (default: the plant's pack, 54.6 V -> 215 = 54.600 V exactly); the reading at rest
        # written to the battery symbol (default: the same pack)
        self.v40 = max(0, min(255, (mv - 46000) // 40)) if v40 is None else v40
        self.mv = mv if rest_mv is None else rest_mv
        self.rows, self.ramp, self.copies, self.raws = [], {}, [], []
        self.hall, self.bump = set(hall), dict(bump or {})
        self.ring = None
        self.frz_asked = 0
        ap = self.ap = lambda d: min(d, self.ceiling, 37)
        dax = (axis + 21) & 0xFF
        ax = axis if run in (1, 4, 5, 6) else dax
        self.p = p = F.Plant(lut, R, Ld, Lq, 1e-4, 1e9, vdc, F.deg(axis) + off)
        tape = self.tape = []
        cyc = p.cycle

        def taped(idx, duty):
            z = cyc(idx, duty)
            tape.append((z, idx, duty))
            return z
        p.cycle = taped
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
                t0 = len(tape)
                sq.run(ax, ap(db + k), F.ms(100), 'level')
                if k == top and ring:                    # the ring around the step to the top level
                    self.ring = [self.rec(z, i, dn) for z, i, dn in tape[t0 - 64:t0 + 320]]
                    self.frz_asked = db + k
                self.row(3, k, db + k, ax, sq.mean64())
                sq.run(ax, ap(db), F.ms(100), 'db')
        if run in (1, 2):
            for k, a in enumerate((ax, (ax + 43) & 0xFF, (ax - 43) & 0xFF)):
                sq.run(a if k == 0 else self.copies[-1][0], 0, F.ms(100), 'zero')
                self.pulse(a, db + 5, 23)
                self.row(4, k, db + 5, a, 0.0)
        elif run == 3:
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
        else:                                            # K: one level, +2 / +3 / +4
            lk = run - 2
            sq.run(ax, ap(db + lk), F.ms(200), 'hold')
            self.row(3, lk, db + lk, ax, sq.mean64())
        self.exp = dict(ratio=Lq / Ld, off=off, vdt=vdt, i0=i0, db=db, rk=R / 25.0 * 1000.0)

    def rec(self, z, a, duty):
        """the model's current (amps, index frame) at LUT a -> the readings (whole counts), the angle, the duty"""
        w = z * cmath.exp(-1j * math.radians(self.F.deg(a))) * self.F.S
        ph = 2 * math.pi * ((a + self.CO) & 0xFF) / 256.0
        iab = complex(w.imag, w.real) * cmath.exp(1j * ph)          # Id + j Iq = I_ab e^(-j phi)
        al, be = iab.real, iab.imag
        ph3 = (al, -al / 2 + SQ3 / 2 * be, -al / 2 - SQ3 / 2 * be)
        return (tuple(max(0, min(4095, int(round(b + i)))) for b, i in zip(self.BIAS, ph3)), a << 8, duty)

    def row(self, kind, k, asked, angle, mean):
        flags = (1 if self.ap(asked) < asked else 0) | (2 if (kind, k) in self.hall else 0)
        self.rows.append(dict(kind=kind, k=k, asked=asked, applied=self.ap(asked), flags=flags, angle=angle,
                              iq=int(round(mean * 8)) + self.bump.get((kind, k), 0), id=0, t_ms=0))

    def pulse(self, a, asked, cycles):
        """a pulse / step: the model's 32 cycles from its start (its duty for `cycles`, then 0), as ring records"""
        duty = self.ap(asked)
        recs = [self.rec(self.p.cycle(a, duty if n < cycles else 0), a, duty if n < cycles else 0) for n in range(32)]
        for _ in range(max(0, cycles - 32)):
            self.p.cycle(a, duty)
        self.copies.append((a, duty, encode(recs)))
        self.raws.append(recs)

    def image(self, nm, dw):
        ram = bytearray(RAM_SIZE)
        f = Fv(ram, nm['fv'][0], dw)
        for k, v in dict(state=7, run=self.run, axis=self.axis, db=self.db, rows=len(self.rows), copies=len(self.copies),
                         frz_ring=0xFF if self.ring is None else 1, frz_asked=self.frz_asked, arms=1,
                         vbat_40=self.v40).items():
            f.put(k, 'B', v)
        f.put('ceiling', 'H', self.ceiling)
        f.put('frz_idx', 'H', self.FRZ_IDX)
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
        if self.ring is not None:
            ro = nm['l2_ram'][0] - RAM_BASE + dw['l2_t'][1]['ring']
            for t, w in enumerate(encode(self.ring)):
                struct.pack_into('<4H', ram, ro + (384 + (self.FRZ_IDX + t) % 384) * 8, *w)    # ring 1
        mi = nm['motor_isr'][0] - RAM_BASE
        struct.pack_into('<B', ram, mi, self.CO)
        struct.pack_into('<3H', ram, mi + 6, *self.BIAS)
        struct.pack_into('<I', ram, mi + 56, 160000)
        struct.pack_into('<H', ram, nm[fv_read.VBAT_SYM][0] - RAM_BASE, self.mv)
        return ram


# the exit code each case must give (the hub's ruling: a NO-GO line exits 1; FLAG and 'not judged' alone exit 0)
WANT_RC = dict(m1=0, m1a=0, m2=1, m3=1, m4=0, m5=1, m6=1, m7=0, m8=0, m9=0, rk=1, resid=0, i0lo=0, i0d=0, sal=0,
               twoA=0, ring0=0, ringflat=0, kbad=0, m350=0, ang3=0, ang63=0, resid2=0, resid0=0, q350=0, ringhole=0, k22=0, k2=0, q2d=0, v0=0,
               v1=0, v2=0)


def fits_run(tmp, name, arms, nm, dw, mapf, extra=(), images=None):
    paths = []
    for n, arm in enumerate(arms):
        p = os.path.join(tmp, '%s_%d.bin' % (name, n))
        open(p, 'wb').write(images[n] if images and images[n] is not None else arm.image(nm, dw))
        paths.append(p)
    out = os.path.join(tmp, 'csv_' + name)
    rc, txt = run(paths + ['--map', mapf, '--csv', out] + list(extra))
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


def close(got, want, what, tol=1e-3):
    ok = got is not None and want is not None and abs(got - want) <= tol * max(1.0, abs(want))
    check(ok, '%s: got %s, want %s (to %g)' % (what, got, want, tol))


def says(line, word, what):
    if word == 'GO':
        ok = bool(re.search(r'\sGO(\s|$)', line)) and 'NO-GO' not in line
    else:
        ok = FS[word] in line
    check(ok, '%s says %s: %r' % (what, FS[word], line.strip() or '(no such line)'))


Q_A = 'Lq / Ld (arm A, phase axes)'
Q_ANG = 'leftover angle (arm A)'
Q_VA = 'Vdt a leg (arm A, intercept x 3/4)'
Q_RK = 'R / k (arm A\'s slope)'
Q_RING = 'arm A\'s ring holds the step'
Q_D = 'Lq / Ld (arm D)'
Q_VD = 'Vdt a leg (arm D, intercept x sqrt(3)/2)'
Q_I0 = 'I0 (arm D, one phase\'s band)'
Q_Q = 'Lq / Ld (arm Q)'
Q_K = 'k (clamp)'


def np_along(raw, ang, co, bias):
    """the firmware's Iq of one reading, written another way (complex: Iq = Im(I_ab e^(-j phi)))"""
    iu, iv, iw = (raw[c] - bias[c] for c in range(3))
    iab = complex((2 * iu - iv - iw) / 3.0, (iv - iw) / SQ3)
    return (iab * cmath.exp(-1j * 2 * math.pi * (((ang + (co << 8)) & 0xFFFF) >> 8) / 256.0)).imag


def used_mv(arm):
    """the pack fv_read must use: fv.vbat_40's when it is not 0, else the reading at rest"""
    return 46000 + 40 * arm.v40 if arm.v40 else arm.mv


def np_fits(arm, thr):
    """every number fv_read gives for this arm, recomputed with numpy from the arm's raw readings, ramp and rows"""
    import numpy as np
    out = {}
    vs = used_mv(arm) / 1000.0 * 0.55 / 256.0
    incs = []
    prow = [r for r in arm.rows if r['kind'] in (4, 5)]
    for k, recs in enumerate(arm.raws):
        y = [np_along(recs[n][0], recs[n][1], arm.CO, arm.BIAS) for n in range(5, 20)]
        incs.append(np.polyfit(np.arange(5, 20), y, 1)[0] * 14.0)
        if not prow[k]['flags']:                         # fv_read gives no increment for a CAPPED / HALL pulse
            out['increment %s %d' % ('step' if arm.run == 3 else 'pulse', k)] = incs[-1]
    if arm.run in (1, 2) and all(not (r['flags']) for r in arm.rows if r['kind'] == 4):
        th = [2 * math.radians(c[0] * 360.0 / 256.0) for c in arm.copies]
        c, a, b = np.linalg.solve(np.array([[1.0, math.cos(t), math.sin(t)] for t in th]), np.array(incs))
        p = math.hypot(a, b)
        out[Q_A if arm.run == 1 else Q_D] = (c + p) / (c - p)
        if arm.run == 1:
            out[Q_ANG] = (math.degrees(math.atan2(b, a)) / 2.0 - arm.axis * 360.0 / 256.0 + 90.0) % 180.0 - 90.0
    if arm.run == 3:
        out[Q_Q] = incs[0] / incs[1]
    if arm.run == 1:
        lv = [r for r in arm.rows if r['kind'] == 3 and not r['flags'] and r['iq'] / 8.0 > thr]
        if len(lv) >= 2:
            sl, ic = np.polyfit([r['applied'] for r in lv], [r['iq'] / 8.0 for r in lv], 1)
            out[Q_VA] = -ic / sl * vs * 0.75
            out[Q_RK] = vs / sl * 1000.0
    if arm.run == 2:
        top = min(arm.ceiling, 37)
        fl = [d for d in range(8, arm.db) if d <= top]
        st = [d for d in range(arm.db, arm.db + 5) if d <= top]
        bs, as_ = np.polyfit(st, [arm.ramp[d] / 8.0 for d in st], 1)
        out[Q_VD] = -as_ / bs * vs * SQ3 / 2
        bf, af = np.polyfit(fl, [arm.ramp[d] / 8.0 for d in fl], 1)
        dk = (af - as_) / (bs - bf)
        out[Q_I0] = (af + bf * dk) * SQ3 / 2
    return out


def exact_checks(fits, n, arm, thr, what):
    """fv_read's arithmetic against numpy on the same raw inputs (part of (a): the tool, not the method)"""
    for q, v in np_fits(arm, thr).items():
        close(val(fits, n, q), v, '%s %s against numpy' % (what, q))


METHOD = []     # (case, quantity, truth, read): part (b), printed, never judged


def method(case, q, truth, got):
    METHOD.append((case, q, truth, got))


# (a)'s stored numbers: this version's output on the fixed dumps, each checked by hand against numpy (exact_checks)
# and against the model's truth (the METHOD table): [case][dump][quantity] = value
REF = {
    'm1': [{Q_A: 1.40525, Q_ANG: 31.65179, Q_VA: 1.828007, Q_RK: 2.753631, Q_RING: 64.0,
            'increment pulse 0': 51.917612, 'increment pulse 1': 52.617468, 'increment pulse 2': 40.154711},
           {Q_D: 1.386953, Q_VD: 1.832709, Q_I0: 9.731385,
            'increment pulse 0': 53.416667, 'increment pulse 1': 43.019242, 'increment pulse 2': 41.404755},
           {Q_Q: 1.364774, 'increment step 0': 53.366667, 'increment step 1': 39.102943},
           {Q_K: 25.0}, {Q_K: 25.0}, {Q_K: 25.0}],
}


def check_ref(case, fits):
    if case not in REF:
        return
    for n, d in enumerate(REF[case]):
        for q, v in d.items():
            close(val(fits, n, q), v, '%s dump %d %s against REF' % (case, n + 1, q))


def model_cases(tmp, nm, dw, mapf, repo, dump_ref=False):
    sim = sim_import(repo)
    # M1: arms A, D, Q and the three K arms; the clamp read as the model's own current at k 25 (true): all inside
    a1, d1, q1 = Arm(sim, 1, off=33.0), Arm(sim, 2, off=33.0), Arm(sim, 3, offq=0.0)
    ks = [Arm(sim, r) for r in (4, 5, 6)]
    clamp = ['--clamp', '4:%.4f' % (ks[0].rows[-1]['iq'] / 8.0 / 25.0), '--clamp', '5:%.4f' % (ks[1].rows[-1]['iq'] / 200.0),
             '--clamp', '6:%.4f' % (ks[2].rows[-1]['iq'] / 200.0)]
    fits, gng, txt = fits_run(tmp, 'm1', [a1, d1, q1] + ks, nm, dw, mapf, clamp)
    i0 = np_fits(d1, 0)[Q_I0]
    for n, arm in enumerate([a1, d1, q1]):
        exact_checks(fits, n, arm, 2.5 * i0, 'm1 dump %d' % (n + 1))
    if dump_ref:
        print('REF m1 = %r' % [{q: round(float(r['value']), 6) for q, r in f.items() if r['value']} for f in fits])
    check_ref('m1', fits)
    # the per-arm voltage: vbat_40 215 = 54.600 V, the pack the arms ran at; each result names it
    for n, arm in enumerate([a1, d1]):
        check(arm.v40 == 215, 'm1 dump %d: vbat_40 215' % (n + 1))
    check('vbat_40        215      54.600 V (the pack at the arm\'s token)' in txt, 'm1: vbat_40 in the session block')
    check('the pack 54.600 V (the pack at the arm\'s token, fv.vbat_40 215)' in txt, 'm1: the step volts\' pack named')
    for n, q in ((0, Q_VA), (0, Q_RK), (1, Q_VD)):
        r = fits[n][q]['rests_on']
        check('pack 54.600 V, the pack at the arm\'s token, fv.vbat_40 215' in r and 'sag' not in r,
              'm1 %s rests on the per-arm pack: %r' % (q, r))
    for n, k in enumerate(ks):
        close(val(fits, 3 + n, Q_K), k.rows[-1]['iq'] / 8.0 / float(clamp[2 * n + 1].split(':')[1]), 'm1 k %d' % n)
    says(verdict_of(gng, 1, Q_ANG), 'GO', 'M1 angle')
    says(verdict_of(gng, 2, Q_VD), 'GO', 'M1 Vdt D (judged)')
    check('reported (Vdt is judged on arm D)' in verdict_of(gng, 1, Q_VA), 'M1 Vdt A reported, not judged')
    says(verdict_of(gng, 1, Q_RK), 'GO', 'M1 R / k')
    check(' agrees' in verdict_of(gng, 3, Q_Q) and 'disagrees' not in verdict_of(gng, 3, Q_Q), 'M1 arm Q agrees with D')
    check('holds the step: at t 64 ' in verdict_of(gng, 1, Q_RING), 'M1 arm A\'s ring holds the step at t 64')
    check('counts' in verdict_of(gng, 2, Q_I0) and '+-30 % at best' in verdict_of(gng, 2, Q_I0)
          and 'k 25.00 counts / A (the clamp, 3 readings through zero)' in verdict_of(gng, 2, Q_I0),
          'M1 I0 in counts first, amps with the clamp\'s k, +-30 %')
    rline = [l for l in gng.splitlines() if 'R (R / k x the clamp\'s k)' in l]
    check(len(rline) == 1 and re.search(r'\sGO\s', rline[0]) is not None, 'M1 R from the clamp\'s k: GO')
    check('2.5 x I0 9.73 counts from dump 2' in txt, 'M1 arm A\'s levels above 2.5 x arm D\'s I0')
    check('reads about 5-8 % low' in gng, 'M1 the curvature note')
    check('no NO-GO line' in gng and 'arm A\'s two runs' in gng, 'M1 no NO-GO; the accuracy sentence')
    for q, n, arm in ((Q_D, 1, d1), (Q_Q, 2, q1)):
        method('M1', q, arm.exp['ratio'], val(fits, n, q))
    method('M1', Q_A + ' (reported)', a1.exp['ratio'], val(fits, 0, Q_A))
    method('M1', Q_ANG, a1.exp['off'], val(fits, 0, Q_ANG))
    method('M1', Q_VA, a1.exp['vdt'], val(fits, 0, Q_VA))
    method('M1', Q_VD, d1.exp['vdt'], val(fits, 1, Q_VD))
    method('M1', 'I0 in amps (counts / 25)', d1.exp['i0'], (val(fits, 1, Q_I0) or 0) / 25.0)
    method('M1', Q_RK, a1.exp['rk'], val(fits, 0, Q_RK))
    # vbat_40 0 (an image before it): the reading at rest, said so with its sag caveat; the same numbers at 54.6 V
    a0v, d0v = Arm(sim, 1, v40=0), Arm(sim, 2, v40=0)
    fits, gng, txt = fits_run(tmp, 'v0', [a0v, d0v], nm, dw, mapf)
    check('vbat_40        0        0: none (an image before it, or 46.0 V or below): the step volts use the reading '
          'at rest' in txt, 'v0: vbat_40 0 in the session block')
    for n, q in ((0, Q_VA), (0, Q_RK), (1, Q_VD)):
        r = fits[n][q]['rests_on']
        check('pack 54.600 V, at rest at the dump (fv.vbat_40 0): the arm\'s sag is not in it' in r,
              'v0 %s rests on the reading at rest: %r' % (q, r))
    close(val(fits, 1, Q_VD), REF['m1'][1][Q_VD], 'v0 Vdt D at rest 54.6 V = m1\'s')
    exact_checks(fits, 0, a0v, 2.5 * i0, 'v0 A')
    exact_checks(fits, 1, d0v, 0, 'v0 D')
    # the per-arm pack 54.6 V, the reading at rest 53.6 V: Vdt and R / k follow the per-arm one (m1's numbers)
    a1v, d1v = Arm(sim, 1, rest_mv=53600), Arm(sim, 2, rest_mv=53600)
    fits, gng, txt = fits_run(tmp, 'v1', [a1v, d1v], nm, dw, mapf)
    close(val(fits, 1, Q_VD), REF['m1'][1][Q_VD], 'v1 Vdt D follows the per-arm 54.6 V, not the 53.6 V at rest')
    close(val(fits, 0, Q_VA), REF['m1'][0][Q_VA], 'v1 Vdt A follows the per-arm pack')
    close(val(fits, 0, Q_RK), REF['m1'][0][Q_RK], 'v1 R / k follows the per-arm pack')
    check('the reading at rest at the dump 53.600 V' in txt, 'v1: the reading at rest printed beside it')
    exact_checks(fits, 0, a1v, 2.5 * i0, 'v1 A')
    exact_checks(fits, 1, d1v, 0, 'v1 D')
    # and the other way: the per-arm 53.6 V (byte 190), at rest 54.6: Vdt D scales by 53.6 / 54.6
    d2v = Arm(sim, 2, v40=190)
    fits, gng, txt = fits_run(tmp, 'v2', [d2v], nm, dw, mapf)
    close(val(fits, 0, Q_VD), REF['m1'][1][Q_VD] * 53.6 / 54.6, 'v2 Vdt D at the per-arm 53.6 V')
    exact_checks(fits, 0, d2v, 0, 'v2 D')
    # the angle alone: arm D not in; the levels then above the page's 60 counts
    fits, gng, txt = fits_run(tmp, 'm1a', [a1], nm, dw, mapf)
    says(verdict_of(gng, 1, Q_ANG), 'NJ', 'M1 angle without arm D')
    check('no arm D dump' in verdict_of(gng, 1, Q_ANG), 'M1 angle without arm D says why')
    check('above 60.0 counts (arm D not in: the page\'s 60 counts)' in txt, 'M1a the 60 counts without arm D')
    exact_checks(fits, 0, a1, 60.0, 'm1a')
    # M2 / M3: the angle outside -12 ... +70 (the rotor held at +80 / -30 deg): NO-GO
    for name, off in (('m2', 80.0), ('m3', -30.0)):
        a = Arm(sim, 1, off=off)
        fits, gng, _ = fits_run(tmp, name, [a, d1], nm, dw, mapf)
        exact_checks(fits, 0, a, 2.5 * i0, name)
        says(verdict_of(gng, 1, Q_ANG), 'NOGO', '%s angle %+.0f' % (name.upper(), off))
        method(name.upper(), Q_ANG, off, val(fits, 0, Q_ANG))
    # M4: no saliency (Lq = Ld): the angle not judged
    a4, d4 = Arm(sim, 1, Lq=180e-6), Arm(sim, 2, Lq=180e-6)
    fits, gng, _ = fits_run(tmp, 'm4', [a4, d4], nm, dw, mapf)
    exact_checks(fits, 1, d4, 0, 'm4 D')
    says(verdict_of(gng, 1, Q_ANG), 'NJ', 'M4 angle without saliency')
    check('no saliency' in verdict_of(gng, 1, Q_ANG), 'M4 says no saliency')
    method('M4', Q_D, 1.0, val(fits, 1, Q_D))
    # saliency not repeatable: two arm D dumps, one above 1.15 and one not: a FLAG, the angle not judged
    fits, gng, _ = fits_run(tmp, 'sal', [a1, d1, d4], nm, dw, mapf)
    check('FLAG: saliency not repeatable' in gng, 'two D dumps across 1.15: saliency not repeatable')
    check('not judged: saliency not repeatable' in verdict_of(gng, 1, Q_ANG), 'the angle not judged then')
    # M5: Vdt 1.0 V: NO-GO on arm D, arm A's reported; M6: 2.7 V on arm D: NO-GO
    a5, d5 = Arm(sim, 1, vdt=1.0), Arm(sim, 2, vdt=1.0)
    fits, gng, _ = fits_run(tmp, 'm5', [a5, d5], nm, dw, mapf)
    i05 = np_fits(d5, 0)[Q_I0]
    exact_checks(fits, 0, a5, 2.5 * i05, 'm5 A')
    exact_checks(fits, 1, d5, 0, 'm5 D')
    says(verdict_of(gng, 2, Q_VD), 'NOGO', 'M5 Vdt D 1.0 V')
    check('reported' in verdict_of(gng, 1, Q_VA) and 'NO-GO' not in verdict_of(gng, 1, Q_VA), 'M5 Vdt A only reported')
    method('M5', Q_VA, 1.0, val(fits, 0, Q_VA))
    method('M5', Q_VD, 1.0, val(fits, 1, Q_VD))
    d6 = Arm(sim, 2, vdt=2.7)
    fits, gng, _ = fits_run(tmp, 'm6', [d6], nm, dw, mapf)
    exact_checks(fits, 0, d6, 0, 'm6')
    says(verdict_of(gng, 1, Q_VD), 'NOGO', 'M6 Vdt D 2.7 V')
    says(verdict_of(gng, 1, Q_D), 'NJ', 'M6 D ratio with capped pulses')
    method('M6', Q_VD, 2.7, val(fits, 0, Q_VD))
    # M7: the cap: Vdt 2.4 V puts db at 28 of 31: level +4 (32) and the pulses (33) CAPPED
    a7 = Arm(sim, 1, vdt=2.4)
    check(a7.db + 5 > a7.ceiling and any(r['flags'] & 1 for r in a7.rows if r['kind'] == 3),
          'M7 model arm: db %d, ceiling %d: a capped level and capped pulses' % (a7.db, a7.ceiling))
    fits, gng, txt = fits_run(tmp, 'm7', [a7, d1], nm, dw, mapf)
    exact_checks(fits, 0, a7, 2.5 * i0, 'm7')
    says(verdict_of(gng, 1, Q_ANG), 'NJ', 'M7 angle with capped pulses')
    check('CAPPED (applied %d of %d)' % (a7.ceiling, a7.db + 5) in verdict_of(gng, 1, Q_ANG), 'M7 angle names the cap')
    vr = fits[0].get(Q_VA, {}).get('rests_on', '')
    check(all('row %d (CAPPED)' % n in vr for n, r in enumerate(a7.rows) if r['kind'] == 3 and r['flags'] & 1),
          'M7 Vdt A leaves the capped level out: %r' % vr)
    method('M7', Q_VA, 2.4, val(fits, 0, Q_VA))
    # M8: a HALL-flagged level (+2) and pulse (1): the level left out, the block not judged
    a8 = Arm(sim, 1, hall=((3, 2), (4, 1)))
    fits, gng, _ = fits_run(tmp, 'm8', [a8, d1], nm, dw, mapf)
    n2 = [n for n, r in enumerate(a8.rows) if r['kind'] == 3 and r['k'] == 2][0]
    vr = fits[0].get(Q_VA, {}).get('rests_on', '')
    check('row %d (HALL)' % n2 in vr, 'M8 Vdt leaves the HALL level out: %r' % vr)
    says(verdict_of(gng, 1, Q_ANG), 'NJ', 'M8 angle with a HALL pulse')
    check('pulse 1: HALL' in verdict_of(gng, 1, Q_ANG), 'M8 names the HALL pulse')
    # M9: arm Q against arm D beyond 25 % (Q's motor Lq 450): a FLAG, not a NO-GO (exit 0)
    q9 = Arm(sim, 3, Lq=450e-6)
    fits, gng, _ = fits_run(tmp, 'm9', [d1, q9], nm, dw, mapf)
    says(verdict_of(gng, 2, Q_Q), 'FLAG', 'M9 arm Q against arm D')
    method('M9', Q_Q, 2.5, val(fits, 1, Q_Q))
    # arm Q's motor Lq 350 against arm D's 265: about +25 % - inside the 25 % (it would be a flag at 15 %)
    q35 = Arm(sim, 3, Lq=350e-6)
    fits, gng, _ = fits_run(tmp, 'q350', [d1, q35], nm, dw, mapf)
    check(' agrees (+24.' in verdict_of(gng, 2, Q_Q) and 'disagrees' not in verdict_of(gng, 2, Q_Q), 'Q at +24 %% agrees: %r' % verdict_of(gng, 2, Q_Q))
    # arm Q with two judged arm D dumps (1.387 and 1.866): each difference printed, none judged - even the one beyond
    # 25 % (the hub, 2026-12-09)
    a35, d35 = Arm(sim, 1, Lq=350e-6), Arm(sim, 2, Lq=350e-6)
    fits, gng, _ = fits_run(tmp, 'q2d', [d1, d35, q1], nm, dw, mapf)
    ql = verdict_of(gng, 3, Q_Q)
    qv, r1, r2 = val(fits, 2, Q_Q), val(fits, 0, Q_D), val(fits, 1, Q_D)
    check('reported, not judged (2 judged arm D ratios)' in ql and 'FLAG' not in ql and 'agrees' not in ql
          and '%+.1f %% against dump 1\'s %.3f' % ((qv / r1 - 1) * 100, r1) in ql
          and '%+.1f %% against dump 2\'s %.3f' % ((qv / r2 - 1) * 100, r2) in ql, 'Q with two D dumps: %r' % ql)
    check(abs(qv / r2 - 1) > 0.25, 'q2d: one difference beyond 25 %% (%.3f / %.3f), still not judged' % (qv, r2))
    # R / k outside +-30 % (R 120 mOhm): NO-GO
    ar = Arm(sim, 1, R=0.120)
    fits, gng, _ = fits_run(tmp, 'rk', [ar, d1], nm, dw, mapf)
    exact_checks(fits, 0, ar, 2.5 * i0, 'rk')
    says(verdict_of(gng, 1, Q_RK), 'NOGO', 'R / k at R 120 mOhm')
    method('RK', Q_RK, ar.exp['rk'], val(fits, 0, Q_RK))
    # arm A's line with one level off by 40 counts: the residual flag; R / k then not judged
    ab = Arm(sim, 1, bump={(3, 3): 320})
    fits, gng, _ = fits_run(tmp, 'resid', [ab, d1], nm, dw, mapf)
    says(verdict_of(gng, 1, Q_VA), 'FLAG', 'a level 40 counts off the line')
    check('not judged: arm A\'s line is flagged' in verdict_of(gng, 1, Q_RK), 'R / k not judged on a flagged line')
    # the residual's line: a level 25 counts off (residual about 17.5, a third of a step is 14.2): flagged; 8 counts
    # off (residual about 5.6): not
    for name, bump, want in (('resid2', 200, True), ('resid0', 64, False)):
        ab2 = Arm(sim, 1, bump={(3, 3): bump})
        fits, gng, _ = fits_run(tmp, name, [ab2, d1], nm, dw, mapf)
        check(('FLAG' in verdict_of(gng, 1, Q_VA)) == want, '%s: a level %d counts off flagged: %s' % (name, bump // 8, want))
        exact_checks(fits, 0, ab2, 2.5 * i0, name)
    # I0 0.6 A: arm A alone has no level above 60 counts (not judged); with its arm D, above 2.5 x I0
    a6, d6b = Arm(sim, 1, i0=0.6), Arm(sim, 2, i0=0.6)
    fits, gng, _ = fits_run(tmp, 'i0lo', [a6], nm, dw, mapf)
    check('not judged: ' in verdict_of(gng, 1, Q_VA) and 'level(s) usable' in verdict_of(gng, 1, Q_VA),
          'I0 0.6 A, arm A alone: no level above 60 counts')
    fits, gng, txt = fits_run(tmp, 'i0d', [a6, d6b], nm, dw, mapf)
    i06 = np_fits(d6b, 0)[Q_I0]
    check('above %.1f counts (2.5 x I0 %.2f counts from dump 2)' % (2.5 * i06, i06) in txt,
          'I0 0.6 A: arm A\'s levels above 2.5 x arm D\'s I0 (%.1f counts)' % (2.5 * i06))
    check(any('(%.1f counts, not above %.1f)' % (r['iq'] / 8.0, 2.5 * i06) in txt for r in a6.rows if r['kind'] == 3),
          'I0 0.6 A: a level under 2.5 x I0 left out by name')
    exact_checks(fits, 0, a6, 2.5 * i06, 'i0d A')
    exact_checks(fits, 1, d6b, 0, 'i0d D')
    method('I0 0.6', 'I0 in amps (counts / 25)', 0.6, (val(fits, 1, Q_I0) or 0) / 25.0)
    method('I0 0.6', Q_VA, 1.84, val(fits, 0, Q_VA))
    method('I0 0.6', Q_VD, 1.84, val(fits, 1, Q_VD))
    # arm A twice: side by side
    a1b = Arm(sim, 1, off=36.0)
    fits, gng, _ = fits_run(tmp, 'twoA', [a1, d1, a1b], nm, dw, mapf)
    check('ARM A, RUN BY RUN' in gng and 'dump 1          dump 3' in gng, 'arm A\'s two runs side by side')
    # the ring: none frozen, and one without a step: FLAG (exit 0)
    a0 = Arm(sim, 1, ring=False)
    fits, gng, _ = fits_run(tmp, 'ring0', [a0, d1], nm, dw, mapf)
    says(verdict_of(gng, 1, Q_RING), 'FLAG', 'no frozen ring')
    im = bytearray(a1.image(nm, dw))
    f = Fv(im, nm['fv'][0], dw)
    f.put('frz_asked', 'B', a1.frz_asked + 7)           # a step the ring does not hold
    fits, gng, _ = fits_run(tmp, 'ringflat', [a1, d1], nm, dw, mapf, images=[bytes(im), None])
    says(verdict_of(gng, 1, Q_RING), 'FLAG', 'a ring without the step')
    saved = a1.ring                                     # the step's duty broken once 6 records after it
    a1.ring = list(saved)
    a1.ring[70] = (saved[70][0], saved[70][1], saved[60][2])
    im = a1.image(nm, dw)
    a1.ring = saved
    fits, gng, _ = fits_run(tmp, 'ringhole', [a1, d1], nm, dw, mapf, images=[im, None])
    check('FLAG: the step at t 64 is not held' in verdict_of(gng, 1, Q_RING), 'a step not held: %r'
          % verdict_of(gng, 1, Q_RING))
    # the clamp at k 22 (every reading 25 / 22 of the model's amps): k through zero 22, R = R / k x 22
    c22 = []
    for n, k in enumerate(ks):
        c22 += ['--clamp', '%d:%.5f' % (n + 2, k.rows[-1]['iq'] / 8.0 / 22.0)]
    fits, gng, txt = fits_run(tmp, 'k22', [a1] + ks, nm, dw, mapf, c22)
    kl = [l for l in gng.splitlines() if 'k (counts / A, the clamp, 3 readings through zero)' in l]
    check(len(kl) == 1 and ' 22.000 counts/A ' in kl[0], 'k 22 through zero: %r' % kl)
    rl = [l for l in gng.splitlines() if 'R (R / k x the clamp\'s k)' in l]
    want = val(fits, 0, Q_RK) * 22.0
    check(len(rl) == 1 and ('%.3f mOhm' % want) in rl[0], 'R = R / k x 22 = %.3f mOhm: %r' % (want, rl))
    K1 = 'k from fewer than 3 clamp readings: a single-point value, not a fit'
    check(K1 not in gng, 'k from 3 readings: no single-point line')
    # two clamp readings: k said to be a single-point value (the hub, 2026-12-09)
    fits, gng, _ = fits_run(tmp, 'k2', [a1] + ks[:2], nm, dw, mapf, c22[:4])
    check(K1 in gng, 'k from 2 readings: %r' % K1)
    check('k (counts / A, the clamp, 2 readings through zero)' in gng, 'k from 2 readings still printed')
    # a nonsense clamp reading (10 x): its k flagged at once
    fits, gng, _ = fits_run(tmp, 'kbad', [ks[0]], nm, dw, mapf, ['--clamp', '1:%.4f' % (ks[0].rows[-1]['iq'] / 20.0)])
    says(verdict_of(gng, 1, Q_K), 'FLAG', 'a clamp reading giving k 2.5')
    rc, txt = run([os.path.join(tmp, 'm1_0.bin'), '--map', mapf, '--clamp', '1:3.0'])
    eq(rc, 2, 'a clamp reading for an arm A dump: refused')
    # (b) only: more of the method's bias (Lq 350, the angle at +3 / +63) - their numbers checked against numpy, their
    # bias printed
    fits, gng, _ = fits_run(tmp, 'm350', [a35, d35], nm, dw, mapf)
    exact_checks(fits, 1, d35, 0, 'm350 D')
    method('Lq 350', Q_D, a35.exp['ratio'], val(fits, 1, Q_D))
    method('Lq 350', Q_A + ' (reported)', a35.exp['ratio'], val(fits, 0, Q_A))
    method('Lq 350', Q_ANG, 33.0, val(fits, 0, Q_ANG))
    for name, off in (('ang3', 3.0), ('ang63', 63.0)):
        a = Arm(sim, 1, off=off)
        fits, gng, _ = fits_run(tmp, name, [a, d1], nm, dw, mapf)
        exact_checks(fits, 0, a, 2.5 * i0, name)
        method(name.upper(), Q_ANG, off, val(fits, 0, Q_ANG))
    # (b): the method's bias in this model - printed, not judged
    print('METHOD (the held-rotor model: the truth against what the method reads; not pass criteria):')
    for case, q, truth, got in METHOD:
        if got is None:
            d = ''
        elif 'angle' in q:
            d = '  (%+.1f deg)' % (got - truth)
        else:
            d = '  (%+.1f %%)' % ((got / truth - 1) * 100)
        print('  %-8s %-42s truth %8.3f  read %s%s' % (case, q, truth, '%8.3f' % got if got is not None else '       -', d))


def ident_cases(tmp, mapf):
    """489 (457 + M44 + M49, 2026-12-10) and 493 (+ ISR0's hold count): case A's dump under the identities 489 and 493
    (no LOOK), 497 (no LOOK), 485, 4890 and 4930 (a LOOK)"""
    ram = open(os.path.join(tmp, 'ride_a', 'ram_all.bin'), 'rb').read()
    for tag, ident, look in (('489', b'OSF860C-DIAG build=489 variant=reg-rel-fv STAND ONLY', False),
                             ('485', b'OSF860C-DIAG build=485 variant=reg-rel-tqrec', True),
                             ('4890', b'OSF860C-DIAG build=4890 variant=reg-rel-fv', True),
                             ('493', b'OSF860C-DIAG build=493 variant=reg-rel-fv-m44 STAND ONLY', False),
                             ('497', b'OSF860C-DIAG build=497 variant=reg-rel-fv-m44 STAND ONLY', False),
                             ('4930', b'OSF860C-DIAG build=4930 variant=reg-rel-fv', True)):
        d = os.path.join(tmp, 'ident_' + tag)
        os.makedirs(d)
        open(os.path.join(d, 'ram_all.bin'), 'wb').write(ram)
        open(os.path.join(d, 'ident.bin'), 'wb').write(b'\xff' * 64 + ident + b'\x00')
        rc, txt = run([d, '--map', mapf])
        eq(rc, 0, 'identity %s: exit' % tag)
        check(('LOOK: not build 457, 489, 493 or 497' in txt) == look, 'identity %s: %s' % (tag, 'a LOOK' if look else 'no LOOK'))


def hole_case(tmp, nm, mapf):
    """493 (abort 15, the hub's ruling of 2026-12-10): case A's dump with the arm ended by abort 15 - fv.abort 15, every row
    FV_ROW_HOLE (as fv_exit marks them), fv_hold_exp 1 when the map has it: the abort and HOLE named, every row left out,
    the arm not judged at all"""
    ram = bytearray(open(os.path.join(tmp, 'ride_a', 'ram_all.bin'), 'rb').read())
    fva = nm['fv'][0] - RAM_BASE
    ram[fva + 1] = 15
    nrows = ram[fva + 32]
    for i in range(nrows):
        ram[fva + 124 + 12 * i + 4] |= 0x04
    for tag, maps in (('hole', mapf),):
        d = os.path.join(tmp, 'ident_' + tag)
        os.makedirs(d)
        open(os.path.join(d, 'ram_all.bin'), 'wb').write(bytes(ram))
        open(os.path.join(d, 'ident.bin'), 'wb').write(b'\xff' * 64 + b'OSF860C-DIAG build=493 variant=reg-rel-fv-m44 STAND ONLY\x00')
        rc, txt = run([d, '--map', maps])
        eq(rc, 0, 'abort 15: exit')
        check('493: a hold ran out' in txt, 'abort 15: the abort named')
        check('left out of every fit (CAPPED / HALL / HOLE): rows %s' % ', '.join(str(i) for i in range(nrows)) in txt
              or 'left out of every fit (CAPPED / HALL / HOLE): rows %s' % ', '.join(str(i + 1) for i in range(nrows)) in txt,
              'abort 15: every row left out (%d rows)' % nrows)
        check(txt.count('HOLE') >= nrows, 'abort 15: HOLE printed on every row')
        check('not judged: a hold had a hole' in txt, 'abort 15: the arm not judged')
        check('LOOK: ended, but the last abort (15)' not in txt, 'abort 15 ends the session (no LOOK)')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--elf')
    ap.add_argument('--map')
    ap.add_argument('--repo', default=os.path.normpath(os.path.join(HERE, '..', '..')))
    ap.add_argument('--dump-ref', action='store_true',
                    help='print case m1\'s numbers in REF\'s form (to store after a hand check)')
    a = ap.parse_args()
    elf = a.elf
    if not elf:
        f = sorted(glob.glob(os.path.join(os.environ.get('OSF_REL') or os.path.join(a.repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'),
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
        ident_cases(tmp, mapf)
        hole_case(tmp, nm, mapf)
        case_b(tmp, nm, dw, mapf)
        case_c(tmp, nm, dw, mapf)
        refusals(tmp, nm)
        mapf_f = os.path.join(tmp, 'fits.map')
        open(mapf_f, 'w').write(map_text(nm_f))
        model_cases(tmp, nm_f, dw, mapf_f, a.repo, a.dump_ref)
    if FAILS:
        print('fv_read_test: FAIL (%d of %d checks)' % (len(FAILS), N[0]))
        return 1
    print('fv_read_test: ALL OK (%d checks)' % N[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())

