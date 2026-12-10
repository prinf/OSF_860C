#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_read.py - M46: build 457's fixed-vector test, read out of a pitstop RAM dump (ebike-docs research/foc/fixed-vector-
step-design-2026-12-09.md: "The ring and the copied records", "What the hub's tool must set and read").

    python3 -I fv_read.py DUMP [DUMP ...] --map MAP [--csv OUTDIR] [--k COUNTS_PER_A] [--clamp N:AMPS ...]

One DUMP per arm (the hub dumps after each); several are read in turn and judged together at the end (arm A's
leftover angle needs arm D's ratio).

DUMP: a folder pitstop.sh wrote (its ram_all.bin: `savebin ram_all.bin 0x20000000 0x4000`, 16 KB of SRAM from
0x20000000; ident.bin, when there, is printed as the identity), or such a RAM file itself. The format is
pitstop.sh's (research/foc/lead-trim-second-analysis-2026-12-04/pitstop.sh) as ride_verdict.py reads it; ride_check.py
reads only the flash files of the same folder. MAP: the image's GNU ld map (the symbols fv, fv_drive, l2_ram, motor_isr with
their input sections' sizes): 457's, or 489's (457 + M44 + M49, 2026-12-10: these four and the pack voltage at the same
addresses as in 457 - M44's .bss moves only symbols from 0x2000207C on - but give the map of the image the bike carries).
The identity must read build=457, 489, 493 or 497, or a LOOK is printed.

The layouts are computed here from foc_fv.h / foc_l2.h / motor.h with the ARM EABI's natural alignment (fv_read_test.py
checks every member's offset against the elf's DWARF). The map's sizes of fv, l2_ram and motor_isr must equal the
layouts' sizes, or the tool refuses (exit 2): a dump of another layout is never decoded.

Printed: the session (state, abort, refusal and their meanings, ended, arms, the axis, db, the ceiling, the halls),
the results table (iq / id: 15-bit means, counts = value / 8), the ramp's means, the three copied pulses / steps and the
frozen ring in time order from fv.frz_idx (when fv.frz_ring is 0 / 1). Every record: I1, I2, I3 (12 bits), hall, en,
duty (bit 7 in word 0 bit 15, bits 6-4 in word 1 bits 15-13, bits 3-0 in word 2 bits 15-12: foc_l2.h l2_isr0_record,
foc_fv.c fva_rec_duty), angle q8.8. A record pairs the PREVIOUS ISR0's angle / duty / hall / en with ISR1's readings.
An unknown code is printed as unknown, never guessed. --csv writes fv_session.csv, fv_results.csv, fv_ramp.csv,
fv_copies.csv, fv_frozen.csv and fv_fits.csv into OUTDIR (OUTDIR/dumpN with several dumps).

The fits (the page's "The read-out's definitions", the critic's round 14 adopted by the hub 2026-12-09); each printed
with its value, what it rests on and its verdict, "not judged" when a CAPPED or HALL row / pulse would be needed or the
points are too few:
- the currents: each record's firmware Iq (motor.c ISR1: Iu = I1, Iv = I2, Iw = I3 less motor_isr's biases, its Clarke,
  its Park at the record's angle + cordic_offset), in floating point: the current along the test vector, in counts;
- a pulse's (or Q's step's) increment: the least-squares line through records 5 ... 19 (0.25 ... 1.0 ms; record 0 the
  copy's first, the first cycle with the pulse's duty), its slope x 14 records. Every ratio by increments reads about
  5-8 % low (the rise's curvature; corrected at the desk, not here);
- arms A and D: inc = C + P cos 2 (theta - theta_d) through the three pulses (axis, +60, -60 deg): Lq / Ld =
  (C + P) / (C - P), theta_d the axis of the largest increment, mod 180 deg. Arm A: the leftover angle = theta_d less
  the A axis, in (-90, +90]; arm A's ratio reported only (phase axes read 8-15 % low). Arm D: the ratio, which gates
  the angle (judged only when every arm D ratio is above 1.15: GO inside -12 ... +70 deg, else NO-GO); arm D ratios on
  both sides of 1.15: FLAG "saliency not repeatable", the angle not judged;
- a duty step's volts: 0.55 x the pack / 256; the pack is fv.vbat_40 (46.000 + 0.040 x the byte V: the pack at the
  arm's token) when it is not 0, else ui16_battery_voltage_filtered_x1000 at the dump, at rest (each result says which);
- arm D: Vdt a leg = the zero-current intercept of the line through the ramp's means at db_D ... db_D + 4, x sqrt(3)/2:
  GO inside 1.2 ... 2.5 V. The flat line's (8 ... db_D - 1) meeting with it is printed only as the knee's place; I0 =
  the current there x sqrt(3)/2, in counts, then amps at k, +-30 % at best (near 0: a sharp knee, a result);
- arm A: the line through the level rows' means against their applied duty, only levels above 2.5 x arm D's I0 (60
  counts with no arm D dump); FLAG when its largest residual is above slope / 3. Vdt a leg = its intercept x 3/4,
  reported (judged on arm D); R / k = a step's volts / its slope, mV a count: GO within +-30 % of 68 mOhm / 25, not
  judged on a flagged line; the frozen ring must hold the step to the top level (FLAG otherwise); two or more arm A
  dumps are printed side by side;
- arms K: k = the level row's counts / the clamp's amps (--clamp N:AMPS, N the dump's number), FLAG outside 17 ... 30;
  with readings, k = their line through zero (each one's deviation printed), R = R / k x k: GO within +-30 % of 68 mOhm;
  fewer than 3 readings: said so (a single-point value, not a fit);
  without, k is --k, else 25 assumed (printed with every amp figure);
- arm Q: Lq / Ld = the d step's increment / the q step's; FLAG beyond 25 % of arm D's (not a NO-GO); with several
  judged arm D ratios each difference is printed and none judged.
A CAPPED row or pulse (applied below asked) is never used: a level is left out of its line, a pulse leaves the block
not judged. Not here (the desk): Ld from arm A's rise, the delay, the curvature correction, Lq.

Exit 1: a NO-GO line (the hub's ruling); 0: decoded, flags and lines not judged alone; 2: refused (the dump or the map
cannot be read, a size differs, or --clamp names a dump that is not an arm K).
"""
import argparse
import csv
import math
import os
import re
import struct
import sys

RAM_BASE = 0x20000000
RAM_FILE = 'ram_all.bin'
IDENT_MARK = b'OSF860C-DIAG '

# ---------------------------------------------------------------------------------------------------------------------
# the layouts (ARM EABI: every scalar aligned to its size, a struct to its largest member, its size a multiple of that)
PRIM = {'u8': ('B', 1), 'i8': ('b', 1), 'u16': ('H', 2), 'i16': ('h', 2), 'u32': ('I', 4), 'i32': ('i', 4)}


class Struct:
    """fields: [(name, type, count)] - type a PRIM key or a Struct; count None for a scalar, an int or a tuple (dims)"""

    def __init__(self, name, fields):
        self.name = name
        self.fields = {}
        self.order = []
        off, align = 0, 1
        for fname, ftype, count in fields:
            fsize, falign = (PRIM[ftype][1], PRIM[ftype][1]) if isinstance(ftype, str) else (ftype.size, ftype.align)
            dims = () if count is None else ((count,) if isinstance(count, int) else tuple(count))
            n = 1
            for d in dims:
                n *= d
            off = (off + falign - 1) // falign * falign
            self.fields[fname] = (off, ftype, dims, fsize)
            self.order.append(fname)
            off += fsize * n
            align = max(align, falign)
        self.align = align
        self.size = (off + align - 1) // align * align

    def offset(self, name):
        return self.fields[name][0]


FV_ROW_T = Struct('fv_row_t', [('kind', 'u8', None), ('k', 'u8', None), ('asked', 'u8', None), ('applied', 'u8', None),
                               ('flags', 'u8', None), ('angle', 'u8', None), ('iq', 'i16', None), ('id', 'i16', None),
                               ('t_ms', 'u16', None)])
FV_REC_T = Struct('fv_rec_t', [('w', 'u16', 4)])
FV_ROWS = 16
FV_COPY_N = 32
FV_T = Struct('fv_t', [
    ('state', 'u8', None), ('abort', 'u8', None), ('refused', 'u8', None), ('ended', 'u8', None), ('stop', 'u8', None),
    ('trip_low', 'u8', None), ('run', 'u8', None), ('vbat_40', 'u8', None), ('token', 'u16', None),
    ('hold_duty', 'u16', None), ('pulse_duty', 'u16', None), ('ceiling', 'u16', None), ('pulse_n', 'u8', None),
    ('hold_n', 'u8', None), ('angle', 'u16', None),
    ('axis', 'u8', None), ('axis_kept', 'u8', None), ('axis_sector', 'u8', None), ('db', 'u8', None),
    ('halls_align', 'u8', None), ('first_dir', 'i8', None), ('halls_after', 'u8', None), ('arms', 'u8', None),
    ('rest_ms', 'u16', None), ('arm_ms', 'u16', None), ('rows', 'u8', None), ('copies', 'u8', None),
    ('frz_ring', 'u8', None), ('frz_asked', 'u8', None), ('frz_idx', 'u16', None), ('frz_ms', 'u16', None),
    ('hall_count', 'u16', None), ('hall_pat', 'u8', None), ('frz_set', 'u8', None), ('ramp_iq', 'i16', 40),
    ('res', FV_ROW_T, FV_ROWS), ('copy_angle', 'u8', 3), ('copy_applied', 'u8', 3), ('copy_idx', 'u16', 3),
    ('pulse', FV_REC_T, (3, FV_COPY_N))])

L2_RING_N = 384
L2_REC_T = Struct('l2_rec_t', [('i1_hall', 'u16', None), ('i2_en', 'u16', None), ('i3', 'u16', None),
                               ('angle', 'u16', None)])
L2_EVT_T = Struct('l2_evt_t', [
    ('score', 'i16', None), ('erps', 'u16', None), ('pass', 'u32', None), ('ms', 'u32', None), ('id_mean', 'i16', None),
    ('iq_mean', 'i16', None), ('iq_prev', 'i16', None), ('level', 'u16', None), ('frz_idx', 'u16', None),
    ('over_floor', 'u16', None), ('duty', 'u8', None), ('target', 'u8', None), ('floor_lo', 'u8', None),
    ('ring', 'u8', None), ('poweron', 'u32', None)])
L2_MARKER = 0x4C32A55A
L2_T = Struct('l2_t', [
    ('lat', 'u16', 3), ('r_idx', 'u16', None), ('r_post', 'u16', None), ('frz_idx', 'u16', None), ('r_run', 'u8', None),
    ('frz_done', 'u8', None), ('pad0', 'u16', None), ('meta_w', 'u32', 2), ('marker', 'u32', None),
    ('poweron', 'u32', None), ('ring', L2_REC_T, (2, L2_RING_N)), ('evt', L2_EVT_T, 2), ('hist', 'u16', (4, 3, 16)),
    ('hist_pad', 'u16', 64), ('pass', 'u32', None), ('last_freeze_ms', 'u32', None), ('on_passes', 'u16', None),
    ('iq_prev', 'i16', None), ('iq_prev_ok', 'u8', None), ('duty_h', 'u8', 2), ('target_h', 'u8', 2),
    ('pending', 'u8', None), ('best', 'u8', None), ('best_saved', 'u8', None), ('floor', 'u16', None),
    ('save_busy', 'u8', None), ('frozen_any', 'u8', None), ('best_score', 'i16', None), ('pending_score', 'i16', None),
    ('over_floor', 'u16', None), ('cnt_duty', 'u16', None), ('cnt_target', 'u16', None), ('missed', 'u16', None),
    ('hdr_w', 'u32', 64), ('slot1_score', 'i16', None), ('slot1_ok', 'u8', None), ('cap_slot', 'u8', None),
    ('cap_ring', 'u8', None), ('cap_prep', 'u8', None), ('kept_rej', 'u16', None)])

# motor.h motor_isr_t: only the members read here, at the header's own offsets (its size 64 is checked)
MOTOR_ISR_SIZE = 64
MOTOR_ISR_OFF = {'m_cordic_offset': 0, 'm_fault_phase_peak': 4, 'm_bias_u': 6, 'm_bias_v': 8, 'm_bias_w': 10,
                 'm_trip_hold': 19, 'm_trip_level2': 56}
VBAT_SYM = 'ui16_battery_voltage_filtered_x1000'    # ebike_app.c: the pack voltage at the dump (the steps' volts)
IDENT_BUILDS = ('build=457 ', 'build=489 ', 'build=493 ', 'build=497 ')   # the fixed-vector images (457; 489 = 457 + M44 + M49; 493 = 489
                                                           # + ISR0's hold count)
FV_TRIP_LOW_LEVEL2 = 160000

# ---------------------------------------------------------------------------------------------------------------------
# the codes (foc_fv.h, foc_fv.c)
STATES = {0: 'idle', 1: 'arming', 2: 'ramp', 3: 'align', 4: 'levels', 5: 'pulses / steps', 6: 'rest', 7: 'done',
          8: 'aborted'}
RUNS = {1: 'A', 2: 'D', 3: 'Q', 4: 'K-a', 5: 'K-b', 6: 'K-c'}
ABORTS = {
    0: 'none: a normal end (or no exit yet)',
    1: 'the brake lever',
    2: 'the throttle, the cadence or the battery target not 0',
    3: 'the first alignment: a hall transition not backward (or more than two) - ends the session',
    4: 'more than two hall transitions after the alignment',
    5: 'the current: |q| + |d| above 300 counts, or above 1.5 x the prediction in arm A\'s levels - ends the session',
    6: 'the run-time belt: the arm over 5 s, or the app did not enable the drive within 200 ms',
    7: 'the hub\'s fv stop',
    8: 'the ramp reached the ceiling without the knee (no db) - ends the session',
    9: 'a phase trip (the trip hold or the phase peak fault) - ends the session',
    10: 'an error state, or the drive off while the arm ran - ends the session',
    11: 'a Save running',
    12: 'the trip not in force (m_trip_level2 not 160000) - ends the session',
    13: 'X8: the battery reading at 4 steps or more while the phase mean is under 50 counts - ends the session',
    14: 'a hall pattern 0 / 7 in a ring record during the arm (C3) - ends the session',
    15: '493: a hold ran out - ISR0\'s count reached 0 with no pass for 10 ms (fv_hold_exp): the hold had a hole, '
        'nothing of this arm is a measurement (its rows HOLE) - ends the session'}
ENDS_SESSION = (3, 5, 8, 9, 10, 12, 13, 14, 15)
REFUSALS = {
    0: 'none: the last token was accepted (or none yet)',
    1: 'the motor speed not 0',
    2: 'the drive enabled (ui8_motor_enabled or fv_drive)',
    3: 'the brake',
    4: 'the throttle not at rest',
    5: 'the cadence not 0',
    6: 'the battery target not quiet for 1 s',
    7: 'the test not idle (an arm, or the rest)',
    8: 'a bad token (key not 0xA5, or the run not 1 ... 6)',
    9: 'a Save running',
    10: 'the trip not read back (m_trip_level2 not 160000 one pass after the arming)',
    11: 'the battery voltage outside 48.0 ... 54.8 V',
    12: 'the planned arm longer than 4.5 s (X7)',
    13: 'the session ended (fv.ended): a power cycle first',
    14: 'the reset reason not a power-on (low ten bits not 0x001): a power cycle first',
    15: 'the battery current zero not taken (X8)',
    16: 'the hall pattern 0 or 7 at the token',
    17: '497: a hold ran out earlier in this power-on (fv_hold_exp set): only a power-off clears it'}
ROW_KINDS = {1: 'db', 2: 'align', 3: 'level', 4: 'pulse', 5: 'step'}
FLAG_CAPPED, FLAG_HALL, FLAG_HOLE = 0x01, 0x02, 0x04     # HOLE: 493, abort 15
FLAG_SKIP = FLAG_CAPPED | FLAG_HALL | FLAG_HOLE
FIRST_DIR = {1: 'forward', -1: 'backward', 0: 'none', 2: 'not a neighbour (no direction: treated as forward)'}
FV_CAP_COMPILED = 37


def code_text(table, v):
    return table[v] if v in table else 'UNKNOWN code %d' % v


def flags_text(f):
    if f == 0:
        return '-'
    out = []
    if f & FLAG_CAPPED:
        out.append('CAPPED')
    if f & FLAG_HALL:
        out.append('HALL')
    if f & FLAG_HOLE:
        out.append('HOLE')
    if f & ~FLAG_SKIP & 0xFF:
        out.append('UNKNOWN bits 0x%02X' % (f & ~FLAG_SKIP & 0xFF))
    return '+'.join(out)


# ---------------------------------------------------------------------------------------------------------------------
# the map (GNU ld): a symbol's address from its own line, its size from the input section that starts at it
SEC_RE = re.compile(r'^ ?(\.\S+|COMMON)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)(?:\s|$)')
SEC_NAME_RE = re.compile(r'^ ?(\.\S+|COMMON)\s*$')
SEC_CONT_RE = re.compile(r'^\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)(?:\s|$)')
SYM_RE = re.compile(r'^\s+0x([0-9a-fA-F]+)\s+([A-Za-z_]\w*)\s*$')


def map_symbols(path):
    """{name: (address, size or None)}: the size is the input section's when the symbol is the first at its start"""
    out = {}
    sec = None          # (addr, size, symbols seen at its start)
    named = False
    for line in open(path, errors='replace'):
        line = line.rstrip('\n')
        m = SEC_RE.match(line)
        if m:
            sec = [int(m.group(2), 16), int(m.group(3), 16), 0]
            named = False
            continue
        if SEC_NAME_RE.match(line):
            named = True
            continue
        if named:
            m = SEC_CONT_RE.match(line)
            named = False
            if m:
                sec = [int(m.group(1), 16), int(m.group(2), 16), 0]
                continue
        m = SYM_RE.match(line)
        if m:
            a = int(m.group(1), 16)
            size = None
            if sec is not None and sec[0] == a:
                sec[2] += 1
                size = sec[1] if sec[2] == 1 else None
            if m.group(2) not in out:
                out[m.group(2)] = (a, size)
    return out


# ---------------------------------------------------------------------------------------------------------------------
class Mem:
    def __init__(self, ram, base):
        self.ram, self.base = ram, base

    def has(self, addr, n):
        return self.base <= addr and addr + n <= self.base + len(self.ram)

    def get(self, fmt, addr):
        return struct.unpack_from('<' + fmt, self.ram, addr - self.base)

    def one(self, fmt, addr):
        return self.get(fmt, addr)[0]


class View:
    """a struct instance at addr: v['name'] or v['name', i, j] (array element); nested structs via sub()"""

    def __init__(self, mem, st, addr):
        self.mem, self.st, self.addr = mem, st, addr

    def _addr(self, name, idx):
        off, ftype, dims, fsize = self.st.fields[name]
        if len(idx) != len(dims):
            raise KeyError('%s: %d indices for %d dims' % (name, len(idx), len(dims)))
        flat = 0
        for i, d in zip(idx, dims):
            if not 0 <= i < d:
                raise IndexError('%s[%d] out of %d' % (name, i, d))
            flat = flat * d + i
        return self.addr + off + flat * fsize, ftype

    def __getitem__(self, key):
        name, idx = (key, ()) if isinstance(key, str) else (key[0], tuple(key[1:]))
        a, ftype = self._addr(name, idx)
        return self.mem.one(PRIM[ftype][0], a)

    def sub(self, name, *idx):
        a, ftype = self._addr(name, idx)
        return View(self.mem, ftype, a)


def rec_decode(w0, w1, w2, w3):
    """one ring record (foc_l2.h l2_isr0_record; foc_fv.c fva_rec_duty)"""
    return {'I1': w0 & 0xFFF, 'I2': w1 & 0xFFF, 'I3': w2 & 0xFFF, 'hall': (w0 >> 12) & 7, 'en': (w1 >> 12) & 1,
            'duty': ((w0 >> 8) & 0x80) | ((w1 >> 9) & 0x70) | ((w2 >> 12) & 0x0F), 'angle': w3,
            'w': (w0, w1, w2, w3)}


def angle_text(a):
    return '0x%04X (LUT %3d, %6.2f deg)' % (a, a >> 8, a * 360.0 / 65536.0)


def lut_deg(i):
    return i * 360.0 / 256.0


def identity(path):
    b = open(path, 'rb').read()
    k = b.find(IDENT_MARK)
    if k < 0:
        return None
    e = k
    while e < len(b) and 32 <= b[e] < 127:
        e += 1
    return b[k:e].decode('ascii')


def refuse(msg):
    print('fv_read: REFUSED - %s' % msg)
    sys.exit(2)


REC_HEAD = '  %5s %5s %5s %5s %5s %4s %2s %4s  %s' % ('n', 'ring', 'I1', 'I2', 'I3', 'hall', 'en', 'duty', 'angle q8.8')


def rec_line(n, ridx, r):
    return '  %5d %5s %5d %5d %5d %4d %2d %4d  %s' % (n, '-' if ridx is None else str(ridx), r['I1'], r['I2'], r['I3'],
                                                     r['hall'], r['en'], r['duty'], angle_text(r['angle']))


REC_CSV = ['w0', 'w1', 'w2', 'w3', 'I1', 'I2', 'I3', 'hall', 'en', 'duty', 'angle_q8_8', 'angle_lut', 'angle_deg']


def rec_csv(r):
    return list(r['w']) + [r['I1'], r['I2'], r['I3'], r['hall'], r['en'], r['duty'], r['angle'], r['angle'] >> 8,
                           '%.4f' % (r['angle'] * 360.0 / 65536.0)]



# ---------------------------------------------------------------------------------------------------------------------
# the fits (the design page: "What it measures", "The sequence" (the pulse block P), "What decides it", "The read-out's
# definitions"; the critic's round 14 on fv_read's eight choices, adopted by the hub 2026-12-09)
PWM_HZ = 19048
INC_N0 = int(round(0.25e-3 * PWM_HZ))    # 5: the record 0.25 ms after the pulse's start (record 0 = its first cycle)
INC_N1 = int(round(1.00e-3 * PWM_HZ))    # 19: 1.0 ms (fv_free.py's ms(): the same records the model's traces use)
PULSE_STEPS = 5                          # pulses and Q's steps at db + 5
RAMP_START = 8                           # foc_fv.c FV_RAMP_START
D_OFFSET = 21                            # foc_fv.c FV_D_OFFSET: the D axis = A + 21 index steps
D_RAMP_ON = 4                            # arm D's ramp goes on to db_D + 4
V_PER_STEP_PER_V = 0.55 / 256.0          # a duty step's fundamental volts per pack volt (the page: 0.117 V at 54.6 V)
VDT_LO, VDT_HI = 1.2, 2.5                # V a leg (What decides it), judged on arm D (round 14, 3)
ANGLE_LO, ANGLE_HI = -12.0, 70.0         # deg, arm A's leftover angle (round 12)
SALIENCY_MIN = 1.15                      # arm D's Lq / Ld above this, or the angle is not judged
Q_AGREE = 0.25                           # arm Q's ratio against arm D's: a flag beyond 25 % (round 14, 6)
K_ASSUMED = 25.0                         # counts per amp (the page: assumed 25, 17 ... 30)
K_LO, K_HI = 17.0, 30.0                  # the page's range for k: a clamp reading giving k outside it is flagged
R_NOM, R_TOL = 0.068, 0.30               # R within +-30 % of 68 mOhm; R / k within +-30 % of 68 mOhm / 25
I0_A_TIMES = 2.5                         # arm A's line: levels above 2.5 x I0 (round 14, 3)
A_LEVEL_MIN_NO_D = 60.0                  # ... above 60 counts before arm D is in
CURV_NOTE = 'reads about 5-8 % low from the rise\'s curvature (round 14, 4; corrected at the desk)'
SQ3 = math.sqrt(3.0)


def rec_along(r, bias, cordic):
    """the firmware's Iq of one record in counts (motor.c ISR1: Iu = I1, Iv = I2, Iw = I3 less the biases; its Clarke;
    park_transform_q15 at the table index of the record's angle + cordic_offset << 8), in floating point. With the test
    angle the firmware's q is the current along the vector"""
    iu, iv, iw = r['I1'] - bias[0], r['I2'] - bias[1], r['I3'] - bias[2]
    al = (2 * iu - iv - iw) / 3.0
    be = (iv - iw) / SQ3
    idx = ((r['angle'] + (cordic << 8)) & 0xFFFF) >> 8
    ph = 2.0 * math.pi * idx / 256.0
    return be * math.cos(ph) - al * math.sin(ph)


def lsq(pts):
    """y = a + b x by least squares; (a, b, the largest residual)"""
    n = len(pts)
    sx = sum(x for x, _ in pts)
    sy = sum(y for _, y in pts)
    sxx = sum(x * x for x, _ in pts)
    sxy = sum(x * y for x, y in pts)
    den = n * sxx - sx * sx
    if n < 2 or den == 0:
        return None
    b = (n * sxy - sx * sy) / den
    a = (sy - b * sx) / n
    return a, b, max(abs(y - a - b * x) for x, y in pts)


def solve3(m, v):
    m = [list(r) + [x] for r, x in zip(m, v)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(3):
            if r != c:
                f = m[r][c] / m[c][c]
                m[r] = [x - f * y for x, y in zip(m[r], m[c])]
    return [m[r][3] / m[r][r] for r in range(3)]


def wrap90(d):
    """an axis angle (d and -d are one axis: the pulses repeat every 180 deg) into (-90, +90]"""
    d = math.fmod(d, 180.0)
    if d > 90.0:
        d -= 180.0
    if d <= -90.0:
        d += 180.0
    return d


def cos2_fit(angles_deg, incs):
    """inc = C + P cos 2 (theta - theta_d) through three axes: 1 / L along theta is (1/Ld + 1/Lq) / 2 + (1/Ld - 1/Lq) / 2
    cos 2 (theta - theta_d), so C + P = 1 / Ld, C - P = 1 / Lq (to one scale) and Lq / Ld = (C + P) / (C - P); theta_d
    is the axis of the largest increment (the smaller L: d when Lq > Ld)"""
    sol = solve3([[1.0, math.cos(2 * math.radians(t)), math.sin(2 * math.radians(t))] for t in angles_deg], incs)
    if sol is None:
        return None
    c, a, b = sol
    p = math.hypot(a, b)
    th = math.degrees(math.atan2(b, a)) / 2.0
    return dict(C=c, P=p, theta=th, ratio=((c + p) / (c - p)) if c > p else None)


def item(name, value, unit, rests, verdict, key=None):
    return dict(name=name, value=value, unit=unit, rests=rests, verdict=verdict, key=key)


def pulse_inc(ctx, k, kind):
    """the increment along the vector of copy k (a pulse, or one of Q's steps): the least-squares line through records
    5 ... 19 (0.25 ... 1.0 ms), its slope x 14 records (round 14, 4: the line, not two single records)"""
    c = ctx['copy'][k]
    asked = ctx['db'] + PULSE_STEPS
    p = dict(k=k, angle=c['angle'], applied=c['applied'], asked=asked, inc=None, why=None)
    rows = [r for r in ctx['rows'] if r['kind'] == kind and r['k'] == k]
    row = rows[-1] if rows else None
    if k >= ctx['copies'] or c['idx'] == 0xFFFF:
        p['why'] = 'not copied'
    elif row is None:
        p['why'] = 'no row for it (its HALL / CAPPED marks unknown)'
    elif row['flags'] & FLAG_HOLE:
        p['why'] = 'HOLE (abort 15: a hold had a hole): left out'
    elif c['applied'] < asked or row['applied'] < row['asked'] or (row['flags'] & FLAG_CAPPED):
        p['why'] = 'CAPPED (applied %d of %d): never a full step' % (min(c['applied'], row['applied']), asked)
    elif row['flags'] & FLAG_HALL:
        p['why'] = 'HALL (a hall transition counted): left out'
    else:
        win = range(INC_N0, INC_N1 + 1)
        bad = [n for n in win if c['recs'][n]['duty'] != c['applied'] or c['recs'][n]['angle'] != (c['angle'] << 8)]
        if bad:
            p['why'] = 'record %s does not carry the pulse\'s duty %d / angle %d' % (
                ' / '.join(map(str, bad)), c['applied'], c['angle'])
        else:
            a, b, res = lsq([(n, rec_along(c['recs'][n], ctx['bias'], ctx['cordic'])) for n in win])
            p['a0'], p['a1'], p['res'] = a + b * INC_N0, a + b * INC_N1, res
            p['inc'] = b * (INC_N1 - INC_N0)
            if p['inc'] <= 0:
                p['why'] = 'the increment %.1f is not positive' % p['inc']
                p['inc'] = None
    return p


VBAT40_BASE_MV, VBAT40_STEP_MV = 46000, 40   # foc_fv.h fv_t.vbat_40: (mV - 46000) / 40 at the arm's token, 0 ... 255


def pack(ctx):
    """the pack voltage a dump's step volts rest on: fv.vbat_40 (the pack at the arm's token, the cap's reading) when
    it is not 0; else the reading at rest at the dump (an image before vbat_40, or a pack at or below 46.0 V)"""
    if ctx['vbat_40']:
        return (VBAT40_BASE_MV + VBAT40_STEP_MV * ctx['vbat_40']) / 1000.0, \
            'the pack at the arm\'s token, fv.vbat_40 %d' % ctx['vbat_40']
    if ctx['vbat_mv']:
        return ctx['vbat_mv'] / 1000.0, 'at rest at the dump (fv.vbat_40 0): the arm\'s sag is not in it'
    return None, None


def vstep(ctx):
    v, _ = pack(ctx)
    return None if v is None else v * V_PER_STEP_PER_V


def vdt_verdict(v):
    return 'GO' if VDT_LO <= v <= VDT_HI else 'NO-GO (outside %.1f ... %.1f V a leg)' % (VDT_LO, VDT_HI)


def fit_block(ctx, out, arm):
    """arms A and D: the pulse block P (copies 0 / 1 / 2 on the axis, +60, -60 deg)"""
    ps = [pulse_inc(ctx, k, 4) for k in range(3)]
    out['pulses'] = ps
    out['block_kind'] = 'pulse'
    left = ['pulse %d: %s' % (p['k'], p['why']) for p in ps if p['inc'] is None]
    base = ctx['axis'] if arm == 'A' else (ctx['axis'] + D_OFFSET) & 0xFF
    rests = 'pulses 0 / 1 / 2 at LUT %s, db + 5 = %d, the line through records %d ... %d of each copy' % (
        ' / '.join(str(p['angle']) for p in ps), ctx['db'] + PULSE_STEPS, INC_N0, INC_N1)
    f = None if left else cos2_fit([lut_deg(p['angle']) for p in ps], [p['inc'] for p in ps])
    if left:
        why = 'not judged: ' + '; '.join(left)
    elif f is None or f['ratio'] is None:
        why = 'not judged: the fit is not physical (C <= P)'
        f = None
    if arm == 'A':
        if f is None:
            out['items'].append(item('Lq / Ld (arm A, phase axes)', None, '', rests, why, 'ratio_A'))
            out['items'].append(item('leftover angle (arm A)', None, 'deg', rests, why, 'angle_A'))
        else:
            out['items'].append(item('Lq / Ld (arm A, phase axes)', f['ratio'], '', rests,
                                     'reported, not judged (phase axes read 8-15 % low: arm D\'s ratio is judged); '
                                     + CURV_NOTE, 'ratio_A'))
            ang = wrap90(f['theta'] - lut_deg(base))
            out['items'].append(item('leftover angle (arm A)', ang, 'deg', rests + '; theta_d %.1f deg, axis LUT %d'
                                     % (f['theta'] % 180.0, base),
                                     'pending: judged in GO / NO-GO with arm D\'s ratio', 'angle_A'))
    else:
        if f is None:
            out['items'].append(item('Lq / Ld (arm D)', None, '', rests, why, 'ratio_D'))
        else:
            out['items'].append(item('Lq / Ld (arm D)', f['ratio'], '', rests + '; theta_d %.1f deg from the D axis'
                                     % wrap90(f['theta'] - lut_deg(base)),
                                     'reported; it gates arm A\'s angle (above %.2f: judged); %s' % (SALIENCY_MIN, CURV_NOTE),
                                     'ratio_D'))
    out['fit'] = f


def fit_line_a(ctx, out, sess):
    """arm A: the line through the level rows' means against their applied duty steps, only levels above 2.5 x I0
    (I0 from arm D, else 60 counts); reported Vdt (the intercept x 3/4: judged on arm D), R / k (the slope: judged),
    a flag when the largest residual is above a third of a step's worth of current (round 14, 3 and 8)"""
    thr, thr_src = sess['a_min']
    lv = [r for r in ctx['rows'] if r['kind'] == 3]
    left, used = [], []
    for r in lv:
        if r['flags'] & FLAG_SKIP or r['applied'] < r['asked']:
            left.append('row %d (%s)' % (r['n'], r['flags_text'] if r['flags'] & FLAG_SKIP
                                         else 'applied %d of %d' % (r['applied'], r['asked'])))
        elif r['iq'] / 8.0 <= thr:
            left.append('row %d (%.1f counts, not above %.1f)' % (r['n'], r['iq'] / 8.0, thr))
        else:
            used.append(r)
    rests = 'level rows %s (applied +%s) above %.1f counts (%s)%s' % (
        ', '.join(str(r['n']) for r in used) or 'none', ' / '.join(str(r['applied'] - ctx['db']) for r in used) or '-',
        thr, thr_src, ('; left out: ' + ', '.join(left)) if left else '')
    vs = vstep(ctx)
    names = ('Vdt a leg (arm A, intercept x 3/4)', 'R / k (arm A\'s slope)')
    fit = lsq([(r['applied'], r['iq'] / 8.0) for r in used]) if len(used) >= 2 else None
    why = None
    if len(used) < 2:
        why = 'not judged: %d level(s) usable, 2 needed' % len(used)
    elif vs is None:
        why = 'not judged: no pack voltage in the dump (%s)' % VBAT_SYM
    elif fit[1] <= 0:
        why = 'not judged: the slope %.2f counts a step is not positive' % fit[1]
    if why:
        out['items'].append(item(names[0], None, 'V', rests, why, 'vdt_A'))
        out['items'].append(item(names[1], None, 'mV/count', rests, why, 'rk'))
        out['line_a'] = None
        return
    a, b, res = fit
    x0 = -a / b
    flag = res > b / 3.0
    rests += '; slope %.2f counts a step, intercept %.2f steps x %.4f V (pack %.3f V, %s), largest residual %.1f ' \
             'counts (a third of a step: %.1f)' % ((b, x0, vs) + pack(ctx) + (res, b / 3.0))
    ftxt = 'FLAG: the line\'s largest residual %.1f counts is above a third of a step (%.1f counts)' % (res, b / 3.0)
    v = x0 * vs * 0.75
    out['items'].append(item(names[0], v, 'V', rests, ftxt if flag else 'reported (Vdt is judged on arm D)', 'vdt_A'))
    rk = vs / b * 1000.0
    nom = R_NOM / K_ASSUMED * 1000.0
    if flag:
        rv = 'not judged: arm A\'s line is flagged (%s)' % ftxt[6:]
    elif abs(rk / nom - 1.0) <= R_TOL:
        rv = 'GO (%+.1f %% of 68 mOhm / 25 = %.3f; the line +-30 %%)' % ((rk / nom - 1.0) * 100.0, nom)
    else:
        rv = 'NO-GO (%+.1f %% of 68 mOhm / 25 = %.3f, outside +-30 %%: the currents are not what the arms assume; ' \
             'no clamp arms)' % ((rk / nom - 1.0) * 100.0, nom)
    out['items'].append(item(names[1], rk, 'mV/count', rests + '; R / k = the volts of a step / the slope', rv, 'rk'))
    out['line_a'] = dict(slope=b, flag=flag, rk=rk)


def ring_step_a(ctx, out):
    """arm A: does the frozen ring hold the step to the top level (the rise Ld is read from at the desk)?"""
    fz = ctx['frozen']
    if ctx['frz_ring'] not in (0, 1) or not fz:
        v = 'FLAG: no frozen ring (frz_ring 0x%02X%s): the rise cannot be read at the desk' % (
            ctx['frz_ring'], ', a freeze pending' if ctx['frz_set'] else '')
        out['items'].append(item('arm A\'s ring holds the step', None, '', 'fv.frz_ring / frz_idx', v, 'ring'))
        return
    want = min(ctx['frz_asked'], ctx['ceiling'], FV_CAP_COMPILED)
    duties = [r['duty'] for _, _, r in fz]
    t = next((i for i, d in enumerate(duties) if d == want), None)
    rests = 'ring %d from frz_idx %d; the step to %d (asked %d)' % (ctx['frz_ring'], ctx['frz_idx'], want, ctx['frz_asked'])
    if t is None:
        v = 'FLAG: no record carries the step\'s duty %d' % want
    elif t == 0:
        v = 'FLAG: the step\'s duty is there from the ring\'s first record: no step inside it'
    elif t + INC_N1 + 1 > len(duties) or any(d != want for d in duties[t:t + INC_N1 + 1]):
        v = 'FLAG: the step at t %d is not held for %d records after it' % (t, INC_N1 + 1)
    else:
        v = 'holds the step: at t %d of %d (from duty %d), held %d records or more' % (t, len(duties), duties[t - 1],
                                                                                    INC_N1 + 1)
    out['items'].append(item('arm A\'s ring holds the step', None if t is None else float(t), '', rests, v, 'ring'))


def fit_ramp_d(ctx, out):
    """arm D: the ramp's means (fv.ramp_iq, steps 8 ... db_D + 4, this arm's own) as two lines, the flat zone below
    db_D and the steep part from db_D. Vdt = the steep line's zero-current intercept x sqrt(3)/2 (round 14, 2: the
    same definition as arm A's); the two lines' meeting is printed only as the knee's place. I0 = the knee's current
    x sqrt(3)/2: on a line-to-line axis two phases carry +-sqrt(3)/2 of the vector (one phase's band), in counts
    first, amps beside it (round 14, 1)"""
    db, top = ctx['db'], min(ctx['ceiling'], FV_CAP_COMPILED)
    rows = [r for r in ctx['rows'] if r['kind'] == 1]
    vname, iname = 'Vdt a leg (arm D, intercept x sqrt(3)/2)', 'I0 (arm D, one phase\'s band)'
    if not db:
        out['items'].append(item(vname, None, 'V', 'no db_D', 'not judged: no knee found', 'vdt'))
        out['items'].append(item(iname, None, 'counts', 'no db_D', 'not judged: no knee found', 'i0'))
        return
    capped = [d for d in range(RAMP_START, db + D_RAMP_ON + 1) if d > top]
    flat = [(d, ctx['ramp'][d] / 8.0) for d in range(RAMP_START, db) if d <= top]
    steep = [(d, ctx['ramp'][d] / 8.0) for d in range(db, db + D_RAMP_ON + 1) if d <= top]
    why = None
    if rows and rows[-1]['flags'] & FLAG_HALL:
        why = 'not judged: the db row (the ramp) is HALL-flagged'
    elif len(steep) < 2:
        why = 'not judged: %d steep step(s), 2 needed' % len(steep)
    rests = 'ramp steps %d ... %d steep%s' % (
        db, db + D_RAMP_ON, ('; CAPPED, left out: %s' % ', '.join(map(str, capped))) if capped else '')
    ls = lsq(steep) if why is None else None
    if why is None and (ls is None or ls[1] <= 0):
        why = 'not judged: the steep part\'s slope is not positive'
    if why is not None:
        out['items'].append(item(vname, None, 'V', rests, why, 'vdt'))
        out['items'].append(item(iname, None, 'counts', rests, why, 'i0'))
        return
    x0 = -ls[0] / ls[1]
    vs = vstep(ctx)
    if vs is None:
        out['items'].append(item(vname, None, 'V', rests, 'not judged: no pack voltage in the dump (%s)' % VBAT_SYM, 'vdt'))
    else:
        v = x0 * vs * SQ3 / 2.0
        out['items'].append(item(vname, v, 'V', rests + '; intercept %.2f steps x %.4f V (pack %.3f V, %s), slope '
                                 '%.2f counts a step' % ((x0, vs) + pack(ctx) + (ls[1],)), vdt_verdict(v), 'vdt'))
    lf = lsq(flat) if len(flat) >= 2 else None
    irests = 'ramp steps %d ... %d flat, %d ... %d steep' % (RAMP_START, db - 1, db, db + D_RAMP_ON)
    if lf is None or ls[1] <= lf[1]:
        out['items'].append(item(iname, None, 'counts', irests, 'not judged: %s' % (
            '%d flat step(s), 2 needed' % len(flat) if lf is None else 'the steep part is not steeper than the flat'),
            'i0'))
        return
    dk = (lf[0] - ls[0]) / (ls[1] - lf[1])
    yk = lf[0] + lf[1] * dk
    i0c = yk * SQ3 / 2.0
    k, ksrc = sess_k(ctx)
    irests += '; the knee (the lines\' meeting) at %.2f steps, %.2f counts along D (flat %.3f, steep %.2f counts a ' \
              'step)' % (dk, yk, lf[1], ls[1])
    note = '; near 0: a sharp knee - a result, not a fault' if i0c < 2.0 else ''
    out['items'].append(item(iname, i0c, 'counts', irests,
                             'reported: %.3f A at k %.2f counts / A (%s), +-30 %% at best%s' % (i0c / k, k, ksrc, note),
                             'i0'))


def sess_k(ctx):
    return ctx['sess']['k']


def fit_q(ctx, out):
    """arm Q: Lq / Ld = the d step's increment / the q step's (the same duty, the line through records 5 ... 19)"""
    ps = [pulse_inc(ctx, k, 5) for k in range(2)]
    out['pulses'] = ps
    out['block_kind'] = 'step'
    left = ['step %d: %s' % (p['k'], p['why']) for p in ps if p['inc'] is None]
    rests = 'd step (copy 0, LUT %d) / q step (copy 1, LUT %d), the line through records %d ... %d' % (
        ps[0]['angle'], ps[1]['angle'], INC_N0, INC_N1)
    if left:
        out['items'].append(item('Lq / Ld (arm Q)', None, '', rests, 'not judged: ' + '; '.join(left), 'ratio_Q'))
    else:
        out['items'].append(item('Lq / Ld (arm Q)', ps[0]['inc'] / ps[1]['inc'], '', rests,
                                 'reported; against arm D\'s in GO / NO-GO (a flag beyond 25 %); ' + CURV_NOTE,
                                 'ratio_Q'))


def fit_k(ctx, out):
    """arms K: k = the firmware's mean along the axis (the level row, counts) / the clamp's amps on the axis's phase
    wire (on a phase axis that phase carries the whole vector)"""
    lv = [r for r in ctx['rows'] if r['kind'] == 3]
    amps = ctx['clamp']
    if amps is None:
        out['items'].append(item('k (clamp)', None, 'counts/A', 'no clamp reading given for this dump (--clamp N:AMPS)',
                                 'not judged: no reading', 'k_point'))
        return
    if not lv:
        out['items'].append(item('k (clamp)', None, 'counts/A', 'no level row', 'not judged: no level row', 'k_point'))
        return
    r = lv[-1]
    rests = 'level row %d (+%d, %.1f counts at the hold\'s end) against the clamp\'s %.3f A' % (
        r['n'], r['asked'] - ctx['db'], r['iq'] / 8.0, amps)
    if r['flags'] & FLAG_SKIP or r['applied'] < r['asked']:
        out['items'].append(item('k (clamp)', None, 'counts/A', rests, 'not judged: the row is %s' % r['flags_text'],
                                 'k_point'))
        return
    if amps <= 0:
        out['items'].append(item('k (clamp)', None, 'counts/A', rests, 'not judged: the reading is not above 0', 'k_point'))
        return
    k = r['iq'] / 8.0 / amps
    v = 'reported' if K_LO <= k <= K_HI else \
        'FLAG: outside the page\'s %g ... %g: read the clamp again while it is still on' % (K_LO, K_HI)
    it = item('k (clamp)', k, 'counts/A', rests, v, 'k_point')
    it['pt'] = (amps, r['iq'] / 8.0)
    out['items'].append(it)


def fit_dump(ctx):
    out = dict(arm=RUNS.get(ctx['run'], 'UNKNOWN %d' % ctx['run']), path=ctx['path'], items=[], pulses=[],
               block_kind='pulse', fit=None, line_a=None, run=ctx['run'], db=ctx['db'])
    if ctx.get('abort') == 15:                  # 493: a hold had a hole - nothing of the arm is judged
        out['items'].append(item('the arm', None, '', 'abort 15 (fv_hold_exp): ISR0\'s hold count ran out',
                                 'not judged: a hold had a hole, nothing of this arm is a measurement', 'hole'))
        return out
    if ctx['run'] == 1:
        fit_block(ctx, out, 'A')
        fit_line_a(ctx, out, ctx['sess'])
        ring_step_a(ctx, out)
    elif ctx['run'] == 2:
        fit_block(ctx, out, 'D')
        fit_ramp_d(ctx, out)
    elif ctx['run'] == 3:
        fit_q(ctx, out)
    elif ctx['run'] in (4, 5, 6):
        fit_k(ctx, out)
    return out


def session(ctxs, k_opt, clamp):
    """what one arm's fit takes from another: I0 (arm D) for arm A's level threshold, k (the clamp readings)"""
    pts = []
    for n, c in enumerate(ctxs):
        c['clamp'] = clamp.get(n + 1)
    # k: the clamp readings through zero when there are any, else --k, else the page's 25
    for n, c in enumerate(ctxs):
        if c['run'] in (4, 5, 6) and c['clamp'] is not None:
            c['sess'] = dict(k=(K_ASSUMED, 'assumed'), a_min=None)
            it = [q for q in fit_dump(c)['items'] if q['key'] == 'k_point' and q['value'] is not None]
            if it:
                pts.append((n, it[0]['pt']))
    if pts:
        sxx = sum(a * a for _, (a, _c) in pts)
        k = (sum(a * cnt for _, (a, cnt) in pts) / sxx, 'the clamp, %d reading%s through zero' % (
            len(pts), '' if len(pts) == 1 else 's'))
    elif k_opt is not None:
        k = (k_opt, '--k')
    else:
        k = (K_ASSUMED, 'assumed: the page\'s 25')
    sess = dict(k=k, a_min=(A_LEVEL_MIN_NO_D, 'arm D not in: the page\'s 60 counts'), k_pts=pts)
    i0s = []
    for n, c in enumerate(ctxs):
        if c['run'] == 2:
            c['sess'] = sess
            q = [q for q in fit_dump(c)['items'] if q['key'] == 'i0' and q['value'] is not None]
            if q:
                i0s.append((n, q[0]['value']))
    if i0s:
        n, i0 = max(i0s, key=lambda x: x[1])
        sess['a_min'] = (I0_A_TIMES * i0, '2.5 x I0 %.2f counts from dump %d%s' % (
            i0, n + 1, ', the largest of %d arm D dumps' % len(i0s) if len(i0s) > 1 else ''))
    for c in ctxs:
        c['sess'] = sess
    return sess


def item_line(q):
    v = '-' if q['value'] is None else ('%.3f%s' % (q['value'], (' ' + q['unit']) if q['unit'] else ''))
    return '  %-44s %-16s -> %s\n      rests on: %s' % (q['name'], v, q['verdict'], q['rests'])


def print_fits(n, fits, ctx):
    print('\nFITS, dump %d (arm %s): %s' % (n + 1, fits['arm'], ctx['path']))
    print('  the currents along the vector: the firmware\'s Iq of each record (cordic_offset %d, biases %d / %d / %d)'
          % (ctx['cordic'], ctx['bias'][0], ctx['bias'][1], ctx['bias'][2]))
    pv, psrc = pack(ctx)
    print('  a duty step\'s volts from the pack %s; the reading at rest at the dump %s' % (
        'unknown' if pv is None else '%.3f V (%s)' % (pv, psrc),
        '%.3f V' % (ctx['vbat_mv'] / 1000.0) if ctx['vbat_mv'] else 'unknown'))
    if not fits['items']:
        print('  none for this arm (the fits are arms A, D, Q and K\'s)')
        return
    for p in fits['pulses']:
        if p['inc'] is not None:
            print('  %s %d: LUT %3d, applied %d: the line through records %d ... %d: %.1f to %.1f counts, increment '
                  '%.2f counts (largest residual %.2f)' % (fits['block_kind'], p['k'], p['angle'], p['applied'], INC_N0,
                                                           INC_N1, p['a0'], p['a1'], p['inc'], p['res']))
        else:
            print('  %s %d: LUT %3d: %s' % (fits['block_kind'], p['k'], p['angle'], p['why']))
    for q in fits['items']:
        print(item_line(q))


def fmt(val, unit):
    return '-' if val is None else '%.3f%s' % (val, (' ' + unit) if unit else '')


def verdict(results, sess):
    """the session's lines across the dumps given: arm A's angle needs arm D's ratio; NO-GO lines are counted (the
    exit code), FLAG lines are printed and do not stop"""
    print('\n' + '=' * 100)
    print('GO / NO-GO (%d dump%s: arms %s)' % (len(results), '' if len(results) == 1 else 's',
                                               ', '.join(r['arm'] for r in results)))
    get = lambda key: [(n, q) for n, r in enumerate(results) for q in r['items'] if q['key'] == key]
    lines = []
    add = lambda n, q, v=None: lines.append(('dump %d: %s' % (n + 1, q['name']), q['value'], q['unit'],
                                             q['verdict'] if v is None else v))
    d_ratios = get('ratio_D')
    d_judged = [q['value'] for _, q in d_ratios if q['value'] is not None]
    for n, q in get('vdt'):
        add(n, q)
    for n, q in get('vdt_A'):
        add(n, q)
    vs = [q['value'] for _, q in get('vdt') + get('vdt_A') if q['value'] is not None]
    if len(vs) > 1:
        lines.append(('Vdt spread over the arms (A and D)', max(vs) - min(vs), 'V', 'reported'))
    for n, q in get('rk'):
        add(n, q)
    k, ksrc = sess['k']
    for n, q in get('k_point'):
        add(n, q)
    if sess['k_pts']:
        lines.append(('k (counts / A, %s)' % ksrc, k, 'counts/A',
                      'reported; each reading against the line: %s' % ', '.join(
                          'dump %d %+.1f %%' % (n + 1, (c / (a * k) - 1.0) * 100.0) for n, (a, c) in sess['k_pts'])))
        for n, q in get('rk'):
            if q['value'] is not None:
                r = q['value'] / 1000.0 * k
                v = ('GO' if abs(r / R_NOM - 1.0) <= R_TOL else 'NO-GO') + ' (%+.1f %% of 68 mOhm; the line +-30 %%)' % (
                    (r / R_NOM - 1.0) * 100.0)
                lines.append(('dump %d: R (R / k x the clamp\'s k)' % (n + 1), r * 1000.0, 'mOhm', v))
        if len(sess['k_pts']) < 3:
            lines.append(('k', None, '', 'k from fewer than 3 clamp readings: a single-point value, not a fit'))
    straddle = bool(d_judged) and min(d_judged) <= SALIENCY_MIN < max(d_judged)
    for n, q in d_ratios:
        add(n, q, q['verdict'] if q['value'] is None else
            ('saliency: the angle is judged' if q['value'] > SALIENCY_MIN else
             'no saliency (%.2f or below): the angle is not judged' % SALIENCY_MIN))
    if straddle:
        lines.append(('arm D\'s ratios', None, '', 'FLAG: saliency not repeatable (%s: some above %.2f, some not)'
                      % (' / '.join('%.3f' % x for x in d_judged), SALIENCY_MIN)))
    for n, q in get('ratio_A'):
        add(n, q, q['verdict'] if q['value'] is None else 'reported, not judged')
    for n, q in get('angle_A'):
        if q['value'] is None:
            v = q['verdict']
        elif not d_ratios:
            v = 'not judged: no arm D dump given (arm D\'s ratio gates the angle)'
        elif len(d_judged) < len(d_ratios):
            v = 'not judged: arm D\'s ratio not judged'
        elif straddle:
            v = 'not judged: saliency not repeatable over the arm D dumps'
        elif min(d_judged) <= SALIENCY_MIN:
            v = 'not judged: no saliency (arm D\'s Lq / Ld %.3f, %.2f or below)' % (min(d_judged), SALIENCY_MIN)
        elif ANGLE_LO <= q['value'] <= ANGLE_HI:
            v = 'GO'
        else:
            v = 'NO-GO (outside %.0f ... %+.0f deg: a flag that ends the session)' % (ANGLE_LO, ANGLE_HI)
        add(n, q, v)
    for n, q in get('ratio_Q'):
        if q['value'] is None:
            v = q['verdict']
        elif not d_judged:
            v = 'not judged: no judged arm D ratio'
        elif len(d_judged) > 1:                          # the hub (2026-12-09): each difference printed, none judged
            v = 'reported, not judged (%d judged arm D ratios): %s' % (len(d_judged), ', '.join(
                '%+.1f %% against dump %d\'s %.3f' % ((q['value'] / dq['value'] - 1.0) * 100.0, dn + 1, dq['value'])
                for dn, dq in d_ratios if dq['value'] is not None))
        else:
            dev = q['value'] / d_judged[0] - 1.0
            v = ('agrees' if abs(dev) <= Q_AGREE else 'FLAG: disagrees') + \
                ' (%+.1f %% against arm D\'s %.3f; the flag beyond %.0f %%; D\'s pulses carry the number)' % (
                    dev * 100.0, d_judged[0], Q_AGREE * 100.0)
        add(n, q, v)
    for n, q in get('i0'):
        add(n, q)
    for n, q in get('ring'):
        add(n, q)
    if any(get(k) for k in ('ratio_A', 'ratio_D', 'ratio_Q')):
        lines.append(('every Lq / Ld above', None, '', CURV_NOTE))
    if not lines:
        print('  nothing to judge (no arm A, D, Q or K fits)')
    for name, val, unit, v in lines:
        print('  %-50s %-16s %s' % (name, fmt(val, unit), v))
    side_by_side(results)
    nogo = [l for l in lines if l[3].startswith('NO-GO')]
    flags = [l for l in lines if l[3].startswith('FLAG')]
    print('  %s%s' % ('NO-GO: %d line(s)' % len(nogo) if nogo else 'no NO-GO line (lines not judged say so above)',
                      '; %d FLAG line(s): look, they do not stop the session' % len(flags) if flags else ''))
    print('  the session\'s accuracy is not known until its numbers repeat between arm A\'s two runs; fv_read_test.py\'s '
          'model figures are the method\'s bias, not the bike\'s accuracy')
    return len(nogo)


def side_by_side(results):
    """arm A's runs side by side: the only repeatability check the session has (round 14)"""
    runs = [(n, r) for n, r in enumerate(results) if r['run'] == 1]
    if len(runs) < 2:
        return
    keys = [('db', None), ('Vdt a leg (arm A, intercept x 3/4)', 'V'), ('R / k (arm A\'s slope)', 'mV/count'),
            ('Lq / Ld (arm A, phase axes)', ''), ('leftover angle (arm A)', 'deg')]
    print('\n  ARM A, RUN BY RUN (the session\'s only repeatability check)')
    print('  %-36s %s' % ('', ''.join('%-16s' % ('dump %d' % (n + 1)) for n, _ in runs)) + 'spread')
    for name, unit in keys:
        vals = []
        for _, r in runs:
            if unit is None:
                vals.append(float(r['db']))
            else:
                q = [q for q in r['items'] if q['name'] == name]
                vals.append(q[0]['value'] if q else None)
        got = [v for v in vals if v is not None]
        print('  %-36s %s%s' % (name, ''.join('%-16s' % fmt(v, unit or '') for v in vals),
                               fmt(max(got) - min(got), unit or '') if len(got) > 1 else '-'))


def parse_clamp(specs, n_dumps):
    out = {}
    for s in specs or []:
        m = re.match(r'^(\d+):([-+]?\d+(?:\.\d*)?)$', s)
        if not m or not 1 <= int(m.group(1)) <= n_dumps:
            refuse('--clamp %r: N:AMPS with N a dump number 1 ... %d' % (s, n_dumps))
        out[int(m.group(1))] = float(m.group(2))
    return out


def main(argv):
    ap = argparse.ArgumentParser(description='build 457: the fixed-vector test read out of pitstop RAM dumps')
    ap.add_argument('dump', nargs='+',
                    help='a pitstop folder (its %s) or a RAM file read from 0x%08X; one per arm' % (RAM_FILE, RAM_BASE))
    ap.add_argument('--map', required=True, help="the image's map (457's or 489's)")
    ap.add_argument('--csv', metavar='OUTDIR', help='write the CSV files here (one sub-folder per dump when several)')
    ap.add_argument('--k', type=float, default=None,
                    help='counts per amp when no clamp reading is given (default %g: the page\'s assumption)' % K_ASSUMED)
    ap.add_argument('--clamp', action='append', metavar='N:AMPS',
                    help='the clamp\'s reading in amps for dump N (an arm K), as spoken; repeat for each')
    a = ap.parse_args(argv)
    if not os.path.isfile(a.map):
        refuse('no map: %s' % a.map)
    clamp = parse_clamp(a.clamp, len(a.dump))
    syms = map_symbols(a.map)
    ctxs = []
    for n, dump in enumerate(a.dump):
        if a.csv is None:
            csvdir = None
        elif len(a.dump) == 1:
            csvdir = a.csv
        else:
            csvdir = os.path.join(a.csv, 'dump%d' % (n + 1))
        if n:
            print('\n' + '=' * 100)
        ctxs.append(read_one(argparse.Namespace(dump=dump, map=a.map, csv=csvdir), syms))
    for n, c in enumerate(ctxs):
        if n + 1 in clamp and c['run'] not in (4, 5, 6):
            refuse('--clamp %d: dump %d is arm %s, not an arm K' % (n + 1, n + 1, RUNS.get(c['run'], c['run'])))
    sess = session(ctxs, a.k, clamp)
    print('\n' + '=' * 100)
    results = []
    for n, c in enumerate(ctxs):
        fits = fit_dump(c)
        print_fits(n, fits, c)
        if c['csv']:
            write_fits_csv(c['csv'], fits)
        results.append(fits)
    # the hub's ruling (2026-12-09): a NO-GO exits 1, so neither a person scrolling nor a wrapper can miss it;
    # 'not judged' and FLAG lines exit 0 with their reasons printed; a refusal exits 2
    if verdict(results, sess):
        print('fv_read: NO-GO between arms: stop, read everything over the probe, tell the hub')
        return 1
    return 0


def write_fits_csv(d, fits):
    with open(os.path.join(d, 'fv_fits.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['quantity', 'value', 'unit', 'rests_on', 'verdict'])
        for q in fits['items']:
            w.writerow([q['name'], '' if q['value'] is None else ('%.6f' % q['value']), q['unit'], q['rests'],
                        q['verdict']])
        for p in fits['pulses']:
            w.writerow(['increment %s %d' % (fits['block_kind'], p['k']),
                        '' if p.get('inc') is None else '%.6f' % p['inc'], 'counts',
                        'the line through records %d ... %d of copy %d, LUT %d' % (INC_N0, INC_N1, p['k'], p['angle']),
                        p.get('why') or 'used'])
    print('CSV: %s/fv_fits.csv' % d)


def read_one(a, syms):
    # ---- the inputs ----
    ident = None
    if os.path.isdir(a.dump):
        ram_path = os.path.join(a.dump, RAM_FILE)
        ip = os.path.join(a.dump, 'ident.bin')
        if os.path.isfile(ip):
            ident = identity(ip)
    else:
        ram_path = a.dump
    if not os.path.isfile(ram_path):
        refuse('no RAM dump: %s' % ram_path)
    ram = open(ram_path, 'rb').read()
    need ={'fv': FV_T.size, 'l2_ram': L2_T.size, 'motor_isr': MOTOR_ISR_SIZE, 'fv_drive': 1}
    for name, size in need.items():
        if name not in syms:
            refuse('the map has no symbol %s' % name)
        addr, msize = syms[name]
        if msize is None:
            refuse('the map gives no size for %s (0x%08X)' % (name, addr))
        if msize != size:
            refuse('the map\'s %s is %d bytes, the layout here %d (foc_fv.h / foc_l2.h / motor.h): another layout'
                   % (name, msize, size))
    mem = Mem(ram, RAM_BASE)
    for name, size in need.items():
        if not mem.has(syms[name][0], size):
            refuse('%s (0x%08X, %d B) is outside the dump (%d B from 0x%08X)'
                   % (name, syms[name][0], size, len(ram), RAM_BASE))

    fv = View(mem, FV_T, syms['fv'][0])
    l2 = View(mem, L2_T, syms['l2_ram'][0])
    fv_drive = mem.one('B', syms['fv_drive'][0])
    mi = syms['motor_isr'][0]
    trip2 = mem.one('I', mi + MOTOR_ISR_OFF['m_trip_level2'])
    trip_hold = mem.one('B', mi + MOTOR_ISR_OFF['m_trip_hold'])
    peak = mem.one('B', mi + MOTOR_ISR_OFF['m_fault_phase_peak'])
    cordic = mem.one('B', mi + MOTOR_ISR_OFF['m_cordic_offset'])
    bias = tuple(mem.one('H', mi + MOTOR_ISR_OFF[b]) for b in ('m_bias_u', 'm_bias_v', 'm_bias_w'))
    vbat_mv = None
    if VBAT_SYM in syms and syms[VBAT_SYM][1] == 2 and mem.has(syms[VBAT_SYM][0], 2):
        vbat_mv = mem.one('H', syms[VBAT_SYM][0])

    print('fv_read: %s, map %s' % (ram_path, a.map))
    print('  fv 0x%08X (%d B), l2_ram 0x%08X (%d B), motor_isr 0x%08X, fv_drive 0x%08X: sizes match the headers'
          % (syms['fv'][0], FV_T.size, syms['l2_ram'][0], L2_T.size, mi, syms['fv_drive'][0]))
    if ident is not None:
        print('  identity: %s%s' % (ident, '' if any(b in ident for b in IDENT_BUILDS) else '   LOOK: not build 457, 489, 493 or 497'))
    elif os.path.isdir(a.dump):
        print('  identity: no ident.bin / no identity string in the folder')

    session = []        # (key, value, meaning) for the CSV

    def s(key, val, meaning=''):
        session.append((key, val, meaning))
        print('  %-14s %-8s %s' % (key, val, meaning))

    # ---- the session ----
    print('\nSESSION')
    st = fv['state']
    s('state', st, code_text(STATES, st))
    ab = fv['abort']
    s('abort', ab, code_text(ABORTS, ab))
    rf = fv['refused']
    s('refused', rf, code_text(REFUSALS, rf))
    en = fv['ended']
    s('ended', en, {0: 'no', 1: 'YES: every arm is refused (13) until a power cycle'}.get(en, 'UNKNOWN value %d' % en))
    if en == 1 and ab not in ENDS_SESSION:
        print('  %-14s %-8s %s' % ('', '', 'LOOK: ended, but the last abort (%d) does not end a session: an earlier one did' % ab))
    s('run', fv['run'], 'arm ' + RUNS[fv['run']] if fv['run'] in RUNS else ('none yet' if fv['run'] == 0 else 'UNKNOWN code %d' % fv['run']))
    s('arms', fv['arms'], 'arms started this power-on')
    s('vbat_40', fv['vbat_40'], '%.3f V (the pack at the arm\'s token)' % (
        (VBAT40_BASE_MV + VBAT40_STEP_MV * fv['vbat_40']) / 1000.0) if fv['vbat_40'] else
        '0: none (an image before it, or 46.0 V or below): the step volts use the reading at rest')
    s('fv_drive', fv_drive, {0: 'off', 1: 'ON: the test drives the bridge'}.get(fv_drive, 'UNKNOWN value %d' % fv_drive))
    s('trip_low', fv['trip_low'], {0: 'no', 1: 'the 1 ms service holds the trip at 400'}.get(fv['trip_low'], 'UNKNOWN value %d' % fv['trip_low']))
    s('m_trip_level2', trip2, '= 160000 (400 squared)' if trip2 == FV_TRIP_LOW_LEVEL2 else 'the base\'s level (not 400)')
    s('m_trip_hold', trip_hold, 'motor_isr: ISR1 cut the PWM' if trip_hold else 'motor_isr')
    s('m_fault_peak', peak, 'motor_isr: fault_phase_current_peak')
    s('token', '0x%04X' % fv['token'], 'not yet taken by the pass' if fv['token'] else 'none pending')
    s('stop', fv['stop'], 'the hub\'s fv stop, not yet taken' if fv['stop'] else '')
    s('rest_ms', fv['rest_ms'], 'the rest left' if fv['rest_ms'] else 'over')
    s('arm_ms', fv['arm_ms'], 'ms into this arm')
    ax = fv['axis']
    s('axis', ax, 'LUT index, %.2f deg' % lut_deg(ax))
    s('axis_kept', fv['axis_kept'], {0: 'chosen from the sector', 1: 'kept from the last completed arm'}.get(fv['axis_kept'], 'UNKNOWN value %d' % fv['axis_kept']))
    s('axis_sector', fv['axis_sector'], 'the sector the axis was chosen from')
    s('db', fv['db'], 'this arm\'s db (A, K) / db_D (D, Q); 0: no knee yet')
    s('ceiling', fv['ceiling'], 'the cap in RAM, duty steps (the compiled cap is %d)' % FV_CAP_COMPILED)
    s('hold_duty', fv['hold_duty'], 'the duty now held')
    s('pulse_duty', fv['pulse_duty'], 'the last pulse\'s duty')
    s('pulse_n', fv['pulse_n'], 'cycles left in a pulse')
    s('hold_n', fv['hold_n'], 'the hold\'s cycles left (493: ISR0 counts down, every pass reloads 192; 0 in 457 / 489)')
    if 'fv_hold_exp' in syms and mem.has(syms['fv_hold_exp'][0], 1):
        hx = mem.one('B', syms['fv_hold_exp'][0])
        s('fv_hold_exp', hx, {0: 'no: every hold had its pass', 1: 'SET: a hold ran out (no pass for 10 ms): abort 15'}
          .get(hx, 'UNKNOWN value %d' % hx))
    s('angle', '0x%04X' % fv['angle'], 'the test angle q8.8: LUT %d, %.2f deg' % (fv['angle'] >> 8, fv['angle'] * 360.0 / 65536.0))
    s('halls_align', fv['halls_align'], 'hall transitions in this arm\'s alignment(s)')
    fd = fv['first_dir']
    s('first_dir', fd, code_text(FIRST_DIR, fd) if fd in FIRST_DIR else 'UNKNOWN value %d' % fd)
    s('halls_after', fv['halls_after'], 'hall transitions after the alignment')
    s('hall_count', fv['hall_count'], 'hall transitions since the power-on')
    s('hall_pat', fv['hall_pat'], 'the last pattern seen')
    s('rows', fv['rows'], 'rows written in res[]')
    s('copies', fv['copies'], 'pulses / steps copied')
    fr = fv['frz_ring']
    s('frz_ring', fr, {0xFF: 'none'}.get(fr, 'ring %d' % fr if fr in (0, 1) else 'UNKNOWN value %d' % fr))
    s('frz_idx', fv['frz_idx'], 'the frozen ring\'s oldest record')
    s('frz_asked', fv['frz_asked'], 'the duty step asked at the frozen step')
    s('frz_ms', fv['frz_ms'], 'ms into the arm when the freeze was set')
    s('frz_set', fv['frz_set'], 'a freeze of this arm is pending (not yet ended)' if fv['frz_set'] else '')

    print('\nRING HEADER (l2_ram)')
    mk = l2['marker']
    print('  marker 0x%08X%s  poweron %d  r_idx %d  r_run %d  r_post %d  frz_idx %d  frz_done %d'
          % (mk, '' if mk == L2_MARKER else ' (NOT the marker 0x%08X)' % L2_MARKER, l2['poweron'], l2['r_idx'],
             l2['r_run'], l2['r_post'], l2['frz_idx'], l2['frz_done']))

    # ---- the results table ----
    print('\nRESULTS (fv.res: iq / id are 15-bit means, counts = value / 8)')
    rows = fv['rows']
    n_rows = min(rows, FV_ROWS)
    if rows > FV_ROWS:
        print('  LOOK: rows %d is above %d: the first %d shown' % (rows, FV_ROWS, FV_ROWS))
    print('  %2s %-7s %2s %5s %7s %-12s %18s %7s %9s %7s %9s %6s'
          % ('#', 'kind', 'k', 'asked', 'applied', 'flags', 'angle', 'iq', 'iq counts', 'id', 'id counts', 't_ms'))
    res_rows = []
    for i in range(n_rows):
        r = fv.sub('res', i)
        kind = r['kind']
        row = dict(n=i, kind=kind, kind_name=ROW_KINDS.get(kind, 'UNKNOWN %d' % kind), k=r['k'], asked=r['asked'],
                   applied=r['applied'], flags=r['flags'], flags_text=flags_text(r['flags']), angle=r['angle'],
                   iq=r['iq'], id=r['id'], t_ms=r['t_ms'])
        res_rows.append(row)
        print('  %2d %-7s %2d %5d %7d %-12s %3d (%7.2f deg) %7d %9.3f %7d %9.3f %6d'
              % (i, row['kind_name'], row['k'], row['asked'], row['applied'], row['flags_text'], row['angle'],
                 lut_deg(row['angle']), row['iq'], row['iq'] / 8.0, row['id'], row['id'] / 8.0, row['t_ms']))
    if not n_rows:
        print('  (no rows)')
    left = [r['n'] for r in res_rows if r['flags'] & FLAG_SKIP]
    if left:
        print('  left out of every fit (CAPPED / HALL / HOLE): rows %s' % ', '.join(map(str, left)))

    # ---- the ramp ----
    print('\nRAMP (fv.ramp_iq[duty step]: 15-bit means along the vector; not cleared between arms - steps above this'
          ' arm\'s knee may be an earlier arm\'s)')
    ramp = [fv['ramp_iq', d] for d in range(40)]
    shown = [d for d in range(40) if ramp[d] != 0]
    for d in shown:
        print('  step %2d  %7d  %9.3f counts' % (d, ramp[d], ramp[d] / 8.0))
    if not shown:
        print('  (all 0)')

    # ---- the copies ----
    print('\nCOPIES (fv.pulse[k]: 32 ring records from the first that carries the applied duty)')
    copies = []
    for k in range(3):
        ci = fv['copy_idx', k]
        valid = k < fv['copies']
        recs = []
        for n in range(FV_COPY_N):
            p = fv.sub('pulse', k, n)
            recs.append(rec_decode(*(p['w', j] for j in range(4))))
        copies.append((k, ci, recs))
        print('  copy %d: angle LUT %d (%.2f deg), applied %d, ring index %s%s'
              % (k, fv['copy_angle', k], lut_deg(fv['copy_angle', k]), fv['copy_applied', k],
                 'none (0xFFFF: not found, or the rings flipped)' if ci == 0xFFFF else
                 (str(ci) if ci < L2_RING_N else 'UNKNOWN %d (out of the ring)' % ci),
                 '' if valid else '   (k >= fv.copies: not written in this arm)'))
        if valid and ci != 0xFFFF:
            print(REC_HEAD)
            for n, r in enumerate(recs):
                print(rec_line(n, (ci + n) % L2_RING_N if ci < L2_RING_N else None, r))

    # ---- the frozen ring ----
    frozen = []
    print('\nFROZEN RING')
    fi = fv['frz_idx']
    if fr in (0, 1):
        if fi >= L2_RING_N:
            print('  frz_idx %d is outside the ring (0 ... %d): not decoded' % (fi, L2_RING_N - 1))
        else:
            print('  ring %d, time order from its oldest record %d (t 0 ... %d)' % (fr, fi, L2_RING_N - 1))
            want = min(fv['frz_asked'], fv['ceiling'], FV_CAP_COMPILED)
            step_t = None
            for t in range(L2_RING_N):
                ridx = (fi + t) % L2_RING_N
                rv = l2.sub('ring', fr, ridx)
                r = rec_decode(rv['i1_hall'], rv['i2_en'], rv['i3'], rv['angle'])
                frozen.append((t, ridx, r))
                if step_t is None and r['duty'] == want:
                    step_t = t
            if step_t is None:
                print('  no record carries the frozen step\'s applied duty %d' % want)
            else:
                print('  the first record with the frozen step\'s applied duty %d: t %d' % (want, step_t))
            print(REC_HEAD.replace('    n', '    t'))
            for t, ridx, r in frozen:
                print(rec_line(t, ridx, r))
    elif fr == 0xFF:
        print('  none (frz_ring 0xFF)%s' % ('; a freeze is pending' if fv['frz_set'] else ''))
    else:
        print('  frz_ring %d: UNKNOWN, not decoded' % fr)

    # ---- CSV ----
    if a.csv:
        os.makedirs(a.csv, exist_ok=True)
        with open(os.path.join(a.csv, 'fv_session.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['key', 'value', 'meaning'])
            w.writerows(session)
        with open(os.path.join(a.csv, 'fv_results.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['n', 'kind', 'kind_name', 'k', 'asked', 'applied', 'flags', 'capped', 'hall', 'angle_lut',
                        'angle_deg', 'iq_15b', 'iq_counts', 'id_15b', 'id_counts', 't_ms'])
            for r in res_rows:
                w.writerow([r['n'], r['kind'], r['kind_name'], r['k'], r['asked'], r['applied'], r['flags'],
                            int(bool(r['flags'] & FLAG_CAPPED)), int(bool(r['flags'] & FLAG_HALL)), r['angle'],
                            '%.4f' % lut_deg(r['angle']), r['iq'], '%.3f' % (r['iq'] / 8.0), r['id'],
                            '%.3f' % (r['id'] / 8.0), r['t_ms']])
        with open(os.path.join(a.csv, 'fv_ramp.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['duty_step', 'iq_15b', 'iq_counts'])
            for d in range(40):
                w.writerow([d, ramp[d], '%.3f' % (ramp[d] / 8.0)])
        with open(os.path.join(a.csv, 'fv_copies.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['copy', 'valid', 'copy_angle_lut', 'copy_applied', 'n', 'ring_idx'] + REC_CSV)
            for k, ci, recs in copies:
                valid = int(k < fv['copies'] and ci != 0xFFFF)
                for n, r in enumerate(recs):
                    w.writerow([k, valid, fv['copy_angle', k], fv['copy_applied', k], n,
                                (ci + n) % L2_RING_N if ci < L2_RING_N else ''] + rec_csv(r))
        with open(os.path.join(a.csv, 'fv_frozen.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'ring', 'ring_idx'] + REC_CSV)
            for t, ridx, r in frozen:
                w.writerow([t, fr, ridx] + rec_csv(r))
        print('\nCSV: %s (fv_session, fv_results, fv_ramp, fv_copies, fv_frozen)' % a.csv)

    # ---- for the fits (main, after every dump is read) ----
    return dict(path=ram_path, csv=a.csv, run=fv['run'], abort=fv['abort'], axis=fv['axis'], db=fv['db'], ceiling=fv['ceiling'],
                copies=fv['copies'], rows=res_rows, ramp=ramp, cordic=cordic, bias=bias, vbat_mv=vbat_mv, vbat_40=fv['vbat_40'],
                frz_ring=fr, frz_idx=fv['frz_idx'], frz_asked=fv['frz_asked'], frz_set=fv['frz_set'], frozen=frozen,
                copy=[dict(k=k, idx=ci, angle=fv['copy_angle', k], applied=fv['copy_applied', k], recs=recs)
                      for k, ci, recs in copies])


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
