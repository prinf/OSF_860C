#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""div_paths.py - the emulator's divider and the firmware's signed divides (L1, the hub's ruling of 2026-12-12 16:22;
until L1 isr_cycles.py's model divided unsigned always: XMCLib's __aeabi_idiv got the unsigned result).

1. THE MODEL against C (isr_cycles.Periph, DIVCON.USIGN bit 2): signed and unsigned, the four sign cases, the extremes,
   divide by 0 as the chip does it (manual 7.2.2.2: the quotient all ones, the remainder the dividend); then XMCLib's own
   __aeabi_idiv / __aeabi_uidiv / __aeabi_idivmod / __aeabi_uidivmod run on the emulator, against the host's C on the
   same grid. INT_MIN / -1 is left out (C: undefined). CONTROL: the old model (unsigned always) must FAIL step 1,
   and each path of step 2 run on it must differ from the host's C.
2. THE PATHS that can divide a negative on a ride, each run on the emulator against the HOST'S C of the same source,
   with the signed divides that have a negative operand counted AT EACH CALL SITE (the caller's return address, as
   addr2line names it): a site of NEG_SITES that never divides a negative FAILS (not covered):
     foc_act_step (553: foc_act.c 272 / 278, the lower bound and its taper)          host: foc_act.c, 553's macros
     lead_trim_corridor (553 and 557: systick.c 996, the corridor's lower side)     host: its text from systick.c
     loop_ms (557: loop_rules.c 127 / 131 / 132, the bus falling, the speed over the  host: loop_rules.c
              reference or the cap) and loop_cap (112: gcc divides by -31416 there, every call)
   The inputs are in the firmware's domain (the corridor: the bounds systick.c passes, one of them 0; the regulator:
   taper_erps set, the speed through it). Each control runs the same inputs (the same seed).
   (loop_mean, loop_hook.c 132: loop_race.py check 5 and loop_cards.py. systick.c 1465, manual lead, and ebike_app.c
   1806, the cruise PID: inside update_lead_angle / ebike_app_controller, not run alone here: named, not covered.)

Not checked: the chip's SIGNED divide by 0 (the model assumes the manual's all ones / the dividend, which may be
said of the unsigned mode only; no checked path divides by 0).

usage: python3 -I div_paths.py IMAGE553.elf LOOP557.elf
"""
import ctypes
import os
import random
import re
import struct
import subprocess
import sys
import tempfile
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
import isr_cycles as ic  # noqa: E402

MATH = ic.MATH
M32 = 0xFFFFFFFF
FOC_ACT_MACROS = ['-DFOC_ACT_RIDE=1', '-DFOC_ACT_RIDE_EDGE=0']    # 553's, as its compile line evaluates them (diag.h)
# the call sites that must divide a negative in the cases (file:line as addr2line names the bl into __aeabi_idiv)
NEG_SITES = {'foc_act_step': ['foc_act.c:272', 'foc_act.c:278'], 'lead_trim_corridor': ['systick.c:996'],
             'loop_ms': ['loop_rules.c:127', 'loop_rules.c:131', 'loop_rules.c:132'], 'loop_cap': ['loop_rules.c:112']}
# the corridor's bounds as systick.c passes them (lead_trim.h, foc_act.h; reg images): one side 0
CORRIDOR_BOUNDS = [(0, 12), (-15, 0), (-9, 0), (0, 9)]
SEED = 20261212

HOST_DIV = r'''
#include <stdint.h>
void sdiv(int32_t a, int32_t b, int32_t *q, int32_t *r) { *q = a / b; *r = a % b; }
void udiv(uint32_t a, uint32_t b, uint32_t *q, uint32_t *r) { *q = a / b; *r = a % b; }
'''


def grid():
    v = [0, 1, 2, 3, 7, 100, 12345, 0x7FFF, 0x8000, 0x10000, 0x7FFFFFFF, 0x80000000, 0x80000001, 0xFFFFFFFF, 0xFFFFFFFE,
         0xFFFF8000, 0xFFFFFF9C, 0xFFFC1B37]
    return [(a, b) for a in v for b in v if b]


class OldPeriph(ic.Periph):
    """the model before L1: DVS divided unsigned always (the control)"""
    def write(self, a, n, v, emu):
        if a == MATH + 0x24 and v:
            ic.Periph.write(self, a, n, v, emu)
            dvd = self.mem.get(MATH + 0x20, 0)
            self.mem[MATH + 0x28], self.mem[MATH + 0x2C] = (dvd // v) & M32, (dvd % v) & M32
            return
        ic.Periph.write(self, a, n, v, emu)


def img(elf, old):
    """the image on the emulator; old: on the model before L1 (the control)"""
    I = ic.Img(elf)
    if old:
        I.p = OldPeriph()
        I.emu.periph = I.p
    return I


def model_check(P, L):
    """the divider's registers against C; (failures, cases)"""
    bad, n = [], 0
    q, r = ctypes.c_int32(), ctypes.c_int32()
    uq, ur = ctypes.c_uint32(), ctypes.c_uint32()
    for usign in (0, 4):
        for a, b in grid() + [(5, 0), (0xFFFFFFFB, 0), (0, 0)]:
            if not usign and a == 0x80000000 and b == M32:
                continue                                    # INT_MIN / -1: undefined in C
            p = P()
            p.write(MATH + 0x34, 4, usign, None)
            p.write(MATH + 0x20, 4, a, None)
            p.write(MATH + 0x24, 4, b, None)
            got = (p.mem.get(MATH + 0x28, 0), p.mem.get(MATH + 0x2C, 0))
            if b == 0:
                want = (M32, a)                             # the chip's, manual 7.2.2.2
            elif usign:
                L.udiv(a, b, ctypes.byref(uq), ctypes.byref(ur))
                want = (uq.value, ur.value)
            else:
                L.sdiv(ctypes.c_int32(a - (1 << 32) if a >> 31 else a), ctypes.c_int32(b - (1 << 32) if b >> 31 else b),
                       ctypes.byref(q), ctypes.byref(r))
                want = (q.value & M32, r.value & M32)
            n += 1
            if got != want:
                bad.append('%s %08x / %08x: %08x r %08x, C %08x r %08x' % ('unsigned' if usign else 'signed', a, b, got[0], got[1],
                                                                         want[0], want[1]))
    return bad, n


def lib_check(elf, L):
    """XMCLib's divides run on the emulator against C"""
    I = ic.Img(elf)
    bad, n = [], 0
    q, r = ctypes.c_int32(), ctypes.c_int32()
    uq, ur = ctypes.c_uint32(), ctypes.c_uint32()
    for name in ('__aeabi_idiv', '__aeabi_uidiv', '__aeabi_idivmod', '__aeabi_uidivmod'):
        if name not in I.elf.syms:
            print('div_paths: 1. %s: not in %s (no caller)' % (name, os.path.basename(elf)))
            continue
        f = I.elf.sym(name)
        signed = 'uidiv' not in name
        for a, b in grid():
            if signed and a == 0x80000000 and b == M32:
                continue
            I.emu.call(f, I.sp - 64, regs={0: a, 1: b})
            got = (I.emu.r[0], I.emu.r[1]) if name.endswith('mod') else (I.emu.r[0],)
            if signed:
                L.sdiv(ctypes.c_int32(a - (1 << 32) if a >> 31 else a), ctypes.c_int32(b - (1 << 32) if b >> 31 else b),
                       ctypes.byref(q), ctypes.byref(r))
                want = (q.value & M32, r.value & M32)
            else:
                L.udiv(a, b, ctypes.byref(uq), ctypes.byref(ur))
                want = (uq.value, ur.value)
            want = want if name.endswith('mod') else want[:1]
            n += 1
            if got != want:
                bad.append('%s(%08x, %08x): %s, C %s' % (name, a, b, [hex(x) for x in got], [hex(x) for x in want]))
    return bad, n


class NegCount:
    """counts the signed divides (DIVCON.USIGN clear) with a negative dividend or divisor, by the function they are
    made from (the caller's lr: __aeabi_idiv's own pc is the library's)"""
    def __init__(self, I, fn_names):
        self.p, self.w0, self.I = I.p, I.p.write, I
        self.ranges = [(I.elf.sym(f) & ~1, (I.elf.sym(f) & ~1) + I.elf.syms[f][1], f) for f in fn_names]
        self.neg = {f: 0 for f in fn_names}
        self.site = {}                  # the bl's address -> negative divides made there
        self.lr = 0

    def __call__(self, a, n, v, emu):
        self.w0(a, n, v, emu)
        if a == MATH + 0x24 and not (self.p.mem.get(MATH + 0x34, 0) & 4):
            dvd = self.p.mem.get(MATH + 0x20, 0)
            if (dvd >> 31) or (v >> 31):
                for lo, hi, f in self.ranges:
                    if lo <= (self.lr & ~1) < hi:
                        self.neg[f] += 1
                        bl = (self.lr & ~1) - 4
                        self.site[bl] = self.site.get(bl, 0) + 1


def sites(elf, nc):
    """NegCount's sites as file:line -> negative divides (addr2line, the discriminator dropped)"""
    if not nc.site:
        return {}
    out = subprocess.run(['arm-none-eabi-addr2line', '-e', elf] + ['%x' % a for a in sorted(nc.site)], capture_output=True,
                         text=True, check=True).stdout.split()
    r = {}
    for a, ln in zip(sorted(nc.site), out):
        k = os.path.basename(ln.split(' ')[0])
        r[k] = r.get(k, 0) + nc.site[a]
    return r


def watch_lr(I, nc):
    """the emulator's step, with the lr of each bl into __aeabi_idiv / idivmod kept for NegCount"""
    targets = {I.elf.sym(x) & ~1 for x in ('__aeabi_idiv', '__aeabi_idivmod') if x in I.elf.syms}
    step0 = I.emu.step

    def step():
        pc = I.emu.r[15]
        if (pc & ~1) in targets:
            nc.lr = I.emu.r[14]
        step0()
    I.emu.step = step


def build(d, name, srcs, flags=()):
    so = os.path.join(d, name + '.so')
    subprocess.run(['gcc', '-O2', '-shared', '-fPIC', '-DDIAG_HOST', '-I', REPO, '-I', os.path.join(REPO, 'tools', 'foc_host')]
                   + list(flags) + ['-o', so] + srcs + ['-lm'], check=True)
    return ctypes.CDLL(so)


ACT_IN = ('id iq erps hall_errors corr_lo corr_hi fresh trim_why battery duty fw fw_wants trip_ready trip_count rail duty_pin '
          'erps_f volt_mv start trip_release trip_cut').split()
ACT_FMT = [(0, 'h'), (2, 'h'), (4, 'H'), (6, 'H'), (8, 'h'), (10, 'h')] + [(12 + j, 'B') for j in range(10)] + \
          [(22, 'H'), (24, 'H'), (26, 'B'), (27, 'B'), (28, 'B')]


def arm_sizeof(d, header, types, flags=(), expr=False):
    """the types' sizes (or the expressions' values) as the firmware's compiler lays them out; header: one or a list"""
    c = os.path.join(d, 'sz.c')
    open(c, 'w').write('#include <stdint.h>\n#include <stddef.h>\n%s\nconst unsigned S[] = { %s };\n' % (''.join('#include "%s"\n' % h for h in ([header] if isinstance(header, str) else header)), ', '.join((t if expr else 'sizeof(%s)' % t) for t in types)))
    o = os.path.join(d, 'sz.o')
    subprocess.run(['arm-none-eabi-gcc', '-mcpu=cortex-m0', '-mthumb', '-DDIAG_HOST', '-I', REPO] + list(flags) + ['-c', '-o', o, c], check=True)
    subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', '-j', '.rodata', o, o + '.bin'], check=True)
    b = open(o + '.bin', 'rb').read()
    return [int.from_bytes(b[4 * i:4 * i + 4], 'little') for i in range(len(types))]


def path_foc_act(elf, d, rnd, old=False):
    shim = os.path.join(d, 'act_shim.c')
    open(shim, 'w').write('#include "foc_act.h"\nunsigned sz_a(void) { return sizeof(foc_act_t); }\n'
                          'unsigned sz_in(void) { return sizeof(foc_act_in_t); }\n')
    L = build(d, 'act', [shim, os.path.join(REPO, 'foc_act.c')], FOC_ACT_MACROS)
    arm = arm_sizeof(d, 'foc_act.h', ['foc_act_t', 'foc_act_in_t'], FOC_ACT_MACROS)
    offs = arm_sizeof(d, 'foc_act.h', ['offsetof(foc_act_in_t, %s)' % f for f in ACT_IN], FOC_ACT_MACROS, expr=True)
    taper_at = arm_sizeof(d, 'foc_act.h', ['offsetof(foc_act_t, taper_erps)'], FOC_ACT_MACROS, expr=True)[0]
    if offs != [o for o, _ in ACT_FMT]:
        return ['foc_act_in_t: the chip\'s offsets %s, this tool packs %s' % (offs, [o for o, _ in ACT_FMT])], {}
    if [L.sz_a(), L.sz_in()] != arm:
        return ['foc_act: host sizes %s, the chip\'s %s' % ([L.sz_a(), L.sz_in()], arm)], {}
    I = img(elf, old)
    nc = NegCount(I, ['foc_act_step'])
    I.p.write = nc
    watch_lr(I, nc)
    sa, si = arm
    A = I.sp - 1024
    IN = A + 256
    bad, steps = [], 0
    for seq in range(40):
        s0 = bytearray(sa)
        struct.pack_into('<H', s0, taper_at, rnd.randint(100, 420))          # the taper's speed (settable up to 420)
        host_a = ctypes.create_string_buffer(bytes(s0), sa)
        I.emu.ram[A - 0x20000000:A - 0x20000000 + sa] = bytes(s0)
        for k in range(150):
            # the inputs (foc_act.h foc_act_in_t, in order): id, iq, erps, hall_errors, corr_lo, corr_hi, fresh, trim_why,
            # battery, duty, fw, fw_wants, trip_ready, trip_count, rail, duty_pin, erps_f, volt_mv, start, trip_release, trip_cut
            v = [rnd.randint(-3000, 3000), rnd.randint(-2000, 6000), rnd.randint(0, 420), rnd.randint(0, 3) * (rnd.random() < 0.05),
                 -rnd.randint(0, 2000), rnd.randint(0, 2000), rnd.random() < 0.6, rnd.choice([0, 0, 0, 1, 2, 7]),
                 rnd.randint(0, 255), rnd.randint(0, 255), rnd.random() < 0.1, rnd.random() < 0.2, 1, 0, rnd.random() < 0.02,
                 rnd.randint(150, 250), rnd.randint(0, 480), rnd.randint(40000, 58000), rnd.choice([0, 1, 2]), 0, 0]
            raw = bytearray(si)
            for (off, f), x in zip(ACT_FMT, v):
                struct.pack_into('<' + f, raw, off, int(x))
            I.emu.ram[IN - 0x20000000:IN - 0x20000000 + si] = bytes(raw)
            I.emu.call(I.elf.sym('foc_act_step'), I.sp - 64, regs={0: A, 1: IN}, limit=100000)
            L.foc_act_step(host_a, ctypes.c_char_p(bytes(raw)))
            steps += 1
            if bytes(I.emu.ram[A - 0x20000000:A - 0x20000000 + sa]) != host_a.raw:
                bad.append('foc_act_step: the state differs after step %d of sequence %d' % (k, seq))
                break
        if bad:
            break
    return bad, ({} if bad else {'foc_act_step': (steps, sites(elf, nc))})     # (a failed path: its FAIL line alone)


def corridor_src():
    s = open(os.path.join(REPO, 'systick.c')).read()
    out = []
    for name in ('clamp32', 'lead_trim_corridor'):
        m = re.search(r'static (inline )?int32_t ' + name + r'\(.*?\n\}\n', s, re.S)
        if not m:
            raise SystemExit('div_paths: %s not found once in systick.c' % name)
        out.append(m.group(0))
    return '#include <stdint.h>\n#include "lead_trim.h"\n' + '\n'.join(out).replace('static int32_t lead_trim_corridor', 'int32_t lead_trim_corridor') + '\n'


def path_corridor(elf, d, rnd, label, old=False):
    c = os.path.join(d, 'corr.c')
    open(c, 'w').write(corridor_src())
    L = build(d, 'corr' + label, [c])
    L.lead_trim_corridor.restype = ctypes.c_int32
    L.lead_trim_corridor.argtypes = [ctypes.c_char_p, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32]
    I = img(elf, old)
    nc = NegCount(I, ['lead_trim_corridor'])
    I.p.write = nc
    watch_lr(I, nc)
    D = I.sp - 512
    bad, n = [], 0
    for k in range(3000):
        deg = [rnd.randint(-128, 127) for _ in range(5)]
        vel = rnd.randint(0, 330 * 67)
        lo, hi = rnd.choice(CORRIDOR_BOUNDS)
        b = bytes(x & 0xFF for x in deg)
        I.emu.ram[D - 0x20000000:D - 0x20000000 + 5] = b
        I.emu.call(I.elf.sym('lead_trim_corridor'), I.sp - 64, regs={0: D, 1: vel, 2: lo & M32, 3: hi})
        got = I.emu.r[0]
        want = L.lead_trim_corridor(b, vel, lo, hi) & M32
        n += 1
        if got != want:
            bad.append('lead_trim_corridor(%s, %d, %d, %d) [%s]: %d, C %d' % (deg, vel, lo, hi, label, got, want))
            break
    return bad, ({} if bad else {'lead_trim_corridor (%s)' % label: (n, sites(elf, nc))})


def path_loop_ms(elf, d, rnd, old=False):
    shim = os.path.join(d, 'ms_shim.c')
    open(shim, 'w').write('#include "loop.h"\nconst int16_t sin_table[256];   /* loop_ms reads no table (the set in loop_fast does) */\nunsigned sz(int k) { static const unsigned s[] = '
                          '{ sizeof(loop_t), sizeof(loop_par_t), sizeof(loop_in_t) }; return s[k]; }\n')
    L = build(d, 'ms', [shim, os.path.join(REPO, 'loop_rules.c'), os.path.join(REPO, 'loop_fast.c')])
    arm = arm_sizeof(d, 'loop.h', ['loop_t', 'loop_par_t', 'loop_in_t'])
    host = [L.sz(k) for k in range(3)]
    if host != arm:
        return ['loop: host sizes %s, the chip\'s %s' % (host, arm)], {}
    st, sp_, si = arm
    I = img(elf, old)
    I.emu.call(I.elf.sym('loop_boot'), I.sp - 64)
    par = bytes(I.emu.ram[I.addr('loop_par') - 0x20000000:][:sp_])
    nc = NegCount(I, ['loop_ms', 'loop_cap'])
    I.p.write = nc
    watch_lr(I, nc)
    S, P, IN = I.sp - 1024, I.sp - 768, I.sp - 512
    I.emu.ram[P - 0x20000000:P - 0x20000000 + sp_] = par
    bad, n = [], 0
    for seq in range(30):
        s0 = bytearray(st)
        # a start state: ref, crank, k, cap at plausible values; the rest 0 (loop_start would set them)
        struct.pack_into('<iiii', s0, 0, rnd.randint(0, 60000), rnd.randint(0, 40000), 4096, rnd.randint(20000, 80000))
        struct.pack_into('<i', s0, 40, rnd.randint(40000, 56000) * 8)
        hs = ctypes.create_string_buffer(bytes(s0), st)
        I.emu.ram[S - 0x20000000:S - 0x20000000 + st] = bytes(s0)
        for k in range(200):
            # loop_in_t (loop.h): demand_ma, e_q8, crank_q8, crank_new, vbus_mv, vbus0_mv, iq_now_ma - the layout from loop.h
            vals = dict(demand=rnd.randint(0, 20000), e=rnd.randint(0, 90000), crank=rnd.randint(0, 60000),
                        new=rnd.random() < 0.04, vbus=rnd.randint(36000, 58000), vbus0=rnd.randint(40000, 56000),
                        iq=rnd.randint(-3000, 20000))
            raw = in_bytes(vals, si)
            turn = rnd.randint(0, 90000)
            I.emu.ram[IN - 0x20000000:IN - 0x20000000 + si] = raw
            I.emu.call(I.elf.sym('loop_ms'), I.sp - 64, regs={0: S, 1: P, 2: IN, 3: turn & M32}, limit=100000)
            L.loop_ms(hs, ctypes.c_char_p(par), ctypes.c_char_p(raw), ctypes.c_int32(turn))
            n += 1
            if bytes(I.emu.ram[S - 0x20000000:S - 0x20000000 + st]) != hs.raw:
                bad.append('loop_ms: the state differs after step %d of sequence %d' % (k, seq))
                break
        if bad:
            break
    return bad, ({} if bad else {'loop_ms, loop_cap': (n, sites(elf, nc))})


IN_LAYOUT = None


def in_bytes(v, si):
    """loop_in_t as loop.h has it (read once from the header's field order)"""
    global IN_LAYOUT
    if IN_LAYOUT is None:
        h = open(os.path.join(REPO, 'loop.h')).read()
        m = re.search(r'typedef struct \{[^}]*\} loop_in_t;', h, re.S)
        body = re.sub(r'//.*', '', m.group(0))
        IN_LAYOUT = re.findall(r'(u?int(?:8|16|32))_t\s+([^;]+);', body)
    out, off = bytearray(si), 0
    keys = {'demand_ma': 'demand', 'e_q8': 'e', 'crank_q8': 'crank', 'crank_new': 'new', 'vbus_mv': 'vbus', 'vbus0_mv': 'vbus0',
            'iq_now_ma': 'iq'}
    for typ, names in IN_LAYOUT:
        w = int(re.search(r'\d+', typ).group()) // 8
        for nm in [x.strip() for x in names.split(',')]:
            off = (off + w - 1) // w * w
            if nm not in keys:
                raise SystemExit('div_paths: loop_in_t.%s: a field this tool does not know' % nm)
            struct.pack_into('<' + {1: 'B', 2: 'h', 4: 'i'}[w] if typ.startswith('int') else '<' + {1: 'B', 2: 'H', 4: 'I'}[w], out, off, int(v[keys[nm]]))
            off += w
    return bytes(out)


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    e553, e557 = argv[1], argv[2]
    base = os.path.join(os.path.expanduser('~'), '.cache', 'osf-mutate')
    bad = []
    with tempfile.TemporaryDirectory(dir=base, prefix='div_paths_') as d:
        c = os.path.join(d, 'div.c')
        open(c, 'w').write(HOST_DIV)
        L = build(d, 'div', [c])
        b1, n1 = model_check(ic.Periph, L)
        print('div_paths: 1. the divider model against C: %d cases (signed and unsigned, by 0 as the chip): %s'
              % (n1, 'all right' if not b1 else '%d WRONG, first %s  <- FAIL' % (len(b1), b1[0])))
        bad += ['the model'] if b1 else []
        bc, _ = model_check(OldPeriph, L)
        print('div_paths: 1. CONTROL: the model before L1 (unsigned always): %d wrong%s' % (len(bc), ', as it must be' if bc else '  <- FAIL: the check cannot see it'))
        bad += [] if bc else ['the control']
        for elf in (e553, e557):
            b2, n2 = lib_check(elf, L)
            print('div_paths: 1. XMCLib\'s divides on %s: %d calls against C: %s' % (os.path.basename(elf), n2,
                                                                                     'all right' if not b2 else '%d WRONG, first %s  <- FAIL' % (len(b2), b2[0])))
            bad += ['XMCLib on %s' % os.path.basename(elf)] if b2 else []
        cov = {}
        for fn, args in ((path_foc_act, (e553, d, None)), (path_corridor, (e553, d, None, '553')), (path_corridor, (e557, d, None, '557')),
                         (path_loop_ms, (e557, d, None))):
            b3, c3 = fn(*(args[:2] + (random.Random(SEED),) + args[3:]))
            cov.update(c3)
            bad += b3
            for x in b3:
                print('div_paths: 2. %s  <- FAIL' % x)
            # CONTROL: the same path on the model before L1 must differ from the host's C
            bo, _ = fn(*(args[:2] + (random.Random(SEED),) + args[3:]), old=True)
            name = list(c3)[0] if c3 else fn.__name__
            print('div_paths: 2. CONTROL: %s on the model before L1: %s' % (name, 'differs from C, as it must (%s)' % bo[0] if bo
                                                                            else 'equal to C  <- FAIL: the check cannot see it'))
            bad += [] if bo else ['the control of %s' % name]
    for k, (n, st) in cov.items():
        want = [x for f, xs in NEG_SITES.items() if f in k for x in xs]
        miss = [x for x in want if not st.get(x)]
        print('div_paths: 2. %s: %d calls, the image\'s state / result equal to the host\'s C at every one; signed divides '
              'with a negative operand, by site: %s%s' % (k, n, ', '.join('%s %d' % (x, st.get(x, 0)) for x in want),
                                                          '' if not miss else '  <- FAIL: not covered: ' + ', '.join(miss)))
        if miss:
            bad.append('%s: no negative divide at %s' % (k, ', '.join(miss)))
    print('div_paths: not run alone here (named): systick.c 1465 (manual lead), ebike_app.c 1806 (the cruise PID)')
    print('div_paths: %s' % ('ALL OK' if not bad else 'FAIL: ' + '; '.join(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
