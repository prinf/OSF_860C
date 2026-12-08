# SPDX-License-Identifier: GPL-3.0-only
"""shiftproof.py OLD.hex NEW.hex SYMBOL DELTA
Proves NEW equals OLD except: SYMBOL (a const string) grew by DELTA bytes, everything in flash after it moved up by DELTA,
and every 32-bit word that differs is a pointer into the moved region, raised by exactly DELTA. RAM symbols unchanged."""
import sys, subprocess
import os
T = os.environ.get('NM', 'arm-none-eabi-nm')     # the toolchain's nm: on PATH, or give its path in NM

def hexload(p):
    mem, base = {}, 0
    for line in open(p):
        line = line.strip()
        if not line.startswith(':'): continue
        b = bytes.fromhex(line[1:]); n, addr, typ = b[0], (b[1] << 8) | b[2], b[3]
        if typ == 0:
            for i in range(n): mem[base + addr + i] = b[4 + i]
        elif typ == 4: base = ((b[4] << 8) | b[5]) << 16
        elif typ == 2: base = ((b[4] << 8) | b[5]) << 4
    return mem

def syms(elf):
    out = {}
    for l in subprocess.run([T, '-S', elf], capture_output=True, text=True).stdout.splitlines():
        f = l.split()
        if len(f) == 4: out[(f[3], f[2].lower() in 'tTrRdDbB' and f[2])] = (int(f[0], 16), int(f[1], 16))
    return out

old, new, sym, d = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
so, sn = syms(old[:-4] + '.elf'), syms(new[:-4] + '.elf')
ka = [k for k in so if k[0] == sym]; assert len(ka) == 1, ka
s_addr, s_size = so[ka[0]]
s_end = s_addr + s_size                      # old end of the grown object: from here on, flash moved by d
mo, mn = hexload(old), hexload(new)
flash_hi = max(mo)
bad = 0
assert set(so) == set(sn), set(so) ^ set(sn)
for k, (a, z) in so.items():
    a2, z2 = sn[k]
    want_a = a + d if (s_end <= a <= flash_hi) else a
    want_z = z + d if k == ka[0] else z
    if (a2, z2) != (want_a, want_z):
        bad += 1; print('symbol', k[0], hex(a), z, '->', hex(a2), z2)
moved = lambda v: s_end <= v <= flash_hi + 1
def nmap(a): return a + d if a >= s_end else a          # an old flash address -> its new address
diff_words, ptr_words = 0, 0
assert len(mn) == len(mo) + d, (len(mo), len(mn))
for a in sorted(mo):
    if s_addr <= a < s_end: continue                    # inside the string: compared as text below
    if mo[a] == mn.get(nmap(a)): continue
    w = a & ~3
    if all((w + i) in mo for i in range(4)) and not (s_addr <= w < s_end):
        vo = int.from_bytes(bytes(mo[w + i] for i in range(4)), 'little')
        vn = int.from_bytes(bytes(mn[nmap(w) + i] for i in range(4)), 'little')
        if moved(vo & ~1) and vn == vo + d: continue
    bad += 1
    if bad < 10: print('byte', hex(a), hex(mo[a]), '->', hex(mn.get(nmap(a), -1)))
# count pointer words once
seen = set()
for a in sorted(mo):
    w = a & ~3
    if w in seen or (s_addr <= w < s_end) or not all((w + i) in mo for i in range(4)): continue
    seen.add(w)
    vo = int.from_bytes(bytes(mo[w + i] for i in range(4)), 'little')
    vn = int.from_bytes(bytes(mn.get(nmap(w) + i, 0) for i in range(4)), 'little')
    if vo != vn: diff_words += 1
so_txt = bytes(mo[a] for a in range(s_addr, s_end)).split(b'\0')[0].decode()
sn_txt = bytes(mn[a] for a in range(s_addr, s_end + d)).split(b'\0')[0].decode()
print('string old:', so_txt); print('string new:', sn_txt)
print('%d bytes -> %d; %d symbols checked; %d words differ, all pointers into the moved region raised by %d; %d other differences'
      % (len(mo), len(mn), len(so), diff_words, d, bad))
sys.exit(1 if bad else 0)
