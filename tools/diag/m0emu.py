#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""m0emu.py - a small Cortex-M0 (ARMv6-M Thumb) interpreter with the M0's cycle table, for timing the two PWM interrupt
handlers of a firmware image (M42, research/foc/l2-isr-budget-2026-12-09.md). Standard library only.

Cycle table (Cortex-M0 TRM r0p0, table 3-1; zero wait states: the handlers run from RAM): data processing 1, a write
to the PC by MOV / ADD 3; every load / store 2; LDM / STM / PUSH 1 + N; POP 1 + N, 4 + N with the PC; B<cond> 3 taken,
1 not; B 3; BL 4; BX / BLX 3; MULS 1 (the XMC1000's single-cycle multiplier). Exception entry and exit are not in the
count (16 cycles each on the M0, added by the caller). Code that runs from flash (a call through a veneer) is counted
the same, without the flash's wait states, and the count of such instructions is kept apart (flash_instr).

Peripherals: every access outside flash and RAM goes to the Periph object the caller passes (read(addr, size, emu),
write(addr, size, value, emu)).
"""
import struct


class Elf:
    """ELF32 little-endian: PT_LOAD segments (at their run address, p_vaddr) and the symbol table"""
    def __init__(self, path):
        b = open(path, 'rb').read()
        self.b = b
        assert b[:4] == b'\x7fELF' and b[4] == 1 and b[5] == 1
        (e_type, e_mach, e_ver, e_entry, e_phoff, e_shoff, e_flags, e_ehsize, e_phentsize, e_phnum, e_shentsize,
         e_shnum, e_shstrndx) = struct.unpack_from('<HHIIIIIHHHHHH', b, 16)
        self.segs = []
        for i in range(e_phnum):
            p_type, p_off, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align = struct.unpack_from(
                '<IIIIIIII', b, e_phoff + i * e_phentsize)
            if p_type == 1:
                self.segs.append((p_vaddr, p_paddr, b[p_off:p_off + p_filesz], p_memsz))
        secs = []
        for i in range(e_shnum):
            secs.append(struct.unpack_from('<IIIIIIIIII', b, e_shoff + i * e_shentsize))
        shstr = secs[e_shstrndx]
        def sname(off):
            s = shstr[4] + off
            return b[s:b.index(b'\0', s)].decode()
        self.sections = {}
        for s in secs:
            self.sections[sname(s[0])] = s
        self.syms = {}          # name -> (value, size, type)
        self.objs = []          # (value, size, name) of every object symbol
        st = self.sections.get('.symtab')
        if st:
            strtab = secs[st[6]]
            for k in range(st[5] // 16):
                st_name, st_value, st_size, st_info, st_other, st_shndx = struct.unpack_from('<IIIBBH', b, st[4] + k * 16)
                n0 = strtab[4] + st_name
                name = b[n0:b.index(b'\0', n0)].decode()
                if not name:
                    continue
                typ = st_info & 15
                if name not in self.syms or typ in (1, 2):
                    self.syms[name] = (st_value, st_size, typ)
                if typ == 1 and st_size:
                    self.objs.append((st_value, st_size, name))

    def sym(self, name):
        return self.syms[name][0]


class Halt(Exception):
    pass


class Emu:
    FLASH0, FLASHSZ = 0x10000000, 0x40000
    RAM0, RAMSZ = 0x20000000, 0x4000
    EXC_RETURN = 0xFFFFFFF9

    def __init__(self, elf, periph):
        self.elf = elf
        self.periph = periph
        self.flash = bytearray(b'\xff' * self.FLASHSZ)
        self.ram = bytearray(self.RAMSZ)
        for vaddr, paddr, data, memsz in elf.segs:
            for base, mem, size in ((self.FLASH0, self.flash, self.FLASHSZ), (self.RAM0, self.ram, self.RAMSZ)):
                if base <= vaddr < base + size:
                    o = vaddr - base
                    mem[o:o + len(data)] = data
                    if memsz > len(data):
                        mem[o + len(data):o + memsz] = bytes(memsz - len(data))
            if paddr != vaddr and self.FLASH0 <= paddr < self.FLASH0 + self.FLASHSZ:      # the load image in flash too
                o = paddr - self.FLASH0
                self.flash[o:o + len(data)] = data
        self.r = [0] * 16
        self.n = self.z = self.c = self.v = 0
        self.cycles = 0
        self.instr = 0
        self.flash_instr = 0
        self.trace = None
        self.sysreg = {}            # M43: MRS's special registers by SYSm (5 IPSR, 8 MSP, 9 PSP); 0 if absent
        self.primask = 0            # M43: CPSID / CPSIE (recorded only; MRS does not read it)
        self.primask_msr = False    # L1 (opt-in, loop_cordic_race.py): MRS / MSR of PRIMASK (SYSm 16) read and set it

    # ---- memory ----
    def _mem(self, a):
        if self.RAM0 <= a < self.RAM0 + self.RAMSZ:
            return self.ram, a - self.RAM0
        if self.FLASH0 <= a < self.FLASH0 + self.FLASHSZ:
            return self.flash, a - self.FLASH0
        if a < 0x10000:                     # the boot ROM's alias of the vector table etc.: not used by the handlers
            return None, None
        return None, None

    def rd(self, a, n):
        a &= 0xFFFFFFFF
        if a % n:
            raise Halt('unaligned %d-byte read at %08x, pc %08x' % (n, a, self.r[15]))
        m, o = self._mem(a)
        if m is None:
            return self.periph.read(a, n, self) & ((1 << (8 * n)) - 1)
        return int.from_bytes(m[o:o + n], 'little')

    def wr(self, a, n, v):
        a &= 0xFFFFFFFF
        if a % n:
            raise Halt('unaligned %d-byte write at %08x, pc %08x' % (n, a, self.r[15]))
        v &= (1 << (8 * n)) - 1
        m, o = self._mem(a)
        if m is None:
            self.periph.write(a, n, v, self)
            return
        if m is self.flash:
            raise Halt('write to flash at %08x, pc %08x' % (a, self.r[15]))
        m[o:o + n] = v.to_bytes(n, 'little')

    # ---- flags ----
    def nz(self, x):
        x &= 0xFFFFFFFF
        self.n = x >> 31
        self.z = int(x == 0)
        return x

    def add_c(self, a, b, carry):
        s = (a & 0xFFFFFFFF) + (b & 0xFFFFFFFF) + carry
        r = s & 0xFFFFFFFF
        self.c = int(s > 0xFFFFFFFF)
        self.v = int(((a ^ r) & (b ^ r)) >> 31 & 1)
        return self.nz(r)

    def cond(self, cc):
        n, z, c, v = self.n, self.z, self.c, self.v
        return [z, not z, c, not c, n, not n, v, not v, c and not z, (not c) or z, n == v, n != v,
                (not z) and n == v, z or n != v, True][cc]

    # ---- run ----
    def call(self, addr, sp, regs=None, limit=200000):
        """run the function at addr (an interrupt handler: LR = EXC_RETURN) until it returns; returns cycles"""
        self.r = [0] * 16
        if regs:
            for k, v in regs.items():
                self.r[k] = v
        self.r[13] = sp
        self.r[14] = self.EXC_RETURN
        self.r[15] = addr & ~1
        c0, i0 = self.cycles, self.instr
        while True:
            if (self.r[15] | 1) == self.EXC_RETURN or self.r[15] == (self.EXC_RETURN & ~1):
                break
            self.step()
            if self.instr - i0 > limit:
                raise Halt('no return after %d instructions' % limit)
        return self.cycles - c0

    def step(self):
        pc = self.r[15]
        if self.FLASH0 <= pc < self.FLASH0 + self.FLASHSZ:
            self.flash_instr += 1
        h = self.rd(pc, 2)
        if self.trace is not None:
            self.trace.append(pc)
        self.instr += 1
        r = self.r
        nxt = pc + 2
        cyc = 1
        top5 = h >> 11
        if (h >> 13) == 0b111 and top5 != 0b11100:          # 32-bit
            h2 = self.rd(pc + 2, 2)
            nxt = pc + 4
            if top5 == 0b11110 and (h2 >> 14) == 0b11 and (h2 >> 12) & 1:        # BL
                s = (h >> 10) & 1
                j1, j2 = (h2 >> 13) & 1, (h2 >> 11) & 1
                i1, i2 = 1 - (j1 ^ s), 1 - (j2 ^ s)
                imm = (s << 24) | (i1 << 23) | (i2 << 22) | ((h & 0x3FF) << 12) | ((h2 & 0x7FF) << 1)
                if s:
                    imm -= 1 << 25
                r[14] = (nxt | 1) & 0xFFFFFFFF
                nxt = (nxt + imm) & 0xFFFFFFFF
                cyc = 4
            elif h in (0xF3BF,) and (h2 >> 8) == 0x8F:      # DSB / DMB / ISB
                cyc = 4
            elif (h & 0xFFE0) == 0xF3E0 or (h & 0xFFE0) == 0xF380:              # MRS / MSR
                sysm = h2 & 0xFF
                if (h & 0xFFE0) == 0xF3E0:
                    if self.primask_msr and sysm == 16:
                        r[(h2 >> 8) & 15] = self.primask
                    else:
                        r[(h2 >> 8) & 15] = self.sysreg.get(sysm, 0) & 0xFFFFFFFF      # as before M43 (0) unless a test sets it
                elif self.primask_msr and sysm == 16:
                    self.primask = r[h & 15] & 1
                cyc = 4
            else:
                raise Halt('32-bit instruction %04x %04x at %08x' % (h, h2, pc))
        elif (h >> 13) == 0:                                # shift imm, add / sub
            op = (h >> 11) & 3
            rd, rm = h & 7, (h >> 3) & 7
            if op == 3:
                rn = (h >> 3) & 7
                b = ((h >> 6) & 7) if (h >> 10) & 1 else r[(h >> 6) & 7]
                if (h >> 9) & 1:
                    r[rd] = self.add_c(r[rn], (~b) & 0xFFFFFFFF, 1)
                else:
                    r[rd] = self.add_c(r[rn], b, 0)
            else:
                imm = (h >> 6) & 31
                x = r[rm]
                if op == 0:
                    if imm:
                        self.c = (x >> (32 - imm)) & 1
                        x = (x << imm) & 0xFFFFFFFF
                elif op == 1:
                    imm = imm or 32
                    self.c = (x >> (imm - 1)) & 1
                    x = x >> imm if imm < 32 else 0
                else:
                    imm = imm or 32
                    sx = x - (1 << 32) if x >> 31 else x
                    self.c = (sx >> (imm - 1)) & 1
                    x = (sx >> min(imm, 31)) & 0xFFFFFFFF
                r[rd] = self.nz(x)
        elif (h >> 13) == 1:                                # mov / cmp / add / sub imm8
            op = (h >> 11) & 3
            rd = (h >> 8) & 7
            imm = h & 0xFF
            if op == 0:
                r[rd] = self.nz(imm)
            elif op == 1:
                self.add_c(r[rd], (~imm) & 0xFFFFFFFF, 1)
            elif op == 2:
                r[rd] = self.add_c(r[rd], imm, 0)
            else:
                r[rd] = self.add_c(r[rd], (~imm) & 0xFFFFFFFF, 1)
        elif (h >> 10) == 0b010000:                         # data processing
            op = (h >> 6) & 15
            rd, rm = h & 7, (h >> 3) & 7
            a, b = r[rd], r[rm]
            if op == 0:
                r[rd] = self.nz(a & b)
            elif op == 1:
                r[rd] = self.nz(a ^ b)
            elif op in (2, 3, 4, 7):
                s = b & 0xFF
                x = a
                if s:
                    if op == 2:
                        self.c = (x >> (32 - s)) & 1 if s <= 32 else 0
                        x = (x << s) & 0xFFFFFFFF if s < 32 else 0
                    elif op == 3:
                        self.c = (x >> (s - 1)) & 1 if s <= 32 else 0
                        x = x >> s if s < 32 else 0
                    elif op == 4:
                        sx = x - (1 << 32) if x >> 31 else x
                        self.c = (sx >> min(s - 1, 31)) & 1
                        x = (sx >> min(s, 31)) & 0xFFFFFFFF
                    else:
                        s5 = s & 31
                        x = ((x >> s5) | (x << (32 - s5))) & 0xFFFFFFFF if s5 else x
                        self.c = x >> 31
                r[rd] = self.nz(x)
            elif op == 5:
                r[rd] = self.add_c(a, b, self.c)
            elif op == 6:
                r[rd] = self.add_c(a, (~b) & 0xFFFFFFFF, self.c)
            elif op == 8:
                self.nz(a & b)
            elif op == 9:
                r[rd] = self.add_c(0, (~b) & 0xFFFFFFFF, 1)
            elif op == 10:
                self.add_c(a, (~b) & 0xFFFFFFFF, 1)
            elif op == 11:
                self.add_c(a, b, 0)
            elif op == 12:
                r[rd] = self.nz(a | b)
            elif op == 13:
                r[rd] = self.nz((a * b) & 0xFFFFFFFF)
            elif op == 14:
                r[rd] = self.nz(a & ~b)
            else:
                r[rd] = self.nz(~b)
        elif (h >> 10) == 0b010001:                         # hi-register ops, BX / BLX
            op = (h >> 8) & 3
            rd = (h & 7) | ((h >> 4) & 8)
            rm = (h >> 3) & 15
            vm = (pc + 4) if rm == 15 else r[rm]
            if op == 3:
                if (h >> 7) & 1:
                    r[14] = (nxt | 1) & 0xFFFFFFFF
                nxt = vm & ~1
                cyc = 3
            else:
                vd = (pc + 4) if rd == 15 else r[rd]
                if op == 1:
                    self.add_c(vd, (~vm) & 0xFFFFFFFF, 1)
                else:
                    x = ((vd + vm) if op == 0 else vm) & 0xFFFFFFFF
                    if rd == 15:
                        nxt = x & ~1
                        cyc = 3
                    else:
                        r[rd] = x
        elif (h >> 11) == 0b01001:                          # LDR literal
            r[(h >> 8) & 7] = self.rd(((pc + 4) & ~3) + (h & 0xFF) * 4, 4)
            cyc = 2
        elif (h >> 12) == 0b0101:                           # load / store, register offset
            op = (h >> 9) & 7
            rt, rn, rm = h & 7, (h >> 3) & 7, (h >> 6) & 7
            a = (r[rn] + r[rm]) & 0xFFFFFFFF
            if op == 0:
                self.wr(a, 4, r[rt])
            elif op == 1:
                self.wr(a, 2, r[rt])
            elif op == 2:
                self.wr(a, 1, r[rt])
            elif op == 3:
                x = self.rd(a, 1)
                r[rt] = (x - 256 if x & 0x80 else x) & 0xFFFFFFFF
            elif op == 4:
                r[rt] = self.rd(a, 4)
            elif op == 5:
                r[rt] = self.rd(a, 2)
            elif op == 6:
                r[rt] = self.rd(a, 1)
            else:
                x = self.rd(a, 2)
                r[rt] = (x - 65536 if x & 0x8000 else x) & 0xFFFFFFFF
            cyc = 2
        elif (h >> 13) == 0b011 or (h >> 12) == 0b1000:     # load / store, immediate offset
            rt, rn, imm = h & 7, (h >> 3) & 7, (h >> 6) & 31
            ld = (h >> 11) & 1
            if (h >> 13) == 0b011:
                n = 1 if (h >> 12) & 1 else 4
            else:
                n = 2
            a = (r[rn] + imm * n) & 0xFFFFFFFF
            if ld:
                r[rt] = self.rd(a, n)
            else:
                self.wr(a, n, r[rt])
            cyc = 2
        elif (h >> 12) == 0b1001:                           # SP-relative load / store
            rt = (h >> 8) & 7
            a = (r[13] + (h & 0xFF) * 4) & 0xFFFFFFFF
            if (h >> 11) & 1:
                r[rt] = self.rd(a, 4)
            else:
                self.wr(a, 4, r[rt])
            cyc = 2
        elif (h >> 12) == 0b1010:                           # ADR / ADD rd, SP, imm
            rd = (h >> 8) & 7
            r[rd] = ((r[13] if (h >> 11) & 1 else ((pc + 4) & ~3)) + (h & 0xFF) * 4) & 0xFFFFFFFF
        elif (h >> 12) == 0b1011:                           # misc
            if (h >> 8) == 0b10110000:
                imm = (h & 0x7F) * 4
                r[13] = (r[13] - imm if (h >> 7) & 1 else r[13] + imm) & 0xFFFFFFFF
            elif (h >> 8) == 0b10110010:
                op = (h >> 6) & 3
                x = r[(h >> 3) & 7]
                if op == 0:
                    x &= 0xFFFF; x = (x - 65536 if x & 0x8000 else x) & 0xFFFFFFFF
                elif op == 1:
                    x &= 0xFF; x = (x - 256 if x & 0x80 else x) & 0xFFFFFFFF
                elif op == 2:
                    x &= 0xFFFF
                else:
                    x &= 0xFF
                r[h & 7] = x
            elif (h >> 9) == 0b1011010:                     # PUSH
                regs = [i for i in range(8) if (h >> i) & 1] + ([14] if (h >> 8) & 1 else [])
                a = r[13] - 4 * len(regs)
                r[13] = a & 0xFFFFFFFF
                for i in regs:
                    self.wr(a, 4, r[i]); a += 4
                cyc = 1 + len(regs)
            elif (h >> 9) == 0b1011110:                     # POP
                regs = [i for i in range(8) if (h >> i) & 1]
                a = r[13]
                for i in regs:
                    r[i] = self.rd(a, 4); a += 4
                cyc = 1 + len(regs)
                if (h >> 8) & 1:
                    nxt = self.rd(a, 4) & ~1
                    a += 4
                    cyc += 4
                r[13] = a & 0xFFFFFFFF
            elif (h >> 6) == 0b1011101000 or (h >> 6) == 0b1011101001 or (h >> 6) == 0b1011101011:
                op = (h >> 6) & 3
                x = r[(h >> 3) & 7]
                if op == 0:
                    x = int.from_bytes(x.to_bytes(4, 'little'), 'big')
                elif op == 1:
                    x = ((x & 0x00FF00FF) << 8 | (x >> 8) & 0x00FF00FF) & 0xFFFFFFFF
                else:
                    x = ((x & 0xFF) << 8) | ((x >> 8) & 0xFF)
                    x = (x - 65536 if x & 0x8000 else x) & 0xFFFFFFFF
                r[h & 7] = x
            elif (h & 0xFFEF) == 0xB662 or (h >> 8) == 0b10111111:      # CPS, hints
                if (h & 0xFFEF) == 0xB662:
                    self.primask = (h >> 4) & 1
            else:
                raise Halt('instruction %04x at %08x' % (h, pc))
        elif (h >> 12) == 0b1100:                           # STM / LDM
            rn = (h >> 8) & 7
            regs = [i for i in range(8) if (h >> i) & 1]
            a = r[rn]
            if (h >> 11) & 1:
                for i in regs:
                    r[i] = self.rd(a, 4); a += 4
                if rn not in regs:
                    r[rn] = a & 0xFFFFFFFF
            else:
                for i in regs:
                    self.wr(a, 4, r[i]); a += 4
                r[rn] = a & 0xFFFFFFFF
            cyc = 1 + len(regs)
        elif (h >> 12) == 0b1101:                           # B<cond>, UDF, SVC
            cc = (h >> 8) & 15
            if cc >= 14:
                raise Halt('UDF / SVC %04x at %08x' % (h, pc))
            if self.cond(cc):
                off = h & 0xFF
                if off & 0x80:
                    off -= 256
                nxt = (pc + 4 + off * 2) & 0xFFFFFFFF
                cyc = 3
        elif (h >> 11) == 0b11100:                          # B
            off = h & 0x7FF
            if off & 0x400:
                off -= 0x800
            nxt = (pc + 4 + off * 2) & 0xFFFFFFFF
            cyc = 3
        else:
            raise Halt('instruction %04x at %08x' % (h, pc))
        r[15] = nxt
        self.cycles += cyc
