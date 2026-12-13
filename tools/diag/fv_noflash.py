#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fv_noflash.py - M46 (hub ruling (1)+S, safety review C1): build 457 writes NO flash. Proof from the image itself:
  1. none of the flash writers is linked: XMC_FLASH_*, diag_flash_page, diag_save_run, diag_save_start and the
     Save's page / slot pickers (the symbol table);
  2. no instruction of the image reaches the ROM's flash routines or the flash controller. On the XMC1400 a page is
     written or erased only through the ROM function table (0x100 _NvmErase, 0x104 _NvmProgVerify, 0x110
     _NvmEraseSector, 0x114 _NvmProgVerifyBlock) or the NVM registers (0x40050000 ...). Every literal-pool word of
     every function is checked: a load from one of the four ROM slots (the pointer a call goes through; the address
     taken from a literal or built by movs / lsls / adds), or a store to NVMPROG (NVM base + 4: a literal base plus
     the offset). Building 0x100 alone is not a finding (CCU init does it), nor NVM_CONFIG1 (the wait states);
  3. the control: the same scan on a base image (441) must find them (in XMC_FLASH_* / diag_flash_page), on BOTH
     paths - an address taken from a literal-pool word and one built by movs / lsls / adds - or the scan proves nothing.
The one store to NVMPROG the image may hold (2026-12-10, image review of 489 F3: before then the scan read a literal
word as one half-word and was blind on the literal path, and its sentence "no store to NVMPROG" was false):
XMC_FLASH_ClearStatus's NVMPROG |= 0x3000 (RSTVERR | RSTECC, the two error-reset bits; the action field not written),
called only from the boot's read-only scan (diag_boot, diag_flash_read_begin). It is accepted by name, by its value
(an OR of the loaded register with a constant inside 0x3000) and by its callers, and printed as such; any other store
to NVMPROG, the same function with another constant or another caller, is a finding.
usage: fv_noflash.py IMAGE.elf --control BASE.elf          exit 1 on any finding in IMAGE or a blind control
       fv_noflash.py --repo REPO [--variant V]   (make test): the newest 457 (or V: 497 is reg-rel-fv-m44) and 441 elfs in the build folder, as isr_equal finds
                                    them; a missing elf, or one older than the sources, fails
"""
import glob, os, re, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import osftools                         # noqa: E402

OBJDUMP = 'arm-none-eabi-objdump'
NM = 'arm-none-eabi-nm'
ROM_FLASH = {0x100: '_NvmErase', 0x104: '_NvmProgVerify', 0x110: '_NvmEraseSector', 0x114: '_NvmProgVerifyBlock'}
NVM_LO, NVM_HI = 0x40050000, 0x40050100
WRITERS = re.compile(r'^(XMC_FLASH_ErasePage|XMC_FLASH_ProgramVerifyPage|XMC_FLASH_\w*Program\w*|XMC_FLASH_\w*Erase\w*|'
                     r'diag_flash_page|diag_save_run|diag_save_start|diag_save_poll|diag_save_next|diag_page_pick|'
                     r'diag_sum_pick|diag_kpick)$')     # (the boot's read-only scan, diag_save_scan / diag_slot_check, may stay)
NVMPROG = NVM_LO + 0x04                               # XMC1400 NVM->NVMPROG: the register a page operation is started by
CLEAR_FN, CLEAR_BITS = 'XMC_FLASH_ClearStatus', 0x3000   # RSTVERR | RSTECC: the error-reset bits (F3: expected by name)
CLEAR_CALLERS = {'diag_boot', 'diag_flash_read_begin'}  # the boot's read-only scan


def tool(name, elf):
    for pre in ('', '/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin/'):
        try:
            return subprocess.check_output([pre + name] + (['-d', '-z', elf] if name == OBJDUMP else [elf]),
                                            stderr=subprocess.DEVNULL).decode()
        except (OSError, subprocess.CalledProcessError):
            continue
    raise SystemExit('fv_noflash: %s not found' % name)


def scan(elf):
    linked = sorted(set(l.split()[-1] for l in tool(NM, elf).splitlines()
                        if len(l.split()) >= 3 and WRITERS.match(l.split()[-1])))
    rows = []
    for line in tool(OBJDUMP, elf).splitlines():
        m = re.match(r'^([0-9a-f]+) <(.+)>:$', line)
        if m:
            rows.append(('fn', m.group(2)))
            continue
        m = re.match(r'^\s*([0-9a-f]+):\s+((?:[0-9a-f]{4} ?){1,2})\s+(\S+)\s*(.*)$', line)
        if m:
            rows.append((int(m.group(1), 16), m.group(2).split(), m.group(3), m.group(4)))
    words = {}                                  # every halfword's value by address: the literal pools
    for r in rows:
        if r[0] != 'fn':
            a = r[0]
            for h in r[1]:
                v = int(h, 16)
                if len(h) == 8:                 # a literal-pool word (objdump prints it as one 8-digit token): two halves
                    words[a], words[a + 2] = v & 0xFFFF, v >> 16
                    a += 4
                else:
                    words[a] = v
                    a += 2
    def lit(addr):
        if addr in words and addr + 2 in words:
            return words[addr] | (words[addr + 2] << 16)
        return None
    finds, fn, regs = [], '?', {}
    src = {}                                    # the register's value came from: 'literal' or 'built'
    loaded = {}                                 # a register loaded from NVMPROG (its address)
    ored = {}                                   # a register = (loaded NVMPROG) | constant: the constant
    expected, callers = [], {}
    for r in rows:
        if r[0] == 'fn':
            fn, regs, src, loaded, ored = r[1], {}, {}, {}, {}
            continue
        at, _, op, args = r
        args = re.split(r'\s[;@]\s', ' ' + args + ' ')[0].strip()   # the comment: ';' or '@' by the objdump's version
        a = [x.strip() for x in re.split(r',(?![^\[]*\])', args)]
        if op in ('bl', 'blx'):
            mt = re.search(r'<([^>+]+)>', args)
            if mt:
                callers.setdefault(mt.group(1), set()).add(fn)
        if op in ('movs', 'mov') and len(a) == 2 and a[1].startswith('#'):
            regs[a[0]] = int(a[1][1:], 0); src[a[0]] = 'built'; ored.pop(a[0], None)
        elif op == 'lsls' and len(a) == 3 and a[1] in regs and a[2].startswith('#'):
            regs[a[0]] = (regs[a[1]] << int(a[2][1:], 0)) & 0xFFFFFFFF; src[a[0]] = src.get(a[1], 'built')
            ored.pop(a[0], None)
        elif op == 'adds' and len(a) == 2 and a[0] in regs and a[1].startswith('#'):
            regs[a[0]] = (regs[a[0]] + int(a[1][1:], 0)) & 0xFFFFFFFF
        elif op == 'orrs' and len(a) == 2 and ((a[0] in regs and a[1] in loaded) or (a[1] in regs and a[0] in loaded)):
            k = regs[a[0]] if a[0] in regs else regs[a[1]]
            regs.pop(a[0], None); loaded.pop(a[0], None)
            ored[a[0]] = k
        elif op == 'ldr' and len(a) == 2 and a[1].startswith('[pc'):
            mm = re.match(r'\[pc, #(\d+)\]', a[1])
            v = lit(((at + 4) & ~3) + int(mm.group(1))) if mm else None
            ored.pop(a[0], None); loaded.pop(a[0], None)
            if v is None:
                regs.pop(a[0], None)
            else:
                regs[a[0]] = v; src[a[0]] = 'literal'
        elif op.startswith('ldr') or op.startswith('str'):
            mm = re.match(r'\[(r\d+)(?:, #(\d+))?\]', a[1]) if len(a) == 2 else None
            ea = None
            if mm and mm.group(1) in regs:
                ea = (regs[mm.group(1)] + int(mm.group(2) or 0)) & 0xFFFFFFFF
                how = 'the address from a %s' % ('literal-pool word' if src.get(mm.group(1)) == 'literal'
                                                 else 'movs / lsls / adds')
                if op.startswith('ldr') and ea in ROM_FLASH:
                    finds.append((fn, '%08x' % at, 'load of the ROM slot 0x%x %s (%s)' % (ea, ROM_FLASH[ea], how)))
                if op.startswith('str') and ea == NVMPROG:
                    k = ored.get(a[0])
                    if fn == CLEAR_FN and k is not None and not (k & ~CLEAR_BITS):
                        expected.append((fn, '%08x' % at, 'NVMPROG |= 0x%x (the error-reset bits; %s)' % (k, how)))
                    else:
                        finds.append((fn, '%08x' % at, 'store to NVMPROG 0x%08x%s (%s)'
                                      % (ea, '' if k is None else ' (|= 0x%x)' % k, how)))
            if op.startswith('ldr') and a:
                regs.pop(a[0], None); ored.pop(a[0], None); loaded.pop(a[0], None)
                if ea == NVMPROG:
                    loaded[a[0]] = ea
        elif a and re.match(r'r\d+$', a[0]):
            regs.pop(a[0], None); ored.pop(a[0], None); loaded.pop(a[0], None)
        if op in ('bl', 'blx'):
            regs, ored, loaded = {}, {}, {}
    if expected:
        cs = callers.get(CLEAR_FN, set())
        if not cs or not cs <= CLEAR_CALLERS:
            finds += [(fn_, at_, '%s - but %s is called from %s, not only from %s' % (w, CLEAR_FN, ', '.join(sorted(cs)) or
                       'nowhere', ' / '.join(sorted(CLEAR_CALLERS)))) for fn_, at_, w in expected]
            expected = []
        else:
            expected = [(fn_, at_, '%s; called only from %s' % (w, ', '.join(sorted(cs)))) for fn_, at_, w in expected]
    return linked, sorted(set(finds)), sorted(set(expected))


SOURCES = ['diag.c', 'diag_store.c', 'systick.c', 'motor.c', 'foc_fv.c', 'ebike_app.c', 'Makefile']


def from_repo(repo, variant='reg-rel-fv-m43'):
    rel = os.path.join(os.environ.get('OSF_REL') or os.path.join(repo, 'build', 'tsdz8_for_GPIO_TEST', 'Release'))
    src_t = max(os.path.getmtime(os.path.join(repo, s)) for s in SOURCES)
    out = []
    for name in (variant, 'reg-rel-l2-409-m43'):
        f = [e for e in [osftools.newest_elf(name, rel)] if e]     # CUT-1: a closed id is ARCHIVED (md5 checked)
        if not f:
            raise SystemExit('fv_noflash: FAIL: no %s elf (build it first)' % name)
        if not osftools.is_archived(f[-1]) and os.path.getmtime(f[-1]) < src_t:
            raise SystemExit('fv_noflash: FAIL: %s is older than the sources (build it again)' % os.path.basename(f[-1]))
        out.append(f[-1])
    return out


def main():
    if len(sys.argv) in (3, 5) and sys.argv[1] == '--repo':          # [--variant V]: 497 is reg-rel-fv-m44
        img, ctl = from_repo(os.path.abspath(sys.argv[2]), sys.argv[4] if len(sys.argv) == 5 and sys.argv[3] == '--variant'
                             else 'reg-rel-fv-m43')
        sys.argv = [sys.argv[0], img, '--control', ctl]
    if len(sys.argv) != 4 or sys.argv[2] != '--control':
        print(__doc__)
        return 2
    img, ctl = sys.argv[1], sys.argv[3]
    bad = 0
    l_ctl, f_ctl, e_ctl = scan(ctl)
    print('control %s: writers linked: %s' % (ctl.split('/')[-1], ', '.join(l_ctl) or 'none'))
    for f in f_ctl:
        print('  control finds %s @%s: %s' % f)
    for f in e_ctl:
        print('  control: expected %s @%s: %s' % f)
    paths = {p for p in ('literal-pool word', 'movs / lsls / adds') if any(p in w for _, _, w in f_ctl)}
    if not l_ctl or len(paths) != 2:
        print('FAIL: the control finds %s - the scan is blind on %s' % ('nothing' if not f_ctl else 'too little',
              'both paths' if not paths else 'the %s path' % ({'literal-pool word', 'movs / lsls / adds'} - paths).pop()))
        bad = 1
    l_img, f_img, e_img = scan(img)
    print('image %s: writers linked: %s' % (img.split('/')[-1], ', '.join(l_img) or 'none'))
    for f in f_img:
        print('  FINDS %s @%s: %s' % f)
    for f in e_img:
        print('  expected %s @%s: %s' % f)
    if l_img or f_img:
        bad = 1
    print('fv_noflash: %s' % ('FAIL' if bad else 'OK: no flash writer linked, no reach to the ROM flash routines, no store to '
                              'NVMPROG but %s\'s error-reset bits at boot (%d)' % (CLEAR_FN, len(e_img))))
    return bad


if __name__ == '__main__':
    sys.exit(main())
