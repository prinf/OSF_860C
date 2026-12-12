#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""rec8_cost.py - recipe 8's frame copy and loop_obs's publish, costed before the recipe is coded (the hub 2026-12-12
11:12: a 30 B frame cannot be copied as the 13-15 B frames are; state the design that pays for it with its measured
cost, recording-cards-contract.md section 10).

  1. rec_frame timed on 553's image (m0emu, zero wait states) for recipes 2, 4, 5, 7, a frame put and round the ring.
  2. snip.c compiled as the firmware is (GCC 11.3.1 -Os, cortex-m0): recipe 5's and recipe 2's copies as rec_catalogue.h
     has them (the calibration: rec_frame's own part from recipe 5, recipe 2 predicted from it against its measure),
     recipe 8's candidates (the generator's way, one block as a loop, one block unrolled, two halves), loop_publish.
  3. 553's __aeabi_idiv (XMCLib: the hardware divider) timed; the publish's 7 divides at that cost.
A ms's increment for a candidate = recipe 5's measured worst (tqrec_cost: 200) - recipe 5's copy + the candidate's.

    G=/opt/Tools/mtb-gcc-arm-eabi/11.3.1/gcc/bin
    $G/arm-none-eabi-gcc -mcpu=cortex-m0 -mthumb -mfloat-abi=soft -march=armv6s-m -Os -ffunction-sections -fdata-sections \\
        -nostdlib -Wl,-Ttext=0x10000000 -Wl,-Tdata=0x20000000 -Wl,--section-start=.bss=0x20000400 -o snip.elf snip.c
    python3 -I rec8_cost.py 553.elf snip.elf
"""
import os
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import isr_cycles as ic     # noqa: E402
import m0emu                # noqa: E402

elf553, snip_elf = sys.argv[1], sys.argv[2]
WORST5 = 200                # tqrec_cost.py's worst ms for recipe 5 (RECORDING backward, round the ring), B - A
# tqrec_t (rec_ring.h): f at 1, w 12, n 14, cap 16, cnt 28, end 32 (checked: cnt counts, w advances)
F_, W_, N_, CAP_, CNT_, END_ = 1, 12, 14, 16, 28, 32
SIZE = {2: 13, 4: 13, 5: 15, 7: 15}
SP = 0x20003F00


def frame_on_image(recipe, w_at_end):
    I = ic.Img(elf553)
    f = SIZE[recipe]
    cap = f * 100
    I.w('tqrec', F_, 1, f); I.w('tqrec', CAP_, 2, cap); I.w('tqrec', W_, 2, cap - f if w_at_end else 0)
    I.w('tqrec', N_, 2, cap if w_at_end else 0); I.w('tqrec', CNT_, 4, 0); I.w('tqrec', END_, 4, 1000)
    I.w('rec_smp', 0, 1, recipe); I.w('rec_smp', 1, 1, 1); I.w('rec_smp', 2, 1, 0)
    c = I.emu.call(I.elf.sym('rec_frame'), I.sp - 64, limit=100000)
    if I.r('tqrec', CNT_, 4) != 1 or I.r('tqrec', W_, 2) != (0 if w_at_end else f):
        raise SystemExit('rec8_cost: FAIL: recipe %d: the frame was not put (tqrec_t moved?)' % recipe)
    return c


class Nop:
    def read(self, a, n, emu): return 0
    def write(self, a, n, v, emu): pass


snip = m0emu.Elf(snip_elf)
E = m0emu.Emu(snip, Nop())


def snippet(name, regs=None):
    return E.call(snip.sym(name), SP, regs=regs or {0: snip.sym('slot')}, limit=10000)


img = {r: max(frame_on_image(r, False), frame_on_image(r, True)) for r in SIZE}
for r in SIZE:
    print('553 rec_frame, recipe %d (%d B): at most %d cycles' % (r, SIZE[r], img[r]))
c5, c2 = snippet('copy_r5'), snippet('copy_r2')
own = img[5] - c5
print('calibration: recipe 5\'s copy %d -> rec_frame\'s own part %d; recipe 2 predicted %d, measured %d'
      % (c5, own, own + c2, img[2]))
if abs(own + c2 - img[2]) > 6:
    raise SystemExit('rec8_cost: FAIL: the calibration is off by more than 6 cycles')
for n in ('copy8_gen', 'copy8_block', 'copy8_block_u', 'copy8_half_a', 'copy8_half_b'):
    c = snippet(n)
    print('recipe 8, %-14s copy %3d, rec_frame %3d, a ms\'s increment %3d (bound 200)' % (n, c, own + c, WORST5 - c5 + c))
I = ic.Img(elf553)
dv = max(I.emu.call(I.elf.sym('__aeabi_idiv'), I.sp - 64, regs={0: a, 1: b}, limit=10000)
         for a, b in ((123456, 7), (-98765, 13), (5, 9), (-2000000, 255)))
stub = snippet('__aeabi_idiv', {0: 5, 1: 3})
E.wr(snip.sym('loop_acc') + 28, 4, 6)          # n = 6: the divides run
pub = snippet('loop_publish', {0: 0})
print('553 __aeabi_idiv: %d cycles (the divider\'s latency as the emulator has it); loop_publish: %d cycles'
      ' (%d with the stub divide, 7 divides)' % (dv, pub - 7 * stub + 7 * dv, pub))
