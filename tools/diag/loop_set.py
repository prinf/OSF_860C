#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""loop_set.py - the loop image's set, written as the image takes it (for the tools that inject one: loop_cards,
loop_race, cordic_timeout, tqrec_cost --loop-due, isr1_store):

  561 (loop-reg): ISR1 stores the set in loop_isr every 16th cycle while due is 0 (iu, iv, iw: 15-bit counts, the mean
       not off; ang, lead, duty) and sets due 1; SysTick's loop_pass copies it and clears due.
  565 (M4's cure): ISR1 stores nothing of its own; loop_pass takes diag_latch (diag_isr_latch's raw readings, angle,
       lead, duty; state FULL 1, written last by ISR1) and rebuilds iu = (raw - bias) << 3, then sets it WANTED 0.

mailbox(I) tells which one an image's loop_pass reads, from loop_pass's own literal pool (the address of diag_latch in
it, or not); put_set writes a set in it, ready (due 1 / FULL 1). On the latch, iu, iv, iw must be multiples of 8 (ISR1's
are: the readings are 12 bits, shifted by 3) and the raw readings 0 ... 4095."""
import struct

LATCH_STATE, LATCH_FULL, LATCH_WANTED = 11, 1, 0         # diag.h: diag_latch_t.state, DIAG_LATCH_FULL / _WANTED
DUE = 11                                                 # loop_hook.h: loop_isr_t.due
BIAS = 6                                                 # motor.h: motor_isr.m_bias_u / _v / _w at 6, 8, 10


def mailbox(I):
    if getattr(I, 'loop_box', None):
        return I.loop_box
    a, n, _ = I.elf.syms['loop_pass']
    a &= ~1
    code = bytes(I.emu.flash[a - I.emu.FLASH0:a - I.emu.FLASH0 + n])
    latch = struct.pack('<I', I.addr('diag_latch'))
    I.loop_box = 'diag_latch' if any(code[k:k + 4] == latch for k in range(0, len(code) - 3, 2)) else 'loop_isr'
    return I.loop_box


def put_set(I, iu, iv, iw, ang, lead, duty, ready=1, box=None):
    """the set in the image's mailbox; ready 1: due 1 / FULL (the pass will take it), 0: due 0 / WANTED"""
    box = box or mailbox(I)
    if box == 'loop_isr':
        for off, n, v in ((0, 2, iu & 0xFFFF), (2, 2, iv & 0xFFFF), (4, 2, iw & 0xFFFF), (6, 2, ang), (8, 2, lead),
                          (10, 1, duty), (DUE, 1, ready)):
            I.w('loop_isr', off, n, v)
        return
    for k, v in enumerate((iu, iv, iw)):
        if v % 8:
            raise ValueError('loop_set: %d is not a multiple of 8: no 12-bit reading gives it' % v)
        raw = I.r('motor_isr', BIAS + 2 * k, 2) + v // 8
        if not 0 <= raw <= 4095:
            raise ValueError('loop_set: the reading %d is outside 12 bits' % raw)
        I.w('diag_latch', 2 * k, 2, raw)
    I.w('diag_latch', 6, 2, ang)
    I.w('diag_latch', 8, 2, lead)
    I.w('diag_latch', 10, 1, duty)
    I.w('diag_latch', LATCH_STATE, 1, LATCH_FULL if ready else LATCH_WANTED)


def ready(I, box=None):
    """the pass will take the set in place (due 1 / FULL)"""
    box = box or mailbox(I)
    I.w(box, DUE if box == 'loop_isr' else LATCH_STATE, 1, 1)


def take(I, box=None):
    """the set taken (due 0 / WANTED): ISR1 may store its next one"""
    box = box or mailbox(I)
    I.w(box, DUE if box == 'loop_isr' else LATCH_STATE, 1, 0)
