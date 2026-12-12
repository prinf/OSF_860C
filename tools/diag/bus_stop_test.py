#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bus_stop_test.py - S, the bus stop (bus_rec.h; the hub's rulings of 2026-12-11 22:26-22:52; ebike-docs
research/overvoltage-design-2026-12-11.md 6e) on the built image, on m0emu, against the rule worked out HERE a second time.

  take      diag_bus_stop_take(f): the line 0 -> min(f + 18, 669); once taken it never moves (a second enable, any f)
  stop      diag_bus_stop_ms over line {0, 600, 669} x drive {off, on} x target {0, 1, 255} x brake {off, on} x reading {line - 1, line,
            line + 1, 1023}: the drive stopped (ui8_motor_enabled 0, the three PWM slices written: motor_disable_pwm) exactly
            when the line is taken, the drive on, the target 0 or the brake on, and the reading OVER the line; otherwise nothing written at all
  armed     (B2) an enable disarms; the drive on with a target over 0 arms; a stop disarms; disarmed, nothing fires
  count     diag_bus_stops counts each stop and stays at 255
  wired     update_lead_angle (SysTick's, every ms) calls rec_frame and diag_bus_stop_ms; every call of motor_enable_pwm comes right after a call of
            diag_bus_stop_take, whose r0 is loaded from ui16_adc_battery_voltage_filtered (objdump). (The place after the
            reading is the source's; not checked here)
  ms        whole SysTick_Handler ms (the bus reading put in VADC G1 RES6, the brake on its pin): S judges THIS ms's
            reading (the variable left at another value), at the duty 0 and at 200, brake by its pin with a target over 0;
            not in a recorder's frame ms (tick_5ms 1 with a sampled card's ring), in the ms after it; the cycles of S
  control   an image without S (no " bus stop" in its identity) must not pass: run it with --control ELF

usage: bus_stop_test.py ELF [--control ELF]       exit 1 on any failure
"""
import os
import re
import subprocess
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isr_cycles                   # noqa: E402

ADD, CAP = 18, 669
VADC_G1_RES6 = 0x48030B18                       # adc.h VADC_VDC_RESULT_REG 6 of group 1 (isr_cycles.py: G1 RES0 0x48030B00)
PORT0_IN, BRAKE_BIT = 0x40040024, 1 << 10       # the brake pin, low = braking (as tqrec_cost.py)
PWM_LO, PWM_HI = 0x50000000, 0x50010000         # CCU8: motor_disable_pwm's StopClearTimer writes


def line_of(f):
    return min(f + ADD, CAP)


def fires(line, en, target, brake, volt):
    return bool(line) and bool(en) and (target == 0 or bool(brake)) and volt > line


class Chip:
    def __init__(self, path):
        self.I = isr_cycles.Img(path)

    def call(self, name, r0=None):
        p = self.I.p
        p.log = []
        regs = {0: r0} if r0 is not None else None
        if self.I.emu.call(self.I.elf.sym(name), self.I.sp - 64, regs=regs, limit=20000) is None:
            raise SystemExit('bus_stop_test: FAIL: %s did not return' % name)
        return [a for a, n, v in p.log if PWM_LO <= a < PWM_HI]


def whole_ms(C):
    """S in whole SysTick ms: what it reads, when it runs"""
    import tqrec_cost
    bad, I, w, r = [], C.I, C.I.w, C.I.r
    on_off = tqrec_cost.offsets()['tqrec.on']
    st = I.elf.sym('SysTick_Handler')
    I.w('ui16_motor_speed_erps', 0, 2, 0)

    def one(reading, left, target=0, brake=0, duty=0, frames=0, tick=2):
        """one SysTick ms with S armed and the line 600: whether the drive was stopped (enabled 0 and the count up)"""
        w('diag_bus_stop_line', 0, 2, 600); w('diag_bus_stop_armed', 0, 1, 1); w('diag_bus_stops', 0, 1, 0)
        w('ui8_motor_enabled', 0, 1, 1); w('ui8_controller_adc_battery_current_target', 0, 1, target)
        w('ui16_adc_voltage', 0, 2, left); w('ui16_g_duty_cycle', 0, 2, duty << 8)
        w('tick_5ms', 0, 2, tick); I.emu.wr(I.addr('tqrec') + on_off, 1, 2 if frames else 0)
        I.p.mem[VADC_G1_RES6] = 0x80000000 | ((reading << 2) & 0xFFF)
        I.p.mem[PORT0_IN] = 0 if brake else BRAKE_BIT
        if I.emu.call(st, I.sp - 64, limit=400000) is None: raise SystemExit('bus_stop_test: FAIL: SysTick did not return')
        if r('ui16_adc_voltage', 0, 2) != reading: bad.append('SysTick read %d, not the reading %d' % (r('ui16_adc_voltage', 0, 2), reading))
        return r('ui8_motor_enabled', 0, 1) == 0 and r('diag_bus_stops', 0, 1) == 1

    for duty in (0, 200):
        if one(599, 700, duty=duty): bad.append('ms: the reading 599 (the variable left at 700), duty %d: a stop - S judged an older reading' % duty)
        if not one(601, 500, duty=duty): bad.append('ms: the reading 601 (the variable left at 500), duty %d: no stop' % duty)
    if not one(601, 500, target=9, brake=1): bad.append('ms: the brake pin on, the target 9, 601: no stop')
    if one(601, 500, target=9): bad.append('ms: no brake, the target 9, 601: a stop')
    # tick_5ms 0 -> 1: a frame's ms when a sampled card's ring runs; 1 -> 2: the ms after
    if one(601, 500, frames=1, tick=0): bad.append('ms: S ran in a frame ms')
    if not one(601, 500, frames=1, tick=1): bad.append('ms: no stop in the ms after a frame')
    if not one(601, 500, frames=0, tick=0): bad.append('ms: tick_5ms 1 without a sampled ring: no stop')
    # the cycles of S itself (armed; nothing / a stop)
    cyc = []
    for v in (599, 601):
        w('diag_bus_stop_line', 0, 2, 600); w('diag_bus_stop_armed', 0, 1, 1); w('ui8_motor_enabled', 0, 1, 1)
        w('ui8_controller_adc_battery_current_target', 0, 1, 0); w('ui16_adc_voltage', 0, 2, v); w('ui8_brake_state', 0, 1, 0)
        cyc.append(I.emu.call(I.elf.sym('diag_bus_stop_ms'), I.sp - 64, limit=20000))
    print('bus_stop_test: S costs %d cycles in a ms it does not fire, %d in the ms it stops (the call included) [sim]' % tuple(cyc))
    return bad


def run(path):
    bad = []
    C = Chip(path)
    syms = C.I.elf.syms
    for n in ('diag_bus_stop_ms', 'diag_bus_stop_take', 'diag_bus_stop_line', 'diag_bus_stops', 'diag_bus_stop_armed'):
        if n not in syms: return ['no %s in the image' % n]
    w, r = C.I.w, C.I.r
    # take
    for f, second in ((560, 600), (650, 100), (651, 700), (652, 0), (0, 600), (1023, 500)):
        w('diag_bus_stop_line', 0, 2, 0)
        C.call('diag_bus_stop_take', f)
        got = r('diag_bus_stop_line', 0, 2)
        if got != line_of(f): bad.append('take(%d): line %d, want %d' % (f, got, line_of(f)))
        C.call('diag_bus_stop_take', second)
        if r('diag_bus_stop_line', 0, 2) != got: bad.append('take(%d) after take(%d) moved the line to %d' % (second, f, r('diag_bus_stop_line', 0, 2)))
    # stop
    n_fired = 0
    for line in (0, 600, 669):
        for en in (0, 1):
            for target, brake in ((0, 0), (1, 0), (255, 0), (0, 1), (1, 1), (255, 1)):
                for volt in sorted({max(line - 1, 0), line, line + 1, 1023}):
                    w('diag_bus_stop_line', 0, 2, line)
                    w('ui8_brake_state', 0, 1, brake)
                    w('diag_bus_stop_armed', 0, 1, 1)
                    w('ui8_motor_enabled', 0, 1, en)
                    w('ui8_controller_adc_battery_current_target', 0, 1, target)
                    w('ui16_adc_voltage', 0, 2, volt)
                    w('diag_bus_stops', 0, 1, 7)
                    pwm = C.call('diag_bus_stop_ms')
                    want = fires(line, en, target, brake, volt)
                    n_fired += want
                    got = (r('ui8_motor_enabled', 0, 1), r('diag_bus_stops', 0, 1), len(set(pwm)) >= 3)
                    exp = (0, 8, True) if want else (en, 7, False)
                    if (got[0], got[1]) != exp[:2] or got[2] != exp[2] or (not want and pwm):
                        bad.append('line %d, drive %d, target %d, brake %d, reading %d: enabled %d, count %d, PWM writes %s; want %s'
                                   % (line, en, target, brake, volt, got[0], got[1], ['0x%08X' % a for a in pwm], 'a stop' if want else 'nothing'))
    if n_fired < 4: bad.append('only %d stops in the matrix: the stop is untested' % n_fired)
    # armed (B2): disarmed, the target 0 never fires, any reading; the drive on with a target over 0 arms (in that ms: with
    # the brake it fires at once); a stop and every enable disarm
    def ms(en, target, brake, volt):
        w('ui8_motor_enabled', 0, 1, en); w('ui8_controller_adc_battery_current_target', 0, 1, target)
        w('ui8_brake_state', 0, 1, brake); w('ui16_adc_voltage', 0, 2, volt)
        return C.call('diag_bus_stop_ms')
    w('diag_bus_stop_line', 0, 2, 600); w('diag_bus_stops', 0, 1, 0); w('diag_bus_stop_armed', 0, 1, 1)
    C.call('diag_bus_stop_take', 500)
    if r('diag_bus_stop_armed', 0, 1): bad.append('an enable (take) does not disarm')
    for k in range(30):
        if ms(1, 0, k & 1, 1023): bad.append('disarmed: the target 0 (brake %d) stopped the drive at 1023' % (k & 1)); break
    if ms(0, 9, 0, 1023) or r('diag_bus_stop_armed', 0, 1): bad.append('a target over 0 with the drive off arms or stops')
    if ms(1, 9, 0, 1023) or not r('diag_bus_stop_armed', 0, 1): bad.append('a target over 0 with the drive on: no arming, or a stop')
    if not ms(1, 0, 0, 601) or r('diag_bus_stop_armed', 0, 1): bad.append('armed, the target 0, 601: no stop, or still armed after it')
    if ms(1, 0, 0, 1023): bad.append('after a stop, before a target over 0: a second stop')
    C.call('diag_bus_stop_take', 500)
    if not ms(1, 9, 1, 1023): bad.append('disarmed, a target over 0 with the brake: no stop in that ms')
    # count
    w('diag_bus_stop_line', 0, 2, 600); w('ui8_controller_adc_battery_current_target', 0, 1, 0); w('ui16_adc_voltage', 0, 2, 700)
    w('ui8_brake_state', 0, 1, 0); w('diag_bus_stops', 0, 1, 254)
    for k in range(3):
        w('ui8_motor_enabled', 0, 1, 1); w('diag_bus_stop_armed', 0, 1, 1)
        C.call('diag_bus_stop_ms')
    if r('diag_bus_stops', 0, 1) != 255: bad.append('the count from 254 after three stops is %d, want 255' % r('diag_bus_stops', 0, 1))
    # wired (objdump): SysTick calls S; every call of motor_enable_pwm outside the boot comes right after diag_bus_stop_take
    out = subprocess.run(['arm-none-eabi-objdump', '-d', '--no-show-raw-insn', path], capture_output=True, text=True, check=True).stdout
    fns = {m.group(1): re.findall(r'\sbl\s+[0-9a-f]+ <([^>+]+)>', m.group(2))
           for m in re.finditer(r'^[0-9a-f]+ <(\w+)>:\n(.*?)(?:\n\n|\Z)', out, re.S | re.M)}
    ula = fns.get('update_lead_angle', [])
    if 'update_lead_angle' not in fns.get('SysTick_Handler', []): bad.append('SysTick_Handler does not call update_lead_angle')
    if not {'rec_frame', 'diag_bus_stop_ms'} <= set(ula): bad.append('update_lead_angle does not call both rec_frame and diag_bus_stop_ms: %s' % ula[:4])
    if 'diag_bus_stop_ms' in fns.get('SysTick_Handler', []): bad.append('SysTick_Handler calls diag_bus_stop_ms itself')
    takes = 0
    for fn, seq in fns.items():
        for k, s_ in enumerate(seq):
            if s_ != 'motor_enable_pwm': continue
            if k and seq[k - 1] == 'diag_bus_stop_take': takes += 1
            else: bad.append('%s calls motor_enable_pwm without diag_bus_stop_take just before it (before: %s)' % (fn, seq[max(0, k - 3):k]))
    if not takes: bad.append('no call of motor_enable_pwm right after diag_bus_stop_take')
    bad += whole_ms(C)
    # what it takes: every call's r0 is a halfword load from the filtered reading (ldr rN, =literal; ldrh r0, [rN, #off])
    filt = syms.get('ui16_adc_battery_voltage_filtered')
    if not filt: bad.append('no ui16_adc_battery_voltage_filtered in the image: what the take reads cannot be checked')
    lines = out.splitlines()
    calls = [k for k, s_ in enumerate(lines) if re.search(r'\sbl\s+[0-9a-f]+ <diag_bus_stop_take>', s_)]
    for k in calls:
        got = None
        for j in range(k - 1, max(0, k - 5), -1):
            m = re.search(r'\sldrh\s+r0, \[(r\d)(?:, #(\d+))?\]', lines[j])
            if not m: continue
            for i in range(j - 1, max(0, j - 5), -1):
                lm = re.search(r'\sldr\s+%s, \[pc, #\d+\]\s+@ \(([0-9a-f]+)' % m.group(1), lines[i])
                if lm:
                    got = C.I.emu.rd(int(lm.group(1), 16), 4) + int(m.group(2) or 0)
                    break
            break
        if filt and got != filt[0]:
            bad.append('the take at %s reads %s, not ui16_adc_battery_voltage_filtered (0x%08X)'
                       % (lines[k].split(':')[0].strip(), 'an unknown r0' if got is None else '0x%08X' % got, filt[0]))
    return bad


def main(argv):
    if len(argv) < 2: print(__doc__); return 2
    bad = run(argv[1])
    if '--control' in argv:
        cbad = run(argv[argv.index('--control') + 1])
        if not cbad: bad.append('the control (an image without S) passes: the test sees nothing')
        else: print('bus_stop_test: the control FAILS as it must (%d findings; the first: %s)' % (len(cbad), cbad[0][:160]))
    for b in bad: print('  FAIL ' + b)
    print('bus_stop_test: %s: %s' % (os.path.basename(argv[1]), 'FAIL' if bad else 'ALL OK'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
