#!/usr/bin/env python3
"""law_cost.py (M47 F7, build 469's package; the delta review asked for it in the repository) - the torque law's cost in SysTick, MEASURED: the REAL SysTick_Handler of A
and B (built elfs on m0emu's Cortex-M0, tools/diag/isr_cycles.Img), ms after ms side by side with the same world, the
law put in force in mode 3 with the pedals commanding. The method of M48's tqrec_cost.py (its own commit).

    python3 -I law_cost.py MOTOR_REPO A.elf B.elf

The world, written into both images before every ms (RAM variables; the PWM ISR is not run):
  tq_lim_boot() called once (DIAG_TQ_BOOT 4: mode 3 from a power-on reset, level 900, path 2, ff_k 220, ff_max 16);
  mode 3 written again; riding mode 1 (Power), test mode 0, the motor enabled, no brake (PORT0 P0.10 high);
  the pack voltage (VADC G1 RES6, read by SysTick) 900 of 1023, above the cut-off;
  the duty target = ui8_pwm_duty_cycle_max = 254 (duty_top); battery current target 80, the reading 10 (a ramp-up is
  allowed) unless the scenario says otherwise; tq_ped_dem = the demand; the lever off (tq_lim_thr_cmd 0);
  the speed: ui16_motor_speed_erps and pll.ui32_hall_step_q8_24 (the PLL velocity the pass filters into erps_f);
  the current: i32_iq_sum = q x 64 / 8 ... (Iq_filt = sum >> 6, counts x 8 as the law's q), i32_id_sum 0,
  ui8_id_iq_counter 0 (a fresh mean in every 200 Hz pass).
Evidence that the law ran: after every 5th-ms pass B's (and A's) tq_lim.flags / step / q / ff_due are read; per
scenario the passes in force with ACT, with DOWN (step < 0), BIND, ff_due > 0, and (B) tq_excess_down set.
"""
import os
import sys

REPO = os.path.abspath(sys.argv[1])
sys.path.insert(0, os.path.join(REPO, 'tools', 'diag'))
import isr_cycles as ic          # noqa: E402

TQ = dict(mode=0, gain=1, level=2, step=4, q=6, flags=8, in_force=12, down=20, acted=48, level_used=46, path=59, ff_due=62,
          ff_taken=52, ff_passes=56)
PORT0_IN, BRAKE_BIT = 0x40040024, 1 << 10
VADC_G1_RES6 = 0x48030B00 + 6 * 4
VEL_PER_ERPS = 67
F_IN, F_BIND, F_DOWN, F_ACT = 0x01, 0x02, 0x04, 0x80


def s16(x): return x - 65536 if x & 0x8000 else x


class Pair:
    def __init__(self, a, b):
        self.I = [ic.Img(a), ic.Img(b)]
        self.names = [os.path.basename(a), os.path.basename(b)]
        self.st = [I.elf.sym('SysTick_Handler') for I in self.I]
        self.obj = [ic.objects(I) for I in self.I]
        self.common = sorted(set(self.obj[0]) & set(self.obj[1]))
        for k, I in enumerate(self.I):
            sz = self.obj[k]['tq_lim#1'][1]
            if sz != 64:
                raise SystemExit('law_cost: tq_lim is %d B in %s, the offsets are for 64' % (sz, self.names[k]))
            I.p.mem[PORT0_IN] = BRAKE_BIT
            I.w('diag_reset_reason', 0, 2, 0x0001)
            I.emu.call(I.elf.sym('tq_lim_boot'), I.sp - 64)
            I.w('tq_lim', TQ['mode'], 1, 3)
        self.rows, self.ev, self.ramdiff, self.wdiff, self.ms = {}, {}, {}, 0, 0
        self.ffp = [0, 0]
        self.worst = (-10 ** 9, '')

    def world(self, q8, dem, erps, target=80, reading=10):
        step = int(((erps * VEL_PER_ERPS) << 16) / 4981) << 8
        for I in self.I:
            I.w('ui8_riding_mode', 0, 1, 1)
            I.w('ui8_test_mode_flag', 0, 1, 0)
            I.w('ui8_motor_enabled', 0, 1, 1)
            I.w('ui8_controller_duty_cycle_target', 0, 1, 254)
            I.w('ui8_pwm_duty_cycle_max', 0, 1, 254)
            I.w('ui8_controller_adc_battery_current_target', 0, 1, target)
            I.w('motor_isr', 2, 1, reading)                    # m_battery_filtered = ui8_adc_battery_current_filtered
            I.w('ui8_adc_battery_current_max', 0, 1, 200)
            I.p.mem[VADC_G1_RES6] = 0x80000000 | (900 << 2)        # the pack (adc.h VADC_VDC_RESULT_REG 6): 900 > the cut-off 344
            I.w('ui16_adc_motor_phase_current_max', 0, 2, 4000)
            I.w('tq_ped_dem', 0, 2, dem)
            I.w('tq_lim_thr_cmd', 0, 1, 0)
            I.w('ui16_motor_speed_erps', 0, 2, erps)
            I.w('pll', 12, 4, step & 0xFFFFFFFF)
            I.w('motor_isr', 28, 4, (q8 * 64) & 0xFFFFFFFF)      # motor.h m_iq_sum = i32_iq_sum
            I.w('motor_isr', 24, 4, 0)                          # m_id_sum
            I.w('motor_isr', 1, 1, 0)                           # m_id_iq_counter

    def one(self, label, q8, dem, erps, **kw):
        self.world(q8, dem, erps, **kw)
        cyc, logs = [], []
        for k, I in enumerate(self.I):
            I.p.log = []
            cyc.append(I.emu.call(self.st[k], I.sp - 64, limit=400000))
            logs.append(list(I.p.log))
        if logs[0] != logs[1]:
            self.wdiff += 1
        for n in self.common:
            (va, sa), (vb, sb) = self.obj[0][n], self.obj[1][n]
            if sa == sb and self.I[0].emu.ram[va - 0x20000000:va - 0x20000000 + sa] != self.I[1].emu.ram[vb - 0x20000000:vb - 0x20000000 + sb]:
                self.ramdiff[n] = self.ramdiff.get(n, 0) + 1
        fl = [I.r('tq_lim', TQ['flags'], 1) for I in self.I]
        tick = self.I[1].r('tick_5ms', 0, 2)
        is_pass = (tick == 0)
        kind = label + (' / the 5th-ms pass' if is_pass else ' / the other ms')
        d = cyc[1] - cyc[0]
        r = self.rows.setdefault(kind, [0, 0, 0, 0, 0, 10 ** 9, -10 ** 9])
        r[0] += 1; r[1] += cyc[0]; r[2] = max(r[2], cyc[0]); r[3] += cyc[1]; r[4] = max(r[4], cyc[1])
        r[5] = min(r[5], d); r[6] = max(r[6], d)
        if d > self.worst[0]:
            self.worst = (d, '%s, ms %d' % (kind, self.ms))
        if is_pass:
            e = self.ev.setdefault(label, [[0] * 7, [0] * 7])
            for k, I in enumerate(self.I):
                f = fl[k]
                e[k][0] += 1
                e[k][1] += bool(f & F_IN) and bool(f & F_ACT)
                e[k][2] += bool(f & F_DOWN)
                e[k][3] += bool(f & F_BIND)
                ffp = I.r('tq_lim', TQ['ff_passes'], 2)          # ff_due is taken by update_duty_cycle in the same ms
                e[k][4] += ffp != self.ffp[k]
                self.ffp[k] = ffp
                e[k][5] += I.has('tq_excess_down') and I.r('tq_excess_down', 0, 1) == 1
                e[k][6] = max(e[k][6], s16(I.r('tq_lim', TQ['q'], 2)))
        self.ms += 1


def preload(P, erps):
    """the PLL velocity filter at a steady speed (the pass filters by 1/16: a scenario starts at speed)"""
    for I in P.I:
        I.w('i32_pll_velocity_filt_q8_8X1024', 0, 4, erps * VEL_PER_ERPS)


def run(P, dem=300):
    hi = (dem + 160) * 8          # over the ceiling demand + 60 by 100 counts
    # 1. a rise to the demand: q from 0 to dem x 8 in 1 s, then held 1 s; erps 60
    preload(P, 60)
    for t in range(2000):
        P.one('rise to the demand', min(dem * 8, dem * 8 * t // 1000), dem, 60)
    # 2. a re-push: q over the ceiling 300 ms (the law ramps down), the pedals' demand 0 for 400 ms (q falls), then the
    #    demand back and q rising again to the demand in 600 ms, all in one assist run (motor on, battery target > 0)
    for t in range(300):
        P.one('re-push', hi, dem, 60)
    for t in range(400):
        P.one('re-push', max(0, hi - hi * t // 200), 0, 60)
    for t in range(1000):
        P.one('re-push', min(dem * 8, dem * 8 * t // 600), dem, 60)
    # 3. a kerb: erps falls 150 -> 40 in 300 ms (a fall every pass: the feed-forward) while q jumps over the ceiling
    preload(P, 150)
    for t in range(500):
        erps = 150 if t < 100 else max(40, 150 - (t - 100) * 110 // 300)
        P.one('kerb (q over the ceiling, speed falling)', hi if t >= 100 else dem * 8, dem, erps)


def main():
    a, b = sys.argv[2], sys.argv[3]
    P = Pair(a, b)
    run(P)
    print('law_cost: A %s\n          B %s' % tuple(P.names))
    print('  SysTick_Handler, cycles a ms                         n   A mean  A max   B mean  B max   B-A min  B-A max')
    for k, r in P.rows.items():
        print('    %-50s %5d  %6d %6d   %6d %6d   %6d  %6d' % (k, r[0], r[1] // r[0], r[2], r[3] // r[0], r[4], r[5], r[6]))
    print('  the worst ms: B - A = %d cycles = %.2f us (%s)' % (P.worst[0], P.worst[0] / 32.0, P.worst[1]))
    print('  the law, per scenario, passes: total / in force + ACT / DOWN / BIND / feed-forward taken / tq_excess_down set / q max')
    for lab, e in P.ev.items():
        print('    %-44s A %s   B %s' % (lab, e[0], e[1]))
    print('  peripheral writes: %s' % ('the same in every ms' if not P.wdiff else 'DIFFER in %d ms' % P.wdiff))
    print('  RAM variables that ever differed after a ms (ms count): %s' % (', '.join('%s %d' % kv for kv in sorted(P.ramdiff.items())) or 'none'))


if __name__ == '__main__':
    main()
