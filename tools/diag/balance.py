#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Voltage balance of a capture: the vector the daily drive applied against a motor model.

Input: saved capture slots (dump format 1 or 2, see decode.py). For each capture:

  1. the applied voltage, rebuilt from the firmware's own table and arithmetic
     (motor.c CCU80_0_IRQHandler: index = (angle + lead) >> 8, duty step, i16_LUT_SINUS,
     compare value = 840 + ((table * duty) >> 8)) and its timing (the compare values
     written in one PWM cycle act during the next one);
  2. the measured current, as the firmware computes Id / Iq (Clarke of the three
     channels, Park at stored angle + cordic_offset);
  3. means of both over whole electrical periods, in the firmware's frame;
  4. for each way the three ADC channels can sit on the three PWM legs, where the
     applied voltage lies against the firmware's q axis (two of the six are physically
     possible: "A" and "B");
  5. the residual "applied minus model" as the plain comparison gives it (no rotation);
  6. with --fit: a least-squares fit over several captures of the rotation delta between
     the firmware's frame and the rotor frame, the current scale (counts per amp), the
     total resistance and the dead-time loss.

Nothing here is a measurement of the motor: every number depends on the assumptions
printed at the top of the output. Plain Python 3, no numpy.

usage:
  balance.py LABEL=DUMP:SLOT [LABEL=DUMP:SLOT ...] [--fit LABEL,LABEL,...] [options]

example (the four captures of ebike-docs research/foc/shadow-second-analysis-2026-12-04,
its table 1.3 and the first two rows of its fit table):
  L=/path/to/the/dumps
  balance.py free=$L/capture_20261204_001032.bin:0 load1.9A=$L/capture_20261204_001415.bin:1 \\
             load8A=$L/capture_20261204_001032.bin:1 old3.2A=/path/to/an/older/capture.bin:0 \\
             --fit free,load1.9A,load8A --fit load1.9A,load8A
"""
import argparse
import cmath
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decode  # noqa: E402  (header / record layout, both dump formats)

PWM_PERIOD = 1680           # PWM_COUNTER_MAX: compare counts from the bottom to the top of the carrier
MIDDLE = 840                # MIDDLE_SVM_TABLE
T_PWM = PWM_PERIOD * 2 / 64e6   # 52.5 us
DEAD_TICKS = 120            # cycfg_peripherals.c dead time, ticks of 64 MHz, both edges
T_DEAD = DEAD_TICKS / 64e6  # 1.875 us
TWO_PI = 2 * math.pi

# the two assignments that are physically possible (see the six printed per capture):
# perm[c] = the PWM leg (0 U, 1 V, 2 W) that ADC channel c (0 I1, 1 I2, 2 I3) measures; sign of the shunt reading
ASSIGNMENTS = {
    "A": ((0, 2, 1), +1, "I1 on PWM-U, I2 on PWM-W, I3 on PWM-V, sign +"),
    "B": ((2, 1, 0), -1, "I1 on PWM-W, I2 on PWM-V, I3 on PWM-U, sign -"),
}
ALL_PERMS = (("I1=U I2=V I3=W", (0, 1, 2)), ("I1=U I2=W I3=V", (0, 2, 1)), ("I1=V I2=U I3=W", (1, 0, 2)),
             ("I1=W I2=V I3=U", (2, 1, 0)), ("I1=V I2=W I3=U", (1, 2, 0)), ("I1=W I2=U I3=V", (2, 0, 1)))


def load_svm_table(path):
    """i16_LUT_SINUS[256] of motor.c (the active definition is the first one in the file)."""
    src = open(path, encoding="utf-8", errors="replace").read()
    start = src.index("static const int16_t i16_LUT_SINUS[256] = {")
    body = src[src.index("{", start) + 1: src.index("};", start)]
    vals = [int(v) for v in body.replace("\n", " ").split(",") if v.strip()]
    if len(vals) != 256:
        raise ValueError("i16_LUT_SINUS: %d values" % len(vals))
    return vals


def table_fundamental(lut):
    """amplitude (compare counts at duty 256) and phase (deg) of the table's fundamental, as a cosine of the index."""
    c = sum(lut[i] * cmath.exp(-1j * TWO_PI * i / 256) for i in range(256)) * 2 / 256
    return abs(c), math.degrees(cmath.phase(c))


def clarke(u, v, w):
    """motor.c Clarke: alpha = (2u - v - w) / 3, beta = (v - w) / sqrt(3), as alpha + j beta."""
    return complex((2 * u - v - w) / 3, (v - w) / math.sqrt(3))


def wrap_deg(x):
    return (x + 180) % 360 - 180


def lerp_list(a, b, n):
    return [a + (b - a) * k / (n - 1) for k in range(n)] if n > 1 else [a]


class Capture:
    """one saved slot, prepared: currents, angles, the duty and lead of every record"""

    def __init__(self, label, path, slot, lut):
        self.label = label
        region = open(os.path.expanduser(path), "rb").read()
        sb = decode.slot_bytes(region, slot)
        if len(sb) < decode.SLOT_PAGES * decode.PAGE:
            raise ValueError("%s: no slot %d in %s" % (label, slot, path))
        self.h, _pages = decode.parse_header(sb)
        h = self.h
        valid, _, _ = decode.slot_valid(sb, h, slot)
        if not valid:
            raise ValueError("%s: slot %d of %s is not a valid capture" % (label, slot, path))
        n = self.n = h["samples"]
        recs = list(decode.records(sb))[:n]
        self.dec = h["decimation"]
        self.version = h["version"]
        bias = (h["bias_u"], h["bias_v"], h["bias_w"])
        # currents in raw counts with the common mode removed, as motor.c does before its Clarke
        self.i = []
        for r in recs:
            d = [r[c] - bias[c] for c in range(3)]
            m = sum(d) / 3
            self.i.append((d[0] - m, d[1] - m, d[2] - m))
        self.ang = [r[5] for r in recs]                         # stored angle, q8.8 of a turn
        self.enabled = [r[4] for r in recs]
        self.th = [a * TWO_PI / 65536 for a in self.ang]
        self.thu = [self.th[0]]
        for k in range(1, n):
            self.thu.append(self.thu[-1] + decode.s16(self.ang[k] - self.ang[k - 1]) * TWO_PI / 65536)
        # mean electrical speed: least-squares slope of the unwrapped angle
        ts = [k * self.dec * T_PWM for k in range(n)]
        tm, ym = sum(ts) / n, sum(self.thu) / n
        self.w = sum((t - tm) * (y - ym) for t, y in zip(ts, self.thu)) / sum((t - tm) ** 2 for t in ts)
        # duty step and lead of each record
        if self.version >= 2:
            self.duty_step = list(decode.record_duties(sb))[:n]
            pts = [(decode.LEAD_EVERY * j, decode.s16(v)) for j, v in enumerate(h["lead_q8_8"])
                   if decode.LEAD_EVERY * j < n]
            pts.append((max(n - 1, pts[-1][0] + 1), decode.s16(h["lead_end_q8_8"])))
            self.lead = []
            j = 0
            for k in range(n):
                while j + 2 < len(pts) and k >= pts[j + 1][0]:
                    j += 1
                (k0, l0), (k1, l1) = pts[j], pts[j + 1]
                self.lead.append(l0 + (l1 - l0) * (k - k0) / (k1 - k0))
            self.vbat = lerp_list(h["battery_voltage_x1000"] / 1000, h["battery_voltage_end_x1000"] / 1000, n)
            self.duty_source = "per record (format 2)"
        else:
            # format 1 holds duty and lead only at both ends of the window: straight line between them
            duty = lerp_list(h["duty_start"], h["duty_end"], n)
            self.duty_step = [(round(d) + 0x80) >> 8 for d in duty]
            self.lead = lerp_list(decode.s16(h["lead_start_q8_8"]), decode.s16(h["lead_end_q8_8"]), n)
            self.vbat = [h["battery_voltage_x1000"] / 1000] * n
            self.duty_source = "straight line between the window ends (format 1)"
        self.ibat = h["adc_battery_current"] * 0.16
        if self.version >= 2:
            self.ibat = (h["adc_battery_current"] + h["adc_battery_current_end"]) * 0.08
        self._applied(lut)
        self._whole_periods()
        self.park = [th + h["cordic_offset"] * TWO_PI / 256 for th in self.th]   # firmware's Park angle
        self.idq = [clarke(*i) * cmath.exp(-1j * p) for i, p in zip(self.i, self.park)]
        sg = lambda x: (x > 0) - (x < 0)
        # dead time: each leg loses Vbat * t_dead / T against the sign of its current; as a vector in the
        # naming and sign of the measured currents this is +clarke(sign(i)) on the "applied" side
        self.dt_unit = [clarke(sg(i[0]), sg(i[1]), sg(i[2])) * cmath.exp(-1j * p) for i, p in zip(self.i, self.park)]

    def _applied(self, lut):
        """compare offsets (CR - 840) of PWM U, V, W that were in force when record k's current was sampled:
        the ones ISR0 wrote one PWM cycle earlier (angle one PWM step older than the stored one)."""
        n = self.n
        self.cr = []
        for k in range(n):
            j = k if k else 1
            step = decode.s16(self.ang[j] - self.ang[j - 1]) / self.dec if n > 1 else 0   # one PWM step, q8.8
            ang_prev = (self.ang[k] - round(step)) & 0xFFFF
            # format 2 at decimation 1: the duty of the previous record is the duty of that ISR0 pass
            d = self.duty_step[k - 1] if (self.version >= 2 and self.dec == 1 and k) else self.duty_step[k]
            idx = ((ang_prev + round(self.lead[k])) & 0xFFFF) >> 8
            self.cr.append(((lut[(idx + 171) & 255] * d) >> 8, (lut[idx & 255] * d) >> 8, (lut[(idx + 85) & 255] * d) >> 8))

    def _whole_periods(self):
        tot = self.thu[-1] - self.thu[0]
        self.periods = int(math.floor(abs(tot) / TWO_PI))
        target = self.periods * TWO_PI
        self.end = next((k for k in range(self.n) if abs(self.thu[k] - self.thu[0]) >= target), self.n)

    def mean(self, seq):
        return sum(seq[:self.end]) / self.end if self.end else 0j

    def vdq(self, perm, sign):
        """applied voltage in the firmware's Id/Iq frame, if ADC channel c measures PWM leg perm[c]"""
        out = []
        for cr, vb, p in zip(self.cr, self.vbat, self.park):
            s = vb / PWM_PERIOD
            out.append(sign * clarke(cr[perm[0]] * s, cr[perm[1]] * s, cr[perm[2]] * s) * cmath.exp(-1j * p))
        return out

    def vbat_mean(self):
        return sum(self.vbat[:self.end]) / self.end if self.end else self.vbat[0]


# ------------------------------------------------------------------------------------
# model and fit
# ------------------------------------------------------------------------------------
class Point:
    def __init__(self, cap, perm, sign):
        self.label = cap.label
        self.w = cap.w
        self.ic = cap.mean(cap.idq)                 # counts, firmware frame
        self.v = cap.mean(cap.vdq(perm, sign))      # volts, firmware frame
        self.d = cap.mean(cap.dt_unit)
        self.vb = cap.vbat_mean()
        self.ibat = cap.ibat


def residual(pt, delta, k, r, dts, psi, ld, lq, half=True):
    """applied minus model in the rotor frame = firmware frame turned by delta (+ half a PWM step: the
    current is sampled in the middle of the cycle the stored angle belongs to)."""
    rot = cmath.exp(-1j * (delta + (0.5 * pt.w * T_PWM if half else 0)))
    i = pt.ic / k * rot
    va = pt.v * rot
    dv = pt.d * rot
    m = complex(r * i.real - pt.w * lq * i.imag, r * i.imag + pt.w * ld * i.real + pt.w * psi) \
        + dts * pt.vb * T_DEAD / T_PWM * dv
    return va - m, i


def solve(a, b):
    """Gaussian elimination with partial pivoting; None if singular"""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-300:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for cc in range(c, n + 1):
                m[r][cc] -= f * m[c][cc]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][c] * x[c] for c in range(r + 1, n))) / m[r][r]
    return x


def least_squares(fun, x0, lo, hi, iters=400):
    """Levenberg-Marquardt with a numeric Jacobian, parameters kept inside [lo, hi]"""
    x = x0[:]
    f = fun(x)
    cost = sum(v * v for v in f)
    lam = 1e-3
    n = len(x)
    for _ in range(iters):
        jac = []
        for j in range(n):
            h = 1e-7 * max(1.0, abs(x[j]))
            xp = x[:]
            xp[j] += h
            fp = fun(xp)
            jac.append([(fp[i] - f[i]) / h for i in range(len(f))])
        jtj = [[sum(jac[a][i] * jac[b][i] for i in range(len(f))) for b in range(n)] for a in range(n)]
        jtf = [sum(jac[a][i] * f[i] for i in range(len(f))) for a in range(n)]
        improved = False
        for _try in range(30):
            a = [[jtj[r][c] + (lam * max(jtj[r][r], 1e-12) if r == c else 0) for c in range(n)] for r in range(n)]
            dx = solve(a, [-v for v in jtf])
            if dx is not None:
                xn = [min(hi[j], max(lo[j], x[j] + dx[j])) for j in range(n)]
                fn = fun(xn)
                cn = sum(v * v for v in fn)
                if cn < cost:
                    step = max(abs(xn[j] - x[j]) / max(1.0, abs(x[j])) for j in range(n))
                    x, f, cost, improved = xn, fn, cn, True
                    lam = max(lam / 5, 1e-12)
                    break
            lam *= 5
        if not improved or step < 1e-13:
            break
    return x, cost


def fit(points, psi, ld, lq, half=True, psi_free=False):
    """unknowns: delta, counts per amp, total resistance, dead-time scale (and the flux, if psi_free)"""
    def fun(p):
        out = []
        for pt in points:
            r, _ = residual(pt, p[0], p[1], p[2], p[3], p[4] if psi_free else psi, ld, lq, half)
            out += [r.real, r.imag]
        return out
    lo, hi = [-1.5, 5.0, 0.0, 0.0], [1.5, 80.0, 1.0, 3.0]
    if psi_free:
        lo, hi = lo + [0.005], hi + [0.04]
    best = None
    for d0 in (-60, -40, -20, 0, 20, 40, 60):
        x0 = [math.radians(d0), 25.0, 0.08, 1.0] + ([psi] if psi_free else [])
        x, cost = least_squares(fun, x0, lo, hi)
        if best is None or cost < best[1]:
            best = (x, cost)
    x, cost = best
    rms = math.sqrt(cost / (2 * len(points)))
    return x, rms


# ------------------------------------------------------------------------------------
# output
# ------------------------------------------------------------------------------------
def print_assumptions(a, lut):
    amp, ph = table_fundamental(lut)
    print("ASSUMPTIONS (every result below depends on them)")
    print("  applied voltage: rebuilt from motor.c, not measured. Table i16_LUT_SINUS read from %s:" % a.motor_c)
    print("    fundamental %.2f compare counts at duty 256, phase %+.3f deg; legs U / V / W read it at index +171 / +0 / +85;"
          % (amp, ph))
    print("    pole voltage = Vbat * compare / %d; compare = %d + ((table * duty step) >> 8)." % (PWM_PERIOD, MIDDLE))
    print("  timing: compare values written in PWM cycle n act in cycle n+1 and the current of record n+1 is sampled")
    print("    in its middle; the record stores the angle of cycle n+1. So the voltage behind a record is rebuilt from")
    print("    the stored angle minus one PWM step (from the code order; the hardware transfer instant is not measured).")
    print("  duty and lead: format 2 per record / every 64th record; format 1 only at the window ends (straight line).")
    print("  current frame: the firmware's own - Clarke of (I1, I2, I3) as (u, v, w), Park at stored angle + cordic_offset.")
    print("  pack voltage: the header value (filtered, firmware scale). Battery current: header ADC steps x 0.16 A (unverified scale).")
    print("  means: over whole electrical periods from the first record.")
    print("  which ADC channel sits on which PWM leg is NOT in the code: six candidates are listed per capture,")
    print("    tables are given for the two physically possible ones:")
    for name in ("A", "B"):
        print("      %s: %s" % (name, ASSIGNMENTS[name][2]))
    print("  model (fit and residuals): steady state, Vd = R Id - w Lq Iq, Vq = R Iq + w Ld Id + w psi, plus a dead-time")
    print("    vector of Vbat * %.3f us / %.1f us per leg against the sign of each measured current;" % (T_DEAD * 1e6, T_PWM * 1e6))
    print("    psi %.2f mWb, Ld %.0f uH, Lq %.0f uH, R %.1f mOhm (R only in the unfitted residual), %g counts/A there."
          % (a.psi * 1e3, a.ld * 1e6, a.lq * 1e6, a.r * 1e3, a.counts_per_amp))
    print("    Current scale and resistance cannot both be found from steady captures alone.")
    print()


def print_capture(cap):
    h = cap.h
    print("== %s: format %d, build %d, trigger %d, decimation %d, %d records; %.2f erps; %d whole periods (%d records)"
          % (cap.label, cap.version, h["build_id"], h["trigger"], cap.dec, cap.n, cap.w / TWO_PI, cap.periods, cap.end))
    if cap.periods < 2:
        print("   WARNING: fewer than 2 whole periods - the means are not reliable")
    if not all(cap.enabled[:cap.end]):
        print("   WARNING: the drive was not enabled in every record - the rebuilt voltage is not what was applied")
    e = max(cap.end, 1)
    print("   pack %.2f V; battery %.2f A; duty step %d..%d /256 (%s); lead %.2f..%.2f deg; one PWM step = %.2f deg"
          % (cap.vbat_mean(), cap.ibat, min(cap.duty_step[:e]), max(cap.duty_step[:e]), cap.duty_source,
             min(cap.lead[:e]) * 360 / 65536, max(cap.lead[:e]) * 360 / 65536, math.degrees(cap.w * T_PWM)))
    i = cap.mean(cap.idq)
    print("   current, firmware frame: Id %.1f  Iq %.1f counts  |I| %.1f  %.2f deg from the q axis"
          % (i.real, i.imag, abs(i), wrap_deg(math.degrees(cmath.phase(i)) - 90) if abs(i) else 0))
    print("   applied voltage against the firmware's q axis, for each channel-to-leg assignment and shunt sign:")
    for name, perm in ALL_PERMS:
        for sign in (1, -1):
            vd = cap.vdq(perm, sign)
            m = cap.mean(vd)
            rip = math.sqrt(sum(abs(v - m) ** 2 for v in vd[:cap.end]) / e)
            tag = next((" <- " + k for k, (p, s, _) in ASSIGNMENTS.items() if p == perm and s == sign), "")
            if rip < 0.3 * abs(m):      # the other three permutations turn against the angle: no steady vector
                print("     %s sign %+d: Vd %7.3f  Vq %7.3f V  |V| %6.3f  %+7.2f deg  ripple %.3f V%s"
                      % (name, sign, m.real, m.imag, abs(m), wrap_deg(math.degrees(cmath.phase(m)) - 90), rip, tag))


def print_table(caps, name):
    perm, sign, text = ASSIGNMENTS[name]
    print("Means over whole periods, firmware frame, assignment %s (%s)" % (name, text))
    print("  %-12s %7s %15s %19s %7s %15s %12s" % ("point", "erps", "Id / Iq counts", "Vd / Vq applied V", "|V|", "V ahead of fw q", "V ahead of I"))
    for cap in caps:
        pt = Point(cap, perm, sign)
        print("  %-12s %7.2f %7.1f /%6.1f %8.2f /%6.2f %9.2f %12.1f deg %9.1f deg"
              % (cap.label, cap.w / TWO_PI, pt.ic.real, pt.ic.imag, pt.v.real, pt.v.imag, abs(pt.v),
                 wrap_deg(math.degrees(cmath.phase(pt.v)) - 90), wrap_deg(math.degrees(cmath.phase(pt.v / pt.ic))) if abs(pt.ic) else 0))
    print()


def print_fit(tag, points, shown, x, rms, a, psi, ld, lq, half=True):
    nominal = sum(p.vb for p in points) / len(points) * T_DEAD / T_PWM * 4 / math.pi
    print("  %s" % tag)
    print("    delta %.2f deg   %.2f counts/A   R total %.1f mOhm   dead time %.3f x nominal (%.2f V)   rms residual %.3f V%s"
          % (math.degrees(x[0]), x[1], x[2] * 1e3, x[3], x[3] * nominal, rms,
             ("   psi %.2f mWb" % (x[4] * 1e3)) if len(x) > 4 else ""))
    for pt in shown:
        r, i = residual(pt, x[0], x[1], x[2], x[3], x[4] if len(x) > 4 else psi, ld, lq, half)
        used = "fitted" if pt in points else "not in the fit"
        print("      %-12s residual d %+6.3f  q %+6.3f V | rotor frame Id %+6.2f A  Iq %+6.2f A, current %5.1f deg behind q  (%s)"
              % (pt.label, r.real, r.imag, i.real, i.imag, 90 - math.degrees(cmath.phase(i)), used))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("captures", nargs="+", metavar="LABEL=DUMP:SLOT")
    ap.add_argument("--fit", action="append", default=[], metavar="LABEL,LABEL,...",
                    help="fit delta, counts/A, R and dead time on these captures (at least two; may be given more than once)")
    ap.add_argument("--assignment", choices=("A", "B"), default="B", help="channel-to-leg assignment used for residuals and fits (default B)")
    ap.add_argument("--psi", type=float, default=14.57e-3, help="flux linkage, Wb (default: VESC value of the identical motor)")
    ap.add_argument("--r", type=float, default=51.4e-3, help="phase resistance, ohm, for the unfitted residual")
    ap.add_argument("--ld", type=float, default=150e-6)
    ap.add_argument("--lq", type=float, default=270e-6)
    ap.add_argument("--counts-per-amp", type=float, default=24.0, help="current scale for the unfitted residual")
    ap.add_argument("--variants", action="store_true", help="repeat each fit with other motor constants and for assignment A")
    ap.add_argument("--motor-c", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "motor.c"))
    a = ap.parse_args()

    lut = load_svm_table(a.motor_c)
    caps = []
    for spec in a.captures:
        try:
            label, rest = spec.split("=", 1)
            path, slot = rest.rsplit(":", 1)
            caps.append(Capture(label, path, int(slot), lut))
        except (ValueError, OSError) as e:
            print("cannot use %r: %s" % (spec, e))
            return 2
    by_label = {c.label: c for c in caps}

    print_assumptions(a, lut)
    for cap in caps:
        print_capture(cap)
    print()
    for name in ("B", "A"):
        print_table(caps, name)

    perm, sign, _ = ASSIGNMENTS[a.assignment]
    pts = {c.label: Point(c, perm, sign) for c in caps}
    print("Residual, applied minus model, WITHOUT rotation (model in the firmware frame; assignment %s; %g counts/A, R %.1f mOhm)"
          % (a.assignment, a.counts_per_amp, a.r * 1e3))
    for c in caps:
        pt = pts[c.label]
        i = pt.ic / a.counts_per_amp
        m = complex(a.r * i.real - pt.w * a.lq * i.imag, a.r * i.imag + pt.w * a.ld * i.real + pt.w * a.psi) \
            + pt.vb * T_DEAD / T_PWM * pt.d
        r = pt.v - m
        print("  %-12s model Vd %7.3f  Vq %7.3f | residual d %+6.2f  q %+6.2f V" % (c.label, m.real, m.imag, r.real, r.imag))
    print()

    for spec in a.fit:
        labels = spec.split(",")
        if len(labels) < 2 or any(l not in by_label for l in labels):
            print("--fit %s: needs at least two of the given labels" % spec)
            return 2
        points = [pts[l] for l in labels]
        shown = list(pts.values())
        print("Fit on %s (assignment %s): rotor q axis = firmware q axis + delta" % (", ".join(labels), a.assignment))
        if len(points) == 2:
            print("  (two points: four equations for four unknowns - an exact solution, no check on the model)")
        x, rms = fit(points, a.psi, a.ld, a.lq)
        print_fit("psi %.2f mWb, Ld %.0f / Lq %.0f uH" % (a.psi * 1e3, a.ld * 1e6, a.lq * 1e6), points, shown, x, rms, a, a.psi, a.ld, a.lq)
        if a.variants:
            lavg = (a.ld + a.lq) / 2
            for tag, kw in (("L = %.0f uH without saliency" % (lavg * 1e6), dict(psi=a.psi, ld=lavg, lq=lavg)),
                            ("psi + 5 %", dict(psi=a.psi * 1.05, ld=a.ld, lq=a.lq)),
                            ("psi - 5 %", dict(psi=a.psi * 0.95, ld=a.ld, lq=a.lq)),
                            ("without the half-step timing term", dict(psi=a.psi, ld=a.ld, lq=a.lq, half=False))):
                x, rms = fit(points, **kw)
                print_fit(tag, points, [], x, rms, a, kw["psi"], kw["ld"], kw["lq"], kw.get("half", True))
            if len(points) >= 3:
                x, rms = fit(points, a.psi, a.ld, a.lq, psi_free=True)
                print_fit("psi free", points, [], x, rms, a, a.psi, a.ld, a.lq)
                other = "A" if a.assignment == "B" else "B"
                po = [Point(by_label[l], *ASSIGNMENTS[other][:2]) for l in labels]
                x, rms = fit(po, a.psi, a.ld, a.lq)
                print_fit("assignment %s instead, psi %.2f mWb" % (other, a.psi * 1e3), po, [], x, rms, a, a.psi, a.ld, a.lq)
                x, rms = fit(po, a.psi, a.ld, a.lq, psi_free=True)
                print_fit("assignment %s instead, psi free" % other, po, [], x, rms, a, a.psi, a.ld, a.lq)
        print()

    print("Current scale from the power balance: 1.5 * Re((V applied - dead-time vector) * conj(I counts)) / (Vbat * Ibat)")
    print("  (assignment %s; needs no flux and no resistance, but takes the battery current step of 0.16 A as true)" % a.assignment)
    for c in caps:
        pt = pts[c.label]
        if pt.ibat <= 0.08:
            print("  %-12s battery current %.2f A: too small" % (c.label, pt.ibat))
            continue
        pe = 1.5 * ((pt.v - pt.vb * T_DEAD / T_PWM * pt.d) * pt.ic.conjugate()).real
        print("  %-12s %.2f A battery: %5.1f counts/A  (half a step either way: %.1f .. %.1f)"
              % (c.label, pt.ibat, pe / (pt.vb * pt.ibat), pe / (pt.vb * (pt.ibat + 0.08)), pe / (pt.vb * (pt.ibat - 0.08))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
