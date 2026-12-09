#!/usr/bin/env python3
"""hf_hold.py - M43 (the fault handler): what the bridge does for the watchdog's 15.3 ms after a hard fault, on
h1_model.py's plant (R, L, psi1 pinned at 15.0 mWb, Vdt / I0 the pinned refit), stationary frame:

    L di/dt = v - R i - e - v_dead,    e = j w psi1 e^(j th),   th = w t (the rotor keeps turning: the bike's
                                                                     inertia over 15 ms; the speed held)

Three cases from the same running state (the drive at a steady duty and its zero-lead angle, 20 ms to settle):
  HELD  - today: the compare values frozen, so the voltage vector stops at its last angle while the rotor turns on;
  SHORT - all three low sides on (or all three high sides): v = 0 with no dead time (a three-phase short);
  OFF   - all six off: each leg's diode clamps it to the rails, current only while the line-to-line back-EMF exceeds the
          battery (an uncontrolled rectifier into the battery).
Prints the peak phase current over the 15.3 ms and at its end, amps and counts at 25 counts / A.

Usage: hf_hold.py
"""
import cmath
import math

import numpy as np

PSI, R, L, VDT, I0 = 0.0150, 0.068, 210e-6, 1.84, 0.39
DT = 1e-6
WDT_S = 500 / 32768.0
A = cmath.exp(2j * math.pi / 3)


def legs(i):
    return (i.real, (i * A * A).real, (i * A).real)


def vdead(i):
    g = [max(-1.0, min(1.0, x / I0)) for x in legs(i)]
    return (2.0 / 3.0) * VDT * (g[0] + g[1] * A + g[2] * A * A)


def run(erps, vbat, vq, mode):
    """vq: the steady voltage amplitude (phase peak, volts) the drive applies at the rotor's q axis before the fault"""
    w = 2 * math.pi * erps
    i = 0j
    t = 0.0
    th = 0.0
    # settle: the drive's voltage at q (zero lead: along j e^(j th))
    for _ in range(int(0.02 / DT)):
        v = vq * 1j * cmath.exp(1j * th)
        e = 1j * w * PSI * cmath.exp(1j * th)
        i += DT * (v - R * i - e - vdead(i)) / L
        th += w * DT
    i_before = abs(i)
    v_held = vq * 1j * cmath.exp(1j * th)
    peak, n = 0.0, int(WDT_S / DT)
    for _ in range(n):
        e = 1j * w * PSI * cmath.exp(1j * th)
        if mode == "HELD":
            v = v_held - vdead(i)
        elif mode == "SHORT":
            v = 0j
        else:   # OFF: line-to-line back-EMF against the battery through the diodes; a simple clamp model
            # the diode bridge conducts when the back-EMF's line-to-line peak exceeds vbat (plus two diode drops)
            emag = math.sqrt(3) * w * PSI
            if emag <= vbat + 1.4:
                v = e          # no current path: the terminals follow the back-EMF, i decays to 0
                i = i * math.exp(-DT * R / L) if abs(i) > 0 else i
                peak = max(peak, max(abs(x) for x in legs(i)))
                th += w * DT
                continue
            v = e * (vbat + 1.4) / emag
        i += DT * (v - R * i - e) / L
        peak = max(peak, max(abs(x) for x in legs(i)))
        th += w * DT
    return i_before, peak, max(abs(x) for x in legs(i))


def main():
    print("hf_hold: psi1 15.0 mWb, R 68 mOhm, L 210 uH, Vdt 1.84 V; the watchdog's %.1f ms; peak phase current" % (WDT_S * 1e3))
    print("  %-26s %8s %18s %18s %18s" % ("case", "before", "HELD peak / end", "SHORT peak / end", "OFF peak / end"))
    for erps, load_a, vbat in ((0, 10, 54.6), (0, 20, 54.6), (50, 10, 54.6), (150, 10, 54.6), (150, 25, 54.6),
                               (250, 10, 54.6), (250, 10, 42.0), (300, 5, 42.0)):
        w = 2 * math.pi * erps
        vq = w * PSI + load_a * R + 4.0 / 3.0 * VDT * (1 if load_a else 0)   # the steady q voltage for that load
        row = []
        for mode in ("HELD", "SHORT", "OFF"):
            ib, pk, end = run(erps, vbat, vq, mode)
            row.append("%5.0f A / %5.0f A" % (pk, end))
        print("  %3d erps, %2d A load, %4.1f V %6.0f A  %s" % (erps, load_a, vbat, ib, "  ".join(row)))


if __name__ == "__main__":
    main()
