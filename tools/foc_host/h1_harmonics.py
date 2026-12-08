#!/usr/bin/env python3
"""H1 (active/proposals/fast-current-loop-shadow.md in ebike-docs): the harmonics of the raw phase currents of a
capture, as the space vector's components against the recorded rotor angle.

The current space vector i = alpha + j beta is taken from the three raw phase readings alone (Clarke, floats:
alpha = (2 Iu - Iv - Iw) / 3, beta = (Iv - Iw) / sqrt 3, in ADC counts = the law's counts). In the rotor frame
(i e^-j theta, theta = the angle ISR1 used, h3_ripple.py) the components are:
  fund   |mean(i_dq)|                    the fundamental (Id, Iq printed too)
  h5     |mean(i_dq e^+j6 theta)|        the backward 5th of the stator current
  h7     |mean(i_dq e^-j6 theta)|        the forward 7th
  h11, h13                              the same at 12 theta
The mean is taken over the largest whole number of electrical turns in the capture (the unwrapped angle), so a
steady harmonic does not leak. A capture with the drive off in the window or decimated is skipped.

This is the decode of the 313 / 317 stand session (research/foc/h1-model-2026-12-08.md, the dated correction) and
the target the H1 model is fitted to.

Usage: h1_harmonics.py CAPTURE...   (CAPTURE = FILE@SLOT or HEADER.bin+BUFFER.bin, as h3_ripple.py)
"""
import cmath
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import h3_ripple as H  # noqa: E402


def space_vectors(h, recs):
    """(theta, i) per record, theta unwrapped in radians; None if the drive is off anywhere in the window."""
    out, prev, turns = [], None, 0
    for r1, r2, r3, _hp, en, angle in recs:
        if not en:
            return None
        u, v, w = r1 - h["bias_u"], r2 - h["bias_v"], r3 - h["bias_w"]
        i = complex((2 * u - v - w) / 3.0, (v - w) / math.sqrt(3.0))
        a = ((angle + (h["cordic_offset"] << 8)) & 0xFFFF) / 65536.0
        if prev is not None:
            if a - prev < -0.5:
                turns += 1
            elif a - prev > 0.5:
                turns -= 1
        prev = a
        out.append((2 * math.pi * (a + turns), i))
    return out


def harmonics(sv):
    """The components over the largest whole number of turns from the first sample."""
    th0 = sv[0][0]
    n_turns = int(abs(sv[-1][0] - th0) / (2 * math.pi))
    if n_turns < 1:
        return None
    seg = [(t, i) for t, i in sv if abs(t - th0) < n_turns * 2 * math.pi]
    dq = [(t, i * cmath.exp(-1j * t)) for t, i in seg]
    n = len(dq)

    def comp(k):
        return abs(sum(x * cmath.exp(1j * k * t) for t, x in dq) / n)

    m = sum(x for _, x in dq) / n
    return dict(turns=n_turns, n=n, id=m.real, iq=m.imag, fund=abs(m), h5=comp(6), h7=comp(-6),
                h11=comp(12), h13=comp(-12))


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    print("%-40s %7s %4s %5s %5s %5s %5s | %6s %5s %5s %5s %5s %6s" % (
        "capture", "erps", "duty", "turns", "Id", "Iq", "fund", "h5", "h7", "h11", "h13", "h5/f", ""))
    for spec in argv[1:]:
        name = spec.split("/")[-1]
        try:
            h, recs = H.load(spec)
        except ValueError:
            print("%-40s skipped: no capture header" % name)
            continue
        if h["decimation"] != 1:
            print("%-40s skipped: decimation %d" % (name, h["decimation"]))
            continue
        sv = space_vectors(h, recs)
        if sv is None:
            print("%-40s skipped: drive off in the window" % name)
            continue
        r = harmonics(sv)
        if r is None:
            print("%-40s skipped: less than one electrical turn" % name)
            continue
        print("%-40s %3d-%-3d %4d %5d %5.0f %5.0f %5.0f | %6.0f %5.0f %5.0f %5.0f %5.0f%%" % (
            name, h["erps_start"], h["erps_end"], (h["duty_end"] + 0x80) >> 8, r["turns"], r["id"], r["iq"],
            r["fund"], r["h5"], r["h7"], r["h11"], r["h13"], 100.0 * r["h5"] / r["fund"] if r["fund"] else 0))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
