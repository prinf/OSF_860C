#!/usr/bin/env python3
"""l1w_screen: critique round 6 step 3 - the L1 world's plants (l1w.c build_plants) screened against the capture
table before any is used. Each plant's electrical part (L, Vdt, I0, the 5th's form, the 7th, delta, psi1 pinned) is
replayed through h1_model.simulate on the S2 captures (their own duty, angle and lead), and its harmonic row compared
with the measured one. A plant is KEPT when, on every capture, its Iq is within a factor FQ of the measured Iq (a
floor of FLOOR counts), and its 5th and 7th within a factor F5 (the same floor) of the band between the measured
value and the pinned refit's (the model family does not reach the high-load capture's 5th and 7th: the refit gives
47 / 13 against 92 / 26 measured; a plant is not asked to do better than the refit there, only to stay in the band). The rms residual against the
record-by-record measurement is printed against the pinned refit's, not used (an open-loop replay at a fixed duty
is far more sensitive to the dead time than a closed loop is: see the page). Usage:
  l1w_screen.py MOTOR_C PLANT_LIST CAPTURE...    (PLANT_LIST: `l1w plants` output)
Prints a row per plant and the kept indices as L1W_PLANTS=... ."""
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import h1_model as M  # noqa: E402

F5 = float(os.environ.get("SCREEN_F5", "1.5"))
FLOOR = float(os.environ.get("SCREEN_FLOOR", "10"))
FQ = float(os.environ.get("SCREEN_FQ", "1.3"))

# the pinned refit's emf stage (h1_model_emf.json, 2026-12-09) - delta, polarity, leg order, the 7th
REFIT = dict(M.DEFAULTS, delta=0.6002577527703656, psi1=0.015, L=0.00021198937636046988, R=0.068,
             Vdt=1.759508873125518, I0=0.2491714299653655, c5r=0.00014567774745977247, c5i=0.0015882902270645055,
             c7r=0.000591187511373809, c7i=0.0005564670624775706, pol=-1.0, delay=1, perm=3)
PSI = 0.015


def plant_params(line):
    # "  0 L 150 uH Vdt 1.5 E5  0.0% k5 0.0e+00 @ +85"
    m = re.match(r"\s*(\d+) L\s+(\d+) uH Vdt\s+([\d.]+) E5\s+([\d.]+)% k5 ([\d.e+-]+) @\s*([+-]?\d+)", line)
    ip, L, vdt, r5, k5, ph = int(m[1]), float(m[2]) * 1e-6, float(m[3]), float(m[4]) / 100, float(m[5]), float(m[6])
    # l1w.c add_plant's phases are in its own rotor frame (h1_model's: th = angle + delta) - the same convention
    c5 = r5 * PSI * complex(math.cos(math.radians(ph)), math.sin(math.radians(ph)))
    k5c = k5 * complex(math.cos(math.radians(ph)), math.sin(math.radians(ph)))
    c7 = 0.054 * PSI * complex(math.cos(math.radians(43.3)), math.sin(math.radians(43.3)))
    p = dict(REFIT, L=L, Vdt=vdt, I0=0.25, c5r=c5.real, c5i=c5.imag, k5r=k5c.real, k5i=k5c.imag, c7r=c7.real,
             c7i=c7.imag)
    return ip, line.strip(), p


def main(argv):
    sys.stdout.reconfigure(line_buffering=True)
    lut = M.load_lut(argv[1])
    plants = [plant_params(l) for l in open(argv[2]) if l.strip()]
    caps = [M.load_capture(s) for s in argv[3:]]
    meas = []
    for cap in caps:
        m = M.measured_ab(cap)
        rm = M.table_row(cap, m)
        sim = M.simulate(cap, lut, REFIT)
        err = math.sqrt(float(np.mean(np.abs(m[M.SKIP:] - sim[M.SKIP:]) ** 2)))
        meas.append((m, rm, err, M.table_row(cap, sim)))
        rr = M.table_row(cap, sim)
        print("capture %-34s erps %4d: measured Iq %5.0f h5 %4.0f h7 %4.0f; the refit's Iq %5.0f h5 %4.0f h7 %4.0f, rms residual %5.1f" % (
            cap["name"][-34:], cap["h"]["erps_start"], rm["iq"], rm["h5"], rm["h7"], rr["iq"], rr["h5"], rr["h7"], err))
    kept = []
    for ip, name, p in plants:
        row, ok = [], True
        for cap, (m, rm, err0, rr0) in zip(caps, meas):
            sim = M.simulate(cap, lut, p)
            rs = M.table_row(cap, sim)
            err = math.sqrt(float(np.mean(np.abs(m[M.SKIP:] - sim[M.SKIP:]) ** 2)))
            def within(x, ref, f, ref2=None):
                lo_r, hi_r = abs(ref), abs(ref)
                if ref2 is not None:
                    lo_r, hi_r = min(lo_r, abs(ref2)), max(hi_r, abs(ref2))
                x = abs(x)
                return min(lo_r / f, lo_r - FLOOR) <= x <= max(hi_r * f, hi_r + FLOOR)
            gq = within(rs["iq"], rm["iq"], FQ) and (rs["iq"] * rm["iq"] >= 0 or abs(rm["iq"]) < FLOOR)
            g5, g7 = within(rs["h5"], rm["h5"], F5, rr0["h5"]), within(rs["h7"], rm["h7"], F5, rr0["h7"])
            ok = ok and gq and g5 and g7
            row.append("Iq %5.0f%s h5 %4.0f%s h7 %3.0f%s r %5.1f" % (rs["iq"], " " if gq else "!", rs["h5"],
                       " " if g5 else "!", rs["h7"], " " if g7 else "!", err))
        print("%3d %-46s %s  %s" % (ip, name[4:], " | ".join(row), "KEEP" if ok else "drop"))
        if ok:
            kept.append(ip)
    print("\nkept %d of %d (Iq within %.2fx, the 5th and 7th within %.2fx, floor %.0f counts)" % (
        len(kept), len(plants), FQ, F5, FLOOR))
    print("L1W_PLANTS=" + ",".join(str(k) for k in kept))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
