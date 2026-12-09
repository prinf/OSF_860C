#!/usr/bin/env python3
"""fv_predict.py - the fixed-vector step (half 1, research/foc/fixed-vector-step-design-2026-12-09.md in ebike-docs):
h1_model.py's plant driven by the arms' own duty sequences at a fixed angle, at standstill (w = 0: no back-EMF; the
rotor assumed lined up, so the isotropic L is Ld along the axis and Lq for arm Q's 90 deg step).

The sequencer is modelled as the design specifies it:
  alignment: duty 0 -> ALIGN over 0.5 s, held 0.5 s;
  the dead-band ramp: from RAMP0, one step per 20 ms until the mean along the vector passes 20 counts (db), or the cap;
  levels db + 2 / + 4 / + 6 (100 ms each, db for 100 ms between), a level skipped when its prediction
  (the last level's mean x (n+1)/n) is above 270 counts; every duty under min(db + 7, CAP).
The means are the firmware's: 64 cycles, along / across the applied voltage vector.

Usage: fv_predict.py MOTOR_C [--levels 1,2,3,4] [--cap N | --cap-volts V] [--qstep N] [--qms MS]
  --cap-volts V: the cap in steps = V / (one step's volts at this battery), never above 48 (the cap held in volts)
"""
import cmath
import math
import sys

import numpy as np

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import h1_model as M  # noqa: E402

CYC_PER_MS = M.PWM_HZ / 1000.0
ALIGN, RAMP0, CAP = 18, 8, 32
DB_COUNTS, SKIP_ABOVE, ABORT = 20, 270, 300
LEVELS = (2, 4, 6)


def cap_of(duty, ang_idx, vdc):
    n = len(duty)
    h = dict(bias_u=0, bias_v=0, bias_w=0)
    return dict(h=h, raw=[(0, 0, 0)] * n, duty=list(duty), ang=[ang_idx << 8] * n, en=[1] * n, lead=[0] * n, vdc=vdc,
                name="fv")


def vdir(lut, ang_idx, perm):
    """The unit vector of the applied voltage (alpha-beta), from one duty step's leg voltages."""
    c = cap_of([100], ang_idx, 1.0)
    vu, vv, vw = M.phase_voltages(c, lut, 0, perm)
    v = (2.0 / 3.0) * (vu + vv * M.A + vw * M.A * M.A)
    return v / abs(v)


def run(lut, p, duty, ang_idx, vdc):
    cur = M.simulate(cap_of(duty, ang_idx, vdc), lut, p)
    u = vdir(lut, ang_idx, p["perm"])
    along = (cur * u.conjugate()).real
    across = (cur * u.conjugate()).imag
    return along, across


def mean64(x, end):
    return float(np.mean(x[end - 64:end]))


def ms(n):
    return int(round(n * CYC_PER_MS))


OPT = dict(levels=LEVELS, cap=CAP, cap_volts=None, qstep=2, qms=20)


def cap_for(vdc):
    if OPT["cap_volts"] is None:
        return OPT["cap"]
    return min(48, int(OPT["cap_volts"] / (0.55 * vdc / 256.0)))


def arm_steady(lut, p, vdc, ang_idx, levels=None):
    """Arm A (phase axis) or D (line-to-line, levels up to +6 in single steps): the ramp found step by step, then the
    levels, each simulated from the start so that the plant's state carries over exactly."""
    levels = levels or OPT["levels"]
    CAPV = cap_for(vdc)
    duty = [int(round(ALIGN * k / ms(500))) for k in range(ms(500))] + [ALIGN] * ms(500)
    db, rows = None, []
    d = RAMP0
    while d <= CAPV:
        trial = duty + [d] * ms(20)
        al, ac = run(lut, p, trial, ang_idx, vdc)
        m = mean64(al, len(trial))
        rows.append(("ramp", d, m, mean64(ac, len(trial))))
        duty = trial
        if m > DB_COUNTS:
            db = d
            break
        d += 1
    if db is None:
        return dict(db=None, rows=rows, abort="8 (no dead band under the cap)")
    ceiling = min(db + max(levels) + 1, CAPV)
    last_n, last_m = None, None
    out = dict(db=db, ceiling=ceiling, rows=rows, levels=[], abort=None)
    for n in levels:
        if last_m is not None:
            pred = last_m * (n / float(last_n)) if last_n else None
            if pred is not None and pred > SKIP_ABOVE:
                out["levels"].append((n, None, None, None, "skipped (predicted %.0f)" % pred))
                continue
        dd = min(db + n, ceiling)
        seq = duty + [dd] * ms(100)
        al, ac = run(lut, p, seq, ang_idx, vdc)
        m, x = mean64(al, len(seq)), mean64(ac, len(seq))
        pk = float(np.max(np.abs(al[len(duty):])))
        note = "" if dd == db + n else "clamped at %d" % dd
        if m > ABORT or (last_m is not None and last_n and m > 1.5 * last_m * n / last_n):
            note = (note + " ABORT 5").strip()
        out["levels"].append((n, dd, m, pk, note))
        duty = seq + [db] * ms(100)
        last_n, last_m = n, m
    return out


def arm_q(lut, p_lq, vdc, ang_idx, db, step=None, qms=None):
    """Arm Q: after the ramp (taken as settled at db), 0 for 20 ms, then db + step at 90 deg, unramped, 20 ms."""
    step = OPT["qstep"] if step is None else step
    qms = OPT["qms"] if qms is None else qms
    pre = [0] * ms(20)
    q_idx = (ang_idx + 64) & 0xFF
    seq = pre + [db + step] * ms(qms) + [0] * ms(10)
    al, ac = run(lut, p_lq, seq, q_idx, vdc)
    k2 = len(pre) + ms(2)
    return dict(at2=float(al[k2]), at20=float(al[len(pre) + ms(qms) - 1]), peak=float(np.max(np.abs(al))))


def main(argv):
    a = argv[2:]
    while a:
        k, v = a[0], a[1]; a = a[2:]
        if k == "--levels": OPT["levels"] = tuple(int(x) for x in v.split(","))
        elif k == "--cap": OPT["cap"] = int(v)
        elif k == "--cap-volts": OPT["cap_volts"] = float(v)
        elif k == "--qstep": OPT["qstep"] = int(v)
        elif k == "--qms": OPT["qms"] = int(v)
        else: sys.exit("unknown option " + k)
    lut = M.load_lut(argv[1])
    print("options: levels %s, cap %s, Q at db+%d for %d ms" % (OPT["levels"], ("%.2f V" % OPT["cap_volts"]) if OPT["cap_volts"] else OPT["cap"], OPT["qstep"], OPT["qms"]))
    base = dict(M.DEFAULTS)
    base.update(Vdt=1.84, I0=0.39, L=180e-6, perm=1, pol=1.0, delay=1)
    # the six phase axes: find a phase axis and a line-to-line axis in index terms for this permutation
    cases = []
    for rname, R in (("cold 5 C", 0.068 * (1 + 0.00393 * (5 - 20))), ("20 C", 0.068),
                     ("warm 60 C", 0.068 * (1 + 0.00393 * 40))):
        for vname, vdc in (("full 54.6 V", 54.6), ("low 42.0 V", 42.0)):
            cases.append((rname, R, vname, vdc))
    print("fv_predict: R 68 mOhm at 20 C (copper +0.393 %/K), Vdt 1.84 V, I0 0.39 A, Ld 180 uH, Lq 265 uH, s 25 counts/A")
    for axis_name, ang_idx in (("A: phase axis (index 0)", 0), ("D: line-to-line axis (index 21)", 21)):
        print("\n== arm %s" % axis_name)
        print("  %-10s %-12s %4s %4s  levels %s: duty, mean along (peak)" % ("winding", "battery", "db", "ceil", OPT["levels"]))
        for rname, R, vname, vdc in cases:
            p = dict(base, R=R)
            r = arm_steady(lut, p, vdc, ang_idx)
            if r["db"] is None:
                print("  %-10s %-12s  -- %s" % (rname, vname, r["abort"]))
                continue
            cells = []
            for n, dd, m, pk, note in r["levels"]:
                cells.append(note if dd is None else ("d%d %4.0f (pk %3.0f) %s" % (dd, m, pk, note)).strip())
            print("  %-10s %-12s %4d %4d  %s" % (rname, vname, r["db"], r["ceiling"], " | ".join(cells)))
            if axis_name.startswith("A"):
                q = arm_q(lut, dict(p, L=265e-6), vdc, 0, r["db"])
                print("  %-10s %-12s       Q at db+%d, 90 deg, %d ms: %4.0f counts at 2 ms, %4.0f at its end (peak %3.0f)"
                      % ("", "", OPT["qstep"], OPT["qms"], q["at2"], q["at20"], q["peak"]))
    # the worst case for the limits: k 30, R -30 %, Vdt 1.5 V (the L1 range's low end), full battery
    print("\n== worst case for the limits: s 30, R 48 mOhm, Vdt 1.5 V, full battery, arm A")
    p = dict(base, R=0.048, Vdt=1.5, s=30.0)
    r = arm_steady(lut, p, 54.6, 0)
    print("  db %s ceiling %s; levels %s" % (r["db"], r.get("ceiling"), [(n, dd, None if m is None else round(m), note)
                                                                       for n, dd, m, pk, note in r.get("levels", [])]))
    print("\n== the other end: s 17, R 88 mOhm, Vdt 3.3 V, low battery, arm A")
    p = dict(base, R=0.088, Vdt=3.3, s=17.0)
    r = arm_steady(lut, p, 42.0, 0)
    print("  db %s; %s" % (r["db"], r.get("abort") or [(n, dd, None if m is None else round(m), note)
                                                       for n, dd, m, pk, note in r["levels"]]))


if __name__ == "__main__":
    main(sys.argv)
