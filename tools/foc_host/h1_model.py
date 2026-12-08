#!/usr/bin/env python3
"""H1 / S2 (active/proposals/fast-current-loop-shadow.md and research/foc/fast-loop-plan-consolidated-2026-12-08.md in
ebike-docs): a host model of the motor and the inverter, driven by a capture's OWN recorded inputs and compared with
its recorded phase currents record by record.

Replay: every record carries the duty step ISR0 used and the (no-lead) angle; the header carries the lead along the
window (version 2) or at its ends (version 1). The model rebuilds the three compare values exactly as motor.c does
(i16_LUT_SINUS read at the angle + lead, x duty >> 8, motor.c:927-941), turns them into leg voltages at the battery
voltage of the header, applies them DELAY PWM periods later, and integrates

    L di/dt = v - R i - e - v_dead          (stationary frame, isotropic L, floating star point)

with
    e      = w [psi1 j e^(j th) + c5 e^(-j5 th) + c7 e^(j7 th)]        th = the recorded angle + delta
    v_dead = per leg Vdt g(i_k / I0) against the leg's current, g = clamp to +-1 (a linear zero band of +-I0)
    + an optional current term: k6 |i| w (dq frame, 6 th)                 (a forward 7th: kept for comparison)
    + a load-dependent BACKWARD 5th: k5 |i| w e^(-j5 th)                  (critique round 5: the measured remainder is
                                                                           in the backward 5th; the L1 plant's form)
ψ1 is PINNED at 15.0 mWb by default (critique round 5: free, it trades against the 5th and the dead time; measured
14.57 / 15.26 mWb); H1_FREE_PSI=1 frees it. Every capture weighs equally in the cost: its residual is scaled by
1 / (rms x sqrt(records)), so a long or a loud capture does not dominate.

The current is sampled at ISR1's instant (5 us after the PWM mid-point). Counts = s x amps (s assumed 25 counts / A).

Usage:
  h1_model.py fit MOTOR_C CAPTURE...           fit the parameters to all captures at once, print the table
  h1_model.py run MOTOR_C PARAMS.json CAPTURE...   run with given parameters
The harmonic table printed is h1_harmonics.py's for the measured and for the model's currents.
"""
import cmath
import json
import math
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import h1_harmonics as F  # noqa: E402
import h3_ripple as H  # noqa: E402

PWM_HZ = 19048
T = 1.0 / PWM_HZ
COUNTER_MAX = 1680
A = cmath.exp(2j * math.pi / 3)
SAMPLE_FRAC = 0.5 + 5e-6 / T          # ISR1: about 5 us after the mid-point (motor.c:975)
SUB = 4                                # integration steps per PWM period
SKIP = 120                             # records dropped at the start (the model's start-up, tau = L / R ~ 3 ms)

DEFAULTS = dict(delta=0.0, psi1=0.0150, L=210e-6, R=0.068, Vdt=1.75, I0=0.6, c5r=0.0, c5i=0.0, c7r=0.0, c7i=0.0,
                k6r=0.0, k6i=0.0, k5r=0.0, k5i=0.0, s=25.0, pol=1.0, delay=1, perm=1)
FREE_PSI = os.environ.get("H1_FREE_PSI") == "1"


def keys_of(keys):
    """The fit's keys without psi1 unless it is freed."""
    return [k for k in keys if FREE_PSI or k != "psi1"]
# which current channel (I1, I2, I3 = the Clarke frame's U, V, W) each timer's leg (PHASE_U / V / W_TIMER) drives.
# The firmware's own names say (0, 1, 2), but with them the voltage vector turns AGAINST the recorded angle (0.2 V
# in the rotor frame against 15.9 V: tested on 001032 @1 and b3buf 010817); only the odd permutations turn with it.
# motor.c:1023 states its mapping as found empirically ("permutation 0 ... with cordic offset = 128").
PERMS = [(0, 1, 2), (0, 2, 1), (1, 0, 2), (2, 1, 0), (1, 2, 0), (2, 0, 1)]


def load_lut(motor_c):
    src = open(motor_c, encoding="utf-8", errors="replace").read()
    start = src.index("static const int16_t i16_LUT_SINUS[256] = {")
    body = src[src.index("{", start) + 1: src.index("};", start)]
    vals = [int(v) for v in body.replace("\n", " ").split(",") if v.strip()]
    assert len(vals) == 256
    return vals


def load_capture(spec):
    """The header, and per record: the three raw readings, the drive bit, the duty step, the angle; the lead per
    record (interpolated)."""
    h, _ = H.load(spec)
    if "+" in spec:
        hf, bf = spec.split("+")
        sb = open(hf, "rb").read()[:H.PAGE] + open(bf, "rb").read()
    else:
        f, s = spec.rsplit("@", 1)
        b = open(f, "rb").read()
        base = int(s) * H.SLOT_PAGES * H.PAGE
        sb = b[base:base + H.SLOT_PAGES * H.PAGE]
    n = min(h["samples"], H.SAMPLES)
    raw, duty, ang, en = [], [], [], []
    for k in range(n):
        w0, w1, w2, w3 = struct.unpack_from("<4H", sb, H.PAGE + 8 * k)
        raw.append((w0 & 0xFFF, w1 & 0xFFF, w2 & 0xFFF))
        en.append((w1 >> 12) & 1)
        duty.append(((w0 >> 8) & 0x80) | ((w1 >> 9) & 0x70) | (w2 >> 12))
        ang.append(w3)
    if h["version"] >= 2:
        lead16 = struct.unpack_from("<16H", sb, 160)
        lead = [lead16[min(k // 64, 15)] for k in range(n)]
    else:
        lead = [int(round(h["lead_start_q8_8"] + (h["lead_end_q8_8"] - h["lead_start_q8_8"]) * k / max(1, n - 1)))
                for k in range(n)]
        # capture format 1 has no duty in the records: the header's start and end (ui16_g_duty_cycle), rounded
        # as ISR0 rounds (motor.c:927), interpolated along the window
        d0, d1 = h["duty_start"], h["duty_end"]
        duty = [(int(round(d0 + (d1 - d0) * k / max(1, n - 1))) + 0x80) >> 8 for k in range(n)]
    vdc = h["battery_voltage_x1000"] / 1000.0
    return dict(h=h, raw=raw, duty=duty, ang=ang, en=en, lead=lead, vdc=vdc, name=spec.split("/")[-1])


def measured_ab(cap):
    """The measured current vector per record, counts (as h1_harmonics.py)."""
    h = cap["h"]
    out = []
    for r1, r2, r3 in cap["raw"]:
        u, v, w = r1 - h["bias_u"], r2 - h["bias_v"], r3 - h["bias_w"]
        out.append(complex((2 * u - v - w) / 3.0, (v - w) / math.sqrt(3.0)))
    return np.array(out)


def unwrap(ang):
    th, prev, turns = [], None, 0
    for a in ang:
        a = a / 65536.0
        if prev is not None:
            if a - prev < -0.5:
                turns += 1
            elif a - prev > 0.5:
                turns -= 1
        prev = a
        th.append(2 * math.pi * (a + turns))
    return np.array(th)


def leg_voltages(cap, lut, n_idx):
    """Leg voltages (U, V, W) about the mid-point, volts, for the compare values ISR0 wrote in record n_idx."""
    idx = ((cap["ang"][n_idx] + cap["lead"][n_idx]) & 0xFFFF) >> 8
    d = cap["duty"][n_idx]
    du = (lut[(idx + 171) & 0xFF] * d) >> 8
    dv = (lut[idx] * d) >> 8
    dw = (lut[(idx + 85) & 0xFF] * d) >> 8
    k = cap["vdc"] / COUNTER_MAX
    return (du * k, dv * k, dw * k)


def phase_voltages(cap, lut, n_idx, perm):
    """The leg voltages placed on the current channels: out[ch] = the leg that drives channel ch."""
    legs = leg_voltages(cap, lut, n_idx)
    out = [0.0, 0.0, 0.0]
    for leg, ch in enumerate(PERMS[int(perm)]):
        out[ch] = legs[leg]
    return out


def simulate(cap, lut, p):
    """The model's current vector per record, counts, sampled at ISR1's instant."""
    th = unwrap(cap["ang"]) + p["delta"]
    n = len(th)
    w = np.empty(n)
    w[1:] = (th[1:] - th[:-1]) / T
    w[0] = w[1]
    wmean = float(np.median(w))
    meas = measured_ab(cap)
    pol, s = p["pol"], p["s"]
    i = complex(meas[0]) / (s * pol)       # amps, start from the measured current
    L, R, vdt, i0 = p["L"], p["R"], p["Vdt"], max(p["I0"], 1e-3)
    psi1 = p["psi1"]
    c5 = complex(p["c5r"], p["c5i"])
    c7 = complex(p["c7r"], p["c7i"])
    k6 = complex(p["k6r"], p["k6i"])
    k5 = complex(p.get("k5r", 0.0), p.get("k5i", 0.0))
    delay = int(p["delay"])
    # the S3 proposal's host proof: the duty's voltage scaled (vscale), and a dead-time compensation of comp_v volts
    # per channel in the direction of the current the angle predicts (comp_dq, amps in the model's rotor frame),
    # proportional inside comp_band amps
    vscale = p.get("vscale", 1.0)
    comp_v, comp_band = p.get("comp_v", 0.0), max(p.get("comp_band", 1.0), 1e-3)
    comp_dq = complex(p.get("comp_dr", 0.0), p.get("comp_di", 0.0))
    out = np.empty(n, dtype=complex)
    dt = T / SUB
    a1, a2 = A, A * A
    for k in range(n):
        src = max(0, k - delay)
        vu, vv, vw = phase_voltages(cap, lut, src, p["perm"])
        vu, vv, vw = vu * vscale, vv * vscale, vw * vscale
        if comp_v:
            ihat = comp_dq * cmath.exp(1j * th[src])          # the current the angle predicts, at ISR0's write
            vu += comp_v * max(-1.0, min(1.0, ihat.real / comp_band))
            vv += comp_v * max(-1.0, min(1.0, (ihat * a2).real / comp_band))    # channels as iv, iw below
            vw += comp_v * max(-1.0, min(1.0, (ihat * a1).real / comp_band))
        th0 = th[k] - wmean * T * SAMPLE_FRAC     # the angle at the start of this period
        sampled = None
        for j in range(SUB):
            t_ang = th0 + wmean * dt * (j + 0.5)
            iu = i.real
            iv = (i * a2).real          # i_k = Re(i a^-k)
            iw = (i * a1).real
            gu = max(-1.0, min(1.0, iu / i0))
            gv = max(-1.0, min(1.0, iv / i0))
            gw = max(-1.0, min(1.0, iw / i0))
            v = (2.0 / 3.0) * ((vu - vdt * gu) + (vv - vdt * gv) * a1 + (vw - vdt * gw) * a2)
            ej = cmath.exp(1j * t_ang)
            e = wmean * (psi1 * 1j * ej + c5 * cmath.exp(-5j * t_ang) + c7 * cmath.exp(7j * t_ang))
            if k6:
                e += k6 * abs(i) * wmean * ej * cmath.exp(6j * t_ang)   # in dq: k6 |i| w e^(j6 th)
            if k5:
                e += k5 * abs(i) * wmean * cmath.exp(-5j * t_ang)       # the load-dependent backward 5th
            i = i + dt * (v - R * i - e) / L
            if sampled is None and (j + 1) * dt >= SAMPLE_FRAC * T - 1e-12:
                sampled = i
        out[k] = (sampled if sampled is not None else i) * s * pol
    return out


def table_row(cap, cur):
    """h1_harmonics' components of a current series (counts) against the recorded angle, from SKIP on."""
    h = cap["h"]
    th = unwrap(cap["ang"])        # the harmonic frame: the recorded angle, as h1_harmonics.py
    sv = [(float(th[k]), complex(cur[k])) for k in range(SKIP, len(cur))]
    return F.harmonics(sv)


def describe(caps, lut, p, header=True):
    if header:
        print("%-34s %5s %5s | %5s %5s %5s %5s | %5s %5s %5s %5s | %6s" % (
            "capture", "erps", "duty", "Iq", "fund", "h5", "h7", "Iq'", "fund'", "h5'", "h7'", "rms e"))
    for cap in caps:
        m = measured_ab(cap)
        sim = simulate(cap, lut, p)
        rm, rs = table_row(cap, m), table_row(cap, sim)
        err = math.sqrt(float(np.mean(np.abs(m[SKIP:] - sim[SKIP:]) ** 2)))
        print("%-34s %5d %5d | %5.0f %5.0f %5.0f %5.0f | %5.0f %5.0f %5.0f %5.0f | %6.1f" % (
            cap["name"][-34:], cap["h"]["erps_start"], cap["duty"][-1], rm["iq"], rm["fund"], rm["h5"], rm["h7"],
            rs["iq"], rs["fund"], rs["h5"], rs["h7"], err))


FIT_KEYS = ["delta", "psi1", "L", "Vdt", "I0", "c5r", "c5i", "c7r", "c7i"]


def fit(caps, lut, p0, keys):
    from scipy.optimize import least_squares
    meas = [measured_ab(c)[SKIP:] for c in caps]
    scale = [1.0 / (max(5.0, float(np.sqrt(np.mean(np.abs(m) ** 2)))) * math.sqrt(len(m))) for m in meas]
    keys = keys_of(keys)

    calls = [0]

    def resid(x):
        calls[0] += 1
        if calls[0] % 25 == 0:
            print("  ... %d model evaluations (%s)" % (calls[0], ", ".join("%s %.4g" % kv for kv in zip(keys, x))),
                  flush=True)
        p = dict(p0)
        p.update(dict(zip(keys, x)))
        out = []
        for c, m, sc in zip(caps, meas, scale):
            d = (simulate(c, lut, p)[SKIP:] - m) * sc
            out.append(d.real)
            out.append(d.imag)
        return np.concatenate(out)

    x0 = [p0[k] for k in keys]
    lo = {"delta": -math.pi, "psi1": 0.005, "L": 50e-6, "Vdt": 0.0, "I0": 0.05, "R": 0.01, "k6r": -1, "k6i": -1,
          "k5r": -0.01, "k5i": -0.01}
    hi = {"delta": math.pi, "psi1": 0.03, "L": 600e-6, "Vdt": 5.0, "I0": 5.0, "R": 0.5, "k6r": 1, "k6i": 1,
          "k5r": 0.01, "k5i": 0.01}
    bl = [lo.get(k, -0.01) for k in keys]
    bh = [hi.get(k, 0.01) for k in keys]
    r = least_squares(resid, x0, bounds=(bl, bh), x_scale="jac", max_nfev=400)
    p = dict(p0)
    p.update(dict(zip(keys, r.x)))
    return p, r


def main(argv):
    sys.stdout.reconfigure(line_buffering=True)     # a long fit can be told from a hung one
    if len(argv) < 4:
        print(__doc__)
        return 2
    cmd, lut = argv[1], load_lut(argv[2])
    if cmd == "run":
        p = dict(DEFAULTS)
        p.update(json.load(open(argv[3])))
        caps = [load_capture(s) for s in argv[4:]]
        describe(caps, lut, p)
        return 0
    if cmd == "fit":
        caps = [load_capture(s) for s in argv[3:]]
        best = None
        for pol in (1.0, -1.0):
            for perm in (1, 2, 3):
                delay = 1
                p0 = dict(DEFAULTS, pol=pol, delay=delay, perm=perm)
                # the fundamental first (delta, psi1, L), then everything
                p1, r1 = fit(caps, lut, p0, ["delta", "psi1", "L"])
                print("pol %+d perm %s: fundamental fit cost %.1f (delta %.1f deg, psi1 %.4f, L %.0f uH)" % (
                    pol, PERMS[perm], r1.cost, math.degrees(p1["delta"]), p1["psi1"], p1["L"] * 1e6))
                if best is None or r1.cost < best[1].cost:
                    best = (p1, r1)
        p1 = best[0]
        print("\n== fundamental only (pol %+d, perm %s) ==" % (p1["pol"], PERMS[int(p1["perm"])]))
        describe(caps, lut, dict(p1, Vdt=0.0))
        print("\n== + dead time (Vdt, I0) ==")
        p2, r2 = fit(caps, lut, p1, ["delta", "psi1", "L", "Vdt", "I0"])
        describe(caps, lut, p2)
        print("Vdt %.2f V, I0 %.2f A, L %.0f uH, psi1 %.4f, delta %.1f deg, cost %.1f" % (
            p2["Vdt"], p2["I0"], p2["L"] * 1e6, p2["psi1"], math.degrees(p2["delta"]), r2.cost))
        print("\n== + back-EMF 5th / 7th ==")
        p3, r3 = fit(caps, lut, p2, FIT_KEYS)
        describe(caps, lut, p3)
        print("c5: E5 / E1 %.1f %% of the back-EMF (flux %.1f %%), c7: E7 / E1 %.1f %%; cost %.1f" % (
            100 * abs(complex(p3["c5r"], p3["c5i"])) / p3["psi1"], 100 * abs(complex(p3["c5r"], p3["c5i"])) / (5 * p3["psi1"]),
            100 * abs(complex(p3["c7r"], p3["c7i"])) / p3["psi1"], r3.cost))
        print("\n== + the load-dependent backward 5th k5 ==")
        p4, r4 = fit(caps, lut, p3, FIT_KEYS + ["k5r", "k5i"])
        describe(caps, lut, p4)
        print("k5 %.2e Wb/A; c5: E5 / E1 %.1f %%; cost %.1f" % (abs(complex(p4["k5r"], p4["k5i"])),
              100 * abs(complex(p4["c5r"], p4["c5i"])) / p4["psi1"], r4.cost))
        print("\n== the load-dependent 5th ALONE (no constant 5th) ==")
        p5, r5 = fit(caps, lut, dict(p2, c5r=0.0, c5i=0.0), ["delta", "psi1", "L", "Vdt", "I0", "c7r", "c7i", "k5r", "k5i"])
        describe(caps, lut, p5)
        print("k5 %.2e Wb/A, Vdt %.2f V, L %.0f uH; cost %.1f" % (abs(complex(p5["k5r"], p5["k5i"])), p5["Vdt"],
              p5["L"] * 1e6, r5.cost))
        for tag, p in (("dead", p2), ("emf", p3), ("k5", p4), ("k5only", p5)):
            json.dump(p, open("h1_model_%s.json" % tag, "w"), indent=1)
        return 0
    if cmd == "dead":
        # the dead-time stage alone, for every leg order and polarity: which one the physics picks
        caps = [load_capture(s) for s in argv[3:]]
        for pol in (1.0, -1.0):
            for perm in (1, 2, 3):
                p0 = dict(DEFAULTS, pol=pol, perm=perm, delay=1)
                p1, _ = fit(caps, lut, p0, ["delta", "psi1", "L"])
                p2, r2 = fit(caps, lut, p1, ["delta", "psi1", "L", "Vdt", "I0"])
                print("pol %+d perm %s: cost %.1f; Vdt %.2f V, I0 %.2f A, L %.0f uH, psi1 %.4f, delta %.1f deg" % (
                    pol, PERMS[perm], r2.cost, p2["Vdt"], p2["I0"], p2["L"] * 1e6, p2["psi1"],
                    math.degrees(p2["delta"])))
                describe(caps, lut, p2)
        return 0
    if cmd == "comp":
        # h1_model.py comp LUT PARAMS.json CAPTURE...: today's fitted model against dead-time compensation at the same
        # current (the duty's voltage scaled until the model's Iq matches the measured one): (1) ideal (Vdt 0), (2)
        # the proposal's form: comp_v = Vdt, the sign from the angle, a band of 0.2 |I| + 0.6 A
        p = dict(DEFAULTS)
        p.update(json.load(open(argv[3])))
        caps = [load_capture(s) for s in argv[4:]]
        print("%-34s %5s | %5s %5s %5s | %-22s | %5s %5s %5s %5s | %5s %5s %5s %5s" % (
            "capture", "erps", "Iq", "h5", "h7", "today's model Iq/h5/h7", "vsc", "Iq", "h5", "h7",
            "vsc", "Iq", "h5", "h7"))
        for cap in caps:
            rm = table_row(cap, measured_ab(cap))
            base = simulate(cap, lut, p)
            rb = table_row(cap, base)
            row = []
            for variant in ("ideal", "angle"):
                q = dict(p)
                if variant == "ideal":
                    q["Vdt"] = 0.0
                lo, hi = 0.0, 1.0
                if variant == "angle":
                    # the direction from the ideal run at the same current (fixed: taking it from the run itself is
                    # a positive feedback and the bisection does not converge)
                    th = unwrap(cap["ang"]) + q["delta"]
                    dq = complex(np.mean(ideal_cur[SKIP:] / (q["s"] * q["pol"]) * np.exp(-1j * th[SKIP:])))
                    q.update(comp_v=q["Vdt"], comp_band=0.2 * abs(dq) + 0.6, comp_dr=dq.real, comp_di=dq.imag)
                for it in range(12):            # bisection on the voltage scale for the measured Iq
                    q["vscale"] = 0.5 * (lo + hi)
                    cur = simulate(cap, lut, q)
                    r = table_row(cap, cur)
                    # signed: Iq falls monotonically with the voltage (driving is negative here; at no voltage the
                    # back-EMF drives a positive, braking current)
                    if (r["iq"] - rm["iq"]) * math.copysign(1.0, rm["iq"]) > 0:
                        hi = q["vscale"]
                    else:
                        lo = q["vscale"]
                if variant == "ideal":
                    ideal_cur = cur
                row.append((q["vscale"], r))
            print("%-34s %5d | %5.0f %5.0f %5.0f | %5.0f %5.0f %5.0f       | %5.2f %5.0f %5.0f %5.0f | %5.2f %5.0f %5.0f %5.0f" % (
                cap["name"][-34:], cap["h"]["erps_start"], rm["iq"], rm["h5"], rm["h7"], rb["iq"], rb["h5"], rb["h7"],
                row[0][0], row[0][1]["iq"], row[0][1]["h5"], row[0][1]["h7"],
                row[1][0], row[1][1]["iq"], row[1][1]["h5"], row[1][1]["h7"]))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
