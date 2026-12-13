#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fit_stop.py - the fit at the stop (research/foc/stand-session-measurements-2026-12-12.md section 7; the motor
session's answers of 2026-12-12 22:50): the motor's R, L and flux from Currents cards (recipe 6, PWM-RAW), with PASS /
OUTSIDE against the stand plan's bands.

    python3 -I fit_stop.py SOURCE... [--gains G.json] [--gains-out G.json] [--moments M.csv] [--free-a A] [--alike CARDS]

SOURCE, any of:
  - a dump folder (dump_ride.sh's: flash.bin, ram.bin): every Currents block in its area, oldest first;
  - a recording of the library (research/recordings/<day>_s<session>_i<index>_<card>/, made by add_dump.py): that block,
    taken from the dump the library keeps for it (dumps/<dump>/flash.bin.xz), by its key (session, index, crc);
  - a file: a region or an area image (rec_decode.py's), or a 64 kB flash.bin.
Each block's two windows are its MOMENTS 1 and 2. A window is named s<session>_i<index>.<moment> (a name already
taken by an earlier source gets that source's number in front: 2:s5_i1.1).

PER WINDOW [calc, on the firmware's frame as replay.c reads it]:
  - the currents: i = -(reading - zero) / (25 x gain) A, Clarke as motor.c (replay.c), the sum of the three;
  - the speed: a parabola through the recorded angle (unwrapped) over the 256 records: its mean and its slope;
    SLOPE when the speed changes by more than 5 % across the window: such a window is LEFT OUT of every fit;
  - the duty: a window whose lead's records average over 218 is LEFT OUT (DUTY ... OVER 218); one with only some
    records over it is kept and said: there one phase's low-side window around the sample is under 5 us and its reading
    not sound (research/foc/clarke-high-duty-today-2026-12-12.md; 218 is a calculation, the real window not measured);
  - the turns the window holds: under one (HALF) it is left out of the fits unless --gains is given (a channel's gain
    does not average out over part of a turn);
  - the dq current in the recorded frame (the angle + the speed x 26 us): its mean and its slope over ALL 256 records;
    the voltage at the records that hold a lead (553: 54-128 and 149-223): duty x bus x 0.0021477 at the angle + the lead
    + 1/3 turn, less the speed x 1.5 cycles (79 us), in the same frame; its mean. (The current over the lead's stretches
    alone, 3.9 ms each, does not average the dead time's 6th harmonic: about 0.8 A of ripple at 40 erps, under one of its
    periods in a stretch; the commanded voltage has no such ripple.) The two stretches' voltages must agree within 0.1 V
    (row: the voltage steady), else the lead or the duty moved inside the window and the window is left out;
THE MOTOR (V = (R + j w L) I + L dI/dt + j w psi e^(j delta) + D I/|I|; D the dead time's fundamental):
  - THE FLUX (section 7's pair of free windows, |I| under --free-a, default 3 A, speeds at least 30 % apart):
    (|E2| - |E1|) / (w2 - w1), E = V - (R + j w L) I - L dI/dt with R and L the fit's (iterated): the bare |V| of the
    section's formula leaves R I and w L I in (about 3 % of the flux at 5 A free current, 100 erps);
  - R AND L (section 7's pairs: two LOADED windows, |I| at least --free-a, within 5 % of one speed, the currents at
    least 2 A apart; a free window's dead time does not cancel against a loaded one's: 81 mOhm / 295 uH for 68 / 210 on
    the model with 1 A and 4 A):
    Z = (V2' - V1') / (I2 - I1), V' = V - L dI/dt - j w psi e^(j delta) (each at its own speed); R = Re Z, L = Im Z / w.
    The dead time does not cancel when the two currents point a little apart: D dphi lies along d, and divided by a
    q-axis dI it lands in Im Z, so L is off by about D dphi / (w dI): on the model +40 uH at 40 erps (2.3 degrees), -6 uH
    at 100. R is not touched. Take L from pairs at 100 erps or more; a pair at 40 erps gives R. (Taking D I/|I| out of
    each pair, D the check's, over-corrects: the dead time follows the phase currents' ripple too: L 169 uH at 100 erps);
  - THE CHECK: every usable window in one linear least squares for R, L, psi e^(j delta) and D.
  JUDGED (the second version, 2026-12-13, after the FOC expert's review, section 8, and an independent critic):
    R BY THE CHECK; L BY THE PAIRS at 80 erps or more (the check when there is no such pair). On the model: a steady
    Id in both windows of a pair moves the pair's L 247 / 204 / 159 / 121 uH (Id +1 / 0 / -1 / -2 A, 100 erps, true
    210) and its R up to 87 mOhm; the check's L moves little with Id (183-193) but carries its own bias, which depends
    on the cards (183 on runs 1-3, 212 on the four stand cards, 230 with 40-erps cards: -13 to +10 %), its R within 8
    mOhm. Neither L is better than about 15 % at the stop: when the pairs' L and the check's differ by more than 12 %
    a NOTE says L is not firm and prints both. The pairs' currents' angles (33-degree frame) are printed; on the model
    they do not predict a pair's error (Id 0: 5.6 degrees apart, L 204; Id -1 A: 1.1 degrees, L 159).
ROWS (the bands are SANITY bands: a row OUTSIDE says the recording chain or the data is wrong, not that the motor is):
the angle rises in each window (erps over 0); its currents turn with the angle (fitted as the sequence with the
angle and the one against it: more against is a phase order or a channel wrong); the voltage steady; the readings' sum (mean under 0.5 A, largest under 3 A, each window); the two windows of a card (duty within 1
step, |I| within 0.3 A); the flux 14.0-16.0 mWb; R 40-95 mOhm; L 140-290 uH; the signs (Im Z over 0; a loaded window's
Iq over 0 and |Id| under half of it, in the nominal 33-degree frame); the check's R, L, flux in the same bands. Reported:
the dead time plus R i at each free window (|V| - w psi), the frame's error (delta - 33 deg), D; per window its residual
against the check's model (|V - model|). THE TWO MOMENTS: judged only for the cards named with --alike (repeats by
plan, e.g. --alike s31_i1,s31_i4; a name as the table prints it, 2:s5_i1 included); for the others their difference is printed, not judged (the session's runs 2-8 change
the brake between the moments on purpose).
--gains G.json: {"gains": [u, v, w]} the channels' gains, from earlier cards (--gains-out writes them: each loaded
whole-turn window's three readings fitted as a sinusoid in the recorded angle; their amplitudes, the mean made 1).
--moments M.csv: the moments as called (columns recording, moment, imot_A, ibat_A, volts; recording as above, e.g.
s12_i3): a CROSS-CHECK only, never an input: the called volts (a METER at the controller's input: the display's figure
comes from this controller, and the battery's terminals sit a wire's drop away) against the window's bus (more than 0.3 V
apart: CHECK THE BUS; on the model a bus 0.5 V low moves R from 68 to 86 mOhm silently), the called battery current against
1.5 Re(V conj I) / bus.
Exit 0: every row PASS; 1: a row OUTSIDE or a row that cannot run (it says why); 2: no source read.
Every figure is [calc] on the recorded data and the firmware's frame; the bands are the stand plan's."""
import csv
import cmath
import json
import lzma
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "diag"))
import replay as RP         # noqa: E402
import rec_decode as D      # noqa: E402

PWM_T = 1.0 / 19047.6
SAMPLE_FRAC = 0.5
V_PER_DUTY_PER_V = 0.105236922 / 49.0       # l1w.c frames_init on the firmware's table (the section's 0.0021477)
IDX_TO_V = 1.0 / 3.0
COUNTS_PER_A = 25.0
NOMINAL_FRAME = math.radians(33.0)
BANDS = {"flux": (14.0e-3, 16.0e-3, "mWb", 1e3, 2), "R": (0.040, 0.095, "mOhm", 1e3, 1), "L": (140e-6, 290e-6, "uH", 1e6, 1)}
SLOPE_MAX = 0.05
PAIR_SPEED = 0.05
PAIR_DI = 2.0
FLUX_SPEED = 1.30
L_ERPS = 80.0                               # L from the pairs at this speed or more (the dead time biases it below)
DUTY_SOUND = 218                            # above it one phase's reading is not sound (research/f2b-2026-12-11.md:104, a calculation)
TWO_SPEED_RATIO, TWO_SPEED_DI = 1.9, 1.0    # the two-speed L: the speeds' ratio at least (100 / 200 with 2 % slack), the currents' match (A)
FLASH0 = 0x10001000


# ---- the sources
def blocks_of(img_bytes, base=None):
    img, why = D.locate(img_bytes, base)
    if img is None:
        raise ValueError(why)
    ar, why = D.area(img)
    if ar is None:
        raise ValueError(why)
    return [h for h in D.walk(img, ar["epoch"])[0] if D.name(h) == "PWM-RAW"]


def region_of_flash(flash):
    return flash[D.REGION_BASE - FLASH0:D.REGION_BASE - FLASH0 + D.REGION_LEN]


def read_source(path):
    """[(name, header)] of the Currents blocks a source holds"""
    if os.path.isdir(path) and os.path.exists(os.path.join(path, "flash.bin")):
        hs = blocks_of(region_of_flash(open(os.path.join(path, "flash.bin"), "rb").read()))
    elif os.path.isdir(path) and os.path.exists(os.path.join(path, "meta.json")):
        a = json.load(open(os.path.join(path, "meta.json")))["auto"]
        fx = os.path.join(os.path.dirname(os.path.abspath(path)), "dumps", a["dump"], "flash.bin.xz")
        if not os.path.exists(fx):
            raise ValueError("the library keeps no dump %s (%s)" % (a["dump"], fx))
        hs = [h for h in blocks_of(region_of_flash(lzma.decompress(open(fx, "rb").read())))
              if [h["session"], h["index"], h["crc"]] == a["key"]]
        if not hs:
            raise ValueError("no Currents block with the key %s in %s" % (a["key"], fx))
    elif os.path.isfile(path):
        b = open(path, "rb").read()
        hs = blocks_of(region_of_flash(b) if len(b) == 0x10000 else b)
    else:
        raise ValueError("neither a dump folder, a recording of the library nor a file")
    for h in hs:
        bad = D.form_problems(h)
        if bad:
            raise ValueError("s%d_i%d: the block's form: %s" % (h["session"], h["index"], bad))
    return [("s%d_i%d" % (h["session"], h["index"]), h) for h in hs]


# ---- a window
def window(name, rows, gains):
    t = np.arange(len(rows)) * PWM_T
    ang = np.array([r[8] for r in rows], dtype=float)
    unwrapped = np.concatenate(([0.0], np.cumsum(((np.diff(ang) + 32768) % 65536) - 32768))) * 2 * math.pi / 65536 + ang[0] * 2 * math.pi / 65536
    c2, c1, _ = np.polyfit(t, unwrapped, 2)
    w_t = c1 + 2 * c2 * t                       # rad/s, at each record
    w_mean = float(np.mean(w_t))
    acc = 2 * c2
    span = abs(acc) * t[-1] / abs(w_mean) if w_mean else float("inf")
    turns = abs(w_mean) * len(rows) * PWM_T / (2 * math.pi)
    cur = np.array([[-(r[2 + k] - r[5 + k]) / (COUNTS_PER_A * gains[k]) for k in range(3)] for r in rows])
    s = cur.sum(axis=1)
    ab = (2 * cur[:, 0] - cur[:, 1] - cur[:, 2]) / 3 + 1j * (cur[:, 1] - cur[:, 2]) / math.sqrt(3)
    th = unwrapped + w_t * SAMPLE_FRAC * PWM_T
    idq = ab * np.exp(-1j * th)
    lead = np.array([r[10] for r in rows], dtype=float)
    k = lead >= 0
    W = {"name": name, "erps": w_mean / (2 * math.pi), "w": w_mean, "slope": span, "turns": turns,
         "sum_mean": float(np.mean(np.abs(s))), "sum_max": float(np.max(np.abs(s))),
         "I_all": complex(np.mean(idq)), "duty": float(np.mean([r[9] for r in rows])), "vbus": float(rows[0][11]),
         "n_lead": int(np.sum(k)), "ab": ab, "th": th, "raw": np.array([[r[2], r[3], r[4]] for r in rows], dtype=float)}
    X = np.column_stack([np.exp(1j * th), np.exp(-1j * th)])        # the current as a sequence with the angle and against it
    (fw, bw), *_ = np.linalg.lstsq(X, ab, rcond=None)
    W["fw"], W["bw"] = abs(fw), abs(bw)
    if W["n_lead"] < 20:
        W["V"] = None
        return W
    duty = np.array([r[9] for r in rows], dtype=float)[k]
    W["duty_lead"], W["duty_over"] = float(np.mean(duty)), float(np.mean(duty > DUTY_SOUND))
    vpd = V_PER_DUTY_PER_V * np.array([r[11] for r in rows])[k]
    chi = 2 * math.pi * ((ang[k] + lead[k]) / 65536.0 + IDX_TO_V) - (th[k] + w_t[k] * (1.5 - SAMPLE_FRAC) * PWM_T)
    v = duty * vpd * np.exp(1j * chi)
    W["V"] = complex(np.mean(v))
    half = np.flatnonzero(k)
    cut = half[np.argmax(np.diff(half))] if len(half) > 1 and np.max(np.diff(half)) > 1 else half[len(half) // 2]
    W["V_spread"] = abs(np.mean(v[half <= cut]) - np.mean(v[half > cut])) if np.any(half > cut) else 0.0
    W["I"] = complex(np.mean(idq))
    W["dI"] = complex(np.polyfit(t, idq.real, 1)[0] + 1j * np.polyfit(t, idq.imag, 1)[0])     # A/s
    W["wv"] = w_mean
    return W


# ---- the motor
def joint(ws):
    """R, L, psi e^(j delta), D by least squares over the windows (each two real equations)"""
    A, b = [], []
    for W in ws:
        I, w, dI = W["I"], W["wv"], W["dI"]
        u = I / abs(I) if abs(I) > 1e-6 else 0j
        # j w (psi_r + j psi_i) = -w psi_i + j w psi_r
        A.append([I.real, (1j * w * I + dI).real, 0.0, -w, u.real])
        A.append([I.imag, (1j * w * I + dI).imag, w, 0.0, u.imag])
        b += [W["V"].real, W["V"].imag]
    sol, *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
    R, L, pr, pi, Dt = (float(x) for x in sol)
    return {"R": R, "L": L, "psi_c": complex(pr, pi), "D": Dt}


def emf(W, R, L):
    return W["V"] - (R + 1j * W["wv"] * L) * W["I"] - L * W["dI"]


def pairs_RL(ws, L, psi_c):
    out = []
    for i in range(len(ws)):
        for j in range(i + 1, len(ws)):
            a, b = ws[i], ws[j]
            if abs(a["wv"] - b["wv"]) > PAIR_SPEED * max(abs(a["wv"]), abs(b["wv"])) or abs(b["I"] - a["I"]) < PAIR_DI:
                continue
            va = a["V"] - L * a["dI"] - 1j * a["wv"] * psi_c
            vb = b["V"] - L * b["dI"] - 1j * b["wv"] * psi_c
            Z = (vb - va) / (b["I"] - a["I"])
            wm = (a["wv"] + b["wv"]) / 2
            out.append({"a": a["name"], "b": b["name"], "Z": Z, "R": Z.real, "L": Z.imag / wm, "dV": abs(vb - va), "dI": abs(b["I"] - a["I"]),
                        "erps": abs(wm) / (2 * math.pi)})
    return out


def two_speed_L(pr, named):
    """the FOC expert's L, robust to a steady Id (their note of 2026-12-13): two pairs at speeds TWO_SPEED_RATIO or more
    apart whose two currents match (each within TWO_SPEED_DI, in either order): L = (Im Z_hi - Im Z_lo) / (w_hi - w_lo).
    A steady Id adds the same to both pairs' Im Z, so the difference takes it out. Returns (best or None, why not)"""
    best, why = None, "no two pairs %.1f times apart in speed" % TWO_SPEED_RATIO
    for i in range(len(pr)):
        for j in range(len(pr)):
            p, q = pr[i], pr[j]
            if q["erps"] < TWO_SPEED_RATIO * p["erps"] or q["erps"] <= p["erps"]:
                continue
            ia, ib = named[p["a"]]["I"], named[p["b"]]["I"]
            ja, jb = named[q["a"]]["I"], named[q["b"]]["I"]
            off = min(max(abs(ia - ja), abs(ib - jb)), max(abs(ia - jb), abs(ib - ja)))
            if off > TWO_SPEED_DI:
                if best is None:
                    why = "the pairs %s / %s (%.0f erps) and %s / %s (%.0f erps): their currents %.2f A apart (bound %.2f A)" % (
                        p["a"], p["b"], p["erps"], q["a"], q["b"], q["erps"], off, TWO_SPEED_DI)
                continue
            L2 = (q["Z"].imag - p["Z"].imag) / (2 * math.pi * (q["erps"] - p["erps"]))
            if best is None or q["erps"] - p["erps"] > best["hi"]["erps"] - best["lo"]["erps"]:      # the widest spread
                best = {"L": L2, "lo": p, "hi": q, "off": off}
    return best, why


def pairs_flux(free, R, L):
    out = []
    for i in range(len(free)):
        for j in range(len(free)):
            a, b = free[i], free[j]
            if abs(b["wv"]) < FLUX_SPEED * abs(a["wv"]):
                continue
            ea, eb = emf(a, R, L), emf(b, R, L)
            out.append({"a": a["name"], "b": b["name"], "psi": (abs(eb) - abs(ea)) / (abs(b["wv"]) - abs(a["wv"])),
                        "bare": (abs(b["V"]) - abs(a["V"])) / (abs(b["wv"]) - abs(a["wv"]))})
    return out


def gains_from(ws):
    """the channels' gains, the mean made 1, from loaded whole-turn windows"""
    amps, used = [], []
    for W in ws:
        if W["turns"] < 1 or W["slope"] > SLOPE_MAX or abs(W["I_all"]) < 3:
            continue
        X = np.column_stack([np.ones(len(W["th"])), np.cos(W["th"]), np.sin(W["th"])])
        a = []
        for k in range(3):
            c, *_ = np.linalg.lstsq(X, W["raw"][:, k], rcond=None)
            a.append(math.hypot(c[1], c[2]))
        amps.append(np.array(a) / np.mean(a))
        used.append(W["name"])
    if not amps:
        return None, used
    g = np.mean(amps, axis=0)
    return [float(x) for x in g / np.mean(g)], used


def band(key, x):
    lo, hi, unit, k, dec = BANDS[key]
    return ("PASS" if lo <= x <= hi else "OUTSIDE"), "%.*f %s (band %.0f-%.0f)" % (dec, x * k, unit, lo * k, hi * k)


def main(argv):
    args, gains, gains_out, moments, free_a, alike = [], [1.0, 1.0, 1.0], None, None, 3.0, set()
    given = False
    it = iter(argv[1:])
    for a in it:
        if a == "--gains":
            gains = json.load(open(next(it)))["gains"]; given = True
        elif a == "--gains-out":
            gains_out = next(it)
        elif a == "--moments":
            moments = next(it)
        elif a == "--free-a":
            free_a = float(next(it))
        elif a == "--alike":
            alike |= {x.strip() for x in next(it).split(",") if x.strip()}
        elif a.startswith("-"):
            print(__doc__); return 2
        else:
            args.append(a)
    if not args:
        print(__doc__); return 2
    ws, taken = [], set()
    for n_src, p in enumerate(args, 1):
        try:
            for name, h in read_source(p):
                if name in taken:
                    name = "%d:%s" % (n_src, name)
                taken.add(name)
                rows = RP.rows_of(h)
                for k in sorted({r[0] for r in rows}):
                    ws.append(window("%s.%d" % (name, k + 1), [r for r in rows if r[0] == k], gains))
        except (ValueError, OSError) as e:
            print("fit_stop: %s: %s" % (p, e)); return 2
    if not ws:
        print("fit_stop: no Currents window in %s" % ", ".join(args)); return 2
    rows = []                                   # (verdict, what, figure)

    def row(v, what, fig):
        rows.append((v, what, fig))

    usable = []
    for W in ws:
        why = []
        if W["V"] is None:
            why.append("no lead")
        if W["slope"] > SLOPE_MAX:
            why.append("SLOPE")
        if W["V"] is not None and W["V_spread"] > 0.1:
            why.append("VOLTAGE MOVED")
        if W["turns"] < 1 and not given:
            why.append("HALF (no --gains)")
        if W["V"] is not None and W["duty_lead"] > DUTY_SOUND:
            why.append("DUTY %.0f OVER %d (the lead's records' mean: one phase's low-side window too short, its reading not sound)"
                       % (W["duty_lead"], DUTY_SOUND))
        elif W["V"] is not None and W["duty_over"] > 0:
            print("  %s: %.0f %% of the lead's records over duty %d (the mean %.0f): kept; one phase's reading may be unsound there"
                  % (W["name"], 100 * W["duty_over"], DUTY_SOUND, W["duty_lead"]))
        W["use"] = not why
        W["why"] = why
        if W["use"]:
            usable.append(W)
        if W["V"] is not None and W["slope"] <= SLOPE_MAX:
            row("PASS" if W["V_spread"] <= 0.1 else "OUTSIDE", "the voltage steady in %s" % W["name"],
                "its two stretches %.3f V apart (within 0.1)" % W["V_spread"])
        if max(W["fw"], W["bw"]) >= 1.0 and W["turns"] >= 0.5:
            row("PASS" if W["fw"] > W["bw"] else "OUTSIDE", "the signs: %s's currents turn with the angle" % W["name"],
                "%.2f A with it, %.2f A against it (more against: the phase order or a channel is wrong)" % (W["fw"], W["bw"]))
        row("PASS" if W["erps"] > 0 else "OUTSIDE", "the signs: %s's angle rises" % W["name"],
            "%.1f erps (under assist the motor turns forward: a falling angle is a sign or a phase order wrong)" % W["erps"])
        ok = W["sum_mean"] < 0.5 and W["sum_max"] < 3.0
        row("PASS" if ok else "OUTSIDE", "the readings' sum, %s" % W["name"], "mean %.2f A, largest %.2f A (under 0.5 / 3)" % (W["sum_mean"], W["sum_max"]))
    # the two windows of a card
    by = {}
    for W in ws:
        by.setdefault(W["name"].rsplit(".", 1)[0], []).append(W)
    notes = []
    for n, pair in by.items():
        if len(pair) == 2 and all(W["slope"] <= SLOPE_MAX for W in pair):
            dd, di = abs(pair[0]["duty"] - pair[1]["duty"]), abs(abs(pair[0]["I_all"]) - abs(pair[1]["I_all"]))
            if n in alike:
                row("PASS" if dd <= 1 and di <= 0.3 else "OUTSIDE", "the two moments of %s (a repeat: --alike)" % n,
                    "duty %.2f steps, |I| %.2f A apart (within 1 / 0.3)" % (dd, di))
            else:
                notes.append("  the two moments of %s: duty %.2f steps, |I| %.2f A apart (not named --alike: reported, not judged)" % (n, dd, di))
        elif n in alike:
            row("CANNOT RUN", "the two moments of %s (a repeat: --alike)" % n, "%d window(s), %s" % (
                len(pair), "one over the slope limit" if len(pair) == 2 else "not two"))
    unknown = sorted(a for a in alike if a not in by)
    for a in unknown:
        row("CANNOT RUN", "the two moments of %s (--alike)" % a, "no such card among the sources")
    if gains_out:
        g, used = gains_from(ws)
        if g is None:
            row("CANNOT RUN", "the channels' gains", "no loaded (3 A or more) whole-turn window without a slope")
        else:
            json.dump({"gains": g, "from": used}, open(gains_out, "w"), indent=1)
            print("  the channels' gains (u, v, w) from %s: %.4f %.4f %.4f -> %s" % (", ".join(used), g[0], g[1], g[2], gains_out))
    if len(usable) < 3:
        row("CANNOT RUN", "the motor's fit", "%d usable windows (3 at least: two free speeds and a load)" % len(usable))
    else:
        J = joint(usable)
        R, L, psi_c = J["R"], J["L"], J["psi_c"]
        free = [W for W in usable if abs(W["I"]) < free_a]
        fl, pr = [], []
        for _ in range(8):                      # the pairs, with the check's R, L and psi in their corrections
            fl = pairs_flux(free, R, L)
            pr = pairs_RL([W for W in usable if abs(W["I"]) >= free_a], L, psi_c)
            if pr:
                pl = [p for p in pr if p["erps"] >= L_ERPS] or pr
                R, L = float(np.median([p["R"] for p in pr])), float(np.median([p["L"] for p in pl]))
            if fl:
                psi_c = float(np.median([f["psi"] for f in fl])) * psi_c / abs(psi_c)
        for f in fl:
            print("  the flux from %s and %s: %.2f mWb (the bare |V| difference: %.2f)" % (f["a"], f["b"], f["psi"] * 1e3, f["bare"] * 1e3))
        named = {W["name"]: W for W in usable}
        for p in pr:
            fa, fb = (math.degrees(cmath.phase(named[x]["I"] * cmath.exp(-1j * NOMINAL_FRAME))) for x in (p["a"], p["b"]))
            print("  the pair %s / %s: |dV| %.2f V (%.1f duty steps), |dI| %.2f A: R %.1f mOhm, L %.1f uH, Im Z %.4f;"
                  " the currents at %.1f / %.1f deg (33-degree frame, %.1f apart)"
                  % (p["a"], p["b"], p["dV"], p["dV"] / (V_PER_DUTY_PER_V * 49), p["dI"], p["R"] * 1e3, p["L"] * 1e6, p["Z"].imag,
                     fa, fb, abs(fa - fb)))
            db = named[p["b"]]["vbus"] - named[p["a"]]["vbus"]
            if abs(db) > 0.3:
                print("    the bus moved %+.1f V between the pair's windows (%.1f / %.1f V): each window's voltage is taken at its own"
                      " bus; check moments.csv's volts for both" % (db, named[p["a"]]["vbus"], named[p["b"]]["vbus"]))
        if fl:
            v, fig = band("flux", float(np.median([f["psi"] for f in fl])))
            row(v, "the flux (section 7: two free windows)", fig)
        else:
            row("CANNOT RUN", "the flux", "no two free windows (|I| under %.1f A) with speeds 30 %% apart" % free_a)
        if pr:
            print("  the pairs' median (a cross-check): R %.1f mOhm (all %d), L %.1f uH (%s)" % (
                R * 1e3, len(pr), L * 1e6, "the %d at %.0f erps or more" % (len(pl), L_ERPS) if pl is not pr or pr[0]["erps"] >= L_ERPS
                else "ALL %d UNDER %.0f erps: high by the dead time" % (len(pr), L_ERPS)))
            ts, why = two_speed_L(pr, named)
            if ts:
                print("  L at two speeds (a steady Id taken out; REPORTED, not judged: the dead time's term cancels only as far as the"
                      " two pairs' currents match in ANGLE, about -20 %% for 0.2 A of Id between them at 5 A on the model): %.1f uH, from"
                      " %s / %s (%.0f erps) and %s / %s (%.0f erps), their currents within %.2f A" % (ts["L"] * 1e6, ts["lo"]["a"], ts["lo"]["b"], ts["lo"]["erps"],
                                                                        ts["hi"]["a"], ts["hi"]["b"], ts["hi"]["erps"], ts["off"]))
            else:
                print("  L at two speeds: NOT TAKEN: %s" % why)
            if abs(L - J["L"]) > 0.12 * abs(J["L"]):
                print("  NOTE: L IS NOT FIRM: the pairs' %.1f uH (judged) and the check's %.1f differ by %.0f %%. A steady Id moves a pair's L"
                      " (on the model about -50 uH a -1 A); the check carries a bias that depends on the cards (-13 to +10 %% on the"
                      " model). Take L after run 4." % (L * 1e6, J["L"] * 1e6, 100 * abs(L - J["L"]) / abs(J["L"])))
            row("PASS" if all(p["Z"].imag > 0 for p in pr) else "OUTSIDE", "the signs: Im Z over 0", ", ".join("%.4f" % p["Z"].imag for p in pr))
        else:
            print("  no pair (two loaded windows within 5 % of one speed, currents 2 A apart): the check alone")
        for W in usable:
            if abs(W["I"]) >= free_a:
                I33 = W["I"] * cmath.exp(-1j * NOMINAL_FRAME)
                row("PASS" if I33.imag > 0 and abs(I33.real) < I33.imag / 2 else "OUTSIDE", "the signs: %s's current, the 33-degree frame" % W["name"],
                    "Iq %.2f A, Id %.2f A" % (I33.imag, I33.real))
        v, fig = band("flux", abs(J["psi_c"]))
        row(v, "the check: flux, every usable window", fig)
        v, fig = band("R", J["R"])
        row(v, "R (the check: every usable window)", fig)
        if pr:
            v, fig = band("L", L)
            row(v, "L (the pairs at %.0f erps or more, median of %d)" % (L_ERPS, len(pl)) if pl is not pr or pr[0]["erps"] >= L_ERPS
                else "L (the pairs, median of %d, ALL UNDER %.0f erps: high by the dead time)" % (len(pr), L_ERPS), fig)
        else:
            v, fig = band("L", J["L"])
            row(v, "L (the check: no pair)", fig)
        for W in ws:
            if W["V"] is not None:
                W["resid"] = abs(W["V"] - ((J["R"] + 1j * W["wv"] * J["L"]) * W["I"] + J["L"] * W["dI"] + 1j * W["wv"] * J["psi_c"]
                                           + (J["D"] * W["I"] / abs(W["I"]) if abs(W["I"]) > 1e-6 else 0)))
        for W in free:
            print("  the dead time + R i at %s: %.2f V (|V| - w psi; reported, 1.5-3.5 V expected)" % (W["name"], abs(W["V"]) - abs(W["wv"]) * abs(psi_c)))
        print("  the frame's error: %.1f deg (delta %.1f less the nominal 33); the dead time's fundamental D %.2f V"
              % (math.degrees(cmath.phase(J["psi_c"])) - 33.0, math.degrees(cmath.phase(J["psi_c"])), J["D"]))
    if moments:
        named = {W["name"]: W for W in ws}
        for m in csv.DictReader(open(moments)):
            W = named.get("%s.%s" % (m["recording"].strip(), m["moment"].strip()))
            if W is None:
                print("  moments: %s moment %s: no such window" % (m["recording"], m["moment"])); continue
            parts = []
            if m.get("volts", "").strip():
                dv = float(m["volts"]) - W["vbus"]
                parts.append("volts %.1f against the window's bus %.1f (%s)" % (float(m["volts"]), W["vbus"],
                             "CHECK THE BUS: %.1f V apart, R moves about 35 mOhm a volt" % dv if abs(dv) > 0.3 else "agree within 0.3 V"))
            if m.get("ibat_A", "").strip() and W["V"] is not None:
                ib = 1.5 * (W["V"] * W["I"].conjugate()).real / W["vbus"]
                parts.append("ibat %.1f A called, %.1f A from 1.5 Re(V I*) / bus" % (float(m["ibat_A"]), ib))
            if m.get("imot_A", "").strip():
                parts.append("imot %.1f A called, |I| %.1f A" % (float(m["imot_A"]), abs(W["I_all"])))
            print("  moments: %s: %s" % (W["name"], "; ".join(parts) or "nothing called"))
    print("fit_stop: %d windows%s" % (len(ws), "; the channels' gains %s (given)" % gains if given else ""))
    print("  %-12s %7s %6s %5s %6s %6s %7s %7s %7s %7s %7s  %s" % ("window", "erps", "slope", "turns", "duty", "bus V", "|I| A", "Iq33 A",
                                                               "Id33 A", "|V| V", "resid V", "use"))
    for W in ws:
        I33 = (W["I"] if W["V"] is not None else W["I_all"]) * cmath.exp(-1j * NOMINAL_FRAME)
        print("  %-12s %7.1f %5.1f%% %5.2f %6.1f %6.2f %7.2f %7.2f %7.2f %7s %7s  %s" % (
            W["name"], W["erps"], 100 * W["slope"], W["turns"], W["duty"], W["vbus"], abs(I33), I33.imag, I33.real,
            "%.2f" % abs(W["V"]) if W["V"] is not None else "-", "%.3f" % W["resid"] if "resid" in W else "-",
            "yes" if W["use"] else ", ".join(W["why"])))
    for n in notes:
        print(n)
    print("fit_stop: the rows")
    for v, what, fig in rows:
        print("  %-10s %s: %s" % (v, what, fig))
    bad = [r for r in rows if r[0] != "PASS"]
    print("fit_stop: %s" % ("ALL PASS" if not bad else "%d of %d rows not PASS" % (len(bad), len(rows))))
    print("fit_stop: the bands are SANITY bands. ALL PASS says the recording chain is sound; the numbers are firm after run 4\n"
          "  (L) and run 8 (R). R and L carry the current scale's error (25 counts an amp, the gains' mean 1): currents 8 % low\n"
          "  move R and L by about 9 %; the bus's error moves R (--moments' volts cross-check it).")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
