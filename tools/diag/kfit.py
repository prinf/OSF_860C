#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""kfit.py - the counts per amp (k) from the k sums of two power-ons (M37 commits 3 / 4, build 397, reg-rel-limit-k).

    python3 kfit.py DECODED [DECODED ...] [--sessions A B] [--psi WB] [--amps-per-step A] [--volts-per-step V]
                    [--esw FRACTION] [--rc V_PER_COUNT]

DECODED: decode.py's output of a read-out (one read-out holds both power-ons: the trip page keeps the last two), or two
read-outs. Every block of "k_..." lines (decode.py decode_ksum) is taken with the trip_session printed before it; there
must be exactly two FROZEN power-ons with sums (each part ended by a display Save), or --sessions names them. Either way
a page that is not frozen, or two sessions that are not consecutive, make the result NOT A PASS.

The balance per power-on j, summed over its gated passes (ksum.h; dt cancels):
    a x u x (1 - esw) x s_in  =  1.5 x 2 pi x (psi / k) x s_em  +  1.5 x (R / k^2) x s_cu
a = amps per battery step, u = volts per voltage step, esw = the switching / controller loss as a share of the input.
Two power-ons at two current levels in one speed band give the two unknowns psi / k and R / k^2 (the second look's
method). k then follows from psi, which is pinned apart (the no-load top speed); R = (R / k^2) x k^2.
The second look's pass rule is also printed: psi / k from each power-on alone, with the winding's R_c (V per count:
the ride fit's 2.7 mV) taken as known, must agree within 3 %; and s_rel under 1 % of s_em.
"""
import argparse
import math
import re
import sys

FIELDS = ("k_s_in", "k_s_em", "k_s_cu", "k_s_rel", "k_n", "k_batt_sum", "k_erps_sum", "k_settle", "k_frozen")
AMPS_PER_STEP = 0.16 * 25 / 27      # battery_scale.h: real amps = steps x 0.16 x 25 / 27 (the BMS Ah may re-pin it)
VOLTS_PER_STEP = 0.0852             # the pack voltage scale checked against the BMS (the firmware's cut-offs keep 87 mV)
PSI = 0.01526                       # Wb, the flux in use (ebike-docs research/road-k-from-laps-2026-12-08.md); pin it
RC = 0.0027                         # V per count, the ride fit's R_c (R / k)
MIN_PASSES = 6000                   # 30 s of summed passes per power-on
PASS_S = 0.005


def read_blocks(paths):
    """[(session, {field: int}), ...] in the order found."""
    out = []
    for p in paths:
        session = None
        cur = None
        with open(p) as f:
            for line in f:
                m = re.match(r"\s*trip_session = (\d+)\s*$", line)
                if m:
                    session = int(m.group(1))
                    continue
                m = re.match(r"\s*(k_[a-z_]+) = (-?\d+)\s*$", line)
                if m and m.group(1) in FIELDS:
                    if m.group(1) == FIELDS[0]:
                        cur = {}
                        out.append((session, cur))
                    if cur is not None:
                        cur[m.group(1)] = int(m.group(2))
    return [(s, b) for s, b in out if all(k in b for k in FIELDS)]


def fit(blocks, psi, aps, vps, esw, rc):
    """blocks: two dicts. Returns a dict of the results (also used by the self-test)."""
    p = [aps * vps * (1.0 - esw) * b["k_s_in"] for b in blocks]
    e = [1.5 * 2 * math.pi * b["k_s_em"] for b in blocks]
    c = [1.5 * b["k_s_cu"] for b in blocks]
    det = e[0] * c[1] - e[1] * c[0]
    scale = abs(e[0] * c[1]) + abs(e[1] * c[0])
    r = {"det_rel": abs(det) / scale if scale else 0.0}
    if det == 0:
        r["x"] = r["y"] = None
    else:
        r["x"] = (p[0] * c[1] - p[1] * c[0]) / det       # psi / k
        r["y"] = (e[0] * p[1] - e[1] * p[0]) / det       # R / k^2
    # each power-on alone with R_c known: x_j = P_j / (E_j + C_j x rc / psi)  (R / k^2 = rc / k = rc x x / psi)
    r["x_alone"] = [p[j] / (e[j] + c[j] * rc / psi) if (e[j] + c[j] * rc / psi) else None for j in range(2)]
    if r["x"]:
        r["k"] = psi / r["x"]
        r["R"] = r["y"] * r["k"] ** 2
        r["cu_share"] = [c[j] * r["y"] / p[j] if p[j] else None for j in range(2)]
    return r


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("decoded", nargs="+")
    ap.add_argument("--sessions", nargs=2, type=int)
    ap.add_argument("--psi", type=float, default=PSI)
    ap.add_argument("--amps-per-step", type=float, default=AMPS_PER_STEP)
    ap.add_argument("--volts-per-step", type=float, default=VOLTS_PER_STEP)
    ap.add_argument("--esw", type=float, default=0.0)
    ap.add_argument("--rc", type=float, default=RC)
    a = ap.parse_args(argv)
    found = read_blocks(a.decoded)
    if a.sessions:
        pick = [next((b for s, b in found if s == want), None) for want in a.sessions]
        if None in pick:
            print("kfit: session(s) %s not found; the k sums found: sessions %s" % (a.sessions, [s for s, _ in found]))
            return 2
        names = list(a.sessions)
    else:
        bysession = {}
        for s, b in found:
            bysession[s] = b            # the same page decoded twice counts once
        with_sums = [(s, b) for s, b in bysession.items() if b["k_n"] > 0 and b["k_frozen"] == 1]
        if len(with_sums) != 2:
            print("kfit: need exactly two FROZEN power-ons with k sums (the two parts, each ended by a display Save); found"
                  " frozen: sessions %s; not frozen: sessions %s - a part whose Save is missing may have been replaced by a"
                  " later power-on; name two with --sessions only if you know what they are"
                  % ([s for s, _ in with_sums], [s for s, b in bysession.items() if b["k_frozen"] != 1]))
            return 2
        with_sums.sort(key=lambda t: (t[0] is None, t[0]))
        names = [s for s, _ in with_sums]
        pick = [b for _, b in with_sums]
    print("kfit: psi %.5f Wb, %.5f A and %.5f V per step, switching loss %.1f %% of the input, R_c %.2f mV per count"
          % (a.psi, a.amps_per_step, a.volts_per_step, 100 * a.esw, 1000 * a.rc))
    bad = []
    means = []
    for name, b in zip(names, pick):
        if b["k_frozen"] != 1:
            bad.append("session %s is not frozen: not a marked part (its display Save is missing; it may be a ride to or"
                       " from the hill)" % name)
    if None in names or sorted(names)[1] != sorted(names)[0] + 1:
        bad.append("the sessions %s are not two consecutive power-ons: Part 1 and Part 2 follow each other" % names)
    for name, b in zip(names, pick):
        n = b["k_n"]
        if n == 0:
            print("  session %s: nothing summed" % name)
            return 2
        i_batt = b["k_batt_sum"] / n * a.amps_per_step
        erps = b["k_erps_sum"] / n
        iq = b["k_s_em"] / b["k_erps_sum"] if b["k_erps_sum"] else 0.0
        rel = 100.0 * b["k_s_rel"] / b["k_s_em"] if b["k_s_em"] else float("inf")
        means.append((i_batt, erps))
        print("  session %s: %d passes (%.0f s), %d settling; battery %.2f A real, %.1f erps, Iq %.0f counts (erps-weighted); "
              "s_rel / s_em %.2f %%" % (name, n, n * PASS_S, b["k_settle"], i_batt, erps, iq, rel))
        if n < MIN_PASSES:
            bad.append("session %s has under 30 s summed" % name)
        if abs(rel) >= 1.0:
            bad.append("session %s: s_rel is %.2f %% of s_em (the check: under 1 %%)" % (name, rel))
    lo, hi = sorted(m[0] for m in means)
    if hi < 1.3 * lo:
        bad.append("the two battery currents differ by under 30 %% (%.1f / %.1f A): the copper term is not separated" % (lo, hi))
    e_lo, e_hi = sorted(m[1] for m in means)
    if e_hi > 1.15 * e_lo:
        bad.append("the two mean speeds differ by over 15 %% (%.0f / %.0f erps): not one speed band" % (e_lo, e_hi))
    r = fit(pick, a.psi, a.amps_per_step, a.volts_per_step, a.esw, a.rc)
    if r["x"] is None:
        print("  the two power-ons are linearly dependent: no fit")
        return 2
    print("  psi / k = %.4e Wb per count;  R / k^2 = %.4e ohm per count^2;  (determinant %.1f %% of its terms)"
          % (r["x"], r["y"], 100 * r["det_rel"]))
    print("  -> k = %.2f counts per amp (with psi %.5f Wb);  R = %.1f mOhm;  R_c = R / k = %.2f mV per count"
          % (r["k"], a.psi, 1000 * r["R"], 1000 * r["R"] / r["k"]))
    print("  copper share of the input: %s" % " / ".join("%.1f %%" % (100 * s) for s in r["cu_share"]))
    xa = r["x_alone"]
    if r["y"] <= 0:
        bad.append("R / k^2 came out %s: not physical" % ("0" if r["y"] == 0 else "negative"))
    if None not in xa:
        d = 100.0 * abs(xa[0] - xa[1]) / ((xa[0] + xa[1]) / 2)
        print("  each power-on alone with R_c %.2f mV: psi / k = %.4e / %.4e (k %.2f / %.2f): they differ by %.2f %%"
              % (1000 * a.rc, xa[0], xa[1], a.psi / xa[0], a.psi / xa[1], d))
        if d > 3.0:
            bad.append("psi / k from the two power-ons alone differ by %.2f %% (the pass rule: within 3 %%)" % d)
    print("  RESULT: %s" % ("PASS" if not bad else "NOT A PASS - " + "; ".join(bad)))
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
