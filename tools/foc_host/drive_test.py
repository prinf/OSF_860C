#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""drive_test.py - row 6's desk runs (ebike-docs research/row6-desk-drive-2026-12-12.md): out/drive over the events, the
27 motors (L, R, flux at 0.8 / 1.0 / 1.2 of nominal), the two packs; every line of the page's section 2 judged; the
controls, each of which must fail a line somewhere. Prints the table the page takes; exit 1 if a line fails or a
control fails nothing. Every number is [calc] on an assumed plant.
    python3 -I drive_test.py [--list]
"""
import itertools
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "out", "drive")
MOTORS = [(210 * a, 68 * b, 15 * c) for a, b, c in itertools.product((0.8, 1.0, 1.2), repeat=3)]
STOPS = [(150, 25), (260, 25), (300, 15)]
LOWSTOPS = [(40, 25), (60, 25), (100, 25)]        # F1's: where the fall-rate rule is what holds the current (section 4)
JR = 3e-4                                          # drive.c's rotor (g_Jr)


def catch_floor_ms(r):
    """the motor's own physical time to the cranks' 150 erps at the full push: Jr x dw / T, ms"""
    dw = 2 * 3.141592653589793 * 150 / 4
    return JR * dw / r["te0"] * 1e3


def run(ev, erps, push, pack, m, ctl="-", noise=None):
    env = dict(os.environ)
    if noise is not None:
        env["DRIVE_NOISE"] = str(noise)
    out = subprocess.run([EXE, ev, str(erps), str(push), pack, "%g" % m[0], "%g" % m[1], "%g" % m[2], ctl],
                         capture_output=True, text=True, env=env, check=True).stdout.split()
    r = {}
    for kv in out:
        k, v = kv.split("=", 1)
        try:
            r[k] = float(v)
        except ValueError:
            r[k] = v
    r["m"] = m
    return r


def lines(r):
    """the page's lines this run is judged by: {line: (passed, the figure)}"""
    ev, out = r["event"], {}
    out["A1"] = (r["trip_ms"] < 0, r["trip_ms"])
    out["A2"] = (r["ipeak"] <= 40.0, r["ipeak"])
    if ev in ("brake", "release"):
        out["B1"] = (r["iq2_min"] >= -1.0, r["iq2_min"])
        out["B2"] = (r["tc_max"] <= 1.05 * r["pre_tc"] + 0.05, r["tc_max"] - r["pre_tc"])
        if r["pack"] == "block":
            out["B3"] = (r["vbus_rise"] <= 2.5, r["vbus_rise"])
        else:
            out["B3"] = (r["vbus_rise"] <= 1.0 and r["ipack_min"] >= -1.0, (r["vbus_rise"], r["ipack_min"]))
    if ev == "brake":
        out["B4"] = (r["t_stop"] >= 0 and r["short_j"] <= 0.5, (r["t_stop"], r["short_j"]))
    if ev == "start":
        out["C1"] = (0 <= r["t_help"] <= 30.0, r["t_help"])
    if ev == "catch":
        out["C1"] = (0 <= r["t_help"] <= 1.5 * catch_floor_ms(r), (r["t_help"], round(r["t_help"] / catch_floor_ms(r), 2)))
    if ev in ("brake", "release") and (r["erps"], r["push"]) in LOWSTOPS:
        out["F1"] = (r["back10"] <= 0.005 and (r["pack"] == "block" or r["ip10"] >= -0.5), (r["back10"], r["ip10"]))
    if ev == "catch":
        out["D1"] = (r["overshoot"] <= 15.0 and r["tc_max"] <= 1.3 * r["te0"], (r["overshoot"], r["tc_max"] / r["te0"]))
    return out


def main(argv):
    if not os.path.isfile(EXE):
        print("drive_test: FAIL: %s is missing (make out/drive)" % EXE)
        return 1
    jobs = []
    for m in MOTORS:
        for pack in ("block", "warm"):
            for ev in ("brake", "release"):
                for e, p in STOPS + LOWSTOPS:
                    jobs.append(("run", (ev, e, p, pack, m)))
                    for c in ("nofall", "dropid", "nobus", "oldstop"):
                        jobs.append((c, (ev, e, p, pack, m, c)))
            for ev in ("start", "catch"):
                jobs.append(("run", (ev, 0, 25, pack, m)))
            jobs.append(("nocrank", ("catch", 0, 25, pack, m, "nocrank")))
        for n in (0, 2.5, 5, 7.5):
            jobs.append(("noise", ("noise", 215, 15, "block", m, "-", n)))
    with ThreadPoolExecutor(int(os.environ.get("DRIVE_JOBS", "4"))) as ex:
        res = list(ex.map(lambda j: (j[0], run(*j[1])), jobs))
    ok = True
    # the lines on the drive as proposed
    tab = {}
    for kind, r in res:
        if kind != "run":
            continue
        for ln, (p, fig) in lines(r).items():
            t = tab.setdefault(ln, [0, 0, []])
            t[0] += 1
            if not p:
                t[1] += 1
                t[2].append((r["event"], r["erps"], r["pack"], r["m"], fig))
    print("drive_test: the drive as proposed, %d runs" % sum(1 for k, _ in res if k == "run"))
    for ln in sorted(tab):
        n, bad, which = tab[ln]
        print("  %-3s %4d runs, %3d fail%s" % (ln, n, bad, "" if not bad else "; e.g. " + "; ".join("%s %g %s L/R/psi %g/%g/%g: %s" % (e, s, pk, m[0], m[1], m[2], f) for e, s, pk, m, f in which[:3])))
        ok &= not bad
    # the figures by event (the worst over the motors and packs)
    print("  the worst figures over the 27 motors and both packs:")
    for ev in ("brake", "release", "start", "catch"):
        for e, p in (STOPS + LOWSTOPS if ev in ("brake", "release") else [(0, 25)]):
            rs = [r for k, r in res if k == "run" and r["event"] == ev and r["erps"] == e]
            if not rs:
                continue
            g = lambda f, k: f(r[k] for r in rs)
            print("    %-7s %3d erps %2d A: peak %5.1f A, chain %4.2f N m (pre %4.2f), bus +%4.2f V block / +%4.2f warm, pack %5.2f A, Iq2 min %5.2f, "
                  "help after %s ms, stop %s ms, above base on %d motors"
                  % (ev, e, p, g(max, "ipeak"), g(max, "tc_max"), g(max, "pre_tc"),
                     max(r["vbus_rise"] for r in rs if r["pack"] == "block"), max(r["vbus_rise"] for r in rs if r["pack"] == "warm"),
                     g(min, "ipack_min"), g(min, "iq2_min"),
                     "%.1f..%.1f" % (g(min, "t_help"), g(max, "t_help")) if ev in ("start", "catch") else "back %.4f J" % g(max, "back10"),
                     "%.0f..%.0f" % (g(min, "t_stop"), g(max, "t_stop")) if ev == "brake" else "-",
                     sum(1 for r in rs if r["erps"] > r["base"]) // 2))
    # E1
    nz = {}
    for k, r in res:
        if k == "noise":
            nz.setdefault(r["m"], {})[r["noise"]] = r["help"]
    e1 = [(m, d) for m, d in nz.items() if any(d[n] < 0.8 * d[0.0] for n in (2.5, 5.0))]
    print("  E1  %d motors, %d fail; the help over the none's, worst: ±2.5 %.2f, ±5 %.2f, ±7.5 %.2f (reported)"
          % (len(nz), len(e1), min(d[2.5] / d[0.0] for d in nz.values()), min(d[5.0] / d[0.0] for d in nz.values()),
             min(d[7.5] / d[0.0] for d in nz.values())))
    ok &= not e1
    # the controls
    print("  the controls (each must fail a line somewhere):")
    must = {"nofall": "F1", "oldstop": "B4"}      # the line each of these exists for (section 4)
    for c in ("nofall", "dropid", "nobus", "oldstop", "nocrank"):
        rs = [r for k, r in res if k == c]
        fails = {}
        for r in rs:
            for ln, (p, fig) in lines(r).items():
                if not p:
                    fails.setdefault(ln, []).append(r)
        if c == "dropid":
            above = {ln: [r for r in v if r["erps"] > r["base"]] for ln, v in fails.items()}
            fails = {ln: v for ln, v in above.items() if v}
        seen = ", ".join("%s on %d runs" % (ln, len(v)) for ln, v in sorted(fails.items()))
        print("    %-8s %3d runs: %s" % (c, len(rs), seen or "FAILS NOTHING: no line sees this rule"))
        ok &= bool(fails)
        if c in must and must[c] not in fails:
            print("    FAIL: %s does not fail %s, the line it is there for" % (c, must[c]))
            ok = False
    print("drive_test: %s" % ("ALL OK" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
