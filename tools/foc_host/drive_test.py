#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""drive_test.py - row 6's desk runs, the third run (ebike-docs research/row6-desk-drive-2026-12-12.md section 6): out/drive
over the events, the 27 motors (L, R, flux at 0.8 / 1.0 / 1.2 of nominal) x the three measurement errors, the packs;
every line of section 6 judged; the controls, each of which must fail the line it is there for; then "what top cadence
costs" (the budget at 15 / 20 / 25 A). Exit 1 if a line fails or a control misses its line. Every number is [calc].
    python3 -I drive_test.py
"""
import itertools
import math
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "out", "drive")
MOTORS = [(210 * a, 68 * b, 15 * c) for a, b, c in itertools.product((0.8, 1.0, 1.2), repeat=3)]
ERRS = ("none", "fast", "slow")
STOPS = [(150, 25), (260, 25), (300, 15)]
LOWSTOPS = [(30, 25), (45, 25), (60, 25), (100, 25)]
SLIPS = [(e, a) for e in (60, 150) for a in (8, 25)]
SLIP_EV = {"slip15": 0.015, "slip150": 0.150, "slip15g": 0.015, "slip150g": 0.150}
JR = 3e-4                                          # drive.c's rotor (g_Jr)


def run(ev, erps, push, pack, m, ctl="-", err="none", noise=None, hold=None, budget=None, tend=None):
    env = dict(os.environ, DRIVE_ERR=err)
    if tend is not None: env["DRIVE_TEND"] = str(tend)
    if noise is not None: env["DRIVE_NOISE"] = str(noise)
    if hold is not None: env["DRIVE_HOLD"] = str(hold)
    if budget is not None: env["DRIVE_BUDGET"] = str(budget)
    out = subprocess.run([EXE, ev, str(erps), str(push), pack, "%g" % m[0], "%g" % m[1], "%g" % m[2], ctl],
                         capture_output=True, text=True, env=env, check=True).stdout.split()
    r = {"m": m}
    for kv in out:
        k, v = kv.split("=", 1)
        try:
            r[k] = float(v)
        except ValueError:
            r[k] = v
    return r


def catch_floor_ms(r):
    return JR * (2 * math.pi * 150 / 4) / r["te0"] * 1e3


def lines(r):
    """section 6's lines this run is judged by: {line: (passed, the figure)}"""
    ev, out = r["event"], {}
    out["A1"] = (r["trip_ms"] < 0, r["trip_ms"])
    if ev != "fault":
        out["A2"] = (r["ipeak"] <= 40.0, r["ipeak"])
    if ev in ("brake", "release"):
        out["B1"] = (r["iq2_min"] >= -1.0, r["iq2_min"])
        out["B2"] = (r["tc_max"] <= 1.05 * r["pre_tc"] + 0.05, round(r["tc_max"] - r["pre_tc"], 3))
        out["B3"] = (r["vbus_rise"] <= 2.5, r["vbus_rise"]) if r["pack"] == "block" else (r["back"] <= 0.010, r["back"])
        out["H1"] = (r["tc_short"] <= 0.1, r["tc_short"])
        if (r["erps"], r["push"]) in LOWSTOPS:
            out["F1"] = (r["back"] <= 0.010, r["back"])
    if ev == "brake":
        out["B4"] = (r["t_stop"] >= 0, r["t_stop"])
    if ev == "start":
        out["C1"] = (0 <= r["t_help"] <= 30.0, r["t_help"])
    if ev == "catch":
        out["C1"] = (0 <= r["t_help"] <= 1.5 * catch_floor_ms(r), (r["t_help"], round(r["t_help"] / catch_floor_ms(r), 2)))
        out["D1"] = (r["overshoot"] <= 15.0 and r["tc_max"] <= 1.3 * r["te0"], (r["overshoot"], round(r["tc_max"] / r["te0"], 2)))
    if ev in SLIP_EV:
        if not ev.endswith("g"):
            out["S1"] = (r["slip_over"] <= 20 + 200 * SLIP_EV[ev] + 5, r["slip_over"])
        out["S2"] = (r["tc_max"] <= 7.0, r["tc_max"])
    return out


def judge(res, title):
    tab = {}
    for r in res:
        for ln, (p, fig) in lines(r).items():
            t = tab.setdefault(ln, [0, 0, []])
            t[0] += 1
            if not p:
                t[1] += 1
                t[2].append(r)
    print(title)
    for ln in sorted(tab):
        n, bad, which = tab[ln]
        eg = "; ".join("%s %g %s %s err %s hold %s L/R/psi %g/%g/%g: %s" % (r["event"], r["erps_run"], r["push"], r["pack"], r["err"], r["hold"],
                       *r["m"], lines(r)[ln][1]) for r in which[:3])
        print("  %-3s %5d runs, %4d fail%s" % (ln, n, bad, "; e.g. " + eg if bad else ""))
    return tab


def section8():
    """the page's section 8: H1 with the 50 ms hold on the high stops; B3p (the power back <= the 2 W drain); BT1 (the long
    coast from the cap on a blocked pack: the bus term's event) with its control nobus"""
    jobs = []
    for m in MOTORS:
        for err in ERRS:
            for pack in ("block", "warm"):
                for ev in ("brake", "release"):
                    for e, p in STOPS:
                        jobs.append(("stop", dict(ev=ev, erps=e, push=p, pack=pack, m=m, err=err, hold=50)))
        for c in ("-", "nobus"):
            jobs.append(("bt1" + c, dict(ev="top", erps=0, push=15, pack="block", m=m, ctl=c, hold=50, tend=8)))
    with ThreadPoolExecutor(int(os.environ.get("DRIVE_JOBS", "4"))) as ex:
        res = list(ex.map(lambda j: (j[0], run(**j[1])), jobs))
    st = [r for k, r in res if k == "stop"]
    h1 = [r for r in st if not lines(r)["H1"][0]]
    b3p = [r for r in st if r["pback"] > 2.0]
    print("section 8: H1 with the hold on %d stops at 150-300 erps: %d fail (chain under the short at most %.3f N m)" % (len(st), len(h1), max(r["tc_short"] for r in st)))
    print("           B3p: %d fail; the largest 100 ms power back %.2f W (L/R/psi %s err %s %s %g)" % ((len(b3p),) + max(((r["pback"], "%g/%g/%g" % r["m"], r["err"], r["event"], r["erps_run"]) for r in st))))
    for c in ("-", "nobus"):
        rs = [r for k, r in res if k == "bt1" + c]
        bad = [r for r in rs if r["vbus_rise"] > 2.5]
        w = max(rs, key=lambda r: r["vbus_rise"])
        print("           BT1 %-6s %d motors, %d fail; the bus at most +%.2f V, power back at most %.2f W, energy back at most %.2f J (L/R/psi %g/%g/%g, cap %.0f)"
              % (c, len(rs), len(bad), w["vbus_rise"], max(r["pback"] for r in rs), max(r["back"] for r in rs), *w["m"], w["cap"]))
    ok = not h1 and not b3p and not [r for k, r in res if k == "bt1-" and r["vbus_rise"] > 2.5]
    print("section 8: %s" % ("ALL OK" if ok else "FAIL"))
    return 0 if ok else 1


def main(argv):
    if "--section8" in argv:
        return section8()
    if not os.path.isfile(EXE):
        print("drive_test: FAIL: %s is missing (make out/drive)" % EXE)
        return 1
    jobs = []
    for m in MOTORS:
        for err in ERRS:
            for pack in ("block", "warm"):
                for ev in ("brake", "release"):
                    for e, p in STOPS + LOWSTOPS:
                        jobs.append(("run", dict(ev=ev, erps=e, push=p, pack=pack, m=m, err=err)))
                        if (e, p) in LOWSTOPS[:3]:
                            jobs.append(("run", dict(ev=ev, erps=e, push=p, pack=pack, m=m, err=err, hold=50)))
                        if err == "none":
                            for c in ("nofall", "dropid", "nobus", "oldstop"):
                                jobs.append((c, dict(ev=ev, erps=e, push=p, pack=pack, m=m, ctl=c)))
            for ev in ("start", "catch"):
                jobs.append(("run", dict(ev=ev, erps=0, push=25, pack="block", m=m, err=err)))
            for ev in SLIP_EV:
                for e, a in SLIPS:
                    jobs.append(("run", dict(ev=ev, erps=e, push=a, pack="block", m=m, err=err)))
                    if err == "none":
                        jobs.append(("crankfast", dict(ev=ev, erps=e, push=a, pack="block", m=m, ctl="crankfast")))
            for n in (0, 2.5, 5, 7.5, 10):
                jobs.append(("noise", dict(ev="noise", erps=215, push=15, pack="block", m=m, err=err, noise=n)))
                if err == "none":
                    jobs.append(("narrow", dict(ev="noise", erps=215, push=15, pack="block", m=m, ctl="narrow", noise=n)))
        jobs.append(("nocrank", dict(ev="catch", erps=0, push=25, pack="block", m=m, ctl="nocrank")))
        for b in (15, 20, 25):
            for ev, pack in (("top", "block"), ("top", "warm"), ("fault", "block")):
                jobs.append(("cost", dict(ev=ev, erps=0, push=15, pack=pack, m=m, budget=b)))
    with ThreadPoolExecutor(int(os.environ.get("DRIVE_JOBS", "4"))) as ex:
        res = list(ex.map(lambda j: (j[0], run(**j[1])), jobs))
    ok = True
    mine = [r for k, r in res if k == "run"]
    tab = judge(mine, "drive_test: the drive as proposed (section 6), %d runs" % len(mine))
    ok &= all(t[1] == 0 for t in tab.values())
    # the hold: H1 / A2 at 0 and 50 ms on the low stops
    for h in ("0", "50"):
        rs = [r for r in mine if r["event"] in ("brake", "release") and (r["erps"], r["push"]) in LOWSTOPS[:3] and r["hold"] == float(h)]
        print("  the hold %s ms (stops at 30-60 erps, %d runs): H1 fails %d, chain under the short at most %.3f N m, the short's peak at most %.1f A, "
              "the timers stop %.0f..%.0f ms (brake)" % (h, len(rs), sum(1 for r in rs if not lines(r)["H1"][0]), max(r["tc_short"] for r in rs),
              max(r["ipk_short"] for r in rs), min(r["t_stop"] for r in rs if r["event"] == "brake"), max(r["t_stop"] for r in rs if r["event"] == "brake")))
    # the worst figures by event
    print("  the worst figures over the motors, errors and packs:")
    for ev in ("brake", "release"):
        for e, p in STOPS + LOWSTOPS:
            rs = [r for r in mine if r["event"] == ev and r["erps"] == e and r["hold"] == 0]
            print("    %-7s %3d erps (run at %.0f..%.0f) %2d A: peak %5.1f A, Iq2 min %5.2f, bus +%4.2f V block, back %.4f J, pack %5.2f A, stop %s ms"
                  % (ev, e, min(r["erps_run"] for r in rs), max(r["erps_run"] for r in rs), p, max(r["ipeak"] for r in rs), min(r["iq2_min"] for r in rs),
                     max(r["vbus_rise"] for r in rs if r["pack"] == "block"), max(r["back"] for r in rs), min(r["ipack_min"] for r in rs),
                     "%.0f..%.0f" % (min(r["t_stop"] for r in rs), max(r["t_stop"] for r in rs)) if ev == "brake" else "-"))
    for ev in SLIP_EV:
        for e, a in SLIPS:
            rs = [r for r in mine if r["event"] == ev and r["erps"] == e and r["push"] == a]
            print("    %-8s %3d erps %2d A: rotor over its start %4.1f..%4.1f erps, chain %4.2f..%4.2f N m" % (ev, e, a, min(r["slip_over"] for r in rs),
                  max(r["slip_over"] for r in rs), min(r["tc_max"] for r in rs), max(r["tc_max"] for r in rs)))
    for ev in ("start", "catch"):
        rs = [r for r in mine if r["event"] == ev]
        print("    %-8s help after %.1f..%.1f ms, peak %.1f A, chain %.2f N m" % (ev, min(r["t_help"] for r in rs), max(r["t_help"] for r in rs),
              max(r["ipeak"] for r in rs), max(r["tc_max"] for r in rs)))
    # E1
    for kind, title in (("noise", "the drive"), ("narrow", "control narrow")):
        nz = {}
        for k, r in res:
            if k == kind:
                nz.setdefault((r["m"], r["err"]), {})[r["noise"]] = r["help"]
        rat = {n: min(d[n] / d[0.0] for d in nz.values()) for n in (2.5, 5.0, 7.5, 10.0)}
        bad = sum(1 for d in nz.values() if any(d[n] < 0.9 * d[0.0] for n in (2.5, 5.0, 7.5)))
        print("  E1 %-15s %3d motor x error, %3d fail; the help over the none's, worst: ±2.5 %.2f, ±5 %.2f, ±7.5 %.2f, ±10 %.2f (reported)"
              % (title, len(nz), bad, rat[2.5], rat[5.0], rat[7.5], rat[10.0]))
        if kind == "noise":
            ok &= bad == 0
        else:
            narrow_fails = bad
    # the controls
    print("  the controls (each must fail the line it is there for):")
    must = {"nofall": ("F1",), "oldstop": ("B4",), "nobus": ("B3",), "dropid": ("A1", "A2", "B3"), "nocrank": ("C1",), "crankfast": ("S1", "S2")}
    for c, want in must.items():
        rs = [r for k, r in res if k == c]
        fails = {}
        for r in rs:
            for ln, (p, fig) in lines(r).items():
                if not p:
                    fails[ln] = fails.get(ln, 0) + 1
        seen = ", ".join("%s on %d" % kv for kv in sorted(fails.items()))
        hit = any(w in fails for w in want)
        print("    %-9s %4d runs: %s%s" % (c, len(rs), seen or "fails nothing", "" if hit else "  <- FAIL: misses %s" % "/".join(want)))
        ok &= hit
    print("    narrow    E1 on %d motor x error%s" % (narrow_fails, "" if narrow_fails else "  <- FAIL: misses E1"))
    ok &= narrow_fails > 0
    # what top cadence costs
    print("  WHAT TOP CADENCE COSTS (the measurement exact; a stop and a fault from 5 erps under the cap; 15 A asked):")
    print("    budget | cap erps (rpm) over the 27 motors | nominal motor | copper at the budget W | at cap-5: Id A, copper W | stop: bus block V, back J (warm) | fault: bus V, back J, peak A")
    cost = [r for k, r in res if k == "cost"]
    for b in (15, 20, 25):
        rs = [r for r in cost if r["budget"] == b]
        tops = [r for r in rs if r["event"] == "top"]
        nom = [r for r in tops if r["m"] == (210, 68, 15)][0]
        fl = [r for r in rs if r["event"] == "fault"]
        print("    %2d A   | %5.0f..%5.0f (%3.0f..%3.0f) | %5.0f (%3.0f) | %4.0f (R 54-82 mOhm: %.0f-%.0f) | %5.1f..%5.1f, %4.1f..%4.1f | %5.2f, %.3f | %5.2f, %.3f, %4.1f"
              % (b, min(r["cap"] for r in tops), max(r["cap"] for r in tops), min(r["cap"] for r in tops) / 2.52, max(r["cap"] for r in tops) / 2.52,
                 nom["cap"], nom["cap"] / 2.52, 1.5 * 0.068 * b * b, 1.5 * 0.0544 * b * b, 1.5 * 0.0816 * b * b,
                 min(r["id_pre"] for r in tops), max(r["id_pre"] for r in tops), min(r["cu_pre"] for r in tops), max(r["cu_pre"] for r in tops),
                 max(r["vbus_rise"] for r in tops if r["pack"] == "block"), max(r["back"] for r in tops if r["pack"] == "warm"),
                 max(r["vbus_rise"] for r in fl), max(r["back_open"] for r in fl), max(r["ipeak"] for r in fl)))
        cr = sorted({(r["m"], r["cap"]) for r in tops}, key=lambda x: x[1])
        print("           lowest: L/R/psi %g/%g/%g %.0f erps; highest: %g/%g/%g %.0f erps; trips in the stop %d, in the fault %d"
              % (*cr[0][0], cr[0][1], *cr[-1][0], cr[-1][1], sum(1 for r in tops if r["trip_ms"] >= 0), sum(1 for r in fl if r["trip_ms"] >= 0)))
    print("drive_test: %s" % ("ALL OK" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
