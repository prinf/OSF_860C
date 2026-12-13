#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""fit_stop_test.py - fit_stop.py on Currents cards whose motor is KNOWN (fit_gen.py's model, recorded by 553's own
recipe-6 code: rec_card_test --feed). Lines, written before the first run (2026-12-13):

THE MOTOR: R 68 mOhm, L 210 uH, flux 15.0 mWb, dead time 1.38 V a phase (1.76 V fundamental), the frame 37 deg (4 deg
off the nominal 33), the channels' gains 1.00 / 0.97 / 1.03, zeros 2041 / 2050 / 2047, 2 counts of noise, 49 V.
THE CARDS (the stand plan's): 100 erps free (1 A), 200 erps free, 100 erps at 5 A, 100 erps at 12 A. An area holds
three Currents blocks (17 pages each of its 51): two areas.
  1. with the gains given: exit 0; the flux within 0.3 mWb of 15.0, R within 8 mOhm of 68, L within 20 uH of 210, the
     frame's error within 2 deg of 4;
  2. --gains-out from the same cards: each gain within 0.01 of the motor's;
  3. a free card at 100 erps accelerating 600 erps/s (8 % over a window): its windows SLOPE, left out; line 1's bounds
     still hold with it among the sources;
  4. two cards at 40 erps (5 and 12 A: half a turn a window) with the gains 1.00 / 0.92 / 1.08: without --gains they are
     HALF and left out; with the gains --gains-out finds on the whole-turn cards, all the cards fitted together, the
     40-erps pairs' R within 10 mOhm; their L is printed (reported: the dead time biases L at a low speed, see fit_stop.py);
     with gains of 1 given instead, their figures are printed (why the gains are an input).
     (Changed between runs, each change written before the next run: (a) the 40-erps pair was first fitted ALONE, its L
     261 uH with the right gains and 256 with none: the current was averaged over the lead's stretches only, which do not
     average the dead time's 6th harmonic at 40 erps; it is now averaged over the whole window. (b) The dead time taken
     out of each pair over-corrected (L 169 uH at 100 erps): undone. (c) L at 40 erps stays about +40 uH, by the dead
     time's d-axis part; this line checks R there, and L only at 100 erps (line 1)). (d) Added after the rehearsal of
     2026-12-13 (its L median took the 40-erps pairs in: 243 uH for 230): L comes from the pairs at 80 erps or more, so
     with the 40-erps cards among the sources L stays within line 1's 20 uH;
  5. CONTROLS, each on line 1's cards, the motor driven rightly and only the record wrong: the v and w readings swapped;
     the angle written negated; the bus scaled by 1.1. Each must end with exit 1 and at least one of the flux, R, L or
     sign rows OUTSIDE;
  6. the pair's accuracy (reported, not a pass line): 10 seeds of the 5 / 12 A pair at 100 erps (about 10 duty steps),
     and of a 5 / 20 A pair: the mean and the spread of R and L.
Added 2026-12-13 after the FOC expert's review (section 8), before their first run:
  7. THE SESSION'S CARDS, the moments unlike as the runs make them: run 1 (100 erps free, both moments), run 2 (100 erps,
     5 A then 12 A in one card), run 3 (200 erps free then 10 A in one card); --alike names run 1's card only: exit 0, the
     flux within 0.3 mWb, R within 8 mOhm, L within 25 uH; the unlike cards' moments reported, not judged;
     without --alike nothing is judged as a repeat (exit 0 too); --alike on run 2's card: OUTSIDE (the row's control);
  8. THE EXPERT'S FAULT: line 7's cards with Id a steady -1 A in both loaded moments (see below);
  9. A BUS 0.5 V UNDER ITS RECORD's truth (line 7's cards, the bus written x 0.99) with a moments.csv calling 49.0 V:
     CHECK THE BUS printed for it; with 48.5 called: agree.
  (Changed after the first run of 7-9: R and L were then the check's, whose L came out 183 uH on runs 1-3 (7) and 230
  with the 40-erps cards among the sources (4). An independent critic found that the check's L is the worse figure in
  the normal case (the pair's 204), so L is the pairs' again (R stays the check's), and the lines read: 4 and 7: L
  within 20 / 25 uH as first written; 7 also: NO "L IS NOT FIRM" NOTE (the control for 8); 8: the NOTE printed and R
  within 8 mOhm; the judged L (the pair's, 159 uH on the model) is reported, not bounded: a steady Id moves it and the
  NOTE says so. Every card's two fires are asserted at cycles 280-310 and 660-690, so m2's switch at 480 stays between
  the windows.)
Added 2026-12-13 with the FOC expert's two-speed L (their note after 30b79e31), before its first run:
  10. THE TWO-SPEED L: run 1, 200 erps free, and two loaded cards with the same two moments (5 A then 12 A), at 100 and
     at 200 erps, Id a steady -1 A in every loaded moment: "L at two speeds" within 15 uH of 210, while the single
     pairs' L is reported (the expert's model: about 158); the same cards with Id 0: within 15 uH too. CONTROL: the
     200-erps card's second moment 10 A, not 12 (the currents unlike): NOT TAKEN, saying the currents are apart.
     (Changed after its first run: the bound on the currents' match was 0.5 A; the model's regulator lands the same
     asked currents 0.3 / 0.5 A apart at 100 and 200 erps (4.21 / 11.28 against 4.48 / 11.74 A), so line 10 was
     NOT TAKEN at 0.60 A; the figure from those pairs would be 198 uH. The bound is 1.0 A; the control is 1.66 A.)
  11. THE REHEARSAL SET (the expert's, for the 553 stand session): line 10's cards with Id -1 A whose second moments
     run on a bus 1 V lower (the records say it), and a card at 250 erps, 5 A (duty over 218). Its words printed;
     judged: the 250-erps windows DUTY ... OVER 218 and left out; both loaded pairs say the bus moved -1.0 V; L at two
     speeds within 15 uH and R within 8 mOhm (each window's own bus taken); the NOTE that L is not firm. (The feed's
     records carry the bus since this line: fit_gen writes it per cycle, rec_card_test sets it every ms.)
     (Changed after its first run and an independent critic: the NOTE was first widened to the two speeds' L; the critic
     showed the two-speed L moves about 20 % for 0.2 A of Id between its two speeds, so a NOTE from it false-alarms
     with Id near 0. The two-speed L is REPORTED only, as the expert asked, and this line checks that both Ls are
     printed side by side. The speed ratio is 1.9, not 1.5 (at 100 / 150 erps the matched currents left -13 %); the
     duty rule takes the lead's records' mean, a window with only some records over 218 kept and said.)
Products go to out/fit/ (overwritten, never removed). Exit 1 on any failed line."""
import json
import os
import re
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out", "fit")
RCT = os.path.join(HERE, "..", "diag", "rec_card_test")
MOTOR = {"R": 0.068, "L": 210e-6, "psi": 0.0150, "vdt": 1.38, "delta_deg": 37.0, "gains": [1.0, 0.97, 1.03],
         "zeros": [2041, 2050, 2047], "noise": 2.0, "vbus": 49.0, "seed": 7}
FREE100, FREE200 = {"erps": 100, "id": 0.0, "iq": 1.0}, {"erps": 200, "id": 0.0, "iq": 1.0}
LOAD5, LOAD12 = {"erps": 100, "id": 0.0, "iq": 5.0}, {"erps": 100, "id": 0.0, "iq": 12.0}
fails = []


def check(ok, what):
    print("  %s  %s" % ("ok  " if ok else "FAIL", what))
    if not ok:
        fails.append(what)


def areas(tag, motor, cards):
    """the cards recorded by 553's code, three to an area: the area files"""
    out = []
    for k in range(0, len(cards), 3):
        spec, feed, img = (os.path.join(OUT, "%s_%d.%s" % (tag, k // 3, x)) for x in ("json", "feed", "img"))
        json.dump({"motor": dict(motor, seed=motor["seed"] + k), "cards": cards[k:k + 3]}, open(spec, "w"))
        subprocess.run([sys.executable, "-I", os.path.join(HERE, "fit_gen.py"), spec, feed], check=True)
        r = subprocess.run([RCT, "--feed", feed, img], capture_output=True, text=True)
        if r.returncode:
            raise SystemExit("fit_stop_test: rec_card_test --feed %s: %s" % (feed, r.stdout[-400:] + r.stderr[-400:]))
        fires = [(int(a), int(b)) for a, b in re.findall(r"the fires at cycles (\d+) and (\d+)", r.stdout)]
        if len(fires) != len(cards[k:k + 3]) or not all(280 <= a <= 310 and 660 <= b <= 690 for a, b in fires):
            raise SystemExit("fit_stop_test: %s: the fires at %s, not 280-310 / 660-690: m2's switch (480) may fall in a window" % (feed, fires))
        out.append(img)
    return out


def fit(srcs, *opts):
    r = subprocess.run([sys.executable, "-I", os.path.join(HERE, "fit_stop.py")] + srcs + list(opts), capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def num(text, pat):
    m = re.search(pat, text)
    return float(m.group(1)) if m else None


def figures(text):
    return {"psi": num(text, r"the flux \(section 7: [^)]*\): ([\d.]+) mWb"), "R": num(text, r"R \(the check: every usable window\): ([\d.]+) mOhm"),
            "L": num(text, r"L \((?:the pairs|the check)[^)]*\): ([\d.]+) uH"), "frame": num(text, r"the frame's error: (-?[\d.]+) deg")}


def gfile(name, g):
    p = os.path.join(OUT, name)
    json.dump({"gains": g}, open(p, "w"))
    return p


def main():
    os.makedirs(OUT, exist_ok=True)
    if not os.path.exists(RCT):
        print("fit_stop_test: %s is missing (make rec_card_test in tools/diag)" % RCT)
        return 1
    base = areas("base", MOTOR, [FREE100, FREE200, LOAD5, LOAD12])
    gt = gfile("g_true.json", MOTOR["gains"])
    print("fit_stop_test: 1. the stand's cards, the gains given")
    rc, t = fit(base, "--gains", gt)
    f = figures(t)
    print("  flux %s mWb, R %s mOhm, L %s uH, the frame's error %s deg" % (f["psi"], f["R"], f["L"], f["frame"]))
    check(rc == 0, "exit 0 (%d)" % rc)
    check(f["psi"] is not None and abs(f["psi"] - 15.0) <= 0.3, "the flux within 0.3 mWb of 15.0")
    check(f["R"] is not None and abs(f["R"] - 68.0) <= 8, "R within 8 mOhm of 68")
    check(f["L"] is not None and abs(f["L"] - 210.0) <= 20, "L within 20 uH of 210")
    check(f["frame"] is not None and abs(f["frame"] - 4.0) <= 2, "the frame's error within 2 deg of 4")

    print("fit_stop_test: 2. the gains found")
    go = os.path.join(OUT, "g_found.json")
    fit(base, "--gains-out", go)
    g = json.load(open(go))["gains"] if os.path.exists(go) else None
    print("  found %s, the motor's %s" % (g, MOTOR["gains"]))
    check(g is not None and all(abs(a - b) <= 0.01 for a, b in zip(g, MOTOR["gains"])), "each gain within 0.01")

    print("fit_stop_test: 3. an accelerating free card")
    slope = areas("slope", MOTOR, [dict(FREE100, erps_per_s=600.0)])
    rc, t = fit(base + slope, "--gains", gt)
    f = figures(t)
    n_slope = len(re.findall(r"^  \S+ .*SLOPE", t, re.M))
    check(n_slope == 2, "its two windows SLOPE (%d)" % n_slope)
    check(rc == 0 and abs(f["psi"] - 15.0) <= 0.3 and abs(f["R"] - 68) <= 8 and abs(f["L"] - 210) <= 20,
          "line 1's bounds hold with it (exit %d, %s)" % (rc, f))

    print("fit_stop_test: 4. half a turn a window (40 erps), the gains 1.00 / 0.92 / 1.08")
    m2 = dict(MOTOR, gains=[1.0, 0.92, 1.08], seed=21)
    c40 = [{"erps": 40, "id": 0.0, "iq": 5.0}, {"erps": 40, "id": 0.0, "iq": 12.0}]
    whole = areas("m2", m2, [FREE100, FREE200, LOAD5, LOAD12])
    half = areas("m2h", m2, c40)
    rc, t = fit(whole + half)
    n_half = len(re.findall(r"HALF \(no --gains\)", t))
    check(n_half == 4, "without --gains the four 40-erps windows HALF, left out (%d)" % n_half)
    go2 = os.path.join(OUT, "g_m2.json")
    fit(whole, "--gains-out", go2)
    g2 = json.load(open(go2))["gains"]
    print("  the gains from the whole-turn cards: %s" % ["%.4f" % x for x in g2])
    pat = r"the pair 3:\S+ / 3:\S+: .*?R (-?[\d.]+) mOhm, L (-?[\d.]+) uH"
    rc, t = fit(whole + half, "--gains", go2)
    p40 = [(float(a), float(b)) for a, b in re.findall(pat, t)]
    print("  the 40-erps pairs, those gains: %s" % ", ".join("R %.1f mOhm L %.1f uH" % x for x in p40))
    f = figures(t)
    check(f["L"] is not None and abs(f["L"] - 210) <= 20, "with the 40-erps cards among them, L within 20 uH of 210 (%s)" % f["L"])
    check(len(p40) == 4 and all(abs(r - 68) <= 10 for r, l in p40), "the four 40-erps pairs' R within 10 mOhm")
    rc, t = fit(whole + half, "--gains", gfile("g_one.json", [1.0, 1.0, 1.0]))
    p1 = [(float(a), float(b)) for a, b in re.findall(pat, t)]
    print("  the same pairs with gains of 1 given (reported): %s" % ", ".join("R %.1f mOhm L %.1f uH" % x for x in p1))

    print("fit_stop_test: 5. the controls (the motor driven rightly, the record wrong)")
    for name, k in (("the v and w readings swapped", {"swap_vw": True}), ("the angle written negated", {"angle_sign": -1}),
                    ("the bus scaled by 1.1", {"bus_scale": 1.1})):
        srcs = areas("ctl_" + list(k)[0], MOTOR, [dict(c, **k) for c in (FREE100, FREE200, LOAD5, LOAD12)])
        rc, t = fit(srcs, "--gains", gt)
        out = [ln.strip() for ln in t.split("\n") if ln.strip().startswith("OUTSIDE") and re.search(r"the flux|R \(|L \(|the signs", ln)]
        print("  %s: exit %d; %s" % (name, rc, "; ".join(out[:3]) or "no band row OUTSIDE"))
        check(rc == 1 and out, "%s: OUTSIDE" % name)

    print("fit_stop_test: 6. the pair's accuracy (reported), 10 seeds")
    for label, hi in (("5 / 12 A", 12.0), ("5 / 20 A", 20.0)):
        Rs, Ls, steps = [], [], []
        for seed in range(10):
            m = dict(MOTOR, seed=100 + seed)
            src = areas("acc_%d_%d" % (int(hi), seed), m, [LOAD5, dict(LOAD12, iq=hi)])
            rc, t = fit(src, "--gains", gt)
            m = re.search(r"the pairs' median \(a cross-check\): R ([\d.]+) mOhm \(all \d+\), L ([\d.]+) uH", t)    # the PAIR's accuracy
            if m:
                Rs.append(float(m.group(1))); Ls.append(float(m.group(2)))
            s = num(t, r"\(([\d.]+) duty steps\)")
            if s is not None:
                steps.append(s)
        print("  %s (%.1f duty steps), the pair: R %.1f mOhm mean, %.1f sd (true 68); L %.1f uH mean, %.1f sd (true 210)" % (
            label, statistics.mean(steps), statistics.mean(Rs), statistics.pstdev(Rs), statistics.mean(Ls), statistics.pstdev(Ls)))
    print("fit_stop_test: 7. the session's cards, the moments unlike")
    run1, run2, run3 = dict(FREE100), dict(LOAD5, m2={"id": 0.0, "iq": 12.0}), dict(FREE200, m2={"id": 0.0, "iq": 10.0})
    sess = areas("sess", MOTOR, [run1, run2, run3])
    rc, t = fit(sess, "--gains", gt, "--alike", "s4660_i1")
    f = figures(t)
    print("  flux %s mWb, R %s mOhm, L %s uH" % (f["psi"], f["R"], f["L"]))
    check(rc == 0 and f["psi"] is not None and abs(f["psi"] - 15) <= 0.3 and abs(f["R"] - 68) <= 8 and abs(f["L"] - 210) <= 25,
          "exit 0 (%d), the flux, R and L within 0.3 / 8 / 25" % rc)
    check("L IS NOT FIRM" not in t, "no NOTE that L is not firm (the control for line 8)")
    check(len(re.findall(r"not named --alike: reported, not judged", t)) == 2, "the two unlike cards reported, not judged")
    rc0, _ = fit(sess, "--gains", gt)
    check(rc0 == 0, "without --alike: exit 0 (%d)" % rc0)
    rc2, t2 = fit(sess, "--gains", gt, "--alike", "s4660_i2")
    check(rc2 == 1 and re.search(r"OUTSIDE +the two moments of s4660_i2", t2), "--alike on run 2's card: OUTSIDE (the control)")

    print("fit_stop_test: 8. the expert's fault: Id a steady -1 A in both loaded moments")
    sid = areas("sess_id", MOTOR, [run1, dict(run2, id=-1.0, m2={"id": -1.0, "iq": 12.0}), dict(run3, m2={"id": -1.0, "iq": 10.0})])
    rc, t = fit(sid, "--gains", gt, "--alike", "s4660_i1")
    f = figures(t)
    pl = re.findall(r"the pair \S+ / \S+: .*?L (-?[\d.]+) uH", t)
    print("  the judged R %s mOhm, L %s uH; the pairs' L %s" % (f["R"], f["L"], pl))
    check(rc == 0 and abs(f["R"] - 68) <= 8, "R within 8 mOhm (exit %d); the judged L %s uH reported, not bounded" % (rc, f["L"]))
    check("L IS NOT FIRM" in t, "the NOTE that L is not firm")

    print("fit_stop_test: 9. the bus 0.5 V under the truth, moments.csv's volts")
    sb = areas("sess_bus", MOTOR, [dict(c, bus_scale=0.99) for c in (run1, run2, run3)])
    for called, want in (("49.0", True), ("48.5", False)):
        mp = os.path.join(OUT, "moments_%s.csv" % called)
        with open(mp, "w") as fh:
            fh.write("recording,moment,imot_A,ibat_A,volts\ns4660_i2,1,,,%s\n" % called)
        rc, t = fit(sb, "--gains", gt, "--moments", mp)
        hit = "CHECK THE BUS" in t
        print("  %s V called: %s" % (called, [ln.strip() for ln in t.split("\n") if "moments:" in ln]))
        check(hit == want, "%s V called: CHECK THE BUS %s" % (called, "printed" if want else "not printed"))
    print("fit_stop_test: 10. the two-speed L (Id -1 A; Id 0; the control: currents unlike)")
    lo, hi = dict(LOAD5, m2={"id": 0.0, "iq": 12.0}), dict(LOAD5, erps=200, m2={"id": 0.0, "iq": 12.0})
    pat = r"L at two speeds \([^)]*\): ([\d.]+) uH"
    for label, idv in (("Id -1 A", -1.0), ("Id 0", 0.0)):
        cs = [run1, FREE200] + [dict(c, id=idv, m2=dict(c["m2"], id=idv)) for c in (lo, hi)]
        rc, t = fit(areas("two_%d" % int(-idv), MOTOR, cs), "--gains", gt)
        L2 = num(t, pat)
        pl = re.findall(r"the pair \S+ / \S+: .*?L (-?[\d.]+) uH", t)
        print("  %s: L at two speeds %s uH; the single pairs' L %s" % (label, L2, pl))
        check(L2 is not None and abs(L2 - 210) <= 15, "%s: L at two speeds within 15 uH of 210 (%s)" % (label, L2))
    cs = [run1, FREE200, dict(lo, id=-1.0, m2={"id": -1.0, "iq": 12.0}), dict(hi, id=-1.0, m2={"id": -1.0, "iq": 10.0})]
    rc, t = fit(areas("two_ctl", MOTOR, cs), "--gains", gt)
    why = [ln.strip() for ln in t.split("\n") if "L at two speeds" in ln]
    print("  the control: %s" % why)
    check(bool(why) and "NOT TAKEN" in why[0] and "currents" in why[0] and "A apart" in why[0], "the currents unlike: NOT TAKEN, the currents A apart")
    print("fit_stop_test: 11. the rehearsal set (the FOC expert's three cases, the tool's words seen)")
    reh = [run1, FREE200, dict(lo, id=-1.0, m2={"id": -1.0, "iq": 12.0, "dvbus": -1.0}),
           dict(hi, id=-1.0, m2={"id": -1.0, "iq": 12.0, "dvbus": -1.0}), dict(LOAD5, erps=250)]
    rc, t = fit(areas("rehearsal", MOTOR, reh), "--gains", gt)
    for ln in t.split("\n"):
        if re.search(r"DUTY \d+ OVER|the bus moved|L at two speeds|L IS NOT FIRM|^  the pair ", ln):
            print("  | " + ln.strip()[:200])
    f = figures(t)
    print("  exit %d; R %s mOhm, L %s uH" % (rc, f["R"], f["L"]))
    check(len(re.findall(r"DUTY \d+ OVER 218", t)) == 2, "the 250-erps card's two windows: DUTY ... OVER 218, left out")
    check(len(re.findall(r"the bus moved -1\.0 V", t)) == 2, "both loaded pairs: the bus moved -1.0 V")
    L2 = num(t, pat)
    check(L2 is not None and abs(L2 - 210) <= 15 and f["R"] is not None and abs(f["R"] - 68) <= 8,
          "the bus 1 V lower in m2: L at two speeds within 15 uH (%s), R within 8 mOhm (%s)" % (L2, f["R"]))
    check(re.search(r"the pair \S+ / \S+: .*?L 1[5-6]\d\.\d uH", t) and L2 is not None, "Id -1 A: the pair's L (about 159) and the two speeds' printed side by side")
    print("fit_stop_test: %s" % ("ALL OK" if not fails else "%d FAILED: %s" % (len(fails), "; ".join(fails))))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
