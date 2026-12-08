#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""kfit_test.py - kfit.py against two power-ons made from known values (M37 commit 3; M37 review m1 / m2: no two-point
k on a fail, the 30 % rule, both fluxes, the amps per step, esw). Writes its files into the folder given (default: the
current one)."""
import math
import os
import subprocess
import sys

D = sys.argv[1] if len(sys.argv) > 1 else "."
PSI, K, R = 0.01526, 26.0, 0.070            # the "truth": Wb, counts per amp, ohm
APS, VPS = 0.16 / 1.12, 0.0852             # kfit's defaults (M37 review m2: the hub's amps per step)


def power_on(session, cq, cd, erps, volt, n, settle, rel_frac=0.0, frozen=1, gen=None):
    """the sums of n identical passes that satisfy the balance exactly (s_in rounded to an integer; batt chosen so)"""
    s_em = n * erps * cq
    s_cu = n * (cd * cd + cq * cq)
    p = 1.5 * 2 * math.pi * (PSI / K) * s_em + 1.5 * (R / K ** 2) * s_cu      # watts x passes
    s_in = round(p / (APS * VPS))
    batt = s_in / (n * volt)
    s_rel = int(rel_frac * s_em)
    return ("  trip_session = %d\n  trip_gen = %d\n" % (session, 40 + 3 * session if gen is None else gen)
            + "  k_s_in = %d\n  k_s_em = %d\n  k_s_cu = %d\n  k_s_rel = %d\n  k_n = %d\n  k_batt_sum = %d\n  k_erps_sum = %d\n  k_settle = %d\n"
            "  k_frozen = %d\n" % (s_in, s_em, s_cu, s_rel, n, round(batt * n), erps * n, settle, frozen))


def run(args):
    r = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "kfit.py")] + args,
                       capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


fails = 0


def check(cond, what, out=""):
    global fails
    if not cond:
        fails += 1
        print("FAIL: %s\n%s" % (what, out))


hi = power_on(7, 700, -20, 150, 590, 36000, 400)      # about 13 A
lo = power_on(8, 330, -10, 150, 600, 36000, 300)      # about 6 A
# the read-out holds both pages, and a third power-on without sums (n 0) and a repeat of one page
z = power_on(9, 0, 0, 150, 600, 1, 0).replace("k_n = 1", "k_n = 0")
f1 = os.path.join(D, "kfit_two.txt")
with open(f1, "w") as f:
    f.write("header\n" + hi + "other = 1\n" + lo + z + hi)
rc, out = run([f1, "--rc", "%.6f" % (R / K)])
check(rc == 0 and "RESULT: PASS" in out, "two clean power-ons pass", out)
check("-> k = 26.00 (psi 15.26 mWb), 24.82 (psi 14.57 mWb) counts per amp" in out, "k recovered as 26.00", out)
check("R = 70.0 mOhm" in out, "R recovered as 70.0 mOhm", out)
check("the two alone differ by 0.00 %" in out, "with the true R_c each power-on alone gives the same psi / k", out)
check("session 7: 36000 passes (180 s), 400 settling" in out and "session 8:" in out, "the two sessions read", out)

# the order of the files does not matter; two files give the same
f2a, f2b = os.path.join(D, "kfit_a.txt"), os.path.join(D, "kfit_b.txt")
with open(f2a, "w") as f:
    f.write(lo)
with open(f2b, "w") as f:
    f.write(hi)
rc2, out2 = run([f2a, f2b, "--rc", "%.6f" % (R / K)])
check(rc2 == 0 and "-> k = 26.00 (psi 15.26 mWb), 24.82 (psi 14.57 mWb) counts per amp" in out2 and "R = 70.0 mOhm" in out2, "two files", out2)

# psi scales k; amps per step scales both
rc, out = run([f1, "--psi", "0.03052", "--rc", "%.6f" % (R / K), "--force"])    # R_c x k no longer fits: forced
check("-> k = 26.00 (psi 15.26 mWb), 24.82 (psi 14.57 mWb), 52.00 (psi 30.52 mWb) counts per amp" in out,
      "psi doubled doubles k (printed beside the two fluxes in the docs)", out)

# a wrong R_c: the power-ons alone disagree, and the pass rule says so
rc, out = run([f1, "--rc", "0.0100"])
check(rc == 1 and "NOT A PASS" in out and "the two power-ons alone differ" in out, "a wrong R_c fails the 3 % rule", out)

# the same current twice: not separated
f3 = os.path.join(D, "kfit_same.txt")
with open(f3, "w") as f:
    f.write(hi + power_on(8, 690, -20, 150, 590, 36000, 0))
rc, out = run([f3])
check(rc != 0 and ("not separated" in out or "no fit" in out), "the same current twice is refused", out)

# two speed bands
f4 = os.path.join(D, "kfit_speed.txt")
with open(f4, "w") as f:
    f.write(hi + power_on(8, 330, -10, 200, 600, 36000, 0))
rc, out = run([f4, "--rc", "%.6f" % (R / K)])
check(rc == 1 and "not one speed band" in out, "two speed bands are refused", out)

# s_rel over 1 % and too few passes
f5 = os.path.join(D, "kfit_rel.txt")
with open(f5, "w") as f:
    f.write(power_on(7, 700, -20, 150, 590, 5000, 0, rel_frac=0.02) + lo)
rc, out = run([f5, "--rc", "%.6f" % (R / K)])
check(rc == 1 and "s_rel is 2.00 % of s_em" in out and "under 30 s summed" in out, "s_rel and a short run flagged", out)

# three power-ons with sums: refused unless named
f6 = os.path.join(D, "kfit_three.txt")
with open(f6, "w") as f:
    f.write(hi + lo + power_on(9, 500, -10, 150, 600, 36000, 0))
rc, out = run([f6])
check(rc == 2 and "need exactly two" in out, "three power-ons refused", out)
rc, out = run([f6, "--sessions", "8", "7", "--rc", "%.6f" % (R / K)])
check(rc == 0 and "-> k = 26.00 (psi 15.26 mWb), 24.82 (psi 14.57 mWb) counts per amp" in out, "three power-ons, two named", out)

# M37 commit 4: the freeze. The real day: the ride to the hill (not frozen, replaced), Part 1 and Part 2 frozen, a ride
# home (not frozen) - only the frozen pair is taken; a missing Save is refused, also when named
f7 = os.path.join(D, "kfit_day.txt")
with open(f7, "w") as f:
    f.write(power_on(6, 400, -10, 120, 600, 50000, 0, frozen=0) + hi + lo + power_on(9, 450, -10, 130, 600, 60000, 0, frozen=0))
rc, out = run([f7, "--rc", "%.6f" % (R / K)])
check(rc == 0 and "-> k = 26.00 (psi 15.26 mWb), 24.82 (psi 14.57 mWb) counts per amp" in out and "session 7:" in out and "session 8:" in out,
      "the two frozen parts taken among unfrozen rides", out)
f8 = os.path.join(D, "kfit_nosave.txt")
with open(f8, "w") as f:
    f.write(hi + power_on(8, 330, -10, 150, 600, 36000, 300, frozen=0))     # Part 2's Save forgotten
rc, out = run([f8])
check(rc == 2 and "need exactly two FROZEN" in out and "not frozen: sessions [8]" in out, "a missing Save refused", out)
rc, out = run([f8, "--sessions", "7", "8", "--rc", "%.6f" % (R / K)])
check(rc == 1 and "session 8 is not frozen" in out and "NOT A PASS" in out, "a named unfrozen page is not a pass", out)
f9 = os.path.join(D, "kfit_gap.txt")
with open(f9, "w") as f:
    f.write(hi + power_on(9, 330, -10, 150, 600, 36000, 300))              # two frozen, not consecutive
rc, out = run([f9, "--rc", "%.6f" % (R / K)])
check(rc == 1 and "not two consecutive power-ons" in out, "non-consecutive sessions are not a pass", out)

# M37 delta review D4: the sessions and record numbers used are printed (the rider's noted numbers are the check)
rc, out = run([f7, "--rc", "%.6f" % (R / K)])
check("USED: session 7, record number 61 (the display showed 61); session 8, record number 64 (the display showed 64) - compare" in out,
      "the record numbers used printed", out)
rc, out = run([f6, "--sessions", "8", "7", "--rc", "%.6f" % (R / K)])
check("USED: session 7, record number 61 (the display showed 61); session 8, record number 64" in out, "named sessions: printed in order", out)
f12 = os.path.join(D, "kfit_gen.txt")
with open(f12, "w") as f:
    f.write(power_on(7, 700, -20, 150, 590, 36000, 400, gen=300) + power_on(8, 330, -10, 150, 600, 36000, 300, gen=256))
rc, out = run([f12, "--rc", "%.6f" % (R / K)])
check("record number 300 (the display showed 45); session 8, record number 256 (the display showed 1)" in out,
      "the display's byte: ((gen - 1) mod 255) + 1", out)

# M37 review m1 / m2
truth_rc = "%.6f" % (R / K)
# the order: each power-on alone before the two-point result; the assumption printed
rc, out = run([f1, "--rc", truth_rc])
check(out.find("session 7 alone with R_c") < out.find("two-point:") and "session 8 alone with R_c" in out
      and "-> k = 26.00 (psi 15.26 mWb), 24.82 (psi 14.57 mWb)\n" in out, "each power-on alone first, k for both fluxes", out)
check("ASSUMED: 0.14286 A per battery step (the hub's display = 1.12 x BMS); the firmware's cautious 0.14815 A per step"
      " would give every k 3.6 % lower" in out, "the amps-per-step assumption printed", out)
# the firmware's amps per step: every k 3.6 % lower (k scales as 1 / A per step)
rc, out = run([f1, "--rc", truth_rc, "--amps-per-step", "%.6f" % (0.16 * 25 / 27)])
check("0.14815 A per battery step (given)" in out and "-> k = 25.07 (psi 15.26 mWb)" in out,
      "the firmware's amps per step gives k 25.07", out)
# a switching loss share: the motor's power is the input less it, so psi / k shrinks and k grows (1 / 0.95)
rc, out = run([f1, "--esw", "0.05"])
check("switching loss 5.0 % of the input" in out and "two-point: psi / k = 5.5758e-04" in out
      and "-> k = 27.37 (psi 15.26 mWb)" in out, "esw 5 % gives psi / k x 0.95 and k 26 / 0.95 = 27.37 (the sign of esw)", out)
# one current level (the review's case): NOT A PASS and no two-point k; with --force it is printed, marked
f10 = os.path.join(D, "kfit_one.txt")
with open(f10, "w") as f:
    f.write(hi + power_on(8, 695, -20, 150, 590, 36000, 0))
rc, out = run([f10, "--rc", truth_rc])
check(rc == 1 and "NOT A PASS" in out and "two-point:" not in out and "counts per amp" not in out
      and "two-point k and R: not printed (NOT A PASS; --force prints them)" in out, "one current level: no k", out)
check("session 7 alone with R_c" in out and "session 8 alone with R_c" in out, "one current level: the alone values", out)
rc, out = run([f10, "--rc", truth_rc, "--force"])
check(rc == 1 and "two-point: psi / k" in out and "[--force: NOT A PASS, do not use]" in out, "--force prints, marked", out)
# a fail other than the 30 % rule hides the k too (a wrong R_c)
rc, out = run([f1, "--rc", "0.0100"])
check(rc == 1 and "counts per amp" not in out, "no two-point k on a 3 % fail", out)
# the 30 % current rule alone, with exact data (every other check passes): 1.2 x is refused, 1.4 x passes
for cq_lo, ratio_ok in ((585, False), (490, True)):
    f11 = os.path.join(D, "kfit_ratio.txt")
    with open(f11, "w") as f:
        f.write(hi + power_on(8, cq_lo, -17, 150, 590, 36000, 0))
    rc, out = run([f11, "--rc", truth_rc])
    if ratio_ok:
        check(rc == 0 and "RESULT: PASS" in out, "currents 1.4 x apart pass the 30 % rule", out)
    else:
        check(rc == 1 and "differ by under 30 %" in out and "differ by 0.00 %" in out and "counts per amp" not in out,
              "currents 1.2 x apart fail the 30 % rule alone", out)

print("kfit_test (M37 commits 3 / 4): %s" % ("ALL OK" if not fails else "%d FAILED" % fails))
sys.exit(1 if fails else 0)
