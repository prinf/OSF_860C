#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""kfit_test.py - kfit.py against two power-ons made from known values (M37 commit 3). Writes its files into the
folder given (default: the current one)."""
import math
import os
import subprocess
import sys

D = sys.argv[1] if len(sys.argv) > 1 else "."
PSI, K, R = 0.01526, 26.0, 0.070            # the "truth": Wb, counts per amp, ohm
APS, VPS = 0.16 * 25 / 27, 0.0852


def power_on(session, cq, cd, erps, volt, n, settle, rel_frac=0.0, frozen=1):
    """the sums of n identical passes that satisfy the balance exactly (s_in rounded to an integer; batt chosen so)"""
    s_em = n * erps * cq
    s_cu = n * (cd * cd + cq * cq)
    p = 1.5 * 2 * math.pi * (PSI / K) * s_em + 1.5 * (R / K ** 2) * s_cu      # watts x passes
    s_in = round(p / (APS * VPS))
    batt = s_in / (n * volt)
    s_rel = int(rel_frac * s_em)
    return ("  trip_session = %d\n" % session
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
check("-> k = 26.00 counts per amp" in out, "k recovered as 26.00", out)
check("R = 70.0 mOhm" in out, "R recovered as 70.0 mOhm", out)
check("they differ by 0.00 %" in out, "with the true R_c each power-on alone gives the same psi / k", out)
check("session 7: 36000 passes (180 s), 400 settling" in out and "session 8:" in out, "the two sessions read", out)

# the order of the files does not matter; two files give the same
f2a, f2b = os.path.join(D, "kfit_a.txt"), os.path.join(D, "kfit_b.txt")
with open(f2a, "w") as f:
    f.write(lo)
with open(f2b, "w") as f:
    f.write(hi)
rc2, out2 = run([f2a, f2b, "--rc", "%.6f" % (R / K)])
check(rc2 == 0 and "-> k = 26.00 counts per amp" in out2 and "R = 70.0 mOhm" in out2, "two files", out2)

# psi scales k; amps per step scales both
rc, out = run([f1, "--psi", "0.03052", "--rc", "%.6f" % (R / K)])
check("-> k = 52.00 counts per amp" in out, "psi doubled doubles k", out)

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
check(rc == 0 and "-> k = 26.00 counts per amp" in out, "three power-ons, two named", out)

# M37 commit 4: the freeze. The real day: the ride to the hill (not frozen, replaced), Part 1 and Part 2 frozen, a ride
# home (not frozen) - only the frozen pair is taken; a missing Save is refused, also when named
f7 = os.path.join(D, "kfit_day.txt")
with open(f7, "w") as f:
    f.write(power_on(6, 400, -10, 120, 600, 50000, 0, frozen=0) + hi + lo + power_on(9, 450, -10, 130, 600, 60000, 0, frozen=0))
rc, out = run([f7, "--rc", "%.6f" % (R / K)])
check(rc == 0 and "-> k = 26.00 counts per amp" in out and "session 7:" in out and "session 8:" in out,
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

print("kfit_test (M37 commits 3 / 4): %s" % ("ALL OK" if not fails else "%d FAILED" % fails))
sys.exit(1 if fails else 0)
