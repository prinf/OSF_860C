#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""l1x_compare.py - the review of 477 (2026-12-10, section 3.5): M49's L1 across two compiles.

  python3 -I l1x_compare.py ./glue_rel_m49 ./glue_rel_l1x_437

Runs `l1dump` of 477's compile (the law latched from power-on) and of 437's own compile (373 + M43: mode 2 at the level
setting) and compares their lines (one per run of L1's sweep: a hash of duty, q and erps in every ms). Exit 0 when
there are more than 1,000 runs and none differs. The control: the same 477 binary with the latch withheld
(`L1X_NOLATCH=1`: mode 3, 469's law) against 437 - more than 100 runs must differ, so the comparison can fail.
"""
import os, subprocess, sys


def dump(exe, env=None):
    e = dict(os.environ)
    if env:
        e.update(env)
    r = subprocess.run([exe, "l1dump"], capture_output=True, text=True, timeout=3600, env=e)
    if r.returncode:
        sys.exit("l1x_compare: %s l1dump exited %d" % (exe, r.returncode))
    return r.stdout.splitlines()


def main(argv):
    a, b = dump(argv[1]), dump(argv[2])
    n = len(a)
    diff = sum(1 for x, y in zip(a, b) if x != y) + abs(len(a) - len(b))
    ms = sum(int(l.split(": ")[1].split()[0]) for l in a)
    c = dump(argv[1], {"L1X_NOLATCH": "1"})
    cdiff = sum(1 for x, y in zip(c, b) if x != y)
    print("glue_rel_l1x: 477's code latched from power-on against 437's own compile in mode 2: %d runs, %d ms, %d differ;"
          " the control (477 not latched): %d of %d differ" % (n, ms, diff, cdiff, len(c)))
    ok = n > 1000 and diff == 0 and cdiff > 100
    print("glue_rel_l1x: %s" % ("ALL OK" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
