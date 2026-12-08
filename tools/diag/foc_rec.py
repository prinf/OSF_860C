#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Print the regulator's record (foc_rec.h; stand images from build 123): a file with the 788 bytes
(784 until build 131: eight hold causes instead of ten; told apart by the length) of `foc_rec` as read from RAM over the debug link (address from the map; freeze it first: write
cmd = 2, read, then write cmd = 1 to clear).
usage: foc_rec.py <dump> [--pack V]      --pack: pack voltage for the applied vector in volts"""
import struct, sys

SIZE = 788
SIZE_131 = 784      # builds 123 ... 131: holds[8] at 40, aborts at 56, cells at 64
SPEED = ["170-229", "230-259", "260-289", "290-329", "330-369", "370+"]
LOAD = ["Iq under 100", "Iq 100-300", "Iq above 300"]
CUT = ["phase RMS cut", "motor RMS cut", "slow battery limit", "overshoot cutback", "duty target below the duty",
       "battery reading above target", "phase estimate / pack voltage", "brake"]
STATE = ["idle", "dry", "acting", "on its way back to 0"]
DEG = 360.0 / 65536.0


def bits(v):
    return ", ".join(CUT[i] for i in range(8) if v & (1 << i)) or "none"


def main():
    args = sys.argv[1:]
    pack = None
    if "--pack" in args:
        i = args.index("--pack")
        pack = float(args[i + 1])
        del args[i:i + 2]
    d = open(args[0], "rb").read()
    if len(d) not in (SIZE, SIZE_131):
        print("%s: %d bytes, expected %d (or %d: builds 123 ... 131)" % (args[0], len(d), SIZE, SIZE_131))
        return 1
    n_holds = 10 if len(d) == SIZE else 8
    off_aborts = 40 + 2 * n_holds
    off_cells = off_aborts + 8
    cmd, state, clears, trips, cut_last, cut_or, trip_state, _, entries, passes = struct.unpack_from("<8B2H", d, 0)
    exits = struct.unpack_from("<14H", d, 12)
    holds = struct.unpack_from("<%dH" % n_holds, d, 40)
    aborts = struct.unpack_from("<8B", d, off_aborts)
    print("regulator record: cmd %d, %s, clear number %d, %d passes (%.1f s) since the clear"
          % (cmd, "FROZEN" if state & 1 else "running - NOT frozen: the numbers may be one sample apart", clears, passes, passes * 0.005))
    print("  runs started %d; ended by cause: %s" % (entries, " ".join("%d:%d" % (i, n) for i, n in enumerate(exits) if n) or "none"))
    print("  passes held by cause: %s" % (" ".join("%d:%d" % (i, n) for i, n in enumerate(holds) if n) or "none"))
    print("  aborts by cause: %s" % (" ".join("%d:%d" % (i, n) for i, n in enumerate(aborts) if n) or "none"))
    print("  phase-current trips %d%s" % (trips, "" if not trips else
          "; before the last: %s; regulator %s; all trips: %s" % (bits(cut_last), STATE[trip_state] if trip_state < 4 else trip_state, bits(cut_or))))
    for s in range(6):
        for l in range(3):
            n, bound, pin, act, erps, i_d, i_q, vd, vq, batt, app, want = struct.unpack_from("<4HI4iI2i", d, off_cells + 40 * (3 * s + l))
            print("  cell[%d][%d] = %d %d %d %d %d %d %d %d %d %d %d %d" % (s, l, n, bound, pin, act, erps, i_d, i_q, vd, vq, batt, app, want))
            if not n:
                continue
            volt = "" if pack is None else " = %.2f / %.2f V" % (vd / n * pack / 1680.0, vq / n * pack / 1680.0)
            print("    -> %s erps, %s%s: %d samples, mean %.1f erps, Id %.1f / Iq %.1f counts, vector %.1f / %.1f compare counts%s,"
                  % (SPEED[s], LOAD[l], " - AT ITS END" if n >= 65535 else "", n, erps / n, i_d / n, i_q / n, vd / n, vq / n, volt))
            print("       battery %.2f steps, angle applied %.2f deg, wanted %.2f deg; at a bound %.1f %%, duty 244+ %.1f %%, acting %.1f %%"
                  % (batt / n, app / n * DEG, want / n * DEG, 100.0 * bound / n, 100.0 * pin / n, 100.0 * act / n))
    return 0


if __name__ == "__main__":
    sys.exit(main())
