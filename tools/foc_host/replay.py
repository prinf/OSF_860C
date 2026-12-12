#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""replay.py - the rows replay.c reads (window record u v w zero_u zero_v zero_w angle duty lead vbus), from:

    python3 -I replay.py block DUMP [--base B] [--vbus V] [--block N]
        a PWM-RAW block of a recorder dump (a dump of the region or of the area, as rec_decode.py reads it), by
        rec_decode.py's own decoder (locate, area, walk, pw_windows, pw_lead): every window, its records oldest first,
        the zero levels of its own state, the lead in force where the block holds it (553 on; -1 elsewhere) and the
        window's bus. 549's blocks hold neither: no lead, the bus from --vbus (default 49 V)
    python3 -I replay.py model DUMP START [START ...]
        the model's records (l1w's L1W_PWMRAW file): a window of 256 records from each START (a cycle number), zero
        2048, the model's own lead and bus

The rows go to stdout."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "diag"))
import rec_decode as D       # noqa: E402

PW_N = D.PW_N


def block_rows(path, base=None, vbus=49.0, which=0):
    img, why = D.locate(open(path, "rb").read(), base)
    if img is None:
        raise SystemExit("replay.py: %s" % why)
    ar, why = D.area(img)
    if ar is None:
        raise SystemExit("replay.py: %s" % why)
    blocks = [h for h in D.walk(img, ar["epoch"])[0] if D.name(h) == "PWM-RAW"]
    if which >= len(blocks):
        raise SystemExit("replay.py: %d PWM-RAW blocks in the dump, no block %d" % (len(blocks), which))
    h = blocks[which]
    bad = D.form_problems(h)
    if bad:
        raise SystemExit("replay.py: the block's form: %s" % bad)
    return rows_of(h, vbus)


def rows_of(h, vbus=49.0):
    """the rows of a decoded PWM-RAW block (rec_decode's header dict)"""
    out = []
    for k, (st, recs) in enumerate(D.pw_windows(h)):
        for i, r in enumerate(recs):
            lead = D.pw_lead(st, i, h["pre_n"])
            vb = vbus if st["vbus"] is None else st["vbus"] * D.D.V_PER_STEP
            out.append((k, i, r["i1"], r["i2"], r["i3"], st["bias_u"], st["bias_v"], st["bias_w"], r["angle"], r["duty"],
                        -1 if lead is None else lead, vb))
    return out


def model_rows(path, starts):
    lines = [ln.split() for ln in open(path)]
    by_n = {int(x[0]): x for x in lines}
    out = []
    for k, s in enumerate(starts):
        for i in range(PW_N):
            x = by_n.get(s + i)
            if x is None:
                raise SystemExit("replay.py: the model's file has no cycle %d" % (s + i))
            out.append((k, i, int(x[1]), int(x[2]), int(x[3]), 2048, 2048, 2048, int(x[4]), int(x[5]), int(x[6]), float(x[8])))
    return out


def main(argv):
    if len(argv) >= 2 and argv[0] == "block":
        base = vbus = None
        which = 0
        a = argv[2:]
        while a:
            if a[0] == "--base" and len(a) > 1: base = int(a[1], 0); a = a[2:]
            elif a[0] == "--vbus" and len(a) > 1: vbus = float(a[1]); a = a[2:]
            elif a[0] == "--block" and len(a) > 1: which = int(a[1]); a = a[2:]
            else: raise SystemExit(__doc__)
        rows = block_rows(argv[1], base, 49.0 if vbus is None else vbus, which)
    elif len(argv) >= 3 and argv[0] == "model":
        rows = model_rows(argv[1], [int(x) for x in argv[2:]])
    else:
        raise SystemExit(__doc__)
    sys.stdout.write("".join("%d %d %d %d %d %d %d %d %d %d %d %.3f\n" % r for r in rows))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
