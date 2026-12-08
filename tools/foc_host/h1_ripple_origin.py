#!/usr/bin/env python3
"""H1 step 0 (ebike-docs research/foc/h1-model-2026-12-08.md): where the six-per-turn Iq ripple of the 2026-12-04
steady captures comes from. Part 1 folds Id, Iq, |I| and the phase-current sum by the position inside the hall sector
(an angle error shows in Id with |I| steady; a real current ripple shows in |I|). Part 2 measures the recorded Park
angle's step per cycle inside the sectors and at the hall fronts (a re-snapping angle jumps at the fronts).
Usage: h1_ripple_origin.py MOTOR_C CAPTURE@SLOT | HDR.bin+BUF.bin ..."""
import sys, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import h3_ripple as H
sin = H.load_sin_table(sys.argv[1])
NB = 6
for spec in sys.argv[2:]:
    h, recs = H.load(spec)
    rows = []
    for r1, r2, r3, hp, en, angle in recs:
        iu, iv, iw = (r1-h["bias_u"])<<3, (r2-h["bias_v"])<<3, (r3-h["bias_w"])<<3
        al = H.s16((((iu<<1)-(iv+iw))*5461)>>14); be = H.s16(((iv-iw)*9459)>>14)
        th = ((angle+(h["cordic_offset"]<<8))&0xFFFF)>>8
        s, c = sin[th], sin[(th+64)&255]
        d = H.s16(H.mult_q15(al,c)+H.mult_q15(be,s))/8; q = H.s16(H.mult_q15(be,c)-H.mult_q15(al,s))/8
        rows.append((hp, d, q, math.hypot(al, be)/8, (iu+iv+iw)/8, angle))
    # position inside the sector: index since the last hall change / that sector's length
    bins = [[[] for _ in range(4)] for _ in range(NB)]
    s0 = None; persector = {}
    for k in range(1, len(rows)):
        if rows[k][0] != rows[k-1][0]:
            if s0 is not None:
                L = k - s0
                for j in range(s0, k):
                    b = min(NB-1, (j-s0)*NB//L)
                    for m, v in enumerate((rows[j][1], rows[j][2], rows[j][3], rows[j][4])): bins[b][m].append(v)
                hp = rows[s0][0]; persector.setdefault(hp, []).append(sum(r[2] for r in rows[s0:k])/L)
            s0 = k
    mean = lambda x: sum(x)/len(x)
    print("%s  erps %d  duty %d" % (spec.split("/")[-1], h["erps_start"], (h["duty_end"]+0x80)>>8))
    print("  position in sector:  " + " ".join("%5d%%" % (100*(2*b+1)//(2*NB)) for b in range(NB)))
    for m, nm in enumerate(("Id", "Iq", "|I|", "Iu+Iv+Iw")):
        print("  %-8s            " % nm + " ".join("%6.0f" % mean(bins[b][m]) for b in range(NB)))
    print("  Iq mean by hall pattern: " + ", ".join("%d: %.0f" % (p, mean(v)) for p, v in sorted(persector.items())))
    a = [r[5] for r in rows]; hps = [r[0] for r in rows]
    st = [((a[k] - a[k - 1]) & 0xFFFF) for k in range(1, len(a))]
    st = [x - 65536 if x >= 32768 else x for x in st]
    inner = [st[k - 1] for k in range(1, len(a)) if hps[k] == hps[k - 1]]
    front = [st[k - 1] for k in range(1, len(a)) if hps[k] != hps[k - 1]]
    deg = 360 / 65536
    print("  angle step deg/cycle: ideal %.2f; inside sectors mean %.2f (%.2f ... %.2f); at the fronts mean %.2f (%.2f ... %.2f)"
          % (h["erps_start"] * 360 / 19048, mean(inner) * deg, min(inner) * deg, max(inner) * deg,
             mean(front) * deg, min(front) * deg, max(front) * deg))
