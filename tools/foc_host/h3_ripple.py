#!/usr/bin/env python3
"""H3 (active/proposals/fast-current-loop-shadow.md in ebike-docs): the steady per-sample Iq ripple of the 2026-12-04
signal captures, and how near 0 each candidate per-pass rate measure reads on steady data.

Input: capture regions (two slots of 33 pages: a header page and 32 pages of 1024 records of 8 bytes, the layout of
tools/diag/decode.py at 8f4f5cd), as FILE@SLOT; or a RAM capture as HEADER.bin+BUFFER.bin (one header page + 8 KB).
Per record: three raw phase readings, the hall pattern, drive enabled, and the angle ISR1 used (angle_for_id_prev).
Id / Iq are re-typed from ISR1 (Clarke with beta from Iv - Iw, motor.c:1174; park with sin_table, both from motor.c;
the common-mode correction of motor.c:1083-1086 is not applied: the captures' builds predate it).

Units: ISR1's Park output is 8 x the ADC counts the law, the trip and the levels use; every figure printed is /8.

Measures, each the largest absolute value over the capture (a steady capture should read near 0):
  d16     mean of the last 16 Park samples of a pass - mean of the first 16 (pass = 95 cycles, Park on the first 64)
  d32     the same with 32
  pp      the pass mean - the previous pass mean
  rng1    max - min of single samples within a pass (ripple)
  rng8    max - min of 8-sample means within a pass
  sec1    one hall sector's mean - the previous sector's (every cycle sampled)
  turn    one electrical turn's mean (6 sectors) - the previous turn's (every cycle sampled)
  sec1p / turnp  the same, from only the cycles that have a Park result today (64 of 95)
"""
import math
import struct
import sys

PAGE, DATA_PAGES, SAMPLES = 256, 32, 1024
SLOT_PAGES = 1 + DATA_PAGES
MAGIC = 0x47414944
HDR_FMT = "<IHHBBBBHHHHHBBHHHHHHHBB"
HDR_FIELDS = ["magic", "version", "build_id", "trigger", "decimation", "slot", "result_gen",
              "samples", "pwm_hz", "bias_u", "bias_v", "bias_w", "cordic_offset",
              "hall_reference_angle", "duty_start", "duty_end", "erps_start", "erps_end",
              "lead_start_q8_8", "lead_end_q8_8", "battery_voltage_x1000",
              "adc_battery_current", "hall_calib_state"]
PASS, PARK = 95, 64


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def mult_q15(a, b):
    return s16((a * b + 0x4000) >> 15)


def load_sin_table(path):
    src = open(path, encoding="utf-8", errors="replace").read()
    start = src.index("const int16_t sin_table[SIN_TABLE_SIZE] = {")
    body = src[src.index("{", start) + 1: src.index("};", start)]
    vals = [int(v) for v in body.replace("\n", " ").split(",") if v.strip()]
    assert len(vals) == 256
    return vals


def load(spec):
    if "+" in spec:
        hf, bf = spec.split("+")
        sb = open(hf, "rb").read()[:PAGE] + open(bf, "rb").read()
    else:
        f, s = spec.rsplit("@", 1)
        b = open(f, "rb").read()
        base = int(s) * SLOT_PAGES * PAGE
        sb = b[base:base + SLOT_PAGES * PAGE]
    h = dict(zip(HDR_FIELDS, struct.unpack_from(HDR_FMT, sb, 0)))
    if h["magic"] != MAGIC:
        raise ValueError("%s: no capture header" % spec)
    recs = []
    for k in range(min(h["samples"], SAMPLES)):
        w0, w1, w2, w3 = struct.unpack_from("<4H", sb, PAGE + 8 * k)
        recs.append((w0 & 0xFFF, w1 & 0xFFF, w2 & 0xFFF, (w0 >> 12) & 7, (w1 >> 12) & 1, w3))
    return h, recs


def iq_series(h, recs, sin):
    q, hall = [], []
    for r1, r2, r3, hp, en, angle in recs:
        if not en:
            return None, None
        iu, iv, iw = (r1 - h["bias_u"]) << 3, (r2 - h["bias_v"]) << 3, (r3 - h["bias_w"]) << 3
        al = s16((((iu << 1) - (iv + iw)) * 5461) >> 14)
        be = s16(((iv - iw) * 9459) >> 14)
        th = ((angle + (h["cordic_offset"] << 8)) & 0xFFFF) >> 8
        s, c = sin[th], sin[(th + 64) & 255]
        q.append(s16(mult_q15(be, c) - mult_q15(al, s)) / 8.0)
        hall.append(hp)
    return q, hall


def mean(x):
    return sum(x) / len(x)


def worst(seq):
    return max(abs(v) for v in seq) if seq else float("nan")


def measures(q, hall):
    out = {}
    passes = [q[k * PASS:k * PASS + PARK] for k in range(len(q) // PASS)]
    out["passes"] = len(passes)
    out["d16"] = worst([mean(p[-16:]) - mean(p[:16]) for p in passes])
    out["d32"] = worst([mean(p[-32:]) - mean(p[:32]) for p in passes])
    pm = [mean(p) for p in passes]
    out["pp"] = worst([pm[i + 1] - pm[i] for i in range(len(pm) - 1)])
    out["rng1"] = max(max(p) - min(p) for p in passes)
    out["rng8"] = max(max(b) - min(b) for b in ([mean(p[i:i + 8]) for i in range(0, PARK, 8)] for p in passes))
    for tag, keep in (("", lambda k: True), ("p", lambda k: (k % PASS) < PARK)):
        segs, s0 = [], None
        for k in range(1, len(q)):
            if hall[k] != hall[k - 1]:
                if s0 is not None:
                    seg = [q[j] for j in range(s0, k) if keep(j)]
                    if seg:
                        segs.append(seg)
                s0 = k
        m = [mean(s) for s in segs]
        out["sec1" + tag] = worst([m[i + 1] - m[i] for i in range(len(m) - 1)])
        out["turn" + tag] = worst([mean(m[i + 6:i + 12]) - mean(m[i:i + 6]) for i in range(len(m) - 11)])
        if tag == "":
            out["sectors"] = len(segs)
    return out


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    sin = load_sin_table(argv[1])
    cols = ["d16", "d32", "pp", "rng1", "rng8", "sec1", "turn", "sec1p", "turnp"]
    print("%-40s %5s %4s %5s %4s %4s | %s" % ("capture", "erps", "duty", "q", "pss", "sect",
                                              " ".join("%6s" % c for c in cols)))
    for spec in argv[2:]:
        h, recs = load(spec)
        q, hall = iq_series(h, recs, sin)
        name = spec.split("/")[-1]
        if q is None or h["decimation"] != 1:
            print("%-40s skipped: %s" % (name, "drive off in the window" if q is None else
                                         "decimation %d" % h["decimation"]))
            continue
        m = measures(q, hall)
        print("%-40s %2d-%-2d %4d %5.0f %4d %4d | %s" % (name, h["erps_start"], h["erps_end"],
              (h["duty_end"] + 0x80) >> 8, mean(q), m["passes"], m["sectors"],
              " ".join("%6.0f" % m[c] for c in cols)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
