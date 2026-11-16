#!/usr/bin/env python3
"""Decode a diagnostics round-1 flash dump (branch diag_round1, 2026-11-16).

Input: the saved region read at the laptop with the battery disconnected, e.g.
    JLinkExe ...  savebin capture.bin 0x1000A000 0x4200
Two slots of 33 pages (256 bytes): page 0 = header (layout = diag_header_fields_t in
diag_analysis.h, CRC16 over header bytes 0..253 + the 8192 data bytes in bytes
254..255), pages 1..32 = 1024 capture records of 8 bytes.

Per slot: header printout, validity, a CSV of the samples, and the page values
recomputed from the samples with the firmware's own integer arithmetic
(diag_analysis.c), compared with the page values stored in the header (= what the
display showed). P2 is a live page (hall table, interrupt maxima, stack) and is only
printed, not recomputed.

Timing note: each record's angle (ui16_angle_for_id_prev_q8_8) is the angle ISR0
computed in that PWM cycle; the current sampled at the start of ISR1 flowed under
the voltage set one PWM step earlier, so the stored angle is one PWM step (52.5 us)
newer than the voltage behind the sampled current. The firmware's own Id/Iq use the
same pairing; the on-board pages do too.

Plain Python 3, no numpy.
usage: decode.py capture.bin [--out DIR] [--check] [--motor-c PATH]
"""
import argparse
import math
import os
import struct
import sys

PAGE = 256
DATA_PAGES = 32
SLOT_PAGES = 1 + DATA_PAGES
SAMPLES = 1024
MAGIC = 0x47414944
CRC_OFFSET = 254
PWM_HZ = 19048
TRIGGERS = {0: "none", 1: "now", 2: "start", 3: "rest"}

HDR_FMT = "<IHHBBBBHHHHHBBHHHHHHHBB6HHHI50h"
HDR_FIELDS = ["magic", "version", "build_id", "trigger", "decimation", "slot", "result_gen",
              "samples", "pwm_hz", "bias_u", "bias_v", "bias_w", "cordic_offset",
              "hall_reference_angle", "duty_start", "duty_end", "erps_start", "erps_end",
              "lead_start_q8_8", "lead_end_q8_8", "battery_voltage_x1000",
              "adc_battery_current", "hall_calib_state"]
assert struct.calcsize(HDR_FMT) == 160

PAGE_NAMES = [
    ["build id", "trigger", "decimation", "samples", "erps end", "duty end /256",
     "pack V x100", "battery A x100", "lead deg x10", "quality flags"],
    ["daily Id mean", "daily Id ripple", "daily Iq mean", "daily Iq ripple",
     "mirror Id mean", "mirror Id ripple", "mirror Iq mean", "mirror Iq ripple",
     "amplitude", "max|Iu+Iv+Iw| counts"],
    ["sector 0 deg x10", "sector 1", "sector 2", "sector 3", "sector 4", "sector 5",
     "hall errors", "irq0 max us", "irq1 max us", "free stack bytes"],
    ["zero Iu x8", "zero Iv x8", "zero Iw x8", "noise p-p Iu", "noise p-p Iv",
     "noise p-p Iw", "hall pattern", "pack V x100", "hall ref deg x10", "0"],
    ["RMS Iu x8", "RMS Iv x8", "RMS Iw x8", "min Iu", "min Iv", "min Iw",
     "max Iu", "max Iv", "max Iw", "0"],
]


def crc16(data, crc=0xFFFF):
    """common.c crc16() (Modbus, poly 0xA001, init 0xFFFF)."""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def load_sin_table(path):
    """sin_table[256] of motor.c (park_transform_q15), read from the source."""
    src = open(path, encoding="utf-8", errors="replace").read()
    start = src.index("const int16_t sin_table[SIN_TABLE_SIZE] = {")
    body = src[src.index("{", start) + 1: src.index("};", start)]
    vals = [int(v) for v in body.replace("\n", " ").split(",") if v.strip()]
    if len(vals) != 256:
        raise ValueError("sin_table: %d values" % len(vals))
    return vals


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def sat16(v):
    return max(-32768, min(32767, v))


def mult_q15(a, b):
    return s16((a * b + 0x4000) >> 15)


def c_mean(total, n):
    h = n // 2
    return (total + h) // n if total >= 0 else -((-total + h) // n)


def c_ripple(total, sq, n):
    v = n * sq - total * total
    return 0 if v <= 0 else (math.isqrt(v) + n // 2) // n


def deg_x10_signed(a):
    v = s16(a) * 3600
    return int((v + (32768 if v >= 0 else -32768)) / 65536)  # C division truncates


def records(slot_bytes):
    data = slot_bytes[PAGE:PAGE + DATA_PAGES * PAGE]
    for k in range(SAMPLES):
        w0, w1, w2, w3 = struct.unpack_from("<4H", data, 8 * k)
        yield (w0 & 0xFFF, w1 & 0xFFF, w2 & 0xFFF, (w0 >> 12) & 7, (w1 >> 12) & 1, w3)


def recompute(h, recs, sin_table):
    """diag_an_step + diag_results of diag_analysis.c, re-typed with Python integers."""
    n = h["samples"] or 1
    bias = (h["bias_u"], h["bias_v"], h["bias_w"])
    frames = h["trigger"] == 1
    sum_d = [0, 0]; sum_q = [0, 0]; sq_d = [0, 0]; sq_q = [0, 0]
    sum_amp = 0; max_sum3 = 0
    sum_raw = [0, 0, 0]; sq_dev = [0, 0, 0]; mn = [0xFFFF] * 3; mx = [0] * 3
    hall_last = 0
    for k, (r1, r2, r3, hall, _en, angle) in enumerate(recs):
        if k >= h["samples"]:
            break
        raw = (r1, r2, r3)
        dev = [raw[c] - bias[c] for c in range(3)]
        for c in range(3):
            sum_raw[c] += raw[c]
            sq_dev[c] += dev[c] * dev[c]
            mn[c] = min(mn[c], raw[c])
            mx[c] = max(mx[c], raw[c])
        hall_last = hall
        if frames:
            max_sum3 = max(max_sum3, abs(dev[0] + dev[1] + dev[2]))
            iu, iv, iw = dev[0] << 3, dev[1] << 3, dev[2] << 3
            al = s16((((iu << 1) - (iv + iw)) * 5461) >> 14)
            be = (s16(((iv - iw) * 9459) >> 14), s16(((iw - iv) * 9459) >> 14))
            theta = (angle + (h["cordic_offset"] << 8)) & 0xFFFF
            idx = theta >> 8
            s, c = sin_table[idx], sin_table[(idx + 64) & 255]
            for f in range(2):
                d = s16(mult_q15(al, c) + mult_q15(be[f], s))
                q = s16(mult_q15(be[f], c) - mult_q15(al, s))
                sum_d[f] += d; sum_q[f] += q; sq_d[f] += d * d; sq_q[f] += q * q
            sum_amp += math.isqrt(al * al + be[0] * be[0])
    p1 = [0] * 10
    if frames and h["samples"]:
        for f in range(2):
            p1[f * 4 + 0] = sat16(c_mean(sum_d[f], n))
            p1[f * 4 + 1] = sat16(c_ripple(sum_d[f], sq_d[f], n))
            p1[f * 4 + 2] = sat16(c_mean(sum_q[f], n))
            p1[f * 4 + 3] = sat16(c_ripple(sum_q[f], sq_q[f], n))
        p1[8] = sat16((sum_amp + n // 2) // n)
        p1[9] = sat16(max_sum3)
    p4 = [0] * 10
    p3x = [0] * 6
    for c in range(3):
        p4[c] = sat16(math.isqrt((sq_dev[c] * 64 + n // 2) // n))
        p4[3 + c] = mn[c] if h["samples"] else 0
        p4[6 + c] = mx[c]
        p3x[c] = sat16(c_mean(sum_raw[c] * 8, n))
        p3x[3 + c] = (mx[c] - mn[c]) if h["samples"] else 0
    q = 0
    erps_avg = (h["erps_start"] + h["erps_end"]) // 2
    if erps_avg * h["samples"] * h["decimation"] < 2 * PWM_HZ:
        q |= 1
    if ((h["duty_end"] + 0x80) >> 8) > 153:
        q |= 2
    if abs(h["erps_end"] - h["erps_start"]) * 10 > h["erps_start"]:
        q |= 4
    p0 = [h["build_id"], h["trigger"], h["decimation"], sat16(h["samples"]), sat16(h["erps_end"]),
          (h["duty_end"] + 0x80) >> 8, sat16(h["battery_voltage_x1000"] // 10),
          h["adc_battery_current"] * 16, deg_x10_signed(h["lead_end_q8_8"]), q]
    p3 = [0] * 10
    if h["trigger"] == 3:
        p3[:6] = p3x
        p3[6] = hall_last
        p3[7] = p0[6]
        p3[8] = (h["hall_reference_angle"] * 3600 + 128) // 256
    return p0, p1, p3, p4


def decode_slot(region, s, out, sin_table):
    base = s * SLOT_PAGES * PAGE
    sb = region[base:base + SLOT_PAGES * PAGE]
    print("=" * 72)
    print("slot %d (flash 0x%08X)" % (s, 0x1000A000 + base))
    if len(sb) < SLOT_PAGES * PAGE:
        print("  short dump: %d bytes" % len(sb))
        return False, 0
    vals = struct.unpack_from(HDR_FMT, sb, 0)
    h = dict(zip(HDR_FIELDS, vals[:len(HDR_FIELDS)]))
    i = len(HDR_FIELDS)
    h["sector_q8_8"] = list(vals[i:i + 6]); i += 6
    h["hall_error_counter"], h["an_slice_max_us"], h["start_ms"] = vals[i:i + 3]; i += 3
    pages = [list(vals[i + 10 * p:i + 10 * p + 10]) for p in range(5)]
    stored_crc = sb[CRC_OFFSET] | (sb[CRC_OFFSET + 1] << 8)
    crc = crc16(sb[PAGE:], crc16(sb[:CRC_OFFSET]))
    valid = h["magic"] == MAGIC and h["version"] == 1 and h["slot"] == s and crc == stored_crc
    print("  valid: %s (magic %08X, version %d, slot field %d, CRC stored %04X computed %04X)"
          % ("YES" if valid else "NO", h["magic"], h["version"], h["slot"], stored_crc, crc))
    if h["magic"] != MAGIC:
        print("  no capture header in this slot")
        return None
    dur = h["samples"] * h["decimation"] / PWM_HZ
    print("  build %d  trigger %d (%s)  decimation %d  samples %d (%.1f ms)  result generation %d"
          % (h["build_id"], h["trigger"], TRIGGERS.get(h["trigger"], "?"), h["decimation"],
             h["samples"], dur * 1000, h["result_gen"]))
    print("  ADC bias Iu/Iv/Iw %d %d %d  cordic_offset %d  hall reference angle %d (/256 turn)"
          % (h["bias_u"], h["bias_v"], h["bias_w"], h["cordic_offset"], h["hall_reference_angle"]))
    print("  duty start/end %.1f / %.1f (/256)  erps start/end %d / %d  lead start/end %.1f / %.1f deg"
          % (h["duty_start"] / 256, h["duty_end"] / 256, h["erps_start"], h["erps_end"],
             s16(h["lead_start_q8_8"]) * 360 / 65536, s16(h["lead_end_q8_8"]) * 360 / 65536))
    print("  pack %.2f V  battery %.2f A (ADC10 %d)  hall_calib_state %d  hall errors %d"
          % (h["battery_voltage_x1000"] / 1000, h["adc_battery_current"] * 0.16,
             h["adc_battery_current"], h["hall_calib_state"], h["hall_error_counter"]))
    print("  hall sectors (deg): " + " ".join("%.2f" % (v * 360 / 65536) for v in h["sector_q8_8"]))
    print("  analysis slice max %d us  start at ms %d" % (h["an_slice_max_us"], h["start_ms"]))
    print("  note: each angle is one PWM step (52.5 us) newer than the voltage behind its current sample")

    recs = list(records(sb))
    if out:
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, "slot%d_samples.csv" % s)
        with open(path, "w") as f:
            f.write("k,t_ms,raw_u,raw_v,raw_w,hall,drive_enabled,angle_q8_8,theta_q8_8,"
                    "iu_counts,iv_counts,iw_counts\n")
            for k, (r1, r2, r3, hall, en, angle) in enumerate(recs[:h["samples"]]):
                f.write("%d,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n" % (
                    k, k * h["decimation"] * 1000 / PWM_HZ, r1, r2, r3, hall, en, angle,
                    (angle + (h["cordic_offset"] << 8)) & 0xFFFF,
                    r1 - h["bias_u"], r2 - h["bias_v"], r3 - h["bias_w"]))
        print("  samples -> %s" % path)

    p0, p1, p3, p4 = recompute(h, recs, sin_table)
    mismatch = 0
    print("  page values (stored = photographed | recomputed from the samples):")
    for p, re in ((0, p0), (1, p1), (2, None), (3, p3), (4, p4)):
        st = pages[p][:]
        if p == 0:
            st9 = st[9]
            st[9] &= 0x07  # bits 3-5 are live (slots, hall table) when sent
        for v in range(10):
            mark = ""
            if re is not None:
                if p == 3 and h["trigger"] != 3:
                    mark = "  (P3 of the last REST, not of this capture)"
                elif st[v] != re[v]:
                    mark = "  MISMATCH %d" % re[v]
                    mismatch += 1
            shown = st9 if (p == 0 and v == 9) else pages[p][v]
            print("    P%d.%d %-22s %7d%s" % (p, v, PAGE_NAMES[p][v], shown, mark))
    return valid, mismatch


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dump")
    ap.add_argument("--out", help="directory for the CSV files")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 unless every slot is valid and every recomputed page matches")
    ap.add_argument("--motor-c", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "motor.c"))
    a = ap.parse_args()
    region = open(a.dump, "rb").read()
    print("%s: %d bytes (expected %d = 0x4200)" % (a.dump, len(region), 2 * SLOT_PAGES * PAGE))
    sin_table = load_sin_table(a.motor_c)
    bad = 0
    for s in (0, 1):
        r = decode_slot(region, s, a.out, sin_table)
        if r is None:       # never saved / no header: not an error, a slot may be unused
            continue
        valid, mismatch = r
        bad += (not valid) + mismatch
    print("=" * 72)
    if a.check:
        print("check: %s" % ("OK" if bad == 0 else "FAILED (%d)" % bad))
        return 1 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
