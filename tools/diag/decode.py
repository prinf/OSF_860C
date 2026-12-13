#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Decode a diagnostics flash dump (branch diag_round1): header versions 1 and 2.

Input: the saved region read at the laptop with the battery disconnected, e.g.
    JLinkExe ...  savebin capture.bin 0x1000C000 0x5000     builds 111 / 112 / 114 and later
    JLinkExe ...  savebin capture.bin 0x1000A000 0x5000     builds up to 107 / 108 / 110
(0x4200 bytes for the two capture slots alone). The region moved up by 0x2000 with builds
111 / 112 / 114 (M16); inside the region nothing moved, so a dump of either layout decodes
the same way. The flash addresses printed are those of the layout the dump's newest build
used (REGION_BASE_OLD / REGION_BASE_NEW below).
Two slots of 33 pages (256 bytes): page 0 = header (layout = diag_header_fields_t in
diag_analysis.h, CRC16 over header bytes 0..253 + the 8192 data bytes in bytes
254..255), pages 1..32 = 1024 capture records of 8 bytes.

Header version 2 (build id 3 and later) adds, in bytes 160..199 of the header page,
the lead angle at every 64th record and pack voltage / battery current / lead trim at
the end of the window, and puts the duty step ISR0 used into the 8 bits of each record
that are 0 in version 1 (word 0 bit 15 = duty bit 7, word 1 bits 13-15 = duty bits
4-6, word 2 bits 12-15 = duty bits 0-3). A version 1 dump decodes exactly as before.

Per slot: header printout, validity, a CSV of the samples, and the page values
recomputed from the samples with the firmware's own integer arithmetic
(diag_analysis.c), compared with the page values stored in the header (= what the
display showed). P2 is a live page (hall table, interrupt maxima, stack) and is only
printed, not recomputed.

Timing note: each record's angle (ui16_angle_for_id_prev_q8_8) is the angle ISR0
computed in that PWM cycle (and, in version 2, the duty step of that same ISR0 pass); the current sampled at the start of ISR1 flowed under
the voltage set one PWM step earlier, so the stored angle is one PWM step (52.5 us)
newer than the voltage behind the sampled current. The firmware's own Id/Iq use the
same pairing; the on-board pages do too. With decimation N the records are N PWM
steps apart, the lag is still one PWM step.

Ride summary (diag_ride_t in diag_ride.h, 512 bytes, CRC16 over its bytes 0..509 in bytes
510..511). Builds 31 / 32 / 34: one record at 0x1000E200 (version 1). Later builds: seven
places of 512 bytes from 0x1000E200 to 0x1000EFFF (version 2, builds 35-46; these addresses
are the old layout's: offset 0x4200 of the region); from build
47 on four places of 768 bytes (version 3: FOC shadow cells, phase-peak totals for six
bands). Each record carries its power-on session and a number that grows with every
save; a session's newest record is the one that counts. All records found are listed,
newest first, and the records of the newest session are marked. To have them in the dump read 0x5000 bytes
from the start of the region (above).
A 512- or 768-byte file is taken as a summary alone (e.g. read from RAM at the address of
diag_ride; one read from RAM has no magic number and no CRC and is printed as it is).

M19g (reg images, from builds 193 / 197): four pages BELOW the region, 0x1000BC00 ... 0x1000BFFF: trip page places
0 / 1 (the trip log of a power-on, trip_log.h) and regulator page places 1 / 2 (place 0 is extension place 1). Read
them with  JLinkExe ...  savebin low.bin 0x1000BC00 0x400  and give the file with --low (or alone: 1024 bytes).
A 128-byte file is the trip log read from RAM (trip_log, address from the map); a 256-byte file with the trip
page's magic number is one trip page.

Plain Python 3, no numpy.
usage: decode.py capture.bin [--low low.bin] [--out DIR] [--check] [--motor-c PATH]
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
TRIGGERS = {0: "none", 1: "now", 2: "start", 3: "rest", 4: "release", 5: "L2 event"}
# M42: the L2 record's slot (foc_l2.h): the header page with the event and the counts at 200 ... 253 (l2_slot_tail_t),
# 12 pages of one ring (384 records in the capture format, in ring order: chronological from evt.frz_idx), 2 pages of
# the rate histogram (4 speed bands x 3 current bands x 16 bins, 16-bit counts, then 128 zero bytes). The checksum
# covers the header and these 14 pages only
L2_FORM = 0x4C32
L2_FORM_OFFSET = 252
L2_TRIG = 5
L2_RING_N = 384
L2_PRE = 194
L2_RING_PAGES = 12
L2_DATA_PAGES = 14
L2_EVT_FMT = "<hHIIhhhHHHBBBBI"        # l2_evt_t, 32 bytes
L2_EVT_FIELDS = ["score", "erps", "pass", "ms", "id_mean", "iq_mean", "iq_prev", "level", "frz_idx", "over_floor",
                 "duty", "target", "floor_lo", "ring", "poweron"]
L2_TAIL_FMT = "<HHHH6HH"               # cnt_duty, cnt_target, missed, kept_rej, reserved[6] (0: the split moved H out), form
assert struct.calcsize(L2_EVT_FMT) == 32 and 32 + struct.calcsize(L2_TAIL_FMT) == 54
L2_SPEED = ["60-99 erps", "100-139 erps", "140-179 erps", "180-219 erps"]
L2_CURR = ["mean Iq under 200", "200-499", "500 and over"]
L2_BIN_LO = [0, 4, 8, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512, 768]
L2_RULES = ["rule 1 (out of sequence)", "rule 2 (early front)", "rule 4 (hold expired)"]

HDR_FMT = "<IHHBBBBHHHHHBBHHHHHHHBB6HHHI50h"
HDR_FIELDS = ["magic", "version", "build_id", "trigger", "decimation", "slot", "result_gen",
              "samples", "pwm_hz", "bias_u", "bias_v", "bias_w", "cordic_offset",
              "hall_reference_angle", "duty_start", "duty_end", "erps_start", "erps_end",
              "lead_start_q8_8", "lead_end_q8_8", "battery_voltage_x1000",
              "adc_battery_current", "hall_calib_state"]
assert struct.calcsize(HDR_FMT) == 160
HDR_V2_OFFSET = 160
# lead_q8_8[16], battery_voltage_end_x1000, lead_corr_end_q8_8, adc_battery_current_end, 1 spare byte,
# trig_aux (0 in builds 3 / 4): trigger 2 = ms between the motor start and record 0; trigger 4 = index
# of the first record after the release trigger
HDR_V2_FMT = "<16HHHBxH"
LEAD_EVERY = 64
assert HDR_V2_OFFSET + struct.calcsize(HDR_V2_FMT) == 200

PAGE_NA = -32768        # DIAG_PAGE_NA (diag.h): the image has no on-board analysis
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


HALL_IDS = (529, 533, 537, 545, 549, 553, 557, 561, 565, 569, 573)      # the images with the hall counters (hall_count.h), in the ride record where the shadow's cells were


def hall_words(sb, raw):
    """hall_errors and the hall counters of a ride record (hall_count.h), since power-on; raw: the record's own count"""
    h = struct.unpack_from("<8x6HHxxH10Hxx16H", sb, 384)
    cure, resync, lost, late, kind = h[:6], h[6], h[7], h[8:18], h[18:]
    doubt = kind[3] or cure[0] or cure[2]       # (a drive that coasts after the brake: a false signal at speed looks the same)
    backward = 0 if doubt else kind[1]
    out = ["  hall_errors = %d" % max(0, raw - backward)]
    if doubt and kind[1]: out.append("    -> %d of them are backward steps with the drive off: a motor turned backward, or false signals while it coasts (errors at speed were seen): they cannot be told apart" % kind[1])
    elif backward: out.append("    -> without %d steps of a motor turned backward with the drive off" % backward)
    if backward: out.append("    -> ride_check.py reads this count; the display's page shows the raw one, %d" % raw)
    out += ["  hall, %-40s %d repeats, %d backward%s, %d other, %d too fast" % ((s + ":",) + kind[4 * i:4 * i + 2] + (" (no error)" if i == 0 and not doubt else "",) + kind[4 * i + 2:4 * i + 4])
           for i, s in enumerate(("the drive off", "the drive on, no assist asked", "assist asked, the regulator not acting", "assist asked, the regulator acting"))]
    if any(kind[12:]): out.append("    -> the first error of a burst switches the regulator off: the rest of it stands in the line above")
    for a, s in enumerate(("no assist asked", "assist asked")):
        out.append("  hall, the cure with %-26s would have held %d errors and %d early fronts, and let %d of them go as a real turn" % ((s + ":",) + (cure[a], cure[2 + a], cure[4 + a])))
        out.append("    -> the speed today's code then read at the next front: up to 1.3 times the true one %d times, to 2 times %d, to 4 times %d, more %d; that front taken as an error %d" % late[5 * a:5 * a + 5])
    if lost: out.append("  hall: events were LOST (the motor turned during a save, or a storm of them): the counts are too low, and not exact")
    return out


BUS_IDS = (545, 549, 553, 557, 561, 565, 569, 573)              # the images with the bus record (bus_rec.h), behind the hall counters; with S's count and line
BUS_FMT = "<7I2HhH4BBBH"        # bus_rec_t, 44 bytes at 464


def bus_words(sb):
    """the bus record of a ride record (bus_rec.h), since power-on; taken by the main loop once in each ms it sees"""
    (vms, n57, n60, f57, f60, neg, ims, vmax, verps, imin, ierps, vduty, vst, iduty, ist, low, stops, line) = struct.unpack_from(BUS_FMT, sb, 464)
    st = lambda s: ", ".join(n for b, n in ((1, "drive on"), (2, "brake"), (4, "help asked"), (8, "standstill")) if s & b) or "drive off, no help asked"
    out = ["  bus: pack reading highest %d steps (%.1f V at %.1f mV a step), at %d ms, %d erps, duty %d, %s" % (vmax, vmax * V_PER_STEP, V_PER_STEP * 1000, vms, verps, vduty, st(vst)) if vmax
           else "  bus: no ms seen"]
    out.append("  bus: at or over 57 V: %d ms%s; at or over 60 V: %d ms%s" % (n57, " (the first at %d ms)" % f57 if n57 else "", n60, " (the first at %d ms)" % f60 if n60 else ""))
    if imin < 0:
        out.append("  bus: signed battery current lowest %d (15-bit units, 32 a step: %.2f steps), at %d ms, %d erps, duty %d, %s; under the zero: %d ms"
                   % (imin, imin / 32.0, ims, ierps, iduty, st(ist), neg))
    else:
        out.append("  bus: signed battery current never more than one step under the zero (under the zero: %d ms)" % neg)
    out.append("  bus: lowest battery reading before the zero: %d steps" % (low - 1) if low else "  bus: lowest battery reading before the zero: none seen")
    out.append("  bus: S: %d stops, line %d steps (%.1f V)%s" % (stops, line, line * V_PER_STEP, "" if line else " - not taken: no enable in this power-on")
               + (" (255: or more)" if stops == 255 else ""))
    if stops and vmax <= line:
        # the review of 767fabb, A1: S reads every ms but a frame's, this record once in each ms the main loop sees
        out.append("  bus: (stops with the highest reading at or under the line: S saw a ms this record did not - not a fault)")
    return out


ACT_IDS = (573,)                   # L2: the acting image (STAND-ONLY): peak_count[0..5] are an acting power-on's summary
# loop_stand.h's ends (1-19) and the causes of ISR0's and the guards' stops (loop_act_hook.h)
STAND_END = {1: "done", 2: "the link", 3: "level 0", 4: "bit 5", 5: "walk", 6: "startup", 7: "the level changed", 8: "released",
             9: "the lever", 10: "a guard", 11: "the drive lost", 12: "4 edges", 13: "the speed", 14: "the backstop"}
ACT_CAUSE = {0: "none", 1: "the sum check", 2: "the 60 V check", 3: "an overrun"}
ACT_GUARD = {0: "none", 1: "at once", 2: "the voltage check"}
LOOP_IDS = (557, 561, 565, 569, 573)               # L1: the loop image, the peak-hold out (peak_all from ISR1, peak_rail_count = the rail latch)
RIDE_IDS = (501, 505, 509, 517, 521, 525, 529, 533, 537, 545, 549, 553, 557, 561, 565, 569, 573)     # the ride images since next-base: M44's start path, the watchdog's gap


def act_summary(count):
    """573 (loop_act_hook.c act_ride_words): what a power-off leaves of an acting power-on, peak_count[0..5]"""
    runs, end, lev = count[0] & 0xFFFF, (count[0] >> 16) & 0xFF, count[0] >> 24
    print("  act_runs = %d; the last run's end: %s, at level %d step %d" % (
        runs, ("%s (%d)" % (STAND_END.get(end, "cause"), end)) if end else "no run has ended", lev, count[1] & 0xFF))
    ic, gk, s2 = (count[1] >> 8) & 0xFF, (count[1] >> 16) & 0xFF, count[1] >> 24
    print("  act_stop: ISR0's %s (%d); the guard %s (%d); stage 2 %s" % (
        ACT_CAUSE.get(ic, "?"), ic, ACT_GUARD.get(gk, "?"), gk, {0: "not used", 1: "the fallback", 2: "at rest"}.get(s2, "?")))
    em, xm = count[2] & 0xFFFF, count[2] >> 16
    print("  act_h3: ISR0's entry at most %d counts; a pass cycle's end at most %s; %d overruns (stops at 255)" % (
        em, "ENDED COUNTING DOWN (an overrun)" if xm == 0xFFFF else "%d counts (the ADC trigger at 1679)" % xm, count[3] >> 24))
    print("  act_checks: the sum check fired %d times, the 60 V check %d; the voltage check's largest residual %d mV" % (
        count[3] & 0xFFFFFF, count[4], count[5] - (1 << 32) if count[5] >> 31 else count[5]))
    print("    -> peak_count[0..5] in this build (573): the acting power-on's summary (decode.py act_summary), not counts")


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


def record_duties(slot_bytes):
    """version 2: the duty step (256 = 100 %) packed into the bits that are 0 in version 1."""
    data = slot_bytes[PAGE:PAGE + DATA_PAGES * PAGE]
    for k in range(SAMPLES):
        w0, w1, w2 = struct.unpack_from("<3H", data, 8 * k)
        yield ((w0 >> 8) & 0x80) | ((w1 >> 9) & 0x70) | (w2 >> 12)


def parse_header(sb):
    """header page -> dict (version 1 fields; version 2 fields too when present) and the stored pages."""
    vals = struct.unpack_from(HDR_FMT, sb, 0)
    h = dict(zip(HDR_FIELDS, vals[:len(HDR_FIELDS)]))
    i = len(HDR_FIELDS)
    h["sector_q8_8"] = list(vals[i:i + 6]); i += 6
    h["hall_error_counter"], h["an_slice_max_us"], h["start_ms"] = vals[i:i + 3]; i += 3
    pages = [list(vals[i + 10 * p:i + 10 * p + 10]) for p in range(5)]
    if h["version"] >= 2:
        v2 = struct.unpack_from(HDR_V2_FMT, sb, HDR_V2_OFFSET)
        h["lead_q8_8"] = list(v2[:16])
        h["battery_voltage_end_x1000"], h["lead_corr_end_q8_8"], h["adc_battery_current_end"], h["trig_aux"] = v2[16:20]
    return h, pages


def slot_bytes(region, s):
    base = s * SLOT_PAGES * PAGE
    return region[base:base + SLOT_PAGES * PAGE]


def is_l2_slot(sb):
    return len(sb) >= PAGE and struct.unpack_from("<H", sb, L2_FORM_OFFSET)[0] == L2_FORM


def slot_valid(sb, h, s):
    stored_crc = sb[CRC_OFFSET] | (sb[CRC_OFFSET + 1] << 8)
    # M42: an L2 slot's checksum covers its 14 data pages (diag_store.c diag_slot_check), any other slot's its 32
    end = PAGE * (1 + (L2_DATA_PAGES if is_l2_slot(sb) else DATA_PAGES))
    crc = crc16(sb[PAGE:end], crc16(sb[:CRC_OFFSET]))
    return (h["magic"] == MAGIC and h["version"] in (1, 2) and h["slot"] == s and crc == stored_crc), stored_crc, crc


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


SUM_OFFSET = 2 * SLOT_PAGES * PAGE       # 0x4200 into the region
SUM_END = 0x5000                         # the end of the region
# where the region starts in flash (diag_store.h): it moved up by 0x2000 with builds 111 / 112 / 114 (M16)
REGION_BASE_OLD = 0x1000A000             # builds up to 107 / 108 / 110
REGION_BASE_NEW = 0x1000C000
REGION_MOVED_BUILD = 111
SUM_MAGIC = 0x4D555352
# record layouts by version (diag_ride.h): size, places in flash, and where the fields behind offset 312 are
SUM_LAYOUT = {
    1: dict(size=512, places=1, tail=480, ids=None, zero=None),
    2: dict(size=512, places=7, tail=480, ids=488, zero=498),
    3: dict(size=768, places=4, tail=672, ids=680, zero=690),
}
# ---- constants of the host's own arithmetic (M14 item 4, 2026-12-04)
# Pack voltage per step of the 10-bit reading. 0.0852: the record of 2026-12-04 held 554-559 steps at rest
# while the BMS showed 47.39 V (ebike-docs research/foc/ride-home-build78-2026-12-04). Up to build 90 this
# file used 0.0875, typed in with the FOC shadow (2a4e03a) as "nominal scale of the firmware" - it is not
# in the firmware: the firmware's own constant is 0.087 V per step (BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000
# = 87, main.h, "verified with a cheap power meter"), and that one is what the shadow's feed-forward is
# computed with on the controller (2.1 % above the BMS value).
V_PER_STEP = 0.0852
V_PER_STEP_FIRMWARE = 0.087
# THE FACTOR (hub ruling 2026-12-04: 0.087 stays in the firmware, the shadow's shortfall is corrected here):
# the controller turns volts into its c16 unit with F = 1680 x 16 / pack voltage, so every feed-forward term
# it subtracted is FF_FACTOR times the true one, and I_f holds the missing (1 - FF_FACTOR) = 2.07 % of the
# feed-forward. Corrected I_f = I_f - (1 - FF_FACTOR) x true feed-forward. The twelve cells carry no speed:
# the middle of the speed band is used (SHADOW_BAND_ERPS; for "230 and above" a guess).
FF_FACTOR = V_PER_STEP / V_PER_STEP_FIRMWARE
SHADOW_BAND_ERPS = [85.0, 140.0, 200.0, 280.0]
# motor constants as foc_shadow.h, for the terms printed beside the cells (not fitted here)
PSI = 0.01526                            # flux linkage, Wb
LD, LQ = 150e-6, 270e-6                  # H
COUNTS_PER_AMP = 25.0                    # ASSUMED, not calibrated (enters the w L i terms only)
R_V_PER_COUNT = 0.0027                   # resistance of the loop, volts per count (start value)
V_DEAD = 2.0                             # dead-time voltage, a vector of this length along the current: ESTIMATE
                                         # (fit of the ride of 2026-12-04: 1.93-1.98 V; analysis table: 2.2 V)
KP_D_C16_PER_COUNT = 1998 * 8 / 8192.0   # the shadow's Kp on d, c16 per count of Id (its d reference is 0)
EXT_OFFSET = 0x4E00                      # into the region: two extension pages (diag_store.h)
EXT_MAGIC = 0x4D555358
EXT_SPEED = ["230-259 erps", "260-289 erps", "290-329 erps", "330+ erps"]
EXT_BATT = ["under 75 steps", "75+ steps (12 A)"]
RESET_BITS = ["power-on", "master reset", "software", "lockup", "flash", "WATCHDOG", "clock loss", "RAM parity"]
BATT_A_PER_STEP = 0.16                   # nominal; the ride is meant to check it
PASS_S = 0.005
SPEED_BANDS = ["60-109 erps", "110-169 erps", "170-229 erps", "230+ erps"]
BATT_BANDS = ["under 31 steps (5 A)", "31-74 steps", "75+ steps (12 A)"]
WHY = ["may act", "drive off", "fault", "brake", "no target", "voltage low", "speed low", "(speed high)",
       "(duty)", "battery limit", "(field weakening)", "hall latched", "current low", "(implausible)",
       "hold-off", "generating"]
PEAK_BANDS = ["650-800", "800-1200", "1200-1400", "1400-1600", "1600-1800", "above 1800"]
ZERO_STATUS = ["still measuring: zero 0", "measured zero in use", "REJECTED, above 6 steps: zero 0",
               "REJECTED, readings unsteady: zero 0", "REJECTED, the drive came on first: zero 0"]


def summary_id(sb):
    """(valid, version, session, gen) of a record at the start of sb; valid None = no record there."""
    if len(sb) < 8:
        return None, 0, 0, 0
    magic, version = struct.unpack_from("<IH", sb, 0)
    if magic != SUM_MAGIC or version not in SUM_LAYOUT:
        return None, 0, 0, 0
    lay = SUM_LAYOUT[version]
    if len(sb) < lay["size"]:
        return None, 0, 0, 0
    stored = struct.unpack_from("<H", sb, lay["size"] - 2)[0]
    valid = crc16(sb[:lay["size"] - 2]) == stored
    session, gen = struct.unpack_from("<II", sb, lay["ids"]) if lay["ids"] else (0, 0)
    return valid, version, session, gen


# The Id regulator's ride page (foc_page.h; reg images, from build 149 = M18 task 4). A reg image keeps its extension
# page in extension place 0 and this page in place 1 (diag_store.h); the magic number tells the two page types apart.
REGP_MAGIC = 0x4D554752
REG_FIRST_BUILD = 149
REGP_WHY = ["mode byte written to 0", "drive off", "fault", "brake", "no target", "voltage low", "below 50 erps", "above 450 erps", "trip counted",
            "trip not ready", "(heartbeat: not in the ride variant)", "(hold-off)", "hall error, until the drive was off", "session latch"]
REGP_HOLD = ["", "current low", "generating", "rail", "battery limit", "duty limit", "negative step blocked (pin, field weakening)", "giving back",
             "negative step blocked (speed edge)", "above the hold speed"]
REGP_LATCH = {0: "none", 1: "RUNAWAY", 6: "HUNTING", 7: "SECOND PHASE-CURRENT TRIP"}
REGP_SPEED = ["under 110 erps", "110-169 erps", "170-229 erps", "230+ erps"]      # the ride record's grid (diag_ride.h); band 0 from 50 erps here
REGP_BATT = ["under 31 steps (5 A)", "31-74 steps", "75+ steps (12 A)"]


CUT_NAMES = [(0x01, "phase RMS cut"), (0x02, "motor RMS cut"), (0x04, "slow battery-current cut"), (0x08, "overshoot cutback"),
             (0x10, "duty target"), (0x20, "battery-current target"), (0x40, "phase estimate / low voltage"), (0x80, "brake")]


def cut_words(f):
    """FOC_REC_CUT_* flags (foc_rec.h) in words"""
    w = [n for b, n in CUT_NAMES if f & b]
    return ("0x%02x = " % f) + (", ".join(w) if w else "nothing")


# ---- M19g: the trip log (trip_log.h) and the four pages below the region (diag_store.h)
TRIP_MAGIC = 0x50495254
TRIP_BYTES = 128
TRIP_N = 8
TRIP_FIRST_BUILD = 193          # reg-hold 193, reg-edge 197
LOW_BASE = 0x1000BC00
REGP_STATE = ["idle", "dry", "ACT", "OUT"]


TQ_M28_BUILD = 257             # reg-rel 257 on: the record's bytes 28-31 / 39 / 42-43 are the lever's (tq_lim.h, M28); the
                                # page says so itself (byte 190 = 0x28 in its checksum); --build only for a RAM read
BUILD = None


def decode_trip(tb, title, ram=False, build=None):
    """one trip log (trip_log_t). Returns True when it checks (a RAM read: always, shown as it is)."""
    print("=" * 72)
    print(title)
    magic, session, gen, count, head, crc = struct.unpack_from("<IIIBBH", tb, 0)
    valid = magic == TRIP_MAGIC and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES])) == crc     # (all bytes but the checksum's)
    # M22 (reg-rel, build 209 on): a 9th block at +128 (foc_rel.h), its record (+132 ... +139) in the checksum, continued
    rel = (not ram and not valid and len(tb) >= 144 and magic == TRIP_MAGIC
           and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:140])) == crc)
    # M26 (reg-rel, build 233 on): the torque law's record (+140 ... +175, tq_lim.h) follows; the checksum continues over both
    tq = (not ram and not valid and not rel and len(tb) >= 176 and magic == TRIP_MAGIC
          and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:176])) == crc)
    # M27 (reg-rel, build 245 on): the record is 50 bytes (+140 ... +189)
    tq2 = (not ram and not valid and not rel and not tq and len(tb) >= 190 and magic == TRIP_MAGIC
           and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:190])) == crc)
    # M28 (reg-rel, build 257 on): the same 50 bytes in M28's form (some given to the lever), page byte 190 = 0x28 (the form)
    # in the checksum (+132 ... +190)
    tq3 = (not ram and not valid and not rel and not tq and not tq2 and len(tb) >= 191 and magic == TRIP_MAGIC and tb[190] == 0x28
           and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:191])) == crc)
    # M29 (reg-rel, build 269 on): form 0x29 - byte +31 of the record is mode 2's start value; the graded phase-estimate
    # ramp-down's record (DRY) at +191 ... +199; the checksum over +132 ... +199
    tq4 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and len(tb) >= 200 and magic == TRIP_MAGIC
           and tb[190] == 0x29 and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:200])) == crc)
    # M30 (reg-rel, builds 281 / 285 on): form 0x30 - M29's plus the torque law's latch at +200; the checksum over +132 ... +200
    # M31 (builds 297 / 301 on): form 0x31 - the same layout; the graded ramp-down ACTS at its gain (0x29 / 0x30: recorded)
    tq5 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and len(tb) >= 201
           and magic == TRIP_MAGIC and tb[190] in (0x30, 0x31) and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:201])) == crc)
    # M31b (builds 305 / 309 on): form 0x32 - 0x31's plus ms_above (the graded record's bytes 10 ... 11) at +201 ... +202;
    # the checksum over +132 ... +202
    tq6 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and not tq5 and len(tb) >= 203
           and magic == TRIP_MAGIC and tb[190] == 0x32 and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:203])) == crc)
    # M37 commit 2 (build 389, reg-rel-limit-rec only): form 0x33 - 0x32's plus the pedal leg's record (tq_lim.h tq_ped_t)
    # at +203 ... +232; the checksum over +132 ... +232
    tq7 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and not tq5 and not tq6 and len(tb) >= 233
           and magic == TRIP_MAGIC and tb[190] == 0x33 and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:233])) == crc)
    # M37 commit 4 (build 397, reg-rel-limit-k only): form 0x35 - 0x32's plus the k sums (ksum.h ksum_t bytes 0 ... 47) at
    # +203 ... +250 and the freeze byte at +251; the checksum over +132 ... +251. (Form 0x34, build 393, was never flashed.)
    tq8 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and not tq5 and not tq6 and not tq7
           and len(tb) >= 252 and magic == TRIP_MAGIC and tb[190] == 0x35
           and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:252])) == crc)
    # M37 review M2 (build 405, reg-rel-limit-rec): form 0x36 - 0x33's plus free_still at +233 ... +234 (the pedal record
    # 32 bytes, +203 ... +234); the checksum over +132 ... +234
    tq9 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and not tq5 and not tq6 and not tq7
           and not tq8 and len(tb) >= 235 and magic == TRIP_MAGIC and tb[190] == 0x36
           and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:235])) == crc)
    # M42 image 2 (build 425, reg-rel-l2h on 409): form 0x37 - 0x36's plus the hall cure's counters (foc_l2h.h, 14 bytes) at
    # +235 ... +248; the checksum over +132 ... +248
    tq10 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and not tq5 and not tq6 and not tq7
            and not tq8 and not tq9 and len(tb) >= 249 and magic == TRIP_MAGIC and tb[190] == 0x37
            and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:249])) == crc)
    # M42 image 2 (build 429, reg-rel-l2h on 373): form 0x38 - 0x32's plus the hall cure's counters at +203 ... +216; the
    # checksum over +132 ... +216
    tq11 = (not ram and not valid and not rel and not tq and not tq2 and not tq3 and not tq4 and not tq5 and not tq6 and not tq7
            and not tq8 and not tq9 and not tq10 and len(tb) >= 217 and magic == TRIP_MAGIC and tb[190] == 0x38
            and crc16(bytes(tb[:14]) + bytes(tb[16:TRIP_BYTES]) + bytes(tb[132:217])) == crc)
    tq9 = tq9 or tq10
    tq6 = tq6 or tq7 or tq8 or tq9 or tq11
    tq5 = tq5 or tq6
    tq4 = tq4 or tq5
    tq3 = tq3 or tq4
    tq2 = tq2 or tq3
    tq = tq or tq2
    rel = rel or tq
    valid = valid or rel
    if ram:
        print("  trip_valid: a RAM read (magic number, session and checksum are those of the last save, or 0) - shown as it is")
    else:
        print("  trip_valid: %s" % ("YES" if valid else "NO (magic %08X) - shown as it is" % magic))
    print("  trip_session = %d\n  trip_gen = %d\n  trip_count = %d\n  trip_head = %d" % (session, gen, count, head))
    n = min(count, TRIP_N)
    first = head % TRIP_N if count >= TRIP_N else 0
    print("    -> phase-current trips in this power-on: %d%s; the last %d below, OLDEST FIRST" % (count, " or more" if count == 255 else "", n))
    if n:
        print("       (THROTTLE is the lever's reading with the optional ADC set to the throttle; a display throttle does not show in it)")
    for k in range(n):
        i = (first + k) % TRIP_N
        ms_lo, ms_hi, ef, duty, batt, target, t_before, throttle, cut, aqd, peak = struct.unpack_from("<HHHBBBBBBbB", tb, 16 + 14 * i)
        ms = ms_lo | (ms_hi << 16)
        erps = ef & 0x3FF
        print("  trip_e[%d] = %d %d %d %d %d %d %d %d %d %d" % (i, ms, ef, duty, batt, target, t_before, throttle, cut, aqd, peak))
        print("    -> #%d at %.3f s: %d erps (smaller of hall and PLL), duty %d (%.0f %%), reading %d, %s class%s"
              % (count - n + k + 1, ms / 1000.0, erps, duty, duty * 100.0 / 254, batt,
                 "RELEASE" if ef & (1 << 10) else "motoring", ", a channel at a rail" if ef & (1 << 15) else ""))
        print("       TARGET %d at the trip, %d 129-256 ms before (%s); THROTTLE reading %d (8 bits: compare with the throttle min); pedals %s"
              % (target, t_before, "dropped" if target < t_before else "rose" if target > t_before else "unchanged", throttle,
                 "TURNING" if ef & (1 << 12) else "still"))
        if target == 0 and t_before != 0:
            # (review of M19g + M21, minor: in about 1 trip in 25 the app cycle zeroes the target between the trip and the
            # millisecond that counts it - the byte then reads 0 although the target was not 0)
            print("       target 0 (unknown unless the cut flags show the battery target: the app cycle may have zeroed it after the trip)")
        print("       regulator %s at %+.2f deg; largest phase value %d counts%s; cut flags 2-256 ms before it: %s"
              % (REGP_STATE[(ef >> 13) & 3], aqd / 4.0, peak * 8, " or more" if peak == 255 else "", cut_words(cut)))
    if rel:
        r, flags, hold, r_min, passes, events, g_min, g_time, left = struct.unpack_from("<hBBhHBBBB", tb, 128)
        print("  rel_r = %d\n  rel_flags = 0x%02x\n  rel_r_min = %d\n  rel_passes = %d\n  rel_events = %d\n  rel_gave_up_min = %d\n  rel_gave_up_time = %d\n  rel_left_zone = %d"
              % (r, flags, r_min, passes, events, g_min, g_time, left))
        print("    -> RELEASE REGIME (reg-rel): lead taken down to %.1f deg at most, %.1f s with it below 0; %d events past -1 deg; given up %d times at -25 deg"
              % (r_min * 360.0 / 65536, passes * PASS_S, events, g_min))
        print("       and %d times by the 1 s limit; %d events left the zone (under 250 erps) with the lead still down%s"
              % (g_time, left, "; R OFF FOR THIS POWER-ON (restart start, or up to 269 a brake-held one)" if flags & 0x40 else ""))
    if tq:
        # the form: by the page's form byte when it checks; a RAM read (no checksum) by --build or the record's build
        b = build if build is not None else BUILD
        m28 = True if tq3 else (False if not ram else (None if (b is None or not tq2) else (b >= TQ_M28_BUILD)))
        if ram and b is None and len(tb) >= 191 and tb[190] in (0x28, 0x29, 0x30, 0x31, 0x32, 0x33, 0x35, 0x36, 0x37, 0x38):
            m28 = True
        m29 = tq4 or (ram and len(tb) >= 200 and tb[190] in (0x29, 0x30, 0x31, 0x32, 0x33, 0x35, 0x36, 0x37, 0x38))
        m30 = tq5 or (ram and len(tb) >= 201 and tb[190] in (0x30, 0x31, 0x32, 0x33, 0x35, 0x36, 0x37, 0x38))
        m31b = tq6 or (ram and len(tb) >= 203 and tb[190] in (0x32, 0x33, 0x35, 0x36, 0x37, 0x38))
        m37 = tq7 or (ram and len(tb) >= 233 and tb[190] == 0x33)
        m37p = tq9 or (ram and len(tb) >= 235 and tb[190] in (0x36, 0x37))
        m42h = (tq10 or tq11 or (ram and len(tb) >= 217 and tb[190] in (0x37, 0x38))) and tb[190] in (0x37, 0x38)
        m37k = tq8 or (ram and len(tb) >= 252 and tb[190] == 0x35)
        decode_tq(tb, 140, tq2, m28, m29)
        if len(tb) >= 191 and tb[190] in (0x31, 0x32, 0x33, 0x35, 0x36, 0x37, 0x38):
            print("       (build 297 on, M31: OUT OF COMMAND the demand follows the present current - q as a share of the level,"
                  " 256 = the level - so that the lever takes over from where the current is; tq_thr_dem at the save is that"
                  " share when the lever did not command then; until build 285 it read 0 out of command)")
        if m29:
            decode_grade(tb, 191, len(tb) >= 191 and tb[190] in (0x31, 0x32, 0x33, 0x35, 0x36, 0x37, 0x38), m31b)
        if m30:
            decode_tq_latch(tb[200], b)
        if m37 or m37p:
            decode_ped(tb, 203, m37p)
        if m37k:
            decode_ksum(tb, 203)
        if m42h:
            decode_l2h(tb, 235 if tb[190] == 0x37 else 203)
    return valid or ram


def decode_l2h(b, off):
    """M42 image 2 (builds 425 / 429, forms 0x37 / 0x38): the hall cure's would-fire counters (foc_l2h.h l2h_record):
    rules 1, 2, 4 x assist not asked / asked, then the re-syncs that differed; 16-bit counts of this start (a watchdog
    reset starts them again)."""
    v = struct.unpack_from("<7H", b, off)
    print("  hall cure, would have fired (assist not asked / asked): " + "  ".join(
        "%s %d / %d" % (L2_RULES[r], v[2 * r], v[2 * r + 1]) for r in range(3)) + "  re-syncs that differed %d" % v[6])


def decode_ped(b, off, chances=False):
    """M37 commit 2 (build 389, reg-rel-limit-rec, form 0x33): the pedal leg's record (tq_lim.h tq_ped_t bytes 0 ... 29), page
    +203 ... +232: what the gate before the first acting pedal ride needs (hub research/road-experiments-second-look-
    2026-12-08.md, the gate, item 2). M37 review M2 (build 405, form 0x36, chances True): bytes 30 ... 31 = free_still,
    the passes with no brake, a riding mode and the cranks still over 250 ms - 0: the after-the-cranks items NOT MEASURED."""
    (passes, ped_in, ped_down, ped_bind, dq_over, dq_lo, dq_hi, still, cad0, hold) = struct.unpack_from("<IIIIIhhHHH", b, off)
    print("  ped_passes = %d\n  ped_in = %d\n  ped_down = %d\n  ped_bind = %d\n  ped_dq_over = %d\n  ped_dq_max_lo = %d\n"
          "  ped_dq_max_hi = %d\n  ped_dem_still = %d\n  ped_dem_cad0 = %d\n  ped_hold_max = %d"
          % (passes, ped_in, ped_down, ped_bind, dq_over, dq_lo, dq_hi, still, cad0, hold))
    free_still = struct.unpack_from("<H", b, off + 30)[0] if chances else None
    if chances:
        print("  ped_free_still = %d" % free_still)
    print("    -> PEDAL LEG (build %s): %d passes in modes 1 / 3 (%.1f s: the record covers the power-on up to this save);"
          " %d pedal passes in force (%.1f s)" % ("405 / 409 / 413" if chances else "389", passes, passes * PASS_S, ped_in, ped_in * PASS_S))
    if ped_in:
        print("       the law would ramp down (409 / 413: did) in %d of them (%.2f %%) and set the step in %d (%.1f %%)"
              % (ped_down, 100.0 * ped_down / ped_in, ped_bind, 100.0 * ped_bind / ped_in))
    print("       q above the pedals' demand, outside the first second of a start: at most %d counts under 50 erps, %d from 50 erps"
          " (0 = never above); %d passes more than 100 above" % (dq_lo, dq_hi, dq_over))
    print("       a demand with no forward crank edge for over 250 ms: %d passes%s; with the cadence reading 0: %d passes%s;"
          " the longest a demand stood after the last crank edge: %d ms%s"
          % (still, " or more" if still == 65535 else "", cad0, " or more" if cad0 == 65535 else "", hold, " or more" if hold == 65535 else ""))
    # M37 review M2: the three after-the-cranks items are measured only in passes with the brake released; 405 counts the
    # chances (free_still), 389 cannot tell a clean result from no chance
    if chances:
        print("       chances for the after-the-cranks measure (no brake, a riding mode, the cranks still over 250 ms): %d passes"
              " (%.1f s)%s%s" % (free_still, free_still * PASS_S, " or more" if free_still == 65535 else "",
                                  " - NOT MEASURED: every still-crank moment had the brake held" if free_still == 0 else ""))
    after = "yes" if chances and free_still else ("NOT MEASURED" if chances else "yes - or not measured (389 cannot tell: brake held)")
    gate = [("down under 3 % of the pedal passes", ped_in > 0 and ped_down * 100 < 3 * ped_in, "yes"),
            ("q at most 100 above the demand outside starts", dq_lo <= 100 and dq_hi <= 100, "yes"),
            ("no demand with the cranks still (over 250 ms)", still == 0, after),
            ("no demand with the cadence reading 0", cad0 == 0, after),
            ("a demand never stood over 250 ms after the last crank edge", hold <= 250, after)]
    print("       the gate's item 2 from this record (trips_bind: the law's record above; whether it was STEADY pedalling: the rider's"
          " page): " + "; ".join("%s %s" % (t, word if ok else "NO") for t, ok, word in gate))


def decode_ksum(b, off):
    """M37 commits 3 / 4 (build 397, reg-rel-limit-k, form 0x35): the k sums (ksum.h ksum_t bytes 0 ... 47), page +203 ...
    +250, and the freeze byte at +251: the electrical balance summed over the power-on up to this save (up to its display
    Save when frozen), gated (drive on, fresh mean, 60 <= erps < 220, battery >= 31 steps, R out, the law not acting,
    0.5 s after a target change). kfit.py takes two frozen ones."""
    (s_in, s_em, s_cu, s_rel, n, sb, se, settle) = struct.unpack_from("<QqQqIIII", b, off)
    frozen = b[off + 48]
    print("  k_s_in = %d\n  k_s_em = %d\n  k_s_cu = %d\n  k_s_rel = %d\n  k_n = %d\n  k_batt_sum = %d\n  k_erps_sum = %d\n  k_settle = %d"
          "\n  k_frozen = %d" % (s_in, s_em, s_cu, s_rel, n, sb, se, settle, frozen))
    print("    -> k SUMS (builds 397 / 401): %s" % ("FROZEN by a display Save: a marked part, kept until a later display Save replaces it"
                                           if frozen == 1 else
                                           "NOT frozen (automatic saves only): not a marked part - its Save is missing, or it is"
                                           " a ride to or from the hill; a later power-on may have replaced a part"))
    print("       %d passes summed (%.1f s), %d more gated out while settling after a target change (%.1f s)"
          % (n, n * PASS_S, settle, settle * PASS_S))
    if n:
        print("       means over them: battery reading %.1f steps (%.2f A real), %.1f erps, Iq %.1f counts (s_em / erps sum),"
              " |c|^2 %.0f counts^2; s_rel / s_em %s"
              % (sb / n, sb / n * 0.16 * 25 / 27, se / n, s_em / se if se else 0.0, s_cu / n,
                 "%.2f %% (the check: under 1 %%)" % (100.0 * s_rel / s_em) if s_em else "- (s_em 0)"))
    else:
        print("       nothing summed: no steady pass with the drive on between 60 and 220 erps at 31 steps or more")


TQ_OVER = (500, 700, 900)




LATCH373_BUILDS = (477, 481, 485)      # M49: the latch falls back to 373's law (mode 2 at the level setting), not mode 0


def decode_tq_latch(v, build=None):
    """M30 (T3): the torque law's latch for the power-on (tq_lim.h TQ_LIM_LATCH_*), page byte 200. M49 (477 / 481): the
    latch runs the law at 373's law instead of mode 0 - by the build when it is known, else both are named"""
    print("  tq_latch = %d" % v)
    if build in LATCH373_BUILDS:
        then = "AT 373'S LAW (mode 2 at the level setting, start value 30) for the power-on - build %d, M49" % build
    elif build is not None:
        then = "OFF (mode 0 for the power-on)"
    else:
        then = "OFF (mode 0) for the power-on - in builds 477 / 481 / 485 (M49) at 373's law (mode 2, start value 30) instead; the build is not known here"
    print("    -> TORQUE LAW LATCH (builds 281 / 285 on): %s" % {
        0: "none - the law kept its mode for the power-on",
        1: "LATCHED %s: the second phase trip within 250 ms of a binding pass while it acted" % then}.get(v, "? (%d is no cause)" % v))


def decode_grade(b, off, acts=False, above=False):
    """the graded phase-estimate ramp-down's record (tq_lim.h tq_grade_t bytes 0 ... 8): M29 item 6 recorded only (form
    0x29 / 0x30); from M31 (form 0x31, builds 297 / 301) the step ACTS at its gain - gain 0 is today's step exactly; from
    M31b (form 0x32, builds 305 / 309) not at or above the base speed, and ms_above (bytes 10 ... 11) follows."""
    ms_over, over_max, step_max, gain = struct.unpack_from("<IHHB", b, off)
    print("  tq_grade_ms_over = %d\n  tq_grade_over_max = %d\n  tq_grade_step_max = %d\n  tq_grade_gain = %d"
          % (ms_over, over_max, step_max, gain))
    if above:
        ms_above = struct.unpack_from("<H", b, off + 10)[0]
        print("  tq_grade_ms_above = %d" % ms_above)
        print("    -> of those, %.3f s ABOVE THE BASE SPEED (R's zone edge, 250 erps; build 305 on): the graded part does not"
              " act there, the step is today's whatever the gain%s" % (ms_above / 1000.0, " (stopped at its top)" if ms_above == 65535 else ""))
    if not ms_over:
        print("    -> GRADED PHASE-ESTIMATE RAMP-DOWN (%s): the estimate never over its limit in a ramp-down"
              " at 50 erps or more" % ("ACTING at its gain, build 297 on" if acts else "DRY, builds 269 ... 285"))
        return
    g = min(gain, 16)
    if acts:
        print("    -> GRADED PHASE-ESTIMATE RAMP-DOWN (ACTING at its gain, build 297 on): %.3f s in the ramp-down at 50 erps or"
              " more with the phase estimate over its limit; largest overage %d estimate steps" % (ms_over / 1000.0, over_max))
        print("       largest step taken %d / 65536 duty a ms (today's + gain x overage, 540 at most); gain %d at the save (read"
              " as %d)%s" % (step_max, gain, g, " - GAIN 0: today's step, the rule did not change the duty" if g == 0 else
                             "; the gain may have been different earlier in the power-on"))
        return
    print("    -> GRADED PHASE-ESTIMATE RAMP-DOWN (DRY, builds 269 ... 285 - it records, it does not act): %.3f s in the ramp-down at"
          " 50 erps or more with the phase estimate over its limit; largest overage %d estimate steps" % (ms_over / 1000.0, over_max))
    print("       largest step it would have taken %d / 65536 duty a ms (today's step 66 at the throttle's still wheel, 540 at"
          " most); gain %d at the save (read as %d)" % (step_max, gain, g))


def decode_tq(b, off, m27=False, m28=False, m29=False):
    """the torque law's record (tq_lim.h: tq_lim_t bytes 12 ... 47, 36 bytes, M26; from M27 bytes 12 ... 61, 50 bytes; from
    M28 (build 257) the same 50 bytes with over[1] / q_max_duty / edge_out given to the lever: m28 None = the build is not
    known, both readings are printed). q values are raw (count x 8)."""
    (in_force, bind, down, o0, o1, o2, q_max, q_erps, q_duty, stale, edge_out, trips_bind, trips_in,
     level_used) = struct.unpack_from("<IIIIIIHBBHHBBH", b, off)
    if m28 is None:
        print("  (the build that wrote this page is not known - no record of its session, no --build: bytes +16 ... +19, +27,"
              " +30, +31 of the record are read below as 245's; from build %d on they are the lever's:)" % TQ_M28_BUILD)
    if m28 or m28 is None:
        thr_on, thr_dem = struct.unpack_from("<HH", b, off + 16)
        thr_rise, thr_half, thr_start = b[off + 27], b[off + 30], b[off + 31]
        px = "(if %d+) " % TQ_M28_BUILD if m28 is None else ""
        for name, v in (("on", thr_on), ("dem", thr_dem), ("rise", thr_rise), ("half", thr_half)) + (() if m29 else (("start", thr_start),)):
            print("  %stq_thr_%s = %d" % (px, name, v))
        if m29:
            print("  tq_start2 = %d" % thr_start)
        print("    -> TORQUE THROTTLE (mode 3, build %d on): %.1f s with the lever in command; its demand at the save %.0f %%;"
              " curve %.1f %% at half lever, rise %d / 256 a pass, %s"
              % (TQ_M28_BUILD, thr_on * PASS_S, thr_dem * 100.0 / 256, thr_half * 100.0 / 256, thr_rise,
                 ("mode 2's start value %d (build 269 on; read as at most 30, 0 = none)" % thr_start) if m29 else ("start value %d" % thr_start)))
    if m28:
        print("  tq_in_force = %d\n  tq_bind = %d\n  tq_down = %d\n  tq_over = %d - %d\n  tq_q_max = %d\n  tq_q_max_erps = %d\n"
              "  tq_stale = %d\n  tq_trips_bind = %d\n  tq_trips_in = %d\n  tq_level_used = %d"
              % (in_force, bind, down, o0, o2, q_max, q_erps, stale, trips_bind, trips_in, level_used))
    else:
        print("  tq_in_force = %d\n  tq_bind = %d\n  tq_down = %d\n  tq_over = %d %d %d\n  tq_q_max = %d\n  tq_q_max_erps = %d\n"
              "  tq_q_max_duty = %d\n  tq_stale = %d\n  tq_edge_out = %d\n  tq_trips_bind = %d\n  tq_trips_in = %d\n  tq_level_used = %d"
              % (in_force, bind, down, o0, o1, o2, q_max, q_erps, q_duty, stale, edge_out, trips_bind, trips_in, level_used))
    if m27:
        acted, ff_taken, ff_passes, fall_max, path, ff_k, ff_max = struct.unpack_from("<IIHBBBB", b, off + 36)
        print("  tq_acted = %d\n  tq_ff_taken = %d\n  tq_ff_passes = %d\n  tq_fall_max = %d\n  tq_path = %d\n  tq_ff_k = %d\n  tq_ff_max = %d"
              % (acted, ff_taken, ff_passes, fall_max, path, ff_k, ff_max))
        print("    -> TORQUE LAW ACTED (mode 2) %.3f s: it set the duty's step (ramped down alone, or cut / stopped a ramp-up)"
              % (acted / 1000.0))
        print("       path at the save: %s; speed feed-forward took %.1f duty steps in %d passes (k %d = %.2f duty steps per erps,"
              " at most %.2f a pass, as set at the save)" % ("2 (hook + speed feed-forward)" if path == 2 else "1 (the agreed hook)",
                                                             ff_taken / 256.0, ff_passes, ff_k, ff_k / 256.0, min(ff_max, 32) / 8.0))
        print("       largest fall of the filtered speed while it bound: %d erps in 5 ms (%.2f erps / ms; today's ramp-down"
              " follows about 0.3)" % (fall_max, fall_max / 5.0))
    if not in_force:
        print("    -> TORQUE LAW (reg-rel, M26): never in force in this power-on (off, or never below 220 erps with the duty target at its top)")
        return
    print("    -> TORQUE LAW (reg-rel; DRY in build 233, acting in mode 2 from build 245): %.1f s in force (under 220 erps, duty target"
          " at its top, no brake, not in R's zone)" % (in_force * PASS_S))
    print("       at level %d counts it set or WOULD SET (dry) THE STEP %.1f s (%.0f %% of that time) and would ramp down %.1f s"
          % (level_used, bind * PASS_S, bind * 100.0 / in_force, down * PASS_S))
    ov = ((TQ_OVER[0], o0), (TQ_OVER[2], o2)) if m28 else tuple(zip(TQ_OVER, (o0, o1, o2)))
    print("       time with the current at or above %s counts: %s"
          % (" / ".join(str(x[0]) for x in ov), " / ".join("%.1f s (%.0f %%)" % (x[1] * PASS_S, x[1] * 100.0 / in_force) for x in ov)))
    if m28:
        print("       largest current %d counts (%.1f A at 25 counts per amp, assumed) at %d erps (mode 3: the level in force is the"
              " scaled one)" % (q_max // 8, q_max / 8.0 / 25.0, q_erps))
        print("       %d passes without a fresh mean; phase trips: %d in force, %d within 250 ms after a binding pass"
              % (stale, trips_in, trips_bind))
        return
    print("       largest current %d counts (%.1f A at 25 counts per amp, assumed) at %d erps, duty %d (%.0f %%)"
          % (q_max // 8, q_max / 8.0 / 25.0, q_erps, q_duty, q_duty * 100.0 / 254))
    print("       %d passes without a fresh mean; %d exits through the 220 / 230 erps edge while it would bind; phase trips: %d in force,"
          " %d within 250 ms after a binding pass" % (stale, edge_out, trips_in, trips_bind))


def decode_low(lb, records=None):
    """the four pages below the region: trip places 0 / 1, regulator places 1 / 2. Returns the sessions found."""
    trip_sessions, regp_sessions = set(), set()
    for p in range(4):
        pb = lb[256 * p:256 * p + 256]
        addr = LOW_BASE + 256 * p
        what = ("trip page place %d" % p) if p < 2 else ("regulator page place %d" % (p - 1))
        if len(pb) < 256 or pb == b"\xff" * 256 or pb == bytes(256):     # (erased flash: 0xFF or 0x00, either is blank)
            print("=" * 72)
            print("%s (flash 0x%08X): blank (never written, or erased and not written: the bike moved or power was lost)" % (what, addr))
            continue
        magic, session, gen = struct.unpack_from("<III", pb, 0)
        mate = [x for x in (records or []) if x[3] >= 3 and x[4] == session]
        note = "NO RECORD OF ITS SESSION IN THIS DUMP" if records is not None and not mate else (
            "saved with record number %d" % gen if records is not None else "record number %d" % gen)
        if p < 2:
            if magic != TRIP_MAGIC:
                print("=" * 72)
                print("%s (flash 0x%08X): NOT A TRIP PAGE (magic %08X): power lost while it was written, or not ours" % (what, addr, magic))
                continue
            if decode_trip(pb, "%s (flash 0x%08X): session %d, %s" % (what, addr, session, note),
                           build=(struct.unpack_from("<H", max(mate, key=lambda x: x[5])[1], 6)[0] if mate else None)):
                trip_sessions.add(session)
            else:
                print("    -> NOT VALID: its checksum fails - power was lost while it was written, or a page of 209 / 213 / 217 (their block write put only its first 16 bytes into flash); only this page is lost")
        else:
            if magic != REGP_MAGIC:
                print("=" * 72)
                print("%s (flash 0x%08X): NOT A REGULATOR PAGE (magic %08X): power lost while it was written, or not ours" % (what, addr, magic))
                continue
            newest_gen = max(x[5] for x in mate) if mate else None
            decode_regp(pb, "%s (flash 0x%08X): session %d, %s%s" % (what, addr, session, note, regp_not_of(mate)), newest_gen)
            if crc16(pb[:254]) == struct.unpack_from("<H", pb, 254)[0] and not regp_not_of(mate):
                regp_sessions.add(session)
    return trip_sessions, regp_sessions


def is_reg_build(build):
    """reg images: the fourth variant, build numbers 4 k + 1 from 149 (diag.h)"""
    return build >= REG_FIRST_BUILD and build % 4 == 1


# the first reg build whose regulator page has these fields (foc_page.h; before: reserved bytes)
REGP_MECH_FIRST = 157       # mech_reversals / mech_max (M18c)
REGP_START_FIRST = 161      # start (M18d item A)
REGP_M19_FIRST = 177        # trips_counted ... top_target_cut (M19b / M19c)
REGP_AMP_FIRST = 201        # amp_over / amp2_max / amp_max_erps / amp_max_duty (M21; 201 reg-hold, 205 reg-edge)
REGP_PASS_OUT_IDS = (545,)  # image 2 (group A3): the page is saved, but its pass is not in the build: its counts are 0
REGP_SAVE_OUT_IDS = (549,)  # image 3 (A3's other half): no regulator page is saved; the places keep what an earlier build left


def regp_not_of(mate):
    """a regulator page's note when its session's newest record is of a build that saves none: '' or the warning"""
    if not mate:
        return ""
    b = struct.unpack_from("<H", max(mate, key=lambda x: x[5])[1], 6)[0]
    return (" - BUT ITS SESSION'S RECORD IS OF BUILD %d, WHICH SAVES NO REGULATOR PAGE: an earlier build's page whose session"
            " number came again (its own build id below); not this session's data" % b) if b in REGP_SAVE_OUT_IDS else ""


def regp_absent(names, first, build, raw):
    """a field a page of this build does not have (M19f, review D-1)"""
    print("  regp_%s: not in build %d (from build %d)%s" % (names, build, first,
          "" if not any(raw) else " - ITS BYTES ARE NOT 0 (%s): not a page of build %d as built?" % (raw.hex(), build)))


def decode_regp(xb, title, newest_gen=None, ram=False):
    """Print a regulator page (foc_page_t, foc_page.h). Returns True / False = valid.
    newest_gen: the number of the newest record of the page's session in the dump, if it is known.
    ram: a read of diag_regp from RAM (no magic number, session, number or checksum before the first save)."""
    print("=" * 72)
    print(title)
    magic, session, gen, ptype, build = struct.unpack_from("<IIIHH", xb, 0)
    valid = (magic == REGP_MAGIC) and crc16(xb[:254]) == struct.unpack_from("<H", xb, 254)[0]
    stale = valid and newest_gen is not None and gen < newest_gen
    if ram:
        print("  regp_valid: a RAM read (no magic number and no checksum before the first save of a power-on) - shown as it is")
        valid = True
    else:
        print("  regp_valid: %s" % ("YES" if valid else "NO (magic %08X) - shown as it is" % magic))
    if stale:
        # M18b, review finding 4: the page is written after the record and only at standstill; a save whose page
        # was not written leaves the page of the save before
        print("  *** THE REGULATOR'S PAGE IS FROM SAVE %d, THE RECORD FROM SAVE %d: what happened after save %d is NOT in this page -" % (gen, newest_gen, gen))
        print("      a later latch, later reversals and later time are not in it. (The page is written after the record and only")
        print("      at standstill; the bike moved, or the page's one page operation failed, in the saves after number %d.)" % gen)
    print("  regp_session = %d" % session)
    print("  regp_gen = %d" % gen)
    print("  regp_type = %d" % ptype)
    print("  regp_build_id = %d" % build)
    if build in REGP_PASS_OUT_IDS:
        print("    -> the regulator's pass is NOT IN build %d (group A3): the page is saved with its counts 0 - no value below is data" % build)
    if ptype != 1:
        print("    -> a layout this decoder does not know (type %d): the values below are read as type 1" % ptype)
    passes, armed, acting, pinned, giving, at_hi, at_lo = struct.unpack_from("<7I", xb, 16)
    entries, hall_offs = struct.unpack_from("<HH", xb, 44)
    exits = struct.unpack_from("<14H", xb, 48)
    holds = struct.unpack_from("<10H", xb, 76)
    for name, v in (("passes", passes), ("passes_armed", armed), ("passes_acting", acting), ("passes_pinned", pinned), ("passes_giving", giving),
                    ("passes_at_hi", at_hi), ("passes_at_lo", at_lo), ("entries", entries), ("hall_offs", hall_offs)):
        print("  regp_%s = %d" % (name, v))
    print("    -> armed (mode byte 1 or 2) %.1f s of %.1f s; the angle applied %.1f s; of that: duty pinned %.1f s, giving back %.1f s,"
          % (armed * PASS_S, passes * PASS_S, acting * PASS_S, pinned * PASS_S, giving * PASS_S))
    print("       at the upper bound %.1f s (%.1f %%), at the lower bound %.1f s (%.1f %%)"
          % (at_hi * PASS_S, 100.0 * at_hi / acting if acting else 0.0, at_lo * PASS_S, 100.0 * at_lo / acting if acting else 0.0))
    print("  regp_exits = %s" % " ".join("%d" % v for v in exits))
    print("    -> runs started %d; ended by: %s" % (entries, ", ".join("%s %d" % (REGP_WHY[i], v) for i, v in enumerate(exits) if v) or "none"))
    print("  regp_holds = %s" % " ".join("%d" % v for v in holds))
    print("    -> held: %s" % (", ".join("%s %.1f s%s" % (REGP_HOLD[i], v * PASS_S, " or more" if v == 65535 else "") for i, v in enumerate(holds) if v and i) or "never"))
    for sp in range(4):
        for b in range(3):
            n, asum = struct.unpack_from("<Ii", xb, 96 + 8 * (3 * sp + b))
            print("  regp_cell[%d][%d] = %d %d" % (sp, b, n, asum))
            if n:
                print("    -> %s, %s: acting %.1f s, mean applied angle %+.2f deg" % (REGP_SPEED[sp], REGP_BATT[b], n * PASS_S, asum / n * 360.0 / 65536.0))
    amax, amin, reversals, hunt_max, trips = struct.unpack_from("<hhHBB", xb, 192)
    print("  regp_angle_max = %d\n  regp_angle_min = %d" % (amax, amin))
    print("    -> the applied angle stayed between %+.2f and %+.2f deg" % (amin * 360.0 / 65536.0, amax * 360.0 / 65536.0))
    print("  regp_reversals = %d\n  regp_hunt_max = %d\n  regp_trips_acting = %d" % (reversals, hunt_max, trips))
    mech_rev, mech_max = struct.unpack_from("<HB", xb, 216)
    # M19f (review D-1): a field is printed only for the builds that have it; in a page of an earlier build its bytes were
    # reserved (0 in .bss) - shown as "not in build N", and named if they are not 0
    if build >= REGP_MECH_FIRST:
        print("  regp_mech_reversals = %d\n  regp_mech_max = %d" % (mech_rev, mech_max))
    else:
        regp_absent("mech_reversals / mech_max", REGP_MECH_FIRST, build, xb[216:219])
    if build >= 165:
        # from build 165 (M18d item B): the two fields count GIVE-BACK TURNS - the angle raised by the give-back (2 deg of it)
        # and pulled back 2 deg by the regulator; three inside 5 s are the hunting latch. Nothing else latches.
        print("    -> reversals of the angle by 2 deg or more: %d, at most %d inside 5 s (any kind; counted, they latch nothing)."
              % (reversals, hunt_max))
        print("       GIVE-BACK TURNS (given back by 2 deg at the top of the duty, then pulled back 2 deg by the regulator): %d, at most %d"
              % (mech_rev, mech_max))
        print("       inside 5 s (3 = the hunting latch). Phase-current trips with the angle applied: %d" % trips)
    elif build >= 157:
        # builds 157 ... 164 (M18c): only the reversals with the pin, the give-back or a blocked / held step between them latch
        print("    -> reversals of the angle by 2 deg or more: %d, at most %d inside 5 s (any kind: the load moving the angle counts here)."
              % (reversals, hunt_max))
        print("       Of the LATCHING KIND (pin in force, give-back, or a step blocked or held since the reversal before): %d, at most %d"
              % (mech_rev, mech_max))
        print("       inside 5 s (4 = the hunting latch). Phase-current trips with the angle applied: %d" % trips)
    else:
        print("    -> reversals of the angle by 2 deg or more: %d, at most %d inside 5 s (4 = the hunting latch); phase-current trips with the angle applied: %d"
              % (reversals, hunt_max, trips))
    # M19b / M19c (builds 177 / 181 on; reserved bytes, so 0, in pages of earlier builds)
    t_counted, t_release, t_cut_last, t_cut_or = struct.unpack_from("<BBBB", xb, 220)
    c_trim, c_reg, c_rest, c_def, c_cut = struct.unpack_from("<IIIII", xb, 224)
    if build >= REGP_M19_FIRST:
        print("  regp_trips_counted = %d\n  regp_trips_release = %d\n  regp_trip_cut_last = 0x%02x\n  regp_trip_cut_or = 0x%02x" % (t_counted, t_release, t_cut_last, t_cut_or))
        print("  regp_ceil_trim_neg = %d\n  regp_ceil_reg_neg = %d\n  regp_ceil_rest = %d\n  regp_ceil_deficit = %d\n  regp_top_target_cut = %d"
              % (c_trim, c_reg, c_rest, c_def, c_cut))
    else:
        regp_absent("trips_counted / trips_release / trip_cut_* / ceil_* / top_target_cut (M19)", REGP_M19_FIRST, build, xb[220:244])
    if build >= REGP_M19_FIRST:
        print("    -> phase-current trips: %d counted toward the session latch by rule T1 (not release: |angle| 2 deg or more; release after a fast cut: +2 deg or more),"
              % t_counted)
        print("       %d of the RELEASE CLASS (250 erps or more, duty under half of what the speed needs). What took the duty down before the"
              % t_release)
        print("       last trip: %s; before any trip: %s" % (cut_words(t_cut_last), cut_words(t_cut_or)))
        ceil = c_trim + c_reg + c_rest
        print("    -> AT THE VOLTAGE CEILING WITH CURRENT TO SPARE (duty 250+, reading 4+ steps under target): %s, of it trim correction below -1 deg"
              % ("%d passes (%.1f s)" % (ceil, ceil * PASS_S)))
        print("       %.1f s, regulator angle below -1 deg %.1f s, neither %.1f s; mean deficit %s steps. Duty 250+ with the target itself"
              % (c_trim * PASS_S, c_reg * PASS_S, c_rest * PASS_S, ("%.1f" % (c_def / ceil)) if ceil else "-"))
        print("       more than 4 steps under the battery limit (taper, watt limit, assist): %.1f s" % (c_cut * PASS_S))
    # M21 (builds 201 / 205 on; reserved bytes, so 0, before)
    a1, a2_, a3, amax, a_erps, a_duty = struct.unpack_from("<HHHHBB", xb, 244)
    if build >= REGP_AMP_FIRST:
        print("  regp_amp_over = %d %d %d\n  regp_amp2_max = %d\n  regp_amp_max_erps = %d\n  regp_amp_max_duty = %d" % (a1, a2_, a3, amax, a_erps, a_duty))
        print("    -> MEAN CURRENT VECTOR (corrected frame, drive on, under 230 erps): largest %s; at 800 / 900 / 1000 counts or more: %.1f / %.1f / %.1f s"
              % (("about %.0f counts (%d erps, duty %d)" % (math.sqrt(amax * 65536.0) / 8.0, a_erps * 2, a_duty)) if amax else "under 32 counts or no pass",
                 a1 * PASS_S, a2_ * PASS_S, a3 * PASS_S))
    else:
        regp_absent("amp_over / amp2_max / amp_max_* (M21)", REGP_AMP_FIRST, build, xb[244:254])
    latch, l_duty, l_reading, mode, l_pass, l_erps, l_id, l_iq, l_angle = struct.unpack_from("<BBBBIHhhh", xb, 200)
    print("  regp_latch = %d" % latch)
    print("  regp_latch_pass = %d\n  regp_latch_erps = %d\n  regp_latch_duty = %d\n  regp_latch_reading = %d\n  regp_latch_id = %d\n  regp_latch_iq = %d\n  regp_latch_angle = %d"
          % (l_pass, l_erps, l_duty, l_reading, l_id, l_iq, l_angle))
    if latch:
        print("    -> SESSION LATCH: %s, %.1f s into this page's time: %d erps, duty %d, battery reading %d, Id %.0f / Iq %.0f counts, angle %+.2f deg."
              % (REGP_LATCH.get(latch, "cause %d" % latch), l_pass * PASS_S, l_erps, l_duty, l_reading, l_id / 8.0, l_iq / 8.0, l_angle * 360.0 / 65536.0))
        print("       The regulator was off from then until power-off; %s drove."
              % ("the table and field weakening (lead trim in mode 1, M19a)" if build >= 177 else "the lead trim (mode 2)"))
    elif stale:
        print("    -> no session latch UP TO SAVE %d; the record is from save %d: a later latch is not in this page" % (gen, newest_gen))
    else:
        print("    -> no session latch")
    start = xb[219]
    if build >= REGP_START_FIRST:
        print("  regp_start = %d" % start)
    else:
        regp_absent("start", REGP_START_FIRST, build, xb[219:220])
    if build >= REGP_START_FIRST:
        # from build 161 (M18d): a reg image is armed one second after the controller starts (up to 269 unless the brake was held
        # then; from M30, builds 281 / 285, at every power-on reset)
        print("    -> this power-on began: %s" % {0: "not decided yet (saved within its first second?)", 1: "ARMED BY DEFAULT (the brake was not held at the start)",
                                              2: "OFF - the brake was held at the start (builds up to 269; never from M30 on)", 3: "(armed or off by the start rule, then) the mode byte was WRITTEN OVER THE LINK",
                                              4: "OFF - the controller started from a reset other than a power-on (watchdog, lockup, ...; builds 185 / 189 on)"}.get(start, "?"))
    print("  regp_mode = %d" % mode)
    print("    -> mode byte at the %s: %s" % ("last pass counted" if ram else "save",
                                              "off" if mode == 0 else ("dry" if mode == 1 else ("ARMED" if mode == 2 else "off (%d is no mode)" % mode))))
    return valid


def decode_ext(xb, title, v_pack=None, raw=False):
    """Print an extension page (diag_ext_t, diag_ride.h): the high-speed cells. Returns True / False = valid."""
    magic, session, gen = struct.unpack_from("<III", xb, 0)
    print("=" * 72)
    print(title)
    valid = (magic == EXT_MAGIC) and crc16(xb[:254]) == struct.unpack_from("<H", xb, 254)[0]
    if not raw:
        print("  ext_valid: %s" % ("YES" if valid else "NO (magic %08X) - shown as it is" % magic))
        print("  ext_session = %d" % session)
        print("  ext_gen = %d" % gen)
    cells = struct.unpack_from("<" + "IIiiiiI" * 8, xb, 12)
    duty = struct.unpack_from("<8H", xb, 236)
    vp = v_pack if v_pack else 50.0
    cv = vp / 1680.0                     # volts per compare count
    for sp in range(4):
        for b in range(2):
            n, erps_sum, id_s, iq_s, vd_s, vq_s, fw_s = cells[7 * (2 * sp + b):7 * (2 * sp + b) + 7]
            print("  ext[%d][%d] = %d %d %d %d %d %d %d" % (sp, b, n, erps_sum, id_s, iq_s, vd_s, vq_s, fw_s))
            if not n:
                continue
            erps, i_d, i_q = erps_sum / n, id_s / n, iq_s / n
            vd, vq, w = vd_s / n * cv, vq_s / n * cv, 2 * math.pi * erps_sum / n
            ida, iqa = i_d / COUNTS_PER_AMP, i_q / COUNTS_PER_AMP
            mag = math.hypot(i_d, i_q) or 1.0
            md = R_V_PER_COUNT * i_d - w * LQ * iqa + V_DEAD * i_d / mag
            mq = R_V_PER_COUNT * i_q + w * LD * ida + w * PSI + V_DEAD * i_q / mag
            print("    -> %s, %s%s: %d samples, mean %.1f erps, Id %.1f / Iq %.1f counts, applied vector %.2f / %.2f V (d / q), field-weakening lead %.2f deg"
                  % (EXT_SPEED[sp], EXT_BATT[b], " - AT ITS END, took no more samples" if n >= 0x7FFFF else "", n, erps, i_d, i_q, vd, vq, fw_s / n * 360.0 / 65536.0))
            print("       model d: R i %.2f, -w Lq iq %.2f, dead time %.2f = %.2f V -> left over %.2f V"
                  % (R_V_PER_COUNT * i_d, -w * LQ * iqa, V_DEAD * i_d / mag, md, vd - md))
            print("       model q: R i %.2f, w Ld id %.2f, w psi %.2f, dead time %.2f = %.2f V -> left over %.2f V"
                  % (R_V_PER_COUNT * i_q, w * LD * ida, w * PSI, V_DEAD * i_q / mag, mq, vq - mq))
            vmax = 0.55 * vp
            x = vmax * vmax - (w * LQ * iqa) ** 2
            if x > 0:
                id_vl = (math.sqrt(x) / w - PSI) / LD
                print("       Id the voltage limit asks at full duty (0.55 x pack = %.1f V): %.1f A = %.0f counts; the drive ran %.0f"
                      % (vmax, id_vl, id_vl * COUNTS_PER_AMP, i_d))
    ss = struct.unpack_from("<H", xb, 252)[0]
    print("  ext_start_safe = %d %d" % (ss & 0xFF, ss >> 8))
    if ss:
        print("    -> builds 477 / 481 / 485 (M44, at the record's Save): the belt stopped a bridge running with the drive flag 0"
              " %d time(s) (the next enable after the 3rd is refused, fatal); %d start(s) failed after 11 pulses (fatal)%s"
              % (ss & 0xFF, ss >> 8, "" if (ss & 0xFF) < 255 and (ss >> 8) < 255 else " - a count AT 255: it stops there"))
    for sp in range(4):
        print("  ext_duty_ms[%d] = %d %d" % (sp, duty[2 * sp], duty[2 * sp + 1]))
        if duty[2 * sp]:
            print("    -> %s: duty step 244 or above for %s%.1f s, 250 or above for %s%.1f s"
                  % (EXT_SPEED[sp], "at least " if duty[2 * sp] == 65535 else "", duty[2 * sp] / 1000.0,
                     "at least " if duty[2 * sp + 1] == 65535 else "", duty[2 * sp + 1] / 1000.0))
    print("    -> volts use a pack voltage of %.1f V%s; currents in amps use %g counts per amp (assumed); R %.1f mV per count,"
          % (vp, "" if v_pack else " (NO RECORD FOR THIS PAGE: 50 V assumed)", COUNTS_PER_AMP, R_V_PER_COUNT * 1e3))
    print("       dead time %.1f V along the current (estimate), flux %.2f mWb, Ld %.0f / Lq %.0f uH - the sums are raw, any constant can be fitted from them"
          % (V_DEAD, PSI * 1e3, LD * 1e6, LQ * 1e6))
    return valid


def decode_summary(sb, title="ride summary"):
    """Print a ride summary (diag_ride_t, diag_ride.h). Returns None if there is none, else True / False = valid."""
    magic, version, build_id = struct.unpack_from("<IHH", sb, 0)
    print("=" * 72)
    print(title)
    if magic != SUM_MAGIC:
        if sb == bytes(len(sb)) or sb == b"\xff" * len(sb):
            print("  none saved")
            return None
        # a read from RAM: no magic number, the layout of the size that was read
        version = 3 if len(sb) >= 768 else 2
        print("  no magic number (%08X): not a saved summary - printed as it is (a RAM read looks like this; taken as version %d)"
              % (magic, version))
        valid = None
    elif version not in SUM_LAYOUT:
        print("  unknown record version %d" % version)
        return False
    lay = SUM_LAYOUT[version]
    if len(sb) < lay["size"]:
        print("  short: %d bytes of %d" % (len(sb), lay["size"]))
        return False
    if magic == SUM_MAGIC:
        stored = struct.unpack_from("<H", sb, lay["size"] - 2)[0]
        crc = crc16(sb[:lay["size"] - 2])
        valid = crc == stored
        print("  valid: %s (version %d, CRC stored %04X computed %04X)" % ("YES" if valid else "NO", version, stored, crc))
    if lay["ids"]:
        session, gen, reason = struct.unpack_from("<IIH", sb, lay["ids"])
        print("  session = %d" % session)
        print("  gen = %d" % gen)
        print("  reset_reason = %d" % reason)
        names = [RESET_BITS[i] for i in range(8) if reason & (1 << i)]
        print("    -> this power-on started by: %s" % (", ".join(names) if names else "nothing recorded"))
        if reason & 0x400:
            print("    (bit 10: the reset on lockup armed - M43b, builds 433 / 437 on; set after any reset but a power-on, not a cause)")
    (powered_ms, passes, passes_on, passes_still, batt_sum, batt_sum_on, batt_sum_still, batt_raw_sum, energy_sum,
     volt_min, volt_max, erps_max, batt_max, duty_max, erps_high, duty_a, duty_b,
     acting, stop_pos, stop_neg, fw_freeze) = struct.unpack_from("<IIIIIIIIQHHHBBIIIIIII", sb, 8)
    why = struct.unpack_from("<16I", sb, 84)
    cells = struct.unpack_from("<" + "iiI" * 12, sb, 148)
    hall_errors, irq0, irq1, stack_free, trim_mode, state_or, faults_or, saves = struct.unpack_from("<HHHHBBBB", sb, 292)
    peak_all = struct.unpack_from("<3H", sb, 304)
    corr_sum = struct.unpack_from("<q", sb, lay["tail"])[0]

    def t(n):
        return "%.1f s = %.2f min" % (n * PASS_S, n * PASS_S / 60.0)

    a_step = BATT_A_PER_STEP
    scale_text = "the nominal %.2f A per step" % BATT_A_PER_STEP
    if version >= 3:
        num, den = struct.unpack_from("<BB", sb, 705)
        print("  batt_scale = %d %d" % (num, den))
        if num and den:
            a_step = BATT_A_PER_STEP * num / den
            scale_text = "%.4f A per step (0.16 x %d / %d)" % (a_step, num, den)
            print("    -> real amps = steps x 0.16 x %d / %d" % (num, den))
        else:
            print("    -> none recorded: 0.16 A per step nominal")
    print("  build_id = %d" % build_id)
    print("  powered_ms = %d" % powered_ms)
    print("  passes = %d" % passes)
    print("    -> %s counted (5 ms per pass; not counted while the record is being written)" % t(passes))
    print("  passes_on = %d" % passes_on)
    print("    -> drive on %s" % t(passes_on))
    print("  passes_still = %d" % passes_still)
    print("    -> at standstill %s" % t(passes_still))
    if build_id in RIDE_IDS:     # next-base's open ids with diag_standstill (C1; 513 has none)
        print("       (next-base C1: standstill here also needs slice U stopped - a pass with the bridge running under the flag 0 is not counted)")
    print("  batt_sum = %d" % batt_sum)
    print("    -> %.4f Ah at %s%s" % (batt_sum * PASS_S * a_step / 3600.0, scale_text,
          " (the zero in use, below, is already subtracted)" if lay["zero"] else ", zero level not removed"))
    if lay["zero"]:
        zero_15b, zero_mean_15b, zero_status, cell_saturated = struct.unpack_from("<HHBB", sb, lay["zero"])
        print("  batt_raw_sum = %d" % batt_raw_sum)
        if passes:
            print("    -> mean reading without the zero subtracted %.3f steps (with: %.3f)" % (batt_raw_sum / passes, batt_sum / passes))
        print("  batt_zero_15b = %d" % zero_15b)
        print("    -> zero in use %.2f steps = %.2f A" % (zero_15b / 32.0, zero_15b / 32.0 * a_step))
        print("  batt_zero_mean_15b = %d" % zero_mean_15b)
        print("  batt_zero_status = %d" % zero_status)
        print("    -> %s" % (ZERO_STATUS[zero_status] if zero_status < 5 else "?"))
        if cell_saturated:
            print("  cell_saturated = 1")
            print("    -> a cell's Id / Iq sum reached the end of 32 bits and stopped (with its count: the mean is still right)")
    print("  batt_sum_on = %d" % batt_sum_on)
    if passes_on:
        print("    -> mean reading with the drive on %.2f steps" % (batt_sum_on / passes_on))
    print("  batt_sum_still = %d" % batt_sum_still)
    if passes_still:
        print("    -> %.3f steps mean reading at standstill%s" % (batt_sum_still / passes_still,
              " (what is left of the zero level)" if lay["zero"] else " (the channel's zero level)"))
    print("  energy_sum = %d" % energy_sum)
    print("    -> sum of reading x pack voltage reading (10-bit ADC); x 5 ms x the two scales = energy")
    print("  volt_min = %d" % volt_min)
    print("  volt_max = %d" % volt_max)
    print("  erps_max = %d" % erps_max)
    print("  batt_max = %d" % batt_max)
    print("    -> %.1f A" % (batt_max * a_step))
    print("  duty_max = %d" % duty_max)
    print("  passes_erps_high = %d" % erps_high)
    print("    -> above 180 erps %s" % t(erps_high))
    print("  passes_duty_a = %d" % duty_a)
    print("    -> duty above 200 %s" % t(duty_a))
    print("  passes_duty_b = %d" % duty_b)
    print("    -> duty above 250 %s" % t(duty_b))
    print("  trim_acting = %d" % acting)
    print("    -> corrected trim acting %s" % t(acting))
    print("  trim_stop_pos = %d" % stop_pos)
    print("    -> correction at +7 deg %s" % t(stop_pos))
    print("  trim_stop_neg = %d" % stop_neg)
    print("    -> correction at -7 deg %s" % t(stop_neg))
    print("  fw_freeze = %d" % fw_freeze)
    print("    -> correction held by field weakening %s" % t(fw_freeze))
    print("  corr_sum = %d" % corr_sum)
    if passes_on:
        print("    -> mean correction with the drive on %.2f deg" % (corr_sum / passes_on * 360.0 / 65536.0))
    for i, n in enumerate(why):
        print("  why[%d] = %d" % (i, n))
        if n:
            print("    -> %s: %s" % (WHY[i], t(n)))
    for s in range(4):
        for b in range(3):
            i_d, i_q, n = cells[3 * (3 * s + b):3 * (3 * s + b) + 3]
            print("  cell[%d][%d] = %d %d %d" % (s, b, i_d, i_q, n))
            if n:
                print("    -> %s, %s: mean Id_corr %.1f, Iq_corr %.1f counts over %d means"
                      % (SPEED_BANDS[s], BATT_BANDS[b], i_d / n, i_q / n, n))
    for line in hall_words(sb, hall_errors) if build_id in HALL_IDS else ["  hall_errors = %d" % hall_errors]: print(line)
    if build_id in BUS_IDS:
        for line in bus_words(sb): print(line)
    print("  irq0_max = %d" % irq0)
    print("  irq1_max = %d" % irq1)
    if version >= 3:
        u0, u1 = struct.unpack_from("<BB", sb, 734)
        if build_id in RIDE_IDS:        # C5: the two bytes are the longest gap without a page; the constants as before
            print("  wdt_gap_nopage_max = %d  -> %.2f ms (up to this record's seal: this save's own passes are in the next record)" % (u0 | u1 << 8, (u0 | u1 << 8) / 32.768))
            u0, u1 = 82, 63         # (motor.h ISR0 / ISR1_UNSEEN_CYCLES, as these builds have them)
        if not (u0 or u1):
            u0, u1 = 90, 56         # builds before 63 (counted from their images)
        print("    -> time the handlers really occupy: ISR0 %.1f us, ISR1 %.1f us (the maxima + %.1f / %.1f us they do not see)"
              % (irq0 + u0 / 32.0, irq1 + u1 / 32.0, u0 / 32.0, u1 / 32.0))
    print("  stack_free = %d" % stack_free)
    print("  trim_mode = %d" % trim_mode)
    print("  system_state_or = %d" % state_or)
    print("  faults_or = %d" % faults_or)
    print("  saves = %d" % saves)
    print("  peak_all = %d %d %d" % peak_all)
    if build_id in LOOP_IDS:
        print("    -> largest |current| per channel in counts as the trip measures it (raw - zero, the mean of the three off; the trip"
              " at 1400), every sample from the first second on")
    else:
        print("    -> largest |raw - zero| per channel since power-on")
    if version >= 3:
        ringed, updated = struct.unpack_from("<II", sb, 312)
        count = struct.unpack_from("<6I", sb, 320)
        pair = struct.unpack_from("<6I", sb, 344)
        rail_count, rail_pair = struct.unpack_from("<II", sb, 368)
        print("  peak_zero = %d %d %d" % struct.unpack_from("<3H", sb, 376))
        if build_id in LOOP_IDS:
            print("    -> the zero levels in use at the save")
            print("  peak-hold: NOT IN THIS BUILD (%d, the loop image; the hub's ruling of 2026-12-12 11:08): peak_ringed, peak_updated,"
                  " peak_count, peak_pair, peak_rail_pair and the two splits read 0 and count nothing" % build_id)
            print("  peak_rail_count = %d" % rail_count)
            print("    -> the rail latch's count: every sample with a phase channel at a rail, the drive on, since power-on")
            # contract 10.2 (the hub 13:46): in the loop image peak_count[0..2] are the shadow's three numbers, CYCLES
            # (MCLK, 32 MHz), never counts; before 557 they are the peak-hold's band counts (the branch below)
            if build_id in ACT_IDS:
                act_summary(count)
            else:
                print("  loop_pass_min = %s" % ("no pass yet" if count[0] == 0xFFFFFFFF else "%d cycles (%.2f us)" % (count[0], count[0] / 32.0)))
                print("  loop_pass_max = %d cycles (%.2f us)" % (count[1], count[1] / 32.0))
                print("  loop_cordic_wait_max = %d cycles (%.2f us)" % (count[2], count[2] / 32.0))
                print("    -> the loop's shadow pass in SysTick since power-on: its shortest (the flash's wait states) and its longest (with"
                      " the PWM handlers' preemption too)"
                      "; the CORDIC's longest wait in it (peak_count[0..2] in this build: cycles, not counts)")
        else:
            print("  peak_ringed = %d" % ringed)
            print("  peak_updated = %d" % updated)
            if ringed:
                print("    -> %d of %d samples that mattered are in the counters (2 per ms at most)" % (updated, ringed))
            print("  peak_count = %d %d %d %d %d %d" % count)
            print("  peak_pair = %d %d %d %d %d %d" % pair)
            print("    -> all three channels together, by band of |raw - zero| in counts: %s" % " / ".join(PEAK_BANDS))
            for lv, name in enumerate(["650", "800", "1200", "1400", "1600", "1800"]):
                if sum(count[lv:]):
                    print("    -> above %s counts: %d samples, %d times two in a row" % (name, sum(count[lv:]), sum(pair[lv:])))
            print("  peak_rail_count = %d" % rail_count)
            print("  peak_rail_pair = %d" % rail_pair)
            # from build 79 (M14): the band above 1200 up to 1400 counts split at 1300 (0 in older records)
            c_split, = struct.unpack_from("<H", sb, 310)
            p_split, = struct.unpack_from("<H", sb, 382)
            print("  peak_count_split = %d" % c_split)
            print("  peak_pair_split = %d" % p_split)
            if count[2] or c_split:
                print("    -> of the %d samples above 1200 up to 1400 counts: %d up to 1300, %s%d above 1300 (two in a row: %d up to 1300 or mixed, %s%d above 1300)"
                      % (count[2], count[2] - c_split, "at least " if c_split == 65535 else "", c_split,
                         pair[2] - p_split, "at least " if p_split == 65535 else "", p_split))
        # FOC shadow (foc_shadow.h): forced integrator value per cell, c16 = compare counts x 16
        # Format 0 (builds 47-66): 32-bit sums in c16, which WRAP unnoticed (a mean of 2000 c16 after
        # 18 minutes in one cell). Format 1 (from build 67): 40-bit sums, deviation sums in units of 16 c16,
        # a cell at its end stops and is named in shadow_full.
        sh_format, sh_full = struct.unpack_from("<BH", sb, 737)
        sh = struct.unpack_from("<" + "IIIIIHbb" * 12, sb, 384)
        v_mid = (volt_min + volt_max) / 2 * V_PER_STEP if volt_max else 50.0   # 10-bit reading -> volts (see V_PER_STEP)
        cellv = struct.unpack_from("<" + "iiI" * 12, sb, 148)
        if sh_format == 0xFF:   # M29 item 1 (reg-rel from build 269): the shadow's cells are not in this build
            if not any(struct.unpack_from("<IIB", sb, 696)):    # image 1: the tick is out too (DIAG_SHADOW_OUT)
                print("  shadow cells: not in this build, nor the shadow: the extension page's high-speed cells and duty times are 0 and mean nothing")
            else:
                print("  shadow cells: not in this build (shadow_format 0xFF; the extension page still has the high-speed cells)")
        for s in range(4 if sh_format != 0xFF else 0):
            for b in range(3):
                n, sd, sq, dd, dq, hits, hd, hq = sh[8 * (3 * s + b):8 * (3 * s + b) + 8]
                if sh_format == 0:
                    sd -= (sd & 0x80000000) << 1
                    sq -= (sq & 0x80000000) << 1
                    dev_unit = 1
                else:
                    sd += hd << 32
                    sq += hq << 32
                    dev_unit = 16
                print("  shadow[%d][%d] = %d %d %d %d %d %d" % (s, b, n, sd, sq, dd, dq, hits))
                if n:
                    f = 1680.0 * 16 / v_mid
                    print("    -> %s, %s: I_f mean %.2f / %.2f V (d / q), mean deviation %.2f / %.2f V, past the limit in %s%d of %d samples"
                          % (SPEED_BANDS[s], BATT_BANDS[b], sd / n / f, sq / n / f, dd * dev_unit / n / f, dq * dev_unit / n / f,
                             "at least " if hits == 65535 else "", hits, n))
                    # the terms the shadow does not carry, from the cell's mean currents (as cells.py of the analysis of
                    # 2026-12-04): Kp x mean Id (its d reference is 0), resistance (inside I_f up to format 1), dead time
                    c_id, c_iq, c_n = cellv[3 * (3 * s + b):3 * (3 * s + b) + 3]
                    if c_n:
                        i_d, i_q = c_id / c_n, c_iq / c_n
                        mag = math.hypot(i_d, i_q) or 1.0
                        kp = KP_D_C16_PER_COUNT * i_d / f
                        r_d, r_q = (R_V_PER_COUNT * i_d, R_V_PER_COUNT * i_q) if sh_format < 2 else (0.0, 0.0)
                        dt_d, dt_q = V_DEAD * i_d / mag, V_DEAD * i_q / mag
                        # the feed-forward the controller computed is FF_FACTOR of the true one: the rest is in I_f
                        w = 2 * math.pi * SHADOW_BAND_ERPS[s]
                        r_in = 1.0 if sh_format >= 2 else 0.0      # the resistance term is part of the feed-forward from format 2
                        ff_d = r_in * R_V_PER_COUNT * i_d - w * LQ * i_q / COUNTS_PER_AMP
                        ff_q = r_in * R_V_PER_COUNT * i_q + w * LD * i_d / COUNTS_PER_AMP + w * PSI
                        pv_d, pv_q = (1 - FF_FACTOR) * ff_d, (1 - FF_FACTOR) * ff_q
                        print("       known terms d: Kp x Id %.2f, R i %s, dead time %.2f, pack-voltage scale %.2f V -> left over %.2f V;  q: R i %s, dead time %.2f, pack-voltage scale %.2f V -> left over %.2f V"
                              % (kp, ("%.2f" % r_d) if sh_format < 2 else "in the shadow", dt_d, pv_d, sd / n / f - kp - r_d - dt_d - pv_d,
                                 ("%.2f" % r_q) if sh_format < 2 else "in the shadow", dt_q, pv_q, sq / n / f - r_q - dt_q - pv_q))
                    if sh_format == 0 and n > 65536:
                        print("    -> CAUTION: format 0, %d samples: a sum of this cell may have wrapped (possible from 65 537 samples; "
                              "certain when the mean it shows times the count is beyond +-2147483647 c16)" % n)
                    if sh_full & (1 << (3 * s + b)):
                        print("    -> this cell was at its end and took no more samples; its means are those of the %d it holds" % n)
        print("  shadow_format = %d" % sh_format)
        if 2 <= sh_format < 0xFF:
            print("    -> format 2: the cells as format 1; the shadow's feed-forward has the resistance term (2.7 mV per count), so I_f no longer contains R i")
        if build_id in RIDE_IDS + (513,) + LOOP_IDS:     # the rail latch (next-base D2): the field is its count
            print("  rail_samples = %s%d" % ("at least " if sh_full == 65535 else "", sh_full))
            print("    -> samples with a phase channel at a rail, the drive on, since power-on: every one (peak_rail_count: those the peak-hold looked at)")
        else:
            print("  shadow_full = 0x%03x" % sh_full)
        samples, skipped, enable = struct.unpack_from("<IIB", sb, 696)
        print("  shadow_samples = %d" % samples)
        print("  shadow_skipped = %d" % skipped)
        print("  shadow_enable = %d" % enable)
        wdt_gap, wdt_page = struct.unpack_from("<HH", sb, 740)
        print("  wdt_gap_max = %d" % wdt_gap)
        print("  wdt_gap_page_max = %d" % wdt_page)
        if wdt_gap or wdt_page:
            print("    -> longest gap between two watchdog services %.2f ms, longest with a flash page in it %.2f ms (pages of earlier"
                  % (wdt_gap / 32.768, wdt_page / 32.768))
            print("       saves of this power-on); the watchdog resets at 500 cycles = %.2f ms: margin %.2f ms"
                  % (500 / 32.768, (500 - max(wdt_gap, wdt_page)) / 32.768))
        failed = sb[736]
        print("  store_failed = 0x%x" % failed)
        if failed:
            print("    -> record place(s) %s could not be written (a flash page failed) and have not been written since"
                  % ", ".join(str(p) for p in range(4) if failed & (1 << p)))
        mp = struct.unpack_from("<5I", sb, 708)
        pinned_n, latches = struct.unpack_from("<IH", sb, 728)
        print("  mode_passes = %d %d %d %d %d" % mp)
        print("    -> lead-trim mode 0 present / 1 none / 2 corrected / 3 corridor / 4 manual: %s" % ", ".join("%.1f s" % (x * PASS_S) for x in mp))
        print("  trim_pinned = %d" % pinned_n)
        print("    -> pinned-duty rule in force %s" % t(pinned_n))
        print("  hall_latches = %d" % latches)
        print("    -> times the trim's hall latch was set (time latched: why[11] above)")
        # the time at the lower stop in three parts (from build 83, M14 item 2; 0 in older records)
        f_lo, p_lo, f_hi, p_hi = struct.unpack_from("<HHBB", sb, 760)
        frozen, pinned_stop = f_lo | (f_hi << 16), p_lo | (p_hi << 16)
        print("  stop_frozen = %d" % frozen)
        print("  stop_pinned = %d" % pinned_stop)
        if build_id >= 83 and stop_neg:
            rest = stop_neg - frozen - pinned_stop
            print("    -> of the %s at the lower stop: %s held there by the field-weakening freeze, %s at duty 244 or above without the freeze, %s neither"
                  % (t(stop_neg), t(frozen), t(pinned_stop), t(rest)))
        # phase-current trips (phase_trip.h; from build 79, 0 in older records)
        trips = sb[707]
        print("  trip_count = %d" % trips)
        for name, off in (("trip_first", 744), ("trip_last", 752)):
            w0, w1 = struct.unpack_from("<II", sb, off)
            print("  %s = 0x%08x 0x%08x" % (name, w0, w1))
            if trips and (w0 or w1):
                dev = [(w1 >> sh) & 0x3FF for sh in (0, 10, 20)]
                dev = [4 * (d - 1024 if d & 0x200 else d) for d in dev]
                print("    -> %s phase-current trip: %d erps, duty %d of 255, battery reading %d steps, raw - zero %d / %d / %d counts (steps of 4)%s%s%s"
                      % ("first" if off == 744 else "last", w0 & 0x3FF, (w0 >> 10) & 0xFF, (w0 >> 18) & 0xFF, dev[0], dev[1], dev[2],
                         ", a channel at a rail in both cycles" if w1 & (1 << 30) else "",
                         ", LATCHED the fault (E07)" if w1 & (1 << 31) else "",
                         # bit 26 (phase_trip.h): the release class, from builds 175 ... 181 (M19b); not classed before
                         ("; RELEASE CLASS" if w0 & (1 << 26) else "; not of the release class") if build_id >= 175 else ""))
        if trips:
            print("    -> %s%d phase-current trip(s) in this power-on: PWM cut, 0.5 s without re-enabling (faults_or bit 2);"
                  " latched only on the third within 60 s or at a rail (faults_or bit 0)" % ("at least " if trips == 255 else "", trips))
        print("    -> volts above use a pack voltage of %.1f V (middle of the record's lowest and highest reading at %.4f V per step, the BMS-checked" % (v_mid, V_PER_STEP))
        print("       value; 0.0875 up to build 90's decoder). The shadow's own feed-forward is computed on the controller with %.3f V per step, %.1f %% above that:"
              % (V_PER_STEP_FIRMWARE, (V_PER_STEP_FIRMWARE / V_PER_STEP - 1) * 100))
        print("       every feed-forward term it subtracted is %.4f of the true one, the missing %.2f %% is inside I_f. \"pack-voltage scale\" above is that part,"
              % (FF_FACTOR, (1 - FF_FACTOR) * 100))
        print("       computed with the middle speed of the band (%s erps; the last one a guess) - about +0.2 V in q at 100 erps, +0.6 V at 300 erps"
              % " / ".join("%.0f" % x for x in SHADOW_BAND_ERPS))
        print("       limit hits and the deviation sums: a sample counts when the shadow's output would be past the table's largest vector - at pinned")
        print("       duty the daily vector is 0.8 % below it, so they measure PINNED DUTY, not misfit")
    else:
        pk = sb[312:480]
        # diag_peak_t of builds 31-46: ringed 24, updated 28, peak 32, zero 38, count 44, pair 92, rail_count 140, rail_pair 152
        ringed, updated = struct.unpack_from("<II", pk, 24)
        print("  peak_table.peak = %d %d %d" % struct.unpack_from("<3H", pk, 32))
        print("  peak_table.zero = %d %d %d" % struct.unpack_from("<3H", pk, 38))
        print("  peak_table.ringed = %d" % ringed)
        print("  peak_table.updated = %d" % updated)
        count = struct.unpack_from("<12I", pk, 44)
        pair = struct.unpack_from("<12I", pk, 92)
        for c in range(3):
            print("  peak_table.count[%d] = %d %d %d %d" % ((c,) + count[4 * c:4 * c + 4]))
            print("  peak_table.pair[%d] = %d %d %d %d" % ((c,) + pair[4 * c:4 * c + 4]))
        print("    -> per channel: bookkeeping, then samples above 650 up to 800 / above 800 up to 1200 / above 1200 counts")
        print("  peak_table.rail_count = %d %d %d" % struct.unpack_from("<3I", pk, 140))
        print("  peak_table.rail_pair = %d %d %d" % struct.unpack_from("<3I", pk, 152))
    return valid


TQREC_AREA_MAGIC = 0x41525154     # M48: "TQRA", tq_rec.h TQREC_AREA_MAGIC (the area page at 0x1000C400, region offset 0x400)
TQREC_AREA_OFF = 0x400            # M48: tq_rec.h TQREC_AREA_BASE - 0x1000C000 (465's code pages before it)
CAPTURE_RETIRED_BUILDS = (321, 325, 329, 333, 337, 341, 345, 349, 353, 357, 361, 365, 369, 373, 377, 381, 385, 389, 397, 401, 405, 409, 413, 433, 437, 461, 469, 465, 473, 477, 481, 485)    # M33 and the gen commit: reg-rel without captures (motor diag.h DIAG_CAPTURE_RETIRED)


def l2_park(h, rec, sin_table, shift_angle=None):
    """(d, q) of one record in the daily frame, 15-bit (raw x 8), as recompute() does; the angle may be taken from
    another record (the pairing check)"""
    r1, r2, r3, _hall, _en, angle = rec
    if shift_angle is not None:
        angle = shift_angle
    iu, iv, iw = (r1 - h["bias_u"]) << 3, (r2 - h["bias_v"]) << 3, (r3 - h["bias_w"]) << 3
    al = s16((((iu << 1) - (iv + iw)) * 5461) >> 14)
    be = s16(((iv - iw) * 9459) >> 14)
    theta = (angle + (h["cordic_offset"] << 8)) & 0xFFFF
    idx = theta >> 8
    sn, cs = sin_table[idx], sin_table[(idx + 64) & 255]
    return s16(mult_q15(al, cs) + mult_q15(be, sn)), s16(mult_q15(be, cs) - mult_q15(al, sn))


L2_TRIM_COS_DELTA_Q15 = 27482            # lead_trim.h LEAD_TRIM_COS_DELTA_Q15 (cos 33 deg x 32768)
L2_TRIM_SIN_DELTA_Q15 = 17847            # LEAD_TRIM_SIN_DELTA_Q15
L2_TRIM_EPS_MUL, L2_TRIM_EPS_SHIFT = 661, 13
L2_TRIM_VEL_PER_ERPS = 67
L2_WIN_STARTS = (-96, -95, -94)          # the trigger pass's mean: the 64 cycles from the previous pass (95.24 apart)


def l2_trim_frame(id_sum, iq_sum, erps):
    """the firmware's pass mean from a 64-cycle sum: systick.c (>> 6), then lead_trim_prepare's turn by delta and eps
    (the same integer steps; the speed from the header's erps)"""
    d0, q0 = id_sum >> 6, iq_sum >> 6
    d1 = ((d0 * L2_TRIM_COS_DELTA_Q15) >> 15) + ((q0 * L2_TRIM_SIN_DELTA_Q15) >> 15)
    q1 = ((q0 * L2_TRIM_COS_DELTA_Q15) >> 15) - ((d0 * L2_TRIM_SIN_DELTA_Q15) >> 15)
    eps = (erps * L2_TRIM_VEL_PER_ERPS * L2_TRIM_EPS_MUL) >> L2_TRIM_EPS_SHIFT
    clamp = lambda v: max(-32767, min(32767, v))
    return clamp(d1 + ((q1 * eps) >> 15)), clamp(q1 - ((d1 * eps) >> 15))


def l2_pairing(h, e, recs, sin_table, shifts=(-2, -1, 0, 1, 2)):
    """{shift: (distance to the header's means, window start, Id, Iq)}: each record's currents parked with the angle
    of record k + shift, summed over 64 records from each start in L2_WIN_STARTS, the best start kept"""
    res = {}
    for sh_k in shifts:
        best = None
        for ws in L2_WIN_STARTS:
            sd = sq = 0
            for kk in range(ws, ws + 64):
                k = L2_PRE + kk
                j = k + sh_k
                d, q = l2_park(h, recs[k], sin_table, recs[j][5] if 0 <= j < L2_RING_N else None)
                sd += d; sq += q
            d, q = l2_trim_frame(sd, sq, e["erps"])
            err = math.hypot(q - e["iq_mean"], d - e["id_mean"])
            if best is None or err < best[0]:
                best = (err, ws, d, q)
        res[sh_k] = best
    return res


def decode_l2_slot(sb, h, s, valid, out, sin_table):
    """M42: an L2 slot. Returns (valid, 0)."""
    e = dict(zip(L2_EVT_FIELDS, struct.unpack_from(L2_EVT_FMT, sb, 200)))
    t = struct.unpack_from(L2_TAIL_FMT, sb, 232)
    cnt_duty, cnt_target, missed = t[0:3]
    kept_rej = t[3]
    reserved = t[4:10]
    print("  L2 EVENT (form 0x%04X): build %d  trigger %d (%s)  records %d (%d up to the trigger pass, %d after)"
          % (t[10], h["build_id"], h["trigger"], TRIGGERS.get(h["trigger"], "?"), h["samples"], L2_PRE, L2_RING_N - L2_PRE))
    print("  score %d counts (the pass mean Iq minus the last pass's, /8)  erps %d  duty step %d  battery target %d"
          % (e["score"], e["erps"], e["duty"], e["target"]))
    print("  pass means (15-bit): Iq %d (%.1f counts)  last pass Iq %d (%.1f)  Id %d (%.1f)  the law's level %d"
          % (e["iq_mean"], e["iq_mean"] / 8, e["iq_prev"], e["iq_prev"] / 8, e["id_mean"], e["id_mean"] / 8, e["level"]))
    print("  pass %d (%.2f s after the power-on)  ms %d  power-on %d  floor %d (low byte)  over the floor before it %d  ring %d"
          " frz_idx %d" % (e["pass"], e["pass"] * PASS_S, e["ms"], e["poweron"], e["floor_lo"], e["over_floor"], e["ring"],
                          e["frz_idx"]))
    print("  counts: duty clause failed %d  target rose (kept) %d  missed (pending / Save / 25 ms) %d"
          % (cnt_duty, cnt_target, missed))
    print("  kept record rejected at a start (since the power-on): %d%s" % (kept_rej, "" if not kept_rej else
          "  LOOK: a start found the marker with a selector out of range and re-initialised the record"))
    print("  hall cure counters: not in this image (the hub's split, 2026-12-09: builds 425 / 429 save them in the trip"
          " page)" + ("" if not any(reserved) else "  WRONG: bytes 240-251 not 0: %s" % list(reserved)))
    print("  ADC bias Iu/Iv/Iw %d %d %d  cordic_offset %d  hall reference angle %d  pack %.2f V  hall errors %d"
          % (h["bias_u"], h["bias_v"], h["bias_w"], h["cordic_offset"], h["hall_reference_angle"],
             h["battery_voltage_x1000"] / 1000, h["hall_error_counter"]))
    if e["frz_idx"] >= L2_RING_N:
        print("  WRONG: frz_idx %d out of the ring" % e["frz_idx"])
        return False, 0
    data = sb[PAGE:PAGE + L2_RING_PAGES * PAGE]
    raw = [struct.unpack_from("<4H", data, 8 * k) for k in range(L2_RING_N)]
    chron = [raw[(e["frz_idx"] + k) % L2_RING_N] for k in range(L2_RING_N)]
    recs = [(w0 & 0xFFF, w1 & 0xFFF, w2 & 0xFFF, (w0 >> 12) & 7, (w1 >> 12) & 1, w3) for (w0, w1, w2, w3) in chron]
    duties = [((w0 >> 8) & 0x80) | ((w1 >> 9) & 0x70) | (w2 >> 12) for (w0, w1, w2, w3) in chron]
    print("  ring: chronological from frz_idx, numbered -%d ... +%d: record -1 is the last one before the trigger pass"
          % (L2_PRE, L2_RING_N - L2_PRE - 1))
    # the pairing (critic round 8): the header's means are the trigger pass's lead_trim_obs.id_corr / iq_corr - the 64
    # ISR1 cycles after the PREVIOUS pass (systick.c: i32_id_sum >> 6), parked in the daily frame (ISR1: the record's
    # angle + cordic_offset), then turned by delta (33 deg) and the speed term eps (lead_trim_prepare). Passes are
    # 95.24 cycles apart, so the window is records -95 ... -32, give or take one at each end (where the two passes fell
    # in their PWM periods): starts -96 / -95 / -94 are tried and the best of the three kept for each shift. The
    # speed term uses the header's erps x LEAD_TRIM_VEL_PER_ERPS (the firmware: pll_velocity_used; a small difference)
    if sin_table is not None:
        res = l2_pairing(h, e, recs, sin_table)
        print("  pairing (the ring's 64-cycle mean in the trim's frame - turned 33 deg and by the speed term - over the"
              " window after the previous pass, records -96 ... -31 tried, against the header's means):")
        for sh_k in sorted(res):
            err, ws, d, q = res[sh_k]
            print("    angle from record %+d: Iq %7d  Id %7d   (header: Iq %d  Id %d)  distance %7.1f  window %d ... %d%s"
                  % (sh_k, q, d, e["iq_mean"], e["id_mean"], err, ws, ws + 63, "   <- its own angle" if sh_k == 0 else ""))
        best = min(res, key=lambda k: res[k][0])
        print("    nearest to the header's means: angle from record %+d%s" % (best, "" if best == 0 else
              "  - NOT the record's own angle: the pairing is off by %d cycle(s)" % best))
    if out:
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, "slot%d_l2_ring.csv" % s)
        with open(path, "w") as f:
            f.write("k,t_ms,raw_u,raw_v,raw_w,hall,drive_enabled,angle_q8_8,duty_step,iu_counts,iv_counts,iw_counts\n")
            for k, ((r1, r2, r3, hall, en, angle), du) in enumerate(zip(recs, duties)):
                kk = k - L2_PRE
                f.write("%d,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n" % (kk, kk * 1000 / PWM_HZ, r1, r2, r3, hall, en, angle, du,
                                                                 r1 - h["bias_u"], r2 - h["bias_v"], r3 - h["bias_w"]))
        print("  ring -> %s" % path)
    hb = sb[PAGE * (1 + L2_RING_PAGES):PAGE * (1 + L2_DATA_PAGES)]
    hist = struct.unpack_from("<192H", hb, 0)
    pad = hb[384:512]
    tot = sum(hist)
    print("  rate histogram (|the pass-to-pass Iq change| in counts; %d passes):" % tot)
    print("    %-26s " % "bin from" + " ".join("%5d" % b for b in L2_BIN_LO))
    for a_ in range(4):
        for c_ in range(3):
            row = hist[(a_ * 3 + c_) * 16:(a_ * 3 + c_ + 1) * 16]
            print("    %-12s %-13s " % (L2_SPEED[a_], L2_CURR[c_]) + " ".join("%5d" % v for v in row))
    if any(pad):
        print("  WRONG: the histogram page's last 128 bytes are not zero")
        valid = False
    if out:
        path = os.path.join(out, "slot%d_l2_hist.csv" % s)
        with open(path, "w") as f:
            f.write("speed_band,current_band,bin_from,count\n")
            for a_ in range(4):
                for c_ in range(3):
                    for b_ in range(16):
                        f.write("%s,%s,%d,%d\n" % (L2_SPEED[a_], L2_CURR[c_], L2_BIN_LO[b_], hist[(a_ * 3 + c_) * 16 + b_]))
        print("  histogram -> %s" % path)
    return valid, 0


def region_base(region):
    """(flash address of the region's first byte, the newest build that left something valid in the dump or None).
    Decided by that build's number; a dump with nothing valid in it is taken as the present layout."""
    builds = []
    for s in (0, 1):
        sb = slot_bytes(region, s)
        if len(sb) == SLOT_PAGES * PAGE:
            h, _ = parse_header(sb)
            if slot_valid(sb, h, s)[0]:
                builds.append(h["build_id"])
    area = region[SUM_OFFSET:SUM_END]
    for version, lay in SUM_LAYOUT.items():
        for pl in range(lay["places"]):
            sb = area[pl * lay["size"]:(pl + 1) * lay["size"]]
            valid, ver, _, _ = summary_id(sb)
            if valid and ver == version:
                builds.append(struct.unpack_from("<H", sb, 6)[0])
    newest = max(builds, default=None)
    return (REGION_BASE_OLD if (newest is not None and newest < REGION_MOVED_BUILD) else REGION_BASE_NEW), newest


def decode_slot(region, s, out, sin_table, flash_base=REGION_BASE_NEW, newest_build=None):
    base = s * SLOT_PAGES * PAGE
    sb = slot_bytes(region, s)
    print("=" * 72)
    print("slot %d (flash 0x%08X)" % (s, flash_base + base))
    if len(sb) < SLOT_PAGES * PAGE:
        print("  short dump: %d bytes" % len(sb))
        return False, 0
    h, pages = parse_header(sb)
    valid, stored_crc, crc = slot_valid(sb, h, s)
    l2_wrong = ""
    if h["magic"] == MAGIC and is_l2_slot(sb) and (h["trigger"] != L2_TRIG or h["samples"] != L2_RING_N
                                                   or h.get("trig_aux") != L2_PRE):
        # the hub (2026-12-09): printed BEFORE the valid line, and the slot is not valid, so a reader cannot miss it
        print("  WRONG: an L2 slot has trigger %d, %d records, %d before the trigger; this one has trigger %d, %d records,"
              " %s before" % (L2_TRIG, L2_RING_N, L2_PRE, h["trigger"], h["samples"], h.get("trig_aux", "no field")))
        valid = False
        l2_wrong = "  - the L2 header is WRONG (above)"
    print("  valid: %s (magic %08X, version %d, slot field %d, CRC stored %04X computed %04X)%s"
          % ("YES" if valid else "NO", h["magic"], h["version"], h["slot"], stored_crc, crc, l2_wrong))
    if h["magic"] != MAGIC:
        print("  no capture header in this slot")
        if s == 0 and len(region) >= TQREC_AREA_OFF + 4 and struct.unpack_from("<I", region, TQREC_AREA_OFF)[0] == TQREC_AREA_MAGIC:
            # M48 (builds 465 / 473 / 485): slot 0's first 4 pages are the recorder's code, its area follows
            print("  builds 465 / 473 / 485 (not 509 / 525: its area is at 0x1000C900, rec_decode.py): 0x1000C000 ... 0x1000C3FF its code pages, the torque recorder's area page at 0x1000C400:"
                  " read it with tqrec_decode.py (the dump's region file)")
        return None
    if is_l2_slot(sb):
        return decode_l2_slot(sb, h, s, valid, out, sin_table)
    dur = h["samples"] * h["decimation"] / PWM_HZ
    print("  build %d  trigger %d (%s)  decimation %d  samples %d (%.1f ms)  result generation %d"
          % (h["build_id"], h["trigger"], TRIGGERS.get(h["trigger"], "?"), h["decimation"],
             h["samples"], dur * 1000, h["result_gen"]))
    if newest_build is not None and h["build_id"] != newest_build:     # M33: reg-rel from build 321 writes no capture
        print("  STALE: saved by build %d, not by the newest build in this dump (%d)%s" % (h["build_id"], newest_build,
              " - that build has no captures (reg-rel from 321)" if newest_build in CAPTURE_RETIRED_BUILDS else ""))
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
    v2 = h["version"] >= 2
    if v2:
        duties = list(record_duties(sb))[:h["samples"]]
        print("  v2: pack %.2f V  battery %.2f A (ADC10 %d)  lead trim %.2f deg, all at the end of the window"
              % (h["battery_voltage_end_x1000"] / 1000, h["adc_battery_current_end"] * 0.16,
                 h["adc_battery_current_end"], s16(h["lead_corr_end_q8_8"]) * 360 / 65536))
        print("  v2: lead at records 0, 64 ... 960 (deg): "
              + " ".join("%.2f" % (s16(v) * 360 / 65536) for v in h["lead_q8_8"]))
        if h["trigger"] == 4:
            print("  v2: release trigger: the duty began to fall at record %d (%.1f ms into the window); "
                  "header 'start' values were taken then" % (h["trig_aux"], h["trig_aux"] * h["decimation"] * 1000 / PWM_HZ))
        elif h["trigger"] == 2 and h["trig_aux"]:
            print("  v2: delayed start: record 0 is %d ms after the motor start" % h["trig_aux"])
        if duties:
            print("  v2: duty step per record (/256): first %d  last %d  min %d  max %d"
                  % (duties[0], duties[-1], min(duties), max(duties)))
    if out:
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, "slot%d_samples.csv" % s)
        with open(path, "w") as f:
            f.write("k,t_ms,raw_u,raw_v,raw_w,hall,drive_enabled,angle_q8_8,theta_q8_8,"
                    "iu_counts,iv_counts,iw_counts%s\n" % (",duty_step" if v2 else ""))
            for k, (r1, r2, r3, hall, en, angle) in enumerate(recs[:h["samples"]]):
                f.write("%d,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d%s\n" % (
                    k, k * h["decimation"] * 1000 / PWM_HZ, r1, r2, r3, hall, en, angle,
                    (angle + (h["cordic_offset"] << 8)) & 0xFFFF,
                    r1 - h["bias_u"], r2 - h["bias_v"], r3 - h["bias_w"],
                    (",%d" % duties[k]) if v2 else ""))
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
                elif st[v] == PAGE_NA:
                    # a stand image from build 119 on has no on-board analysis (diag.h, DIAG_STAND_LEAN)
                    mark = "  not computed on board; from the samples: %d" % re[v]
                elif st[v] != re[v]:
                    mark = "  MISMATCH %d" % re[v]
                    mismatch += 1
            shown = st9 if (p == 0 and v == 9) else pages[p][v]
            print("    P%d.%d %-22s %7d%s" % (p, v, PAGE_NAMES[p][v], shown, mark))
    return valid, mismatch


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dump")
    ap.add_argument("--low", help="M19g: a dump of the four pages 0x1000BC00 ... 0x1000BFFF (1024 bytes)")
    ap.add_argument("--out", help="directory for the CSV files")
    ap.add_argument("--check", action="store_true",
                    help="exit 1 unless every slot is valid and every recomputed page matches")
    ap.add_argument("--build", type=int, help="M28: the build of a trip page read from RAM (no checksum, no form byte yet)")
    ap.add_argument("--motor-c", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "motor.c"))
    a = ap.parse_args()
    global BUILD
    BUILD = a.build
    region = open(a.dump, "rb").read()
    low = open(a.low, "rb").read() if a.low else None
    if len(region) == TRIP_BYTES:       # the trip log read from RAM (M19g)
        decode_trip(region, "trip log (trip_log.h), read from RAM", ram=True)
        print("=" * 72)
        return 0
    if len(region) == 1024:             # the four pages below the region alone (M19g)
        decode_low(region)
        print("=" * 72)
        return 0
    if len(region) == 256 and struct.unpack_from("<I", region, 0)[0] == TRIP_MAGIC:
        v = decode_trip(region, "trip page (trip_log.h)")
        print("=" * 72)
        return 0 if (v or not a.check) else 1
    if len(region) == 256:              # an extension page alone (a RAM read of diag_ext has no magic number), or a regulator page
        r_magic, r_type, r_build = struct.unpack_from("<I", region, 0)[0], *struct.unpack_from("<HH", region, 12)
        if r_magic == REGP_MAGIC:
            v = decode_regp(region, "regulator page (foc_page.h)")
        elif r_magic == 0 and r_type == 1 and is_reg_build(r_build):
            # diag_regp read from RAM before the first save of a power-on: type and build are there, the magic number is not
            v = decode_regp(region, "regulator page (foc_page.h), read from RAM of build %d" % r_build, ram=True)
        else:
            v = decode_ext(region, "extension page: high-speed cells")
        print("=" * 72)
        return 0 if (v or not a.check) else 1
    if len(region) in (512, 768):       # a ride summary alone (512: builds 31-46, 768: later)
        v = decode_summary(region)
        print("=" * 72)
        if a.check:
            print("check: %s" % ("OK" if v else "FAILED"))
            return 0 if v else 1
        return 0
    print("%s: %d bytes (expected %d = 0x4200, or %d = 0x5000 with the ride summary places)"
          % (a.dump, len(region), SUM_OFFSET, SUM_END))
    flash_base, newest_build = region_base(region)
    if newest_build is None:
        print("nothing valid in this dump: flash addresses are shown for the layout of builds %d and later (region from 0x%08X)"
              % (REGION_MOVED_BUILD, flash_base))
    else:
        print("newest build in this dump: %d -> %s layout, the region starts at flash 0x%08X"
              % (newest_build, "old" if flash_base == REGION_BASE_OLD else "present", flash_base))
    sin_table = load_sin_table(a.motor_c)
    bad = 0
    for s in (0, 1):
        r = decode_slot(region, s, a.out, sin_table, flash_base, newest_build)
        if r is None:       # never saved / no header: not an error, a slot may be unused
            continue
        valid, mismatch = r
        bad += (not valid) + mismatch
    # ride summary places: records of every known version at their own place size, newest first
    area = region[SUM_OFFSET:SUM_END]
    places = []
    for version, lay in SUM_LAYOUT.items():
        for pl in range(lay["places"]):
            off = pl * lay["size"]
            sb = area[off:off + lay["size"]]
            valid, ver, session, gen = summary_id(sb)
            if valid is not None and ver == version:
                places.append((pl, sb, valid, ver, session, gen, flash_base + SUM_OFFSET + off))
    if area:
        records = [x for x in places if x[2]]
        newest_session = max([x[4] for x in records if x[3] == max(y[3] for y in records)], default=0)
        newest_version = max([x[3] for x in records], default=0)
        print("=" * 72)
        print("ride summary places in this dump: %d, valid records: %d" % (len(area) // SUM_LAYOUT[newest_version or 3]["size"], len(records)))
        order = sorted(records, key=lambda x: (-x[3], -x[5]))
        seen = set()
        for pl, sb, valid, version, session, gen, addr in order:
            passes_on = struct.unpack_from("<I", sb, 16)[0]
            mark = ""
            if version >= 2:
                mark = "newest of its session" if (version, session) not in seen else "superseded by a later save"
                if session == newest_session and version == newest_version:
                    mark += " - LATEST POWER-ON THAT SAVED"
                seen.add((version, session))
            # the display's "record" figure (the type-5 reply's byte 3 from build 329 on: ((n - 1) mod 255) + 1; 321 / 325 send 0)
            print("  place %d (0x%08X): version %d, session %d, save number %d (display byte %d), drive on %.1f s  %s"
                  % (pl, addr, version, session, gen, (gen - 1) % 255 + 1, passes_on * PASS_S, mark))
        for pl, sb, valid, version, session, gen, addr in order:
            decode_summary(sb, "ride summary, place %d (flash 0x%08X)" % (pl, addr))
        # extension pages (from build 91): the high-speed cells, each with the record it was saved with
        ext_sessions = set()
        regp_sessions = set()
        build_of = lambda x: struct.unpack_from("<H", x[1], 6)[0]
        # the layout of the two extension places is the newest record's build's: a reg image (build 149 and later, numbers
        # 4 k + 1) keeps its extension page in place 0 and the regulator's page (foc_page.h) in place 1
        latest = max(records, key=lambda x: (x[3], x[5]), default=None)
        reg_layout = latest is not None and latest[3] >= 3 and is_reg_build(build_of(latest))
        if reg_layout:
            print("=" * 72)
            if build_of(latest) in REGP_SAVE_OUT_IDS:
                print("the newest record is of build %d, a REG image with NO REGULATOR PAGE IN THIS BUILD: extension place 0 = its extension"
                      " page; place 1 and the regulator places below the region keep what an earlier build left" % build_of(latest))
            else:
                print("the newest record is of build %d, a REG image: extension place 0 = its extension page, place 1 = the regulator's page" % build_of(latest))
            if build_of(latest) >= TRIP_FIRST_BUILD:
                print("    (from build %d also two more regulator places and the trip pages below the region: %s)"
                      % (TRIP_FIRST_BUILD, "read with --low, below" if low is not None else "NOT IN THIS READ - give them with --low"))
        for xp in (0, 1):
            xb = region[EXT_OFFSET + 256 * xp:EXT_OFFSET + 256 * xp + 256]
            if len(xb) < 256 or xb == bytes(256) or xb == b"\xff" * 256:
                continue                # blank: never written
            x_magic = struct.unpack_from("<I", xb, 0)[0]
            x_crc_ok = crc16(xb[:254]) == struct.unpack_from("<H", xb, 254)[0]
            if x_magic == REGP_MAGIC:
                x_addr = flash_base + EXT_OFFSET + 256 * xp
                if not x_crc_ok:
                    print("=" * 72)
                    print("regulator page in extension place %d (flash 0x%08X): NOT VALID - its checksum fails" % (xp, x_addr))
                    print("    -> power was lost during this page's one page operation. Only this page is lost: the ride record and the extension")
                    print("       page of that save were complete before it was touched.")
                    continue
                x_session, x_gen = struct.unpack_from("<II", xb, 4)
                mate = [x for x in records if x[3] >= 3 and x[4] == x_session]
                if not regp_not_of(mate):
                    regp_sessions.add(x_session)
                note = "NO RECORD OF ITS SESSION IN THIS DUMP"
                newest_gen = None
                if mate:
                    newest_gen = max(x[5] for x in mate)
                    note = "saved with record number %d%s" % (x_gen, "" if any(x[5] == x_gen for x in mate) else " (that record is no longer in the dump)")
                    if x_gen < newest_gen:
                        note += " - OLDER THAN THE SESSION'S NEWEST RECORD (number %d)" % newest_gen
                decode_regp(xb, "regulator page in extension place %d (flash 0x%08X): session %d, %s%s%s"
                            % (xp, x_addr, x_session, note, "" if xp == 1 else " - IN PLACE 0, where no build writes it", regp_not_of(mate)), newest_gen)
                continue
            x_ok = x_magic == EXT_MAGIC and x_crc_ok
            if x_ok and reg_layout and xp == 1:
                # an extension page where a reg image keeps the regulator's page: a page of another type, not a broken one
                x_session, x_gen = struct.unpack_from("<II", xb, 4)
                print("=" * 72)
                print("extension place 1 (flash 0x%08X): an EXTENSION PAGE of session %d (record number %d) - NOT THIS BUILD'S: left by an"
                      % (flash_base + EXT_OFFSET + 256, x_session, x_gen))
                print("    earlier build (or image without the regulator). A reg image writes the regulator's page here and erases an")
                print("    extension page in this place before its first save; this dump was taken before that, or the save had no regulator page.")
                ext_sessions.add(x_session)
                decode_ext(xb, "  the old extension page in place 1: high-speed cells of session %d" % x_session, None)
                continue
            if not x_ok:
                # the rule of diag_store.h (hub ruling 2026-12-04): the page is rewritten in place
                print("=" * 72)
                print("extension page %d (flash 0x%08X): NOT VALID - neither blank nor a page that checks (extension page or regulator page)" % (xp, flash_base + EXT_OFFSET + 256 * xp))
                print("    -> power was lost during this page's one page operation (about 7 ms per save). The high-speed cells of the session")
                print("       that was being saved are lost - ONLY those: its ride record was complete and read back before this page was touched.")
                continue
            x_session, x_gen = struct.unpack_from("<II", xb, 4)
            ext_sessions.add(x_session)
            mate = [x for x in records if x[3] >= 3 and x[4] == x_session]
            v_pack, note = None, "NO RECORD OF ITS SESSION IN THIS DUMP"
            if mate:
                best = max(mate, key=lambda x: x[5])
                vmin, vmax = struct.unpack_from("<HH", best[1], 48)
                v_pack = (vmin + vmax) / 2 * V_PER_STEP if vmax else None
                note = "saved with record number %d%s" % (x_gen, "" if any(x[5] == x_gen for x in mate)
                                                         else " (that record is no longer in the dump; pack voltage from number %d)" % best[5])
            decode_ext(xb, "extension page %d (flash 0x%08X): high-speed cells of session %d, %s" % (xp, flash_base + EXT_OFFSET + 256 * xp, x_session, note), v_pack)
        # M19g: the four pages below the region
        trip_sessions = set()
        if low is not None:
            t_s, r_s = decode_low(low, records)
            trip_sessions |= t_s
            regp_sessions |= r_s
            for x in sorted((x for x in records if x[3] >= 3 and build_of(x) >= TRIP_FIRST_BUILD and is_reg_build(build_of(x))
                             and x[4] not in trip_sessions), key=lambda x: (x[4], x[5])):
                if any(y[4] == x[4] and y[5] > x[5] for y in records):
                    continue
                if x[1][707] == 0:
                    continue            # its record counts no phase-current trip: no page is written, nothing to say
                print("=" * 72)
                print("session %d (build %d): no trip page for it - normal when the power-on had no phase-current trip (the record's"
                      % (x[4], build_of(x)))
                print("    trip_count says: a page is written only with trips), or when two later power-ons with trips have saved since. With")
                print("    trips and no later ones: the bike moved or power was lost during its two flash operations (only this page is lost).")
        # valid records of builds that write the page, without a valid page of their session
        if len(region) >= EXT_OFFSET + 512:
            latest_session = latest[4] if latest is not None else None
            reg_sessions = set(x[4] for x in records if x[3] >= 3 and is_reg_build(build_of(x)))
            for x_session in sorted(set(x[4] for x in records if x[3] >= 3 and struct.unpack_from("<H", x[1], 6)[0] >= 91) - ext_sessions):
                print("=" * 72)
                if x_session in reg_sessions and x_session != latest_session:
                    # a reg image keeps one extension page: an older power-on's has been replaced, which is the rule, not a loss
                    print("session %d (a reg image): its extension page has been replaced by a later power-on's (a reg image keeps one)." % x_session)
                    continue
                print("session %d: its ride record is valid, but there is NO VALID EXTENSION PAGE for it (no high-speed cells)." % x_session)
                print("    -> one of: power lost during the page's one page operation (the page is rewritten in place; only this session's cells")
                print("       are lost); the bike moved before the page was written; or two later power-ons have saved since (two pages are kept;")
                print("       a reg image keeps one: there the next power-on's first save replaces it).")
            for x in sorted((x for x in records if x[3] >= 3 and is_reg_build(build_of(x)) and x[4] not in regp_sessions), key=lambda x: (x[4], x[5])):
                if any(y[4] == x[4] and y[5] > x[5] for y in records):
                    continue            # one line per session: its newest record
                print("=" * 72)
                if build_of(x) in REGP_SAVE_OUT_IDS:
                    print("session %d (build %d): no regulator page in this build (A3's other half: it saves none)." % (x[4], build_of(x)))
                    continue
                if x[4] != latest_session:
                    keeps = "three, from build %d" % TRIP_FIRST_BUILD if build_of(x) >= TRIP_FIRST_BUILD else "one up to build 189"
                    print("session %d (a reg image, build %d): its regulator page has been replaced by a later power-on's (a reg image keeps %s)%s."
                          % (x[4], build_of(x), keeps, "" if low is not None or build_of(x) < TRIP_FIRST_BUILD else "; or it is below the region, not in this read (--low)"))
                    continue
                print("session %d: its ride record is of build %d (a reg image), but there is NO VALID REGULATOR PAGE for it." % (x[4], build_of(x)))
                print("    -> one of: power lost during the page's one page operation; the bike moved before the page was written; or a later")
                print("       power-on has saved since (a reg image keeps one regulator page).")
        for pl, sb, valid, version, session, gen, addr in places:
            if valid is False:
                decode_summary(sb, "ride summary, place %d (flash 0x%08X) - NOT VALID (a save that was interrupted leaves this)" % (pl, addr))
    print("=" * 72)
    if a.check:
        print("check: %s" % ("OK" if bad == 0 else "FAILED (%d)" % bad))
        return 1 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
