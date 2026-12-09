#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_decode.py - M48: the torque recorder's area (build 465) read out of a flash dump (ebike-docs
specs/display-motor-contract.md, "DIAG type 5: the torque recorder"; research/foc/m48-torque-recorder-note-2026-12-09.md
sections 1, 3 and 7; the motor's tq_rec.h has the formats).

    python3 -I tqrec_decode.py DUMP [--out DIR]          the summary line of each block, and with --out one CSV a block
    python3 -I tqrec_decode.py --verify DUMP            the read-out's check (the probe tool's erase step needs it)

DUMP: the area alone (the flash from AREA_BASE to 0x100101FF: 62 pages from 0x1000C400, 0x3E00 B; what hubmon2's
`tqrec dump` writes), or the pitstop's whole region (exactly 0x5000 B from 0x1000C000 to 0x10010FFF: its first 4 pages
are 465's code pages, 0x1000C000 ... 0x1000C3FF, skipped).

The area: page 0 the area page (magic "TQRA", epoch, build id, form, crc16 at 254), blocks from page 1, each a 32 B
header and its data, padded to whole pages. The blocks are walked as the motor walks them at boot: from page 1, each of
the area's epoch and the next in sequence; the first page that is not such a header ends the walk (an older epoch's
blocks, erased pages, a block torn before its header).

--verify (note section 7): the area page's magic, crc and epoch; then every block of that epoch: the magic, its kind,
its sequence, its length within the area, its crc. It prints "verify: OK epoch E blocks N pages P" and exits 0 only when
every check holds; else "verify: FAILED ..." and exit 1 (an erased area page: nothing to verify, exit 1). Before
that line, one "WARNING: block N KIND: LOST MS ..." line for each block whose header has the lost flag (flags bit 2:
SysTick's queue was full at least once while it recorded, so its data has a gap); such a block still verifies.

The scaling (note section 7; the calibration of 2026-08-23, ebike_app.c torque_report_linearize):
  raw10 = t8 + base, base = the block's off_clamp - 16 (RAW: raw12 / 4);
  delta = raw10 - off_clamp (the report path's zero: offset_init clamped to offset_set +- 60);
  kg = the 9-point map torque_lin_delta {0,9,25,45,69,137,213,224,225} -> torque_lin_norm {0,5,12,20,27,45,80,132,160}
       (linear between the points, map_ui16's rounding), x 67 / 167; delta <= 0: 0; delta >= 225: the cap 160 (64.2 kg);
  Nm = kg x 9.81 x 0.170 (his crank: 170 mm);
  sat = 1 at delta >= 213 (32 kg and more: the sensor's saturated band, "honest jitter").

The CSVs (one a block, DIR/block<seq>_<kind>.csv):
  STROKES  t_ms, t8, raw10, delta, kg, nm, sat, edge_ms, idx4, reset, brake; on each period's last row the status:
           pas_index, q4, erps2, target, live1 ... live4 (get_pedal_torque's 25 ms norms, empty: none)
  EDGES    turn, edge, t_ms, rec, dt, sample, mean, min, mean_kg, min_kg, rpm, reason, q4, erps2, target
           (rec: edge / status / reset / brake; t_ms: the edge's time from the block's first edge)
  RAW      t_ms, half, raw12, raw10, delta, kg, edge, reset, brake (t_ms from each half's first ms; A then B)
"""
import argparse, csv, os, struct, sys

PAGE = 256
AREA_BASE = 0x1000C400      # tq_rec.h TQREC_AREA_BASE: THE one place of the area's start here
AREA_END = 0x10010200       # tq_rec.h TQREC_AREA_END (exclusive)
AREA_PAGES = (AREA_END - AREA_BASE) // PAGE
REGION_BASE, REGION_LEN = 0x1000C000, 0x5000        # the pitstop's region file
AREA_MAGIC = 0x41525154     # "TQRA"
BLOCK_MAGIC = 0x42525154    # "TQRB"
HDR = 32
AREA_CRC = 254
FORM = 1
KINDS = {1: "STROKES", 2: "RAW", 3: "EDGES"}
PERIOD = 28
RAW_HALF = 2000
LIN_DELTA = (0, 9, 25, 45, 69, 137, 213, 224, 225)
LIN_NORM = (0, 5, 12, 20, 27, 45, 80, 132, 160)
CRANK_M = 0.170
REASONS = {1: "back-pedal", 2: "timeout", 3: "brake on", 4: "brake off"}
HDR_FMT = "<IBBHHHHHHHHHHHBBH"      # tq_rec.h tqrec_hdr_t: magic kind flags seq epoch len session end_lo end_hi dur
HDR_NAMES = ("magic", "kind", "flags", "seq", "epoch", "len", "session", "end_lo", "end_hi", "dur",
             "off_raw", "off_clamp", "off_set", "range", "assist", "mode", "crc")
assert struct.calcsize(HDR_FMT) == HDR


def crc16(data, crc=0xFFFF):
    """common.c crc16 (diag_crc: 0xFFFF start)"""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def map_ui16(x, i0, i1, o0, o1):
    """common.c map_ui16 (rounded to the nearest)"""
    if x < i0:
        return o0
    if x >= i1:
        return o1
    r = i1 - i0
    return o0 + ((x - i0) * (o1 - o0) + r // 2) // r


def norm_of(delta):
    """the 9-point map of torque_report_linearize: delta (raw counts above the clamped boot zero) -> norm 0 ... 160"""
    if delta <= 0:
        return 0
    if delta >= LIN_DELTA[-1]:
        return LIN_NORM[-1]
    i = 1
    while delta > LIN_DELTA[i]:
        i += 1
    return map_ui16(delta, LIN_DELTA[i - 1], LIN_DELTA[i], LIN_NORM[i - 1], LIN_NORM[i])


def kg_of(delta):
    return norm_of(delta) * 67.0 / 167.0


def nm_of(kg):
    return kg * 9.81 * CRANK_M


def header(img, p):
    h = dict(zip(HDR_NAMES, struct.unpack_from(HDR_FMT, img, p * PAGE)))
    h["end_ms"] = h["end_lo"] | (h["end_hi"] << 16)
    h["page"] = p
    h["pages"] = (h["len"] + HDR + PAGE - 1) // PAGE
    return h


def area(img):
    """(epoch or None, problems): the area page"""
    ap = img[:PAGE]
    if ap == b"\xff" * PAGE:
        return None, ["the area page is erased: an empty area (nothing to read)"]
    magic, epoch, build, form = struct.unpack_from("<IHHB", ap, 0)
    probs = []
    if magic != AREA_MAGIC:
        probs.append("the area page's magic is %08x, not %08x (not ready)" % (magic, AREA_MAGIC))
    elif crc16(ap[:AREA_CRC]) != struct.unpack_from("<H", ap, AREA_CRC)[0]:
        probs.append("the area page's crc does not check (not ready)")
    if probs:
        return None, probs
    return {"epoch": epoch, "build": build, "form": form}, []


def walk(img, epoch):
    """the blocks as the motor walks them: (blocks, problems, the page the walk ended at)"""
    blocks, probs, p, seq = [], [], 1, 1
    while p < AREA_PAGES:
        h = header(img, p)
        if h["magic"] != BLOCK_MAGIC or h["epoch"] != epoch:
            break
        bad = []
        if h["seq"] != seq:
            bad.append("sequence %d, not %d" % (h["seq"], seq))
        if h["kind"] not in KINDS:
            bad.append("kind %d" % h["kind"])
        if p + h["pages"] > AREA_PAGES:
            bad.append("%d pages from page %d leave the area" % (h["pages"], p))
        else:
            data = img[p * PAGE + HDR: p * PAGE + HDR + h["len"]]
            if crc16(data, crc16(img[p * PAGE: p * PAGE + 30])) != h["crc"]:
                bad.append("the crc does not check")
            h["data"] = data
        if (h["flags"] >> 4) != FORM:
            bad.append("form %d" % (h["flags"] >> 4))
        if bad:
            probs.append("block at page %d: %s" % (p, "; ".join(bad)))
            break
        blocks.append(h)
        p += h["pages"]
        seq += 1
    return blocks, probs, p


def strokes_rows(h):
    d, base, oc = h["data"], max(h["off_clamp"] - 16, 0), h["off_clamp"]
    rows = []
    for pi in range(len(d) // PERIOD):
        p = d[pi * PERIOD: (pi + 1) * PERIOD]
        cnt = p[20] >> 5
        for w in range(10):
            t8, b = p[2 * w], p[2 * w + 1]
            raw = t8 + base
            kg = kg_of(raw - oc)
            row = [pi * 100 + w * 10, t8, raw, raw - oc, "%.2f" % kg, "%.2f" % nm_of(kg), int(raw - oc >= 213),
                   "" if (b & 15) == 15 else b & 15, (b >> 4) & 3, (b >> 6) & 1, b >> 7]
            if w == 9:
                row += [p[20] & 31, p[21], p[22], p[23]] + [p[24 + i] if i < cnt else "" for i in range(4)]
            rows.append(row)
    return rows


def edges_rows(h):
    d, base, oc = h["data"], max(h["off_clamp"] - 16, 0), h["off_clamp"]
    rows, o, t, turn, edge = [], 0, 0, 0, 0
    while o < len(d):
        c = d[o]
        if c == 0:
            s = d[o: o + 5]
            turn += 1
            rows.append([turn, edge, t, "status", "", "", "", "", "", "", "", "", s[2], s[3], s[4]])
            o += 5
        elif c == 0xFF:
            r = d[o: o + 4]
            rows.append([turn, edge, t + r[3] * 4, "brake" if r[1] in (3, 4) else "reset", "", "", r[2], "", "", "", "",
                         REASONS.get(r[1], "unknown %d" % r[1]), "", "", ""])
            if r[1] in (1, 2):
                edge = 0
            o += 4
        else:
            r = d[o: o + 4]
            t += c
            edge += 1
            mk, nk = kg_of(r[2] + base - oc), kg_of(r[3] + base - oc)
            rows.append([turn, edge, t, "edge", c, "" if r[1] == 0xFF else r[1], r[2], r[3], "%.2f" % mk, "%.2f" % nk,
                         "%.1f" % (60000.0 / (20 * c)), "", "", "", ""])
            o += 4
    return rows


def raw_rows(h):
    d, oc = h["data"], h["off_clamp"]
    rows, nt = [], [0, 0]
    for i in range(len(d) // 2):
        w = d[2 * i] | (d[2 * i + 1] << 8)
        r12, half = w & 0xFFF, w >> 15
        kg = kg_of((r12 >> 2) - oc)
        rows.append([nt[half], "B" if half else "A", r12, r12 >> 2, (r12 >> 2) - oc, "%.2f" % kg, (w >> 12) & 1,
                     (w >> 13) & 1, (w >> 14) & 1])
        nt[half] += 1
    return rows


COLUMNS = {
    1: ["t_ms", "t8", "raw10", "delta", "kg", "nm", "sat", "edge_ms", "idx4", "reset", "brake",
        "pas_index", "q4", "erps2", "target", "live1", "live2", "live3", "live4"],
    3: ["turn", "edge", "t_ms", "rec", "dt", "sample", "mean", "min", "mean_kg", "min_kg", "rpm", "reason", "q4", "erps2",
        "target"],
    2: ["t_ms", "half", "raw12", "raw10", "delta", "kg", "edge", "reset", "brake"],
}
ROWS = {1: strokes_rows, 3: edges_rows, 2: raw_rows}


def summary(h):
    k = h["kind"]
    s = ("block %d page %d %s epoch %d session %d: %.1f s, end %d ms, start %d ms, %d B, %s%s"
         % (h["seq"], h["page"], KINDS[k], h["epoch"], h["session"], h["dur"] / 10.0, h["end_ms"],
            h["end_ms"] - h["dur"] * 100, h["len"], "wrapped" if h["flags"] & 1 else "from its start",
            ", CUT" if h["flags"] & 2 else "") + (", LOST MS (the queue was full at least once: a gap)" if h["flags"] & 4 else ""))
    if k == 3:
        rows = edges_rows(h)
        dts = [r[4] for r in rows if r[3] == "edge"]
        s += ", %d edges, %d turns" % (len(dts), sum(1 for r in rows if r[3] == "status"))
        if dts:
            s += ", cadence %.0f-%.0f rpm" % (60000.0 / (20 * max(dts)), 60000.0 / (20 * min(dts)))
    elif k == 1:
        rows = strokes_rows(h)
        e = [r for r in rows if r[7] != ""]
        s += ", %d edges" % len(e)
    else:
        n = len(h["data"]) // 2
        nb = sum(1 for i in range(n) if h["data"][2 * i + 1] >> 7)
        s += ", half A %.3f s, half B %.3f s" % ((n - nb) / 1000.0, nb / 1000.0)
    s += (", offset_init %d (clamped %d), offset_set %d, range %d, assist %d, mode %d"
          % (h["off_raw"], h["off_clamp"], h["off_set"], h["range"], h["assist"], h["mode"]))
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dump")
    ap.add_argument("--verify", action="store_true", help="the read-out's check: exit 0 only if every check holds")
    ap.add_argument("--out", help="one CSV a block into this directory")
    a = ap.parse_args(argv)
    img = open(a.dump, "rb").read()
    if len(img) == REGION_LEN:
        img = img[AREA_BASE - REGION_BASE:]         # the region file: the area from its base
    if len(img) < AREA_PAGES * PAGE:
        print("%s: %d bytes, the area is %d (0x%08X ... 0x%08X)" % (a.dump, len(img), AREA_PAGES * PAGE, AREA_BASE, AREA_END - 1))
        return 2
    img = img[:AREA_PAGES * PAGE]
    ar, probs = area(img)
    if ar is None:
        for p in probs:
            print(p)
        if a.verify:
            print("verify: FAILED (%s)" % probs[0])
        return 1
    blocks, probs, end = walk(img, ar["epoch"])
    if a.verify:
        if probs:
            for p in probs:
                print(p)
            print("verify: FAILED epoch %d (%d blocks before the failure)" % (ar["epoch"], len(blocks)))
            return 1
        for h in blocks:
            if h["flags"] & 4:
                print("WARNING: block %d %s: LOST MS (the queue was full at least once: its data has a gap)"
                      % (h["seq"], KINDS[h["kind"]]))
        print("verify: OK epoch %d blocks %d pages %d" % (ar["epoch"], len(blocks), end - 1))
        return 0
    print("area: epoch %d, build %d, form %d; %d blocks, pages 1 ... %d used, %d free"
          % (ar["epoch"], ar["build"], ar["form"], len(blocks), end - 1, AREA_PAGES - end))
    for p in probs:
        print("WARNING: " + p)
    for h in blocks:
        print(summary(h))
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            fn = os.path.join(a.out, "block%d_%s.csv" % (h["seq"], KINDS[h["kind"]].lower()))
            with open(fn, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(COLUMNS[h["kind"]])
                w.writerows(ROWS[h["kind"]](h))
    return 1 if probs else 0


if __name__ == "__main__":
    sys.exit(main())
