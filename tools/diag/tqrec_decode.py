#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""tqrec_decode.py - M48: the torque recorder's area (build 465) read out of a flash dump (ebike-docs
specs/display-motor-contract.md, "DIAG type 5: the torque recorder"; research/foc/m48-torque-recorder-note-2026-12-09.md
sections 1, 3 and 7; the motor's tq_rec.h has the formats).

    python3 -I tqrec_decode.py DUMP [--out DIR]          the summary line of each block, and with --out one CSV a block
    python3 -I tqrec_decode.py --verify DUMP            the read-out's check (the probe tool's erase step needs it)
    python3 -I tqrec_decode.py --reply DUMP             the motor's reply per start / re-push in each STROKES block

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
473 (the review of 465, F5): EVERY page is accounted for. A verified block's padding (behind its length, to its last
page's end) must be erased (0xFF). Behind the walk's end, page by page: an erased page is free; a header of THIS epoch
(the walk stopped before it), a header with an epoch above the area's, a header that does not check, or a first word
within 2 bits of "TQRB" (a damaged header) FAILS; an older epoch's block whose header checks is listed with its pages;
any other written page is listed as "written, no header" (each range on its own line, right above the "verify: OK"
line: the hub's ruling; an older block's remainder after the mailbox erase - which
erases the area page only - or a failed / torn Save's pages; never a block, never returned). Such pages, and erased
pages, are not covered by a crc: a flip in them is listed, not failed. After a failed Save over an older block right
behind the walk's end ("does not check"), one more Save clears it.

The scaling (note section 7; the calibration of 2026-08-23, ebike_app.c torque_report_linearize):
  raw10 = t8 + base, base = the block's off_clamp - 16 (RAW: raw12 / 4);
  delta = raw10 - off_clamp (the report path's zero: offset_init clamped to offset_set +- 60);
  kg = the 9-point map torque_lin_delta {0,9,25,45,69,137,213,224,225} -> torque_lin_norm {0,5,12,20,27,45,80,132,160}
       (linear between the points, map_ui16's rounding), x 67 / 167; delta <= 0: 0; delta >= 225: the cap 160 (64.2 kg);
  Nm = kg x 9.81 x 0.170 (his crank: 170 mm);
  sat = 1 at delta >= 213 (32 kg and more: the sensor's saturated band, "honest jitter").

473 (the review of 465, F3 / F5):
  STROKES, wrapped and not cut: period 0 is dropped - the ring's slot being written at the Save holds the newest
  period's first part and the oldest period's rest (half new, half old); the times keep the block's own grid (the
  first row is t = 100 ms). The summary says so. The same for a block of exactly the whole ring (8,148 B) that is not
  cut, wrapped flagged or not (the delta review's D3: the ring's first fill is not flagged).
  STROKES: a run of 30 or more periods without a PAS edge (29 at the block's end) holds a stop that the ring paused
  in: 20 periods, then the pause (of unknown length: nothing is recorded), then the window's last whole periods. The
  summary flags it "TIME NOT CONTINUOUS" with the run's place; the times after it are the block's grid, not the clock.
  EDGES: a dt of 254 means 254 ms OR MORE: printed ">=254", no rpm, and the times after it are lower bounds.

The CSVs (one a block, DIR/block<seq>_<kind>.csv):
  STROKES  t_ms, t8, raw10, delta, kg, nm, sat, edge_ms, idx4, reset, brake; on each period's last row the status:
           pas_index, q4, erps2, target, live1 ... live4 (get_pedal_torque's 25 ms norms, empty: none)
  EDGES    turn, edge, t_ms, rec, dt, sample, mean, min, mean_kg, min_kg, rpm, reason, q4, erps2, target
           (rec: edge / status / reset / brake; t_ms: the edge's time from the block's first edge)
  RAW      t_ms, half, raw12, raw10, delta, kg, edge, reset, brake (t_ms from each half's first ms; A then B)

--reply (M47's catch read from the road; STROKES blocks only: RAW carries no q / erps / target, EDGES them once a turn):
  the statuses at 10 Hz (q4 = q in counts / 4, erps2, the battery target; one snapshot each, at the period's end) and
  the 10 ms words (the rider's torque, the PAS edges to 1 ms). Times in ms from the block's first period; a status at
  its period's end (period i: 100 i + 100).
  An EVENT: the target leaves 0 after at least REPLY_ZERO statuses (0.5 s) at 0. A block that starts inside a push
  (the target above 0 with fewer than REPLY_ZERO statuses at 0 before it, from the block's first status: a wrapped
  ring) has no t0 in it: printed "block starts inside a push: not an event", left out of the events and the mean (the
  delta review's D1; it read as a catch of 0 ms). A block from a power-on or a pause starts at 0. The block
  holds no wheel speed and the motor stands in a coast as at rest, so a start from rest and a re-push after a coast look
  alike; their order in the block (the session's script) names them. The zero run before each event is printed.
  Per event: t0 (the first status with target > 0); the first current (the first status at or after t0 with q > 0);
  the plateau (q's mean over the push's last second: the last 10 statuses while the target stays above 0; a push under
  2.0 s from t0 has "no plateau"; halves of that second more than 5 % apart are flagged STILL RISING); t50 / t95 (the first statuses at or after t0 with q >= 50 % / 95 % of the plateau); THE CATCH = t95 - t0;
  the same for erps; the rider's side: the first 10 ms word with delta >= REPLY_PUSH (raw10 - off_clamp) and the first
  PAS edge, both within the second before t0.
  RESOLUTION: both ends on the 100 ms grid - a catch T reads as floor or ceil(T / 100) x 100 ms: a reading R says
  R - 100 < T < R + 100; unbiased over phases, sigma at most 50 ms an event. The mean over the dump's N events (the
  rising ones left out) is printed with its bound 50 / sqrt(N) [calc]; average events, never take their median. A
  linear interpolation between the two statuses around 95 % is printed as [est] only. q4's step is 4 counts: a plateau
  under 20 steps makes the 95 % point coarse (flagged). The demand (tq_ped_dem) is NOT in the block.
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
STROKES_CAP = 291 * PERIOD     # tq_rec.h TQREC_STROKES_CAP: 8,148 B, the whole STROKES ring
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
            h["data"], h["p0"] = data, 0
            # F3: a wrapped STROKES block that was not cut starts with the slot being written at the Save: dropped.
            # Delta review D3: also a ring exactly full and not cut (tq_rec.c tqrec_grow flags `wrapped` only when the
            # segment would EXCEED the ring, so the first fill reaches 8,148 B unflagged, its period 0 as half-old)
            # (the length rule is for 473's recorder, 291 periods, alone; G1's recorder flags an exact fill as wrapped)
            if h["kind"] == 1 and ((h["flags"] & 3) == 1 or ((h["flags"] & 2) == 0 and len(data) == STROKES_CAP)) \
                    and len(data) >= PERIOD:
                h["data"], h["p0"] = data[PERIOD:], 1
        if (h["flags"] >> 4) != FORM:
            bad.append("form %d" % (h["flags"] >> 4))
        if bad:
            probs.append("block at page %d: %s" % (p, "; ".join(bad)))
            break
        blocks.append(h)
        p += h["pages"]
        seq += 1
    return blocks, probs, p


# F5's rule (the question to the hub, 2026-12-09): False = the pages the mailbox erase leaves behind the walk's end (older
# blocks that check, written pages without a header) are listed; True = every non-erased page outside a verified block
# fails (the area can then be verified again after a mailbox erase only once new blocks have written over them all)
STRICT = False


def near_magic(w, magic=BLOCK_MAGIC):
    """within 2 bits of the magic, not equal: a damaged header"""
    return w != magic and bin(w ^ magic).count("1") <= 2


def account(img, epoch, blocks, end):
    """F5: every page. (failures, notes): the blocks' padding; page by page behind the walk's end"""
    fails, notes = [], []
    for h in blocks:
        p0, n = h["page"] * PAGE, h["pages"] * PAGE
        pad = img[p0 + HDR + h["len"]: p0 + n]
        if pad != b"\xff" * len(pad):
            fails.append("block %d (page %d): its padding is not erased (%d of %d bytes)"
                         % (h["seq"], h["page"], sum(1 for b in pad if b != 0xFF), len(pad)))
    q, written = end, []
    def flush():
        if written:
            (fails if STRICT else notes).append("written, no header: pages %d ... %d (an older block's remainder, or a failed / torn Save's"
                         " pages: never a block)" % (written[0], written[-1]))
            del written[:]
    while q < AREA_PAGES:
        pg = img[q * PAGE: (q + 1) * PAGE]
        if pg == b"\xff" * PAGE:
            flush()
            q += 1
            continue
        h = header(img, q)
        if h["magic"] == BLOCK_MAGIC:
            flush()
            if h["epoch"] == epoch:
                fails.append("page %d: a block of THIS epoch (%d, sequence %d) behind the walk's end: the walk stopped"
                             " before it" % (q, epoch, h["seq"]))
            elif h["epoch"] > epoch:
                fails.append("page %d: a header with epoch %d, above the area's %d (damaged)" % (q, h["epoch"], epoch))
            elif (h["kind"] in KINDS and q + h["pages"] <= AREA_PAGES and crc16(
                    img[q * PAGE + HDR: q * PAGE + HDR + h["len"]], crc16(img[q * PAGE: q * PAGE + 30])) == h["crc"]):
                (fails if STRICT else notes).append("pages %d ... %d: an older epoch's block (epoch %d, sequence %d, %s): checks, not this area's"
                             % (q, q + h["pages"] - 1, h["epoch"], h["seq"], KINDS[h["kind"]]))
                pad = img[q * PAGE + HDR + h["len"]: (q + h["pages"]) * PAGE]
                if pad != b"\xff" * len(pad):
                    fails.append("page %d: the older block's padding is not erased" % q)
                q += h["pages"]
                continue
            else:
                fails.append("page %d: a header behind the walk's end that does not check (epoch %d, sequence %d): a"
                             " damaged block, or an older block written over by a failed Save - one more Save clears"
                             " that" % (q, h["epoch"], h["seq"]))
        elif near_magic(h["magic"]):
            flush()
            fails.append("page %d: its first word %08x is within 2 bits of a block header's magic: a damaged header"
                         % (q, h["magic"]))
        else:
            written.append(q)
        q += 1
    flush()
    return fails, notes


def strokes_rows(h):
    d, base, oc, p0 = h["data"], max(h["off_clamp"] - 16, 0), h["off_clamp"], h.get("p0", 0)
    rows = []
    for pi in range(len(d) // PERIOD):
        p = d[pi * PERIOD: (pi + 1) * PERIOD]
        cnt = p[20] >> 5
        for w in range(10):
            t8, b = p[2 * w], p[2 * w + 1]
            raw = t8 + base
            kg = kg_of(raw - oc)
            row = [(pi + p0) * 100 + w * 10, t8, raw, raw - oc, "%.2f" % kg, "%.2f" % nm_of(kg), int(raw - oc >= 213),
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
            # 254 = 254 ms OR MORE (tq_rec.h): no rpm, the times from here lower bounds
            rows.append([turn, edge, t, "edge", c if c < 254 else ">=254", "" if r[1] == 0xFF else r[1], r[2], r[3],
                         "%.2f" % mk, "%.2f" % nk, "%.1f" % (60000.0 / (20 * c)) if c < 254 else "", "", "", "", ""])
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


REPLY_ZERO = 5        # statuses (0.5 s) with the target at 0 before an event
REPLY_PUSH = 16       # the rider's push: delta = raw10 - off_clamp at or above this (about 3 kg)
REPLY_WIN = 10        # the plateau: q's mean over the push's last 10 statuses (1.0 s)
REPLY_MIN_RUN = 20    # a push shorter than 2.0 s (from t0) has no plateau


def reply_events(h, skipped=None):
    """the motor's reply per event in a STROKES block (see --reply above): a list of dicts; a push the block starts
    inside is not an event (D1): (its first status's t, the statuses at 0 before it) appended to skipped"""
    d, base, oc, p0 = h["data"], max(h["off_clamp"] - 16, 0), h["off_clamp"], h.get("p0", 0)
    n = len(d) // PERIOD
    st, words = [], []
    for k in range(n):
        p, pi = d[k * PERIOD: (k + 1) * PERIOD], k + p0
        st.append((pi * 100 + 100, p[21], p[22], p[23]))          # (t, q4, erps2, target)
        for w in range(10):
            b = p[2 * w + 1]
            words.append((pi * 100 + w * 10, p[2 * w] + base - oc, None if (b & 15) == 15 else pi * 100 + w * 10 + (b & 15)))
    ev, zero = [], REPLY_ZERO          # the block's start counts as a zero run (only to reach the D1 check below)
    for i, (t, q, e, tg) in enumerate(st):
        if tg == 0:
            zero += 1
            continue
        if zero >= REPLY_ZERO and i < REPLY_ZERO:
            # D1: the target above 0 with fewer than REPLY_ZERO statuses at 0 seen in the block: the push began before
            # the block did (its t0 is not in it). Not an event, not in the mean
            if skipped is not None:
                skipped.append((t, i))
            zero = 0
            continue
        if zero >= REPLY_ZERO:
            x = {"t0": t, "zero_ms": min(zero, i) * 100}
            run = []                    # the push: the statuses from t0 while the target stays above 0
            for s in st[i:]:
                if s[3] == 0:
                    break
                run.append(s)
            x["held_ms"] = run[-1][0] - t
            win = run[-REPLY_WIN:]      # the plateau: the push's last second
            held = len(run) >= REPLY_MIN_RUN
            x["first_q"] = next((s[0] - t for s in st[i:] if s[1] > 0), None)
            for key, col in (("q", 1), ("erps", 2)):
                pl = sum(s[col] for s in win) / float(len(win)) if held else None
                x[key + "_plateau"] = pl
                if pl:                  # still rising in the window: its halves differ by more than 5 % of the plateau
                    h1, h2 = win[:len(win) // 2], win[len(win) // 2:]
                    x[key + "_rising"] = abs(sum(s[col] for s in h2) / float(len(h2)) - sum(s[col] for s in h1) / float(len(h1))) > 0.05 * pl
                for f in (50, 95):
                    x["%s_t%d" % (key, f)] = None if not pl else next((s[0] - t for s in st[i:] if s[col] >= pl * f / 100.0), None)
            x["catch"] = x["q_t95"]
            # [est] only: q linearly interpolated between the two statuses around 95 % (not a result)
            x["catch_est"] = None
            if x["q_plateau"] and x["q_t95"] is not None:
                thr, j = x["q_plateau"] * 0.95, i + x["q_t95"] // 100
                if j > i and st[j][1] > st[j - 1][1]:
                    x["catch_est"] = st[j - 1][0] - t + 100.0 * (thr - st[j - 1][1]) / (st[j][1] - st[j - 1][1])
            x["push"] = next((w[0] - t for w in words if t - 1000 <= w[0] <= t and w[1] >= REPLY_PUSH), None)
            x["edge"] = next((w[2] - t for w in words if w[2] is not None and t - 1000 <= w[2] <= t), None)
            ev.append(x)
        zero = 0
    return ev


def reply_lines(h):
    out, skipped = [], []
    evs = reply_events(h, skipped)
    out.append("block %d STROKES: %d events (the target leaving 0 after >= %.1f s at 0); times in ms, the statuses' 100 ms grid"
               % (h["seq"], len(evs), REPLY_ZERO / 10.0))
    for t, z in skipped:
        out.append("  block starts inside a push: not an event (the target above 0 at t %d after %d ms at 0 in the block;"
                   " the push's start is before the block's; left out of the events and the mean)" % (t, z * 100))
    for k, x in enumerate(evs, 1):
        f = lambda v: "-" if v is None else "%d" % v
        if x["q_plateau"] is None:
            out.append("  event %d: t0 %d (after %d ms at 0): first current %s; no plateau (the push held %d ms < 2 s)"
                       % (k, x["t0"], x["zero_ms"], f(x["first_q"]), x["held_ms"]))
            continue
        out.append("  event %d: t0 %d (after %d ms at 0): rider push %s, first PAS edge %s; first current +%s; q plateau %.0f"
                   " (x4 counts): t50 +%s, t95 +%s; erps plateau %.0f (x2): t95 +%s; held %d ms"
                   % (k, x["t0"], x["zero_ms"], f(x["push"]), f(x["edge"]), f(x["first_q"]), x["q_plateau"], f(x["q_t50"]),
                      f(x["q_t95"]), x["erps_plateau"], f(x["erps_t95"]), x["held_ms"]))
        if x["catch"] is not None:
            out.append("    CATCH reads %d ms: on the 100 ms grid the true catch lies between %d and %d ms%s"
                       % (x["catch"], x["catch"] - 100, x["catch"] + 100,
                          "" if x["catch_est"] is None else "; [est] interpolated %.0f ms (not a result)" % x["catch_est"]))
        if x["q_rising"]:
            out.append("    STILL RISING in the plateau's second: the catch is a lower bound (left out of the mean)")
        if x["q_plateau"] < 20:
            out.append("    q's plateau is %.0f steps of 4 counts: one step is %.0f %% of it, the 95 %% point is coarse [calc]"
                       % (x["q_plateau"], 100.0 / x["q_plateau"]))
    return out


def reply_mean(evs):
    """the mean catch over events with a plateau that is not still rising: (N, mean, the sigma bound 50 / sqrt(N))"""
    c = [x["catch"] for x in evs if x["catch"] is not None and x["q_plateau"] and not x["q_rising"]]
    if not c:
        return 0, None, None
    return len(c), sum(c) / float(len(c)), 50.0 / len(c) ** 0.5


def reply_mean_line(evs, what):
    n, m, sg = reply_mean(evs)
    if not n:
        return "%s: no event with a plateau" % what
    return ("%s: the mean catch over N = %d events %.0f ms, sigma at most %.0f ms (50 / sqrt(N): the grid; the events'"
            " own spread comes on top) [calc]" % (what, n, m, sg))


GAP_RUN = 30          # STROKES: 20 periods before the pause + the window's 10 (tq_rec.h); 29 when the Save took the window


def strokes_gaps(rows):
    """runs of whole periods without a PAS edge long enough to hold a pause: [(t_first, t_end, at the block's end)]"""
    per = {}
    for r in rows:
        per.setdefault(r[0] // 100, False)
        if r[7] != "":
            per[r[0] // 100] = True
    ks = sorted(per)
    out, run = [], []
    for k in ks + [None]:
        if k is not None and not per[k]:
            run.append(k)
            continue
        at_end = k is None
        if run and (len(run) >= GAP_RUN or (at_end and len(run) >= GAP_RUN - 1)):
            out.append((run[0] * 100, (run[-1] + 1) * 100, at_end))
        run = []
    return out


def summary(h):
    k = h["kind"]
    s = ("block %d page %d %s epoch %d session %d: %.1f s, end %d ms, start %d ms, %d B, %s%s"
         % (h["seq"], h["page"], KINDS[k], h["epoch"], h["session"], h["dur"] / 10.0, h["end_ms"],
            h["end_ms"] - h["dur"] * 100, h["len"], "wrapped" if h["flags"] & 1 else "from its start",
            ", CUT" if h["flags"] & 2 else "") + (", LOST MS (the queue was full at least once: a gap)" if h["flags"] & 4 else ""))
    if k == 3:
        rows = edges_rows(h)
        dta = [r[4] for r in rows if r[3] == "edge"]
        dts = [x for x in dta if x != ">=254"]
        s += ", %d edges, %d turns" % (len(dta), sum(1 for r in rows if r[3] == "status"))
        if dts:
            s += ", cadence %.0f-%.0f rpm" % (60000.0 / (20 * max(dts)), 60000.0 / (20 * min(dts)))
        if len(dts) < len(dta):
            s += ", %d intervals >= 254 ms (no rpm; the times after the first are lower bounds)" % (len(dta) - len(dts))
    elif k == 1:
        rows = strokes_rows(h)
        e = [r for r in rows if r[7] != ""]
        s += ", %d edges" % len(e)
        if h.get("p0"):
            s += ", period 0 dropped (%s: half new, half old)" % ("wrapped" if h["flags"] & 1 else "the whole ring, not flagged (D3)")
        for a0, a1, at_end in strokes_gaps(rows):
            s += (", TIME NOT CONTINUOUS in t %d ... %d ms (%d periods without an edge%s: a stop the ring paused in,"
                  " its length not recorded)" % (a0, a1, (a1 - a0) // 100, ", at the block's end" if at_end else ""))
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
    ap.add_argument("--reply", action="store_true", help="the motor's reply per start / re-push in each STROKES block")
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
        fails, notes = account(img, ar["epoch"], blocks, end)
        nowh = [n for n in notes if n.startswith("written, no header")]     # the hub's ruling on F5: on their own lines,
        for n in notes:                                                     # right above the block count
            if n not in nowh:
                print("note: " + n)
        if fails:
            for f in fails:
                print(f)
            print("verify: FAILED epoch %d (%d blocks walked; %d pages not accounted for)" % (ar["epoch"], len(blocks), len(fails)))
            return 1
        for h in blocks:
            if h["flags"] & 4:
                print("WARNING: block %d %s: LOST MS (the queue was full at least once: its data has a gap)"
                      % (h["seq"], KINDS[h["kind"]]))
        for n in nowh:
            print(n)
        print("verify: OK epoch %d blocks %d pages %d" % (ar["epoch"], len(blocks), end - 1))
        return 0
    print("area: epoch %d, build %d, form %d; %d blocks, pages 1 ... %d used, %d free"
          % (ar["epoch"], ar["build"], ar["form"], len(blocks), end - 1, AREA_PAGES - end))
    # 485 (the hub's ruling of 2026-12-10): a block header has no build field; the area page's is the maker's
    print("the area was made by build %d; a block does not record its build (if the image was changed without making "
          "the area ready again, blocks after the change come from the newer build)" % ar["build"])
    for p in probs:
        print("WARNING: " + p)
    fails, notes = account(img, ar["epoch"], blocks, end)
    for f in fails:
        print("WARNING: " + f)
    all_ev = []
    for h in blocks:
        print(summary(h))
        if a.reply and h["kind"] == 1:
            for line in reply_lines(h):
                print(line)
            all_ev += reply_events(h)
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            fn = os.path.join(a.out, "block%d_%s.csv" % (h["seq"], KINDS[h["kind"]].lower()))
            with open(fn, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(COLUMNS[h["kind"]])
                w.writerows(ROWS[h["kind"]](h))
    if a.reply:
        print(reply_mean_line(all_ev, "every STROKES block"))
    return 1 if probs else 0


if __name__ == "__main__":
    sys.exit(main())
